"""AegisSAR birim ve uçtan uca entegrasyon testleri (standart unittest).

Not: Simülatör testleri DSP matematiğini (Butterworth, NLMS, STA/LTA, CRC-8, termal
kümeleme, WAV kayıt/oynatma) doğrular. Gerçek beton/enkaz performansı sahada kaydedilen
5 kanallı .wav oturumları (--record-wav / --replay-wav) ile ölçülmelidir.
"""

from __future__ import annotations

import math
import random
import tempfile
import unittest
from pathlib import Path

from core.config_loader import load_config
from core.rescue_fusion import RescueFusionEngine
from dsp.filters import ButterworthBandpass
from dsp.knock_detector import RhythmicKnockDetector
from dsp.nlms import NLMSCanceller, rms
from dsp.sector_locator import RubbleSectorLocator
from sensors.passive_phone import PassivePhoneFilter, PassivePhonePacket, SimPassivePhoneScanner, parse_esp32_packet_line
from sensors.seismic import SimSeismicArray, WavSeismicRecorder, WavSeismicReplayer
from sensors.void_probe import (
    SimVoidProbe,
    analyze_thermal_frame,
    build_scd40_raw_bytes,
    parse_scd40_raw_bytes,
)
from ui.sar_web_ui import render_sar_html, serialize_snapshot


class TestSeismicDSP(unittest.TestCase):
    def test_butterworth_bandpass_passes_inband_and_attenuates_outofband(self) -> None:
        fs = 2000.0
        bp = ButterworthBandpass(30.0, 380.0, fs)

        def measure_gain(freq_hz: float) -> float:
            bp.reset()
            sig = [math.sin(2.0 * math.pi * freq_hz * i / fs) for i in range(1200)]
            out = bp.process_block(sig)
            # Geçiş yanıtı sonrası son 600 örneğin RMS oranı
            return rms(out[600:]) / rms(sig[600:])

        self.assertGreater(measure_gain(120.0), 0.75)
        self.assertLess(measure_gain(4.0), 0.08)
        self.assertLess(measure_gain(850.0), 0.12)

        with self.assertRaises(ValueError):
            ButterworthBandpass(30.0, 1200.0, fs)  # Nyquist üstü reddedilmeli

    def test_nlms_cancels_correlated_airborne_noise_over_12db(self) -> None:
        rng = random.Random(10)
        nlms = NLMSCanceller(num_taps=16, mu=0.25)
        ref = [
            0.35 * math.sin(2.0 * math.pi * 60.0 * i / 2000.0) + rng.gauss(0.0, 0.15)
            for i in range(2400)
        ]
        # Gecikmeli akustik sızıntı (3 örnek gecikme) + küçük yer altı gürültüsü
        primary = [0.7 * (ref[i - 3] if i >= 3 else 0.0) + rng.gauss(0.0, 0.005) for i in range(2400)]

        # İlk 1800 örnekte adapte ol, son 600 örnekte azaltmayı ölç
        nlms.process_block(primary[:1800], ref[:1800], enabled=True)
        cleaned, nr_db = nlms.process_block(primary[1800:], ref[1800:], enabled=True)
        self.assertGreater(nr_db, 12.0)
        self.assertLess(rms(cleaned), rms(primary[1800:]) * 0.25)

    def test_rhythmic_human_knock_vs_single_rubble_crack(self) -> None:
        fs = 2000.0
        det = RhythmicKnockDetector(sample_rate_hz=fs, trigger_ratio=3.2, min_knocks=3)
        positions = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]

        # 1) Tekil çıtırtı -> insan vuruşu SAYILMAMALI
        sim_crack = SimSeismicArray(positions, sample_rate_hz=int(fs), block_size=200, seed=5)
        sim_crack.ambient_noise_enabled = False
        for _ in range(8):
            det.process_block(sim_crack.read_block().geophones)
        sim_crack.trigger_rubble_crack(1.2, 2.5)
        last_crack = None
        for _ in range(6):
            last_crack = det.process_block(sim_crack.read_block().geophones)
        assert last_crack is not None
        self.assertEqual(last_crack.classification, "TEKIL CITIRTI")

        # 2) 3'lü ritmik insan vuruşu -> RITMIK INSAN VURUSU olmalı
        det.reset()
        sim_human = SimSeismicArray(positions, sample_rate_hz=int(fs), block_size=200, seed=9)
        sim_human.ambient_noise_enabled = False
        for _ in range(8):
            det.process_block(sim_human.read_block().geophones)
        sim_human.trigger_human_knock_sequence(x_m=3.3, y_m=0.7, knocks=3, interval_s=0.55)
        classifications = []
        for _ in range(24):
            classifications.append(det.process_block(sim_human.read_block().geophones).classification)
        self.assertIn("RITMIK INSAN VURUSU", classifications)

    def test_sector_locator_identifies_s2_and_honest_uncertainty(self) -> None:
        positions = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
        sim = SimSeismicArray(positions, sample_rate_hz=2000, block_size=200, seed=3)
        sim.ambient_noise_enabled = False
        sim.trigger_human_knock_sequence(x_m=3.6, y_m=0.4, knocks=1)
        blk = sim.read_block()
        blk2 = sim.read_block()
        merged = [blk.geophones[ch] + blk2.geophones[ch] for ch in range(4)]

        loc = RubbleSectorLocator(positions, grid_size=12, sample_rate_hz=2000)
        est = loc.estimate(merged, active_event=True)
        self.assertTrue(est.active)
        self.assertIn("S2", est.sector_label)
        self.assertEqual(est.arrival_order[0], "S2")
        self.assertGreaterEqual(est.uncertainty_radius_m, 0.85)


class TestSensorsAndWAV(unittest.TestCase):
    def test_wav_5ch_record_and_replay_roundtrip(self) -> None:
        positions = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
        with tempfile.TemporaryDirectory() as tmpdir:
            wav_file = Path(tmpdir) / "field_test.wav"
            sim = SimSeismicArray(positions, sample_rate_hz=2000, block_size=200, seed=1)
            rec = WavSeismicRecorder(sim, wav_file, sample_rate_hz=2000)
            orig_blocks = [rec.read_block() for _ in range(4)]
            rec.close()

            rep = WavSeismicReplayer(wav_file, block_size=200, loop=False)
            for ob in orig_blocks:
                rb = rep.read_block()
                self.assertEqual(len(rb.geophones), 4)
                self.assertAlmostEqual(rb.geophones[1][50], ob.geophones[1][50], delta=1e-3)
                self.assertAlmostEqual(rb.reference_mic[50], ob.reference_mic[50], delta=1e-3)
            rep.close()

    def test_scd40_crc8_valid_and_corrupted(self) -> None:
        raw = build_scd40_raw_bytes(co2_ppm=1240, temp_c=23.5, rh_pct=68.0)
        self.assertEqual(len(raw), 9)
        co2, temp_c, rh = parse_scd40_raw_bytes(raw)
        self.assertEqual(co2, 1240.0)
        self.assertAlmostEqual(temp_c, 23.5, delta=0.05)
        self.assertAlmostEqual(rh, 68.0, delta=0.2)

        corrupted = bytearray(raw)
        corrupted[2] ^= 0xFF
        with self.assertRaises(ValueError):
            parse_scd40_raw_bytes(bytes(corrupted))

    def test_mlx90640_separates_human_body_from_fire_hazard(self) -> None:
        # 1) İnsan vücut ısısı (35.5°C, 3x3 küme) -> human_candidate=True, fire_hazard=False
        human_grid = [[18.0] * 32 for _ in range(24)]
        for r in range(10, 13):
            for c in range(14, 17):
                human_grid[r][c] = 35.5
        res_h = analyze_thermal_frame(human_grid)
        self.assertTrue(res_h.human_candidate)
        self.assertFalse(res_h.fire_hazard)

        # 2) Yangın / sıcak boru (56°C + çevresinde 35°C soğuyan halka) -> fire_hazard=True, human_candidate=False
        fire_grid = [[18.0] * 32 for _ in range(24)]
        for r in range(9, 14):
            for c in range(13, 18):
                fire_grid[r][c] = 35.0
        fire_grid[11][15] = 56.0
        fire_grid[11][16] = 54.0
        res_f = analyze_thermal_frame(fire_grid)
        self.assertTrue(res_f.fire_hazard)
        self.assertFalse(res_f.human_candidate)

    def test_passive_phone_ignores_team_baseline(self) -> None:
        p_team = parse_esp32_packet_line('{"mac":"10:AF:AD:00:00:01","proto":"BLE","ch":37,"rssi":-40}')
        p_far = parse_esp32_packet_line('{"mac":"99:00:00:00:00:01","proto":"WIFI","ch":6,"rssi":-75}')
        p_surv = parse_esp32_packet_line('{"mac":"CA:FE:00:00:00:01","proto":"BLE","ch":38,"rssi":-49}')
        assert p_team and p_far and p_surv

        flt = PassivePhoneFilter(rssi_threshold_dbm=-55.0)
        flt.calibrate_team_baseline([p_team])
        self.assertFalse(flt.evaluate([p_team, p_far]).detected)
        alert = flt.evaluate([p_team, p_far, p_surv])
        self.assertTrue(alert.detected)
        self.assertEqual(alert.candidate_count, 1)

    def test_esp32_firmware_json_format_with_hashed_randomized_mac(self) -> None:
        pkt = parse_esp32_packet_line('{"mac":"h:1a2b3c4d","proto":"BLE","ch":37,"rssi":-48,"rand":true}')
        self.assertIsNotNone(pkt)
        assert pkt is not None
        self.assertEqual(pkt.mac_id, "h:1a2b3c4d")
        self.assertTrue(pkt.randomized_mac)
        self.assertAlmostEqual(pkt.rssi_dbm, -48.0)


class TestEndToEndRescueFusion(unittest.TestCase):
    def _make_engine(self) -> RescueFusionEngine:
        positions = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (0.0, 4.0)]
        return RescueFusionEngine(
            seismic_source=SimSeismicArray(positions, sample_rate_hz=2000, block_size=200, seed=42),
            void_probe=SimVoidProbe(seed=42),
            phone_scanner=SimPassivePhoneScanner(seed=42),
            sensor_positions=positions,
        )

    def test_full_survivor_detection_and_fire_rejection(self) -> None:
        cfg = load_config(Path(__file__).resolve().parent.parent / "config.yaml")
        self.assertEqual(cfg["system"]["sample_rate_hz"], 2000)

        engine = self._make_engine()
        assert isinstance(engine.seismic, SimSeismicArray)

        # NLMS adaptasyonu (jeneratör gürültüsü açık)
        for _ in range(15):
            engine.step()

        # Ritmik insan vuruşu + baygın boşluk probu + yakın telefon -> KRITIK CANLI BULGUSU
        engine.seismic.trigger_human_knock_sequence(x_m=3.3, y_m=0.7, knocks=3, interval_s=0.55)
        engine.void_probe.set_scenario("UNCONSCIOUS_VOID")
        engine.phone_scanner.survivor_phone_active = True
        snap = None
        for _ in range(28):
            snap = engine.step()
        assert snap is not None
        self.assertGreaterEqual(snap.priority_score, 70)
        self.assertEqual(snap.priority_level, "KRITIK CANLI BULGUSU")
        self.assertGreater(snap.nlms_reduction_db, 6.0)

        # Web UI serileştirme ve HTML doğrulama
        payload = serialize_snapshot(snap)
        self.assertIn("thermal_grid", payload["void_probe"])
        self.assertIn("mapCanvas", render_sar_html())

        # Yangın senaryosu: yüksek ısı + CO2 insan alarmı yerine TEHLIKE uyarısı üretmeli
        engine_fire = self._make_engine()
        engine_fire.void_probe.set_scenario("FIRE_HAZARD")
        fire_snap = None
        for _ in range(25):
            fire_snap = engine_fire.step()
        assert fire_snap is not None
        self.assertIsNotNone(fire_snap.hazard_warning)
        self.assertFalse(fire_snap.void_probe.co2_alert)
        self.assertFalse(fire_snap.void_probe.thermal.human_candidate)
        self.assertEqual(fire_snap.priority_level, "TEHLIKE (YANGIN/ISI)")


if __name__ == "__main__":
    unittest.main()
