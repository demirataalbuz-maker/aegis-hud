"""AegisHUD birim ve uçtan uca entegrasyon testleri (standart unittest).

Not: Simülatör testleri yalnızca algoritma/protokol doğruluğunu ölçer; gerçek fiziksel
duvar doğrulaması '--record' / '--replay' ile toplanan gerçek LD2450 kayıtlarıyla yapılmalıdır.
"""

from __future__ import annotations

import math
import tempfile
import unittest
from pathlib import Path

from core.calibration import HUDProjector, head_to_world, world_to_head
from core.config_loader import load_config
from core.fusion import SensorFusionEngine
from core.tracker import MultiTargetTracker
from sensors.base import IMUState
from sensors.imu_bno085 import MockIMUSensor, shortest_angle_diff_deg
from sensors.radar_ld2410 import build_ld2410_normal_frame, parse_ld2410_normal_frame
from sensors.radar_ld2450 import (
    MockRadarSensor,
    build_ld2450_frame,
    decode_ld2450_signed,
    encode_ld2450_signed,
    parse_ld2450_frame,
)
from sensors.radar_replay import RecordingRadarWrapper, ReplayRadarSensor
from sensors.rf_esp32_passive import Passive24GHzFilter, Passive24GHzPacket, parse_esp32_json_line
from sensors.rf_rtlsdr import MockRFScanner, downsample_spectrum_peak


class TestLD2450Protocol(unittest.TestCase):
    def test_signed_roundtrip_positive_and_negative(self) -> None:
        for val in (-2500, -350, 0, 420, 4800):
            encoded = encode_ld2450_signed(val)
            self.assertEqual(decode_ld2450_signed(encoded), val)

    def test_frame_build_and_parse_multi_target(self) -> None:
        frame = build_ld2450_frame([
            (-650, 2400, 45, 360),
            (1100, 3800, -12, 360),
        ])
        self.assertEqual(len(frame), 30)
        targets = parse_ld2450_frame(frame)
        self.assertEqual(len(targets), 2)
        self.assertAlmostEqual(targets[0].x_m, -0.65, places=3)
        self.assertAlmostEqual(targets[0].y_m, 2.40, places=3)
        self.assertAlmostEqual(targets[0].speed_mps, 0.45, places=3)
        self.assertIsNone(targets[0].breathing_bpm)
        self.assertAlmostEqual(targets[1].x_m, 1.10, places=3)
        self.assertAlmostEqual(targets[1].y_m, 3.80, places=3)
        self.assertAlmostEqual(targets[1].speed_mps, -0.12, places=3)


class TestIMUAndCalibration(unittest.TestCase):
    def test_imu_wrap_around_shortest_angle_diff(self) -> None:
        # +179° -> -179° geçişi -358° değil +2° olmalıdır
        self.assertAlmostEqual(shortest_angle_diff_deg(-179.0, 179.0), 2.0, places=5)
        self.assertAlmostEqual(shortest_angle_diff_deg(179.0, -179.0), -2.0, places=5)
        self.assertAlmostEqual(shortest_angle_diff_deg(10.0, -10.0), 20.0, places=5)

    def test_head_world_roundtrip(self) -> None:
        imu = IMUState(yaw_deg=22.5, pitch_deg=-8.0)
        xw, yw, zw = head_to_world(0.75, 3.1, 0.2, imu)
        xh, yh, zh = world_to_head(xw, yw, zw, imu)
        self.assertAlmostEqual(xh, 0.75, places=6)
        self.assertAlmostEqual(yh, 3.1, places=6)
        self.assertAlmostEqual(zh, 0.2, places=6)

    def test_turn_right_moves_target_left_on_hud(self) -> None:
        proj = HUDProjector(width=640, height=480, fov_h_deg=60.0, fov_v_deg=45.0)
        tracker = MultiTargetTracker(min_hits=1)
        tracks = tracker.step(0.033, [(0.0, 3.0, 0.0, None)])
        p_center = proj.project_track(tracks[0], IMUState(yaw_deg=0.0))
        p_right = proj.project_track(tracks[0], IMUState(yaw_deg=15.0))
        self.assertAlmostEqual(p_center.u_px, 320.0, places=1)
        self.assertLess(p_right.u_px, 320.0)


class TestKalmanTracker(unittest.TestCase):
    def test_rejects_single_frame_multipath_ghost(self) -> None:
        tracker = MultiTargetTracker(min_hits=3, max_misses=5)
        tracker.step(0.033, [(0.2, 2.5, 0.0, None), (-2.0, 4.5, 0.0, None)])
        tracker.step(0.033, [(0.22, 2.51, 0.0, None)])
        tracks = tracker.step(0.033, [(0.24, 2.49, 0.0, None)])
        confirmed = [t for t in tracks if t.confirmed]
        self.assertEqual(len(confirmed), 1)
        self.assertAlmostEqual(confirmed[0].x_world, 0.22, delta=0.15)
        self.assertNotIn("NEFES", confirmed[0].state_label)


class TestRFScanner(unittest.TestCase):
    def test_peak_downsample_preserves_narrowband_signal(self) -> None:
        # 512 FFT noktası içinde sadece 2 noktada +22 dB dar bantlı verici sinyali
        fft_power = [0.0] * 1024
        fft_power[300] = 22.0
        fft_power[301] = 21.5
        peaks = downsample_spectrum_peak(fft_power, num_bins=4)
        self.assertEqual(len(peaks), 4)
        self.assertAlmostEqual(peaks[1], 22.0, places=3)
        self.assertAlmostEqual(peaks[0], 0.0, places=3)

    def test_omni_antenna_does_not_fabricate_bearing(self) -> None:
        rf = MockRFScanner(directional_antenna=False, anomaly_threshold_db=10.0, seed=7)
        alert = rf.scan(0.033, IMUState(yaw_deg=-35.0))
        self.assertTrue(alert.detected)
        self.assertIsNone(alert.bearing_deg)
        self.assertIn("YONSUZ", alert.source_type)

    def test_nljd_sim_distinguishes_semiconductor_from_rusty_metal(self) -> None:
        rf = MockRFScanner(directional_antenna=True, anomaly_threshold_db=10.0, seed=7)
        aimed_imu = IMUState(yaw_deg=rf.device_bearing_deg)
        rf.device_enabled = False
        rf.nljd_mode = True
        rf.nljd_is_semiconductor = True
        alert_semi = rf.scan(0.033, aimed_imu)
        self.assertTrue(alert_semi.detected)
        self.assertIn("2f0", alert_semi.source_type)
        assert alert_semi.harmonic_2f_db is not None and alert_semi.harmonic_3f_db is not None
        self.assertGreater(alert_semi.harmonic_2f_db, alert_semi.harmonic_3f_db)

        rf.nljd_is_semiconductor = False
        alert_metal = rf.scan(0.033, aimed_imu)
        self.assertFalse(alert_metal.detected)
        self.assertIn("3f0", alert_metal.source_type)


class TestFusionAndReplay(unittest.TestCase):
    def test_stationary_mount_keeps_lock_and_no_fake_breathing(self) -> None:
        cfg_path = Path(__file__).resolve().parent.parent / "config.yaml"
        cfg = load_config(cfg_path)
        self.assertEqual(cfg["system"]["mount_mode"], "stationary")
        self.assertEqual(cfg["rf_scanner"]["gain_db"], 28.0)

        radar = MockRadarSensor(fov_h_deg=60.0, noise_std_m=0.05, mount_mode="stationary", seed=123)
        imu = MockIMUSensor()
        rf = MockRFScanner(directional_antenna=False, seed=123)
        tracker = MultiTargetTracker(min_hits=3, max_misses=10)
        projector = HUDProjector(width=640, height=480, fov_h_deg=60.0, fov_v_deg=45.0)
        engine = SensorFusionEngine(radar, imu, rf, tracker, projector, mount_mode="stationary")

        state = None
        for idx in range(45):
            if idx == 20:
                imu.nudge(delta_yaw_deg=18.0)
            state = engine.step(1.0 / 30.0)
        assert state is not None
        self.assertEqual(state.lock_state, "LOCKED")
        self.assertGreaterEqual(len(state.projected), 2)

        truth = radar.get_ground_truth_world()
        for pt in state.projected:
            self.assertIsNone(pt.track.breathing_bpm)
            self.assertNotIn("NEFES", pt.track.state_label)
            min_err = min(
                math.hypot(pt.track.x_world - gx, pt.track.y_world - gy)
                for gx, gy, _gz, _spd in truth
            )
            self.assertLess(min_err, 0.25)

    def test_record_and_replay_jsonl_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory() as tmpdir:
            log_path = Path(tmpdir) / "door_test.jsonl"
            src = MockRadarSensor(mount_mode="stationary", seed=11)
            recorder = RecordingRadarWrapper(src, log_path)
            imu = IMUState()
            recorded_frames = [recorder.read_measurements(0.033, imu) for _ in range(10)]
            recorder.close()

            replayer = ReplayRadarSensor(log_path, loop=False)
            self.assertEqual(replayer.frame_count, 10)
            for orig in recorded_frames:
                replayed = replayer.read_measurements(0.033, imu)
                self.assertEqual(len(replayed), len(orig))
                for m1, m2 in zip(orig, replayed):
                    self.assertAlmostEqual(m1.x_m, m2.x_m, places=3)
                    self.assertAlmostEqual(m1.y_m, m2.y_m, places=3)

    def test_web_hud_serialization_and_html(self) -> None:
        from ui.web_hud import render_web_hud_html, serialize_state

        cfg = load_config(Path(__file__).resolve().parent.parent / "config.yaml")
        engine = SensorFusionEngine(
            MockRadarSensor(seed=5),
            MockIMUSensor(),
            MockRFScanner(seed=5),
            MultiTargetTracker(min_hits=2),
            HUDProjector(),
        )
        for _ in range(5):
            state = engine.step(1.0 / 30.0)
        payload = serialize_state(state, cfg)
        self.assertIn("projected", payload)
        self.assertEqual(payload["mount_mode"], "stationary")
        html = render_web_hud_html("hud")
        self.assertIn("hudCanvas", html)
        self.assertIn("camVideo", html)


class TestDualRadarAndPassive24GHz(unittest.TestCase):
    def test_ld2410_frame_build_and_parse(self) -> None:
        frame = build_ld2410_normal_frame(
            target_state=2,
            moving_cm=0,
            moving_energy=0,
            stationary_cm=285,
            stationary_energy=76,
            detection_cm=285,
        )
        self.assertEqual(len(frame), 23)
        reading = parse_ld2410_normal_frame(frame)
        self.assertTrue(reading.has_stationary_presence)
        self.assertAlmostEqual(reading.stationary_distance_m, 2.85, places=2)
        self.assertEqual(reading.stationary_energy, 76)

    def test_tracker_holds_stationary_person_with_ld2410_presence(self) -> None:
        tracker = MultiTargetTracker(min_hits=3, max_misses=2)
        # 3 karede LD2450 ile kişiyi onayla (~3.0m)
        for _ in range(3):
            tracker.step(0.033, [(0.0, 3.0, 0.0, None)])

        # Kişi tamamen durdu -> LD2450 6 kare boyunca boş dönüyor ama LD2410C 3.05m'de statik varlık görüyor
        tracks = []
        for _ in range(6):
            tracks = tracker.step(0.033, [], static_presence_range_m=3.05)
        self.assertEqual(len(tracks), 1)
        self.assertEqual(tracks[0].state_label, "SABIT VARLIK (LD2410)")

        # LD2410C de boş döndüğünde iz normal şekilde silinmeli
        for _ in range(4):
            tracks = tracker.step(0.033, [], static_presence_range_m=None)
        self.assertEqual(len(tracks), 0)

    def test_esp32_passive_24ghz_filters_ambient_routers(self) -> None:
        pkt_neighbor = parse_esp32_json_line('{"mac":"AA:BB:CC:00:00:01","proto":"WIFI","ch":6,"rssi":-45}')
        pkt_far = parse_esp32_json_line('{"mac":"AA:BB:CC:00:00:02","proto":"BLE","ch":37,"rssi":-78}')
        pkt_close = parse_esp32_json_line('{"mac":"AA:BB:CC:00:00:03","proto":"BLE","ch":38,"rssi":-49}')
        assert pkt_neighbor and pkt_far and pkt_close

        flt = Passive24GHzFilter(rssi_threshold_dbm=-55.0)
        flt.calibrate_ambient([pkt_neighbor])

        # Sadece komşu modem + uzak cihaz varken alarm vermemeli
        clean = flt.evaluate([pkt_neighbor, pkt_far])
        self.assertFalse(clean.detected)

        # Yakında (-49 dBm) yeni bir 2.4 GHz BLE cihazı belirince yönsüz uyarı vermeli
        alert = flt.evaluate([pkt_neighbor, pkt_far, pkt_close])
        self.assertTrue(alert.detected)
        self.assertEqual(alert.new_close_devices, 1)
        self.assertIn("YONSUZ", alert.source_label)


if __name__ == "__main__":
    unittest.main()
