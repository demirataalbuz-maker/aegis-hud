#!/usr/bin/env python3
"""AegisSAR ana çalıştırıcı: canlı saha paneli, WAV kayıt/oynatma ve başsız doğrulama."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any, Dict, List, Tuple

from core.config_loader import load_config
from core.rescue_fusion import RescueFusionEngine
from sensors.passive_phone import SimPassivePhoneScanner
from sensors.seismic import (
    BaseSeismicSource,
    LiveSoundDeviceSeismicArray,
    SimSeismicArray,
    WavSeismicRecorder,
    WavSeismicReplayer,
)
from sensors.void_probe import SimVoidProbe


def build_engine(
    config: Dict[str, Any],
    mode_override: str | None = None,
    record_wav: str | None = None,
    replay_wav: str | None = None,
) -> RescueFusionEngine:
    sys_cfg = config.get("system", {})
    s_cfg = config.get("seismic", {})
    v_cfg = config.get("void_probe", {})
    rf_cfg = config.get("passive_rf", {})

    mode = mode_override or str(sys_cfg.get("mode", "sim"))
    fs = int(sys_cfg.get("sample_rate_hz", 2000))
    block_size = int(sys_cfg.get("block_size", 200))

    positions: List[Tuple[float, float]] = [
        (float(s_cfg.get("s1_x_m", 0.0)), float(s_cfg.get("s1_y_m", 0.0))),
        (float(s_cfg.get("s2_x_m", 4.0)), float(s_cfg.get("s2_y_m", 0.0))),
        (float(s_cfg.get("s3_x_m", 4.0)), float(s_cfg.get("s3_y_m", 4.0))),
        (float(s_cfg.get("s4_x_m", 0.0)), float(s_cfg.get("s4_y_m", 4.0))),
    ]

    seismic: BaseSeismicSource
    if replay_wav:
        replayer = WavSeismicReplayer(replay_wav, block_size=block_size, loop=True)
        fs = replayer.fs
        seismic = replayer
    elif mode == "hardware":
        live = LiveSoundDeviceSeismicArray(sample_rate_hz=fs, block_size=block_size)
        fs = live.fs
        seismic = live
    else:
        seismic = SimSeismicArray(positions, sample_rate_hz=fs, block_size=block_size)

    if record_wav:
        seismic = WavSeismicRecorder(seismic, record_wav, sample_rate_hz=fs)

    void_probe = SimVoidProbe(
        ambient_co2_ppm=float(v_cfg.get("co2_ambient_ppm", 420.0)),
        co2_delta_alert_ppm=float(v_cfg.get("co2_delta_alert_ppm", 250.0)),
        human_min_c=float(v_cfg.get("thermal_human_min_c", 30.0)),
        human_max_c=float(v_cfg.get("thermal_human_max_c", 39.5)),
        fire_min_c=float(v_cfg.get("thermal_fire_min_c", 43.0)),
        min_blob_pixels=int(v_cfg.get("thermal_min_pixels", 4)),
    )
    phone_scanner = SimPassivePhoneScanner(
        rssi_threshold_dbm=float(rf_cfg.get("rssi_threshold_dbm", -55.0))
    )

    return RescueFusionEngine(
        seismic_source=seismic,
        void_probe=void_probe,
        phone_scanner=phone_scanner,
        sensor_positions=positions,
        sample_rate_hz=fs,
        bp_low_hz=float(s_cfg.get("bandpass_low_hz", 30.0)),
        bp_high_hz=float(s_cfg.get("bandpass_high_hz", 380.0)),
        nlms_taps=int(s_cfg.get("nlms_taps", 16)),
        nlms_mu=float(s_cfg.get("nlms_mu", 0.22)),
        sta_lta_trigger=float(s_cfg.get("sta_lta_trigger", 3.4)),
        rhythm_min_knocks=int(s_cfg.get("rhythm_min_knocks", 3)),
        rhythm_min_interval_s=float(s_cfg.get("rhythm_min_interval_s", 0.22)),
        rhythm_max_interval_s=float(s_cfg.get("rhythm_max_interval_s", 1.80)),
        rhythm_max_cv=float(s_cfg.get("rhythm_max_cv", 0.38)),
    )


def run_headless_verification(engine: RescueFusionEngine) -> int:
    """3 katmanın tamamını (NLMS + Ritmik Vuruş + Boşluk Probu + Pasif Telefon) uçtan uca doğrula."""
    sim_s = engine.seismic if isinstance(engine.seismic, SimSeismicArray) else None

    # 1) İlk 15 blok: NLMS'nin dış jeneratör gürültüsüne adapte olmasını sağla
    for _ in range(15):
        engine.step()

    # 2) S2 yakınından 3'lü ritmik insan vuruşu + baygın kazazede boşluk probu + yakın telefon
    if sim_s is not None:
        sim_s.trigger_human_knock_sequence(x_m=3.3, y_m=0.7, knocks=3, interval_s=0.55)
    engine.void_probe.set_scenario("UNCONSCIOUS_VOID")
    engine.phone_scanner.survivor_phone_active = True

    snap = None
    for _ in range(30):
        snap = engine.step()
    engine.close()
    assert snap is not None

    print("=== AegisSAR Uctan Uca Dogrulama Ozeti ===")
    print(f"Oncelik Skoru      : {snap.priority_score}/100 ({snap.priority_level})")
    print(f"NLMS Gurultu Iptali: +{snap.nlms_reduction_db:.1f} dB")
    print(f"Sismik Sinif       : {snap.knock.classification} ({snap.knock.recent_knock_count} darbe, aralik={snap.knock.mean_interval_s:.2f}s)")
    print(f"Oncelikli Sektor   : {snap.sector.sector_label} (±{snap.sector.uncertainty_radius_m:.2f}m) | Varis: {' -> '.join(snap.sector.arrival_order)}")
    print(f"Bosluk Probu       : CO2={snap.void_probe.co2_ppm:.0f} ppm (+{snap.void_probe.co2_delta_ppm:.0f}) | Termal={snap.void_probe.thermal.status_label}")
    print(f"Pasif Telefon      : {snap.phone.status_label}")
    print(f"Onerilen Eylem     : {snap.recommended_action}")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="AegisSAR — Enkaz Alti Canli Tespit & Kurtarma Sistemi")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().parent / "config.yaml"),
        help="Yapilandirma dosyasi yolu (varsayilan: config.yaml)",
    )
    parser.add_argument(
        "--mode",
        choices=("sim", "hardware"),
        default=None,
        help="sim (saha simulatoru) veya hardware (5 kanalli USB ses arayuzu)",
    )
    parser.add_argument("--record-wav", default=None, help="5 kanalli sismik veriyi .wav olarak kaydet")
    parser.add_argument("--replay-wav", default=None, help="Kaydedilmis 5 kanalli .wav dosyasini oynat")
    parser.add_argument("--port", type=int, default=8765, help="Web panel portu (varsayilan: 8765)")
    parser.add_argument("--no-browser", action="store_true", help="Tarayiciyi otomatik acma")
    parser.add_argument("--headless-test", action="store_true", help="Penceresiz uctan uca dogrulama calistir")
    args = parser.parse_args(argv)

    config = load_config(args.config)
    engine = build_engine(
        config,
        mode_override=args.mode,
        record_wav=args.record_wav,
        replay_wav=args.replay_wav,
    )
    if args.headless_test:
        return run_headless_verification(engine)

    from ui.sar_web_ui import run_sar_web_ui

    run_sar_web_ui(engine, port=args.port, open_browser=not args.no_browser)
    return 0


if __name__ == "__main__":
    sys.exit(main())
