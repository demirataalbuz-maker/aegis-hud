#!/usr/bin/env python3
"""AegisHUD ana çalıştırıcı: simülatör, gerçek donanım, Tek Göz HUD, Webcam ve başsız test."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any, Dict

from core.calibration import HUDProjector
from core.config_loader import load_config
from core.fusion import SensorFusionEngine
from core.tracker import MultiTargetTracker
from sensors.imu_bno085 import BNO085IMUSensor, MockIMUSensor
from sensors.radar_ld2450 import LD2450RadarSensor, MockRadarSensor
from sensors.rf_rtlsdr import MockRFScanner, RTLSDRScanner


def build_engine(config: Dict[str, Any], mode_override: str | None = None) -> SensorFusionEngine:
    sys_cfg = config.get("system", {})
    hud_cfg = config.get("hud", {})
    radar_cfg = config.get("radar", {})
    imu_cfg = config.get("imu", {})
    trk_cfg = config.get("tracker", {})
    rf_cfg = config.get("rf_scanner", {})

    mode = mode_override or str(sys_cfg.get("mode", "mock"))

    if mode == "hardware":
        radar = LD2450RadarSensor(
            port=str(radar_cfg.get("port", "/dev/ttyUSB0")),
            baudrate=int(radar_cfg.get("baudrate", 256000)),
        )
        imu = BNO085IMUSensor()
        rf_scanner = RTLSDRScanner(
            center_freq_mhz=float(rf_cfg.get("center_freq_mhz", 433.92)),
            sample_rate_hz=float(rf_cfg.get("sample_rate_hz", 2_048_000)),
            anomaly_threshold_db=float(rf_cfg.get("anomaly_threshold_db", 10.0)),
        )
    else:
        radar = MockRadarSensor(
            fov_h_deg=float(hud_cfg.get("fov_h_deg", 60.0)),
            max_range_m=float(radar_cfg.get("max_range_m", 6.0)),
        )
        imu = MockIMUSensor()
        rf_scanner = MockRFScanner(
            center_freq_mhz=float(rf_cfg.get("center_freq_mhz", 433.92)),
            anomaly_threshold_db=float(rf_cfg.get("anomaly_threshold_db", 10.0)),
        )
        rf_scanner.nljd_mode = bool(rf_cfg.get("nljd_enabled", False))

    tracker = MultiTargetTracker(
        gate_distance_m=float(trk_cfg.get("gate_distance_m", 0.9)),
        min_hits=int(trk_cfg.get("min_hits", 3)),
        max_misses=int(trk_cfg.get("max_misses", 10)),
        process_noise=float(trk_cfg.get("process_noise", 0.35)),
        measurement_noise=float(trk_cfg.get("measurement_noise", 0.18)),
    )
    projector = HUDProjector(
        width=int(hud_cfg.get("width", 640)),
        height=int(hud_cfg.get("height", 480)),
        fov_h_deg=float(hud_cfg.get("fov_h_deg", 60.0)),
        fov_v_deg=float(hud_cfg.get("fov_v_deg", 45.0)),
    )
    return SensorFusionEngine(
        radar=radar,
        imu=imu,
        rf_scanner=rf_scanner,
        tracker=tracker,
        projector=projector,
        max_stable_rate_dps=float(imu_cfg.get("max_stable_rate_dps", 12.0)),
        lock_hold_sec=float(imu_cfg.get("lock_hold_sec", 0.8)),
    )


def run_headless_demo(engine: SensorFusionEngine, frames: int = 90) -> int:
    """GUI açmadan tüm sensör füzyonu, hayalet eleme ve RF/NLJD akışını doğrula."""
    dt = 1.0 / 30.0
    last_state = None
    for idx in range(frames):
        if idx == 20 and isinstance(engine.radar, MockRadarSensor):
            engine.radar.inject_ghost(1)
        if idx == 35 and isinstance(engine.imu, MockIMUSensor):
            engine.imu.nudge(delta_yaw_deg=15.0)
        if idx == 65 and isinstance(engine.rf_scanner, MockRFScanner):
            engine.rf_scanner.nljd_mode = True
        last_state = engine.step(dt)

    engine.close()
    assert last_state is not None
    print("=== AegisHUD Headless Dogrulama Ozeti ===")
    print(f"Kare sayisi        : {frames}")
    print(f"Kafa Yonu (IMU)    : yaw={last_state.imu.yaw_deg:+.1f} deg | kilit={last_state.lock_state}")
    print(f"Onayli Canli Sayisi: {len(last_state.projected)}")
    for pt in last_state.projected:
        t = pt.track
        print(
            f"  - CANLI #{t.track_id}: mesafe={t.distance_m:.2f}m | durum={t.state_label} | "
            f"HUD=({pt.u_px:.0f}, {pt.v_px:.0f}) in_fov={pt.in_fov}"
        )
    rf = last_state.rf_alert
    print(
        f"RF / Elektronik    : tespit={rf.detected} | tip={rf.source_type} | "
        f"+{rf.delta_db:.1f} dB | yakinlik=%{rf.proximity_pct:.0f}"
    )
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="AegisHUD — Duvar Arkasi Canli & Elektronik HUD")
    parser.add_argument(
        "--config",
        default=str(Path(__file__).resolve().parent / "config.yaml"),
        help="Yapilandirma dosyasi yolu (varsayilan: config.yaml)",
    )
    parser.add_argument(
        "--mode",
        choices=("mock", "hardware"),
        default=None,
        help="mock (simulator) veya hardware (gercek HLK-LD2450 + RTL-SDR + BNO085)",
    )
    parser.add_argument(
        "--view",
        choices=("debug", "hud", "webcam"),
        default=None,
        help="debug (cift panel), hud (tam siyah tek goz), webcam (OpenCV AR)",
    )
    parser.add_argument(
        "--backend",
        choices=("auto", "web", "tk"),
        default="auto",
        help="Arayuz motoru: auto (varsayilan), web (HTML5 Canvas), tk (Tkinter)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8765,
        help="Web HUD port numarasi (varsayilan: 8765)",
    )
    parser.add_argument(
        "--no-browser",
        action="store_true",
        help="Web HUD acilirken tarayiciyi otomatik acma",
    )
    parser.add_argument(
        "--headless-test",
        action="store_true",
        help="Pencere acmadan 90 karelik uctan uca dogrulama calistir",
    )
    args = parser.parse_args(argv)

    config = load_config(args.config)
    engine = build_engine(config, mode_override=args.mode)

    if args.headless_test:
        return run_headless_demo(engine)

    view = args.view or str(config.get("system", {}).get("default_view", "debug"))
    if view == "webcam":
        from ui.desktop_debug import run_webcam_overlay

        run_webcam_overlay(engine, config)
        return 0

    use_tk = False
    if args.backend in ("auto", "tk"):
        try:
            import _tkinter  # noqa: F401

            use_tk = True
        except ImportError:
            if args.backend == "tk":
                raise RuntimeError("Bu Python kurulumunda Tkinter (_tkinter) yok. '--backend web' kullanin.")
            use_tk = False

    if use_tk:
        from ui.hud_renderer import AegisHUDApp

        app = AegisHUDApp(engine, config, initial_view=view)
        app.run()
        return 0

    from ui.web_hud import run_web_hud

    run_web_hud(engine, config, initial_view=view, port=args.port, open_browser=not args.no_browser)
    return 0


if __name__ == "__main__":
    sys.exit(main())
