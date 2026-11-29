"""AegisHUD birim ve uçtan uca entegrasyon testleri (standart unittest)."""

from __future__ import annotations

import math
import unittest
from pathlib import Path

from core.calibration import HUDProjector, head_to_world, world_to_head
from core.config_loader import load_config
from core.fusion import SensorFusionEngine
from core.tracker import MultiTargetTracker
from sensors.base import IMUState
from sensors.imu_bno085 import MockIMUSensor
from sensors.radar_ld2450 import (
    MockRadarSensor,
    build_ld2450_frame,
    decode_ld2450_signed,
    encode_ld2450_signed,
    parse_ld2450_frame,
)
from sensors.rf_rtlsdr import MockRFScanner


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
        self.assertAlmostEqual(targets[1].x_m, 1.10, places=3)
        self.assertAlmostEqual(targets[1].y_m, 3.80, places=3)
        self.assertAlmostEqual(targets[1].speed_mps, -0.12, places=3)


class TestCalibrationAndProjection(unittest.TestCase):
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
        tracks = tracker.step(0.033, [(0.0, 3.0, 0.0, 16.0)])
        p_center = proj.project_track(tracks[0], IMUState(yaw_deg=0.0))
        p_right = proj.project_track(tracks[0], IMUState(yaw_deg=15.0))
        self.assertAlmostEqual(p_center.u_px, 320.0, places=1)
        self.assertLess(p_right.u_px, 320.0)


class TestKalmanTracker(unittest.TestCase):
    def test_rejects_single_frame_multipath_ghost(self) -> None:
        tracker = MultiTargetTracker(min_hits=3, max_misses=5)
        # 1. karede gerçek hedef + 1 karelik hayalet yansıma
        tracker.step(0.033, [(0.2, 2.5, 0.0, 16.0), (-2.0, 4.5, 0.0, None)])
        tracker.step(0.033, [(0.22, 2.51, 0.0, 16.0)])
        tracks = tracker.step(0.033, [(0.24, 2.49, 0.0, 16.0)])
        confirmed = [t for t in tracks if t.confirmed]
        self.assertEqual(len(confirmed), 1)
        self.assertAlmostEqual(confirmed[0].x_world, 0.22, delta=0.15)


class TestRFAndFusionPipeline(unittest.TestCase):
    def test_rf_detects_active_and_nljd_semiconductor_vs_metal(self) -> None:
        rf = MockRFScanner(anomaly_threshold_db=10.0, seed=7)
        aimed_imu = IMUState(yaw_deg=rf.device_bearing_deg)
        alert_active = rf.scan(0.033, aimed_imu)
        self.assertTrue(alert_active.detected)
        self.assertGreaterEqual(alert_active.delta_db, 10.0)

        # Aktif cihazı kapatıp NLJD yarı iletken (2f0) modunu doğrula
        rf.device_enabled = False
        rf.nljd_mode = True
        rf.nljd_is_semiconductor = True
        alert_semi = rf.scan(0.033, aimed_imu)
        self.assertTrue(alert_semi.detected)
        self.assertIn("2f0", alert_semi.source_type)
        assert alert_semi.harmonic_2f_db is not None and alert_semi.harmonic_3f_db is not None
        self.assertGreater(alert_semi.harmonic_2f_db, alert_semi.harmonic_3f_db)

        # Paslı metalde (3f0 > 2f0) yarı iletken alarmı vermemeli
        rf.nljd_is_semiconductor = False
        alert_metal = rf.scan(0.033, aimed_imu)
        self.assertFalse(alert_metal.detected)
        self.assertIn("3f0", alert_metal.source_type)

    def test_end_to_end_fusion_accuracy_under_25cm(self) -> None:
        cfg_path = Path(__file__).resolve().parent.parent / "config.yaml"
        cfg = load_config(cfg_path)
        self.assertEqual(cfg["hud"]["width"], 640)

        radar = MockRadarSensor(fov_h_deg=60.0, noise_std_m=0.05, seed=123)
        imu = MockIMUSensor()
        rf = MockRFScanner(seed=123)
        tracker = MultiTargetTracker(min_hits=3, max_misses=10)
        projector = HUDProjector(width=640, height=480, fov_h_deg=60.0, fov_v_deg=45.0)
        engine = SensorFusionEngine(radar, imu, rf, tracker, projector)

        state = None
        for _ in range(45):
            state = engine.step(1.0 / 30.0)
        assert state is not None
        self.assertEqual(state.lock_state, "LOCKED")
        self.assertGreaterEqual(len(state.projected), 2)

        # Takip edilen hedeflerin gerçek konuma hatası < 0.25m olmalı
        truth = radar.get_ground_truth_world()
        for pt in state.projected:
            min_err = min(
                math.hypot(pt.track.x_world - gx, pt.track.y_world - gy)
                for gx, gy, _gz, _spd, _bpm in truth
            )
            self.assertLess(min_err, 0.25)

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
        self.assertIn("rf_alert", payload)
        self.assertGreaterEqual(len(payload["projected"]), 2)
        html = render_web_hud_html("hud")
        self.assertIn("hudCanvas", html)
        self.assertIn("hud-only", html)


if __name__ == "__main__":
    unittest.main()
