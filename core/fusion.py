"""Sensör füzyonu: Radar + IMU stabilizasyon kilidi + RF/elektronik uyarı birleştirme."""

from __future__ import annotations

import math
from typing import List, Tuple

from sensors.base import (
    BaseIMUSensor,
    BaseRadarSensor,
    BaseRFScanner,
    FusedState,
    ProjectedTarget,
)

from .calibration import HUDProjector, head_to_world
from .tracker import MultiTargetTracker


class SensorFusionEngine:
    """Tüm sensörleri senkronize edip tek göz HUD için birleştirilmiş durum üretir."""

    def __init__(
        self,
        radar: BaseRadarSensor,
        imu: BaseIMUSensor,
        rf_scanner: BaseRFScanner,
        tracker: MultiTargetTracker,
        projector: HUDProjector,
        max_stable_rate_dps: float = 12.0,
        lock_hold_sec: float = 0.8,
    ):
        self.radar = radar
        self.imu = imu
        self.rf_scanner = rf_scanner
        self.tracker = tracker
        self.projector = projector
        self.max_stable_rate_dps = max_stable_rate_dps
        self.lock_hold_sec = max(0.05, lock_hold_sec)

        self._steady_elapsed = lock_hold_sec  # Başlangıçta sabit kabul et
        self._time = 0.0

    def step(self, dt: float) -> FusedState:
        safe_dt = max(0.005, dt)
        self._time += safe_dt

        imu_state = self.imu.read(safe_dt)
        ang_speed = math.hypot(imu_state.yaw_rate_dps, imu_state.pitch_rate_dps)

        if ang_speed > self.max_stable_rate_dps:
            # Kafa hızla dönüyor: yeni gürültülü aday izleri baskıla
            self._steady_elapsed = max(0.0, self._steady_elapsed - safe_dt * 2.5)
        else:
            self._steady_elapsed = min(self.lock_hold_sec, self._steady_elapsed + safe_dt)

        lock_progress = self._steady_elapsed / self.lock_hold_sec
        is_locked = lock_progress >= 0.99
        lock_state = "LOCKED" if is_locked else "STABILIZING"

        measurements = self.radar.read_measurements(safe_dt, imu_state)
        world_measurements: List[Tuple[float, float, float, float | None]] = []
        raw_world_points: List[Tuple[float, float, bool]] = []

        for m in measurements:
            x_w, y_w, z_w = head_to_world(m.x_m, m.y_m, m.z_m, imu_state)
            world_measurements.append((x_w, y_w, z_w, m.breathing_bpm))
            raw_world_points.append((x_w, y_w, m.is_ghost))

        tracks = self.tracker.step(
            safe_dt,
            world_measurements,
            allow_new_tracks=(ang_speed <= self.max_stable_rate_dps * 1.5),
        )

        # Sadece doğrulanmış (hayalet olmayan) hedefleri HUD'a izdüşür
        projected: List[ProjectedTarget] = [
            self.projector.project_track(t, imu_state) for t in tracks if t.confirmed
        ]

        rf_alert = self.rf_scanner.scan(safe_dt, imu_state)

        return FusedState(
            timestamp=self._time,
            imu=imu_state,
            lock_state=lock_state,
            lock_progress=lock_progress,
            raw_world_points=raw_world_points,
            tracks=tracks,
            projected=projected,
            rf_alert=rf_alert,
        )

    def close(self) -> None:
        self.radar.close()
        self.imu.close()
        self.rf_scanner.close()
