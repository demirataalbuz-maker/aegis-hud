"""9-eksen IMU (BNO085) sürücüsü ve klavye kontrollü kafa simülatörü.

Önemli düzeltmeler:
- Enkaz / betonarme demiri yakınında pusula sapmasını önlemek için manyetometresiz
  BNO_REPORT_GAME_ROTATION_VECTOR modu kullanılır.
- Yaw açısı ±180° sınırını geçerken sahte hız sıçramasını önlemek için en kısa açı farkı
  hesaplanır (wrap-around koruması).
"""

from __future__ import annotations

import math
import time

from .base import BaseIMUSensor, IMUState


def shortest_angle_diff_deg(current_deg: float, previous_deg: float) -> float:
    """±180° geçişinde sıçrama yapmayan en kısa açı farkını (-180..+180) döndür."""
    return ((current_deg - previous_deg + 180.0) % 360.0) - 180.0


class BNO085IMUSensor(BaseIMUSensor):
    """Raspberry Pi I2C üzerinden gerçek BNO085 (Game Rotation Vector) sürücüsü."""

    def __init__(self) -> None:
        try:
            import board  # type: ignore
            import busio  # type: ignore
            from adafruit_bno08x import BNO_REPORT_GAME_ROTATION_VECTOR  # type: ignore
            from adafruit_bno08x.i2c import BNO08X_I2C  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Gerçek BNO085 için 'adafruit-circuitpython-bno08x' gerekli."
            ) from exc

        i2c = busio.I2C(board.SCL, board.SDA, frequency=400_000)
        self._bno = BNO08X_I2C(i2c)
        # Demir/enkaz ortamında manyetometre bozulmasını önlemek için Game Rotation Vector
        self._bno.enable_feature(BNO_REPORT_GAME_ROTATION_VECTOR)
        self._prev_yaw: float | None = None
        self._prev_pitch: float | None = None

    def read(self, dt: float) -> IMUState:
        qi, qj, qk, qr = self._bno.game_quaternion
        siny_cosp = 2.0 * (qr * qk + qi * qj)
        cosy_cosp = 1.0 - 2.0 * (qj * qj + qk * qk)
        yaw_deg = math.degrees(math.atan2(siny_cosp, cosy_cosp))

        sinp = max(-1.0, min(1.0, 2.0 * (qr * qj - qk * qi)))
        pitch_deg = math.degrees(math.asin(sinp))

        sinr_cosp = 2.0 * (qr * qi + qj * qk)
        cosr_cosp = 1.0 - 2.0 * (qi * qi + qj * qj)
        roll_deg = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        safe_dt = max(1e-3, dt)
        if self._prev_yaw is None or self._prev_pitch is None:
            yaw_rate = 0.0
            pitch_rate = 0.0
        else:
            yaw_rate = shortest_angle_diff_deg(yaw_deg, self._prev_yaw) / safe_dt
            pitch_rate = shortest_angle_diff_deg(pitch_deg, self._prev_pitch) / safe_dt

        self._prev_yaw = yaw_deg
        self._prev_pitch = pitch_deg

        return IMUState(
            yaw_deg=yaw_deg,
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            yaw_rate_dps=yaw_rate,
            pitch_rate_dps=pitch_rate,
            timestamp=time.monotonic(),
        )


class MockIMUSensor(BaseIMUSensor):
    """Klavyeden (A/D/W/S) kafa çevirme hareketini yumuşak şekilde simüle eder."""

    def __init__(self, initial_yaw_deg: float = 0.0, initial_pitch_deg: float = 0.0):
        self.yaw_deg = initial_yaw_deg
        self.pitch_deg = initial_pitch_deg
        self._target_yaw_deg = initial_yaw_deg
        self._target_pitch_deg = initial_pitch_deg
        self._prev_yaw = initial_yaw_deg
        self._prev_pitch = initial_pitch_deg
        self._t = 0.0

    def nudge(self, delta_yaw_deg: float = 0.0, delta_pitch_deg: float = 0.0) -> None:
        self._target_yaw_deg = max(-60.0, min(60.0, self._target_yaw_deg + delta_yaw_deg))
        self._target_pitch_deg = max(-30.0, min(30.0, self._target_pitch_deg + delta_pitch_deg))

    def recenter(self) -> None:
        self._target_yaw_deg = 0.0
        self._target_pitch_deg = 0.0

    def read(self, dt: float) -> IMUState:
        safe_dt = max(1e-3, dt)
        self._t += safe_dt

        alpha = min(1.0, safe_dt * 8.0)
        self.yaw_deg += shortest_angle_diff_deg(self._target_yaw_deg, self.yaw_deg) * alpha
        self.pitch_deg += shortest_angle_diff_deg(self._target_pitch_deg, self.pitch_deg) * alpha

        yaw_rate = shortest_angle_diff_deg(self.yaw_deg, self._prev_yaw) / safe_dt
        pitch_rate = shortest_angle_diff_deg(self.pitch_deg, self._prev_pitch) / safe_dt
        self._prev_yaw = self.yaw_deg
        self._prev_pitch = self.pitch_deg

        return IMUState(
            yaw_deg=self.yaw_deg,
            pitch_deg=self.pitch_deg,
            roll_deg=0.0,
            yaw_rate_dps=yaw_rate,
            pitch_rate_dps=pitch_rate,
            timestamp=self._t,
        )
