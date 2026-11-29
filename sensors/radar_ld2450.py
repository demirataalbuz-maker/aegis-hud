"""HLK-LD2450 24 GHz duvar/engel arkası radar sürücüsü + gerçekçi simülatör.

HLK-LD2450 ikili (binary) çerçeve formatı (30 bayt, 256000 baud 8N1):
    Başlık : AA FF 03 00 (4 bayt)
    Hedef 1: 8 bayt (x_mm, y_mm, speed_cms, dist_res_mm — little-endian uint16)
    Hedef 2: 8 bayt
    Hedef 3: 8 bayt
    Bitiş  : 55 CC (2 bayt)

Önemli fiziksel sınırlar:
- HLK-LD2450 sabit montaj (tripod/duvar) için tasarlanmıştır; nefes/kalp atışı ölçmez,
  yalnızca X/Y konumu ve hız verir. Tamamen hareketsiz duran kişiyi zamanla kaybedebilir.
"""

from __future__ import annotations

import math
import random
import struct
from typing import List, Optional, Tuple

from .base import BaseRadarSensor, IMUState, RadarMeasurement

LD2450_HEADER = b"\xAA\xFF\x03\x00"
LD2450_TAIL = b"\x55\xCC"
LD2450_FRAME_SIZE = 30


def decode_ld2450_signed(raw_u16: int) -> int:
    """HLK-LD2450 15-bit işaret-büyüklük değerini tam sayıya çevir."""
    magnitude = raw_u16 & 0x7FFF
    if raw_u16 & 0x8000:
        return magnitude
    return -magnitude


def encode_ld2450_signed(value: int) -> int:
    """Tam sayıyı HLK-LD2450 15-bit işaret-büyüklük formatına kodla (test/sim için)."""
    clamped = max(-0x7FFF, min(0x7FFF, int(round(value))))
    if clamped >= 0:
        return 0x8000 | clamped
    return abs(clamped) & 0x7FFF


def build_ld2450_frame(targets: List[Tuple[int, int, int, int]]) -> bytes:
    """Verilen en fazla 3 hedef (x_mm, y_mm, speed_cms, res_mm) için 30 baytlık çerçeve üret."""
    payload = bytearray(LD2450_HEADER)
    for idx in range(3):
        if idx < len(targets):
            x_mm, y_mm, speed_cms, res_mm = targets[idx]
            payload.extend(
                struct.pack(
                    "<HHHH",
                    encode_ld2450_signed(x_mm),
                    encode_ld2450_signed(y_mm),
                    encode_ld2450_signed(speed_cms),
                    max(0, min(0xFFFF, int(res_mm))),
                )
            )
        else:
            payload.extend(b"\x00" * 8)
    payload.extend(LD2450_TAIL)
    return bytes(payload)


def parse_ld2450_frame(frame: bytes) -> List[RadarMeasurement]:
    """30 baytlık HLK-LD2450 çerçevesini RadarMeasurement listesine ayrıştır."""
    if len(frame) != LD2450_FRAME_SIZE:
        raise ValueError(f"Beklenen çerçeve boyutu {LD2450_FRAME_SIZE}, gelen: {len(frame)}")
    if not frame.startswith(LD2450_HEADER) or not frame.endswith(LD2450_TAIL):
        raise ValueError("Geçersiz HLK-LD2450 çerçeve başlığı veya bitişi")

    measurements: List[RadarMeasurement] = []
    for slot in range(3):
        offset = 4 + slot * 8
        x_raw, y_raw, speed_raw, res_raw = struct.unpack_from("<HHHH", frame, offset)
        if x_raw == 0 and y_raw == 0 and speed_raw == 0 and res_raw == 0:
            continue
        x_m = decode_ld2450_signed(x_raw) / 1000.0
        y_m = decode_ld2450_signed(y_raw) / 1000.0
        speed_mps = decode_ld2450_signed(speed_raw) / 100.0
        if y_m <= 0.05:
            continue
        measurements.append(
            RadarMeasurement(
                x_m=x_m,
                y_m=y_m,
                z_m=0.0,
                speed_mps=speed_mps,
                signal_strength=1.0,
                breathing_bpm=None,
            )
        )
    return measurements


class LD2450RadarSensor(BaseRadarSensor):
    """Gerçek HLK-LD2450 USB-UART radar sürücüsü."""

    def __init__(self, port: str = "/dev/ttyUSB0", baudrate: int = 256000, timeout: float = 0.05):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Gerçek HLK-LD2450 için 'pyserial' gerekli: pip install pyserial"
            ) from exc

        self._serial = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        self._buffer = bytearray()

    def read_measurements(self, dt: float, imu: IMUState) -> List[RadarMeasurement]:
        chunk = self._serial.read(self._serial.in_waiting or LD2450_FRAME_SIZE)
        if chunk:
            self._buffer.extend(chunk)

        latest: List[RadarMeasurement] = []
        while len(self._buffer) >= LD2450_FRAME_SIZE:
            idx = self._buffer.find(LD2450_HEADER)
            if idx == -1:
                self._buffer = self._buffer[-3:]
                break
            if idx > 0:
                del self._buffer[:idx]
            if len(self._buffer) < LD2450_FRAME_SIZE:
                break
            candidate = bytes(self._buffer[:LD2450_FRAME_SIZE])
            if candidate.endswith(LD2450_TAIL):
                latest = parse_ld2450_frame(candidate)
                del self._buffer[:LD2450_FRAME_SIZE]
            else:
                del self._buffer[:2]
        return latest

    def close(self) -> None:
        if getattr(self, "_serial", None) is not None:
            self._serial.close()


class MockRadarSensor(BaseRadarSensor):
    """HLK-LD2450 sınırlarına sadık duvar arkası radar simülatörü.

    - Nefes/nabız uydurmaz (breathing_bpm=None); yalnızca X, Y ve hız döndürür.
    - mount_mode='stationary' (önerilen) iken radar sabit durur ve ölçümler dünya eksenindedir;
      kafa dönse bile duvar paraziti oluşmaz.
    - mount_mode='head_stop_and_scan' iken radar kafayla döner ve hareket sırasında gürültü artar.
    """

    def __init__(
        self,
        fov_h_deg: float = 60.0,
        max_range_m: float = 6.0,
        noise_std_m: float = 0.08,
        mount_mode: str = "stationary",
        seed: Optional[int] = 42,
    ):
        self._rng = random.Random(seed)
        self._half_fov_rad = math.radians(fov_h_deg * 0.85)
        self._max_range_m = max_range_m
        self._noise_std_m = noise_std_m
        self.mount_mode = mount_mode
        self._t = 0.0
        self._pending_ghosts = 0

    def inject_ghost(self, count: int = 1) -> None:
        """Tek karelik multipath paraziti ekle (not: gerçek kalıcı ayna yansımaları farklıdır)."""
        self._pending_ghosts += max(1, count)

    def _world_to_head(self, x_w: float, y_w: float, z_w: float, imu: IMUState) -> Tuple[float, float, float]:
        yaw = math.radians(imu.yaw_deg)
        c, s = math.cos(yaw), math.sin(yaw)
        x_h = c * x_w - s * y_w
        y_h = s * x_w + c * y_w

        pitch = math.radians(imu.pitch_deg)
        cp, sp = math.cos(pitch), math.sin(pitch)
        y_h2 = cp * y_h + sp * z_w
        z_h2 = -sp * y_h + cp * z_w
        return x_h, y_h2, z_h2

    def get_ground_truth_world(self) -> List[Tuple[float, float, float, float]]:
        """Duvar arkasındaki simüle edilen 2 kişi (x, y, z, speed_mps)."""
        # Hedef 1: Kapı/alçıpan arkasında yürüyen kişi
        x1 = 0.95 * math.sin(self._t * 0.65)
        y1 = 2.75 + 0.35 * math.cos(self._t * 0.45)
        vx1 = 0.95 * 0.65 * math.cos(self._t * 0.65)
        vy1 = -0.35 * 0.45 * math.sin(self._t * 0.45)
        spd1 = math.hypot(vx1, vy1)

        # Hedef 2: Hafif kıpırdayan / yavaş yürüyen ikinci kişi (LD2450 hareketsizi kaybedebilir)
        x2 = -1.05 + 0.22 * math.sin(self._t * 0.5)
        y2 = 3.75 + 0.12 * math.cos(self._t * 0.35)
        vx2 = 0.22 * 0.5 * math.cos(self._t * 0.5)
        vy2 = -0.12 * 0.35 * math.sin(self._t * 0.35)
        spd2 = math.hypot(vx2, vy2)
        return [
            (x1, y1, 0.05, spd1),
            (x2, y2, -0.05, spd2),
        ]

    def read_measurements(self, dt: float, imu: IMUState) -> List[RadarMeasurement]:
        self._t += max(0.001, dt)
        measurements: List[RadarMeasurement] = []

        for x_w, y_w, z_w, speed in self.get_ground_truth_world():
            if self.mount_mode == "stationary":
                x_m, y_m, z_m = x_w, y_w, z_w
                sigma = self._noise_std_m
            else:
                x_m, y_m, z_m = self._world_to_head(x_w, y_w, z_w, imu)
                motion_penalty = 1.0 + min(3.0, abs(imu.yaw_rate_dps) / 18.0)
                sigma = self._noise_std_m * motion_penalty

            if y_m <= 0.4 or y_m > self._max_range_m:
                continue
            angle = math.atan2(x_m, y_m)
            if abs(angle) > self._half_fov_rad:
                continue

            measurements.append(
                RadarMeasurement(
                    x_m=x_m + self._rng.gauss(0.0, sigma),
                    y_m=max(0.4, y_m + self._rng.gauss(0.0, sigma)),
                    z_m=z_m + self._rng.gauss(0.0, 0.02),
                    speed_mps=speed,
                    signal_strength=max(0.35, 1.0 - y_m / (self._max_range_m + 1.5)),
                    breathing_bpm=None,
                    is_ghost=False,
                )
            )

        if self._pending_ghosts > 0 or self._rng.random() < 0.04:
            if self._pending_ghosts > 0:
                self._pending_ghosts -= 1
            gx = self._rng.uniform(-1.6, 1.6)
            gy = self._rng.uniform(1.6, 4.8)
            measurements.append(
                RadarMeasurement(
                    x_m=gx,
                    y_m=gy,
                    z_m=0.0,
                    speed_mps=0.0,
                    signal_strength=0.4,
                    breathing_bpm=None,
                    is_ghost=True,
                )
            )

        return measurements
