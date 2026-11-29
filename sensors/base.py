"""Ortak sensör veri modelleri ve temel arayüzler."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List, Optional, Tuple


@dataclass
class RadarMeasurement:
    """Radar yerel koordinat sistemindeki tek bir ham hedef ölçümü.

    Koordinat eksenleri (radar / kafa çerçevesi):
        +x_m : sağ
        +y_m : ileri (duvar arkası derinlik)
        +z_m : yukarı (göz hizasına göre)
    """

    x_m: float
    y_m: float
    z_m: float = 0.0
    speed_mps: float = 0.0
    signal_strength: float = 1.0
    breathing_bpm: Optional[float] = None
    is_ghost: bool = False


@dataclass
class IMUState:
    """Kask / gözlük yönelim ve açısal hız bilgisi."""

    yaw_deg: float = 0.0         # + sağa, - sola
    pitch_deg: float = 0.0       # + yukarı, - aşağı
    roll_deg: float = 0.0
    yaw_rate_dps: float = 0.0
    pitch_rate_dps: float = 0.0
    timestamp: float = 0.0


@dataclass
class RFAlert:
    """Aktif RF sızıntısı veya kapalı devre (NLJD 2f0/3f0) tarama sonucu."""

    detected: bool = False
    freq_mhz: float = 433.92
    delta_db: float = 0.0
    proximity_pct: float = 0.0
    source_type: str = "TEMIZ"           # TEMIZ | AKTIF RF / ELEKTRONIK | YARI ILETKEN (2f0) | PASLI METAL (3f0)
    bearing_deg: Optional[float] = None  # Dünya çerçevesinde tahmini yön
    harmonic_2f_db: Optional[float] = None
    harmonic_3f_db: Optional[float] = None
    jammer_detected: bool = False
    spectrum_bins: Tuple[float, ...] = field(default_factory=tuple)


@dataclass
class TrackedTarget:
    """Kalman filtresiyle dünya çerçevesinde takip edilen hedef."""

    track_id: int
    x_world: float
    y_world: float
    z_world: float
    vx_world: float
    vy_world: float
    distance_m: float
    hits: int
    misses: int
    confirmed: bool
    state_label: str = "HAREKETLI"
    breathing_bpm: Optional[float] = None


@dataclass
class ProjectedTarget:
    """Tek göz HUD ekranına izdüşürülmüş hedef kutusu."""

    track: TrackedTarget
    u_px: float
    v_px: float
    box_w_px: float
    box_h_px: float
    in_fov: bool
    edge_direction: str = "CENTER"  # LEFT | RIGHT | UP | DOWN | CENTER
    relative_angle_deg: float = 0.0


@dataclass
class FusedState:
    """HUD çiziciye gönderilen birleştirilmiş anlık durum."""

    timestamp: float
    imu: IMUState
    lock_state: str                   # "STABILIZING" | "LOCKED"
    lock_progress: float              # 0.0 .. 1.0
    raw_world_points: List[Tuple[float, float, bool]]
    tracks: List[TrackedTarget]
    projected: List[ProjectedTarget]
    rf_alert: RFAlert
    mount_mode: str = "stationary"


class BaseRadarSensor(ABC):
    @abstractmethod
    def read_measurements(self, dt: float, imu: IMUState) -> List[RadarMeasurement]:
        """Radar yerel ekseninde ham hedef ölçümlerini döndür."""

    def close(self) -> None:
        pass


class BaseIMUSensor(ABC):
    @abstractmethod
    def read(self, dt: float) -> IMUState:
        """Güncel kafa yönelimini döndür."""

    def close(self) -> None:
        pass


class BaseRFScanner(ABC):
    @abstractmethod
    def scan(self, dt: float, imu: IMUState) -> RFAlert:
        """Güncel RF / elektronik bileşen tarama sonucunu döndür."""

    @abstractmethod
    def calibrate_baseline(self) -> None:
        """Mevcut ortamı taban RF gürültüsü olarak kaydet."""

    def close(self) -> None:
        pass
