"""HLK-LD2410 / LD2410C 24 GHz statik insan varlığı (mesafe + enerji) sürücüsü.

HLK-LD2450 yürüyen insanın X-Y konumunu verir ama tamamen hareketsiz duran kişiyi
zamanla kaybedebilir. LD2410C yön vermez fakat hareketsiz (mikro hareket / nefes kaynaklı)
insan varlığını mesafe bazında tutmada çok daha başarılıdır.

Normal raporlama çerçevesi (Hi-Link LD2410 veri sayfası, 23 bayt, 256000 baud):
    Başlık      : F4 F3 F2 F1 (4 bayt)
    Uzunluk     : uint16 LE (normal modda 0x000D = 13 bayt)
    Veri tipi   : 0x02 (normal)
    İç başlık   : 0xAA
    Hedef durumu: 0x00 yok | 0x01 hareketli | 0x02 sabit | 0x03 ikisi
    Harek. mes. : uint16 LE (cm)
    Harek. enj. : uint8 (0..100)
    Sabit mes.  : uint16 LE (cm)
    Sabit enj.  : uint8 (0..100)
    Alg. mesafe : uint16 LE (cm)
    İç bitiş    : 0x55 0x00
    Çerçeve son : F8 F7 F6 F5 (4 bayt)

Not: İki 24 GHz radar (LD2450 + LD2410C) aynı dar kutuda çok yakın yerleştirilirse
karşılıklı girişim (mutual interference) oluşturabilir; en az ~15-20 cm ayrım ve saha
doğrulaması gerektirir (alternatif: 60 GHz ayrı bant).
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Optional

LD2410_HEADER = b"\xF4\xF3\xF2\xF1"
LD2410_TAIL = b"\xF8\xF7\xF6\xF5"
LD2410_NORMAL_FRAME_SIZE = 23


@dataclass
class LD2410Reading:
    """HLK-LD2410 tek karelik hareketli + statik varlık okuması."""

    target_state: int                 # 0: yok, 1: hareketli, 2: sabit, 3: ikisi
    moving_distance_m: float
    moving_energy: int
    stationary_distance_m: float
    stationary_energy: int
    detection_distance_m: float

    @property
    def has_stationary_presence(self) -> bool:
        return self.target_state in (2, 3) and self.stationary_distance_m > 0.1

    @property
    def presence_range_m(self) -> Optional[float]:
        if self.has_stationary_presence:
            return self.stationary_distance_m
        if self.target_state in (1, 3) and self.moving_distance_m > 0.1:
            return self.moving_distance_m
        return None


def build_ld2410_normal_frame(
    target_state: int,
    moving_cm: int,
    moving_energy: int,
    stationary_cm: int,
    stationary_energy: int,
    detection_cm: int,
) -> bytes:
    """Testler için 23 baytlık geçerli HLK-LD2410 normal raporlama çerçevesi üret."""
    body = struct.pack(
        "<BBBHBHBHBB",
        0x02,
        0xAA,
        target_state & 0xFF,
        max(0, min(0xFFFF, int(moving_cm))),
        max(0, min(100, int(moving_energy))),
        max(0, min(0xFFFF, int(stationary_cm))),
        max(0, min(100, int(stationary_energy))),
        max(0, min(0xFFFF, int(detection_cm))),
        0x55,
        0x00,
    )
    return LD2410_HEADER + struct.pack("<H", len(body)) + body + LD2410_TAIL


def parse_ld2410_normal_frame(frame: bytes) -> LD2410Reading:
    """23 baytlık HLK-LD2410 normal raporlama çerçevesini ayrıştır."""
    if len(frame) != LD2410_NORMAL_FRAME_SIZE:
        raise ValueError(f"Beklenen LD2410 çerçeve boyutu {LD2410_NORMAL_FRAME_SIZE}, gelen: {len(frame)}")
    if not frame.startswith(LD2410_HEADER) or not frame.endswith(LD2410_TAIL):
        raise ValueError("Geçersiz HLK-LD2410 başlık veya bitiş baytları")

    (payload_len,) = struct.unpack_from("<H", frame, 4)
    if payload_len != 13:
        raise ValueError(f"Yalnızca normal mod (13 bayt) desteklenir, gelen: {payload_len}")

    (
        data_type,
        inner_head,
        target_state,
        moving_cm,
        moving_energy,
        stationary_cm,
        stationary_energy,
        detection_cm,
        inner_tail,
        _check,
    ) = struct.unpack_from("<BBBHBHBHBB", frame, 6)

    if data_type != 0x02 or inner_head != 0xAA or inner_tail != 0x55:
        raise ValueError("Geçersiz HLK-LD2410 iç çerçeve işaretçileri")

    return LD2410Reading(
        target_state=target_state,
        moving_distance_m=moving_cm / 100.0,
        moving_energy=moving_energy,
        stationary_distance_m=stationary_cm / 100.0,
        stationary_energy=stationary_energy,
        detection_distance_m=detection_cm / 100.0,
    )


class LD2410PresenceSensor:
    """USB-UART üzerinden gerçek HLK-LD2410 / LD2410C okuyucu."""

    def __init__(self, port: str = "/dev/ttyUSB1", baudrate: int = 256000, timeout: float = 0.05):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("Gerçek HLK-LD2410 için 'pyserial' gerekli: pip install pyserial") from exc

        self._serial = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        self._buffer = bytearray()

    def read(self) -> Optional[LD2410Reading]:
        chunk = self._serial.read(self._serial.in_waiting or LD2410_NORMAL_FRAME_SIZE)
        if chunk:
            self._buffer.extend(chunk)

        latest: Optional[LD2410Reading] = None
        while len(self._buffer) >= LD2410_NORMAL_FRAME_SIZE:
            idx = self._buffer.find(LD2410_HEADER)
            if idx == -1:
                self._buffer = self._buffer[-3:]
                break
            if idx > 0:
                del self._buffer[:idx]
            if len(self._buffer) < LD2410_NORMAL_FRAME_SIZE:
                break
            candidate = bytes(self._buffer[:LD2410_NORMAL_FRAME_SIZE])
            if candidate.endswith(LD2410_TAIL):
                try:
                    latest = parse_ld2410_normal_frame(candidate)
                except ValueError:
                    pass
                del self._buffer[:LD2410_NORMAL_FRAME_SIZE]
            else:
                del self._buffer[:2]
        return latest

    def close(self) -> None:
        if getattr(self, "_serial", None) is not None:
            self._serial.close()
