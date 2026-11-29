"""Yaşam üçgeni boşluk probu: SCD40 (CO2) + MLX90640 (32x24 Termal) sürücü, çözücü ve simülatör.

Baygın / ses çıkaramayan kazazedeleri tespit etmek için esnek endoskop çubuk ucunda kullanılır:
1. Sensirion SCD40/SCD41 (I2C 0x62): Gerçek CRC-8 (poly=0x31, init=0xFF) doğrulamalı CO2/sıcaklık/nem.
2. Melexis MLX90640 (I2C 0x33): 32x24 termal matriste bağlı sıcak piksel kümesi (blob) analizi.
   - 30.0..39.5 °C bağlı küme -> VUCUT ISISI ADAYI
   - >= 43.0 °C aşırı sıcak   -> YANGIN / SICAK BORU UYARISI (insanla karıştırılmaz!)
"""

from __future__ import annotations

import math
import random
from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple


def sensirion_crc8(data: bytes) -> int:
    """Sensirion SCD4x veri sayfası CRC-8 (polinom 0x31, başlangıç 0xFF)."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x31) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def build_scd40_raw_bytes(co2_ppm: int, temp_c: float, rh_pct: float) -> bytes:
    """Testler için geçerli CRC-8'li 9 baytlık SCD40 I2C ölçüm paketi üret."""
    co2_word = max(0, min(65535, int(round(co2_ppm))))
    t_word = max(0, min(65535, int(round((temp_c + 45.0) * 65535.0 / 175.0))))
    rh_word = max(0, min(65535, int(round(rh_pct * 65535.0 / 100.0))))

    out = bytearray()
    for word in (co2_word, t_word, rh_word):
        pair = bytes([(word >> 8) & 0xFF, word & 0xFF])
        out.extend(pair)
        out.append(sensirion_crc8(pair))
    return bytes(out)


def parse_scd40_raw_bytes(raw: bytes) -> Tuple[float, float, float]:
    """9 baytlık SCD40 I2C ölçüm paketini CRC doğrulayarak (co2_ppm, temp_c, rh_pct) olarak çözer."""
    if len(raw) != 9:
        raise ValueError(f"SCD40 ölçümü 9 bayt olmalı, gelen: {len(raw)}")
    words: List[int] = []
    for idx in range(0, 9, 3):
        pair = raw[idx : idx + 2]
        crc = raw[idx + 2]
        if sensirion_crc8(pair) != crc:
            raise ValueError(f"SCD40 CRC-8 hatası (bayt {idx})")
        words.append((pair[0] << 8) | pair[1])

    co2_ppm = float(words[0])
    temp_c = -45.0 + 175.0 * (words[1] / 65535.0)
    rh_pct = 100.0 * (words[2] / 65535.0)
    return co2_ppm, round(temp_c, 2), round(rh_pct, 1)


@dataclass
class ThermalAnalysis:
    human_candidate: bool
    fire_hazard: bool
    max_temp_c: float
    ambient_temp_c: float
    human_blob_pixels: int
    fire_pixels: int
    status_label: str


def analyze_thermal_frame(
    grid_24x32: Sequence[Sequence[float]],
    human_min_c: float = 30.0,
    human_max_c: float = 39.5,
    fire_min_c: float = 43.0,
    min_blob_pixels: int = 4,
) -> ThermalAnalysis:
    """MLX90640 24x32 sıcaklık matrisinde insan adayı ile aşırı sıcak/yangın kaynağını ayırır."""
    rows = len(grid_24x32)
    cols = len(grid_24x32[0]) if rows else 0
    if rows == 0 or cols == 0:
        return ThermalAnalysis(False, False, 0.0, 0.0, 0, 0, "VERI YOK")

    flat = [grid_24x32[r][c] for r in range(rows) for c in range(cols)]
    max_t = max(flat)
    sorted_vals = sorted(flat)
    ambient_t = sorted_vals[len(sorted_vals) // 2]  # Medyan ortam sıcaklığı

    fire_pixels = sum(1 for v in flat if v >= fire_min_c)

    # İnsan aralığındaki piksellerde en büyük 4-bağlı kümeyi (BFS) bul
    visited = [[False] * cols for _ in range(rows)]
    largest_blob = 0
    for r in range(rows):
        for c in range(cols):
            val = grid_24x32[r][c]
            if visited[r][c] or not (human_min_c <= val <= human_max_c):
                continue
            q: Deque[Tuple[int, int]] = deque([(r, c)])
            visited[r][c] = True
            blob_sz = 0
            while q:
                cr, cc = q.popleft()
                blob_sz += 1
                for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nr, nc = cr + dr, cc + dc
                    if 0 <= nr < rows and 0 <= nc < cols and not visited[nr][nc]:
                        nv = grid_24x32[nr][nc]
                        if human_min_c <= nv <= human_max_c:
                            visited[nr][nc] = True
                            q.append((nr, nc))
            if blob_sz > largest_blob:
                largest_blob = blob_sz

    fire_hazard = fire_pixels >= 2
    # Yangın/sıcak boru varsa çevresindeki soğuyan halka insan gibi görünmemeli!
    human_candidate = (not fire_hazard) and (largest_blob >= min_blob_pixels)

    if fire_hazard:
        label = f"YUKSEK ISI / YANGIN RISKI ({max_t:.1f} C)"
    elif human_candidate:
        label = f"VUCUT ISISI ADAYI ({max_t:.1f} C, {largest_blob} px)"
    else:
        label = f"NORMAL ORTAM ({max_t:.1f} C)"

    return ThermalAnalysis(
        human_candidate=human_candidate,
        fire_hazard=fire_hazard,
        max_temp_c=round(max_t, 1),
        ambient_temp_c=round(ambient_t, 1),
        human_blob_pixels=largest_blob,
        fire_pixels=fire_pixels,
        status_label=label,
    )


@dataclass
class VoidProbeState:
    co2_ppm: float
    co2_delta_ppm: float
    co2_slope_ppm_per_s: float
    co2_alert: bool
    temp_c: float
    rh_pct: float
    thermal: ThermalAnalysis
    thermal_grid: List[List[float]]   # 24x32 (UI görselleştirme için)
    probe_mode: str                   # OUTSIDE | UNCONSCIOUS_VOID | FIRE_HAZARD


class SimVoidProbe:
    """Esnek boşluk probu (SCD40 + MLX90640) saha simülatörü."""

    def __init__(
        self,
        ambient_co2_ppm: float = 420.0,
        co2_delta_alert_ppm: float = 250.0,
        human_min_c: float = 30.0,
        human_max_c: float = 39.5,
        fire_min_c: float = 43.0,
        min_blob_pixels: int = 4,
        seed: Optional[int] = 77,
    ):
        self.ambient_co2_ppm = ambient_co2_ppm
        self.co2_delta_alert_ppm = co2_delta_alert_ppm
        self.human_min_c = human_min_c
        self.human_max_c = human_max_c
        self.fire_min_c = fire_min_c
        self.min_blob_pixels = min_blob_pixels
        self._rng = random.Random(seed)

        self.scenario: str = "OUTSIDE"  # OUTSIDE | UNCONSCIOUS_VOID | FIRE_HAZARD
        self._co2_current = ambient_co2_ppm
        self._co2_history: Deque[Tuple[float, float]] = deque(maxlen=40)
        self._t = 0.0

    def set_scenario(self, scenario: str) -> None:
        if scenario not in ("OUTSIDE", "UNCONSCIOUS_VOID", "FIRE_HAZARD"):
            raise ValueError(f"Bilinmeyen boşluk probu senaryosu: {scenario}")
        self.scenario = scenario

    def calibrate_ambient(self) -> None:
        self.ambient_co2_ppm = self._co2_current

    def _build_thermal_grid(self) -> List[List[float]]:
        rows, cols = 24, 32
        base_t = 17.5
        grid = [[round(base_t + self._rng.gauss(0.0, 0.45), 1) for _ in range(cols)] for _ in range(rows)]

        if self.scenario == "UNCONSCIOUS_VOID":
            # Baygın kazazede: 34–36.2°C aralığında yumuşak sıcak insan gövdesi kümesi
            cy, cx = 12.0 + 0.4 * math.sin(self._t * 0.8), 16.0
            for r in range(rows):
                for c in range(cols):
                    d2 = ((r - cy) / 3.2) ** 2 + ((c - cx) / 4.2) ** 2
                    if d2 < 2.2:
                        add = 18.2 * math.exp(-d2 * 0.75)
                        grid[r][c] = round(grid[r][c] + add, 1)
        elif self.scenario == "FIRE_HAZARD":
            # Sıcak boru / köz / motor: 56°C'ye çıkan aşırı sıcak nokta
            cy, cx = 11.0, 20.0
            for r in range(rows):
                for c in range(cols):
                    d2 = ((r - cy) / 2.2) ** 2 + ((c - cx) / 2.4) ** 2
                    if d2 < 2.5:
                        add = 41.0 * math.exp(-d2 * 0.85)
                        grid[r][c] = round(grid[r][c] + add, 1)
        return grid

    def read(self, dt: float) -> VoidProbeState:
        safe_dt = max(0.01, dt)
        self._t += safe_dt

        target_co2 = {
            "OUTSIDE": self.ambient_co2_ppm,
            "UNCONSCIOUS_VOID": self.ambient_co2_ppm + 980.0,
            "FIRE_HAZARD": self.ambient_co2_ppm + 1450.0,
        }[self.scenario]

        # Gerçekçi gaz difüzyon zaman sabiti (~3-4 sn)
        alpha = min(1.0, safe_dt * 0.45)
        self._co2_current += (target_co2 - self._co2_current) * alpha + self._rng.gauss(0.0, 3.5)
        self._co2_history.append((self._t, self._co2_current))

        if len(self._co2_history) >= 4:
            t0, c0 = self._co2_history[0]
            t1, c1 = self._co2_history[-1]
            slope = (c1 - c0) / max(0.1, t1 - t0)
        else:
            slope = 0.0

        delta_co2 = self._co2_current - self.ambient_co2_ppm
        grid = self._build_thermal_grid()
        thermal = analyze_thermal_frame(
            grid,
            human_min_c=self.human_min_c,
            human_max_c=self.human_max_c,
            fire_min_c=self.fire_min_c,
            min_blob_pixels=self.min_blob_pixels,
        )
        # Yangın yoksa ve CO2 tabanın üstünde belirgin yüksekse canlı nefes adayı say
        co2_alert = (not thermal.fire_hazard) and (delta_co2 >= self.co2_delta_alert_ppm)

        temp_air = 18.2 if self.scenario == "OUTSIDE" else (24.5 if self.scenario == "UNCONSCIOUS_VOID" else 34.0)
        rh_air = 48.0 if self.scenario == "OUTSIDE" else (74.0 if self.scenario == "UNCONSCIOUS_VOID" else 31.0)

        return VoidProbeState(
            co2_ppm=round(self._co2_current, 1),
            co2_delta_ppm=round(delta_co2, 1),
            co2_slope_ppm_per_s=round(slope, 1),
            co2_alert=co2_alert,
            temp_c=temp_air,
            rh_pct=rh_air,
            thermal=thermal,
            thermal_grid=grid,
            probe_mode=self.scenario,
        )
