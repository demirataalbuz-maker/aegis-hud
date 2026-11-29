"""Heterojen deprem enkazı için dürüst 2B Öncelik Sektörü & Isı Haritası Konumlandırıcı.

Fiziksel dürüstlük notu:
Kırık betonarme enkazda ses hızı homojen değildir (betonda ~3500 m/s, hava boşluğunda
343 m/s, gevşek molozda ~400–1200 m/s). Bu yüzden sahte "±5 cm tam koordinat" iddia etmek
yerine 4 jeofon arasındaki:
  1. Temizlenmiş darbe enerji oranı (attenuation gradient),
  2. Çapraz korelasyonla kaba varış sırası (arrival order)
birleştirilerek enkaz üzerinde 'Öncelikli Kazı Sektörü' ısı haritası ve dürüst belirsizlik
yarıçapı üretilir.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .nlms import rms


@dataclass
class SectorEstimate:
    active: bool
    sector_label: str                 # Örn. "S2 CEVRESI" veya "S2 - S3 ARASI"
    focus_x_m: float
    focus_y_m: float
    uncertainty_radius_m: float       # Kırık molozda dürüst belirsizlik yarıçapı (m)
    channel_energies: Tuple[float, ...]
    arrival_order: Tuple[str, ...]    # En erken varandan en geçe: ("S2", "S1", "S3", "S4")
    heatmap_grid: List[List[float]]   # grid_size x grid_size (0.0 .. 1.0)


def cross_correlation_lag(sig_a: Sequence[float], sig_b: Sequence[float], max_lag: int = 24) -> int:
    """sig_b'nin sig_a'ya göre gecikmesini örnek cinsinden bulur (>0 ise sig_a daha erken geldi)."""
    n = min(len(sig_a), len(sig_b))
    if n <= max_lag + 2:
        return 0

    best_lag = 0
    best_score = -1e18
    for lag in range(-max_lag, max_lag + 1):
        acc = 0.0
        if lag >= 0:
            for i in range(n - lag):
                acc += sig_a[i] * sig_b[i + lag]
        else:
            shift = -lag
            for i in range(n - shift):
                acc += sig_a[i + shift] * sig_b[i]
        if acc > best_score:
            best_score = acc
            best_lag = lag
    return best_lag


class RubbleSectorLocator:
    def __init__(
        self,
        sensor_positions: Sequence[Tuple[float, float]],
        grid_size: int = 12,
        sample_rate_hz: float = 2000.0,
    ):
        if len(sensor_positions) < 3:
            raise ValueError("En az 3 jeofon konumu gerekli")
        self.sensor_positions = list(sensor_positions)
        self.sensor_names = [f"S{i + 1}" for i in range(len(sensor_positions))]
        self.grid_size = grid_size
        self.fs = sample_rate_hz

        xs = [p[0] for p in self.sensor_positions]
        ys = [p[1] for p in self.sensor_positions]
        self.min_x, self.max_x = min(xs), max(xs)
        self.min_y, self.max_y = min(ys), max(ys)
        self._span_m = max(1.0, math.hypot(self.max_x - self.min_x, self.max_y - self.min_y))

    def estimate(self, channels_cleaned: Sequence[Sequence[float]], active_event: bool) -> SectorEstimate:
        num_ch = min(len(channels_cleaned), len(self.sensor_positions))
        energies = [rms(channels_cleaned[i]) for i in range(num_ch)]
        total_e = sum(energies)

        if not active_event or total_e < 1e-4:
            empty_grid = [[0.0] * self.grid_size for _ in range(self.grid_size)]
            cx = (self.min_x + self.max_x) / 2.0
            cy = (self.min_y + self.max_y) / 2.0
            return SectorEstimate(
                active=False,
                sector_label="DINLEMEDE",
                focus_x_m=round(cx, 2),
                focus_y_m=round(cy, 2),
                uncertainty_radius_m=round(self._span_m * 0.5, 2),
                channel_energies=tuple(round(e, 4) for e in energies),
                arrival_order=tuple(self.sensor_names[:num_ch]),
                heatmap_grid=empty_grid,
            )

        # 1) En güçlü kanalı referans alıp diğer kanalların göreceli varış sırasını ölç
        strongest_idx = max(range(num_ch), key=lambda i: energies[i])
        rel_lags: List[Tuple[int, int]] = []
        for idx in range(num_ch):
            if idx == strongest_idx:
                lag = 0
            else:
                lag = cross_correlation_lag(channels_cleaned[strongest_idx], channels_cleaned[idx], max_lag=24)
            rel_lags.append((lag, idx))
        rel_lags.sort(key=lambda item: item[0])
        arrival_order = tuple(self.sensor_names[idx] for _lag, idx in rel_lags)

        # 2) Enerji + varış erkenliği birleşik ağırlıkları
        rank_bonus = {idx: (num_ch - rank) / num_ch for rank, (_lag, idx) in enumerate(rel_lags)}
        weights = []
        for idx in range(num_ch):
            e_norm = energies[idx] / (total_e + 1e-9)
            w = (e_norm ** 1.6) * (0.7 + 0.3 * rank_bonus[idx])
            weights.append(w)
        w_sum = sum(weights) + 1e-9

        focus_x = sum(weights[i] * self.sensor_positions[i][0] for i in range(num_ch)) / w_sum
        focus_y = sum(weights[i] * self.sensor_positions[i][1] for i in range(num_ch)) / w_sum

        # 3) Sektör etiketi (tek sensör baskınsa Sx CEVRESI, iki sensör yakınsa Sx - Sy ARASI)
        ranked_by_w = sorted(range(num_ch), key=lambda i: weights[i], reverse=True)
        top1, top2 = ranked_by_w[0], ranked_by_w[1]
        if weights[top1] >= weights[top2] * 1.45:
            sector_label = f"{self.sensor_names[top1]} CEVRESI"
        else:
            sector_label = f"{self.sensor_names[top1]} - {self.sensor_names[top2]} ARASI"

        # Kırık molozda dürüst belirsizlik yarıçapı (en az ~0.85m, asla sahte 5 cm değil!)
        concentration = weights[top1] / w_sum
        uncertainty = max(0.85, min(2.2, self._span_m * (0.42 - 0.22 * concentration)))

        # 4) 2B ısı haritası ızgarası (0.0 .. 1.0)
        grid = [[0.0] * self.grid_size for _ in range(self.grid_size)]
        sigma = max(0.75, uncertainty * 0.85)
        inv_2sig2 = 1.0 / (2.0 * sigma * sigma)
        for gy in range(self.grid_size):
            wy = self.min_y + (gy / max(1, self.grid_size - 1)) * (self.max_y - self.min_y)
            for gx in range(self.grid_size):
                wx = self.min_x + (gx / max(1, self.grid_size - 1)) * (self.max_x - self.min_x)
                d2 = (wx - focus_x) ** 2 + (wy - focus_y) ** 2
                grid[gy][gx] = round(math.exp(-d2 * inv_2sig2), 3)

        return SectorEstimate(
            active=True,
            sector_label=sector_label,
            focus_x_m=round(focus_x, 2),
            focus_y_m=round(focus_y, 2),
            uncertainty_radius_m=round(uncertainty, 2),
            channel_energies=tuple(round(e, 4) for e in energies),
            arrival_order=arrival_order,
            heatmap_grid=grid,
        )
