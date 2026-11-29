"""Sismolojik STA/LTA darbe dedektörü ve Ritmik İnsan Vuruşu sınıflandırıcısı.

Enkaz soğuyup otururken rastgele tekil çıtırtılar (1 vuruş) üretir.
Kazazede ise tipik olarak belirli aralıklarla ardışık ritmik vuruşlar (tık-tık-tık) yapar.
Bu modül:
1. STA/LTA (Short-Term / Long-Term Average) oranı ile sismik darbeleri yakalar.
2. Beton çınlamasının çift sayılmasını önlemek için refrakter (ölü) süre uygular.
3. Son 6 saniyedeki vuruşların sayı ve ritim tutarlılığına (CV) bakarak
   'RITMIK INSAN VURUSU', 'DUZENSIZ DARBE' veya 'TEKIL CITIRTI' olarak sınıflandırır.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence


@dataclass
class KnockEventSummary:
    impulse_triggered: bool
    sta_lta_ratio: float
    recent_knock_count: int
    mean_interval_s: float
    interval_cv: float
    classification: str   # SESSIZ | TEKIL CITIRTI | DUZENSIZ DARBE | RITMIK INSAN VURUSU
    confidence: float     # 0.0 .. 1.0


class RhythmicKnockDetector:
    def __init__(
        self,
        sample_rate_hz: float = 2000.0,
        sta_window_s: float = 0.025,
        lta_window_s: float = 0.60,
        trigger_ratio: float = 3.4,
        min_energy: float = 0.0012,
        refractory_s: float = 0.20,
        min_knocks: int = 3,
        min_interval_s: float = 0.22,
        max_interval_s: float = 1.80,
        max_cv: float = 0.38,
        history_window_s: float = 6.0,
    ):
        self.fs = sample_rate_hz
        self._sta_alpha = 1.0 / max(1.0, sample_rate_hz * sta_window_s)
        self._lta_alpha = 1.0 / max(1.0, sample_rate_hz * lta_window_s)
        self.trigger_ratio = trigger_ratio
        self.min_energy = min_energy
        self.refractory_s = refractory_s
        self.min_knocks = min_knocks
        self.min_interval_s = min_interval_s
        self.max_interval_s = max_interval_s
        self.max_cv = max_cv
        self.history_window_s = history_window_s

        self._sta = 1e-4
        self._lta = 1e-4
        self._sample_index = 0
        self._last_trigger_t = -10.0
        self._knock_times: List[float] = []

    def reset(self) -> None:
        self._sta = 1e-4
        self._lta = 1e-4
        self._sample_index = 0
        self._last_trigger_t = -10.0
        self._knock_times.clear()

    def process_block(self, channels_cleaned: Sequence[Sequence[float]]) -> KnockEventSummary:
        """4 temizlenmiş jeofon kanalının birleşik zarf enerjisini işler."""
        if not channels_cleaned or not channels_cleaned[0]:
            return KnockEventSummary(False, 0.0, 0, 0.0, 1.0, "SESSIZ", 0.0)

        n = len(channels_cleaned[0])
        num_ch = len(channels_cleaned)
        sta = self._sta
        lta = self._lta
        sta_a = self._sta_alpha
        lta_a = self._lta_alpha
        peak_ratio = 0.0
        triggered = False

        for i in range(n):
            e_inst = 0.0
            for ch in range(num_ch):
                val = channels_cleaned[ch][i]
                e_inst += val * val
            e_inst /= num_ch

            sta = (1.0 - sta_a) * sta + sta_a * e_inst
            lta = (1.0 - lta_a) * lta + lta_a * e_inst

            ratio = sta / (lta + 1e-7)
            if ratio > peak_ratio:
                peak_ratio = ratio

            t_now = self._sample_index / self.fs
            if (
                ratio >= self.trigger_ratio
                and sta >= self.min_energy
                and (t_now - self._last_trigger_t) >= self.refractory_s
            ):
                self._last_trigger_t = t_now
                self._knock_times.append(t_now)
                triggered = True

            self._sample_index += 1

        self._sta = sta
        self._lta = lta

        current_t = self._sample_index / self.fs
        self._knock_times = [t for t in self._knock_times if (current_t - t) <= self.history_window_s]

        count = len(self._knock_times)
        if count == 0:
            return KnockEventSummary(triggered, round(peak_ratio, 2), 0, 0.0, 1.0, "SESSIZ", 0.0)
        if count == 1:
            return KnockEventSummary(triggered, round(peak_ratio, 2), 1, 0.0, 1.0, "TEKIL CITIRTI", 0.15)

        intervals = [
            self._knock_times[i] - self._knock_times[i - 1]
            for i in range(1, count)
        ]
        mean_iv = sum(intervals) / len(intervals)
        var_iv = sum((iv - mean_iv) ** 2 for iv in intervals) / len(intervals)
        cv = math.sqrt(var_iv) / max(1e-6, mean_iv)

        in_human_cadence = self.min_interval_s <= mean_iv <= self.max_interval_s
        if count >= self.min_knocks and in_human_cadence and cv <= self.max_cv:
            # Tutarlı ritmik insan vuruşu (tık-tık-tık)
            consistency = max(0.0, 1.0 - cv / self.max_cv)
            conf = min(0.95, 0.65 + 0.25 * consistency + min(0.08, (count - self.min_knocks) * 0.04))
            label = "RITMIK INSAN VURUSU"
        else:
            conf = 0.35 if count >= 2 else 0.15
            label = "DUZENSIZ DARBE"

        return KnockEventSummary(
            impulse_triggered=triggered,
            sta_lta_ratio=round(peak_ratio, 2),
            recent_knock_count=count,
            mean_interval_s=round(mean_iv, 3),
            interval_cv=round(cv, 3),
            classification=label,
            confidence=round(conf, 2),
        )
