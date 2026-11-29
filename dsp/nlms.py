"""NLMS (Normalized Least Mean Squares) Adaptif Ortam Gürültüsü İptali.

Enkaz üstündeki 5. kanal (hava referans mikrofonu) ile yakalanan dış ortam gürültüsünü
(jeneratör, iş makinesi, rüzgâr, kurtarma ekibi konuşması) her bir jeofon kanalından
uyarlamalı olarak çıkarır; yer altından gelen ilişkisiz insan vuruşu korunur.
"""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple


def rms(samples: Sequence[float]) -> float:
    if not samples:
        return 0.0
    return math.sqrt(sum(s * s for s in samples) / len(samples))


class NLMSCanceller:
    """Tek bir jeofon kanalı için sızıntılı (leaky) NLMS FIR adaptif gürültü iptal edici."""

    def __init__(
        self,
        num_taps: int = 16,
        mu: float = 0.22,
        eps: float = 1e-6,
        leakage: float = 0.9997,
    ):
        if num_taps < 1:
            raise ValueError("num_taps >= 1 olmalı")
        if not (0.0 < mu < 2.0):
            raise ValueError("NLMS kararlılığı için 0 < mu < 2 olmalı")

        self.num_taps = num_taps
        self.mu = mu
        self.eps = eps
        self.leakage = leakage
        self.weights: List[float] = [0.0] * num_taps
        self._ref_buf: List[float] = [0.0] * num_taps

    def reset(self) -> None:
        self.weights = [0.0] * self.num_taps
        self._ref_buf = [0.0] * self.num_taps

    def process_block(
        self,
        primary: Sequence[float],
        reference: Sequence[float],
        enabled: bool = True,
    ) -> Tuple[List[float], float]:
        """primary (jeofon) kanalından reference (hava mikrofonu) gürültüsünü çıkar.

        Dönüş:
            (temizlenmis_ornekler, tahmini_gurultu_azaltma_dB)
        """
        n = min(len(primary), len(reference))
        if not enabled or n == 0:
            return list(primary[:n]), 0.0

        w = self.weights
        buf = self._ref_buf
        taps = self.num_taps
        mu = self.mu
        eps = self.eps
        leak = self.leakage

        out = [0.0] * n
        for i in range(n):
            # Referans kaydırma tamponu (en yeni örnek indeks 0'da)
            for k in range(taps - 1, 0, -1):
                buf[k] = buf[k - 1]
            buf[0] = reference[i]

            y_hat = 0.0
            norm_sq = eps
            for k in range(taps):
                rk = buf[k]
                y_hat += w[k] * rk
                norm_sq += rk * rk

            err = primary[i] - y_hat
            out[i] = err

            step = (mu * err) / norm_sq
            for k in range(taps):
                w[k] = leak * w[k] + step * buf[k]

        ref_level = rms(reference[:n])
        in_rms = rms(primary[:n])
        out_rms = rms(out)
        if ref_level > 0.01 and in_rms > 1e-6 and out_rms > 1e-9:
            nr_db = max(0.0, 20.0 * math.log10(in_rms / out_rms))
        else:
            nr_db = 0.0
        return out, nr_db
