"""2. derece Butterworth yüksek + alçak geçiren kaskad Biquad bant geçiren süzgeç.

Sıfır harici bağımlılıkla (yalnızca math) çalışır; gerçek zamanlı blok işleme için
durum vektörünü (z1, z2) bloklar arasında kesintisiz korur.
"""

from __future__ import annotations

import math
from typing import List, Sequence


class BiquadSection:
    """Direct Form II Transposed tek bir biquad süzgeç katı."""

    def __init__(self, b0: float, b1: float, b2: float, a1: float, a2: float):
        self.b0 = b0
        self.b1 = b1
        self.b2 = b2
        self.a1 = a1
        self.a2 = a2
        self._z1 = 0.0
        self._z2 = 0.0

    def reset(self) -> None:
        self._z1 = 0.0
        self._z2 = 0.0

    def process_sample(self, x: float) -> float:
        y = self.b0 * x + self._z1
        self._z1 = self.b1 * x - self.a1 * y + self._z2
        self._z2 = self.b2 * x - self.a2 * y
        return y

    def process_block(self, samples: Sequence[float]) -> List[float]:
        b0, b1, b2, a1, a2 = self.b0, self.b1, self.b2, self.a1, self.a2
        z1, z2 = self._z1, self._z2
        out = [0.0] * len(samples)
        for i, x in enumerate(samples):
            y = b0 * x + z1
            z1 = b1 * x - a1 * y + z2
            z2 = b2 * x - a2 * y
            out[i] = y
        self._z1, self._z2 = z1, z2
        return out


def _design_butterworth_hp(fc_hz: float, fs_hz: float) -> BiquadSection:
    w0 = 2.0 * math.pi * fc_hz / fs_hz
    cos_w0 = math.cos(w0)
    alpha = math.sin(w0) / math.sqrt(2.0)  # Q = 1 / sqrt(2) (Butterworth)
    a0 = 1.0 + alpha
    b0 = ((1.0 + cos_w0) / 2.0) / a0
    b1 = (-(1.0 + cos_w0)) / a0
    b2 = ((1.0 + cos_w0) / 2.0) / a0
    a1 = (-2.0 * cos_w0) / a0
    a2 = (1.0 - alpha) / a0
    return BiquadSection(b0, b1, b2, a1, a2)


def _design_butterworth_lp(fc_hz: float, fs_hz: float) -> BiquadSection:
    w0 = 2.0 * math.pi * fc_hz / fs_hz
    cos_w0 = math.cos(w0)
    alpha = math.sin(w0) / math.sqrt(2.0)
    a0 = 1.0 + alpha
    b0 = ((1.0 - cos_w0) / 2.0) / a0
    b1 = (1.0 - cos_w0) / a0
    b2 = ((1.0 - cos_w0) / 2.0) / a0
    a1 = (-2.0 * cos_w0) / a0
    a2 = (1.0 - alpha) / a0
    return BiquadSection(b0, b1, b2, a1, a2)


class ButterworthBandpass:
    """Sismik darbe bandı (ör. 30–380 Hz) için kararlı 2+2 kaskad Butterworth süzgeci."""

    def __init__(self, low_hz: float, high_hz: float, sample_rate_hz: float):
        nyquist = sample_rate_hz / 2.0
        if not (0.0 < low_hz < high_hz < nyquist):
            raise ValueError(
                f"Geçersiz kesim frekansları: 0 < {low_hz} < {high_hz} < Nyquist({nyquist}) olmalı"
            )
        self.low_hz = low_hz
        self.high_hz = high_hz
        self.sample_rate_hz = sample_rate_hz
        self._hp = _design_butterworth_hp(low_hz, sample_rate_hz)
        self._lp = _design_butterworth_lp(high_hz, sample_rate_hz)

    def reset(self) -> None:
        self._hp.reset()
        self._lp.reset()

    def process_block(self, samples: Sequence[float]) -> List[float]:
        return self._lp.process_block(self._hp.process_block(samples))
