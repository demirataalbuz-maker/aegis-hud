"""Aktif RF / elektronik verici tarayıcısı (RTL-SDR sürücüsü + simülatör).

Önemli düzeltmeler ve fiziksel gerçekler:
- Sabit kazanç (gain_db) kullanılır; AGC (gain='auto') taban gürültüsünü kaydırdığı için kapalıdır.
- Her spektrum kutusu dar bantlı vericilerin ortalama içinde erimemesi için peak (max) ile hesaplanır.
- Standart RTL-SDR çubuk anteni her yönü dinler (yön vermez -> bearing_deg=None).
  Yön tahmini ancak directional_antenna=True ile harici yönlü anten kullanıldığında açılır.
- RTL-SDR ~24 MHz - 1.7 GHz dinler (2.4 GHz Wi-Fi/BT görmez) ve kapalı devreleri (NLJD) algılamaz.
"""

from __future__ import annotations

import math
import random
from typing import List, Optional, Sequence

from .base import BaseRFScanner, IMUState, RFAlert


def downsample_spectrum_peak(power_db_values: Sequence[float], num_bins: int) -> List[float]:
    """FFT güç dizisini dar bantlı sinyalleri kaybetmeden (max/peak) num_bins kutuya indirger."""
    total = len(power_db_values)
    if total == 0 or num_bins <= 0:
        return []
    bins: List[float] = []
    for idx in range(num_bins):
        start = (idx * total) // num_bins
        end = max(start + 1, ((idx + 1) * total) // num_bins)
        bins.append(float(max(power_db_values[start:end])))
    return bins


class RTLSDRScanner(BaseRFScanner):
    """Gerçek RTL-SDR USB dongle ile sabit kazançlı pasif RF anomali tarayıcısı."""

    def __init__(
        self,
        center_freq_mhz: float = 433.92,
        sample_rate_hz: float = 2_048_000,
        gain_db: float = 28.0,
        directional_antenna: bool = False,
        anomaly_threshold_db: float = 10.0,
        num_bins: int = 32,
    ):
        try:
            import numpy as np  # type: ignore
            from rtlsdr import RtlSdr  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "Gerçek RTL-SDR için 'pyrtlsdr' ve 'numpy' gerekli: pip install pyrtlsdr numpy"
            ) from exc

        self._np = np
        self._center_freq_mhz = center_freq_mhz
        self._directional_antenna = directional_antenna
        self._threshold_db = anomaly_threshold_db
        self._num_bins = num_bins
        self._baseline: Optional[List[float]] = None

        self._sdr = RtlSdr()
        self._sdr.sample_rate = sample_rate_hz
        self._sdr.center_freq = center_freq_mhz * 1e6
        # Sabit kazanç: AGC kapalı tutulur, böylece baseline kalibrasyonu kaymaz
        self._sdr.gain = float(gain_db)

    def _measure_bins_db(self) -> List[float]:
        np = self._np
        samples = self._sdr.read_samples(16 * 1024)
        window = np.hanning(len(samples))
        fft = np.fft.fftshift(np.fft.fft(samples * window))
        power_db = 10.0 * np.log10(np.abs(fft) ** 2 + 1e-12)
        chunks = np.array_split(power_db, self._num_bins)
        # Dar bantlı vericiler ortalama içinde kaybolmasın diye kutu başına tepe (max) alınır
        return [float(np.max(c)) for c in chunks]

    def calibrate_baseline(self) -> None:
        acc = [0.0] * self._num_bins
        frames = 5
        for _ in range(frames):
            bins = self._measure_bins_db()
            for i, val in enumerate(bins):
                acc[i] += val / frames
        self._baseline = acc

    def scan(self, dt: float, imu: IMUState) -> RFAlert:
        live = self._measure_bins_db()
        if self._baseline is None:
            self._baseline = list(live)
        deltas = [live[i] - self._baseline[i] for i in range(self._num_bins)]
        peak_delta = max(deltas) if deltas else 0.0
        detected = peak_delta >= self._threshold_db
        proximity = max(0.0, min(100.0, (peak_delta / (self._threshold_db * 2.5)) * 100.0))

        # Yalnızca harici yönlü anten takılıysa anlık bakış yönü raporlanır; aksi hâlde yönsüz uyarı verilir
        bearing = imu.yaw_deg if (detected and self._directional_antenna) else None
        source_label = (
            "YAKINDA VERICI (YONLU)"
            if (detected and self._directional_antenna)
            else ("YAKINDA VERICI (YONSUZ)" if detected else "TEMIZ")
        )

        return RFAlert(
            detected=detected,
            freq_mhz=self._center_freq_mhz,
            delta_db=round(peak_delta, 1),
            proximity_pct=round(proximity, 1) if detected else 0.0,
            source_type=source_label,
            bearing_deg=bearing,
            spectrum_bins=tuple(round(v, 2) for v in deltas),
        )

    def close(self) -> None:
        if getattr(self, "_sdr", None) is not None:
            self._sdr.close()


class MockRFScanner(BaseRFScanner):
    """Aktif RF vericisi, isteğe bağlı v2 NLJD (2f0/3f0) önizlemesi ve 2.4 GHz parazit simülatörü."""

    def __init__(
        self,
        center_freq_mhz: float = 433.92,
        directional_antenna: bool = False,
        anomaly_threshold_db: float = 10.0,
        num_bins: int = 24,
        seed: Optional[int] = 99,
    ):
        self._rng = random.Random(seed)
        self._center_freq_mhz = center_freq_mhz
        self.directional_antenna = directional_antenna
        self._threshold_db = anomaly_threshold_db
        self._num_bins = num_bins
        self._baseline_offset_db = 0.0

        self.device_enabled: bool = True
        self.device_bearing_deg: float = 16.0
        self.nljd_mode: bool = False
        self.nljd_is_semiconductor: bool = True
        self.jammer_active: bool = False
        self._t = 0.0

    def calibrate_baseline(self) -> None:
        self._baseline_offset_db = 0.0

    def toggle_device(self) -> bool:
        self.device_enabled = not self.device_enabled
        return self.device_enabled

    def toggle_nljd(self) -> bool:
        self.nljd_mode = not self.nljd_mode
        return self.nljd_mode

    def toggle_jammer(self) -> bool:
        self.jammer_active = not self.jammer_active
        return self.jammer_active

    def scan(self, dt: float, imu: IMUState) -> RFAlert:
        self._t += max(0.001, dt)
        bins = [self._rng.gauss(0.0, 1.4) - self._baseline_offset_db for _ in range(self._num_bins)]

        if self.directional_antenna:
            angle_diff = abs(imu.yaw_deg - self.device_bearing_deg)
            antenna_gain = math.exp(-0.5 * (angle_diff / 18.0) ** 2)
        else:
            # Standart çubuk (omni) anten her yönden eşit dinler
            antenna_gain = 0.72

        peak_delta = max(bins)
        detected = False
        source_type = "TEMIZ"
        h2_db: Optional[float] = None
        h3_db: Optional[float] = None

        if self.device_enabled:
            pulse = 1.0 + 0.12 * math.sin(self._t * 6.0)
            signal_db = (5.0 + 18.0 * antenna_gain) * pulse
            peak_idx = int(self._num_bins * 0.62)
            for idx in range(self._num_bins):
                spread = math.exp(-0.5 * ((idx - peak_idx) / 1.2) ** 2)
                bins[idx] += signal_db * spread
            peak_delta = max(bins)
            if peak_delta >= self._threshold_db:
                detected = True
                source_type = (
                    "YAKINDA VERICI (YONLU)"
                    if self.directional_antenna
                    else "YAKINDA VERICI (YONSUZ)"
                )

        if self.nljd_mode:
            # v2 Ar-Ge simülasyonu (gerçek RTL-SDR NLJD yapmaz; özel harmonik verici/filtre gerekir)
            nljd_gain = math.exp(-0.5 * (abs(imu.yaw_deg - self.device_bearing_deg) / 18.0) ** 2)
            if self.nljd_is_semiconductor:
                h2_db = 4.0 + 20.0 * nljd_gain + self._rng.gauss(0.0, 0.8)
                h3_db = 2.0 + 6.0 * nljd_gain + self._rng.gauss(0.0, 0.8)
                if h2_db >= self._threshold_db and h2_db > h3_db + 4.0:
                    detected = True
                    peak_delta = max(peak_delta, h2_db)
                    source_type = "NLJD SIM: 2f0 YARI ILETKEN"
            else:
                h2_db = 2.0 + 5.0 * nljd_gain + self._rng.gauss(0.0, 0.8)
                h3_db = 4.0 + 18.0 * nljd_gain + self._rng.gauss(0.0, 0.8)
                if h3_db >= self._threshold_db:
                    source_type = "NLJD SIM: 3f0 PASLI METAL"

        if self.jammer_active:
            for idx in range(self._num_bins):
                bins[idx] += 4.0 + self._rng.uniform(0.0, 3.0)

        proximity_pct = max(0.0, min(100.0, (peak_delta / (self._threshold_db * 2.4)) * 100.0))
        bearing = (
            self.device_bearing_deg
            if (detected and (self.directional_antenna or self.nljd_mode))
            else None
        )
        return RFAlert(
            detected=detected,
            freq_mhz=self._center_freq_mhz,
            delta_db=round(peak_delta, 1),
            proximity_pct=round(proximity_pct, 1) if detected else 0.0,
            source_type=source_type,
            bearing_deg=bearing,
            harmonic_2f_db=round(h2_db, 1) if h2_db is not None else None,
            harmonic_3f_db=round(h3_db, 1) if h3_db is not None else None,
            jammer_detected=self.jammer_active,
            spectrum_bins=tuple(round(v, 2) for v in bins),
        )
