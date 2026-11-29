"""Aktif RF / elektronik devre tarayıcısı (RTL-SDR sürücüsü + simülatör).

Özellikler:
- Taban RF gürültüsü (baseline) kalibrasyonu ve dB farkı (>10 dB) ile alarm
- Yönlü anten / yakın alan probu simülasyonu (hedef yöne bakınca sinyal güçlenir)
- İleri Faz 4 önizlemesi: Kapalı elektronik (NLJD 2f0 yarı iletken vs 3f0 paslı metal) simülasyonu
- 2.4 GHz Jammer simülasyonu (HUD/24-60 GHz radar etkilenmez, Wi-Fi bandı parazitli uyarısı verir)
"""

from __future__ import annotations

import math
import random
from typing import List, Optional, Sequence

from .base import BaseRFScanner, IMUState, RFAlert


class RTLSDRScanner(BaseRFScanner):
    """Gerçek RTL-SDR USB dongle ile pasif RF anomali tarayıcısı."""

    def __init__(
        self,
        center_freq_mhz: float = 433.92,
        sample_rate_hz: float = 2_048_000,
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
        self._threshold_db = anomaly_threshold_db
        self._num_bins = num_bins
        self._baseline: Optional[List[float]] = None

        self._sdr = RtlSdr()
        self._sdr.sample_rate = sample_rate_hz
        self._sdr.center_freq = center_freq_mhz * 1e6
        self._sdr.gain = "auto"

    def _measure_bins_db(self) -> List[float]:
        np = self._np
        samples = self._sdr.read_samples(16 * 1024)
        fft = np.fft.fftshift(np.fft.fft(samples))
        power_db = 10.0 * np.log10(np.abs(fft) ** 2 + 1e-12)
        chunks = np.array_split(power_db, self._num_bins)
        return [float(np.mean(c)) for c in chunks]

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

        return RFAlert(
            detected=detected,
            freq_mhz=self._center_freq_mhz,
            delta_db=peak_delta,
            proximity_pct=proximity if detected else 0.0,
            source_type="AKTIF RF / ELEKTRONIK" if detected else "TEMIZ",
            bearing_deg=imu.yaw_deg if detected else None,
            spectrum_bins=tuple(deltas),
        )

    def close(self) -> None:
        if getattr(self, "_sdr", None) is not None:
            self._sdr.close()


class MockRFScanner(BaseRFScanner):
    """Duvar arkasındaki aktif RF cihazı, kapalı NLJD (2f0/3f0) ve 2.4 GHz jammer'ı simüle eder."""

    def __init__(
        self,
        center_freq_mhz: float = 433.92,
        anomaly_threshold_db: float = 10.0,
        num_bins: int = 24,
        seed: Optional[int] = 99,
    ):
        self._rng = random.Random(seed)
        self._center_freq_mhz = center_freq_mhz
        self._threshold_db = anomaly_threshold_db
        self._num_bins = num_bins
        self._baseline_offset_db = 0.0

        # Simüle edilen gizli elektronik cihazın duvar arkasındaki dünya açısı ve durumu
        self.device_enabled: bool = True
        self.device_bearing_deg: float = 16.0  # Kullanıcı sağa +16° baktığında tepe yapar
        self.nljd_mode: bool = False           # Kapalı devre 2f0/3f0 harmonik tarama simülasyonu
        self.nljd_is_semiconductor: bool = True
        self.jammer_active: bool = False
        self._t = 0.0

    def calibrate_baseline(self) -> None:
        """Taban gürültüsünü yeniden sıfırla."""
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

        # Yönlü anten hüzmesi: kullanıcının baktığı açı ile cihaz yönü arasındaki fark
        angle_diff = abs(imu.yaw_deg - self.device_bearing_deg)
        directional_gain = math.exp(-0.5 * (angle_diff / 18.0) ** 2)

        peak_delta = max(bins)
        detected = False
        source_type = "TEMIZ"
        h2_db: Optional[float] = None
        h3_db: Optional[float] = None

        if self.device_enabled:
            # 433.92 MHz / 868 MHz bandında darbeli aktif devre sinyali
            pulse = 1.0 + 0.15 * math.sin(self._t * 6.0)
            signal_db = (5.0 + 19.0 * directional_gain) * pulse
            peak_idx = int(self._num_bins * 0.62)
            for idx in range(self._num_bins):
                spread = math.exp(-0.5 * ((idx - peak_idx) / 1.4) ** 2)
                bins[idx] += signal_db * spread
            peak_delta = max(bins)
            if peak_delta >= self._threshold_db:
                detected = True
                source_type = "AKTIF RF / ELEKTRONIK"

        if self.nljd_mode:
            # NLJD: Yarı iletken -> güçlü 2f0, paslı metal -> güçlü 3f0
            if self.nljd_is_semiconductor:
                h2_db = 4.0 + 20.0 * directional_gain + self._rng.gauss(0.0, 0.8)
                h3_db = 2.0 + 6.0 * directional_gain + self._rng.gauss(0.0, 0.8)
                if h2_db >= self._threshold_db and h2_db > h3_db + 4.0:
                    detected = True
                    peak_delta = max(peak_delta, h2_db)
                    source_type = "KAPALI DEVRE (2f0 YARI ILETKEN)"
            else:
                h2_db = 2.0 + 5.0 * directional_gain + self._rng.gauss(0.0, 0.8)
                h3_db = 4.0 + 18.0 * directional_gain + self._rng.gauss(0.0, 0.8)
                if h3_db >= self._threshold_db:
                    source_type = "PASLI METAL (3f0)"

        if self.jammer_active:
            # 2.4 GHz baraj paraziti spektrum tabanını kabartır ama 24/60 GHz radar etkilenmez
            for idx in range(self._num_bins):
                bins[idx] += 4.0 + self._rng.uniform(0.0, 3.0)

        proximity_pct = max(0.0, min(100.0, (peak_delta / (self._threshold_db * 2.4)) * 100.0))
        return RFAlert(
            detected=detected,
            freq_mhz=self._center_freq_mhz,
            delta_db=round(peak_delta, 1),
            proximity_pct=round(proximity_pct, 1) if detected else 0.0,
            source_type=source_type,
            bearing_deg=self.device_bearing_deg if detected else None,
            harmonic_2f_db=round(h2_db, 1) if h2_db is not None else None,
            harmonic_3f_db=round(h3_db, 1) if h3_db is not None else None,
            jammer_detected=self.jammer_active,
            spectrum_bins=tuple(round(v, 2) for v in bins),
        )
