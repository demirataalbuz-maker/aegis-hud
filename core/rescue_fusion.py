"""AegisSAR Çoklu Sensör Kurtarma Karar & Öncelik Füzyon Motoru.

Üç bağımsız katmanı şeffaf gerekçelerle birleştirir:
  1. 4+1 Sismik/Akustik Dizi (Butterworth + NLMS gürültü iptali + STA/LTA ritmik vuruş + 2B sektör)
  2. Yaşam Üçgeni Boşluk Probu (SCD40 CO2 artışı + MLX90640 32x24 termal insan vs. yangın ayrımı)
  3. Pasif 2.4 GHz Telefon İzi (ekip telefonları dışlandıktan sonra yakın RSSI)

İlke: Kara kutu "kesin insan var/yok" kararı vermez; her katmanın bulgusunu ve olası
yangın/yanıltıcı kaynak uyarılarını açıkça operatöre sunar.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Deque, List, Optional, Sequence, Tuple

from dsp.filters import ButterworthBandpass
from dsp.knock_detector import KnockEventSummary, RhythmicKnockDetector
from dsp.nlms import NLMSCanceller, rms
from dsp.sector_locator import RubbleSectorLocator, SectorEstimate
from sensors.passive_phone import PassivePhoneState, SimPassivePhoneScanner
from sensors.seismic import BaseSeismicSource
from sensors.void_probe import SimVoidProbe, VoidProbeState


@dataclass
class RescueSnapshot:
    timestamp_s: float
    priority_score: int               # 0 .. 100
    priority_level: str               # DINLEME | INCELE | YUKSEK ONCELIK | KRITIK CANLI BULGUSU | TEHLIKE (YANGIN/ISI)
    recommended_action: str
    evidence_reasons: List[str]
    hazard_warning: Optional[str]
    nlms_enabled: bool
    nlms_reduction_db: float
    ambient_ref_rms: float
    knock: KnockEventSummary
    sector: SectorEstimate
    void_probe: VoidProbeState
    phone: PassivePhoneState
    raw_preview_ch: List[float]       # Arayüz osiloskopu için ham (gürültülü) temsil kanalı
    clean_preview_ch: List[float]     # Arayüz osiloskopu için NLMS sonrası temiz kanal
    co2_history: List[float]
    sensor_positions: List[Tuple[float, float]]


class RescueFusionEngine:
    def __init__(
        self,
        seismic_source: BaseSeismicSource,
        void_probe: SimVoidProbe,
        phone_scanner: SimPassivePhoneScanner,
        sensor_positions: Sequence[Tuple[float, float]],
        sample_rate_hz: int = 2000,
        bp_low_hz: float = 30.0,
        bp_high_hz: float = 380.0,
        nlms_taps: int = 16,
        nlms_mu: float = 0.22,
        sta_lta_trigger: float = 3.4,
        rhythm_min_knocks: int = 3,
        rhythm_min_interval_s: float = 0.22,
        rhythm_max_interval_s: float = 1.80,
        rhythm_max_cv: float = 0.38,
    ):
        self.seismic = seismic_source
        self.void_probe = void_probe
        self.phone_scanner = phone_scanner
        self.sensor_positions = list(sensor_positions)
        self.fs = int(sample_rate_hz)

        self.nlms_enabled = True
        self._bp_geos = [ButterworthBandpass(bp_low_hz, bp_high_hz, self.fs) for _ in range(4)]
        self._bp_ref = ButterworthBandpass(bp_low_hz, bp_high_hz, self.fs)
        self._nlms_list = [NLMSCanceller(num_taps=nlms_taps, mu=nlms_mu) for _ in range(4)]
        self._knock_detector = RhythmicKnockDetector(
            sample_rate_hz=self.fs,
            trigger_ratio=sta_lta_trigger,
            min_knocks=rhythm_min_knocks,
            min_interval_s=rhythm_min_interval_s,
            max_interval_s=rhythm_max_interval_s,
            max_cv=rhythm_max_cv,
        )
        self._locator = RubbleSectorLocator(self.sensor_positions, grid_size=12, sample_rate_hz=self.fs)

        self._last_active_sector: Optional[SectorEstimate] = None
        self._last_sector_time = -10.0
        self._co2_history: Deque[float] = deque(maxlen=60)

    def calibrate_all_baselines(self) -> None:
        self.void_probe.calibrate_ambient()
        self.phone_scanner.calibrate_baseline()

    def step(self) -> RescueSnapshot:
        blk = self.seismic.read_block()
        dt = max(0.01, len(blk.reference_mic) / float(blk.sample_rate_hz or self.fs))

        # 1) Referans ve 4 jeofona eşleşik bant geçiren süzgeç uygula
        ref_bp = self._bp_ref.process_block(blk.reference_mic)
        geos_bp = [self._bp_geos[i].process_block(blk.geophones[i]) for i in range(4)]

        # 2) NLMS adaptif gürültü iptali
        geos_clean: List[List[float]] = []
        nr_dbs: List[float] = []
        for i in range(4):
            cleaned, nr_db = self._nlms_list[i].process_block(geos_bp[i], ref_bp, enabled=self.nlms_enabled)
            geos_clean.append(cleaned)
            nr_dbs.append(nr_db)
        avg_nr_db = sum(nr_dbs) / len(nr_dbs) if nr_dbs else 0.0

        # 3) STA/LTA darbe ve ritmik insan vuruşu sınıflandırması
        knock = self._knock_detector.process_block(geos_clean)

        # 4) Darbe anında sektör ısı haritasını güncelle ve 4 sn ekranda tut
        if knock.impulse_triggered:
            self._last_active_sector = self._locator.estimate(geos_clean, active_event=True)
            self._last_sector_time = blk.timestamp_s

        if self._last_active_sector is not None and (blk.timestamp_s - self._last_sector_time) <= 4.5:
            sector = self._last_active_sector
        else:
            sector = self._locator.estimate(geos_clean, active_event=False)

        # 5) Boşluk probu (CO2 + Termal) ve Pasif 2.4 GHz Telefon taraması
        probe = self.void_probe.read(dt)
        self._co2_history.append(probe.co2_ppm)
        phone = self.phone_scanner.scan()

        # 6) Şeffaf çoklu sensör kurtarma puanlama
        score = 0
        reasons: List[str] = []
        hazard: Optional[str] = None

        if probe.thermal.fire_hazard:
            hazard = (
                f"YANGIN / SICAK BORU RISKI ({probe.thermal.max_temp_c:.1f} C) — "
                "CO2 ve isi artisi insan kaynakli olmayabilir!"
            )

        if knock.classification == "RITMIK INSAN VURUSU":
            score += 48
            reasons.append(
                f"Sismik: Ritmik insan vurusu ({knock.recent_knock_count} darbe, "
                f"aralik {knock.mean_interval_s:.2f}s) -> {sector.sector_label}"
            )
        elif knock.classification == "DUZENSIZ DARBE":
            score += 18
            reasons.append(f"Sismik: Duzensiz darbe dizisi ({knock.recent_knock_count} darbe) -> {sector.sector_label}")
        elif knock.classification == "TEKIL CITIRTI":
            score += 5
            reasons.append("Sismik: Tekil citirti (enkaz oturmasi olabilir, ek teyit bekleniyor)")

        if probe.co2_alert:
            score += 24
            reasons.append(
                f"Bosluk Probu CO2: +{probe.co2_delta_ppm:.0f} ppm artis ({probe.co2_ppm:.0f} ppm)"
            )

        if probe.thermal.human_candidate:
            score += 24
            reasons.append(
                f"Bosluk Probu Termal: {probe.thermal.max_temp_c:.1f} C vucut isisi adayi "
                f"({probe.thermal.human_blob_pixels} bagli piksel)"
            )

        if phone.detected:
            score += 12
            reasons.append(f"Pasif RF: {phone.status_label}")

        score = min(100, score)

        if hazard and score < 40:
            level = "TEHLIKE (YANGIN/ISI)"
            action = "DİKKAT: Boşlukta aşırı ısı (>43°C) var — yangın/sıcak boru kontrolü yapın!"
        elif score >= 70:
            level = "KRITIK CANLI BULGUSU"
            action = f"ACİL ÖNCELİK: {sector.sector_label if sector.active else 'Mevcut boşluk'} noktasına endoskop kamera ile girip kazı planlayın!"
        elif score >= 40:
            level = "YUKSEK ONCELIK"
            action = (
                f"{sector.sector_label} çevresindeki en yakın çatlaktan CO2+Termal boşluk probunu uzatın."
                if sector.active
                else "Boşluk probu bulgusunu endoskop kamera ve sesli çağrı ile doğrulayın."
            )
        elif score >= 15:
            level = "INCELE"
            action = "Saha sessizliği sağlayıp (jeneratörleri kısarak) 30 sn tekrar dinleme yapın."
        else:
            level = "DINLEME"
            action = "Enkaz dinlemede — jeofonlar aktif, boşluk probu hazır."

        # Arayüz osiloskopu için en aktif jeofon kanalını (veya S2) hafifçe seyreltip gönder
        best_ch = max(range(4), key=lambda i: rms(geos_clean[i]))
        stride = max(1, len(geos_clean[best_ch]) // 100)
        raw_prev = [round(geos_bp[best_ch][i], 4) for i in range(0, len(geos_bp[best_ch]), stride)]
        clean_prev = [round(geos_clean[best_ch][i], 4) for i in range(0, len(geos_clean[best_ch]), stride)]

        return RescueSnapshot(
            timestamp_s=round(blk.timestamp_s, 2),
            priority_score=score,
            priority_level=level,
            recommended_action=action,
            evidence_reasons=reasons,
            hazard_warning=hazard,
            nlms_enabled=self.nlms_enabled,
            nlms_reduction_db=round(avg_nr_db, 1),
            ambient_ref_rms=round(rms(ref_bp), 4),
            knock=knock,
            sector=sector,
            void_probe=probe,
            phone=phone,
            raw_preview_ch=raw_prev,
            clean_preview_ch=clean_prev,
            co2_history=[round(v, 1) for v in self._co2_history],
            sensor_positions=list(self.sensor_positions),
        )

    def close(self) -> None:
        self.seismic.close()
