"""4+1 kanallı sismik/akustik dizi sürücüleri: WAV kayıt/oynatma, canlı ses kartı ve simülatör.

Kanal düzeni (5 eşzamanlı kanal):
    Kanal 0..3 : Enkazın 4 köşesindeki jeofonlar (S1, S2, S3, S4)
    Kanal 4    : Enkaz üstünde havaya dönük çevre gürültüsü referans mikrofonu (NLMS için)
"""

from __future__ import annotations

import math
import random
import struct
import wave
from abc import ABC, abstractmethod
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Sequence, Tuple


@dataclass
class SeismicBlock:
    geophones: List[List[float]]   # 4 x block_size
    reference_mic: List[float]     # block_size
    sample_rate_hz: int
    timestamp_s: float


class BaseSeismicSource(ABC):
    @abstractmethod
    def read_block(self) -> SeismicBlock:
        """Eşzamanlı 4+1 kanal blok verisi döndür."""

    def close(self) -> None:
        pass


class SimSeismicArray(BaseSeismicSource):
    """Kırık betonarme enkazda vuruş, çıtırtı ve dış ortam jeneratör/konuşma gürültüsü simülatörü."""

    def __init__(
        self,
        sensor_positions: Sequence[Tuple[float, float]],
        sample_rate_hz: int = 2000,
        block_size: int = 200,
        seed: Optional[int] = 42,
    ):
        self.sensor_positions = list(sensor_positions)
        self.fs = int(sample_rate_hz)
        self.block_size = int(block_size)
        self._rng = random.Random(seed)
        self._sample_cursor = 0

        # Enkaz içi etkili ortalama yayılım hızı (kırık molozda ~600 m/s civarı heterojen)
        self._effective_speed_mps = 600.0
        self.ambient_noise_enabled = True

        # Planlanmış yer altı darbe listesi: (baslangic_s, x_m, y_m, genlik, freq_hz)
        self._scheduled_impulses: List[Tuple[float, float, float, float, float]] = []

        # Dış gürültünün her jeofona sızma gecikmesi (örnek) ve kuplaj katsayısı
        self._noise_delays = [2, 4, 3, 5]
        self._noise_gains = [0.68, 0.74, 0.62, 0.71]
        self._ref_history: List[float] = [0.0] * 12

    @property
    def current_time_s(self) -> float:
        return self._sample_cursor / self.fs

    def trigger_human_knock_sequence(
        self,
        x_m: float = 3.2,
        y_m: float = 0.9,
        knocks: int = 3,
        interval_s: float = 0.55,
        amplitude: float = 0.55,
    ) -> None:
        """Kazazedenin boruya/betona ritmik 3'lü vuruşunu (tık-tık-tık) planla."""
        t0 = self.current_time_s + 0.05
        for i in range(knocks):
            jitter = self._rng.uniform(-0.02, 0.02)
            self._scheduled_impulses.append((t0 + i * interval_s + jitter, x_m, y_m, amplitude, 135.0))

    def trigger_rubble_crack(self, x_m: float = 1.4, y_m: float = 2.8, amplitude: float = 0.45) -> None:
        """Enkaz oturmasından kaynaklı tekil rastgele çıtırtı (1 darbe) planla."""
        t0 = self.current_time_s + 0.04
        self._scheduled_impulses.append((t0, x_m, y_m, amplitude, 240.0))

    def read_block(self) -> SeismicBlock:
        n = self.block_size
        num_geo = len(self.sensor_positions)
        geos = [[0.0] * n for _ in range(num_geo)]
        ref = [0.0] * n

        t_start = self._sample_cursor / self.fs
        # Süresi geçmiş eski darbeleri temizle
        self._scheduled_impulses = [
            imp for imp in self._scheduled_impulses if (t_start - imp[0]) < 0.4
        ]

        for i in range(n):
            t = (self._sample_cursor + i) / self.fs

            # 1) Dış ortam gürültüsü (jeneratör 50/100/150 Hz + rüzgâr/konuşma bandı)
            if self.ambient_noise_enabled:
                r_val = (
                    0.22 * math.sin(2.0 * math.pi * 50.0 * t)
                    + 0.16 * math.sin(2.0 * math.pi * 100.0 * t + 0.4)
                    + 0.11 * math.sin(2.0 * math.pi * 173.0 * t + 1.1)
                    + self._rng.gauss(0.0, 0.09)
                )
            else:
                r_val = self._rng.gauss(0.0, 0.004)
            ref[i] = r_val

            self._ref_history.insert(0, r_val)
            if len(self._ref_history) > 12:
                self._ref_history.pop()

            # 2) Her jeofon kanalı = taban gürültüsü + dış ortam sızıntısı + yer altı darbeleri
            for ch in range(num_geo):
                delay = self._noise_delays[ch % len(self._noise_delays)]
                gain = self._noise_gains[ch % len(self._noise_gains)]
                val = self._rng.gauss(0.0, 0.006) + gain * self._ref_history[delay]

                sx, sy = self.sensor_positions[ch]
                for imp_t0, ix, iy, amp, f0 in self._scheduled_impulses:
                    dist = math.hypot(sx - ix, sy - iy)
                    arrival = imp_t0 + dist / self._effective_speed_mps
                    dt = t - arrival
                    if 0.0 <= dt <= 0.08:
                        atten = 1.0 / (0.65 + dist)
                        env = math.exp(-dt * 48.0)
                        wavelet = math.sin(2.0 * math.pi * f0 * dt) + 0.45 * math.sin(2.0 * math.pi * (f0 * 1.8) * dt)
                        val += amp * atten * env * wavelet

                geos[ch][i] = max(-0.99, min(0.99, val))

        self._sample_cursor += n
        return SeismicBlock(
            geophones=geos,
            reference_mic=ref,
            sample_rate_hz=self.fs,
            timestamp_s=self._sample_cursor / self.fs,
        )


class WavSeismicRecorder(BaseSeismicSource):
    """Herhangi bir 4+1 sismik kaynağı standart 5 kanallı 16-bit PCM .wav olarak kaydeder."""

    def __init__(self, inner: BaseSeismicSource, wav_path: str | Path, sample_rate_hz: int = 2000):
        self._inner = inner
        self._path = Path(wav_path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._wav = wave.open(str(self._path), "wb")
        self._wav.setnchannels(5)
        self._wav.setsampwidth(2)  # 16-bit signed PCM
        self._wav.setframerate(int(sample_rate_hz))

    def read_block(self) -> SeismicBlock:
        blk = self._inner.read_block()
        n = len(blk.reference_mic)
        interleaved: List[int] = []
        for i in range(n):
            for ch in range(4):
                sample = blk.geophones[ch][i] if ch < len(blk.geophones) else 0.0
                interleaved.append(max(-32767, min(32767, int(round(sample * 32767.0)))))
            interleaved.append(max(-32767, min(32767, int(round(blk.reference_mic[i] * 32767.0)))))
        self._wav.writeframes(struct.pack(f"<{len(interleaved)}h", *interleaved))
        return blk

    def close(self) -> None:
        try:
            self._wav.close()
        finally:
            self._inner.close()


class WavSeismicReplayer(BaseSeismicSource):
    """Gerçek sahadan kaydedilmiş 5 kanallı 16-bit PCM .wav dosyasını blok blok oynatır."""

    def __init__(self, wav_path: str | Path, block_size: int = 200, loop: bool = True):
        self._path = Path(wav_path)
        self._block_size = int(block_size)
        self._loop = loop
        self._wav = wave.open(str(self._path), "rb")
        if self._wav.getnchannels() != 5 or self._wav.getsampwidth() != 2:
            raise ValueError("Beklenen WAV formatı: 5 kanal (4 jeofon + 1 referans), 16-bit PCM")
        self.fs = self._wav.getframerate()
        self._cursor = 0

    def read_block(self) -> SeismicBlock:
        raw = self._wav.readframes(self._block_size)
        if not raw and self._loop:
            self._wav.rewind()
            raw = self._wav.readframes(self._block_size)

        frame_count = len(raw) // (5 * 2)
        if frame_count == 0:
            return SeismicBlock([[0.0] * self._block_size for _ in range(4)], [0.0] * self._block_size, self.fs, self._cursor / self.fs)

        ints = struct.unpack(f"<{frame_count * 5}h", raw)
        geos = [[0.0] * frame_count for _ in range(4)]
        ref = [0.0] * frame_count
        for i in range(frame_count):
            base = i * 5
            for ch in range(4):
                geos[ch][i] = ints[base + ch] / 32767.0
            ref[i] = ints[base + 4] / 32767.0

        self._cursor += frame_count
        return SeismicBlock(geos, ref, self.fs, self._cursor / self.fs)

    def close(self) -> None:
        self._wav.close()


class LiveSoundDeviceSeismicArray(BaseSeismicSource):
    """Çok kanallı USB ses arayüzü (5+ kanal) üzerinden gerçek zamanlı sismik okuyucu."""

    def __init__(self, sample_rate_hz: int = 8000, block_size: int = 800, device: Optional[int] = None):
        try:
            import sounddevice as sd  # type: ignore
        except ImportError as exc:
            raise RuntimeError("Canlı çok kanallı ses arayüzü için 'sounddevice' gerekli: pip install sounddevice") from exc

        self.fs = int(sample_rate_hz)
        self.block_size = int(block_size)
        self._stream = sd.InputStream(
            samplerate=self.fs,
            blocksize=self.block_size,
            channels=5,
            dtype="float32",
            device=device,
        )
        self._stream.start()
        self._cursor = 0

    def read_block(self) -> SeismicBlock:
        data, _overflow = self._stream.read(self.block_size)
        n = len(data)
        geos = [[float(data[i][ch]) for i in range(n)] for ch in range(4)]
        ref = [float(data[i][4]) for i in range(n)]
        self._cursor += n
        return SeismicBlock(geos, ref, self.fs, self._cursor / self.fs)

    def close(self) -> None:
        self._stream.stop()
        self._stream.close()
