"""Gerçek HLK-LD2450 radar oturumlarını JSONL olarak kaydetme ve tekrar oynatma (Replay).

Gerçek duvar/kapı arkasında sabit duran LD2450 ile alınan ölçümleri diske kaydedip
simülatör yerine gerçek dünya verisiyle algoritmayı ve testleri doğrulamak için kullanılır.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import List

from .base import BaseRadarSensor, IMUState, RadarMeasurement


class RecordingRadarWrapper(BaseRadarSensor):
    """Mevcut bir radar sensörünü sarar ve her kareyi JSONL dosyasına kaydeder."""

    def __init__(self, inner: BaseRadarSensor, output_path: str | Path):
        self._inner = inner
        self._path = Path(output_path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self._path.open("w", encoding="utf-8")
        self._elapsed = 0.0

    def read_measurements(self, dt: float, imu: IMUState) -> List[RadarMeasurement]:
        self._elapsed += max(0.001, dt)
        measurements = self._inner.read_measurements(dt, imu)
        record = {
            "t": round(self._elapsed, 4),
            "targets": [
                {
                    "x_m": round(m.x_m, 4),
                    "y_m": round(m.y_m, 4),
                    "z_m": round(m.z_m, 4),
                    "speed_mps": round(m.speed_mps, 3),
                    "signal_strength": round(m.signal_strength, 3),
                }
                for m in measurements
            ],
        }
        self._fp.write(json.dumps(record) + "\n")
        self._fp.flush()
        return measurements

    def close(self) -> None:
        try:
            self._fp.close()
        finally:
            self._inner.close()


class ReplayRadarSensor(BaseRadarSensor):
    """Daha önce JSONL olarak kaydedilmiş gerçek radar oturumunu döngüsel olarak oynatır."""

    def __init__(self, input_path: str | Path, loop: bool = True):
        self._path = Path(input_path)
        self._loop = loop
        self._frames: List[List[RadarMeasurement]] = []
        with self._path.open("r", encoding="utf-8") as fp:
            for line in fp:
                line = line.strip()
                if not line:
                    continue
                obj = json.loads(line)
                frame_targets = [
                    RadarMeasurement(
                        x_m=float(t["x_m"]),
                        y_m=float(t["y_m"]),
                        z_m=float(t.get("z_m", 0.0)),
                        speed_mps=float(t.get("speed_mps", 0.0)),
                        signal_strength=float(t.get("signal_strength", 1.0)),
                        breathing_bpm=None,
                    )
                    for t in obj.get("targets", [])
                ]
                self._frames.append(frame_targets)
        self._index = 0

    @property
    def frame_count(self) -> int:
        return len(self._frames)

    def read_measurements(self, dt: float, imu: IMUState) -> List[RadarMeasurement]:
        if not self._frames:
            return []
        if self._index >= len(self._frames):
            if self._loop:
                self._index = 0
            else:
                return []
        frame = self._frames[self._index]
        self._index += 1
        return list(frame)
