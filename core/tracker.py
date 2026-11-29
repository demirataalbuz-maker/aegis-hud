"""Sıfır bağımlılıklı 2B sabit-hızlı Kalman filtresi ve çoklu hedef takipçisi.

Görevleri:
- Duvar arkası radar ölçümlerindeki gürültüyü yumuşatmak
- Tek karelik multipath (hayalet) yansımaları min_hits eşiğiyle elemek
- Kafa dönerken veya demir/kolon arkasında kısa sinyal kopmalarında izi korumak
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

from sensors.base import TrackedTarget

Matrix = List[List[float]]


def _mat_mul(a: Matrix, b: Matrix) -> Matrix:
    rows, inner, cols = len(a), len(b), len(b[0])
    out = [[0.0] * cols for _ in range(rows)]
    for i in range(rows):
        ai = a[i]
        oi = out[i]
        for k in range(inner):
            aik = ai[k]
            if aik == 0.0:
                continue
            bk = b[k]
            for j in range(cols):
                oi[j] += aik * bk[j]
    return out


def _mat_add(a: Matrix, b: Matrix) -> Matrix:
    return [[a[i][j] + b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def _mat_sub(a: Matrix, b: Matrix) -> Matrix:
    return [[a[i][j] - b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def _mat_T(a: Matrix) -> Matrix:
    return [[a[r][c] for r in range(len(a))] for c in range(len(a[0]))]


def _inv_2x2(m: Matrix) -> Matrix:
    det = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    if abs(det) < 1e-9:
        det = 1e-9
    inv_det = 1.0 / det
    return [
        [m[1][1] * inv_det, -m[0][1] * inv_det],
        [-m[1][0] * inv_det, m[0][0] * inv_det],
    ]


class _KalmanTrack:
    """Tek bir insan hedefi için [x, y, vx, vy] durumlu 2B Kalman filtresi."""

    H: Matrix = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
    ]
    HT: Matrix = _mat_T(H)
    I4: Matrix = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]

    def __init__(
        self,
        track_id: int,
        x_w: float,
        y_w: float,
        z_w: float,
        process_noise: float,
        measurement_noise: float,
        breathing_bpm: Optional[float] = None,
    ):
        self.track_id = track_id
        self.state: Matrix = [[x_w], [y_w], [0.0], [0.0]]
        self.z_world: float = z_w
        self.P: Matrix = [
            [0.4, 0.0, 0.0, 0.0],
            [0.0, 0.4, 0.0, 0.0],
            [0.0, 0.0, 1.5, 0.0],
            [0.0, 0.0, 0.0, 1.5],
        ]
        self.q = process_noise
        r_var = measurement_noise ** 2
        self.R: Matrix = [[r_var, 0.0], [0.0, r_var]]
        self.hits = 1
        self.misses = 0
        self.breathing_bpm = breathing_bpm
        self.held_by_presence = False

    def predict(self, dt: float) -> None:
        safe_dt = max(0.005, dt)
        F: Matrix = [
            [1.0, 0.0, safe_dt, 0.0],
            [0.0, 1.0, 0.0, safe_dt],
            [0.0, 0.0, 0.96, 0.0],  # Hafif hız sönümlemesi (duran hedeflerde taşmayı önler)
            [0.0, 0.0, 0.0, 0.96],
        ]
        dt2 = safe_dt * safe_dt
        dt3 = dt2 * safe_dt / 2.0
        dt4 = dt2 * dt2 / 4.0
        q2 = self.q * self.q
        Q: Matrix = [
            [dt4 * q2, 0.0, dt3 * q2, 0.0],
            [0.0, dt4 * q2, 0.0, dt3 * q2],
            [dt3 * q2, 0.0, dt2 * q2, 0.0],
            [0.0, dt3 * q2, 0.0, dt2 * q2],
        ]
        self.state = _mat_mul(F, self.state)
        self.P = _mat_add(_mat_mul(_mat_mul(F, self.P), _mat_T(F)), Q)
        self.misses += 1
        self.held_by_presence = False

    def hold_stationary_presence(self) -> None:
        """LD2450 duran kişiyi kaçırdığında yardımcı statik sensör (LD2410C) doğruluyorsa izi tut."""
        self.state[2][0] *= 0.25
        self.state[3][0] *= 0.25
        self.misses = max(0, self.misses - 1)
        self.held_by_presence = True

    def update(self, mx: float, my: float, mz: float, breathing_bpm: Optional[float]) -> None:
        z_vec: Matrix = [[mx], [my]]
        y_innov = _mat_sub(z_vec, _mat_mul(self.H, self.state))
        S = _mat_add(_mat_mul(_mat_mul(self.H, self.P), self.HT), self.R)
        K = _mat_mul(_mat_mul(self.P, self.HT), _inv_2x2(S))

        self.state = _mat_add(self.state, _mat_mul(K, y_innov))
        I_KH = _mat_sub(self.I4, _mat_mul(K, self.H))
        # Joseph formu sayısal kararlılığı korur
        self.P = _mat_add(
            _mat_mul(_mat_mul(I_KH, self.P), _mat_T(I_KH)),
            _mat_mul(_mat_mul(K, self.R), _mat_T(K)),
        )
        self.z_world = 0.7 * self.z_world + 0.3 * mz
        if breathing_bpm is not None:
            self.breathing_bpm = breathing_bpm
        self.hits += 1
        self.misses = 0
        self.held_by_presence = False

    @property
    def pos(self) -> Tuple[float, float]:
        return self.state[0][0], self.state[1][0]

    def to_tracked_target(self, min_hits: int) -> TrackedTarget:
        x, y = self.state[0][0], self.state[1][0]
        vx, vy = self.state[2][0], self.state[3][0]
        speed = math.hypot(vx, vy)
        if self.held_by_presence:
            label = "SABIT VARLIK (LD2410)"
        elif speed >= 0.16:
            label = f"HAREKETLI ({speed:.1f} m/s)"
        elif self.breathing_bpm is not None:
            label = f"NEFES {int(round(self.breathing_bpm))}/dk"
        else:
            label = "YAVAS / SABIT"

        return TrackedTarget(
            track_id=self.track_id,
            x_world=x,
            y_world=y,
            z_world=self.z_world,
            vx_world=vx,
            vy_world=vy,
            distance_m=math.hypot(x, y),
            hits=self.hits,
            misses=self.misses,
            confirmed=self.hits >= min_hits,
            state_label=label,
            breathing_bpm=self.breathing_bpm,
        )


class MultiTargetTracker:
    """En yakın komşu eşleştirme + Kalman filtresi ile çoklu insan takipçisi."""

    def __init__(
        self,
        gate_distance_m: float = 0.9,
        min_hits: int = 3,
        max_misses: int = 10,
        process_noise: float = 0.35,
        measurement_noise: float = 0.18,
    ):
        self.gate_distance_m = gate_distance_m
        self.min_hits = min_hits
        self.max_misses = max_misses
        self.process_noise = process_noise
        self.measurement_noise = measurement_noise
        self._tracks: List[_KalmanTrack] = []
        self._next_id = 1

    def step(
        self,
        dt: float,
        world_measurements: List[Tuple[float, float, float, Optional[float]]],
        allow_new_tracks: bool = True,
        static_presence_range_m: Optional[float] = None,
        presence_range_tolerance_m: float = 0.55,
    ) -> List[TrackedTarget]:
        for trk in self._tracks:
            trk.predict(dt)

        # Tüm geçerli (iz, ölçüm) çiftlerini mesafeye göre sırala
        pairs: List[Tuple[float, int, int]] = []
        for ti, trk in enumerate(self._tracks):
            tx, ty = trk.pos
            for mi, (mx, my, _mz, _bpm) in enumerate(world_measurements):
                dist = math.hypot(mx - tx, my - ty)
                if dist <= self.gate_distance_m:
                    pairs.append((dist, ti, mi))
        pairs.sort(key=lambda item: item[0])

        matched_tracks = set()
        matched_meas = set()
        for _dist, ti, mi in pairs:
            if ti in matched_tracks or mi in matched_meas:
                continue
            mx, my, mz, bpm = world_measurements[mi]
            self._tracks[ti].update(mx, my, mz, bpm)
            matched_tracks.add(ti)
            matched_meas.add(mi)

        # LD2450 duran kişiyi geçici olarak kaçırdıysa ama yardımcı LD2410C aynı mesafede
        # statik varlık doğruluyorsa onaylı izi son konumda tut (yeni X-Y uydurmadan)
        if static_presence_range_m is not None:
            for ti, trk in enumerate(self._tracks):
                if ti in matched_tracks or trk.hits < self.min_hits:
                    continue
                tx, ty = trk.pos
                trk_range = math.hypot(tx, ty)
                if abs(trk_range - static_presence_range_m) <= presence_range_tolerance_m:
                    trk.hold_stationary_presence()

        # Eşleşmeyen ölçümlerden (kafa sabitken) aday iz başlat
        if allow_new_tracks:
            for mi, (mx, my, mz, bpm) in enumerate(world_measurements):
                if mi in matched_meas:
                    continue
                self._tracks.append(
                    _KalmanTrack(
                        track_id=self._next_id,
                        x_w=mx,
                        y_w=my,
                        z_w=mz,
                        process_noise=self.process_noise,
                        measurement_noise=self.measurement_noise,
                        breathing_bpm=bpm,
                    )
                )
                self._next_id += 1

        # Süresi dolan izleri temizle
        self._tracks = [t for t in self._tracks if t.misses <= self.max_misses]

        return [t.to_tracked_target(self.min_hits) for t in self._tracks]
