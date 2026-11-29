"""Koordinat dönüşümleri (Kafa <-> Dünya) ve tek göz HUD iğne deliği (pinhole) izdüşümü."""

from __future__ import annotations

import math
from typing import Tuple

from sensors.base import IMUState, ProjectedTarget, TrackedTarget


def head_to_world(x_h: float, y_h: float, z_h: float, imu: IMUState) -> Tuple[float, float, float]:
    """Radar/kafa çerçevesindeki ölçümü IMU yönelimiyle dünya koordinatlarına çevir."""
    pitch = math.radians(imu.pitch_deg)
    cp, sp = math.cos(pitch), math.sin(pitch)
    y_unpitched = cp * y_h - sp * z_h
    z_w = sp * y_h + cp * z_h

    yaw = math.radians(imu.yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    x_w = c * x_h + s * y_unpitched
    y_w = -s * x_h + c * y_unpitched
    return x_w, y_w, z_w


def world_to_head(x_w: float, y_w: float, z_w: float, imu: IMUState) -> Tuple[float, float, float]:
    """Dünya koordinatındaki hedefi kullanıcının mevcut göz/HUD çerçevesine çevir."""
    yaw = math.radians(imu.yaw_deg)
    c, s = math.cos(yaw), math.sin(yaw)
    x_h = c * x_w - s * y_w
    y_h = s * x_w + c * y_w

    pitch = math.radians(imu.pitch_deg)
    cp, sp = math.cos(pitch), math.sin(pitch)
    y_eye = cp * y_h + sp * z_w
    z_eye = -sp * y_h + cp * z_w
    return x_h, y_eye, z_eye


class HUDProjector:
    """Dünya hedeflerini gözdeki HUD piksel koordinatlarına ve hedef kutusu boyutuna dönüştürür."""

    def __init__(
        self,
        width: int = 640,
        height: int = 480,
        fov_h_deg: float = 60.0,
        fov_v_deg: float = 45.0,
        human_width_m: float = 0.55,
        human_height_m: float = 1.65,
    ):
        self.width = width
        self.height = height
        self.cx = width / 2.0
        self.cy = height / 2.0
        self.fov_h_deg = fov_h_deg
        self.fov_v_deg = fov_v_deg
        self.fx = (width / 2.0) / math.tan(math.radians(fov_h_deg / 2.0))
        self.fy = (height / 2.0) / math.tan(math.radians(fov_v_deg / 2.0))
        self.human_width_m = human_width_m
        self.human_height_m = human_height_m

    def project_track(self, track: TrackedTarget, imu: IMUState) -> ProjectedTarget:
        x_e, y_e, z_e = world_to_head(track.x_world, track.y_world, track.z_world, imu)
        rel_angle_deg = math.degrees(math.atan2(x_e, max(0.05, y_e)))

        if y_e <= 0.15:
            edge = "LEFT" if x_e < 0 else "RIGHT"
            return ProjectedTarget(
                track=track,
                u_px=24.0 if edge == "LEFT" else self.width - 24.0,
                v_px=self.cy,
                box_w_px=36.0,
                box_h_px=72.0,
                in_fov=False,
                edge_direction=edge,
                relative_angle_deg=rel_angle_deg,
            )

        u = self.cx + (x_e / y_e) * self.fx
        v = self.cy - (z_e / y_e) * self.fy
        box_w = max(28.0, min(self.width * 0.45, (self.human_width_m / y_e) * self.fx))
        box_h = max(56.0, min(self.height * 0.78, (self.human_height_m / y_e) * self.fy))

        margin = 18.0
        in_fov = (margin <= u <= self.width - margin) and (margin <= v <= self.height - margin)

        if in_fov:
            edge = "CENTER"
        elif u < margin:
            edge = "LEFT"
        elif u > self.width - margin:
            edge = "RIGHT"
        elif v < margin:
            edge = "UP"
        else:
            edge = "DOWN"

        return ProjectedTarget(
            track=track,
            u_px=u,
            v_px=v,
            box_w_px=box_w,
            box_h_px=box_h,
            in_fov=in_fov,
            edge_direction=edge,
            relative_angle_deg=rel_angle_deg,
        )
