"""Sıfır bağımlılıklı Tkinter Tek Göz HUD & Çift Panelli Masaüstü Hata Ayıklama Arayüzü.

İki canlı görünüm sunar ('M' tuşuyla anlık geçiş):
1. MONOCULAR HUD ('hud')  : Tam siyah (#000000) arka plan — yarı saydam prizmaya (beam splitter)
                            veya AR gözlüğe doğrudan yansıtılmaya hazır yüksek kontrastlı taktik HUD.
2. DESKTOP DEBUG ('debug'): Sol panelde duvar referanslı HUD + sağ panelde kuşbakışı radar haritası
                            (ham noktalar, hayalet elemeler, Kalman izleri) ve canlı RF spektrumu.
"""

from __future__ import annotations

import math
import time
import tkinter as tk
from typing import Any, Dict, Optional

from core.fusion import SensorFusionEngine
from sensors.base import FusedState
from sensors.imu_bno085 import MockIMUSensor
from sensors.radar_ld2450 import MockRadarSensor
from sensors.rf_rtlsdr import MockRFScanner


class AegisHUDApp:
    def __init__(
        self,
        engine: SensorFusionEngine,
        config: Dict[str, Any],
        initial_view: str = "debug",
    ):
        self.engine = engine
        self.config = config
        self.view_mode = initial_view  # "debug" | "hud"

        hud_cfg = config.get("hud", {})
        self.hud_w = int(hud_cfg.get("width", 640))
        self.hud_h = int(hud_cfg.get("height", 480))
        self.fov_h_deg = float(hud_cfg.get("fov_h_deg", 60.0))
        self.wall_distance_m = float(hud_cfg.get("wall_distance_m", 1.2))
        self.max_range_m = float(config.get("radar", {}).get("max_range_m", 6.0))
        self.rf_threshold_db = float(config.get("rf_scanner", {}).get("anomaly_threshold_db", 10.0))
        self.fps = max(10, int(config.get("system", {}).get("fps", 30)))

        self.debug_w = 380
        self._running = True
        self._last_time = time.monotonic()
        self._toast_text = "AegisHUD hazir — 'A/D' kafa cevir, 'M' Tek Goz HUD modu"
        self._toast_until = time.monotonic() + 5.0

        self.root = tk.Tk()
        self.root.title("AegisHUD — Duvar Arkasi Canli & Elektronik Algilama")
        self.root.configure(bg="#000000")
        self.root.resizable(False, False)

        self.container = tk.Frame(self.root, bg="#000000")
        self.container.pack(fill=tk.BOTH, expand=True)

        self.hud_canvas = tk.Canvas(
            self.container,
            width=self.hud_w,
            height=self.hud_h,
            bg="#000000",
            highlightthickness=0,
        )
        self.hud_canvas.pack(side=tk.LEFT)

        self.debug_canvas = tk.Canvas(
            self.container,
            width=self.debug_w,
            height=self.hud_h,
            bg="#080C10",
            highlightthickness=1,
            highlightbackground="#1E2B38",
        )
        if self.view_mode == "debug":
            self.debug_canvas.pack(side=tk.LEFT)

        self.status_bar = tk.Label(
            self.root,
            text=(
                "[A/D] Kafa Cevir  [W/S] Yukari/Asagi  [R] Ortala  [M] HUD/Debug  "
                "[E] Elektronik  [N] NLJD (2f0/3f0)  [J] 2.4GHz Jammer  [G] Hayalet  [C] Kalibre  [Q] Cikis"
            ),
            bg="#0B1117",
            fg="#8AA4B8",
            font=("Menlo", 10),
            pady=6,
        )
        if self.view_mode == "debug":
            self.status_bar.pack(fill=tk.X)

        self._bind_keys()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _show_toast(self, msg: str, duration: float = 2.6) -> None:
        self._toast_text = msg
        self._toast_until = time.monotonic() + duration

    def _bind_keys(self) -> None:
        self.root.bind("<KeyPress>", self._on_key)

    def _on_key(self, event: tk.Event) -> None:
        key = event.keysym.lower()

        if key in ("q", "escape"):
            self._on_close()
            return

        if key == "m":
            self.view_mode = "hud" if self.view_mode == "debug" else "debug"
            if self.view_mode == "hud":
                self.debug_canvas.pack_forget()
                self.status_bar.pack_forget()
                self._show_toast("MONOCULAR HUD MODU (Tam siyah / prizma hazir)", 2.2)
            else:
                self.debug_canvas.pack(side=tk.LEFT)
                self.status_bar.pack(fill=tk.X)
                self._show_toast("DESKTOP DEBUG MODU (Radar haritasi + RF spektrum)", 2.2)
            return

        # IMU klavye kontrolleri (simülatör modunda)
        if isinstance(self.engine.imu, MockIMUSensor):
            if key in ("a", "left"):
                self.engine.imu.nudge(delta_yaw_deg=-5.0)
            elif key in ("d", "right"):
                self.engine.imu.nudge(delta_yaw_deg=5.0)
            elif key in ("w", "up"):
                self.engine.imu.nudge(delta_pitch_deg=3.0)
            elif key in ("s", "down"):
                self.engine.imu.nudge(delta_pitch_deg=-3.0)
            elif key == "r":
                self.engine.imu.recenter()
                self._show_toast("Kafa yonu sifirlandi (0 deg)")

        if key == "e" and isinstance(self.engine.rf_scanner, MockRFScanner):
            active = self.engine.rf_scanner.toggle_device()
            self._show_toast(f"Gizli elektronik cihaz: {'ACIK' if active else 'KAPALI'}")

        if key == "n" and isinstance(self.engine.rf_scanner, MockRFScanner):
            if not self.engine.rf_scanner.nljd_mode:
                self.engine.rf_scanner.nljd_mode = True
                self.engine.rf_scanner.nljd_is_semiconductor = True
                self._show_toast("NLJD Modu: YARI ILETKEN (2f0 > 3f0)")
            elif self.engine.rf_scanner.nljd_is_semiconductor:
                self.engine.rf_scanner.nljd_is_semiconductor = False
                self._show_toast("NLJD Modu: PASLI METAL / DEMIR (3f0 > 2f0)")
            else:
                self.engine.rf_scanner.nljd_mode = False
                self._show_toast("NLJD Modu: KAPALI")

        if key == "j" and isinstance(self.engine.rf_scanner, MockRFScanner):
            jam = self.engine.rf_scanner.toggle_jammer()
            self._show_toast(
                "2.4 GHz JAMMER AKTIF — 24/60GHz radar & kablolu HUD etkilenmedi!"
                if jam
                else "2.4 GHz Jammer kapatildi"
            )

        if key == "g" and isinstance(self.engine.radar, MockRadarSensor):
            self.engine.radar.inject_ghost(1)
            self._show_toast("Tek karelik multipath hayalet yansima eklendi (Kalman eliyor)")

        if key == "c":
            self.engine.rf_scanner.calibrate_baseline()
            self._show_toast("RF taban gurultusu yeniden kalibre edildi")

    def _on_close(self) -> None:
        self._running = False
        self.engine.close()
        self.root.destroy()

    def _draw_hud(self, state: FusedState) -> None:
        c = self.hud_canvas
        c.delete("all")
        w, h = self.hud_w, self.hud_h
        cx, cy = w / 2.0, h / 2.0

        # Debug modunda arka planda hafif duvar perspektifi göster; HUD modunda tam siyah (#000000)
        if self.view_mode == "debug":
            c.create_rectangle(0, 0, w, h, fill="#05080C", outline="")
            # Duvar yüzeyi hafif ızgara
            for x in range(40, w, 60):
                c.create_line(x, 60, x, h - 55, fill="#0E1720", dash=(2, 4))
            for y in range(70, h - 50, 60):
                c.create_line(20, y, w - 20, y, fill="#0E1720", dash=(2, 4))
            c.create_text(
                cx,
                h - 68,
                text=f"DUVAR YUZEYI (~{self.wall_distance_m:.1f}m) — RADAR ARKASINI TARIYOR",
                fill="#294256",
                font=("Menlo", 9),
            )

        # 1) Üst Pusula Şeridi (IMU Yaw)
        c.create_line(90, 34, w - 90, 34, fill="#00E676", width=1)
        yaw = state.imu.yaw_deg
        px_per_deg = 5.0
        for deg in range(-90, 95, 5):
            dx = (deg - yaw) * px_per_deg
            tx = cx + dx
            if 92 <= tx <= w - 92:
                major = deg % 15 == 0
                tick_h = 10 if major else 5
                c.create_line(tx, 34, tx, 34 - tick_h, fill="#00E676", width=1)
                if major:
                    c.create_text(tx, 16, text=f"{deg:+d}", fill="#00E676", font=("Menlo", 9))
        # Merkez pusula üçgeni
        c.create_polygon(cx, 35, cx - 5, 43, cx + 5, 43, fill="#00E676")
        c.create_text(
            cx,
            54,
            text=f"YAW {yaw:+.1f} deg | PITCH {state.imu.pitch_deg:+.1f} deg",
            fill="#69F0AE",
            font=("Menlo", 9),
        )

        # 2) Merkez Nişangâh ve Kafa Sabitleme Kilidi (LOCKED / STABILIZING)
        locked = state.lock_state == "LOCKED"
        reticle_color = "#00E676" if locked else "#FFB300"
        r = 16
        c.create_line(cx - r, cy, cx - 6, cy, fill=reticle_color, width=1)
        c.create_line(cx + 6, cy, cx + r, cy, fill=reticle_color, width=1)
        c.create_line(cx, cy - r, cx, cy - 6, fill=reticle_color, width=1)
        c.create_line(cx, cy + 6, cx, cy + r, fill=reticle_color, width=1)

        if not locked:
            extent = max(10.0, state.lock_progress * 355.0)
            c.create_arc(
                cx - 24,
                cy - 24,
                cx + 24,
                cy + 24,
                start=90,
                extent=-extent,
                style=tk.ARC,
                outline="#FFB300",
                width=2,
            )
            c.create_text(
                cx,
                cy + 36,
                text="STABILIZE EDILIYOR...",
                fill="#FFB300",
                font=("Menlo", 9, "bold"),
            )

        # 3) Duvar Arkası İnsan Hedef Kutuları (Kırmızı Taktik Köşeler)
        pulse = 0.5 + 0.5 * math.sin(state.timestamp * 6.0)
        for pt in state.projected:
            trk = pt.track
            if pt.in_fov:
                x0 = pt.u_px - pt.box_w_px / 2.0
                y0 = pt.v_px - pt.box_h_px / 2.0
                x1 = pt.u_px + pt.box_w_px / 2.0
                y1 = pt.v_px + pt.box_h_px / 2.0
                corner = max(10.0, min(20.0, pt.box_w_px * 0.28))

                color = "#FF3B30" if locked else "#FF8A65"
                # 4 köşe parantezi
                lines = [
                    (x0, y0, x0 + corner, y0), (x0, y0, x0, y0 + corner),
                    (x1, y0, x1 - corner, y0), (x1, y0, x1, y0 + corner),
                    (x0, y1, x0 + corner, y1), (x0, y1, x0, y1 - corner),
                    (x1, y1, x1 - corner, y1), (x1, y1, x1, y1 - corner),
                ]
                for lx0, ly0, lx1, ly1 in lines:
                    c.create_line(lx0, ly0, lx1, ly1, fill=color, width=2)

                # Merkez canlılık noktası (nefes/hareket nabzı)
                dot_r = 3.0 + 2.0 * pulse
                c.create_oval(
                    pt.u_px - dot_r,
                    pt.v_px - dot_r,
                    pt.u_px + dot_r,
                    pt.v_px + dot_r,
                    fill=color,
                    outline="",
                )
                # Üst etiket: ID + mesafe
                c.create_text(
                    pt.u_px,
                    max(68, y0 - 12),
                    text=f"CANLI #{trk.track_id}  {trk.distance_m:.2f}m",
                    fill="#FF5252",
                    font=("Menlo", 10, "bold"),
                )
                # Alt etiket: hareket / nefes
                c.create_text(
                    pt.u_px,
                    min(h - 90, y1 + 12),
                    text=f"{trk.state_label}",
                    fill="#FFCDD2",
                    font=("Menlo", 9),
                )
            else:
                # Görüş alanı dışındaysa kenarda yön oku göster
                if pt.edge_direction == "LEFT":
                    c.create_text(
                        52,
                        max(90, min(h - 110, pt.v_px)),
                        text=f"<< #{trk.track_id} {trk.distance_m:.1f}m",
                        fill="#FF5252",
                        font=("Menlo", 10, "bold"),
                    )
                elif pt.edge_direction == "RIGHT":
                    c.create_text(
                        w - 58,
                        max(90, min(h - 110, pt.v_px)),
                        text=f"#{trk.track_id} {trk.distance_m:.1f}m >>",
                        fill="#FF5252",
                        font=("Menlo", 10, "bold"),
                    )

        # 4) Sol Üst: Sistem & Kilit Durumu
        c.create_text(
            14,
            18,
            anchor="w",
            text=f"AEGIS-HUD [{self.view_mode.upper()}]",
            fill="#00E676",
            font=("Menlo", 10, "bold"),
        )
        c.create_text(
            14,
            36,
            anchor="w",
            text=f"KILIT: {state.lock_state} | CANLI: {len(state.projected)}",
            fill=reticle_color,
            font=("Menlo", 9),
        )

        # 5) Sol Alt: Kablolu Bağlantı / 2.4 GHz Parazit Durumu
        rf = state.rf_alert
        if rf.jammer_detected:
            c.create_rectangle(12, h - 54, 326, h - 12, fill="#2A1200", outline="#FF6D00", width=1)
            c.create_text(
                20,
                h - 40,
                anchor="w",
                text="2.4 GHz BANDINDA PARAZIT ALGILANDI!",
                fill="#FF9100",
                font=("Menlo", 9, "bold"),
            )
            c.create_text(
                20,
                h - 23,
                anchor="w",
                text="KABLOLU HUD + 24GHz RADAR ETKILENMEDI",
                fill="#00E676",
                font=("Menlo", 8),
            )
        else:
            c.create_text(
                14,
                h - 24,
                anchor="w",
                text="WI-FI/BT YOK | KABLOLU HUD BAGLANTISI",
                fill="#00C853",
                font=("Menlo", 9),
            )

        # 6) Sağ Alt: Elektronik / RF Tarama Paneli
        box_x0, box_y0, box_x1, box_y1 = w - 252, h - 78, w - 12, h - 12
        border = "#FFD600" if rf.detected else "#2E4052"
        c.create_rectangle(box_x0, box_y0, box_x1, box_y1, fill="#090900" if rf.detected else "#000000", outline=border, width=1)

        title_color = "#FFD600" if rf.detected else "#78909C"
        c.create_text(
            box_x0 + 8,
            box_y0 + 13,
            anchor="w",
            text=f"RF/ELEKTRONIK: {rf.source_type}",
            fill=title_color,
            font=("Menlo", 8, "bold"),
        )
        detail = f"{rf.freq_mhz:.1f} MHz | +{rf.delta_db:.1f} dB"
        if rf.harmonic_2f_db is not None and rf.harmonic_3f_db is not None:
            detail = f"2f0:{rf.harmonic_2f_db:.1f}dB  3f0:{rf.harmonic_3f_db:.1f}dB"
        c.create_text(
            box_x0 + 8,
            box_y0 + 30,
            anchor="w",
            text=detail,
            fill="#FFF59D" if rf.detected else "#607D8B",
            font=("Menlo", 8),
        )

        # Yakınlık / Sinyal Gücü Çubuğu
        bar_x0, bar_y0, bar_x1, bar_y1 = box_x0 + 8, box_y0 + 44, box_x1 - 8, box_y0 + 56
        c.create_rectangle(bar_x0, bar_y0, bar_x1, bar_y1, fill="#141A20", outline="#37474F")
        fill_w = (bar_x1 - bar_x0) * (rf.proximity_pct / 100.0)
        if fill_w > 1:
            bar_col = "#FFAB00" if rf.proximity_pct < 75 else "#FF3D00"
            c.create_rectangle(bar_x0, bar_y0, bar_x0 + fill_w, bar_y1, fill=bar_col, outline="")

        if rf.detected and rf.bearing_deg is not None:
            rel = rf.bearing_deg - state.imu.yaw_deg
            hint = "TAM KARSIDA" if abs(rel) < 6 else ("SAGA DON >>" if rel > 0 else "<< SOLA DON")
            c.create_text(
                box_x1 - 8,
                box_y0 + 30,
                anchor="e",
                text=hint,
                fill="#FFD600",
                font=("Menlo", 8, "bold"),
            )

        # Geçici bilgilendirme mesajı
        if time.monotonic() < self._toast_until:
            c.create_text(
                cx,
                h - 90,
                text=self._toast_text,
                fill="#80D8FF",
                font=("Menlo", 9),
            )

    def _draw_debug_panel(self, state: FusedState) -> None:
        if self.view_mode != "debug":
            return
        c = self.debug_canvas
        c.delete("all")
        w, h = self.debug_w, self.hud_h

        # --- Üst Bölüm: Kuşbakışı Radar Haritası ---
        map_h = 310
        ox, oy = w / 2.0, map_h - 24.0
        scale = (map_h - 56.0) / self.max_range_m  # piksel / metre

        c.create_text(12, 16, anchor="w", text="KUSBAKISI RADAR HARITASI (DUNYA)", fill="#80CBC4", font=("Menlo", 9, "bold"))

        # Mesafe halkaları
        for dist_m in range(1, int(self.max_range_m) + 1):
            rad = dist_m * scale
            c.create_arc(
                ox - rad, oy - rad, ox + rad, oy + rad,
                start=20, extent=140, style=tk.ARC, outline="#182633"
            )
            c.create_text(ox + 6, oy - rad + 8, anchor="w", text=f"{dist_m}m", fill="#39536A", font=("Menlo", 8))

        # Test duvarı çizgisi
        wall_y = oy - self.wall_distance_m * scale
        c.create_line(18, wall_y, w - 18, wall_y, fill="#455A64", width=4)
        c.create_text(w - 22, wall_y - 9, anchor="e", text="DUVAR", fill="#78909C", font=("Menlo", 8, "bold"))

        # Kafa görüş konisi (FOV)
        half_fov = self.fov_h_deg / 2.0
        for edge_deg in (state.imu.yaw_deg - half_fov, state.imu.yaw_deg + half_fov):
            rad_ang = math.radians(edge_deg)
            ex = ox + math.sin(rad_ang) * self.max_range_m * scale
            ey = oy - math.cos(rad_ang) * self.max_range_m * scale
            c.create_line(ox, oy, ex, ey, fill="#1E4D3A", dash=(4, 3))

        # RF cihaz yön çizgisi (tespit varsa)
        if state.rf_alert.detected and state.rf_alert.bearing_deg is not None:
            b_rad = math.radians(state.rf_alert.bearing_deg)
            bx = ox + math.sin(b_rad) * (self.max_range_m * 0.85) * scale
            by = oy - math.cos(b_rad) * (self.max_range_m * 0.85) * scale
            c.create_line(ox, oy, bx, by, fill="#FFD600", width=1, dash=(3, 3))
            c.create_text(bx, by, text="RF*", fill="#FFD600", font=("Menlo", 8, "bold"))

        # Ham radar ölçümleri (gürültülü camgöbeği + hayaletler mor X)
        for rx, ry, is_ghost in state.raw_world_points:
            px = ox + rx * scale
            py = oy - ry * scale
            if is_ghost:
                c.create_text(px, py, text="x", fill="#E040FB", font=("Menlo", 10, "bold"))
            else:
                c.create_oval(px - 3, py - 3, px + 3, py + 3, fill="#40C4FF", outline="")

        # Kalman onaylı izler (kırmızı çember + hız vektörü)
        for trk in state.tracks:
            px = ox + trk.x_world * scale
            py = oy - trk.y_world * scale
            col = "#FF3B30" if trk.confirmed else "#78909C"
            c.create_oval(px - 7, py - 7, px + 7, py + 7, outline=col, width=2)
            c.create_line(px, py, px + trk.vx_world * scale * 0.6, py - trk.vy_world * scale * 0.6, fill="#FF8A80", width=2)
            c.create_text(px + 10, py - 8, anchor="w", text=f"#{trk.track_id}", fill=col, font=("Menlo", 8, "bold"))

        # Kullanıcı konumu
        c.create_polygon(ox, oy - 7, ox - 6, oy + 6, ox + 6, oy + 6, fill="#00E676")

        # --- Alt Bölüm: Canlı RF Spektrumu (dB farkı) ---
        spec_top = map_h + 12
        spec_bot = h - 22
        c.create_line(10, map_h + 2, w - 10, map_h + 2, fill="#1E2B38")
        c.create_text(
            12,
            spec_top + 6,
            anchor="w",
            text=f"CANLI RF SPEKTRUMU (ESIK: +{self.rf_threshold_db:.0f} dB)",
            fill="#FFD54F",
            font=("Menlo", 9, "bold"),
        )

        bins = state.rf_alert.spectrum_bins
        if bins:
            chart_top = spec_top + 24
            chart_bot = spec_bot
            chart_h = chart_bot - chart_top
            max_db = 30.0
            bar_w = (w - 32.0) / len(bins)

            # Eşik çizgisi (+10 dB)
            thresh_y = chart_bot - (self.rf_threshold_db / max_db) * chart_h
            c.create_line(16, thresh_y, w - 16, thresh_y, fill="#FFAB00", dash=(3, 3))

            for idx, val_db in enumerate(bins):
                clamped = max(0.0, min(max_db, val_db))
                bh = (clamped / max_db) * chart_h
                bx0 = 16 + idx * bar_w
                bx1 = bx0 + max(2.0, bar_w - 2.0)
                col = "#FF3D00" if val_db >= self.rf_threshold_db else "#26A69A"
                c.create_rectangle(bx0, chart_bot - bh, bx1, chart_bot, fill=col, outline="")

    def _tick(self) -> None:
        if not self._running:
            return
        now = time.monotonic()
        dt = max(0.005, min(0.1, now - self._last_time))
        self._last_time = now

        state = self.engine.step(dt)
        self._draw_hud(state)
        self._draw_debug_panel(state)

        delay_ms = max(10, int(1000 / self.fps))
        self.root.after(delay_ms, self._tick)

    def run(self) -> None:
        self._tick()
        self.root.mainloop()
