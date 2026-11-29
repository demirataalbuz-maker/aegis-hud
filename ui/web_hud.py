"""Sıfır bağımlılıklı yerleşik HTML5 Canvas Tek Göz HUD & Masaüstü Debug Web Sunucusu.

Python standart kütüphanesi (http.server + json) ile çalışır; _tkinter veya OpenCV
kurulu olmayan sistemlerde bile tarayıcıda 30 FPS canlı taktik HUD sunar.
"""

from __future__ import annotations

import json
import threading
import time
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict

from core.fusion import SensorFusionEngine
from sensors.base import FusedState
from sensors.imu_bno085 import MockIMUSensor
from sensors.radar_ld2450 import MockRadarSensor
from sensors.rf_rtlsdr import MockRFScanner


def serialize_state(state: FusedState, config: Dict[str, Any]) -> Dict[str, Any]:
    """FusedState nesnesini Web HUD için JSON sözlüğüne dönüştür."""
    hud_cfg = config.get("hud", {})
    radar_cfg = config.get("radar", {})
    rf_cfg = config.get("rf_scanner", {})
    return {
        "timestamp": round(state.timestamp, 3),
        "config": {
            "width": int(hud_cfg.get("width", 640)),
            "height": int(hud_cfg.get("height", 480)),
            "fov_h_deg": float(hud_cfg.get("fov_h_deg", 60.0)),
            "wall_distance_m": float(hud_cfg.get("wall_distance_m", 1.2)),
            "max_range_m": float(radar_cfg.get("max_range_m", 6.0)),
            "rf_threshold_db": float(rf_cfg.get("anomaly_threshold_db", 10.0)),
        },
        "imu": {
            "yaw_deg": round(state.imu.yaw_deg, 2),
            "pitch_deg": round(state.imu.pitch_deg, 2),
            "yaw_rate_dps": round(state.imu.yaw_rate_dps, 1),
        },
        "lock_state": state.lock_state,
        "lock_progress": round(state.lock_progress, 3),
        "mount_mode": state.mount_mode,
        "raw_world_points": [
            {"x": round(x, 3), "y": round(y, 3), "ghost": bool(g)}
            for x, y, g in state.raw_world_points
        ],
        "tracks": [
            {
                "id": t.track_id,
                "x": round(t.x_world, 3),
                "y": round(t.y_world, 3),
                "vx": round(t.vx_world, 3),
                "vy": round(t.vy_world, 3),
                "distance_m": round(t.distance_m, 2),
                "confirmed": t.confirmed,
                "state_label": t.state_label,
            }
            for t in state.tracks
        ],
        "projected": [
            {
                "id": p.track.track_id,
                "distance_m": round(p.track.distance_m, 2),
                "state_label": p.track.state_label,
                "u": round(p.u_px, 1),
                "v": round(p.v_px, 1),
                "w": round(p.box_w_px, 1),
                "h": round(p.box_h_px, 1),
                "in_fov": p.in_fov,
                "edge": p.edge_direction,
            }
            for p in state.projected
        ],
        "rf_alert": {
            "detected": state.rf_alert.detected,
            "freq_mhz": state.rf_alert.freq_mhz,
            "delta_db": state.rf_alert.delta_db,
            "proximity_pct": state.rf_alert.proximity_pct,
            "source_type": state.rf_alert.source_type,
            "bearing_deg": state.rf_alert.bearing_deg,
            "h2_db": state.rf_alert.harmonic_2f_db,
            "h3_db": state.rf_alert.harmonic_3f_db,
            "jammer": state.rf_alert.jammer_detected,
            "spectrum": list(state.rf_alert.spectrum_bins),
        },
    }


def render_web_hud_html(initial_view: str = "debug") -> str:
    safe_view = "hud" if initial_view == "hud" else "debug"
    return f"""<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>AegisHUD — Duvar Arkası Canlı & Elektronik Algılama</title>
<style>
  * {{ box-sizing: border-box; margin: 0; padding: 0; }}
  body {{
    background: #000000;
    color: #cde3f2;
    font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
    display: flex;
    flex-direction: column;
    align-items: center;
    min-height: 100vh;
    padding: 12px;
    user-select: none;
  }}
  .stage {{
    display: flex;
    gap: 10px;
    align-items: flex-start;
    justify-content: center;
    flex-wrap: wrap;
  }}
  .hud-wrap {{
    position: relative;
    width: 640px;
    height: 480px;
    border-radius: 6px;
    overflow: hidden;
    background: #000000;
  }}
  video#camVideo {{
    position: absolute;
    inset: 0;
    width: 640px;
    height: 480px;
    object-fit: cover;
    display: none;
    z-index: 1;
  }}
  canvas {{
    background: #000000;
    border: 1px solid #1b2a38;
    border-radius: 6px;
    display: block;
  }}
  canvas#hudCanvas {{
    position: relative;
    z-index: 2;
    background: transparent;
  }}
  body.hud-only canvas#debugCanvas,
  body.hud-only .toolbar {{
    display: none;
  }}
  body.hud-only canvas#hudCanvas {{
    border: none;
  }}
  button.active {{
    background: #123322;
    color: #69F0AE;
    border-color: #00E676;
  }}
  .toolbar {{
    margin-top: 10px;
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    justify-content: center;
    max-width: 1040px;
  }}
  button {{
    background: #0d1620;
    color: #9bc4dc;
    border: 1px solid #22384c;
    border-radius: 4px;
    padding: 6px 10px;
    font-family: inherit;
    font-size: 12px;
    cursor: pointer;
  }}
  button:hover {{ background: #162636; color: #fff; border-color: #3e6b8e; }}
  .hint {{
    margin-top: 8px;
    font-size: 11px;
    color: #5b788e;
    text-align: center;
  }}
  body.hud-only .hint {{ color: #263238; }}
</style>
</head>
<body class="{ 'hud-only' if safe_view == 'hud' else '' }">
  <div class="stage">
    <div class="hud-wrap">
      <video id="camVideo" autoplay playsinline muted></video>
      <canvas id="hudCanvas" width="640" height="480"></canvas>
    </div>
    <canvas id="debugCanvas" width="380" height="480"></canvas>
  </div>
  <div class="toolbar">
    <button id="camBtn" onclick="toggleCamera()">[V] PC Kamerası Aç</button>
    <button onclick="sendCmd('yaw_left')">[A] Sola Bak</button>
    <button onclick="sendCmd('yaw_right')">[D] Sağa Bak</button>
    <button onclick="sendCmd('pitch_up')">[W] Yukarı</button>
    <button onclick="sendCmd('pitch_down')">[S] Aşağı</button>
    <button onclick="sendCmd('recenter')">[R] Ortala</button>
    <button onclick="toggleMode()">[M] Tek Göz HUD / Debug</button>
    <button onclick="sendCmd('toggle_rf')">[E] Gizli Elektronik</button>
    <button onclick="sendCmd('cycle_nljd')">[N] NLJD (2f0/3f0)</button>
    <button onclick="sendCmd('toggle_jammer')">[J] 2.4GHz Jammer</button>
    <button onclick="sendCmd('inject_ghost')">[G] Hayalet Yansıma</button>
    <button onclick="sendCmd('calibrate_rf')">[C] RF Kalibre</button>
  </div>
  <div class="hint" id="toast">AegisHUD canlı — [V] ile PC kameranı aç, [A/D] ile kafa çevir, [M] ile Tek Göz HUD moduna geç</div>

<script>
const hudCanvas = document.getElementById('hudCanvas');
const hudCtx = hudCanvas.getContext('2d');
const dbgCanvas = document.getElementById('debugCanvas');
const dbgCtx = dbgCanvas.getContext('2d');
const camVideo = document.getElementById('camVideo');
const camBtn = document.getElementById('camBtn');
const toastEl = document.getElementById('toast');
let viewMode = '{safe_view}';
let camStream = null;
let camActive = false;

function setToast(msg) {{
  toastEl.textContent = msg;
}}

async function toggleCamera() {{
  if (camActive) {{
    if (camStream) {{
      camStream.getTracks().forEach(t => t.stop());
      camStream = null;
    }}
    camVideo.srcObject = null;
    camVideo.style.display = 'none';
    camActive = false;
    camBtn.classList.remove('active');
    camBtn.textContent = '[V] PC Kamerası Aç';
    setToast('PC kamerası kapatıldı');
    return;
  }}
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {{
    setToast('Tarayıcı kamera erişimini desteklemiyor (http://127.0.0.1 üzerinden açın)');
    return;
  }}
  try {{
    camStream = await navigator.mediaDevices.getUserMedia({{
      video: {{ width: {{ ideal: 640 }}, height: {{ ideal: 480 }} }},
      audio: false
    }});
    camVideo.srcObject = camStream;
    camVideo.style.display = 'block';
    camActive = true;
    camBtn.classList.add('active');
    camBtn.textContent = '[V] PC Kamerası Kapat';
    setToast('PC kamerası AÇIK — HUD canlı görüntünün üstüne bindiriliyor (duvar arkası simülasyon verisi)');
  }} catch (err) {{
    setToast('Kamera izni alınamadı: ' + (err.message || err.name));
  }}
}}

function toggleMode() {{
  viewMode = viewMode === 'debug' ? 'hud' : 'debug';
  document.body.classList.toggle('hud-only', viewMode === 'hud');
  setToast(viewMode === 'hud'
    ? 'MONOCULAR HUD MODU (Tam siyah / yarı saydam prizmaya hazır) — Çıkmak için M'
    : 'DESKTOP DEBUG MODU (Kuşbakışı radar + canlı RF spektrumu)');
}}

async function sendCmd(action) {{
  try {{
    const res = await fetch('/api/control', {{
      method: 'POST',
      headers: {{ 'Content-Type': 'application/json' }},
      body: JSON.stringify({{ action }})
    }});
    const data = await res.json();
    if (data.message) setToast(data.message);
  }} catch (err) {{
    console.error(err);
  }}
}}

window.addEventListener('keydown', (e) => {{
  const k = e.key.toLowerCase();
  if (k === 'v') return toggleCamera();
  if (k === 'm') return toggleMode();
  if (k === 'a' || k === 'arrowleft') return sendCmd('yaw_left');
  if (k === 'd' || k === 'arrowright') return sendCmd('yaw_right');
  if (k === 'w' || k === 'arrowup') return sendCmd('pitch_up');
  if (k === 's' || k === 'arrowdown') return sendCmd('pitch_down');
  if (k === 'r') return sendCmd('recenter');
  if (k === 'e') return sendCmd('toggle_rf');
  if (k === 'n') return sendCmd('cycle_nljd');
  if (k === 'j') return sendCmd('toggle_jammer');
  if (k === 'g') return sendCmd('inject_ghost');
  if (k === 'c') return sendCmd('calibrate_rf');
}});

function drawHUD(st) {{
  const w = hudCanvas.width, h = hudCanvas.height;
  const cx = w / 2, cy = h / 2;
  const ctx = hudCtx;
  ctx.clearRect(0, 0, w, h);

  if (camActive) {{
    ctx.fillStyle = 'rgba(0, 8, 14, 0.22)';
    ctx.fillRect(0, 0, w, h);
  }} else if (viewMode === 'debug') {{
    ctx.fillStyle = '#05080C';
    ctx.fillRect(0, 0, w, h);
    ctx.strokeStyle = '#0E1720';
    ctx.setLineDash([2, 4]);
    for (let x = 40; x < w; x += 60) {{
      ctx.beginPath(); ctx.moveTo(x, 60); ctx.lineTo(x, h - 55); ctx.stroke();
    }}
    for (let y = 70; y < h - 50; y += 60) {{
      ctx.beginPath(); ctx.moveTo(20, y); ctx.lineTo(w - 20, y); ctx.stroke();
    }}
    ctx.setLineDash([]);
    ctx.fillStyle = '#294256';
    ctx.font = '10px monospace';
    ctx.textAlign = 'center';
    ctx.fillText(`DUVAR YÜZEYİ (~${{st.config.wall_distance_m.toFixed(1)}}m) — RADAR ARKASINI TARIYOR`, cx, h - 66);
  }} else {{
    ctx.fillStyle = '#000000';
    ctx.fillRect(0, 0, w, h);
  }}

  // Pusula şeridi (sol üst yazıyla çakışmaması için x=180..w-40)
  const yaw = st.imu.yaw_deg;
  const compLeft = 180, compRight = w - 36;
  const compCx = (compLeft + compRight) / 2;
  ctx.strokeStyle = '#00E676';
  ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(compLeft, 34); ctx.lineTo(compRight, 34); ctx.stroke();
  ctx.fillStyle = '#00E676';
  ctx.font = '10px monospace';
  ctx.textAlign = 'center';
  for (let deg = -90; deg <= 90; deg += 5) {{
    const tx = compCx + (deg - yaw) * 4.5;
    if (tx >= compLeft + 4 && tx <= compRight - 4) {{
      const major = deg % 15 === 0;
      ctx.beginPath(); ctx.moveTo(tx, 34); ctx.lineTo(tx, 34 - (major ? 10 : 5)); ctx.stroke();
      if (major) ctx.fillText((deg >= 0 ? '+' : '') + deg, tx, 18);
    }}
  }}
  ctx.beginPath(); ctx.moveTo(compCx, 35); ctx.lineTo(compCx - 5, 43); ctx.lineTo(compCx + 5, 43); ctx.closePath(); ctx.fill();
  ctx.fillStyle = '#69F0AE';
  ctx.fillText(`YAW ${{yaw >= 0 ? '+' : ''}}${{yaw.toFixed(1)}}° | PITCH ${{st.imu.pitch_deg >= 0 ? '+' : ''}}${{st.imu.pitch_deg.toFixed(1)}}°`, compCx, 55);

  // Merkez nişangâh
  const locked = st.lock_state === 'LOCKED';
  const retCol = locked ? '#00E676' : '#FFB300';
  ctx.strokeStyle = retCol;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cx - 16, cy); ctx.lineTo(cx - 6, cy);
  ctx.moveTo(cx + 6, cy); ctx.lineTo(cx + 16, cy);
  ctx.moveTo(cx, cy - 16); ctx.lineTo(cx, cy - 6);
  ctx.moveTo(cx, cy + 6); ctx.lineTo(cx, cy + 16);
  ctx.stroke();

  if (!locked) {{
    ctx.beginPath();
    ctx.arc(cx, cy, 24, -Math.PI / 2, -Math.PI / 2 + Math.PI * 2 * st.lock_progress);
    ctx.stroke();
    ctx.fillStyle = '#FFB300';
    ctx.font = 'bold 10px monospace';
    ctx.fillText('STABİLİZE EDİLİYOR...', cx, cy + 38);
  }}

  // İnsan hedef kutuları
  const pulse = 0.5 + 0.5 * Math.sin(st.timestamp * 6.0);
  for (const pt of st.projected) {{
    if (pt.in_fov) {{
      const x0 = pt.u - pt.w / 2, y0 = pt.v - pt.h / 2;
      const x1 = pt.u + pt.w / 2, y1 = pt.v + pt.h / 2;
      const cLen = Math.max(10, Math.min(20, pt.w * 0.28));
      const col = locked ? '#FF3B30' : '#FF8A65';
      ctx.strokeStyle = col;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x0, y0 + cLen); ctx.lineTo(x0, y0); ctx.lineTo(x0 + cLen, y0);
      ctx.moveTo(x1 - cLen, y0); ctx.lineTo(x1, y0); ctx.lineTo(x1, y0 + cLen);
      ctx.moveTo(x0, y1 - cLen); ctx.lineTo(x0, y1); ctx.lineTo(x0 + cLen, y1);
      ctx.moveTo(x1 - cLen, y1); ctx.lineTo(x1, y1); ctx.lineTo(x1, y1 - cLen);
      ctx.stroke();

      ctx.fillStyle = col;
      ctx.beginPath();
      ctx.arc(pt.u, pt.v, 3 + 2 * pulse, 0, Math.PI * 2);
      ctx.fill();

      ctx.fillStyle = '#FF5252';
      ctx.font = 'bold 11px monospace';
      ctx.textAlign = 'center';
      ctx.fillText(`CANLI #${{pt.id}}  ${{pt.distance_m.toFixed(2)}}m`, pt.u, Math.max(70, y0 - 10));
      ctx.fillStyle = '#FFCDD2';
      ctx.font = '10px monospace';
      ctx.fillText(pt.state_label, pt.u, Math.min(h - 90, y1 + 14));
    }} else if (pt.edge === 'LEFT' || pt.edge === 'RIGHT') {{
      ctx.fillStyle = '#FF5252';
      ctx.font = 'bold 11px monospace';
      ctx.textAlign = pt.edge === 'LEFT' ? 'left' : 'right';
      const ty = Math.max(90, Math.min(h - 110, pt.v));
      const label = pt.edge === 'LEFT' ? `<< #${{pt.id}} ${{pt.distance_m.toFixed(1)}}m` : `#${{pt.id}} ${{pt.distance_m.toFixed(1)}}m >>`;
      ctx.fillText(label, pt.edge === 'LEFT' ? 14 : w - 14, ty);
    }}
  }}

  // Sol üst sistem durumu
  ctx.textAlign = 'left';
  ctx.fillStyle = '#00E676';
  ctx.font = 'bold 11px monospace';
  const mountTag = st.mount_mode === 'stationary' ? 'SABİT RADAR' : 'DUR-TARA';
  ctx.fillText(`AEGIS-HUD [${{viewMode.toUpperCase()}}]`, 14, 22);
  ctx.fillStyle = retCol;
  ctx.font = '10px monospace';
  ctx.fillText(`${{mountTag}} | HEDEF: ${{st.projected.length}}`, 14, 38);

  // Sol alt Kablolu Bağlantı / 2.4 GHz Parazit durumu (abartısız dürüst etiket)
  const rf = st.rf_alert;
  if (rf.jammer) {{
    ctx.fillStyle = '#2A1200';
    ctx.strokeStyle = '#FF6D00';
    ctx.lineWidth = 1;
    ctx.fillRect(12, h - 54, 326, 42);
    ctx.strokeRect(12, h - 54, 326, 42);
    ctx.fillStyle = '#FF9100';
    ctx.font = 'bold 10px monospace';
    ctx.fillText('2.4 GHz BANDINDA PARAZİT ALGILANDI!', 20, h - 37);
    ctx.fillStyle = '#00E676';
    ctx.font = '9px monospace';
    ctx.fillText('KABLOLU HUD + 24GHz RADAR ETKİLENMEDİ', 20, h - 21);
  }} else {{
    ctx.fillStyle = '#00C853';
    ctx.font = '10px monospace';
    ctx.fillText('WI-FI/BT YOK | KABLOLU HUD BAĞLANTISI', 14, h - 20);
  }}

  // Sağ alt RF / Elektronik paneli
  const bx = w - 282, by = h - 78, bw = 270, bh = 66;
  ctx.fillStyle = rf.detected ? 'rgba(18, 16, 0, 0.85)' : 'rgba(0, 0, 0, 0.72)';
  ctx.strokeStyle = rf.detected ? '#FFD600' : '#2E4052';
  ctx.lineWidth = 1;
  ctx.fillRect(bx, by, bw, bh);
  ctx.strokeRect(bx, by, bw, bh);

  ctx.fillStyle = rf.detected ? '#FFD600' : '#78909C';
  ctx.font = 'bold 9px monospace';
  ctx.fillText(`RF: ${{rf.source_type}}`, bx + 8, by + 16);

  let detail = `${{rf.freq_mhz.toFixed(1)}} MHz | +${{rf.delta_db.toFixed(1)}} dB`;
  if (rf.h2_db !== null && rf.h3_db !== null) {{
    detail = `2f0:${{rf.h2_db.toFixed(1)}}dB  3f0:${{rf.h3_db.toFixed(1)}}dB`;
  }}
  ctx.fillStyle = rf.detected ? '#FFF59D' : '#607D8B';
  ctx.font = '9px monospace';
  ctx.fillText(detail, bx + 8, by + 33);

  if (rf.detected) {{
    ctx.textAlign = 'right';
    ctx.fillStyle = '#FFD600';
    ctx.font = 'bold 9px monospace';
    if (rf.bearing_deg !== null) {{
      const rel = rf.bearing_deg - yaw;
      const hint = Math.abs(rel) < 6 ? 'TAM KARŞIDA' : (rel > 0 ? 'SAĞA DÖN >>' : '<< SOLA DÖN');
      ctx.fillText(hint, bx + bw - 8, by + 33);
    }} else {{
      ctx.fillText('YÖNSÜZ ANTEN', bx + bw - 8, by + 33);
    }}
    ctx.textAlign = 'left';
  }}

  ctx.fillStyle = '#141A20';
  ctx.strokeStyle = '#37474F';
  ctx.fillRect(bx + 8, by + 44, bw - 16, 12);
  ctx.strokeRect(bx + 8, by + 44, bw - 16, 12);
  const fillW = (bw - 16) * (rf.proximity_pct / 100.0);
  if (fillW > 1) {{
    ctx.fillStyle = rf.proximity_pct < 75 ? '#FFAB00' : '#FF3D00';
    ctx.fillRect(bx + 8, by + 44, fillW, 12);
  }}
}}

function drawDebug(st) {{
  if (viewMode !== 'debug') return;
  const w = dbgCanvas.width, h = dbgCanvas.height;
  const ctx = dbgCtx;
  ctx.fillStyle = '#080C10';
  ctx.fillRect(0, 0, w, h);

  const mapH = 310;
  const ox = w / 2, oy = mapH - 24;
  const maxR = st.config.max_range_m;
  const scale = (mapH - 56) / maxR;

  ctx.fillStyle = '#80CBC4';
  ctx.font = 'bold 10px monospace';
  ctx.textAlign = 'left';
  ctx.fillText('KUŞBAKIŞI RADAR HARİTASI (DÜNYA)', 12, 18);

  // Mesafe halkaları
  ctx.strokeStyle = '#182633';
  ctx.lineWidth = 1;
  ctx.fillStyle = '#39536A';
  ctx.font = '9px monospace';
  for (let d = 1; d <= maxR; d++) {{
    const r = d * scale;
    ctx.beginPath();
    ctx.arc(ox, oy, r, Math.PI * 1.1, Math.PI * 1.9);
    ctx.stroke();
    ctx.fillText(`${{d}}m`, ox + 6, oy - r + 10);
  }}

  // Duvar çizgisi
  const wallY = oy - st.config.wall_distance_m * scale;
  ctx.strokeStyle = '#455A64';
  ctx.lineWidth = 4;
  ctx.beginPath(); ctx.moveTo(18, wallY); ctx.lineTo(w - 18, wallY); ctx.stroke();
  ctx.fillStyle = '#78909C';
  ctx.textAlign = 'right';
  ctx.fillText('DUVAR', w - 20, wallY - 7);

  // Kafa FOV konisi
  const halfFov = st.config.fov_h_deg / 2;
  ctx.strokeStyle = '#1E4D3A';
  ctx.lineWidth = 1;
  ctx.setLineDash([4, 3]);
  for (const deg of [st.imu.yaw_deg - halfFov, st.imu.yaw_deg + halfFov]) {{
    const rad = deg * Math.PI / 180;
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(ox + Math.sin(rad) * maxR * scale, oy - Math.cos(rad) * maxR * scale);
    ctx.stroke();
  }}
  ctx.setLineDash([]);

  // RF yön çizgisi
  if (st.rf_alert.detected && st.rf_alert.bearing_deg !== null) {{
    const bRad = st.rf_alert.bearing_deg * Math.PI / 180;
    const bx = ox + Math.sin(bRad) * maxR * 0.85 * scale;
    const by = oy - Math.cos(bRad) * maxR * 0.85 * scale;
    ctx.strokeStyle = '#FFD600';
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(bx, by); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = '#FFD600';
    ctx.textAlign = 'center';
    ctx.fillText('RF*', bx, by);
  }}

  // Ham ölçümler & hayaletler
  for (const p of st.raw_world_points) {{
    const px = ox + p.x * scale, py = oy - p.y * scale;
    if (p.ghost) {{
      ctx.fillStyle = '#E040FB';
      ctx.font = 'bold 12px monospace';
      ctx.textAlign = 'center';
      ctx.fillText('x', px, py + 4);
    }} else {{
      ctx.fillStyle = '#40C4FF';
      ctx.beginPath(); ctx.arc(px, py, 3, 0, Math.PI * 2); ctx.fill();
    }}
  }}

  // Kalman izleri
  for (const t of st.tracks) {{
    const px = ox + t.x * scale, py = oy - t.y * scale;
    const col = t.confirmed ? '#FF3B30' : '#78909C';
    ctx.strokeStyle = col;
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(px, py, 7, 0, Math.PI * 2); ctx.stroke();
    ctx.strokeStyle = '#FF8A80';
    ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px + t.vx * scale * 0.6, py - t.vy * scale * 0.6); ctx.stroke();
    ctx.fillStyle = col;
    ctx.font = 'bold 9px monospace';
    ctx.textAlign = 'left';
    ctx.fillText(`#${{t.id}}`, px + 10, py - 6);
  }}

  // Kullanıcı üçgeni
  ctx.fillStyle = '#00E676';
  ctx.beginPath(); ctx.moveTo(ox, oy - 7); ctx.lineTo(ox - 6, oy + 6); ctx.lineTo(ox + 6, oy + 6); ctx.closePath(); ctx.fill();

  // Canlı RF Spektrum grafiği
  const specTop = mapH + 12, specBot = h - 22;
  ctx.strokeStyle = '#1E2B38';
  ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(10, mapH + 2); ctx.lineTo(w - 10, mapH + 2); ctx.stroke();
  ctx.fillStyle = '#FFD54F';
  ctx.font = 'bold 10px monospace';
  ctx.textAlign = 'left';
  ctx.fillText(`CANLI RF SPEKTRUMU (EŞİK: +${{st.config.rf_threshold_db}} dB)`, 12, specTop + 10);

  const bins = st.rf_alert.spectrum || [];
  if (bins.length > 0) {{
    const chartTop = specTop + 26, chartH = specBot - chartTop, maxDb = 30.0;
    const barW = (w - 32) / bins.length;
    const threshY = specBot - (st.config.rf_threshold_db / maxDb) * chartH;
    ctx.strokeStyle = '#FFAB00';
    ctx.setLineDash([3, 3]);
    ctx.beginPath(); ctx.moveTo(16, threshY); ctx.lineTo(w - 16, threshY); ctx.stroke();
    ctx.setLineDash([]);

    bins.forEach((val, idx) => {{
      const clamped = Math.max(0, Math.min(maxDb, val));
      const bh = (clamped / maxDb) * chartH;
      const bx0 = 16 + idx * barW;
      ctx.fillStyle = val >= st.config.rf_threshold_db ? '#FF3D00' : '#26A69A';
      ctx.fillRect(bx0, specBot - bh, Math.max(2, barW - 2), bh);
    }});
  }}
}}

async function pollLoop() {{
  try {{
    const res = await fetch('/api/state');
    const st = await res.json();
    drawHUD(st);
    drawDebug(st);
  }} catch (err) {{
    // sunucu geçici meşgulse sonraki karede devam et
  }}
  setTimeout(pollLoop, 33);
}}
pollLoop();
</script>
</body>
</html>
"""


def run_web_hud(
    engine: SensorFusionEngine,
    config: Dict[str, Any],
    initial_view: str = "debug",
    host: str = "127.0.0.1",
    port: int = 8765,
    open_browser: bool = True,
) -> None:
    lock = threading.Lock()
    last_time = [time.monotonic()]
    html_bytes = render_web_hud_html(initial_view).encode("utf-8")

    def handle_action(action: str) -> str:
        if isinstance(engine.imu, MockIMUSensor):
            if action == "yaw_left":
                engine.imu.nudge(delta_yaw_deg=-5.0)
                return "Kafa sola çevrildi"
            if action == "yaw_right":
                engine.imu.nudge(delta_yaw_deg=5.0)
                return "Kafa sağa çevrildi"
            if action == "pitch_up":
                engine.imu.nudge(delta_pitch_deg=3.0)
                return "Kafa yukarı eğildi"
            if action == "pitch_down":
                engine.imu.nudge(delta_pitch_deg=-3.0)
                return "Kafa aşağı eğildi"
            if action == "recenter":
                engine.imu.recenter()
                return "Kafa yönü sıfırlandı (0°)"

        if action == "toggle_rf" and isinstance(engine.rf_scanner, MockRFScanner):
            on = engine.rf_scanner.toggle_device()
            return f"Gizli elektronik cihaz: {'AÇIK' if on else 'KAPALI'}"
        if action == "cycle_nljd" and isinstance(engine.rf_scanner, MockRFScanner):
            if not engine.rf_scanner.nljd_mode:
                engine.rf_scanner.nljd_mode = True
                engine.rf_scanner.nljd_is_semiconductor = True
                return "NLJD Modu: YARI İLETKEN (2f0 > 3f0)"
            if engine.rf_scanner.nljd_is_semiconductor:
                engine.rf_scanner.nljd_is_semiconductor = False
                return "NLJD Modu: PASLI METAL / DEMİR (3f0 > 2f0)"
            engine.rf_scanner.nljd_mode = False
            return "NLJD Modu: KAPALI"
        if action == "toggle_jammer" and isinstance(engine.rf_scanner, MockRFScanner):
            jam = engine.rf_scanner.toggle_jammer()
            return (
                "2.4 GHz JAMMER AKTİF — 24/60GHz radar ve kablolu HUD etkilenmedi!"
                if jam
                else "2.4 GHz Jammer kapatıldı"
            )
        if action == "inject_ghost" and isinstance(engine.radar, MockRadarSensor):
            engine.radar.inject_ghost(1)
            return "Tek karelik multipath hayalet yansıma eklendi (Kalman eliyor)"
        if action == "calibrate_rf":
            engine.rf_scanner.calibrate_baseline()
            return "RF taban gürültüsü yeniden kalibre edildi"
        return "Komut işlendi"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def do_GET(self) -> None:
            if self.path in ("/", "/index.html"):
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.end_headers()
                self.wfile.write(html_bytes)
                return
            if self.path == "/api/state":
                with lock:
                    now = time.monotonic()
                    dt = max(0.005, min(0.1, now - last_time[0]))
                    last_time[0] = now
                    state = engine.step(dt)
                payload = json.dumps(serialize_state(state, config)).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
                return
            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self) -> None:
            if self.path == "/api/control":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length) if length > 0 else b"{}"
                try:
                    data = json.loads(raw.decode("utf-8"))
                except json.JSONDecodeError:
                    data = {}
                with lock:
                    msg = handle_action(str(data.get("action", "")))
                payload = json.dumps({"ok": True, "message": msg}).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
                return
            self.send_error(HTTPStatus.NOT_FOUND)

    server = ThreadingHTTPServer((host, port), Handler)
    url = f"http://{host}:{port}"
    print(f"AegisHUD Web Arayüzü çalışıyor: {url}  (Durdurmak için Ctrl+C)")
    if open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nAegisHUD kapatılıyor...")
    finally:
        server.server_close()
        engine.close()
