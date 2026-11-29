"""AegisSAR — Sıfır bağımlılıklı HTML5 Canvas Enkaz Altı Saha Kontrol Paneli.

4 canlı panel sunar:
1. Enkaz Üstü 2B Sismik Öncelik Isı Haritası (4 jeofon + dürüst belirsizlik halkası)
2. 4+1 Kanal Sismik Osiloskop & NLMS Gürültü İptali (ham vs. temiz sinyal + STA/LTA)
3. Yaşam Üçgeni Boşluk Probu (MLX90640 32x24 Termal + SCD40 CO2 zaman grafiği)
4. Pasif Telefon İzi, Şeffaf Kanıt Listesi ve İnteraktif Saha Test Kontrolleri
"""

from __future__ import annotations

import json
import threading
import webbrowser
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Dict

from core.rescue_fusion import RescueFusionEngine, RescueSnapshot
from sensors.seismic import SimSeismicArray


def serialize_snapshot(snap: RescueSnapshot) -> Dict[str, Any]:
    return {
        "timestamp_s": snap.timestamp_s,
        "priority_score": snap.priority_score,
        "priority_level": snap.priority_level,
        "recommended_action": snap.recommended_action,
        "evidence_reasons": snap.evidence_reasons,
        "hazard_warning": snap.hazard_warning,
        "nlms_enabled": snap.nlms_enabled,
        "nlms_reduction_db": snap.nlms_reduction_db,
        "ambient_ref_rms": snap.ambient_ref_rms,
        "knock": {
            "triggered": snap.knock.impulse_triggered,
            "sta_lta": snap.knock.sta_lta_ratio,
            "count": snap.knock.recent_knock_count,
            "interval_s": snap.knock.mean_interval_s,
            "cv": snap.knock.interval_cv,
            "classification": snap.knock.classification,
            "confidence": snap.knock.confidence,
        },
        "sector": {
            "active": snap.sector.active,
            "label": snap.sector.sector_label,
            "focus_x": snap.sector.focus_x_m,
            "focus_y": snap.sector.focus_y_m,
            "radius_m": snap.sector.uncertainty_radius_m,
            "energies": list(snap.sector.channel_energies),
            "arrival_order": list(snap.sector.arrival_order),
            "grid": snap.sector.heatmap_grid,
        },
        "void_probe": {
            "co2_ppm": snap.void_probe.co2_ppm,
            "co2_delta": snap.void_probe.co2_delta_ppm,
            "co2_slope": snap.void_probe.co2_slope_ppm_per_s,
            "co2_alert": snap.void_probe.co2_alert,
            "temp_c": snap.void_probe.temp_c,
            "rh_pct": snap.void_probe.rh_pct,
            "mode": snap.void_probe.probe_mode,
            "thermal_label": snap.void_probe.thermal.status_label,
            "thermal_max_c": snap.void_probe.thermal.max_temp_c,
            "human_candidate": snap.void_probe.thermal.human_candidate,
            "fire_hazard": snap.void_probe.thermal.fire_hazard,
            "thermal_grid": snap.void_probe.thermal_grid,
        },
        "phone": {
            "detected": snap.phone.detected,
            "rssi": snap.phone.strongest_rssi_dbm,
            "proto": snap.phone.proto,
            "count": snap.phone.candidate_count,
            "ignored_team": snap.phone.baseline_ignored_count,
            "label": snap.phone.status_label,
        },
        "raw_wave": snap.raw_preview_ch,
        "clean_wave": snap.clean_preview_ch,
        "co2_history": snap.co2_history,
        "sensors": [{"name": f"S{i+1}", "x": p[0], "y": p[1]} for i, p in enumerate(snap.sensor_positions)],
    }


def render_sar_html() -> str:
    return """<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>AegisSAR — Enkaz Altı Canlı Tespit & Kurtarma Sistemi</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #070b10;
    color: #d7e6f2;
    font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace;
    padding: 12px;
  }
  .header {
    display: flex;
    justify-content: space-between;
    align-items: center;
    background: #0e1620;
    border: 1px solid #1f3244;
    border-radius: 8px;
    padding: 10px 14px;
    margin-bottom: 10px;
    gap: 12px;
    flex-wrap: wrap;
  }
  .title { font-size: 15px; font-weight: 700; color: #4fc3f7; }
  .subtitle { font-size: 11px; color: #7f9db5; margin-top: 2px; }
  .score-box {
    padding: 6px 12px;
    border-radius: 6px;
    font-weight: 700;
    font-size: 13px;
    border: 1px solid #2b4257;
    background: #111d29;
  }
  .score-critical { background: #3b0d0c; border-color: #ff3b30; color: #ff8a80; }
  .score-high { background: #332200; border-color: #ffab00; color: #ffd54f; }
  .score-hazard { background: #4a1400; border-color: #ff6d00; color: #ffab40; }
  .score-idle { background: #0c2419; border-color: #00c853; color: #69f0ae; }

  .action-bar {
    background: #0c131c;
    border-left: 4px solid #4fc3f7;
    padding: 8px 12px;
    border-radius: 4px;
    margin-bottom: 10px;
    font-size: 12px;
  }
  .hazard-bar {
    display: none;
    background: #3d1200;
    border: 1px solid #ff6d00;
    color: #ffcc80;
    padding: 8px 12px;
    border-radius: 6px;
    margin-bottom: 10px;
    font-weight: 700;
    font-size: 12px;
  }

  .grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(460px, 1fr));
    gap: 10px;
    margin-bottom: 10px;
  }
  .card {
    background: #0c121a;
    border: 1px solid #1c2c3c;
    border-radius: 8px;
    padding: 10px;
  }
  .card h3 {
    font-size: 12px;
    color: #81d4fa;
    margin-bottom: 8px;
    display: flex;
    justify-content: space-between;
  }
  canvas {
    width: 100%;
    height: auto;
    background: #05080d;
    border: 1px solid #162330;
    border-radius: 6px;
    display: block;
  }
  .meta {
    margin-top: 6px;
    font-size: 11px;
    color: #93b0c6;
    display: flex;
    justify-content: space-between;
    flex-wrap: wrap;
    gap: 6px;
  }
  .probe-row {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .evidence-list {
    list-style: none;
    margin-top: 6px;
    font-size: 11px;
    line-height: 1.55;
  }
  .evidence-list li::before { content: "• "; color: #4fc3f7; }
  .toolbar {
    display: flex;
    flex-wrap: wrap;
    gap: 6px;
    justify-content: center;
    background: #0e1620;
    border: 1px solid #1f3244;
    border-radius: 8px;
    padding: 10px;
  }
  button {
    background: #132232;
    color: #cde3f2;
    border: 1px solid #2a4661;
    border-radius: 5px;
    padding: 7px 10px;
    font-family: inherit;
    font-size: 11px;
    cursor: pointer;
  }
  button:hover { background: #1c344c; border-color: #4fc3f7; color: #fff; }
  .toast { margin-top: 6px; text-align: center; font-size: 11px; color: #80d8ff; }
</style>
</head>
<body>
  <div class="header">
    <div>
      <div class="title">AegisSAR — Enkaz Altı Canlı Tespit &amp; Kurtarma İstasyonu</div>
      <div class="subtitle">4+1 Sismik/Akustik Dizi (NLMS + STA/LTA) • Yaşam Üçgeni CO₂/Termal Probu • Pasif Telefon İzi (%100 Yasal / Sıfır RF Yayını)</div>
    </div>
    <div id="scoreBadge" class="score-box score-idle">DİNLEME — 0/100</div>
  </div>

  <div id="hazardBar" class="hazard-bar"></div>
  <div id="actionBar" class="action-bar">Sistem başlatılıyor...</div>

  <div class="grid">
    <div class="card">
      <h3><span>1. ENKAZ ÜSTÜ 2B SİSMİK ÖNCELİK HARİTASI</span><span id="sectorTag">DİNLEMEDE</span></h3>
      <canvas id="mapCanvas" width="460" height="270"></canvas>
      <div class="meta">
        <span id="arrivalMeta">Varış sırası: -</span>
        <span id="uncertMeta">Belirsizlik yarıçapı: -</span>
      </div>
    </div>

    <div class="card">
      <h3><span>2. SİSMİK OSİLOSKOP &amp; NLMS GÜRÜLTÜ İPTALİ</span><span id="nlmsTag">NLMS: AÇIK</span></h3>
      <canvas id="waveCanvas" width="460" height="270"></canvas>
      <div class="meta">
        <span id="knockMeta">Durum: SESSİZ</span>
        <span id="nrMeta">Gürültü azaltma: 0.0 dB</span>
      </div>
    </div>

    <div class="card">
      <h3><span>3. YAŞAM ÜÇGENİ BOŞLUK PROBU (MLX90640 + SCD40)</span><span id="probeTag">DIŞ HAVA</span></h3>
      <div class="probe-row">
        <canvas id="thermalCanvas" width="224" height="168"></canvas>
        <canvas id="co2Canvas" width="224" height="168"></canvas>
      </div>
      <div class="meta">
        <span id="thermalMeta">Termal: -</span>
        <span id="co2Meta">CO₂: 420 ppm</span>
      </div>
    </div>

    <div class="card">
      <h3><span>4. PASİF TELEFON İZİ &amp; ŞEFFAF KANIT ÖZETİ</span><span id="phoneTag">PASİF RF</span></h3>
      <div style="padding:8px; background:#081018; border:1px solid #18293a; border-radius:6px; font-size:12px;">
        <div id="phoneStatus" style="font-weight:700; color:#80cbc4;">YAKIN YENİ TELEFON YOK</div>
        <div id="phoneSub" style="font-size:11px; color:#78909c; margin-top:4px;">Ekip telefonları taban kalibrasyonuyla dışlanır (sıfır yayın).</div>
      </div>
      <div style="margin-top:10px; font-size:11px; color:#81d4fa; font-weight:700;">AKTİF KURTARMA KANITLARI:</div>
      <ul id="evidenceList" class="evidence-list">
        <li>Henüz aktif canlı bulgusu yok — enkaz dinleniyor.</li>
      </ul>
    </div>
  </div>

  <div class="toolbar">
    <button onclick="sendCmd('human_knock')">[1] Ritmik İnsan Vuruşu (3x, S2 Yakını)</button>
    <button onclick="sendCmd('rubble_crack')">[2] Tekil Enkaz Çıtırtısı (Yanlış Alarm Testi)</button>
    <button onclick="sendCmd('toggle_noise')">[3] Jeneratör / Dış Gürültü Aç-Kapat</button>
    <button onclick="sendCmd('probe_unconscious')">[4] Boşluk Probu: Baygın Kazazede (CO₂+Isı)</button>
    <button onclick="sendCmd('probe_fire')">[5] Boşluk Probu: Yangın / Sıcak Boru (55°C)</button>
    <button onclick="sendCmd('probe_outside')">[6] Boşluk Probunu Çıkar (Dış Hava)</button>
    <button onclick="sendCmd('toggle_phone')">[7] Enkaz Altı Telefon Sinyali</button>
    <button onclick="sendCmd('toggle_nlms')">[8] NLMS Gürültü İptali Aç-Kapat</button>
    <button onclick="sendCmd('calibrate')">[C] Ortam Kalibrasyonu</button>
  </div>
  <div id="toast" class="toast">AegisSAR Saha Simülatörü hazır — [1] ile insan vuruşu, [4] ile baygın kazazede probu, [8] ile NLMS farkını test et.</div>

<script>
const mapCtx = document.getElementById('mapCanvas').getContext('2d');
const waveCtx = document.getElementById('waveCanvas').getContext('2d');
const thermCtx = document.getElementById('thermalCanvas').getContext('2d');
const co2Ctx = document.getElementById('co2Canvas').getContext('2d');

async function sendCmd(action) {
  const res = await fetch('/api/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action })
  });
  const data = await res.json();
  if (data.message) document.getElementById('toast').textContent = data.message;
}

window.addEventListener('keydown', (e) => {
  const k = e.key.toLowerCase();
  if (k === '1') sendCmd('human_knock');
  if (k === '2') sendCmd('rubble_crack');
  if (k === '3') sendCmd('toggle_noise');
  if (k === '4') sendCmd('probe_unconscious');
  if (k === '5') sendCmd('probe_fire');
  if (k === '6') sendCmd('probe_outside');
  if (k === '7') sendCmd('toggle_phone');
  if (k === '8') sendCmd('toggle_nlms');
  if (k === 'c') sendCmd('calibrate');
});

function tempToColor(t) {
  // 15°C (koyu lacivert) -> 28°C (mor) -> 35°C (parlak turuncu) -> 45°C+ (beyaz/sarı)
  const norm = Math.max(0, Math.min(1, (t - 15.0) / 30.0));
  if (norm < 0.33) {
    const p = norm / 0.33;
    return `rgb(${Math.round(10 + 95*p)}, ${Math.round(18 + 15*p)}, ${Math.round(60 + 90*p)})`;
  } else if (norm < 0.68) {
    const p = (norm - 0.33) / 0.35;
    return `rgb(${Math.round(105 + 150*p)}, ${Math.round(33 + 110*p)}, ${Math.round(150 - 135*p)})`;
  } else {
    const p = (norm - 0.68) / 0.32;
    return `rgb(255, ${Math.round(143 + 112*p)}, ${Math.round(15 + 225*p)})`;
  }
}

function drawMap(st) {
  const w = 460, h = 270;
  mapCtx.fillStyle = '#05080d';
  mapCtx.fillRect(0, 0, w, h);

  const padX = 56, padY = 26;
  const plotW = w - padX * 2, plotH = h - padY * 2;
  const grid = st.sector.grid || [];
  const gSize = grid.length;

  // 2B Isı Haritası
  if (st.sector.active && gSize > 0) {
    const cw = plotW / gSize, ch = plotH / gSize;
    for (let gy = 0; gy < gSize; gy++) {
      for (let gx = 0; gx < gSize; gx++) {
        const v = grid[gy][gx];
        if (v > 0.08) {
          mapCtx.fillStyle = `rgba(255, ${Math.round(210 * (1 - v))}, 30, ${v * 0.62})`;
          mapCtx.fillRect(padX + gx * cw, padY + (gSize - 1 - gy) * ch, cw + 1, ch + 1);
        }
      }
    }
  }

  // Enkaz sınır çerçevesi (4m x 4m)
  mapCtx.strokeStyle = '#25394d';
  mapCtx.lineWidth = 1;
  mapCtx.strokeRect(padX, padY, plotW, plotH);

  // Dürüst belirsizlik halkası
  if (st.sector.active) {
    const fx = padX + (st.sector.focus_x / 4.0) * plotW;
    const fy = padY + (1.0 - st.sector.focus_y / 4.0) * plotH;
    const rx = (st.sector.radius_m / 4.0) * plotW;
    const ry = (st.sector.radius_m / 4.0) * plotH;
    mapCtx.strokeStyle = '#ff5252';
    mapCtx.setLineDash([5, 4]);
    mapCtx.lineWidth = 2;
    mapCtx.beginPath();
    mapCtx.ellipse(fx, fy, rx, ry, 0, 0, Math.PI * 2);
    mapCtx.stroke();
    mapCtx.setLineDash([]);
    mapCtx.fillStyle = '#ff5252';
    mapCtx.beginPath(); mapCtx.arc(fx, fy, 4, 0, Math.PI * 2); mapCtx.fill();
  }

  // 4 Jeofon noktası ve enerji halkaları
  st.sensors.forEach((s, idx) => {
    const px = padX + (s.x / 4.0) * plotW;
    const py = padY + (1.0 - s.y / 4.0) * plotH;
    const energy = (st.sector.energies[idx] || 0);
    const ringR = Math.min(36, 8 + energy * 180);
    mapCtx.strokeStyle = 'rgba(79, 195, 247, 0.5)';
    mapCtx.beginPath(); mapCtx.arc(px, py, ringR, 0, Math.PI * 2); mapCtx.stroke();

    mapCtx.fillStyle = '#00e676';
    mapCtx.beginPath(); mapCtx.arc(px, py, 6, 0, Math.PI * 2); mapCtx.fill();
    mapCtx.fillStyle = '#e1f5fe';
    mapCtx.font = 'bold 11px monospace';
    mapCtx.fillText(`${s.name} (${energy.toFixed(3)})`, px - 22, py - 10);
  });
}

function drawWaves(st) {
  const w = 460, h = 270;
  waveCtx.fillStyle = '#05080d';
  waveCtx.fillRect(0, 0, w, h);

  // Üst yarı: Ham gürültülü jeofon
  const mid1 = 72, mid2 = 198, amp = 56;
  waveCtx.strokeStyle = '#182635';
  waveCtx.beginPath(); waveCtx.moveTo(0, mid1); waveCtx.lineTo(w, mid1);
  waveCtx.moveTo(0, mid2); waveCtx.lineTo(w, mid2); waveCtx.stroke();

  waveCtx.fillStyle = '#78909c';
  waveCtx.font = '10px monospace';
  waveCtx.fillText('HAM JEOFON (DIŞ GÜRÜLTÜLÜ)', 10, 16);
  waveCtx.fillStyle = '#00e676';
  waveCtx.fillText('NLMS SONRASI TEMİZLENMİŞ SİNYAL (YER ALTI DARBESİ)', 10, 144);

  const drawTrace = (arr, mid, color) => {
    if (!arr || arr.length < 2) return;
    waveCtx.strokeStyle = color;
    waveCtx.lineWidth = 1.6;
    waveCtx.beginPath();
    arr.forEach((v, i) => {
      const x = (i / (arr.length - 1)) * w;
      const y = mid - Math.max(-1, Math.min(1, v * 2.4)) * amp;
      if (i === 0) waveCtx.moveTo(x, y); else waveCtx.lineTo(x, y);
    });
    waveCtx.stroke();
  };
  drawTrace(st.raw_wave, mid1, '#90a4ae');
  drawTrace(st.clean_wave, mid2, st.knock.classification === 'RITMIK INSAN VURUSU' ? '#ff5252' : '#00e676');
}

function drawThermalAndCO2(st) {
  // 1) 24x32 Termal matris
  const grid = st.void_probe.thermal_grid || [];
  const rows = grid.length, cols = rows ? grid[0].length : 0;
  if (rows && cols) {
    const cw = 224 / cols, ch = 168 / rows;
    for (let r = 0; r < rows; r++) {
      for (let c = 0; c < cols; c++) {
        thermCtx.fillStyle = tempToColor(grid[r][c]);
        thermCtx.fillRect(c * cw, r * ch, cw + 0.5, ch + 0.5);
      }
    }
    thermCtx.fillStyle = 'rgba(0,0,0,0.55)';
    thermCtx.fillRect(4, 4, 130, 16);
    thermCtx.fillStyle = '#fff';
    thermCtx.font = '10px monospace';
    thermCtx.fillText(`MAX: ${st.void_probe.thermal_max_c.toFixed(1)} °C`, 8, 15);
  }

  // 2) CO2 zaman grafiği
  const w = 224, h = 168;
  co2Ctx.fillStyle = '#05080d';
  co2Ctx.fillRect(0, 0, w, h);
  const hist = st.co2_history || [];
  const minPpm = 350, maxPpm = 2000;
  const threshY = h - ((670 - minPpm) / (maxPpm - minPpm)) * (h - 24) - 10;
  co2Ctx.strokeStyle = '#ffab00';
  co2Ctx.setLineDash([3, 3]);
  co2Ctx.beginPath(); co2Ctx.moveTo(8, threshY); co2Ctx.lineTo(w - 8, threshY); co2Ctx.stroke();
  co2Ctx.setLineDash([]);

  if (hist.length > 1) {
    co2Ctx.strokeStyle = st.void_probe.co2_alert ? '#ff5252' : '#4fc3f7';
    co2Ctx.lineWidth = 2;
    co2Ctx.beginPath();
    hist.forEach((ppm, i) => {
      const x = 8 + (i / Math.max(1, hist.length - 1)) * (w - 16);
      const y = h - 10 - Math.max(0, Math.min(1, (ppm - minPpm) / (maxPpm - minPpm))) * (h - 28);
      if (i === 0) co2Ctx.moveTo(x, y); else co2Ctx.lineTo(x, y);
    });
    co2Ctx.stroke();
  }
  co2Ctx.fillStyle = '#cfd8dc';
  co2Ctx.font = '10px monospace';
  co2Ctx.fillText(`SCD40 CO₂: ${st.void_probe.co2_ppm.toFixed(0)} ppm (+${st.void_probe.co2_delta.toFixed(0)})`, 8, 15);
}

function updateUI(st) {
  const badge = document.getElementById('scoreBadge');
  badge.textContent = `${st.priority_level} — ${st.priority_score}/100`;
  badge.className = 'score-box ' + (
    st.priority_level.includes('TEHLIKE') ? 'score-hazard' :
    st.priority_score >= 70 ? 'score-critical' :
    st.priority_score >= 40 ? 'score-high' : 'score-idle'
  );

  const haz = document.getElementById('hazardBar');
  if (st.hazard_warning) {
    haz.style.display = 'block';
    haz.textContent = '⚠ ' + st.hazard_warning;
  } else {
    haz.style.display = 'none';
  }
  document.getElementById('actionBar').textContent = 'ÖNERİLEN EYLEM: ' + st.recommended_action;

  document.getElementById('sectorTag').textContent = st.sector.label;
  document.getElementById('arrivalMeta').textContent = 'Varış sırası: ' + st.sector.arrival_order.join(' → ');
  document.getElementById('uncertMeta').textContent = `Belirsizlik yarıçapı: ±${st.sector.radius_m.toFixed(2)} m`;

  document.getElementById('nlmsTag').textContent = st.nlms_enabled ? 'NLMS: AÇIK' : 'NLMS: KAPALI';
  document.getElementById('knockMeta').textContent =
    `Sınıflandırma: ${st.knock.classification} (${st.knock.count} darbe, STA/LTA: ${st.knock.sta_lta})`;
  document.getElementById('nrMeta').textContent = `Gürültü azaltma: +${st.nlms_reduction_db.toFixed(1)} dB`;

  document.getElementById('probeTag').textContent = st.void_probe.mode;
  document.getElementById('thermalMeta').textContent = st.void_probe.thermal_label;
  document.getElementById('co2Meta').textContent =
    `CO₂: ${st.void_probe.co2_ppm.toFixed(0)} ppm | ${st.void_probe.temp_c}°C | %${st.void_probe.rh_pct} nem`;

  const pStatus = document.getElementById('phoneStatus');
  pStatus.textContent = st.phone.label;
  pStatus.style.color = st.phone.detected ? '#ffd54f' : '#80cbc4';
  document.getElementById('phoneSub').textContent =
    `Taban olarak dışlanan ekip/ortam cihazı: ${st.phone.ignored_team} | Yeni yakın sinyal: ${st.phone.count}`;

  const ul = document.getElementById('evidenceList');
  ul.innerHTML = '';
  const reasons = st.evidence_reasons.length ? st.evidence_reasons : ['Henüz aktif canlı bulgusu yok — enkaz dinleniyor.'];
  reasons.forEach(r => {
    const li = document.createElement('li');
    li.textContent = r;
    ul.appendChild(li);
  });

  drawMap(st);
  drawWaves(st);
  drawThermalAndCO2(st);
}

async function poll() {
  try {
    const res = await fetch('/api/state');
    const st = await res.json();
    updateUI(st);
  } catch (e) {}
  setTimeout(poll, 100);
}
poll();
</script>
</body>
</html>
"""


def run_sar_web_ui(
    engine: RescueFusionEngine,
    host: str = "127.0.0.1",
    port: int = 8765,
    open_browser: bool = True,
) -> None:
    lock = threading.Lock()
    html_bytes = render_sar_html().encode("utf-8")

    def handle_action(action: str) -> str:
        seismic = engine.seismic
        sim_seismic = seismic if isinstance(seismic, SimSeismicArray) else None

        if action == "human_knock":
            if sim_seismic is not None:
                sim_seismic.trigger_human_knock_sequence(x_m=3.2, y_m=0.8, knocks=3, interval_s=0.55)
                return "Enkaz altından S2 yakınında ritmik 3'lü insan vuruşu (tık-tık-tık) gönderildi!"
            return "Kayıt/donanım modunda manuel darbe eklenemez."
        if action == "rubble_crack":
            if sim_seismic is not None:
                sim_seismic.trigger_rubble_crack(x_m=1.2, y_m=3.1)
                return "Tekil enkaz oturma çıtırtısı gönderildi (sistem bunu insan vuruşundan ayırmalı)."
            return "Kayıt/donanım modunda manuel çıtırtı eklenemez."
        if action == "toggle_noise":
            if sim_seismic is not None:
                sim_seismic.ambient_noise_enabled = not sim_seismic.ambient_noise_enabled
                return f"Dış ortam jeneratör/konuşma gürültüsü: {'AÇIK' if sim_seismic.ambient_noise_enabled else 'KAPALI'}"
            return "Donanım modunda gerçek ortam gürültüsü dinleniyor."
        if action == "probe_unconscious":
            engine.void_probe.set_scenario("UNCONSCIOUS_VOID")
            return "Boşluk probu yaşam üçgenine uzatıldı (baygın kazazede: CO2 yükseliyor + 35°C vücut ısısı)."
        if action == "probe_fire":
            engine.void_probe.set_scenario("FIRE_HAZARD")
            return "Boşluk probu yangın/sıcak boru noktasına uzatıldı (>43°C uyarı — insanla karıştırılmamalı!)."
        if action == "probe_outside":
            engine.void_probe.set_scenario("OUTSIDE")
            return "Boşluk probu dış havaya çekildi (normal ortam)."
        if action == "toggle_phone":
            on = engine.phone_scanner.toggle_survivor_phone()
            return f"Enkaz altı pasif telefon sinyali: {'AKTİF (-48 dBm)' if on else 'KAPALI'}"
        if action == "toggle_nlms":
            engine.nlms_enabled = not engine.nlms_enabled
            return f"NLMS adaptif gürültü iptali: {'AÇIK' if engine.nlms_enabled else 'KAPALI (ham gürültüye bak!)'}"
        if action == "calibrate":
            engine.calibrate_all_baselines()
            return "Ortam CO2 ve kurtarma ekibi telefon tabanı yeniden kalibre edildi."
        return "Komut işlendi."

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
                    snap = engine.step()
                payload = json.dumps(serialize_snapshot(snap)).encode("utf-8")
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
    print(f"AegisSAR Saha Kontrol Paneli çalışıyor: {url}  (Durdurmak için Ctrl+C)")
    if open_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nAegisSAR kapatılıyor...")
    finally:
        server.server_close()
        engine.close()
