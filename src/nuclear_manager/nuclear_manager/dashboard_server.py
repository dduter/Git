"""Offline-capable Industrial SCADA Web Control Dashboard for nuclear_manager.

Uses Python standard library ThreadingHTTPServer (zero external pip/CDN dependencies).
Includes 2-step operator confirmation on Reset, Operator ID audit tagging, COMM_LOST indicator,
ISO 10218-2 dock interlock display, and ISA-18.2 alarm deduplication counts.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
from typing import Any, Callable, Dict, Optional, Tuple


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="ko">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>원자력 폐기물 시설 통합 관제 · 안전 대시보드</title>
<style>
  :root {
    --bg: #0b101b; --panel: #131b2c; --border: #24324d;
    --text: #e6eefb; --muted: #8ea1c2;
    --ok: #22c55e; --warn: #f59e0b; --crit: #ef4444; --accent: #38bdf8;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: 'Segoe UI', system-ui, -apple-system, sans-serif; background: var(--bg); color: var(--text); font-size: 13px; }
  header {
    display: flex; align-items: center; justify-content: space-between;
    padding: 12px 20px; background: #0f172a; border-bottom: 1px solid var(--border);
    position: sticky; top: 0; z-index: 10; gap: 10px; flex-wrap: wrap;
  }
  .title-block h1 { margin: 0; font-size: 17px; }
  .title-block .sub { color: var(--muted); font-size: 12px; margin-top: 2px; }
  .status-pill { padding: 7px 14px; border-radius: 999px; font-weight: 700; font-size: 13px; border: 1px solid transparent; }
  .st-NORMAL { background: rgba(34,197,94,0.16); color: #4ade80; border-color: #22c55e; }
  .st-WARNING { background: rgba(245,158,11,0.18); color: #fbbf24; border-color: #f59e0b; }
  .st-INTERLOCK_HOLD { background: rgba(249,115,22,0.22); color: #fb923c; border-color: #f97316; }
  .st-EMERGENCY_STOP { background: rgba(239,68,68,0.28); color: #fca5a5; border-color: #ef4444; animation: pulse 1s infinite; }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.55; } }
  .controls { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
  .op-input {
    background: #1e293b; color: #fff; border: 1px solid var(--border); border-radius: 6px;
    padding: 6px 9px; width: 92px; font-size: 12px; font-weight: 700;
  }
  button { cursor: pointer; border: none; border-radius: 7px; padding: 8px 12px; font-weight: 700; font-size: 12px; color: #fff; }
  button:hover { filter: brightness(1.12); }
  .btn-estop { background: #dc2626; box-shadow: 0 0 12px rgba(220,38,38,0.45); }
  .btn-reset { background: #16a34a; }
  .btn-patrol { background: #0284c7; }
  .btn-sec { background: #334155; }
  .btn-demo { background: #6d28d9; padding: 6px 10px; font-size: 11px; }

  .grid { display: grid; grid-template-columns: 1.35fr 1fr; gap: 14px; padding: 14px 20px; }
  @media (max-width: 1100px) { .grid { grid-template-columns: 1fr; } }
  .card { background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 13px 15px; display: flex; flex-direction: column; gap: 10px; }
  .card h2 { margin: 0; font-size: 14px; color: var(--accent); display: flex; justify-content: space-between; align-items: center; gap: 8px; flex-wrap: wrap; }
  .kpis { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
  .kpi { background: #0e1524; border: 1px solid var(--border); border-radius: 8px; padding: 9px 10px; }
  .kpi .lbl { color: var(--muted); font-size: 11px; }
  .kpi .val { font-size: 17px; font-weight: 700; margin-top: 3px; }
  canvas { width: 100%; height: 270px; background: #090e18; border: 1px solid var(--border); border-radius: 8px; }
  .badge-row { display: flex; gap: 6px; flex-wrap: wrap; }
  .badge { padding: 3px 8px; border-radius: 6px; font-size: 11px; font-weight: 700; background: #1e293b; border: 1px solid var(--border); }
  .b-ok { color: #4ade80; border-color: #166534; background: rgba(22,101,52,0.25); }
  .b-bad { color: #fca5a5; border-color: #991b1b; background: rgba(153,27,27,0.3); }
  .b-warn { color: #fde68a; border-color: #92400e; background: rgba(146,64,14,0.3); }

  .zone-grid { display: grid; grid-template-columns: repeat(5, 1fr); gap: 8px; }
  .zone-box { background: #0e1524; border: 1px solid var(--border); border-radius: 8px; padding: 8px; text-align: center; }
  .zone-box .zname { font-weight: 800; font-size: 14px; }
  .zone-box .zsub { color: var(--muted); font-size: 11px; margin-top: 2px; }
  .slots { display: flex; justify-content: center; gap: 4px; margin-top: 6px; }
  .slot-dot { width: 12px; height: 12px; border-radius: 3px; background: #1e293b; border: 1px solid #334155; }
  .slot-dot.occ { background: #38bdf8; border-color: #7dd3fc; }
  .slot-dot.occ-q { background: #f97316; border-color: #fdba74; }

  .pipe-grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 8px; }
  .pipe-item { background: #0e1524; border: 1px solid var(--border); border-radius: 8px; padding: 8px 10px; }
  .pipe-item .pname { font-weight: 700; color: #cbd5e1; }
  .pipe-item .pdetail { color: var(--muted); font-size: 11px; margin-top: 3px; }

  .feed { max-height: 210px; overflow-y: auto; display: flex; flex-direction: column; gap: 5px; }
  .feed-row { background: #0e1524; border-left: 3px solid var(--accent); padding: 6px 9px; border-radius: 4px; font-size: 12px; }
  .feed-row.HIGH { border-left-color: var(--crit); background: rgba(239,68,68,0.09); }
  .feed-row.MEDIUM { border-left-color: var(--warn); background: rgba(245,158,11,0.09); }
  .feed-row .ts { color: var(--muted); font-size: 10px; }
  .cnt-tag { background: #ef4444; color: #fff; border-radius: 99px; padding: 1px 6px; font-size: 10px; margin-left: 5px; }
  #toast {
    position: fixed; bottom: 16px; right: 16px; background: #1e293b; color: #fff;
    border: 1px solid var(--accent); padding: 10px 14px; border-radius: 8px;
    display: none; z-index: 99; box-shadow: 0 6px 20px rgba(0,0,0,0.45);
  }
</style>
</head>
<body>
<header>
  <div class="title-block">
    <h1>☢️ 원자력 폐기물 처리시설 통합 관제 · 산업안전 SCADA</h1>
    <div class="sub">ISO 3691-4 / ISO 10218-2 / ISO 13849 / ISA-18.2 / ALARA · <span id="clock">--</span></div>
  </div>
  <div id="safetyPill" class="status-pill st-NORMAL">NORMAL</div>
  <div class="controls">
    <input id="opId" class="op-input" value="OP-01" title="조작자 ID (operator_audit.jsonl 기록)" />
    <button class="btn-estop" onclick="postAction('/api/estop', {reason:'DASHBOARD_OPERATOR_ESTOP'})">⛔ 전사 E-STOP</button>
    <button class="btn-reset" onclick="confirmReset()">✅ 비상정지 · 인터록 해제</button>
    <button class="btn-patrol" onclick="postAction('/api/patrol', {zones:['A','B','Q2','Q1']})">🤖 순찰 출동</button>
    <button class="btn-sec" onclick="postAction('/api/clear_lanes', {})">🛣️ 통로 해제</button>
  </div>
</header>

<div class="grid">
  <div style="display:flex; flex-direction:column; gap:14px;">
    <div class="card">
      <h2>
        <span>🗺️ 실시간 시설 맵 (2-Lane 차폐 구조 + KUKA Keepout)</span>
        <span style="font-size:11px; color:var(--muted);" id="gateHolder">Gate Lock: FREE</span>
      </h2>
      <canvas id="mapCanvas" width="760" height="320"></canvas>
      <div class="kpis">
        <div class="kpi"><div class="lbl">ALARA 피폭 절감량</div><div class="val" id="kpiAlara" style="color:#4ade80;">0.000 mSv</div></div>
        <div class="kpi"><div class="lbl">처리 드럼 (PASS / FAIL)</div><div class="val" id="kpiDrums">0 (0 / 0)</div></div>
        <div class="kpi"><div class="lbl">컨베이어 중량 / 선량</div><div class="val" id="kpiConv">0 kg / 0.00</div></div>
        <div class="kpi"><div class="lbl">차단 통로</div><div class="val" id="kpiBlocked" style="font-size:14px;">없음</div></div>
      </div>
    </div>

    <div class="card">
      <h2>
        <span>📦 저장 베이용량 · 2×2 팔레트 · ISO 10218-2 도크 인터록</span>
        <div style="display:flex; gap:5px; flex-wrap:wrap;">
          <button class="btn-demo" onclick="postAction('/api/inject_mock_drum',{preset:'PASS_A'})">+ 정상 A</button>
          <button class="btn-demo" onclick="postAction('/api/inject_mock_drum',{preset:'RECLASS'})">+ 재분류</button>
          <button class="btn-demo" onclick="postAction('/api/inject_mock_drum',{preset:'FAIL_LEAK'})">+ 누출(FAIL)</button>
          <button class="btn-demo" onclick="postAction('/api/inject_mock_drum',{preset:'OVERLOAD'})">+ 과적 195kg</button>
        </div>
      </h2>
      <div class="zone-grid" id="zoneGrid"></div>
      <div class="badge-row" id="bufferRow"></div>
      <div class="badge-row" id="dockRow"></div>
    </div>
  </div>

  <div style="display:flex; flex-direction:column; gap:14px;">
    <div class="card">
      <h2>
        <span>🛡️ 순찰로봇 (Nova Carter) 실시간 안전 텔레메트리</span>
        <div style="display:flex; gap:5px;">
          <button class="btn-sec" style="padding:4px 8px; font-size:11px;" onclick="postAction('/api/patrol',{zones:['Q1','Q2']})">격리구간</button>
          <button class="btn-sec" style="padding:4px 8px; font-size:11px;" onclick="postAction('/api/patrol',{zones:['A','B','C','Q2','Q1']})">전구역(C포함)</button>
        </div>
      </h2>
      <div class="badge-row" id="patrolBadges"></div>
      <div class="kpis" style="grid-template-columns: repeat(2, 1fr);">
        <div class="kpi"><div class="lbl">FSM 상태 / 속도제한</div><div class="val" id="pFsm" style="font-size:15px;">OFFLINE</div></div>
        <div class="kpi"><div class="lbl">배터리 / 위치 (map)</div><div class="val" id="pBat" style="font-size:15px;">100%</div></div>
        <div class="kpi"><div class="lbl">실시간 공간 선량률</div><div class="val" id="pDose" style="font-size:15px;">0.000 mSv/h</div></div>
        <div class="kpi"><div class="lbl">순찰 누적 피폭량</div><div class="val" id="pCum" style="font-size:15px;">0.0000 mSv</div></div>
      </div>
    </div>

    <div class="card">
      <h2><span>⚙️ 멀티로봇 공정 파이프라인 상태</span></h2>
      <div class="pipe-grid" id="pipeGrid"></div>
    </div>

    <div class="card">
      <h2><span>🚨 실시간 경보 · ISA-18.2 감사 피드</span></h2>
      <div class="feed" id="alertFeed"></div>
    </div>
  </div>
</div>

<div id="toast"></div>

<script>
function getOpId() {
  return (document.getElementById('opId').value || 'OP-01').trim();
}
function showToast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg; t.style.display = 'block';
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => t.style.display = 'none', 3800);
}
function confirmReset() {
  const op = getOpId();
  const note = prompt(`[2단계 안전 확인 · 조작자 ${op}]\n현장 위험 요소(과적·Keepout·고선량)가 해소되었습니까?\n해제 사유를 입력하세요:`, '현장 안전 확인 완료');
  if (note === null) return;
  postAction('/api/reset', {operator_id: op, note: note});
}
async function postAction(url, body) {
  try {
    const payload = Object.assign({operator_id: getOpId()}, body || {});
    const res = await fetch(url, {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload)
    });
    const data = await res.json();
    showToast((data.ok ? '✅ ' : '⚠️ ') + (data.message || JSON.stringify(data)));
    pollStatus();
  } catch (e) {
    showToast('❌ 요청 실패: ' + e);
  }
}

function drawMap(st) {
  const c = document.getElementById('mapCanvas');
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);

  const tx = x => ((x + 7.5) / 18.5) * (W - 40) + 20;
  const ty = y => H - (((y + 6.5) / 13.0) * (H - 30) + 15);

  ctx.fillStyle = 'rgba(239, 68, 68, 0.13)';
  ctx.fillRect(tx(-7.5), ty(6.5), tx(0.35) - tx(-7.5), ty(-6.5) - ty(6.5));
  ctx.strokeStyle = 'rgba(239, 68, 68, 0.65)';
  ctx.setLineDash([5, 4]);
  ctx.beginPath(); ctx.moveTo(tx(0.35), ty(6.5)); ctx.lineTo(tx(0.35), ty(-6.5)); ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = '#f87171'; ctx.font = 'bold 11px sans-serif';
  ctx.fillText('KUKA WORKCELL (KEEPOUT X<0.35m)', tx(-7.1), ty(5.7));

  ctx.fillStyle = 'rgba(56, 189, 248, 0.12)';
  ctx.fillRect(tx(0.0), ty(3.1), tx(9.5) - tx(0.0), ty(1.3) - ty(3.1));
  ctx.fillStyle = 'rgba(249, 115, 22, 0.12)';
  ctx.fillRect(tx(0.0), ty(-1.6), tx(9.5) - tx(0.0), ty(-3.4) - ty(-1.6));
  ctx.fillStyle = 'rgba(167, 139, 250, 0.12)';
  ctx.fillRect(tx(8.0), ty(3.1), tx(9.6) - tx(8.0), ty(-3.4) - ty(3.1));

  ctx.strokeStyle = '#64748b'; ctx.lineWidth = 5;
  ctx.beginPath(); ctx.moveTo(tx(0.0), ty(-0.3)); ctx.lineTo(tx(7.6), ty(-0.3)); ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(tx(0.0), ty(6.0)); ctx.lineTo(tx(0.0), ty(3.1));
  ctx.moveTo(tx(0.0), ty(1.3)); ctx.lineTo(tx(0.0), ty(-1.6));
  ctx.moveTo(tx(0.0), ty(-3.4)); ctx.lineTo(tx(0.0), ty(-6.0));
  ctx.stroke(); ctx.lineWidth = 1;

  ctx.fillStyle = 'rgba(34, 197, 94, 0.32)';
  ctx.fillRect(tx(8.2), ty(0.5), tx(9.4) - tx(8.2), ty(-0.5) - ty(0.5));
  ctx.fillStyle = '#4ade80'; ctx.font = 'bold 10px sans-serif';
  ctx.fillText('DECON 3s', tx(8.15), ty(-0.8));

  const bays = [
    {id:'A', x:2.2, y:4.8, q:false}, {id:'B', x:5.0, y:4.8, q:false}, {id:'C', x:7.8, y:4.8, q:false},
    {id:'Q1', x:3.0, y:-5.0, q:true}, {id:'Q2', x:6.4, y:-5.0, q:true}
  ];
  for (const b of bays) {
    const z = st.zones[b.id] || {occupied:0, capacity:4};
    ctx.strokeStyle = b.q ? '#f97316' : '#38bdf8';
    ctx.fillStyle = b.q ? 'rgba(249,115,22,0.14)' : 'rgba(56,189,248,0.14)';
    ctx.fillRect(tx(b.x - 1.0), ty(b.y + 1.0), tx(b.x + 1.0) - tx(b.x - 1.0), ty(b.y - 1.0) - ty(b.y + 1.0));
    ctx.strokeRect(tx(b.x - 1.0), ty(b.y + 1.0), tx(b.x + 1.0) - tx(b.x - 1.0), ty(b.y - 1.0) - ty(b.y + 1.0));
    ctx.fillStyle = '#e2e8f0'; ctx.font = 'bold 12px sans-serif';
    ctx.fillText(`Bay ${b.id} (${z.occupied}/${z.capacity})`, tx(b.x - 0.85), ty(b.y + 0.05));
  }

  const fpos = st.robots.positions_xy.forklift_b;
  if (fpos) {
    ctx.fillStyle = '#facc15';
    ctx.fillRect(tx(fpos[0]) - 9, ty(fpos[1]) - 9, 18, 18);
    ctx.fillStyle = '#000'; ctx.font = 'bold 10px sans-serif';
    ctx.fillText('FB', tx(fpos[0]) - 6, ty(fpos[1]) + 4);
  }

  const p = st.robots.patrol_status;
  const ppos = (p && p.position_xy) || st.robots.positions_xy.nova_carter;
  if (ppos) {
    const px = tx(ppos[0]), py = ty(ppos[1]);
    ctx.beginPath(); ctx.arc(px, py, 10, 0, Math.PI * 2);
    ctx.fillStyle = (p.estop_latched || !st.patrol_comm_ok) ? '#ef4444' : (p.fsm_state === 'DECON' ? '#22c55e' : '#38bdf8');
    ctx.fill();
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2; ctx.stroke(); ctx.lineWidth = 1;
    ctx.fillStyle = '#fff'; ctx.font = 'bold 10px sans-serif';
    ctx.fillText(`NC (${p.fsm_state})`, px + 13, py + 4);
  }
}

async function pollStatus() {
  try {
    const res = await fetch('/api/status');
    const st = await res.json();

    document.getElementById('clock').textContent = new Date().toLocaleTimeString('ko-KR');
    const pill = document.getElementById('safetyPill');
    pill.textContent = st.safety_state + (st.estop_reason ? ` (${st.estop_reason})` : '');
    pill.className = 'status-pill st-' + st.safety_state;

    document.getElementById('gateHolder').textContent = 'Gate Lock: ' + (st.active_gate_holder || 'FREE');
    document.getElementById('kpiAlara').textContent = st.human_dose_saved_msv.toFixed(4) + ' mSv';
    document.getElementById('kpiDrums').textContent = `${st.stats.processed} (${st.stats.pass + st.stats.reclassified} / ${st.stats.fail})`;
    document.getElementById('kpiConv').textContent = `${st.conveyor.weight_kg.toFixed(1)}kg / ${st.conveyor.dose_msvh.toFixed(2)}`;
    document.getElementById('kpiBlocked').textContent = st.blocked_lanes.length ? st.blocked_lanes.join(', ') : '없음';

    const zg = document.getElementById('zoneGrid');
    zg.innerHTML = '';
    for (const zid of ['A','B','C','Q1','Q2']) {
      const z = st.zones[zid]; if (!z) continue;
      const isQ = zid.startsWith('Q');
      const dots = z.slots.map(s => `<div class="slot-dot ${s ? (isQ?'occ-q':'occ') : ''}" title="${s||'empty'}"></div>`).join('');
      zg.innerHTML += `<div class="zone-box"><div class="zname">Bay ${zid}</div>
        <div class="zsub">${z.occupied}/${z.capacity} · ${z.cumulative_msv.toFixed(4)}mSv</div>
        <div class="slots">${dots}</div></div>`;
    }

    document.getElementById('bufferRow').innerHTML = ['A','B','C'].map(g => {
      const arr = st.pallet_buffers[g] || [];
      return `<span class="badge">2×2 팔레트 ${g}: ${arr.length}/4 ${arr.length ? '['+arr.join(',')+']' : ''}</span>`;
    }).join('');

    document.getElementById('dockRow').innerHTML = Object.entries(st.dock_occupants || {}).map(([d, occ]) =>
      `<span class="badge ${occ ? 'b-warn' : 'b-ok'}">${d.replace('clean_pallet_dock_','Dock ').replace('overpack_pallet_dock','Overpack Dock')}: ${occ ? 'LOCKED('+occ+')' : 'CLEAR'}</span>`
    ).join('');

    const p = st.robots.patrol_status;
    document.getElementById('pFsm').textContent = `${p.fsm_state} · ${Number(p.speed_limit_mps||0).toFixed(2)} m/s`;
    document.getElementById('pBat').textContent = `${Number(p.battery_pct||0).toFixed(1)}% · (${(p.position_xy||[0,0]).map(v=>Number(v).toFixed(2)).join(', ')})`;
    document.getElementById('pDose').textContent = `${Number(p.latest_dose_msvh||0).toFixed(4)} mSv/h`;
    document.getElementById('pCum').textContent = `${Number(p.cumulative_msv||0).toFixed(6)} mSv`;
    document.getElementById('patrolBadges').innerHTML = [
      `<span class="badge ${st.patrol_comm_ok?'b-ok':'b-bad'}">통신: ${st.patrol_comm_ok?'ONLINE':'COMM_LOST'}</span>`,
      `<span class="badge ${p.estop_latched?'b-bad':'b-ok'}">E-Stop: ${p.estop_latched?'LATCHED':'CLEAR'}</span>`,
      `<span class="badge ${p.lidar_ok?'b-ok':'b-bad'}">2D LiDAR: ${p.lidar_ok?'OK':'FAULT'}</span>`,
      `<span class="badge ${p.amcl_ok?'b-ok':'b-bad'}">AMCL: ${p.amcl_ok?'OK':'FAULT'}</span>`,
      `<span class="badge ${p.in_keepout?'b-bad':'b-ok'}">Keepout: ${p.in_keepout?'VIOLATION':'SAFE'}</span>`,
    ].join('');

    const labels = {kuka_sorter:'KUKA #1 (검사·분류)', kuka_overpack:'KUKA #2 (320L 오버팩)', forklift_b:'Forklift B (이송)', nova_carter:'Nova Carter (순찰)'};
    document.getElementById('pipeGrid').innerHTML = Object.entries(st.robots.pipeline_jobs).map(([k, v]) =>
      `<div class="pipe-item"><div class="pname">${labels[k]||k}: <span style="color:var(--accent)">${v.state}</span></div>
       <div class="pdetail">${v.drum_id ? '['+v.drum_id+'] ' : ''}${v.detail||''}</div></div>`
    ).join('');

    document.getElementById('alertFeed').innerHTML = st.alerts.length ? st.alerts.map(a =>
      `<div class="feed-row ${a.severity}"><strong>[${a.alert_type}]</strong> (${a.source}/${a.zone_id}) ${a.summary}` +
      (a.count > 1 ? `<span class="cnt-tag">×${a.count}</span>` : '') +
      `<div class="ts">${a.last_seen_utc || a.timestamp_utc}</div></div>`
    ).join('') : '<div style="color:var(--muted);">활성 경보 없음 — 정상 운전 중</div>';

    drawMap(st);
  } catch (e) {}
}
setInterval(pollStatus, 600);
pollStatus();
</script>
</body>
</html>
"""


class DashboardServer:
    """Embedded threaded HTTP server serving the live SCADA Web Control Dashboard."""

    def __init__(
        self,
        host: str,
        port: int,
        get_status_cb: Callable[[], Dict[str, Any]],
        estop_cb: Callable[..., Tuple[bool, str]],
        reset_cb: Callable[..., Tuple[bool, str]],
        patrol_cb: Callable[..., Tuple[bool, str]],
        clear_lanes_cb: Callable[..., Tuple[bool, str]],
        mock_drum_cb: Callable[..., Tuple[bool, str]],
    ):
        self.host = host
        self.port = int(port)
        self._get_status = get_status_cb
        self._estop = estop_cb
        self._reset = reset_cb
        self._patrol = patrol_cb
        self._clear_lanes = clear_lanes_cb
        self._mock_drum = mock_drum_cb
        self._server: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        parent = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, _format, *_args):
                return

            def _send_json(self, code: int, payload: dict) -> None:
                raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

            def _read_json(self) -> dict:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0:
                    return {}
                try:
                    return json.loads(self.rfile.read(length).decode("utf-8"))
                except Exception:
                    return {}

            def do_GET(self):
                if self.path in ("/", "/index.html"):
                    raw = DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                elif self.path == "/api/status":
                    self._send_json(200, parent._get_status())
                else:
                    self._send_json(404, {"ok": False, "message": "Not found"})

            def do_POST(self):
                body = self._read_json()
                op_id = str(body.get("operator_id", "OPERATOR"))
                if self.path == "/api/estop":
                    ok, msg = parent._estop(str(body.get("reason", "DASHBOARD_ESTOP")), op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif self.path == "/api/reset":
                    ok, msg = parent._reset(op_id, str(body.get("note", "")))
                    self._send_json(200, {"ok": ok, "message": msg})
                elif self.path == "/api/patrol":
                    zones = body.get("zones", ["A", "B", "Q2", "Q1"])
                    ok, msg = parent._patrol(list(zones), False, op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif self.path == "/api/clear_lanes":
                    ok, msg = parent._clear_lanes(op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif self.path == "/api/inject_mock_drum":
                    preset = str(body.get("preset", "PASS_A"))
                    ok, msg = parent._mock_drum(preset, op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                else:
                    self._send_json(404, {"ok": False, "message": "Not found"})

        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, name="manager_dashboard_http", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
