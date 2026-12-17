"""Offline-capable Industrial SCADA HMI Web Dashboard for nuclear_manager.

Uses Python standard library ThreadingHTTPServer (zero external pip/CDN dependencies).
Features:
- NUREG-0700 fixed 2x3 control-room layout (no accidental drag/resize drift across shifts)
- Neutral monochrome Dark / Light / High-Contrast (Okabe-Ito colorblind-safe) modes
- Zero emojis, authentic facility title ("방사성폐기물 인수·저장시설 제어시스템"), natural noun-ending Korean copy
- Role-Based Access Control (RBAC) + Two-Person Rule co-approval for E-Stop reset
- Separated Commissioning/Test Tools modal (isolated from live operational controls)
- Directional map icons with real heading FOV sight cones (Nova Carter & Forklift B)
- Live selectable patrol camera quality (low 240p / medium 480p / high 800p, 0% load when off)
- Real incident snapshot archival & viewer modal (logs/snapshots/*.jpg + logs/incident_records.jsonl)
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import inspect
import http.client
import os
import json
import re
import threading
from typing import Any, Callable, Dict, List, Optional, Tuple


ROLE_PERMISSIONS: Dict[str, Dict[str, Any]] = {
    "FULL_ADMIN": {
        "label": "총괄 제어자",
        "can_estop": True,
        "can_operate": True,
        "can_approve_reset": True,
        "can_test_tools": True,
    },
    "SAFETY_SUPERVISOR": {
        "label": "안전관리자",
        "can_estop": True,
        "can_operate": True,
        "can_approve_reset": True,
        "can_test_tools": False,
    },
    "OPERATOR": {
        "label": "주제어실 운전원",
        "can_estop": True,
        "can_operate": True,
        "can_approve_reset": False,
        "can_test_tools": False,
    },
    "VIEWER": {
        "label": "방사선 감시자",
        "can_estop": False,
        "can_operate": False,
        "can_approve_reset": False,
        "can_test_tools": False,
    },
}

AUTHORIZED_ACCOUNTS: Dict[str, Dict[str, str]] = {
    # Project team members: full control over all functions
    "10051": {"name": "김용수", "role": "FULL_ADMIN"},
    "10217": {"name": "고민진", "role": "FULL_ADMIN"},
    "10087": {"name": "송현석", "role": "FULL_ADMIN"},
    "10124": {"name": "최원준", "role": "FULL_ADMIN"},
    "10164": {"name": "남현진", "role": "FULL_ADMIN"},
    # Additional role-separated accounts for RBAC / Two-Person Rule demonstration
    "20001": {"name": "김안전", "role": "SAFETY_SUPERVISOR"},
    "30001": {"name": "박운전", "role": "OPERATOR"},
    "40001": {"name": "최감시", "role": "VIEWER"},
}

AUTHORIZED_OPERATORS: Dict[str, str] = {k: v["name"] for k, v in AUTHORIZED_ACCOUNTS.items()}


def authenticate_operator(emp_id: str, name: str) -> Tuple[bool, str, Optional[Dict[str, Any]]]:
    """Authenticate operator and return role & RBAC permission map."""
    eid = str(emp_id or "").strip()
    nm = str(name or "").strip()
    if not eid or not nm:
        return False, "사번과 성명 모두 입력 필요", None
    acct = AUTHORIZED_ACCOUNTS.get(eid)
    if acct is None or acct["name"] != nm:
        return False, "미등록 사번 또는 성명 불일치 — 인가된 인원만 접근 가능", None
    role = acct["role"]
    perms = dict(ROLE_PERMISSIONS[role])
    profile = {
        "emp_id": eid,
        "name": nm,
        "role": role,
        "role_label": perms["label"],
        "permissions": {
            "can_estop": perms["can_estop"],
            "can_operate": perms["can_operate"],
            "can_approve_reset": perms["can_approve_reset"],
            "can_test_tools": perms["can_test_tools"],
        },
    }
    return True, f"{eid} {nm} ({perms['label']})", profile


def verify_operator(emp_id: str, name: str) -> Tuple[bool, str]:
    """Verify employee ID and name against authorized nuclear control-room accounts."""
    ok, msg, _ = authenticate_operator(emp_id, name)
    return ok, msg


def _extract_emp_id(body: dict) -> str:
    raw = str(body.get("emp_id", "")).strip()
    if raw:
        return raw
    op = str(body.get("operator_id", "")).strip()
    m = re.match(r"^(\d{5})\b", op)
    return m.group(1) if m else ""


def _get_requester_perms(body: dict) -> Optional[Dict[str, Any]]:
    eid = _extract_emp_id(body)
    acct = AUTHORIZED_ACCOUNTS.get(eid)
    if acct is None:
        return None
    return ROLE_PERMISSIONS[acct["role"]]


DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="ko" data-theme="dark">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>방사성폐기물 인수·저장시설 제어시스템</title>
<style>
  :root, [data-theme="dark"] {
    --bg: #0c0d10;
    --header-bg: #121418;
    --panel: #16181e;
    --panel-inner: #1d2028;
    --border: #2c303a;
    --border-strong: #484e5e;
    --text: #e6e8ec;
    --text-soft: #b8bec8;
    --muted: #828998;
    --btn-bg: #262a34;
    --btn-border: #3b404e;
    --btn-text: #e6e8ec;
    --btn-primary-bg: #323846;
    --btn-primary-border: #586277;

    --sig-crit: #dc2626;
    --sig-crit-bg: rgba(220, 38, 38, 0.22);
    --sig-crit-text: #fecaca;
    --sig-warn: #d97706;
    --sig-warn-bg: rgba(217, 119, 6, 0.20);
    --sig-warn-text: #fde68a;
    --sig-ok-bg: #1e222b;
    --sig-ok-border: #3a404e;
    --sig-ok-text: #cdd3dd;

    --canvas-bg: #101217;
    --slot-empty: #242832;
    --slot-clean: #7b8496;
    --slot-quarantine: #d97706;
  }

  [data-theme="light"] {
    --bg: #eceef2;
    --header-bg: #f8f9fb;
    --panel: #ffffff;
    --panel-inner: #f3f5f8;
    --border: #d2d6de;
    --border-strong: #9ca3b0;
    --text: #14171f;
    --text-soft: #374151;
    --muted: #646c7a;
    --btn-bg: #e5e8ee;
    --btn-border: #bfc5d0;
    --btn-text: #14171f;
    --btn-primary-bg: #2e3440;
    --btn-primary-border: #1f242d;

    --sig-crit: #c81e1e;
    --sig-crit-bg: #fde8e8;
    --sig-crit-text: #9b1c1c;
    --sig-warn: #b45309;
    --sig-warn-bg: #fef3c7;
    --sig-warn-text: #92400e;
    --sig-ok-bg: #eef0f4;
    --sig-ok-border: #c5cbd6;
    --sig-ok-text: #374151;

    --canvas-bg: #f6f7f9;
    --slot-empty: #dce0e7;
    --slot-clean: #5c6678;
    --slot-quarantine: #b45309;
  }

  /* High-Contrast Colorblind-Safe Mode (Okabe-Ito palette + explicit borders/patterns) */
  [data-theme="cb"] {
    --bg: #0b0d12;
    --header-bg: #12151d;
    --panel: #171b24;
    --panel-inner: #1f2430;
    --border: #3d4659;
    --border-strong: #6b7894;
    --text: #ffffff;
    --text-soft: #dde3ee;
    --muted: #a6b0c3;
    --btn-bg: #283040;
    --btn-border: #5a6782;
    --btn-text: #ffffff;
    --btn-primary-bg: #0072B2;
    --btn-primary-border: #56B4E9;

    --sig-crit: #D55E00;
    --sig-crit-bg: rgba(213, 94, 0, 0.28);
    --sig-crit-text: #ffd6b8;
    --sig-warn: #E69F00;
    --sig-warn-bg: rgba(230, 159, 0, 0.25);
    --sig-warn-text: #fff3b0;
    --sig-ok-bg: rgba(0, 114, 178, 0.22);
    --sig-ok-border: #56B4E9;
    --sig-ok-text: #bae6fd;

    --canvas-bg: #0e1118;
    --slot-empty: #2a3140;
    --slot-clean: #56B4E9;
    --slot-quarantine: #E69F00;
  }

  * { box-sizing: border-box; }
  body {
    margin: 0;
    font-family: 'Malgun Gothic', 'Apple SD Gothic Neo', 'Noto Sans KR', 'Segoe UI', system-ui, sans-serif;
    background: var(--bg);
    color: var(--text);
    font-size: 13px;
  }

  header {
    display: flex; align-items: center; justify-content: space-between;
    padding: 11px 20px; background: var(--header-bg); border-bottom: 1px solid var(--border);
    position: sticky; top: 0; z-index: 20; gap: 10px; flex-wrap: wrap;
  }
  .title-block h1 { margin: 0; font-size: 16.5px; letter-spacing: -0.2px; color: var(--text); }
  .title-block .sub { color: var(--muted); font-size: 11px; margin-top: 3px; }
  .term-sub { display: block; color: var(--muted); font-size: 10.5px; font-weight: 400; margin-top: 2px; }
  .term-inline { color: var(--muted); font-size: 11px; font-weight: 400; margin-left: 6px; }

  .status-pill {
    padding: 6px 14px; border-radius: 6px; font-weight: 800; font-size: 13px;
    border: 1.5px solid var(--sig-ok-border); background: var(--sig-ok-bg); color: var(--sig-ok-text);
  }
  .st-WARNING { background: var(--sig-warn-bg); color: var(--sig-warn-text); border-color: var(--sig-warn); border-style: dashed; }
  .st-INTERLOCK_HOLD { background: var(--sig-warn-bg); color: var(--sig-warn-text); border-color: var(--sig-warn); border-width: 2px; }
  .st-EMERGENCY_STOP {
    background: var(--sig-crit); color: #ffffff; border-color: #ffffff; border-width: 2px;
    animation: pulse 1s infinite;
  }
  @keyframes pulse { 0%,100% { opacity: 1; } 50% { opacity: 0.72; } }

  .controls { display: flex; gap: 7px; flex-wrap: wrap; align-items: center; }
  select, input[type="text"] {
    background: var(--panel-inner); color: var(--text); border: 1px solid var(--border-strong);
    border-radius: 6px; padding: 6px 8px; font-size: 12px; font-family: inherit;
  }
  button {
    cursor: pointer; border-radius: 6px; padding: 7px 11px;
    font-weight: 700; font-size: 12px; font-family: inherit;
    background: var(--btn-bg); color: var(--btn-text); border: 1px solid var(--btn-border);
  }
  button:hover { filter: brightness(1.1); }
  .btn-primary {
    background: var(--btn-primary-bg); color: #ffffff; border-color: var(--btn-primary-border);
  }
  .btn-estop {
    background: var(--sig-crit); color: #ffffff; border: 2px solid rgba(255,255,255,0.45);
    padding: 7px 14px; letter-spacing: 0.3px;
  }
  .btn-reset {
    background: var(--panel-inner); color: var(--text); border: 1.5px solid var(--sig-warn);
  }
  .btn-size {
    padding: 3px 7px; font-size: 10.5px; border-radius: 5px;
    background: var(--panel-inner); color: var(--text-soft); border: 1px solid var(--border);
  }
  .btn-size:hover { border-color: var(--border-strong); color: var(--text); }
  .op-badge {
    background: var(--panel-inner); color: var(--text-soft); border: 1px solid var(--border);
    border-radius: 6px; padding: 6px 10px; font-size: 12px; font-weight: 700;
  }

  /* Top Floating Live Safety Alert Popup */
  .alert-popup {
    position: fixed; top: 68px; left: 50%; transform: translateX(-50%);
    z-index: 150; width: min(780px, calc(100vw - 32px));
    border-radius: 8px; padding: 12px 16px;
    display: none; align-items: center; justify-content: space-between; gap: 14px;
    box-shadow: 0 12px 32px rgba(0, 0, 0, 0.55);
    border: 2px solid var(--sig-warn); background: var(--header-bg);
  }
  .alert-popup.show { display: flex; }
  .alert-popup.sev-HIGH {
    border-color: var(--sig-crit);
    box-shadow: 0 0 0 2px var(--sig-crit), 0 12px 32px rgba(0, 0, 0, 0.65);
  }
  .alert-popup.sev-MEDIUM { border-color: var(--sig-warn); border-style: dashed; }
  .popup-tag {
    display: inline-block; padding: 3px 8px; border-radius: 4px; font-size: 11px; font-weight: 800;
    margin-right: 8px; vertical-align: middle;
  }
  .sev-HIGH .popup-tag { background: var(--sig-crit); color: #ffffff; }
  .sev-MEDIUM .popup-tag { background: var(--sig-warn); color: #111111; }
  .popup-body { flex: 1; line-height: 1.45; }
  .popup-title { font-size: 13.5px; font-weight: 800; color: var(--text); }
  .popup-desc { font-size: 12px; color: var(--text-soft); margin-top: 3px; }
  .popup-meta { font-size: 10.5px; color: var(--muted); margin-top: 2px; }
  .popup-actions { display: flex; gap: 6px; flex-shrink: 0; }

  /* NUREG-0700 Fixed 2x3 Control-Room Board (50:50 locked layout across shifts) */
  .board {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 14px;
    padding: 14px 20px 24px;
    align-items: stretch;
  }
  @media (max-width: 1000px) {
    .board { grid-template-columns: 1fr; padding: 4px 6px 14px; gap: 8px; }
    header { padding: 4px 8px; gap: 6px; min-height: 30px; }
    .title-block h1 { font-size: 13px; }
    .title-block .sub { display: none; }
    .controls { display: none; }
    .workspace-tabs { padding: 4px 8px; gap: 5px; }
    .workspace-tabs button { padding: 4px 8px; font-size: 11px; }
    .status-pill { padding: 2px 8px; font-size: 11px; }
    .card { padding: 6px 8px 8px; gap: 5px; }
    .card-head { padding-bottom: 4px; gap: 4px; }
    .card-title { font-size: 12.5px; }
    .card-title .term-inline { display: none; }
    #gateHolder, #btnClearLanes, #btnPatrolSnap { display: none; }
    .card[data-widget-id="map"] { order: 1; height: auto; }
    .card[data-widget-id="map"] .kpis { display: grid; grid-template-columns: repeat(2, 1fr); gap: 4px; }
    .card[data-widget-id="map"] .kpi { padding: 3px 6px; }
    .card[data-widget-id="map"] .kpi .lbl { font-size: 10px; }
    .card[data-widget-id="map"] .kpi .term-sub { display: none; }
    .card[data-widget-id="map"] .kpi .val { font-size: 11.5px; margin-top: 1px; }
    .card[data-widget-id="map"] .kpi:nth-child(n+3) { display: none; }
    .card[data-widget-id="storage_db"] { order: 2; height: auto; min-height: 360px; }
    .card[data-widget-id="alerts"] { order: 3; }
    .card[data-widget-id="patrol"] { order: 4; }
    .card[data-widget-id="camera"] { order: 5; }
  }
  .card {
    position: relative;
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 12px 14px 14px;
    display: flex;
    flex-direction: column;
    gap: 10px;
    overflow: hidden;
  }
  .card-row-1 { height: auto; min-height: 455px; }
  .card.map-expanded { position:fixed; inset:8vh 4vw; height:84vh; z-index:140; box-shadow:0 0 0 100vmax #0009; }
  .card-row-2 { height: 290px; }
  .card-row-3 { height: 230px; }
  .card-span-2 { grid-column: 1 / -1; height: auto; min-height: 310px; }
  .card-head {
    display: flex; justify-content: space-between; align-items: center;
    gap: 8px; flex-wrap: wrap; user-select: none;
    padding-bottom: 6px; border-bottom: 1px solid var(--border);
  }
  .card-title {
    display: flex; align-items: center; gap: 8px;
    margin: 0; font-size: 13.5px; font-weight: 800; color: var(--text);
  }
  .head-right { display: flex; align-items: center; gap: 6px; flex-wrap: wrap; }
  .hint { color: var(--muted); font-size: 11px; }
  button:disabled, select:disabled { opacity: 0.42; cursor: not-allowed; filter: none; }
  .role-tag {
    display: inline-block; margin-left: 6px; padding: 1px 6px; border-radius: 4px;
    font-size: 10.5px; font-weight: 800; background: var(--btn-bg); color: var(--text);
    border: 1px solid var(--border-strong);
  }
  .test-banner {
    background: var(--sig-warn-bg); color: var(--sig-warn-text);
    border: 1px dashed var(--sig-warn); border-radius: 6px; padding: 8px 10px;
    font-size: 12px; font-weight: 700; margin-bottom: 12px;
  }
  .modal-field { margin-bottom: 10px; }
  .modal-field label { display: block; font-size: 11.5px; font-weight: 700; color: var(--text-soft); margin-bottom: 4px; }
  .modal-field input[type="text"], .modal-field select { width: 100%; padding: 8px 10px; font-size: 13px; }
  .modal-check { display: flex; align-items: center; gap: 8px; font-size: 12px; color: var(--text); margin: 10px 0 12px; cursor: pointer; }
  .modal-err { color: var(--sig-crit-text); background: var(--sig-crit-bg); border-radius: 4px; padding: 6px 8px; font-size: 12px; font-weight: 700; margin-bottom: 10px; display: none; }
  .modal-err.show { display: block; }
  .modal-foot { display: flex; justify-content: flex-end; gap: 8px; margin-top: 10px; }

  .kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(135px, 1fr)); gap: 8px; }
  .kpi { background: var(--panel-inner); border: 1px solid var(--border); border-radius: 6px; padding: 8px 10px; }
  .kpi .lbl { color: var(--text-soft); font-size: 11.5px; font-weight: 700; }
  .kpi .val { font-size: 15px; font-weight: 800; margin-top: 4px; color: var(--text); }

  .workspace-tabs { display:flex; gap:8px; padding:10px 16px; flex-wrap:wrap; }
  [hidden] { display:none !important; }
  .map-wrap { position: relative; width: 100%; aspect-ratio: 43.2 / 28.0; min-height: 220px; max-height: 540px; display: flex; overflow: hidden; }
  .card.map-expanded .map-wrap { flex: 1; aspect-ratio: auto; max-height: none; }
  canvas { width: 100%; height: 100%; min-height: 220px; background: var(--canvas-bg); border: 1px solid var(--border); border-radius: 6px; display: block; cursor: grab; }
  canvas.dragging { cursor: grabbing; }
  .map-zoom-ctrls {
    position: absolute; top: 8px; right: 8px; z-index: 6;
    display: flex; flex-direction: column; gap: 4px;
  }
  .map-zoom-ctrls button {
    width: 26px; height: 26px; padding: 0; font-size: 13px; font-weight: 800; line-height: 1;
    display: flex; align-items: center; justify-content: center;
    background: rgba(15, 23, 42, 0.85); color: #e2e8f0; border: 1px solid var(--border-strong); border-radius: 5px;
  }
  .map-zoom-ctrls button:hover { background: var(--btn-primary-bg); color: #fff; }
  .map-hint-chip {
    position: absolute; bottom: 8px; right: 8px; z-index: 5; pointer-events: none;
    padding: 2px 7px; border-radius: 4px; font-size: 10px; font-weight: 700;
    background: rgba(15, 23, 42, 0.78); color: #94a3b8; border: 1px solid var(--border);
  }
  .map-legend-chip {
    position: absolute; top: 8px; left: 8px; z-index: 5; pointer-events: none;
    display: flex; align-items: center; gap: 8px;
    padding: 3px 9px; border-radius: 5px; font-size: 10.5px; font-weight: 700;
    background: rgba(15, 23, 42, 0.84); color: #e2e8f0; border: 1px solid var(--border-strong);
  }
  .map-legend-chip .dot { display: inline-block; width: 7px; height: 7px; border-radius: 50%; margin-right: 3px; vertical-align: middle; }

  .cam-wrap {
    position: relative; width: 100%; flex: 1; min-height: 170px;
    background: var(--canvas-bg); border: 1px solid var(--border); border-radius: 6px;
    display: flex; align-items: center; justify-content: center; overflow: hidden;
  }
  .cam-wrap img { width: 100%; height: 100%; object-fit: contain; display: none; }
  .cam-placeholder { color: var(--muted); text-align: center; padding: 16px 14px; line-height: 1.6; font-size: 12px; }
  .cam-tag {
    position: absolute; top: 8px; left: 8px; padding: 3px 8px; border-radius: 4px;
    font-size: 11px; font-weight: 700; background: var(--header-bg); color: var(--text-soft);
    border: 1px solid var(--border);
  }

  .badge-row { display: flex; gap: 6px; flex-wrap: wrap; }
  .badge {
    padding: 4px 8px; border-radius: 5px; font-size: 11px; font-weight: 700;
    background: var(--sig-ok-bg); color: var(--sig-ok-text); border: 1px solid var(--sig-ok-border);
  }
  .b-warn { background: var(--sig-warn-bg); color: var(--sig-warn-text); border: 1.5px dashed var(--sig-warn); }
  .b-bad { background: var(--sig-crit-bg); color: var(--sig-crit-text); border: 1.5px solid var(--sig-crit); }

  .zone-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(110px, 1fr)); gap: 8px; }
  .zone-box { background: var(--panel-inner); border: 1px solid var(--border); border-radius: 6px; padding: 8px; text-align: center; }
  .zone-box .zname { font-weight: 800; font-size: 12.5px; color: var(--text); }
  .zone-box .zsub { color: var(--muted); font-size: 10.5px; margin-top: 2px; }
  .slots { display: flex; justify-content: center; gap: 4px; margin-top: 6px; }
  .slot-grid-2x2 { display: grid; grid-template-columns: repeat(2, 1fr); gap: 4px; margin-top: 6px; }
  .slot-cell {
    border-radius: 4px; padding: 4px 3px; font-size: 10px; font-weight: 700;
    background: var(--slot-empty); color: var(--muted); border: 1px dashed var(--border-strong);
    display: flex; flex-direction: column; align-items: center; gap: 2px;
  }
  .slot-cell.occ { background: rgba(56, 189, 248, 0.14); color: var(--text); border: 1.5px solid var(--slot-clean); }
  .slot-cell.occ-a { background: rgba(234, 179, 8, 0.16); color: var(--text); border: 1.5px solid #eab308; }
  .slot-cell.occ-b { background: rgba(56, 189, 248, 0.16); color: var(--text); border: 1.5px solid #38bdf8; }
  .slot-cell.occ-q { background: rgba(217, 119, 6, 0.18); color: var(--text); border: 1.5px solid var(--slot-quarantine); }
  .slot-cell.alarm {
    background: var(--sig-crit-bg); color: var(--sig-crit-text); border: 1.5px solid var(--sig-crit);
    box-shadow: 0 0 0 1px var(--sig-crit);
  }
  .slot-dot { width: 12px; height: 12px; border-radius: 2px; background: var(--slot-empty); border: 1px solid var(--border-strong); }
  .slot-dot.occ { background: var(--slot-clean); border-color: var(--text-soft); }
  .slot-dot.occ-q {
    background: var(--slot-quarantine); border-color: var(--sig-warn);
    background-image: repeating-linear-gradient(45deg, transparent, transparent 2px, rgba(0,0,0,0.3) 2px, rgba(0,0,0,0.3) 4px);
  }
  .db-table-wrap { max-height: 260px; overflow-y: auto; border: 1px solid var(--border); border-radius: 6px; }
  .db-table { width: 100%; border-collapse: collapse; font-size: 11.5px; }
  .db-table th, .db-table td { padding: 5px 8px; border-bottom: 1px solid var(--border); text-align: left; }
  .db-table th { position: sticky; top: 0; background: var(--panel-inner); color: var(--text-soft); font-weight: 800; z-index: 2; }
  .db-table tr.db-row-alarm { background: var(--sig-crit-bg); color: var(--sig-crit-text); font-weight: 700; }
  .db-table tr.db-row-ok td:last-child { color: var(--sig-ok-text); }
  .db-pill { display: inline-block; padding: 1px 6px; border-radius: 4px; font-size: 10.5px; font-weight: 800; background: var(--btn-bg); color: var(--text-soft); }
  .db-pill.ok { background: var(--sig-ok-bg); color: var(--sig-ok-text); }
  .db-pill.alarm { background: var(--sig-crit); color: #ffffff; }
  .db-pill.warn { background: var(--sig-warn); color: #111111; }
  .btn-size.active { background: var(--btn-primary-bg); color: #ffffff; border-color: var(--btn-primary-border); }

  .pipe-grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(185px, 1fr)); gap: 8px; }
  .pipe-item { background: var(--panel-inner); border: 1px solid var(--border); border-radius: 6px; padding: 8px 10px; }
  .pipe-item .pname { font-weight: 700; color: var(--text); display: flex; justify-content: space-between; align-items: center; gap: 6px; }
  .pipe-item .pstate { font-size: 11px; font-weight: 800; color: var(--text-soft); padding: 1px 6px; border-radius: 4px; background: var(--sig-ok-bg); }
  .pipe-item .pstate.st-alert { color: var(--sig-crit-text); background: var(--sig-crit-bg); }
  .pipe-item .pstate.st-wait { color: var(--sig-warn-text); background: var(--sig-warn-bg); }
  .pipe-item .pdetail { color: var(--muted); font-size: 11px; margin-top: 4px; }

  .feed { flex: 1; min-height: 150px; overflow-y: auto; display: flex; flex-direction: column; gap: 5px; }
  .feed-row {
    background: var(--panel-inner); border-left: 3px solid var(--border-strong);
    padding: 7px 10px; border-radius: 4px; font-size: 12px; line-height: 1.45;
    display: flex; justify-content: space-between; align-items: flex-start; gap: 8px;
  }
  .feed-row.HIGH { border-left-color: var(--sig-crit); background: var(--sig-crit-bg); }
  .feed-row.MEDIUM { border-left-color: var(--sig-warn); background: var(--sig-warn-bg); }
  .feed-row .ts { color: var(--muted); font-size: 10.5px; margin-top: 2px; }
  .sev-pill {
    display: inline-block; padding: 1px 6px; border-radius: 3px; font-size: 10.5px; font-weight: 800;
    margin-right: 6px; background: var(--btn-bg); color: var(--text-soft);
  }
  .HIGH .sev-pill { background: var(--sig-crit); color: #ffffff; }
  .MEDIUM .sev-pill { background: var(--sig-warn); color: #111111; }
  .cnt-tag {
    background: var(--sig-crit); color: #ffffff; border-radius: 99px;
    padding: 1px 6px; font-size: 10px; font-weight: 800; margin-left: 6px;
  }

  #toast {
    position: fixed; bottom: 16px; right: 16px; background: var(--header-bg); color: var(--text);
    border: 1px solid var(--border-strong); padding: 10px 14px; border-radius: 6px;
    display: none; z-index: 160; box-shadow: 0 6px 20px rgba(0,0,0,0.45); font-size: 12px;
  }

  /* Generic Modal (Guide + Incident Snapshot Viewer) */
  .modal-backdrop {
    position: fixed; inset: 0; z-index: 190;
    background: rgba(8, 9, 12, 0.78);
    display: none; align-items: center; justify-content: center; padding: 20px;
  }
  .modal-backdrop.open { display: flex; }
  .modal-box {
    width: min(760px, 100%); max-height: 85vh; overflow-y: auto;
    background: var(--panel); border: 1px solid var(--border-strong); border-radius: 10px;
    padding: 18px 20px; display: flex; flex-direction: column; gap: 12px;
    box-shadow: 0 18px 48px rgba(0,0,0,0.65);
  }
  .modal-head { display: flex; justify-content: space-between; align-items: center; border-bottom: 1px solid var(--border); padding-bottom: 8px; }
  .modal-head h3 { margin: 0; font-size: 15px; color: var(--text); }
  .guide-table { width: 100%; border-collapse: collapse; font-size: 12px; }
  .guide-table th, .guide-table td { border: 1px solid var(--border); padding: 7px 9px; text-align: left; vertical-align: top; }
  .guide-table th { background: var(--panel-inner); color: var(--text-soft); width: 28%; }
  .snap-img { width: 100%; max-height: 360px; object-fit: contain; background: var(--canvas-bg); border: 1px solid var(--border); border-radius: 6px; }
  .snap-json {
    background: var(--canvas-bg); border: 1px solid var(--border); border-radius: 6px;
    padding: 10px; font-family: monospace; font-size: 11px; color: var(--text-soft);
    overflow-x: auto; white-space: pre-wrap; margin: 0;
  }

  /* Authorized Operator Login Overlay */
  .app-shell.locked { filter: blur(6px); pointer-events: none; user-select: none; }
  .login-overlay {
    position: fixed; inset: 0; z-index: 200;
    background: rgba(8, 9, 12, 0.88);
    display: flex; align-items: center; justify-content: center; padding: 20px;
  }
  .login-overlay.hidden { display: none; }
  .login-box {
    width: 100%; max-width: 400px; background: var(--panel);
    border: 1px solid var(--border-strong); border-radius: 10px; padding: 26px 24px;
    box-shadow: 0 18px 48px rgba(0, 0, 0, 0.65);
    display: flex; flex-direction: column; gap: 14px;
  }
  .login-box h2 { margin: 0; font-size: 17px; color: var(--text); }
  .login-box .login-sub { margin: 0; color: var(--muted); font-size: 12px; line-height: 1.55; }
  .login-field { display: flex; flex-direction: column; gap: 5px; }
  .login-field label { font-size: 12px; font-weight: 700; color: var(--text-soft); }
  .login-field input { padding: 10px 12px; font-size: 14px; outline: none; }
  .login-field input:focus { border-color: var(--text-soft); }
  .login-btn {
    background: var(--btn-primary-bg); color: #ffffff; border: 1px solid var(--btn-primary-border);
    padding: 11px; font-size: 13.5px; border-radius: 6px; margin-top: 4px;
  }
  .login-err { color: var(--sig-crit-text); font-size: 12px; min-height: 16px; }
</style>
</head>
<body>
<!-- Authorized Operator Login Gate -->
<div id="loginOverlay" class="login-overlay">
  <form class="login-box" onsubmit="submitLogin(event)">
    <h2>중앙 관제실 출입 인증</h2>
    <p class="login-sub">방사성폐기물 인수·저장시설 제어시스템입니다.<br/>인가된 운전원의 <strong>사번</strong>과 <strong>성명</strong> 입력 후 입장 가능합니다.</p>
    <div class="login-field">
      <label for="loginEmpId">사번</label>
      <input id="loginEmpId" type="text" maxlength="5" inputmode="numeric" placeholder="숫자 5자리 사번 입력" autocomplete="off" required />
    </div>
    <div class="login-field">
      <label for="loginName">성명</label>
      <input id="loginName" type="text" placeholder="운전원 성명 입력" autocomplete="off" required />
    </div>
    <div id="loginError" class="login-err"></div>
    <button type="submit" class="login-btn">관제 시스템 입장</button>
  </form>
</div>

<!-- Top Floating Live Safety Alert Popup -->
<div id="liveAlertPopup" class="alert-popup" role="alert" aria-live="assertive">
  <div class="popup-body">
    <div class="popup-title"><span id="popupTag" class="popup-tag">경보</span><span id="popupTitleText">--</span></div>
    <div id="popupDesc" class="popup-desc">--</div>
    <div id="popupMeta" class="popup-meta">--</div>
  </div>
  <div class="popup-actions">
    <button id="popupSnapBtn" style="display:none;" onclick="openPopupSnapshot()">스냅샷 보기</button>
    <button onclick="dismissAlertPopup()">확인</button>
  </div>
</div>

<!-- Incident Snapshot & Log Viewer Modal -->
<div id="snapshotModal" class="modal-backdrop" onclick="if(event.target===this) closeModal('snapshotModal')">
  <div class="modal-box">
    <div class="modal-head">
      <h3 id="snapModalTitle">사건 스냅샷 및 기록</h3>
      <button onclick="closeModal('snapshotModal')">닫기</button>
    </div>
    <img id="snapModalImg" class="snap-img" alt="사건 당시 저장 스냅샷" />
    <pre id="snapModalJson" class="snap-json"></pre>
  </div>
</div>

<!-- Operator Button & Alarm Guide Modal -->
<div id="guideModal" class="modal-backdrop" onclick="if(event.target===this) closeModal('guideModal')">
  <div class="modal-box">
    <div class="modal-head">
      <h3>제어시스템 권한 · 버튼 및 경보 기능 안내</h3>
      <button onclick="closeModal('guideModal')">닫기</button>
    </div>
    <table class="guide-table">
      <tr><th>고정 레이아웃</th><td>NUREG-0700 주제어실 기준에 따라 교대자 간 화면 일관성을 유지하기 위해 2×3 고정 배치 적용</td></tr>
      <tr><th>권한 등급 (RBAC)</th><td>총괄 제어자(전 권한 및 시험도구) / 안전관리자(안전제어 및 교차승인) / 주제어실 운전원(일반 운전 및 비상정지 발동) / 방사선 감시자(열람 전용)</td></tr>
      <tr><th>비상정지 (E-STOP)</th><td>전 설비(순찰로봇 포함) 즉시 정지 및 신규 드럼 반입 차단, 당시 현장 스냅샷·로그 자동 저장</td></tr>
      <tr><th>비상정지 해제</th><td>현장 위험 해소 재검증 + 본인 외 다른 총괄 제어자 또는 안전관리자의 2인 교차 승인 후 해제</td></tr>
      <tr><th>통로차단 해제</th><td>장애물로 기록된 청정·격리 이송로 통행 제한 플래그 해제</td></tr>
      <tr><th>순찰 출동</th><td>선택 구역(표준 / 격리구역 / 전 구역)으로 무인 순찰로봇 배차 (지게차 점유 통로는 배타 잠금 대기)</td></tr>
      <tr><th>시연·시험 도구</th><td>실운전 화면과 분리된 총괄 제어자 전용 모의 드럼 투입 창 (정상·재분류·누설 격리·과적 시험)</td></tr>
      <tr><th>스냅샷·이력 조회</th><td>비상·주의 경보 시 자동 저장된 현장 사진(logs/snapshots/*.jpg)과 사건 상세 기록 열람</td></tr>
      <tr><th>이상선원·안전경보</th><td>공간선량률 1.0 mSv/h 이상(감속), 2.0 mSv/h 이상(이상선원·차폐손상 의심 → 오염 확산 방지 철수 및 반입 인터록), 통신두절(5초), 과적(180kg 초과), 충돌(50N 이상) 시 상단 팝업 및 스냅샷 자동 저장</td></tr>
    </table>
  </div>
</div>

<!-- Two-Person Rule E-Stop Reset Modal -->
<div id="resetModal" class="modal-backdrop" onclick="if(event.target===this) closeModal('resetModal')">
  <div class="modal-box" style="width: min(480px, calc(100vw - 32px));">
    <div class="modal-head">
      <h3>비상정지 해제 · 2인 교차 승인</h3>
      <button onclick="closeModal('resetModal')">닫기</button>
    </div>
    <div class="test-banner">현장 위험 요소 해소 검증 후, 요청자 본인이 아닌 다른 승인자(총괄 제어자 또는 안전관리자)의 교차 승인 필요</div>
    <div id="resetModalErr" class="modal-err"></div>
    <div class="modal-field">
      <label>해제 요청자</label>
      <input type="text" id="resetRequester" readonly />
    </div>
    <div class="modal-field">
      <label for="resetNote">현장 확인 및 해제 사유</label>
      <input type="text" id="resetNote" value="현장 안전 확인 완료" />
    </div>
    <div class="modal-field">
      <label for="approverEmpId">교차 승인자 사번</label>
      <input type="text" id="approverEmpId" placeholder="숫자 5자리 승인자 사번 입력" inputmode="numeric" maxlength="5" autocomplete="off" />
    </div>
    <div class="modal-field">
      <label for="approverName">교차 승인자 성명</label>
      <input type="text" id="approverName" placeholder="승인자 성명 입력" autocomplete="off" />
    </div>
    <label class="modal-check">
      <input type="checkbox" id="resetHazardCheck" />
      <span>과적(180kg 초과) · 방호경계 이탈 · 이상선원 해소 확인 완료</span>
    </label>
    <div class="modal-foot">
      <button onclick="closeModal('resetModal')">취소</button>
      <button class="btn-reset" onclick="submitTwoPersonReset()">교차 승인 및 해제 실행</button>
    </div>
  </div>
</div>

<!-- Separated Commissioning / Test Tools Modal (Isolated from Live HMI) -->
<div id="testToolsModal" class="modal-backdrop" onclick="if(event.target===this) closeModal('testToolsModal')">
  <div class="modal-box" style="width: min(480px, calc(100vw - 32px));">
    <div class="modal-head">
      <h3>시연 · 시운전 시험 도구 (실운전 구역 분리)</h3>
      <button onclick="closeModal('testToolsModal')">닫기</button>
    </div>
    <div class="test-banner">시운전 시험 전용 영역 — 실제 비전 장비 없이 모의 드럼을 검사 파이프라인에 투입 (총괄 제어자 전용)</div>
    <div class="modal-field">
      <label for="mockDrumPreset">모의 드럼 검사 시나리오</label>
      <select id="mockDrumPreset">
        <option value="PASS_A">정상 중준위 드럼 (A구역)</option>
        <option value="RECLASS">라벨 불일치 정정 (실측 기준 재분류)</option>
        <option value="DECON_CONTAM">외관 정상 · 표면오염 (밀폐 제염부스 투입)</option>
        <option value="FAIL_LEAK">외관 누설 불량 (우회 · 320L 격리)</option>
        <option value="OVERLOAD">과적 드럼 195kg (전사 비상정지 시험)</option>
      </select>
    </div>
    <div class="modal-foot">
      <button onclick="closeModal('testToolsModal')">닫기</button>
      <button class="btn-primary" onclick="injectSelectedMockDrum()">시험 드럼 투입 실행</button>
    </div>
  </div>
</div>

<div id="appShell" class="app-shell locked">
<header>
  <div class="title-block">
    <h1>방사성폐기물 인수·저장시설 제어시스템</h1>
    <div class="sub">중·저준위 인수검사 · 임시저장 · 무인순찰 통합 감시제어 (ALARA / ISO 10218-2) · 기준시각 <span id="clock">--</span></div>
  </div>
  <div id="safetyPill" class="status-pill" title="시설 전체 안전 운전 상태">정상운전</div>
  <div class="controls">
    <span class="op-badge" id="opBadge" title="현재 접속자 및 부여된 권한 등급">미인증</span>
    <select id="themeSelect" onchange="setTheme(this.value)" title="화면 표시 색상 모드 선택">
      <option value="dark">다크 모드</option>
      <option value="light">라이트 모드</option>
      <option value="cb">고대비 모드</option>
    </select>
    <button onclick="openModal('guideModal')" title="권한 등급, 버튼 및 경보 기능 안내 열람">기능 안내</button>
    <button id="btnTestTools" onclick="openModal('testToolsModal')" title="실운전과 분리된 모의 드럼 시험 도구 열람 (총괄 제어자 전용)">시연·시험 도구</button>
    <button id="btnEstop" class="btn-estop" onclick="postAction('/api/estop', {reason:'DASHBOARD_OPERATOR_ESTOP'})" title="전 설비 즉시 정지 및 사건 스냅샷 저장">비상정지 (E-STOP)</button>
    <button id="btnReset" class="btn-reset" onclick="openResetModal()" title="현장 위험 해소 검증 및 2인 교차 승인 후 해제">비상정지 해제</button>
    <button onclick="logoutOperator()" title="현재 접속 종료 및 화면 잠금">로그아웃</button>
  </div>
</header>

<div class="workspace-tabs" aria-label="반입 라인 운전">
  <span id="intakeRunState" role="status">반입 상태 확인 중</span>
  <button id="btnIntakeStart" disabled onclick="postAction('/api/intake/start', {})">반입 시작</button>
  <button id="btnIntakeStop" disabled onclick="postAction('/api/intake/stop', {})" title="신규 드럼 투입 중지. 진행 중인 공정은 계속합니다">투입 중지</button>
</div>
<nav class="workspace-tabs" aria-label="관제 화면">
  <button type="button" onclick="showWorkspace('overview')">시설 관제 · 지도</button>
  <button type="button" onclick="showWorkspace('classify')">반입 검사 · 영상</button>
  <button type="button" onclick="showWorkspace('pallet')">팔레트 적재</button>
  <button type="button" onclick="showWorkspace('repack')">재포장 · 체결</button>
</nav>
<section id="inspectionWorkspace" hidden>
  <iframe id="inspectionFrame" title="반입 검사·적재·재포장 모니터" style="width:100%;height:calc(100vh - 150px);border:0"></iframe>
</section>
<div class="board" id="dashboardBoard">
  <!-- 1행 좌: 시설 평면 감시도 -->
  <section class="card card-row-1" data-widget-id="map">
    <div class="card-head">
      <div class="card-title">
        시설 평면 감시도<span class="term-inline">로봇 위치 · 진행 시야 · 차폐구역</span>
      </div>
      <div class="head-right">
        <button id="btnMapFull" class="btn-size active" onclick="focusMapRegion('full')" title="시설 전체 보기 (휠 확대 · 드래그 이동)">전체</button>
        <button id="btnMapIntake" class="btn-size" onclick="focusMapRegion('intake')" title="반입 컨베이어 · 비전 검사 · ARM #1 적재 확대">반입·분류</button>
        <button id="btnMapHotcell" class="btn-size" onclick="focusMapRegion('hotcell')" title="제염부스 · 오버팩 핫셀 ARM #2/#3 확대">오버팩</button>
        <button id="btnMapStorage" class="btn-size" onclick="focusMapRegion('storage')" title="청정·격리 저장고 · 에어록 확대">저장고</button>
        <button id="btnMapPatrol" class="btn-size" onclick="focusMapRegion('patrol')" title="순찰로봇 현재 위치 중심 확대">순찰 추적</button>
        <span class="hint" id="gateHolder">차폐문 인터록 개방</span>
        <button id="btnClearLanes" class="btn-size" onclick="postAction('/api/clear_lanes', {})" title="장애물로 차단 표시된 이송로 해제">통로차단 해제</button>
        <button id="btnPatrolSnap" class="btn-size" onclick="postAction('/api/facility/snapshot', {reason:'SCADA_OPERATOR'})" title="순찰로봇 On-Demand 1프레임 스냅샷 촬영 (평시 GPU 0%)">순찰 스냅샷</button>
      </div>
    </div>
    <div class="map-wrap">
      <canvas id="mapCanvas" width="760" height="492"></canvas>
      <div class="map-zoom-ctrls">
        <button type="button" id="btnMapExpandIcon" onclick="toggleMapSize()" title="지도 창 확대"><svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><polyline points="10 2 14 2 14 6"/><polyline points="6 14 2 14 2 10"/><line x1="14" y1="2" x2="9.5" y2="6.5"/><line x1="2" y1="14" x2="6.5" y2="9.5"/></svg></button>
        <button type="button" onclick="zoomMapBy(1.35)" title="확대">+</button>
        <button type="button" onclick="zoomMapBy(1/1.35)" title="축소">−</button>
        <button type="button" onclick="focusMapRegion('full')" title="전체 보기 초기화">⟳</button>
      </div>
      <div class="map-legend-chip">
        <span><i class="dot" style="background:#22c55e;"></i>가동</span>
        <span><i class="dot" style="background:#94a3b8;"></i>대기</span>
        <span><i class="dot" style="background:#f59e0b;"></i>양보·인터록</span>
        <span><i class="dot" style="background:#ef4444;"></i>이상</span>
      </div>
      <div class="map-hint-chip" id="mapZoomBadge">1.0× · 휠 확대 / 드래그 이동</div>
    </div>
    <div class="kpis">
      <div class="kpi">
        <div class="lbl">순찰로봇 상태<span class="term-sub">현재 구역 및 상태</span></div>
        <div class="val" id="kpiPatrolMini" style="font-size:13px;">대기</div>
      </div>
      <div class="kpi">
        <div class="lbl">지게차 상태<span class="term-sub">현재 구역 및 이송 상태</span></div>
        <div class="val" id="kpiForkliftMini" style="font-size:13px;">대기</div>
      </div>
      <div class="kpi">
        <div class="lbl">순찰 공간선량률 (mSv/h)<span class="term-sub">하단/상단 실시간 계측</span></div>
        <div class="val" id="kpiAlara" style="font-size:13px;">(하) 0.000 (상) 0.000</div>
      </div>
      <div class="kpi">
        <div class="lbl">보관소 적재 · 검사<span class="term-sub">실제 적재 슬롯 / 인수검사</span></div>
        <div class="val" id="kpiDrums" style="font-size:13px;">0건 (0 / 0)</div>
        <div id="kpiConv" style="display:none;">0.0 kg / 0.00 mSv/h</div>
        <div id="kpiBlocked" style="display:none;">없음</div>
      </div>
    </div>
  </section>

  <!-- 1행 우: 순찰로봇 전방 실시간 화면 -->
  <section class="card card-row-1" data-widget-id="camera">
    <div class="card-head">
      <div class="card-title">
        카메라 모니터<span class="term-inline">게이트 · 입구 · 순찰</span>
      </div>
      <div class="head-right">
        <select id="camSourceSelect" aria-label="카메라 선택"><option value="cam1">게이트 검사 카메라</option><option value="entrance">입구 검사 카메라</option><option value="snapshot">순찰 최근 스냅샷</option><option value="patrol">순찰로봇 전방 실시간 화면</option></select>
        <select id="camQualitySelect" onchange="changeCameraQuality(this.value)" title="실시간 중계 해상도·전송률 선택">
          <option value="low">저화질 (240p · 절약)</option>
          <option value="medium" selected>표준 화질 (480p)</option>
          <option value="high">고화질 (800p)</option>
        </select>
        <span class="hint" id="camStateText">영상 미수신</span>
      </div>
    </div>
    <div class="cam-wrap">
      <span class="cam-tag" id="camTag">텔레메트리 전용 모드</span>
      <img id="patrolCamImg" alt="순찰로봇 전방 카메라 화면" />
      <div class="cam-placeholder" id="camPlaceholder">
        <strong>전방 카메라 영상 비활성 상태 (추가 부하 0%)</strong><br/>
        카메라 토픽 활성화 시 순찰로봇 전방 시점 화면 자동 표시
      </div>
    </div>
  </section>

  <!-- 드럼 DB 현황 -->
  <section class="card card-span-2" id="storageDbCard" data-widget-id="storage_db">
    <div class="card-head">
      <div class="card-title">
        드럼 DB 현황
      </div>
      <div class="head-right">
        <button class="btn-size active" id="dbFilterAll" onclick="setDbFilter('ALL')">전체</button>
        <button class="btn-size" id="dbFilterAlarm" onclick="setDbFilter('ALARM')">불일치</button>
        <button class="btn-size" id="dbFilterA" onclick="setDbFilter('A')">A구역</button>
        <button class="btn-size" id="dbFilterB" onclick="setDbFilter('B')">B구역</button>
        <button class="btn-size" id="dbFilterQ" onclick="setDbFilter('Q')">격리구역</button>
      </div>
    </div>
    <div id="dbCompareBanner" class="badge-row"></div>
    <div class="db-table-wrap">
      <table class="db-table">
        <thead>
          <tr>
            <th>일련번호 (DB)</th>
            <th>팔레트 일련번호</th>
            <th>등록 위치</th>
            <th>단</th>
            <th>등록 준위</th>
            <th>DB 기준 선량 (허용)</th>
            <th>순찰 검출 비교</th>
          </tr>
        </thead>
        <tbody id="storageDbBody">
          <tr><td colspan="7" style="color:var(--muted);">DB 등록 목록 로딩 중...</td></tr>
        </tbody>
      </table>
    </div>
  </section>

  <!-- 2행 좌: 무인 순찰로봇 감시 -->
  <section class="card card-row-2" data-widget-id="patrol">
    <div class="card-head">
      <div class="card-title">
        무인 순찰로봇 감시<span class="term-inline">Nova Carter 안전 상태</span>
      </div>
      <div class="head-right">
        <select id="patrolRouteSelect" title="순찰 대상 구역 선택">
          <option value="DEFAULT">표준 순찰 (A·B·Q2·Q1)</option>
          <option value="QUARANTINE">격리구역 집중 (Q1·Q2)</option>
          <option value="ALL">전 구역 순찰 (A·B·C·Q2·Q1)</option>
        </select>
        <button id="btnDispatchPatrol" class="btn-primary" onclick="dispatchSelectedPatrol()" title="선택 구역으로 무인 순찰로봇 출동 지령">순찰 출동</button>
      </div>
    </div>
    <div class="badge-row" id="patrolBadges"></div>
    <div class="kpis" style="grid-template-columns: repeat(2, 1fr);">
      <div class="kpi">
        <div class="lbl">제어상태 (FSM) / 제한속도<span class="term-sub">현재 동작 단계 및 속도 상한</span></div>
        <div class="val" id="pFsm" style="font-size:13.5px;">연결 대기</div>
      </div>
      <div class="kpi">
        <div class="lbl">배터리 / 지도 좌표 (map)<span class="term-sub">전원 잔량 및 시설 내 위치</span></div>
        <div class="val" id="pBat" style="font-size:13.5px;">100%</div>
      </div>
      <div class="kpi">
        <div class="lbl">공간선량률<span class="term-sub">순찰 위치 주변 방사선 세기</span></div>
        <div class="val" id="pDose" style="font-size:13.5px;">0.0000 mSv/h</div>
      </div>
      <div class="kpi">
        <div class="lbl">순찰 누적 피폭선량<span class="term-sub">운행 중 누적된 방사선량</span></div>
        <div class="val" id="pCum" style="font-size:13.5px;">0.000000 mSv</div>
      </div>
    </div>
  </section>

  <!-- 2행 우: 운전 · 안전 이력 기록 -->
  <section class="card card-row-2" data-widget-id="alerts">
    <div class="card-head">
      <div class="card-title">
        운전 · 안전 이력 기록<span class="term-inline">사건 로그 및 스냅샷 저장소</span>
      </div>
      <div class="head-right">
        <button class="btn-size" onclick="openLatestIncidentsModal()" title="저장된 사건 기록 목록 열람">저장 이력 조회</button>
      </div>
    </div>
    <div class="feed" id="alertFeed"></div>
  </section>
</div>
</div>

<div id="toast"></div>

<script>
function escHtml(s) {
  return String(s == null ? '' : s)
    .replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;').replace(/'/g, '&#39;');
}

/* =========================================================================
   Modals & Theme Engine
   ========================================================================= */
const THEME_STORAGE_KEY = 'rwms_hmi_theme_v1';
let _latestStatus = null;

function openModal(id) { document.getElementById(id).classList.add('open'); }
function closeModal(id) { document.getElementById(id).classList.remove('open'); }

function setTheme(theme) {
  const valid = ['dark', 'light', 'cb'].includes(theme) ? theme : 'dark';
  document.documentElement.setAttribute('data-theme', valid);
  const sel = document.getElementById('themeSelect');
  if (sel) sel.value = valid;
  try { localStorage.setItem(THEME_STORAGE_KEY, valid); } catch (e) {}
  if (_latestStatus) drawMap(_latestStatus);
}
function loadTheme() {
  let saved = 'dark';
  try { saved = localStorage.getItem(THEME_STORAGE_KEY) || 'dark'; } catch (e) {}
  setTheme(saved);
}

/* =========================================================================
   Authorized Operator Login Gate & Role-Based Access Control (RBAC)
   ========================================================================= */
const AUTH_STORAGE_KEY = 'nuclear_scada_operator_v2';
let _currentOperator = null;

function applyRolePermissions(op) {
  const perms = (op && op.permissions) || {
    can_estop: false, can_operate: false, can_approve_reset: false, can_test_tools: false,
  };
  const setDis = (id, allowed) => {
    const el = document.getElementById(id);
    if (el) el.disabled = !allowed;
  };
  updateIntakeControls();
  setDis('btnEstop', perms.can_estop);
  setDis('btnReset', perms.can_operate);
  setDis('btnClearLanes', perms.can_operate);
  setDis('btnDispatchPatrol', perms.can_operate);
  setDis('patrolRouteSelect', perms.can_operate);
  setDis('camQualitySelect', perms.can_operate);
  const testBtn = document.getElementById('btnTestTools');
  if (testBtn) {
    testBtn.style.display = perms.can_test_tools ? 'inline-block' : 'none';
    testBtn.disabled = !perms.can_test_tools;
  }
}

function applyAuthState() {
  const overlay = document.getElementById('loginOverlay');
  const shell = document.getElementById('appShell');
  const badge = document.getElementById('opBadge');
  if (_currentOperator && _currentOperator.emp_id && _currentOperator.name) {
    overlay.classList.add('hidden');
    shell.classList.remove('locked');
    const rLabel = _currentOperator.role_label || '운전원';
    badge.innerHTML = `${escHtml(_currentOperator.emp_id)} ${escHtml(_currentOperator.name)}<span class="role-tag">${escHtml(rLabel)}</span>`;
    applyRolePermissions(_currentOperator);
    if (_latestStatus) drawMap(_latestStatus);
  } else {
    overlay.classList.remove('hidden');
    shell.classList.add('locked');
    badge.textContent = '미인증';
    applyRolePermissions(null);
    setTimeout(() => {
      const el = document.getElementById('loginEmpId');
      if (el) el.focus();
    }, 50);
  }
}

function loadAuthState() {
  try {
    const raw = sessionStorage.getItem(AUTH_STORAGE_KEY);
    _currentOperator = raw ? JSON.parse(raw) : null;
  } catch (e) { _currentOperator = null; }
  applyAuthState();
}

async function submitLogin(e) {
  e.preventDefault();
  const empId = document.getElementById('loginEmpId').value.trim();
  const name = document.getElementById('loginName').value.trim();
  const errEl = document.getElementById('loginError');
  errEl.textContent = '';
  try {
    const res = await fetch('/api/login', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({emp_id: empId, name: name}),
    });
    const data = await res.json();
    if (!data.ok) {
      errEl.textContent = data.message || '인증 실패';
      return;
    }
    _currentOperator = {
      emp_id: data.emp_id,
      name: data.name,
      role: data.role,
      role_label: data.role_label,
      permissions: data.permissions,
    };
    try { sessionStorage.setItem(AUTH_STORAGE_KEY, JSON.stringify(_currentOperator)); } catch (err) {}
    applyAuthState();
    showToast(`${data.emp_id} ${data.name} (${data.role_label}) 접속 완료`);
    pollStatus();
  } catch (err) {
    errEl.textContent = '관제 서버 연결 실패';
  }
}

function logoutOperator() {
  _currentOperator = null;
  try { sessionStorage.removeItem(AUTH_STORAGE_KEY); } catch (e) {}
  document.getElementById('loginEmpId').value = '';
  document.getElementById('loginName').value = '';
  document.getElementById('loginError').textContent = '';
  dismissAlertPopup();
  closeModal('resetModal');
  closeModal('testToolsModal');
  applyAuthState();
}

function getOpId() {
  return (_currentOperator && _currentOperator.emp_id)
    ? `${_currentOperator.emp_id} ${_currentOperator.name}`
    : 'UNAUTHENTICATED';
}
function getEmpId() {
  return (_currentOperator && _currentOperator.emp_id) ? _currentOperator.emp_id : '';
}

/* =========================================================================
   Natural Noun-Ending Korean Copy (Zero Square-Bracket Prefixes)
   ========================================================================= */
const SAFETY_STATE_KO = {
  NORMAL: '정상운전',
  WARNING: '주의경보 발생',
  INTERLOCK_HOLD: '반입 보류',
  EMERGENCY_STOP: '비상정지 작동',
};
const FSM_KO = {
  IDLE: '대기',
  PATROLLING: '자율순찰 중',
  YIELDING: '지게차 양보 대기',
  YIELD_TO_FORKLIFT: '지게차 양보 정지',
  REFUGE_FOR_FORKLIFT: '지게차 양보 · 에어록 대피',
  DECON: '에어록 3단계 제염',
  AIRLOCK_DECON: '에어록 3단계 제염',
  RETREATING: '이상선원 감지 · 안전지대 철수',
  RETREAT_HOLD: '철수 완료 · 해제 대기',
  LOW_BATTERY_RTB: '저전압 복귀 중',
  ESTOP: '비상정지',
  FAULT: '센서 이상 정지',
  COMM_LOST: '통신 두절',
  OFFLINE: '연결 대기',
};
const PIPE_STATE_KO = {
  IDLE: '대기',
  RUNNING: '운전 중',
  DONE: '작업 완료',
  DISPATCHED: '배차 지령',
  INTERLOCK_WAIT: '인터록 대기',
  OFFLINE: '미연결',
  REJECTED: '지령 거절',
  ESTOP_CANCELED: '비상정지 중단',
  FAILED: '실패 · 슬롯 복구',
  COMM_LOST: '통신 두절',
};
const ALERT_TYPE_KO = {
  FACILITY_ESTOP: '전사 비상정지 작동',
  FACILITY_RESET: '비상정지 및 인터록 해제',
  PATROL_DISPATCHED: '무인순찰 출동',
  DOSE_SPIKE: '공간선량률 주의경보',
  HIGH_DOSE_RETREAT: '이상선원 · 차폐손상 의심 감지',
  LANE_BLOCKED: '이송로 통행 차단',
  LANES_CLEARED: '이송로 차단 해제',
  PATROL_COMM_LOST: '순찰로봇 통신 두절',
  HANDOFF_INTERLOCK: '도크 협동 인터록 대기',
  SLOT_ROLLBACK: '저장슬롯 예약 복구',
  SAFETY_STOP: '과적 · 안전 정지',
  COLLISION: '설비 충돌 감지',
  KEEPOUT_VIOLATION: '방호경계 이탈 감지',
  SENSOR_FAULT: '라이다 센서 이상',
  LOCALIZATION_LOST: '위치추정 신호 상실',
  LOW_BATTERY: '배터리 저전압 복귀',
  FALLEN_DRUM: '적재 드럼 전도 감지',
  DRUM_TIPPED: '컨베이어 드럼 기울기 이상 감지',
  SUMP_HIGH_LEVEL: '제염 배수조 수위 상한 인터록',
  DECON_COMPLETED_PASS: '제염 합격 · 청정 저장고 배차',
  DECON_FAILED_OVERPACK: '제염 불합격 · 320L 오버팩 인계',
  ESTOP_TRIGGERED: '순찰로봇 비상정지 작동',
  GRADE_MISMATCH: '방사능 준위 · DB 불일치 경보',
  LABEL_MISMATCH: '라벨 · DB 위치 불일치 경보',
  LABEL_CHECK: '라벨 판독 재확인 경보',
  UNREGISTERED_PALLET: 'DB 미등록 적재물 검출 경보',
  INSPECTION_ALARM: '순찰 점검 이상 경보',
};
const SOURCE_KO = {
  OPERATOR: '운전원',
  MANAGER: '통합관제',
  PATROL: '순찰로봇',
  WATCHDOG: '통신감시',
  INTERLOCK: '안전인터록',
  ORCHESTRATOR: '배차제어',
  EVALUATOR: '인수검사',
  SIM_COLLISION: '충돌감시',
  CONVEYOR_SCALE: '반입계량',
  CONVEYOR_TILT: '전도감시',
  DECON_BOOTH: '밀폐제염실',
};
const ZONE_KO = {
  A: 'A 저장고(중준위)', B: 'B 저장고(저준위)', C: 'C 저장고(극저준위)',
  Q1: 'Q1 격리저장고', Q2: 'Q2 예비격리',
  CLEAN_LANE: '청정 이송로', QUARANTINE_LANE: '격리 이송로',
  FACILITY: '시설 전체', nova_carter: '순찰로봇',
};
function koZone(z) { return ZONE_KO[z] || z; }
function koGateHolder(h) {
  if (!h) return '개방 상태';
  return h
    .replace(/forklift_b/g, '지게차')
    .replace(/nova_carter/g, '순찰로봇')
    .replace(/@clean_gate/g, ' 청정 차폐문 통과 중')
    .replace(/@quarantine_gate/g, ' 격리 차폐문 통과 중');
}
function koPipeDetail(detail) {
  const s = String(detail || '').trim();
  if (!s || s === 'Standby') return '운전 대기';
  if (s === 'Waiting for inspection') return '인수검사 대기';
  return s;
}
function koSummary(a) {
  const s = String(a.summary || '');
  if (a.alert_type === 'PATROL_DISPATCHED') return `지정 구역(${a.zone_id}) 무인순찰 개시`;
  if (a.alert_type === 'FACILITY_RESET') return s.includes('교차승인') ? s : '현장 안전 확인 및 교차 승인 후 비상정지 해제 완료';
  if (a.alert_type === 'LANES_CLEARED') return '이송로 통행 차단 상태 해제 완료';
  if (a.alert_type === 'DOSE_SPIKE') return `${koZone(a.zone_id)} 공간선량률 ${Number(a.dose_msvh||0).toFixed(2)} mSv/h 감지, 감속 운전 전환`;
  if (a.alert_type === 'HIGH_DOSE_RETREAT') return `${koZone(a.zone_id)} 이상선원·차폐손상 의심(${Number(a.dose_msvh||0).toFixed(2)} mSv/h) 감지, 오염 확산 방지 철수 및 반입 인터록 작동`;
  if (a.alert_type === 'PATROL_COMM_LOST') return '순찰로봇 상태신호 5초 이상 미수신, 통신 점검 필요';
  if (a.alert_type === 'LANE_BLOCKED') return `${koZone(a.zone_id)} 통로 장애물 감지, 동측 횡단통로 우회 경로 적용`;
  if (a.alert_type === 'FACILITY_ESTOP') return `전 설비 자동 반입 및 주행 즉시 차단 (${s.replace('Facility E-Stop latched: ', '')})`;
  return s;
}

/* =========================================================================
   Top Floating Live Safety Alert Popup & Snapshot Viewer
   ========================================================================= */
let _dismissedPopupKey = '';
let _activePopupSnapshot = '';
let _activePopupMeta = null;

function makeAlertKey(a) {
  return `${a.alert_type}|${a.zone_id}|${a.last_seen_utc || a.timestamp_utc}|${a.count || 1}`;
}
function dismissAlertPopup() {
  const el = document.getElementById('liveAlertPopup');
  el.classList.remove('show', 'sev-HIGH', 'sev-MEDIUM');
  if (el.dataset.activeKey) _dismissedPopupKey = el.dataset.activeKey;
}
function updateLiveAlertPopup(alerts) {
  const el = document.getElementById('liveAlertPopup');
  if (!_currentOperator) { el.classList.remove('show'); return; }
  const active = (alerts || []).find(a => !a.acknowledged && (a.severity === 'HIGH' || a.severity === 'MEDIUM'));
  if (!active) { el.classList.remove('show', 'sev-HIGH', 'sev-MEDIUM'); return; }
  const key = makeAlertKey(active);
  if (key === _dismissedPopupKey) return;

  el.dataset.activeKey = key;
  el.classList.remove('sev-HIGH', 'sev-MEDIUM');
  el.classList.add('show', 'sev-' + active.severity);

  document.getElementById('popupTag').textContent = active.severity === 'HIGH' ? '위험 경보' : '주의 경보';
  document.getElementById('popupTitleText').textContent =
    `${ALERT_TYPE_KO[active.alert_type] || active.alert_type} · ${koZone(active.zone_id)}` +
    (active.count > 1 ? ` (${active.count}회 반복)` : '');
  document.getElementById('popupDesc').textContent = koSummary(active);
  document.getElementById('popupMeta').textContent =
    `발신 ${SOURCE_KO[active.source] || active.source} · 시각 ${active.last_seen_utc || active.timestamp_utc}`;

  _activePopupSnapshot = active.snapshot_file || '';
  _activePopupMeta = active;
  document.getElementById('popupSnapBtn').style.display = _activePopupSnapshot ? 'inline-block' : 'none';
}

function openSnapshotModal(filename, metaObj) {
  document.getElementById('snapModalTitle').textContent = `사건 스냅샷 확인 · ${filename}`;
  const img = document.getElementById('snapModalImg');
  img.style.display = 'block';
  img.src = '/api/snapshot/' + encodeURIComponent(filename) + '?t=' + Date.now();
  document.getElementById('snapModalJson').textContent = JSON.stringify(metaObj || { snapshot_file: filename }, null, 2);
  openModal('snapshotModal');
}
function openPopupSnapshot() {
  if (_activePopupSnapshot) openSnapshotModal(_activePopupSnapshot, _activePopupMeta);
}
async function openLatestIncidentsModal() {
  try {
    const res = await fetch('/api/incidents');
    const data = await res.json();
    const list = data.incidents || [];
    const img = document.getElementById('snapModalImg');
    document.getElementById('snapModalTitle').textContent = `저장된 비상·경보 사건 기록 (${list.length}건)`;
    if (list.length && list[0].snapshot_file) {
      img.style.display = 'block';
      img.src = '/api/snapshot/' + encodeURIComponent(list[0].snapshot_file) + '?t=' + Date.now();
    } else {
      img.style.display = 'none';
    }
    document.getElementById('snapModalJson').textContent = list.length
      ? JSON.stringify(list, null, 2)
      : '저장된 비상·경보 사건 기록 없음';
    openModal('snapshotModal');
  } catch (e) {
    showToast('사건 기록 조회 실패');
  }
}

/* =========================================================================
   Controls & Camera Quality
   ========================================================================= */
function dispatchSelectedPatrol() {
  const val = document.getElementById('patrolRouteSelect').value;
  const map = {
    DEFAULT: ['A', 'B', 'Q2', 'Q1'],
    QUARANTINE: ['Q1', 'Q2'],
    ALL: ['A', 'B', 'C', 'Q2', 'Q1'],
  };
  postAction('/api/patrol', { zones: map[val] || map.DEFAULT });
}
function injectSelectedMockDrum() {
  const preset = document.getElementById('mockDrumPreset').value || 'PASS_A';
  postAction('/api/inject_mock_drum', { preset }).then(ok => {
    if (ok) closeModal('testToolsModal');
  });
}
function changeCameraQuality(quality) {
  postAction('/api/camera_quality', { quality });
}
function showToast(msg) {
  const t = document.getElementById('toast');
  t.textContent = msg; t.style.display = 'block';
  clearTimeout(window._toastTimer);
  window._toastTimer = setTimeout(() => t.style.display = 'none', 4500);
}
function openResetModal() {
  const reqEl = document.getElementById('resetRequester');
  const errEl = document.getElementById('resetModalErr');
  reqEl.value = `${getOpId()} (${(_currentOperator && _currentOperator.role_label) || '미인증'})`;
  document.getElementById('approverEmpId').value = '';
  document.getElementById('approverName').value = '';
  document.getElementById('resetHazardCheck').checked = false;
  errEl.textContent = '';
  errEl.classList.remove('show');
  openModal('resetModal');
}
async function submitTwoPersonReset() {
  const errEl = document.getElementById('resetModalErr');
  const checked = document.getElementById('resetHazardCheck').checked;
  const note = document.getElementById('resetNote').value.trim();
  const apEmp = document.getElementById('approverEmpId').value.trim();
  const apName = document.getElementById('approverName').value.trim();
  if (!checked) {
    errEl.textContent = '현장 위험 요소 해소 육안 확인 항목 체크 필요';
    errEl.classList.add('show');
    return;
  }
  if (!apEmp || !apName) {
    errEl.textContent = '교차 승인자 사번 및 성명 입력 필요';
    errEl.classList.add('show');
    return;
  }
  errEl.classList.remove('show');
  try {
    const res = await fetch('/api/reset', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({
        emp_id: getEmpId(),
        operator_id: getOpId(),
        note: note || '현장 안전 확인 완료',
        approver_emp_id: apEmp,
        approver_name: apName,
      }),
    });
    const data = await res.json();
    if (!data.ok) {
      errEl.textContent = data.message || '비상정지 해제 거절';
      errEl.classList.add('show');
      return;
    }
    closeModal('resetModal');
    showToast(data.message || '2인 교차 승인 및 비상정지 해제 완료');
    pollStatus();
  } catch (e) {
    errEl.textContent = '관제 서버 통신 오류';
    errEl.classList.add('show');
  }
}
async function postAction(url, body) {
  try {
    const payload = Object.assign({ emp_id: getEmpId(), operator_id: getOpId() }, body || {});
    const res = await fetch(url, {
      method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    showToast(data.message || (data.ok ? '명령 처리 완료' : '명령 처리 보류'));
    pollStatus();
    return Boolean(data.ok);
  } catch (e) {
    showToast('관제 서버 통신 오류');
    return false;
  }
}

/* =========================================================================
   Directional Facility Map Canvas with Navigation-App Style FOV Sight Cones
   ========================================================================= */
function drawFovCone(ctx, px, py, yawRad, radiusPx, halfAngleRad, colorRgba) {
  /* ROS map +Y is up, canvas +Y is down -> canvas angle = -yawRad */
  const angle = -yawRad;
  const grad = ctx.createRadialGradient(px, py, 6, px, py, radiusPx);
  grad.addColorStop(0, colorRgba.replace('ALPHA', '0.42'));
  grad.addColorStop(1, colorRgba.replace('ALPHA', '0.02'));
  ctx.save();
  ctx.beginPath();
  ctx.moveTo(px, py);
  ctx.arc(px, py, radiusPx, angle - halfAngleRad, angle + halfAngleRad);
  ctx.closePath();
  ctx.fillStyle = grad;
  ctx.fill();
  ctx.restore();
}

function toggleMapSize() {
  const card = document.querySelector('[data-widget-id="map"]');
  if (!card) return;
  const expanded = card.classList.toggle('map-expanded');
  const btn = document.getElementById('btnMapExpandIcon');
  if (btn) {
    btn.title = expanded ? '지도 창 축소' : '지도 창 확대';
    btn.innerHTML = expanded
      ? '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><polyline points="10 6 10 2 14 2"/><polyline points="6 10 6 14 2 14"/><line x1="10" y1="6" x2="15" y2="1"/><line x1="6" y1="10" x2="1" y2="15"/></svg>'
      : '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"><polyline points="10 2 14 2 14 6"/><polyline points="6 14 2 14 2 10"/><line x1="14" y1="2" x2="9.5" y2="6.5"/><line x1="2" y1="14" x2="6.5" y2="9.5"/></svg>';
  }
  if (_latestStatus) setTimeout(() => drawMap(_latestStatus), 20);
}
function drawFacilityMap(ctx, W, H, st) {
  const lay = st.facility_layout, g = lay.geometry, fac = g.facility;
  const light = document.documentElement.dataset.theme === 'light';
  const text = light ? '#172033' : '#d8e4f0';
  const scale = Math.min((W-48)/(lay.x_max-lay.x_min), (H-38)/(lay.y_max-lay.y_min));
  const tx = x => (W-scale*(lay.x_max-lay.x_min))/2+(x-lay.x_min)*scale;
  const ty = y => H-(H-scale*(lay.y_max-lay.y_min))/2-(y-lay.y_min)*scale;
  function line(a,b,color,width=1) {
    ctx.strokeStyle=color;ctx.lineWidth=width;ctx.beginPath();ctx.moveTo(tx(a[0]),ty(a[1]));ctx.lineTo(tx(b[0]),ty(b[1]));ctx.stroke();
  }
  function label(x,y,t,color=text) {ctx.fillStyle=color;ctx.font='10px sans-serif';ctx.fillText(t,tx(x)+3,ty(y)-3);}
  function box(r,color,fill) {
    ctx.strokeStyle=color;ctx.lineWidth=1.2;
    if(fill){ctx.fillStyle=fill;ctx.fillRect(tx(r[0]),ty(r[3]),(r[2]-r[0])*scale,(r[3]-r[1])*scale);}
    ctx.strokeRect(tx(r[0]),ty(r[3]),(r[2]-r[0])*scale,(r[3]-r[1])*scale);
  }
  for(let x=Math.ceil(lay.x_min/2)*2;x<=lay.x_max;x+=2) line([x,lay.y_min],[x,lay.y_max],light?'#e2e8f0':'#263244');
  for(let y=Math.ceil(lay.y_min/2)*2;y<=lay.y_max;y+=2) line([lay.x_min,y],[lay.x_max,y],light?'#e2e8f0':'#263244');
  box([lay.x_min,lay.y_min,lay.x_max,lay.y_max],text);
  const gates=Object.entries(g.gates||{});
  // 주 차폐벽은 실제 문 개구부를 비워 그립니다.
  function wall(axis,at,lo,hi) {
    const cuts=gates.map(([id,d])=>d).filter(d=>d.axis===axis && Math.abs(d.center_xy[axis==='y'?0:1]-at)<0.05)
      .map(d=>[d.center_xy[axis==='y'?1:0]-d.width_m/2,d.center_xy[axis==='y'?1:0]+d.width_m/2]).sort((a,b)=>a[0]-b[0]);
    let prev=lo;for(const [a,b] of [...cuts,[hi,hi]]) { if(a>prev) line(axis==='y'?[at,prev]:[prev,at],axis==='y'?[at,Math.min(a,hi)]:[Math.min(a,hi),at],light?'#64748b':'#8593a5',Math.max(2,scale*.65));prev=Math.max(prev,b);}
  }
  wall('y',fac.central_wall_x_m,lay.y_min,lay.y_max);
  wall('x',fac.storage_divider_y_m,fac.central_wall_x_m,lay.x_max);
  const names={decon_booth:'제염 부스',overpack_hot_cell:'재포장 핫셀',patrol_airlock:'순찰 에어록'};
  for(const [id,e] of Object.entries(g.enclosures||{})) if(e.rect_xy){box(e.rect_xy,'#8b93b2',light?'#e9eef5':'#202a3d');label(e.rect_xy[0],e.rect_xy[3],names[id]||id);}
  for(const [id,z] of Object.entries(g.storage_zones||{})) {
    const placed=z.slots_xy||[];
    for(const p of z.floor_slot_markers_xy||placed) {
      const occupied=placed.some(a=>Math.hypot(a[0]-p[0],a[1]-p[1])<.1);
      box([p[0]-.68,p[1]-.68,p[0]+.68,p[1]+.68],id.startsWith('Q')?'#f59e0b':'#38bdf8',occupied?(light?'#cbd5e1':'#42536b'):null);
    }
    const p=(z.floor_slot_markers_xy||placed)[0];if(p)label(p[0]-.7,p[1]+1.2,id);
  }
  const conv=g.conveyors||{}, main=conv.intake_mainline;
  if(main)line(main.spawn_xy,main.clean_pickup_xy,'#38bdf8',Math.max(2,scale*conv.belt_width_m));
  for(const [id,v] of Object.entries(conv)) if(v && v.waypoints_xy) for(let i=1;i<v.waypoints_xy.length;i++)line(v.waypoints_xy[i-1],v.waypoints_xy[i],id.includes('bypass')?'#f59e0b':'#4aaab1',Math.max(2,scale*(v.belt_width_m||conv.belt_width_m)));
  for(const [id,p] of Object.entries(g.pallet_zones||{})) if((id==='load_a'||id==='load_b') && p && p.center_xy){const [x,y]=p.center_xy;box([x-.68,y-.68,x+.68,y+.68],'#a78bfa');label(x,y,id==='load_a'?'Load A':'Load B');}
  let arm=0;
  for(const [id,c] of Object.entries(g.cells||{})) if(c.base_xyz){arm++;const [x,y]=c.base_xyz;ctx.fillStyle='#facc15';ctx.beginPath();ctx.arc(tx(x),ty(y),Math.max(3,.25*scale),0,Math.PI*2);ctx.fill();label(x,y,'ARM '+arm);
    if(c.safety_fence){ctx.setLineDash([3,3]);box(c.safety_fence.rect_xy,'#d97706');ctx.setLineDash([]);}}
  const doors=(st.facility_automation||{}).doors||{};
  for(const [id,d] of gates){const [x,y]=d.center_xy,half=d.width_m/2;const state=doors[id]||{};const open=state.status==='OPEN'||Number(state.open_fraction)>=.95;
    line(d.axis==='y'?[x,y-half]:[x-half,y],d.axis==='y'?[x,y+half]:[x+half,y],open?'#22c55e':'#f97316',3);}
  for(const [id,c] of Object.entries(g.vision_cameras||{})) if(c.position_xyz){ctx.fillStyle='#2dd4bf';ctx.fillRect(tx(c.position_xyz[0])-2,ty(c.position_xyz[1])-2,4,4);}
  const robots=st.robots||{}, positions=robots.positions_xy||{}, yaws=robots.yaws_rad||{};
  for(const id of ['forklift_b','nova_carter']){
    const p=id==='nova_carter'?((robots.patrol_status||{}).position_xy||positions[id]):positions[id];if(!p)continue;
    const yaw=Number(yaws[id]||0);ctx.save();ctx.translate(tx(p[0]),ty(p[1]));ctx.rotate(-yaw);ctx.fillStyle=id==='forklift_b'?'#fbbf24':'#22d3ee';ctx.beginPath();ctx.moveTo(9,0);ctx.lineTo(-6,-5);ctx.lineTo(-6,5);ctx.closePath();ctx.fill();ctx.restore();label(p[0],p[1]+.5,id==='forklift_b'?'지게차':'순찰');
  }
  label(lay.x_min,lay.y_min,'시설 좌표 · 2 m 격자');
}

function updateIntakeControls() {
  const st = _latestStatus || {}, line = st.intake_line;
  const allowed = Boolean(_currentOperator && _currentOperator.permissions.can_operate);
  const blocked = st.estop_latched || (line && line.estop);
  document.getElementById('intakeRunState').textContent = !line ? '반입 연결 없음' : blocked ? '반입 비상 정지 · 리셋 필요' : line.run ? '반입 운전 중 · 투입 ' + line.fed + '개' : '반입 정지 · 시작 필요';
  document.getElementById('btnIntakeStart').disabled = !allowed || !line || blocked || line.run;
  document.getElementById('btnIntakeStop').disabled = !allowed || !line || !line.run;
}

function showWorkspace(tab) {
  const overview = tab === 'overview';
  document.getElementById('dashboardBoard').style.display = overview ? '' : 'none';
  document.getElementById('inspectionWorkspace').hidden = overview;
  if (!overview) document.getElementById('inspectionFrame').src = '/inspection/#' + tab;
}

let _mapViewMode = 'full';
let _dbFilter = 'ALL';
const _mapCam = {
  zoom: 1.0,
  cx: 21.6,
  cy: 14.0,
  region: 'full',
  followPatrol: false,
  dragging: false,
  lastPx: 0,
  lastPy: 0,
  scalePx: 14.0,
  offX: 0,
  offY: 0,
  bounds: [0, 0, 43.2, 28.0],
};

function _syncMapRegionBtns() {
  const map = {
    full: 'btnMapFull',
    intake: 'btnMapIntake',
    hotcell: 'btnMapHotcell',
    storage: 'btnMapStorage',
    patrol: 'btnMapPatrol',
  };
  for (const [k, id] of Object.entries(map)) {
    const el = document.getElementById(id);
    if (el) el.classList.toggle('active', _mapCam.region === k);
  }
  const badge = document.getElementById('mapZoomBadge');
  if (badge) {
    badge.textContent = `${_mapCam.zoom.toFixed(1)}×${_mapCam.followPatrol ? ' · 추적' : ''} · 휠 확대 / 드래그`;
  }
}

function focusMapRegion(region) {
  const lay = (_latestStatus && _latestStatus.facility_layout) || {};
  const xMin = Number(lay.x_min != null ? lay.x_min : 0.0);
  const xMax = Number(lay.x_max != null ? lay.x_max : 43.2);
  const yMin = Number(lay.y_min != null ? lay.y_min : 0.0);
  const yMax = Number(lay.y_max != null ? lay.y_max : 28.0);
  _mapCam.region = region || 'full';
  _mapCam.followPatrol = (region === 'patrol');
  _mapViewMode = region || 'full';
  if (region === 'full') {
    _mapCam.zoom = 1.0; _mapCam.cx = 0.5 * (xMin + xMax); _mapCam.cy = 0.5 * (yMin + yMax);
  } else if (region === 'intake') {
    _mapCam.zoom = 2.35; _mapCam.cx = 10.5; _mapCam.cy = 23.2;
  } else if (region === 'hotcell') {
    _mapCam.zoom = 2.45; _mapCam.cx = 10.8; _mapCam.cy = 5.6;
  } else if (region === 'storage') {
    _mapCam.zoom = 1.75; _mapCam.cx = 35.0; _mapCam.cy = 14.5;
  } else if (region === 'patrol') {
    const p = _latestStatus && _latestStatus.robots && _latestStatus.robots.patrol_status;
    const pos = (p && p.position_xy) || [35.0, 18.0];
    _mapCam.zoom = 2.6; _mapCam.cx = Number(pos[0]); _mapCam.cy = Number(pos[1]);
  }
  _syncMapRegionBtns();
  if (_latestStatus) drawMap(_latestStatus);
}

function setMapView(mode) { focusMapRegion(mode === 'storage' ? 'storage' : 'full'); }

function zoomMapBy(factor, anchorCanvasX, anchorCanvasY) {
  const c = document.getElementById('mapCanvas');
  if (!c) return;
  const oldZoom = _mapCam.zoom;
  const newZoom = Math.max(1.0, Math.min(6.0, oldZoom * factor));
  if (Math.abs(newZoom - oldZoom) < 1e-4) return;
  _mapCam.followPatrol = false;
  if (anchorCanvasX != null && anchorCanvasY != null && _mapCam.scalePx > 0.1) {
    const wx = _mapCam.cx + (anchorCanvasX - c.width * 0.5) / _mapCam.scalePx;
    const wy = _mapCam.cy - (anchorCanvasY - c.height * 0.5) / _mapCam.scalePx;
    const ratio = oldZoom / newZoom;
    _mapCam.cx = wx + (_mapCam.cx - wx) * ratio;
    _mapCam.cy = wy + (_mapCam.cy - wy) * ratio;
  }
  _mapCam.zoom = newZoom;
  _mapCam.region = newZoom <= 1.02 ? 'full' : 'custom';
  if (newZoom <= 1.02) {
    const b = _mapCam.bounds;
    _mapCam.cx = 0.5 * (b[0] + b[2]); _mapCam.cy = 0.5 * (b[1] + b[3]);
  }
  _syncMapRegionBtns();
  if (_latestStatus) drawMap(_latestStatus);
}

function _initMapInteraction() {
  const c = document.getElementById('mapCanvas');
  if (!c || c._panZoomBound) return;
  c._panZoomBound = true;
  c.addEventListener('wheel', e => {
    e.preventDefault();
    const rect = c.getBoundingClientRect();
    const ax = (e.clientX - rect.left) * (c.width / Math.max(1, rect.width));
    const ay = (e.clientY - rect.top) * (c.height / Math.max(1, rect.height));
    zoomMapBy(e.deltaY < 0 ? 1.22 : 1 / 1.22, ax, ay);
  }, { passive: false });
  c.addEventListener('mousedown', e => {
    if (e.button !== 0) return;
    _mapCam.dragging = true;
    _mapCam.lastPx = e.clientX;
    _mapCam.lastPy = e.clientY;
    c.classList.add('dragging');
  });
  window.addEventListener('mousemove', e => {
    if (!_mapCam.dragging) return;
    const rect = c.getBoundingClientRect();
    const dx = (e.clientX - _mapCam.lastPx) * (c.width / Math.max(1, rect.width));
    const dy = (e.clientY - _mapCam.lastPy) * (c.height / Math.max(1, rect.height));
    _mapCam.lastPx = e.clientX;
    _mapCam.lastPy = e.clientY;
    if (_mapCam.scalePx > 0.1) {
      _mapCam.followPatrol = false;
      _mapCam.region = 'custom';
      _mapCam.cx -= dx / _mapCam.scalePx;
      _mapCam.cy += dy / _mapCam.scalePx;
      _syncMapRegionBtns();
      if (_latestStatus) drawMap(_latestStatus);
    }
  });
  window.addEventListener('mouseup', () => {
    if (_mapCam.dragging) { _mapCam.dragging = false; c.classList.remove('dragging'); }
  });
  c.addEventListener('dblclick', e => {
    if (_mapCam.zoom > 2.2) { focusMapRegion('full'); return; }
    const rect = c.getBoundingClientRect();
    const ax = (e.clientX - rect.left) * (c.width / Math.max(1, rect.width));
    const ay = (e.clientY - rect.top) * (c.height / Math.max(1, rect.height));
    zoomMapBy(2.2 / Math.max(1.0, _mapCam.zoom), ax, ay);
  });
}

function setDbFilter(f) {
  _dbFilter = f || 'ALL';
  for (const [id, val] of [['dbFilterAll','ALL'],['dbFilterAlarm','ALARM'],['dbFilterA','A'],['dbFilterB','B'],['dbFilterQ','Q']]) {
    const el = document.getElementById(id);
    if (el) el.classList.toggle('active', _dbFilter === val);
  }
  if (_latestStatus) renderStorageDb(_latestStatus);
}

function _collectPatrolFindings(st) {
  const bySerial = {};
  const byZone = {};
  const inspections = Array.isArray(st.patrol_inspections) ? st.patrol_inspections : [];
  for (const rec of inspections) {
    if (!rec || typeof rec !== 'object') continue;
    const zone = String(rec.zone || '').toUpperCase();
    const status = String(rec.status || '').toUpperCase();
    const verdict = String(rec.verdict || status || '');
    const dose = rec.dose || {};
    const loc = dose.localized_drum || null;
    if (loc && loc.serial) {
      bySerial[String(loc.serial)] = {
        alarm: true,
        verdict: verdict || 'GRADE_MISMATCH',
        measured_msvh: Number(loc.estimated_surface_dose_msvh || dose.estimated_surface_dose_msvh || 0),
        viewpoint: rec.viewpoint || '',
        detail: `${Number(loc.estimated_surface_dose_msvh || 0).toFixed(2)} mSv/h (${verdict || 'GRADE_MISMATCH'})`,
      };
    }
    const results = Array.isArray(rec.results) ? rec.results : [];
    for (const r of results) {
      if (!r || !r.serial) continue;
      const ser = String(r.serial);
      const rSt = String(r.status || '').toUpperCase();
      if (!bySerial[ser]) {
        bySerial[ser] = {
          alarm: !['PASS', 'OK'].includes(rSt),
          verdict: rSt || status,
          measured_msvh: dose.estimated_surface_dose_msvh != null ? Number(dose.estimated_surface_dose_msvh) : null,
          viewpoint: rec.viewpoint || '',
          detail: rSt === 'PASS' ? '라벨·위치 정상 확인' : `${rSt} (${rec.viewpoint || zone})`,
        };
      }
    }
    if (status === 'ALARM' && zone) {
      byZone[zone] = { verdict, viewpoint: rec.viewpoint || '', serial: loc && loc.serial ? String(loc.serial) : '', detail: rec.summary || verdict };
    }
  }
  const alerts = Array.isArray(st.alerts) ? st.alerts : [];
  for (const a of alerts) {
    if (!a || !['HIGH', 'MEDIUM'].includes(String(a.severity || '').toUpperCase())) continue;
    const atype = String(a.alert_type || '');
    const summary = String(a.summary || '');
    const zid = String(a.zone_id || '').toUpperCase();
    const serMatch = summary.match(/\b(2026\d{6}|Q[12]_\d+)\b/);
    if (serMatch) {
      const ser = serMatch[1];
      if (!bySerial[ser] || !bySerial[ser].alarm) {
        bySerial[ser] = {
          alarm: true,
          verdict: atype,
          measured_msvh: a.dose_msvh ? Number(a.dose_msvh) : null,
          viewpoint: zid,
          detail: `${ALERT_TYPE_KO[atype] || atype}${a.dose_msvh ? ' · ' + Number(a.dose_msvh).toFixed(2) + ' mSv/h' : ''}`,
        };
      }
    }
    if (['GRADE_MISMATCH', 'LABEL_MISMATCH', 'UNREGISTERED_PALLET', 'DOSE_SPIKE', 'HIGH_DOSE_RETREAT'].includes(atype) && zid) {
      if (!byZone[zid]) byZone[zid] = { verdict: atype, viewpoint: zid, serial: serMatch ? serMatch[1] : '', detail: summary };
    }
  }
  return { bySerial, byZone };
}

function renderStorageDb(st) {
  const lay = st.facility_layout || {};
  const drums = Array.isArray(lay.storage_db_drums) ? lay.storage_db_drums : [];
  const tbody = document.getElementById('storageDbBody');
  const banner = document.getElementById('dbCompareBanner');
  if (!tbody) return;
  const { bySerial, byZone } = _collectPatrolFindings(st);
  const enriched = drums.map(d => {
    const f = bySerial[String(d.serial)] || null;
    return { ...d, finding: f, isAlarm: Boolean(f && f.alarm) };
  });
  const alarmItems = enriched.filter(d => d.isAlarm);
  if (banner) {
    const pills = [
      `<span class="badge">적재 드럼 ${drums.length}개</span>`,
    ];
    if (alarmItems.length) {
      pills.push(`<span class="badge b-bad">DB 불일치 검출 ${alarmItems.length}건</span>`);
    } else if (Object.keys(byZone).length) {
      pills.push(`<span class="badge b-bad">DB 불일치 검출 ${Object.keys(byZone).length}건</span>`);
    } else {
      pills.push(`<span class="badge">DB 불일치 검출 0건</span>`);
    }
    banner.innerHTML = pills.join('');
  }
  let rows = enriched;
  if (_dbFilter === 'ALARM') rows = rows.filter(r => r.isAlarm);
  else if (_dbFilter === 'Q') rows = rows.filter(r => String(r.zone || '').startsWith('Q'));
  else if (_dbFilter !== 'ALL') rows = rows.filter(r => r.zone === _dbFilter);
  rows = [...rows].sort((a, b) => (b.isAlarm - a.isAlarm) || a.slot_id.localeCompare(b.slot_id) || (a.tier - b.tier) || a.serial.localeCompare(b.serial));
  if (!rows.length) {
    tbody.innerHTML = '<tr><td colspan="7" style="color:var(--muted);">해당 조건의 드럼 기록 없음</td></tr>';
    return;
  }
  tbody.innerHTML = rows.map(r => {
    const lim = r.dose_min_msvh > 0 ? `${Number(r.dose_min_msvh).toFixed(2)}~${Number(r.dose_limit_msvh).toFixed(2)}` : `< ${Number(r.dose_limit_msvh).toFixed(2)}`;
    let detHtml = '<span class="db-pill">점검 대기</span>';
    let rowCls = '';
    if (r.finding) {
      if (r.isAlarm) {
        rowCls = 'db-row-alarm';
        detHtml = `<span class="db-pill alarm">불일치 경보</span> ${escHtml(r.finding.detail)}`;
      } else {
        rowCls = 'db-row-ok';
        detHtml = `<span class="db-pill ok">정상 일치</span> ${escHtml(r.finding.detail)}`;
      }
    }
    return `<tr class="${rowCls}">
      <td><strong>${escHtml(r.serial)}</strong></td>
      <td>${escHtml(r.pallet_serial || '-')}</td>
      <td><strong>${escHtml(r.slot_id)}</strong></td>
      <td>${r.tier}단</td>
      <td>${escHtml(r.grade_label)}</td>
      <td>${Number(r.nominal_dose_msvh).toFixed(2)} mSv/h <span style="color:var(--muted);font-size:10px;">(${lim})</span></td>
      <td>${detHtml}</td>
    </tr>`;
  }).join('');
}

function drawFovConeCanvas(ctx, px, py, canvasAngleRad, radiusPx, halfAngleRad, colorRgba) {
  const grad = ctx.createRadialGradient(px, py, 5, px, py, radiusPx);
  grad.addColorStop(0, colorRgba.replace('ALPHA', '0.46'));
  grad.addColorStop(1, colorRgba.replace('ALPHA', '0.03'));
  ctx.save();
  ctx.beginPath();
  ctx.moveTo(px, py);
  ctx.arc(px, py, radiusPx, canvasAngleRad - halfAngleRad, canvasAngleRad + halfAngleRad);
  ctx.closePath();
  ctx.fillStyle = grad;
  ctx.fill();
  ctx.restore();
}

function _doorIsOpen(doorsMap, key, fallbackStatus) {
  const d = doorsMap && doorsMap[key];
  if (d && typeof d === 'object') {
    const st = String(d.status || '').toUpperCase();
    if (st.includes('OPEN') || st.includes('OPENING')) return 'OPEN';
    if (st.includes('DECON') || st.includes('WASH') || st.includes('DRY') || st.includes('RPM')) return 'DECON';
    if (Number(d.open_fraction || 0) > 0.15) return 'OPEN';
    return 'CLOSED';
  }
  return fallbackStatus || 'CLOSED';
}

function _robotStateColor(state, idleCol) {
  const s = String(state || '').toUpperCase();
  if (['FAILED', 'ESTOP_CANCELED', 'COMM_LOST', 'REJECTED', 'FAULT', 'ESTOP'].includes(s)) return '#ef4444';
  if (['INTERLOCK_WAIT', 'YIELDING', 'DECON_WAIT', 'HOLD', 'WAIT', 'WAITING'].includes(s) || s.includes('YIELD') || s.includes('REFUGE')) return '#f59e0b';
  if (s && !['IDLE', 'STANDBY', 'READY', 'HOME', 'NONE', 'DONE'].includes(s)) return '#22c55e';
  return idleCol || '#94a3b8';
}

function _drawRobotArmIcon(ctx, px, py, scale, yawDeg, label, showDetail, armColor) {
  const rad = (-Number(yawDeg || 0)) * Math.PI / 180;
  const rBase = Math.max(4.5, scale * 0.42);
  const armLen = Math.max(10, scale * 1.15);
  const mainCol = armColor || '#94a3b8';
  /* Working direction sector cone */
  const coneRgba = mainCol === '#ef4444' ? 'rgba(239,68,68,ALPHA)' : (mainCol === '#22c55e' ? 'rgba(34,197,94,ALPHA)' : (mainCol === '#f59e0b' ? 'rgba(245,158,11,ALPHA)' : 'rgba(148,163,184,ALPHA)'));
  drawFovConeCanvas(ctx, px, py, rad, Math.max(18, scale * 1.9), 0.42, coneRgba);
  ctx.save();
  ctx.translate(px, py);
  if (showDetail) {
    ctx.beginPath(); ctx.arc(0, 0, scale * 2.2, 0, Math.PI * 2);
    ctx.strokeStyle = 'rgba(250, 204, 21, 0.22)'; ctx.lineWidth = 1; ctx.setLineDash([4, 4]); ctx.stroke(); ctx.setLineDash([]);
  }
  /* Pedestal square */
  ctx.fillStyle = '#334155'; ctx.strokeStyle = mainCol; ctx.lineWidth = 1.2;
  ctx.fillRect(-rBase * 1.15, -rBase * 1.15, rBase * 2.3, rBase * 2.3);
  ctx.strokeRect(-rBase * 1.15, -rBase * 1.15, rBase * 2.3, rBase * 2.3);
  /* Articulated arm boom */
  ctx.rotate(rad);
  ctx.strokeStyle = mainCol; ctx.lineWidth = Math.max(3, scale * 0.24); ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(armLen * 0.65, 0); ctx.lineTo(armLen, 0); ctx.stroke();
  /* Shoulder & elbow joints */
  ctx.fillStyle = mainCol;
  ctx.beginPath(); ctx.arc(0, 0, rBase * 0.72, 0, Math.PI * 2); ctx.fill();
  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1; ctx.stroke();
  ctx.fillStyle = '#f8fafc';
  ctx.beginPath(); ctx.arc(armLen * 0.65, 0, rBase * 0.42, 0, Math.PI * 2); ctx.fill();
  /* Gripper fork pointing in working direction */
  ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 1.6;
  ctx.beginPath();
  ctx.moveTo(armLen, 0); ctx.lineTo(armLen + 4, -3);
  ctx.moveTo(armLen, 0); ctx.lineTo(armLen + 4, 3);
  ctx.stroke();
  ctx.restore();
  if (label && showDetail) {
    ctx.fillStyle = mainCol; ctx.font = 'bold 9.5px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText(label, px, py + rBase + 11); ctx.textAlign = 'left';
  }
}

function _drawConveyorBelt(ctx, pts, widthPx, colorRail, colorBelt, arrows) {
  if (!pts || pts.length < 2) return;
  ctx.save();
  ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  /* Outer rails */
  ctx.strokeStyle = colorRail; ctx.lineWidth = widthPx + 3.5;
  ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.stroke();
  /* Inner belt */
  ctx.strokeStyle = colorBelt; ctx.lineWidth = Math.max(2.5, widthPx - 1.5);
  ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.stroke();
  /* Roller cross-ribs & flow chevrons */
  ctx.lineCap = 'butt';
  for (let i = 1; i < pts.length; i++) {
    const [x0, y0] = pts[i - 1], [x1, y1] = pts[i];
    const dist = Math.hypot(x1 - x0, y1 - y0);
    if (dist < 4) continue;
    const ux = (x1 - x0) / dist, uy = (y1 - y0) / dist;
    const nx = -uy, ny = ux;
    const step = Math.max(8, widthPx * 0.95);
    ctx.strokeStyle = 'rgba(255,255,255,0.20)'; ctx.lineWidth = 1;
    for (let d = step * 0.5; d < dist - 2; d += step) {
      const cx = x0 + ux * d, cy = y0 + uy * d;
      ctx.beginPath();
      ctx.moveTo(cx - nx * (widthPx * 0.36), cy - ny * (widthPx * 0.36));
      ctx.lineTo(cx + nx * (widthPx * 0.36), cy + ny * (widthPx * 0.36));
      ctx.stroke();
    }
    if (arrows && dist > 16) {
      const nArr = dist > 90 ? 2 : 1;
      for (let a = 1; a <= nArr; a++) {
        const t = a / (nArr + 1);
        const mx = x0 + (x1 - x0) * t, my = y0 + (y1 - y0) * t;
        ctx.strokeStyle = 'rgba(224,242,254,0.88)'; ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(mx - ux * 3.5 - nx * 3.5, my - uy * 3.5 - ny * 3.5);
        ctx.lineTo(mx + ux * 3.5, my + uy * 3.5);
        ctx.lineTo(mx - ux * 3.5 + nx * 3.5, my - uy * 3.5 + ny * 3.5);
        ctx.stroke();
      }
    }
  }
  ctx.restore();
}

function _drawPalletFrame(ctx, cx, cy, halfPx, strokeCol) {
  ctx.save();
  ctx.fillStyle = 'rgba(148,163,184,0.12)';
  ctx.fillRect(cx - halfPx, cy - halfPx, halfPx * 2, halfPx * 2);
  ctx.strokeStyle = strokeCol || '#64748b'; ctx.lineWidth = 1.2;
  ctx.strokeRect(cx - halfPx, cy - halfPx, halfPx * 2, halfPx * 2);
  /* Wooden/steel pallet slats */
  ctx.strokeStyle = 'rgba(148,163,184,0.32)'; ctx.lineWidth = 1;
  for (const f of [-0.5, 0, 0.5]) {
    ctx.beginPath();
    ctx.moveTo(cx - halfPx + 2, cy + f * halfPx);
    ctx.lineTo(cx + halfPx - 2, cy + f * halfPx);
    ctx.stroke();
  }
  ctx.restore();
}

function drawDetailedFacilityMap(ctx, W, H, st) {
  _initMapInteraction();
  const theme = document.documentElement.getAttribute('data-theme') || 'dark';
  const isLight = theme === 'light';
  const isCB = theme === 'cb';

  const colText = isLight ? '#0f172a' : '#f1f5f9';
  const colMuted = isLight ? '#64748b' : '#94a3b8';
  const colGrid = isLight ? 'rgba(100,116,139,0.13)' : 'rgba(148,163,184,0.08)';
  const colWallFill = isLight ? '#64748b' : '#475569';
  const colWallStroke = isLight ? '#334155' : '#94a3b8';
  const colGateOpen = isCB ? '#56B4E9' : '#22c55e';
  const colGateClosed = isCB ? '#E69F00' : '#f59e0b';
  const colAlert = isCB ? '#D55E00' : '#ef4444';
  const colRobotNormal = isCB ? '#56B4E9' : '#38bdf8';

  const lay = st.facility_layout || {};
  const g = lay.geometry || {};
  const fac = g.facility || {};
  const xMin = Number(lay.x_min != null ? lay.x_min : 0.0);
  const xMax = Number(lay.x_max != null ? lay.x_max : 43.2);
  const yMin = Number(lay.y_min != null ? lay.y_min : 0.0);
  const yMax = Number(lay.y_max != null ? lay.y_max : 28.0);
  const cwX = Number(lay.central_wall_x != null ? lay.central_wall_x : 27.6);
  const swY = Number(lay.shielding_wall_y != null ? lay.shielding_wall_y : 11.52);
  _mapCam.bounds = [xMin, yMin, xMax, yMax];

  const pStat = (st.robots && st.robots.patrol_status) || {};
  const pPos = (pStat && pStat.position_xy) || (st.robots && st.robots.positions_xy && st.robots.positions_xy.nova_carter);
  if (_mapCam.followPatrol && pPos) {
    _mapCam.cx += (Number(pPos[0]) - _mapCam.cx) * 0.25;
    _mapCam.cy += (Number(pPos[1]) - _mapCam.cy) * 0.25;
  }

  const baseScale = Math.min((W - 24) / Math.max(1, xMax - xMin), (H - 28) / Math.max(1, yMax - yMin));
  const scale = baseScale * _mapCam.zoom;
  /* Clamp center so facility stays inside canvas */
  const halfViewW = (W * 0.5) / scale;
  const halfViewH = (H * 0.5) / scale;
  if (_mapCam.zoom <= 1.02) {
    _mapCam.cx = 0.5 * (xMin + xMax);
    _mapCam.cy = 0.5 * (yMin + yMax);
  } else {
    _mapCam.cx = Math.max(xMin - 2, Math.min(xMax + 2, _mapCam.cx));
    _mapCam.cy = Math.max(yMin - 2, Math.min(yMax + 2, _mapCam.cy));
  }
  _mapCam.scalePx = scale;
  const tx = x => W * 0.5 + (x - _mapCam.cx) * scale;
  const ty = y => H * 0.5 - (y - _mapCam.cy) * scale;
  const pt = (x, y) => [tx(x), ty(y)];
  const rectW = (x0, y0, x1, y1) => [tx(x0), ty(y1), (x1 - x0) * scale, (y1 - y0) * scale];
  const showMid = scale >= 15.0;
  const showDetail = scale >= 22.0;

  /* 1. Subtle Zone Floor Tints */
  ctx.fillStyle = isLight ? 'rgba(241,245,249,0.65)' : 'rgba(30,41,59,0.42)';
  ctx.fillRect(...rectW(xMin, yMin, cwX, yMax));
  ctx.fillStyle = isLight ? 'rgba(14,165,233,0.06)' : 'rgba(14,165,233,0.08)';
  ctx.fillRect(...rectW(cwX, swY, xMax, yMax));
  ctx.fillStyle = isLight ? 'rgba(217,119,6,0.07)' : 'rgba(245,158,11,0.08)';
  ctx.fillRect(...rectW(cwX, yMin, xMax, swY));

  /* 2. 2m Engineering Grid */
  ctx.strokeStyle = colGrid; ctx.lineWidth = 1;
  ctx.beginPath();
  for (let gx = Math.ceil(xMin / 2) * 2; gx <= xMax; gx += 2) {
    ctx.moveTo(tx(gx), ty(yMin)); ctx.lineTo(tx(gx), ty(yMax));
  }
  for (let gy = Math.ceil(yMin / 2) * 2; gy <= yMax; gy += 2) {
    ctx.moveTo(tx(xMin), ty(gy)); ctx.lineTo(tx(xMax), ty(gy));
  }
  ctx.stroke();

  /* 3. Subtle Floor Lanes (Forklift corridor & storage aisles) */
  ctx.save();
  ctx.strokeStyle = isLight ? 'rgba(14,165,233,0.18)' : 'rgba(56,189,248,0.14)';
  ctx.lineWidth = Math.max(1.2, scale * 0.08);
  ctx.setLineDash([6, 6]);
  ctx.beginPath();
  ctx.moveTo(tx(18.5), ty(15.6)); ctx.lineTo(tx(41.2), ty(15.6));
  ctx.moveTo(tx(18.5), ty(3.6)); ctx.lineTo(tx(41.2), ty(3.6));
  ctx.moveTo(tx(19.2), ty(3.6)); ctx.lineTo(tx(19.2), ty(20.5));
  ctx.stroke();
  ctx.restore();

  const facAuto = st.facility_automation || {};
  const liveDoors = Object.assign({}, (facAuto.doors && facAuto.doors.doors) || {}, st.live_doors || {});
  const autoGates = st.automated_gates || {};
  const { bySerial, byZone } = _collectPatrolFindings(st);
  const gGates = g.gates || lay.gates || {};
  const enc = g.enclosures || {};

  /* 4. Enclosures: Decon Booth, Overpack Hot Cell (thick walls + lead glass + pedestals), Patrol Airlock */
  const decon = enc.decon_booth;
  if (decon && Array.isArray(decon.rect_xy)) {
    const r = decon.rect_xy;
    ctx.fillStyle = isLight ? 'rgba(14,165,233,0.14)' : 'rgba(14,165,233,0.16)';
    ctx.fillRect(...rectW(r[0], r[1], r[2], r[3]));
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1.6;
    ctx.strokeRect(...rectW(r[0], r[1], r[2], r[3]));
    if (Array.isArray(decon.turntable_xy)) {
      const [ttx, tty] = pt(decon.turntable_xy[0], decon.turntable_xy[1]);
      ctx.beginPath(); ctx.arc(ttx, tty, Math.max(4, scale * 0.52), 0, Math.PI * 2);
      ctx.strokeStyle = 'rgba(125,211,252,0.75)'; ctx.lineWidth = 1.4; ctx.stroke();
    }
    if (showMid) {
      ctx.fillStyle = '#7dd3fc'; ctx.font = 'bold 9.5px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText('제염', tx(0.5 * (r[0] + r[2])), ty(r[3] - 0.55)); ctx.textAlign = 'left';
    }
  }

  const hotcell = enc.overpack_hot_cell;
  if (hotcell && Array.isArray(hotcell.rect_xy)) {
    const r = hotcell.rect_xy;
    ctx.fillStyle = isLight ? 'rgba(217,119,6,0.10)' : 'rgba(180,83,9,0.14)';
    ctx.fillRect(...rectW(r[0], r[1], r[2], r[3]));
    ctx.strokeStyle = '#d97706'; ctx.lineWidth = Math.max(2.5, scale * 0.36);
    ctx.strokeRect(...rectW(r[0], r[1], r[2], r[3]));
    /* Lead-glass viewing window highlights on north/east wall */
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = Math.max(2, scale * 0.16);
    ctx.beginPath();
    ctx.moveTo(tx(r[0] + 1.8), ty(r[3])); ctx.lineTo(tx(r[2] - 1.8), ty(r[3]));
    ctx.stroke();
    /* 320L overpack pedestal & lid stand inside hot cell */
    if (Array.isArray(hotcell.overpack_load_xy)) {
      const [ox, oy] = pt(hotcell.overpack_load_xy[0], hotcell.overpack_load_xy[1]);
      ctx.beginPath(); ctx.arc(ox, oy, Math.max(4.5, scale * 0.45), 0, Math.PI * 2);
      ctx.fillStyle = 'rgba(217,119,6,0.5)'; ctx.fill();
      ctx.strokeStyle = '#fbbf24'; ctx.lineWidth = 1.4; ctx.stroke();
    }
    if (Array.isArray(hotcell.lid_magazine_xy)) {
      const [lx, ly] = pt(hotcell.lid_magazine_xy[0], hotcell.lid_magazine_xy[1]);
      for (const rf of [0.42, 0.25]) {
        ctx.beginPath(); ctx.arc(lx, ly, Math.max(2.5, scale * rf), 0, Math.PI * 2);
        ctx.strokeStyle = '#cbd5e1'; ctx.lineWidth = 1.1; ctx.stroke();
      }
    }
    if (Array.isArray(hotcell.sealed_exit_dock_xy)) {
      const [ex, ey] = pt(hotcell.sealed_exit_dock_xy[0], hotcell.sealed_exit_dock_xy[1]);
      _drawPalletFrame(ctx, ex, ey, Math.max(5, scale * 0.65), '#f59e0b');
    }
  }

  /* 5. Conveyors (Branches first, Mainline on top; no pallet_supply or overlapping return segment) */
  const conv = g.conveyors || {};
  const beltW = Math.max(4, scale * Number(conv.belt_width_m || 0.88));
  for (const [ck, cv] of Object.entries(conv)) {
    if (!cv || !Array.isArray(cv.waypoints_xy) || cv.waypoints_xy.length < 2) continue;
    if (ck.includes('pallet')) continue;
    let wps = cv.waypoints_xy;
    if (ck === 'decon_pass_return_branch' && wps.length > 2) {
      const last = wps[wps.length - 1];
      if (Math.abs(last[1] - 24.0) < 0.2 && last[0] > 7.0) wps = wps.slice(0, -1);
    }
    const pts = wps.map(p => pt(p[0], p[1]));
    const isByp = ck.includes('bypass') || ck.includes('fail');
    const bw = Math.max(3.5, scale * Number(cv.belt_width_m || 0.72));
    _drawConveyorBelt(ctx, pts, bw, isByp ? '#78350f' : '#334155', isByp ? '#b45309' : '#0f766e', true);
  }
  const main = conv.intake_mainline || {};
  if (Array.isArray(main.spawn_xy) && Array.isArray(main.clean_pickup_xy)) {
    const sx = Math.max(xMin, Number(main.spawn_xy[0]));
    _drawConveyorBelt(ctx, [pt(sx, main.spawn_xy[1]), pt(main.clean_pickup_xy[0], main.clean_pickup_xy[1])], beltW, '#334155', '#0284c7', true);
    /* Intake tunnel hood */
    ctx.fillStyle = 'rgba(100,116,139,0.35)';
    ctx.fillRect(...rectW(xMin, 23.3, 1.0, 24.7));
    /* Scanner & Diverter markers */
    if (Array.isArray(main.scanner_xy)) {
      const [scx, scy] = pt(main.scanner_xy[0], main.scanner_xy[1]);
      ctx.strokeStyle = '#22d3ee'; ctx.lineWidth = 1.5;
      ctx.strokeRect(scx - beltW * 0.55, scy - beltW * 0.72, beltW * 1.1, beltW * 1.44);
    }
    for (const dxy of [main.diverter_1_high_dose_xy, main.diverter_2_surface_decon_xy]) {
      if (!Array.isArray(dxy)) continue;
      const [dx, dy] = pt(dxy[0], dxy[1]);
      ctx.fillStyle = '#f59e0b';
      ctx.beginPath(); ctx.moveTo(dx, dy - 4); ctx.lineTo(dx + 4, dy + 3); ctx.lineTo(dx - 4, dy + 3); ctx.closePath(); ctx.fill();
    }
  }

  /* 6. ARM #1 Safety Fence (with Load A/B light-curtain gaps & bollards) + Pallet Docks + 3 Robot Arms */
  const cells = g.cells || {};
  const fence = cells.kuka_1_sorter && cells.kuka_1_sorter.safety_fence;
  if (fence && Array.isArray(fence.rect_xy)) {
    const f = fence.rect_xy;
    ctx.save();
    ctx.strokeStyle = '#eab308'; ctx.lineWidth = 1.6; ctx.setLineDash([5, 3]);
    ctx.strokeRect(...rectW(f[0], f[1], f[2], f[3]));
    ctx.restore();
    /* Light-curtain beams at Load A / Load B south openings */
    for (const op of (fence.openings || [])) {
      if (op.kind === 'light_curtain' && op.side === 'south') {
        ctx.strokeStyle = '#ef4444'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(tx(op.from), ty(f[1])); ctx.lineTo(tx(op.to), ty(f[1])); ctx.stroke();
      }
    }
    for (const bxy of (fence.bollards_xy || [])) {
      const [bx, by] = pt(bxy[0], bxy[1]);
      ctx.fillStyle = '#facc15'; ctx.beginPath(); ctx.arc(bx, by, Math.max(2, scale * 0.14), 0, Math.PI * 2); ctx.fill();
    }
  }

  const pZones = g.pallet_zones || {};
  for (const [dk, dv] of Object.entries(pZones)) {
    if ((dk !== 'load_a' && dk !== 'load_b') || !dv || !Array.isArray(dv.center_xy)) continue;
    const [dx, dy] = pt(dv.center_xy[0], dv.center_xy[1]);
    const hp = Math.max(4.5, scale * 0.68);
    _drawPalletFrame(ctx, dx, dy, hp, dk === 'load_a' ? '#eab308' : '#38bdf8');
    if (showDetail) {
      const dn = dk === 'load_a' ? 'Load A' : 'Load B';
      ctx.fillStyle = colMuted; ctx.font = 'bold 9px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(dn, dx, dy + hp + 10); ctx.textAlign = 'left';
    }
  }

  const pipeJobs = (st.robots && st.robots.pipeline_jobs) || {};
  const liveYaws = (st.robots && st.robots.yaws_rad) || {};
  const armJobKeys = { kuka_1_sorter: 'kuka_sorter', kuka_2_overpack: 'kuka_overpack', kawasaki_3_lid_sealer: 'decon_arm' };
  for (const [ck, lbl] of [['kuka_1_sorter', 'ARM #1'], ['kuka_2_overpack', 'ARM #2'], ['kawasaki_3_lid_sealer', 'ARM #3']]) {
    const cObj = cells[ck];
    if (!cObj || !Array.isArray(cObj.base_xyz)) continue;
    const [ax, ay] = pt(cObj.base_xyz[0], cObj.base_xyz[1]);
    const jKey = armJobKeys[ck];
    const jobState = (pipeJobs[jKey] || {}).state;
    const armCol = _robotStateColor(jobState, '#94a3b8');
    const yawRad = liveYaws[ck] != null ? liveYaws[ck] : (liveYaws[jKey] != null ? liveYaws[jKey] : null);
    const yawDeg = yawRad != null ? (Number(yawRad) * 180 / Math.PI) : (cObj.yaw_deg || 0);
    _drawRobotArmIcon(ctx, ax, ay, scale, yawDeg, lbl, showMid, armCol);
  }

  /* 7. Reinforced Concrete Outer Walls, Central Shielding Wall & Clean/Quarantine Divider */
  const drawWallBar = (x0, y0, x1, y1, thickM) => {
    const wPx = Math.max(3, scale * thickM);
    ctx.strokeStyle = colWallFill; ctx.lineWidth = wPx; ctx.lineCap = 'square';
    ctx.beginPath(); ctx.moveTo(tx(x0), ty(y0)); ctx.lineTo(tx(x1), ty(y1)); ctx.stroke();
    ctx.strokeStyle = colWallStroke; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(tx(x0), ty(y0)); ctx.lineTo(tx(x1), ty(y1)); ctx.stroke();
  };
  /* Outer perimeter */
  ctx.strokeStyle = colWallFill; ctx.lineWidth = Math.max(4, scale * 0.55);
  ctx.strokeRect(...rectW(xMin, yMin, xMax, yMax));
  ctx.strokeStyle = colWallStroke; ctx.lineWidth = 1.2;
  ctx.strokeRect(...rectW(xMin, yMin, xMax, yMax));

  const cDoor = gGates.clean_auto_door || { center_xy: [cwX, 15.60], width_m: 2.80 };
  const qDoor = gGates.quarantine_auto_door || { center_xy: [cwX, 3.60], width_m: 2.80 };
  drawWallBar(cwX, yMax, cwX, cDoor.center_xy[1] + cDoor.width_m * 0.5, 0.72);
  drawWallBar(cwX, cDoor.center_xy[1] - cDoor.width_m * 0.5, cwX, qDoor.center_xy[1] + qDoor.width_m * 0.5, 0.72);
  drawWallBar(cwX, qDoor.center_xy[1] - qDoor.width_m * 0.5, cwX, yMin, 0.72);

  const alRect = lay.patrol_airlock_rect || (enc.patrol_airlock && enc.patrol_airlock.rect_xy);
  if (Array.isArray(alRect) && alRect.length === 4) {
    drawWallBar(cwX, swY, alRect[0], swY, 0.72);
    drawWallBar(alRect[2], swY, xMax, swY, 0.72);
  } else {
    drawWallBar(cwX, swY, xMax, swY, 0.72);
  }

  /* 8. Automated Doors (sliding leaves) & Patrol Airlock */
  for (const [gKey, gSpec] of [['clean_auto_door', cDoor], ['quarantine_auto_door', qDoor]]) {
    const state = _doorIsOpen(liveDoors, gKey, autoGates[gKey === 'clean_auto_door' ? 'central_rpm_gate' : 'isolation_gate']);
    const [gx, gy] = gSpec.center_xy;
    const hw = gSpec.width_m * 0.5;
    ctx.strokeStyle = state === 'OPEN' ? colGateOpen : colGateClosed;
    ctx.lineWidth = Math.max(3, scale * 0.28);
    if (state === 'OPEN') {
      /* Split open leaves */
      ctx.beginPath();
      ctx.moveTo(tx(gx), ty(gy + hw)); ctx.lineTo(tx(gx), ty(gy + hw * 0.72));
      ctx.moveTo(tx(gx), ty(gy - hw)); ctx.lineTo(tx(gx), ty(gy - hw * 0.72));
      ctx.stroke();
    } else {
      ctx.beginPath(); ctx.moveTo(tx(gx), ty(gy + hw)); ctx.lineTo(tx(gx), ty(gy - hw)); ctx.stroke();
    }
  }

  if (Array.isArray(alRect) && alRect.length === 4) {
    const nState = _doorIsOpen(liveDoors, 'patrol_airlock_north', 'CLOSED');
    const sState = _doorIsOpen(liveDoors, 'patrol_airlock_south', 'CLOSED');
    const deconOn = (nState === 'DECON' || sState === 'DECON');
    const rAl = rectW(alRect[0], alRect[1], alRect[2], alRect[3]);
    ctx.fillStyle = deconOn ? 'rgba(56,189,248,0.36)' : 'rgba(56,189,248,0.16)';
    ctx.fillRect(...rAl);
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1.8; ctx.strokeRect(...rAl);
    const nDoor = gGates.patrol_airlock_north || { center_xy: [29.2, alRect[3]], width_m: 2.0 };
    const sDoor = gGates.patrol_airlock_south || { center_xy: [29.2, alRect[1]], width_m: 2.0 };
    ctx.lineWidth = Math.max(3, scale * 0.22);
    ctx.strokeStyle = nState === 'OPEN' ? colGateOpen : (nState === 'DECON' ? '#38bdf8' : colGateClosed);
    ctx.beginPath(); ctx.moveTo(tx(nDoor.center_xy[0] - nDoor.width_m * 0.5), ty(nDoor.center_xy[1])); ctx.lineTo(tx(nDoor.center_xy[0] + nDoor.width_m * 0.5), ty(nDoor.center_xy[1])); ctx.stroke();
    ctx.strokeStyle = sState === 'OPEN' ? colGateOpen : (sState === 'DECON' ? '#38bdf8' : colGateClosed);
    ctx.beginPath(); ctx.moveTo(tx(sDoor.center_xy[0] - sDoor.width_m * 0.5), ty(sDoor.center_xy[1])); ctx.lineTo(tx(sDoor.center_xy[0] + sDoor.width_m * 0.5), ty(sDoor.center_xy[1])); ctx.stroke();
    if (showMid) {
      ctx.fillStyle = '#bae6fd'; ctx.font = 'bold 9.5px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(deconOn ? '제염 중' : '에어록', rAl[0] + rAl[2] * 0.5, rAl[1] + rAl[3] * 0.5 + 3);
      ctx.textAlign = 'left';
    }
  }

  /* 9. 16 Storage Floor Slots — Corner-Bracket Floor Tape + Detailed 2x2 Drums / 320L Overpacks */
  const bays = lay.storage_bays || {};
  const slotHalfM = 0.72;
  const pulse = 0.5 + 0.5 * Math.sin(Date.now() / 260);
  for (const [zid, bay] of Object.entries(bays)) {
    const slots = Array.isArray(bay.floor_slots) ? bay.floor_slots : [];
    if (!slots.length) continue;
    const isQ = zid.startsWith('Q'), isA = zid === 'A';
    const xs = slots.map(s => s.xy[0]), ys = slots.map(s => s.xy[1]);
    /* Minimal bay tag above bay (중/저 for A/B, omit Q1/Q2) */
    if (!isQ) {
      const bayTag = zid === 'A' ? '중' : (zid === 'B' ? '저' : (zid === 'C' ? '극저' : zid));
      ctx.fillStyle = isA ? '#fde047' : '#7dd3fc';
      ctx.font = 'bold 10.5px sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(bayTag, tx(0.5 * (Math.min(...xs) + Math.max(...xs))), ty(Math.max(...ys) + 1.25));
      ctx.textAlign = 'left';
    }

    for (const sl of slots) {
      const [sx, sy] = pt(sl.xy[0], sl.xy[1]);
      const hp = Math.max(5.5, slotHalfM * scale);
      const hasSerialAlarm = (sl.serials || []).some(ser => bySerial[ser] && bySerial[ser].alarm);
      const hasAlarm = hasSerialAlarm || (sl.occupied && byZone[zid] && !byZone[zid].serial);

      if (!sl.occupied) {
        /* Crisp floor-tape corner brackets (clean, minimal) */
        const cl = Math.max(3, hp * 0.34);
        ctx.strokeStyle = isLight ? '#94a3b8' : '#475569'; ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.moveTo(sx - hp, sy - hp + cl); ctx.lineTo(sx - hp, sy - hp); ctx.lineTo(sx - hp + cl, sy - hp);
        ctx.moveTo(sx + hp - cl, sy - hp); ctx.lineTo(sx + hp, sy - hp); ctx.lineTo(sx + hp, sy - hp + cl);
        ctx.moveTo(sx - hp, sy + hp - cl); ctx.lineTo(sx - hp, sy + hp); ctx.lineTo(sx - hp + cl, sy + hp);
        ctx.moveTo(sx + hp - cl, sy + hp); ctx.lineTo(sx + hp, sy + hp); ctx.lineTo(sx + hp, sy + hp - cl);
        ctx.stroke();
        if (showDetail) {
          ctx.fillStyle = colMuted; ctx.font = '9px sans-serif'; ctx.textAlign = 'center';
          ctx.fillText(sl.slot_id, sx, sy + 3); ctx.textAlign = 'left';
        }
      } else {
        /* Occupied pallet / overpack */
        if (hasAlarm) {
          ctx.fillStyle = `rgba(239,68,68,${0.25 + 0.25 * pulse})`;
          ctx.fillRect(sx - hp - 3, sy - hp - 3, (hp + 3) * 2, (hp + 3) * 2);
          ctx.strokeStyle = colAlert; ctx.lineWidth = 2.2;
          ctx.strokeRect(sx - hp - 3, sy - hp - 3, (hp + 3) * 2, (hp + 3) * 2);
        }
        if (sl.is_overpack) {
          const r = Math.max(4.5, hp * 0.72);
          ctx.beginPath(); ctx.arc(sx, sy, r, 0, Math.PI * 2);
          ctx.fillStyle = '#b45309'; ctx.fill();
          ctx.strokeStyle = '#fcd34d'; ctx.lineWidth = 1.6; ctx.stroke();
          /* Bolted inner lid ring */
          ctx.beginPath(); ctx.arc(sx, sy, r * 0.56, 0, Math.PI * 2);
          ctx.strokeStyle = '#fef3c7'; ctx.lineWidth = 1; ctx.stroke();
        } else {
          _drawPalletFrame(ctx, sx, sy, hp, hasAlarm ? colAlert : (isA ? '#ca8a04' : '#0284c7'));
          const dr = Math.max(2.3, hp * 0.34);
          const off = hp * 0.44;
          for (const [ox, oy] of [[-off,-off],[off,-off],[-off,off],[off,off]]) {
            ctx.beginPath(); ctx.arc(sx + ox, sy + oy, dr, 0, Math.PI * 2);
            ctx.fillStyle = isA ? '#facc15' : '#38bdf8'; ctx.fill();
            ctx.strokeStyle = '#0f172a'; ctx.lineWidth = 0.9; ctx.stroke();
            if (dr >= 4) {
              ctx.beginPath(); ctx.arc(sx + ox - dr * 0.25, sy + oy - dr * 0.25, dr * 0.28, 0, Math.PI * 2);
              ctx.fillStyle = 'rgba(255,255,255,0.45)'; ctx.fill();
            }
          }
          /* Compact 2F/1F tier badge */
          if (sl.tiers >= 2 && hp >= 7) {
            ctx.fillStyle = hasAlarm ? '#ef4444' : '#0f172a';
            ctx.fillRect(sx + hp - 13, sy - hp - 1, 14, 10);
            ctx.fillStyle = '#f8fafc'; ctx.font = 'bold 8px sans-serif'; ctx.textAlign = 'center';
            ctx.fillText(`${sl.tiers}F`, sx + hp - 6, sy - hp + 7); ctx.textAlign = 'left';
          }
        }
        if (showMid) {
          ctx.fillStyle = hasAlarm ? '#fecaca' : colText; ctx.font = 'bold 9px sans-serif'; ctx.textAlign = 'center';
          ctx.fillText(sl.slot_id, sx, sy + hp + 10); ctx.textAlign = 'left';
        }
      }
    }
  }

  /* 10. Vision Cameras (compact lens icons when zoomed in) */
  if (showDetail) {
    for (const cObj of Object.values(g.vision_cameras || {})) {
      if (!cObj || !Array.isArray(cObj.position_xyz)) continue;
      const [cx, cy] = pt(cObj.position_xyz[0], cObj.position_xyz[1]);
      ctx.fillStyle = '#2dd4bf';
      ctx.beginPath(); ctx.arc(cx, cy, 3.2, 0, Math.PI * 2); ctx.fill();
    }
  }

  /* 11. Patrol Home Pad */
  if (Array.isArray(lay.patrol_home_xy) && lay.patrol_home_xy.length >= 2) {
    const [hx, hy] = pt(lay.patrol_home_xy[0], lay.patrol_home_xy[1]);
    ctx.strokeStyle = '#22c55e'; ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.arc(hx, hy, Math.max(5, scale * 0.45), 0, Math.PI * 2); ctx.stroke();
    ctx.fillStyle = '#4ade80'; ctx.font = 'bold 8px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('H', hx, hy + 3); ctx.textAlign = 'left';
  }

  /* 12. Subtle Major Zone Labels (only 4 clean watermarks, zero clutter!) */
  ctx.save();
  ctx.font = 'bold 11px sans-serif';
  ctx.fillStyle = isLight ? 'rgba(71,85,105,0.55)' : 'rgba(148,163,184,0.45)';
  ctx.fillText('반입 · 분류', tx(1.2), ty(26.4));
  ctx.fillText('핫셀', tx(8.0), ty(2.1));
  ctx.fillStyle = isLight ? 'rgba(3,105,161,0.65)' : 'rgba(125,211,252,0.55)';
  ctx.fillText('청정 저장고', tx(28.5), ty(26.4));
  ctx.fillStyle = isLight ? 'rgba(180,83,9,0.65)' : 'rgba(252,211,77,0.55)';
  ctx.fillText('격리 저장고', tx(28.5), ty(1.0));
  ctx.restore();

  /* 13. Nova Carter Live Trail */
  const trail = Array.isArray(st.patrol_trail_xy) ? st.patrol_trail_xy : [];
  if (trail.length >= 2) {
    ctx.save(); ctx.strokeStyle = 'rgba(56,189,248,0.75)'; ctx.lineWidth = 2.2; ctx.setLineDash([4, 4]);
    ctx.beginPath();
    trail.forEach((pItem, idx) => { const [txp, typ] = pt(pItem[0], pItem[1]); if (idx === 0) ctx.moveTo(txp, typ); else ctx.lineTo(txp, typ); });
    ctx.stroke(); ctx.restore();
  }

  const yaws = (st.robots && st.robots.yaws_rad) || {};

  /* 14. Forklift (detailed chassis + mast + twin forks + FOV cone, colored by status) */
  const fpos = (st.robots && st.robots.positions_xy && st.robots.positions_xy.forklift_b) || lay.forklift_home_xy;
  if (fpos) {
    const [fx, fy] = pt(fpos[0], fpos[1]);
    const fAng = -Number(yaws.forklift_b || 0.0);
    const fCol = _robotStateColor((pipeJobs.forklift_b || {}).state, '#fbbf24');
    drawFovConeCanvas(ctx, fx, fy, fAng, Math.max(26, scale * 2.1), 0.45, fCol === '#ef4444' ? 'rgba(239,68,68,ALPHA)' : (fCol === '#22c55e' ? 'rgba(34,197,94,ALPHA)' : 'rgba(245,158,11,ALPHA)'));
    ctx.save(); ctx.translate(fx, fy); ctx.rotate(fAng);
    const fw = Math.max(12, scale * 1.15), fh = Math.max(8, scale * 0.78);
    ctx.fillStyle = fCol; ctx.strokeStyle = '#111827'; ctx.lineWidth = 1.4;
    ctx.fillRect(-fw * 0.55, -fh * 0.5, fw, fh); ctx.strokeRect(-fw * 0.55, -fh * 0.5, fw, fh);
    /* Cab / mast bar */
    ctx.fillStyle = '#1e293b'; ctx.fillRect(fw * 0.2, -fh * 0.45, 3, fh * 0.9);
    /* Twin front forks */
    ctx.strokeStyle = '#e2e8f0'; ctx.lineWidth = 2.2; ctx.beginPath();
    ctx.moveTo(fw * 0.45, -fh * 0.30); ctx.lineTo(fw * 0.95, -fh * 0.30);
    ctx.moveTo(fw * 0.45, fh * 0.30); ctx.lineTo(fw * 0.95, fh * 0.30);
    ctx.stroke(); ctx.restore();
    ctx.fillStyle = '#fde68a'; ctx.font = 'bold 9.5px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('지게차', fx, fy + Math.max(13, scale * 0.85)); ctx.textAlign = 'left';
  }

  /* 15. Nova Carter (detailed wheels + circular AMR chassis + FOV cone, colored by status) */
  if (pPos) {
    const [px, py] = pt(pPos[0], pPos[1]);
    const pAng = -Number(yaws.nova_carter || 0.0);
    const isFault = pStat.estop_latched || !st.patrol_comm_ok || pStat.in_keepout;
    const isYield = String(pStat.fsm_state || '').includes('YIELD') || String(pStat.fsm_state || '').includes('REFUGE');
    const ncStateCol = isFault ? colAlert : (isYield ? '#f59e0b' : _robotStateColor(pStat.fsm_state || (pipeJobs.nova_carter || {}).state, colRobotNormal));
    drawFovConeCanvas(ctx, px, py, pAng, Math.max(30, scale * 2.4), 0.55, isFault ? 'rgba(239,68,68,ALPHA)' : (isYield ? 'rgba(245,158,11,ALPHA)' : (ncStateCol === '#22c55e' ? 'rgba(34,197,94,ALPHA)' : 'rgba(56,189,248,ALPHA)')));
    const rr = Math.max(6.5, scale * 0.46);
    ctx.save(); ctx.translate(px, py); ctx.rotate(pAng);
    /* Side drive wheels */
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(-rr * 0.45, -rr * 1.15, rr * 0.9, rr * 0.32);
    ctx.fillRect(-rr * 0.45, rr * 0.83, rr * 0.9, rr * 0.32);
    /* Chassis */
    ctx.beginPath(); ctx.arc(0, 0, rr, 0, Math.PI * 2);
    ctx.fillStyle = ncStateCol; ctx.fill();
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.8; ctx.stroke();
    ctx.restore();
    ctx.fillStyle = '#bae6fd'; ctx.font = 'bold 9.5px sans-serif'; ctx.textAlign = 'center';
    ctx.fillText('순찰', px, py + rr + 11); ctx.textAlign = 'left';
  }

  /* 16. Scale Bar (bottom-left) */
  const barMeters = scale >= 24 ? 2 : (scale >= 12 ? 5 : 10);
  const barPx = barMeters * scale;
  ctx.strokeStyle = colMuted; ctx.lineWidth = 1.8; ctx.beginPath();
  ctx.moveTo(12, H - 10); ctx.lineTo(12 + barPx, H - 10);
  ctx.moveTo(12, H - 14); ctx.lineTo(12, H - 6);
  ctx.moveTo(12 + barPx, H - 14); ctx.lineTo(12 + barPx, H - 6); ctx.stroke();
  ctx.fillStyle = colMuted; ctx.font = 'bold 9.5px sans-serif';
  ctx.fillText(`${barMeters} m`, 12 + barPx + 5, H - 7);
  _syncMapRegionBtns();
}

function drawMap(st) {
  const c = document.getElementById('mapCanvas');
  const rect = c.getBoundingClientRect();
  if (rect.width > 50 && rect.height > 50) {
    const tw = Math.round(rect.width), th = Math.round(rect.height);
    if (c.width !== tw || c.height !== th) { c.width = tw; c.height = th; }
  }
  const ctx = c.getContext('2d');
  const W = c.width, H = c.height;
  ctx.clearRect(0, 0, W, H);
  const lay = st.facility_layout || {};
  const hasModernFacility = (Number(lay.x_max || 0) - Number(lay.x_min || 0)) >= 25.0 && (lay.geometry || (lay.storage_bays && Object.keys(lay.storage_bays).length > 0));
  if (hasModernFacility) { drawDetailedFacilityMap(ctx, W, H, st); return; }
  if (lay.geometry) { drawFacilityMap(ctx, W, H, st); return; }

  const theme = document.documentElement.getAttribute('data-theme') || 'dark';
  const isLight = theme === 'light';
  const isCB = theme === 'cb';

  const colText = isLight ? '#1f2937' : '#d8dde6';
  const colMuted = isLight ? '#6b7280' : '#8b92a0';
  const colWall = isLight ? '#6b7280' : '#4b5260';
  const colLane = isLight ? 'rgba(100,116,139,0.10)' : 'rgba(148,163,184,0.08)';
  const colKeepoutFill = isCB ? 'rgba(213,94,0,0.16)' : 'rgba(220,38,38,0.10)';
  const colKeepoutLine = isCB ? '#D55E00' : '#dc2626';
  const colBayStroke = isLight ? '#64748b' : '#4b5563';
  const colBayQStroke = isCB ? '#E69F00' : '#b45309';
  const colAlert = isCB ? '#D55E00' : '#dc2626';
  const colRobotNormal = isCB ? '#56B4E9' : (isLight ? '#1f2937' : '#e2e8f0');

  const xMin = Number(lay.x_min != null ? lay.x_min : -7.5);
  const xMax = Number(lay.x_max != null ? lay.x_max : 11.0);
  const yMin = Number(lay.y_min != null ? lay.y_min : -6.5);
  const yMax = Number(lay.y_max != null ? lay.y_max : 6.5);
  const spanX = Math.max(1.0, xMax - xMin);
  const spanY = Math.max(1.0, yMax - yMin);
  const tx = x => ((x - xMin) / spanX) * (W - 40) + 20;
  const ty = y => H - (((y - yMin) / spanY) * (H - 30) + 15);
  const pxPerMeter = (W - 40) / spanX;

  const cwX = Number(lay.central_wall_x != null ? lay.central_wall_x : 0.0);
  const swY = Number(lay.shielding_wall_y != null ? lay.shielding_wall_y : -0.3);
  const kpX = Number(lay.keepout_x != null ? lay.keepout_x : 0.35);
  const cgY = Number(lay.central_gate_y != null ? lay.central_gate_y : 2.2);
  const igX = Number(lay.isolation_gate_x != null ? lay.isolation_gate_x : 5.8);
  const gates = st.automated_gates || {};
  const colGateOpen = isCB ? '#56B4E9' : '#22c55e';
  const colGateClosed = isCB ? '#E69F00' : '#d97706';

  /* KUKA / Pre-processing Keepout Workcell */
  ctx.fillStyle = colKeepoutFill;
  ctx.fillRect(tx(xMin), ty(yMax), tx(kpX) - tx(xMin), ty(yMin) - ty(yMax));
  ctx.strokeStyle = colKeepoutLine;
  ctx.setLineDash([6, 4]);
  ctx.beginPath(); ctx.moveTo(tx(kpX), ty(yMax)); ctx.lineTo(tx(kpX), ty(yMin)); ctx.stroke();
  ctx.setLineDash([]);
  ctx.fillStyle = colKeepoutLine; ctx.font = 'bold 10.5px sans-serif';
  ctx.fillText('전처리·인수동 (방호구역)', tx(xMin + 0.3), ty(yMax - 0.7));

  /* Enclosed Glass Decon Booth & 320L Overpack Cell (YAML-driven layout) */
  const db = lay.decon_booth_rect || [-6.6, -5.4, -3.6, -1.8];
  const deconActive = st.decon_booth && ['CHEM_SPRAY','RINSE_SPRAY','SPOT_RESPRAY'].includes(st.decon_booth.stage);
  ctx.fillStyle = deconActive ? 'rgba(56,189,248,0.18)' : (isLight ? 'rgba(14,165,233,0.08)' : 'rgba(56,189,248,0.08)');
  ctx.fillRect(tx(db[0]), ty(db[3]), tx(db[2]) - tx(db[0]), ty(db[1]) - ty(db[3]));
  ctx.strokeStyle = isCB ? '#56B4E9' : '#38bdf8'; ctx.lineWidth = 1.6;
  ctx.strokeRect(tx(db[0]), ty(db[3]), tx(db[2]) - tx(db[0]), ty(db[1]) - ty(db[3]));
  ctx.fillStyle = colText; ctx.font = 'bold 9.5px sans-serif';
  ctx.fillText('밀폐 제염부스', tx(db[0] + 0.15), ty(db[3] - 0.55));
  ctx.fillStyle = colMuted; ctx.font = '9px sans-serif';
  ctx.fillText('UR10·배수', tx(db[0] + 0.2), ty(db[1] + 0.45));

  const oc = lay.overpack_cell_rect || [-3.0, -5.4, -0.5, -1.8];
  ctx.fillStyle = isLight ? 'rgba(180,83,9,0.07)' : 'rgba(217,119,6,0.09)';
  ctx.fillRect(tx(oc[0]), ty(oc[3]), tx(oc[2]) - tx(oc[0]), ty(oc[1]) - ty(oc[3]));
  ctx.strokeStyle = colBayQStroke; ctx.lineWidth = 1.3;
  ctx.setLineDash([4, 2]);
  ctx.strokeRect(tx(oc[0]), ty(oc[3]), tx(oc[2]) - tx(oc[0]), ty(oc[1]) - ty(oc[3]));
  ctx.setLineDash([]);
  ctx.fillStyle = colText; ctx.font = 'bold 9.5px sans-serif';
  ctx.fillText('320L 재포장', tx(oc[0] + 0.15), ty(oc[3] - 0.55));
  ctx.fillStyle = colMuted; ctx.font = '9px sans-serif';
  ctx.fillText('하단 공급터널', tx(oc[0] + 0.1), ty(oc[1] + 0.45));

  /* Storage Aisles */
  ctx.fillStyle = colLane;
  ctx.fillRect(tx(cwX), ty(3.1), tx(xMax - 1.2) - tx(cwX), ty(1.1) - ty(3.1));
  ctx.fillRect(tx(cwX), ty(-1.4), tx(xMax - 1.2) - tx(cwX), ty(-3.4) - ty(-1.4));

  ctx.fillStyle = colMuted; ctx.font = 'bold 10px sans-serif';
  ctx.fillText('청정 저장고 (바닥 구획)', tx(4.2), ty(2.65));
  ctx.fillText('밀폐 격리실 (320L 전용)', tx(4.2), ty(-1.85));

  /* Full-Width Concrete Shielding Walls (Central Vertical + Full Horizontal Separator) */
  ctx.strokeStyle = colWall; ctx.lineWidth = 5;
  ctx.beginPath();
  /* Central vertical dividing wall with single wide GATE + RPM opening around cgY */
  ctx.moveTo(tx(cwX), ty(yMax - 0.2)); ctx.lineTo(tx(cwX), ty(cgY + 1.0));
  ctx.moveTo(tx(cwX), ty(cgY - 1.0)); ctx.lineTo(tx(cwX), ty(yMin + 0.2));
  /* Full-width horizontal concrete shielding wall with embedded ISOLATION GATE around igX */
  ctx.moveTo(tx(cwX), ty(swY)); ctx.lineTo(tx(igX - 1.0), ty(swY));
  ctx.moveTo(tx(igX + 1.0), ty(swY)); ctx.lineTo(tx(xMax - 0.3), ty(swY));
  ctx.stroke();

  /* Live Automated Sliding Shielding Doors */
  ctx.lineWidth = 3.5;
  ctx.strokeStyle = gates.central_rpm_gate === 'OPEN' ? colGateOpen : colGateClosed;
  ctx.beginPath(); ctx.moveTo(tx(cwX), ty(cgY + 0.9)); ctx.lineTo(tx(cwX), ty(cgY - 0.9)); ctx.stroke();
  ctx.strokeStyle = gates.isolation_gate === 'OPEN' ? colGateOpen : colGateClosed;
  ctx.beginPath(); ctx.moveTo(tx(igX - 0.95), ty(swY)); ctx.lineTo(tx(igX + 0.95), ty(swY)); ctx.stroke();
  ctx.lineWidth = 1;
  ctx.fillStyle = colText; ctx.font = 'bold 9px sans-serif';
  ctx.fillText(`격리문(${gates.isolation_gate === 'OPEN' ? '개방' : '폐쇄'})`, tx(igX - 0.9), ty(swY + 0.45));

  /* Storage Bays */
  const bays = [
    {id:'A', label:'A 중준위', x:2.2, y:4.8, q:false},
    {id:'B', label:'B 저준위', x:5.0, y:4.8, q:false},
    {id:'C', label:'C 극저준위', x:7.8, y:4.8, q:false},
    {id:'Q1', label:'Q1 격리', x:3.0, y:-5.0, q:true},
    {id:'Q2', label:'Q2 예비격리', x:6.4, y:-5.0, q:true},
  ];
  for (const b of bays) {
    const z = st.zones[b.id] || {occupied:0, capacity:4};
    ctx.strokeStyle = b.q ? colBayQStroke : colBayStroke;
    ctx.lineWidth = b.q ? 2 : 1.2;
    if (b.q) ctx.setLineDash([4, 2]);
    ctx.strokeRect(tx(b.x - 1.0), ty(b.y + 1.0), tx(b.x + 1.0) - tx(b.x - 1.0), ty(b.y - 1.0) - ty(b.y + 1.0));
    ctx.setLineDash([]);
    ctx.lineWidth = 1;
    ctx.fillStyle = colText; ctx.font = 'bold 11px sans-serif';
    ctx.fillText(`${b.label} (${z.occupied}/${z.capacity})`, tx(b.x - 0.90), ty(b.y + 0.05));
  }

  const yaws = (st.robots && st.robots.yaws_rad) || {};

  /* Forklift B: directional FOV cone + body + twin front forks */
  const fpos = st.robots.positions_xy.forklift_b;
  if (fpos) {
    const fx = tx(fpos[0]), fy = ty(fpos[1]);
    const fyaw = Number(yaws.forklift_b || 0.0);
    drawFovCone(ctx, fx, fy, fyaw, Math.max(36, pxPerMeter * 1.7), 0.52, isCB ? 'rgba(240,228,66,ALPHA)' : 'rgba(217,119,6,ALPHA)');
    ctx.save();
    ctx.translate(fx, fy);
    ctx.rotate(-fyaw);
    ctx.fillStyle = isCB ? '#F0E442' : '#d97706';
    ctx.strokeStyle = '#111'; ctx.lineWidth = 1.5;
    ctx.fillRect(-10, -8, 18, 16);
    ctx.strokeRect(-10, -8, 18, 16);
    /* Front twin forks indicating forward heading */
    ctx.strokeStyle = isLight ? '#111' : '#e5e7eb'; ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.moveTo(8, -5); ctx.lineTo(16, -5);
    ctx.moveTo(8, 5); ctx.lineTo(16, 5);
    ctx.stroke();
    ctx.restore();
    ctx.fillStyle = colText; ctx.font = 'bold 10px sans-serif';
    ctx.fillText('지게차', fx + 14, fy - 8);
  }

  /* Nova Carter: navigation-app style FOV sight cone + circular chassis + forward pointer */
  const p = st.robots.patrol_status;
  const ppos = (p && p.position_xy) || st.robots.positions_xy.nova_carter;
  if (ppos) {
    const px = tx(ppos[0]), py = ty(ppos[1]);
    const pyaw = Number(yaws.nova_carter || 0.0);
    const isFault = p.estop_latched || !st.patrol_comm_ok || p.in_keepout;
    const coneColor = isFault
      ? (isCB ? 'rgba(213,94,0,ALPHA)' : 'rgba(220,38,38,ALPHA)')
      : (isCB ? 'rgba(86,180,233,ALPHA)' : (isLight ? 'rgba(31,41,55,ALPHA)' : 'rgba(226,232,240,ALPHA)'));
    drawFovCone(ctx, px, py, pyaw, Math.max(46, pxPerMeter * 2.2), 0.62, coneColor);

    ctx.save();
    ctx.translate(px, py);
    ctx.rotate(-pyaw);
    /* Outer chassis circle */
    ctx.beginPath(); ctx.arc(0, 0, 9.5, 0, Math.PI * 2);
    ctx.fillStyle = isFault ? colAlert : colRobotNormal;
    ctx.fill();
    ctx.strokeStyle = isLight ? '#000000' : '#ffffff';
    ctx.lineWidth = 2; ctx.stroke();
    /* Forward directional pointer triangle */
    ctx.beginPath();
    ctx.moveTo(15, 0);
    ctx.lineTo(6, -5.5);
    ctx.lineTo(6, 5.5);
    ctx.closePath();
    ctx.fillStyle = isFault ? '#ffffff' : (isCB ? '#F0E442' : (isLight ? '#111827' : '#ffffff'));
    ctx.fill();
    ctx.restore();

    ctx.fillStyle = colText; ctx.font = 'bold 10.5px sans-serif';
    ctx.fillText(`순찰로봇 · ${FSM_KO[p.fsm_state] || p.fsm_state}`, px + 15, py + 4);
  }
}

let _lastCamFetch = 0;
function updateCameraPanel(cam, snapshots = []) {
  const img = document.getElementById('patrolCamImg');
  const ph = document.getElementById('camPlaceholder');
  const tag = document.getElementById('camTag');
  const stateTxt = document.getElementById('camStateText');
  const qSel = document.getElementById('camQualitySelect');
  const source = document.getElementById('camSourceSelect').value;
  qSel.hidden = source !== 'patrol';
  if (source !== 'patrol') {
    tag.textContent = source === 'snapshot' ? '순찰 최근 스냅샷' : source === 'cam1' ? '게이트 검사 카메라' : '입구 검사 카메라';
    img.onload = () => { img.style.display='block'; ph.style.display='none'; stateTxt.textContent='검사 영상 수신'; };
    img.onerror = () => { img.style.display='none'; ph.style.display='block'; ph.textContent='검사 영상 대기 · 반입 검사 탭에서 연결 상태를 확인하세요'; stateTxt.textContent='검사 영상 미수신'; };
    const now = Date.now();
    if (now - _lastCamFetch >= 350) {
      _lastCamFetch = now;
      if (source === 'snapshot') {
        const last = snapshots[snapshots.length - 1];
        if (!last) { img.style.display='none'; ph.style.display='block'; ph.textContent='순찰 스냅샷 촬영을 요청해 주세요'; return; }
        img.src = '/api/facility/snapshot_file/' + encodeURIComponent(last.filename);
      } else img.src = '/inspection/live/' + source + '.jpg?t=' + now;
    }
    return;
  }
  img.onload = null; img.onerror = null;
  if (cam && cam.quality && qSel && document.activeElement !== qSel) {
    qSel.value = cam.quality;
  }
  if (cam && cam.online) {
    img.style.display = 'block';
    ph.style.display = 'none';
    const qLabel = {low: '240p', medium: '480p', high: '800p'}[cam.quality] || '480p';
    tag.textContent = `실시간 전방 영상 · ${qLabel}`;
    stateTxt.textContent = `수신 중 (${Number(cam.age_sec||0).toFixed(1)}초 전)`;
    const intervalMs = cam.quality === 'low' ? 350 : (cam.quality === 'high' ? 140 : 220);
    const now = Date.now();
    if (now - _lastCamFetch >= intervalMs) {
      _lastCamFetch = now;
      img.src = '/api/camera.jpg?t=' + now;
    }
  } else {
    img.style.display = 'none';
    ph.style.display = 'block';
    tag.textContent = '텔레메트리 전용 모드';
    stateTxt.textContent = '순찰 영상 미수신 · 반입 카메라를 선택해 검사 영상을 확인하세요';
  }
}

async function pollStatus() {
  try {
    const res = await fetch('/api/status');
    const st = await res.json();
    _latestStatus = st;
    updateIntakeControls();

    document.getElementById('clock').textContent = new Date().toLocaleTimeString('ko-KR');
    const pill = document.getElementById('safetyPill');
    const stText = SAFETY_STATE_KO[st.safety_state] || st.safety_state;
    pill.textContent = stText + (st.estop_reason ? ` · ${st.estop_reason}` : '');
    pill.className = 'status-pill st-' + st.safety_state;

    const bpSuffix = st.backpressure_hold ? ` · 역압 반입 대기(${st.backpressure_reason})` : '';
    document.getElementById('gateHolder').textContent = '차폐문 인터록 ' + koGateHolder(st.active_gate_holder) + bpSuffix;
    const _zoneDisplayLabel = (xy, activeZone) => {
      const az = String(activeZone || '').toUpperCase();
      if (az.includes('AIRLOCK') || az.includes('DECON')) return '저장고 에어록';
      if (az === 'A' || az === 'B' || az === 'C' || az.includes('CLEAN')) return '저·중준위 저장고';
      if (az.startsWith('Q') || az.includes('QUARANTINE')) return '격리 저장고';
      const px = Number((xy && xy[0]) || 0), py = Number((xy && xy[1]) || 0);
      const cwX = Number((st.facility_layout && st.facility_layout.central_wall_x) || 27.6);
      const swY = Number((st.facility_layout && st.facility_layout.shielding_wall_y) || 11.52);
      const al = st.facility_layout && st.facility_layout.patrol_airlock_rect;
      if (Array.isArray(al) && al.length === 4 && px >= al[0] && px <= al[2] && py >= al[1] && py <= al[3]) return '저장고 에어록';
      if (px < cwX) return '분류 구역';
      return py >= swY ? '저·중준위 저장고' : '격리 저장고';
    };
    const pMini = st.robots && st.robots.patrol_status ? st.robots.patrol_status : {};
    const pMiniPos = pMini.position_xy || (st.facility_layout && st.facility_layout.patrol_home_xy) || [0, 0];
    const kpiPM = document.getElementById('kpiPatrolMini');
    if (kpiPM) {
      const fsm = String(pMini.fsm_state || '').toUpperCase();
      const area = _zoneDisplayLabel(pMiniPos, pMini.active_zone);
      if (fsm.includes('DECON')) kpiPM.textContent = `저장고 에어록 제염중`;
      else if (fsm.includes('YIELD') || fsm.includes('REFUGE')) kpiPM.textContent = `${area} 양보 대기`;
      else if (['IDLE', 'STANDBY', 'HOME', 'READY', ''].includes(fsm)) kpiPM.textContent = `${area} 대기`;
      else kpiPM.textContent = `${area} 자율순찰중`;
    }
    const kpiFM = document.getElementById('kpiForkliftMini');
    if (kpiFM) {
      const fPosLive = (st.robots && st.robots.positions_xy && st.robots.positions_xy.forklift_b) || (st.facility_layout && st.facility_layout.forklift_home_xy) || [0, 0];
      const fJob = (st.robots && st.robots.pipeline_jobs && st.robots.pipeline_jobs.forklift_b) || {};
      const fSt = String(fJob.state || '').toUpperCase();
      const fArea = _zoneDisplayLabel(fPosLive, '');
      if (['IDLE', 'STANDBY', 'HOME', 'READY', ''].includes(fSt)) kpiFM.textContent = `${fArea} 대기`;
      else if (['INTERLOCK_WAIT', 'YIELDING', 'HOLD', 'WAIT'].includes(fSt)) kpiFM.textContent = `${fArea} 인터록 대기`;
      else kpiFM.textContent = `${fArea} 이송중`;
    }
    const pDoseLive = Number(pMini.latest_dose_msvh || 0);
    const pUpperLive = Number(pMini.upper_dose_msvh || 0);
    document.getElementById('kpiAlara').textContent = `(하) ${pDoseLive.toFixed(3)} (상) ${pUpperLive.toFixed(3)}`;
    const sbays = (st.facility_layout && st.facility_layout.storage_bays) || {};
    const occTotal = Object.values(sbays).reduce((acc, b) => acc + Number(b.occupied_slots || 0), 0);
    const capTotal = Object.values(sbays).reduce((acc, b) => acc + Number(b.capacity_slots || 0), 0);
    document.getElementById('kpiDrums').textContent = `${occTotal}/${capTotal}칸 적재 · 검사 ${st.stats.processed}건`;
    document.getElementById('kpiConv').textContent = `${st.conveyor.weight_kg.toFixed(1)} kg / ${st.conveyor.dose_msvh.toFixed(2)} mSv/h`;
    document.getElementById('kpiBlocked').textContent = st.blocked_lanes.length ? st.blocked_lanes.map(koZone).join(', ') : '없음';

    const p = st.robots.patrol_status;
    document.getElementById('pFsm').textContent = `${FSM_KO[p.fsm_state] || p.fsm_state} · ${Number(p.speed_limit_mps||0).toFixed(2)} m/s`;
    document.getElementById('pBat').textContent = `${Number(p.battery_pct||0).toFixed(1)}% · (${(p.position_xy||[0,0]).map(v=>Number(v).toFixed(2)).join(', ')})`;
    document.getElementById('pDose').textContent = `${Number(p.latest_dose_msvh||0).toFixed(4)} mSv/h`;
    document.getElementById('pCum').textContent = `${Number(p.cumulative_msv||0).toFixed(6)} mSv`;
    document.getElementById('patrolBadges').innerHTML = [
      `<span class="badge ${st.patrol_comm_ok?'':'b-bad'}">통신 ${st.patrol_comm_ok?'정상':'두절'}</span>`,
      `<span class="badge ${p.estop_latched?'b-bad':''}">비상정지 ${p.estop_latched?'작동':'해제'}</span>`,
      `<span class="badge ${p.lidar_ok?'':'b-bad'}">라이다 ${p.lidar_ok?'정상':'이상'}</span>`,
      `<span class="badge ${p.amcl_ok?'':'b-bad'}">위치추정 ${p.amcl_ok?'정상':'이상'}</span>`,
      `<span class="badge ${p.in_keepout?'b-bad':''}">방호경계 ${p.in_keepout?'이탈':'안전'}</span>`,
    ].join('');

    const feedEl = document.getElementById('alertFeed');
    feedEl.innerHTML = st.alerts.length ? st.alerts.map((a, idx) => {
      const sevLabel = a.severity === 'HIGH' ? '위험' : (a.severity === 'MEDIUM' ? '주의' : '기록');
      const snapBtn = a.snapshot_file
        ? `<button class="btn-size" onclick="openFeedSnapshot(${idx})">스냅샷 보기</button>`
        : '';
      return `<div class="feed-row ${escHtml(a.severity)}"><div><span class="sev-pill">${sevLabel}</span><strong>${escHtml(ALERT_TYPE_KO[a.alert_type] || a.alert_type)}</strong> · ${escHtml(SOURCE_KO[a.source] || a.source)} · ${escHtml(koZone(a.zone_id))}<br/>${escHtml(koSummary(a))}` +
        (a.count > 1 ? `<span class="cnt-tag">${Number(a.count)}회</span>` : '') +
        `<div class="ts">${escHtml(a.last_seen_utc || a.timestamp_utc)}</div></div><div>${snapBtn}</div></div>`;
    }).join('') : '<div style="color:var(--muted);">기록된 운전·안전 이력 없음</div>';

    updateLiveAlertPopup(st.alerts);
    updateCameraPanel(st.camera, (st.facility_automation || {}).snapshots || []);
    renderStorageDb(st);
    drawMap(st);
  } catch (e) {}
}

function openFeedSnapshot(idx) {
  if (!_latestStatus || !_latestStatus.alerts || !_latestStatus.alerts[idx]) return;
  const a = _latestStatus.alerts[idx];
  if (a.snapshot_file) openSnapshotModal(a.snapshot_file, a);
}

loadTheme();
loadAuthState();
window.addEventListener('resize', () => { if (_latestStatus) drawMap(_latestStatus); });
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
        get_camera_jpeg_cb: Optional[Callable[[], Optional[bytes]]] = None,
        set_camera_quality_cb: Optional[Callable[[str], Tuple[bool, str]]] = None,
        get_snapshot_cb: Optional[Callable[[str], Optional[bytes]]] = None,
        get_incidents_cb: Optional[Callable[[], List[dict]]] = None,
        facility_gate_cb: Optional[Callable[..., Tuple[bool, str]]] = None,
        facility_snapshot_cb: Optional[Callable[..., Tuple[bool, str]]] = None,
        facility_conveyor_cb: Optional[Callable[..., Tuple[bool, str]]] = None,
        facility_snapshot_file_cb: Optional[Callable[[str], Optional[bytes]]] = None,
        inspection_port: Optional[int] = None,
        intake_control_cb: Optional[Callable[[bool, str], Tuple[bool, str]]] = None,
    ):
        self.inspection_port = int(inspection_port if inspection_port is not None else os.environ.get("INTAKE_MONITOR_HTTP_PORT", "47615"))
        self.host = host
        self.port = int(port)
        self._get_status = get_status_cb
        self._intake_control = intake_control_cb
        self._estop = estop_cb
        self._reset = reset_cb
        self._patrol = patrol_cb
        self._clear_lanes = clear_lanes_cb
        self._mock_drum = mock_drum_cb
        self._facility_gate = facility_gate_cb
        self._facility_snapshot = facility_snapshot_cb
        self._facility_conveyor = facility_conveyor_cb
        self._facility_snapshot_file = facility_snapshot_file_cb
        self._get_camera_jpeg = get_camera_jpeg_cb
        self._set_camera_quality = set_camera_quality_cb
        self._get_snapshot = get_snapshot_cb
        self._get_incidents = get_incidents_cb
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

            def _inspection(self):
                # 브라우저에는 관제 포트 하나만 제공합니다. ROS 내부 모니터로 GET만 전달합니다.
                path = self.path[len("/inspection"):]
                resource = path.split("?", 1)[0]
                if resource not in ("/", "/index.html", "/app.js", "/style.css", "/events", "/api/state", "/healthz") and not re.fullmatch(r"/(?:img/[0-9]+/[A-Za-z0-9_.-]+|live/[A-Za-z0-9_-]+[.]jpg)", resource):
                    self.send_error(404)
                    return
                conn = http.client.HTTPConnection("127.0.0.1", parent.inspection_port, timeout=25)
                sent = False
                try:
                    conn.request("GET", path)
                    response = conn.getresponse()
                    streaming = resource == "/events" and response.status == 200
                    body = None if streaming else response.read()
                    self.send_response(response.status)
                    self.send_header("Content-Type", response.getheader("Content-Type", "application/octet-stream"))
                    self.send_header("Cache-Control", "no-store")
                    if body is not None:
                        self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    sent = True
                    if streaming:
                        while True:
                            line = response.readline()
                            if not line:
                                break
                            self.wfile.write(line)
                            self.wfile.flush()
                    else:
                        self.wfile.write(body)
                except (OSError, http.client.HTTPException):
                    if not sent:
                        body = ('<!doctype html><html lang="ko"><meta charset="utf-8">'
                                '<meta http-equiv="refresh" content="5"><p>검사 모니터 연결 대기 중입니다. '
                                'ROS PC의 monitor_web 실행 로그를 확인해 주세요. 5초 뒤 다시 연결합니다.</p></html>').encode("utf-8")
                        self.send_response(503)
                        self.send_header("Content-Type", "text/html; charset=utf-8")
                        self.send_header("Content-Length", str(len(body)))
                        self.end_headers()
                        self.wfile.write(body)
                finally:
                    conn.close()

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                if path == "/inspection":
                    self.send_response(302)
                    self.send_header("Location", "/inspection/")
                    self.end_headers()
                elif path.startswith("/inspection/"):
                    self._inspection()
                elif path in ("/", "/index.html"):
                    raw = DASHBOARD_HTML.encode("utf-8")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.send_header("Content-Length", str(len(raw)))
                    self.end_headers()
                    self.wfile.write(raw)
                elif path == "/api/status":
                    self._send_json(200, parent._get_status())
                elif path == "/api/incidents":
                    items = parent._get_incidents() if parent._get_incidents is not None else []
                    self._send_json(200, {"ok": True, "incidents": items})
                elif path == "/api/camera.jpg":
                    frame = parent._get_camera_jpeg() if parent._get_camera_jpeg is not None else None
                    if not frame:
                        self.send_response(204)
                        self.end_headers()
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(frame)))
                    self.end_headers()
                    self.wfile.write(frame)
                elif path.startswith("/api/snapshot/"):
                    fname = path[len("/api/snapshot/") :]
                    data = parent._get_snapshot(fname) if parent._get_snapshot is not None else None
                    if not data:
                        self._send_json(404, {"ok": False, "message": "스냅샷 파일 없음"})
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                elif path.startswith("/api/facility/snapshot_file/"):
                    fname = path[len("/api/facility/snapshot_file/") :]
                    data = parent._facility_snapshot_file(fname) if parent._facility_snapshot_file is not None else None
                    if not data:
                        self._send_json(404, {"ok": False, "message": "스냅샷 파일 없음"})
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "image/png")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                else:
                    self._send_json(404, {"ok": False, "message": "요청 경로 없음"})

            def do_POST(self):
                path = self.path.split("?", 1)[0]
                body = self._read_json()
                if path == "/api/login":
                    emp_id = str(body.get("emp_id", "")).strip()
                    name = str(body.get("name", "")).strip()
                    ok, msg, profile = authenticate_operator(emp_id, name)
                    payload = {
                        "ok": ok,
                        "emp_id": profile["emp_id"] if profile else "",
                        "name": profile["name"] if profile else "",
                        "role": profile["role"] if profile else "",
                        "role_label": profile["role_label"] if profile else "",
                        "permissions": profile["permissions"] if profile else {},
                        "message": msg,
                    }
                    self._send_json(200 if ok else 401, payload)
                    return

                perms = _get_requester_perms(body)
                if path == "/api/camera_quality":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "열람 전용 계정은 카메라 화질 변경 권한 없음"})
                        return
                    q = str(body.get("quality", "medium"))
                    if parent._set_camera_quality is not None:
                        ok, msg = parent._set_camera_quality(q)
                    else:
                        ok, msg = True, f"화질 설정 적용 ({q})"
                    self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
                    return

                op_id = str(body.get("operator_id", "OPERATOR"))
                req_emp = _extract_emp_id(body)

                if path in ("/api/intake/start", "/api/intake/stop"):
                    if perms is None or not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "반입 운전 권한이 필요합니다"})
                        return
                    if parent._intake_control is None:
                        self._send_json(503, {"ok": False, "message": "반입 라인 제어가 연결되지 않았습니다"})
                        return
                    ok, msg = parent._intake_control(path.endswith("/start"), op_id)
                    self._send_json(200 if ok else 409, {"ok": ok, "message": msg})
                elif path == "/api/estop":
                    if perms is not None and not perms["can_estop"]:
                        self._send_json(403, {"ok": False, "message": "방사선 감시자(열람 전용)는 비상정지 발동 권한 없음"})
                        return
                    ok, msg = parent._estop(str(body.get("reason", "DASHBOARD_ESTOP")), op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif path == "/api/reset":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "방사선 감시자(열람 전용)는 비상정지 해제 요청 불가"})
                        return
                    ap_emp = str(body.get("approver_emp_id", "")).strip()
                    ap_name = str(body.get("approver_name", "")).strip()
                    ok_ap, msg_ap, ap_prof = authenticate_operator(ap_emp, ap_name)
                    if not ok_ap or ap_prof is None:
                        self._send_json(403, {"ok": False, "message": f"교차 승인 실패 — {msg_ap}"})
                        return
                    if req_emp and ap_emp == req_emp:
                        self._send_json(403, {"ok": False, "message": "본인 자가 승인 불가 — 요청자 외 다른 승인자의 2인 교차 승인 필요"})
                        return
                    if not ap_prof["permissions"]["can_approve_reset"]:
                        self._send_json(403, {"ok": False, "message": "교차 승인 권한 부족 — 총괄 제어자 또는 안전관리자 승인 필요"})
                        return
                    approver_label = f"{ap_prof['emp_id']} {ap_prof['name']} ({ap_prof['role_label']})"
                    note = str(body.get("note", ""))
                    sig = inspect.signature(parent._reset)
                    params = list(sig.parameters.values())
                    accepts_three = len(params) >= 3 or any(
                        p.kind in (inspect.Parameter.VAR_POSITIONAL, inspect.Parameter.VAR_KEYWORD) for p in params
                    )
                    if accepts_three:
                        ok, msg = parent._reset(op_id, note, approver_label)
                    else:
                        ok, msg = parent._reset(op_id, f"{note} | 교차승인: {approver_label}".strip(" |"))
                    self._send_json(200, {"ok": ok, "message": msg})
                elif path == "/api/patrol":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "방사선 감시자(열람 전용)는 순찰 출동 권한 없음"})
                        return
                    zones = body.get("zones", ["A", "B", "Q2", "Q1"])
                    ok, msg = parent._patrol(list(zones), False, op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif path == "/api/clear_lanes":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "방사선 감시자(열람 전용)는 통로차단 해제 권한 없음"})
                        return
                    ok, msg = parent._clear_lanes(op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif path == "/api/inject_mock_drum":
                    if perms is not None and not perms["can_test_tools"]:
                        self._send_json(403, {"ok": False, "message": "시연·시험 도구는 총괄 제어자 전용 권한"})
                        return
                    preset = str(body.get("preset", "PASS_A"))
                    ok, msg = parent._mock_drum(preset, op_id)
                    self._send_json(200, {"ok": ok, "message": msg})
                elif path == "/api/facility/gate":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "자동문 제어 권한 없음"})
                        return
                    if parent._facility_gate is None:
                        self._send_json(503, {"ok": False, "message": "자동문 인터페이스 미연결"})
                        return
                    ok, msg = parent._facility_gate(
                        str(body.get("gate_id", "")),
                        str(body.get("action", "CLOSE")),
                        op_id,
                        bool(body.get("from_quarantine", False)),
                        bool(body.get("lid_sealed", False)),
                    )
                    self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
                elif path == "/api/facility/snapshot":
                    if perms is not None and not perms["can_operate"]:
                        self._send_json(403, {"ok": False, "message": "스냅샷 요청 권한 없음"})
                        return
                    if parent._facility_snapshot is None:
                        self._send_json(503, {"ok": False, "message": "스냅샷 인터페이스 미연결"})
                        return
                    ok, msg = parent._facility_snapshot(str(body.get("reason", "SCADA_OPERATOR")), op_id)
                    self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
                elif path == "/api/facility/conveyor_drum":
                    if perms is not None and not perms["can_test_tools"]:
                        self._send_json(403, {"ok": False, "message": "컨베이어 드럼 투입은 총괄 제어자 전용 권한"})
                        return
                    if parent._facility_conveyor is None:
                        self._send_json(503, {"ok": False, "message": "컨베이어 인터페이스 미연결"})
                        return
                    ok, msg = parent._facility_conveyor(body, op_id)
                    self._send_json(200 if ok else 400, {"ok": ok, "message": msg})
                else:
                    self._send_json(404, {"ok": False, "message": "요청 경로 없음"})

        self._server = ThreadingHTTPServer((self.host, self.port), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, name="manager_dashboard_http", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
