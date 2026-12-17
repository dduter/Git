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
    .board { grid-template-columns: 1fr; }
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
  .card-row-1 { height: 430px; }
  .card.map-expanded { position:fixed; inset:8vh 4vw; height:84vh; z-index:140; box-shadow:0 0 0 100vmax #0009; }
  .card-row-2 { height: 280px; }
  .card-row-3 { height: 215px; }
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
  .map-wrap { flex: 1; min-height: 220px; display: flex; }
  canvas { width: 100%; height: 100%; min-height: 220px; background: var(--canvas-bg); border: 1px solid var(--border); border-radius: 6px; display: block; }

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
  .slot-dot { width: 12px; height: 12px; border-radius: 2px; background: var(--slot-empty); border: 1px solid var(--border-strong); }
  .slot-dot.occ { background: var(--slot-clean); border-color: var(--text-soft); }
  .slot-dot.occ-q {
    background: var(--slot-quarantine); border-color: var(--sig-warn);
    background-image: repeating-linear-gradient(45deg, transparent, transparent 2px, rgba(0,0,0,0.3) 2px, rgba(0,0,0,0.3) 4px);
  }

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
        <button class="btn-size" onclick="toggleMapSize()">지도 확대 / 축소</button>
        <span class="hint" id="gateHolder">차폐문 인터록 개방</span>
        <button id="btnClearLanes" class="btn-size" onclick="postAction('/api/clear_lanes', {})" title="장애물로 차단 표시된 이송로 해제">통로차단 해제</button>
        <button id="btnPatrolSnap" class="btn-size" onclick="postAction('/api/facility/snapshot', {reason:'SCADA_OPERATOR'})" title="순찰로봇 On-Demand 1프레임 스냅샷 촬영 (평시 GPU 0%)">순찰 스냅샷</button>
      </div>
    </div>
    <div id="facilityStatusStrip" style="display:flex;flex-wrap:wrap;gap:6px;padding:6px 12px;font-size:11px;background:#0f172a;border-bottom:1px solid #1e293b;color:#cbd5e1;">
      <span id="facilityDoorsBadge">자동문: 대기</span>
      <span id="facilityConvBadge">컨베이어 3분기: 대기</span>
      <span id="facilitySnapBadge">On-Demand 스냅샷: 0건</span>
    </div>
    <div class="map-wrap"><canvas id="mapCanvas" width="760" height="320"></canvas></div>
    <div class="kpis">
      <div class="kpi">
        <div class="lbl">ALARA 저감선량<span class="term-sub">무인화로 절감한 작업자 예상 피폭량</span></div>
        <div class="val" id="kpiAlara">0.0000 mSv</div>
      </div>
      <div class="kpi">
        <div class="lbl">인수검사 실적<span class="term-sub">총 처리 건수 (적합 / 오버팩 격리)</span></div>
        <div class="val" id="kpiDrums">0건 (0 / 0)</div>
      </div>
      <div class="kpi">
        <div class="lbl">반입 계측값<span class="term-sub">검사대 중량 / 표면선량률 실측치</span></div>
        <div class="val" id="kpiConv">0.0 kg / 0.00 mSv/h</div>
      </div>
      <div class="kpi">
        <div class="lbl">통행 제한 구역<span class="term-sub">장애물로 차단된 이송 통로</span></div>
        <div class="val" id="kpiBlocked" style="font-size:13px;">없음</div>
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

  <!-- 2행 좌: 임시저장고 적재 현황 · 도크 인터록 (실운전 전용 — 시험 도구 분리 완료) -->
  <section class="card card-row-2" data-widget-id="zones">
    <div class="card-head">
      <div class="card-title">
        임시저장고 적재 현황 · 도크 인터록<span class="term-inline">ISO 10218-2 협동 안전</span>
      </div>
      <div class="head-right">
        <span class="hint">실운전 감시 구역</span>
      </div>
    </div>
    <div class="zone-grid" id="zoneGrid"></div>
    <div class="badge-row" id="bufferRow"></div>
    <div class="badge-row" id="dockRow"></div>
  </section>

  <!-- 2행 우: 무인 순찰로봇 감시 -->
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

  <!-- 3행 좌: 설비별 자동화 공정 현황 -->
  <section class="card card-row-3" data-widget-id="pipeline">
    <div class="card-head">
      <div class="card-title">
        설비별 자동화 공정 현황<span class="term-inline">로봇팔 · 지게차 · 순찰로봇</span>
      </div>
    </div>
    <div class="pipe-grid" id="pipeGrid"></div>
  </section>

  <!-- 3행 우: 운전 · 안전 이력 기록 -->
  <section class="card card-row-3" data-widget-id="alerts">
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
  YIELDING: '통로 배타 대기',
  DECON: '제염 점검 대기',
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
  document.querySelector('[data-widget-id="map"]').classList.toggle('map-expanded');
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
  for(const [id,p] of Object.entries(g.pallet_zones||{})) if(p && p.center_xy){const [x,y]=p.center_xy;box([x-.68,y-.68,x+.68,y+.68],'#a78bfa');label(x,y,id==='load_a'?'Load A':id==='load_b'?'Load B':id==='arm1_pallet_stack'?'팔레트 공급':'빈 팔레트');}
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
  if (st.facility_layout && st.facility_layout.geometry) { drawFacilityMap(ctx, W, H, st); return; }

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

  const lay = st.facility_layout || {};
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
    document.getElementById('kpiAlara').textContent = st.human_dose_saved_msv.toFixed(4) + ' mSv';
    document.getElementById('kpiDrums').textContent = `${st.stats.processed}건 (${st.stats.pass + st.stats.reclassified} / ${st.stats.fail})`;
    document.getElementById('kpiConv').textContent = `${st.conveyor.weight_kg.toFixed(1)} kg / ${st.conveyor.dose_msvh.toFixed(2)} mSv/h`;
    document.getElementById('kpiBlocked').textContent = st.blocked_lanes.length ? st.blocked_lanes.map(koZone).join(', ') : '없음';

    const facAuto = st.facility_automation || {};
    const facDoors = (facAuto.doors && facAuto.doors.doors) ? facAuto.doors.doors : null;
    if (facDoors) {
      const invOk = facAuto.doors.airlock_invariant_ok !== false;
      const summary = ['clean_auto_door','quarantine_auto_door','patrol_airlock_north','patrol_airlock_south','hotcell_exit_airlock']
        .filter(k => facDoors[k])
        .map(k => `${k.replace('_auto_door','').replace('patrol_airlock_','airlock_')}:${facDoors[k].status}`).join(' | ');
      document.getElementById('facilityDoorsBadge').textContent = `자동문(${invOk ? '인터락 정상' : '경고'}): ${summary}`;
    }
    if (facAuto.conveyor && facAuto.conveyor.route_counts) {
      const rc = facAuto.conveyor.route_counts;
      const lm = facAuto.conveyor.lid_magazine || {};
      const xlk = facAuto.conveyor.lane_b_feed_paused ? ' · BayA 교차인터락 중' : '';
      const requests = facAuto.conveyor.forklift_requests;
      const dispatch = Array.isArray(requests) ? ` · 지게차 배차 요청 ${requests.length}건` : '';
      document.getElementById('facilityConvBadge').textContent = `3분기[고선량:${rc.HIGH_DOSE_BYPASS||0}/제염PASS:${rc.DECON_PASS||0}/FAIL:${rc.DECON_FAIL||0}/정상:${rc.CLEAN_DIRECT||0}] · 320L 뚜껑매거진:${lm.remaining_lids ?? '-'}장${xlk}${dispatch}`;
    }
    if (Array.isArray(facAuto.snapshots)) {
      const last = facAuto.snapshots.length ? facAuto.snapshots[facAuto.snapshots.length - 1].filename : '없음';
      document.getElementById('facilitySnapBadge').textContent = `On-Demand 스냅샷: ${facAuto.snapshots.length}건 (최근: ${last})`;
    }

    const zg = document.getElementById('zoneGrid');
    zg.innerHTML = '';
    const bayNames = {A:'A 저장고 (중준위)', B:'B 저장고 (저준위)', C:'C 저장고 (극저준위)', Q1:'Q1 격리', Q2:'Q2 예비격리'};
    for (const zid of ['A','B','C','Q1','Q2']) {
      const z = st.zones[zid]; if (!z) continue;
      const isQ = zid.startsWith('Q');
      const dots = z.slots.map(s => `<div class="slot-dot ${s ? (isQ?'occ-q':'occ') : ''}" title="${escHtml(s||'빈 슬롯')}"></div>`).join('');
      zg.innerHTML += `<div class="zone-box"><div class="zname">${escHtml(bayNames[zid] || zid)}</div>
        <div class="zsub">${z.occupied}/${z.capacity}슬롯 · ${z.cumulative_msv.toFixed(4)}mSv</div>
        <div class="slots">${dots}</div></div>`;
    }

    document.getElementById('bufferRow').innerHTML = ['A','B','C'].map(g => {
      const arr = st.pallet_buffers[g] || [];
      return `<span class="badge">${escHtml(g)}등급 2x2 팔레트 ${arr.length}/4 ${arr.length ? '('+escHtml(arr.join(', '))+')' : ''}</span>`;
    }).join('');

    const dockNames = {
      clean_pallet_dock_A: 'A 도크', clean_pallet_dock_B: 'B 도크',
      clean_pallet_dock_C: 'C 도크', overpack_pallet_dock: '오버팩 도크',
    };
    document.getElementById('dockRow').innerHTML = Object.entries(st.dock_occupants || {}).map(([d, occ]) =>
      `<span class="badge ${occ ? 'b-warn' : ''}">${escHtml(dockNames[d] || d)} ${occ ? '지게차 점유 · 로봇팔 대기' : '작업 가능'}</span>`
    ).join('');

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

    const labels = {
      kuka_sorter: '인수분류 로봇팔 #1',
      decon_arm: '밀폐 제염 로봇팔 #3',
      kuka_overpack: '오버팩 밀봉 로봇팔 #2',
      forklift_b: '자율 이송 지게차',
      nova_carter: '무인 순찰로봇',
    };
    document.getElementById('pipeGrid').innerHTML = Object.entries(st.robots.pipeline_jobs).map(([k, v]) => {
      const isAlert = ['FAILED', 'ESTOP_CANCELED', 'COMM_LOST', 'REJECTED'].includes(v.state);
      const isWait = ['INTERLOCK_WAIT', 'YIELDING'].includes(v.state);
      const cls = isAlert ? 'pstate st-alert' : (isWait ? 'pstate st-wait' : 'pstate');
      return `<div class="pipe-item"><div class="pname"><span>${escHtml(labels[k]||k)}</span><span class="${cls}">${escHtml(PIPE_STATE_KO[v.state] || FSM_KO[v.state] || v.state)}</span></div>
       <div class="pdetail">${v.drum_id ? '드럼 ' + escHtml(v.drum_id) + ' · ' : ''}${escHtml(koPipeDetail(v.detail))}</div></div>`;
    }).join('');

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
