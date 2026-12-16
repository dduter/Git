"""run_isaac.py · run_cpu.py 가 함께 쓰는 실행 틀: 명령 받기, 진행 상황 알림 (터미널 · 명령 연결 · 지도 창), 목표별 결과.

명령 받는 곳 (server) 은 여럿일 수 있음: TCP 포트 (command_link.CommandServer) 와 ROS 2 토픽 (ros_link.RosCommandLink).
둘 다 poll · send · broadcast 꼴이고, 상태를 따로 내는 곳 (state_due · publish_state) 에는 tick() 이 상태를 보냄.

결과: <out_dir>/goal_XX_<목적지>.csv · _plan.png · _speed.png · _map.png (forklift_nav.run_cpu.report_trial), summary.md · json.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Callable, Dict, List, Optional, Sequence

from forklift_c.goal_nav import nav_config  # noqa: F401  (sys.path: isaacsim/scene)
from forklift_c.goal_nav.goal_navigator import DRIVING, GoalNavigator, public_event
from forklift_nav.run_cpu import controller_label, report_trial, viewer_result

FINISH = ("arrived", "failed", "preempted", "cancelled")
SUMMARY_COLS = (
    ("trial", "목표"), ("goal", "목적지"), ("result", "결과"), ("controller", "제어기"), ("plan_length_m", "계획 m"),
    ("plan_switches", "방향 전환"), ("plan_time_s", "계획 s"), ("time_s", "주행 s"), ("cte_rms_m", "옆 RMS m"),
    ("cte_max_m", "옆 최대 m"), ("heading_rms_deg", "방향 RMS 도"), ("clearance_min_m", "계획 차체 여유 m"),
    ("actual_clearance_min_m", "실제 차체 여유 m"), ("end_lateral_m", "끝 옆 오차 m"), ("end_along_m", "끝 앞뒤 오차 m"),
    ("end_heading_deg", "끝 방향 오차 도"),
)
KO = {"accepted": "받음", "queued": "줄 세움", "stopping": "멈추는 중", "planning": "계획 중", "planned": "계획 됨",
      "driving": "주행 시작", "arrived": "도착", "failed": "실패", "preempted": "다른 명령으로 바뀜", "cancelled": "취소"}


def parse_goal_arg(text: str) -> Dict:
    """--goals 의 한 항목: 목적지 이름 또는 x,y,도."""
    parts = str(text).split(",")
    if len(parts) == 3:
        try:
            return {"cmd": "queue", "pose": [float(p) for p in parts]}
        except ValueError:
            pass
    return {"cmd": "queue", "goal": str(text)}


class GoalSession:
    def __init__(self, cfg: Dict, nav: GoalNavigator, *, out_dir: Path, viewer, server=None, label: str = "Isaac Sim",
                 plots: bool = True, pid_rows: Optional[list] = None, header: str = "", log=print,
                 on_planned: Optional[Callable[[Dict, Dict], None]] = None,
                 on_finished: Optional[Callable[[Dict], None]] = None):
        self.cfg, self.nav, self.out_dir, self.viewer = cfg, nav, Path(out_dir), viewer
        self.servers = [s for s in (server if isinstance(server, (list, tuple)) else [server]) if s is not None]
        self.label, self.plots, self.log, self.header = label, plots, log, header
        self.pid_rows = pid_rows if pid_rows is not None else []
        self.on_planned, self.on_finished = on_planned, on_finished
        self.rows: List[Dict] = []
        self._pid_start = 0
        self._tags: Dict[str, str] = {}
        vw = cfg.get("viewer") or {}
        self.viewer_every_s = 1.0 / max(1e-3, float(vw.get("rate_hz", 20)))
        self._next_view = 0.0
        self.pallet_size = 1.36

    # ---- 명령 ----
    def queue_goals(self, goals: Sequence[str], t: float = 0.0) -> None:
        for g in goals or []:
            for item in str(g).split(";"):
                if item.strip():
                    self._reply(None, None, self.nav.submit(parse_goal_arg(item.strip()), None, t))

    def poll(self, t: float) -> None:
        for srv in self.servers:
            for conn, msg in srv.poll():
                self._reply(srv, conn, self.nav.submit(msg, conn, t))

    def tick(self, t: float) -> None:
        """상태를 따로 내는 곳 (ROS 2 state 토픽) 에 그 주기마다 지금 상태를 보냄."""
        for srv in self.servers:
            due = getattr(srv, "state_due", None)
            if due is not None and due(t):
                srv.publish_state(t, self.nav.status())

    def _reply(self, srv, conn, reply: Dict) -> None:
        if srv is not None and conn is not None:
            srv.send(conn, reply)
        if not reply.get("ok"):
            self.log(f"[goal_nav] 명령 거절: {reply.get('error')}")
        elif reply.get("cmd") in ("stop", "clear"):
            self.log(f"[goal_nav] {reply['cmd']}: 줄에서 뺀 목표 {reply.get('dropped') or '없음'}")

    # ---- 지도 창 ----
    def send_marks(self, destinations: Dict) -> None:
        items = []
        for d in destinations.values():
            items.append({"name": d.name, "kind": d.kind, "x": d.final[0], "y": d.final[1], "th": d.final[2],
                          "target": list(d.target_xy) if d.target_xy else None})
        self.viewer.send({"type": "marks", "items": items})

    def view(self, t: float, st, out) -> None:
        if t + 1e-9 < self._next_view:
            return
        self._next_view = t + self.viewer_every_s
        cmd = out.cmd if out.state == DRIVING and out.cmd is not None else SimpleNamespace(
            v_cmd=out.v_cmd, steer_cmd=out.steer_cmd, phase=out.state.upper(), segment=0, ctrl_cte=0.0, ctrl_heading_err=0.0,
            ctrl_xy=(st.x, st.y), target_xy=(st.x, st.y))
        self.viewer.state(t, st, cmd)

    # ---- 진행 상황 ----
    def handle_events(self, t: float) -> List[Dict]:
        evs = self.nav.drain_events()
        for ev in evs:
            self._handle(ev, t)
        return evs

    def _handle(self, ev: Dict, t: float) -> None:
        kind = ev["event"]
        prep = ev.get("_prep")
        if kind == "planned" and prep is not None:
            tag = prep["traj"].name
            self._tags[ev["id"]] = tag
            p = ev.get("plan") or {}
            self.log(f"[goal_nav] {ev['id']} {ev['goal']}: 계획 됨 {p.get('length_m', 0):.1f} m, 방향 전환 {p.get('switches', 0)}, "
                     f"노드 {p.get('expansions', 0)}, {p.get('time_s', 0):.2f} s, 차체 여유 {p.get('clearance_min_m', float('nan')) * 100:.0f} cm"
                     + (f", 먼저 곧게 {p['escape_m']:.1f} m 빼냄" if p.get("escape_m") else ""))
            self.viewer.trial(tag, prep, self.pallet_size, controller=controller_label(self.nav.controller))
            self._pid_start = len(self.pid_rows)
            if self.on_planned is not None:
                self.on_planned(ev, prep)
        elif kind in FINISH:
            self._finish(ev, prep)
        elif kind == "planning":
            s = ev.get("start") or [0, 0, 0]
            self.log(f"[goal_nav] {ev['id']} {ev['goal']}: 계획 중 (출발 {s[0]:.2f}, {s[1]:.2f}, {s[2]:.0f} 도)")
        elif kind not in ("driving",):
            self.log(f"[goal_nav] {ev['id']} {ev['goal']}: {KO.get(kind, kind)}" + (f" (앞에 {ev['ahead']} 개)" if ev.get("ahead") else ""))
        if self.servers:
            pub = public_event(ev)
            for srv in self.servers:
                srv.broadcast(pub)

    def _finish(self, ev: Dict, prep: Optional[Dict]) -> None:
        kind = ev["event"]
        pe = ev.get("pose_err") or {}
        msg = f"[goal_nav] {ev['id']} {ev['goal']}: {KO.get(kind, kind)}"
        if ev.get("reason"):
            msg += f" ({ev['reason']})"
        if ev.get("already"):
            msg += " (이미 그 자리)"
        log = ev.get("_log")
        if log is not None and prep is not None:
            tag = self._tags.get(ev["id"], prep["traj"].name)
            row = report_trial(self.out_dir, tag, prep, log, self.cfg, label=self.label,
                               pid_rows=list(self.pid_rows[self._pid_start:]), plots=self.plots, controller=self.nav.controller)
            dest = prep.get("destination")
            if dest is None or dest.kind != "pickup":
                row.pop("dock_fork_tip_gap_m", None)
            row.update({"goal": ev["goal"], "result": kind, "reason": ev.get("reason", ""), "id": ev["id"],
                        "end_lateral_m": pe.get("lateral_m"), "end_along_m": pe.get("along_m"),
                        "end_heading_deg": pe.get("heading_deg")})
            self.rows.append(row)
            self.write_summary()
            self.viewer.end(self.out_dir / f"{tag}_map.png", viewer_result(row))
            ev["result"] = {k: row.get(k) for k in ("completed", "time_s", "cte_rms_m", "cte_max_m", "heading_rms_deg",
                                                     "actual_clearance_min_m", "end_lateral_m", "end_along_m", "end_heading_deg")}
            msg += (f" 주행 {row.get('time_s', 0):.1f} s, 옆 RMS {row.get('cte_rms_m', float('nan')) * 100:.1f} cm "
                    f"최대 {row.get('cte_max_m', float('nan')) * 100:.1f} cm")
        if pe and "lateral_m" in pe:
            msg += f", 끝 자세 오차 옆 {pe['lateral_m'] * 100:+.1f} cm 앞뒤 {pe['along_m'] * 100:+.1f} cm 방향 {pe['heading_deg']:+.2f} 도"
        self.log(msg)
        if self.on_finished is not None:
            self.on_finished(ev)

    # ---- 결과 ----
    def write_summary(self) -> str:
        self.out_dir.mkdir(parents=True, exist_ok=True)
        (self.out_dir / "summary.json").write_text(json.dumps(self.rows, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
        lines = [self.header or "# Forklift C 목적지 명령 주행", "",
                 "| " + " | ".join(h for _, h in SUMMARY_COLS) + " |", "|" + "---|" * len(SUMMARY_COLS)]
        for r in self.rows:
            cells = []
            for k, _ in SUMMARY_COLS:
                v = r.get(k, "")
                cells.append(f"{v:.3f}" if isinstance(v, float) and math.isfinite(v) else ("" if v is None else str(v)))
            lines.append("| " + " | ".join(cells) + " |")
        text = "\n".join(lines) + "\n"
        (self.out_dir / "summary.md").write_text(text, encoding="utf-8")
        return text
