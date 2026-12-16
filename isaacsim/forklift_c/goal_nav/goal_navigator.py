"""명령으로 받은 목적지까지 계획 · 추종하는 상태 기계 (Isaac Sim 없이 import · 시험됨).

한 걸음마다 step(지게차 상태, 시각) 을 부르면 (P 속도 명령, 조향 명령) 을 돌려줍니다. 상태:
  idle      할 일 없음 (멈춰 있음)
  stopping  새 목표를 받았는데 아직 움직이는 중 -> 속도 0 으로 세움
  planning  지금 자세에서 목적지까지 Hybrid A* (threaded 면 따로 도는 스레드, 그동안 지게차는 멈춰 있음)
  driving   조향 제어기 (forklift_b/path_tracking 의 make_tracker) 로 따라감
명령: goto (지금 목표를 멈추고 바꿈, 줄은 그대로) · queue (줄 끝) · stop (목표와 줄을 모두 지움) · clear (줄만) · list · status.
진행 상황은 events 에 dict 로 쌓이고 (drain_events), 끝난 목표에는 추종 기록 (_log) 과 계획 (_prep) 이 붙습니다.

출발 자세가 계획 여유 (footprint.margin_m) 안쪽이면 (예: 팔레트 앞에 바짝 선 채 다음 명령) 곧게 뒤로 (안 되면 앞으로)
goal.escape_max_m 까지 빼낸 자리에서 계획하고, 그 곧은 구간을 경로 앞에 붙입니다.
"""
from __future__ import annotations

from collections import deque
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
import itertools
import math
import time
from typing import Deque, Dict, List, Optional

import numpy as np

from forklift_c.goal_nav import nav_config  # noqa: F401  (sys.path: isaacsim/scene)
from forklift_c.goal_nav.destinations import Destination, pose_destination
from forklift_nav import nav_task as nt
from forklift_nav.hybrid_astar import HybridAStar, PlannedPath
from forklift_nav.occupancy import Footprint, OccupancyGrid, footprint_clearance, footprint_free
from forklift_b.path_tracking.trackers import make_tracker
from forklift_b.path_tracking.tracking_eval import LOG_FIELDS
from forklift_b.path_tracking.vehicle_model import ForkliftGeometry, VehicleState, wrap_pi

IDLE, STOPPING, PLANNING, DRIVING = "idle", "stopping", "planning", "driving"


@dataclass
class GoalTask:
    id: str
    dest: Destination
    client: object = None
    t_submit: float = 0.0
    prep: Optional[Dict] = None
    tracker: object = None
    rows: List[tuple] = field(default_factory=list)
    phases: List[str] = field(default_factory=list)
    step_ms: List[float] = field(default_factory=list)
    t_drive: float = 0.0
    max_t: float = 0.0
    start: Optional[tuple] = None


@dataclass
class NavOutput:
    v_cmd: float
    steer_cmd: float
    state: str
    cmd: object = None          # TrackerCommand (driving 일 때)


def escape_start(grid: OccupancyGrid, fp: Footprint, start, *, max_m: float = 2.5, step_m: float = 0.1,
                 body_clear_m: float = 0.02):
    """출발 자세가 계획 여유 안쪽이면 곧게 (뒤 먼저) 빼서 계획기가 받는 자세 (x, y, th) 와 방향 (+1 앞 / -1 뒤). 없으면 None.

    계획기는 차체를 원 여러 개로 덮어 보므로 (footprint_free) 앞뒤 끝에서 실제보다 크게 봅니다 (Forklift C 는 포크 끝 앞
    약 0.7 m). 그래서 팔레트 앞 standoff 자리에 선 채로는 계획을 시작할 수 없고, 빼는 동안은 실제 사각형 둘레
    (footprint_clearance, 여유 0) 가 body_clear_m 보다 떨어져 있기만 하면 됩니다."""
    x, y, th = (float(v) for v in start)
    c, s = math.cos(th), math.sin(th)
    for k in range(1, int(round(max_m / step_m)) + 1):
        dist = k * step_m
        for d in (-1, 1):
            p = (x + d * dist * c, y + d * dist * s, th)
            if not footprint_free(grid, fp, p[0], p[1], p[2])[0]:
                continue
            n = max(2, int(math.ceil(dist / 0.05)) + 1)
            ts = np.linspace(0.0, dist, n)
            if np.all(footprint_clearance(grid, fp, x + d * ts * c, y + d * ts * s, np.full(n, th)) >= body_clear_m):
                return p, d
    return None


def prepend_escape(plan: PlannedPath, start, esc) -> PlannedPath:
    p, d = esc
    t = np.linspace(0.0, 1.0, 8)
    dense = np.stack([start[0] + t * (p[0] - start[0]), start[1] + t * (p[1] - start[1]),
                      np.full(t.size, start[2]), np.full(t.size, float(d))], axis=1)
    dense[0, 3] = 0.0
    rest = plan.dense[1:] if plan.dense.shape[0] > 1 else np.zeros((0, 4))
    return PlannedPath(True, plan.reason, poses=[tuple(start)] + list(plan.poses), dirs=[0, int(d)] + list(plan.dirs[1:]),
                       dense=np.vstack([dense, rest]), expansions=plan.expansions, time_s=plan.time_s, cost=plan.cost,
                       connected=plan.connected)


class GoalNavigator:
    def __init__(self, cfg: Dict, *, grid: OccupancyGrid, amr: OccupancyGrid, footprint: Footprint, geom: ForkliftGeometry,
                 destinations: Dict[str, Destination], controller: str = "mpc", dt: float = 1.0 / 60.0,
                 threaded: bool = True, log=print):
        self.cfg = cfg
        self.grid, self.amr, self.fp, self.geom = grid, amr, footprint, geom
        self.destinations = destinations
        self.controller = controller
        self.dt = float(dt)
        self.log = log
        self.planner_cfg = nt.planner_config(cfg, geom)
        self.planner = HybridAStar(grid, footprint, self.planner_cfg)
        g = cfg.get("goal") or {}
        self.arrived_tol_m = float(g.get("arrived_tol_m", 0.10))
        self.arrived_tol_rad = math.radians(float(g.get("arrived_tol_deg", 3.0)))
        self.escape_max_m = float(g.get("escape_max_m", 2.5))
        self.final_min_clear = float(g.get("final_min_clearance_m", 0.05))
        self.stop_speed = float((cfg.get("tracking") or {}).get("stop_speed_mps", 0.03))
        ev = cfg.get("evaluation") or {}
        self.timeout_factor = float(ev.get("timeout_factor", 3.0))
        self.timeout_extra = float(ev.get("timeout_extra_s", 30.0))
        self.path_step_m = float(g.get("event_path_step_m", 0.25))
        self.queue: Deque[GoalTask] = deque()
        self.active: Optional[GoalTask] = None
        self.state = IDLE
        self.events: List[Dict] = []
        self.hold_steer = 0.0
        self.last_state: Optional[VehicleState] = None
        self.count = 0
        self._ids = itertools.count(1)
        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="goal_plan") if threaded else None
        self._future = None
        self._gen = 0

    # ---------------- 명령 ----------------
    @property
    def idle(self) -> bool:
        return self.active is None and not self.queue

    def resolve(self, msg: Dict) -> Destination:
        if msg.get("pose") is not None:
            return pose_destination(msg["pose"], str(msg.get("name") or ""))
        name = str(msg.get("goal") or "")
        if name not in self.destinations:
            raise KeyError(f"모르는 목적지 {name!r}. 목적지: {', '.join(self.destinations)}")
        return self.destinations[name]

    def submit(self, msg: Dict, client=None, t: float = 0.0) -> Dict:
        """명령 하나를 받아 바로 돌려줄 답 (dict). 진행 상황은 events 로."""
        cmd = str(msg.get("cmd", "goto")).lower()
        if cmd in ("goto", "queue"):
            try:
                dest = self.resolve(msg)
            except (KeyError, ValueError, TypeError) as e:
                return {"ok": False, "cmd": cmd, "id": msg.get("id"), "error": str(e.args[0]) if e.args else str(e)}
            task = GoalTask(id=str(msg.get("id") or f"g{next(self._ids)}"), dest=dest, client=client, t_submit=float(t))
            if cmd == "goto":
                self._abort_active("preempted", t, by=task.id)
                self.queue.appendleft(task)
            else:
                self.queue.append(task)
            ahead = 0 if cmd == "goto" else len(self.queue) - 1 + (1 if self.active else 0)
            self._emit("accepted" if cmd == "goto" else "queued", task, t, ahead=ahead)
            return {"ok": True, "cmd": cmd, "id": task.id, "goal": dest.name, "ahead": ahead, "destination": dest.public()}
        if cmd == "cancel" and msg.get("id"):
            gid = str(msg["id"])
            for x in list(self.queue):
                if x.id == gid:
                    self.queue.remove(x)
                    self._emit("cancelled", x, t, reason="취소 요청")
                    return {"ok": True, "cmd": "cancel", "id": gid, "where": "queue"}
            if self.active is not None and self.active.id == gid:
                self._abort_active("cancelled", t, reason="취소 요청")
                return {"ok": True, "cmd": "cancel", "id": gid, "where": "active"}
            return {"ok": False, "cmd": "cancel", "id": gid, "error": f"없는 목표 id {gid!r} (이미 끝났거나 받은 적 없음)"}
        if cmd in ("stop", "cancel"):
            dropped = self._drop_queue(t, "stop")
            self._abort_active("cancelled", t, reason="stop")
            return {"ok": True, "cmd": "stop", "dropped": dropped}
        if cmd == "clear":
            return {"ok": True, "cmd": "clear", "dropped": self._drop_queue(t, "clear")}
        if cmd == "list":
            return {"ok": True, "cmd": "list", "destinations": [d.public() for d in self.destinations.values()]}
        if cmd == "status":
            return dict(self.status(), ok=True, cmd="status")
        if cmd == "help":
            return {"ok": True, "cmd": "help",
                    "text": "goto <이름> | queue <이름> | pose x y 도 | cancel <id> | stop | clear | list | status"}
        return {"ok": False, "cmd": cmd, "error": f"모르는 명령 {cmd!r}"}

    def _drop_queue(self, t: float, why: str) -> List[str]:
        """줄을 비우고 뺀 목표마다 cancelled 를 알림 (명령을 보낸 쪽이 끝을 알 수 있게)."""
        dropped = list(self.queue)
        self.queue.clear()
        for x in dropped:
            self._emit("cancelled", x, t, reason=f"{why} 로 줄에서 뺌")
        return [x.id for x in dropped]

    def status(self) -> Dict:
        st = self.last_state
        out = {"state": self.state, "queue": [{"id": x.id, "goal": x.dest.name} for x in self.queue],
               "active": None if self.active is None else {"id": self.active.id, "goal": self.active.dest.name}}
        if st is not None:
            out["pose"] = [round(st.x, 3), round(st.y, 3), round(math.degrees(st.heading), 1)]
            out["speed_mps"] = round(st.v, 3)
            out["steer_rad"] = round(st.steer, 4)
        if self.active is not None and self.active.tracker is not None and self.active.rows:
            traj = self.active.prep["traj"]
            row = self.active.rows[-1]
            seg = int(row[9])
            out["segment"] = f"{seg + 1}/{len(traj.segment_ranges)}"
            lo, hi = traj.segment_ranges[min(max(seg, 0), len(traj.segment_ranges) - 1)]
            i = lo + int(np.argmin(np.hypot(traj.x[lo:hi + 1] - row[1], traj.y[lo:hi + 1] - row[2])))
            out["remaining_m"] = round(float(traj.length - traj.s[i]), 2)
            out["length_m"] = round(float(traj.length), 2)
        return out

    def drain_events(self) -> List[Dict]:
        ev, self.events = self.events, []
        return ev

    def close(self) -> None:
        if self._pool is not None:
            self._pool.shutdown(wait=False, cancel_futures=True)

    # ---------------- 한 걸음 ----------------
    def step(self, st: VehicleState, t: float) -> NavOutput:
        self.last_state = st
        if self.active is None and self.queue:
            self._activate(self.queue.popleft(), st, t)
        if self.state == STOPPING:
            if abs(st.v) > self.stop_speed:
                return NavOutput(0.0, self.hold_steer, STOPPING)
            self._start_planning(st, t)
        if self.state == PLANNING:
            res = self._poll_plan()
            if res is None:
                return NavOutput(0.0, self.hold_steer, PLANNING)
            self._on_planned(res, st, t)
        if self.state == DRIVING:
            return self._drive(st, t)
        return NavOutput(0.0, self.hold_steer, self.state)

    def _activate(self, task: GoalTask, st: VehicleState, t: float) -> None:
        self.active = task
        task.start = (st.x, st.y, st.heading)
        if abs(st.v) > self.stop_speed:
            self.state = STOPPING
            self._emit("stopping", task, t)
        else:
            self._start_planning(st, t)

    def _start_planning(self, st: VehicleState, t: float) -> None:
        task = self.active
        task.start = (st.x, st.y, st.heading)
        self.state = PLANNING
        self._gen += 1
        self.count += 1
        name = f"goal_{self.count:02d}_{task.dest.name}"
        self._emit("planning", task, t, start=_deg(task.start))
        if self._pool is not None:
            self._future = (self._gen, task.id, self._pool.submit(self.plan_to, task.start, task.dest, name))
        else:
            self._future = (self._gen, task.id, _Done(self.plan_to(task.start, task.dest, name)))

    def _poll_plan(self) -> Optional[Dict]:
        if self._future is None:
            return None
        gen, tid, fut = self._future
        if not fut.done():
            return None
        self._future = None
        try:
            res = fut.result()
        except Exception as e:  # noqa: BLE001  계획기 안의 예외도 목표 실패로 알림
            res = {"ok": False, "reason": f"계획 중 오류: {type(e).__name__}: {e}"}
        if gen != self._gen or self.active is None or self.active.id != tid:
            return None
        return res

    def _on_planned(self, res: Dict, st: VehicleState, t: float) -> None:
        task = self.active
        if not res.get("ok"):
            self._emit("failed", task, t, reason=res.get("reason", ""), plan=res.get("plan_info"))
            self._clear_active()
            return
        if res.get("already"):
            self._emit("arrived", task, t, already=True, pose_err=res.get("pose_err"))
            self._clear_active()
            return
        prep = res["prep"]
        task.prep = prep
        task.tracker = make_tracker(self.controller, prep["traj"], self.geom, self.cfg)
        task.t_drive = float(t)
        task.max_t = self.timeout_factor * prep["traj"].nominal_duration_s() + self.timeout_extra
        self.state = DRIVING
        self._emit("planned", task, t, plan=res.get("plan_info"), path=path_points(prep["traj"], self.path_step_m), _prep=prep)
        self._emit("driving", task, t, timeout_s=round(task.max_t, 1))

    def _drive(self, st: VehicleState, t: float) -> NavOutput:
        task = self.active
        c0 = time.perf_counter()
        cmd = task.tracker.step(st, self.dt)
        task.step_ms.append((time.perf_counter() - c0) * 1e3)
        task.rows.append((t - task.t_drive, st.x, st.y, st.heading, st.v, st.steer, cmd.v_cmd, cmd.steer_cmd, cmd.steer_raw,
                          cmd.segment, cmd.ctrl_xy[0], cmd.ctrl_xy[1], cmd.target_xy[0], cmd.target_xy[1]))
        task.phases.append(cmd.phase)
        if cmd.done:
            self._finish("arrived", t, completed=True)
            return NavOutput(0.0, self.hold_steer, self.state, cmd)
        if t - task.t_drive > task.max_t:
            self._finish("failed", t, completed=False, reason=f"시간 초과 ({task.max_t:.0f} s)")
            return NavOutput(0.0, self.hold_steer, self.state, cmd)
        self.hold_steer = float(cmd.steer_cmd)
        return NavOutput(float(cmd.v_cmd), float(cmd.steer_cmd), DRIVING, cmd)

    # ---------------- 끝내기 ----------------
    def _log(self, task: GoalTask, completed: bool) -> Optional[Dict]:
        if not task.rows:
            return None
        arr = np.array(task.rows, dtype=float)
        log = {f: arr[:, i] for i, f in enumerate(LOG_FIELDS)}
        log["segment"] = log["segment"].astype(int)
        log["phase"] = np.array(task.phases)
        log["completed"] = bool(completed)
        log["dt"] = self.dt
        log["step_ms"] = np.array(task.step_ms)
        return log

    def _finish(self, kind: str, t: float, *, completed: bool, reason: str = "", **extra) -> None:
        task = self.active
        st = self.last_state
        info = {}
        if st is not None:
            fx, fy, fth = task.dest.final
            c, s = math.cos(fth), math.sin(fth)
            ex, ey = st.x - fx, st.y - fy
            info = {"pose_err": {"along_m": round(ex * c + ey * s, 4), "lateral_m": round(-ex * s + ey * c, 4),
                                 "heading_deg": round(math.degrees(wrap_pi(st.heading - fth)), 3)}}
        self._emit(kind, task, t, reason=reason, drive_s=round(t - task.t_drive, 2), _log=self._log(task, completed),
                   _prep=task.prep, **info, **extra)
        self._clear_active()

    def _abort_active(self, kind: str, t: float, **extra) -> None:
        if self.active is None:
            return
        if self.state == DRIVING:
            self._finish(kind, t, completed=False, **extra)
        else:
            self._emit(kind, self.active, t, **extra)
            self._clear_active()

    def _clear_active(self) -> None:
        self.active = None
        self.state = IDLE
        self._future = None
        self._gen += 1

    def _emit(self, kind: str, task: GoalTask, t: float, **extra) -> None:
        ev = {"event": kind, "id": task.id, "goal": task.dest.name, "kind": task.dest.kind, "t": round(float(t), 2)}
        ev.update(extra)
        self.events.append(ev)

    # ---------------- 계획 (스레드에서 돎) ----------------
    def plan_to(self, start, dest: Destination, name: str) -> Dict:
        grid, fp = self.grid, self.fp
        fx, fy, fth = dest.final
        d_pos = math.hypot(start[0] - fx, start[1] - fy)
        d_th = abs(wrap_pi(start[2] - fth))
        if d_pos <= self.arrived_tol_m and d_th <= self.arrived_tol_rad:
            return {"ok": True, "already": True, "pose_err": {"dist_m": round(d_pos, 4), "heading_deg": round(math.degrees(d_th), 3)}}
        # 마지막 자세는 실제 사각형으로 봄 (원 덮개는 pickup 의 standoff 0.30 m 를 넘어 팔레트에 닿은 것으로 봄)
        final_clear = float(footprint_clearance(grid, fp, fx, fy, fth)[0])
        if final_clear < self.final_min_clear:
            return {"ok": False, "reason": f"목적지 자세에서 차체 둘레 여유 {final_clear:.2f} m < {self.final_min_clear:.2f} m"}
        goal = dest.approach if dest.approach is not None else dest.final
        esc = None
        if not footprint_free(grid, fp, start[0], start[1], start[2])[0]:
            esc = escape_start(grid, fp, start, max_m=self.escape_max_m)
            if esc is None:
                return {"ok": False, "reason": f"출발 자세에서 차체가 장애물에 닿고 곧게 {self.escape_max_m:.1f} m 안에서 빠져나갈 수 없음"}
        p0 = esc[0] if esc else tuple(start)
        plan = self.planner.plan(p0, goal, self.planner.heuristic_for(goal))
        info = {"found": bool(plan.found), "expansions": plan.expansions, "time_s": round(plan.time_s, 3)}
        if not plan.found:
            return {"ok": False, "reason": plan.reason, "plan_info": info}
        if esc:
            plan = prepend_escape(plan, start, esc)
        if dest.approach is None and len(plan.poses) < 2:
            return {"ok": True, "already": True, "pose_err": {"dist_m": round(d_pos, 4), "heading_deg": round(math.degrees(d_th), 3)}}
        dock = None
        if dest.approach is not None:
            dock = {"key": dest.name, "pre_dock": dest.final, "approach": dest.approach, "heading": fth,
                    "pallet_xy": dest.target_xy, "engaged": None}
        traj, marks, clr, continuity = self._trajectory(plan, dock, name)
        if float(clr.min()) < 0.01:
            i_bad = int(np.argmin(clr))
            return {"ok": False, "reason": f"궤적의 차체가 장애물에 닿음 (({traj.x[i_bad]:.2f}, {traj.y[i_bad]:.2f}) 에서 "
                                           f"{clr.min():.2f} m, 곧은 진입 구간이면 목적지 앞을 비우거나 run_in_m 을 줄이세요)",
                    "plan_info": info}
        info.update(length_m=round(plan.length_m, 2), switches=plan.n_switches, connected=bool(plan.connected),
                    escape_m=round(math.hypot(p0[0] - start[0], p0[1] - start[1]), 2) if esc else 0.0,
                    clearance_min_m=round(float(clr.min()), 3), continuity=continuity,
                    nominal_s=round(traj.nominal_duration_s(), 1))
        prep = {"geom": self.geom, "footprint": fp, "amr": self.amr, "grid": grid, "added": {}, "dock": dock,
                "goal": tuple(goal), "start": tuple(start), "plan": plan, "planner": self.planner_cfg, "traj": traj,
                "marks": marks, "clearance_min_m": float(clr.min()), "clearance": clr, "continuity": continuity,
                "insert": False, "destination": dest}
        return {"ok": True, "prep": prep, "plan_info": info}

    def _trajectory(self, plan: PlannedPath, dock: Optional[Dict], name: str):
        """forklift_nav.nav_task.prepare 와 같은 순서: 궤적 -> 차체 여유 -> g2 면 여유가 모자랄 때 g1 로 되돌림."""
        cfg, grid, fp = self.cfg, self.grid, self.fp
        traj, marks = nt.trajectory_from_plan(plan, dock, cfg, insert=False, name=name)
        clr = nt.trajectory_clearance(traj, grid, fp, upto=marks["i_pre_dock"])
        pg = cfg.get("path_gen") or {}
        continuity = str(pg.get("continuity", "g1"))
        if continuity == "g2":
            cfg_g1 = dict(cfg, path_gen=dict(pg, continuity="g1"))
            traj1, marks1 = nt.trajectory_from_plan(plan, dock, cfg_g1, insert=False, name=name)
            clr1 = nt.trajectory_clearance(traj1, grid, fp, upto=marks1["i_pre_dock"])
            need = min(float(pg.get("g2_min_clearance_m", 0.10)), float(clr1.min()))
            if float(clr.min()) < need - 1e-6:
                self.log(f"[goal_nav] g2 궤적의 차체 여유 {clr.min():.3f} m < {need:.3f} m 라 g1 로 되돌림")
                traj, marks, clr, continuity = traj1, marks1, clr1, "g1"
        return traj, marks, clr, continuity


class _Done:
    """스레드 없이 돌 때 Future 대신."""

    def __init__(self, value):
        self.value = value

    def done(self) -> bool:
        return True

    def result(self):
        return self.value


def _deg(p) -> List[float]:
    return [round(float(p[0]), 3), round(float(p[1]), 3), round(math.degrees(float(p[2])), 1)]


def path_points(traj, step_m: float = 0.25) -> List[List[float]]:
    """planned 이벤트에 붙일 경로: step_m 간격의 [x, y, 지게차 방향 도, 진행 방향 +1 / -1] (구간 끝은 늘 넣음)."""
    keep, next_s = [], -1.0
    ends = {int(b) for _, b in traj.segment_ranges}
    for i in range(traj.n):
        if traj.s[i] >= next_s or i in ends:
            keep.append(i)
            next_s = traj.s[i] + max(step_m, 1e-3)
    return [[round(float(traj.x[i]), 3), round(float(traj.y[i]), 3), round(math.degrees(float(traj.heading[i])), 2),
             int(traj.direction[i])] for i in keep]


def public_event(ev: Dict) -> Dict:
    """밖으로 보낼 때 _ 로 시작하는 내부 값 (_log · _prep) 을 뺌."""
    return {k: v for k, v in ev.items() if not k.startswith("_")}
