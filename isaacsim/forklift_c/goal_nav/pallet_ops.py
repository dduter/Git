"""Forklift C 팔레트 작업: 목적지 주행 (GoalNavigator) 위에 포크 넣기 · 들기 · 내리기 · 빼기를 얹은 임무 (Isaac Sim 없이 import · 시험됨).

임무 하나는 단계 (Step) 의 목록이고 MissionRunner 가 한 걸음마다 (P 속도 명령, 조향 명령, 리프트 목표) 를 돌려줍니다.
  goto   목적지까지 Hybrid A* + 조향 제어기 (빈 차 / 짐 실은 차 GoalNavigator 중 하나: 짐을 실으면 차체 외곽이 팔레트만큼 앞으로 김)
  creep  곧게 앞뒤로 (포크를 팔레트 밑에 넣기 · 내려놓은 팔레트에서 빼기). 방향 · 옆 오차만 바로잡음
  lift   리프트를 목표 높이로 (lift_rate_mps 로 목표를 옮김)
  emit   임무를 부른 쪽에 알림 (팔레트를 들었음 · 내려놓았음 등). 한 걸음에 하나만 처리 (부른 쪽이 격자를 고칠 틈)
임무가 끝나면 MISSION_DONE, 실패하면 MISSION_FAILED 를 알립니다.

팔레트를 물리 접촉으로 들지 않습니다: 부른 쪽 (scene/conveyor_diverter/forklift_cell.py) 이 들었다는 알림을 받으면 팔레트를
키네마틱으로 바꾸고 포크를 따라 옮깁니다 (높이 = 바닥 + max(0, 리프트 - lift_contact_m)).

Forklift C 포크 (forklift_c.usd, 리프트 0): 포크 판 z 0.104 ~ 0.140 m, x 0.80 ~ 1.867 m (몸체), 캐리지 앞면 x 0.821 m.
4 방향 팔레트 (forklift_cell 설정): 포크 입구 0.03 ~ 0.25 m, 밑판 아래 0.28 m. 그래서 리프트 0 에서 포크가 입구에 들어가고,
리프트 0.14 m 에서 포크 윗면이 밑판에 닿습니다. 팔레트 가운데는 캐리지 앞 팔레트 반 폭 + 여유 (hold_x_m) 에 둡니다
(드럼이 캐리지에 닿지 않게: 포크 가운데 1.32 m 보다 0.23 m 앞).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from forklift_c.goal_nav import nav_config  # noqa: F401  (sys.path: isaacsim/scene)
from forklift_c.goal_nav.destinations import Destination, build_destination
from forklift_c.goal_nav.goal_navigator import DRIVING, PLANNING, GoalNavigator, escape_start
from forklift_nav.occupancy import Footprint, OccupancyGrid, footprint_clearance, footprint_free
from forklift_b.path_tracking.vehicle_model import VehicleState, wrap_pi

GOTO, CREEP, LIFT, EMIT = "goto", "creep", "lift", "emit"
ESCAPE_STEER_FRACS = (1.0, -1.0, 0.6, -0.6, 0.3, -0.3)
DONE, FAILED = "MISSION_DONE", "MISSION_FAILED"


@dataclass(frozen=True)
class ForkHandling:
    hold_x_m: float = 1.55             # 실은 팔레트 가운데가 USD 원점 (몸체 x 0) 앞 이만큼 (캐리지 0.821 + 반 폭 0.68 + 0.05)
    lift_contact_m: float = 0.14       # 포크 윗면이 팔레트 밑판에 닿는 리프트 높이
    carry_lift_m: float = 0.30         # 싣고 다닐 리프트 높이 (팔레트 밑면이 바닥 위 0.16 m)
    lift_rate_mps: float = 0.15
    lift_tol_m: float = 0.015
    lift_timeout_s: float = 10.0
    creep_speed_mps: float = 0.20
    creep_accel_mps2: float = 0.25
    creep_tol_m: float = 0.02
    creep_timeout_s: float = 25.0
    retreat_extra_m: float = 0.30      # 내린 뒤 포크 끝이 팔레트 앞면에서 이만큼 빠지게
    fork_tip_x_m: float = 1.867        # 포크 끝 (몸체 x)
    k_heading: float = 1.5             # creep 조향: 방향 오차 (rad) -> 조향 (rad)
    k_lateral: float = 0.8             # creep 조향: 옆 오차 (m) -> 원하는 방향 오차 (rad)
    stop_speed_mps: float = 0.03
    escape_max_m: float = 4.0          # 곧게 빠져나갈 수 없을 때 조향한 원호로 갈 수 있는 거리
    escape_extra_m: float = 0.10       # 원판 덮개가 빈 자세보다 이만큼 더 감

    def retreat_m(self, pallet_size_m: float) -> float:
        """내려놓은 뒤 뒤로 뺄 거리: 포크 끝 - 팔레트 앞면 + 여유."""
        return self.fork_tip_x_m - (self.hold_x_m - 0.5 * pallet_size_m) + self.retreat_extra_m


def handling_from_config(section: Optional[Dict]) -> ForkHandling:
    base = ForkHandling()
    sec = section or {}
    return ForkHandling(**{k: float(sec[k]) for k in base.__dataclass_fields__ if k in sec})


def arc_escape(grid: OccupancyGrid, fp: Footprint, start, wheelbase_m: float, steer_max_rad: float, *, max_m: float = 4.0,
               step_m: float = 0.05, body_clear_m: float = 0.02) -> Optional[Tuple[float, int, float, Tuple[float, float, float]]]:
    """출발 자세가 계획기의 원판 덮개 안쪽이고 곧게도 빠져나갈 수 없을 때 (좁은 자리에 내려놓고 포크를 뺀 뒤 등):
    조향을 고정한 원호 (앞 · 뒤, 조향 ESCAPE_STEER_FRACS) 중 원판 덮개가 비는 가장 짧은 것 -> (거리, 방향 +1/-1, 조향, 끝 자세).
    원호를 가는 동안 실제 차체 사각형 (여유 0) 은 body_clear_m 떨어져 있어야 합니다. 없으면 None."""
    x0, y0, th0 = (float(v) for v in start)
    n = max(1, int(round(max_m / step_m)))
    best = None
    for d in (-1, 1):                                      # 뒤 먼저 (포크 쪽은 팔레트)
        for frac in ESCAPE_STEER_FRACS:
            delta = frac * float(steer_max_rad)
            k = math.tan(delta) / float(wheelbase_m)
            s = d * step_m * np.arange(1, n + 1)
            th = th0 + k * s
            if abs(k) < 1e-9:
                xs, ys = x0 + s * math.cos(th0), y0 + s * math.sin(th0)
            else:
                xs, ys = x0 + (np.sin(th) - math.sin(th0)) / k, y0 - (np.cos(th) - math.cos(th0)) / k
            clr = footprint_clearance(grid, fp, xs, ys, th)
            hit = np.nonzero(clr < body_clear_m)[0]
            last = int(hit[0]) if hit.size else n
            if last == 0:
                continue
            free = np.nonzero(footprint_free(grid, fp, xs[:last], ys[:last], th[:last]))[0]
            if not free.size:
                continue
            i = int(free[0])
            dist = (i + 1) * step_m
            if best is None or dist < best[0] - 1e-9:
                best = (dist, d, delta, (float(xs[i]), float(ys[i]), float(th[i])))
    return best


def loaded_footprint(fp: Footprint, handling: ForkHandling, ref_ahead_m: float, pallet_size_m: float) -> Footprint:
    """팔레트를 실은 차체 외곽 (P 기준): 앞은 팔레트 끝까지, 반 폭은 차체와 팔레트 중 큰 쪽."""
    half = 0.5 * float(pallet_size_m)
    front = max(fp.front_m, handling.hold_x_m + half - ref_ahead_m)
    return replace(fp, front_m=front, half_width_m=max(fp.half_width_m, half))


def pickup_destination(name: str, xy, fork, cfg: Dict, zones: Dict, front_m: float, **extra) -> Destination:
    """팔레트 가운데 xy 를 향해 포크를 fork 방향으로, 포크 끝이 팔레트 앞면에서 dock.standoff_m 떨어진 자리."""
    spec = dict(kind="pickup", at=[float(xy[0]), float(xy[1])], fork=fork, **extra)
    return build_destination(name, spec, zones, cfg, fork_ahead_m=0.0, front_m=front_m)


def drop_destination(name: str, xy, fork, cfg: Dict, zones: Dict, handling: ForkHandling, ref_ahead_m: float,
                     **extra) -> Destination:
    """실은 팔레트 가운데가 xy 위에 오는 자리 (포크 가운데가 아니라 hold_x_m 기준)."""
    spec = dict(kind="drop", at=[float(xy[0]), float(xy[1])], fork=fork, **extra)
    return build_destination(name, spec, zones, cfg, fork_ahead_m=handling.hold_x_m - ref_ahead_m, front_m=0.0)


@dataclass
class Step:
    kind: str
    dest: Optional[Destination] = None
    loaded: bool = False
    distance: Optional[float] = None          # creep: + 앞 / - 뒤 (m). None 이면 target_xy 의 팔레트를 hold_x_m 에 맞춤
    target_xy: Optional[Tuple[float, float]] = None
    height: float = 0.0                       # lift
    event: str = ""
    payload: Dict = field(default_factory=dict)
    label: str = ""


def exchange_steps(pickup: Destination, drop: Destination, home: Destination, handling: ForkHandling, pallet_size_m: float,
                   *, pick_event: str, drop_event: str, pick_payload=None, drop_payload=None,
                   exit_m: float = 0.0) -> List[Step]:
    """팔레트 하나를 pickup 에서 들어 drop 에 내려놓고 home 으로.

    exit_m > 0 이면 든 뒤 들어온 방향 그대로 exit_m 만큼 곧게 후진한 다음 drop 으로 계획합니다
    (펜스 · 라이트 커튼 안의 적재 자리에서 조향하며 빠져나오다 차체 모서리가 기둥에 닿지 않게)."""
    steps = [
        Step(GOTO, dest=pickup, label=f"{pickup.name} 로"),
        Step(CREEP, target_xy=pickup.target_xy, label="포크 넣기"),
        Step(EMIT, event=pick_event, payload=dict(pick_payload or {})),
        Step(LIFT, height=handling.carry_lift_m, label="들기"),
    ]
    if exit_m > 0.0:
        steps.append(Step(CREEP, distance=-float(exit_m), loaded=True, label="적재 자리에서 곧게 후진"))
    return steps + [
        Step(GOTO, dest=drop, loaded=True, label=f"{drop.name} 로"),
        Step(LIFT, height=0.0, label="내리기"),
        Step(EMIT, event=drop_event, payload=dict(drop_payload or {}, drop_xy=list(drop.target_xy))),
        Step(CREEP, distance=-handling.retreat_m(pallet_size_m), label="포크 빼기"),
        Step(GOTO, dest=home, label=f"{home.name} 로"),
    ]


@dataclass
class RunnerOut:
    v_cmd: float
    steer_cmd: float
    lift_target: float
    phase: str


class MissionRunner:
    """임무를 차례로 돌림. navs = {False: 빈 차 GoalNavigator, True: 짐 실은 차 GoalNavigator}."""

    def __init__(self, navs: Dict[bool, GoalNavigator], handling: ForkHandling, ref_ahead_m: float, steer_limit_rad: float,
                 log=print):
        self.navs, self.h, self.ref_ahead, self.steer_limit = navs, handling, float(ref_ahead_m), float(steer_limit_rad)
        self.log = log
        self.missions: List[Tuple[str, List[Step], Dict]] = []
        self.name: Optional[str] = None
        self.info: Dict = {}
        self.steps: List[Step] = []
        self.k = 0
        self.lift_cmd = 0.0
        self.hold_steer = 0.0
        self.events: List[Dict] = []
        self.completed: List[str] = []
        self.failed: List[Dict] = []
        self._submitted = False
        self._goal_id: Optional[str] = None
        self._replans = 0
        self._escape: Optional[Dict] = None
        self._creep: Optional[Dict] = None
        self._since: Optional[float] = None
        self._seq = 0

    # ---------------- 임무 ----------------
    def add(self, name: str, steps: Sequence[Step], **info) -> None:
        self.missions.append((str(name), list(steps), dict(info)))

    @property
    def busy(self) -> bool:
        return self.name is not None or bool(self.missions)

    @property
    def planning(self) -> bool:
        return any(nav.state == PLANNING for nav in self.navs.values())

    @property
    def current(self) -> Optional[Step]:
        return self.steps[self.k] if self.name is not None and self.k < len(self.steps) else None

    def pop_events(self) -> List[Dict]:
        ev, self.events = self.events, []
        return ev

    def status(self) -> Dict:
        step = self.current
        return dict(mission=self.name, step=None if step is None else f"{self.k + 1}/{len(self.steps)} {step.kind} {step.label}".strip(),
                    queued=[m[0] for m in self.missions], lift_cmd=round(self.lift_cmd, 3), completed=len(self.completed),
                    failed=len(self.failed))

    def _emit(self, event: str, t: float, **payload) -> None:
        self.events.append(dict(payload, event=event, mission=self.name, t=round(float(t), 3), **self.info))

    def _next(self, t: float) -> None:
        self.k += 1
        self._replans = 0
        self._submitted, self._creep, self._since, self._escape = False, None, None, None
        if self.k >= len(self.steps):
            self.completed.append(self.name)
            self._emit(DONE, t)
            self.name, self.steps, self.info = None, [], {}

    def _fail(self, t: float, reason: str) -> None:
        step = self.current
        self.failed.append(dict(mission=self.name, step=None if step is None else step.label or step.kind, reason=reason, t=round(t, 2)))
        self._emit(FAILED, t, reason=reason, step=None if step is None else step.label or step.kind)
        for nav in self.navs.values():
            nav.submit({"cmd": "stop"}, None, t)
            nav.drain_events()
        self.name, self.steps, self.info = None, [], {}
        self._submitted, self._creep, self._since, self._escape = False, None, None, None

    def abort(self, t: float, reason: str) -> None:
        if self.name is not None:
            self._fail(t, reason)
        self.missions.clear()

    # ---------------- 한 걸음 ----------------
    def step(self, st: VehicleState, t: float, lift_q: float, dt: float, *, hold: bool = False) -> RunnerOut:
        if self.name is None and self.missions:
            self.name, self.steps, self.info = self.missions.pop(0)
            self.k, self._submitted, self._creep, self._since = 0, False, None, None
            self._seq += 1
        step = self.current
        if step is None:
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "idle")
        # 다음 임무가 이미 대기 중이면 자동문 복귀 통과까지 마친 뒤 home 복귀 단계만 생략하고 바로 다음 임무로 전환합니다.
        if step.kind == GOTO and step.dest is not None and step.dest.name == "home" and self.missions:
            if self._submitted:
                nav = self.navs[step.loaded]
                nav.submit({"cmd": "stop"}, None, t)
                nav.drain_events()
            self.log(f"[forklift_c] {self.name}: 다음 임무 대기 중 -> home 복귀 생략")
            self._next(t)
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "skip_home")
        if self._since is None:
            self._since = float(t)
        if step.kind == EMIT:
            self._emit(step.event, t, **step.payload)
            self._next(t)
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "emit")
        if step.kind == LIFT:
            return self._lift(step, t, lift_q, dt)
        if hold:                                   # 비상 정지 · 문 앞 대기: 세움 (주행 중이면 시간 초과를 그만큼 늦춤)
            self._since += dt
            if step.kind == GOTO:
                nav = self.navs[step.loaded]
                if nav.state == DRIVING and nav.active is not None:
                    nav.active.t_drive += dt
                return RunnerOut(0.0, nav.hold_steer, self.lift_cmd, "hold")
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "hold")
        if step.kind == GOTO:
            return self._goto(step, st, t)
        if step.kind == CREEP:
            return self._creep_step(step, st, t)
        self._fail(t, f"모르는 단계 {step.kind!r}")
        return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "failed")

    def _goto(self, step: Step, st: VehicleState, t: float) -> RunnerOut:
        nav = self.navs[step.loaded]
        if not self._submitted and self._escape is None:
            self._escape = self._plan_escape(nav, st, step) or {"done": True}
        if self._escape is not None and not self._escape.get("done"):
            return self._escape_step(st, t, step)
        if not self._submitted:
            nav.destinations[step.dest.name] = step.dest
            self._goal_id = f"{self.name}-{self._seq}-{self.k}-{self._replans}"
            reply = nav.submit({"cmd": "goto", "goal": step.dest.name, "id": self._goal_id}, None, t)
            if not reply.get("ok"):
                self._fail(t, f"목적지 명령 거절: {reply.get('error')}")
                return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "failed")
            self._submitted = True
        out = nav.step(st, t)
        for ev in nav.drain_events():
            if ev.get("id") != self._goal_id:                 # 다시 계획하며 버린 목표의 알림
                continue
            kind = ev["event"]
            if kind == "planned":
                p = ev.get("plan") or {}
                self.log(f"[forklift_c] {self.name}: {step.dest.name} 계획 {p.get('length_m', 0):.1f} m, 방향 전환 "
                         f"{p.get('switches', 0)}, {p.get('time_s', 0):.2f} s")
            elif kind == "arrived":
                err = ev.get("pose_err") or {}
                self.log(f"[forklift_c] {self.name}: {step.dest.name} 도착 (옆 {err.get('lateral_m', 0):+.3f} m, 앞뒤 "
                         f"{err.get('along_m', 0):+.3f} m, 방향 {err.get('heading_deg', 0):+.1f} 도)")
                self.hold_steer = float(out.steer_cmd)
                self._next(t)
                return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "arrived")
            elif kind in ("failed", "cancelled", "preempted"):
                self._fail(t, f"{step.dest.name}: {ev.get('reason') or kind}")
                return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "failed")
        self.hold_steer = float(out.steer_cmd)
        return RunnerOut(float(out.v_cmd), float(out.steer_cmd), self.lift_cmd, out.state)

    def replan(self, t: float) -> bool:
        """지금 목적지로 다시 계획 (격자가 바뀐 뒤: 길을 막은 로봇 등). 목적지 주행 중일 때만 True."""
        step = self.current
        if step is None or step.kind != GOTO or not self._submitted:
            return False
        nav = self.navs[step.loaded]
        nav.submit({"cmd": "stop"}, None, t)
        nav.drain_events()
        self._replans += 1
        self._submitted, self._escape = False, None
        self.log(f"[forklift_c] {self.name}: {step.dest.name} 로 다시 계획 ({self._replans} 번째)")
        return True

    def path_ahead(self, st: VehicleState, ahead_m: float = 6.0) -> Optional[np.ndarray]:
        """주행 중인 궤적에서 지금 자리부터 ahead_m 앞까지의 기준점 P 좌표 (N, 2). 주행 중이 아니면 None."""
        step = self.current
        if step is None or step.kind != GOTO:
            return None
        nav = self.navs[step.loaded]
        if nav.state != DRIVING or nav.active is None or nav.active.prep is None:
            return None
        traj = nav.active.prep["traj"]
        d = np.hypot(traj.x - st.x, traj.y - st.y)
        i = int(np.argmin(d))
        j = int(np.searchsorted(traj.s, traj.s[i] + float(ahead_m)))
        return np.stack([traj.x[i:j + 1], traj.y[i:j + 1]], axis=1)

    def _plan_escape(self, nav: GoalNavigator, st: VehicleState, step: Step) -> Optional[Dict]:
        """원판 덮개가 닿고 곧게도 빠져나갈 수 없으면 조향한 원호로 빠져나갈 계획 (계획기가 받는 자세까지)."""
        start = (st.x, st.y, st.heading)
        if footprint_free(nav.grid, nav.fp, *start)[0] or escape_start(nav.grid, nav.fp, start, max_m=nav.escape_max_m) is not None:
            return None
        res = arc_escape(nav.grid, nav.fp, start, nav.geom.wheelbase_m, self.steer_limit, max_m=self.h.escape_max_m)
        if res is None:
            return None                                       # 그대로 계획 (계획기가 실패를 알림)
        dist, d, delta, end = res
        self.log(f"[forklift_c] {self.name}: {step.dest.name} 로 가기 전 원호로 빠져나감 ({'뒤' if d < 0 else '앞'} "
                 f"{dist:.2f} m, 조향 {math.degrees(delta):+.0f} 도)")
        return dict(dist=dist + self.h.escape_extra_m, sign=float(d), delta=float(delta), travelled=0.0, last=(st.x, st.y),
                    moving=False, t0=None)

    def _escape_step(self, st: VehicleState, t: float, step: Step) -> RunnerOut:
        e, h = self._escape, self.h
        if e["t0"] is None:
            e["t0"] = float(t)
        self.hold_steer = e["delta"]
        if not e["moving"]:                                   # 조향을 먼저 맞춤
            if abs(st.steer - e["delta"]) <= 0.05 or t - e["t0"] > 3.0:
                e["moving"], e["last"] = True, (st.x, st.y)
            return RunnerOut(0.0, e["delta"], self.lift_cmd, "escape_steer")
        e["travelled"] += math.hypot(st.x - e["last"][0], st.y - e["last"][1])
        e["last"] = (st.x, st.y)
        remaining = e["dist"] - e["travelled"]
        if remaining <= h.creep_tol_m:
            if abs(st.v) <= h.stop_speed_mps:
                e["done"] = True
            return RunnerOut(0.0, e["delta"], self.lift_cmd, "escape_stop")
        if t - e["t0"] > h.creep_timeout_s:
            self._fail(t, f"{step.dest.name}: 원호로 빠져나가지 못함 (남은 {remaining:.2f} m)")
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "failed")
        speed = max(0.05, min(h.creep_speed_mps, math.sqrt(max(0.0, 2.0 * h.creep_accel_mps2 * remaining))))
        return RunnerOut(e["sign"] * speed, e["delta"], self.lift_cmd, "escape")

    def _creep_step(self, step: Step, st: VehicleState, t: float) -> RunnerOut:
        h = self.h
        if self._creep is None:
            c, s = math.cos(st.heading), math.sin(st.heading)
            if step.distance is not None:
                dist = float(step.distance)
            else:                                   # 팔레트 가운데가 원점 앞 hold_x_m 에 오게 (P 는 원점 앞 ref_ahead)
                tx, ty = step.target_xy
                dist = (tx - st.x) * c + (ty - st.y) * s - (h.hold_x_m - self.ref_ahead)
            self._creep = dict(x0=st.x, y0=st.y, th=st.heading, dist=dist, sign=1.0 if dist >= 0.0 else -1.0, t0=float(t))
            self.log(f"[forklift_c] {self.name}: {step.label or 'creep'} {dist:+.2f} m")
        cr = self._creep
        c, s = math.cos(cr["th"]), math.sin(cr["th"])
        dx, dy = st.x - cr["x0"], st.y - cr["y0"]
        along = dx * c + dy * s
        lateral = -dx * s + dy * c
        remaining = (cr["dist"] - along) * cr["sign"]
        if remaining <= h.creep_tol_m:
            if abs(st.v) <= h.stop_speed_mps:
                self._next(t)
                return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "creep_done")
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "creep_stop")
        if t - cr["t0"] > h.creep_timeout_s:
            self._fail(t, f"{step.label or 'creep'}: {h.creep_timeout_s:.0f} s 안에 {abs(cr['dist']):.2f} m 를 가지 못함 "
                          f"(남은 {remaining:.2f} m)")
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "failed")
        speed = min(h.creep_speed_mps, math.sqrt(max(0.0, 2.0 * h.creep_accel_mps2 * remaining)))
        speed = max(speed, 0.05)
        sign = cr["sign"]
        e_th = wrap_pi(st.heading - cr["th"])
        # 앞으로: 옆 오차가 + (왼쪽) 면 방향을 오른쪽으로, 뒤로: 반대. 조향은 진행 방향에 따라 부호가 바뀜 (th' = v tan(delta) / L)
        want = -sign * h.k_lateral * lateral
        delta = sign * h.k_heading * (want - e_th)
        delta = max(-self.steer_limit, min(self.steer_limit, delta))
        self.hold_steer = delta
        return RunnerOut(sign * speed, delta, self.lift_cmd, "creep")

    def _lift(self, step: Step, t: float, lift_q: float, dt: float) -> RunnerOut:
        h = self.h
        target = float(step.height)
        rate = h.lift_rate_mps * dt
        self.lift_cmd = target if abs(target - self.lift_cmd) <= rate else self.lift_cmd + math.copysign(rate, target - self.lift_cmd)
        if self.lift_cmd == target and abs(float(lift_q) - target) <= h.lift_tol_m:
            self._next(t)
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "lift_done")
        if t - self._since > h.lift_timeout_s:
            self.log(f"[forklift_c] {self.name}: 리프트가 {target:.2f} m 에 닿지 않음 (지금 {lift_q:.3f} m) -> 그대로 진행")
            self._next(t)
            return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "lift_timeout")
        return RunnerOut(0.0, self.hold_steer, self.lift_cmd, "lift")

    def close(self) -> None:
        for nav in self.navs.values():
            nav.close()
