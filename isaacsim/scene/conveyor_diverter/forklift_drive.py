"""Forklift C 주행 계산 (Isaac Sim · ROS 2 없이 import): 계획 격자 · 임무 단계 · 목적지 주행 (Hybrid A* + MPC) · 다른 로봇 양보.

반입 라인의 팔레트 교체 (forklift_cell.py) 는 계산을 이 파일의 ForkliftDriver 에 맡기고, 관절 구동 · 팔레트 옮기기 · 문 · 인터록만
합니다. 어디서 계산할지는 INTAKE_CONTROL (intake_line.sh --control) 로 정합니다.
  local (forklift 가 없음)  Isaac Sim 안에서 ForkliftDriver 를 그대로 부르고, 임무 (저장 칸 고르기 · 보충 시점) 도 Isaac Sim 이 정함
  forklift (ros 에 포함)    ROS 2 노드 forklift_node.py 가 ForkliftDriver 를 돌리고, Isaac Sim 은 RemoteDriver 로 토픽만 주고받음.
                            임무는 nuclear_manager (ros2_ws/src/nuclear_manager 의 intake_link.py) 가 정합니다: Isaac Sim 은
                            "팔레트가 참 · 보충 스택이 빔" 을 forklift/request 로 알리고, manager 가 저장 칸을 골라 forklift/mission 을
                            주행 노드와 Isaac Sim 에 함께 보냄

경계 토픽 (<namespace>/forklift/*, std_msgs/String JSON, namespace 는 config/ros_control.yaml):
  Isaac Sim -> ROS
    forklift/layout   (latched) 장면 충돌체 상자 (USD 에서 읽음, 노드는 USD 를 못 읽음) · 제어 주기 · 판
    forklift/state    제어 주기 (forklift.nav.control_dt_s, 시뮬레이션 시간) 마다: seq, t, dt, 기준점 P 자세 (x, y, heading, v, steer),
                      USD 원점 (origin), 리프트, 실은 팔레트가 있는지, hold (문 · 비상 정지), 지금 놓인 팔레트 (판 번호 + 사각형), 다른 로봇 xy
    forklift/request  임무 요청 (nuclear_manager 가 받음): exchange (grade, indices, job) | restock. id 마다 답 (그 id 를 request 에
                      실은 임무) 이 올 때까지 request_resend_s 마다 다시 보냄 (manager 가 늦게 떠도 받게)
    forklift/mission  abort (reason) 과, 주행 노드가 다시 떴을 때 끝나지 않은 임무를 다시 보냄
    forklift/storage  (latched) 저장 칸 장부: 지게차가 놓은 팔레트 · 오버팩 (구역, 칸, 층, xy, 드럼 일련번호 · 팔레트 기준 자리).
                      바뀔 때와 STORAGE_RESEND_S 마다. nuclear_manager 가 순찰 로봇의 점검 목록 (/patrol/manager/slot_manifest) 으로 바꿈
  nuclear_manager -> 주행 노드 · Isaac Sim
    forklift/mission  임무: exchange (grade, slot, slot_xy, dock_xy, request) | restock (request). Isaac Sim 은 저장 칸 장부를 맞춤
  ROS -> Isaac Sim
    forklift/cmd      받은 state 마다: seq, t, v (기준점 속도 목표), steer (자전거 조향각), lift (리프트 목표), phase, status
    forklift/events   임무 이벤트 (PICK_DOCK_PALLET · DROP_AT_STORAGE · DISPENSE_EMPTY_STACK · PICK_EMPTY_STACK · DROP_AT_ARM1_STACK ·
                      MISSION_DONE · MISSION_FAILED) 와 알림 (NOTE, text)
Isaac Sim 은 받은 cmd 를 관절에 쓰기만 합니다 (속도 PID · 애커먼 나누기는 관절 구동이라 Isaac Sim 쪽). cmd 가 cmd_timeout_s
(시뮬레이션 초) 넘게 오지 않으면 지게차를 세웁니다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

LAYOUT_VERSION = 1
TOPICS_OUT = ("forklift/layout", "forklift/state", "forklift/mission", "forklift/request", "forklift/storage")   # Isaac Sim -> ROS
TOPICS_IN = ("forklift/cmd", "forklift/events", "forklift/mission")                         # ROS -> Isaac Sim (mission: manager)
STORAGE_RESEND_S = 5.0                                    # 저장 칸 장부를 바뀌지 않아도 다시 보내는 간격 (시뮬레이션 초)
REQUEST_RESEND_S = 5.0                                    # 답 (임무) 이 없는 요청을 다시 보내는 간격 (시뮬레이션 초)
Rect = Tuple[float, float, float, float]


@dataclass
class DriveOut:
    v: float
    steer: float
    lift: float
    phase: str
    events: List[Dict] = field(default_factory=list)
    notes: List[str] = field(default_factory=list)
    status: Dict = field(default_factory=dict)
    missions: List[Dict] = field(default_factory=list)       # 이번에 nuclear_manager 에게서 받은 새 임무 (RemoteDriver)


def plain(value):
    """JSON 으로 보낼 수 있게 (numpy 수 · 튜플)."""
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, (np.floating, float)):
        return float(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, np.bool_):
        return bool(value)
    return value


def dumps(data: Dict) -> str:
    return json.dumps(plain(data), ensure_ascii=False)


def mission_name(mission: Dict) -> str:
    kind = str(mission.get("kind"))
    if kind == "exchange":
        return f"EXCHANGE_{str(mission['grade']).upper()}"
    if kind == "restock":
        return "RESTOCK_ARM1_PALLET_STACK"
    if kind == "overpack":
        return f"OVERPACK_TO_{str(mission.get('zone', 'Q1')).upper()}"
    raise ValueError(f"모르는 지게차 임무 {kind!r}")


def state_message(seq: int, t: float, dt: float, st, origin, lift_q: float, carried: bool, hold: bool,
                  obstacles: Tuple[int, Sequence[Rect]], others: Dict[str, Tuple[float, float]], run: str = "") -> Dict:
    version, rects = obstacles
    return dict(run=str(run), seq=int(seq), t=round(float(t), 4), dt=round(float(dt), 5),
                ref=[float(st.x), float(st.y), float(st.heading), float(st.v), float(st.steer)],
                origin=[float(v) for v in origin], lift_q=float(lift_q), carried=bool(carried), hold=bool(hold),
                obstacles=dict(version=int(version), rects=[[round(float(v), 4) for v in r] for r in rects]),
                others={k: [float(v[0]), float(v[1])] for k, v in others.items()})


class ForkliftDriver:
    """주행 계산 한 벌: 빈 차 · 짐 실은 차 목적지 주행 두 벌 + 임무 실행기 (pallet_ops.MissionRunner) + 양보.

    boxes: 장면 충돌체 상자 (x0, y0, x1, y1) (Isaac Sim 이 USD 에서 읽어 넘김). spec · zones 는 forklift_cell.load_spec ·
    load_facility 의 값 (노드도 같은 저장소의 설정 파일을 읽음)."""

    def __init__(self, spec, zones: Dict, boxes: Sequence[Rect], *, dt: float, log: Callable[[str], None] = print,
                 threaded: bool = True, controller: Optional[str] = None):
        from .forklift_cell import Missions, _sys_path, amr_clear_rects

        _sys_path()
        from forklift_c.goal_nav.goal_navigator import GoalNavigator
        from forklift_c.goal_nav.pallet_ops import MissionRunner
        from forklift_nav import nav_task as nt
        from forklift_nav.occupancy import rasterize_boxes

        self.spec, self.zones, self.log = spec, zones, log
        self.missions = Missions(spec, zones)
        cfg = self.missions.cfg
        self.cfg = cfg
        geom = nt.geometry(cfg)
        self.amr, self.grid, added = nt.planning_grid(cfg, zones, [])
        for rect in amr_clear_rects(spec, zones):
            self.grid.fill_rect(*rect, value=False)
        added["stage_colliders"] = self.grid.merge(rasterize_boxes(self.grid, [tuple(b) for b in boxes]))
        self.base_occ = self.grid.occ.copy()
        ctrl = str(controller or (cfg.get("tracking") or {}).get("controller", "mpc"))
        navs = {}
        for loaded, fp in ((False, self.missions.fp), (True, self.missions.fp_loaded)):
            drive_cfg = dict(cfg, speed=dict(cfg.get("speed") or {}, **(spec.nav.get("loaded_speed") or {}))) if loaded else cfg
            navs[loaded] = GoalNavigator(drive_cfg, grid=self.grid, amr=self.amr, footprint=fp, geom=geom, destinations={},
                                        controller=ctrl, dt=dt, threaded=threaded, log=log)
        self.runner = MissionRunner(navs, self.missions.handling, self.missions.ref_ahead, geom.steer_limit_rad, log=log)
        self.added, self.n_boxes = added, len(boxes)
        self._rects: List[Rect] = []
        self._rects_version: Optional[int] = None
        self._drawn: Optional[Tuple[int, Dict]] = None
        self.others: Dict[str, Tuple[float, float]] = {}
        self._blocked_since: Optional[float] = None
        self._next_replan: Optional[float] = None
        self._yield_told = False

    # ---------------- 임무 ----------------
    def add(self, mission: Dict) -> str:
        """{"kind": "exchange", "grade", "slot", "level" (0 바닥 · 1 = 2 층, 없으면 0), "slot_xy", "dock_xy", "id"} | {"kind": "restock", "id"}
        | {"kind": "overpack", "slot", "slot_xy", "dock_xy", "zone", "id"}. 임무 이름을 돌려줌.
        id 는 이벤트에 그대로 실려 돌아옵니다."""
        name = mission_name(mission)
        mid = str(mission.get("id") or name)
        if mission["kind"] == "exchange":
            grade, slot, level = str(mission["grade"]).upper(), int(mission["slot"]), int(mission.get("level", 0))
            self.runner.add(name, self.missions.exchange(grade, tuple(mission["dock_xy"]), slot, tuple(mission["slot_xy"]), level),
                            grade=grade, slot=slot, level=level, id=mid)
        elif mission["kind"] == "overpack":
            slot, zone = int(mission["slot"]), str(mission.get("zone", "Q1")).upper()
            self.runner.add(name, self.missions.overpack(tuple(mission["dock_xy"]), slot, tuple(mission["slot_xy"]), zone=zone),
                            grade="Q", slot=slot, id=mid)
        else:
            self.runner.add(name, self.missions.restock(), id=mid)
        return name

    def abort(self, t: float, reason: str) -> None:
        self.runner.abort(t, reason)

    @property
    def busy(self) -> bool:
        return self.runner.busy

    def mission_names(self) -> List[str]:
        return [n for n in [self.runner.name, *[m[0] for m in self.runner.missions]] if n]

    def mission_ids(self) -> List[str]:
        current = [str(self.runner.info.get("id"))] if self.runner.name is not None and self.runner.info.get("id") else []
        return current + [str(m[2]["id"]) for m in self.runner.missions if m[2].get("id")]

    # ---------------- 격자 ----------------
    def set_obstacles(self, version: int, rects: Sequence[Rect]) -> None:
        """지금 놓인 팔레트 (판 번호가 바뀔 때만 다시 그림)."""
        if version != self._rects_version:
            self._rects_version, self._rects = int(version), [tuple(float(v) for v in r) for r in rects]

    def set_others(self, others: Dict[str, Tuple[float, float]]) -> None:
        self.others = {k: (float(v[0]), float(v[1])) for k, v in (others or {}).items() if v is not None}

    def _others_moved(self) -> bool:
        if self._drawn is None:
            return True
        _, drawn = self._drawn
        return set(self.others) != set(drawn) or any(
            math.hypot(x - drawn[k][0], y - drawn[k][1]) > 0.3 for k, (x, y) in self.others.items())

    def _sync(self, force: bool = False) -> None:
        """팔레트 · 다른 로봇이 바뀌었으면 격자를 다시 그림 (계획 스레드가 격자를 읽는 동안은 미룸)."""
        if self.runner.planning:
            return
        if not force and self._drawn is not None and self._drawn[0] == self._rects_version and not self._others_moved():
            return
        self.grid.occ[...] = self.base_occ
        for r in self._rects:
            self.grid.fill_rect(*r)
        rad = float((self.spec.nav.get("others") or {}).get("radius_m", 0.45))
        for x, y in self.others.values():
            self.grid.fill_rect(x - rad, y - rad, x + rad, y + rad)
        self.grid._dist = None
        self._drawn = (self._rects_version, dict(self.others))

    # ---------------- 양보 ----------------
    def _blocked(self, st, origin, carried: bool) -> Optional[str]:
        """다른 로봇이 차체 가까이, 주행 경로 앞, 또는 진입할 목적지 발자국 안에 있으면 그 이름."""
        if not self.others:
            return None
        cfg = self.spec.nav.get("others") or {}
        body_m, path_m = float(cfg.get("body_clear_m", 0.6)), float(cfg.get("path_clear_m", 0.3))
        r = float(cfg.get("radius_m", 0.45))
        ms = self.missions
        path = self.runner.path_ahead(st, float(cfg.get("look_ahead_m", 6.0)))
        half = max(ms.model.body_half_width_m, 0.5 * ms.size if carried else 0.0)
        step = getattr(self.runner, "current", None)
        dest = getattr(step, "dest", None) if (step is not None and getattr(step, "kind", None) == "goto") else None
        goal_origin = None
        if dest is not None:
            from forklift_c.goal_nav.forklift_c_model import origin_from_ref

            goal_pose = dest.approach if dest.approach is not None else dest.final
            goal_origin = (*origin_from_ref(ms.model, goal_pose[0], goal_pose[1], goal_pose[2]), goal_pose[2])
        for name, xy in self.others.items():
            if ms.body_distance(origin, carried, xy) < body_m + r:
                return name
            if path is not None and path.size and float(np.min(np.hypot(path[:, 0] - xy[0], path[:, 1] - xy[1]))) < half + r + path_m:
                return name
            if goal_origin is not None:
                if ms.body_distance(goal_origin, bool(step.loaded), xy) < body_m + r + 0.25:
                    return name
                if dest.target_xy is not None and math.hypot(dest.target_xy[0] - xy[0], dest.target_xy[1] - xy[1]) < 0.5 * ms.size + r + body_m:
                    return name
        return None

    def _yield(self, st, origin, carried: bool, t: float, notes: List[str]) -> bool:
        """길을 막은 로봇이 있으면 세우고, replan_after_s 마다 그 로봇을 장애물로 넣어 다시 계획. 세우면 True."""
        who = self._blocked(st, origin, carried)
        cfg = self.spec.nav.get("others") or {}
        wait = float(cfg.get("replan_after_s", 2.0))
        if who is None:
            if self._blocked_since is not None:
                notes.append(f"t={t:6.1f}s Forklift C: {', '.join(self.others) or '다른 로봇'} 이 비켜 다시 갑니다")
            self._blocked_since, self._next_replan, self._yield_told = None, None, False
            return False
        if self._blocked_since is None:
            self._blocked_since, self._next_replan = t, t + wait
        if not self._yield_told:
            self._yield_told = True
            notes.append(f"t={t:6.1f}s Forklift C: {who} 가 길 앞에 있어 멈춥니다")
        if t >= self._next_replan and not self.runner.planning:
            self._sync(force=True)
            self._next_replan = t + (2.0 * wait if self.runner.replan(t) else wait)
        return True

    # ---------------- 한 걸음 ----------------
    def step(self, st, origin, lift_q: float, carried: bool, t: float, dt: float, hold: bool) -> DriveOut:
        """제어 주기마다: st = 기준점 P 의 VehicleState, origin = USD 원점 (x, y, 방향 rad)."""
        self._sync()
        notes: List[str] = []
        if self._yield(st, origin, carried, t, notes):
            hold = True
        out = self.runner.step(st, t, lift_q, dt, hold=hold)
        return DriveOut(float(out.v_cmd), float(out.steer_cmd), float(out.lift_target), str(out.phase),
                        self.runner.pop_events(), notes, self.status())

    def status(self) -> Dict:
        return dict(self.runner.status(), missions=self.mission_names(), ids=self.mission_ids())

    def summary(self) -> Dict:
        return dict(mission=self.runner.name, completed_missions=list(self.runner.completed),
                    failed_missions=list(self.runner.failed))

    def close(self) -> None:
        self.runner.close()


class RemoteDriver:
    """ForkliftDriver 와 같은 쓰임새로, 계산은 ROS 2 노드 (forklift_node.py) 에 맡깁니다 (Isaac Sim 쪽, SimControlLink 로).

    step 은 state 를 보내고 그때까지 받은 마지막 cmd 를 돌려줍니다 (한 제어 주기 늦음). cmd 가 cmd_timeout_s 넘게 없으면 세웁니다."""

    def __init__(self, link, boxes: Sequence[Rect], *, dt: float, cmd_timeout_s: float = 0.5, forklift_path: str = "",
                 log: Callable[[str], None] = print):
        import uuid

        self.link, self.log = link, log
        self.run = uuid.uuid4().hex[:12]                       # 재생마다 새로: 노드가 계산을 처음부터 다시 함
        self.dt, self.timeout = float(dt), float(cmd_timeout_s)
        self.n_boxes = len(boxes)
        self.added = {"stage_colliders": len(boxes)}
        self._seq = 0
        self._cmd: Optional[Dict] = None
        self._cmd_t: Optional[float] = None
        self._lift = 0.0
        self._status: Dict = {}
        self._names: List[str] = []
        self._ids: List[str] = []
        self._sent: Dict[str, Dict] = {}                      # 받았지만 (또는 보냈지만) 아직 끝나지 않은 임무: id -> 임무
        self._done_ids: List[str] = []                        # 끝난 임무 id (다시 온 같은 임무를 버림)
        self._requests: Dict[str, Dict] = {}                  # 답이 없는 요청: id -> 요청 (보낸 시각 sent_t)
        self._request_seq = 0
        self.resend_s = float(REQUEST_RESEND_S)
        self._unanswered_told = False
        self._brain: Optional[str] = None                     # 노드의 계산 id (노드를 다시 띄우면 바뀜)
        self._t0: Optional[float] = None
        self._absent_told = False
        self._cut_told = False                                # 끊겼다고 알렸는지 (다시 오면 알림)
        self.completed: List[str] = []
        self.failed: List[str] = []
        self.stale = False
        self.cmds = 0
        link.publish("forklift/layout", plain(dict(version=LAYOUT_VERSION, run=self.run, forklift_path=forklift_path, control_dt_s=self.dt,
                                                   boxes=[[round(float(v), 4) for v in b] for b in boxes])))

    def add(self, mission: Dict) -> str:
        """임무를 주행 노드에 바로 보냅니다 (manager 없이 시험할 때. 반입 라인은 request 로 manager 에게 맡김)."""
        name = mission_name(mission)
        mid = str(mission.get("id") or f"{name}-{len(self._sent) + len(self.completed) + len(self.failed) + 1}")
        data = plain(dict(mission, id=mid, run=self.run))
        self.link.publish("forklift/mission", data)
        self._sent[mid] = data
        return name

    def request(self, kind: str, t: float, **fields) -> str:
        """nuclear_manager 에게 임무를 청합니다 (exchange: grade · indices · job, restock, overpack: dock_xy · slots). 요청 id 를 돌려줌."""
        if kind not in ("exchange", "restock", "overpack"):
            raise ValueError(f"모르는 지게차 임무 요청 {kind!r}")
        self._request_seq += 1
        rid = f"REQ-{self._request_seq}"
        data = plain(dict(fields, kind=kind, id=rid, run=self.run, t=round(float(t), 3)))
        self.link.publish("forklift/request", data)
        self._requests[rid] = dict(data=data, sent_t=float(t), first_t=float(t))
        return rid

    @property
    def open_requests(self) -> List[Dict]:
        """답 (임무) 이 아직 없는 요청."""
        return [r["data"] for r in self._requests.values()]

    def publish_storage(self, t: float, storage: Dict) -> None:
        """저장 칸 장부 (forklift_cell.ForkliftCell.storage_manifest) 를 nuclear_manager 에게."""
        self.link.publish("forklift/storage", plain(dict(storage, run=self.run, t=round(float(t), 3))))

    def abort(self, t: float, reason: str) -> None:
        self.link.publish("forklift/mission", dict(kind="abort", reason=str(reason), t=float(t), run=self.run))
        self._sent.clear()
        self._requests.clear()

    def _take_missions(self, t: float, notes: List[str]) -> List[Dict]:
        """manager 가 정한 임무 (같은 run, 처음 보는 id). 자기가 다시 보낸 것 · 끝난 것은 버림."""
        new = []
        for m in self.link.take("forklift/mission"):
            if m.get("run") != self.run:
                continue
            if m.get("kind") == "abort":
                continue                                        # 자기가 보낸 것 (abort 는 Isaac Sim 만 보냄)
            mid = str(m.get("id") or "")
            if not mid or mid in self._sent or mid in self._done_ids:
                continue
            try:
                mission_name(m)
            except (KeyError, ValueError) as exc:
                notes.append(f"t={t:6.1f}s Forklift C: 읽지 못한 임무를 버립니다 ({exc})")
                continue
            self._sent[mid] = dict(m)
            self._requests.pop(str(m.get("request") or ""), None)
            new.append(dict(m))
        return new

    def _resend_requests(self, t: float, notes: List[str]) -> None:
        late = [r for r in self._requests.values() if t - r["sent_t"] >= self.resend_s]
        for r in late:
            self.link.publish("forklift/request", r["data"])
            r["sent_t"] = float(t)
        if not self._requests:
            if self._unanswered_told:
                self._unanswered_told = False
                notes.append(f"t={t:6.1f}s Forklift C: nuclear_manager 가 임무를 정합니다")
            return
        oldest = min(r["first_t"] for r in self._requests.values())
        if not self._unanswered_told and t - oldest >= 2.0 * self.resend_s:
            self._unanswered_told = True
            n = self.link.listeners("forklift/request")
            notes.append(f"t={t:6.1f}s Forklift C: 임무 요청 {len(self._requests)} 개에 nuclear_manager 의 답이 없습니다 "
                         f"(forklift/request 를 받는 노드 {n} 개. ros2 launch nuclear_intake intake.launch.py 가 manager 를 띄움)")

    @property
    def busy(self) -> bool:
        return bool(self.mission_names())

    def mission_names(self) -> List[str]:
        """노드가 알린 지금 · 기다리는 임무 + 보냈지만 노드 상태에 아직 안 보이는 임무."""
        return [*self._names, *[mission_name(m) for mid, m in self._sent.items() if mid not in self._ids]]

    def set_obstacles(self, version: int, rects) -> None:  # state 에 실어 보냄
        pass

    def set_others(self, others) -> None:
        pass

    def step(self, st, origin, lift_q: float, carried: bool, t: float, dt: float, hold: bool, *,
             obstacles=(0, ()), others=None) -> DriveOut:
        self._seq += 1
        if self._t0 is None:
            self._t0 = t
        self.link.publish("forklift/state", state_message(self._seq, t, dt, st, origin, lift_q, carried, hold, obstacles,
                                                          others or {}, self.run))
        for cmd in self.link.take("forklift/cmd"):
            if cmd.get("run") != self.run:
                continue
            if self._cmd is None or int(cmd.get("seq", 0)) >= int(self._cmd.get("seq", 0)):
                self._cmd, self._cmd_t = cmd, t
                self.cmds += 1
        events, notes = [], []
        missions = self._take_missions(t, notes)
        self._resend_requests(t, notes)
        for ev in self.link.take("forklift/events"):
            if ev.get("run") != self.run:
                continue
            if ev.get("event") == "NOTE":
                notes.append(str(ev.get("text", "")))
                continue
            events.append(ev)
            if ev.get("event") in ("MISSION_DONE", "MISSION_FAILED"):
                (self.completed if ev["event"] == "MISSION_DONE" else self.failed).append(str(ev.get("mission")))
                self._sent.pop(str(ev.get("id")), None)
                self._done_ids = (self._done_ids + [str(ev.get("id"))])[-200:]
        stale = self._cmd is None or self._cmd_t is None or t - self._cmd_t > self.timeout
        if self._cmd is None:
            if not self._absent_told and t - self._t0 > max(2.0, 4.0 * self.timeout):
                self._absent_told = self._cut_told = True
                n = self.link.listeners("forklift/state")
                notes.append(f"t={t:6.1f}s Forklift C: ROS 2 주행 노드의 명령이 오지 않아 서 있습니다 (forklift/state 를 받는 노드 "
                             f"{n} 개. ros2 launch nuclear_intake intake.launch.py 또는 forklift_node.py 를 띄우세요)")
        elif stale and not self._cut_told:
            self._cut_told = True
            notes.append(f"t={t:6.1f}s Forklift C: ROS 2 주행 노드의 명령이 끊겨 섭니다 (forklift_node.py 가 떠 있는지)")
        elif not stale and self._cut_told:
            self._cut_told = False
            notes.append(f"t={t:6.1f}s Forklift C: ROS 2 주행 노드의 명령이 옵니다")
        self.stale = stale
        if self._cmd is not None:
            brain = self._cmd.get("brain")
            if brain and self._brain and brain != self._brain and self._sent:
                for data in self._sent.values():               # 노드가 다시 떴으면 끝나지 않은 임무를 다시 보냄 (처음 단계부터)
                    self.link.publish("forklift/mission", data)
                notes.append(f"t={t:6.1f}s Forklift C: 주행 노드가 다시 떠서 임무 {len(self._sent)} 개를 다시 보냅니다")
            self._brain = brain or self._brain
            self._status = dict(self._cmd.get("status") or {})
            self._names = list(self._status.get("missions") or [])
            self._ids = [str(i) for i in self._status.get("ids") or []]
        if stale:
            lift = float(self._cmd["lift"]) if self._cmd is not None else float(lift_q)
            return DriveOut(0.0, float(st.steer), lift, "waiting_ros", events, notes, self._status, missions)
        c = self._cmd
        return DriveOut(float(c["v"]), float(c["steer"]), float(c["lift"]), str(c.get("phase", "")), events, notes, self._status,
                        missions)

    def status(self) -> Dict:
        return dict(self._status, missions=self.mission_names(), remote=True, stale=self.stale,
                    requests=len(self._requests))

    def summary(self) -> Dict:
        return dict(mission=self._status.get("mission"), completed_missions=list(self.completed),
                    failed_missions=list(self.failed), remote=True, commands=self.cmds)

    def close(self) -> None:
        pass


class DriveService:
    """ROS 2 노드 쪽 (forklift_node.py): 받은 JSON 으로 ForkliftDriver 를 돌리고 보낼 JSON 을 돌려줍니다 (rclpy 없이).

    layout 의 run 이 바뀌면 (반입 라인을 다시 재생) 계산을 처음부터 다시 만듭니다. 다른 run 의 state · mission 은 버립니다."""

    def __init__(self, *, log: Callable[[str], None] = print, threaded: bool = True, controller: Optional[str] = None,
                 spec=None, zones: Optional[Dict] = None):
        self.log, self.threaded, self.controller = log, threaded, controller
        self._spec, self._zones = spec, zones
        self.driver: Optional[ForkliftDriver] = None
        self.run: Optional[str] = None
        self.brain: Optional[str] = None                      # 계산을 새로 만들 때마다 새 id (Isaac Sim 이 노드 재시작을 알아봄)
        self._early: List[Dict] = []                          # layout 보다 먼저 온 임무 (새 재생의 것)
        self.states = self.missions = self.dropped = 0

    def on_layout(self, data: Dict) -> bool:
        """새 run 이면 계산을 새로 만들고 True."""
        if int(data.get("version", 0)) != LAYOUT_VERSION:
            raise ValueError(f"forklift/layout 판 {data.get('version')} 은 이 노드 ({LAYOUT_VERSION}) 와 다릅니다 (저장소를 같은 판으로)")
        run = str(data.get("run", ""))
        if run == self.run and self.driver is not None:
            return False
        from .forklift_cell import load_facility, load_spec

        if self.driver is not None:
            self.driver.close()
        spec = self._spec or load_spec()
        zones = self._zones or load_facility()
        boxes = [tuple(float(v) for v in b) for b in data.get("boxes") or []]
        self.driver = ForkliftDriver(spec, zones, boxes, dt=float(data.get("control_dt_s", 1.0 / 30.0)), log=self.log,
                                     threaded=self.threaded, controller=self.controller)
        import uuid

        self.run, self.brain = run, uuid.uuid4().hex[:12]
        self.log(f"[forklift_node] 새 재생 {run}: 장면 충돌체 {len(boxes)} 개, 격자 {self.driver.added}")
        early, self._early = [m for m in self._early if m.get("run") == run], []
        for m in early:
            self.on_mission(m)
        return True

    def on_mission(self, data: Dict) -> None:
        if self.driver is None or data.get("run") != self.run:
            self._early = (self._early + [data])[-20:]          # 그 재생의 layout 이 오면 넣음
            return
        mid = str(data.get("id") or "")
        if mid and data.get("kind") != "abort" and mid in self.driver.mission_ids():
            return                                              # 이미 받은 임무 (Isaac Sim 이 다시 보냄)
        self.missions += 1
        if data.get("kind") == "abort":
            self.driver.abort(float(data.get("t", 0.0)), str(data.get("reason", "Isaac Sim 이 멈춤")))
            return
        name = self.driver.add(data)
        self.log(f"[forklift_node] 임무 {name} ({data.get('id')})")

    def on_state(self, data: Dict) -> Tuple[Optional[Dict], List[Dict]]:
        """(cmd, events). 계산이 없거나 다른 run 이면 (None, [])."""
        if self.driver is None or data.get("run") != self.run:
            self.dropped += 1
            return None, []
        _sys_path_isaacsim()
        from forklift_b.path_tracking.vehicle_model import VehicleState

        self.states += 1
        x, y, heading, v, steer = (float(a) for a in data["ref"])
        obstacles = data.get("obstacles") or {}
        self.driver.set_obstacles(int(obstacles.get("version", 0)), obstacles.get("rects") or [])
        self.driver.set_others(data.get("others") or {})
        out = self.driver.step(VehicleState(x, y, heading, v, steer), tuple(float(a) for a in data["origin"]),
                               float(data["lift_q"]), bool(data.get("carried")), float(data["t"]), float(data["dt"]),
                               bool(data.get("hold")))
        cmd = dict(run=self.run, brain=self.brain, seq=int(data["seq"]), t=float(data["t"]), v=out.v, steer=out.steer,
                   lift=out.lift, phase=out.phase, status=out.status)
        events = [dict(ev, run=self.run) for ev in out.events] + [dict(event="NOTE", text=n, run=self.run) for n in out.notes]
        return plain(cmd), plain(events)

    def close(self) -> None:
        if self.driver is not None:
            self.driver.close()


def _sys_path_isaacsim() -> None:
    from .forklift_cell import _sys_path

    _sys_path()
