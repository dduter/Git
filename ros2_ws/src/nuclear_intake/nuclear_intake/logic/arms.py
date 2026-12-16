"""ARM #1 · ARM #2 노드의 판단 (rclpy 없이): 작업 목표 -> Isaac Sim 에 보낼 작업 명령, Isaac Sim 의 결과 -> 다음 일.

  logic = Arm1Logic(layout.arm1)            # 또는 Arm2Logic(layout.repack)
  gid = logic.submit(goal)                  # conveyor 노드의 IntakeArmTask 목표
  jobs = logic.step()                       # Isaac Sim 의 arm1/job (arm2/job) 으로 보낼 작업들
  logic.on_event(event), logic.on_state(state)       # Isaac Sim 의 arm1/events · arm1/state
  logic.result(gid), logic.feedback(gid)

Isaac Sim 은 받은 작업을 계획기(facility_arm_controller)로 계획 · 실행하고 결과만 알립니다. 시각은 Isaac Sim 의 상태 · 일에
실린 시뮬레이션 시각을 씁니다. 원래 규칙은 isaacsim/scene/conveyor_diverter/palletizer.py (ARM #1) 와 repack_runtime.py 의
OverpackCell (ARM #2) 에 있습니다. 규칙을 바꾸면 두 곳을 함께 고칩니다.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .pallets import PalletBook

UNVERIFIED = ("locator_unverified", "physx_fallback")
LEAN_DROP_REASON = "윗면이 기운 드럼 (갈고리에서 놓여야 바로 섬)"      # repack_runtime.LEAN_DROP_REASON 과 같음
UNIT_ORDER = {"infeed": 0, "at_load": 1, "filled": 2, "outbound": 3, "docked": 4}     # 오버팩 팔레트가 거치는 차례
LID_GIVE_UP_MARGIN_S = 30.0     # 덮개 단계를 Isaac Sim 의 seal.give_up_s 보다 이만큼 먼저 그만둠 (Isaac 의 것은 노드가 없을 때의 안전망)


def drum_blocks_lid(view: Optional[Dict], limits: Optional[Dict]) -> Optional[str]:
    """넣은 드럼이 덮개에 걸리면 그 이유 (lid_seal.SealSpec.drum_blocks_lid 와 같은 규칙: 두 곳을 함께 고침).
    view = lid_ready 의 drum_view (top_below_seat_m, offset_m, tilt_deg, rise_mm), limits = layout 의 repack.lid.drum_block."""
    if not view or not limits or view.get("top_below_seat_m") is None:
        return None
    below, tilt = float(view["top_below_seat_m"]), abs(float(view.get("tilt_deg") or 0.0))
    if below >= float(limits["skirt_tip_below_seat_m"]):
        return None
    if below < float(limits["pan_below_seat_m"]):
        return f"드럼 윗 테두리가 덮개 판에 닿음 (바닥에서 {float(view.get('rise_mm') or 0.0):+.0f} mm, 기울기 {tilt:.1f} 도)"
    if float(view.get("offset_m") or 0.0) + float(limits["band_radius_m"]) > float(limits["skirt_clear_radius_m"]):
        return f"드럼 윗 테두리가 덮개 스커트에 걸림 (중심에서 {float(view['offset_m']) * 1000.0:.0f} mm, 기울기 {tilt:.1f} 도)"
    return None


class _ArmBase:
    prefix = "arm"

    def __init__(self, retry_s: float = 1.0):
        self.retry_s = float(retry_s)
        self.t = 0.0
        self.robot = dict(ready=False, failed=None, busy=False, phase="", estop=False, paused=None)
        self.goals: Dict[int, Dict] = {}
        self.queue: List[int] = []
        self.current: Optional[int] = None
        self.jobs: Dict[str, Dict] = {}        # 보낸 작업 번호 -> {goal, op}
        self._next_goal = 0
        self._next_job = 0
        self.sent = 0
        self.events = 0
        self.log: List[str] = []

    # ------------------------------------------------------------------ 받기
    def on_state(self, state: Dict) -> None:
        self.t = max(self.t, float(state.get("t", self.t)))
        for key in ("ready", "failed", "busy", "phase", "estop", "paused"):
            if key in state:
                self.robot[key] = state[key]

    def _time(self, event: Dict) -> None:
        self.t = max(self.t, float(event.get("t", self.t)))

    # ------------------------------------------------------------------ 목표
    def submit(self, goal: Dict) -> int:
        self._next_goal += 1
        gid = self._next_goal
        self.goals[gid] = dict(goal=dict(goal), state="waiting", attempts=0, result=None, next_at=self.t, detail="",
                               submitted_at=self.t, job=None, cancel=False)
        self.queue.append(gid)
        return gid

    def cancel(self, gid: int) -> bool:
        """아직 로봇이 움직이지 않은 목표만 바로 거둡니다. 움직이는 중이면 끝난 뒤 결과를 그대로 냅니다."""
        g = self.goals.get(gid)
        if g is None or g["result"] is not None:
            return False
        if g["job"] is None:
            self._finish(gid, "aborted", "취소됨")
            return True
        g["cancel"] = True
        return False

    def result(self, gid: int) -> Optional[Dict]:
        g = self.goals.get(gid)
        return None if g is None else g["result"]

    def feedback(self, gid: int) -> Dict:
        g = self.goals.get(gid) or {}
        return dict(state=str(g.get("state", "")), phase=str(self.robot.get("phase") or ""), attempt=int(g.get("attempts", 0)),
                    detail=str(g.get("detail", "")))

    def _finish(self, gid: int, outcome: str, detail: str = "", **fields) -> None:
        g = self.goals[gid]
        g["state"] = "done"
        g["result"] = dict(outcome=outcome, attempts=g["attempts"], detail=detail, **fields)
        g["job"] = None
        if gid in self.queue:
            self.queue.remove(gid)
        if self.current == gid:
            self.current = None
        self.log.append(f"목표 {gid} (드럼 #{g['goal'].get('drum_index')}): {outcome} {detail}".strip())

    def _job(self, gid: Optional[int], op: str, **fields) -> Dict:
        self._next_job += 1
        job_id = f"{self.prefix}-{self._next_job}"
        self.jobs[job_id] = dict(goal=gid, op=op)
        if gid is not None:
            self.goals[gid]["job"] = job_id
        self.sent += 1
        return dict(job=job_id, op=op, **fields)

    def _take(self, event: Dict) -> Tuple[Optional[int], Optional[Dict]]:
        """일에 맞는 목표. 시작(started)은 작업을 그대로 둡니다."""
        self.events += 1
        self._time(event)
        info = self.jobs.get(str(event.get("job")))
        if info is None:
            return None, None
        if event.get("outcome") != "started":
            self.jobs.pop(str(event.get("job")), None)
        gid = info["goal"]
        if gid is None or gid not in self.goals or self.goals[gid]["result"] is not None:
            return None, info
        g = self.goals[gid]
        if event.get("outcome") != "started":
            g["job"] = None
        return gid, info

    def _robot_free(self) -> bool:
        r = self.robot
        return bool(r["ready"] and not r["busy"] and not r["estop"] and r["failed"] is None)

    def _current(self) -> Optional[int]:
        if self.current is None and self.queue:
            self.current = self.queue[0]
        return self.current

    def summary(self) -> Dict:
        done = [g["result"] for g in self.goals.values() if g["result"] is not None]
        outcomes: Dict[str, int] = {}
        for r in done:
            outcomes[r["outcome"]] = outcomes.get(r["outcome"], 0) + 1
        return dict(t=round(self.t, 3), robot=dict(self.robot), queue=list(self.queue), current=self.current,
                    outcomes=outcomes, jobs_sent=self.sent, events=self.events, in_flight=len(self.jobs))


class Arm1Logic(_ArmBase):
    """ARM #1 팔레타이저: 등급 팔레트의 빈 자리(먼 자리부터)를 잡아 palletize 를 보냅니다.

    못 잡으면 max_attempts 까지 다시, 넘으면 대역(stand_in). 궤적을 못 만들면 바로 대역. 팔레트 4 자리가 차면
    exchange_after 뒤 교체(exchange)를 보내고 자리 장부를 비웁니다. 로봇을 못 쓰면 대역이 치웁니다.
    """
    prefix = "a1"

    def __init__(self, layout, retry_s: float = 1.0):
        super().__init__(retry_s)
        self.layout = layout
        self.book = PalletBook(layout.order, layout.slots)
        self.exchange_at: Dict[str, float] = {}
        self._exchanging: Dict[str, str] = {}       # 등급 -> 작업 번호

    def step(self, t: Optional[float] = None) -> List[Dict]:
        if t is not None:
            self.t = max(self.t, float(t))
        jobs: List[Dict] = []
        busy_grade = None
        gid = self._current()
        if gid is not None and self.goals[gid]["job"] is not None:
            busy_grade = self.goals[gid]["goal"].get("grade")
        for grade, due in list(self.exchange_at.items()):
            if self.t >= due and grade != busy_grade and grade not in self._exchanging:
                del self.exchange_at[grade]
                job = self._job(None, "exchange", grade=grade, indices=sorted(self.book.placed[grade].values()))
                self._exchanging[grade] = job["job"]
                jobs.append(job)
        if gid is None:
            return jobs
        g = self.goals[gid]
        goal = g["goal"]
        if g["job"] is not None or self.t < g["next_at"]:
            return jobs
        if g["state"] == "waiting" and self.robot["failed"] is not None:
            g["state"], g["detail"] = "stand_in", f"로봇을 쓰지 못함: {self.robot['failed']}"
        if g["state"] == "stand_in":
            jobs.append(self._job(gid, "stand_in", index=goal["drum_index"]))
        elif g["state"] == "waiting":
            if self._robot_free():
                grade = str(goal["grade"])
                if grade not in self.book.order:
                    self._finish(gid, "aborted", f"없는 등급 {grade}")
                    return jobs
                slot = self.book.next_slot(grade)
                if slot is None:
                    g["detail"] = f"Load {grade} 팔레트가 참 (교체 기다림)"
                else:
                    self.book.reserve(grade, slot, goal["drum_index"])
                    g.update(slot=slot, attempts=g["attempts"] + 1, state="moving", detail=f"Load {grade} 자리 {slot}")
                    job = dict(index=goal["drum_index"], grade=grade, slot=slot)
                    if goal.get("pick_xy") is not None:
                        job["pick_xy"] = [float(v) for v in goal["pick_xy"]]
                    jobs.append(self._job(gid, "palletize", **job))
            else:
                g["detail"] = "로봇 기다림" + (" (비상 정지)" if self.robot["estop"] else "")
        return jobs

    def on_event(self, event: Dict) -> None:
        outcome = event.get("outcome")
        if event.get("op") == "exchange" and outcome == "exchanged":
            grade = str(event.get("grade"))
            self.jobs.pop(str(event.get("job")), None)
            self._exchanging.pop(grade, None)
            gone = self.book.clear(grade)
            self.log.append(f"Load {grade} 팔레트 교체: 드럼 {gone}")
            return
        gid, info = self._take(event)
        if gid is None:
            return
        g = self.goals[gid]
        grade, slot = str(g["goal"]["grade"]), g.get("slot")
        if outcome == "started":
            g["detail"] = f"Load {grade} 자리 {slot} 로 옮기는 중"
            return
        if info["op"] == "stand_in":
            self._finish(gid, "stand_in", g["detail"] or "대역이 치움", grade=grade, slot=-1)
            return
        if slot is not None and outcome != "placed":
            self.book.release(grade, slot)
        if outcome == "placed":
            self.book.place(grade, slot, g["goal"]["drum_index"])
            if self.book.full(grade):
                self.exchange_at[grade] = self.t + self.layout.exchange_after
            self._finish(gid, "placed", f"Load {grade} 자리 {slot}", grade=grade, slot=slot)
        elif outcome == "rejected":
            g["attempts"] = max(0, g["attempts"] - 1)
            detail = str(event.get("detail", ""))
            g["rejects"] = g.get("rejects", 0) + 1
            if "없는 팔레트" in detail or ("드럼이 아님" in detail and g["rejects"] >= 3):
                self._finish(gid, "lost", detail, grade=grade, slot=-1)
            else:
                g.update(state="waiting", next_at=self.t + self.retry_s, detail=f"다시 보냄: {detail}")
        elif outcome == "plan_failed":
            g["state"], g["detail"] = "stand_in", f"궤적을 만들지 못함 ({event.get('detail', '')})"
        elif outcome == "not_grasped":
            if g["cancel"]:
                self._finish(gid, "aborted", "취소됨 (못 잡음)", grade=grade, slot=-1)
            elif g["attempts"] >= self.layout.max_attempts:
                g["state"], g["detail"] = "stand_in", f"{self.layout.max_attempts} 번 못 잡음"
            else:
                g.update(state="waiting", next_at=self.t, detail=f"못 잡음 -> 다시 ({g['attempts']}/{self.layout.max_attempts})")
        elif outcome == "dropped":
            self._finish(gid, "lost", "팔레트 자리에 놓지 못해 치움", grade=grade, slot=-1)

    def summary(self) -> Dict:
        out = super().summary()
        out.update(on_pallet={g: dict(sorted(v.items())) for g, v in self.book.placed.items()},
                   exchanges=dict(self.book.exchanges), exchange_at={g: round(t, 2) for g, t in self.exchange_at.items()})
        return out


class Arm2Logic(_ArmBase):
    """ARM #2 오버팩: 받침의 드럼과 적재 지점의 오버팩 중심을 재고 (위치 측정 커튼) pack 을 보냅니다.

    잰 값이 검증을 못 지나면 retry_s 뒤 다시, max_attempts 를 넘으면 맞춘 값(명목 자리에서 max_offset 안) 또는 PhysX 자세로.
    드럼 · 오버팩 위치가 검증되지 않았으면 (drop_release auto) 위에서 놓습니다. 못 잡으면 max_attempts 까지 다시,
    넘거나 궤적을 못 만들거나 오버팩에 못 넣으면 대역이 오버팩에 넣습니다 (stand_in_pack). 드럼을 지우지 않습니다.

    덮개가 있으면 (layout 의 repack.lid):
      - 재포장 상단 카메라가 잰 드럼이면 (measured 의 camera) 그 값으로도 위에서 놓을지 정하고 (발자국 틈이 모자람, 갈고리가 상한
        테두리를 피하지 못함, 윗면이 기움, 넣는 자리를 옮김: repack_runtime._drop_reason 과 같은 차례) pack 에 그대로 돌려줍니다.
      - 넣은 드럼: lid_ready 의 drum_view (PhysX 자세) 이 덮개에 걸리면 (drum_blocks_lid) 덮기 전에 대역이 바로 세웁니다 (straighten, 한 번).
      - 덮개 단계가 lid.give_up_s - 30 s 를 넘기면 그만두고 내보냅니다 (lid_give_up).
      - 덮개: units 의 lid_ready 를 받으면 lid 를 보냅니다 (넣기보다 먼저). lid_checked 가 어긋났다고 하면 lid.max_attempts 번까지,
        덮개가 lid.regrasp_tilt_deg 보다 기울지 않았으면 다시 lid_ready 를 기다려 덮고, 아니면 대역 (lid_stand_in). ARM #2 를 못
        쓰거나 덮개 궤적을 못 만들어도 대역입니다.
    """
    prefix = "a2"

    def __init__(self, layout, retry_s: float = 1.0):
        super().__init__(retry_s)
        self.layout = layout
        self.units: Dict[int, Dict] = {}
        self.units_recovered = 0                        # arm2/state 의 목록으로 메꾼 units 일

    def on_state(self, state: Dict) -> None:
        super().on_state(state)
        self._sync_units(state.get("units"))

    def _sync_units(self, units) -> None:
        """arm2/state (5 Hz) 의 오버팩 목록으로 놓친 units 일을 메꿉니다. 재생을 시작하자마자 보낸 일 (첫 오버팩의 at_load 등) 은
        ROS 2 연결이 맺어지기 전이라 사라질 수 있습니다. 차례가 앞으로 간 것만 받습니다 (늦게 온 목록이 되돌리지 않게)."""
        if not isinstance(units, list):
            return
        for item in units:
            try:
                unit, state = int(item["unit"]), str(item.get("state"))
            except (KeyError, TypeError, ValueError):
                continue
            want = UNIT_ORDER.get(state)
            u = self.units.get(unit)
            if want is None or (u is not None and want <= UNIT_ORDER.get(u["state"], -1)):
                continue
            self.on_unit(dict(event=state, unit=unit, t=self.t, drum=item.get("drum")))
            if state != "infeed":
                self.units_recovered += 1
                self.log.append(f"오버팩 #{unit} {state}: units 일을 받지 못해 arm2/state 의 목록으로 메꿈")

    # ------------------------------------------------------------------ 오버팩 팔레트
    def on_unit(self, event: Dict) -> None:
        self._time(event)
        unit, kind = int(event["unit"]), str(event.get("event"))
        u = self.units.setdefault(unit, dict(unit=unit, state="infeed", at_load=None, located=None, tries=0, next_at=0.0,
                                             locating=None, drum=None, lid=None, lid_why="", lid_next_at=0.0, lid_jobs=0,
                                             lid_by=None, filled_at=None, drum_view=None, straightened=None, gave_up=False))
        if kind == "at_load":
            u.update(state="at_load", at_load=self.t, located=None, tries=0, next_at=self.t + self.layout.settle)
        elif kind == "filled":
            u.update(state="filled", drum=event.get("drum"), filled_at=self.t)
        elif kind == "lid_ready":                       # 덮을 때 (드럼이 가라앉음 · 어긋나 다시 덮을 때)
            u["drum_view"] = event.get("drum_view")      # drum 은 드럼 번호 (units 의 다른 일과 같음)
            if event.get("straightened"):
                u["straightened"] = event["straightened"]
            if u["lid"] in (None, "retry", "ready"):    # 대역으로 정했거나 보낸 작업이 있으면 그대로
                u["lid"] = "ready"
        elif kind == "lid_on":
            u.update(lid="on", lid_by=event.get("lid_by"))
            if event.get("problem"):
                self.log.append(f"오버팩 #{unit} 덮개 단계를 그만둠: {event['problem']}")
        elif kind in ("outbound", "docked"):
            u["state"] = kind
        elif kind in ("shipped", "dropped"):
            self.units.pop(unit, None)

    def ready_unit(self, located: bool = True) -> Optional[Dict]:
        return next((u for u in sorted(self.units.values(), key=lambda u: u["unit"])
                     if u["state"] == "at_load" and u["drum"] is None and (u["located"] is not None or not located)), None)

    def _fallback(self, kind: str, event: Dict) -> Tuple[List[float], str]:
        """검증을 못 지난 측정: 맞춘 값이 명목 자리에서 max_offset 안이면 그것, 아니면 PhysX 자세."""
        spec = self.layout.locator.get(kind) or {}
        xy = event.get("xy")
        nominal = spec.get("nominal_xy")
        if xy is not None and nominal is not None and math.hypot(xy[0] - nominal[0], xy[1] - nominal[1]) <= float(spec["max_offset_m"]):
            return [float(v) for v in xy], "locator_unverified"
        return [float(v) for v in event["physx_xy"]], "physx_fallback"

    def _max_tries(self, kind: str) -> Tuple[int, float]:
        spec = self.layout.locator.get(kind) or {}
        return int(spec.get("max_attempts", 1)), float(spec.get("retry_s", self.retry_s))

    def drop_reason(self, found: Dict, op: Dict) -> Optional[str]:
        """위에서 놓을 이유 (None = 바닥까지 내려 놓음). found = 받침 드럼 측정 (camera 는 상단 카메라가 잰 값), op = 오버팩 측정."""
        mode = self.layout.drop_release
        if mode == "never":
            return None
        if mode == "always":
            return "drop_release: always"
        if found["source"] in UNVERIFIED:
            return "드럼 단면이 원통 검증을 못 지남"
        if op["source"] in UNVERIFIED:
            return "오버팩 위치를 검증하지 못함"
        camera = found.get("camera") or {}
        if camera.get("tight"):                         # 드럼 발자국과 오버팩 안벽의 틈이 모자람
            return f"드럼 발자국과 오버팩 안벽의 틈 {float(camera.get('margin_mm') or 0.0):.0f} mm"
        if camera.get("hooks_on_damage"):               # 갈고리가 상한 테두리를 피하지 못해 기울어 매달릴 수 있음
            return "갈고리가 상한 테두리를 피하지 못함"
        if camera.get("leaning"):                       # 윗면이 기운 드럼 (Isaac Sim 이 입구 안으로 내려 낮게 놓음)
            return LEAN_DROP_REASON
        if camera.get("shifted"):                       # 공구가 입구 가운데가 아니면 갈고리가 입구 안으로 못 내려감
            return f"넣는 자리를 {float(camera.get('shift_mm') or 0.0):.0f} mm 옮김"
        return None

    def _lid_jobs(self) -> List[Dict]:
        """덮개: 덮을 오버팩에 lid, 대역으로 정한 오버팩에 lid_stand_in. ARM #2 작업은 한 번에 하나."""
        jobs: List[Dict] = []
        lid = self.layout.lid or {}
        for u in sorted(self.units.values(), key=lambda u: u["unit"]):
            if (lid and u["state"] == "filled" and u["filled_at"] is not None and not u["gave_up"]
                    and u["lid"] not in ("on", "gone") and self.t >= u["lid_next_at"]
                    and self.t >= u["filled_at"] + float(lid.get("give_up_s", 300.0)) - LID_GIVE_UP_MARGIN_S):
                limit = float(lid.get("give_up_s", 300.0)) - LID_GIVE_UP_MARGIN_S
                job = self._job(None, "lid_give_up", unit=u["unit"], why=f"덮개를 {limit:.0f} s 안에 덮지 못함 (단계 {u['lid']})")
                self.jobs[job["job"]]["unit"] = u["unit"]
                u["gave_up"] = True
                jobs.append(job)
                continue
            if u["lid"] not in ("ready", "stand_in") or self.t < u["lid_next_at"]:
                continue
            why = None if u["lid"] != "ready" or u["straightened"] else drum_blocks_lid(u["drum_view"], lid.get("drum_block"))
            if why is not None:                         # 넣은 드럼이 덮개에 걸림: 덮기 전에 대역이 바로 세움 (ARM #2 는 안 씀)
                job = self._job(None, "straighten", unit=u["unit"], why=why)
                self.jobs[job["job"]]["unit"] = u["unit"]
                u["lid"] = "straightening"
                jobs.append(job)
                continue
            if u["lid"] == "ready" and self.robot["failed"] is not None:
                u["lid"], u["lid_why"] = "stand_in", f"ARM #2 를 쓰지 못함: {self.robot['failed']}"
            if u["lid"] == "stand_in":
                job = self._job(None, "lid_stand_in", unit=u["unit"], why=u["lid_why"] or "arm2 노드")
            elif self._robot_free() and not jobs:
                u["lid_jobs"] += 1
                job = self._job(None, "lid", unit=u["unit"])
            else:
                continue
            self.jobs[job["job"]]["unit"] = u["unit"]
            u["lid"] = "sent"
            jobs.append(job)
        return jobs

    def _on_lid(self, event: Dict) -> None:
        outcome = event.get("outcome")
        self._time(event)
        info = self.jobs.get(str(event.get("job")))
        if outcome != "started":
            self.jobs.pop(str(event.get("job")), None)
        unit = event.get("unit") if event.get("unit") is not None else (info or {}).get("unit")
        u = None if unit is None else self.units.get(int(unit))
        if u is None:
            return
        detail = str(event.get("detail") or "")
        lid = self.layout.lid or {}
        if event.get("op") == "straighten":
            if outcome == "straightened":                # 가라앉은 뒤 Isaac Sim 이 다시 lid_ready 를 알림
                u.update(lid="retry", straightened=detail or "straightened")
                self.log.append(f"오버팩 #{u['unit']} 덮개: 넣은 드럼이 걸려 대역이 바로 세움 ({detail})")
            else:                                       # 세우지 못함: 그대로 덮어 보고 덮은 뒤 확인에 맡김
                u.update(lid="ready", straightened=f"세우지 못함: {detail}", lid_next_at=self.t + self.retry_s)
                self.log.append(f"오버팩 #{u['unit']} 덮개: 드럼을 세우지 못함 ({detail}) -> 그대로 덮음")
            return
        if event.get("op") == "lid_give_up":
            if outcome == "gave_up":
                u["lid"] = "gone"                       # lid_on (problem) 을 기다림
                self.log.append(f"오버팩 #{u['unit']} 덮개 단계를 그만둠: {detail}")
            elif "옮기는 중" in detail:                  # ARM #2 가 덮개를 옮기는 한 바퀴가 끝난 뒤 다시
                u.update(gave_up=False, lid_next_at=self.t + self.retry_s)
            return
        if outcome == "started":
            u["lid"] = "moving"
        elif outcome == "stand_in":
            u["lid"] = "stand_in_done"
            self.log.append(f"오버팩 #{u['unit']} 덮개: 대역이 덮음 ({u['lid_why'] or '-'})")
        elif outcome == "lid_checked":
            attempts, tilt = int(event.get("attempts", 1)), event.get("tilt_deg")
            if event.get("ok"):
                u["lid"] = "checked"
                self.log.append(f"오버팩 #{u['unit']} 덮개: ARM #2 가 덮음 (시도 {attempts})")
            elif (attempts < int(lid.get("max_attempts", 1)) and tilt is not None
                  and float(tilt) <= float(lid.get("regrasp_tilt_deg", 0.0)) and self.robot["failed"] is None):
                u["lid"] = "retry"                      # Isaac Sim 이 lid.settle_s 뒤 다시 lid_ready 를 알림
                self.log.append(f"오버팩 #{u['unit']} 덮개: 어긋남 ({detail}) -> 다시 집어 덮음 ({attempts}/{lid.get('max_attempts')})")
            else:
                u["lid"], u["lid_why"] = "stand_in", f"ARM #2 가 {attempts} 번 덮은 자리가 허용치 밖 ({detail})"
                self.log.append(f"오버팩 #{u['unit']} 덮개: {u['lid_why']} -> 대역")
        elif outcome == "failed":
            u["lid"], u["lid_why"] = "stand_in", detail or "ARM #2 가 덮개를 집지 못함"
            self.log.append(f"오버팩 #{u['unit']} 덮개: {u['lid_why']} -> 대역")
        elif outcome == "rejected":
            if "ARM #2 를 쓰지 못함" in detail:
                u["lid"], u["lid_why"] = "stand_in", detail
            elif "그만둠" in detail or "오버팩이 아님" in detail:
                u["lid"] = "gone"                       # Isaac Sim 이 덮개 단계를 끝냄 (seal.give_up_s 등)
            elif event.get("op") == "lid" and "때가 아님" in detail:
                u["lid"] = "retry"                      # 덮을 때가 되면 Isaac Sim 이 lid_ready 를 알림
            elif event.get("op") == "lid_stand_in" and "때가 아님" in detail and "lid_move" not in detail:
                u["lid"] = "gone"                       # 이미 덮었거나 확인 중 (lid_on 을 기다림)
            else:                                       # ARM #2 준비 중 · 덮개를 옮기는 중: 잠시 뒤 다시
                u["lid"] = "stand_in" if event.get("op") == "lid_stand_in" else "ready"
                u["lid_next_at"] = self.t + self.retry_s

    # ------------------------------------------------------------------ 작업
    def step(self, t: Optional[float] = None) -> List[Dict]:
        if t is not None:
            self.t = max(self.t, float(t))
        jobs: List[Dict] = self._lid_jobs()            # 덮개가 넣기보다 먼저 (Isaac Sim 안의 제어기와 같은 차례)
        if any(job["op"] == "lid" for job in jobs):
            return jobs
        for u in self.units.values():                   # 적재 지점에 선 빈 오버팩의 중심 재기
            if u["state"] == "at_load" and u["located"] is None and u["locating"] is None and self.t >= u["next_at"]:
                job = self._job(None, "locate_overpack", unit=u["unit"])
                u["locating"] = job["job"]
                self.jobs[job["job"]]["unit"] = u["unit"]
                jobs.append(job)
        gid = self._current()
        if gid is None:
            return jobs
        g = self.goals[gid]
        goal = g["goal"]
        if g["job"] is not None or self.t < g["next_at"]:
            return jobs
        index = goal["drum_index"]
        if self.robot["failed"] is not None and g["state"] in ("waiting", "pack"):
            g["state"], g["detail"] = "stand_in", f"ARM #2 를 쓰지 못함: {self.robot['failed']}"
        if g["state"] == "waiting":
            if self.t < g["submitted_at"] + self.layout.settle:
                g["detail"] = "받침에서 드럼이 가라앉기를 기다림"
            elif not self._robot_free():
                g["detail"] = "ARM #2 기다림" + (" (비상 정지)" if self.robot["estop"] else "")
            elif self.ready_unit() is None:
                g["detail"] = "빈 오버팩 기다림 (적재 지점 · 위치 측정)"
            else:
                g.setdefault("locate_tries", 0)
                g["state"], g["detail"] = "locating", "받침 드럼 위치 측정"
                jobs.append(self._job(gid, "locate_drum", index=index))
                return jobs
        if g["state"] == "pack":
            unit = self.ready_unit()
            if unit is None or not self._robot_free():
                g["detail"] = "빈 오버팩 · ARM #2 기다림"
                return jobs
            found = g["found"]
            op = unit["located"]
            drop = self.drop_reason(found, op)
            unit["drum"] = index                        # units 의 filled 보다 먼저 다른 목표가 잡지 않게
            g.update(attempts=g["attempts"] + 1, state="moving", unit=unit["unit"],
                     detail=f"오버팩 #{unit['unit']} 에 넣는 중" + (f" (위에서 놓음: {drop})" if drop else ""))
            jobs.append(self._job(gid, "pack", index=index, unit=unit["unit"], drum_xy=found["xy"], overpack_xy=op["xy"],
                                  drop=drop, pick_source=found["source"], op_source=op["source"],
                                  pick_error_mm=found.get("error_mm"), op_error_mm=op.get("error_mm"),
                                  camera=found.get("camera")))
        elif g["state"] == "stand_in":
            unit = self.ready_unit(located=False)
            if unit is None:
                g["detail"] = f"{g['detail'].split(' -> ')[0]} -> 빈 오버팩 기다림 (대역)"
                return jobs
            unit["drum"] = index
            g["unit"] = unit["unit"]
            jobs.append(self._job(gid, "stand_in_pack", index=index, unit=unit["unit"], why=g["detail"].split(" -> ")[0]))
        return jobs

    def on_event(self, event: Dict) -> None:
        outcome = event.get("outcome")
        if event.get("op") in ("lid", "lid_stand_in", "straighten", "lid_give_up"):
            self._on_lid(event)
            return
        if event.get("op") == "locate_overpack":
            self._time(event)
            info = self.jobs.pop(str(event.get("job")), None)
            unit = event.get("unit") if event.get("unit") is not None else (info or {}).get("unit")
            u = None if unit is None else self.units.get(int(unit))
            if u is None:
                return
            u["locating"] = None
            max_tries, retry = self._max_tries("overpack")
            if outcome == "measured" and event.get("ok"):
                u["located"] = dict(xy=[float(v) for v in event["xy"]], source=str(event.get("source", "locator")),
                                    error_mm=event.get("error_mm"))
            elif outcome == "measured":
                u["tries"] += 1
                if u["tries"] >= max_tries:
                    xy, source = self._fallback("overpack", event)
                    u["located"] = dict(xy=xy, source=source, error_mm=event.get("error_mm"))
                    self.log.append(f"오버팩 #{u['unit']} 위치를 {max_tries} 번 검증하지 못함 -> {source}")
                else:
                    u["next_at"] = self.t + retry
            else:
                u["next_at"] = self.t + retry
            return
        gid, info = self._take(event)
        if gid is None:
            return
        g = self.goals[gid]
        op = info["op"]
        if outcome == "started":
            return
        if op in ("pack", "stand_in_pack") and outcome not in ("placed", "stand_in_packed"):
            self._release_unit(g, int(g["goal"]["drum_index"]))
        if op == "locate_drum":
            max_tries, retry = self._max_tries("stand")
            if outcome == "measured" and event.get("ok"):
                g["found"] = dict(xy=[float(v) for v in event["xy"]], source=str(event.get("source", "locator")),
                                  error_mm=event.get("error_mm"), camera=event.get("camera"))
                g["state"], g["locate_tries"] = "pack", 0
            elif outcome == "measured":
                g["locate_tries"] = g.get("locate_tries", 0) + 1
                if g["locate_tries"] >= max_tries:
                    xy, source = self._fallback("stand", event)
                    g["found"] = dict(xy=xy, source=source, error_mm=event.get("error_mm"))
                    g["state"], g["locate_tries"] = "pack", 0
                    g["detail"] = f"받침 위치를 {max_tries} 번 검증하지 못함 ({event.get('reason', '')}) -> {source}"
                else:
                    g.update(state="waiting", next_at=self.t + retry, detail=f"위치 측정 실패 ({event.get('reason', '')}) -> 다시")
            else:
                detail = str(event.get("detail", ""))
                g["rejects"] = g.get("rejects", 0) + 1
                if "드럼이 아님" in detail and g["rejects"] >= 3:
                    self._finish(gid, "lost", detail, unit=-1)
                else:
                    g.update(state="waiting", next_at=self.t + self.retry_s, detail=f"다시: {detail}")
            return
        if op == "stand_in_pack":
            if outcome == "stand_in_packed":
                self._finish(gid, "stand_in_packed", g["detail"].split(" -> ")[0] or "대역이 넣음", unit=int(event.get("unit", -1)))
            else:
                detail = str(event.get("detail", ""))
                if "없는 드럼" in detail:
                    self._finish(gid, "lost", detail, unit=-1)
                else:
                    g["next_at"] = self.t + self.retry_s
            return
        # pack
        if outcome == "placed":
            self._finish(gid, "placed", f"오버팩 #{event.get('unit')}", unit=int(event.get("unit", -1)))
        elif outcome == "rejected":
            g["attempts"] = max(0, g["attempts"] - 1)
            detail = str(event.get("detail", ""))
            if "드럼이 아님" in detail:
                self._finish(gid, "lost", detail, unit=-1)
            else:
                g.update(state="pack", next_at=self.t + self.retry_s, detail=f"다시 보냄: {detail}")
        elif outcome == "plan_failed":
            g["state"], g["detail"] = "stand_in", f"궤적을 만들지 못함 ({event.get('detail', '')})"
        elif outcome == "not_grasped":
            if g["attempts"] >= self.layout.max_attempts:
                g["state"], g["detail"] = "stand_in", f"{self.layout.max_attempts} 번 못 잡음"
            else:                                       # 다시 잽니다 (드럼이 밀렸을 수 있음)
                g.update(state="waiting", detail=f"못 잡음 -> 다시 ({g['attempts']}/{self.layout.max_attempts})")
        elif outcome == "not_placed":
            g["state"], g["detail"] = "stand_in", "ARM #2 가 오버팩에 넣지 못함"

    def _release_unit(self, g: Dict, index: int) -> None:
        u = self.units.get(g.get("unit")) if g.get("unit") is not None else None
        if u is not None and u["drum"] == index:
            u["drum"] = None

    def summary(self) -> Dict:
        out = super().summary()
        out["units_recovered"] = self.units_recovered
        out["units"] = [dict(unit=u["unit"], state=u["state"], drum=u["drum"], lid=u["lid"], lid_by=u["lid_by"],
                             located=None if u["located"] is None else u["located"]["source"]) for u in self.units.values()]
        return out
