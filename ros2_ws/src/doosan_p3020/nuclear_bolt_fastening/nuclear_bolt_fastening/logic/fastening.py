"""ARM #3 볼트 체결 노드의 판단 (rclpy 없이): 오버팩 하나의 체결 목표 -> Isaac Sim 에 보낼 작업, 결과 -> 다음 일.

  layout = parse_layout(text)              # Isaac Sim 의 /intake/sim/layout (bolts 부분이 없으면 None)
  logic = FasteningLogic(layout)
  gid = logic.submit(dict(unit=3, drum_index=12))   # conveyor 노드의 IntakeArmTask (task fasten)
  jobs = logic.step()                      # Isaac Sim 의 arm3/job 으로 보낼 작업
  logic.on_event(e), logic.on_seal(e), logic.on_state(s)     # arm3/events, seal, arm3/state
  logic.result(gid), logic.feedback(gid)

작업 (Isaac Sim 의 lid_seal_runtime.LidSealer 가 실행):
  fasten {job, unit, bolt}      볼트 하나를 조임. 결과는 arm3/events 의 bolt_done (seated, 머리 높이 차, 토크, 정지 이유)
  finish {job, unit, problem}   쉬는 자세로 돌아가 오버팩을 내보냄. 결과는 seal 의 finished (sealed, 조인 볼트 수)

판단:
  - 볼트는 Isaac Sim 이 알려 준 대각 순서(order)대로 조입니다.
  - 체결 높이에 앉지 않은 볼트(seated false: 토크 감지 없이 시간 초과, 머리가 뜸)는 bolt_max_attempts 번까지 다시 조입니다.
  - 그래도 안 되면 그 볼트는 남기고 다음 볼트로 갑니다. 다 돌면 finish (못 조인 볼트를 problem 에 남김).
  - give_up_s 를 넘기면 하던 볼트가 끝난 뒤 finish 로 그만둡니다 (Isaac Sim 의 seal.give_up_s 보다 먼저).
  - ARM #3 을 쓰지 못하면 (articulation 실패) 바로 finish. 비상 정지 중에는 새 작업을 보내지 않습니다.
Isaac Sim 이 스스로 그만두고 내보내면 (seal.give_up_s) seal 의 finished 로 결과를 냅니다.
원래 규칙은 isaacsim/scene/conveyor_diverter/lid_seal_runtime.py 의 _bolt_sequence 입니다 (--control local 이 씀).
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class Arm3Layout:
    robot_path: str
    bolt_count: int
    order: Tuple[int, ...]
    thread: str
    pitch: float
    rpm: float
    torque: float
    bolt_timeout: float
    seated_within: float
    stop_settle: float
    give_up: float


def parse_layout(text: str) -> Optional[Arm3Layout]:
    """Isaac Sim 의 layout JSON -> Arm3Layout. bolts 부분을 ROS 2 에 넘기지 않았으면 None."""
    data = json.loads(text)
    if "bolts" not in (data.get("parts") or ()) or not data.get("arm3"):
        return None
    d = data["arm3"]
    out = Arm3Layout(robot_path=str(d.get("robot_path", "")), bolt_count=int(d["bolt_count"]),
                     order=tuple(int(k) for k in d["order"]), thread=str(d.get("thread", "")), pitch=float(d.get("pitch_m", 0.0)),
                     rpm=float(d.get("rpm", 0.0)), torque=float(d.get("torque_nm", 0.0)), bolt_timeout=float(d["bolt_timeout_s"]),
                     seated_within=float(d["seated_within_m"]), stop_settle=float(d.get("stop_settle_s", 0.0)),
                     give_up=float(d["give_up_s"]))
    if sorted(out.order) != list(range(out.bolt_count)):
        raise ValueError(f"arm3.order 는 0..{out.bolt_count - 1} 을 한 번씩: {list(out.order)}")
    return out


class FasteningLogic:
    def __init__(self, layout: Arm3Layout, *, bolt_max_attempts: int = 2, retry_s: float = 1.0,
                 give_up_s: Optional[float] = None):
        if bolt_max_attempts < 1:
            raise ValueError("bolt_max_attempts 는 1 이상입니다")
        self.layout = layout
        self.bolt_max_attempts = int(bolt_max_attempts)
        self.retry_s = float(retry_s)
        # 노드가 먼저 그만둡니다 (Isaac Sim 의 seal.give_up_s 는 마지막 안전장치)
        self.give_up = float(give_up_s) if give_up_s else max(30.0, layout.give_up - 30.0)
        self.t = 0.0
        self.robot = dict(ready=False, failed=None, busy=False, estop=False, parked=True, paused=False)
        self.goals: Dict[int, Dict] = {}
        self.queue: List[int] = []
        self.jobs: Dict[str, int] = {}                      # 보낸 작업 번호 -> 목표
        self.finished_units: Dict[int, Dict] = {}           # 목표보다 먼저 온 finished (Isaac Sim 이 스스로 그만둔 경우)
        self._next_goal = 0
        self._next_job = 0
        self.sent = 0
        self.log: List[str] = []

    # ------------------------------------------------------------------ 받기
    def on_state(self, state: Dict) -> None:
        self.t = max(self.t, float(state.get("t", self.t)))
        for key in ("ready", "failed", "busy", "estop", "parked", "paused"):
            if key in state:
                self.robot[key] = state[key]

    def _time(self, event: Dict) -> None:
        self.t = max(self.t, float(event.get("t", self.t)))

    # ------------------------------------------------------------------ 목표
    def submit(self, goal: Dict) -> int:
        self._next_goal += 1
        gid = self._next_goal
        unit = int(goal["unit"])
        self.goals[gid] = dict(goal=dict(goal, unit=unit), state="waiting", started_at=self.t, next_at=self.t, job=None,
                               attempts={k: 0 for k in self.layout.order}, seated={}, records={}, problem=None,
                               cancel=False, result=None, detail="", jobs_sent=0)
        self.queue.append(gid)
        done = self.finished_units.pop(unit, None)
        if done is not None:
            self._finish_goal(gid, done)
        return gid

    def cancel(self, gid: int) -> bool:
        """취소: 하던 볼트가 끝나면 finish 로 내보냅니다 (오버팩을 정지 지점에 둔 채 끝내지 않음)."""
        g = self.goals.get(gid)
        if g is None or g["result"] is not None:
            return False
        g["cancel"] = True
        return True

    def result(self, gid: int) -> Optional[Dict]:
        g = self.goals.get(gid)
        return None if g is None else g["result"]

    def feedback(self, gid: int) -> Dict:
        g = self.goals.get(gid) or {}
        seated = sum(bool(v) for v in (g.get("seated") or {}).values())
        return dict(state=str(g.get("state", "")), phase=str(g.get("phase", "")), attempt=seated, detail=str(g.get("detail", "")))

    def _current(self) -> Optional[int]:
        return self.queue[0] if self.queue else None

    def _job(self, gid: int, op: str, **fields) -> Dict:
        self._next_job += 1
        job_id = f"a3-{self._next_job}"
        self.jobs[job_id] = gid
        g = self.goals[gid]
        g["job"] = job_id
        g["jobs_sent"] += 1
        self.sent += 1
        return dict(job=job_id, op=op, unit=g["goal"]["unit"], **fields)

    def _next_bolt(self, g: Dict) -> Optional[int]:
        return next((k for k in self.layout.order
                     if not g["seated"].get(k) and g["attempts"][k] < self.bolt_max_attempts), None)

    def _finish_job(self, gid: int, problem: Optional[str]) -> Dict:
        g = self.goals[gid]
        g.update(state="finishing", problem=problem, phase="", detail="쉬는 자세로 돌아가 내보냄" + (f" ({problem})" if problem else ""))
        return self._job(gid, "finish", problem=problem)

    def step(self, t: Optional[float] = None) -> List[Dict]:
        if t is not None:
            self.t = max(self.t, float(t))
        gid = self._current()
        if gid is None:
            return []
        g = self.goals[gid]
        if g["job"] is not None or g["state"] in ("finishing", "parked") or self.t < g["next_at"]:
            return []
        if self.robot["failed"] is not None:
            return [self._finish_job(gid, f"ARM #3 을 쓰지 못함 ({self.robot['failed']})")]
        if g["cancel"]:
            return [self._finish_job(gid, "취소됨")]
        if self.robot["estop"]:
            g["detail"] = "비상 정지: 기다림"
            return []
        if not self.robot["ready"] or self.robot["busy"]:
            g["detail"] = "ARM #3 기다림" + ("" if self.robot["ready"] else " (준비 중)")
            return []
        if self.t - g["started_at"] > self.give_up:
            return [self._finish_job(gid, self._problem(g, f"{self.give_up:.0f} s 안에 다 조이지 못함"))]
        k = self._next_bolt(g)
        if k is None:
            return [self._finish_job(gid, self._problem(g))]
        g["attempts"][k] += 1
        g.update(state="fastening", phase=f"볼트 {k}",
                 detail=f"볼트 {k} 조임" + (f" (다시 {g['attempts'][k]}/{self.bolt_max_attempts})" if g["attempts"][k] > 1 else ""))
        return [self._job(gid, "fasten", bolt=k)]

    def _problem(self, g: Dict, why: Optional[str] = None) -> Optional[str]:
        left = [k for k in self.layout.order if not g["seated"].get(k)]
        parts = ([why] if why else []) + ([f"볼트 {left} 를 조이지 못함"] if left else [])
        return ", ".join(parts) or None

    # ------------------------------------------------------------------ Isaac Sim 의 결과
    def on_event(self, event: Dict) -> None:
        self._time(event)
        outcome = event.get("outcome")
        gid = self.jobs.get(str(event.get("job")))
        if gid is None or self.goals[gid]["result"] is not None:
            return
        g = self.goals[gid]
        if outcome == "started":
            return
        self.jobs.pop(str(event.get("job")), None)
        g["job"] = None
        if outcome == "bolt_done":
            k = int(event["bolt"])
            seated = bool(event.get("seated"))
            g["seated"][k] = seated
            g["records"][k] = event.get("record") or {}
            rec = g["records"][k]
            if not seated:
                self.log.append(f"오버팩 #{g['goal']['unit']} 볼트 {k} 가 체결 높이에 앉지 않음 "
                                f"({rec.get('stopped_by')}, 머리 {rec.get('head_error_mm')} mm)")
        elif outcome == "parked":
            g["state"] = "parked"                         # seal 의 finished 를 기다림
        elif outcome == "rejected":
            if event.get("op") == "fasten" and event.get("bolt") is not None:
                g["attempts"][int(event["bolt"])] = max(0, g["attempts"][int(event["bolt"])] - 1)
            if event.get("op") == "finish":
                g["state"] = "waiting"
            g.update(next_at=self.t + self.retry_s, detail=f"다시 보냄: {event.get('detail', '')}")
        elif outcome == "failed":
            if event.get("op") == "finish":
                g["state"] = "waiting"
            g.update(next_at=self.t + self.retry_s, detail=f"ARM #3 동작 실패: {event.get('detail', '')}")
            self.log.append(f"오버팩 #{g['goal']['unit']} {event.get('op')} 실패: {event.get('detail', '')}")

    def on_seal(self, event: Dict) -> None:
        """seal 토픽: at_seal_stop · finished · released. finished 면 그 오버팩의 목표를 끝냅니다."""
        self._time(event)
        if event.get("event") != "finished":
            return
        unit = int(event["unit"])
        gid = next((i for i in self.queue if self.goals[i]["goal"]["unit"] == unit), None)
        if gid is None:
            self.finished_units[unit] = dict(event)
            return
        self._finish_goal(gid, event)

    def _finish_goal(self, gid: int, event: Dict) -> None:
        g = self.goals[gid]
        sealed = bool(event.get("sealed"))
        seated = int(event.get("bolts_seated", sum(bool(v) for v in g["seated"].values())))
        problem = event.get("problem") or g["problem"]
        g["result"] = dict(outcome="sealed" if sealed else "partial", attempts=g["jobs_sent"], unit=g["goal"]["unit"],
                           bolts_seated=seated, detail=f"볼트 {seated}/{self.layout.bolt_count}" + (f", {problem}" if problem else ""))
        g["state"] = "done"
        for job, owner in list(self.jobs.items()):
            if owner == gid:
                self.jobs.pop(job)
        g["job"] = None
        if gid in self.queue:
            self.queue.remove(gid)
        self.log.append(f"오버팩 #{g['goal']['unit']}: {g['result']['outcome']} ({g['result']['detail']})")

    def summary(self) -> Dict:
        done = [g["result"] for g in self.goals.values() if g["result"] is not None]
        return dict(t=round(self.t, 3), robot=dict(self.robot), queue=[self.goals[i]["goal"]["unit"] for i in self.queue],
                    sealed=sum(r["outcome"] == "sealed" for r in done), partial=sum(r["outcome"] == "partial" for r in done),
                    jobs_sent=self.sent, give_up_s=self.give_up, bolt_max_attempts=self.bolt_max_attempts)
