"""goal_nav 노드의 판단 (rclpy 없이): 액션 목표 하나 = Isaac Sim 목표 id 하나 (Job).

Isaac Sim (isaacsim/forklift_c/goal_nav/ros_link.py) 이 내는 events · state · reply · destinations (std_msgs/String JSON) 로
Job 상태를 바꾸고, 액션 피드백 · 결과 값을 만듭니다. 명령 JSON 꼴은 isaacsim/forklift_c/goal_nav/command_link.py 와 같습니다.

끝나는 경우
  arrived · failed · preempted · cancelled   Isaac Sim 이 알린 그대로
  failed                                      Isaac Sim 이 명령을 거절 (모르는 목적지 등, reply 의 ok false)
  lost                                        Isaac Sim 이 명령을 받았다고 알리지 않음 (accept_timeout_s),
                                              상태가 오지 않음 (sim_timeout_s), 상태에 이 목표가 없음 (unknown_grace_s, 다시 띄운 경우)
"""
from __future__ import annotations

from dataclasses import dataclass, field
import itertools
import json
import math
from typing import Dict, List, Optional, Sequence, Tuple
import uuid

FINISH = ("arrived", "failed", "preempted", "cancelled")
PROGRESS = ("accepted", "queued", "stopping", "planning", "planned", "driving")
NAN = float("nan")


def parse_json(text) -> Optional[Dict]:
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return None
    return d if isinstance(d, dict) else None


def goal_command(destination: str, pose: Sequence[float], queue: bool, job_id: str) -> Dict:
    """액션 목표 -> Isaac Sim 명령 JSON (goto | queue). 잘못된 목표면 ValueError."""
    cmd: Dict = {"cmd": "queue" if queue else "goto", "id": job_id}
    name = (destination or "").strip()
    if name:
        cmd["goal"] = name
        return cmd
    p = [float(v) for v in (pose or [])]
    if len(p) != 3 or not all(math.isfinite(v) for v in p):
        raise ValueError("destination 이 비면 pose 는 [x, y, heading_deg] 세 수여야 합니다")
    cmd["pose"] = p
    return cmd


def check_goal(destination: str, pose: Sequence[float], known: Optional[Sequence[str]]) -> Optional[str]:
    """거절할 까닭 (받을 수 있으면 None). known: Isaac Sim 이 알린 목적지 이름 (아직 모르면 None, 그때 이름은 Isaac Sim 이 판단)."""
    try:
        goal_command(destination, pose, False, "check")
    except ValueError as e:
        return str(e)
    name = (destination or "").strip()
    if name and known is not None and name not in known:
        return f"모르는 목적지 {name!r} (목적지: {', '.join(known)})"
    return None


def yaw_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """z 축 회전 yaw (rad) -> (x, y, z, w)."""
    return 0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw)


@dataclass
class Job:
    id: str
    label: str
    created: float
    state: str = "sent"                     # sent (보냄, 아직 답 없음) -> PROGRESS 중 하나
    detail: str = ""
    seen: bool = False                      # Isaac Sim 이 받았다고 알림 (accepted · queued)
    queue_ahead: int = 0
    path_length_m: float = 0.0
    path: List = field(default_factory=list)
    done: Optional[Dict] = None             # 끝난 결과 (result())
    cancel_sent: bool = False
    missing_since: Optional[float] = None


class JobBook:
    def __init__(self, *, accept_timeout_s: float = 10.0, sim_timeout_s: float = 10.0, unknown_grace_s: float = 3.0,
                 prefix: str = "ros"):
        self.accept_timeout_s = float(accept_timeout_s)
        self.sim_timeout_s = float(sim_timeout_s)
        self.unknown_grace_s = float(unknown_grace_s)
        self.prefix = prefix
        self.jobs: Dict[str, Job] = {}
        self.state: Optional[Dict] = None
        self.state_time: Optional[float] = None
        self.destinations: Optional[List[Dict]] = None
        self._n = itertools.count(1)
        self._tag = uuid.uuid4().hex[:6]            # 노드를 다시 띄워도 id 가 겹치지 않게

    # ---------------- 목표 ----------------
    def new_job(self, label: str, now: float) -> Job:
        job = Job(id=f"{self.prefix}-{self._tag}-{next(self._n)}", label=str(label), created=float(now))
        self.jobs[job.id] = job
        return job

    def remove(self, job_id: str) -> None:
        self.jobs.pop(job_id, None)

    def pending(self) -> List[Job]:
        return [j for j in self.jobs.values() if j.done is None]

    def finish(self, job: Job, outcome: str, detail: str = "", ev: Optional[Dict] = None) -> None:
        if job.done is not None:
            return
        ev = ev or {}
        pe = ev.get("pose_err") or {}
        r = ev.get("result") or {}
        pose = (self.state or {}).get("pose")
        job.done = {
            "outcome": outcome, "detail": detail,
            "final_pose": [float(v) for v in pose] if pose else [],
            "lateral_err_m": _num(pe.get("lateral_m")), "along_err_m": _num(pe.get("along_m")),
            "heading_err_deg": _num(pe.get("heading_deg")), "path_length_m": float(job.path_length_m),
            "drive_time_s": _num(r.get("time_s", ev.get("drive_s"))), "cte_rms_m": _num(r.get("cte_rms_m")),
        }
        job.state = outcome

    # ---------------- Isaac Sim 이 낸 것 ----------------
    def sim_alive(self, now: float) -> bool:
        return self.state_time is not None and now - self.state_time <= self.sim_timeout_s

    def known_names(self) -> Optional[List[str]]:
        if self.destinations is None:
            return None
        return [str(d.get("name")) for d in self.destinations]

    def on_destinations(self, msg: Optional[Dict]) -> None:
        if msg and isinstance(msg.get("destinations"), list):
            self.destinations = [d for d in msg["destinations"] if isinstance(d, dict) and d.get("name")]

    def on_state(self, st: Optional[Dict], now: float) -> None:
        if not st:
            return
        self.state, self.state_time = st, float(now)
        active = (st.get("active") or {}).get("id")
        queued = [q.get("id") for q in st.get("queue") or []]
        for job in self.pending():
            if job.id == active:
                job.missing_since, job.queue_ahead = None, 0
            elif job.id in queued:
                job.missing_since = None
                job.queue_ahead = queued.index(job.id) + (1 if active else 0)
            elif job.seen:
                # 끝 이벤트보다 상태가 먼저 올 수 있어 바로 끝내지 않고 unknown_grace_s 를 기다림 (expire)
                job.missing_since = job.missing_since if job.missing_since is not None else float(now)

    def on_reply(self, reply: Optional[Dict], now: float) -> Optional[Job]:
        """goto · queue 를 Isaac Sim 이 거절했으면 그 Job 을 failed 로 끝냄."""
        if not reply or reply.get("ok") or reply.get("cmd") not in ("goto", "queue", None):
            return None
        job = self.jobs.get(str(reply.get("id")))
        if job is None or job.done is not None:
            return None
        self.finish(job, "failed", f"Isaac Sim 이 거절: {reply.get('error', '')}")
        return job

    def on_event(self, ev: Optional[Dict], now: float) -> Optional[Job]:
        if not ev or "event" not in ev:
            return None
        job = self.jobs.get(str(ev.get("id")))
        if job is None or job.done is not None:
            return None
        kind = str(ev["event"])
        if kind in PROGRESS:
            job.seen = True
            job.state = kind
            job.detail = ""
            if kind == "queued":
                job.queue_ahead = int(ev.get("ahead") or 0)
            elif kind == "accepted":
                job.queue_ahead = 0
            elif kind == "planning":
                s = ev.get("start") or []
                job.detail = f"출발 {s}" if s else ""
            elif kind == "planned":
                plan = ev.get("plan") or {}
                job.path_length_m = float(plan.get("length_m") or 0.0)
                job.path = list(ev.get("path") or [])
                job.detail = f"경로 {job.path_length_m:.1f} m, 방향 전환 {plan.get('switches', 0)}"
                if plan.get("escape_m"):
                    job.detail += f", 먼저 곧게 {plan['escape_m']} m 빼냄"
            return job
        if kind in FINISH:
            detail = str(ev.get("reason") or "")
            if kind == "preempted" and ev.get("by"):
                detail = f"다른 목표 {ev['by']} 로 바뀜"
            if ev.get("already"):
                detail = "이미 그 자리"
            self.finish(job, kind, detail, ev)
            return job
        return None

    def expire(self, now: float) -> List[Job]:
        """Isaac Sim 이 답하지 않거나 끊긴 Job 을 lost 로 끝냄. 끝낸 Job 목록."""
        out = []
        for job in self.pending():
            reason = None
            if self.state_time is None or now - self.state_time > self.sim_timeout_s:
                reason = f"Isaac Sim 상태가 {self.sim_timeout_s:.0f} s 넘게 오지 않음"
            elif not job.seen and now - job.created > self.accept_timeout_s:
                reason = f"Isaac Sim 이 {self.accept_timeout_s:.0f} s 안에 명령을 받았다고 알리지 않음"
            elif job.missing_since is not None and now - job.missing_since > self.unknown_grace_s:
                reason = "Isaac Sim 상태에 이 목표가 없음 (Isaac Sim 을 다시 띄웠을 수 있음)"
            if reason:
                self.finish(job, "lost", reason)
                out.append(job)
        return out

    # ---------------- 액션 값 ----------------
    def feedback(self, job: Job) -> Dict:
        st = self.state or {}
        mine = (st.get("active") or {}).get("id") == job.id
        return {
            "state": job.state, "detail": job.detail,
            "pose": [float(v) for v in st.get("pose") or []],
            "speed_mps": float(st.get("speed_mps") or 0.0),
            "remaining_m": float(st.get("remaining_m") or 0.0) if mine and st.get("state") == "driving" else 0.0,
            "path_length_m": float(job.path_length_m),
            "queue_ahead": int(job.queue_ahead) if job.state == "queued" else 0,
        }

    def result(self, job: Job) -> Dict:
        if job.done is not None:
            return dict(job.done)
        return {"outcome": "lost", "detail": "노드가 끝남", "final_pose": [], "lateral_err_m": NAN, "along_err_m": NAN,
                "heading_err_deg": NAN, "path_length_m": float(job.path_length_m), "drive_time_s": NAN, "cte_rms_m": NAN}


def _num(v) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return NAN
