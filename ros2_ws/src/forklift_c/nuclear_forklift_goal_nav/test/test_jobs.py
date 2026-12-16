"""goal_nav 노드의 판단 (rclpy 없이): 명령 만들기, Isaac Sim 이벤트 · 상태 -> 액션 피드백 · 결과, 끊김."""
import math
from pathlib import Path
import sys

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_forklift_goal_nav.logic.jobs import JobBook, check_goal, goal_command, parse_json, yaw_quaternion  # noqa: E402


def _state(active=None, queue=(), pose=(20.0, 10.0, 90.0), state="driving", remaining=None):
    st = {"state": state, "pose": list(pose), "speed_mps": 0.5, "active": {"id": active, "goal": "x"} if active else None,
          "queue": [{"id": q, "goal": "y"} for q in queue]}
    if remaining is not None:
        st["remaining_m"] = remaining
    return st


def _book():
    book = JobBook(accept_timeout_s=5.0, sim_timeout_s=3.0, unknown_grace_s=2.0)
    book.on_state(_state(state="idle"), 0.0)
    return book


def test_goal_command():
    assert goal_command("load_a", [], False, "j1") == {"cmd": "goto", "id": "j1", "goal": "load_a"}
    assert goal_command("", [30, 15, 0], True, "j2") == {"cmd": "queue", "id": "j2", "pose": [30.0, 15.0, 0.0]}
    for bad in ([], [1, 2], [1, 2, float("nan")]):
        with pytest.raises(ValueError):
            goal_command("", bad, False, "j")


def test_check_goal_uses_known_destinations():
    assert check_goal("load_a", [], None) is None                 # 목록을 아직 모르면 Isaac Sim 이 판단
    assert check_goal("load_a", [], ["load_a", "home"]) is None
    assert "모르는 목적지" in check_goal("nowhere", [], ["load_a"])
    assert check_goal("", [1.0, 2.0, 3.0], ["load_a"]) is None
    assert check_goal("", [1.0], None)


def test_arrival_flow_feedback_and_result():
    book = _book()
    job = book.new_job("load_a", 1.0)
    assert book.feedback(job)["state"] == "sent"
    book.on_event({"event": "accepted", "id": job.id, "ahead": 0}, 1.1)
    book.on_event({"event": "planning", "id": job.id, "start": [19.2, 10.2, 90.0]}, 1.2)
    book.on_event({"event": "planned", "id": job.id, "plan": {"length_m": 12.5, "switches": 1},
                   "path": [[19.2, 10.2, 90.0, 1], [19.2, 12.0, 90.0, 1]]}, 1.5)
    book.on_event({"event": "driving", "id": job.id}, 1.5)
    book.on_state(_state(active=job.id, remaining=7.25), 2.0)
    fb = book.feedback(job)
    assert fb["state"] == "driving" and fb["remaining_m"] == 7.25 and fb["path_length_m"] == 12.5
    assert fb["pose"] == [20.0, 10.0, 90.0] and len(job.path) == 2
    book.on_event({"event": "arrived", "id": job.id, "pose_err": {"lateral_m": 0.01, "along_m": -0.02, "heading_deg": 0.5},
                   "result": {"time_s": 30.0, "cte_rms_m": 0.015}}, 30.0)
    r = book.result(job)
    assert r["outcome"] == "arrived" and r["lateral_err_m"] == 0.01 and r["along_err_m"] == -0.02
    assert r["drive_time_s"] == 30.0 and r["cte_rms_m"] == 0.015 and r["path_length_m"] == 12.5
    assert r["final_pose"] == [20.0, 10.0, 90.0]
    assert book.on_event({"event": "failed", "id": job.id}, 31.0) is None    # 끝난 뒤 이벤트는 무시


def test_queue_position_preempt_and_cancel():
    book = _book()
    a, b, c = book.new_job("a", 0.0), book.new_job("b", 0.0), book.new_job("c", 0.0)
    book.on_event({"event": "accepted", "id": a.id}, 0.1)
    book.on_event({"event": "queued", "id": b.id, "ahead": 1}, 0.1)
    book.on_event({"event": "queued", "id": c.id, "ahead": 2}, 0.1)
    book.on_state(_state(active=a.id, queue=[b.id, c.id]), 0.2)
    assert book.feedback(b)["queue_ahead"] == 1 and book.feedback(c)["queue_ahead"] == 2
    assert book.feedback(b)["remaining_m"] == 0.0                     # 남은 거리는 가는 목표에만
    book.on_event({"event": "preempted", "id": a.id, "by": "other"}, 0.3)
    assert a.done["outcome"] == "preempted" and "other" in a.done["detail"]
    book.on_event({"event": "cancelled", "id": c.id, "reason": "취소 요청"}, 0.4)
    assert c.done["outcome"] == "cancelled" and math.isnan(c.done["lateral_err_m"])


def test_rejected_by_sim():
    book = _book()
    job = book.new_job("nowhere", 0.0)
    assert book.on_reply({"ok": False, "cmd": "goto", "id": job.id, "error": "모르는 목적지 'nowhere'"}, 0.1) is job
    assert job.done["outcome"] == "failed" and "nowhere" in job.done["detail"]
    other = book.new_job("x", 0.0)
    assert book.on_reply({"ok": False, "cmd": "cancel", "id": other.id, "error": "없는 목표"}, 0.1) is None
    assert other.done is None


def test_lost_when_sim_silent_or_forgets():
    book = _book()
    never = book.new_job("never", 0.0)                                # 받았다는 알림이 없음
    book.on_state(_state(state="idle"), 5.5)
    assert [j.id for j in book.expire(5.6)] == [never.id] and never.done["outcome"] == "lost"

    book = _book()
    gone = book.new_job("gone", 0.0)
    book.on_event({"event": "accepted", "id": gone.id}, 0.1)
    book.on_state(_state(active=gone.id), 0.2)
    assert book.expire(3.0) == []
    assert [j.id for j in book.expire(3.3)] == [gone.id] and "상태" in gone.done["detail"]   # 상태가 3 s 넘게 없음

    book = _book()
    restarted = book.new_job("r", 0.0)
    book.on_event({"event": "accepted", "id": restarted.id}, 0.1)
    book.on_state(_state(active=None, state="idle"), 1.0)            # 다시 띄운 Isaac Sim 은 이 목표를 모름
    book.on_state(_state(active=None, state="idle"), 2.5)
    assert book.expire(2.5) == []                                     # 끝 이벤트를 unknown_grace_s 동안 기다림
    book.on_state(_state(active=None, state="idle"), 3.2)
    assert [j.id for j in book.expire(3.2)] == [restarted.id]


def test_destinations_and_helpers():
    book = _book()
    assert book.known_names() is None
    book.on_destinations({"destinations": [{"name": "load_a"}, {"name": "home"}, {"bad": 1}]})
    assert book.known_names() == ["load_a", "home"]
    assert parse_json("[1, 2]") is None and parse_json("not json") is None and parse_json('{"a": 1}') == {"a": 1}
    q = yaw_quaternion(math.pi / 2)
    assert math.isclose(q[2], math.sqrt(0.5)) and math.isclose(q[3], math.sqrt(0.5))
    assert book.new_job("a", 0.0).id != book.new_job("a", 0.0).id
