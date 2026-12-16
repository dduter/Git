"""ARM #3 볼트 체결 노드의 판단 (rclpy 없이): 대각 순서, 다시 조이기, 그만두기, 비상 정지, Isaac Sim 이 먼저 끝낸 오버팩."""
from pathlib import Path
import json
import sys

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_bolt_fastening.logic.fastening import FasteningLogic, parse_layout  # noqa: E402

ORDER = [0, 4, 2, 6, 1, 5, 3, 7]


def _layout(parts=("line", "bolts")):
    return json.dumps(dict(version=1, parts=list(parts), arm3=dict(
        robot_path="/World/Robots/ARM3_P3020", bolt_count=8, order=ORDER, thread="coarse", pitch_m=0.004, rpm=240.0,
        torque_nm=8.0, bolt_timeout_s=12.0, seated_within_m=0.002, stop_settle_s=0.6, give_up_s=300.0)))


def _logic(**kw):
    logic = FasteningLogic(parse_layout(_layout()), **kw)
    logic.on_state(dict(t=0.0, ready=True, failed=None, busy=False, estop=False, parked=True))
    return logic


def _done(logic, job, seated=True, t=None):
    logic.on_event(dict(job=job["job"], op="fasten", unit=job["unit"], bolt=job["bolt"], t=t or logic.t + 10.0,
                        outcome="bolt_done", seated=seated, record=dict(stopped_by="torque" if seated else "timeout")))


def test_layout_without_bolts_is_none():
    assert parse_layout(_layout(parts=("line",))) is None
    assert parse_layout(_layout()).order == tuple(ORDER)


def test_fastens_in_diagonal_order_then_finishes():
    logic = _logic()
    gid = logic.submit(dict(unit=3, drum_index=12))
    bolts = []
    for _ in range(8):
        (job,) = logic.step()
        assert job["op"] == "fasten" and job["unit"] == 3
        bolts.append(job["bolt"])
        _done(logic, job)
    assert bolts == ORDER
    (job,) = logic.step()
    assert job["op"] == "finish" and job["problem"] is None
    logic.on_event(dict(job=job["job"], op="finish", unit=3, t=logic.t + 3.0, outcome="parked"))
    assert logic.step() == [] and logic.result(gid) is None
    logic.on_seal(dict(event="finished", unit=3, t=logic.t + 0.1, sealed=True, bolts_seated=8, problem=None))
    assert logic.result(gid)["outcome"] == "sealed" and logic.result(gid)["unit"] == 3


def test_retries_unseated_bolt_then_leaves_it():
    logic = _logic(bolt_max_attempts=2)
    logic.submit(dict(unit=1, drum_index=4))
    (job,) = logic.step()
    _done(logic, job, seated=False)
    (job,) = logic.step()
    assert job["bolt"] == ORDER[0]                     # 같은 볼트를 다시
    _done(logic, job, seated=False)
    (job,) = logic.step()
    assert job["bolt"] == ORDER[1]                     # 두 번 안 되면 다음 볼트로
    for _ in range(7):
        _done(logic, job)
        (job,) = logic.step()
    assert job["op"] == "finish" and "볼트 [0]" in job["problem"]


def test_waits_for_busy_robot_and_estop():
    logic = _logic()
    logic.submit(dict(unit=2, drum_index=5))
    logic.on_state(dict(t=1.0, busy=True))
    assert logic.step() == []
    logic.on_state(dict(t=1.2, busy=False, estop=True))
    assert logic.step() == []
    logic.on_state(dict(t=1.4, estop=False))
    assert logic.step()[0]["op"] == "fasten"


def test_rejected_job_is_resent_after_retry():
    logic = _logic(retry_s=1.0)
    logic.submit(dict(unit=2, drum_index=5))
    (job,) = logic.step()
    logic.on_event(dict(job=job["job"], op="fasten", unit=2, bolt=job["bolt"], t=0.5, outcome="rejected", detail="ARM #3 동작 중"))
    assert logic.step() == []
    logic.on_state(dict(t=1.6))
    (again,) = logic.step()
    assert again["bolt"] == job["bolt"] and logic.goals[1]["attempts"][job["bolt"]] == 1


def test_gives_up_after_time_and_robot_failure():
    logic = _logic(give_up_s=50.0)
    logic.submit(dict(unit=5, drum_index=9))
    (job,) = logic.step()
    _done(logic, job, t=60.0)
    (job,) = logic.step()
    assert job["op"] == "finish" and "50 s" in job["problem"]
    failed = _logic()
    failed.on_state(dict(t=0.0, failed="articulation"))
    failed.submit(dict(unit=6, drum_index=10))
    assert failed.step()[0]["op"] == "finish"


def test_isaac_finished_before_goal():
    logic = _logic()
    logic.on_seal(dict(event="finished", unit=7, t=1.0, sealed=False, bolts_seated=3, problem="300 s 안에 조이지 못함"))
    gid = logic.submit(dict(unit=7, drum_index=11))
    assert logic.result(gid)["outcome"] == "partial" and logic.step() == []
