"""시설 리셋은 시설 래치를 먼저 풀고 순찰 래치를 푼다. 순찰 해제가 불확실해도 순찰은 정지 쪽에 남는다."""
import itertools
import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")
from nuclear_manager import manager_node
from nuclear_manager.manager_node import NuclearManagerNode

# outcome -> (리셋 성공, 시설 해제 발행, 순찰 리셋 요청 수, 순찰 재정지)
EXPECT = {
    "blocked": (False, False, 0, False),           # 위험 남음: 아무것도 풀지 않음
    "facility_refused": (False, False, 0, False),  # 엔진 거부: 순찰 건드리지 않음
    "unavailable": (False, True, 0, False),        # 시설만 해제, 순찰은 정지 유지
    "rejected": (False, True, 1, False),
    "facility_pending": (True, True, 2, False),    # 순찰이 시설 해제를 아직 못 받음 → 다시 요청
    "timeout": (False, True, 1, False),            # 늦게 풀려도 시설은 이미 해제된 상태라 안전
    "error": (False, True, 1, False),
    "new_stop": (False, True, 1, True),            # 그 사이 새 비상정지 → 순찰 재정지
    "ok": (True, True, 1, False),
}


def _node(outcome):
    node = Mock()
    node._state_lock = threading.RLock()
    node._estop_generation = 1
    node.safety_engine.estop_latched = False
    node.safety_engine.reset_blockers.return_value = ["hazard"] if outcome == "blocked" else []
    node.safety_engine.reset_all.return_value = (
        (False, "refused") if outcome == "facility_refused" else (True, "ok")
    )
    node._call_patrol_reset.side_effect = lambda: NuclearManagerNode._call_patrol_reset(node)
    return node


@pytest.mark.parametrize("outcome", list(EXPECT))
def test_patrol_reset_ack(outcome, monkeypatch):
    node = _node(outcome)
    client = node.patrol_reset_client
    client.wait_for_service.return_value = outcome != "unavailable"
    future = client.call_async.return_value
    future.done.return_value = outcome != "timeout"
    calls = itertools.count()

    def result():
        n = next(calls)
        if outcome == "new_stop":
            node._estop_generation += 1
            node.safety_engine.estop_latched = True
        if outcome == "error":
            raise RuntimeError("lost response")
        if outcome == "facility_pending" and n == 0:
            return SimpleNamespace(success=False, message="해제 거부 — FACILITY_ESTOP_ACTIVE")
        return SimpleNamespace(success=outcome != "rejected", message=outcome)

    future.result.side_effect = result
    clock = itertools.count(0.0, 0.5)
    monkeypatch.setattr(
        manager_node, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _s: None)
    )

    ok, _ = NuclearManagerNode.reset_facility_all(node)
    want_ok, want_publish, want_calls, want_relatch = EXPECT[outcome]
    assert ok == want_ok
    assert node.patrol_sim_estop_pub.publish.called == want_publish
    assert node.safety_engine.save_state_snapshot.called == want_publish
    assert client.call_async.call_count == want_calls
    assert node._relatch_patrol_estop.called == want_relatch
    if outcome == "timeout":
        future.cancel.assert_called_once()


def test_reset_error_relatches_facility():
    node = _node("ok")
    node.safety_engine.reset_all.side_effect = OSError("disk")
    ok, msg = NuclearManagerNode.reset_facility_all(node)
    assert ok is False and "비상정지 유지" in msg
    node.safety_engine.trigger_estop.assert_called_once()
    node._broadcast_patrol_estop.assert_called_once()
    node.patrol_sim_estop_pub.publish.assert_not_called()
    node.patrol_reset_client.call_async.assert_not_called()


def test_trigger_broadcasts_even_if_engine_raises():
    node = Mock()
    node._state_lock = threading.RLock()
    node.safety_engine.trigger_estop.side_effect = OSError("audit disk full")
    with pytest.raises(OSError):
        NuclearManagerNode.trigger_facility_estop(node, "TEST")
    node._broadcast_patrol_estop.assert_called_once_with("TEST")


def test_broadcast_keeps_unpublished_and_still_relatches_on_publish_error():
    node = Mock()
    node._estop_generation = 0
    node._facility_estop_published = True
    node.patrol_sim_estop_pub.publish.side_effect = RuntimeError("dds fail")
    NuclearManagerNode._broadcast_patrol_estop(node, "PUBLISH_FAIL")
    assert node._estop_generation == 1
    assert node._facility_estop_published is False
    node._relatch_patrol_estop.assert_called_once_with("PUBLISH_FAIL")


def test_manager_status_forwards_in_keepout_and_ignores_facility_estop_echo():
    import json
    from std_msgs.msg import String

    node = Mock()
    node._state_lock = threading.RLock()
    captured = {}
    node.safety_engine.update_patrol_status.side_effect = lambda d: captured.update(d)
    status_msg = String(
        data=json.dumps(
            {
                "mode": "ESTOP",
                "estop_latched": True,
                "devices": {"navigator": {"fsm_state": "ESTOP", "in_keepout": True, "dose_msvh": 0.1}},
            }
        )
    )
    NuclearManagerNode._on_patrol_manager_status(node, status_msg)
    assert captured["in_keepout"] is True

    # 중앙 매니저가 보낸 시설 정지의 반향 경보는 새 정지로 재처리하지 않음
    echo = String(
        data=json.dumps({"alert_type": "ESTOP_TRIGGERED", "source": "FACILITY_MANAGER", "severity": "HIGH"})
    )
    NuclearManagerNode._on_patrol_manager_alert(node, echo)
    node.safety_engine.handle_patrol_alert.assert_not_called()
    node._broadcast_patrol_estop.assert_not_called()
