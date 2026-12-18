"""지게차 양보: 위치 기준 레인 잠금 · 양보 대기 상한과 구역 보류 · 위치 끊김 잠금 유효 시간 · 마주 봄 교착 방지."""

import json
import time
from pathlib import Path

import pytest
import yaml

from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint

PKG_ROOT = Path(__file__).resolve().parents[1]

AIRLOCK_SOUTH = (29.0, 7.9)        # 격리 쪽 에어록 앞 (다른 PC 에서 멈춰 있던 자리)
ARM2_PICK = (10.3, 4.85)           # 오버팩 팔레트를 집는 곳 (차폐벽에서 먼 서쪽)


@pytest.fixture
def planner():
    zones = yaml.safe_load((PKG_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return PatrolPlanner(zones, specs)


def test_forklift_engages_lane_by_position(planner):
    # 짐을 실었으면 어디에 있든 잠금
    assert planner.forklift_engages_lane(ARM2_PICK, "QUARANTINE", carrying=True)
    # 차폐벽 동쪽 레인 안
    assert planner.forklift_engages_lane((33.0, 3.0), "QUARANTINE")
    assert not planner.forklift_engages_lane((33.0, 3.0), "CLEAN")
    assert planner.forklift_engages_lane((35.0, 14.8), "CLEAN")
    # 서쪽에서 차폐문에 다가오는 중 (문 중심 8 m 이내)
    gx, gy = planner.quarantine_gate_xy
    assert planner.forklift_engages_lane((gx - 5.0, gy), "QUARANTINE")
    assert not planner.forklift_engages_lane((gx - 5.0, gy), "CLEAN")
    # 빈 차로 멀리 서쪽(팔레트 집는 곳)에 있으면 잠그지 않음
    assert not planner.forklift_engages_lane(ARM2_PICK, "QUARANTINE")


def test_manager_lane_lock_follows_forklift_position(planner):
    q1 = planner.zone_waypoints["Q1"]
    kw = dict(next_wp=q1, active_forklift_lanes=["QUARANTINE"])
    # 임무는 걸려 있지만 지게차가 빈 차로 멀리 있으면 진입 허용 (임무가 겹쳐도 영구 잠금 안 됨)
    assert planner.evaluate_forklift_yield(AIRLOCK_SOUTH, ARM2_PICK, **kw).should_yield is False
    # 짐을 실으면 바로 잠금
    yld = planner.evaluate_forklift_yield(AIRLOCK_SOUTH, ARM2_PICK, forklift_carrying=True, **kw)
    assert yld.should_yield is True and "YIELD_LANE_LOCK:QUARANTINE" in yld.reason
    # 차폐문에 다가오면 잠금
    gx, gy = planner.quarantine_gate_xy
    assert planner.evaluate_forklift_yield(AIRLOCK_SOUTH, (gx - 6.0, gy), **kw).should_yield is True
    # 위치를 모르면 보수적으로 임무 잠금을 따름 (유효 시간은 내비게이터가 정함)
    assert planner.evaluate_forklift_yield(AIRLOCK_SOUTH, None, **kw).should_yield is True


def test_pulloff_not_frozen_when_forklift_is_stopped(planner):
    q_safe = PatrolWaypoint("Q_SAFE", 29.2, 6.2, 0.0, "QUARANTINE", is_transition=True)
    patrol, forklift = (31.0, 3.0), (30.0, 3.0)
    moving = planner.evaluate_forklift_yield(patrol, forklift, next_wp=q_safe)
    assert moving.should_yield is True and moving.reason == "YIELD_CLOSE_DURING_PULLOFF"
    # 지게차가 서서 순찰 로봇이 비키기를 기다리는 중이면 대피를 막지 않음 (마주 보고 둘 다 서는 교착 방지)
    stopped = planner.evaluate_forklift_yield(patrol, forklift, next_wp=q_safe, forklift_stopped=True)
    assert stopped.should_yield is False and stopped.reason == "PULLOFF_EVACUATION"


# ---- 내비게이터 (rclpy 필요) ----

class _Clock:
    def __init__(self, step=0.0):
        self.t, self.step = 1000.0, step

    def __call__(self):
        self.t += self.step
        return self.t


@pytest.fixture
def nav():
    rclpy = pytest.importorskip("rclpy")
    from nuclear_fleet_nav.patrol_navigator_node import PatrolNavigatorNode

    rclpy.init()
    node = PatrolNavigatorNode()
    events = []
    node._audit = lambda kind, zone, detail="": events.append(("audit", kind, zone))
    node._publish_patrol_alert = lambda kind, zone, sev, summary, snapshot_path="": events.append(("alert", kind, zone, sev))
    node.safety.is_motion_blocked = lambda allow_retreat_motion=False: (False, "")
    node.test_events = events
    yield node
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _set_lanes(node, *lanes):
    node._forklift_active_lanes = tuple(lanes)
    node._forklift_lanes_t = time.monotonic()


def test_unknown_forklift_lane_lock_expires_on_sim_clock(nav):
    clock = _Clock()
    nav._now_sec = clock
    nav.forklift_xy = None
    nav.patrol_xy = AIRLOCK_SOUTH
    _set_lanes(nav, "QUARANTINE")
    q1 = nav.planner.zone_waypoints["Q1"]
    assert nav._eval_forklift_yield(next_wp=q1).should_yield is True
    clock.t += nav.forklift_unknown_lock_ttl_sec - 1.0
    assert nav._eval_forklift_yield(next_wp=q1).should_yield is True
    clock.t += 2.0
    assert nav._eval_forklift_yield(next_wp=q1).should_yield is False


def test_forklift_state_parses_carried_and_stopped(nav):
    from std_msgs.msg import String

    msg = {"origin": [10.3, 4.85], "ref": [10.3, 4.85, 0.0, 0.0, 0.0], "carried": True, "hold": False}
    nav._on_forklift_state(String(data=json.dumps(msg)))
    assert nav.forklift_xy == (10.3, 4.85) and nav.forklift_carrying is True
    assert nav._forklift_stopped(time.monotonic() + 2.0) is True
    msg.update(ref=[10.3, 4.85, 0.0, 1.2, 0.0], carried=False)
    nav._on_forklift_state(String(data=json.dumps(msg)))
    assert nav.forklift_carrying is False and nav._forklift_stopped(time.monotonic() + 2.0) is False


def test_yield_wait_gives_up_after_max_sim_time(nav):
    from types import SimpleNamespace

    nav._now_sec = _Clock(step=10.0)            # 확인할 때마다 시뮬레이션 시계 10 s 진행
    nav.forklift_xy = None
    nav.patrol_xy = AIRLOCK_SOUTH
    nav._yield_timeout = None
    _set_lanes(nav, "QUARANTINE")
    nav.forklift_unknown_lock_ttl_sec = 1e9     # TTL 이 아니라 대기 상한으로 풀리는지 확인
    q1 = nav.planner.zone_waypoints["Q1"]
    budget = {"spent": 0.0}
    ok = nav._wait_out_forklift_yield(
        q1, SimpleNamespace(is_cancel_requested=False),
        allow_retreat_interrupt=True, allow_yield_pulloff=False, budget=budget,
    )
    assert ok is False
    assert nav._yield_timeout["zone_id"] == "Q1" and "QUARANTINE" in nav._yield_timeout["reason"]
    assert budget["spent"] > nav.yield_max_wait_sec


def test_defer_then_skip_blocked_lane(nav):
    nav.patrol_xy = (20.0, 14.8)
    route = nav.planner.build_route(["Q1", "Q2", "A"], nav.patrol_xy, include_rear_aisle=False)
    q1_idx = next(i for i, w in enumerate(route) if w.zone_id == "Q1")
    deferred, counts, skipped = [], {}, []

    nav._yield_timeout = {"zone_id": "Q1", "reason": "YIELD_LANE_LOCK:QUARANTINE", "waited_sec": 121.0}
    new_route, idx = nav._defer_after_yield_timeout(route, q1_idx, None, deferred, counts, skipped, False)
    # 같은 레인(격리)의 Q1 · Q2 를 함께 미루고 청정 A 를 먼저
    assert idx == 0 and deferred == ["Q1", "Q2"] and skipped == []
    zone_ids = [w.zone_id for w in new_route]
    assert "A" in zone_ids and "Q1" not in zone_ids and "Q2" not in zone_ids
    assert nav._yield_timeout is None
    assert ("alert", "LANE_BLOCKED", "Q1", "MEDIUM") in nav.test_events

    # 다시 시도해도 막히면 생략 (무한 반복 안 함)
    retry = nav.planner.build_route(["Q1", "Q2"], nav.patrol_xy, include_rear_aisle=False)
    q1_idx = next(i for i, w in enumerate(retry) if w.zone_id == "Q1")
    deferred2 = []
    nav._yield_timeout = {"zone_id": "Q1", "reason": "YIELD_LANE_LOCK:QUARANTINE", "waited_sec": 121.0}
    new_route, _ = nav._defer_after_yield_timeout(retry, q1_idx, None, deferred2, counts, skipped, False)
    assert deferred2 == [] and skipped == ["Q1", "Q2"] and new_route == []
    assert ("alert", "LANE_BLOCKED", "Q1", "HIGH") in nav.test_events
