"""[한글] 지게차가 임무 중이면 순찰로봇이 멈춰 서서 길을 막지 않고 에어락 안으로 피한다 (CPU 전용)."""

import math
import sys
from pathlib import Path

ISAACSIM = Path(__file__).resolve().parents[2]
for sub in ("scene", "."):
    if str(ISAACSIM / sub) not in sys.path:
        sys.path.insert(0, str(ISAACSIM / sub))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from nova_carter.standalone_patrol_driver import StandalonePatrolPlanner  # noqa: E402


def _drive(patrol, doors, xy, yaw, seconds, forklift_xy, busy):
    x, y = xy
    status = {}
    for _ in range(int(seconds / 0.1)):
        v, w, status = patrol.step(0.1, (x, y), yaw, door_ctrl=doors, forklift_xy=forklift_xy, forklift_busy=busy)
        yaw += w * 0.1
        x += v * math.cos(yaw) * 0.1
        y += v * math.sin(yaw) * 0.1
        doors.step(0.1)
        assert doors.check_airlock_invariant()
    return (x, y), yaw, status


def test_idle_forklift_still_gets_right_of_way():
    cfg = load_facility_config()
    patrol = StandalonePatrolPlanner(cfg)
    v, _, st = patrol.step(0.1, (30.0, 12.35), math.pi, door_ctrl=AutoDoorController(cfg), forklift_xy=(28.5, 12.35))
    assert v == 0.0 and st["state"] == "YIELD_TO_FORKLIFT"


def test_busy_forklift_never_makes_the_patrol_stop_in_its_way():
    cfg = load_facility_config()
    patrol = StandalonePatrolPlanner(cfg)
    patrol.stage_idx = 9                                   # 격리 통로 Q1 지점을 순찰하던 중
    doors = AutoDoorController(cfg)
    # 지게차가 바로 옆(1 m)까지 와 있어도 멈춰 서서 양보하지 않고 계속 비켜 간다
    _, _, status = _drive(patrol, doors, (31.5, 3.0), 0.0, 1.0, forklift_xy=(30.5, 3.6), busy=True)
    assert status["state"] != "YIELD_TO_FORKLIFT"


def test_patrol_retreats_into_the_airlock_and_resumes_when_the_forklift_is_done():
    cfg = load_facility_config()
    for stage, xy, yaw in ((9, (31.5, 3.0), 0.0), (2, (31.5, 14.82), math.pi)):
        patrol = StandalonePatrolPlanner(cfg)
        patrol.stage_idx = stage
        doors = AutoDoorController(cfg)
        xy2, yaw2, status = _drive(patrol, doors, xy, yaw, 160.0, forklift_xy=(19.2, 10.2), busy=True)
        y0, y1 = patrol._airlock_y
        assert status["state"] == "REFUGE_FOR_FORKLIFT" and y0 < xy2[1] < y1      # 에어락 안에서 대기
        assert doors.doors["patrol_airlock_north"].is_closed and doors.doors["patrol_airlock_south"].is_closed
        # 지게차가 쉬면 순찰을 이어간다
        _, _, status = _drive(patrol, doors, xy2, yaw2, 60.0, forklift_xy=(19.2, 10.2), busy=False)
        assert status["state"] != "REFUGE_FOR_FORKLIFT"
