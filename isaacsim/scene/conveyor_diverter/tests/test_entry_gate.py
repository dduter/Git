"""지게차 출입 연동 (출입 요청 -> ARM #1 안전 자세 -> 진입 허가) 의 구역과 상태 (Isaac Sim 없이)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))
sys.path.insert(0, str(SCENE_DIR.parent))

from conveyor_diverter import entry_gate as eg  # noqa: E402
from conveyor_diverter import forklift_cell as fc  # noqa: E402
from facility.safety_fence import MutingSpec, rect_footprint  # noqa: E402

ZONES = fc.load_facility()
FENCE = ZONES["cells"]["kuka_1_sorter"]["safety_fence"]
SPEC = eg.GateSpec.from_cfg(fc.load_spec().entry_gate)
MISSIONS = fc.Missions(fc.load_spec(), ZONES)
MODEL = MISSIONS.model


def _shape(x, y, heading=math.pi / 2):
    return rect_footprint((x, y), heading, MODEL.body_front_x_m, -MODEL.body_rear_x_m, MODEL.body_half_width_m)


def test_hold_line_is_outside_the_muting_sensors_and_approach_pose_is_not_held():
    """허가 없이 서는 선은 바깥 뮤팅 센서보다 바깥: 기다리는 지게차가 커튼 · 뮤팅을 건드리지 않는다.
    적재 자리 앞 자세 (pickup approach) 에서는 아직 멈추지 않고 (요청만), 거기서 곧게 들어가다 멈춘다."""
    assert SPEC.enabled and SPEC.hold_depth_m > max(MutingSpec.from_cfg(FENCE.get("muting")).sensor_offsets_m)
    gate = eg.EntryGate(FENCE, SPEC)
    for grade in "AB":
        dock = ZONES["pallet_zones"][f"load_{grade.lower()}"]["center_xy"]
        dest = MISSIONS.pickup(f"load_{grade.lower()}", dock, MISSIONS.dock_dir[grade])
        ax, ay, ah = dest.approach
        gate.update(0.0, _shape(ax, ay, ah), arm_ready=False)
        assert gate.state == eg.REQUESTED and gate.in_notice and not gate.hold_forklift, grade
        fx, fy, fh = dest.final
        gate.update(0.1, _shape(fx, fy, fh), arm_ready=False)
        assert gate.hold_forklift, grade                         # 적재 자리 쪽 마지막 자세는 허가 없이 못 감


def test_request_wait_for_arm_then_grant_and_release_after_leaving():
    gate = eg.EntryGate(FENCE, SPEC)
    far = _shape(19.2, 10.2)                                     # 지게차 대기 자리 (home)
    assert gate.update(0.0, far, arm_ready=True) is None and gate.state == eg.CLOSED and not gate.arm_hold
    near = _shape(13.6, 18.0)                                    # 출입구 앞
    assert gate.update(1.0, near, arm_ready=False)["state"] == eg.REQUESTED
    assert gate.arm_hold and gate.hold_forklift                  # ARM #1 은 새 작업 금지, 지게차는 멈춤
    assert gate.update(5.0, near, arm_ready=False) is None and gate.hold_forklift
    change = gate.update(9.0, near, arm_ready=True)              # ARM #1 이 대기 자세에 섬
    assert change["state"] == eg.GRANTED and change["wait_s"] == pytest.approx(8.0)
    assert not gate.hold_forklift and gate.arm_hold
    gate.update(10.0, _shape(13.6, 21.5), arm_ready=True)        # 펜스 안 (적재 자리)
    assert gate.state == eg.GRANTED and not gate.hold_forklift
    gate.update(20.0, far, arm_ready=True)                       # 떠남: clear_s 동안 기다렸다가 풀림
    assert gate.state == eg.GRANTED
    assert gate.update(20.0 + SPEC.clear_s, far, arm_ready=True)["reason"] == "cleared"
    assert gate.state == eg.CLOSED and not gate.arm_hold
    assert gate.summary()["grants"] == 1 and gate.summary()["max_wait_s"] == pytest.approx(8.0)


def test_request_cancelled_when_forklift_leaves_and_idle_arm_grants_at_once():
    gate = eg.EntryGate(FENCE, SPEC)
    gate.update(0.0, _shape(13.6, 18.0), arm_ready=False)
    assert gate.update(1.0, _shape(19.2, 10.2), arm_ready=False)["reason"] == "left"
    assert gate.state == eg.CLOSED and not gate.arm_hold
    assert gate.update(2.0, _shape(15.6, 18.0), arm_ready=True)["state"] == eg.GRANTED     # 팔이 이미 서 있으면 바로
    assert gate.update(3.0, None, arm_ready=True) is None                                   # 지게차 없음 (자세 못 읽음)


def test_other_forklift_routes_do_not_touch_the_notice_zone():
    """보관 구역 · 오버팩 출구 · 빈 팔레트 패드 · 대기 자리는 요청 구역 밖이다 (지나가는 지게차가 ARM #1 을 세우지 않게)."""
    gate = eg.EntryGate(FENCE, SPEC)
    places = [fc.home_pose(fc.load_spec(), ZONES)[:2], *fc.storage_slots(ZONES, "A"), *fc.storage_slots(ZONES, "B"),
              tuple(ZONES["pallet_zones"]["empty_pallet_stack"].get("dispense_xy") or ZONES["pallet_zones"]["empty_pallet_stack"]["center_xy"]),
              tuple(ZONES["cells"]["kuka_2_overpack"]["overpack_pallet_dock_xy"])]
    for x, y in places:
        for heading in (0.0, math.pi / 2, math.pi, -math.pi / 2):
            gate.update(0.0, _shape(float(x), float(y), heading), arm_ready=False)
            assert gate.state == eg.CLOSED, (x, y, heading)


def test_disabled_or_no_curtain_means_no_gate_and_bad_spec_rejected():
    off = eg.EntryGate(FENCE, eg.GateSpec(enabled=False))
    assert off.update(0.0, _shape(13.6, 18.0), arm_ready=False) is None and not off.hold_forklift and not off.arm_hold
    assert not eg.EntryGate(None, SPEC).active
    with pytest.raises(ValueError):
        eg.GateSpec.from_cfg(dict(hold_depth_m=3.0, notice_depth_m=1.0))


def test_released_just_outside_hold_zone_and_leaving_forklift_does_not_request_again():
    """허가 뒤 지게차가 커튼 바깥 hold 구역만 벗어나면 clear_s 뒤 ARM #1 재개 (6 m notice 를 다 벗어날 때까지 기다리지 않음).
    그 지게차가 notice 안에서 나가는 동안은 다시 요청하지 않고, notice 를 벗어났다가 다시 오면 새로 요청한다."""
    gate = eg.EntryGate(FENCE, SPEC)
    gate.update(0.0, _shape(13.6, 18.0), arm_ready=True)
    assert gate.state == eg.GRANTED
    gate.update(5.0, _shape(13.6, 21.5), arm_ready=True)                       # 적재 자리
    out = _shape(13.6, 17.0, -math.pi / 2)                                      # 후진해 나옴: hold 밖, notice 안
    gate.update(10.0, out, arm_ready=True)
    assert gate.state == eg.GRANTED and gate.in_notice and not gate.in_hold
    assert gate.update(10.0 + SPEC.clear_s, out, arm_ready=True)["reason"] == "cleared"
    assert not gate.arm_hold
    assert gate.update(11.0 + SPEC.clear_s, _shape(14.0, 16.0, 0.0), arm_ready=False) is None   # 나가는 길: 다시 요청 안 함
    gate.update(15.0, _shape(19.2, 10.2), arm_ready=False)                     # notice 를 벗어남
    assert gate.update(30.0, _shape(15.6, 18.0), arm_ready=False)["state"] == eg.REQUESTED       # 다음 교체는 새로 요청


def test_immediate_grant_in_notice_before_entering_hold_does_not_deadlock():
    """지게차가 notice (6 m) 에 들어섰을 때 ARM #1 이 이미 대기 중이라 바로 GRANTED 돼도,
    hold (1.5 m) 에 들어가기 전에는 clear_s 로 닫히지 않아야 한다 (2026-12-17 실구동 교착 재현)."""
    gate = eg.EntryGate(FENCE, SPEC)
    approach = _shape(13.6, 15.5)                                              # notice 안, hold 밖
    assert gate.update(0.0, approach, arm_ready=True)["state"] == eg.GRANTED
    assert gate.in_notice and not gate.in_hold
    # hold 에 닿기 전에 clear_s 넘게 접근해도 GRANTED 유지
    assert gate.update(SPEC.clear_s + 1.0, _shape(13.6, 16.5), arm_ready=True) is None
    assert gate.state == eg.GRANTED and not gate.hold_forklift
    # hold 진입 -> 팔레트 적재 자리 -> 후진해 hold 벗어남 -> clear_s 뒤 비로소 해제
    gate.update(3.0, _shape(13.6, 18.0), arm_ready=True)
    assert gate.state == eg.GRANTED and gate.in_hold and not gate.hold_forklift
    gate.update(5.0, _shape(13.6, 21.5), arm_ready=True)
    out = _shape(13.6, 16.5, -math.pi / 2)
    gate.update(10.0, out, arm_ready=True)
    assert gate.state == eg.GRANTED and not gate.in_hold
    assert gate.update(10.0 + SPEC.clear_s, out, arm_ready=True)["reason"] == "cleared"
    assert gate.state == eg.CLOSED


def test_forklift_swinging_out_and_back_into_hold_requests_again():
    """허가 뒤 정렬하다 멈춤 구역을 clear_s 넘게 벗어났다 다시 들어오면 (Forklift B 의 호 · K 턴 접근) 영영 서지 않고 다시 요청한다."""
    gate = eg.EntryGate(FENCE, SPEC)
    dock = ZONES["pallet_zones"]["load_a"]["center_xy"]
    dest = MISSIONS.pickup("load_a", dock, MISSIONS.dock_dir["A"])
    ax, ay, ah = dest.approach
    fx, fy, fh = dest.final
    gate.update(0.0, _shape(ax, ay, ah), arm_ready=True)
    assert gate.state == eg.GRANTED
    gate.update(0.1, _shape(fx, fy, fh), arm_ready=True)          # 멈춤 구역 안
    gate.update(0.2, _shape(ax, ay, ah), arm_ready=True)          # 정렬하다 잠깐 바깥 (notice 안)
    gate.update(0.2 + SPEC.clear_s + 0.1, _shape(ax, ay, ah), arm_ready=True)
    assert gate.state == eg.CLOSED
    gate.update(2.0, _shape(fx, fy, fh), arm_ready=False)         # 다시 멈춤 구역: 요청, ARM #1 이 일을 마칠 때까지 섬
    assert gate.state == eg.REQUESTED and gate.hold_forklift
    gate.update(3.0, _shape(fx, fy, fh), arm_ready=True)
    assert gate.state == eg.GRANTED and not gate.hold_forklift
