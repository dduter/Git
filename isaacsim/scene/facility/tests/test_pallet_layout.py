"""사양 테스트: ARM #1 팔레트 보충 배치 (pallet_layout). 구현 작업자는 이 파일을 고치지 않는다.

배치 = 중준위 적재 위치 load_a, 저준위 적재 위치 load_b, ARM #1 팔레트 보충 스택 arm1_pallet_stack.
판정 코드는 실패 문자열의 접두어다: REACH_, SWING_, FOOTPRINT_, FORKLIFT_, PAYLOAD_.
ARM #1 베이스 장착 yaw (cells.kuka_1_sorter.yaw_deg) 도 최적화 대상이다 (2026-12-13 사용자 결정 A). 툴은 월드 yaw 0 유지.
"""
import copy
import sys
from pathlib import Path

import pytest

FACILITY_PARENT = Path(__file__).resolve().parents[2]          # isaacsim/scene
sys.path.insert(0, str(FACILITY_PARENT))
from facility import pallet_layout as PL  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402

REPO = Path(__file__).resolve().parents[4]
YAML_COPIES = [
    REPO / "isaacsim/scene/facility/config/facility_zones.yaml",
    REPO / "ros2_ws/src/nuclear_fleet_nav/config/facility_zones.yaml",
    REPO / "ros2_ws/src/nuclear_manager/config/facility_zones.yaml",
]
ZONES = ("load_a", "load_b", "arm1_pallet_stack")


def _codes(report):
    return {f.split(":")[0] for f in report["failures"]}


def _with(cfg, zone, **values):
    out = copy.deepcopy(cfg)
    out["pallet_zones"][zone].update(values)
    return out


@pytest.fixture(scope="module")
def cfg():
    return load_facility_config()


def test_constants():
    assert PL.PALLET_SIZE_M == pytest.approx(1.36)
    assert PL.PALLET_HEIGHT_M == pytest.approx(0.15)
    assert PL.PALLET_MASS_KG == pytest.approx(55.0)
    assert tuple(PL.PALLET_TOP_TCP_CANDIDATES_M) == pytest.approx((0.185, 0.260))
    assert PL.JOINT_MARGIN_MIN_DEG == pytest.approx(5.0)
    assert PL.STACK_COUNT_TEST == 5


def test_keyword_only_parameters(cfg):
    with pytest.raises(TypeError):
        PL.evaluate_layout(cfg, 0.185)                 # pallet_top_tcp_m 는 키워드 전용
    with pytest.raises(ValueError):
        PL.evaluate_layout(cfg, pallet_top_tcp_m=0.185, stack_count=0)
    with pytest.raises(ValueError):
        PL.evaluate_layout(_with(cfg, "load_a", floor_z_m=-0.01), pallet_top_tcp_m=0.185)


def test_committed_config_is_feasible_for_both_tool_offsets(cfg):
    """최종 인수: 저장소의 facility_zones.yaml 이 두 툴 오프셋 모두에서 통과한다."""
    for zone in ZONES:
        assert zone in cfg["pallet_zones"], zone
    assert cfg["pallet_zones"]["arm1_pallet_stack"]["initial_count"] == PL.STACK_COUNT_TEST
    for tcp in PL.PALLET_TOP_TCP_CANDIDATES_M:
        rep = PL.evaluate_layout(cfg, pallet_top_tcp_m=tcp, stack_count=PL.STACK_COUNT_TEST)
        assert rep["feasible"], (tcp, rep["failures"])
        assert rep["failures"] == []
        assert rep["min_joint_margin_deg"] >= PL.JOINT_MARGIN_MIN_DEG


def test_floor_preferred(cfg):
    """바닥(0 m) 배치가 가능하면 띄우지 않는다. 띄웠다면 바닥 배치가 실패함을 보인다."""
    raised = [z for z in ZONES if float(cfg["pallet_zones"][z].get("floor_z_m", 0.0)) > 0.0]
    for z in ZONES:
        assert 0.0 <= float(cfg["pallet_zones"][z].get("floor_z_m", 0.0)) <= 0.60
    if raised:
        flat = copy.deepcopy(cfg)
        for z in raised:
            flat["pallet_zones"][z]["floor_z_m"] = 0.0
        reps = [PL.evaluate_layout(flat, pallet_top_tcp_m=t) for t in PL.PALLET_TOP_TCP_CANDIDATES_M]
        assert not all(r["feasible"] for r in reps)


def test_three_yaml_copies_agree():
    import yaml
    loaded = [yaml.safe_load(p.read_text(encoding="utf-8")) for p in YAML_COPIES]
    for other in loaded[1:]:
        assert other["pallet_zones"] == loaded[0]["pallet_zones"]
        assert other["cells"]["kuka_1_sorter"] == loaded[0]["cells"]["kuka_1_sorter"]


def test_old_ne_corner_stack_is_out_of_reach(cfg):
    far = _with(cfg, "arm1_pallet_stack", center_xy=[21.00, 17.60], floor_z_m=0.0)
    rep = PL.evaluate_layout(far, pallet_top_tcp_m=0.260)
    assert not rep["feasible"]
    assert "REACH_STACK" in _codes(rep)


def test_yaw0_mount_fails_conveyor_pickup_j1_margin(cfg):
    """기존 장착 yaw 0 에서는 컨베이어 픽업 J1 여유가 0.955° 라 5° 기준에 걸린다 (설계 검토 2026-12-13)."""
    old = copy.deepcopy(cfg)
    old["cells"]["kuka_1_sorter"]["yaw_deg"] = 0.0
    rep = PL.evaluate_layout(old, pallet_top_tcp_m=0.185)
    assert "REACH_PICKUP" in _codes(rep)


def test_margin_covers_all_six_joints(cfg):
    rep = PL.evaluate_layout(cfg, pallet_top_tcp_m=0.185)
    assert set(rep["joint_margin_deg"]) == {"J1", "J2", "J3", "J4", "J5", "J6"}
    assert rep["min_joint_margin_deg"] == pytest.approx(min(rep["joint_margin_deg"].values()))


def test_overlapping_pallets_rejected(cfg):
    a = cfg["pallet_zones"]["load_a"]["center_xy"]
    rep = PL.evaluate_layout(_with(cfg, "load_b", center_xy=[a[0] + 0.50, a[1]]), pallet_top_tcp_m=0.185)
    assert "FOOTPRINT_PALLET" in _codes(rep)


def test_pallet_on_robot_plinth_rejected(cfg):
    b = cfg["cells"]["kuka_1_sorter"]["base_xyz"]
    rep = PL.evaluate_layout(_with(cfg, "arm1_pallet_stack", center_xy=[b[0] + 0.40, b[1]]), pallet_top_tcp_m=0.185)
    assert "FOOTPRINT_PLINTH" in _codes(rep)


@pytest.mark.parametrize("zone", ["load_a", "load_b"])
def test_forklift_corridor_blocked_by_stack_rejected(cfg, zone):
    """적재 위치마다 지게차 진입 통로(refill_approach_dir 쪽)가 막히면 실패한다."""
    z = cfg["pallet_zones"][zone]
    d = {"+x": (-1, 0), "-x": (1, 0), "+y": (0, -1), "-y": (0, 1)}[z["refill_approach_dir"]]
    # 통로 = 팔레트 가장자리에서 진입 방향 반대쪽으로 뻗은 직사각형. 그 안 2.0 m 지점에 스택을 둔다.
    off = PL.PALLET_SIZE_M / 2.0 + 2.0
    blocked = _with(cfg, "arm1_pallet_stack", center_xy=[z["center_xy"][0] + d[0] * off, z["center_xy"][1] + d[1] * off])
    rep = PL.evaluate_layout(blocked, pallet_top_tcp_m=0.185)
    assert any(c.startswith("FORKLIFT") for c in _codes(rep)), rep["failures"]


def test_report_lists_every_pose_group(cfg):
    rep = PL.evaluate_layout(cfg, pallet_top_tcp_m=0.185)
    groups = set(rep["poses"])
    assert {"conveyor_pick", "load_a_slots", "load_b_slots", "stack_levels", "pallet_place_a", "pallet_place_b"} <= groups
    assert len(rep["poses"]["stack_levels"]) == PL.STACK_COUNT_TEST
    assert len(rep["poses"]["load_a_slots"]) == 4 and len(rep["poses"]["load_b_slots"]) == 4


def test_optimizer_returns_feasible_floor_layout_or_reason(cfg):
    res = PL.optimize_layout(cfg, stack_count=PL.STACK_COUNT_TEST, grid_step_m=0.10)
    assert set(ZONES) <= set(res["zones"])
    trial = copy.deepcopy(cfg)
    for z in ZONES:
        trial["pallet_zones"][z].update(res["zones"][z])
    trial["cells"]["kuka_1_sorter"]["yaw_deg"] = float(res["arm1_yaw_deg"])
    for tcp in PL.PALLET_TOP_TCP_CANDIDATES_M:
        assert PL.evaluate_layout(trial, pallet_top_tcp_m=tcp)["feasible"]
