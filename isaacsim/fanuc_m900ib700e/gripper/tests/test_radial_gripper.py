"""radial_gripper 생성기 v1: 기본 설계가 계획 v4 의 제약을 모두 지키고, 잘못된 설계는 거부하며, URDF 가 일관된지 확인한다."""
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import radial_gripper as rg  # noqa: E402

SPEC = rg.RadialGripperSpec()


@pytest.fixture(scope="module")
def grip():
    return rg.RadialGripper()


def test_default_design_passes_all_checks(grip):
    assert grip.problems == []


def test_budget_mass_com_length(grip):
    assert grip.mass() <= 85.0                     # 예산 (PLAN v4 §4-3) + 호 입술, 상한 90
    assert grip.total["com"][2] <= 0.10
    assert abs(grip.total["com"][0]) < 1e-9 and abs(grip.total["com"][1]) < 1e-9   # 대칭
    assert SPEC.drum_top <= 0.20


def test_robot_usage_at_rated_and_design(grip):
    assert grip.robot_usage()["worst"] == "m45"
    assert grip.robot_usage()["worst_pct"] <= 80.0
    assert grip.robot_usage(400.0)["pct"]["m45"] < 100.0        # 400 kg 정지 기준까지 사양 안


def test_band_slope_from_drawing():
    assert math.degrees(SPEC.slope) == pytest.approx(31.2, abs=0.1)   # 상세 C: Δr 21.5, Δz 13


def test_positions_and_stroke(grip):
    assert SPEC.tip_grip == pytest.approx(0.2975)
    assert SPEC.tip_release == pytest.approx(0.3105)
    assert SPEC.tip_open == pytest.approx(0.325)
    edge = math.cos(0.5 * grip.arc_angle)
    assert grip.q_release == pytest.approx(0.013 / edge) and grip.q_open == pytest.approx(0.0275 / edge)


def test_c1_c3_c6_c7_c9(grip):
    c = grip.clearances()
    assert c["C1_lip_to_body_mm"] == pytest.approx(14.0)
    assert c["C3_sum_e_t_3c_mm"] == pytest.approx(29.0) and c["C3_annulus_mm"] == pytest.approx(31.3)
    assert c["C3_shank_to_wall_release_mm"] >= 3.0
    assert c["C3_lip_to_band_release_mm"] >= 3.0 - 1e-6       # 호 끝 조각도 밴드에서 빠진다
    assert c["C3_shank_to_band_grip_mm"] >= 3.0 - 1e-6
    assert c["C6_hub_bottom_m"] <= c["C6_hub_bottom_limit_m"]
    assert c["C7_diagonal_to_neighbor_band_mm"] >= 20.0
    assert c["C7_if_on_grid_axis_mm"] < 0            # 격자 축 방향에 두면 옆 드럼과 부딪힌다 -> 대각선 배치 이유
    assert c["C9_j6_margin_deg"] >= 15.0


def test_loads_and_strength(grip):
    sz = grip.sizing()
    assert sz["hook_design_load_N"] == pytest.approx(400 * (9.81 + 5.0) / 4 * 2)          # 2,962 N
    assert sz["hook_design_outward_N"] == pytest.approx(sz["hook_design_load_N"] * math.tan(SPEC.slope))
    assert sz["hook_static_outward_N"] == pytest.approx(564, abs=2)                      # 380 kg 정하중
    assert sz["min_safety_factor"] >= 3.0
    assert sz["screw_axial_N"] <= SPEC.screw_rating_N


def test_lip_top_lies_on_band_cone(grip):
    (x0, z0), (x1, z1) = grip.lip_top
    for x, z in ((x0, z0), (x1, z1)):
        assert z == pytest.approx(SPEC.tool_z(SPEC.cone_z(x)))
    assert grip.lip_pitch == pytest.approx(SPEC.slope)


def test_lips_follow_band_arc(grip):
    """입술 조각이 호를 따라 놓여, 조각마다 입술 끝 반경이 같다 (곧은 판이면 양 끝이 원에서 벗어난다)."""
    lips = [seg for seg in grip.segments if seg[0] == "lip"]
    assert len(lips) == SPEC.hook_segments
    radii = [math.hypot(c[0], c[1]) for _, c, _, _ in lips]
    assert max(radii) - min(radii) < 1e-9
    yaws = [rpy[2] for *_, rpy in lips]
    assert math.degrees(max(yaws) - min(yaws)) == pytest.approx(math.degrees(grip.arc_angle) * (1 - 1 / SPEC.hook_segments))


def test_band_bending_estimate(grip):
    sz = grip.sizing()
    assert sz["band_safety_static"] >= 2.0
    # 폭 120 mm (초안) 대비 230 mm 이면 응력이 120/230 로 준다
    narrow = rg.RadialGripper(replace(SPEC, hook_arc=0.120), strict=False).sizing()
    assert sz["band_bending_static_MPa"] == pytest.approx(narrow["band_bending_static_MPa"] * 120 / 230)
    assert narrow["band_bending_static_MPa"] > 150


@pytest.mark.parametrize("change,message", [
    (dict(engagement=0.004), "걸림"),
    (dict(engagement=0.024), "아랫다리 끝보다 안쪽"),
    (dict(shank_thickness=0.016), "C3"),
    (dict(hub_height=0.105), "C6"),
    (dict(pallet_pitch=0.50), "C7"),       # 검사 동작 확인용 (실제 드럼은 615 보다 가깝게 못 놓음)
    (dict(hook_arc=0.30), "C9"),
    (dict(seat_drop=0.004), "seat_drop"),
    (dict(shank_thickness=0.004), "안전계수"),
    (dict(screw_rating_N=1000.0), "나사 축력"),
    (dict(drive_mass_each=8.0), "질량"),
    (dict(rated_mass=420.0), "사용률"),
    (dict(drum_top=0.25), "0.2 m"),
    (dict(open_clearance=0.005), "열림 여유"),
    (dict(hook_arc=0.120), "밴드 굽힘"),                  # v1 초안의 폭 120 mm 는 밴드가 못 버틴다 (추정)
])
def test_bad_designs_are_rejected(change, message):
    with pytest.raises(ValueError, match=message):
        rg.RadialGripper(replace(SPEC, **change))


def test_urdf_structure(grip, tmp_path):
    out = grip.write(tmp_path)
    root = ET.parse(out / "radial_gripper.urdf").getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    assert set(links) == {"gripper_body", "hook_1", "hook_2", "hook_3", "hook_4"}
    assert len(joints) == 4 and all(j.get("type") == "prismatic" for j in joints)
    assert not root.findall(".//mimic")                      # 갈고리 4개 독립 구동
    for j in joints:
        lim = j.find("limit")
        assert float(lim.get("lower")) == pytest.approx(-SPEC.limit_margin)          # 목표(0)가 한계와 겹치지 않게
        assert float(lim.get("upper")) == pytest.approx(grip.q_open + SPEC.limit_margin, abs=1e-6)
        assert grip.q_open > SPEC.tip_open - SPEC.tip_grip        # 호 끝 조각 때문에 더 움직인다
    total = sum(float(l.find("inertial/mass").get("value")) for l in links.values())
    assert total == pytest.approx(grip.mass(), abs=1e-4)
    assert (out / "radial_gripper.json").exists()


def test_hook_joints_on_diagonals_at_grip_radius(grip):
    root = ET.fromstring(grip.urdf())
    for j in root.findall("joint"):
        x, y, z = (float(v) for v in j.find("origin").get("xyz").split())
        assert math.hypot(x, y) == pytest.approx(SPEC.tip_grip, abs=1e-6)
        assert abs(abs(x) - abs(y)) < 1e-6 and z == 0.0      # 45° 방향
