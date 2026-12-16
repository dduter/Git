"""radial_gripper_v2 생성기: 기본 설계가 모든 검사를 통과하고, v1 보다 가볍고 막대 응력이 낮으며, 잘못된 설계는 거부하고, URDF · 메시 · JSON 이 일관된지 확인한다."""
import json
import math
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import radial_gripper as v1  # noqa: E402
import radial_gripper_v2 as rg  # noqa: E402

SPEC = rg.RadialGripperV2Spec()


@pytest.fixture(scope="module")
def grip():
    return rg.RadialGripperV2()


@pytest.fixture(scope="module")
def old():
    return v1.RadialGripper()


@pytest.fixture(scope="module")
def written(grip, tmp_path_factory):
    return grip.write(tmp_path_factory.mktemp("v2"))


def test_default_design_passes_all_checks(grip):
    assert grip.problems == []


def test_mass_lighter_than_v1_and_robot_usage(grip, old):
    assert grip.mass() <= 90.0
    assert grip.mass() < old.mass()
    assert abs(grip.total["com"][0]) < 1e-9 and abs(grip.total["com"][1]) < 1e-9
    assert grip.robot_usage()["worst_pct"] <= 80.0           # 정격 380 kg
    assert grip.robot_usage(400.0)["pct"]["m45"] < 100.0


def test_shank_lever_and_stress_better_than_v1(grip, old):
    sz, sz1 = grip.sizing(), old.sizing()
    assert sz["shank_lever_m"] <= 0.062                      # e 10: 60.5 mm, e 12 / c 2 (2026-12-11): 61.1 mm (접촉 반경 302.5 -> 301.5 mm, 접촉 툴 z 218.0 -> 218.6 mm)
    assert sz["shank_lever_m"] < 0.6 * sz1["shank_length_m"]
    assert sz["stress_MPa"]["shank_bending_tension"] < sz1["stress_MPa"]["shank_bending_tension"]
    assert sz["min_safety_factor"] >= 3.0
    assert sz["screw_axial_N"] <= SPEC.screw_rating_N


def test_hook_geometry_v2_e12_c2(grip, old):
    """2026-12-11 결정: v2 는 걸림 e 12 mm, 틈 c 2 mm (G4 옆 이동 4.23 mm 뒤 남은 걸림 >= 6 mm). t 와 v1 기본값은 그대로."""
    s = grip.spec
    assert s.engagement == pytest.approx(0.012) and s.gap == pytest.approx(0.002)
    assert s.shank_thickness == pytest.approx(old.spec.shank_thickness)
    assert v1.RadialGripperSpec().engagement == pytest.approx(0.010) and v1.RadialGripperSpec().gap == pytest.approx(0.003)
    c = grip.clearances()
    assert c["C3_sum_e_t_3c_mm"] == pytest.approx(28.0, abs=1e-6)
    # 2026-12-11 G4d: 흔든 뒤 갈고리 쪽 쏠림 2.65 mm > 풀 때 입술-밴드 틈 2.29 -> 풀 위치를 입술-밴드 = 막대-안벽 으로 균형 (v1 은 그대로)
    assert c["C3_lip_to_band_release_mm"] == pytest.approx(c["C3_shank_to_wall_release_mm"], abs=0.01)
    assert c["C3_lip_to_band_release_mm"] == pytest.approx(3.04, abs=0.06)
    assert min(v for k, v in c.items() if k.startswith("C6b_") and k.endswith("_to_wall_release_mm")) >= 1000 * s.gap
    assert c["C3_shank_to_band_grip_mm"] == pytest.approx(2.0, abs=1e-6)
    assert 0.01508 + 0.0006 < grip.q_release < 0.01508 + 0.0010 and grip.q_open == pytest.approx(0.03178, abs=2e-4)
    assert v1.RadialGripper().clearances()["C3_lip_to_band_release_mm"] == pytest.approx(3.27, abs=0.02)   # v1 해제 위치 불변
    assert 1000 * (s.band_apex_r - s.tip_grip) == pytest.approx(12.0, abs=0.05)   # 남은 걸림 기준 (G4 · G13a)


def test_written_json_matches_e12_c2(written):
    sm = json.loads((Path(written) / "radial_gripper_v2.json").read_text() if Path(written).is_dir() else Path(written).read_text())
    assert sm["sizing"]["engagement_mm"] == pytest.approx(12.0, abs=0.05)
    assert sm["spec"]["engagement"] == pytest.approx(0.012) and sm["spec"]["gap"] == pytest.approx(0.002)
    assert 0.01508 + 0.0006 < sm["joint_targets_m"]["release_in_overpack"] < 0.01508 + 0.0010
    assert sm["clearances"]["C3_lip_to_band_release_mm"] == pytest.approx(sm["clearances"]["C3_shank_to_wall_release_mm"], abs=0.02)
    assert sm["joint_targets_m"]["open"] == pytest.approx(0.03178, abs=2e-4)


def test_rail_blocks(grip):
    sz = grip.sizing()
    assert sz["rail_block_safety"] >= 3.0
    lever, off = sz["shank_lever_m"], sz["shank_contact_offset_m"]
    m = sz["hook_design_outward_N"] * lever + sz["hook_design_load_N"] * off
    assert sz["rail_pitch_moment_Nm"] == pytest.approx(m)
    load = m / grip.block_spacing / 2 + sz["hook_design_load_N"] / 4
    assert sz["rail_block_load_N"] == pytest.approx(load) and sz["rail_block_safety"] == pytest.approx(11000.0 / load)


def test_rail_window_all_joint_positions(grip):
    rw = grip.rail_window()
    assert rw["margin_mm"] > 0
    si = SPEC.shank_inner
    for q in (-SPEC.limit_margin, 0.0, grip.q_release, grip.q_open + SPEC.limit_margin):
        assert si - SPEC.block_win_in + q >= SPEC.rail_r0
        assert si - SPEC.block_win_out + q <= SPEC.carrier_r


def test_c6a_c6b(grip):
    c = grip.clearances()
    assert c["C6a_carriage_bottom_m"] <= c["C6a_limit_m"] + 1e-9
    assert c["C6a_limit_m"] == pytest.approx(SPEC.drum_top - (SPEC.seat_drop + SPEC.drum_top_tol + 0.005))
    assert c["C6b_carrier_to_wall_mm"] >= 10.0 - 1e-6
    parts = [k for k in c if k.startswith("C6b_") and k.endswith("_to_wall_release_mm")]
    assert len(parts) == 6                                   # carrier, rails, carriage, blocks, shank, lip
    assert all(c[k] >= 3.0 - 1e-6 for k in parts)


def test_structural_checks_and_mass(grip):
    sz = grip.sizing()
    st = grip.summary()["sizing"]
    for k in ("carrier_arm_stress_MPa", "carrier_arm_safety", "carrier_arm_tip_deflection_mm", "column_stress_MPa", "column_safety"):
        assert k in st
    assert st["carrier_arm_safety"] >= 3.0 and st["carrier_arm_tip_deflection_mm"] <= 0.5 and st["column_safety"] >= 3.0
    assert sz["hook_design_load_N"] > 0
    assert grip.parts["column_flanges_bolts"]["mass"] == 3.0 and grip.parts["carrier_bolts_dowels"]["mass"] == 1.5
    assert grip.summary()["mass_kg"]["total"] == pytest.approx(grip.mass(), abs=1e-3)


def test_added_lumped_masses_are_4_5_kg(grip):
    base = rg.RadialGripperV2(replace(SPEC, flange_bolt_mass=0.0, carrier_bolt_mass=0.0))
    assert grip.mass() - base.mass() == pytest.approx(4.5)


def test_worm_self_locking(grip):
    w = grip.worm()
    assert w["worm_self_locking"] and w["worm_lead_deg"] < w["worm_friction_angle_deg"] == pytest.approx(math.degrees(math.atan(0.1)))


def test_carrier_outline_max_radius(grip):
    r = np.hypot(*grip.carrier_poly.T)
    assert r.max() == pytest.approx(SPEC.carrier_r, abs=1e-9)


def test_json_has_consumer_keys(grip, written):
    sm = json.loads((written / "radial_gripper_v2.json").read_text())
    for k in ("drum_top", "seat_drop", "drum_height"):
        assert k in sm["spec"]
    assert sm["mass_kg"]["total"] == pytest.approx(grip.mass(), abs=1e-3)
    assert len(sm["com_tool0_m"]) == 3
    assert set(sm["joint_targets_m"]) >= {"grip", "release_in_overpack", "open"}
    assert set(sm["joints"]) >= {"effort_N", "velocity_m_s", "lower_m", "upper_m"}
    assert "slope_deg" in sm["sizing"] and "engagement_mm" in sm["sizing"]
    assert sm["status"] == "ok" and "v2" in sm and "rail_block" in sm["v2"]
    # v1 JSON 과 같은 키 집합 (Isaac 시험이 읽는 최상위 · spec 키)
    old = json.loads((v1.OUT_DIR / "radial_gripper.json").read_text()) if (v1.OUT_DIR / "radial_gripper.json").exists() else None
    if old:
        assert set(old) <= set(sm)
        assert set(old["spec"]) <= set(sm["spec"])
        assert set(old["joints"]) <= set(sm["joints"])


def test_urdf_structure(grip, written):
    root = ET.parse(written / "radial_gripper_v2.urdf").getroot()
    links = {l.get("name"): l for l in root.findall("link")}
    joints = root.findall("joint")
    assert set(links) == {"gripper_body", "hook_1", "hook_2", "hook_3", "hook_4"}
    assert len(joints) == 4 and all(j.get("type") == "prismatic" for j in joints)
    assert [j.get("name") for j in joints] == [f"hook_{i}_joint" for i in range(1, 5)]
    assert not root.findall(".//mimic")
    for j in joints:
        lim = j.find("limit")
        assert float(lim.get("lower")) == pytest.approx(-SPEC.limit_margin)
        assert float(lim.get("upper")) == pytest.approx(grip.q_open + SPEC.limit_margin, abs=1e-6)
        assert float(lim.get("effort")) == SPEC.hook_force and float(lim.get("velocity")) == SPEC.hook_speed
        x, y, z = (float(v) for v in j.find("origin").get("xyz").split())
        assert math.hypot(x, y) == pytest.approx(SPEC.tip_grip, abs=1e-6) and abs(abs(x) - abs(y)) < 1e-6 and z == 0.0
    total = sum(float(l.find("inertial/mass").get("value")) for l in links.values())
    assert total == pytest.approx(grip.mass(), abs=1e-4)
    meshes = {m.get("filename") for m in root.iter("mesh")}
    assert len(meshes) >= 8
    for f in meshes:
        assert not f.startswith("/") and (written / f).exists(), f
    for l in links.values():                                  # 충돌은 메시가 아니라 단순 도형
        assert not l.findall("collision//mesh") and l.findall("collision")


def test_meshes_are_closed_and_outward(grip):
    for name, m in grip.meshes().items():
        assert rg.mesh_is_closed(m), name
        assert rg.mesh_volume(m) > 0, name


@pytest.mark.parametrize("change,message", [
    (dict(carrier_r=0.34), "C6'b"),
    (dict(carriage_t=0.025), "C6'a"),                # 캐리지 아래면 0.190
    (dict(rail_r0=0.27), "레일 구간"),
    (dict(worm_lead_deg=7.0), "자기 잠금"),
    (dict(carrier_z1=0.131), "캐리어 팔"),              # 두께 0.006 (z0 0.125 유지)
    (dict(rated_mass=420.0), "사용률"),
])
def test_bad_designs_are_rejected(change, message):
    with pytest.raises(ValueError, match=message):
        rg.RadialGripperV2(replace(SPEC, **change))


def test_release_balance_without_solution_is_reported():
    """리뷰 2026-12-11: 이분법 구간에 해가 없으면 예전 q_release 를 조용히 쓰지 말고 문제로 보고한다.
    오버팩 안 반지름을 2 mm 줄이면 v1 해제 위치에서 이미 막대-안벽 < 입술-밴드 라 열수록 더 나빠진다 (해 없음)."""
    g = rg.RadialGripperV2(replace(SPEC, overpack_inner_r=SPEC.overpack_inner_r - 0.002), strict=False)
    assert any("풀 위치 균형" in p for p in g.problems), g.problems


# ---------- 2026-12-11: 로봇과 같은 색 · 기둥-캐리어 보강판 (planner 사양) ----------
ROBOT_RGBA = {   # doc: usd/m900ib700e/m900ib700e.usd Looks: Material_8 (1,1,0) 몸체 노랑, Material_4 (0,0,0) 검정, Material_6 (0.8,0.8,0.8) 회색
    "fanuc_yellow": (1.0, 1.0, 0.0, 1.0),
    "fanuc_black": (0.0, 0.0, 0.0, 1.0),
    "fanuc_steel": (0.8, 0.8, 0.8, 1.0),
    "gripper_wear": (0.22, 0.23, 0.26, 1.0),
}
VISUAL_MATERIAL = {
    "adapter": "fanuc_black", "column": "fanuc_yellow", "carrier": "fanuc_yellow", "gussets": "fanuc_yellow",
    "rails": "fanuc_steel", "screws": "fanuc_steel", "jaw_carriage": "fanuc_yellow", "jaw_blocks": "fanuc_steel",
    "jaw_shank": "fanuc_black", "jaw_lip": "gripper_wear",
}


def _urdf_materials(grip):
    root = ET.fromstring(grip.urdf())
    mats = {m.get("name"): tuple(float(v) for v in m.find("color").get("rgba").split()) for m in root.findall("material")}
    used = {}
    for v in root.iter("visual"):
        mesh = Path(v.find("geometry/mesh").get("filename")).stem
        used.setdefault(mesh, set()).add(v.find("material").get("name"))
    return mats, used


def test_colors_match_robot(grip):
    mats, used = _urdf_materials(grip)
    assert set(mats) == set(ROBOT_RGBA)
    for nm, rgba in ROBOT_RGBA.items():
        assert mats[nm] == pytest.approx(rgba), nm
    assert {k: v for k, v in used.items()} == {k: {m} for k, m in VISUAL_MATERIAL.items()}


def test_gusset_spec_values():
    assert SPEC.gussets_per_arm == 2
    assert SPEC.gusset_t == pytest.approx(0.015) and SPEC.gusset_h == pytest.approx(0.07)
    assert SPEC.gusset_r1 == pytest.approx(0.20) and SPEC.gusset_offset == pytest.approx(0.045)
    assert SPEC.gusset_offset + SPEC.gusset_t / 2 <= SPEC.carrier_arm_width / 2 - 0.005     # 팔 폭 안, 가장자리 5 mm 여유


def test_gusset_mesh_inside_envelope(grip):
    s = grip.spec
    V, F = grip.meshes()["gussets"]
    V = np.asarray(V)
    assert s.carrier_z0 - s.gusset_h - 1e-6 <= V[:, 2].min() and V[:, 2].max() <= s.carrier_z0 + 1e-6   # 캐리어 윗면(플랜지 쪽) 위
    ang = np.arctan2(V[:, 1], V[:, 0])
    q = np.array(rg.HOOK_ANGLES)
    k = np.argmin(np.abs((ang[:, None] - q[None, :] + np.pi) % (2 * np.pi) - np.pi), axis=1)
    along = V[:, 0] * np.cos(q[k]) + V[:, 1] * np.sin(q[k])
    across = -V[:, 0] * np.sin(q[k]) + V[:, 1] * np.cos(q[k])
    # 리뷰 2026-12-11: 판 뿌리가 x = ro 평면이면 원통 바깥면과 7.3 ~ 14.9 mm 떠 있다 -> 뿌리를 판 바깥면이 원통에 닿는 x_root 까지 늘린다
    ro = 0.5 * s.column_od
    x_root = math.sqrt(ro ** 2 - (s.gusset_offset + s.gusset_t / 2) ** 2)
    assert along.min() == pytest.approx(x_root, abs=1e-6) and along.max() == pytest.approx(s.gusset_r1, abs=1e-6)
    assert x_root >= math.sqrt((ro - s.column_wall) ** 2 - (s.gusset_offset - s.gusset_t / 2) ** 2)   # 안쪽 면도 관 벽 안 (빈 속으로 안 들어감)
    assert np.abs(across).max() <= s.gusset_offset + s.gusset_t / 2 + 1e-6
    assert np.abs(across).min() >= s.gusset_offset - s.gusset_t / 2 - 1e-6
    area = 0.5 * (s.gusset_r1 - ro) * s.gusset_h + (ro - x_root) * s.gusset_h         # 삼각형 + 원통까지 띠
    assert rg.mesh_volume((V, F)) == pytest.approx(8 * area * s.gusset_t, rel=0.01)


def test_gusset_mass_added():
    base = rg.RadialGripperV2(replace(SPEC, gussets_per_arm=0))
    full = rg.RadialGripperV2()
    ro = 0.5 * SPEC.column_od
    x_root = math.sqrt(ro ** 2 - (SPEC.gusset_offset + SPEC.gusset_t / 2) ** 2)
    m_one = (0.5 * (SPEC.gusset_r1 - ro) + (ro - x_root)) * SPEC.gusset_h * SPEC.gusset_t * SPEC.density_adapter
    assert full.mass() - base.mass() == pytest.approx(8 * m_one, rel=1e-6)
    assert "gussets" in full.parts
    assert full.robot_usage()["worst_pct"] <= 80.0


def test_carrier_column_joint_structure(grip):
    st = grip.structural()
    s = grip.spec
    # 기둥 면(r = column_od/2) 의 팔 뿌리 모멘트를 팔 판(유효 폭 = 폭 x 포켓 계수) + 보강판 2장의 T 단면이 받는다
    assert st["carrier_joint_moment_Nm"] == pytest.approx(442.8, rel=0.01)
    assert st["carrier_joint_stress_MPa"] == pytest.approx(7.80, rel=0.02)
    assert st["carrier_joint_safety"] >= 3.0
    # 보강판 끝(r = gusset_r1) 에서 팔 판만의 굽힘
    assert st["carrier_arm_stress_at_gusset_tip_MPa"] == pytest.approx(16.8, rel=0.02)
    assert st["carrier_arm_stress_at_gusset_tip_MPa"] < st["carrier_arm_stress_MPa"]
    # 보강판 자유 변 좌굴: 빗변 길이 / 두께 <= 0.75 sqrt(E / Fy)
    assert st["gusset_free_edge_ratio"] == pytest.approx(math.hypot(s.gusset_r1 - 0.5 * s.column_od, s.gusset_h) / s.gusset_t, rel=1e-9)
    assert st["gusset_free_edge_ratio"] <= st["gusset_free_edge_limit"] == pytest.approx(0.75 * math.sqrt(s.carrier_E_gpa * 1e3 / s.carrier_yield_mpa))


def test_thin_gusset_is_rejected():
    g = rg.RadialGripperV2(replace(SPEC, gusset_t=0.010), strict=False)
    assert any("보강판" in p for p in g.problems), g.problems


def test_gusset_tip_safety_is_checked():
    """리뷰 2026-12-11: 보강판 끝의 팔 판 굽힘도 안전계수 >= carrier_min_safety 로 판정한다."""
    g = rg.RadialGripperV2(replace(SPEC, carrier_yield_mpa=40.0), strict=False)     # 16.8 MPa -> 안전계수 2.4
    assert any("보강판 끝" in p for p in g.problems), g.problems
    assert "carrier_arm_safety_at_gusset_tip" in rg.RadialGripperV2().structural()


def test_gusset_plate_inertia_not_point_mass():
    """리뷰 2026-12-11: 보강판 관성은 점질량이 아니라 판 자체 관성(형심 기준)을 포함한다."""
    g = rg.RadialGripperV2()
    m, i = g.parts["gussets"]["mass"], g.parts["gussets"]["inertia"]
    ro = 0.5 * SPEC.column_od
    x_root = math.sqrt(ro ** 2 - (SPEC.gusset_offset + SPEC.gusset_t / 2) ** 2)
    a_tri, a_strip = 0.5 * (SPEC.gusset_r1 - ro) * SPEC.gusset_h, (ro - x_root) * SPEC.gusset_h
    xc = (a_tri * (ro + (SPEC.gusset_r1 - ro) / 3.0) + a_strip * 0.5 * (x_root + ro)) / (a_tri + a_strip)
    i_point_zz = m * (xc ** 2 + SPEC.gusset_offset ** 2)        # 8 장 점질량 (형심 반경) 의 z 축 관성
    assert i[2, 2] > 1.01 * i_point_zz                           # 판 자체 관성 (길이 약 0.115 m) 이 더해진다
    assert i[2, 2] < 1.20 * i_point_zz


def test_gussets_disabled_ignore_gusset_geometry():
    """리뷰 2026-12-11 (2차): 보강판을 끄면 (gussets_per_arm = 0) 판 치수가 원통보다 커도 계산이 실패하지 않는다."""
    g = rg.RadialGripperV2(replace(SPEC, gussets_per_arm=0, gusset_offset=0.2), strict=False)
    assert not any("보강판" in p for p in g.problems), g.problems
    assert g.parts["gussets"]["mass"] == 0.0


@pytest.mark.parametrize("r1", [0.2495, 0.26])
def test_gusset_tip_at_or_beyond_load_point(r1):
    """리뷰 2026-12-11 (2차): 판 끝이 하중점(r_load 0.2495) 에 닿거나 넘으면 끝 굽힘 0, 안전계수 무한대 (0 나눗셈 · 음수 금지)."""
    g = rg.RadialGripperV2(replace(SPEC, gusset_r1=r1), strict=False)
    st = g.structural()
    assert st["carrier_arm_stress_at_gusset_tip_MPa"] == 0.0
    assert st["carrier_arm_safety_at_gusset_tip"] == math.inf
    assert not any("보강판 끝" in p for p in g.problems), g.problems
