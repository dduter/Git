"""payload_check 가 계획 문서(PLAN_GRIPPER_OVERPACK320L.md) §1 표의 값을 그대로 내는지 확인한다."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import payload_check as pc  # noqa: E402

# §1 표: (그리퍼 kg, 무게중심 m, 윗면 m) -> (100 % 최대, 80 % 최대), 오버팩 전체 kg (내림)
PLAN_700E = {(70.0, 0.10, 0.20): (492, 388), (100.0, 0.10, 0.20): (480, 376),
             (130.0, 0.10, 0.20): (468, 363), (100.0, 0.15, 0.30): (431, 336)}
PLAN_700 = {(70.0, 0.10, 0.20): (325, 255), (100.0, 0.10, 0.20): (313, 242),
            (130.0, 0.10, 0.20): (301, 230), (100.0, 0.15, 0.30): (279, 215)}


@pytest.mark.parametrize("key,expected", [("m900ib700e", PLAN_700E), ("m900ib700", PLAN_700)])
def test_plan_table_matches_document(key, expected):
    for row in pc.plan_table(key):
        case = (row["gripper_kg"], row["gripper_com_m"], row["flange_to_top_m"])
        assert (row["max_100_kg"], row["max_80_kg"]) == expected[case]
        assert row["binding_80"] == "m45"   # 손목 모멘트가 막는다 (가반 · 관성이 아니라)


@pytest.mark.parametrize("mass,moment,pct,payload_pct,i45", [(380.0, 3919, 78.4, 64, 415), (400.0, 4110, 82.2, 67, 437)])
def test_adopted_usage(mass, moment, pct, payload_pct, i45):
    u = pc.usage(pc.ROBOTS["m900ib700e"], pc.gripper_lumped(70.0, 0.10) + [pc.overpack(mass, 0.20)])
    assert round(u["m45_Nm"]) == moment
    assert round(u["pct"]["m45"], 1) == pct
    assert round(u["pct"]["payload"]) == payload_pct
    assert round(u["i45_kgm2"]) == i45
    assert u["worst"] == "m45"


def test_max_mass_lands_on_the_limit():
    robot = pc.ROBOTS["m900ib700e"]
    grip = pc.gripper_lumped(70.0, 0.10)
    m = pc.max_overpack_mass(robot, grip, 0.20, 0.8)["mass_kg"]
    u = pc.usage(robot, grip + [pc.overpack(m, 0.20)])
    assert u["pct"]["m45"] == pytest.approx(80.0, abs=1e-9)


def test_length_matters_more_than_mass():
    robot = pc.ROBOTS["m900ib700e"]
    base = pc.max_overpack_mass(robot, pc.gripper_lumped(70.0, 0.10), 0.20, 0.8)["mass_kg"]
    heavier = pc.max_overpack_mass(robot, pc.gripper_lumped(80.0, 0.10), 0.20, 0.8)["mass_kg"]
    longer = pc.max_overpack_mass(robot, pc.gripper_lumped(70.0, 0.10), 0.30, 0.8)["mass_kg"]
    assert 3.0 < base - heavier < 5.0      # 그리퍼 +10 kg -> 약 4 kg 감소
    assert 35.0 < base - longer < 45.0     # 길이 +0.1 m -> 약 40 kg 감소


def test_lower_com_reduces_capacity():
    robot = pc.ROBOTS["m900ib700e"]
    grip = pc.gripper_lumped(70.0, 0.10)
    mid = pc.max_overpack_mass(robot, grip, 0.20, 0.8, com_frac=0.5)["mass_kg"]
    low = pc.max_overpack_mass(robot, grip, 0.20, 0.8, com_frac=0.6)["mass_kg"]
    assert low < mid


def test_j6_offset_moment():
    # 무게중심이 공구 축에서 50 mm 벗어나면 400 kg 에서 J6 196 N·m (계획 문서 §1)
    u = pc.usage(pc.ROBOTS["m900ib700e"], [pc.point("load", 400.0, 0.6775, 0.05)])
    assert round(u["m6_Nm"]) == 196
    assert u["pct"]["m6"] == pytest.approx(196.2 / 2800 * 100, abs=0.05)


def test_700e_only_differs_in_wrist_moment():
    a, b = pc.ROBOTS["m900ib700"], pc.ROBOTS["m900ib700e"]
    assert (a.payload_kg, a.i45_kgm2, a.i6_kgm2, a.j5_to_flange_m) == (b.payload_kg, b.i45_kgm2, b.i6_kgm2, b.j5_to_flange_m)
    assert (b.m45_Nm, b.m6_Nm) == (5000.0, 2800.0)


# PLAN v4 §1 표: 200L (반경 0.3075, 높이 0.884), 그리퍼 무게중심 0.10 m, 플랜지 -> 윗면 0.20 m
PLAN_V4_200L = {75.0: (509, 401, (76.1, 79.8, 83.5)), 80.0: (507, 399, (76.5, 80.2, 83.9)),
                85.0: (505, 397, (76.9, 80.6, 84.3)), 90.0: (503, 395, (77.3, 81.0, 84.7))}


@pytest.mark.parametrize("grip_kg", sorted(PLAN_V4_200L))
def test_plan_v4_200l_table(grip_kg):
    m100, m80, pcts = PLAN_V4_200L[grip_kg]
    r = pc.ROBOTS["m900ib700e"]
    g = pc.gripper_lumped(grip_kg, 0.10)
    kw = dict(height=0.884, radius=0.3075)
    assert round(pc.max_overpack_mass(r, g, 0.20, 1.0, **kw)["mass_kg"]) == m100
    assert round(pc.max_overpack_mass(r, g, 0.20, 0.8, **kw)["mass_kg"]) == m80
    got = tuple(round(pc.usage(r, g + [pc.overpack(m, 0.20, **kw)])["pct"]["m45"], 1) for m in (380, 400, 420))
    assert got == pcts

