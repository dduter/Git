"""FANUC M-900iB 손목 사양 검사기 — 그리퍼 + 오버팩이 로봇 사양 안에 드는지 계산한다 (Isaac 불필요).

실행: python3 isaacsim/fanuc_m900ib700e/gripper/payload_check.py            # 계획 문서 §1 표를 다시 만든다
      python3 isaacsim/fanuc_m900ib700e/gripper/payload_check.py --json     # 같은 내용을 JSON 으로

좌표 · 가정 (PLAN_GRIPPER_OVERPACK320L.md §1):
- 길이는 모두 공구 축(tool0 +z, 플랜지에서 멀어지는 방향)을 따라 플랜지에서 잰다. com_r 은 공구 축에서 벗어난 거리.
- 손목 모멘트는 J5 축 기준이다. 거리 = J5→플랜지 + com_z. 공구가 수평일 때(최악)의 중력 모멘트로 본다.
  공구 축에서 벗어난 성분(com_r)은 J4/J5 쪽에도 그대로 더한다(보수적).
- J4 와 J5 는 사양값이 같아서 하나(m45)로 본다. J6 은 com_r 에 의한 모멘트다.
- 관성은 각 물체의 자기 관성 + 평행축 정리. 가속에 의한 동하중은 넣지 않는다(정적 검사).
FANUC 허용 모멘트의 기준점이 J5 축인지는 매뉴얼로 확인해야 한다(TODO). J5 축 기준이 플랜지면 기준보다 보수적이다.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass

GRAVITY = 9.81  # 계획 문서 §1 계산과 같은 값


@dataclass(frozen=True)
class Robot:
    name: str
    payload_kg: float
    m45_Nm: float       # J4 · J5 허용 모멘트
    m6_Nm: float        # J6 허용 모멘트
    i45_kgm2: float     # J4 · J5 허용 관성
    i6_kgm2: float      # J6 허용 관성
    j5_to_flange_m: float


# 사양: fanucamerica.com 제품 페이지 (2026-12-10 열람). J5→플랜지: Isaac 6.0 에셋을 usd-core 로 읽은 값 (700 · 700E 같음).
ROBOTS = {
    "m900ib700": Robot("FANUC M-900iB/700", 700.0, 3400.0, 1725.0, 1098.0, 444.0, 0.300),
    "m900ib700e": Robot("FANUC M-900iB/700E", 700.0, 5000.0, 2800.0, 1098.0, 444.0, 0.300),
}


@dataclass(frozen=True)
class Body:
    """플랜지에 고정된 강체 하나. com_z: 플랜지→무게중심(공구 축 방향), com_r: 공구 축에서 벗어난 거리."""
    name: str
    mass: float
    com_z: float
    com_r: float = 0.0
    i_trans: float = 0.0   # 자기 무게중심 기준, 공구 축에 수직인 축의 관성
    i_axial: float = 0.0   # 자기 무게중심 기준, 공구 축 둘레의 관성


def overpack(mass, flange_to_top, height=0.955, radius=0.3565, com_frac=0.5, name="overpack"):
    """속이 찬 원기둥으로 본 오버팩. com_frac: 윗면에서 무게중심까지 높이 비율 (0.5 = 중간, 클수록 바닥 쪽)."""
    return Body(name, mass, flange_to_top + com_frac * height, 0.0,
                mass * (3 * radius ** 2 + height ** 2) / 12.0, 0.5 * mass * radius ** 2)


def point(name, mass, com_z, com_r=0.0):
    return Body(name, mass, com_z, com_r)


def usage(robot: Robot, bodies) -> dict:
    d = robot.j5_to_flange_m
    mass = sum(b.mass for b in bodies)
    m45 = GRAVITY * sum(b.mass * (d + b.com_z + b.com_r) for b in bodies)
    m6 = GRAVITY * sum(b.mass * b.com_r for b in bodies)
    i45 = sum(b.i_trans + b.mass * ((d + b.com_z) ** 2 + b.com_r ** 2) for b in bodies)
    i6 = sum(b.i_axial + b.mass * b.com_r ** 2 for b in bodies)
    pct = {
        "payload": 100.0 * mass / robot.payload_kg,
        "m45": 100.0 * m45 / robot.m45_Nm,
        "m6": 100.0 * m6 / robot.m6_Nm,
        "i45": 100.0 * i45 / robot.i45_kgm2,
        "i6": 100.0 * i6 / robot.i6_kgm2,
    }
    worst = max(pct, key=pct.get)
    return {"robot": robot.name, "mass_kg": mass, "m45_Nm": m45, "m6_Nm": m6, "i45_kgm2": i45, "i6_kgm2": i6,
            "pct": pct, "worst": worst, "worst_pct": pct[worst]}


def max_overpack_mass(robot: Robot, gripper, flange_to_top, frac=1.0, **overpack_kw) -> dict:
    """사용률이 frac 이하가 되는 오버팩 전체 질량의 최대값 (gripper: Body 목록). 어느 항목이 막는지도 돌려준다."""
    one = overpack(1.0, flange_to_top, **overpack_kw)   # 질량 1 kg 당 기여
    g = usage(robot, gripper) if gripper else {"mass_kg": 0.0, "m45_Nm": 0.0, "m6_Nm": 0.0, "i45_kgm2": 0.0, "i6_kgm2": 0.0}
    d = robot.j5_to_flange_m
    per = {
        "payload": (robot.payload_kg, g["mass_kg"], 1.0),
        "m45": (robot.m45_Nm, g["m45_Nm"], GRAVITY * (d + one.com_z)),
        "i45": (robot.i45_kgm2, g["i45_kgm2"], one.i_trans + (d + one.com_z) ** 2),
        "i6": (robot.i6_kgm2, g["i6_kgm2"], one.i_axial),
    }
    limits = {k: (frac * cap - used) / unit for k, (cap, used, unit) in per.items()}
    binding = min(limits, key=limits.get)
    return {"mass_kg": limits[binding], "binding": binding, "limits": limits}


def gripper_lumped(mass, com_z):
    return [point("gripper", mass, com_z)]


# 계획 문서 §1 표의 경우들: (그리퍼 질량, 그리퍼 무게중심, 플랜지→오버팩 윗면)
PLAN_CASES = [(70.0, 0.10, 0.20), (100.0, 0.10, 0.20), (130.0, 0.10, 0.20), (100.0, 0.15, 0.30)]
EMPTY_OVERPACK_AND_LID_KG = 40.0  # yaml:config/drum_specs.yaml:24,25 (35 + 5)


def plan_table(robot_key):
    rows = []
    for mg, cg, top in PLAN_CASES:
        grip = gripper_lumped(mg, cg)
        full = max_overpack_mass(ROBOTS[robot_key], grip, top, 1.0)
        safe = max_overpack_mass(ROBOTS[robot_key], grip, top, 0.8)
        rows.append({"gripper_kg": mg, "gripper_com_m": cg, "flange_to_top_m": top,
                     "max_100_kg": math.floor(full["mass_kg"]), "max_80_kg": math.floor(safe["mass_kg"]),
                     "binding_100": full["binding"], "binding_80": safe["binding"]})
    return rows


def _print_tables():
    for key in ("m900ib700e", "m900ib700"):
        print(f"\n{ROBOTS[key].name}  (J5 축 기준, 오버팩 전체 / 내용물 = 전체 - {EMPTY_OVERPACK_AND_LID_KG:.0f} kg)")
        print(f"{'그리퍼':>16} | {'100% 전체':>9} | {'내용물':>6} | {'80% 전체':>8} | {'내용물':>6} | 막는 항목")
        for r in plan_table(key):
            g = f"{r['gripper_kg']:.0f}kg·{r['flange_to_top_m']:.2f}m"
            print(f"{g:>16} | {r['max_100_kg']:>9} | {r['max_100_kg'] - 40:>6} | {r['max_80_kg']:>8} | "
                  f"{r['max_80_kg'] - 40:>6} | {r['binding_80']}")
    print("\n채택안 사용률 (700E, 그리퍼 70 kg · 무게중심 0.10 m · 윗면 0.20 m)")
    for m in (380.0, 400.0):
        u = usage(ROBOTS["m900ib700e"], gripper_lumped(70.0, 0.10) + [overpack(m, 0.20)])
        p = u["pct"]
        print(f"  오버팩 {m:.0f} kg: J5 {u['m45_Nm']:.0f} N·m ({p['m45']:.1f}%), 가반 {u['mass_kg']:.0f} kg ({p['payload']:.0f}%), "
              f"J5 관성 {u['i45_kgm2']:.0f} kg·m² ({p['i45']:.0f}%), J6 관성 {u['i6_kgm2']:.0f} kg·m² ({p['i6']:.0f}%)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    if a.json:
        print(json.dumps({k: plan_table(k) for k in ROBOTS}, indent=1, ensure_ascii=False))
    else:
        _print_tables()
