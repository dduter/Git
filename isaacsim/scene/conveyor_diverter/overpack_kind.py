"""재포장 라인이 쓰는 320L 오버팩 종류 (pxr · Isaac Sim 없이 import).

  band    scene/assets/drum_overpack_band 의 Overpack320L (밴드 잠금형). 기본 (--seal 없이)
  flange  scene/assets/overpack_320l_flange (플랜지 볼트 체결형). build_intake_line.py --seal (intake_line.sh 기본)

종류는 재생용 USD 에 적어 둡니다 (오버팩 원형 prim 의 ATTR, lid_seal_usd.py 가 씀). USD 를 만들 때는 build_intake_line.py 가,
재생할 때는 repack_runtime.OverpackCell 이 그 값을 읽어 select() 를 부릅니다.

select() 는 overpack_cell.py 의 OVERPACK_FLOOR_M · OVERPACK_INNER_RADIUS_M · OVERPACK_BODY_HEIGHT_M 과 drum_locator.py 의
OVERPACK_OUTER_RADIUS_M 을 고른 종류의 값으로 바꿉니다 (두 모듈은 import 할 때 selected() 의 값으로 시작합니다).
"""
from __future__ import annotations

from dataclasses import dataclass
import sys

ATTR = "intake:overpackKind"        # 오버팩 원형 prim 의 속성 (token)


@dataclass(frozen=True)
class OverpackKind:
    name: str
    floor: float                # 안쪽 바닥 (몸통 밑면 기준, m)
    inner_radius: float
    body_height: float          # 몸통 윗면 = 드럼 밑면이 이 아래면 안에 든 것
    locator_radius: float       # 위치 측정 커튼이 맞는 벽 충돌체 바깥면 (32 각기둥의 면 중심과 꼭짓점 사이)


# make_drum_assets.py: OP_FLOOR_Z, OP_R_IN, OP_H_BODY. 벽 상자 바깥면 중심 0.3488 (OP_R_IN + OP_WALL_COL_T)
BAND = OverpackKind("band", 0.010, 0.3388, 0.948, 0.3494)
# tools/build_flange_bolt_overpack.py: FLOOR, R_IN, H. 벽 상자 바깥면 중심 0.359 (R_IN + 0.012)
FLANGE = OverpackKind("flange", 0.013, 0.347, 0.955, 0.3596)
KINDS = {kind.name: kind for kind in (BAND, FLANGE)}
_selected = BAND


def selected() -> OverpackKind:
    return _selected


def select(name) -> OverpackKind:
    """오버팩 종류를 고르고, 이미 import 된 overpack_cell · drum_locator 의 치수 상수를 그 값으로 바꿉니다."""
    global _selected
    name = (str(name) if name else BAND.name).strip().lower()
    if name not in KINDS:
        raise ValueError(f"오버팩 종류는 {' | '.join(KINDS)} 중 하나입니다: {name!r}")
    _selected = kind = KINDS[name]
    package = __name__.rpartition(".")[0]
    for module, values in (("overpack_cell", dict(OVERPACK_FLOOR_M=kind.floor, OVERPACK_INNER_RADIUS_M=kind.inner_radius,
                                                  OVERPACK_BODY_HEIGHT_M=kind.body_height)),
                           ("drum_locator", dict(OVERPACK_OUTER_RADIUS_M=kind.locator_radius))):
        loaded = sys.modules.get(f"{package}.{module}" if package else module)
        if loaded is not None:
            for key, value in values.items():
                setattr(loaded, key, value)
    return kind
