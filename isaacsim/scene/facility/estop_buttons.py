"""ARM #1 안전 펜스의 비상정지 버튼 모형 (위치 계산은 순수 파이썬, 모형 만들기만 pxr).

모형만 있습니다: 눌러도 아무것도 멈추지 않습니다 (시뮬레이션의 비상정지는 지금처럼 관제 -> line_cmd 의 estop).
위치는 펜스 설정 (facility_zones.yaml 의 cells.kuka_1_sorter.safety_fence) 에서 계산하므로 설정을 따로 두지 않습니다.

위치 규칙 (ISO 13850, IEC 60204-1 10.7, ISO 10218-2 의 비상정지 장치 배치)
  - 출입할 수 있는 곳마다 하나: 지게차 출입구 (라이트 커튼), 점검용 문, 컨베이어 개구부. 벽이 대신하는 변에는 두지 않음.
  - 펜스 바깥 면 (위험 구역 밖) 의 막힌 패널에, 개구부 가장자리에서 EDGE_OFFSET_M 떨어진 곳: 출입하려는 사람 손이 바로 닿고,
    지게차 · 컨베이어가 지나가는 개구부 안에는 들지 않음. 옆이 다른 개구부면 반대쪽 가장자리에 둠.
  - 누르는 면 높이 BUTTON_Z_M (바닥에서 0.6 ~ 1.7 m: IEC 60204-1 10.1.2 의 조작기 높이, EN 894-3 의 손 닿는 범위).
  - 생김새: 노란 바탕 함 + 빨간 버섯형 (지름 MUSHROOM_DIAMETER_M >= 40 mm), 눌리면 잠기고 돌려서 푸는 형식으로 가정.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Tuple

EDGE_OFFSET_M = 0.35            # 개구부 가장자리에서 버튼 중심까지 (커튼 · 문 기둥 0.06 m 밖)
BUTTON_Z_M = 1.10               # 버섯 중심 높이
MIN_Z_M, MAX_Z_M = 0.6, 1.7     # 조작기 높이 범위
MUSHROOM_DIAMETER_M = 0.05
HOUSING_SIZE_M = (0.10, 0.08, 0.12)   # (폭, 펜스에서 튀어나온 깊이, 높이)
PANEL_HALF_T_M = 0.015          # 철망 패널 두께 0.03 의 절반 (facility_builder._build_arm1_safety_fence)
OUTWARD = {"south": (0.0, -1.0), "north": (0.0, 1.0), "west": (-1.0, 0.0), "east": (1.0, 0.0)}
ACCESS_KINDS = ("light_curtain", "door", "conveyor")


def _side_line(fence: Dict, side: str) -> Tuple[str, float, float, float]:
    x0, y0, x1, y1 = (float(v) for v in fence["rect_xy"])
    return {"south": ("y", y0, x0, x1), "north": ("y", y1, x0, x1),
            "west": ("x", x0, y0, y1), "east": ("x", x1, y0, y1)}[side]


def button_poses(fence: Optional[Dict]) -> List[Dict]:
    """버튼마다 dict(name, side, opening, xy=(x, y) 버섯 중심, z, normal=(nx, ny) 바깥 방향)."""
    if not fence:
        return []
    walls = {str(v) for v in fence.get("wall_sides") or ()}
    openings = [o for o in fence.get("openings") or [] if str(o["side"]) not in walls]
    out: List[Dict] = []
    for o in openings:
        kind = str(o.get("kind", "open"))
        if kind not in ACCESS_KINDS:
            continue
        side = str(o["side"])
        axis, fixed, lo, hi = _side_line(fence, side)
        a, b = sorted((float(o["from"]), float(o["to"])))
        others = [(float(p["from"]), float(p["to"])) for p in openings if p is not o and str(p["side"]) == side]

        def free(u: float) -> bool:
            return lo + 0.10 <= u <= hi - 0.10 and not any(min(p) - 0.10 <= u <= max(p) + 0.10 for p in others)

        u = next((c for c in (b + EDGE_OFFSET_M, a - EDGE_OFFSET_M) if free(c)), None)
        if u is None:
            raise ValueError(f"안전 펜스 {side} 의 개구부 {a:.2f} ~ {b:.2f} 옆에 비상정지 버튼을 둘 막힌 패널이 없습니다")
        nx, ny = OUTWARD[side]
        depth = PANEL_HALF_T_M + HOUSING_SIZE_M[1]
        xy = (u, fixed) if axis == "y" else (fixed, u)
        xy = (xy[0] + nx * depth, xy[1] + ny * depth)
        name = str(o.get("name") or f"{side.title()}{kind.title().replace('_', '')}")
        out.append(dict(name=f"EStop_{name}", side=side, opening=kind, xy=xy, z=BUTTON_Z_M, normal=(nx, ny)))
    return out


def build_estop_buttons(stage, root: str, fence: Optional[Dict], add_box: Callable, add_cyl: Callable,
                        preview_mat: Callable) -> int:
    """button_poses 자리에 모형을 만듭니다 (충돌 없음, 동작 연결 없음). 만든 버튼 수를 돌려줍니다."""
    poses = button_poses(fence)
    if not poses:
        return 0
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, root)
    yellow = preview_mat(stage, f"{root}/Looks/EStopYellow", (0.98, 0.80, 0.02), roughness=0.6)
    red = preview_mat(stage, f"{root}/Looks/EStopRed", (0.85, 0.04, 0.04), roughness=0.4)
    w, d, h = HOUSING_SIZE_M
    for p in poses:
        path = f"{root}/{p['name']}"
        UsdGeom.Xform.Define(stage, path)
        nx, ny = p["normal"]
        cx, cy = p["xy"][0] - nx * d / 2.0, p["xy"][1] - ny * d / 2.0          # 함 중심 (버섯은 앞면에)
        size = (d, w, h) if nx else (w, d, h)
        add_box(stage, f"{path}/Housing", (cx, cy, p["z"]), size, yellow, collide=False)
        cap = (p["xy"][0] + nx * 0.0125, p["xy"][1] + ny * 0.0125, p["z"])
        add_cyl(stage, f"{path}/Mushroom", cap, MUSHROOM_DIAMETER_M / 2.0, 0.025, red, collide=False,
                axis="X" if nx else "Y")
        prim = stage.GetPrimAtPath(path)
        if hasattr(prim, "SetCustomDataByKey"):                       # test_facility.py 의 가짜 pxr 에는 없음
            prim.SetCustomDataByKey("estop", {"model_only": True, "standard": "ISO 13850 / IEC 60204-1 10.7",
                                              "opening": p["opening"], "side": p["side"]})
    return len(poses)

