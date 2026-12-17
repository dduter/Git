"""[한글] 지게차 차체와 시설 장애물 사이의 여유거리 검사 (CPU 전용, Isaac Sim 불필요).

검사 대상 (모두 지게차 차체 직사각형과의 거리):
  - 모든 벽: `compute_facility_walls` 중 충돌이 있고 바닥 가까이에 닿는 것 (바깥벽·중앙벽·칸막이벽·핫셀·제염실)
  - 청정문 · 격리문 기둥 (원기둥)
  - ARM #1 받침대 (원기둥)
  - 출고 도크 롤러 베드
  - 팔레트: 이미 내려놓은 저장 팔레트, Load A/B 팔레트, 출고 도크 오버팩 팔레트

임무가 직접 다루는 팔레트(집을 Load, 내려놓을 칸, 출고 도크)는 `exempt` 로 빼서 검사하지 않는다.
거리는 분리축(SAT) 틈의 최댓값이라 실제 유클리드 거리 이하이므로, 통과하면 안전한 쪽이다.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1] / "scene"
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from facility.layout_spec import STORAGE_BOLLARD_RADIUS_M, compute_facility_walls, storage_door_bollards  # noqa: E402

CLEARANCE_MIN_M = 0.15          # 차체와 장애물 사이 최소 여유
LOW_BODY_FRONT_M = 0.85         # 바닥 가까운 장애물(롤러 베드)에 닿는 앞쪽 끝: 캐리지 앞면(0.81 m). 포크 끝은 베드 위로 지난다
ARM1_PEDESTAL_RADIUS_M = 0.58   # facility_builder 의 ARM #1 받침대 반지름
LOW_WALL_TOP_Z_M = 0.90         # 이 높이 아래까지 내려오는 벽만 차체에 닿는다 (상인방은 제외)

Box = Tuple[float, float, float, float]


def box_gap(origin: Tuple[float, float], heading: float, front: float, rear: float, half_w: float, box: Box) -> float:
    """차체 직사각형(원점 앞 front, 뒤 rear, 반폭 half_w)과 축 정렬 상자 사이의 분리축 틈 (음수 = 겹침)."""
    c, s = math.cos(heading), math.sin(heading)
    x0, x1, y0, y1 = box
    half_l = (front + rear) / 2.0
    mid = (front - rear) / 2.0
    dx = origin[0] + mid * c - (x0 + x1) / 2.0
    dy = origin[1] + mid * s - (y0 + y1) / 2.0
    rx, ry = (x1 - x0) / 2.0, (y1 - y0) / 2.0
    return max(
        abs(dx) - (rx + half_l * abs(c) + half_w * abs(s)),
        abs(dy) - (ry + half_l * abs(s) + half_w * abs(c)),
        abs(dx * c + dy * s) - (half_l + rx * abs(c) + ry * abs(s)),
        abs(dy * c - dx * s) - (half_w + rx * abs(s) + ry * abs(c)),
    )


def circle_gap(origin: Tuple[float, float], heading: float, front: float, rear: float, half_w: float,
               center: Tuple[float, float], radius: float) -> float:
    """차체 직사각형과 원 사이의 틈 (음수 = 겹침)."""
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = center[0] - origin[0], center[1] - origin[1]
    along, across = dx * c + dy * s, -dx * s + dy * c
    edge_x = max(-rear - along, along - front)
    edge_y = abs(across) - half_w
    return math.hypot(max(edge_x, 0.0), max(edge_y, 0.0)) + min(max(edge_x, edge_y), 0.0) - radius


class ClearanceMap:
    def __init__(self, cfg: Dict, *, rear_m: float, half_width_m: float):
        self.rear = float(rear_m)
        self.half_w = float(half_width_m)
        self.boxes: List[Tuple[str, Box]] = []
        self.circles: List[Tuple[str, Tuple[float, float], float]] = []
        self.pallets: Dict[Tuple, Tuple[str, Box]] = {}

        for wall in compute_facility_walls(cfg):
            if not wall.collide or wall.cz - wall.sz / 2.0 > LOW_WALL_TOP_Z_M:
                continue
            self.boxes.append((wall.name, (wall.cx - wall.sx / 2.0, wall.cx + wall.sx / 2.0,
                                           wall.cy - wall.sy / 2.0, wall.cy + wall.sy / 2.0)))
        for gate_id in ("clean_auto_door", "quarantine_auto_door"):
            for tag, xy in storage_door_bollards(cfg, gate_id):
                self.circles.append((f"{gate_id}:{tag}", (float(xy[0]), float(xy[1])), STORAGE_BOLLARD_RADIUS_M))
        arm1 = cfg["cells"]["kuka_1_sorter"]["base_xyz"]
        self.circles.append(("ARM1_Pedestal", (float(arm1[0]), float(arm1[1])), ARM1_PEDESTAL_RADIUS_M))
        # [한글] ARM #1 안전 펜스 앞 충돌 방지 볼라드 (facility_builder: 지름 0.2 m)
        fence = cfg["cells"]["kuka_1_sorter"].get("safety_fence") or {}
        for i, (bx, by) in enumerate(fence.get("bollards_xy") or ()):
            self.circles.append((f"ARM1_FenceBollard_{i}", (float(bx), float(by)), 0.10))
        if fence:                                                # 펜스 막힌 구간 (출입구 사이 칸막이 포함, 기둥 0.06 m)
            from facility.safety_fence import panel_rects

            for i, rect in enumerate(panel_rects(fence, thickness=0.06)):
                self.boxes.append((f"ARM1_Fence_{i}", rect))

        lane = cfg["pallet_lanes"]["south_overpack_lane"]
        lane_w = float(cfg["pallet_lanes"]["lane_width_m"])
        load_x, _ = [float(v) for v in lane["load_xy"]]
        exit_x, exit_y = [float(v) for v in lane["exit_dock_xy"]]
        # facility_builder: 출고 도크 롤러 베드 충돌 상자 (x <= exit_x + 0.36)
        self.boxes.append(("ExitDock_RollerBed", (load_x + lane_w / 2.0, exit_x + 0.36, exit_y - lane_w / 2.0, exit_y + lane_w / 2.0)))

        pz = cfg["pallet_zones"]
        size = float(pz["pallet_size_m"][0])
        # [한글] 바닥에 닿는 시설 장비: 빈 팔레트 스택, 팔레트 공급 벨트, 본선 컨베이어 (후진 중 차 뒤 모서리가 닿아 멈춘 적이 있다)
        ex, ey = [float(v) for v in pz["empty_pallet_stack"]["center_xy"]]
        self.boxes.append(("EmptyPalletStack", (ex - size / 2.0, ex + size / 2.0, ey - size / 2.0, ey + size / 2.0)))
        supply = cfg.get("conveyors", {}).get("pallet_supply")
        if supply:
            (sx0, sy0), (sx1, sy1) = [tuple(map(float, wp)) for wp in supply["waypoints_xy"]]
            half_w = float(supply.get("belt_width_m", 1.50)) / 2.0
            self.boxes.append(("PalletSupplyBelt", (sx1 - half_w, sx1 + half_w, sy1 - size / 2.0 - 0.04, sy0)))
        main = cfg.get("conveyors", {}).get("intake_mainline")
        if main:
            belt_half = float(cfg["conveyors"].get("belt_width_m", 0.88)) / 2.0
            my = float(main["spawn_xy"][1])
            px = float(main["clean_pickup_xy"][0])
            self.boxes.append(("IntakeMainline", (0.80, px + 0.45, my - belt_half, my + belt_half)))
        for grade, key in (("A", "load_a"), ("B", "load_b")):
            self.set_pallet(("load", grade), pz[key]["center_xy"], size, f"Load{grade}_Pallet")
        self.exit_xy = (exit_x, exit_y)

    # ------------------------------------------------------------------ 동적 팔레트
    def set_pallet(self, key: Tuple, center: Sequence[float], size_m: float, name: str = "Pallet") -> None:
        h = float(size_m) / 2.0
        self.pallets[key] = (name, (float(center[0]) - h, float(center[0]) + h, float(center[1]) - h, float(center[1]) + h))

    def remove_pallet(self, key: Tuple) -> None:
        self.pallets.pop(key, None)

    # ------------------------------------------------------------------ 검사
    def gap(self, xy: Tuple[float, float], heading: float, front: float,
            exempt: Iterable[Tuple] = (), exempt_bed: bool = False) -> Tuple[float, str]:
        """가장 가까운 장애물까지의 틈과 그 이름. exempt 의 팔레트와 (선택) 출고 도크 베드는 제외한다."""
        skip = set(exempt)
        best, who = math.inf, ""
        for name, box in self.boxes:
            if exempt_bed and name == "ExitDock_RollerBed":
                continue
            g = box_gap(xy, heading, LOW_BODY_FRONT_M if name == "ExitDock_RollerBed" else front, self.rear, self.half_w, box)
            if g < best:
                best, who = g, name
        for name, center, radius in self.circles:
            g = circle_gap(xy, heading, front, self.rear, self.half_w, center, radius)
            if g < best:
                best, who = g, name
        for key, (name, box) in self.pallets.items():
            if key in skip:
                continue
            g = box_gap(xy, heading, front, self.rear, self.half_w, box)
            if g < best:
                best, who = g, name
        return best, who
