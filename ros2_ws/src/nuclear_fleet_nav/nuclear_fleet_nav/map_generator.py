"""Generate a pixel-accurate static 2D Nav2 occupancy map (.pgm + .yaml) from package config/facility_zones.yaml.

Matches the exact wall, gate, tunnel, and aisle geometry of the facility specification
so Nav2 localization and planning align with zero coordinate drift.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Tuple
import yaml


FREE_PIXEL = 254
OCCUPIED_PIXEL = 0


def _find_package_root() -> Path:
    src_pkg = Path(__file__).resolve().parents[1]
    if (src_pkg / "config" / "facility_zones.yaml").is_file():
        return src_pkg
    try:
        from ament_index_python.packages import get_package_share_directory

        share_pkg = Path(get_package_share_directory("nuclear_fleet_nav"))
        if (share_pkg / "config" / "facility_zones.yaml").is_file():
            return share_pkg
    except Exception:
        pass
    return src_pkg


class FacilityMapGrid:
    """2D occupancy grid rasterizer aligned with /map coordinates (meters, Z-up)."""

    def __init__(self, x_min: float, x_max: float, y_min: float, y_max: float, resolution: float = 0.05):
        self.x_min = float(x_min)
        self.x_max = float(x_max)
        self.y_min = float(y_min)
        self.y_max = float(y_max)
        self.resolution = float(resolution)
        self.width = int(round((self.x_max - self.x_min) / self.resolution))
        self.height = int(round((self.y_max - self.y_min) / self.resolution))
        # Row 0 = top of PGM image (y = y_max), row height-1 = bottom (y = y_min)
        self.data = bytearray([FREE_PIXEL] * (self.width * self.height))

    def world_to_pixel(self, x: float, y: float) -> Tuple[int, int]:
        col = int((x - self.x_min) / self.resolution)
        row = self.height - 1 - int((y - self.y_min) / self.resolution)
        return col, row

    def is_free(self, x: float, y: float) -> bool:
        col, row = self.world_to_pixel(x, y)
        if not (0 <= col < self.width and 0 <= row < self.height):
            return False
        return self.data[row * self.width + col] == FREE_PIXEL

    def fill_rect_center(self, cx: float, cy: float, sx: float, sy: float, value: int = OCCUPIED_PIXEL) -> None:
        self.fill_rect_bounds(cx - sx / 2.0, cx + sx / 2.0, cy - sy / 2.0, cy + sy / 2.0, value=value)

    def fill_rect_bounds(
        self, x0: float, x1: float, y0: float, y1: float, value: int = OCCUPIED_PIXEL
    ) -> None:
        c0 = max(0, int((x0 - self.x_min) / self.resolution))
        c1 = min(self.width - 1, int((x1 - self.x_min) / self.resolution))
        r_bottom = min(self.height - 1, self.height - 1 - int((y0 - self.y_min) / self.resolution))
        r_top = max(0, self.height - 1 - int((y1 - self.y_min) / self.resolution))
        for r in range(r_top, r_bottom + 1):
            offset = r * self.width
            for c in range(c0, c1 + 1):
                self.data[offset + c] = value

    def write_pgm_and_yaml(self, out_dir: Path, map_name: str = "facility_2lane") -> Tuple[Path, Path]:
        out_dir.mkdir(parents=True, exist_ok=True)
        pgm_path = out_dir / f"{map_name}.pgm"
        yaml_path = out_dir / f"{map_name}.yaml"

        header = f"P5\n{self.width} {self.height}\n255\n".encode("ascii")
        pgm_path.write_bytes(header + bytes(self.data))

        meta = {
            "image": pgm_path.name,
            "mode": "trinary",
            "resolution": self.resolution,
            "origin": [self.x_min, self.y_min, 0.0],
            "negate": 0,
            "occupied_thresh": 0.65,
            "free_thresh": 0.25,
        }
        yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
        return pgm_path, yaml_path


def build_facility_map(facility_zones: dict, resolution: float = 0.05) -> FacilityMapGrid:
    """Rasterize walls, gates, and static cell equipment from facility_zones.yaml.

    Auto-detects the canonical 36.0m x 20.0m layout vs the legacy 2-lane 18m x 13m PoC.
    """
    if "central_wall_x_m" in facility_zones.get("facility", {}) or "patrol_airlock" in facility_zones.get("enclosures", {}):
        return _build_canonical_facility_map(facility_zones, resolution=resolution)
    return build_facility_2lane_map(facility_zones, resolution=resolution)


def build_facility_2lane_map(facility_zones: dict, resolution: float = 0.05) -> FacilityMapGrid:
    """Rasterize legacy 2-lane PoC walls, gates, and static cell equipment."""
    b = facility_zones["facility"]["bounds_m"]
    t = float(facility_zones["facility"]["shielding_wall_thickness_m"])
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    cx = (x_min + x_max) / 2.0
    cy = (y_min + y_max) / 2.0
    sx = x_max - x_min
    sy = y_max - y_min

    grid = FacilityMapGrid(x_min, x_max, y_min, y_max, resolution=resolution)

    # Outer perimeter walls (North, South, West, East)
    grid.fill_rect_center(cx, y_max - t / 2.0, sx, t)
    grid.fill_rect_center(cx, y_min + t / 2.0, sx, t)
    grid.fill_rect_center(x_min + t / 2.0, cy, t, sy)
    grid.fill_rect_center(x_max - t / 2.0, cy, t, sy)

    # Central vertical shielding wall at X = 0.0 leaving Clean Gate & Quarantine Gate open
    cg = facility_zones["gates"]["clean_gate"]
    qg = facility_zones["gates"]["quarantine_gate"]
    cg_y, cg_w = float(cg["center_xy"][1]), float(cg["width_m"])
    qg_y, qg_w = float(qg["center_xy"][1]), float(qg["width_m"])

    # Segment above Clean Gate
    grid.fill_rect_bounds(-t / 2.0, t / 2.0, cg_y + cg_w / 2.0, y_max)
    # Middle pillar between Quarantine Gate and Clean Gate
    grid.fill_rect_bounds(-t / 2.0, t / 2.0, qg_y + qg_w / 2.0, cg_y - cg_w / 2.0)
    # Segment below Quarantine Gate
    grid.fill_rect_bounds(-t / 2.0, t / 2.0, y_min, qg_y - qg_w / 2.0)

    # Horizontal shielding divider separating Clean Lane & Quarantine Lane (leaving East Cross-Aisle open!)
    cross_x = float(facility_zones["lanes"]["cross_aisle_east"]["x_center_m"])
    cross_w = float(facility_zones["lanes"]["cross_aisle_east"]["width_m"])
    divider_x_end = min(7.4, cross_x - cross_w / 2.0 - 0.1)
    grid.fill_rect_bounds(0.2, divider_x_end, -0.3 - t / 2.0, -0.3 + t / 2.0)

    # Storage bay shielding dividers (North A/B/C and South Q1/Q2) matching PoC 2 / PoC 4 3D walls
    for bx in (0.8, 3.6, 6.4, 9.2):
        grid.fill_rect_center(bx, 5.0, 0.30, 3.0)
    for qx in (1.4, 4.7, 8.0):
        grid.fill_rect_center(qx, -5.1, 0.30, 2.8)

    # Static left-zone equipment (intake conveyor + tunnel + overpack dispenser tunnel + KUKA bases)
    conv = facility_zones["cells"]["intake_conveyor"]
    tcx, tcy = map(float, conv["tunnel_center_xy"])
    tsx, tsy, _ = map(float, conv["tunnel_size_xyz"])
    grid.fill_rect_center(tcx, tcy, tsx, tsy)
    grid.fill_rect_center(-5.8, float(conv["inspect_stop_xy"][1]), 3.0, 0.9)

    k2 = facility_zones["cells"]["kuka_2_overpack"]
    otx, oty = map(float, k2["overpack_dispenser_tunnel_xy"])
    osx, osy, _ = map(float, k2["overpack_dispenser_size_xyz"])
    grid.fill_rect_center(otx, oty, osx, osy)

    # KUKA robot pedestals (1.0m x 1.0m keepout around manipulator bases)
    for key in ("kuka_1_sorter", "kuka_2_overpack"):
        bx, by, _ = map(float, facility_zones["cells"][key]["base_xyz"])
        grid.fill_rect_center(bx, by, 1.0, 1.0)

    return grid


def _build_canonical_facility_map(facility_zones: dict, resolution: float = 0.05) -> FacilityMapGrid:
    """Rasterize the canonical 36.0m x 20.0m shielded architectural layout into a 2D Nav2 occupancy map.

    Auto-doors and Patrol Airlock openings are left FREE in the static map so Nav2
    can plan through them while dynamic LiDAR + PatrolAirlock handshake enforce closed-door stops.
    """
    fac = facility_zones["facility"]
    b = fac["bounds_m"]
    t_outer = float(fac["shielding_wall_thickness_m"])
    t_central = float(fac.get("central_wall_thickness_m", t_outer))
    t_divider = float(fac.get("storage_divider_thickness_m", t_outer))
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    cx_central = float(fac["central_wall_x_m"])
    cy_div = float(fac["storage_divider_y_m"])

    grid = FacilityMapGrid(x_min, x_max, y_min, y_max, resolution=resolution)

    # Outer 0.80m reinforced concrete perimeter walls
    grid.fill_rect_bounds(x_min, x_max, y_max - t_outer, y_max)
    grid.fill_rect_bounds(x_min, x_max, y_min, y_min + t_outer)
    grid.fill_rect_bounds(x_min, x_min + t_outer, y_min, y_max)
    grid.fill_rect_bounds(x_max - t_outer, x_max, y_min, y_max)

    # Central 1.00m heavy concrete shielding wall (leaving Clean Auto-Door & Quarantine Auto-Door open)
    cd = facility_zones["gates"]["clean_auto_door"]
    qd = facility_zones["gates"]["quarantine_auto_door"]
    cd_y0 = float(cd["center_xy"][1]) - float(cd["width_m"]) / 2.0
    cd_y1 = float(cd["center_xy"][1]) + float(cd["width_m"]) / 2.0
    qd_y0 = float(qd["center_xy"][1]) - float(qd["width_m"]) / 2.0
    qd_y1 = float(qd["center_xy"][1]) + float(qd["width_m"]) / 2.0
    grid.fill_rect_bounds(cx_central - t_central / 2.0, cx_central + t_central / 2.0, y_min, qd_y0)
    grid.fill_rect_bounds(cx_central - t_central / 2.0, cx_central + t_central / 2.0, qd_y1, cd_y0)
    grid.fill_rect_bounds(cx_central - t_central / 2.0, cx_central + t_central / 2.0, cd_y1, y_max)

    # East Storage 1.00m horizontal shielding divider + Patrol Airlock side walls (leaving North & South doors open)
    pa = facility_zones["enclosures"]["patrol_airlock"]["rect_xy"]
    grid.fill_rect_bounds(cx_central + t_central / 2.0, float(pa[0]), cy_div - t_divider / 2.0, cy_div + t_divider / 2.0)
    grid.fill_rect_bounds(float(pa[2]), x_max - t_outer, cy_div - t_divider / 2.0, cy_div + t_divider / 2.0)
    grid.fill_rect_bounds(float(pa[0]) - 0.11, float(pa[0]) + 0.11, float(pa[1]), float(pa[3]))
    grid.fill_rect_bounds(float(pa[2]) - 0.11, float(pa[2]) + 0.11, float(pa[1]), float(pa[3]))

    # West reception hall fixed equipment (Decon Booth, 0.60m-walled Hot Cell, dynamic conveyors, ARM #1)
    db = facility_zones["enclosures"]["decon_booth"]["rect_xy"]
    hc_spec = facility_zones["enclosures"]["overpack_hot_cell"]
    hc = hc_spec["rect_xy"]
    hc_t = float(hc_spec.get("wall_thickness_m", fac.get("hotcell_wall_thickness_m", 0.60)))
    grid.fill_rect_bounds(float(db[0]), float(db[2]), float(db[1]), float(db[3]))
    grid.fill_rect_bounds(
        float(hc[0]) - hc_t / 2.0,
        float(hc[2]) + hc_t / 2.0,
        float(hc[1]) - hc_t / 2.0,
        float(hc[3]) + hc_t / 2.0,
    )

    conv = facility_zones["conveyors"]
    im = conv["intake_mainline"]
    bw = float(conv.get("belt_width_m", 0.88))
    mainline_y = float(im["scanner_xy"][1])
    pickup_x = float(im["clean_pickup_xy"][0])
    grid.fill_rect_bounds(t_outer, pickup_x + 0.45, mainline_y - bw / 2.0 - 0.06, mainline_y + bw / 2.0 + 0.06)

    supply = conv.get("pallet_supply")
    if supply:
        (px0, py0), (_, py1) = supply["waypoints_xy"]
        half = float(supply.get("belt_width_m", 1.50)) / 2.0
        grid.fill_rect_bounds(float(px0) - half, float(px0) + half, float(py1) - 0.72, float(py0))

    by_wps = conv["enclosed_bypass_tunnel"]["waypoints_xy"]
    by_x, by_y = float(by_wps[0][0]), float(by_wps[1][1])
    grid.fill_rect_bounds(by_x - 0.50, by_x + 0.50, by_y - 0.50, mainline_y)
    grid.fill_rect_bounds(by_x - 0.50, float(hc[0]), by_y - 0.50, by_y + 0.50)

    di_x, di_y = map(float, facility_zones["gates"]["decon_intake_shutter"]["center_xy"])
    dp_x, _ = map(float, facility_zones["gates"]["decon_pass_shutter"]["center_xy"])
    grid.fill_rect_bounds(di_x - 0.45, dp_x + 0.45, di_y, mainline_y - bw / 2.0)

    a1 = facility_zones["cells"]["kuka_1_sorter"]["base_xyz"]
    grid.fill_rect_center(float(a1[0]), float(a1[1]), 1.0, 1.0)
    _fill_safety_fence(grid, facility_zones["cells"]["kuka_1_sorter"].get("safety_fence"))
    # Note: Floor-marked Load A/B, Buffer A/B & Empty Stack remain FREE for Forklift access!

    # Individual per-pallet storage keepouts so Nova Carter can navigate inter-pallet aisles
    for zone_id, zspec in facility_zones["storage_zones"].items():
        slots = zspec.get("slots_xy", [])
        if not slots:
            continue
        half_pad = 0.65 if zone_id in ("A", "B") else 0.56
        for sxy in slots:
            sx, sy = float(sxy[0]), float(sxy[1])
            grid.fill_rect_bounds(sx - half_pad, sx + half_pad, sy - half_pad, sy + half_pad)

    return grid


FENCE_THICKNESS_M = 0.10    # 지도에 그릴 펜스 두께 (기둥 0.06 m 를 덮고 한 칸 이상)


def fence_wall_rects(fence) -> list:
    """ARM #1 안전 펜스(cells.kuka_1_sorter.safety_fence)의 막힌 변 사각형 (x0, x1, y0, y1) 목록.

    openings 의 구간(라이트 커튼 = 지게차 진입, 컨베이어 통과)은 비워 둔다.
    """
    if not fence:
        return []
    x0, y0, x1, y1 = (float(v) for v in fence["rect_xy"])
    half = FENCE_THICKNESS_M / 2.0
    sides = {"south": ("y", y0, x0, x1), "north": ("y", y1, x0, x1),
             "west": ("x", x0, y0, y1), "east": ("x", x1, y0, y1)}
    cuts = {k: [] for k in sides}
    for o in fence.get("openings") or []:
        if str(o.get("kind", "open")) == "door":                       # 점검용 문은 닫혀 있으니 벽으로 봄
            continue
        cuts[str(o["side"])].append((float(o["from"]), float(o["to"])))
    rects = []
    wall_sides = {str(v) for v in fence.get("wall_sides") or ()}   # 벽이 대신하는 변 (벽은 이미 지도에 있음)
    for side, (axis, fixed, lo, hi) in sides.items():
        if side in wall_sides:
            continue
        start = lo
        spans = []
        for a, b in sorted(cuts[side]):
            if a > start:
                spans.append((start, a))
            start = max(start, b)
        if start < hi:
            spans.append((start, hi))
        for a, b in spans:
            if axis == "y":
                rects.append((a - half, b + half, fixed - half, fixed + half))
            else:
                rects.append((fixed - half, fixed + half, a - half, b + half))
    return rects


def _fill_safety_fence(grid: "FacilityMapGrid", fence) -> None:
    for x0, x1, y0, y1 in fence_wall_rects(fence):
        grid.fill_rect_bounds(x0, x1, y0, y1)
    for bx, by in (fence or {}).get("bollards_xy") or ():                # 지게차 충돌 방지 볼라드
        grid.fill_rect_center(float(bx), float(by), 0.20, 0.20)


def main() -> None:
    pkg_root = _find_package_root()
    ap = argparse.ArgumentParser(description="Generate static 2D Nav2 occupancy maps from facility_zones.yaml")
    ap.add_argument("--config-dir", type=Path, default=pkg_root / "config")
    ap.add_argument("--out-dir", type=Path, default=pkg_root / "maps")
    ap.add_argument("--zones-file", default="facility_zones.yaml")
    ap.add_argument("--name", default="facility", help="지도 파일 이름")
    args = ap.parse_args()

    zones = yaml.safe_load((args.config_dir / args.zones_file).read_text(encoding="utf-8"))
    grid = build_facility_map(zones, resolution=0.05)
    pgm_path, yaml_path = grid.write_pgm_and_yaml(args.out_dir, args.name)
    print(f"Generated 2D map: {pgm_path} ({grid.width}x{grid.height} @ {grid.resolution}m/px)")
    print(f"Generated YAML:   {yaml_path}")

    legacy_cfg_path = args.config_dir / "facility_2lane_zones.yaml"
    if args.name == "facility" and legacy_cfg_path.is_file():
        legacy_zones = yaml.safe_load(legacy_cfg_path.read_text(encoding="utf-8"))
        legacy_grid = build_facility_map(legacy_zones, resolution=0.05)
        legacy_pgm, legacy_yaml = legacy_grid.write_pgm_and_yaml(args.out_dir, "facility_2lane")
        print(f"Generated 2-lane map: {legacy_pgm} ({legacy_grid.width}x{legacy_grid.height} @ {legacy_grid.resolution}m/px)")
        print(f"Generated YAML:       {legacy_yaml}")


if __name__ == "__main__":
    main()
