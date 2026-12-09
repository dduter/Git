"""Generate a pixel-accurate static 2D Nav2 occupancy map (.pgm + .yaml) from config/facility_zones.yaml.

Matches the exact wall, gate, tunnel, and aisle geometry built in
src/nuclear_sim_bridge/scripts/poc2_facility_2lane_scene.py so Nav2 localization
and planning align with zero coordinate drift even before final USD assets exist.
"""

from __future__ import annotations

from pathlib import Path
from typing import Tuple
import yaml


FREE_PIXEL = 254
OCCUPIED_PIXEL = 0


def _find_repo_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "facility_zones.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[3]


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
    """Rasterize walls, gates, and static cell equipment from facility_zones.yaml."""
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


def main() -> None:
    root = _find_repo_root()
    zones = yaml.safe_load((root / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    grid = build_facility_map(zones, resolution=0.05)
    pgm_path, yaml_path = grid.write_pgm_and_yaml(root / "config" / "maps", "facility_2lane")
    print(f"Generated 2D map: {pgm_path} ({grid.width}x{grid.height} @ {grid.resolution}m/px)")
    print(f"Generated YAML:   {yaml_path}")


if __name__ == "__main__":
    main()
