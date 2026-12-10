"""CPU-safe v6.1 Facility Layout Specification, Geometry Computation & Validation.

Single Source of Truth shared by:
- 3D Isaac Sim USD builder (`facility_v6_builder.py`)
- 2D Nav2 occupancy map rasterizer (`nuclear_fleet_nav/map_generator.py`)
- Industrial Safety Auto-Door & Airlock controller (`auto_door_controller.py`)
- 3-Branch Radiation-Ordered Conveyor & Pallet router (`conveyor_router.py`)
- Central SCADA HMI floorplan (`nuclear_manager/dashboard_server.py`)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple
import yaml


def find_repo_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "facility_v6_zones.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[2]


def load_v6_config(config_path: Optional[Path] = None) -> Dict:
    path = Path(config_path) if config_path else (find_repo_root() / "config" / "facility_v6_zones.yaml")
    with open(path, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh) or {}


@dataclass(frozen=True)
class WallBox:
    name: str
    cx: float
    cy: float
    cz: float
    sx: float
    sy: float
    sz: float
    material: str = "concrete_formed"
    collide: bool = True


def _wall_segment_x(
    name: str, x0: float, x1: float, cy: float, thickness: float, height: float,
    z0: float = 0.0, material: str = "concrete_formed",
) -> WallBox:
    return WallBox(
        name=name,
        cx=(x0 + x1) / 2.0,
        cy=cy,
        cz=z0 + height / 2.0,
        sx=abs(x1 - x0),
        sy=thickness,
        sz=height,
        material=material,
    )


def _wall_segment_y(
    name: str, cx: float, y0: float, y1: float, thickness: float, height: float,
    z0: float = 0.0, material: str = "concrete_formed",
) -> WallBox:
    return WallBox(
        name=name,
        cx=cx,
        cy=(y0 + y1) / 2.0,
        cz=z0 + height / 2.0,
        sx=thickness,
        sy=abs(y1 - y0),
        sz=height,
        material=material,
    )


def compute_facility_v6_walls(cfg: Dict) -> List[WallBox]:
    """Compute exact 3D wall boxes with door/tunnel cutouts and overhead lintels."""
    fac = cfg["facility"]
    b = fac["bounds_m"]
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    t = float(fac["shielding_wall_thickness_m"])
    h = float(fac["wall_height_m"])
    cx_central = float(fac["central_wall_x_m"])
    cy_div = float(fac["storage_divider_y_m"])

    gates = cfg["gates"]
    enc = cfg["enclosures"]
    pl = cfg["pallet_lanes"]

    walls: List[WallBox] = []

    # 1. West Exterior Wall (cutout for Intake Conveyor at Y in [13.95, 15.15], Z < 1.85)
    intake_y0, intake_y1, intake_h = 13.95, 15.15, 1.85
    walls.append(_wall_segment_y("WestWall_South", x_min + t / 2, y_min, intake_y0, t, h))
    walls.append(_wall_segment_y("WestWall_North", x_min + t / 2, intake_y1, y_max, t, h))
    walls.append(_wall_segment_y("WestWall_IntakeLintel", x_min + t / 2, intake_y0, intake_y1, t, h - intake_h, z0=intake_h))

    # 2. East Exterior Wall (solid)
    walls.append(_wall_segment_y("EastWall", x_max - t / 2, y_min, y_max, t, h))

    # 3. North Exterior Wall (cutouts for Lane A & Lane B empty pallet tunnels, Z < 1.65)
    la_t = pl["north_lane_a_short"]["tunnel_rect_xy"]
    lb_t = pl["north_lane_b"]["tunnel_rect_xy"]
    t_h = 1.65
    walls.append(_wall_segment_x("NorthWall_West", x_min, la_t[0], y_max - t / 2, t, h))
    walls.append(_wall_segment_x("NorthWall_LintelA", la_t[0], la_t[2], y_max - t / 2, t, h - t_h, z0=t_h))
    walls.append(_wall_segment_x("NorthWall_MidAB", la_t[2], lb_t[0], y_max - t / 2, t, h))
    walls.append(_wall_segment_x("NorthWall_LintelB", lb_t[0], lb_t[2], y_max - t / 2, t, h - t_h, z0=t_h))
    walls.append(_wall_segment_x("NorthWall_East", lb_t[2], x_max, y_max - t / 2, t, h))

    # 4. South Exterior Wall (cutout for South 320L Overpack supply tunnel, Z < 1.85)
    so_t = pl["south_overpack_lane"]["tunnel_rect_xy"]
    so_h = 1.85
    walls.append(_wall_segment_x("SouthWall_West", x_min, so_t[0], y_min + t / 2, t, h))
    walls.append(_wall_segment_x("SouthWall_LintelOverpack", so_t[0], so_t[2], y_min + t / 2, t, h - so_h, z0=so_h))
    walls.append(_wall_segment_x("SouthWall_East", so_t[2], x_max, y_min + t / 2, t, h))

    # 5. Central Vertical Shielding Wall (Clean Auto-Door + Quarantine Auto-Door cutouts)
    cd = gates["clean_auto_door"]
    qd = gates["quarantine_auto_door"]
    cd_y0, cd_y1, cd_h = cd["center_xy"][1] - cd["width_m"] / 2, cd["center_xy"][1] + cd["width_m"] / 2, cd["height_m"]
    qd_y0, qd_y1, qd_h = qd["center_xy"][1] - qd["width_m"] / 2, qd["center_xy"][1] + qd["width_m"] / 2, qd["height_m"]
    walls.append(_wall_segment_y("CentralWall_South", cx_central, y_min, qd_y0, t, h))
    walls.append(_wall_segment_y("CentralWall_QuarantineLintel", cx_central, qd_y0, qd_y1, t, h - qd_h, z0=qd_h))
    walls.append(_wall_segment_y("CentralWall_Mid", cx_central, qd_y1, cd_y0, t, h))
    walls.append(_wall_segment_y("CentralWall_CleanLintel", cx_central, cd_y0, cd_y1, t, h - cd_h, z0=cd_h))
    walls.append(_wall_segment_y("CentralWall_North", cx_central, cd_y1, y_max, t, h))

    # 6. East Storage Horizontal Shielding Divider (separates Clean Storage & Isolation Room)
    # Stops cleanly at Patrol Airlock west wall (24.65) and resumes from east wall (26.45 -> 27.5)
    pa = enc["patrol_airlock"]["rect_xy"]  # [24.65, 7.10, 26.45, 9.70]
    walls.append(_wall_segment_x("StorageDivider_Main", cx_central + t / 2, pa[0], cy_div, t, h))
    walls.append(_wall_segment_x("StorageDivider_EastStub", pa[2], x_max, cy_div, t, h))

    # 7. Patrol Airlock Enclosure (enclosed vestibule with North & South interlocked doors)
    pa_h = float(enc["patrol_airlock"]["height_m"])
    pa_t = 0.22
    pan = gates["patrol_airlock_north"]
    pas = gates["patrol_airlock_south"]
    walls.append(_wall_segment_y("PatrolAirlock_WestWall", pa[0], pa[1], pa[3], pa_t, pa_h, material="steel_carbon"))
    walls.append(_wall_segment_y("PatrolAirlock_EastWall", pa[2], pa[1], pa[3], pa_t, pa_h, material="steel_carbon"))
    # Overhead lintels above North & South Airlock doors
    walls.append(_wall_segment_x(
        "PatrolAirlock_NorthLintel", pa[0], pa[2], pa[3], pa_t, pa_h - float(pan["height_m"]),
        z0=float(pan["height_m"]), material="steel_carbon",
    ))
    walls.append(_wall_segment_x(
        "PatrolAirlock_SouthLintel", pa[0], pa[2], pa[1], pa_t, pa_h - float(pas["height_m"]),
        z0=float(pas["height_m"]), material="steel_carbon",
    ))

    # 8. Negative-Pressure Decon Booth Enclosure (glass/stainless walls with North intake/PASS + East FAIL cutouts)
    db = enc["decon_booth"]["rect_xy"]  # [3.90, 3.80, 7.20, 8.50]
    db_h = float(enc["decon_booth"]["height_m"])
    db_t = 0.14
    walls.append(_wall_segment_y("DeconBooth_West", db[0], db[1], db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_South", db[0], db[2], db[1], db_t, db_h, material="glass_booth"))
    # North wall with 2 shutter cutouts (5.05 intake, 6.45 clean PASS)
    walls.append(_wall_segment_x("DeconBooth_North_W", db[0], 4.52, db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_Mid", 5.58, 5.92, db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_E", 6.98, db[2], db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_Lintel1", 4.52, 5.58, db[3], db_t, db_h - 1.35, z0=1.35, material="steel_stainless"))
    walls.append(_wall_segment_x("DeconBooth_North_Lintel2", 5.92, 6.98, db[3], db_t, db_h - 1.35, z0=1.35, material="steel_stainless"))

    # 9. Sealed Overpack Hot Cell (-Pressure, shares X=7.20 wall with Decon Booth!)
    hc = enc["overpack_hot_cell"]["rect_xy"]  # [7.20, 1.10, 11.55, 7.60]
    hc_h = float(enc["overpack_hot_cell"]["height_m"])
    hc_t = 0.20
    # Shared West wall (X=7.20): cutouts for Bypass Entry (Y=2.50) and Decon FAIL Shutter (Y=5.60)
    walls.append(_wall_segment_y("HotCell_West_S", hc[0], hc[1], 1.97, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_BypassLintel", hc[0], 1.97, 3.03, hc_t, hc_h - 1.35, z0=1.35, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_Mid", hc[0], 3.03, 5.07, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_FailLintel", hc[0], 5.07, 6.13, hc_t, hc_h - 1.35, z0=1.35, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_N", hc[0], 6.13, max(hc[3], db[3]), hc_t, hc_h, material="steel_carbon"))
    # North wall of Hot Cell
    walls.append(_wall_segment_x("HotCell_North", hc[0], hc[2], hc[3], hc_t, hc_h, material="steel_carbon"))
    # South wall of Hot Cell (cutout for South 320L supply at X in [9.45, 10.95])
    walls.append(_wall_segment_x("HotCell_South_W", hc[0], 9.45, hc[1], hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_South_Lintel", 9.45, 10.95, hc[1], hc_t, hc_h - 1.80, z0=1.80, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_South_E", 10.95, hc[2], hc[1], hc_t, hc_h, material="steel_carbon"))
    # East wall of Hot Cell (cutout for Sealed 320L Exit Airlock at Y=3.80, width=1.50)
    hx = gates["hotcell_exit_airlock"]
    hx_y0, hx_y1, hx_h = hx["center_xy"][1] - hx["width_m"] / 2, hx["center_xy"][1] + hx["width_m"] / 2, hx["height_m"]
    walls.append(_wall_segment_y("HotCell_East_S", hc[2], hc[1], hx_y0, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_East_Lintel", hc[2], hx_y0, hx_y1, hc_t, hc_h - hx_h, z0=hx_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_East_N", hc[2], hx_y1, hc[3], hc_t, hc_h, material="steel_carbon"))

    return walls


def validate_v6_layout(cfg: Dict) -> Dict[str, float]:
    """Verify key industrial safety & reach invariants of the v6.1 layout."""
    arm1 = cfg["cells"]["kuka_1_sorter"]
    a1x, a1y = float(arm1["base_xyz"][0]), float(arm1["base_xyz"][1])
    reach1 = float(arm1["reach_m"])
    p_xy = arm1["pickup_xy"]
    la_xy = arm1["clean_pallet_docks_xy"]["A"]
    lb_xy = arm1["clean_pallet_docks_xy"]["B"]

    d_pickup = math.hypot(p_xy[0] - a1x, p_xy[1] - a1y)
    d_load_a = math.hypot(la_xy[0] - a1x, la_xy[1] - a1y)
    d_load_b = math.hypot(lb_xy[0] - a1x, lb_xy[1] - a1y)

    hc = cfg["enclosures"]["overpack_hot_cell"]
    a2x, a2y = float(hc["arm2_base_xyz"][0]), float(hc["arm2_base_xyz"][1])
    reach2 = float(cfg["cells"]["kuka_2_overpack"]["reach_m"])
    d_lid = math.hypot(hc["lid_magazine_xy"][0] - a2x, hc["lid_magazine_xy"][1] - a2y)
    d_op = math.hypot(hc["overpack_load_xy"][0] - a2x, hc["overpack_load_xy"][1] - a2y)
    d_fail = math.hypot(hc["decon_fail_handoff_xy"][0] - a2x, hc["decon_fail_handoff_xy"][1] - a2y)
    d_bypass = math.hypot(hc["bypass_handoff_xy"][0] - a2x, hc["bypass_handoff_xy"][1] - a2y)

    corridor_w = float(cfg["facility"]["central_wall_x_m"]) - float(hc["rect_xy"][2])
    pa = cfg["enclosures"]["patrol_airlock"]["rect_xy"]
    airlock_w = pa[2] - pa[0]
    airlock_l = pa[3] - pa[1]

    # Radiation order check along intake (+X: highest -> lowest)
    conv = cfg["conveyors"]["intake_mainline"]
    x1 = float(conv["diverter_1_high_dose_xy"][0])
    x2 = float(conv["diverter_2_surface_decon_xy"][0])
    x3 = float(conv["clean_pickup_xy"][0])
    assert x1 < x2 < x3, f"Radiation order violated: {x1}, {x2}, {x3}"
    assert max(d_pickup, d_load_a, d_load_b) < reach1, "ARM #1 reach exceeded"
    assert max(d_lid, d_op, d_fail, d_bypass) < reach2, "ARM #2 reach exceeded"
    assert corridor_w >= 4.65, f"Forklift corridor too narrow: {corridor_w:.2f}m"
    assert airlock_w >= 1.5 and airlock_l >= 2.2, "Patrol airlock too tight for Nova Carter"

    return {
        "arm1_pickup_m": round(d_pickup, 3),
        "arm1_load_a_m": round(d_load_a, 3),
        "arm1_load_b_m": round(d_load_b, 3),
        "arm2_lid_m": round(d_lid, 3),
        "arm2_overpack_m": round(d_op, 3),
        "arm2_fail_handoff_m": round(d_fail, 3),
        "arm2_bypass_handoff_m": round(d_bypass, 3),
        "forklift_corridor_m": round(corridor_w, 3),
        "patrol_airlock_w_m": round(airlock_w, 3),
        "patrol_airlock_l_m": round(airlock_l, 3),
    }
