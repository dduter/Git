"""CPU-safe Revised Facility Layout Specification, Geometry Computation & Validation.

Pure Python (zero ROS 2 / zero Isaac Sim pxr imports at module top-level).
Single Source of Truth for the 29.5m x 17.8m facility:
- Solid North wall (no north empty-pallet tunnels or cross-transfer conveyors)
- ARM #1 at (12.50, 14.55) with 7 o'clock Load A (11.40, 12.70) & 5 o'clock Load B (13.60, 12.70)
- Immediate south Buffer A (11.40, 10.70) & Buffer B (13.60, 10.70) (0.70m edge gap, >2.80m from ARM #1)
- Unobstructed side-entry empty pallet refill (Load A West 3.90m, Load B East 4.15m)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional
import yaml


FACILITY_DIR = Path(__file__).resolve().parent
SCENE_DIR = FACILITY_DIR.parent
ISAACSIM_ROOT = SCENE_DIR.parent


def find_isaacsim_root() -> Path:
    return ISAACSIM_ROOT


def find_repo_root() -> Path:
    return ISAACSIM_ROOT.parent


def load_facility_config(config_path: Optional[Path] = None) -> Dict:
    path = Path(config_path) if config_path else (FACILITY_DIR / "config" / "facility_zones.yaml")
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


def compute_facility_walls(cfg: Dict) -> List[WallBox]:
    """Compute exact 3D wall boxes with solid North wall and door/tunnel cutouts."""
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

    # 3. North Exterior Wall (SOLID — north empty-pallet tunnels removed!)
    walls.append(_wall_segment_x("NorthWall_Solid", x_min, x_max, y_max - t / 2, t, h))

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

    # 6. East Storage Horizontal Shielding Divider
    pa = enc["patrol_airlock"]["rect_xy"]
    walls.append(_wall_segment_x("StorageDivider_Main", cx_central + t / 2, pa[0], cy_div, t, h))
    walls.append(_wall_segment_x("StorageDivider_EastStub", pa[2], x_max, cy_div, t, h))

    # 7. Patrol Airlock Enclosure
    pa_h = float(enc["patrol_airlock"]["height_m"])
    pa_t = 0.22
    pan = gates["patrol_airlock_north"]
    pas = gates["patrol_airlock_south"]
    walls.append(_wall_segment_y("PatrolAirlock_WestWall", pa[0], pa[1], pa[3], pa_t, pa_h, material="steel_carbon"))
    walls.append(_wall_segment_y("PatrolAirlock_EastWall", pa[2], pa[1], pa[3], pa_t, pa_h, material="steel_carbon"))
    walls.append(_wall_segment_x("PatrolAirlock_NorthLintel", pa[0], pa[2], pa[3], pa_t, pa_h - float(pan["height_m"]), z0=float(pan["height_m"]), material="steel_carbon"))
    walls.append(_wall_segment_x("PatrolAirlock_SouthLintel", pa[0], pa[2], pa[1], pa_t, pa_h - float(pas["height_m"]), z0=float(pas["height_m"]), material="steel_carbon"))

    # 8. Negative-Pressure Decon Booth Enclosure
    db = enc["decon_booth"]["rect_xy"]
    db_h = float(enc["decon_booth"]["height_m"])
    db_t = 0.14
    walls.append(_wall_segment_y("DeconBooth_West", db[0], db[1], db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_South", db[0], db[2], db[1], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_W", db[0], 4.52, db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_Mid", 5.58, 5.92, db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_E", 6.98, db[2], db[3], db_t, db_h, material="glass_booth"))
    walls.append(_wall_segment_x("DeconBooth_North_Lintel1", 4.52, 5.58, db[3], db_t, db_h - 1.35, z0=1.35, material="steel_stainless"))
    walls.append(_wall_segment_x("DeconBooth_North_Lintel2", 5.92, 6.98, db[3], db_t, db_h - 1.35, z0=1.35, material="steel_stainless"))

    # 9. Sealed Overpack Hot Cell (shares X=7.20 wall with Decon Booth)
    hc = enc["overpack_hot_cell"]["rect_xy"]
    hc_h = float(enc["overpack_hot_cell"]["height_m"])
    hc_t = 0.20
    walls.append(_wall_segment_y("HotCell_West_S", hc[0], hc[1], 1.97, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_BypassLintel", hc[0], 1.97, 3.03, hc_t, hc_h - 1.35, z0=1.35, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_Mid", hc[0], 3.03, 5.07, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_FailLintel", hc[0], 5.07, 6.13, hc_t, hc_h - 1.35, z0=1.35, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_West_N", hc[0], 6.13, max(hc[3], db[3]), hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_North", hc[0], hc[2], hc[3], hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_South_W", hc[0], 9.45, hc[1], hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_South_Lintel", 9.45, 10.95, hc[1], hc_t, hc_h - 1.80, z0=1.80, material="steel_carbon"))
    walls.append(_wall_segment_x("HotCell_South_E", 10.95, hc[2], hc[1], hc_t, hc_h, material="steel_carbon"))

    hx = gates["hotcell_exit_airlock"]
    hx_y0, hx_y1, hx_h = hx["center_xy"][1] - hx["width_m"] / 2, hx["center_xy"][1] + hx["width_m"] / 2, hx["height_m"]
    walls.append(_wall_segment_y("HotCell_East_S", hc[2], hc[1], hx_y0, hc_t, hc_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_East_Lintel", hc[2], hx_y0, hx_y1, hc_t, hc_h - hx_h, z0=hx_h, material="steel_carbon"))
    walls.append(_wall_segment_y("HotCell_East_N", hc[2], hx_y1, hc[3], hc_t, hc_h, material="steel_carbon"))

    return walls


def validate_facility_layout(cfg: Dict) -> Dict[str, float]:
    """Verify industrial safety, robot reach, minimal-reverse buffer & side-entry clearances."""
    arm1 = cfg["cells"]["kuka_1_sorter"]
    a1x, a1y = float(arm1["base_xyz"][0]), float(arm1["base_xyz"][1])
    reach1 = float(arm1["reach_m"])
    p_xy = arm1["pickup_xy"]
    pz = cfg["pallet_zones"]
    pw, ph = [float(v) for v in pz["pallet_size_m"]]
    la_xy = pz["load_a"]["center_xy"]
    lb_xy = pz["load_b"]["center_xy"]
    ba_xy = pz["buffer_a"]["center_xy"]
    bb_xy = pz["buffer_b"]["center_xy"]

    d_pickup = math.hypot(p_xy[0] - a1x, p_xy[1] - a1y)
    d_load_a = math.hypot(la_xy[0] - a1x, la_xy[1] - a1y)
    d_load_b = math.hypot(lb_xy[0] - a1x, lb_xy[1] - a1y)
    # Farthest 200L drum center on a 1.30x1.30m 2x2 pallet (offset +-0.32m)
    d_load_a_max_drum = math.hypot(abs(la_xy[0] - a1x) + 0.32, abs(la_xy[1] - a1y) + 0.32)
    d_load_b_max_drum = math.hypot(abs(lb_xy[0] - a1x) + 0.32, abs(lb_xy[1] - a1y) + 0.32)

    # Buffer edge gap & clearance outside ARM #1 swing radius
    buf_edge_gap_a = (la_xy[1] - ph / 2.0) - (ba_xy[1] + ph / 2.0)
    buf_edge_gap_b = (lb_xy[1] - ph / 2.0) - (bb_xy[1] + ph / 2.0)
    d_buf_a_nearest = math.hypot((ba_xy[0] + pw / 2.0) - a1x, (ba_xy[1] + ph / 2.0) - a1y)
    d_buf_b_nearest = math.hypot((bb_xy[0] - pw / 2.0) - a1x, (bb_xy[1] + ph / 2.0) - a1y)

    # Side-entry refill clearances (Load A West to Decon return belt X=6.85; Load B East to Central Wall inner face)
    cx_central = float(cfg["facility"]["central_wall_x_m"])
    wall_t = float(cfg["facility"]["shielding_wall_thickness_m"])
    load_a_west_clearance = (la_xy[0] - pw / 2.0) - 6.85
    load_b_east_clearance = (cx_central - wall_t / 2.0) - (lb_xy[0] + pw / 2.0)
    load_ab_gap = (lb_xy[0] - pw / 2.0) - (la_xy[0] + pw / 2.0)

    hc = cfg["enclosures"]["overpack_hot_cell"]
    a2x, a2y = float(hc["arm2_base_xyz"][0]), float(hc["arm2_base_xyz"][1])
    reach2 = float(cfg["cells"]["kuka_2_overpack"]["reach_m"])
    d_lid = math.hypot(hc["lid_magazine_xy"][0] - a2x, hc["lid_magazine_xy"][1] - a2y)
    d_op = math.hypot(hc["overpack_load_xy"][0] - a2x, hc["overpack_load_xy"][1] - a2y)
    d_fail = math.hypot(hc["decon_fail_handoff_xy"][0] - a2x, hc["decon_fail_handoff_xy"][1] - a2y)
    d_bypass = math.hypot(hc["bypass_handoff_xy"][0] - a2x, hc["bypass_handoff_xy"][1] - a2y)

    corridor_w = cx_central - float(hc["rect_xy"][2])
    pa = cfg["enclosures"]["patrol_airlock"]["rect_xy"]
    airlock_w = pa[2] - pa[0]
    airlock_l = pa[3] - pa[1]

    # Radiation order check along intake (+X: highest -> lowest)
    conv = cfg["conveyors"]["intake_mainline"]
    x1 = float(conv["diverter_1_high_dose_xy"][0])
    x2 = float(conv["diverter_2_surface_decon_xy"][0])
    x3 = float(conv["clean_pickup_xy"][0])
    assert x1 < x2 < x3, f"Radiation order violated: {x1}, {x2}, {x3}"
    assert max(d_pickup, d_load_a_max_drum, d_load_b_max_drum) < reach1, "ARM #1 reach exceeded"
    assert max(d_lid, d_op, d_fail, d_bypass) < reach2, "ARM #2 reach exceeded"
    assert 0.50 <= buf_edge_gap_a <= 1.00 and 0.50 <= buf_edge_gap_b <= 1.00, "Buffer gap out of minimal-reverse spec"
    assert d_buf_a_nearest > reach1 and d_buf_b_nearest > reach1, "Buffer intrudes into ARM #1 swing radius"
    assert load_a_west_clearance >= 3.20 and load_b_east_clearance >= 3.20, "Insufficient Forklift side-entry clearance"
    assert load_ab_gap >= 0.70, "Load A/B spacing too tight"
    assert corridor_w >= 5.0, f"Forklift corridor too narrow: {corridor_w:.2f}m"
    assert airlock_w >= 1.5 and airlock_l >= 2.2, "Patrol airlock too tight"

    return {
        "arm1_pickup_m": round(d_pickup, 3),
        "arm1_load_a_m": round(d_load_a, 3),
        "arm1_load_b_m": round(d_load_b, 3),
        "arm1_load_a_max_drum_m": round(d_load_a_max_drum, 3),
        "arm1_load_b_max_drum_m": round(d_load_b_max_drum, 3),
        "buffer_edge_gap_m": round(buf_edge_gap_a, 3),
        "buffer_nearest_arm1_m": round(min(d_buf_a_nearest, d_buf_b_nearest), 3),
        "load_a_west_clearance_m": round(load_a_west_clearance, 3),
        "load_b_east_clearance_m": round(load_b_east_clearance, 3),
        "load_ab_gap_m": round(load_ab_gap, 3),
        "arm2_lid_m": round(d_lid, 3),
        "arm2_overpack_m": round(d_op, 3),
        "arm2_fail_handoff_m": round(d_fail, 3),
        "arm2_bypass_handoff_m": round(d_bypass, 3),
        "forklift_corridor_m": round(corridor_w, 3),
        "patrol_airlock_w_m": round(airlock_w, 3),
        "patrol_airlock_l_m": round(airlock_l, 3),
    }
