"""CPU-safe Realistic Mid-Scale Facility Layout Specification & Validation (36.0m x 20.0m, Option B).

Pure Python (zero ROS 2 / zero Isaac Sim pxr imports at module top-level).
Single Source of Truth for the 36.0m x 20.0m nuclear waste facility:
- Zone-graded concrete radiation shielding:
  * Outer reinforced concrete perimeter walls: 0.80m
  * Central primary shielding wall (X=23.00m) & Quarantine divider (Y=9.60m): 1.00m heavy concrete
  * Sealed Overpack Hot Cell (-40 Pa): 0.60m heavy concrete + Lead-Glass viewing windows
- Solid North wall (no north empty-pallet tunnels or cross-transfer conveyors)
- ARM #1 at (12.70, 15.55) with 7 o'clock Load A (11.60, 13.70) & 5 o'clock Load B (13.80, 13.70)
- Immediate south Buffer B (0.70m edge gap, >2.80m from ARM #1)
- Expanded 32-slot East Storage (8 pallets per zone A, B, Q1, Q2)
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


STORAGE_BOLLARD_RADIUS_M = 0.080


def storage_door_bollards(cfg: Dict, gate_id: str) -> tuple[tuple[str, tuple[float, float]], ...]:
    """Return the post centres on both sides of a storage doorway."""
    gate = cfg["gates"][gate_id]
    gx, gy = map(float, gate["center_xy"])
    facility = cfg["facility"]
    wall = float(facility.get("central_wall_thickness_m", facility["shielding_wall_thickness_m"]))
    dx = wall / 2.0 + 0.42
    dy = float(gate["width_m"]) / 2.0 + 0.36
    return (
        ("WN", (gx - dx, gy + dy)), ("WS", (gx - dx, gy - dy)),
        ("EN", (gx + dx, gy + dy)), ("ES", (gx + dx, gy - dy)),
    )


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
    name: str,
    x0: float,
    x1: float,
    cy: float,
    thickness: float,
    height: float,
    z0: float = 0.0,
    material: str = "concrete_formed",
    collide: bool = True,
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
        collide=collide,
    )


def _wall_segment_y(
    name: str,
    cx: float,
    y0: float,
    y1: float,
    thickness: float,
    height: float,
    z0: float = 0.0,
    material: str = "concrete_formed",
    collide: bool = True,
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
        collide=collide,
    )


def compute_facility_walls(cfg: Dict) -> List[WallBox]:
    """Compute exact 3D wall boxes with zone-graded shielding thicknesses, solid North wall, and Lead-Glass Hot Cell."""
    fac = cfg["facility"]
    b = fac["bounds_m"]
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    t_outer = float(fac["shielding_wall_thickness_m"])
    t_central = float(fac.get("central_wall_thickness_m", t_outer))
    t_divider = float(fac.get("storage_divider_thickness_m", t_outer))
    h = float(fac["wall_height_m"])
    cx_central = float(fac["central_wall_x_m"])
    cy_div = float(fac["storage_divider_y_m"])

    gates = cfg["gates"]
    enc = cfg["enclosures"]
    conv = cfg["conveyors"]
    pl = cfg["pallet_lanes"]

    walls: List[WallBox] = []

    # 1. West Exterior Wall (0.80m concrete, butt-joined between South & North walls -> zero corner Z-fighting)
    y_inner_min = y_min + t_outer
    y_inner_max = y_max - t_outer
    it_rect = conv["intake_mainline"]["tunnel_rect_xy"]
    intake_y0, intake_y1, intake_h = float(it_rect[1]), float(it_rect[3]), 1.85
    walls.append(_wall_segment_y("WestWall_South", x_min + t_outer / 2, y_inner_min, intake_y0, t_outer, h))
    walls.append(_wall_segment_y("WestWall_North", x_min + t_outer / 2, intake_y1, y_inner_max, t_outer, h))
    walls.append(
        _wall_segment_y("WestWall_IntakeLintel", x_min + t_outer / 2, intake_y0, intake_y1, t_outer, h - intake_h, z0=intake_h, collide=False)
    )

    # 2. East Exterior Wall (0.80m solid reinforced concrete, butt-joined between South & North walls)
    walls.append(_wall_segment_y("EastWall", x_max - t_outer / 2, y_inner_min, y_inner_max, t_outer, h))

    # 3. North Exterior Wall (0.80m SOLID — north empty-pallet tunnels removed!)
    walls.append(_wall_segment_x("NorthWall_Solid", x_min, x_max, y_max - t_outer / 2, t_outer, h))

    # 4. South Exterior Wall (0.80m concrete, cutout for South 320L Overpack supply tunnel, Z < 1.85)
    so_t = pl["south_overpack_lane"]["tunnel_rect_xy"]
    so_x0, so_x1, so_h = float(so_t[0]), float(so_t[2]), 1.85
    walls.append(_wall_segment_x("SouthWall_West", x_min, so_x0, y_min + t_outer / 2, t_outer, h))
    walls.append(
        _wall_segment_x("SouthWall_LintelOverpack", so_x0, so_x1, y_min + t_outer / 2, t_outer, h - so_h, z0=so_h, collide=False)
    )
    walls.append(_wall_segment_x("SouthWall_East", so_x1, x_max, y_min + t_outer / 2, t_outer, h))

    # 5. Central Primary Shielding Wall (1.00m heavy concrete, Clean + Quarantine Auto-Door cutouts)
    cd = gates["clean_auto_door"]
    qd = gates["quarantine_auto_door"]
    cd_y0 = float(cd["center_xy"][1]) - float(cd["width_m"]) / 2.0
    cd_y1 = float(cd["center_xy"][1]) + float(cd["width_m"]) / 2.0
    cd_h = float(cd["height_m"])
    qd_y0 = float(qd["center_xy"][1]) - float(qd["width_m"]) / 2.0
    qd_y1 = float(qd["center_xy"][1]) + float(qd["width_m"]) / 2.0
    qd_h = float(qd["height_m"])
    walls.append(_wall_segment_y("CentralWall_South", cx_central, y_inner_min, qd_y0, t_central, h, material="concrete_heavy"))
    walls.append(
        _wall_segment_y(
            "CentralWall_QuarantineLintel", cx_central, qd_y0, qd_y1, t_central, h - qd_h, z0=qd_h, material="concrete_heavy", collide=False
        )
    )
    walls.append(_wall_segment_y("CentralWall_Mid", cx_central, qd_y1, cd_y0, t_central, h, material="concrete_heavy"))
    walls.append(
        _wall_segment_y(
            "CentralWall_CleanLintel", cx_central, cd_y0, cd_y1, t_central, h - cd_h, z0=cd_h, material="concrete_heavy", collide=False
        )
    )
    walls.append(_wall_segment_y("CentralWall_North", cx_central, cd_y1, y_inner_max, t_central, h, material="concrete_heavy"))

    # 6. East Storage Horizontal Heavy-Concrete Divider (1.00m heavy concrete)
    pa = [float(v) for v in enc["patrol_airlock"]["rect_xy"]]
    walls.append(
        _wall_segment_x("StorageDivider_Main", cx_central + t_central / 2.0, pa[0], cy_div, t_divider, h, material="concrete_heavy")
    )
    walls.append(
        _wall_segment_x("StorageDivider_EastStub", pa[2], x_max - t_outer, cy_div, t_divider, h, material="concrete_heavy")
    )

    # 7. Patrol Airlock Enclosure (3-Stage 60s Decon Chamber — flush corner joints)
    pa_h = float(enc["patrol_airlock"]["height_m"])
    pa_t = 0.22
    pa_half = pa_t / 2.0
    pan = gates["patrol_airlock_north"]
    pas = gates["patrol_airlock_south"]
    walls.append(_wall_segment_y("PatrolAirlock_WestWall", pa[0], pa[1] - pa_half, pa[3] + pa_half, pa_t, pa_h, material="steel_carbon"))
    walls.append(_wall_segment_y("PatrolAirlock_EastWall", pa[2], pa[1] - pa_half, pa[3] + pa_half, pa_t, pa_h, material="steel_carbon"))
    walls.append(
        _wall_segment_x(
            "PatrolAirlock_NorthLintel", pa[0] + pa_half, pa[2] - pa_half, pa[3], pa_t, pa_h - float(pan["height_m"]), z0=float(pan["height_m"]), material="steel_carbon", collide=False
        )
    )
    walls.append(
        _wall_segment_x(
            "PatrolAirlock_SouthLintel", pa[0] + pa_half, pa[2] - pa_half, pa[1], pa_t, pa_h - float(pas["height_m"]), z0=float(pas["height_m"]), material="steel_carbon", collide=False
        )
    )

    # 8. Negative-Pressure Decon Enclosure (-25 Pa: flush corner joints abutting Hot Cell West outer face)
    hc_spec = enc["overpack_hot_cell"]
    hc = [float(v) for v in hc_spec["rect_xy"]]
    hc_h = float(hc_spec["height_m"])
    hc_t = float(hc_spec.get("wall_thickness_m", fac.get("hotcell_wall_thickness_m", 0.60)))
    hc_half = hc_t / 2.0

    db = [float(v) for v in enc["decon_booth"]["rect_xy"]]
    db_h = float(enc["decon_booth"]["height_m"])
    is_black_box = str(enc["decon_booth"].get("mode", "black_box")).lower() == "black_box"
    db_mat = "decon_blackbox" if is_black_box else "glass_booth"
    db_t = 0.20 if is_black_box else 0.14
    db_half = db_t / 2.0
    db_east_end = min(db[2], hc[0] - hc_half)  # Butt flush against Hot Cell West outer concrete face!
    di_sh = gates["decon_intake_shutter"]
    dp_sh = gates["decon_pass_shutter"]
    di_x0 = float(di_sh["center_xy"][0]) - float(di_sh["width_m"]) / 2.0
    di_x1 = float(di_sh["center_xy"][0]) + float(di_sh["width_m"]) / 2.0
    dp_x0 = float(dp_sh["center_xy"][0]) - float(dp_sh["width_m"]) / 2.0
    dp_x1 = float(dp_sh["center_xy"][0]) + float(dp_sh["width_m"]) / 2.0
    sh_lintel_z = 1.95
    walls.append(_wall_segment_y("DeconBooth_West", db[0], db[1] + db_half, db[3] - db_half, db_t, db_h, material=db_mat, collide=False))
    walls.append(_wall_segment_x("DeconBooth_South", db[0] - db_half, db_east_end, db[1], db_t, db_h, material=db_mat, collide=False))
    walls.append(_wall_segment_x("DeconBooth_North_W", db[0] - db_half, di_x0, db[3], db_t, db_h, material=db_mat, collide=False))
    walls.append(_wall_segment_x("DeconBooth_North_Mid", di_x1, dp_x0, db[3], db_t, db_h, material=db_mat, collide=False))
    walls.append(_wall_segment_x("DeconBooth_North_E", dp_x1, db_east_end, db[3], db_t, db_h, material=db_mat, collide=False))
    walls.append(
        _wall_segment_x("DeconBooth_North_Lintel1", di_x0, di_x1, db[3], db_t, db_h - sh_lintel_z, z0=sh_lintel_z, material=db_mat if is_black_box else "steel_stainless", collide=False)
    )
    walls.append(
        _wall_segment_x("DeconBooth_North_Lintel2", dp_x0, dp_x1, db[3], db_t, db_h - sh_lintel_z, z0=sh_lintel_z, material=db_mat if is_black_box else "steel_stainless", collide=False)
    )

    # 9. Sealed Overpack Hot Cell (-40 Pa, 0.60m heavy concrete — full-span North/South caps + butt-joined West/East walls
    #    eliminating all 4 30x30 cm outer-vertex notches AND all corner coplanar Z-fighting!)
    has_lead_glass = bool(hc_spec.get("lead_glass_windows", True))
    hc_x_outer0 = hc[0] - hc_half
    hc_x_outer1 = hc[2] + hc_half
    hc_y_inner0 = hc[1] + hc_half
    hc_y_inner1 = hc[3] - hc_half

    by_sh = gates["bypass_entry_shutter"]
    fl_sh = gates["decon_fail_shutter"]
    by_y0 = float(by_sh["center_xy"][1]) - float(by_sh["width_m"]) / 2.0
    by_y1 = float(by_sh["center_xy"][1]) + float(by_sh["width_m"]) / 2.0
    fl_y0 = float(fl_sh["center_xy"][1]) - float(fl_sh["width_m"]) / 2.0
    fl_y1 = float(fl_sh["center_xy"][1]) + float(fl_sh["width_m"]) / 2.0

    walls.append(_wall_segment_y("HotCell_West_S", hc[0], hc_y_inner0, by_y0, hc_t, hc_h, material="concrete_heavy", collide=False))
    walls.append(
        _wall_segment_y("HotCell_West_BypassLintel", hc[0], by_y0, by_y1, hc_t, hc_h - sh_lintel_z, z0=sh_lintel_z, material="concrete_heavy", collide=False)
    )
    walls.append(_wall_segment_y("HotCell_West_Mid", hc[0], by_y1, fl_y0, hc_t, hc_h, material="concrete_heavy", collide=False))
    walls.append(
        _wall_segment_y("HotCell_West_FailLintel", hc[0], fl_y0, fl_y1, hc_t, hc_h - sh_lintel_z, z0=sh_lintel_z, material="concrete_heavy", collide=False)
    )
    walls.append(_wall_segment_y("HotCell_West_N", hc[0], fl_y1, hc_y_inner1, hc_t, hc_h, material="concrete_heavy", collide=False))

    # Hot Cell North wall (full outer span [hc_x_outer0 .. hc_x_outer1] sealing NW & NE 90-deg corners cleanly)
    if has_lead_glass and (hc[2] - hc[0]) >= 4.0:
        win_nx0, win_nx1 = hc[0] + 1.15, hc[2] - 1.15
        walls.append(_wall_segment_x("HotCell_North_W", hc_x_outer0, win_nx0, hc[3], hc_t, hc_h, material="concrete_heavy"))
        walls.append(_wall_segment_x("HotCell_North_WinSill", win_nx0, win_nx1, hc[3], hc_t, 1.15, z0=0.0, material="concrete_heavy"))
        walls.append(_wall_segment_x("HotCell_North_WinLintel", win_nx0, win_nx1, hc[3], hc_t, hc_h - 2.30, z0=2.30, material="concrete_heavy", collide=False))
        walls.append(
            _wall_segment_x("HotCell_North_LeadGlass", win_nx0, win_nx1, hc[3], 0.18, 1.15, z0=1.15, material="lead_glass", collide=False)
        )
        walls.append(_wall_segment_x("HotCell_North_E", win_nx1, hc_x_outer1, hc[3], hc_t, hc_h, material="concrete_heavy"))
    else:
        walls.append(_wall_segment_x("HotCell_North", hc_x_outer0, hc_x_outer1, hc[3], hc_t, hc_h, material="concrete_heavy"))

    # Hot Cell South wall (full outer span [hc_x_outer0 .. hc_x_outer1] sealing SW & SE 90-deg corners cleanly)
    walls.append(_wall_segment_x("HotCell_South_W", hc_x_outer0, so_x0, hc[1], hc_t, hc_h, material="concrete_heavy"))
    walls.append(_wall_segment_x("HotCell_South_Lintel", so_x0, so_x1, hc[1], hc_t, hc_h - 1.80, z0=1.80, material="concrete_heavy", collide=False))
    walls.append(_wall_segment_x("HotCell_South_E", so_x1, hc_x_outer1, hc[1], hc_t, hc_h, material="concrete_heavy"))

    # Hot Cell East wall (butt-joined [hc_y_inner0 .. hc_y_inner1] with Sealed Exit Airlock + Lead-Glass window)
    hx = gates["hotcell_exit_airlock"]
    hx_y0 = float(hx["center_xy"][1]) - float(hx["width_m"]) / 2.0
    hx_y1 = float(hx["center_xy"][1]) + float(hx["width_m"]) / 2.0
    hx_h = float(hx["height_m"])
    walls.append(_wall_segment_y("HotCell_East_S", hc[2], hc_y_inner0, hx_y0, hc_t, hc_h, material="concrete_heavy"))
    walls.append(_wall_segment_y("HotCell_East_Lintel", hc[2], hx_y0, hx_y1, hc_t, hc_h - hx_h, z0=hx_h, material="concrete_heavy", collide=False))
    if has_lead_glass and (hc_y_inner1 - hx_y1) >= 2.2:
        win_ey0, win_ey1 = hx_y1 + 0.45, hc_y_inner1 - 0.40
        walls.append(_wall_segment_y("HotCell_East_Mid", hc[2], hx_y1, win_ey0, hc_t, hc_h, material="concrete_heavy"))
        walls.append(_wall_segment_y("HotCell_East_WinSill", hc[2], win_ey0, win_ey1, hc_t, 1.15, z0=0.0, material="concrete_heavy"))
        walls.append(_wall_segment_y("HotCell_East_WinLintel", hc[2], win_ey0, win_ey1, hc_t, hc_h - 2.30, z0=2.30, material="concrete_heavy", collide=False))
        walls.append(
            _wall_segment_y("HotCell_East_LeadGlass", hc[2], win_ey0, win_ey1, 0.18, 1.15, z0=1.15, material="lead_glass", collide=False)
        )
        walls.append(_wall_segment_y("HotCell_East_N", hc[2], win_ey1, hc_y_inner1, hc_t, hc_h, material="concrete_heavy"))
    else:
        walls.append(_wall_segment_y("HotCell_East_N", hc[2], hx_y1, hc_y_inner1, hc_t, hc_h, material="concrete_heavy"))

    return walls


def validate_facility_layout(cfg: Dict) -> Dict[str, float]:
    """Verify industrial safety, zone-graded shielding, robot reach, minimal-reverse buffer & 32-slot storage."""
    fac = cfg["facility"]
    t_outer = float(fac["shielding_wall_thickness_m"])
    t_central = float(fac.get("central_wall_thickness_m", t_outer))
    t_divider = float(fac.get("storage_divider_thickness_m", t_outer))

    arm1 = cfg["cells"]["kuka_1_sorter"]
    a1x, a1y = float(arm1["base_xyz"][0]), float(arm1["base_xyz"][1])
    reach1 = float(arm1["reach_m"])
    p_xy = arm1["pickup_xy"]
    pz = cfg["pallet_zones"]
    pw, ph = [float(v) for v in pz["pallet_size_m"]]
    la_xy = pz["load_a"]["center_xy"]
    lb_xy = pz["load_b"]["center_xy"]
    bb_xy = pz["buffer_b"]["center_xy"]

    d_pickup = math.hypot(p_xy[0] - a1x, p_xy[1] - a1y)
    d_load_a = math.hypot(la_xy[0] - a1x, la_xy[1] - a1y)
    d_load_b = math.hypot(lb_xy[0] - a1x, lb_xy[1] - a1y)
    # Farthest 200L drum center on a 1.30x1.30m 2x2 pallet (offset +-0.32m)
    d_load_a_max_drum = math.hypot(abs(la_xy[0] - a1x) + 0.32, abs(la_xy[1] - a1y) + 0.32)
    d_load_b_max_drum = math.hypot(abs(lb_xy[0] - a1x) + 0.32, abs(lb_xy[1] - a1y) + 0.32)

    # Buffer edge gap & clearance outside ARM #1 swing radius
    buf_edge_gap_b = (lb_xy[1] - ph / 2.0) - (bb_xy[1] + ph / 2.0)
    d_buf_b_nearest = math.hypot((bb_xy[0] - pw / 2.0) - a1x, (bb_xy[1] + ph / 2.0) - a1y)

    # Side-entry refill clearances (Load A West to Decon return belt east edge; Load B East to Central Wall West face)
    cx_central = float(fac["central_wall_x_m"])
    conv = cfg["conveyors"]["intake_mainline"]
    return_belt_east_x = float(conv["return_merge_xy"][0]) + float(cfg["conveyors"]["belt_width_m"]) / 2.0
    load_a_west_clearance = (la_xy[0] - pw / 2.0) - return_belt_east_x
    load_b_east_clearance = (cx_central - t_central / 2.0) - (lb_xy[0] + pw / 2.0)
    load_ab_gap = (lb_xy[0] - pw / 2.0) - (la_xy[0] + pw / 2.0)

    hc = cfg["enclosures"]["overpack_hot_cell"]
    hc_t = float(hc.get("wall_thickness_m", fac.get("hotcell_wall_thickness_m", 0.60)))
    a2x, a2y = float(hc["arm2_base_xyz"][0]), float(hc["arm2_base_xyz"][1])
    reach2 = float(cfg["cells"]["kuka_2_overpack"]["reach_m"])
    d_op = math.hypot(hc["overpack_load_xy"][0] - a2x, hc["overpack_load_xy"][1] - a2y)
    d_fail = math.hypot(hc["decon_fail_handoff_xy"][0] - a2x, hc["decon_fail_handoff_xy"][1] - a2y)
    d_bypass = math.hypot(hc["bypass_handoff_xy"][0] - a2x, hc["bypass_handoff_xy"][1] - a2y)

    c3 = cfg["cells"]["kawasaki_3_lid_sealer"]
    a3x, a3y = float(c3["base_xyz"][0]), float(c3["base_xyz"][1])
    reach3 = float(c3["reach_m"])
    # ARM #2 places the 320L lid from the lid stand; ARM #3 only fastens the V-band lever at +120 deg on the lid rim
    d_arm2_lid = math.hypot(hc["lid_magazine_xy"][0] - a2x, hc["lid_magazine_xy"][1] - a2y)
    d_arm3_lid_stand = math.hypot(hc["lid_magazine_xy"][0] - a3x, hc["lid_magazine_xy"][1] - a3y)
    _lev_a = math.radians(120.0)
    _lev_xy = (hc["overpack_load_xy"][0] + 0.3625 * math.cos(_lev_a), hc["overpack_load_xy"][1] + 0.3625 * math.sin(_lev_a))
    d_arm3_vband = math.hypot(_lev_xy[0] - a3x, _lev_xy[1] - a3y)
    d_arm3_op = math.hypot(hc["overpack_load_xy"][0] - a3x, hc["overpack_load_xy"][1] - a3y)
    d_arm2_arm3 = math.hypot(a3x - a2x, a3y - a2y)

    corridor_w = (cx_central - t_central / 2.0) - float(hc["rect_xy"][2])
    pa = cfg["enclosures"]["patrol_airlock"]["rect_xy"]
    airlock_w = pa[2] - pa[0]
    airlock_l = pa[3] - pa[1]

    total_storage_slots = sum(len(z["slots_xy"]) for z in cfg["storage_zones"].values())

    # Radiation order check along intake (+X: highest -> lowest)
    x1 = float(conv["diverter_1_high_dose_xy"][0])
    x2 = float(conv["diverter_2_surface_decon_xy"][0])
    x3 = float(conv["clean_pickup_xy"][0])
    assert x1 < x2 < x3, f"Radiation order violated: {x1}, {x2}, {x3}"
    assert t_outer >= 0.60 and t_central >= 0.80 and t_divider >= 0.80 and hc_t >= 0.50, "Shielding thickness below realistic spec"
    assert max(d_pickup, d_load_a_max_drum, d_load_b_max_drum) < reach1, "ARM #1 reach exceeded"
    assert max(d_op, d_fail, d_bypass) < reach2, "ARM #2 reach exceeded"
    assert max(d_op, d_arm2_lid) < reach2, "ARM #2 cannot reach the 320L lid stand"
    assert max(d_arm3_vband, d_arm3_op) < reach3, "ARM #3 (Kawasaki RS080N) reach exceeded"
    assert d_arm3_lid_stand > reach3 + 0.40, "Lid stand intrudes into ARM #3 swing envelope"
    assert d_arm2_arm3 >= 2.80, f"ARM #2 and ARM #3 bases too close inside Hot Cell: {d_arm2_arm3:.2f}m"
    # Revision 7-1: Load B-buffer_b forklift gap and forklift side-entry clearances are advisory only.
    # Keep ARM #1 swing clearance for buffer_b and physical pallet-to-pallet clearance (>= 0.30 m).
    assert d_buf_b_nearest > reach1, "Buffer intrudes into ARM #1 swing radius"
    assert load_ab_gap >= 0.30, f"Load A/B pallet edge gap too tight: {load_ab_gap:.3f}m"
    assert corridor_w >= 5.0, f"Forklift corridor too narrow: {corridor_w:.2f}m"
    assert airlock_w >= 1.5 and airlock_l >= 2.2, "Patrol airlock too tight"
    min_slots = int(cfg.get("min_storage_slots", 12))
    assert total_storage_slots >= min_slots, f"Expected >= {min_slots} storage slots, got {total_storage_slots}"

    return {
        "outer_wall_t_m": round(t_outer, 3),
        "central_wall_t_m": round(t_central, 3),
        "hotcell_wall_t_m": round(hc_t, 3),
        "total_storage_slots": total_storage_slots,
        "arm1_pickup_m": round(d_pickup, 3),
        "arm1_load_a_m": round(d_load_a, 3),
        "arm1_load_b_m": round(d_load_b, 3),
        "arm1_load_a_max_drum_m": round(d_load_a_max_drum, 3),
        "arm1_load_b_max_drum_m": round(d_load_b_max_drum, 3),
        "buffer_edge_gap_m": round(buf_edge_gap_b, 3),
        "buffer_nearest_arm1_m": round(d_buf_b_nearest, 3),
        "load_a_west_clearance_m": round(load_a_west_clearance, 3),
        "load_b_east_clearance_m": round(load_b_east_clearance, 3),
        "load_ab_gap_m": round(load_ab_gap, 3),
        "arm2_overpack_m": round(d_op, 3),
        "arm2_fail_handoff_m": round(d_fail, 3),
        "arm2_bypass_handoff_m": round(d_bypass, 3),
        "arm2_lid_m": round(d_arm2_lid, 3),
        "arm3_vband_m": round(d_arm3_vband, 3),
        "arm3_overpack_m": round(d_arm3_op, 3),
        "arm2_arm3_sep_m": round(d_arm2_arm3, 3),
        "forklift_corridor_m": round(corridor_w, 3),
        "patrol_airlock_w_m": round(airlock_w, 3),
        "patrol_airlock_l_m": round(airlock_l, 3),
    }
