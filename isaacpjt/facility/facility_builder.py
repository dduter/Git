"""Isaac Sim 5.1.0 Modular USD Builder for Nuclear Waste Facility (Locked Spec).

Performance & Architecture guarantees:
- CPU import-safe (zero top-level pxr / isaacsim imports).
- Single PhysicsScene across the whole world (30 FPS+ target on RTX 4070 SUPER).
- Visual-only conveyor frames + kinematic 1-DOF sliding auto-doors & shutters
  (no heavy roller/gear contact solvers).
- References cached official NVIDIA assets in `isaacpjt/assets/` when present,
  with graceful procedural fallback if cache is absent on another PC.
"""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional, Tuple

from isaacpjt.facility.layout_spec import (
    compute_facility_walls,
    find_repo_root,
    load_facility_config,
    validate_facility_layout,
)
from isaacpjt.facility.mockup_pallet_factory import (
    spawn_lid_magazine,
    spawn_mockup_2x2_pallet,
    spawn_overpack_320l_on_pallet,
)


def _preview_mat(
    stage,
    path: str,
    rgb: Tuple[float, float, float],
    metallic: float = 0.08,
    roughness: float = 0.65,
    opacity: float = 1.0,
):
    from pxr import Gf, Sdf, UsdShade

    existing = stage.GetPrimAtPath(path)
    if existing and existing.IsValid():
        return UsdShade.Material(existing)
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    if opacity < 0.999:
        shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _add_box(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    size: Tuple[float, float, float],
    mat=None,
    collide: bool = True,
):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    cube = UsdGeom.Cube.Define(stage, path)
    cube.GetSizeAttr().Set(1.0)
    xf = UsdGeom.Xformable(cube)
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat is not None:
        UsdShade.MaterialBindingAPI(cube.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube, t_op


def _add_cyl(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    radius: float,
    height: float,
    mat=None,
    collide: bool = False,
):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.GetRadiusAttr().Set(float(radius))
    cyl.GetHeightAttr().Set(float(height))
    cyl.GetAxisAttr().Set("Z")
    xf = UsdGeom.Xformable(cyl)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if mat is not None:
        UsdShade.MaterialBindingAPI(cyl.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


def _try_reference_asset(
    stage,
    prim_path: str,
    usd_path: Path,
    translate: Tuple[float, float, float],
    yaw_deg: float = 0.0,
    scale: float = 1.0,
    disable_physics_apis: bool = True,
) -> bool:
    """Reference an external USD asset under a clean wrapper Xform (preserves asset internal xformOps)."""
    if not usd_path.is_file():
        return False
    from pxr import Gf, UsdGeom, UsdPhysics

    wrapper = UsdGeom.Xform.Define(stage, prim_path)
    xformable = UsdGeom.Xformable(wrapper.GetPrim())
    xformable.ClearXformOpOrder()
    xformable.AddTranslateOp().Set(Gf.Vec3d(*translate))
    if abs(yaw_deg) > 1e-4:
        xformable.AddRotateZOp().Set(float(yaw_deg))
    if abs(scale - 1.0) > 1e-4:
        xformable.AddScaleOp().Set(Gf.Vec3f(scale, scale, scale))

    child_path = f"{prim_path}/Asset"
    child = UsdGeom.Xform.Define(stage, child_path)
    child.GetPrim().GetReferences().AddReference(str(usd_path.resolve()))

    if disable_physics_apis:
        # Keep teammate placeholder robots lightweight (zero articulation/joint solver cost until wired)
        for desc in stage.Traverse():
            if not str(desc.GetPath()).startswith(child_path):
                continue
            if desc.IsA(UsdPhysics.Joint):
                UsdPhysics.Joint(desc).CreateJointEnabledAttr(False)
            if desc.HasAPI(UsdPhysics.ArticulationRootAPI):
                desc.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if desc.HasAPI(UsdPhysics.RigidBodyAPI):
                rb = UsdPhysics.RigidBodyAPI(desc)
                rb.CreateKinematicEnabledAttr(True)
    return True


def build_facility_scene(
    stage,
    cfg: Optional[Dict] = None,
    root_path: str = "/World/Facility",
    include_teammate_robots: bool = True,
    include_storage_mockups: bool = True,
    add_lighting: bool = True,
) -> Dict[str, object]:
    """Build the complete Nuclear Waste Facility USD scene on `stage`.

    Returns a handle dictionary with:
        - `door_ops`: {door_id: {"left_op": ..., "right_op": ..., "single_op": ..., "spec": ...}}
        - `config`: loaded facility config dict
        - `metrics`: validated reach & clearance metrics
    """
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

    if cfg is None:
        cfg = load_facility_config()
    metrics = validate_facility_layout(cfg)
    repo_root = find_repo_root()
    assets_dir = repo_root / "isaacpjt" / "assets"

    # Ensure single global Z-up meters metadata & strictly 1 PhysicsScene across the entire stage
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    has_physics_scene = any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse())
    if not has_physics_scene:
        ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        ps.CreateGravityMagnitudeAttr().Set(9.81)

    UsdGeom.Xform.Define(stage, root_path)
    looks = f"{root_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)

    # Color-coded industrial materials
    mats = {
        "concrete_formed": _preview_mat(stage, f"{looks}/ConcreteFormed", (0.56, 0.58, 0.60), 0.05, 0.82),
        "floor_clean": _preview_mat(stage, f"{looks}/FloorClean", (0.34, 0.37, 0.40), 0.08, 0.55),
        "floor_isolation": _preview_mat(stage, f"{looks}/FloorIsolation", (0.32, 0.24, 0.24), 0.08, 0.58),
        "steel_carbon": _preview_mat(stage, f"{looks}/SteelCarbon", (0.28, 0.31, 0.35), 0.65, 0.42),
        "steel_stainless": _preview_mat(stage, f"{looks}/SteelStainless", (0.72, 0.75, 0.78), 0.80, 0.25),
        "glass_booth": _preview_mat(stage, f"{looks}/GlassBooth", (0.45, 0.78, 0.92), 0.10, 0.12, opacity=0.32),
        "bypass_shield": _preview_mat(stage, f"{looks}/BypassShield", (0.58, 0.20, 0.20), 0.50, 0.45),
        "conv_frame": _preview_mat(stage, f"{looks}/ConveyorFrame", (0.20, 0.24, 0.28), 0.60, 0.45),
        "conv_belt_clean": _preview_mat(stage, f"{looks}/ConveyorClean", (0.16, 0.52, 0.28), 0.15, 0.65),
        "conv_belt_decon": _preview_mat(stage, f"{looks}/ConveyorDecon", (0.14, 0.48, 0.72), 0.15, 0.65),
        "conv_belt_high": _preview_mat(stage, f"{looks}/ConveyorHigh", (0.68, 0.18, 0.18), 0.15, 0.65),
        "door_clean": _preview_mat(stage, f"{looks}/DoorClean", (0.18, 0.68, 0.90), 0.45, 0.35),
        "door_quarantine": _preview_mat(stage, f"{looks}/DoorQuarantine", (0.92, 0.48, 0.12), 0.45, 0.35),
        "door_airlock": _preview_mat(stage, f"{looks}/DoorAirlock", (0.68, 0.42, 0.92), 0.45, 0.35),
        "door_shutter": _preview_mat(stage, f"{looks}/DoorShutter", (0.85, 0.75, 0.18), 0.50, 0.38),
        "safety_green": _preview_mat(stage, f"{looks}/SafetyGreen", (0.15, 0.72, 0.35), 0.05, 0.65),
        "safety_amber": _preview_mat(stage, f"{looks}/SafetyAmber", (0.92, 0.65, 0.12), 0.05, 0.65),
        "safety_red": _preview_mat(stage, f"{looks}/SafetyRed", (0.82, 0.18, 0.18), 0.05, 0.65),
        "scanner_yellow": _preview_mat(stage, f"{looks}/ScannerYellow", (0.94, 0.70, 0.08), 0.35, 0.40),
    }

    # 1. Floor slabs (single flat collider + visual zone overlays)
    b = cfg["facility"]["bounds_m"]
    fx0, fx1 = float(b["x_min"]) - 2.2, float(b["x_max"]) + 1.0
    fy0, fy1 = float(b["y_min"]) - 2.2, float(b["y_max"]) + 2.2
    _add_box(
        stage,
        f"{root_path}/FloorBase",
        ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.05),
        (fx1 - fx0, fy1 - fy0, 0.10),
        mats["floor_clean"],
        collide=False,
    )
    # Visual floor zone markings (Z = 0.004, non-colliding)
    cx_w = float(cfg["facility"]["central_wall_x_m"])
    cy_d = float(cfg["facility"]["storage_divider_y_m"])
    _add_box(
        stage,
        f"{root_path}/FloorOverlay_Isolation",
        ((cx_w + float(b["x_max"])) / 2, cy_d / 2, 0.004),
        (float(b["x_max"]) - cx_w - 0.5, cy_d - 0.4, 0.008),
        mats["floor_isolation"],
        collide=False,
    )
    # HOME_SAFE & Q_SAFE floor pads
    hs = cfg["robots"]["patrol_carter"]["home_safe_xy"]
    qs = cfg["robots"]["patrol_carter"]["q_safe_xy"]
    _add_box(stage, f"{root_path}/ZonePad_HOME_SAFE", (hs[0], hs[1], 0.006), (1.5, 1.5, 0.01), mats["safety_green"], collide=False)
    _add_box(stage, f"{root_path}/ZonePad_Q_SAFE", (qs[0], qs[1], 0.006), (1.5, 1.5, 0.01), mats["safety_amber"], collide=False)
    # Quarantine Wheel Decon Pit pad
    qd_xy = cfg["gates"]["quarantine_auto_door"]["center_xy"]
    _add_box(stage, f"{root_path}/ZonePad_WheelDecon", (qd_xy[0], qd_xy[1], 0.006), (2.2, 2.6, 0.01), mats["safety_green"], collide=False)

    # 2. Structural & Shielding Walls (exact layout_spec boxes)
    UsdGeom.Xform.Define(stage, f"{root_path}/Walls")
    for wb in compute_facility_walls(cfg):
        _add_box(
            stage,
            f"{root_path}/Walls/{wb.name}",
            (wb.cx, wb.cy, wb.cz),
            (wb.sx, wb.sy, wb.sz),
            mats.get(wb.material, mats["concrete_formed"]),
            collide=wb.collide,
        )

    # 3. External Shielded Supply Tunnels (Intake West, North Lane A/B, South 320L)
    UsdGeom.Xform.Define(stage, f"{root_path}/Tunnels")
    def _build_tunnel(name: str, rect_xy, height: float, mat_key: str = "steel_carbon"):
        x0, y0, x1, y1 = [float(v) for v in rect_xy]
        t = 0.14
        _add_box(stage, f"{root_path}/Tunnels/{name}_Roof", ((x0 + x1) / 2, (y0 + y1) / 2, height), (x1 - x0, y1 - y0, t), mats[mat_key], collide=False)
        if (x1 - x0) > (y1 - y0):
            _add_box(stage, f"{root_path}/Tunnels/{name}_SideN", ((x0 + x1) / 2, y1, height / 2), (x1 - x0, t, height), mats[mat_key], collide=True)
            _add_box(stage, f"{root_path}/Tunnels/{name}_SideS", ((x0 + x1) / 2, y0, height / 2), (x1 - x0, t, height), mats[mat_key], collide=True)
        else:
            _add_box(stage, f"{root_path}/Tunnels/{name}_SideW", (x0, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats[mat_key], collide=True)
            _add_box(stage, f"{root_path}/Tunnels/{name}_SideE", (x1, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats[mat_key], collide=True)

    _build_tunnel("IntakeTunnel", cfg["conveyors"]["intake_mainline"]["tunnel_rect_xy"], 1.80)
    _build_tunnel("NorthSupplyA", cfg["pallet_lanes"]["north_lane_a_short"]["tunnel_rect_xy"], 1.60)
    _build_tunnel("NorthSupplyB", cfg["pallet_lanes"]["north_lane_b"]["tunnel_rect_xy"], 1.60)
    _build_tunnel("SouthOverpackSupply", cfg["pallet_lanes"]["south_overpack_lane"]["tunnel_rect_xy"], 1.80)

    # 4. Industrial Safety Auto-Doors (4 main doors) & Booth/Hot-Cell Shutters (4 shutters)
    UsdGeom.Xform.Define(stage, f"{root_path}/Doors")
    UsdGeom.Xform.Define(stage, f"{root_path}/Shutters")
    door_ops: Dict[str, Dict] = {}

    for gate_id, g in cfg["gates"].items():
        prim_path = str(g["prim_path"])
        gx, gy = float(g["center_xy"][0]), float(g["center_xy"][1])
        w = float(g["width_m"])
        h = float(g["height_m"])
        thick = float(g["thickness_m"])
        axis = str(g["axis"])

        if "clean" in gate_id:
            dmat = mats["door_clean"]
        elif "quarantine" in gate_id or "hotcell" in gate_id:
            dmat = mats["door_quarantine"]
        elif "patrol_airlock" in gate_id:
            dmat = mats["door_airlock"]
        else:
            dmat = mats["door_shutter"]

        UsdGeom.Xform.Define(stage, prim_path)
        if axis == "y":
            # Bi-parting horizontal sliding leaves along +/-Y (no collision box when open; moves cleanly out)
            half_w = w / 2.0
            _, op_n = _add_box(stage, f"{prim_path}/LeafNorth", (gx, gy + half_w / 2.0, h / 2.0), (thick, half_w - 0.04, h), dmat, collide=True)
            _, op_s = _add_box(stage, f"{prim_path}/LeafSouth", (gx, gy - half_w / 2.0, h / 2.0), (thick, half_w - 0.04, h), dmat, collide=True)
            door_ops[gate_id] = {
                "mode": "bipart_y",
                "center": (gx, gy, h / 2.0),
                "half_w": half_w,
                "op_pos": op_n,
                "op_neg": op_s,
                "spec": g,
            }
            # RPM radiation portal monitor pillars on Clean Auto-Door
            if g.get("rpm_monitor_enabled"):
                _add_box(stage, f"{prim_path}/RPM_North", (gx - 0.38, gy + w / 2 + 0.16, 1.35), (0.28, 0.24, 2.70), mats["scanner_yellow"], collide=False)
                _add_box(stage, f"{prim_path}/RPM_South", (gx - 0.38, gy - w / 2 - 0.16, 1.35), (0.28, 0.24, 2.70), mats["scanner_yellow"], collide=False)
        elif axis == "x":
            # Single horizontal sliding leaf along -X (used for Patrol Airlock North & South doors)
            _, op_s = _add_box(stage, f"{prim_path}/Leaf", (gx, gy, h / 2.0), (w - 0.04, thick, h), dmat, collide=True)
            door_ops[gate_id] = {
                "mode": "slide_x",
                "center": (gx, gy, h / 2.0),
                "width": w,
                "op": op_s,
                "spec": g,
            }
        else:
            # Vertical rising cleanroom roll-up door or conveyor shutter along +Z
            z_base = float(g.get("z_base_m", 0.65))
            is_x_spanning = gate_id in ("decon_intake_shutter", "decon_pass_shutter", "patrol_airlock_north", "patrol_airlock_south")
            sx_sh, sy_sh = (w - 0.04, thick) if is_x_spanning else (thick, w - 0.04)
            is_floor_door = z_base <= 0.05
            _, op_z = _add_box(stage, f"{prim_path}/ShutterLeaf", (gx, gy, z_base + h / 2.0), (sx_sh, sy_sh, h), dmat, collide=is_floor_door)
            door_ops[gate_id] = {
                "mode": "rise_z",
                "center": (gx, gy, z_base + h / 2.0),
                "height": h,
                "op": op_z,
                "spec": g,
            }

    # 5. 3-Branch Radiation-Ordered Conveyor Structures (visual + collision frame, lightweight for 30 FPS+)
    UsdGeom.Xform.Define(stage, f"{root_path}/Conveyors")
    cz = float(cfg["conveyors"]["surface_z_m"])
    bw = float(cfg["conveyors"]["belt_width_m"])

    def _conv_seg(name: str, x0: float, y0: float, x1: float, y1: float, belt_mat, enclosed: bool = False):
        cx_s, cy_s = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx_s = max(dx, bw)
        sy_s = max(dy, bw)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Frame", (cx_s, cy_s, cz / 2.0), (sx_s, sy_s, cz - 0.05), mats["conv_frame"], collide=True)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Belt", (cx_s, cy_s, cz), (sx_s - 0.06, sy_s - 0.06, 0.04), belt_mat, collide=False)
        if enclosed:
            # Lead-shielded tunnel hood over [1] High-Dose Bypass so zero open-air exposure
            _add_box(stage, f"{root_path}/Conveyors/{name}_ShieldHood", (cx_s, cy_s, cz + 0.65), (sx_s + 0.14, sy_s + 0.14, 1.25), mats["bypass_shield"], collide=False)

    # Mainline: Spawn -> Scanner -> [1] Diverter -> [2] Diverter -> [3] Clean Pickup
    _conv_seg("Mainline_Intake", -1.40, 14.55, 8.95, 14.55, mats["conv_belt_clean"])
    # Scanner Portal Arch at (1.65, 14.55)
    sx_sc, sy_sc = cfg["conveyors"]["intake_mainline"]["scanner_xy"]
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostN", (sx_sc, sy_sc + 0.62, 1.10), (0.45, 0.18, 2.20), mats["scanner_yellow"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostS", (sx_sc, sy_sc - 0.62, 1.10), (0.45, 0.18, 2.20), mats["scanner_yellow"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_Top", (sx_sc, sy_sc, 2.12), (0.50, 1.42, 0.24), mats["scanner_yellow"], collide=False)

    # [1] Enclosed Shielded Bypass Tunnel (Diverter #1 -> South -> East into Hot Cell)
    _conv_seg("Bypass_South", 3.15, 14.10, 3.15, 2.50, mats["conv_belt_high"], enclosed=True)
    _conv_seg("Bypass_East", 3.15, 2.50, 7.90, 2.50, mats["conv_belt_high"], enclosed=True)

    # [2] Decon Intake Branch & 100% Clean PASS Return Belt
    _conv_seg("Decon_Intake", 5.05, 14.10, 5.05, 8.50, mats["conv_belt_decon"])
    _conv_seg("Decon_PassReturn", 6.45, 8.50, 6.45, 14.10, mats["conv_belt_clean"])
    _conv_seg("Decon_FailDirect", 6.30, 5.60, 7.95, 5.60, mats["conv_belt_high"])

    # North Pallet Roller Lanes (Lane A Short + East Cross-Transfer + Lane B South) & South 320L Lane
    pz = float(cfg["pallet_lanes"]["pallet_surface_z_m"])
    pw = float(cfg["pallet_lanes"]["lane_width_m"])
    _add_box(stage, f"{root_path}/Conveyors/PalletLaneA_Feed", (10.55, 17.30, pz / 2), (pw, 2.40, pz), mats["conv_frame"], collide=True)
    _add_box(stage, f"{root_path}/Conveyors/PalletLaneA_EastOut", (12.65, 16.15, pz / 2), (5.50, pw, pz), mats["conv_frame"], collide=True)
    _add_box(stage, f"{root_path}/Conveyors/PalletLaneB_Main", (12.45, 15.50, pz / 2), (pw, 6.20, pz), mats["conv_frame"], collide=True)
    _add_box(stage, f"{root_path}/Conveyors/SouthOverpack_In", (10.20, 1.50, pz / 2), (pw, 5.20, pz), mats["conv_frame"], collide=True)
    _add_box(stage, f"{root_path}/Conveyors/HotCell_ExitDock", (11.55, 3.80, pz / 2), (3.40, pw, pz), mats["conv_frame"], collide=True)

    # 6. Decon Booth Interior (Turntable + Tanks 1 & 2) & Hot Cell Interior (Lid Magazine + Active Pallets)
    UsdGeom.Xform.Define(stage, f"{root_path}/Equipment")
    tt = cfg["enclosures"]["decon_booth"]["turntable_xy"]
    _add_cyl(stage, f"{root_path}/Equipment/DeconTurntable", (tt[0], tt[1], 0.14), 0.72, 0.28, mats["steel_stainless"], collide=False)

    tank_usd = assets_dir / "props/nvidia_water_tank/common_assets/props/stainlesssteelibctank_a01/stainlesssteelibctank_a01.usd"
    for idx, txy in enumerate(cfg["enclosures"]["decon_booth"]["tanks_xy"], start=1):
        if not _try_reference_asset(stage, f"{root_path}/Equipment/WaterTank_{idx}", tank_usd, (txy[0], txy[1], 0.0)):
            _add_cyl(stage, f"{root_path}/Equipment/WaterTank_{idx}", (txy[0], txy[1], 0.75), 0.58, 1.50, mats["steel_stainless"], collide=True)

    # Internal 320L Lid Magazine & Active Mockup Pallets at Load A, Load B, Hot Cell Overpack Station, Exit Dock
    lid_xy = cfg["enclosures"]["overpack_hot_cell"]["lid_magazine_xy"]
    spawn_lid_magazine(stage, f"{root_path}/Equipment/LidMagazine320L", (lid_xy[0], lid_xy[1]), count=6)

    la_xy = cfg["pallet_lanes"]["north_lane_a_short"]["load_xy"]
    lb_xy = cfg["pallet_lanes"]["north_lane_b"]["load_xy"]
    op_xy = cfg["pallet_lanes"]["south_overpack_lane"]["load_xy"]
    ex_xy = cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadA", (la_xy[0], la_xy[1], pz), grade_label="A", num_drums=2, collide=False)
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadB", (lb_xy[0], lb_xy[1], pz), grade_label="B", num_drums=2, collide=False)
    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/ActiveOverpackInCell", (op_xy[0], op_xy[1], pz), lid_sealed=False, collide=False)
    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/SealedExitDockSample", (ex_xy[0], ex_xy[1], pz), lid_sealed=True, collide=False)

    # 7. Storage Bays Mockup Pallets (Bay A MID, Bay B LOW, Q1/Q2 Sealed 320L)
    if include_storage_mockups:
        UsdGeom.Xform.Define(stage, f"{root_path}/StorageMockups")
        for zone_id, zspec in cfg["storage_zones"].items():
            for idx, sxy in enumerate(zspec["slots_xy"]):
                if zone_id in ("A", "B"):
                    spawn_mockup_2x2_pallet(
                        stage,
                        f"{root_path}/StorageMockups/{zone_id}_Slot_{idx}",
                        (float(sxy[0]), float(sxy[1]), 0.0),
                        grade_label=zone_id,
                        num_drums=4,
                        collide=True,
                    )
                else:
                    spawn_overpack_320l_on_pallet(
                        stage,
                        f"{root_path}/StorageMockups/{zone_id}_Slot_{idx}",
                        (float(sxy[0]), float(sxy[1]), 0.0),
                        lid_sealed=True,
                        collide=True,
                    )

    # 8. Teammate Robot Visual Placeholders (ARM #1, ARM #2, Forklift — lightweight kinematic)
    if include_teammate_robots:
        UsdGeom.Xform.Define(stage, f"{root_path}/TeammateRobots")
        fanuc_usd = assets_dir / "robots/nvidia_fanuc/Isaac/Robots/Fanuc/m900ib280/m900ib280.usd"
        forklift_usd = assets_dir / "robots/nvidia_forklift/Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd"

        a1 = cfg["cells"]["kuka_1_sorter"]["base_xyz"]
        a2 = cfg["cells"]["kuka_2_overpack"]["base_xyz"]
        fk = cfg["robots"]["forklift_b"]["spawn_xyz"]

        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM1_CleanSorter", fanuc_usd, tuple(a1), yaw_deg=180.0):
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM1_Pedestal", (a1[0], a1[1], 0.55), 0.48, 1.10, mats["scanner_yellow"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM2_Overpack", fanuc_usd, tuple(a2), yaw_deg=0.0):
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM2_Pedestal", (a2[0], a2[1], 0.55), 0.48, 1.10, mats["scanner_yellow"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ForkliftB", forklift_usd, tuple(fk), yaw_deg=90.0):
            _add_box(stage, f"{root_path}/TeammateRobots/ForkliftMockup", (fk[0], fk[1], 0.90), (1.30, 2.20, 1.80), mats["safety_amber"], collide=True)

    # 9. Clean overhead facility lighting (1 DomeLight + 1 DistantLight = max FPS)
    if add_lighting:
        if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
            dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
            dome.CreateIntensityAttr(650.0)
        if not stage.GetPrimAtPath("/World/SunLight").IsValid():
            sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
            sun.CreateIntensityAttr(1200.0)
            UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(48.0, 22.0, -35.0))

    return {
        "root_path": root_path,
        "door_ops": door_ops,
        "config": cfg,
        "metrics": metrics,
    }


def apply_door_open_fractions(door_ops: Dict[str, Dict], open_fractions: Dict[str, float]) -> None:
    """Update USD door/shutter prim transforms from AutoDoorController open_fraction [0.0..1.0]."""
    from pxr import Gf

    for gate_id, frac in open_fractions.items():
        info = door_ops.get(gate_id)
        if not info:
            continue
        f = max(0.0, min(1.0, float(frac)))
        mode = info["mode"]
        gx, gy, gz = info["center"]
        if mode == "bipart_y":
            hw = float(info["half_w"])
            shift = f * (hw - 0.08)
            info["op_pos"].Set(Gf.Vec3d(gx, gy + hw / 2.0 + shift, gz))
            info["op_neg"].Set(Gf.Vec3d(gx, gy - hw / 2.0 - shift, gz))
        elif mode == "slide_x":
            w = float(info["width"])
            shift = f * (w - 0.12)
            info["op"].Set(Gf.Vec3d(gx - shift, gy, gz))
        elif mode == "rise_z":
            h = float(info["height"])
            info["op"].Set(Gf.Vec3d(gx, gy, gz + f * h))
