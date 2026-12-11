"""Isaac Sim 5.1.0 Modular USD Builder for Realistic Mid-Scale 36.0m x 20.0m Nuclear Waste Facility.

Pure Isaac Sim builder (zero ROS 2 imports, CPU import-safe with lazy pxr imports):
- Zone-graded concrete radiation shielding (0.80m outer, 1.00m central/divider, 0.60m Hot Cell)
  + lightweight UsdPreviewSurface Lead-Glass viewing windows (opacity=0.42, zero refraction overhead)
- Solid North wall (no north empty-pallet tunnels or cross-transfer rails)
- FloorBase raised +2mm (top surface Z=+0.002m) to eliminate ground-plane grid bleed-through
- Painted grid-aligned floor marking squares for Load A (7 o'clock), Load B (5 o'clock),
  immediate south Buffer A/B (0.70m edge gap), and NE Empty Pallet Stack
- 32-Slot East Storage rendered via USD PointInstancer (64 Clean 200L drums + 16 Sealed 320L Overpacks)
  + 4 invisible Consolidated Block Box Colliders (zero FPS degradation)
- Lightweight non-colliding 3-Stage Airlock & Wheel Decon Stations (WASH -> AIR_DRY -> RPM_VERIFY)
  with live overhead status beacons
- Fixed vision camera prims (Cam1_IntakeScanner, Cam2_PalletizingOverhead) ready for 5Hz/On-Demand
- Single PhysicsScene across the whole world (30 FPS+ target)
"""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from facility.layout_spec import (  # noqa: E402
    SCENE_DIR,
    compute_facility_walls,
    load_facility_config,
    validate_facility_layout,
)
from facility.mockup_pallet_factory import (  # noqa: E402
    spawn_lid_magazine,
    spawn_mockup_2x2_pallet,
    spawn_overpack_320l_on_pallet,
)


DECON_BEACON_COLORS: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {
    "IDLE": ((0.36, 0.40, 0.45), (0.02, 0.03, 0.04)),
    "WASH": ((0.12, 0.52, 0.96), (0.05, 0.25, 0.55)),
    "AIR_DRY": ((0.96, 0.68, 0.10), (0.50, 0.32, 0.03)),
    "RPM_VERIFY": ((0.12, 0.86, 0.38), (0.05, 0.45, 0.16)),
    "PASS": ((0.12, 0.86, 0.38), (0.05, 0.45, 0.16)),
}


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
    collide: bool = True,
):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.GetRadiusAttr().Set(float(radius))
    cyl.GetHeightAttr().Set(float(height))
    cyl.GetAxisAttr().Set("Z")
    xf = UsdGeom.Xformable(cyl)
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(*pos))
    if mat is not None:
        UsdShade.MaterialBindingAPI(cyl.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl, t_op


def _add_floor_marking_square(
    stage,
    root_path: str,
    name: str,
    center_xy: Tuple[float, float],
    size_xy: Tuple[float, float],
    fill_mat,
    border_mat,
    z_top: float = 0.008,
) -> None:
    """Paint a crisp non-colliding grid-aligned floor square with 4 safety-tape border strips."""
    cx, cy = float(center_xy[0]), float(center_xy[1])
    sx, sy = float(size_xy[0]), float(size_xy[1])
    bw = 0.08
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_Pad", (cx, cy, z_top - 0.002), (sx, sy, 0.004), fill_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderN", (cx, cy + sy / 2.0 + bw / 2.0, z_top), (sx + 2 * bw, bw, 0.006), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderS", (cx, cy - sy / 2.0 - bw / 2.0, z_top), (sx + 2 * bw, bw, 0.006), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderW", (cx - sx / 2.0 - bw / 2.0, cy, z_top), (bw, sy, 0.006), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderE", (cx + sx / 2.0 + bw / 2.0, cy, z_top), (bw, sy, 0.006), border_mat, collide=False)


def _add_3stage_decon_station(
    stage,
    root_path: str,
    looks_path: str,
    station_name: str,
    center_xy: Tuple[float, float],
    size_xy: Tuple[float, float],
    axis: str,
    beacon_z: float,
    mats: Dict,
):
    """Build a zero-FPS-overhead 3-Stage Decon Station (floor grating + air-knife + RPM + status beacon).

    All visual primitives have `collide=False` and zero fluid/particle emitters.
    Returns the UsdShade.Shader of the overhead status beacon for O(1) color updates.
    """
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    base = f"{root_path}/DeconStations/{station_name}"
    UsdGeom.Xform.Define(stage, base)
    cx, cy = float(center_xy[0]), float(center_xy[1])
    sx, sy = float(size_xy[0]), float(size_xy[1])

    # [1/3 WASH] Recessed stainless floor grating strips
    for idx, frac in enumerate((-0.30, 0.0, 0.30)):
        if axis == "y":
            gpos = (cx, cy + frac * sy, 0.009)
            gsize = (sx * 0.82, 0.20, 0.008)
        else:
            gpos = (cx + frac * sx, cy, 0.009)
            gsize = (0.20, sy * 0.82, 0.008)
        _add_box(stage, f"{base}/WashGrate_{idx}", gpos, gsize, mats["steel_grating"], collide=False)

    # [2/3 AIR_DRY] High-velocity side air-knife manifold rails & [3/3 RPM_VERIFY] exit monitor pillars
    if axis == "y":
        ak_offsets = ((cx - sx / 2 + 0.14, cy), (cx + sx / 2 - 0.14, cy))
        rpm_offsets = ((cx - sx / 2 + 0.16, cy + sy / 2 - 0.24), (cx + sx / 2 - 0.16, cy + sy / 2 - 0.24))
    else:
        ak_offsets = ((cx, cy - sy / 2 + 0.14), (cx, cy + sy / 2 - 0.14))
        rpm_offsets = ((cx - sx / 2 + 0.24, cy - sy / 2 + 0.16), (cx - sx / 2 + 0.24, cy + sy / 2 - 0.16))

    for idx, (ax_x, ax_y) in enumerate(ak_offsets):
        _add_cyl(stage, f"{base}/AirKnifeManifold_{idx}", (ax_x, ax_y, 0.65), 0.055, 1.25, mats["steel_stainless"], collide=False)
    for idx, (rx, ry) in enumerate(rpm_offsets):
        _add_box(stage, f"{base}/RPMVerifyPillar_{idx}", (rx, ry, 0.90), (0.16, 0.16, 1.75), mats["scanner_yellow"], collide=False)

    # Dedicated live status beacon material (IDLE=Slate, WASH=Blue, AIR_DRY=Amber, RPM_VERIFY/PASS=Green)
    bmat_path = f"{looks_path}/DeconBeacon_{station_name}"
    bmat = UsdShade.Material.Define(stage, bmat_path)
    bshader = UsdShade.Shader.Define(stage, f"{bmat_path}/Shader")
    bshader.CreateIdAttr("UsdPreviewSurface")
    idle_diff, idle_em = DECON_BEACON_COLORS["IDLE"]
    bshader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_diff))
    bshader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_em))
    bshader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.25)
    bmat.CreateSurfaceOutput().ConnectToSource(bshader.ConnectableAPI(), "surface")

    _add_cyl(stage, f"{base}/StatusBeacon", (cx, cy, beacon_z), 0.18, 0.24, bmat, collide=False)
    return bshader


def _build_instanced_storage_bays(stage, root_path: str, cfg: Dict) -> Dict[str, int]:
    """Render 32 storage slots (64 Clean 200L drums + 16 Sealed 320L Overpacks) via USD PointInstancer
    plus 4 invisible (`purpose=guide`) consolidated block colliders for maximum FPS.
    """
    from pxr import Gf, Sdf, UsdGeom, Vt

    sm_root = f"{root_path}/StorageMockups"
    UsdGeom.Xform.Define(stage, sm_root)

    # 1. Clean 2x2 4-Drum Pallet PointInstancer (Bay A & Bay B = 16 pallets = 64 drums)
    clean_inst_path = f"{sm_root}/CleanPalletInstancer"
    clean_inst = UsdGeom.PointInstancer.Define(stage, clean_inst_path)
    UsdGeom.Scope.Define(stage, f"{clean_inst_path}/Prototypes")
    proto_a = f"{clean_inst_path}/Prototypes/Proto_GradeA"
    proto_b = f"{clean_inst_path}/Prototypes/Proto_GradeB"
    spawn_mockup_2x2_pallet(stage, proto_a, (0.0, 0.0, 0.0), grade_label="A", num_drums=4, collide=False)
    spawn_mockup_2x2_pallet(stage, proto_b, (0.0, 0.0, 0.0), grade_label="B", num_drums=4, collide=False)
    clean_inst.GetPrototypesRel().SetTargets([Sdf.Path(proto_a), Sdf.Path(proto_b)])

    clean_indices: List[int] = []
    clean_positions = []
    for proto_idx, zid in enumerate(("A", "B")):
        for sxy in cfg["storage_zones"].get(zid, {}).get("slots_xy", []):
            clean_indices.append(proto_idx)
            clean_positions.append(Gf.Vec3f(float(sxy[0]), float(sxy[1]), 0.01))
    clean_inst.GetProtoIndicesAttr().Set(Vt.IntArray(clean_indices))
    clean_inst.GetPositionsAttr().Set(Vt.Vec3fArray(clean_positions))

    # 2. Quarantine 320L Shielded Overpack PointInstancer (Q1 & Q2 = 16 sealed overpacks)
    quar_inst_path = f"{sm_root}/QuarantineOverpackInstancer"
    quar_inst = UsdGeom.PointInstancer.Define(stage, quar_inst_path)
    UsdGeom.Scope.Define(stage, f"{quar_inst_path}/Prototypes")
    proto_q = f"{quar_inst_path}/Prototypes/Proto_Overpack320L"
    spawn_overpack_320l_on_pallet(stage, proto_q, (0.0, 0.0, 0.0), lid_sealed=True, collide=False)
    quar_inst.GetPrototypesRel().SetTargets([Sdf.Path(proto_q)])

    quar_indices: List[int] = []
    quar_positions = []
    for zid in ("Q1", "Q2"):
        for sxy in cfg["storage_zones"].get(zid, {}).get("slots_xy", []):
            quar_indices.append(0)
            quar_positions.append(Gf.Vec3f(float(sxy[0]), float(sxy[1]), 0.01))
    quar_inst.GetProtoIndicesAttr().Set(Vt.IntArray(quar_indices))
    quar_inst.GetPositionsAttr().Set(Vt.Vec3fArray(quar_positions))

    # 3. 4 Consolidated Block Box Colliders (1 invisible guide AABB per 4x2 zone)
    col_root = f"{sm_root}/BlockColliders"
    UsdGeom.Scope.Define(stage, col_root)
    collider_count = 0
    for zid, zspec in cfg["storage_zones"].items():
        slots = zspec.get("slots_xy", [])
        if not slots:
            continue
        half_pad = 0.65 if zid in ("A", "B") else 0.55
        box_h = 1.05 if zid in ("A", "B") else 1.16
        xs = [float(s[0]) for s in slots]
        ys = [float(s[1]) for s in slots]
        x0, x1 = min(xs) - half_pad, max(xs) + half_pad
        y0, y1 = min(ys) - half_pad, max(ys) + half_pad
        col_cube, _ = _add_box(
            stage,
            f"{col_root}/Collider_{zid}",
            ((x0 + x1) / 2.0, (y0 + y1) / 2.0, box_h / 2.0),
            (x1 - x0, y1 - y0, box_h),
            mat=None,
            collide=True,
        )
        UsdGeom.Imageable(col_cube.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
        collider_count += 1

    return {
        "clean_instanced_pallets": len(clean_positions),
        "quarantine_instanced_overpacks": len(quar_positions),
        "consolidated_block_colliders": collider_count,
    }


def _try_reference_asset(
    stage,
    prim_path: str,
    usd_path: Path,
    pos: Tuple[float, float, float],
    yaw_deg: float = 0.0,
    scale: float = 1.0,
    disable_physics_apis: bool = True,
) -> bool:
    if not usd_path.is_file():
        return False
    from pxr import Gf, UsdGeom, UsdPhysics

    wrapper = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.Xformable(wrapper)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if abs(yaw_deg) > 1e-3:
        xf.AddRotateZOp().Set(float(yaw_deg))
    if abs(scale - 1.0) > 1e-3:
        xf.AddScaleOp().Set(Gf.Vec3f(scale, scale, scale))

    asset_prim = stage.DefinePrim(f"{prim_path}/Asset")
    asset_prim.GetReferences().AddReference(str(usd_path.resolve()))
    if disable_physics_apis:
        for p in stage.Traverse():
            if not str(p.GetPath()).startswith(prim_path):
                continue
            if p.IsA(UsdPhysics.Joint):
                UsdPhysics.Joint(p).CreateJointEnabledAttr(False)
            if p.HasAPI(UsdPhysics.ArticulationRootAPI):
                p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                rb = UsdPhysics.RigidBodyAPI(p)
                rb.CreateRigidBodyEnabledAttr(False)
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
    """Build the realistic mid-scale 36.0m x 20.0m Nuclear Waste Facility USD scene on `stage`."""
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    if cfg is None:
        cfg = load_facility_config()
    metrics = validate_facility_layout(cfg)
    assets_dir = SCENE_DIR / "assets"

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        ps.CreateGravityMagnitudeAttr().Set(9.81)

    UsdGeom.Xform.Define(stage, root_path)
    looks = f"{root_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)

    mats = {
        "concrete_formed": _preview_mat(stage, f"{looks}/ConcreteFormed", (0.56, 0.58, 0.60), 0.05, 0.82),
        "concrete_heavy": _preview_mat(stage, f"{looks}/ConcreteHeavy", (0.44, 0.47, 0.50), 0.08, 0.85),
        "lead_glass": _preview_mat(stage, f"{looks}/LeadGlass", (0.88, 0.78, 0.22), 0.12, 0.10, opacity=0.42),
        "steel_grating": _preview_mat(stage, f"{looks}/SteelGrating", (0.36, 0.40, 0.44), 0.75, 0.38),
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
        "safety_blue": _preview_mat(stage, f"{looks}/SafetyBlue", (0.18, 0.48, 0.85), 0.05, 0.65),
        "safety_teal": _preview_mat(stage, f"{looks}/SafetyTeal", (0.10, 0.62, 0.58), 0.05, 0.65),
        "safety_red": _preview_mat(stage, f"{looks}/SafetyRed", (0.82, 0.18, 0.18), 0.05, 0.65),
        "scanner_yellow": _preview_mat(stage, f"{looks}/ScannerYellow", (0.94, 0.70, 0.08), 0.35, 0.40),
    }

    # 1. FloorBase raised +2mm (top Z = +0.002m -> eliminates default ground-plane blue grid bleed-through)
    b = cfg["facility"]["bounds_m"]
    fx0, fx1 = float(b["x_min"]) - 2.2, float(b["x_max"]) + 1.0
    fy0, fy1 = float(b["y_min"]) - 2.2, float(b["y_max"]) + 1.2
    _add_box(stage, f"{root_path}/FloorBase", ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.048), (fx1 - fx0, fy1 - fy0, 0.10), mats["floor_clean"], collide=False)

    cx_w = float(cfg["facility"]["central_wall_x_m"])
    cy_d = float(cfg["facility"]["storage_divider_y_m"])
    t_outer = float(cfg["facility"]["shielding_wall_thickness_m"])
    t_central = float(cfg["facility"].get("central_wall_thickness_m", t_outer))
    t_div = float(cfg["facility"].get("storage_divider_thickness_m", t_outer))
    iso_x0 = cx_w + t_central / 2.0
    iso_x1 = float(b["x_max"]) - t_outer
    iso_y0 = float(b["y_min"]) + t_outer
    iso_y1 = cy_d - t_div / 2.0
    _add_box(
        stage,
        f"{root_path}/FloorOverlay_Isolation",
        ((iso_x0 + iso_x1) / 2.0, (iso_y0 + iso_y1) / 2.0, 0.005),
        (iso_x1 - iso_x0, iso_y1 - iso_y0, 0.006),
        mats["floor_isolation"],
        collide=False,
    )

    # Painted floor-marked pallet zones (Load A 7시, Load B 5시, South Buffer A/B, NE Empty Stack)
    UsdGeom.Xform.Define(stage, f"{root_path}/FloorMarkings")
    pz = cfg["pallet_zones"]
    psize = tuple(float(v) for v in pz["pallet_size_m"])
    _add_floor_marking_square(stage, root_path, "LoadA_7oclock", tuple(pz["load_a"]["center_xy"]), psize, mats["safety_blue"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "LoadB_5oclock", tuple(pz["load_b"]["center_xy"]), psize, mats["safety_blue"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "BufferA_South", tuple(pz["buffer_a"]["center_xy"]), psize, mats["safety_teal"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "BufferB_South", tuple(pz["buffer_b"]["center_xy"]), psize, mats["safety_teal"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "EmptyPalletStack", tuple(pz["empty_pallet_stack"]["center_xy"]), psize, mats["safety_amber"], mats["scanner_yellow"])

    # HOME_SAFE, Q_SAFE & Quarantine Wheel Decon pads
    hs = cfg["robots"]["patrol_carter"]["home_safe_xy"]
    qs = cfg["robots"]["patrol_carter"]["q_safe_xy"]
    _add_box(stage, f"{root_path}/ZonePad_HOME_SAFE", (hs[0], hs[1], 0.007), (1.5, 1.5, 0.008), mats["safety_green"], collide=False)
    _add_box(stage, f"{root_path}/ZonePad_Q_SAFE", (qs[0], qs[1], 0.007), (1.5, 1.5, 0.008), mats["safety_amber"], collide=False)
    qd_spec = cfg["gates"]["quarantine_auto_door"]
    qd_decon_xy = qd_spec.get("decon_checkpoint_xy", qd_spec["center_xy"])
    _add_box(stage, f"{root_path}/ZonePad_WheelDecon", (qd_decon_xy[0], qd_decon_xy[1], 0.007), (2.2, 2.6, 0.008), mats["safety_green"], collide=False)

    # 2. Structural & Zone-Graded Shielding Walls (0.80m outer, 1.00m central/divider, 0.60m Hot Cell + Lead-Glass)
    UsdGeom.Xform.Define(stage, f"{root_path}/Walls")
    for wb in compute_facility_walls(cfg):
        _add_box(stage, f"{root_path}/Walls/{wb.name}", (wb.cx, wb.cy, wb.cz), (wb.sx, wb.sy, wb.sz), mats.get(wb.material, mats["concrete_formed"]), collide=wb.collide)

    # 3. External Shielded Supply Tunnels (Intake West + South 320L ONLY; North tunnels removed!)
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
    _build_tunnel("SouthOverpackSupply", cfg["pallet_lanes"]["south_overpack_lane"]["tunnel_rect_xy"], 1.80)

    # 4. Industrial Safety Auto-Doors, Shutters & 3-Stage Decon Visual Stations
    UsdGeom.Xform.Define(stage, f"{root_path}/Doors")
    UsdGeom.Xform.Define(stage, f"{root_path}/Shutters")
    UsdGeom.Xform.Define(stage, f"{root_path}/DeconStations")
    door_ops: Dict[str, Dict] = {}

    for gate_id, g in cfg["gates"].items():
        prim_path = str(g["prim_path"])
        gx, gy = float(g["center_xy"][0]), float(g["center_xy"][1])
        w, h, thick = float(g["width_m"]), float(g["height_m"]), float(g["thickness_m"])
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
            half_w = w / 2.0
            _, op_n = _add_box(stage, f"{prim_path}/LeafNorth", (gx, gy + half_w / 2.0, h / 2.0), (thick, half_w - 0.04, h), dmat, collide=True)
            _, op_s = _add_box(stage, f"{prim_path}/LeafSouth", (gx, gy - half_w / 2.0, h / 2.0), (thick, half_w - 0.04, h), dmat, collide=True)
            door_ops[gate_id] = {"mode": "bipart_y", "center": (gx, gy, h / 2.0), "half_w": half_w, "op_pos": op_n, "op_neg": op_s, "spec": g}
            if g.get("rpm_monitor_enabled"):
                rpm_off = max(0.55, t_central / 2.0 + 0.18)
                _add_box(stage, f"{prim_path}/RPM_North", (gx - rpm_off, gy + w / 2 + 0.16, 1.35), (0.28, 0.24, 2.70), mats["scanner_yellow"], collide=False)
                _add_box(stage, f"{prim_path}/RPM_South", (gx - rpm_off, gy - w / 2 - 0.16, 1.35), (0.28, 0.24, 2.70), mats["scanner_yellow"], collide=False)
        elif axis == "x":
            _, op_s = _add_box(stage, f"{prim_path}/Leaf", (gx, gy, h / 2.0), (w - 0.04, thick, h), dmat, collide=True)
            door_ops[gate_id] = {"mode": "slide_x", "center": (gx, gy, h / 2.0), "width": w, "op": op_s, "spec": g}
        else:
            z_base = float(g.get("z_base_m", 0.65))
            is_x_spanning = gate_id in ("decon_intake_shutter", "decon_pass_shutter", "patrol_airlock_north", "patrol_airlock_south")
            sx_sh, sy_sh = (w - 0.04, thick) if is_x_spanning else (thick, w - 0.04)
            is_floor_door = z_base <= 0.05
            _, op_z = _add_box(stage, f"{prim_path}/ShutterLeaf", (gx, gy, z_base + h / 2.0), (sx_sh, sy_sh, h), dmat, collide=is_floor_door)
            door_ops[gate_id] = {"mode": "rise_z", "center": (gx, gy, z_base + h / 2.0), "height": h, "op": op_z, "spec": g}

    # Build 3-Stage Decon visual stations (Patrol Airlock & Quarantine Wheel Decon Pit)
    pa_spec = cfg["enclosures"]["patrol_airlock"]
    pa_rect = [float(v) for v in pa_spec["rect_xy"]]
    pa_beacon = _add_3stage_decon_station(
        stage,
        root_path,
        looks,
        "PatrolAirlockDecon",
        tuple(pa_spec["center_xy"]),
        (pa_rect[2] - pa_rect[0] - 0.30, pa_rect[3] - pa_rect[1] - 0.40),
        axis="y",
        beacon_z=float(pa_spec["height_m"]) + 0.18,
        mats=mats,
    )
    if "patrol_airlock_north" in door_ops:
        door_ops["patrol_airlock_north"]["beacon_shader"] = pa_beacon

    qd_beacon = _add_3stage_decon_station(
        stage,
        root_path,
        looks,
        "QuarantineWheelDecon",
        (float(qd_decon_xy[0]), float(qd_decon_xy[1])),
        (2.10, 2.50),
        axis="x",
        beacon_z=3.35,
        mats=mats,
    )
    if "quarantine_auto_door" in door_ops:
        door_ops["quarantine_auto_door"]["beacon_shader"] = qd_beacon

    # 5. 3-Branch Radiation-Ordered Conveyor Structures (config-driven coordinates)
    UsdGeom.Xform.Define(stage, f"{root_path}/Conveyors")
    cz = float(cfg["conveyors"]["surface_z_m"])
    bw = float(cfg["conveyors"]["belt_width_m"])

    def _conv_seg(name: str, x0: float, y0: float, x1: float, y1: float, belt_mat, enclosed: bool = False):
        cx_s, cy_s = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        sx_s, sy_s = max(abs(x1 - x0), bw), max(abs(y1 - y0), bw)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Frame", (cx_s, cy_s, cz / 2.0), (sx_s, sy_s, cz - 0.05), mats["conv_frame"], collide=True)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Belt", (cx_s, cy_s, cz), (sx_s - 0.06, sy_s - 0.06, 0.04), belt_mat, collide=False)
        if enclosed:
            _add_box(stage, f"{root_path}/Conveyors/{name}_ShieldHood", (cx_s, cy_s, cz + 0.65), (sx_s + 0.14, sy_s + 0.14, 1.25), mats["bypass_shield"], collide=False)

    im = cfg["conveyors"]["intake_mainline"]
    spawn_x = float(im["spawn_xy"][0])
    mainline_y = float(im["scanner_xy"][1])
    pickup_x = float(im["clean_pickup_xy"][0])
    _conv_seg("Mainline_Intake", spawn_x - 0.20, mainline_y, pickup_x + 0.30, mainline_y, mats["conv_belt_clean"])
    sx_sc, sy_sc = [float(v) for v in im["scanner_xy"]]
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostN", (sx_sc, sy_sc + 0.62, 1.10), (0.45, 0.18, 2.20), mats["scanner_yellow"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostS", (sx_sc, sy_sc - 0.62, 1.10), (0.45, 0.18, 2.20), mats["scanner_yellow"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_Top", (sx_sc, sy_sc, 2.12), (0.50, 1.42, 0.24), mats["scanner_yellow"], collide=False)

    by_wps = cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"]
    by_x0, by_y1, by_x2 = float(by_wps[0][0]), float(by_wps[1][1]), float(by_wps[-1][0])
    _conv_seg("Bypass_South", by_x0, mainline_y - 0.45, by_x0, by_y1, mats["conv_belt_high"], enclosed=True)
    _conv_seg("Bypass_East", by_x0, by_y1, by_x2, by_y1, mats["conv_belt_high"], enclosed=True)

    di_x, di_y = [float(v) for v in cfg["gates"]["decon_intake_shutter"]["center_xy"]]
    dp_x, dp_y = [float(v) for v in cfg["gates"]["decon_pass_shutter"]["center_xy"]]
    df_x, df_y = [float(v) for v in cfg["gates"]["decon_fail_shutter"]["center_xy"]]
    _conv_seg("Decon_Intake", di_x, mainline_y - 0.45, di_x, di_y, mats["conv_belt_decon"])
    _conv_seg("Decon_PassReturn", dp_x, dp_y, dp_x, mainline_y - 0.45, mats["conv_belt_clean"])
    _conv_seg("Decon_FailDirect", df_x - 0.90, df_y, df_x + 0.75, df_y, mats["conv_belt_high"])

    # South 320L Overpack lane ONLY (North pallet rails removed)
    op_z = float(cfg["pallet_lanes"]["pallet_surface_z_m"])
    op_w = float(cfg["pallet_lanes"]["lane_width_m"])
    so_lane = cfg["pallet_lanes"]["south_overpack_lane"]
    so_spawn_y = float(so_lane["spawn_xy"][1])
    so_load_x, so_load_y = [float(v) for v in so_lane["load_xy"]]
    so_exit_x, so_exit_y = [float(v) for v in so_lane["exit_dock_xy"]]
    _add_box(
        stage,
        f"{root_path}/Conveyors/SouthOverpack_In",
        (so_load_x, (so_spawn_y + so_load_y) / 2.0, op_z / 2.0),
        (op_w, abs(so_load_y - so_spawn_y) + 0.40, op_z),
        mats["conv_frame"],
        collide=True,
    )
    _add_box(
        stage,
        f"{root_path}/Conveyors/HotCell_ExitDock",
        ((so_load_x + so_exit_x) / 2.0 + 0.15, so_exit_y, op_z / 2.0),
        (abs(so_exit_x - so_load_x) + 1.10, op_w, op_z),
        mats["conv_frame"],
        collide=True,
    )

    # 6. Decon Booth, Hot Cell, Lid Magazine & Floor-Placed Mockup Pallets
    UsdGeom.Xform.Define(stage, f"{root_path}/Equipment")
    tt = cfg["enclosures"]["decon_booth"]["turntable_xy"]
    _add_cyl(stage, f"{root_path}/Equipment/DeconTurntable", (tt[0], tt[1], 0.14), 0.72, 0.28, mats["steel_stainless"], collide=False)

    tank_usd = assets_dir / "props/nvidia_water_tank/common_assets/props/stainlesssteelibctank_a01/stainlesssteelibctank_a01.usd"
    for idx, txy in enumerate(cfg["enclosures"]["decon_booth"]["tanks_xy"], start=1):
        if not _try_reference_asset(stage, f"{root_path}/Equipment/WaterTank_{idx}", tank_usd, (txy[0], txy[1], 0.0)):
            _add_cyl(stage, f"{root_path}/Equipment/WaterTank_{idx}", (txy[0], txy[1], 0.75), 0.58, 1.50, mats["steel_stainless"], collide=True)

    lid_xy = cfg["enclosures"]["overpack_hot_cell"]["lid_magazine_xy"]
    spawn_lid_magazine(stage, f"{root_path}/Equipment/LidMagazine320L", (lid_xy[0], lid_xy[1]), count=6)

    # Floor-placed active pallets at Load A (7 o'clock), Load B (5 o'clock), and stacked empty pallets at NE corner
    la_xy = pz["load_a"]["center_xy"]
    lb_xy = pz["load_b"]["center_xy"]
    em_xy = pz["empty_pallet_stack"]["center_xy"]
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadA", (la_xy[0], la_xy[1], 0.01), grade_label="A", num_drums=2, collide=False)
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadB", (lb_xy[0], lb_xy[1], 0.01), grade_label="B", num_drums=2, collide=False)
    for k in range(3):
        spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/EmptyStack_{k}", (em_xy[0], em_xy[1], 0.01 + k * 0.16), grade_label="EMPTY", num_drums=0, collide=False)

    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/ActiveOverpackInCell", (so_load_x, so_load_y, op_z), lid_sealed=False, collide=False)
    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/SealedExitDockSample", (so_exit_x, so_exit_y, op_z), lid_sealed=True, collide=False)

    # 7. 32-Slot Storage Bays via USD PointInstancer + 4 Consolidated Block Colliders
    instancer_stats = {}
    if include_storage_mockups:
        instancer_stats = _build_instanced_storage_bays(stage, root_path, cfg)

    # 8. Fixed Vision Camera Prims (2 total: Cam1_IntakeScanner & Cam2_PalletizingOverhead)
    UsdGeom.Xform.Define(stage, f"{root_path}/Cameras")
    for cam_key, cspec in cfg.get("vision_cameras", {}).items():
        cpath = str(cspec["prim_path"])
        pos = Gf.Vec3d(*[float(v) for v in cspec["position_xyz"]])
        tgt = Gf.Vec3d(*[float(v) for v in cspec["look_at_xyz"]])
        cam = UsdGeom.Camera.Define(stage, cpath)
        cam.GetFocalLengthAttr().Set(18.0)
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 50.0))
        mat = Gf.Matrix4d().SetLookAt(pos, tgt, Gf.Vec3d(0.0, 1.0, 0.0)).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(mat)

    # 9. Teammate Robot Visual Placeholders (ARM #1, ARM #2, Forklift B)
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

    # 10. Clean overhead facility lighting (1 DomeLight + 1 DistantLight = max FPS)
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
        "instancer_stats": instancer_stats,
    }


def apply_door_open_fractions(
    door_ops: Dict[str, Dict],
    open_fractions: Dict[str, float],
    decon_substages: Optional[Dict[str, str]] = None,
) -> None:
    """Update USD door/shutter prim transforms and 3-stage decon status beacon colors."""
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

        if decon_substages is not None and "beacon_shader" in info:
            sub = decon_substages.get(gate_id, "IDLE")
            diff_rgb, em_rgb = DECON_BEACON_COLORS.get(sub, DECON_BEACON_COLORS["IDLE"])
            bshader = info["beacon_shader"]
            bshader.GetInput("diffuseColor").Set(Gf.Vec3f(*diff_rgb))
            bshader.GetInput("emissiveColor").Set(Gf.Vec3f(*em_rgb))
