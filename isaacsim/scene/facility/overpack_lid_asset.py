"""Single-source 320L Overpack lid visuals (team `overpack_320L.usd` lid + remote-handling grapple collar).

Why this module exists
----------------------
Earlier builds showed a hand-made silver cylinder while the lid sat in the magazine / was carried, then
switched to the team asset's real lid (`Overpack320L` variant `lid: none -> on`) at the seating instant, so the
lid visibly "changed shape". Every lid instance in the scene (stand stack, ARM #2 carried lid, seated lid) is now
built from the *same* team asset geometry & texture:

* `spawn_team_lid()` references `overpack_320L.usd`, selects variant `lid = on`, deactivates the `Body`, and turns
  the `Lid` rigid body kinematic with collisions disabled -> an exact visual copy of the seated lid.
* `add_handling_collar()` adds a short remote-handling grapple collar on top of the lid whose profile matches the
  200L drum top chime (`band_apex_r = 0.3075 m`). The same FANUC 4-hook radial gripper on `ARM #2` therefore grips
  200L drums *and* 320L lids without a tool change (standard remote-handling practice: one grapple interface).
* `add_vband_closure_hardware()` installs the open V-band toggle lever / clevis / keeper on the empty
  overpack body, and retrieves their current transform ops when `ARM #3` is ready to close the clamp.

CPU import-safe: `pxr` is imported lazily inside functions only.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Optional, Tuple

FACILITY_DIR = Path(__file__).resolve().parent
TEAM_OVERPACK_USD = FACILITY_DIR.parent / "assets" / "drum_overpack_band" / "overpack_320L.usd"

# Team asset geometry (make_drum_assets.py: OP_H_BODY / OP_R_COVER / OP_COVER_T / OP_BAND)
OP_H_BODY_M: float = 0.948
LID_SEAT_GAP_M: float = 0.001          # variant "on" places lid bottom at OP_H_BODY + 1 mm
LID_COVER_T_M: float = 0.007
LID_OUTER_R_M: float = 0.3475
VBAND_OUTER_R_M: float = 0.3565

# Remote-handling grapple collar (mirrors 200L drum chime -> same radial 4-hook gripper)
COLLAR_NECK_R_M: float = 0.286
COLLAR_FLANGE_R_M: float = 0.3075
COLLAR_NECK_H_M: float = 0.012
COLLAR_FLANGE_H_M: float = 0.012
COLLAR_CAP_H_M: float = 0.004
COLLAR_HEIGHT_M: float = COLLAR_NECK_H_M + COLLAR_FLANGE_H_M + COLLAR_CAP_H_M     # 0.028 m
LID_TOTAL_H_M: float = LID_COVER_T_M + COLLAR_HEIGHT_M                            # 0.035 m (lid bottom -> collar top)
LID_STACK_PITCH_M: float = LID_TOTAL_H_M + 0.010                                  # 10 mm spacer ring between lids

# V-band closure (over-center toggle lever) placed at +120 deg (NW, faces HotCellCloseUp camera)
VBAND_LEVER_ANGLE_DEG: float = 120.0
VBAND_LEVER_OPEN_DEG: float = 105.0


def lid_bottom_z_on_overpack(overpack_root_world_z: float) -> float:
    """World Z of the lid underside when seated on an `Overpack320L` whose root sits at `overpack_root_world_z`."""
    return float(overpack_root_world_z) + OP_H_BODY_M + LID_SEAT_GAP_M


def collar_top_z_from_lid_bottom(lid_bottom_z: float) -> float:
    return float(lid_bottom_z) + LID_TOTAL_H_M


def vband_lever_pivot_xy(overpack_xy: Tuple[float, float], angle_deg: float = VBAND_LEVER_ANGLE_DEG) -> Tuple[float, float]:
    a = math.radians(float(angle_deg))
    r = VBAND_OUTER_R_M + 0.006
    return (float(overpack_xy[0]) + r * math.cos(a), float(overpack_xy[1]) + r * math.sin(a))


def _preview_material(stage, path: str, rgb: Tuple[float, float, float], metallic: float, roughness: float):
    from pxr import Gf, Sdf, UsdShade

    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsValid():
        return UsdShade.Material(prim)
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _cyl(stage, path: str, z_center: float, radius: float, height: float, mat):
    from pxr import Gf, UsdGeom, UsdShade

    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateAxisAttr("Z")
    c.CreateRadiusAttr(float(radius))
    c.CreateHeightAttr(float(height))
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(z_center)))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
    return c


def add_handling_collar(stage, lid_prim_path: str) -> bool:
    """Add the grapple collar (visual only, `collide=False`) under an *active* team `.../Lid` prim (lid-bottom frame)."""
    lid = stage.GetPrimAtPath(lid_prim_path)
    if not (lid and lid.IsValid() and (not hasattr(lid, "IsActive") or lid.IsActive())):
        return False
    root = f"{lid_prim_path}/HandlingCollar"
    if stage.GetPrimAtPath(root).IsValid():
        return True
    from pxr import UsdGeom

    UsdGeom.Xform.Define(stage, root)
    m_collar = _preview_material(stage, "/World/Facility/Looks/LidGrappleCollar", (0.60, 0.63, 0.67), 0.85, 0.32)
    z0 = LID_COVER_T_M
    _cyl(stage, f"{root}/Neck", z0 + COLLAR_NECK_H_M * 0.5, COLLAR_NECK_R_M, COLLAR_NECK_H_M, m_collar)
    _cyl(stage, f"{root}/Flange", z0 + COLLAR_NECK_H_M + COLLAR_FLANGE_H_M * 0.5, COLLAR_FLANGE_R_M, COLLAR_FLANGE_H_M, m_collar)
    _cyl(
        stage,
        f"{root}/Cap",
        z0 + COLLAR_NECK_H_M + COLLAR_FLANGE_H_M + COLLAR_CAP_H_M * 0.5,
        COLLAR_NECK_R_M + 0.004,
        COLLAR_CAP_H_M,
        m_collar,
    )
    return True


def make_lid_kinematic_no_collision(stage, lid_prim_path: str) -> None:
    """Seated / carried lids follow their parent kinematically (no PhysX contact jitter or lid left behind)."""
    try:
        from pxr import Usd, UsdPhysics
    except ImportError:  # CPU mock-`pxr` scene-builder tests (no physics schema)
        return

    lid = stage.GetPrimAtPath(lid_prim_path)
    if not (lid and lid.IsValid()):
        return
    for p in Usd.PrimRange(lid):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(True)
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)


def seat_team_lid_on_overpack(stage, overpack_prim_path: str) -> bool:
    """Switch an `Overpack320L` to variant `lid = on` and give its lid the same grapple collar as the carried lid."""
    op = stage.GetPrimAtPath(overpack_prim_path)
    if not (op and op.IsValid()):
        return False
    try:
        vsets = op.GetVariantSets()
        if not vsets.HasVariantSet("lid"):
            return False
        vsets.GetVariantSet("lid").SetVariantSelection("on")
    except Exception:
        return False
    lid_path = f"{overpack_prim_path}/Lid"
    make_lid_kinematic_no_collision(stage, lid_path)
    add_handling_collar(stage, lid_path)
    return True


def spawn_team_lid(
    stage,
    prim_path: str,
    lid_bottom_xyz: Tuple[float, float, float],
    *,
    yaw_deg: float = 0.0,
):
    """Spawn a free-standing lid that is pixel-identical to the seated team lid. Returns the root translate op."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.Xformable(root)
    xf.ClearXformOpOrder()
    t_op = xf.AddTranslateOp()
    xf.AddRotateZOp().Set(float(yaw_deg))
    t_op.Set(Gf.Vec3d(*team_lid_root_xyz(lid_bottom_xyz)))

    op_path = f"{prim_path}/Overpack320L"
    op = stage.DefinePrim(op_path, "Xform")
    if TEAM_OVERPACK_USD.is_file():
        op.GetReferences().AddReference(str(TEAM_OVERPACK_USD))
    # (`hasattr` guards keep the CPU mock-`pxr` scene-builder tests working)
    vsets = op.GetVariantSets() if hasattr(op, "GetVariantSets") else None
    if vsets is not None and vsets.HasVariantSet("lid"):
        vsets.GetVariantSet("lid").SetVariantSelection("on")
    body = stage.GetPrimAtPath(f"{op_path}/Body")
    if body and body.IsValid() and hasattr(body, "SetActive"):
        body.SetActive(False)
    if hasattr(op, "GetAttribute"):
        a = op.GetAttribute("xformOp:translate")
        if a and a.IsValid():
            a.Set(Gf.Vec3d(0.0, 0.0, 0.0))
    lid_path = f"{op_path}/Lid"
    make_lid_kinematic_no_collision(stage, lid_path)
    add_handling_collar(stage, lid_path)
    return t_op


def team_lid_root_xyz(lid_bottom_xyz: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Root translate of a `spawn_team_lid` instance so that its lid underside lands at `lid_bottom_xyz`."""
    return (
        float(lid_bottom_xyz[0]),
        float(lid_bottom_xyz[1]),
        float(lid_bottom_xyz[2]) - OP_H_BODY_M - LID_SEAT_GAP_M,
    )


def spawn_lid_stand(
    stage,
    prim_path: str,
    xy: Tuple[float, float],
    *,
    count: int = 6,
    stand_top_z: float = 0.90,
) -> Dict[str, object]:
    """Lid stand inside `ARM #2` reach: steel pedestal + 3 guide posts + stack of team lids (top lid = index count-1)."""
    from pxr import Gf, UsdGeom, UsdShade

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).ClearXformOpOrder()
    m_frame = _preview_material(stage, "/World/Facility/Looks/LidStandFrame", (0.86, 0.62, 0.12), 0.35, 0.45)
    m_base = _preview_material(stage, "/World/Facility/Looks/LidStandBase", (0.20, 0.22, 0.25), 0.55, 0.50)

    ped = UsdGeom.Cylinder.Define(stage, f"{prim_path}/Pedestal")
    ped.CreateAxisAttr("Z")
    ped.CreateRadiusAttr(0.30)
    ped.CreateHeightAttr(float(stand_top_z))
    UsdGeom.Xformable(ped).AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), float(stand_top_z) * 0.5))
    UsdShade.MaterialBindingAPI.Apply(ped.GetPrim()).Bind(m_base)
    for i in range(3):
        a = math.radians(30.0 + 120.0 * i)
        post = UsdGeom.Cube.Define(stage, f"{prim_path}/GuidePost_{i}")
        post.CreateSizeAttr(1.0)
        pxf = UsdGeom.Xformable(post)
        r = VBAND_OUTER_R_M + 0.05
        h = count * LID_STACK_PITCH_M + 0.05
        pxf.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]) + r * math.cos(a), float(xy[1]) + r * math.sin(a), float(stand_top_z) + h * 0.5))
        pxf.AddScaleOp().Set(Gf.Vec3f(0.04, 0.04, h))
        UsdShade.MaterialBindingAPI.Apply(post.GetPrim()).Bind(m_frame)

    lids = []
    for i in range(max(0, int(count))):
        z_bot = float(stand_top_z) + i * LID_STACK_PITCH_M + 0.010
        lp = f"{prim_path}/Lid_{i}"
        spawn_team_lid(stage, lp, (float(xy[0]), float(xy[1]), z_bot))
        lids.append(lp)
    return {"root": prim_path, "lid_paths": lids, "stand_top_z": float(stand_top_z)}


def lid_stand_top_collar_z(stand_top_z: float, remaining: int) -> float:
    """World Z of the top lid's grapple collar for a stand holding `remaining` lids."""
    n = max(1, int(remaining))
    return float(stand_top_z) + (n - 1) * LID_STACK_PITCH_M + 0.010 + LID_TOTAL_H_M


def add_vband_closure_hardware(stage, overpack_prim_path: str, *, open_deg: float = VBAND_LEVER_OPEN_DEG) -> Dict[str, object]:
    """Install the captive V-band in the overpack frame, preserving the state of an existing clamp."""
    from pxr import Gf, UsdGeom, UsdShade

    root = f"{overpack_prim_path}/VBandClosure"
    lever_pivot = f"{root}/ToggleLeverPivot"
    keeper_path = f"{root}/SafetyKeeper"
    if stage.GetPrimAtPath(root).IsValid():
        piv = UsdGeom.Xformable(stage.GetPrimAtPath(lever_pivot))
        kep = UsdGeom.Xformable(stage.GetPrimAtPath(keeper_path))
        rot = next((o for o in piv.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeRotateZ), None)
        kt = next((o for o in kep.GetOrderedXformOps() if o.GetOpType() == UsdGeom.XformOp.TypeTranslate), None)
        return {"lever_rot_op": rot, "keeper_op": kt}

    m_steel = _preview_material(stage, "/World/Facility/Looks/VBandSteel", (0.50, 0.54, 0.58), 0.70, 0.36)
    m_orange = _preview_material(stage, "/World/Facility/Looks/VBandLeverOrange", (0.94, 0.40, 0.08), 0.20, 0.55)
    a = math.radians(VBAND_LEVER_ANGLE_DEG)
    r = VBAND_OUTER_R_M + 0.006
    band_z = OP_H_BODY_M + LID_SEAT_GAP_M - 0.008
    rx = UsdGeom.Xform.Define(stage, root)
    rxf = UsdGeom.Xformable(rx)
    rxf.AddTranslateOp().Set(Gf.Vec3d(r * math.cos(a), r * math.sin(a), band_z))
    rxf.AddRotateZOp().Set(VBAND_LEVER_ANGLE_DEG)

    for i, y_off in enumerate((-0.028, 0.028)):
        ear = UsdGeom.Cube.Define(stage, f"{root}/ClevisEar_{i}")
        ear.CreateSizeAttr(1.0)
        exf = UsdGeom.Xformable(ear)
        exf.AddTranslateOp().Set(Gf.Vec3d(0.016, y_off, 0.0))
        exf.AddScaleOp().Set(Gf.Vec3f(0.032, 0.016, 0.030))
        UsdShade.MaterialBindingAPI.Apply(ear.GetPrim()).Bind(m_steel)

    piv = UsdGeom.Xform.Define(stage, lever_pivot)
    pxf = UsdGeom.Xformable(piv)
    pxf.AddTranslateOp().Set(Gf.Vec3d(0.022, -0.024, 0.0))
    rot_op = pxf.AddRotateZOp()
    rot_op.Set(-float(open_deg))  # 0 deg = folded flush along band tangent; -105 deg = swung radially OPEN
    handle = UsdGeom.Cube.Define(stage, f"{lever_pivot}/Handle")
    handle.CreateSizeAttr(1.0)
    hxf = UsdGeom.Xformable(handle)
    hxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.085, 0.0))
    hxf.AddScaleOp().Set(Gf.Vec3f(0.024, 0.175, 0.026))
    UsdShade.MaterialBindingAPI.Apply(handle.GetPrim()).Bind(m_orange)

    keeper = UsdGeom.Cube.Define(stage, keeper_path)
    keeper.CreateSizeAttr(1.0)
    kxf = UsdGeom.Xformable(keeper)
    k_op = kxf.AddTranslateOp()
    k_op.Set(Gf.Vec3d(0.022, 0.155, 0.028))
    kxf.AddScaleOp().Set(Gf.Vec3f(0.034, 0.022, 0.032))
    UsdShade.MaterialBindingAPI.Apply(keeper.GetPrim()).Bind(m_steel)
    return {"lever_rot_op": rot_op, "keeper_op": k_op}


def set_vband_lever_state(closure: Optional[Dict[str, object]], lever_deg: float, latched: bool) -> None:
    from pxr import Gf

    if not closure:
        return
    rot = closure.get("lever_rot_op")
    kop = closure.get("keeper_op")
    if rot is not None:
        rot.Set(-float(lever_deg))
    if kop is not None:
        kop.Set(Gf.Vec3d(0.022, 0.155, 0.002 if latched else 0.028))
