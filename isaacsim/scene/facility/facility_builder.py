"""Isaac Sim 5.1.0 Modular USD Builder for Realistic Mid-Scale 36.0m x 20.0m Nuclear Waste Facility.

Pure Isaac Sim builder (zero ROS 2 imports, CPU import-safe with lazy pxr imports):
- Matte Industrial Rendering:
  * Enclosed reinforced-concrete roof and six indoor light sources
  * Sharp 1-ray translucent glass (`roughness=0.08, metallic=0.0`) on Decon Booth & Lead-Glass windows
  * Albedo-only matte UsdPreviewSurface (`roughness 0.84~0.94, metallic 0.0~0.08`) on all opaque walls,
    floors, doors, conveyors, and mockup drums/overpacks (zero specular glare, 66% fewer texture fetches)
- True Hollow Open-Ended 1st-Branch Shielded Bypass Tunnel:
  * Built as a 3-sided hollow U-channel duct (2 side walls + top roof, ZERO blocking end-cap walls!)
  * Open entrance portal at `(3.35, 15.11)` off Mainline, hollow 90-deg L-corner at `(3.35, 3.50)`,
    terminating flush at the Hot Cell West wall (`X=6.90`) around `BypassEntryShutter (7.20, 3.50)`,
    with an open pickup bed inside the Hot Cell (`X=7.50..7.95`) for unobstructed ARM #2 vertical access
- Realistic Vertical Decon Pressure Tanks + Piping Network -> UR10 Spray Arm Nozzle
- Gripperless Decon Booth Conveyor System (`Z=0.65m` Powered Roller Turntable + Pop-up 90-deg Diverter)
- 32-Slot East Storage via USD PointInstancer + 4 Consolidated Block Colliders
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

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
    PALLET_STACK_PITCH_Z,
    spawn_mockup_2x2_pallet,
    spawn_overpack_320l_on_pallet,
)
from facility.overpack_lid_asset import spawn_lid_stand  # noqa: E402


DECON_BEACON_COLORS: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {
    "IDLE": ((0.36, 0.40, 0.45), (0.02, 0.03, 0.04)),
    "WASH": ((0.12, 0.52, 0.96), (0.05, 0.25, 0.55)),
    "AIR_DRY": ((0.96, 0.68, 0.10), (0.50, 0.32, 0.03)),
    "RPM_VERIFY": ((0.12, 0.86, 0.38), (0.05, 0.45, 0.16)),
    "PASS": ((0.12, 0.86, 0.38), (0.05, 0.45, 0.16)),
}

CONVEYOR_SENSOR_COLORS: Dict[str, Tuple[Tuple[float, float, float], Tuple[float, float, float]]] = {
    "CLEAR": ((0.14, 0.80, 0.34), (0.04, 0.36, 0.12)),
    "HOLD": ((0.95, 0.64, 0.10), (0.46, 0.28, 0.03)),
    "OCCUPIED": ((0.90, 0.20, 0.18), (0.45, 0.06, 0.05)),
    "OFF": ((0.24, 0.26, 0.30), (0.01, 0.01, 0.02)),
}


def resolve_facility_textures() -> Dict[str, Dict[str, Path]]:
    """Return local facility wall/floor/steel PBR texture triplets under `isaacsim/scene/usd/textures/`."""
    tex_dir = SCENE_DIR / "usd" / "textures"
    return {
        "concrete_formed": {
            "albedo": tex_dir / "concrete_albedo.jpg",
            "orm": tex_dir / "concrete_orm.jpg",
            "normal": tex_dir / "concrete_normal.jpg",
        },
        "concrete_heavy": {
            "albedo": tex_dir / "casting_albedo.jpg",
            "orm": tex_dir / "casting_orm.jpg",
            "normal": tex_dir / "casting_normal.jpg",
        },
        "floor_epoxy": {
            "albedo": tex_dir / "floor_albedo.jpg",
            "orm": tex_dir / "floor_orm.jpg",
            "normal": tex_dir / "floor_normal.jpg",
        },
        "steel_brushed": {
            "albedo": tex_dir / "stainless_brushed_albedo.jpg",
            "orm": tex_dir / "stainless_brushed_orm.jpg",
            "normal": tex_dir / "stainless_brushed_normal.jpg",
        },
    }


def _preview_mat(
    stage,
    path: str,
    rgb: Tuple[float, float, float],
    metallic: float = 0.0,
    roughness: float = 0.88,
    opacity: float = 1.0,
    emissive: Optional[Tuple[float, float, float]] = None,
):
    """Fast minimal 3-input UsdPreviewSurface (no dual-lobe specularColor overhead)."""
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
    if emissive is not None:
        shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*emissive))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _matte_textured_mat(
    stage,
    path: str,
    tex_triplet: Optional[Dict[str, Path]],
    fallback_rgb: Tuple[float, float, float],
    tint_rgb: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    metallic: float = 0.0,
    roughness: float = 0.90,
):
    """Fast single-texture Albedo-only matte UsdPreviewSurface (no ORM/Normal/specularColor overhead)."""
    albedo_path = tex_triplet.get("albedo") if tex_triplet else None
    if albedo_path is None or not albedo_path.is_file():
        return _preview_mat(stage, path, fallback_rgb, metallic=metallic, roughness=roughness)

    from pxr import Gf, Sdf, UsdShade

    existing = stage.GetPrimAtPath(path)
    if existing and existing.IsValid():
        return UsdShade.Material(existing)

    mat = UsdShade.Material.Define(stage, path)
    pbr = UsdShade.Shader.Define(stage, f"{path}/PBR")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))

    st = UsdShade.Shader.Define(stage, f"{path}/st")
    st.CreateIdAttr("UsdPrimvarReader_float2")
    st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    st_out = st.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    alb = UsdShade.Shader.Define(stage, f"{path}/Albedo")
    alb.CreateIdAttr("UsdUVTexture")
    alb.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(albedo_path.resolve())))
    alb.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    alb.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
    alb.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
    alb.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
    if any(abs(c - 1.0) > 1e-3 for c in tint_rgb):
        alb.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
            Gf.Vec4f(float(tint_rgb[0]), float(tint_rgb[1]), float(tint_rgb[2]), 1.0)
        )
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        alb.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    )

    mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def _predefine_matte_pallet_looks(stage, looks: str) -> None:
    """Pre-create matte Look materials reused by `mockup_pallet_factory.py` (zero shiny glare)."""
    _preview_mat(stage, f"{looks}/MockupWoodPallet", (0.55, 0.38, 0.20), metallic=0.0, roughness=0.90)
    _preview_mat(stage, f"{looks}/PalletRim_A", (0.76, 0.24, 0.18), metallic=0.04, roughness=0.86)
    _preview_mat(stage, f"{looks}/PalletRim_B", (0.82, 0.65, 0.14), metallic=0.04, roughness=0.86)
    _preview_mat(stage, f"{looks}/PalletRim_EMPTY", (0.78, 0.62, 0.14), metallic=0.04, roughness=0.86)
    for gl in ("A", "B", "EMPTY"):
        _preview_mat(stage, f"{looks}/Drum_{gl}", (0.62, 0.66, 0.70), metallic=0.08, roughness=0.84)
    _preview_mat(stage, f"{looks}/DrumSteel", (0.62, 0.66, 0.70), metallic=0.08, roughness=0.84)
    _preview_mat(stage, f"{looks}/QuarantinePallet", (0.26, 0.28, 0.30), metallic=0.06, roughness=0.88)
    _preview_mat(stage, f"{looks}/Overpack320L", (0.16, 0.38, 0.27), metallic=0.06, roughness=0.86)
    _preview_mat(stage, f"{looks}/OverpackHazardBand", (0.86, 0.60, 0.10), metallic=0.02, roughness=0.86)
    _preview_mat(stage, f"{looks}/OverpackLid", (0.24, 0.27, 0.30), metallic=0.08, roughness=0.86)
    _preview_mat(stage, f"{looks}/LidRack", (0.76, 0.56, 0.12), metallic=0.04, roughness=0.86)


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


def _merged_parts_geometry(boxes=(), cyls=(), segments: int = 12):
    """정적 부품(상자 · 원기둥)을 Mesh 하나의 (points, faceVertexCounts, faceVertexIndices) 로 합친다.

    boxes: (중심, 크기) 목록. cyls: (중심, 반지름, 높이, 축 "X"/"Y"/"Z") 목록 (segments 각기둥으로 근사).
    """
    points: List[Tuple[float, float, float]] = []
    counts: List[int] = []
    indices: List[int] = []
    for (cx, cy, cz), (sx, sy, sz) in boxes:
        b = len(points)
        hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
        for dz in (-hz, hz):
            for dx, dy in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)):
                points.append((cx + dx, cy + dy, cz + dz))
        for f in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
            counts.append(4)
            indices.extend(b + v for v in f)
    for (cx, cy, cz), r, h, axis in cyls:
        b = len(points)
        n = int(segments)
        for s in (-h / 2.0, h / 2.0):
            for k in range(n):
                a = 2.0 * math.pi * k / n
                u, v = r * math.cos(a), r * math.sin(a)
                local = {"Z": (u, v, s), "X": (s, u, v), "Y": (v, s, u)}[str(axis).upper()]
                points.append((cx + local[0], cy + local[1], cz + local[2]))
        bottom, top = list(range(b, b + n)), list(range(b + n, b + 2 * n))
        counts += [n, n]
        indices += list(reversed(bottom)) + top
        for k in range(n):
            counts.append(4)
            indices += [bottom[k], bottom[(k + 1) % n], top[(k + 1) % n], top[k]]
    return points, counts, indices


def _add_merged_parts(stage, path: str, mat=None, *, boxes=(), cyls=(), collide: bool = False):
    """[한글] 같은 재질의 정적 부품 여러 개를 Mesh prim 하나로 만든다 (prim 수 절감).

    collide=True 면 삼각형 메시 충돌(approximation none, 정적 물체 전용)을 붙인다.
    """
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    points, counts, indices = _merged_parts_geometry(boxes, cyls)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    if mat is not None:
        UsdShade.MaterialBindingAPI(mesh.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
    return mesh


def _add_guide_collider(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    size: Tuple[float, float, float],
):
    """Invisible (`purpose=guide`) analytic PhysX box collider (0% render cost, O(1) PhysX AABB/OBB)."""
    from pxr import UsdGeom

    cube, t_op = _add_box(stage, path, pos, size, mat=None, collide=True)
    UsdGeom.Imageable(cube.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
    return cube, t_op


def _add_tiled_box(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    size: Tuple[float, float, float],
    mat=None,
    tile_m: float = 2.0,
    collide: bool = True,
    uv_origin: Optional[Tuple[float, float, float]] = None,
):
    """12-triangle right-handed box Mesh with world-aligned tri-planar UVs (`st`) and analytic boundingCube collision."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

    sx, sy, sz = float(size[0]), float(size[1]), float(size[2])
    hx, hy, hz = sx / 2.0, sy / 2.0, sz / 2.0
    ox, oy, oz = uv_origin if uv_origin is not None else pos
    inv_t = 1.0 / max(0.05, float(tile_m))

    verts = [
        (-hx, -hy, -hz),
        (hx, -hy, -hz),
        (hx, hy, -hz),
        (-hx, hy, -hz),
        (-hx, -hy, hz),
        (hx, -hy, hz),
        (hx, hy, hz),
        (-hx, hy, hz),
    ]
    faces_spec = (
        ((1, 2, 6, 5), (1.0, 0.0, 0.0), "+x"),
        ((3, 0, 4, 7), (-1.0, 0.0, 0.0), "-x"),
        ((2, 3, 7, 6), (0.0, 1.0, 0.0), "+y"),
        ((0, 1, 5, 4), (0.0, -1.0, 0.0), "-y"),
        ((4, 5, 6, 7), (0.0, 0.0, 1.0), "+z"),
        ((3, 2, 1, 0), (0.0, 0.0, -1.0), "-z"),
    )

    indices: List[int] = []
    normals: List[Gf.Vec3f] = []
    uvs: List[Gf.Vec2f] = []

    for (i0, i1, i2, i3), nvec, ftag in faces_spec:
        n_gf = Gf.Vec3f(*nvec)
        for tri in ((i0, i1, i2), (i0, i2, i3)):
            for vi in tri:
                vx, vy, vz = verts[vi]
                wx, wy, wz = ox + vx, oy + vy, oz + vz
                if ftag == "+x":
                    u, v = wy * inv_t, wz * inv_t
                elif ftag == "-x":
                    u, v = -wy * inv_t, wz * inv_t
                elif ftag == "+y":
                    u, v = -wx * inv_t, wz * inv_t
                elif ftag == "-y":
                    u, v = wx * inv_t, wz * inv_t
                elif ftag == "+z":
                    u, v = wx * inv_t, wy * inv_t
                else:
                    u, v = -wx * inv_t, wy * inv_t
                indices.append(vi)
                normals.append(n_gf)
                uvs.append(Gf.Vec2f(u, v))

    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in verts]))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * 12))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(indices))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
    mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-hx, -hy, -hz), Gf.Vec3f(hx, hy, hz)]))
    mesh.CreateNormalsAttr(Vt.Vec3fArray(normals))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
        "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
    ).Set(Vt.Vec2fArray(uvs))

    xf = UsdGeom.Xformable(mesh)
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(*pos))

    if mat is not None:
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.boundingCube)
    return mesh, t_op


def _add_cyl(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    radius: float,
    height: float,
    mat=None,
    collide: bool = True,
    axis: str = "Z",
):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.GetRadiusAttr().Set(float(radius))
    cyl.GetHeightAttr().Set(float(height))
    cyl.GetAxisAttr().Set(axis)
    xf = UsdGeom.Xformable(cyl)
    t_op = xf.AddTranslateOp()
    t_op.Set(Gf.Vec3d(*pos))
    if mat is not None:
        UsdShade.MaterialBindingAPI(cyl.GetPrim()).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl, t_op


def _add_dome_cap(
    stage,
    path: str,
    pos: Tuple[float, float, float],
    radius_xy: float,
    dome_h: float,
    mat=None,
):
    """Flattened ellipsoid pressure-vessel dish head (`collide=False`)."""
    from pxr import Gf, UsdGeom, UsdShade

    sph = UsdGeom.Sphere.Define(stage, path)
    sph.GetRadiusAttr().Set(1.0)
    xf = UsdGeom.Xformable(sph)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(float(radius_xy), float(radius_xy), float(dome_h)))
    if mat is not None:
        UsdShade.MaterialBindingAPI(sph.GetPrim()).Bind(mat)
    return sph


def _add_pipe_segment_3d(
    stage,
    path: str,
    p0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    radius: float,
    mat,
) -> None:
    """Connect two 3D points `p0 -> p1` with a non-colliding pipe/hose cylinder (slightly extended to close corners cleanly)."""
    from pxr import Gf, UsdGeom, UsdShade

    dx, dy, dz = p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-4:
        return
    mx, my, mz = (p0[0] + p1[0]) / 2.0, (p0[1] + p1[1]) / 2.0, (p0[2] + p1[2]) / 2.0

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.GetRadiusAttr().Set(float(radius))
    cyl.GetHeightAttr().Set(float(length + radius * 1.2))
    cyl.GetAxisAttr().Set("Z")

    ux, uy, uz = dx / length, dy / length, dz / length
    xf = UsdGeom.Xformable(cyl)
    xf.AddTranslateOp().Set(Gf.Vec3d(mx, my, mz))
    if abs(uz - 1.0) > 1e-5:
        if abs(uz + 1.0) < 1e-5:
            xf.AddRotateXOp().Set(180.0)
        else:
            ax_len = math.hypot(-uy, ux)
            angle_deg = math.degrees(math.acos(max(-1.0, min(1.0, uz))))
            rot_quat = Gf.Rotation(Gf.Vec3d(-uy / ax_len, ux / ax_len, 0.0), angle_deg).GetQuat()
            xf.AddOrientOp().Set(Gf.Quatf(rot_quat))
    if mat is not None:
        UsdShade.MaterialBindingAPI(cyl.GetPrim()).Bind(mat)


def _add_pipe_polyline(
    stage,
    root_path: str,
    points: Sequence[Tuple[float, float, float]],
    radius: float,
    pipe_mat,
) -> None:
    """Lightweight continuous multi-segment 3D pipe/hose (zero extra Sphere elbow prims)."""
    for i in range(len(points) - 1):
        _add_pipe_segment_3d(stage, f"{root_path}_Seg_{i}", points[i], points[i + 1], radius, pipe_mat)


def _build_decon_tanks_and_nozzle_piping(
    stage,
    root_path: str,
    cfg: Dict,
    mats: Dict,
) -> None:
    """Build realistic vertical pressure decon tanks (T1 chemical, T2 rinse) + pump manifold +
    sealed booth-wall bulkhead + UR10 spray robot arm with flexible supply hose connected straight to nozzle.
    """
    from pxr import UsdGeom

    eq_root = f"{root_path}/Equipment/DeconSupplySystem"
    UsdGeom.Xform.Define(stage, eq_root)

    db_cfg = cfg["enclosures"]["decon_booth"]
    tanks_xy = db_cfg["tanks_xy"]
    booth_west_x = float(db_cfg["rect_xy"][0])
    tt_x, tt_y = [float(v) for v in db_cfg["turntable_xy"]]
    ur_x, ur_y, ur_z = [float(v) for v in db_cfg["ur10_base_xyz"]]
    pump_x, pump_y = [float(v) for v in db_cfg.get("pump_skid_xy", [2.85, 7.10])]

    band_mats = (mats["safety_blue"], mats["safety_green"])
    outlet_pts: List[Tuple[float, float, float]] = []

    for idx, txy in enumerate(tanks_xy, start=1):
        tx, ty = float(txy[0]), float(txy[1])
        tpath = f"{eq_root}/DeconTank_{idx}"
        UsdGeom.Xform.Define(stage, tpath)
        r_tank = 0.56
        z_bot = 0.44
        cyl_h = 1.36
        z_top = z_bot + cyl_h

        _add_guide_collider(stage, f"{tpath}/Collider", (tx, ty, 1.05), (1.24, 1.24, 2.10))
        _add_box(stage, f"{tpath}/SkidPlate", (tx, ty, 0.03), (1.24, 1.24, 0.06), mats["steel_carbon"], collide=False)
        for li, (ox, oy) in enumerate(((-0.38, -0.38), (0.38, -0.38), (-0.38, 0.38), (0.38, 0.38))):
            _add_cyl(stage, f"{tpath}/Leg_{li}", (tx + ox, ty + oy, 0.25), 0.055, 0.44, mats["steel_carbon"], collide=False)
        _add_cyl(stage, f"{tpath}/SaddleRing", (tx, ty, z_bot), r_tank + 0.025, 0.07, mats["steel_carbon"], collide=False)

        _add_cyl(stage, f"{tpath}/VesselShell", (tx, ty, z_bot + cyl_h / 2.0), r_tank, cyl_h, mats["steel_stainless"], collide=False)
        _add_dome_cap(stage, f"{tpath}/BottomDome", (tx, ty, z_bot), r_tank, 0.16, mats["steel_stainless"])
        _add_dome_cap(stage, f"{tpath}/TopDome", (tx, ty, z_top), r_tank, 0.20, mats["steel_stainless"])

        bmat = band_mats[(idx - 1) % len(band_mats)]
        _add_cyl(stage, f"{tpath}/IdBand", (tx, ty, z_bot + cyl_h * 0.58), r_tank + 0.008, 0.18, bmat, collide=False)
        _add_cyl(stage, f"{tpath}/ManholeFlange", (tx, ty, z_top + 0.24), 0.22, 0.12, mats["steel_carbon"], collide=False)
        _add_cyl(stage, f"{tpath}/SightGlass", (tx + r_tank + 0.04, ty - 0.18, (z_bot + z_top) / 2.0), 0.024, cyl_h - 0.38, bmat, collide=False)

        out_pt = (tx + r_tank + 0.12, ty, 0.34)
        _add_pipe_segment_3d(stage, f"{tpath}/BottomDischarge", (tx, ty, z_bot - 0.08), out_pt, 0.042, mats["steel_stainless"])
        _add_box(stage, f"{tpath}/ValveBody", (tx + r_tank + 0.04, ty, 0.34), (0.12, 0.12, 0.12), mats["safety_red"], collide=False)
        outlet_pts.append(out_pt)

    # Booster Pump & Mixing Manifold Skid
    _add_box(stage, f"{eq_root}/PumpSkidBase", (pump_x, pump_y, 0.06), (0.86, 1.05, 0.12), mats["steel_carbon"], collide=False)
    _add_cyl(stage, f"{eq_root}/BoosterPumpMotor", (pump_x, pump_y, 0.28), 0.16, 0.46, mats["safety_blue"], collide=False, axis="X")
    _add_box(stage, f"{eq_root}/MixingManifold", (pump_x + 0.18, pump_y, 0.34), (0.22, 0.56, 0.22), mats["steel_stainless"], collide=False)

    for idx, opt in enumerate(outlet_pts, start=1):
        target_y = pump_y + (0.18 if idx == 1 else -0.18)
        _add_pipe_polyline(
            stage,
            f"{eq_root}/TankFeedPipe_{idx}",
            [opt, (pump_x - 0.12, opt[1], 0.34), (pump_x - 0.12, target_y, 0.34), (pump_x + 0.08, target_y, 0.34)],
            radius=0.036,
            pipe_mat=mats["steel_stainless"],
        )

    bulkhead_outside = (booth_west_x - 0.08, ur_y, 0.50)
    bulkhead_inside = (booth_west_x + 0.08, ur_y, 0.50)
    _add_cyl(stage, f"{eq_root}/WallBulkheadFlange", (booth_west_x, ur_y, 0.50), 0.13, 0.20, mats["steel_carbon"], collide=False, axis="X")
    _add_pipe_polyline(
        stage,
        f"{eq_root}/HighPressureSupplyPipe",
        [(pump_x + 0.28, pump_y, 0.38), (pump_x + 0.48, pump_y, 0.50), (pump_x + 0.48, ur_y, 0.50), bulkhead_outside],
        radius=0.034,
        pipe_mat=mats["steel_stainless"],
    )

    arm_root = f"{eq_root}/UR10_SprayArm"
    UsdGeom.Xform.Define(stage, arm_root)
    _add_cyl(stage, f"{arm_root}/Pedestal", (ur_x, ur_y, ur_z / 2.0), 0.18, ur_z, mats["steel_carbon"], collide=True)
    _add_cyl(stage, f"{arm_root}/RotaryFluidManifold", (ur_x, ur_y, ur_z + 0.06), 0.21, 0.12, mats["steel_stainless"], collide=False)

    _add_pipe_polyline(
        stage,
        f"{eq_root}/BoothInternalFeedPipe",
        [bulkhead_inside, (ur_x - 0.18, ur_y, 0.50), (ur_x - 0.18, ur_y, ur_z + 0.06)],
        radius=0.030,
        pipe_mat=mats["steel_stainless"],
    )

    shoulder_pt = (ur_x, ur_y, ur_z + 0.22)
    elbow_pt = (ur_x + 0.12, ur_y, ur_z + 0.84)
    wrist_pt = (ur_x + 0.44, ur_y, ur_z + 0.78)
    nozzle_rear = (ur_x + 0.50, ur_y, ur_z + 0.74)
    nozzle_tip = (tt_x - 0.26, tt_y, 1.06)

    _add_pipe_segment_3d(stage, f"{arm_root}/UpperArm", shoulder_pt, elbow_pt, 0.065, mats["steel_stainless"])
    _add_pipe_segment_3d(stage, f"{arm_root}/ForeArm", elbow_pt, wrist_pt, 0.052, mats["steel_stainless"])
    for jname, jpt in (("ShoulderJoint", shoulder_pt), ("ElbowJoint", elbow_pt), ("WristJoint", wrist_pt)):
        _add_cyl(stage, f"{arm_root}/{jname}", jpt, 0.082, 0.15, mats["safety_blue"], collide=False, axis="Y")

    _add_pipe_segment_3d(stage, f"{arm_root}/SprayLance", nozzle_rear, nozzle_tip, 0.026, mats["steel_carbon"])
    _add_pipe_segment_3d(
        stage,
        f"{arm_root}/NozzleTip",
        nozzle_tip,
        (nozzle_tip[0] + 0.07, nozzle_tip[1], nozzle_tip[2] - 0.02),
        0.040,
        mats["scanner_yellow"],
    )

    _add_pipe_polyline(
        stage,
        f"{arm_root}/FlexibleNozzleHose",
        [
            (ur_x, ur_y + 0.14, ur_z + 0.08),
            (elbow_pt[0] + 0.04, ur_y + 0.13, elbow_pt[2] + 0.05),
            (wrist_pt[0], ur_y + 0.08, wrist_pt[2] + 0.03),
            nozzle_rear,
        ],
        radius=0.019,
        pipe_mat=mats["rubber_dark"],
    )


def _add_floor_marking_square(
    stage,
    root_path: str,
    name: str,
    center_xy: Tuple[float, float],
    size_xy: Tuple[float, float],
    fill_mat,
    border_mat,
    z_top: float = 0.006,
) -> None:
    """2-prim floor bay stencil (outer border slab + slightly raised inner pad = identical 4-sided border at 60% fewer prims!)."""
    cx, cy = float(center_xy[0]), float(center_xy[1])
    sx, sy = float(size_xy[0]), float(size_xy[1])
    bw = 0.065
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_Border", (cx, cy, z_top - 0.0015), (sx + 2 * bw, sy + 2 * bw, 0.003), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_Pad", (cx, cy, z_top + 0.0005), (sx, sy, 0.003), fill_mat, collide=False)


def _add_aisle_guide_stripes(
    stage,
    root_path: str,
    lane_name: str,
    x0: float,
    x1: float,
    y_center: float,
    lane_width: float,
    stripe_mat,
) -> None:
    """2 continuous painted industrial AGV lane boundary lines per storage aisle (`collide=False`, 2 prims total)."""
    half_w = lane_width / 2.0
    cx = (x0 + x1) / 2.0
    lx = max(0.5, x1 - x0)
    _add_box(stage, f"{root_path}/FloorMarkings/{lane_name}_LineN", (cx, y_center + half_w, 0.005), (lx, 0.055, 0.003), stripe_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{lane_name}_LineS", (cx, y_center - half_w, 0.005), (lx, 0.055, 0.003), stripe_mat, collide=False)


def _add_safety_bollards(stage, path: str, xys, yellow_mat, dark_mat, height: float = 0.92) -> None:
    """[한글] 볼라드 여러 개: 기둥 Mesh 하나(노랑) + 캡 Mesh 하나(검정)."""
    xys = [(float(x), float(y)) for x, y in xys]
    _add_merged_parts(stage, f"{path}_Post", yellow_mat, cyls=[((x, y, height / 2.0), 0.075, height, "Z") for x, y in xys])
    _add_merged_parts(stage, f"{path}_Cap", dark_mat, cyls=[((x, y, height - 0.08), 0.080, 0.18, "Z") for x, y in xys])


def _add_lead_glass_bezel(
    stage,
    frame_root: str,
    wb,
    wall_thick: float,
    frame_mat,
) -> None:
    depth = wall_thick + 0.06
    bezel_t = 0.08
    if wb.sx >= wb.sy:
        _add_box(stage, f"{frame_root}_Sill", (wb.cx, wb.cy, wb.cz - wb.sz / 2.0), (wb.sx + 0.16, depth, bezel_t), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_Header", (wb.cx, wb.cy, wb.cz + wb.sz / 2.0), (wb.sx + 0.16, depth, bezel_t), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_JambW", (wb.cx - wb.sx / 2.0 - bezel_t / 2.0, wb.cy, wb.cz), (bezel_t, depth, wb.sz), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_JambE", (wb.cx + wb.sx / 2.0 + bezel_t / 2.0, wb.cy, wb.cz), (bezel_t, depth, wb.sz), frame_mat, collide=False)
    else:
        _add_box(stage, f"{frame_root}_Sill", (wb.cx, wb.cy, wb.cz - wb.sz / 2.0), (depth, wb.sy + 0.16, bezel_t), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_Header", (wb.cx, wb.cy, wb.cz + wb.sz / 2.0), (depth, wb.sy + 0.16, bezel_t), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_JambS", (wb.cx, wb.cy - wb.sy / 2.0 - bezel_t / 2.0, wb.cz), (depth, bezel_t, wb.sz), frame_mat, collide=False)
        _add_box(stage, f"{frame_root}_JambN", (wb.cx, wb.cy + wb.sy / 2.0 + bezel_t / 2.0, wb.cz), (depth, bezel_t, wb.sz), frame_mat, collide=False)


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
    """Build a zero-FPS-overhead 3-Stage Decon Station (floor grating + air-knife + RPM + status beacon)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    base = f"{root_path}/DeconStations/{station_name}"
    UsdGeom.Xform.Define(stage, base)
    cx, cy = float(center_xy[0]), float(center_xy[1])
    sx, sy = float(size_xy[0]), float(size_xy[1])

    _add_box(stage, f"{base}/SumpPan", (cx, cy, 0.006), (sx * 0.88, sy * 0.88, 0.005), mats["rubber_dark"], collide=False)
    for idx, frac in enumerate((-0.28, 0.0, 0.28)):
        if axis == "y":
            gpos = (cx, cy + frac * sy, 0.010)
            gsize = (sx * 0.82, 0.16, 0.008)
        else:
            gpos = (cx + frac * sx, cy, 0.010)
            gsize = (0.16, sy * 0.82, 0.008)
        _add_box(stage, f"{base}/WashGrate_{idx}", gpos, gsize, mats["steel_stainless"], collide=False)

    if axis == "y":
        ak_offsets = ((cx - sx / 2 + 0.14, cy), (cx + sx / 2 - 0.14, cy))
        rpm_offsets = ((cx - sx / 2 + 0.16, cy + sy / 2 - 0.24), (cx + sx / 2 - 0.16, cy + sy / 2 - 0.24))
    else:
        ak_offsets = ((cx, cy - sy / 2 + 0.14), (cx, cy + sy / 2 - 0.14))
        rpm_offsets = ((cx - sx / 2 + 0.24, cy - sy / 2 + 0.16), (cx - sx / 2 + 0.24, cy + sy / 2 - 0.16))

    for idx, (ax_x, ax_y) in enumerate(ak_offsets):
        _add_cyl(stage, f"{base}/AirKnifeManifold_{idx}", (ax_x, ax_y, 0.68), 0.055, 1.30, mats["steel_stainless"], collide=False)
    for idx, (rx, ry) in enumerate(rpm_offsets):
        _add_box(stage, f"{base}/RPMVerifyBody_{idx}", (rx, ry, 0.88), (0.18, 0.18, 1.66), mats["steel_stainless"], collide=False)
        _add_box(stage, f"{base}/RPMVerifyCap_{idx}", (rx, ry, 1.75), (0.20, 0.20, 0.10), mats["scanner_yellow"], collide=False)

    bmat_path = f"{looks_path}/DeconBeacon_{station_name}"
    bmat = UsdShade.Material.Define(stage, bmat_path)
    bshader = UsdShade.Shader.Define(stage, f"{bmat_path}/Shader")
    bshader.CreateIdAttr("UsdPreviewSurface")
    idle_diff, idle_em = DECON_BEACON_COLORS["IDLE"]
    bshader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_diff))
    bshader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_em))
    bshader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.75)
    bmat.CreateSurfaceOutput().ConnectToSource(bshader.ConnectableAPI(), "surface")

    _add_cyl(stage, f"{base}/StatusBeacon", (cx, cy, beacon_z), 0.16, 0.22, bmat, collide=False)
    return bshader


def _build_instanced_storage_bays(stage, root_path: str, cfg: Dict) -> Dict[str, int]:
    """Render storage mockups at the configured slots via USD PointInstancer
    plus invisible (`purpose=guide`) per-slot block colliders so patrol robots can traverse aisles.
    """
    from pxr import Gf, Sdf, UsdGeom, Vt

    sm_root = f"{root_path}/StorageMockups"
    UsdGeom.Xform.Define(stage, sm_root)

    clean_inst_path = f"{sm_root}/CleanPalletInstancer"
    clean_inst = UsdGeom.PointInstancer.Define(stage, clean_inst_path)
    UsdGeom.Scope.Define(stage, f"{clean_inst_path}/Prototypes")
    proto_a = f"{clean_inst_path}/Prototypes/Proto_GradeA"
    proto_b = f"{clean_inst_path}/Prototypes/Proto_GradeB"
    spawn_mockup_2x2_pallet(stage, proto_a, (0.0, 0.0, 0.0), grade_label="A", num_drums=4, collide=False, use_storage_asset=True)
    spawn_mockup_2x2_pallet(stage, proto_b, (0.0, 0.0, 0.0), grade_label="B", num_drums=4, collide=False, use_storage_asset=True)
    clean_inst.GetPrototypesRel().SetTargets([Sdf.Path(proto_a), Sdf.Path(proto_b)])

    clean_indices: List[int] = []
    clean_positions = []
    for proto_idx, zid in enumerate(("A", "B")):
        zspec = cfg["storage_zones"].get(zid, {})
        slot_tiers = zspec.get("slot_tiers") or ()
        for slot_idx, sxy in enumerate(zspec.get("slots_xy", [])):
            tiers = max(1, int(slot_tiers[slot_idx])) if slot_idx < len(slot_tiers) else 1
            for tier in range(1, tiers + 1):
                clean_indices.append(proto_idx)
                clean_positions.append(Gf.Vec3f(float(sxy[0]), float(sxy[1]), 0.01 + (tier - 1) * PALLET_STACK_PITCH_Z))
    clean_inst.GetProtoIndicesAttr().Set(Vt.IntArray(clean_indices))
    clean_inst.GetPositionsAttr().Set(Vt.Vec3fArray(clean_positions))

    quar_inst_path = f"{sm_root}/QuarantineOverpackInstancer"
    quar_inst = UsdGeom.PointInstancer.Define(stage, quar_inst_path)
    UsdGeom.Scope.Define(stage, f"{quar_inst_path}/Prototypes")
    proto_q = f"{quar_inst_path}/Prototypes/Proto_Overpack320L"
    spawn_overpack_320l_on_pallet(stage, proto_q, (0.0, 0.0, 0.0), lid_sealed=True, collide=False, use_storage_asset=True)
    quar_inst.GetPrototypesRel().SetTargets([Sdf.Path(proto_q)])

    quar_indices: List[int] = []
    quar_positions = []
    for zid in ("Q1", "Q2"):
        for sxy in cfg["storage_zones"].get(zid, {}).get("slots_xy", []):
            quar_indices.append(0)
            quar_positions.append(Gf.Vec3f(float(sxy[0]), float(sxy[1]), 0.01))
    quar_inst.GetProtoIndicesAttr().Set(Vt.IntArray(quar_indices))
    quar_inst.GetPositionsAttr().Set(Vt.Vec3fArray(quar_positions))

    col_root = f"{sm_root}/BlockColliders"
    UsdGeom.Scope.Define(stage, col_root)
    collider_count = 0
    for zid, zspec in cfg["storage_zones"].items():
        slots = zspec.get("slots_xy", [])
        if not slots:
            continue
        half_pad = 0.65 if zid in ("A", "B") else 0.55
        slot_tiers = zspec.get("slot_tiers") or ()
        for slot_idx, sxy in enumerate(slots):
            tiers = max(1, int(slot_tiers[slot_idx])) if (zid in ("A", "B") and slot_idx < len(slot_tiers)) else 1
            box_h = (1.05 + (tiers - 1) * PALLET_STACK_PITCH_Z) if zid in ("A", "B") else 1.16
            _add_guide_collider(
                stage,
                f"{col_root}/Collider_{zid}_{slot_idx}",
                (float(sxy[0]), float(sxy[1]), box_h / 2.0),
                (2.0 * half_pad, 2.0 * half_pad, box_h),
            )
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



def _build_arm1_safety_fence(stage, root_path: str, cfg: Dict, mats: Dict) -> int:
    """[한글] ARM #1 안전 펜스 (cells.kuka_1_sorter.safety_fence): 기둥 + 철망 패널(충돌), 열린 곳은 비우고
    라이트 커튼 자리에는 투광 · 수광 기둥(충돌 없음)을 세운다. 만든 패널 수를 돌려준다."""
    fence = (cfg.get("cells", {}).get("kuka_1_sorter", {}) or {}).get("safety_fence")
    if not fence:
        return 0
    from pxr import UsdGeom

    x0, y0, x1, y1 = (float(v) for v in fence["rect_xy"])
    h = float(fence.get("height_m", 2.0))
    spacing = float(fence.get("post_spacing_m", 2.0))
    root = f"{root_path}/SafetyFence/ARM1"
    UsdGeom.Xform.Define(stage, f"{root_path}/SafetyFence")
    UsdGeom.Xform.Define(stage, root)
    sides = {  # 변 이름 -> (고정 좌표 축, 고정 값, 따라가는 범위)
        "south": ("y", y0, x0, x1), "north": ("y", y1, x0, x1),
        "west": ("x", x0, y0, y1), "east": ("x", x1, y0, y1),
    }
    openings: Dict[str, List[Tuple[float, float, str, str]]] = {k: [] for k in sides}
    for o in fence.get("openings") or []:
        openings[str(o["side"])].append((float(o["from"]), float(o["to"]), str(o.get("kind", "open")),
                                         str(o.get("name") or f"{o['side']}_{len(openings[str(o['side'])])}")))
    muting = fence.get("muting") or {}
    sensor_offsets = [float(v) for v in muting.get("sensor_offsets_m", (0.30, 0.60))]
    curtain_beam_z = [float(v) for v in fence.get("curtain_beam_z_m", (0.30, 0.60, 0.90, 1.20, 1.50, 1.80))]
    # 철망 패널: 반투명 (카메라 · 관찰자가 로봇을 볼 수 있게)
    panel_mat = _preview_mat(stage, f"{root}/Looks/FenceMesh", (0.78, 0.80, 0.82), metallic=0.5, roughness=0.45, opacity=0.30)
    post_mat = mats["safety_amber"]
    laser_red = _preview_mat(stage, f"{root}/Looks/LaserRed", (1.0, 0.05, 0.05), emissive=(1.0, 0.05, 0.05))
    laser_amber = _preview_mat(stage, f"{root}/Looks/LaserAmber", (1.0, 0.55, 0.05), emissive=(1.0, 0.55, 0.05))
    t, gap_z = 0.03, float(fence.get("bottom_gap_m", 0.10))    # 패널 두께, 바닥 틈 (<= 0.18 m: 기어 들어오기 방지)
    n = 0
    posts, curtains, sensors, brackets = [], [], [], []
    wall_sides = {str(v) for v in fence.get("wall_sides") or ()}   # 벽이 방호 울을 대신하는 변 (펜스 없음)
    for side, (axis, fixed, lo, hi) in sides.items():
        if side in wall_sides:
            continue
        cuts = sorted(openings[side])
        spans, start = [], lo
        for a, b, _, _ in cuts:
            if a > start:
                spans.append((start, a))
            start = max(start, b)
        if start < hi:
            spans.append((start, hi))
        for a, b in spans:
            k = max(1, int(math.ceil((b - a) / spacing - 1e-6)))
            step = (b - a) / k
            for i in range(k + 1):
                u = a + i * step
                pos = (u, fixed) if axis == "y" else (fixed, u)
                posts.append(((pos[0], pos[1], h / 2.0), (0.06, 0.06, h)))
            mid, length = (a + b) / 2.0, b - a
            pos = (mid, fixed) if axis == "y" else (fixed, mid)
            size = (length, t, h - gap_z) if axis == "y" else (t, length, h - gap_z)
            _add_box(stage, f"{root}/{side.title()}_Panel_{n}", (pos[0], pos[1], gap_z + (h - gap_z) / 2.0), size, panel_mat, collide=True)
            n += 1
        for j, (a, b, kind, oname) in enumerate(cuts):
            if kind == "door":
                # [한글] 점검용 문 (닫힌 상태): 문짝 + 양쪽 기둥 + ISO 14119 인터록 스위치 (잠금 포함). 바깥쪽으로 열림
                mid, length = (a + b) / 2.0, b - a
                pos = (mid, fixed) if axis == "y" else (fixed, mid)
                size = (length - 0.04, t, h - gap_z) if axis == "y" else (t, length - 0.04, h - gap_z)
                _add_box(stage, f"{root}/{side.title()}_Door{j}", (pos[0], pos[1], gap_z + (h - gap_z) / 2.0), size, panel_mat, collide=True)
                for u in (a, b):
                    p2 = (u, fixed) if axis == "y" else (fixed, u)
                    posts.append(((p2[0], p2[1], h / 2.0), (0.06, 0.06, h)))
                out = 0.06 if side in ("east", "north") else -0.06              # 스위치는 바깥쪽 면
                sw = (b - 0.08, fixed + out) if axis == "y" else (fixed + out, b - 0.08)
                _add_box(stage, f"{root}/{side.title()}_Door{j}_Interlock", (sw[0], sw[1], 1.10), (0.08, 0.08, 0.16),
                         mats["safety_red"], collide=False)
                continue
            if kind != "light_curtain":
                continue
            out = 1.0 if side in ("north", "east") else -1.0
            lamp_boxes = []
            for tag, u in (("Emitter", a), ("Receiver", b)):
                pos = (u, fixed) if axis == "y" else (fixed, u)
                curtains.append(((pos[0], pos[1], 0.95), (0.08, 0.08, 1.90)))
                lamp_boxes.append(((pos[0], pos[1], 1.98), (0.10, 0.10, 0.12)))  # 뮤팅 표시등 (기둥 위)
                # 뮤팅 센서 머리: 커튼 선 바깥 S1 · S2, 안쪽 S3 · S4 (높이 0.5 m, 지게차 차체 높이).
                # 커튼 기둥에서 앞뒤로 뻗은 가로 브래킷(각관 40 mm)에 붙입니다 (공중에 떠 있지 않게)
                for off in (-sensor_offsets[1], -sensor_offsets[0], sensor_offsets[0], sensor_offsets[1]):
                    v = fixed + out * off
                    sp = (u, v) if axis == "y" else (v, u)
                    sensors.append(((sp[0], sp[1], 0.50), (0.06, 0.06, 0.10)))
                reach = sensor_offsets[1] + 0.03
                arm = (u, fixed) if axis == "y" else (fixed, u)
                size = (0.04, 2.0 * reach, 0.04) if axis == "y" else (2.0 * reach, 0.04, 0.04)
                brackets.append(((arm[0], arm[1], 0.43), size))                   # 센서 머리 바로 아래
            # [한글] 레이저 시각화 (반입 라인의 드럼 감지 빔과 같은 가는 선, 충돌 없음 = 센서에 잡히지 않음)
            #   커튼: 투광 -> 수광 기둥 사이 가로 빔 (curtain_beam_z_m 높이마다), 빨강
            #   뮤팅 센서: S1 ~ S4 높이 0.5 m 에서 출입구를 가로지르는 빔, 주황
            length, mid = b - a, (a + b) / 2.0
            ray = lambda c, z: (((mid, c, z), (length, 0.006, 0.006)) if axis == "y"        # noqa: E731
                                else ((c, mid, z), (0.006, length, 0.006)))
            _add_merged_parts(stage, f"{root}/CurtainRays_{oname}", laser_red,
                              boxes=[ray(fixed, z) for z in curtain_beam_z])
            _add_merged_parts(stage, f"{root}/MutingRays_{oname}", laser_amber,
                              boxes=[ray(fixed + out * off, 0.50) for off in
                                     (-sensor_offsets[1], -sensor_offsets[0], sensor_offsets[0], sensor_offsets[1])])
            # 출입구마다 따로 둬서 뮤팅 중에만 켭니다 (forklift_cell 이 보이기를 바꿈)
            lamp = _add_merged_parts(stage, f"{root}/MutingLamp_{oname}", mats["safety_amber"], boxes=lamp_boxes)
            UsdGeom.Imageable(lamp.GetPrim()).CreateVisibilityAttr().Set("invisible")
    # [한글] 기둥 전부 = 보이는 Mesh 하나 (충돌 없음) + 기둥마다 보이지 않는 상자 충돌체. 합친 Mesh 에 충돌을 붙이면
    # 지게차 격자 (forklift_nav.stage_map.collider_boxes: 충돌체마다 AABB 하나) 가 펜스 사각형 전체를 막아
    # Load A/B 로 들어가지 못함 (2026-12-16 실행: "목적지 자세에서 차체 둘레 여유 0.00 m"). 라이트 커튼 기둥 = Mesh 하나 (충돌 없음)
    _add_merged_parts(stage, f"{root}/Posts", post_mat, boxes=posts)
    UsdGeom.Xform.Define(stage, f"{root}/PostColliders")
    for i, (pos, size) in enumerate(posts):
        _add_guide_collider(stage, f"{root}/PostColliders/Post_{i:02d}", pos, size)
    if curtains:
        _add_merged_parts(stage, f"{root}/LightCurtains", mats["safety_red"], boxes=curtains)
        _add_merged_parts(stage, f"{root}/MutingSensors", mats["rubber_dark"], boxes=sensors)
        _add_merged_parts(stage, f"{root}/MutingSensorBrackets", post_mat, boxes=brackets)
    # [한글] 지게차 충돌 방지 볼라드 (펜스 앞): 노란 기둥 Mesh 하나 (보이기만) + 볼라드마다 상자 충돌체 (기둥과 같은 까닭:
    # 합친 Mesh 의 AABB 는 두 볼라드 사이 남쪽 출입구 앞을 통째로 막음)
    bollards = [(float(x), float(y)) for x, y in fence.get("bollards_xy") or ()]
    if bollards:
        _add_merged_parts(stage, f"{root}/Bollards", mats["scanner_yellow"],
                          cyls=[((x, y, 0.60), 0.10, 1.20, "Z") for x, y in bollards])
        UsdGeom.Xform.Define(stage, f"{root}/BollardColliders")
        for i, (x, y) in enumerate(bollards):
            _add_guide_collider(stage, f"{root}/BollardColliders/Bollard_{i}", (x, y, 0.60), (0.20, 0.20, 1.20))
    return n


def build_facility_scene(
    stage,
    cfg: Optional[Dict] = None,
    root_path: str = "/World/Facility",
    include_teammate_robots: bool = True,
    include_storage_mockups: bool = True,
    add_lighting: bool = True,
    show_roof: bool = True,
    spawn_forklift_placeholder: bool = True,
    fast_dev: bool = False,
    include_decor: bool = True,
) -> Dict[str, object]:
    """Build the enclosed 36.0m x 20.0m Nuclear Waste Facility USD scene on `stage`."""
    from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade

    if cfg is None:
        cfg = load_facility_config()
    # Revision 7-1: validate_facility_layout treats Load B-buffer_b forklift gap as advisory.
    metrics = validate_facility_layout(cfg)
    assets_dir = SCENE_DIR / "assets"
    tex_sets = {} if fast_dev else resolve_facility_textures()

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        ps.CreateGravityMagnitudeAttr().Set(9.81)

    UsdGeom.Xform.Define(stage, root_path)
    looks = f"{root_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)

    _predefine_matte_pallet_looks(stage, looks)

    # Opaque materials: matte (roughness 0.84~0.95, metallic 0.0~0.08).
    # Semi-transparent glass ONLY: low roughness (0.08, metallic 0.0) for fast 1-ray straight-through transmission!
    mats = {
        "concrete_formed": _matte_textured_mat(
            stage, f"{looks}/ConcreteFormed", tex_sets.get("concrete_formed", {}), (0.58, 0.60, 0.62), tint_rgb=(0.94, 0.95, 0.96), metallic=0.0, roughness=0.94
        ),
        "concrete_heavy": _matte_textured_mat(
            stage, f"{looks}/ConcreteHeavy", tex_sets.get("concrete_heavy", {}), (0.42, 0.45, 0.48), tint_rgb=(0.78, 0.81, 0.84), metallic=0.0, roughness=0.95
        ),
        "floor_clean": _matte_textured_mat(
            stage, f"{looks}/FloorClean", tex_sets.get("floor_epoxy", {}), (0.34, 0.37, 0.40), tint_rgb=(0.88, 0.91, 0.94), metallic=0.0, roughness=0.92
        ),
        "floor_isolation": _matte_textured_mat(
            stage, f"{looks}/FloorIsolation", tex_sets.get("floor_epoxy", {}), (0.36, 0.25, 0.24), tint_rgb=(0.86, 0.66, 0.64), metallic=0.0, roughness=0.92
        ),
        "steel_stainless": _matte_textured_mat(
            stage, f"{looks}/SteelStainless", tex_sets.get("steel_brushed", {}), (0.68, 0.71, 0.74), tint_rgb=(0.88, 0.90, 0.93), metallic=0.08, roughness=0.85
        ),
        "steel_carbon": _matte_textured_mat(
            stage, f"{looks}/SteelCarbon", tex_sets.get("steel_brushed", {}), (0.24, 0.27, 0.30), tint_rgb=(0.34, 0.37, 0.41), metallic=0.06, roughness=0.88
        ),
        "steel_shield_duct": _matte_textured_mat(
            stage, f"{looks}/SteelShieldDuct", tex_sets.get("steel_brushed", {}), (0.30, 0.26, 0.27), tint_rgb=(0.42, 0.37, 0.38), metallic=0.06, roughness=0.88
        ),
        "decon_blackbox": _preview_mat(stage, f"{looks}/DeconBlackBox", (0.14, 0.16, 0.19), metallic=0.05, roughness=0.92),
        "lead_glass": _preview_mat(stage, f"{looks}/LeadGlass", (0.82, 0.70, 0.20), metallic=0.0, roughness=0.08, opacity=0.42),
        "glass_booth": _preview_mat(stage, f"{looks}/GlassBooth", (0.56, 0.72, 0.80), metallic=0.0, roughness=0.08, opacity=0.30),
        "rubber_dark": _preview_mat(stage, f"{looks}/RubberDark", (0.13, 0.14, 0.16), metallic=0.0, roughness=0.95),
        "plinth_dark": _preview_mat(stage, f"{looks}/PlinthDark", (0.19, 0.21, 0.24), metallic=0.02, roughness=0.90),
        "stencil_load": _preview_mat(stage, f"{looks}/StencilLoad", (0.18, 0.28, 0.38), metallic=0.0, roughness=0.92),
        "stencil_buffer": _preview_mat(stage, f"{looks}/StencilBuffer", (0.16, 0.31, 0.30), metallic=0.0, roughness=0.92),
        "stencil_empty": _preview_mat(stage, f"{looks}/StencilEmpty", (0.34, 0.28, 0.16), metallic=0.0, roughness=0.92),
        "safety_green": _preview_mat(stage, f"{looks}/SafetyGreen", (0.15, 0.52, 0.27), metallic=0.0, roughness=0.88),
        "safety_amber": _preview_mat(stage, f"{looks}/SafetyAmber", (0.84, 0.56, 0.10), metallic=0.0, roughness=0.88),
        "safety_blue": _preview_mat(stage, f"{looks}/SafetyBlue", (0.15, 0.42, 0.68), metallic=0.0, roughness=0.88),
        "safety_red": _preview_mat(stage, f"{looks}/SafetyRed", (0.70, 0.17, 0.17), metallic=0.0, roughness=0.88),
        "scanner_yellow": _preview_mat(stage, f"{looks}/ScannerYellow", (0.86, 0.63, 0.10), metallic=0.0, roughness=0.86),
        "ceiling_paint": _preview_mat(stage, f"{looks}/CeilingPaint", (0.72, 0.74, 0.75), metallic=0.0, roughness=0.94),
        "light_diffuser": _preview_mat(
            stage, f"{looks}/LightDiffuser", (0.91, 0.93, 0.90), metallic=0.0, roughness=0.85, emissive=(0.95, 0.97, 1.0)
        ),
    }

    # 1. Matte Epoxy Concrete Floors
    b = cfg["facility"]["bounds_m"]
    fx0, fx1 = float(b["x_min"]) - 2.2, float(b["x_max"]) + 1.0
    fy0, fy1 = float(b["y_min"]) - 2.2, float(b["y_max"]) + 1.2
    _add_tiled_box(
        stage,
        f"{root_path}/FloorBase",
        ((fx0 + fx1) / 2.0, (fy0 + fy1) / 2.0, -0.048),
        (fx1 - fx0, fy1 - fy0, 0.10),
        mats["floor_clean"],
        tile_m=2.4,
        collide=False,
    )

    cx_w = float(cfg["facility"]["central_wall_x_m"])
    cy_d = float(cfg["facility"]["storage_divider_y_m"])
    t_outer = float(cfg["facility"]["shielding_wall_thickness_m"])
    t_central = float(cfg["facility"].get("central_wall_thickness_m", t_outer))
    t_div = float(cfg["facility"].get("storage_divider_thickness_m", t_outer))
    iso_x0 = cx_w + t_central / 2.0
    iso_x1 = float(b["x_max"]) - t_outer
    iso_y0 = float(b["y_min"]) + t_outer
    iso_y1 = cy_d - t_div / 2.0
    _add_tiled_box(
        stage,
        f"{root_path}/FloorOverlay_Isolation",
        ((iso_x0 + iso_x1) / 2.0, (iso_y0 + iso_y1) / 2.0, 0.004),
        (iso_x1 - iso_x0, iso_y1 - iso_y0, 0.005),
        mats["floor_isolation"],
        tile_m=2.4,
        collide=False,
    )

    UsdGeom.Xform.Define(stage, f"{root_path}/FloorMarkings")
    pz = cfg["pallet_zones"]
    psize = tuple(float(v) for v in pz["pallet_size_m"])
    _add_floor_marking_square(stage, root_path, "LoadA_7oclock", tuple(pz["load_a"]["center_xy"]), psize, mats["stencil_load"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "LoadB_5oclock", tuple(pz["load_b"]["center_xy"]), psize, mats["stencil_load"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "BufferB_South", tuple(pz["buffer_b"]["center_xy"]), psize, mats["stencil_buffer"], mats["scanner_yellow"])

    cl_lane = cfg["lanes"]["clean_lane"]
    ql_lane = cfg["lanes"]["quarantine_lane"]
    _add_aisle_guide_stripes(stage, root_path, "CleanAisle", iso_x0 + 0.6, float(cl_lane["x_range_m"][1]) - 1.2, float(cl_lane["y_center_m"]), float(cl_lane["width_m"]), mats["safety_green"])
    _add_aisle_guide_stripes(stage, root_path, "QuarAisle", iso_x0 + 0.6, float(ql_lane["x_range_m"][1]) - 1.2, float(ql_lane["y_center_m"]), float(ql_lane["width_m"]), mats["safety_amber"])

    hs = cfg["robots"]["patrol_carter"]["home_safe_xy"]
    qs = cfg["robots"]["patrol_carter"]["q_safe_xy"]
    _add_floor_marking_square(stage, root_path, "ZonePad_HOME_SAFE", (hs[0], hs[1]), (1.45, 1.45), mats["stencil_buffer"], mats["safety_green"])
    _add_floor_marking_square(stage, root_path, "ZonePad_Q_SAFE", (qs[0], qs[1]), (1.45, 1.45), mats["stencil_empty"], mats["safety_amber"])
    qd_spec = cfg["gates"]["quarantine_auto_door"]
    qd_decon_xy = qd_spec.get("decon_checkpoint_xy", qd_spec["center_xy"])
    _add_floor_marking_square(stage, root_path, "ZonePad_WheelDecon", (qd_decon_xy[0], qd_decon_xy[1]), (2.15, 2.55), mats["stencil_buffer"], mats["safety_green"])
    for zid, zspec in cfg.get("storage_zones", {}).items():
        markers = zspec.get("floor_slot_markers_xy") or ()
        is_clean = zid in ("A", "B")
        msize = psize if is_clean else (1.14, 1.14)
        fill_m = mats["stencil_load"] if is_clean else mats["stencil_empty"]
        border_m = mats["safety_green"] if is_clean else mats["safety_amber"]
        for m_idx, mxy in enumerate(markers):
            _add_floor_marking_square(stage, root_path, f"StorageSlot_{zid}_{m_idx}", tuple(mxy), msize, fill_m, border_m)

    # 2. Matte Concrete Shielding Walls + Plinths + Lead-Glass Bezels + Roof HEPA Plenums
    UsdGeom.Xform.Define(stage, f"{root_path}/Walls")
    UsdGeom.Xform.Define(stage, f"{root_path}/WallDetails")
    hc_t = float(cfg["enclosures"]["overpack_hot_cell"].get("wall_thickness_m", cfg["facility"].get("hotcell_wall_thickness_m", 0.60)))

    for wb in compute_facility_walls(cfg):
        wmat = mats.get(wb.material, mats["concrete_formed"])
        if wb.material in ("glass_booth", "lead_glass"):
            _add_box(stage, f"{root_path}/Walls/{wb.name}", (wb.cx, wb.cy, wb.cz), (wb.sx, wb.sy, wb.sz), wmat, collide=wb.collide)
            if wb.material == "lead_glass":
                _add_lead_glass_bezel(stage, f"{root_path}/WallDetails/{wb.name}_Bezel", wb, hc_t, mats["steel_carbon"])
        else:
            tile = 1.8 if wb.material == "concrete_heavy" else (1.2 if "steel" in wb.material else 2.2)
            _add_tiled_box(
                stage,
                f"{root_path}/Walls/{wb.name}",
                (wb.cx, wb.cy, wb.cz),
                (wb.sx, wb.sy, wb.sz),
                wmat,
                tile_m=tile,
                collide=wb.collide,
            )
            if "concrete" in wb.material and (wb.cz - wb.sz / 2.0) <= 0.05:
                # Overhang plinth ONLY perpendicular to wall run so adjacent & butt-joined wall plinths never Z-fight!
                is_y_wall = wb.name.startswith(
                    ("WestWall", "EastWall", "CentralWall", "HotCell_West", "HotCell_East")
                )
                along_x = not is_y_wall
                psx = wb.sx if along_x else (wb.sx + 0.03)
                psy = (wb.sy + 0.03) if along_x else max(0.05, wb.sy - 0.03)
                _add_box(
                    stage,
                    f"{root_path}/WallDetails/{wb.name}_Plinth",
                    (wb.cx, wb.cy, 0.08),
                    (psx, psy, 0.16),
                    mats["plinth_dark"],
                    collide=False,
                )

    db_rect = [float(v) for v in cfg["enclosures"]["decon_booth"]["rect_xy"]]
    db_h = float(cfg["enclosures"]["decon_booth"]["height_m"])
    hc_rect = [float(v) for v in cfg["enclosures"]["overpack_hot_cell"]["rect_xy"]]
    hc_h = float(cfg["enclosures"]["overpack_hot_cell"]["height_m"])
    hc_half = hc_t / 2.0
    is_decon_blackbox = str(cfg["enclosures"]["decon_booth"].get("mode", "black_box")).lower() == "black_box"
    if is_decon_blackbox:
        # Opaque Black-Box Decon Module roof flush against Hot Cell West outer concrete face (zero overlap!)
        db_x0 = db_rect[0] - 0.10
        db_x1 = min(db_rect[2], hc_rect[0] - hc_half)
        _add_tiled_box(
            stage,
            f"{root_path}/WallDetails/DeconBlackBox_Roof",
            ((db_x0 + db_x1) / 2.0, (db_rect[1] + db_rect[3]) / 2.0, db_h + 0.06),
            (db_x1 - db_x0, db_rect[3] - db_rect[1] + 0.20, 0.12),
            mats["decon_blackbox"],
            tile_m=1.6,
            collide=False,
        )
        _add_box(
            stage,
            f"{root_path}/WallDetails/DeconBlackBox_Trim",
            ((db_x0 + db_x1) / 2.0, db_rect[3] + 0.11, db_h - 0.20),
            (db_x1 - db_x0 - 0.04, 0.04, 0.16),
            mats["safety_blue"],
            collide=False,
        )
    elif include_decor and not fast_dev:
        for idx, (px, py) in enumerate(((db_rect[0], db_rect[1]), (db_rect[2], db_rect[1]), (db_rect[0], db_rect[3]), (db_rect[2], db_rect[3]))):
            _add_box(stage, f"{root_path}/WallDetails/DeconBooth_Col_{idx}", (px, py, db_h / 2.0), (0.18, 0.18, db_h), mats["steel_carbon"], collide=False)
        _add_box(stage, f"{root_path}/WallDetails/DeconBooth_TopFrameW", (db_rect[0], (db_rect[1] + db_rect[3]) / 2.0, db_h + 0.05), (0.20, db_rect[3] - db_rect[1] + 0.20, 0.10), mats["steel_carbon"], collide=False)
        _add_box(stage, f"{root_path}/WallDetails/DeconBooth_TopFrameS", ((db_rect[0] + db_rect[2]) / 2.0, db_rect[1], db_h + 0.05), (db_rect[2] - db_rect[0] + 0.20, 0.20, 0.10), mats["steel_carbon"], collide=False)
        _add_tiled_box(stage, f"{root_path}/WallDetails/DeconBooth_HEPA", (4.70, 5.45, db_h + 0.28), (1.10, 0.95, 0.52), mats["steel_stainless"], tile_m=1.0, collide=False)
        _add_cyl(stage, f"{root_path}/WallDetails/DeconBooth_ExhaustStack", (4.70, 5.45, db_h + 0.85), 0.18, 0.65, mats["steel_carbon"], collide=False)

    # Precision architectural corner guards & continuous top coping caps on all 4 Overpack Hot Cell vertices
    hc_x0_out, hc_x1_out = hc_rect[0] - hc_half, hc_rect[2] + hc_half
    hc_y0_out, hc_y1_out = hc_rect[1] - hc_half, hc_rect[3] + hc_half
    hc_y0_in, hc_y1_in = hc_rect[1] + hc_half, hc_rect[3] - hc_half
    cop_h = 0.06
    _add_box(stage, f"{root_path}/WallDetails/HotCell_Coping_North", ((hc_x0_out + hc_x1_out) / 2.0, hc_rect[3], hc_h + cop_h / 2.0), (hc_x1_out - hc_x0_out + 0.04, hc_t + 0.04, cop_h), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/WallDetails/HotCell_Coping_South", ((hc_x0_out + hc_x1_out) / 2.0, hc_rect[1], hc_h + cop_h / 2.0), (hc_x1_out - hc_x0_out + 0.04, hc_t + 0.04, cop_h), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/WallDetails/HotCell_Coping_West", (hc_rect[0], (hc_y0_in + hc_y1_in) / 2.0, hc_h + cop_h / 2.0), (hc_t + 0.04, hc_y1_in - hc_y0_in - 0.04, cop_h), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/WallDetails/HotCell_Coping_East", (hc_rect[2], (hc_y0_in + hc_y1_in) / 2.0, hc_h + cop_h / 2.0), (hc_t + 0.04, hc_y1_in - hc_y0_in - 0.04, cop_h), mats["steel_carbon"], collide=False)
    for cname, (cx_c, cy_c) in (
        ("SW", (hc_x0_out, hc_y0_out)),
        ("SE", (hc_x1_out, hc_y0_out)),
        ("NW", (hc_x0_out, hc_y1_out)),
        ("NE", (hc_x1_out, hc_y1_out)),
    ):
        _add_box(
            stage,
            f"{root_path}/WallDetails/HotCell_CornerPilaster_{cname}",
            (cx_c + (0.04 if "W" in cname else -0.04), cy_c + (0.04 if "S" in cname else -0.04), hc_h / 2.0),
            (0.12, 0.12, hc_h),
            mats["steel_carbon"],
            collide=False,
        )

    if include_decor and not fast_dev:
        _add_tiled_box(stage, f"{root_path}/WallDetails/HotCell_HEPA", (hc_rect[0] + 1.15, hc_rect[1] + 1.05, hc_h + 0.38), (1.45, 1.15, 0.66), mats["steel_stainless"], tile_m=1.0, collide=False)
        _add_cyl(stage, f"{root_path}/WallDetails/HotCell_ExhaustStack", (hc_rect[0] + 1.15, hc_rect[1] + 1.05, hc_h + 1.04), 0.22, 0.70, mats["steel_carbon"], collide=False)

    # 3. External Shielded Supply Tunnels (background visual only -> collide=False saves PhysX load)
    UsdGeom.Xform.Define(stage, f"{root_path}/Tunnels")

    def _build_tunnel(name: str, rect_xy, height: float):
        x0, y0, x1, y1 = [float(v) for v in rect_xy]
        t = 0.16
        _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_Roof", ((x0 + x1) / 2, (y0 + y1) / 2, height), (x1 - x0, y1 - y0, t), mats["steel_carbon"], tile_m=1.2, collide=False)
        if (x1 - x0) > (y1 - y0):
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideN", ((x0 + x1) / 2, y1, height / 2), (x1 - x0, t, height), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideS", ((x0 + x1) / 2, y0, height / 2), (x1 - x0, t, height), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_box(stage, f"{root_path}/Tunnels/{name}_PortalTrim", (x1 - 0.04, (y0 + y1) / 2, height + 0.10), (0.18, (y1 - y0) + 0.24, 0.12), mats["scanner_yellow"], collide=False)
        else:
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideW", (x0, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideE", (x1, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_box(stage, f"{root_path}/Tunnels/{name}_PortalTrim", ((x0 + x1) / 2, y1 - 0.04, height + 0.10), ((x1 - x0) + 0.24, 0.18, 0.12), mats["scanner_yellow"], collide=False)

    _build_tunnel("IntakeTunnel", cfg["conveyors"]["intake_mainline"]["tunnel_rect_xy"], 1.80)
    _build_tunnel("SouthOverpackSupply", cfg["pallet_lanes"]["south_overpack_lane"]["tunnel_rect_xy"], 1.80)

    # 4. Matte Bead-Blasted Industrial Safety Auto-Doors, Portal Frames, Bollards & Shutters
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
            stripe_mat = mats["safety_blue"]
        elif "quarantine" in gate_id or "hotcell" in gate_id or "fail" in gate_id or "bypass" in gate_id:
            stripe_mat = mats["safety_red"]
        else:
            stripe_mat = mats["safety_amber"]

        UsdGeom.Xform.Define(stage, prim_path)
        if axis == "y":
            half_w = w / 2.0
            leaf_len = half_w - 0.04
            frame_depth = max(thick + 0.12, t_central + 0.06 if "auto_door" in gate_id else hc_t + 0.06)

            # [한글] 문틀 좌 · 우 · 상인방 = Mesh 하나 (정적 장식, prim 절감)
            _add_merged_parts(stage, f"{prim_path}/Frame", mats["steel_carbon"], boxes=(
                ((gx, gy + half_w + 0.07, h / 2.0), (frame_depth, 0.14, h + 0.14)),
                ((gx, gy - half_w - 0.07, h / 2.0), (frame_depth, 0.14, h + 0.14)),
                ((gx, gy, h + 0.11), (frame_depth + 0.04, w + 0.34, 0.22)),
            ))

            ln_xf = UsdGeom.Xform.Define(stage, f"{prim_path}/LeafNorth")
            op_n = UsdGeom.Xformable(ln_xf).AddTranslateOp()
            op_n.Set(Gf.Vec3d(gx, gy + half_w / 2.0, h / 2.0))
            _add_tiled_box(stage, f"{prim_path}/LeafNorth/Panel", (0.0, 0.0, 0.0), (thick, leaf_len, h), mats["steel_stainless"], tile_m=1.2, collide=True, uv_origin=(0.0, 0.0, 0.0))
            _add_box(stage, f"{prim_path}/LeafNorth/HazardBand", (0.0, 0.0, -0.15), (thick + 0.014, leaf_len - 0.06, 0.22), stripe_mat, collide=False)
            _add_box(stage, f"{prim_path}/LeafNorth/RubberSeal", (0.0, -leaf_len / 2.0 + 0.02, 0.0), (thick + 0.01, 0.04, h - 0.02), mats["rubber_dark"], collide=False)

            ls_xf = UsdGeom.Xform.Define(stage, f"{prim_path}/LeafSouth")
            op_s = UsdGeom.Xformable(ls_xf).AddTranslateOp()
            op_s.Set(Gf.Vec3d(gx, gy - half_w / 2.0, h / 2.0))
            _add_tiled_box(stage, f"{prim_path}/LeafSouth/Panel", (0.0, 0.0, 0.0), (thick, leaf_len, h), mats["steel_stainless"], tile_m=1.2, collide=True, uv_origin=(0.0, 0.0, 0.0))
            _add_box(stage, f"{prim_path}/LeafSouth/HazardBand", (0.0, 0.0, -0.15), (thick + 0.014, leaf_len - 0.06, 0.22), stripe_mat, collide=False)
            _add_box(stage, f"{prim_path}/LeafSouth/RubberSeal", (0.0, leaf_len / 2.0 - 0.02, 0.0), (thick + 0.01, 0.04, h - 0.02), mats["rubber_dark"], collide=False)

            door_ops[gate_id] = {"mode": "bipart_y", "center": (gx, gy, h / 2.0), "half_w": half_w, "op_pos": op_n, "op_neg": op_s, "spec": g}

            if "auto_door" in gate_id and include_decor and not fast_dev:
                bol_off_x = t_central / 2.0 + 0.42
                bol_off_y = half_w + 0.36
                bollard_xy = ((gx - bol_off_x, gy + bol_off_y), (gx - bol_off_x, gy - bol_off_y), (gx + bol_off_x, gy + bol_off_y), (gx + bol_off_x, gy - bol_off_y))
                _add_safety_bollards(stage, f"{prim_path}/Bollards", bollard_xy, mats["scanner_yellow"], mats["rubber_dark"])

            if g.get("rpm_monitor_enabled"):
                rpm_off = max(0.62, t_central / 2.0 + 0.22)
                rpm_y = (gy + half_w + 0.22, gy - half_w - 0.22)
                _add_merged_parts(stage, f"{prim_path}/RPM_Body", mats["steel_stainless"],
                                  boxes=[((gx - rpm_off, ry, 1.32), (0.28, 0.24, 2.54)) for ry in rpm_y])
                _add_merged_parts(stage, f"{prim_path}/RPM_Cap", mats["scanner_yellow"],
                                  boxes=[((gx - rpm_off, ry, 2.65), (0.30, 0.26, 0.12)) for ry in rpm_y])
        elif axis == "x":
            _, op_s = _add_tiled_box(stage, f"{prim_path}/Leaf", (gx, gy, h / 2.0), (w - 0.04, thick, h), mats["steel_stainless"], tile_m=1.2, collide=True, uv_origin=(0.0, 0.0, 0.0))
            door_ops[gate_id] = {"mode": "slide_x", "center": (gx, gy, h / 2.0), "width": w, "op": op_s, "spec": g}
        else:
            z_base = float(g.get("z_base_m", 0.65))
            is_x_spanning = gate_id in ("decon_intake_shutter", "decon_pass_shutter", "patrol_airlock_north", "patrol_airlock_south")
            sx_sh, sy_sh = (w - 0.04, thick) if is_x_spanning else (thick, w - 0.04)
            is_floor_door = z_base <= 0.05

            if is_x_spanning:
                frame_boxes = (
                    ((gx - w / 2.0 - 0.05, gy, z_base + h / 2.0), (0.10, thick + 0.08, h + 0.12)),
                    ((gx + w / 2.0 + 0.05, gy, z_base + h / 2.0), (0.10, thick + 0.08, h + 0.12)),
                    ((gx, gy, z_base + h + 0.14), (w + 0.24, thick + 0.18, 0.24)),
                )
            else:
                frame_boxes = (
                    ((gx, gy - w / 2.0 - 0.05, z_base + h / 2.0), (thick + 0.08, 0.10, h + 0.12)),
                    ((gx, gy + w / 2.0 + 0.05, z_base + h / 2.0), (thick + 0.08, 0.10, h + 0.12)),
                    ((gx, gy, z_base + h + 0.14), (thick + 0.18, w + 0.24, 0.24)),
                )
            # [한글] 셔터 가이드 레일 2개 + 롤 후드 = Mesh 하나
            _add_merged_parts(stage, f"{prim_path}/Frame", mats["steel_carbon"], boxes=frame_boxes)

            sh_xf = UsdGeom.Xform.Define(stage, f"{prim_path}/ShutterLeaf")
            op_z = UsdGeom.Xformable(sh_xf).AddTranslateOp()
            op_z.Set(Gf.Vec3d(gx, gy, z_base + h / 2.0))
            leaf_mat = mats["steel_stainless"] if is_floor_door else mats["steel_carbon"]
            _add_tiled_box(stage, f"{prim_path}/ShutterLeaf/Panel", (0.0, 0.0, 0.0), (sx_sh, sy_sh, h), leaf_mat, tile_m=1.0, collide=is_floor_door, uv_origin=(0.0, 0.0, 0.0))
            band_sx = sx_sh + (0.012 if not is_x_spanning else -0.04)
            band_sy = sy_sh + (0.012 if is_x_spanning else -0.04)
            _add_box(stage, f"{prim_path}/ShutterLeaf/HazardBand", (0.0, 0.0, -h * 0.12), (band_sx, band_sy, 0.16), stripe_mat, collide=False)
            _add_box(stage, f"{prim_path}/ShutterLeaf/BottomSeal", (0.0, 0.0, -h / 2.0 + 0.03), (sx_sh + 0.008, sy_sh + 0.008, 0.06), mats["scanner_yellow"], collide=False)

            door_ops[gate_id] = {"mode": "rise_z", "center": (gx, gy, z_base + h / 2.0), "height": h, "op": op_z, "spec": g}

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

    # 5. Seamless 90-Degree Orthogonal Conveyors, Open-Ended Hollow Bypass Tunnel & Gripperless Decon Loop
    UsdGeom.Xform.Define(stage, f"{root_path}/Conveyors")
    cz = float(cfg["conveyors"]["surface_z_m"])
    bw = float(cfg["conveyors"]["belt_width_m"])
    bed_h = 0.14
    bed_z = cz - 0.02 - bed_h / 2.0
    rail_z = cz + 0.045
    hood_h = 1.20
    hood_t = 0.07
    hood_half = bw / 2.0 + 0.08  # Inner tunnel half-width = bw/2 + 0.045 -> clear of side rails!

    def _conv_seg(
        name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
        accent_mat,
        enclosed: bool = False,
        portal_at_start: bool = False,
        south_rail_gaps_x: Sequence[float] = (),
    ):
        cx_s, cy_s = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        along_x = abs(x1 - x0) >= abs(y1 - y0)
        sx_s, sy_s = (abs(x1 - x0), bw) if along_x else (bw, abs(y1 - y0))
        seg_len = sx_s if along_x else sy_s
        if seg_len < 0.05:
            return

        # Background conveyor decks are kinematic visual structures -> zero PhysX colliders for maximum FPS!
        _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Bed", (cx_s, cy_s, bed_z), (sx_s, sy_s, bed_h), mats["steel_carbon"], tile_m=1.2, collide=False)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Belt", (cx_s, cy_s, cz - 0.005), (sx_s - 0.04, sy_s - 0.04, 0.03), mats["rubber_dark"], collide=False)

        if along_x:
            x_lo, x_hi = min(x0, x1), max(x0, x1)
            _add_box(stage, f"{root_path}/Conveyors/{name}_RailN", (cx_s, cy_s + (bw / 2.0 - 0.025), rail_z), (sx_s, 0.045, 0.07), mats["steel_stainless"], collide=False)
            _add_box(stage, f"{root_path}/Conveyors/{name}_TrimN", (cx_s, cy_s + (bw / 2.0 + 0.006), bed_z), (sx_s, 0.014, 0.05), accent_mat, collide=False)
            if not south_rail_gaps_x:
                _add_box(stage, f"{root_path}/Conveyors/{name}_RailS", (cx_s, cy_s - (bw / 2.0 - 0.025), rail_z), (sx_s, 0.045, 0.07), mats["steel_stainless"], collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_TrimS", (cx_s, cy_s - (bw / 2.0 + 0.006), bed_z), (sx_s, 0.014, 0.05), accent_mat, collide=False)
            else:
                cur_x = x_lo
                seg_idx = 0
                for gx_gap in sorted(south_rail_gaps_x):
                    g0, g1 = gx_gap - bw / 2.0, gx_gap + bw / 2.0
                    if g0 > cur_x + 0.05:
                        rc, rl = (cur_x + g0) / 2.0, g0 - cur_x
                        _add_box(stage, f"{root_path}/Conveyors/{name}_RailS_{seg_idx}", (rc, cy_s - (bw / 2.0 - 0.025), rail_z), (rl, 0.045, 0.07), mats["steel_stainless"], collide=False)
                        _add_box(stage, f"{root_path}/Conveyors/{name}_TrimS_{seg_idx}", (rc, cy_s - (bw / 2.0 + 0.006), bed_z), (rl, 0.014, 0.05), accent_mat, collide=False)
                        seg_idx += 1
                    cur_x = max(cur_x, g1)
                if x_hi > cur_x + 0.05:
                    rc, rl = (cur_x + x_hi) / 2.0, x_hi - cur_x
                    _add_box(stage, f"{root_path}/Conveyors/{name}_RailS_{seg_idx}", (rc, cy_s - (bw / 2.0 - 0.025), rail_z), (rl, 0.045, 0.07), mats["steel_stainless"], collide=False)
                    _add_box(stage, f"{root_path}/Conveyors/{name}_TrimS_{seg_idx}", (rc, cy_s - (bw / 2.0 + 0.006), bed_z), (rl, 0.014, 0.05), accent_mat, collide=False)
        else:
            for sgn, rtag in ((1.0, "E"), (-1.0, "W")):
                _add_box(stage, f"{root_path}/Conveyors/{name}_Rail{rtag}", (cx_s + sgn * (bw / 2.0 - 0.025), cy_s, rail_z), (0.045, sy_s, 0.07), mats["steel_stainless"], collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Trim{rtag}", (cx_s + sgn * (bw / 2.0 + 0.006), cy_s, bed_z), (0.014, sy_s, 0.05), accent_mat, collide=False)

        # Clean spaced support stanchions every ~3.2m (`collide=False`)
        leg_h = max(0.15, cz - 0.02 - bed_h)
        n_legs = max(2, int(round(seg_len / 3.2)) + 1)
        leg_boxes = []
        for li in range(n_legs):
            frac = 0.12 + 0.76 * (li / max(1, n_legs - 1))
            if along_x:
                lx = (cx_s - sx_s / 2.0) + frac * sx_s
                leg_boxes += [((lx, cy_s + sgn * (bw / 2.0 - 0.08), leg_h / 2.0), (0.08, 0.08, leg_h)) for sgn in (1.0, -1.0)]
            else:
                ly = (cy_s - sy_s / 2.0) + frac * sy_s
                leg_boxes += [((cx_s + sgn * (bw / 2.0 - 0.08), ly, leg_h / 2.0), (0.08, 0.08, leg_h)) for sgn in (1.0, -1.0)]
        # [한글] 한 구간의 다리 전부 = Mesh 하나
        _add_merged_parts(stage, f"{root_path}/Conveyors/{name}_Legs", mats["steel_carbon"], boxes=leg_boxes)

        # HOLLOW 3-Sided Open-Ended U-Channel Shielded Tunnel (2 side walls + 1 roof, ZERO end-cap walls!)
        if enclosed:
            wall_zc = cz + hood_h / 2.0
            roof_zc = cz + hood_h + hood_t / 2.0
            if along_x:
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldSideN", (cx_s, cy_s + hood_half, wall_zc), (sx_s, hood_t, hood_h), mats["steel_shield_duct"], tile_m=1.6, collide=False)
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldSideS", (cx_s, cy_s - hood_half, wall_zc), (sx_s, hood_t, hood_h), mats["steel_shield_duct"], tile_m=1.6, collide=False)
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldHood", (cx_s, cy_s, roof_zc), (sx_s, 2 * hood_half + hood_t, hood_t), mats["steel_shield_duct"], tile_m=1.6, collide=False)
            else:
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldSideW", (cx_s - hood_half, cy_s, wall_zc), (hood_t, sy_s, hood_h), mats["steel_shield_duct"], tile_m=1.6, collide=False)
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldSideE", (cx_s + hood_half, cy_s, wall_zc), (hood_t, sy_s, hood_h), mats["steel_shield_duct"], tile_m=1.6, collide=False)
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldHood", (cx_s, cy_s, roof_zc), (2 * hood_half + hood_t, sy_s, hood_t), mats["steel_shield_duct"], tile_m=1.6, collide=False)
                if portal_at_start:
                    # Open hollow entrance portal header bar at (cx_s, max(y0,y1)) — clearly marks open tunnel mouth!
                    py_mouth = max(y0, y1)
                    _add_box(stage, f"{root_path}/Conveyors/{name}_PortalHeader", (cx_s, py_mouth - 0.04, roof_zc + 0.05), (2 * hood_half + 0.16, 0.12, 0.10), mats["safety_red"], collide=False)

    def _conv_corner_90(
        name: str,
        cx_c: float,
        cy_c: float,
        open_dirs: Tuple[str, ...],
        accent_mat,
        enclosed: bool = False,
        popup_transfer: bool = False,
    ) -> None:
        """Seamless `bw x bw` 90-degree corner conveyor module with HOLLOW open-interior L-tunnel when `enclosed=True`."""
        _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Bed", (cx_c, cy_c, bed_z), (bw, bw, bed_h), mats["steel_carbon"], tile_m=1.0, collide=False)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Belt", (cx_c, cy_c, cz - 0.005), (bw - 0.04, bw - 0.04, 0.03), mats["rubber_dark"], collide=False)

        if popup_transfer:
            for ri, off in enumerate((-0.20, 0.0, 0.20)):
                _add_cyl(stage, f"{root_path}/Conveyors/{name}_PopupRoller_{ri}", (cx_c, cy_c + off, cz + 0.004), 0.026, bw - 0.14, mats["steel_stainless"], collide=False, axis="X")
                _add_box(stage, f"{root_path}/Conveyors/{name}_PopupChain_{ri}", (cx_c + off, cy_c, cz + 0.008), (0.034, bw - 0.14, 0.016), mats["scanner_yellow"], collide=False)

        for side, (rx, ry, rsx, rsy) in (
            ("N", (cx_c, cy_c + bw / 2.0 - 0.025, bw, 0.045)),
            ("S", (cx_c, cy_c - bw / 2.0 + 0.025, bw, 0.045)),
            ("E", (cx_c + bw / 2.0 - 0.025, cy_c, 0.045, bw)),
            ("W", (cx_c - bw / 2.0 + 0.025, cy_c, 0.045, bw)),
        ):
            if side not in open_dirs:
                _add_box(stage, f"{root_path}/Conveyors/{name}_OuterRail{side}", (rx, ry, rail_z), (rsx, rsy, 0.07), mats["steel_stainless"], collide=False)
                tx = cx_c + (bw / 2.0 + 0.006 if side == "E" else (-bw / 2.0 - 0.006 if side == "W" else 0.0))
                ty = cy_c + (bw / 2.0 + 0.006 if side == "N" else (-bw / 2.0 - 0.006 if side == "S" else 0.0))
                tsx, tsy = (bw, 0.014) if side in ("N", "S") else (0.014, bw)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Trim{side}", (tx, ty, bed_z), (tsx, tsy, 0.05), accent_mat, collide=False)

        leg_h = max(0.15, cz - 0.02 - bed_h)
        _add_box(stage, f"{root_path}/Conveyors/{name}_CenterCol", (cx_c, cy_c, leg_h / 2.0), (0.22, 0.22, leg_h), mats["steel_carbon"], collide=False)

        if enclosed:
            # Hollow L-corner tunnel: ONLY close the outer walls (`side not in open_dirs`) + top roof slab!
            # Inner passage (`N` and `E`) remains 100% open!
            wall_zc = cz + hood_h / 2.0
            roof_zc = cz + hood_h + hood_t / 2.0
            full_span = bw / 2.0 + hood_half + hood_t / 2.0
            shift_c = (bw / 2.0 - hood_half - hood_t / 2.0) / 2.0
            if "W" not in open_dirs:
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldOuterW", (cx_c - hood_half, cy_c + shift_c, wall_zc), (hood_t, full_span, hood_h), mats["steel_shield_duct"], tile_m=1.4, collide=False)
            if "S" not in open_dirs:
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldOuterS", (cx_c + shift_c, cy_c - hood_half, wall_zc), (full_span, hood_t, hood_h), mats["steel_shield_duct"], tile_m=1.4, collide=False)
            # Small inner-corner junction post where `Bypass_South_ShieldSideE` meets `Bypass_East_ShieldSideN`
            if "N" in open_dirs and "E" in open_dirs:
                ip_span = hood_half - bw / 2.0 + hood_t / 2.0
                if ip_span > 0.01:
                    _add_box(stage, f"{root_path}/Conveyors/{name}_ShieldInnerPost", (cx_c + (bw / 2.0 + hood_half) / 2.0, cy_c + (bw / 2.0 + hood_half) / 2.0, wall_zc), (ip_span, ip_span, hood_h), mats["steel_shield_duct"], collide=False)
            _add_tiled_box(
                stage,
                f"{root_path}/Conveyors/{name}_ShieldHood",
                (cx_c + shift_c, cy_c + shift_c, roof_zc),
                (full_span, full_span, hood_t),
                mats["steel_shield_duct"],
                tile_m=1.4,
                collide=False,
            )

    def _build_powered_roller_turntable(name: str, cx_t: float, cy_t: float) -> None:
        """Conveyor-height (`Z=0.65m`) Powered Roller Turntable inside Decon Booth for 360-deg gripperless spray wash."""
        tpath = f"{root_path}/Conveyors/{name}"
        UsdGeom.Xform.Define(stage, tpath)
        r_tbl = 0.56
        _add_guide_collider(stage, f"{tpath}/Collider", (cx_t, cy_t, cz / 2.0), (r_tbl * 2.0, r_tbl * 2.0, cz))
        _add_cyl(stage, f"{tpath}/DrainSumpBasin", (cx_t, cy_t, 0.04), r_tbl + 0.10, 0.08, mats["steel_carbon"], collide=False)
        _add_cyl(stage, f"{tpath}/RotaryDriveColumn", (cx_t, cy_t, (cz - 0.12) / 2.0), 0.30, cz - 0.12, mats["steel_carbon"], collide=False)
        _add_cyl(stage, f"{tpath}/TurntableDeck", (cx_t, cy_t, cz - 0.06), r_tbl, 0.08, mats["steel_stainless"], collide=False)
        for ri, off in enumerate((-0.30, -0.10, 0.10, 0.30)):
            chord = 2.0 * math.sqrt(max(0.04, (r_tbl - 0.06) ** 2 - off * off))
            _add_cyl(stage, f"{tpath}/PoweredRoller_{ri}", (cx_t, cy_t + off, cz - 0.018), 0.026, chord, mats["steel_stainless"], collide=False, axis="X")

    im = cfg["conveyors"]["intake_mainline"]
    spawn_x = float(im["spawn_xy"][0])
    mainline_y = float(im["scanner_xy"][1])
    pickup_x = float(im["clean_pickup_xy"][0])

    by_wps = cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"]
    by_x0, by_y1, by_x2 = float(by_wps[0][0]), float(by_wps[1][1]), float(by_wps[-1][0])
    di_x = float(cfg["gates"]["decon_intake_shutter"]["center_xy"][0])
    dp_x = float(cfg["gates"]["decon_pass_shutter"]["center_xy"][0])
    df_y = float(cfg["gates"]["decon_fail_shutter"]["center_xy"][1])
    df_end_x = float(cfg["conveyors"]["decon_fail_direct_branch"]["waypoints_xy"][-1][0])
    tt_x, tt_y = [float(v) for v in cfg["enclosures"]["decon_booth"]["turntable_xy"]]

    # Mainline stops its side rails 0.70m before pickup_x so ARM #1 has a 100% obstacle-free open pickup pocket!
    _conv_seg(
        "Mainline_Intake",
        spawn_x - 0.20,
        mainline_y,
        pickup_x - 0.45,
        mainline_y,
        mats["safety_green"],
        south_rail_gaps_x=(by_x0, di_x, dp_x),
    )
    _add_tiled_box(
        stage,
        f"{root_path}/Conveyors/Mainline_PickupPocket_Bed",
        (pickup_x - 0.02, mainline_y, bed_z),
        (0.86, bw, bed_h),
        mats["steel_carbon"],
        tile_m=1.0,
        collide=False,
    )
    _add_box(
        stage,
        f"{root_path}/Conveyors/Mainline_PickupPocket_Pad",
        (pickup_x - 0.02, mainline_y, cz - 0.005),
        (0.82, bw - 0.06, 0.03),
        mats["rubber_dark"],
        collide=False,
    )

    sx_sc, sy_sc = [float(v) for v in im["scanner_xy"]]
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostN", (sx_sc, sy_sc + 0.64, 1.12), (0.34, 0.16, 2.24), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_PostS", (sx_sc, sy_sc - 0.64, 1.12), (0.34, 0.16, 2.24), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_Top", (sx_sc, sy_sc, 2.18), (0.42, 1.48, 0.22), mats["steel_stainless"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_HazardTrim", (sx_sc, sy_sc, 2.31), (0.44, 1.50, 0.06), mats["scanner_yellow"], collide=False)

    # [Branch 1] High-Dose / Damaged Repackaging Bypass:
    #   - Open hollow entrance mouth at `(by_x0, mainline_south_edge)`
    #   - Hollow L-corner at `(by_x0, by_y1)`
    #   - Hollow East tunnel stops flush against Hot Cell West outer wall (`hc_west_outer`),
    #     and an OPEN pickup bed continues through `BypassEntryShutter (7.20, 3.50)` into the Hot Cell `(by_x2)`!
    mainline_south_edge = mainline_y - bw / 2.0
    hc_west_outer = float(hc_rect[0]) - hc_t / 2.0
    _conv_seg("Bypass_South", by_x0, mainline_south_edge, by_x0, by_y1 + bw / 2.0, mats["safety_red"], enclosed=True, portal_at_start=True)
    _conv_corner_90("Bypass_Corner_L", by_x0, by_y1, open_dirs=("N", "E"), accent_mat=mats["safety_red"], enclosed=True)
    _conv_seg("Bypass_East", by_x0 + bw / 2.0, by_y1, hc_west_outer, by_y1, mats["safety_red"], enclosed=True)
    _conv_seg("Bypass_HotCellInfeed", hc_west_outer, by_y1, by_x2 + 0.15, by_y1, mats["safety_red"], enclosed=False)

    # [Branch 2] Decon Conveyor Loop (powered OFF & locked out when `conveyors.decon_enabled: false`)
    db_north_y = float(db_rect[3])
    db_east_x = float(db_rect[2])
    decon_conv_enabled = bool(cfg.get("conveyors", {}).get("decon_enabled", False))
    mat_di = mats["safety_blue"] if decon_conv_enabled else mats["steel_carbon"]
    mat_dp = mats["safety_green"] if decon_conv_enabled else mats["steel_carbon"]
    mat_df = mats["safety_red"] if decon_conv_enabled else mats["steel_carbon"]
    if is_decon_blackbox:
        _conv_seg("Decon_Intake", di_x, mainline_south_edge, di_x, db_north_y, mat_di)
        _conv_seg("Decon_PassReturn", dp_x, db_north_y, dp_x, mainline_south_edge, mat_dp)
        _conv_seg("Decon_FailDirect", db_east_x, df_y, df_end_x + 0.15, df_y, mat_df)
    else:
        r_tt = 0.56
        _conv_seg("Decon_Intake", di_x, mainline_south_edge, di_x, tt_y + r_tt, mat_di)
        _build_powered_roller_turntable("Decon_RollerTurntable", tt_x, tt_y)
        _conv_seg("Decon_TurntableToDiverter", tt_x + r_tt, df_y, dp_x - bw / 2.0, df_y, mat_di)
        _conv_corner_90(
            "Decon_PopupDiverter",
            dp_x,
            df_y,
            open_dirs=("W", "N", "E"),
            accent_mat=mats["safety_amber"] if decon_conv_enabled else mats["steel_carbon"],
            enclosed=False,
            popup_transfer=True,
        )
        _conv_seg("Decon_PassReturn", dp_x, df_y + bw / 2.0, dp_x, mainline_south_edge, mat_dp)
        _conv_seg("Decon_FailDirect", dp_x + bw / 2.0, df_y, df_end_x + 0.15, df_y, mat_df)
    if not decon_conv_enabled:
        # Physical lockout safety bar across disabled Decon Intake & PassReturn junctions (visual-only)
        _add_box(
            stage,
            f"{root_path}/Conveyors/Decon_LockoutBar_Intake",
            (di_x, mainline_south_edge - 0.10, cz + 0.22),
            (bw + 0.08, 0.08, 0.12),
            mats["safety_red"],
            collide=False,
        )
        _add_box(
            stage,
            f"{root_path}/Conveyors/Decon_LockoutBar_Return",
            (dp_x, mainline_south_edge - 0.10, cz + 0.22),
            (bw + 0.08, 0.08, 0.12),
            mats["steel_carbon"],
            collide=False,
        )

    # Heavy 320L Overpack Pallet Roller Beds with Seamless 90-deg L-Corner at `(so_load_x, so_load_y)`
    op_z = float(cfg["pallet_lanes"]["pallet_surface_z_m"])
    op_w = float(cfg["pallet_lanes"]["lane_width_m"])
    so_lane = cfg["pallet_lanes"]["south_overpack_lane"]
    so_spawn_y = float(so_lane["spawn_xy"][1])
    so_load_x, so_load_y = [float(v) for v in so_lane["load_xy"]]
    so_exit_x, so_exit_y = [float(v) for v in so_lane["exit_dock_xy"]]

    def _heavy_roller_bed(name: str, x0: float, y0: float, x1: float, y1: float, collide: bool = False):
        along_x = abs(x1 - x0) >= abs(y1 - y0)
        cx_r, cy_r = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        sx_r, sy_r = (abs(x1 - x0), op_w) if along_x else (op_w, abs(y1 - y0))
        if collide:
            _add_guide_collider(stage, f"{root_path}/Conveyors/{name}_Collider", (cx_r, cy_r, op_z / 2.0), (sx_r, sy_r, op_z))
        if along_x:
            _add_box(stage, f"{root_path}/Conveyors/{name}_SideN", (cx_r, cy_r + op_w / 2.0 - 0.06, op_z / 2.0), (sx_r, 0.12, op_z), mats["steel_carbon"], collide=False)
            _add_box(stage, f"{root_path}/Conveyors/{name}_SideS", (cx_r, cy_r - op_w / 2.0 + 0.06, op_z / 2.0), (sx_r, 0.12, op_z), mats["steel_carbon"], collide=False)
            n_rol = max(3, int(sx_r / 0.65))
            rollers = [(((cx_r - sx_r / 2.0 + 0.22) + k * ((sx_r - 0.44) / max(1, n_rol - 1)), cy_r, op_z - 0.045), 0.045, op_w - 0.24, "Y")
                       for k in range(n_rol)]
        else:
            _add_box(stage, f"{root_path}/Conveyors/{name}_SideW", (cx_r - op_w / 2.0 + 0.06, cy_r, op_z / 2.0), (0.12, sy_r, op_z), mats["steel_carbon"], collide=False)
            _add_box(stage, f"{root_path}/Conveyors/{name}_SideE", (cx_r + op_w / 2.0 - 0.06, cy_r, op_z / 2.0), (0.12, sy_r, op_z), mats["steel_carbon"], collide=False)
            n_rol = max(3, int(sy_r / 0.65))
            rollers = [((cx_r, (cy_r - sy_r / 2.0 + 0.22) + k * ((sy_r - 0.44) / max(1, n_rol - 1)), op_z - 0.045), 0.045, op_w - 0.24, "X")
                       for k in range(n_rol)]
        # [한글] 롤러 전부 = Mesh 하나 (장식, 충돌 없음)
        _add_merged_parts(stage, f"{root_path}/Conveyors/{name}_Rollers", mats["steel_stainless"], cyls=rollers)

    _heavy_roller_bed("SouthOverpack_In", so_load_x, so_spawn_y - 0.30, so_load_x, so_load_y - op_w / 2.0, collide=False)
    _add_box(stage, f"{root_path}/Conveyors/OverpackCorner_Deck", (so_load_x, so_load_y, op_z / 2.0 - 0.02), (op_w, op_w, op_z - 0.04), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/OverpackCorner_SideW", (so_load_x - op_w / 2.0 + 0.06, so_load_y, op_z / 2.0), (0.12, op_w, op_z), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{root_path}/Conveyors/OverpackCorner_SideN", (so_load_x, so_load_y + op_w / 2.0 - 0.06, op_z / 2.0), (op_w, 0.12, op_z), mats["steel_carbon"], collide=False)
    _add_cyl(stage, f"{root_path}/Conveyors/OverpackCorner_TurnPlate", (so_load_x, so_load_y, op_z - 0.015), op_w * 0.42, 0.03, mats["steel_stainless"], collide=False)
    # Support the pallet under its centre while leaving an east-side overhang.
    # At full insertion the F702 front rollers reach x=16.40 m; a bed extending
    # past that point blocks the chassis before the forks reach the pocket.
    _heavy_roller_bed("HotCell_ExitDock", so_load_x + op_w / 2.0, so_exit_y, so_exit_x + 0.36, so_exit_y, collide=True)

    # 6. Equipment, Lid Magazine & Mockup Pallets (Decon tanks/piping skipped in Black-Box mode)
    UsdGeom.Xform.Define(stage, f"{root_path}/Equipment")
    if not is_decon_blackbox:
        _build_decon_tanks_and_nozzle_piping(stage, root_path, cfg, mats)

    # 320L lid stand inside ARM #2 reach: stack of team `overpack_320L.usd` lids (+ grapple collar) -> ARM #2 places lids
    hc_cfg = cfg["enclosures"]["overpack_hot_cell"]
    lid_xy = hc_cfg["lid_magazine_xy"]
    spawn_lid_stand(
        stage,
        f"{root_path}/Equipment/LidStand320L",
        (float(lid_xy[0]), float(lid_xy[1])),
        count=int(hc_cfg.get("lid_stand_count", 6)),
        stand_top_z=float(hc_cfg.get("lid_stand_top_z_m", 0.90)),
    )

    la_xy = pz["load_a"]["center_xy"]
    lb_xy = pz["load_b"]["center_xy"]
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadA", (la_xy[0], la_xy[1], 0.01), grade_label="A", num_drums=0, collide=False)
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadB", (lb_xy[0], lb_xy[1], 0.01), grade_label="B", num_drums=0, collide=False)

    # [한글] 빈 팔레트 공급 벨트: 북벽 투입구 -> ARM #1 팔레트 자리. 끝에 ARM 이 집을 빈 팔레트 1장 (겉모양).
    #        예전의 바닥 적재 스택(Arm1PalletStack) 자리를 벨트가 대신한다.
    ps = cfg["conveyors"]["pallet_supply"]
    (sx0, sy0), (sx1, sy1) = [tuple(map(float, p)) for p in ps["waypoints_xy"]]
    pbw = float(ps.get("belt_width_m", 1.50))
    belt_z = float(ps.get("surface_z_m", cfg["conveyors"]["surface_z_m"]))   # [한글] 팔레트 벨트 전용 높이
    end_half = float(pz["pallet_size_m"][1]) / 2.0 + 0.04
    seg_y0, seg_y1 = sy1 - end_half, sy0
    seg_len, cy_b = seg_y1 - seg_y0, (seg_y0 + seg_y1) / 2.0
    pr = f"{root_path}/Conveyors/PalletSupply"
    _add_tiled_box(stage, f"{pr}_Bed", (sx1, cy_b, belt_z - 0.10), (pbw, seg_len, 0.14), mats["steel_carbon"], tile_m=1.2, collide=True)
    _add_box(stage, f"{pr}_Belt", (sx1, cy_b, belt_z - 0.005), (pbw - 0.06, seg_len - 0.04, 0.03), mats["rubber_dark"], collide=False)
    for sgn, tag in ((1.0, "E"), (-1.0, "W")):
        _add_box(stage, f"{pr}_Rail{tag}", (sx1 + sgn * (pbw / 2.0 - 0.025), cy_b, belt_z + 0.04), (0.045, seg_len, 0.07), mats["steel_stainless"], collide=False)
        _add_box(stage, f"{pr}_Trim{tag}", (sx1 + sgn * (pbw / 2.0 + 0.006), cy_b, belt_z - 0.10), (0.014, seg_len, 0.05), mats["safety_amber"], collide=False)
    _add_merged_parts(stage, f"{pr}_Legs", mats["steel_carbon"], boxes=[
        ((sx1 + sgn * (pbw / 2.0 - 0.08), ly, (belt_z - 0.17) / 2.0), (0.08, 0.08, belt_z - 0.17))
        for ly in (seg_y0 + 0.15, cy_b, seg_y1 - 0.15) for sgn in (1.0, -1.0)])
    _add_box(stage, f"{pr}_InletDark", (sx0, sy0 - 0.015, belt_z + 0.30), (pbw + 0.02, 0.02, 0.60), mats["rubber_dark"], collide=False)
    _add_box(stage, f"{pr}_InletHeader", (sx0, sy0 - 0.06, belt_z + 0.66), (pbw + 0.24, 0.12, 0.12), mats["safety_amber"], collide=False)
    for sgn, tag in ((1.0, "E"), (-1.0, "W")):
        _add_box(stage, f"{pr}_InletPost{tag}", (sx0 + sgn * (pbw / 2.0 + 0.07), sy0 - 0.06, belt_z + 0.26), (0.10, 0.12, 0.70), mats["safety_amber"], collide=False)
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/SupplyBeltPallet", (sx1, sy1, belt_z + 0.012), grade_label="EMPTY", num_drums=0, collide=False, height_m=0.15)

    # Option 2-Plus: Mechanical L-shaped Pallet Alignment Guides (±5mm datum stops) & Pallet Seating Presence Sensors
    pal_w, pal_h = float(pz["pallet_size_m"][0]), float(pz["pallet_size_m"][1])
    for pname, pspec in (("LoadA", pz["load_a"]), ("LoadB", pz["load_b"])):
        px, py = float(pspec["center_xy"][0]), float(pspec["center_xy"][1])
        gx_off = pal_w / 2.0 + 0.025
        gy_off = pal_h / 2.0 + 0.025
        # North-West & North-East mechanical L-corner alignment brackets (clear of West/East/South Forklift entry!)
        for side_tag, sx_sign in (("NW", -1.0), ("NE", 1.0)):
            cx_g = px + sx_sign * gx_off
            cy_g = py + gy_off
            _add_box(
                stage,
                f"{root_path}/Equipment/{pname}_LGuide_{side_tag}_X",
                (cx_g - sx_sign * 0.11, cy_g, 0.042),
                (0.26, 0.045, 0.084),
                mats["scanner_yellow"],
                collide=False,
            )
            _add_box(
                stage,
                f"{root_path}/Equipment/{pname}_LGuide_{side_tag}_Y",
                (cx_g, cy_g - 0.11, 0.042),
                (0.045, 0.26, 0.084),
                mats["scanner_yellow"],
                collide=False,
            )
        # Optical/inductive pallet-seating presence sensor post + green active LED on North datum edge
        s_xy = pspec.get("seating_sensor_xy", [px, py + pal_h / 2.0 + 0.08])
        _add_cyl(
            stage,
            f"{root_path}/Equipment/{pname}_SeatingSensorPost",
            (float(s_xy[0]), float(s_xy[1]), 0.14),
            0.032,
            0.28,
            mats["steel_carbon"],
            collide=False,
        )
        _add_cyl(
            stage,
            f"{root_path}/Equipment/{pname}_SeatingSensorLED",
            (float(s_xy[0]), float(s_xy[1]), 0.30),
            0.038,
            0.05,
            mats["safety_green"],
            collide=False,
        )

    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/ActiveOverpackInCell", (so_load_x, so_load_y, op_z), lid_sealed=False, collide=False)
    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/SealedExitDockSample", (so_exit_x, so_exit_y, op_z), lid_sealed=True, collide=False)

    # 7. 32-Slot Storage Bays via USD PointInstancer + 4 Consolidated Block Colliders
    instancer_stats = {}
    if include_storage_mockups:
        instancer_stats = _build_instanced_storage_bays(stage, root_path, cfg)

    # 8. Fixed Vision Camera Prims — Option 2-Plus (2 Low-Elevation Close-Range Conveyor Scanner Brackets, Z-up aligned)
    UsdGeom.Xform.Define(stage, f"{root_path}/Cameras")
    for cam_key, cspec in cfg.get("vision_cameras", {}).items():
        cpath = str(cspec["prim_path"])
        p_raw = [float(v) for v in cspec["position_xyz"]]
        t_raw = [float(v) for v in cspec["look_at_xyz"]]
        pos = Gf.Vec3d(*p_raw)
        tgt = Gf.Vec3d(*t_raw)
        cam = UsdGeom.Camera.Define(stage, cpath)
        cam.GetFocalLengthAttr().Set(float(cspec.get("focal_length_mm", 24.0)))
        h_ap = float(cspec.get("horizontal_aperture_mm", 20.955))
        res = cspec.get("resolution", [1920, 1080])
        aspect = (
            float(res[1]) / float(res[0])
            if isinstance(res, (list, tuple)) and len(res) == 2 and float(res[0]) > 0.0
            else (9.0 / 16.0)
        )
        v_ap = float(cspec.get("vertical_aperture_mm", round(h_ap * aspect, 4)))
        cam.CreateHorizontalApertureAttr().Set(h_ap)
        cam.CreateVerticalApertureAttr().Set(v_ap)
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 50.0))
        up_vec = (
            Gf.Vec3d(0.0, 1.0, 0.0)
            if (abs(p_raw[0] - t_raw[0]) < 1e-3 and abs(p_raw[1] - t_raw[1]) < 1e-3)
            else Gf.Vec3d(0.0, 0.0, 1.0)
        )
        mat = Gf.Matrix4d().SetLookAt(pos, tgt, up_vec).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(mat)

        if include_decor and not fast_dev and p_raw[2] <= 2.20:
            # Low-elevation rigid scanner camera pedestal & housing (`collide=False`)
            cname = cpath.rsplit("/", 1)[-1]
            _add_cyl(
                stage,
                f"{root_path}/Equipment/{cname}_StandPost",
                (p_raw[0], p_raw[1], p_raw[2] / 2.0),
                0.045,
                p_raw[2],
                mats["steel_carbon"],
                collide=False,
            )
            _add_box(
                stage,
                f"{root_path}/Equipment/{cname}_Housing",
                (p_raw[0], p_raw[1], p_raw[2] + 0.04),
                (0.16, 0.22, 0.14),
                mats["plinth_dark"],
                collide=False,
            )

    # 8b. ZPA Virtual Photo-Eye Conveyor Sensor Posts & Signal LEDs (`collide=False`, 0% physics/RTX overhead!)
    sensor_ops: Dict[str, Dict] = {}
    zpa_stations = cfg.get("conveyors", {}).get("zpa_photo_sensors", {}).get("stations", {})
    if zpa_stations:
        UsdGeom.Xform.Define(stage, f"{root_path}/ConveyorSensors")
        conv_z = float(cfg["conveyors"]["surface_z_m"])
        decon_on = bool(cfg["conveyors"].get("decon_enabled", False))
        for pe_id, pe_spec in zpa_stations.items():
            sx, sy = float(pe_spec["xy"][0]), float(pe_spec["xy"][1])
            mo = pe_spec.get("mount_offset_xy", [0.0, 0.54])
            mx, my = sx + float(mo[0]), sy + float(mo[1])
            pe_root = f"{root_path}/ConveyorSensors/{pe_id}"
            _add_cyl(stage, f"{pe_root}/Post", (mx, my, (conv_z + 0.28) / 2.0), 0.022, conv_z + 0.28, mats["plinth_dark"], collide=False)
            init_key = "OFF" if ((not decon_on) and pe_id in ("pe4_decon_booth", "pe5_merge_yield")) else "CLEAR"
            init_diff, init_em = CONVEYOR_SENSOR_COLORS[init_key]
            b_mat_path = f"{looks}/SensorBeacon_{pe_id}"
            b_mat = UsdShade.Material.Define(stage, b_mat_path)
            b_sh = UsdShade.Shader.Define(stage, f"{b_mat_path}/Shader")
            b_sh.CreateIdAttr("UsdPreviewSurface")
            b_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*init_diff))
            b_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*init_em))
            b_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.42)
            b_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
            b_mat.CreateSurfaceOutput().ConnectToSource(b_sh.ConnectableAPI(), "surface")
            _add_cyl(stage, f"{pe_root}/SignalLED", (mx, my, conv_z + 0.30), 0.038, 0.048, b_mat, collide=False)
            sensor_ops[pe_id] = {"shader": b_sh, "xy": (sx, sy)}

    # 9. Teammate Robot Visual Placeholders (ARM #1, ARM #2, ARM #3 Kawasaki RS080N, Forklift B)
    if include_teammate_robots:
        UsdGeom.Xform.Define(stage, f"{root_path}/TeammateRobots")
        fanuc_usd = assets_dir / "robots/nvidia_fanuc/Isaac/Robots/Fanuc/m900ib280/m900ib280.usd"
        kawasaki_usd = assets_dir / "robots/nvidia_kawasaki/Isaac/Robots/Kawasaki/RS080N/rs080n_onrobot_rg2.usd"
        forklift_usd = assets_dir / "robots/nvidia_forklift/Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd"
        a1 = cfg["cells"]["kuka_1_sorter"]["base_xyz"]
        a2 = cfg["cells"]["kuka_2_overpack"]["base_xyz"]
        a3 = cfg["cells"]["kawasaki_3_lid_sealer"]["base_xyz"]
        fk = cfg["robots"]["forklift_b"]["spawn_xyz"]
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM1_CleanSorter", fanuc_usd, tuple(a1), yaw_deg=180.0):
            # 0.35m heavy steel mounting plinth under FANUC M-900iB/700E ARM #1
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM1_Pedestal", (a1[0], a1[1], 0.175), 0.58, 0.35, mats["steel_carbon"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM2_Overpack", fanuc_usd, tuple(a2), yaw_deg=0.0):
            # 0.35m heavy steel mounting plinth under FANUC M-900iB/700E ARM #2
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM2_Pedestal", (a2[0], a2[1], 0.175), 0.58, 0.35, mats["steel_carbon"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM3_KawasakiLidSealer", kawasaki_usd, tuple(a3), yaw_deg=180.0):
            # 0.35m heavy steel mounting plinth under Kawasaki RS080N ARM #3
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM3_Pedestal", (a3[0], a3[1], 0.175), 0.38, 0.35, mats["steel_carbon"], collide=True)
        if spawn_forklift_placeholder:
            if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ForkliftB", forklift_usd, tuple(fk), yaw_deg=90.0):
                _add_tiled_box(stage, f"{root_path}/TeammateRobots/ForkliftMockup", (fk[0], fk[1], 0.90), (1.30, 2.20, 1.80), mats["safety_amber"], tile_m=1.2, collide=True)

    # 9b. ARM #1 안전 펜스 (사람이 로봇 작업 반경에 들어가지 못하게)
    _build_arm1_safety_fence(stage, root_path, cfg, mats)
    # 9c. 펜스 출입구 옆 비상정지 버튼 (모형만, facility/estop_buttons.py)
    from facility.estop_buttons import build_estop_buttons

    build_estop_buttons(stage, f"{root_path}/SafetyFence/ARM1_EStop",
                        (cfg.get("cells", {}).get("kuka_1_sorter", {}) or {}).get("safety_fence"),
                        _add_box, _add_cyl, _preview_mat)

    # 10. Closed concrete roof and a lower sealed hot-cell lid. Keep render visibility
    # separate from collision so an overhead diagnostic cutaway does not open the cell.
    roof_path = f"{root_path}/Roof"
    roof = UsdGeom.Xform.Define(stage, roof_path)
    roof_z = float(cfg["facility"]["wall_height_m"])
    r_x0, r_x1 = float(b["x_min"]), float(b["x_max"])
    r_y0, r_y1 = float(b["y_min"]), float(b["y_max"])
    n_rx = max(1, int(math.ceil((r_x1 - r_x0) / 6.0 - 1e-6)))
    n_ry = max(1, int(math.ceil((r_y1 - r_y0) / 10.0 - 1e-6)))
    slab_sx = (r_x1 - r_x0) / n_rx
    slab_sy = (r_y1 - r_y0) / n_ry
    for ix in range(n_rx):
        for iy in range(n_ry):
            _add_box(
                stage, f"{roof_path}/Slab_{ix}_{iy}",
                (r_x0 + slab_sx * (ix + 0.5), r_y0 + slab_sy * (iy + 0.5), roof_z + 0.16),
                (slab_sx, slab_sy, 0.32), mats["ceiling_paint"], collide=True,
            )
    for ix in range(1, n_rx):
        _add_box(stage, f"{roof_path}/CrossBeam_{ix}", (r_x0 + slab_sx * ix, (r_y0 + r_y1) / 2.0, roof_z - 0.12),
                 (0.22, (r_y1 - r_y0) - t_outer, 0.24), mats["steel_carbon"], collide=False)
    _add_box(stage, f"{roof_path}/HotCell_Lid", (sum(hc_rect[::2]) / 2.0, sum(hc_rect[1::2]) / 2.0, hc_h + 0.10),
             (hc_rect[2] - hc_rect[0] + hc_t, hc_rect[3] - hc_rect[1] + hc_t, 0.20),
             mats["concrete_heavy"], collide=True)
    if not show_roof:
        UsdGeom.Imageable(roof.GetPrim()).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    # Fixed industrial luminaires below the slab. The exterior dome and sun light
    # the outside only; six indoor sources limit the RTX cost of the enclosed scene.
    if add_lighting:
        UsdGeom.Xform.Define(stage, f"{root_path}/Lighting")
        if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
            dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
            dome.CreateIntensityAttr(350.0)
        if not stage.GetPrimAtPath("/World/SunLight").IsValid():
            sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
            sun.CreateIntensityAttr(650.0)
            UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(48.0, 22.0, -35.0))
        cw_x = float(cfg["facility"]["central_wall_x_m"])
        sd_y = float(cfg["facility"]["storage_divider_y_m"])
        st_x = (cw_x + float(b["x_max"])) / 2.0
        cl_y = (sd_y + float(b["y_max"])) / 2.0
        qu_y = (float(b["y_min"]) + sd_y) / 2.0
        fixtures = (
            ("HallWest", 6.0, 13.3, roof_z - 0.27),
            ("HallEast", 18.0, 13.3, roof_z - 0.27),
            ("HotCell", 11.0, 5.2, hc_h - 0.27),
            ("Decon", 5.5, 6.5, db_h - 0.27),
            ("CleanStore", st_x, cl_y, roof_z - 0.27),
            ("QuarantineStore", st_x, qu_y, roof_z - 0.27),
        )
        for name, x, y, z in fixtures:
            base = f"{root_path}/Lighting/{name}"
            if show_roof:
                _add_box(stage, f"{base}/Housing", (x, y, z + 0.12), (1.70, 0.42, 0.12), mats["steel_carbon"], collide=False)
                _add_box(stage, f"{base}/Diffuser", (x, y, z + 0.05), (1.50, 0.32, 0.035), mats["light_diffuser"], collide=False)
            light = UsdLux.RectLight.Define(stage, f"{base}/Lamp")
            light.CreateWidthAttr(2.20)
            light.CreateHeightAttr(0.50)
            light.CreateIntensityAttr(180000.0)
            light.CreateColorAttr(Gf.Vec3f(0.93, 0.96, 1.0))
            if not show_roof and hasattr(light.GetPrim(), "CreateAttribute"):
                light.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
            UsdGeom.Xformable(light).AddTranslateOp().Set(Gf.Vec3d(x, y, z))
            sphere_cls = getattr(UsdLux, "SphereLight", None)
            if sphere_cls is not None:
                bounce = sphere_cls.Define(stage, f"{base}/Bounce")
                bounce.CreateRadiusAttr(1.8)
                bounce.CreateIntensityAttr(25000.0)
                bounce.CreateColorAttr(Gf.Vec3f(0.93, 0.96, 1.0))
                if not show_roof and hasattr(bounce.GetPrim(), "CreateAttribute"):
                    bounce.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
                UsdGeom.Xformable(bounce).AddTranslateOp().Set(Gf.Vec3d(x, y, z - 0.65))

    return {
        "root_path": root_path,
        "door_ops": door_ops,
        "sensor_ops": sensor_ops,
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


def apply_conveyor_sensor_states(
    sensor_ops: Dict[str, Dict],
    sensor_states: Dict[str, str],
) -> None:
    """Differentially update ZPA photo-eye signal LED colors (`CLEAR` green, `HOLD` amber, `OCCUPIED` red, `OFF` gray)."""
    from pxr import Gf

    for pe_id, st in sensor_states.items():
        info = sensor_ops.get(pe_id)
        if not info or "shader" not in info:
            continue
        diff_rgb, em_rgb = CONVEYOR_SENSOR_COLORS.get(st, CONVEYOR_SENSOR_COLORS["CLEAR"])
        sh = info["shader"]
        sh.GetInput("diffuseColor").Set(Gf.Vec3f(*diff_rgb))
        sh.GetInput("emissiveColor").Set(Gf.Vec3f(*em_rgb))
