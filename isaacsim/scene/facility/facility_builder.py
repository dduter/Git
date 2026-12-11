"""Isaac Sim 5.1.0 Modular USD Builder for Realistic Mid-Scale 36.0m x 20.0m Nuclear Waste Facility.

Pure Isaac Sim builder (zero ROS 2 imports, CPU import-safe with lazy pxr imports):
- Authentic industrial nuclear facility materials & structural detailing (zero FPS degradation):
  * World-tiled PBR concrete formwork walls (0.80m outer), dense cast magnetite heavy-concrete
    shielding walls (1.00m central/divider, 0.60m Hot Cell), epoxy floors, and brushed stainless steel
    reusing lightweight repo JPG textures via standard UsdPreviewSurface
  * Steel wall plinths/baseboards, recessed bolted Lead-Glass Hot Cell window bezels, Decon Booth
    structural steel framing, and negative-pressure roof HEPA exhaust filter plenums (`collide=False`)
  * Brushed-stainless industrial safety auto-doors with steel portal frames, hazard waist bands,
    rubber edge seals, stainless RPM detector housings, and protective yellow steel bollards
  * Open-leg industrial belt/roller conveyors (dark vulcanized rubber belts, stainless side guide rails,
    spaced H-frame support legs, ribbed lead-shielded bypass containment duct, invisible guide box colliders)
- 32-Slot East Storage rendered via USD PointInstancer + 4 Consolidated Block Colliders (drums/pallets untouched)
- Lightweight non-colliding 3-Stage Airlock & Wheel Decon Stations (WASH -> AIR_DRY -> RPM_VERIFY)
- Single PhysicsScene across the whole world (30 FPS+ target)
"""

from __future__ import annotations

import math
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


def resolve_facility_textures() -> Dict[str, Dict[str, Path]]:
    """Return local PBR texture triplets (albedo, orm, normal) already bundled under `isaacsim/scene/`."""
    conc_dir = SCENE_DIR / "assets" / "concrete_container_16" / "textures"
    floor_dir = SCENE_DIR / "usd" / "textures"
    hic_dir = SCENE_DIR / "assets" / "hic" / "textures"
    return {
        "concrete_formed": {
            "albedo": conc_dir / "concrete_albedo.jpg",
            "orm": conc_dir / "concrete_orm.jpg",
            "normal": conc_dir / "concrete_normal.jpg",
        },
        "concrete_heavy": {
            "albedo": conc_dir / "casting_albedo.jpg",
            "orm": conc_dir / "casting_orm.jpg",
            "normal": conc_dir / "casting_normal.jpg",
        },
        "floor_epoxy": {
            "albedo": floor_dir / "floor_albedo.jpg",
            "orm": floor_dir / "floor_orm.jpg",
            "normal": floor_dir / "floor_normal.jpg",
        },
        "steel_brushed": {
            "albedo": hic_dir / "stainless_brushed_albedo.jpg",
            "orm": hic_dir / "stainless_brushed_orm.jpg",
            "normal": hic_dir / "stainless_brushed_normal.jpg",
        },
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


def _pbr_textured_mat(
    stage,
    path: str,
    tex_triplet: Optional[Dict[str, Path]],
    fallback_rgb: Tuple[float, float, float],
    tint_rgb: Tuple[float, float, float] = (1.0, 1.0, 1.0),
    fallback_metallic: float = 0.10,
    fallback_roughness: float = 0.65,
):
    """Lightweight UsdPreviewSurface driven by local JPG Albedo + ORM + Normal maps (graceful fallback if absent)."""
    if not tex_triplet or not all(p.is_file() for p in tex_triplet.values()):
        return _preview_mat(stage, path, fallback_rgb, fallback_metallic, fallback_roughness)

    from pxr import Gf, Sdf, UsdShade

    existing = stage.GetPrimAtPath(path)
    if existing and existing.IsValid():
        return UsdShade.Material(existing)

    mat = UsdShade.Material.Define(stage, path)
    pbr = UsdShade.Shader.Define(stage, f"{path}/PBR")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)

    st = UsdShade.Shader.Define(stage, f"{path}/st")
    st.CreateIdAttr("UsdPrimvarReader_float2")
    st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    st_out = st.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    def _tex_node(node_name: str, file_path: Path, color_space: str):
        t = UsdShade.Shader.Define(stage, f"{path}/{node_name}")
        t.CreateIdAttr("UsdUVTexture")
        t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(file_path.resolve())))
        t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(color_space)
        t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
        return t

    alb = _tex_node("Albedo", tex_triplet["albedo"], "sRGB")
    if any(abs(c - 1.0) > 1e-3 for c in tint_rgb):
        alb.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
            Gf.Vec4f(float(tint_rgb[0]), float(tint_rgb[1]), float(tint_rgb[2]), 1.0)
        )
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        alb.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    )

    orm = _tex_node("ORM", tex_triplet["orm"], "raw")
    for inp_name, ch in (("occlusion", "r"), ("roughness", "g"), ("metallic", "b")):
        pbr.CreateInput(inp_name, Sdf.ValueTypeNames.Float).ConnectToSource(
            orm.CreateOutput(ch, Sdf.ValueTypeNames.Float)
        )

    nrm = _tex_node("Normal", tex_triplet["normal"], "raw")
    nrm.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2.0, 2.0, 2.0, 1.0))
    nrm.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1.0, -1.0, -1.0, 0.0))
    pbr.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
        nrm.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
    )

    mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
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
    """12-triangle right-handed box Mesh with world-aligned tri-planar UVs (`st`) and analytic boundingCube collision.

    Identical triangle count to `UsdGeom.Cube` (12 tris) so there is zero geometry overhead, while
    preventing texture stretching across 36m walls vs 1.2m lintels.
    """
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
    # 6 outward faces, 2 right-handed triangles each (tangent frame right-handed for OpenGL normal maps)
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
    """Paint a realistic coated industrial floor bay stencil with safety-yellow border tape & corner ticks."""
    cx, cy = float(center_xy[0]), float(center_xy[1])
    sx, sy = float(size_xy[0]), float(size_xy[1])
    bw = 0.065
    # Subtle matte epoxy stencil pad (dark industrial tint instead of bright toy plastic)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_Pad", (cx, cy, z_top - 0.002), (sx - 0.04, sy - 0.04, 0.003), fill_mat, collide=False)
    # 4 crisp safety-yellow floor-tape border strips
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderN", (cx, cy + sy / 2.0 + bw / 2.0, z_top), (sx + 2 * bw, bw, 0.004), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderS", (cx, cy - sy / 2.0 - bw / 2.0, z_top), (sx + 2 * bw, bw, 0.004), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderW", (cx - sx / 2.0 - bw / 2.0, cy, z_top), (bw, sy, 0.004), border_mat, collide=False)
    _add_box(stage, f"{root_path}/FloorMarkings/{name}_BorderE", (cx + sx / 2.0 + bw / 2.0, cy, z_top), (bw, sy, 0.004), border_mat, collide=False)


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
    """Paint thin industrial AGV/Forklift boundary dashes along East Storage aisles (`collide=False`)."""
    half_w = lane_width / 2.0
    dash_len = 1.10
    pitch = 2.00
    n_dashes = max(1, int((x1 - x0) / pitch))
    for i in range(n_dashes):
        dx = x0 + (i + 0.5) * pitch
        if dx > x1 - 0.4:
            break
        _add_box(stage, f"{root_path}/FloorMarkings/{lane_name}_N_{i}", (dx, y_center + half_w, 0.005), (dash_len, 0.055, 0.003), stripe_mat, collide=False)
        _add_box(stage, f"{root_path}/FloorMarkings/{lane_name}_S_{i}", (dx, y_center - half_w, 0.005), (dash_len, 0.055, 0.003), stripe_mat, collide=False)


def _add_safety_bollard(
    stage,
    path: str,
    xy: Tuple[float, float],
    yellow_mat,
    dark_mat,
    height: float = 0.92,
) -> None:
    """Non-colliding industrial steel safety bollard with floor baseplate and dark top bands."""
    x, y = float(xy[0]), float(xy[1])
    _add_cyl(stage, f"{path}_Base", (x, y, 0.015), 0.13, 0.03, dark_mat, collide=False)
    _add_cyl(stage, f"{path}_Post", (x, y, height / 2.0), 0.075, height, yellow_mat, collide=False)
    _add_cyl(stage, f"{path}_Band1", (x, y, height - 0.14), 0.079, 0.08, dark_mat, collide=False)
    _add_cyl(stage, f"{path}_Cap", (x, y, height + 0.015), 0.080, 0.03, dark_mat, collide=False)


def _add_lead_glass_bezel(
    stage,
    frame_root: str,
    wb,
    wall_thick: float,
    frame_mat,
) -> None:
    """Heavy dark-steel recessed radiation window frame around a Hot Cell Lead-Glass viewing window."""
    depth = wall_thick + 0.06
    bezel_t = 0.08
    if wb.sx >= wb.sy:
        # X-spanning window on North Hot Cell wall
        _add_tiled_box(stage, f"{frame_root}_Sill", (wb.cx, wb.cy, wb.cz - wb.sz / 2.0), (wb.sx + 0.16, depth, bezel_t), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_Header", (wb.cx, wb.cy, wb.cz + wb.sz / 2.0), (wb.sx + 0.16, depth, bezel_t), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_JambW", (wb.cx - wb.sx / 2.0 - bezel_t / 2.0, wb.cy, wb.cz), (bezel_t, depth, wb.sz), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_JambE", (wb.cx + wb.sx / 2.0 + bezel_t / 2.0, wb.cy, wb.cz), (bezel_t, depth, wb.sz), frame_mat, tile_m=1.0, collide=False)
    else:
        # Y-spanning window on East Hot Cell wall
        _add_tiled_box(stage, f"{frame_root}_Sill", (wb.cx, wb.cy, wb.cz - wb.sz / 2.0), (depth, wb.sy + 0.16, bezel_t), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_Header", (wb.cx, wb.cy, wb.cz + wb.sz / 2.0), (depth, wb.sy + 0.16, bezel_t), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_JambS", (wb.cx, wb.cy - wb.sy / 2.0 - bezel_t / 2.0, wb.cz), (depth, bezel_t, wb.sz), frame_mat, tile_m=1.0, collide=False)
        _add_tiled_box(stage, f"{frame_root}_JambN", (wb.cx, wb.cy + wb.sy / 2.0 + bezel_t / 2.0, wb.cz), (depth, bezel_t, wb.sz), frame_mat, tile_m=1.0, collide=False)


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

    # Recessed dark sump pan + [1/3 WASH] brushed stainless floor grating bars
    _add_box(stage, f"{base}/SumpPan", (cx, cy, 0.006), (sx * 0.88, sy * 0.88, 0.005), mats["rubber_dark"], collide=False)
    for idx, frac in enumerate((-0.32, -0.11, 0.11, 0.32)):
        if axis == "y":
            gpos = (cx, cy + frac * sy, 0.010)
            gsize = (sx * 0.82, 0.14, 0.008)
        else:
            gpos = (cx + frac * sx, cy, 0.010)
            gsize = (0.14, sy * 0.82, 0.008)
        _add_tiled_box(stage, f"{base}/WashGrate_{idx}", gpos, gsize, mats["steel_stainless"], tile_m=0.8, collide=False)

    # [2/3 AIR_DRY] High-velocity side air-knife stainless manifolds & [3/3 RPM_VERIFY] exit monitor housings
    if axis == "y":
        ak_offsets = ((cx - sx / 2 + 0.14, cy), (cx + sx / 2 - 0.14, cy))
        rpm_offsets = ((cx - sx / 2 + 0.16, cy + sy / 2 - 0.24), (cx + sx / 2 - 0.16, cy + sy / 2 - 0.24))
    else:
        ak_offsets = ((cx, cy - sy / 2 + 0.14), (cx, cy + sy / 2 - 0.14))
        rpm_offsets = ((cx - sx / 2 + 0.24, cy - sy / 2 + 0.16), (cx - sx / 2 + 0.24, cy + sy / 2 - 0.16))

    for idx, (ax_x, ax_y) in enumerate(ak_offsets):
        _add_cyl(stage, f"{base}/AirKnifeManifold_{idx}", (ax_x, ax_y, 0.68), 0.055, 1.30, mats["steel_stainless"], collide=False)
        _add_box(stage, f"{base}/AirKnifeBase_{idx}", (ax_x, ax_y, 0.04), (0.18, 0.18, 0.08), mats["steel_carbon"], collide=False)
    for idx, (rx, ry) in enumerate(rpm_offsets):
        _add_tiled_box(stage, f"{base}/RPMVerifyBody_{idx}", (rx, ry, 0.88), (0.18, 0.18, 1.66), mats["steel_stainless"], tile_m=1.0, collide=False)
        _add_box(stage, f"{base}/RPMVerifyCap_{idx}", (rx, ry, 1.75), (0.20, 0.20, 0.10), mats["scanner_yellow"], collide=False)

    # Dedicated live status beacon material (IDLE=Slate, WASH=Blue, AIR_DRY=Amber, RPM_VERIFY/PASS=Green)
    bmat_path = f"{looks_path}/DeconBeacon_{station_name}"
    bmat = UsdShade.Material.Define(stage, bmat_path)
    bshader = UsdShade.Shader.Define(stage, f"{bmat_path}/Shader")
    bshader.CreateIdAttr("UsdPreviewSurface")
    idle_diff, idle_em = DECON_BEACON_COLORS["IDLE"]
    bshader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_diff))
    bshader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*idle_em))
    bshader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.22)
    bmat.CreateSurfaceOutput().ConnectToSource(bshader.ConnectableAPI(), "surface")

    _add_cyl(stage, f"{base}/BeaconMount", (cx, cy, beacon_z - 0.14), 0.20, 0.06, mats["steel_carbon"], collide=False)
    _add_cyl(stage, f"{base}/StatusBeacon", (cx, cy, beacon_z), 0.16, 0.22, bmat, collide=False)
    return bshader


def _build_instanced_storage_bays(stage, root_path: str, cfg: Dict) -> Dict[str, int]:
    """Render 32 storage slots (64 Clean 200L drums + 16 Sealed 320L Overpacks) via USD PointInstancer
    plus 4 invisible (`purpose=guide`) consolidated block colliders for maximum FPS.
    """
    from pxr import Gf, Sdf, UsdGeom, Vt

    sm_root = f"{root_path}/StorageMockups"
    UsdGeom.Xform.Define(stage, sm_root)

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
        _add_guide_collider(
            stage,
            f"{col_root}/Collider_{zid}",
            ((x0 + x1) / 2.0, (y0 + y1) / 2.0, box_h / 2.0),
            (x1 - x0, y1 - y0, box_h),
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


def build_facility_scene(
    stage,
    cfg: Optional[Dict] = None,
    root_path: str = "/World/Facility",
    include_teammate_robots: bool = True,
    include_storage_mockups: bool = True,
    add_lighting: bool = True,
) -> Dict[str, object]:
    """Build the realistic industrial 36.0m x 20.0m Nuclear Waste Facility USD scene on `stage`."""
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

    if cfg is None:
        cfg = load_facility_config()
    metrics = validate_facility_layout(cfg)
    assets_dir = SCENE_DIR / "assets"
    tex_sets = resolve_facility_textures()

    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
        ps = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        ps.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
        ps.CreateGravityMagnitudeAttr().Set(9.81)

    UsdGeom.Xform.Define(stage, root_path)
    looks = f"{root_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)

    # Authentic PBR textured materials + industrial muted safety accents (zero toy primaries!)
    mats = {
        "concrete_formed": _pbr_textured_mat(
            stage, f"{looks}/ConcreteFormed", tex_sets["concrete_formed"], (0.58, 0.60, 0.62), tint_rgb=(0.96, 0.97, 0.98), fallback_metallic=0.04, fallback_roughness=0.84
        ),
        "concrete_heavy": _pbr_textured_mat(
            stage, f"{looks}/ConcreteHeavy", tex_sets["concrete_heavy"], (0.42, 0.45, 0.48), tint_rgb=(0.80, 0.83, 0.86), fallback_metallic=0.06, fallback_roughness=0.86
        ),
        "floor_clean": _pbr_textured_mat(
            stage, f"{looks}/FloorClean", tex_sets["floor_epoxy"], (0.34, 0.37, 0.40), tint_rgb=(0.94, 0.97, 1.00), fallback_metallic=0.06, fallback_roughness=0.52
        ),
        "floor_isolation": _pbr_textured_mat(
            stage, f"{looks}/FloorIsolation", tex_sets["floor_epoxy"], (0.36, 0.25, 0.24), tint_rgb=(0.92, 0.70, 0.68), fallback_metallic=0.06, fallback_roughness=0.55
        ),
        "steel_stainless": _pbr_textured_mat(
            stage, f"{looks}/SteelStainless", tex_sets["steel_brushed"], (0.74, 0.77, 0.80), tint_rgb=(0.96, 0.98, 1.00), fallback_metallic=0.82, fallback_roughness=0.28
        ),
        "steel_carbon": _pbr_textured_mat(
            stage, f"{looks}/SteelCarbon", tex_sets["steel_brushed"], (0.24, 0.27, 0.30), tint_rgb=(0.34, 0.37, 0.41), fallback_metallic=0.68, fallback_roughness=0.44
        ),
        "steel_shield_duct": _pbr_textured_mat(
            stage, f"{looks}/SteelShieldDuct", tex_sets["steel_brushed"], (0.30, 0.26, 0.27), tint_rgb=(0.44, 0.38, 0.39), fallback_metallic=0.65, fallback_roughness=0.40
        ),
        "lead_glass": _preview_mat(stage, f"{looks}/LeadGlass", (0.86, 0.74, 0.18), 0.15, 0.08, opacity=0.42),
        "glass_booth": _preview_mat(stage, f"{looks}/GlassBooth", (0.58, 0.76, 0.84), 0.12, 0.10, opacity=0.30),
        "rubber_dark": _preview_mat(stage, f"{looks}/RubberDark", (0.12, 0.13, 0.15), 0.05, 0.82),
        "plinth_dark": _preview_mat(stage, f"{looks}/PlinthDark", (0.18, 0.20, 0.23), 0.35, 0.60),
        "stencil_load": _preview_mat(stage, f"{looks}/StencilLoad", (0.18, 0.28, 0.38), 0.05, 0.68),
        "stencil_buffer": _preview_mat(stage, f"{looks}/StencilBuffer", (0.16, 0.31, 0.30), 0.05, 0.68),
        "stencil_empty": _preview_mat(stage, f"{looks}/StencilEmpty", (0.34, 0.28, 0.16), 0.05, 0.68),
        "safety_green": _preview_mat(stage, f"{looks}/SafetyGreen", (0.14, 0.56, 0.28), 0.08, 0.55),
        "safety_amber": _preview_mat(stage, f"{looks}/SafetyAmber", (0.88, 0.60, 0.08), 0.12, 0.48),
        "safety_blue": _preview_mat(stage, f"{looks}/SafetyBlue", (0.14, 0.44, 0.72), 0.12, 0.48),
        "safety_red": _preview_mat(stage, f"{looks}/SafetyRed", (0.74, 0.16, 0.16), 0.12, 0.48),
        "scanner_yellow": _preview_mat(stage, f"{looks}/ScannerYellow", (0.90, 0.66, 0.08), 0.25, 0.42),
    }

    # 1. Textured Epoxy Concrete Floors (+2mm FloorBase eliminates ground-plane grid bleed-through)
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

    # Industrial floor stencils & storage-aisle guide dashes
    UsdGeom.Xform.Define(stage, f"{root_path}/FloorMarkings")
    pz = cfg["pallet_zones"]
    psize = tuple(float(v) for v in pz["pallet_size_m"])
    _add_floor_marking_square(stage, root_path, "LoadA_7oclock", tuple(pz["load_a"]["center_xy"]), psize, mats["stencil_load"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "LoadB_5oclock", tuple(pz["load_b"]["center_xy"]), psize, mats["stencil_load"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "BufferA_South", tuple(pz["buffer_a"]["center_xy"]), psize, mats["stencil_buffer"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "BufferB_South", tuple(pz["buffer_b"]["center_xy"]), psize, mats["stencil_buffer"], mats["scanner_yellow"])
    _add_floor_marking_square(stage, root_path, "EmptyPalletStack", tuple(pz["empty_pallet_stack"]["center_xy"]), psize, mats["stencil_empty"], mats["scanner_yellow"])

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

    # 2. PBR Concrete Shielding Walls + Baseboard Plinths + Bolted Lead-Glass Window Bezels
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
            # Dark industrial steel wall baseboard plinth along floor-grounded concrete walls (`collide=False`)
            if "concrete" in wb.material and (wb.cz - wb.sz / 2.0) <= 0.05:
                _add_box(
                    stage,
                    f"{root_path}/WallDetails/{wb.name}_Plinth",
                    (wb.cx, wb.cy, 0.08),
                    (wb.sx + 0.03, wb.sy + 0.03, 0.16),
                    mats["plinth_dark"],
                    collide=False,
                )

    # Negative-Pressure Decon Booth Structural Steel Frame + Roof HEPA Exhaust Filter Plenums (`collide=False`)
    db_rect = [float(v) for v in cfg["enclosures"]["decon_booth"]["rect_xy"]]
    db_h = float(cfg["enclosures"]["decon_booth"]["height_m"])
    for idx, (px, py) in enumerate(((db_rect[0], db_rect[1]), (db_rect[2], db_rect[1]), (db_rect[0], db_rect[3]), (db_rect[2], db_rect[3]))):
        _add_tiled_box(stage, f"{root_path}/WallDetails/DeconBooth_Col_{idx}", (px, py, db_h / 2.0), (0.18, 0.18, db_h), mats["steel_carbon"], tile_m=1.0, collide=False)
    _add_tiled_box(stage, f"{root_path}/WallDetails/DeconBooth_TopFrameW", (db_rect[0], (db_rect[1] + db_rect[3]) / 2.0, db_h + 0.05), (0.20, db_rect[3] - db_rect[1] + 0.20, 0.10), mats["steel_carbon"], tile_m=1.0, collide=False)
    _add_tiled_box(stage, f"{root_path}/WallDetails/DeconBooth_TopFrameS", ((db_rect[0] + db_rect[2]) / 2.0, db_rect[1], db_h + 0.05), (db_rect[2] - db_rect[0] + 0.20, 0.20, 0.10), mats["steel_carbon"], tile_m=1.0, collide=False)
    # Roof HEPA Exhaust Units (-25 Pa Decon Booth & -40 Pa Hot Cell)
    _add_tiled_box(stage, f"{root_path}/WallDetails/DeconBooth_HEPA", (4.70, 5.65, db_h + 0.28), (1.10, 0.95, 0.52), mats["steel_stainless"], tile_m=1.0, collide=False)
    _add_cyl(stage, f"{root_path}/WallDetails/DeconBooth_ExhaustStack", (4.70, 5.65, db_h + 0.85), 0.18, 0.65, mats["steel_carbon"], collide=False)

    hc_rect = [float(v) for v in cfg["enclosures"]["overpack_hot_cell"]["rect_xy"]]
    hc_h = float(cfg["enclosures"]["overpack_hot_cell"]["height_m"])
    _add_tiled_box(stage, f"{root_path}/WallDetails/HotCell_HEPA", (8.35, 2.75, hc_h + 0.34), (1.45, 1.15, 0.66), mats["steel_stainless"], tile_m=1.0, collide=False)
    _add_cyl(stage, f"{root_path}/WallDetails/HotCell_ExhaustStack", (8.35, 2.75, hc_h + 1.00), 0.22, 0.70, mats["steel_carbon"], collide=False)

    # 3. External Shielded Supply Tunnels (Textured dark structural steel casings + hazard portal trim)
    UsdGeom.Xform.Define(stage, f"{root_path}/Tunnels")

    def _build_tunnel(name: str, rect_xy, height: float):
        x0, y0, x1, y1 = [float(v) for v in rect_xy]
        t = 0.16
        _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_Roof", ((x0 + x1) / 2, (y0 + y1) / 2, height), (x1 - x0, y1 - y0, t), mats["steel_carbon"], tile_m=1.2, collide=False)
        if (x1 - x0) > (y1 - y0):
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideN", ((x0 + x1) / 2, y1, height / 2), (x1 - x0, t, height), mats["steel_carbon"], tile_m=1.2, collide=True)
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideS", ((x0 + x1) / 2, y0, height / 2), (x1 - x0, t, height), mats["steel_carbon"], tile_m=1.2, collide=True)
            _add_box(stage, f"{root_path}/Tunnels/{name}_PortalTrim", (x1 - 0.04, (y0 + y1) / 2, height + 0.10), (0.18, (y1 - y0) + 0.24, 0.12), mats["scanner_yellow"], collide=False)
        else:
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideW", (x0, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats["steel_carbon"], tile_m=1.2, collide=True)
            _add_tiled_box(stage, f"{root_path}/Tunnels/{name}_SideE", (x1, (y0 + y1) / 2, height / 2), (t, y1 - y0, height), mats["steel_carbon"], tile_m=1.2, collide=True)
            _add_box(stage, f"{root_path}/Tunnels/{name}_PortalTrim", ((x0 + x1) / 2, y1 - 0.04, height + 0.10), ((x1 - x0) + 0.24, 0.18, 0.12), mats["scanner_yellow"], collide=False)

    _build_tunnel("IntakeTunnel", cfg["conveyors"]["intake_mainline"]["tunnel_rect_xy"], 1.80)
    _build_tunnel("SouthOverpackSupply", cfg["pallet_lanes"]["south_overpack_lane"]["tunnel_rect_xy"], 1.80)

    # 4. Brushed-Stainless Industrial Safety Auto-Doors, Portal Frames, Bollards & Shutters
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

            # Stationary heavy dark-steel portal frame (`collide=False`)
            _add_tiled_box(stage, f"{prim_path}/FrameNorth", (gx, gy + half_w + 0.07, h / 2.0), (frame_depth, 0.14, h + 0.14), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_tiled_box(stage, f"{prim_path}/FrameSouth", (gx, gy - half_w - 0.07, h / 2.0), (frame_depth, 0.14, h + 0.14), mats["steel_carbon"], tile_m=1.2, collide=False)
            _add_tiled_box(stage, f"{prim_path}/FrameHeader", (gx, gy, h + 0.11), (frame_depth + 0.04, w + 0.34, 0.22), mats["steel_carbon"], tile_m=1.2, collide=False)

            # Moving bi-parting brushed stainless leaves (Xform root keeps `door_ops` translation identical!)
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

            if "auto_door" in gate_id:
                bol_off_x = t_central / 2.0 + 0.42
                bol_off_y = half_w + 0.36
                for btag, (bx, by) in (("WN", (gx - bol_off_x, gy + bol_off_y)), ("WS", (gx - bol_off_x, gy - bol_off_y)), ("EN", (gx + bol_off_x, gy + bol_off_y)), ("ES", (gx + bol_off_x, gy - bol_off_y))):
                    _add_safety_bollard(stage, f"{prim_path}/Bollard_{btag}", (bx, by), mats["scanner_yellow"], mats["rubber_dark"])

            if g.get("rpm_monitor_enabled"):
                rpm_off = max(0.62, t_central / 2.0 + 0.22)
                for rtag, ry in (("North", gy + half_w + 0.22), ("South", gy - half_w - 0.22)):
                    _add_tiled_box(stage, f"{prim_path}/RPM_{rtag}_Body", (gx - rpm_off, ry, 1.32), (0.28, 0.24, 2.54), mats["steel_stainless"], tile_m=1.0, collide=False)
                    _add_box(stage, f"{prim_path}/RPM_{rtag}_Cap", (gx - rpm_off, ry, 2.65), (0.30, 0.26, 0.12), mats["scanner_yellow"], collide=False)
                    _add_box(stage, f"{prim_path}/RPM_{rtag}_Base", (gx - rpm_off, ry, 0.06), (0.32, 0.28, 0.12), mats["steel_carbon"], collide=False)
        elif axis == "x":
            _, op_s = _add_tiled_box(stage, f"{prim_path}/Leaf", (gx, gy, h / 2.0), (w - 0.04, thick, h), mats["steel_stainless"], tile_m=1.2, collide=True, uv_origin=(0.0, 0.0, 0.0))
            door_ops[gate_id] = {"mode": "slide_x", "center": (gx, gy, h / 2.0), "width": w, "op": op_s, "spec": g}
        else:
            z_base = float(g.get("z_base_m", 0.65))
            is_x_spanning = gate_id in ("decon_intake_shutter", "decon_pass_shutter", "patrol_airlock_north", "patrol_airlock_south")
            sx_sh, sy_sh = (w - 0.04, thick) if is_x_spanning else (thick, w - 0.04)
            is_floor_door = z_base <= 0.05

            # Stationary vertical guide tracks + overhead roll hood (`collide=False`)
            if is_x_spanning:
                _add_tiled_box(stage, f"{prim_path}/TrackW", (gx - w / 2.0 - 0.05, gy, z_base + h / 2.0), (0.10, thick + 0.08, h + 0.12), mats["steel_carbon"], tile_m=1.0, collide=False)
                _add_tiled_box(stage, f"{prim_path}/TrackE", (gx + w / 2.0 + 0.05, gy, z_base + h / 2.0), (0.10, thick + 0.08, h + 0.12), mats["steel_carbon"], tile_m=1.0, collide=False)
                _add_tiled_box(stage, f"{prim_path}/RollHood", (gx, gy, z_base + h + 0.14), (w + 0.24, thick + 0.18, 0.24), mats["steel_carbon"], tile_m=1.0, collide=False)
            else:
                _add_tiled_box(stage, f"{prim_path}/TrackS", (gx, gy - w / 2.0 - 0.05, z_base + h / 2.0), (thick + 0.08, 0.10, h + 0.12), mats["steel_carbon"], tile_m=1.0, collide=False)
                _add_tiled_box(stage, f"{prim_path}/TrackN", (gx, gy + w / 2.0 + 0.05, z_base + h / 2.0), (thick + 0.08, 0.10, h + 0.12), mats["steel_carbon"], tile_m=1.0, collide=False)
                _add_tiled_box(stage, f"{prim_path}/RollHood", (gx, gy, z_base + h + 0.14), (thick + 0.18, w + 0.24, 0.24), mats["steel_carbon"], tile_m=1.0, collide=False)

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

    # 5. Open-Leg Industrial Belt/Roller Conveyors & Ribbed Lead-Shielded Bypass Duct
    UsdGeom.Xform.Define(stage, f"{root_path}/Conveyors")
    cz = float(cfg["conveyors"]["surface_z_m"])
    bw = float(cfg["conveyors"]["belt_width_m"])

    def _conv_seg(name: str, x0: float, y0: float, x1: float, y1: float, accent_mat, enclosed: bool = False):
        cx_s, cy_s = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        along_x = abs(x1 - x0) >= abs(y1 - y0)
        sx_s, sy_s = max(abs(x1 - x0), bw), max(abs(y1 - y0), bw)
        seg_len = sx_s if along_x else sy_s

        # 1 invisible analytic guide collider preserves exact robot/LiDAR physics at O(1) cost
        _add_guide_collider(stage, f"{root_path}/Conveyors/{name}_Collider", (cx_s, cy_s, cz / 2.0), (sx_s, sy_s, cz))

        # Upper dark-steel channel bed + dark charcoal vulcanized rubber belt (`collide=False`)
        bed_h = 0.14
        bed_z = cz - 0.02 - bed_h / 2.0
        _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Bed", (cx_s, cy_s, bed_z), (sx_s, sy_s, bed_h), mats["steel_carbon"], tile_m=1.2, collide=False)
        _add_box(stage, f"{root_path}/Conveyors/{name}_Belt", (cx_s, cy_s, cz - 0.005), (sx_s - 0.08, sy_s - 0.08, 0.03), mats["rubber_dark"], collide=False)

        # Brushed-stainless side guide rails + thin route-color identification strip
        rail_z = cz + 0.045
        if along_x:
            for sgn, rtag in ((1.0, "N"), (-1.0, "S")):
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Rail{rtag}", (cx_s, cy_s + sgn * (bw / 2.0 - 0.025), rail_z), (sx_s, 0.045, 0.07), mats["steel_stainless"], tile_m=1.0, collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Trim{rtag}", (cx_s, cy_s + sgn * (bw / 2.0 + 0.006), bed_z), (sx_s, 0.014, 0.05), accent_mat, collide=False)
        else:
            for sgn, rtag in ((1.0, "E"), (-1.0, "W")):
                _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Rail{rtag}", (cx_s + sgn * (bw / 2.0 - 0.025), cy_s, rail_z), (0.045, sy_s, 0.07), mats["steel_stainless"], tile_m=1.0, collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Trim{rtag}", (cx_s + sgn * (bw / 2.0 + 0.006), cy_s, bed_z), (0.014, sy_s, 0.05), accent_mat, collide=False)

        # Spaced H-frame steel support legs down to floor (`collide=False`)
        leg_h = max(0.15, cz - 0.02 - bed_h)
        n_legs = max(2, int(round(seg_len / 2.1)) + 1)
        for li in range(n_legs):
            frac = 0.08 + 0.84 * (li / max(1, n_legs - 1))
            if along_x:
                lx = (cx_s - sx_s / 2.0) + frac * sx_s
                for sgn, stg in ((1.0, "A"), (-1.0, "B")):
                    _add_box(stage, f"{root_path}/Conveyors/{name}_Leg_{li}_{stg}", (lx, cy_s + sgn * (bw / 2.0 - 0.07), leg_h / 2.0), (0.07, 0.07, leg_h), mats["steel_carbon"], collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Cross_{li}", (lx, cy_s, 0.16), (0.05, bw - 0.12, 0.05), mats["steel_carbon"], collide=False)
            else:
                ly = (cy_s - sy_s / 2.0) + frac * sy_s
                for sgn, stg in ((1.0, "A"), (-1.0, "B")):
                    _add_box(stage, f"{root_path}/Conveyors/{name}_Leg_{li}_{stg}", (cx_s + sgn * (bw / 2.0 - 0.07), ly, leg_h / 2.0), (0.07, 0.07, leg_h), mats["steel_carbon"], collide=False)
                _add_box(stage, f"{root_path}/Conveyors/{name}_Cross_{li}", (cx_s, ly, 0.16), (bw - 0.12, 0.05, 0.05), mats["steel_carbon"], collide=False)

        # Heavy gunmetal lead-shielded containment duct with stiffening flange ribs & radiation stripe
        if enclosed:
            hood_h = 1.24
            hood_z = cz + hood_h / 2.0
            _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_ShieldHood", (cx_s, cy_s, hood_z), (sx_s + 0.14, sy_s + 0.14, hood_h), mats["steel_shield_duct"], tile_m=1.4, collide=False)
            n_ribs = max(2, int(seg_len / 2.0))
            for ri in range(n_ribs):
                rfrac = (ri + 0.5) / n_ribs
                if along_x:
                    rx = (cx_s - sx_s / 2.0) + rfrac * sx_s
                    _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Rib_{ri}", (rx, cy_s, hood_z), (0.08, sy_s + 0.22, hood_h + 0.06), mats["steel_carbon"], tile_m=0.8, collide=False)
                else:
                    ry = (cy_s - sy_s / 2.0) + rfrac * sy_s
                    _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_Rib_{ri}", (cx_s, ry, hood_z), (sx_s + 0.22, 0.08, hood_h + 0.06), mats["steel_carbon"], tile_m=0.8, collide=False)
            if along_x:
                _add_box(stage, f"{root_path}/Conveyors/{name}_HazStripe", (cx_s, cy_s + (sy_s + 0.16) / 2.0, hood_z + 0.10), (sx_s, 0.015, 0.14), mats["safety_red"], collide=False)
            else:
                _add_box(stage, f"{root_path}/Conveyors/{name}_HazStripe", (cx_s + (sx_s + 0.16) / 2.0, cy_s, hood_z + 0.10), (0.015, sy_s, 0.14), mats["safety_red"], collide=False)

    im = cfg["conveyors"]["intake_mainline"]
    spawn_x = float(im["spawn_xy"][0])
    mainline_y = float(im["scanner_xy"][1])
    pickup_x = float(im["clean_pickup_xy"][0])
    _conv_seg("Mainline_Intake", spawn_x - 0.20, mainline_y, pickup_x + 0.30, mainline_y, mats["safety_green"])

    # Industrial Radiation & Vision Scanner Gantry (dark steel portal + stainless detector pods + yellow warning cap)
    sx_sc, sy_sc = [float(v) for v in im["scanner_xy"]]
    _add_tiled_box(stage, f"{root_path}/Conveyors/Scanner_PostN", (sx_sc, sy_sc + 0.64, 1.12), (0.34, 0.16, 2.24), mats["steel_carbon"], tile_m=1.0, collide=False)
    _add_tiled_box(stage, f"{root_path}/Conveyors/Scanner_PostS", (sx_sc, sy_sc - 0.64, 1.12), (0.34, 0.16, 2.24), mats["steel_carbon"], tile_m=1.0, collide=False)
    _add_tiled_box(stage, f"{root_path}/Conveyors/Scanner_Top", (sx_sc, sy_sc, 2.18), (0.42, 1.48, 0.22), mats["steel_stainless"], tile_m=1.0, collide=False)
    _add_box(stage, f"{root_path}/Conveyors/Scanner_HazardTrim", (sx_sc, sy_sc, 2.31), (0.44, 1.50, 0.06), mats["scanner_yellow"], collide=False)

    by_wps = cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"]
    by_x0, by_y1, by_x2 = float(by_wps[0][0]), float(by_wps[1][1]), float(by_wps[-1][0])
    _conv_seg("Bypass_South", by_x0, mainline_y - 0.45, by_x0, by_y1, mats["safety_red"], enclosed=True)
    _conv_seg("Bypass_East", by_x0, by_y1, by_x2, by_y1, mats["safety_red"], enclosed=True)

    di_x, di_y = [float(v) for v in cfg["gates"]["decon_intake_shutter"]["center_xy"]]
    dp_x, dp_y = [float(v) for v in cfg["gates"]["decon_pass_shutter"]["center_xy"]]
    df_x, df_y = [float(v) for v in cfg["gates"]["decon_fail_shutter"]["center_xy"]]
    _conv_seg("Decon_Intake", di_x, mainline_y - 0.45, di_x, di_y, mats["safety_blue"])
    _conv_seg("Decon_PassReturn", dp_x, dp_y, dp_x, mainline_y - 0.45, mats["safety_green"])
    _conv_seg("Decon_FailDirect", df_x - 0.90, df_y, df_x + 0.75, df_y, mats["safety_red"])

    # Heavy 320L Overpack Pallet Roller Beds (dark steel side rails + stainless rollers + single guide collider)
    op_z = float(cfg["pallet_lanes"]["pallet_surface_z_m"])
    op_w = float(cfg["pallet_lanes"]["lane_width_m"])
    so_lane = cfg["pallet_lanes"]["south_overpack_lane"]
    so_spawn_y = float(so_lane["spawn_xy"][1])
    so_load_x, so_load_y = [float(v) for v in so_lane["load_xy"]]
    so_exit_x, so_exit_y = [float(v) for v in so_lane["exit_dock_xy"]]

    def _heavy_roller_bed(name: str, cx_r: float, cy_r: float, sx_r: float, sy_r: float, along_x: bool):
        _add_guide_collider(stage, f"{root_path}/Conveyors/{name}_Collider", (cx_r, cy_r, op_z / 2.0), (sx_r, sy_r, op_z))
        if along_x:
            _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_SideN", (cx_r, cy_r + sy_r / 2.0 - 0.06, op_z / 2.0), (sx_r, 0.12, op_z), mats["steel_carbon"], tile_m=1.0, collide=False)
            _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_SideS", (cx_r, cy_r - sy_r / 2.0 + 0.06, op_z / 2.0), (sx_r, 0.12, op_z), mats["steel_carbon"], tile_m=1.0, collide=False)
            n_rol = max(4, int(sx_r / 0.42))
            for k in range(n_rol):
                rx = (cx_r - sx_r / 2.0 + 0.20) + k * ((sx_r - 0.40) / max(1, n_rol - 1))
                _add_cyl(stage, f"{root_path}/Conveyors/{name}_Roller_{k}", (rx, cy_r, op_z - 0.045), 0.042, sy_r - 0.24, mats["steel_stainless"], collide=False, axis="Y")
        else:
            _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_SideW", (cx_r - sx_r / 2.0 + 0.06, cy_r, op_z / 2.0), (0.12, sy_r, op_z), mats["steel_carbon"], tile_m=1.0, collide=False)
            _add_tiled_box(stage, f"{root_path}/Conveyors/{name}_SideE", (cx_r + sx_r / 2.0 - 0.06, cy_r, op_z / 2.0), (0.12, sy_r, op_z), mats["steel_carbon"], tile_m=1.0, collide=False)
            n_rol = max(4, int(sy_r / 0.42))
            for k in range(n_rol):
                ry = (cy_r - sy_r / 2.0 + 0.20) + k * ((sy_r - 0.40) / max(1, n_rol - 1))
                _add_cyl(stage, f"{root_path}/Conveyors/{name}_Roller_{k}", (cx_r, ry, op_z - 0.045), 0.042, sx_r - 0.24, mats["steel_stainless"], collide=False, axis="X")

    _heavy_roller_bed("SouthOverpack_In", so_load_x, (so_spawn_y + so_load_y) / 2.0, op_w, abs(so_load_y - so_spawn_y) + 0.40, along_x=False)
    _heavy_roller_bed("HotCell_ExitDock", (so_load_x + so_exit_x) / 2.0 + 0.15, so_exit_y, abs(so_exit_x - so_load_x) + 1.10, op_w, along_x=True)

    # 6. Decon Booth Turntable, Water Tanks, Lid Magazine & Floor-Placed Mockup Pallets (drums/pallets untouched!)
    UsdGeom.Xform.Define(stage, f"{root_path}/Equipment")
    tt = cfg["enclosures"]["decon_booth"]["turntable_xy"]
    _add_cyl(stage, f"{root_path}/Equipment/DeconTurntableBase", (tt[0], tt[1], 0.06), 0.78, 0.12, mats["steel_carbon"], collide=False)
    _add_cyl(stage, f"{root_path}/Equipment/DeconTurntable", (tt[0], tt[1], 0.18), 0.70, 0.14, mats["steel_stainless"], collide=False)

    tank_usd = assets_dir / "props/nvidia_water_tank/common_assets/props/stainlesssteelibctank_a01/stainlesssteelibctank_a01.usd"
    for idx, txy in enumerate(cfg["enclosures"]["decon_booth"]["tanks_xy"], start=1):
        if not _try_reference_asset(stage, f"{root_path}/Equipment/WaterTank_{idx}", tank_usd, (txy[0], txy[1], 0.0)):
            _add_tiled_box(stage, f"{root_path}/Equipment/WaterTankCage_{idx}", (txy[0], txy[1], 0.12), (1.22, 1.22, 0.24), mats["steel_carbon"], tile_m=0.8, collide=False)
            _add_cyl(stage, f"{root_path}/Equipment/WaterTank_{idx}", (txy[0], txy[1], 0.88), 0.56, 1.38, mats["steel_stainless"], collide=True)

    lid_xy = cfg["enclosures"]["overpack_hot_cell"]["lid_magazine_xy"]
    spawn_lid_magazine(stage, f"{root_path}/Equipment/LidMagazine320L", (lid_xy[0], lid_xy[1]), count=6)

    la_xy = pz["load_a"]["center_xy"]
    lb_xy = pz["load_b"]["center_xy"]
    em_xy = pz["empty_pallet_stack"]["center_xy"]
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadA", (la_xy[0], la_xy[1], 0.01), grade_label="A", num_drums=2, collide=False)
    spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/ActiveLoadB", (lb_xy[0], lb_xy[1], 0.01), grade_label="B", num_drums=2, collide=False)
    for k in range(3):
        spawn_mockup_2x2_pallet(stage, f"{root_path}/Pallets/EmptyStack_{k}", (em_xy[0], em_xy[1], 0.01 + k * 0.16), grade_label="EMPTY", num_drums=0, collide=False)

    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/ActiveOverpackInCell", (so_load_x, so_load_y, op_z), lid_sealed=False, collide=False)
    spawn_overpack_320l_on_pallet(stage, f"{root_path}/Pallets/SealedExitDockSample", (so_exit_x, so_exit_y, op_z), lid_sealed=True, collide=False)

    # 7. 32-Slot Storage Bays via USD PointInstancer + 4 Consolidated Block Colliders (drums/pallets untouched!)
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
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM1_Pedestal", (a1[0], a1[1], 0.55), 0.48, 1.10, mats["steel_carbon"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ARM2_Overpack", fanuc_usd, tuple(a2), yaw_deg=0.0):
            _add_cyl(stage, f"{root_path}/TeammateRobots/ARM2_Pedestal", (a2[0], a2[1], 0.55), 0.48, 1.10, mats["steel_carbon"], collide=True)
        if not _try_reference_asset(stage, f"{root_path}/TeammateRobots/ForkliftB", forklift_usd, tuple(fk), yaw_deg=90.0):
            _add_tiled_box(stage, f"{root_path}/TeammateRobots/ForkliftMockup", (fk[0], fk[1], 0.90), (1.30, 2.20, 1.80), mats["safety_amber"], tile_m=1.2, collide=True)

    # 10. Clean overhead facility lighting (1 DomeLight + 1 DistantLight = crisp PBR normal/metallic highlights at max FPS)
    if add_lighting:
        if not stage.GetPrimAtPath("/World/DomeLight").IsValid():
            dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
            dome.CreateIntensityAttr(580.0)
        if not stage.GetPrimAtPath("/World/SunLight").IsValid():
            sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
            sun.CreateIntensityAttr(1350.0)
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
