"""Shared geometry/USD helpers for the Isaac Sim asset builders.

Conventions: metres, Z-up, kilograms. UVs are faceVarying `st`. Tangent frames are kept
right-handed with the outward normal on every projection (mirrored u where needed), so a single
OpenGL-convention normal map is valid everywhere.
"""
import math
import os

import numpy as np
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

THETA_SEAM = -math.pi / 2          # cylinder texture seam faces -Y; u=0.25 faces +X, u=0.75 faces -X


# ------------------------------------------------------------------ geometry
def corner_normals(mesh, angle_deg=35.0):
    """Per-corner normals smoothed across edges flatter than angle_deg."""
    F, fn, area = mesh.faces, mesh.face_normals, mesh.area_faces
    cos_t = math.cos(math.radians(angle_deg))
    verts = F.ravel()
    order = np.argsort(verts, kind="stable")
    splits = np.flatnonzero(np.diff(verts[order])) + 1
    out = np.zeros((F.size, 3))
    with np.errstate(all="ignore"):            # numpy+Accelerate on macOS raises spurious fp flags
        for grp in np.split(np.arange(F.size)[order], splits):
            n = fn[grp // 3]
            acc = (((n @ n.T) >= cos_t) * area[grp // 3][None, :]) @ n
            out[grp] = acc / np.linalg.norm(acc, axis=1, keepdims=True)
    assert np.isfinite(out).all(), "non-finite normals"
    return out.reshape(-1, 3, 3)


def cyl_classify(mesh, H, R):
    """Split faces of a Z-up body of revolution into side / interior / top / bottom."""
    fn, fc = mesh.face_normals, mesh.triangles_center
    fr = np.linalg.norm(fc[:, :2], axis=1)
    radial = (fn[:, 0] * fc[:, 0] + fn[:, 1] * fc[:, 1]) / np.maximum(fr, 1e-9)
    up, down = fn[:, 2] > 0.8, fn[:, 2] < -0.8
    band = max(0.1 * H, 0.06)          # head zone: hoop flanks further down stay on the shell map
    wall = ~up & ~down & (radial < -0.3)
    # open containers: anything facing up inside the inner wall is floor -> planar
    r_wall = np.percentile(fr[wall], 5) if wall.sum() > 50 else 0.0
    top = up & ((fc[:, 2] > H - band) | (fr < 0.9 * R) | (fr < r_wall))
    bot = down & ((fc[:, 2] < band) | (fr < 0.9 * R)) & ~top
    vert_inner = (fr < 0.85 * R) & ~up & ~down          # bung walls, bosses: map from the nearer head
    top |= vert_inner & (fc[:, 2] > 0.75 * H)
    bot |= vert_inner & (fc[:, 2] < 0.25 * H) & ~top
    rest = ~(top | bot)
    interior = rest & (radial < -0.3)
    side = rest & ~interior
    assert (side.astype(int) + interior + top + bot == 1).all()
    return {"side": side, "interior": interior, "top": top, "bottom": bot}


def cyl_uv(mesh, classes, H, D):
    """faceVarying st: cylindrical (side: u = arc fraction, v = z/H; interior mirrored),
    planar from above for top, mirrored planar for bottom (keeps tangent frames right-handed)."""
    P = mesh.vertices[mesh.faces]
    u = ((np.arctan2(P[..., 1], P[..., 0]) - THETA_SEAM) / (2 * math.pi)) % 1.0
    wrap = (u.max(1) - u.min(1)) > 0.5
    u[wrap] = np.where(u[wrap] < 0.5, u[wrap] + 1.0, u[wrap])
    st = np.zeros(P.shape[:2] + (2,))
    s, i, t, b = (classes[k][:, None] for k in ("side", "interior", "top", "bottom"))
    st[..., 0] = np.where(s, u, np.where(i, 1.0 - u, np.where(t, P[..., 0] / D + 0.5, 0.5 - P[..., 0] / D)))
    st[..., 1] = np.where(s | i, P[..., 2] / H, P[..., 1] / D + 0.5)
    return st


def box_uv(mesh, tile_m, offset=(0.0, 0.0, 0.0)):
    """Box (tri-planar by dominant normal) projection in metres / tile_m, right-handed per face."""
    P = mesh.vertices[mesh.faces] + np.asarray(offset)
    fn = mesh.face_normals
    ax = np.abs(fn).argmax(1)
    sg = np.sign(fn[np.arange(len(fn)), ax])
    x, y, z = P[..., 0], P[..., 1], P[..., 2]
    sgc = sg[:, None]
    u = np.where((ax == 0)[:, None], sgc * y, np.where((ax == 1)[:, None], -sgc * x, sgc * x))
    v = np.where((ax == 2)[:, None], y, z)
    return np.stack([u, v], -1) / tile_m


def radial_profile(V, z_bins, H):
    """Median radius of vertices per z bin (bin i spans z = H*i/n..), gaps interpolated."""
    r = np.linalg.norm(V[:, :2], axis=1)
    idx = np.clip((V[:, 2] / H * z_bins).astype(int), 0, z_bins - 1)
    order = np.argsort(idx)
    idx, r = idx[order], r[order]
    uniq, start = np.unique(idx, return_index=True)
    med = np.array([np.median(g) for g in np.split(r, start[1:])])
    return np.interp(np.arange(z_bins), uniq, med)


def height_profile(V, r_bins, Rmax):
    """Median z of vertices per radius bin, gaps interpolated."""
    r = np.linalg.norm(V[:, :2], axis=1)
    idx = np.clip((r / Rmax * r_bins).astype(int), 0, r_bins - 1)
    order = np.argsort(idx)
    idx, z = idx[order], V[order, 2]
    uniq, start = np.unique(idx, return_index=True)
    med = np.array([np.median(g) for g in np.split(z, start[1:])])
    return np.interp(np.arange(r_bins), uniq, med)


# ------------------------------------------------------------------ USD
def new_stage(path, root_name, kind=Kind.Tokens.component):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    if os.path.exists(path):
        os.remove(path)
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, f"/{root_name}")
    stage.SetDefaultPrim(root.GetPrim())
    if kind:
        Usd.ModelAPI(root).SetKind(kind)
    return stage, root


def add_mesh(stage, path, mesh, st, normals=None, subsets=None, material=None):
    """mesh: trimesh (metres). st: (nf,3,2). subsets: {name: (face_mask, UsdShade.Material)}."""
    m = UsdGeom.Mesh.Define(stage, path)
    V, F = mesh.vertices, mesh.faces
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(V.astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(F)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(F.ravel().tolist()))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
    m.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*V.min(0)), Gf.Vec3f(*V.max(0))]))
    if normals is None:
        normals = corner_normals(mesh)
    m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals.reshape(-1, 3).astype(np.float32)))
    m.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                         UsdGeom.Tokens.faceVarying).Set(
        Vt.Vec2fArray.FromNumpy(st.reshape(-1, 2).astype(np.float32)))
    api = UsdShade.MaterialBindingAPI.Apply(m.GetPrim())
    if material is not None:
        api.Bind(material)
    if subsets:
        first = None
        for name, (mask, mat) in subsets.items():
            idx = np.flatnonzero(mask)
            if len(idx) == 0:
                continue
            sub = UsdGeom.Subset.CreateGeomSubset(m, name, UsdGeom.Tokens.face, Vt.IntArray(idx.tolist()),
                                                  UsdShade.Tokens.materialBind)
            UsdShade.MaterialBindingAPI.Apply(sub.GetPrim()).Bind(mat)
            first = first or mat
        UsdGeom.Subset.SetFamilyType(m, UsdShade.Tokens.materialBind, UsdGeom.Tokens.partition)
        if material is None and first is not None:
            api.Bind(first)
    return m


def pbr_material(stage, path, tex, rel_to, wrap=("repeat", "clamp")):
    """UsdPreviewSurface driven by albedo (sRGB), ORM (raw: occlusion/roughness/metallic) and
    an OpenGL tangent-space normal map. tex: dict from texgen.Layers.save (absolute paths)."""
    mat = UsdShade.Material.Define(stage, path)
    pbr = UsdShade.Shader.Define(stage, f"{path}/PBR")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)
    st = UsdShade.Shader.Define(stage, f"{path}/st")
    st.CreateIdAttr("UsdPrimvarReader_float2")
    st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    st_out = st.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    def texture(name, file, cs):
        t = UsdShade.Shader.Define(stage, f"{path}/{name}")
        t.CreateIdAttr("UsdUVTexture")
        t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(
            "./" + os.path.relpath(file, rel_to).replace(os.sep, "/"))
        t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(cs)
        t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set(wrap[0])
        t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set(wrap[1])
        t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
        return t

    alb = texture("Albedo", tex["albedo"], "sRGB")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
        alb.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    orm = texture("ORM", tex["orm"], "raw")
    for inp, ch in (("occlusion", "r"), ("roughness", "g"), ("metallic", "b")):
        pbr.CreateInput(inp, Sdf.ValueTypeNames.Float).ConnectToSource(
            orm.CreateOutput(ch, Sdf.ValueTypeNames.Float))
    nrm = texture("Normal", tex["normal"], "raw")
    nrm.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
    nrm.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
    pbr.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
        nrm.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def physics_material(stage, path, static_f, dynamic_f, restitution):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    return mat


def bind_physics_material(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat, UsdShade.Tokens.weakerThanDescendants, "physics")


def rigid_body(prim, mass):
    UsdPhysics.RigidBodyAPI.Apply(prim)
    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))


def mesh_collider(prim, approx=UsdPhysics.Tokens.convexHull):
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(approx)


def box_collider(stage, path, center, size, yaw_deg=0.0):
    """Invisible (guide) box collision shape."""
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.CreatePurposeAttr(UsdGeom.Tokens.guide)
    x = UsdGeom.Xformable(c)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    if yaw_deg:
        x.AddRotateZOp().Set(float(yaw_deg))
    x.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    c.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)]))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def ring_colliders(stage, parent, r_in, thickness, z0, z1, n=24):
    """Cylindrical wall from n boxes whose inner faces form an n-gon of inradius r_in."""
    UsdGeom.Xform.Define(stage, parent)
    w = 2 * (r_in + thickness) * math.tan(math.pi / n) * 1.02
    for k in range(n):
        a = 2 * math.pi * k / n
        rc = r_in + thickness / 2
        box_collider(stage, f"{parent}/wall_{k:02d}", (rc * math.cos(a), rc * math.sin(a), (z0 + z1) / 2),
                     (thickness, w, z1 - z0), math.degrees(a))
