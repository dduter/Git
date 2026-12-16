"""Shared pieces of the container builders in this folder: revolved steel shells with generated PBR
textures (cylasset.py, texgen.py), boolean cuts, and invisible collision shapes.

Units: profiles are (radius, z) in millimetres, everything written to USD is in metres.
"""
import os
import sys

import numpy as np
import trimesh
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # sibling modules (works under python -I)
import cylasset  # noqa: E402
import usdkit as uk  # noqa: E402

MM = 1e-3


def revolve(profile_mm, sections=192):
    m = trimesh.creation.revolve(np.asarray(profile_mm, float) * MM, sections=sections)
    if m.volume < 0:
        m.invert()
    return m


def diff(a, parts):
    return trimesh.boolean.difference([a] + list(parts), engine="manifold")


def w_hoop(r_body, r_hoop, zc):
    return [(r_body, zc - 16), (r_hoop, zc - 10), (r_hoop, zc - 6), (r_hoop - 4.5, zc - 1),
            (r_hoop - 4.5, zc + 1), (r_hoop, zc + 6), (r_hoop, zc + 10), (r_body, zc + 16)]


def bead(r_body, zc, h=3.0):
    return [(r_body, zc - 8), (r_body + h, zc - 4), (r_body + h, zc + 4), (r_body, zc + 8)]


def cyl_part(stage, path, mesh, spec, out_dir, looks, prefix, rng):
    H = mesh.bounds[1][2] - mesh.bounds[0][2]
    z0 = mesh.bounds[0][2]
    D = 2 * np.linalg.norm(mesh.vertices[:, :2], axis=1).max()
    local = mesh.copy()
    local.apply_translation([0, 0, -z0])                 # texturing works on z in [0, H]
    subsets, info = cylasset.texture_and_bind(stage, local, H, D, spec, os.path.join(out_dir, "textures"),
                                              out_dir, looks, prefix, rng)
    st = uk.cyl_uv(local, uk.cyl_classify(local, H, D / 2), H, D)
    return uk.add_mesh(stage, path, mesh, st, subsets=subsets), info


def save(stage, path):
    stage.GetRootLayer().Save()
    print(f"wrote {path}")


def flat_material(stage, path, rgb, rough, metal):
    mat = UsdShade.Material.Define(stage, path)
    pbr = UsdShade.Shader.Define(stage, f"{path}/PBR")
    pbr.CreateIdAttr("UsdPreviewSurface")
    pbr.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    pbr.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    pbr.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    mat.CreateSurfaceOutput().ConnectToSource(pbr.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def cyl_collider(stage, path, r, z0, z1):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(r)
    c.CreateHeightAttr(z1 - z0)
    c.CreateAxisAttr("Z")
    c.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-r, -r, -(z1 - z0) / 2), Gf.Vec3f(r, r, (z1 - z0) / 2)]))
    c.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0, 0, (z0 + z1) / 2))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def convex_collider(stage, path, points):
    """Invisible (guide) convex collision shape: the hull of `points` (metres)."""
    hull = trimesh.convex.convex_hull(np.asarray(points, float))
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(hull.vertices.astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(hull.faces)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray(hull.faces.ravel().tolist()))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*hull.vertices.min(0)), Gf.Vec3f(*hull.vertices.max(0))]))
    m.CreatePurposeAttr(UsdGeom.Tokens.guide)
    uk.mesh_collider(m.GetPrim())
    return m
