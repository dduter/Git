"""Build the remaining reference-sheet containers as Isaac Sim USD assets (metres, Z-up,
origin at the bottom centre, PBR textures, rigid body + colliders + physics material):

  2. 320 L overpack drum   D713 x H955 mm, open head, separate lever-ring lid      assets/overpack_320l/
  3. HIC (high integrity container), ~750 L inner, bolted stainless flange lid           assets/hic/
  4. 16-pack concrete disposal container  2.73 x 2.73 x 1.14 m, open top           assets/concrete_container_16/

usage: python build_containers.py [ROOT] [--only overpack,hic,concrete] [--seed 11]
"""
import argparse
import math
import os
import sys

import numpy as np
import trimesh
from pxr import Gf, UsdGeom, UsdPhysics, UsdShade, Vt
from shapely.geometry import Point, box as sbox

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # sibling modules (works under python -I)
import cylasset  # noqa: E402
import texgen as tg  # noqa: E402
import usdkit as uk  # noqa: E402

MM = 1e-3


def revolve(profile_mm, sections=192):
    m = trimesh.creation.revolve(np.asarray(profile_mm, float) * MM, sections=sections)
    if m.volume < 0:
        m.invert()
    return m


def union(parts):
    return trimesh.boolean.union(parts, engine="manifold")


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


def tile_part(stage, path, mesh, tex, tile_m, out_dir, mat_path, offset=(0, 0, 0)):
    mat = uk.pbr_material(stage, mat_path, tex, out_dir, ("repeat", "repeat"))
    return uk.add_mesh(stage, path, mesh, uk.box_uv(mesh, tile_m, offset), material=mat)


def save(stage, path):
    stage.GetRootLayer().Save()
    print(f"wrote {path}")


# ================================================================== 320 L overpack
def overpack(root_dir, rng):
    out = os.path.join(root_dir, "assets", "overpack_320l")
    H, RB, RH = 955.0, 350.0, 356.5
    prof = [(0, 10), (338, 10), (344, 6), (348, 0), (352, 0), (354, 3), (354, 14), (352, 18), (RB, 22)]
    prof += bead(RB, 105) + w_hoop(RB, RH, H / 3) + w_hoop(RB, RH, 2 * H / 3) + bead(RB, 850)
    prof += [(RB, 935), (352, 941), (357, 946), (357, 952), (354, H), (349, H), (346, 951), (347, 945),
             (347, 16), (344, 13), (0, 13)]
    body = revolve(prof)
    spec = dict(paint=(222, 142, 40), paint_rough=0.4, wear=0.4, dirt=0.4, rust=0.15,
                side=dict(res=(4096, 2048)), interior=dict(res=(2048, 1024)), top=dict(res=2048),
                bottom=dict(res=1024))
    name = "Overpack320L"
    path = os.path.join(out, f"{name}.usda")
    stage, root = uk.new_stage(path, name)
    geom, info = cyl_part(stage, f"/{name}/geom", body, spec, out, f"/{name}/Looks", "overpack", rng)
    uk.rigid_body(root.GetPrim(), 38.0)
    col = f"/{name}/collision"
    UsdGeom.Xform.Define(stage, col)
    c = UsdGeom.Cylinder.Define(stage, f"{col}/floor")
    c.CreateRadiusAttr(0.352)
    c.CreateHeightAttr(0.013)
    c.CreateAxisAttr("Z")
    c.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(-0.352, -0.352, -0.0065), Gf.Vec3f(0.352, 0.352, 0.0065)]))
    c.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.0065))
    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    uk.ring_colliders(stage, col, 0.347, 0.012, 0.0, H * MM, n=32)
    steel = uk.physics_material(stage, f"/{name}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1)
    uk.bind_physics_material(root.GetPrim(), steel)
    save(stage, path)
    print(f"  overpack: OD {2 * RH:.0f} mm over hoops, H {H:.0f} mm, inner D {2 * 347:.0f} mm, "
          f"inner volume {math.pi * 0.347 ** 2 * (H - 13) * MM * 1000:.0f} L, faces {info['counts']}")

    # lid (separate rigid body): lever-lock ring lid, local z=0 at the lip bottom
    lp = [(0, 20), (288, 20), (294, 23), (318, 23), (324, 20), (342, 20), (346, 24), (361, 24), (364, 21),
          (364, 3), (361, 0), (359, 0), (358, 3), (358, 14), (0, 14)]
    lid = revolve(lp)
    lspec = dict(paint=(222, 142, 40), paint_rough=0.4, wear=0.35, dirt=0.35, rust=0.1,
                 side=dict(res=(2048, 128), bands=[(-1.0, 1.0, "black")], weld_seam=False),
                 top=dict(res=2048, black_outside=0.342), bottom=dict(res=1024, black_outside=0.342))
    lname = "Overpack320L_Lid"
    lpath = os.path.join(out, f"{lname}.usda")
    stage, root = uk.new_stage(lpath, lname)
    geom, info = cyl_part(stage, f"/{lname}/geom", lid, lspec, out, f"/{lname}/Looks", "overpack_lid", rng)
    uk.rigid_body(root.GetPrim(), 6.5)
    uk.mesh_collider(geom.GetPrim())
    uk.bind_physics_material(geom.GetPrim(),
                             uk.physics_material(stage, f"/{lname}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1))
    save(stage, lpath)


# ================================================================== HIC
def hex_bolt(x, y, z, af, h, washer_d, washer_t, yaw):
    w = trimesh.creation.cylinder(radius=washer_d / 2, height=washer_t, sections=32)
    w.apply_translation([0, 0, washer_t / 2])
    hx = trimesh.creation.cylinder(radius=af / math.sqrt(3), height=h, sections=6)
    hx.apply_translation([0, 0, washer_t + h / 2])
    ch = trimesh.creation.cylinder(radius=af / 2 * 0.98, height=h * 0.12, sections=32)   # chamfered crown
    ch.apply_translation([0, 0, washer_t + h + h * 0.06 - 0.0001])
    b = trimesh.util.concatenate([w, hx, ch])
    b.apply_transform(trimesh.transformations.rotation_matrix(yaw, [0, 0, 1]))
    b.apply_translation([x, y, z])
    return b


def hic(root_dir, rng):
    out = os.path.join(root_dir, "assets", "hic")
    name = "HIC_750L"
    path = os.path.join(out, f"{name}.usda")
    stage, root = uk.new_stage(path, name)
    looks = f"/{name}/Looks"

    bprof = [(0, 0), (470, 0), (490, 4), (500, 20), (500, 1088), (508, 1100), (550, 1100), (552, 1103),
             (552, 1137), (550, 1140), (0, 1140)]
    body = revolve(bprof)
    bspec = dict(paint=(72, 74, 77), paint_rough=0.56, wear=0.3, dirt=0.4, rust=0.08,
                 side=dict(res=(4096, 2048), mottle=0.08, peel_um=20, cast=0.12e-3, weld_seam=False,
                           labels=[(0.25, 0.64, 0.24, 0.30, ("RADIOACTIVE", "MATERIAL"))]),
                 top=dict(res=1024), bottom=dict(res=1024))
    gb, ib = cyl_part(stage, f"/{name}/body", body, bspec, out, f"{looks}/Body", "hic_body", rng)

    lprof = [(0, 1246), (115, 1246), (115, 1232), (85, 1232), (85, 1210), (430, 1196), (520, 1192),
             (548, 1190), (552, 1186), (552, 1144), (550, 1140), (0, 1140)]
    lid = revolve(lprof)
    lspec = dict(wear=0.2, dirt=0.3, side=dict(res=(4096, 256), kind="stainless"),
                 top=dict(res=2048, kind="stainless_turned"), bottom=dict(res=512, kind="stainless_turned"))
    gl, il = cyl_part(stage, f"/{name}/lid", lid, lspec, out, f"{looks}/Lid", "hic_lid", rng)

    bolts = []
    for k in range(24):
        a = 2 * math.pi * (k + 0.5) / 24
        bolts.append(hex_bolt(0.528 * math.cos(a), 0.528 * math.sin(a), 1.1895, 0.046, 0.019, 0.056, 0.004,
                              rng.uniform(0, math.pi)))
    for k in range(8):
        a = 2 * math.pi * (k + 0.5) / 8
        bolts.append(hex_bolt(0.095 * math.cos(a), 0.095 * math.sin(a), 1.2455, 0.024, 0.010, 0.030, 0.003,
                              rng.uniform(0, math.pi)))
    bolts = trimesh.util.concatenate(bolts)
    lugs = []
    for y in (-0.38, 0.38):
        poly = sbox(-80, 0, 80, 70).union(Point(0, 70).buffer(80, 32)).difference(Point(0, 70).buffer(30, 32))
        e = trimesh.creation.extrude_polygon(poly, 30)
        v = e.vertices.copy() * MM
        e.vertices = np.stack([v[:, 2] - 0.015, v[:, 0] + y, v[:, 1] + 1.194], 1)   # (x,y,z)->(z,x,y): proper rotation
        lugs.append(e)
    lugs = trimesh.util.concatenate(lugs)
    tex = tg.stainless_tile(os.path.join(out, "textures", "stainless_brushed"), rng)
    tile_part(stage, f"/{name}/bolts", bolts, tex, 0.25, out, f"{looks}/Stainless")
    mat = UsdShade.Material(stage.GetPrimAtPath(f"{looks}/Stainless"))
    uk.add_mesh(stage, f"/{name}/lugs", lugs, uk.box_uv(lugs, 0.25), material=mat)

    uk.rigid_body(root.GetPrim(), 1400.0)
    uk.mesh_collider(gb.GetPrim())
    uk.mesh_collider(gl.GetPrim())
    uk.bind_physics_material(root.GetPrim(), uk.physics_material(stage, f"/{name}/PhysicsMaterials/Steel", 0.45, 0.35, 0.05))
    save(stage, path)
    vol = math.pi * 0.47 ** 2 * (1.14 - 0.06) * 1000
    print(f"  HIC: body D1000 / flange D1104, height {lugs.bounds[1][2] * 1000:.0f} mm incl. lugs, "
          f"inner volume ~{vol:.0f} L (30 mm wall, 60 mm base), 24x M30 + 8x M16 bolts")


# ================================================================== concrete 16-pack
def edge_cut(center, length, axis, c=0.02):
    """45 deg prism removing a c x c chamfer along an edge parallel to `axis`."""
    s = c * math.sqrt(2)
    b = trimesh.creation.box(extents=[s, s, length])
    if axis == "x":
        b.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 1, 0]))
        b.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 4, [1, 0, 0]))
    elif axis == "y":
        b.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
        b.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 4, [0, 1, 0]))
    else:
        b.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 4, [0, 0, 1]))
    b.apply_translation(center)
    return b


def cbox(x0, y0, z0, x1, y1, z1):
    """Axis-aligned box between two corners (any order)."""
    lo, hi = np.minimum([x0, y0, z0], [x1, y1, z1]), np.maximum([x0, y0, z0], [x1, y1, z1])
    b = trimesh.creation.box(extents=hi - lo)
    b.apply_translation((lo + hi) / 2)
    return b


CONCRETE = dict(outer=2.73, height=1.14, wall=0.12, floor_top=0.20, foot_h=0.10, foot=0.42)


def concrete(root_dir, rng):
    out = os.path.join(root_dir, "assets", "concrete_container_16")
    name = "ConcreteContainer16"
    path = os.path.join(out, f"{name}.usda")
    stage, root = uk.new_stage(path, name)
    looks = f"/{name}/Looks"
    A, Hc, t, zf, fh, fw = (CONCRETE[k] for k in ("outer", "height", "wall", "floor_top", "foot_h", "foot"))
    h = A / 2
    parts = [cbox(-h, -h, fh, h, h, Hc)]
    for x in (-h + fw / 2, 0, h - fw / 2):
        for y in (-h + fw / 2, 0, h - fw / 2):
            parts.append(cbox(x - fw / 2, y - fw / 2, 0, x + fw / 2, y + fw / 2, fh + 0.01))
    body = union(parts)
    cuts = [cbox(-h + t, -h + t, zf, h - t, h - t, Hc + 0.1)]
    cs, ch = 0.20, 0.14                                   # corner casting pocket
    for sx in (-1, 1):
        for sy in (-1, 1):
            cuts.append(cbox(sx * (h - cs), sy * (h - cs), Hc - ch, sx * (h + 0.01), sy * (h + 0.01), Hc + 0.1))
            cuts.append(edge_cut((sx * h, sy * h, (fh + Hc) / 2), Hc, "z"))
    for s in (-1, 1):
        cuts += [edge_cut((0, s * h, Hc), A, "x"), edge_cut((s * h, 0, Hc), A, "y"),
                 edge_cut((0, s * (h - t), Hc), A - 2 * t, "x"), edge_cut((s * (h - t), 0, Hc), A - 2 * t, "y"),
                 edge_cut((0, s * h, fh), A, "x", 0.012), edge_cut((s * h, 0, fh), A, "y", 0.012)]
    body = diff(body, cuts)
    tex = tg.concrete_tile(os.path.join(out, "textures", "concrete"), rng, tile_m=1.365)
    gb = tile_part(stage, f"/{name}/body", body, tex, 1.365, out, f"{looks}/Concrete")

    castings = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            cb = cbox(sx * (h - cs), sy * (h - cs), Hc - ch, sx * h, sy * h, Hc + 0.004)
            xc, yc = sx * (h - cs / 2), sy * (h - cs / 2)
            holes = [cbox(xc - 0.05, yc - 0.03, Hc - 0.05, xc + 0.05, yc + 0.03, Hc + 0.1),       # top aperture
                     cbox(sx * (h - 0.06), yc - 0.04, Hc - 0.09, sx * (h + 0.05), yc + 0.04, Hc - 0.04),  # x face
                     cbox(xc - 0.04, sy * (h - 0.06), Hc - 0.09, xc + 0.04, sy * (h + 0.05), Hc - 0.04)]  # y face
            castings.append(diff(cb, holes))
    castings = trimesh.util.concatenate(castings)
    ctex = tg.painted_dark_steel_tile(os.path.join(out, "textures", "casting"), rng)
    tile_part(stage, f"/{name}/corner_castings", castings, ctex, 0.4, out, f"{looks}/CastSteel")

    uk.rigid_body(root.GetPrim(), round(body.volume * 2400.0))     # reinforced concrete ~2400 kg/m3
    col = f"/{name}/collision"
    UsdGeom.Xform.Define(stage, col)
    uk.box_collider(stage, f"{col}/slab", (0, 0, (fh + zf) / 2), (A, A, zf - fh))
    for s in (-1, 1):
        uk.box_collider(stage, f"{col}/wall_x{'p' if s > 0 else 'n'}",
                        (0, s * (h - t / 2), (zf + Hc) / 2), (A, t, Hc - zf))
        uk.box_collider(stage, f"{col}/wall_y{'p' if s > 0 else 'n'}", (s * (h - t / 2), 0, (zf + Hc) / 2),
                        (t, A - 2 * t, Hc - zf))
    k = 0
    for x in (-h + fw / 2, 0, h - fw / 2):
        for y in (-h + fw / 2, 0, h - fw / 2):
            uk.box_collider(stage, f"{col}/foot_{k}", (x, y, fh / 2), (fw, fw, fh))
            k += 1
    uk.bind_physics_material(root.GetPrim(), uk.physics_material(stage, f"/{name}/PhysicsMaterials/Concrete", 0.7, 0.6, 0.05))
    save(stage, path)
    print(f"  concrete: {A} x {A} x {Hc} m, wall {t} m, cavity {A - 2 * t:.2f} x {A - 2 * t:.2f} x {Hc - zf:.2f} m, "
          f"concrete volume {body.volume:.2f} m3 (~{body.volume * 2400:.0f} kg at 2400 kg/m3)")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument("--only", default="overpack,hic,concrete")
    ap.add_argument("--seed", type=int, default=11)
    a = ap.parse_args()
    np.seterr(all="ignore")          # spurious Accelerate fp flags in matmul; results are asserted finite
    rng = np.random.default_rng(a.seed)
    for k in a.only.split(","):
        {"overpack": overpack, "hic": hic, "concrete": concrete}[k](a.root, rng)


if __name__ == "__main__":
    main()
