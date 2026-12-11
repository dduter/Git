"""Damaged variants of the 200 L drum, built from the same profile as the intact asset.

  DentSide    forklift-tine impact: flat-bottomed 38 mm dent at the lower hoop + crease, small round dent
  CrushedTop  dropped on its rim: rim flattened to a chord, pushed down/in, lid edge bent, folds below
  Buckled     stacking overload: diamond buckles between the hoops, 55 mm shorter, top leaning ~3 deg
  Squashed    lateral crush: oval section, +X face (with the sign) pressed flat

The profile is resampled (6 mm) so the shell can bend. UVs come from the rest shape, so the paint
deforms with the metal; strain (face rotation + stretch) is rasterised into UV space and drives
cracked/flaked paint, scrapes and dirt at the damage. Output per variant: USD (rigid body,
convex hull, physics material), deformed STL (mm) and a preview; plus a line-up scene.

usage: python make_damaged_drums.py [ROOT] [--only DentSide,CrushedTop,Buckled,Squashed]
"""
import argparse
import math
import os
import sys

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFilter
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # sibling modules (works under python -I)
import cylasset  # noqa: E402
import make_drum_stl as mds  # noqa: E402
import texgen as tg  # noqa: E402
import usdkit as uk  # noqa: E402

H = mds.H * 1e-3
F32 = np.float32


# ------------------------------------------------------------------ rest mesh
def resample(profile, max_seg):
    out = [profile[0]]
    for a, b in zip(profile[:-1], profile[1:]):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / max_seg)))
        out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(out)


def rest_mesh(max_seg=6.0, sections=224):
    body = trimesh.creation.revolve(resample(mds.profile(), max_seg), sections=sections)
    if body.volume < 0:
        body.invert()
    parts = [body] + mds.bung(60, 205, 72, 58) + mds.bung(120, 215, 44, 32) + mds.bolt_lug()
    m = trimesh.boolean.union(parts, engine="manifold")
    m.apply_scale(1e-3)
    return m


# ------------------------------------------------------------------ deformation helpers
def cyl(V):
    return np.hypot(V[:, 0], V[:, 1]), np.arctan2(V[:, 1], V[:, 0]), V[:, 2]


def angdiff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def bump(x):
    """1 at 0, 0 at |x|>=1, smooth."""
    x = np.clip(np.abs(x), 0, 1)
    return (1 - x * x) ** 2


def rhat(V):
    r = np.maximum(np.hypot(V[:, 0], V[:, 1]), 1e-9)
    return np.stack([V[:, 0] / r, V[:, 1] / r], 1)


def push_in(out, V, d):
    out[:, :2] -= rhat(V) * d[:, None]


def dent_side(V):
    r, th, z = cyl(V)
    out = V.copy()
    shell = tg.smoothstep(0.22, 0.26, r)
    # forklift tine: wide, flat-bottomed (superellipse) dent across the lower hoop, crease along its edge
    s, t = angdiff(th, math.radians(28)) * r / 0.13, (z - 0.315) / 0.075
    rho = (np.abs(s) ** 3 + np.abs(t) ** 3) ** (1 / 3)
    g = 1 - tg.smoothstep(0.45, 1.0, rho)
    g += 0.18 * np.exp(-((t - 0.55) / 0.08) ** 2) * (1 - tg.smoothstep(0.7, 1.05, np.abs(s)))
    push_in(out, V, 0.038 * g * shell)
    # second, round dent (struck by another drum's chime)
    s, t = angdiff(th, math.radians(205)) * r / 0.075, (z - 0.64) / 0.075
    push_in(out, V, 0.02 * bump(np.hypot(s, t)) * shell)
    return out


def crushed_top(V):
    r, th, z = cyl(V)
    out = V.copy()
    th0 = math.radians(40)
    wa = bump(angdiff(th, th0) / math.radians(58))
    wz = bump((H - z) / 0.26)
    wr = tg.smoothstep(0.05, 0.26, r)
    w = wa * wz * wr
    # rim that hit the floor becomes a straight chord
    proj = V[:, 0] * math.cos(th0) + V[:, 1] * math.sin(th0)
    chord = 0.300 * math.cos(math.radians(30))
    rim = tg.smoothstep(H - 0.09, H - 0.02, z) * tg.smoothstep(0.2, 0.28, r)
    flat = np.clip(proj - chord, 0, None) * rim * bump(angdiff(th, th0) / math.radians(40))
    out[:, 0] -= flat * math.cos(th0)
    out[:, 1] -= flat * math.sin(th0)
    out[:, 2] -= 0.052 * w ** 1.5
    push_in(out, V, 0.028 * w ** 1.2)
    fold = 0.007 * np.sin((H - z) / 0.034 * math.pi) * w * tg.smoothstep(0.02, 0.05, H - z) * (r > 0.25)
    push_in(out, V, fold)
    return out


def buckled(V):
    r, th, z = cyl(V)
    out = V.copy()
    z0, z1, dh = 0.335, 0.565, 0.055
    t = np.clip((z - z0) / (z1 - z0), 0, 1)
    out[:, 2] = np.where(z <= z0, z, np.where(z >= z1, z - dh, z0 + (z - z0) * (1 - dh / (z1 - z0))))
    env = np.sin(math.pi * t) * (r > 0.24)
    ph = 0.7
    dr = (0.024 * env * np.cos(5 * th + ph) + 0.011 * np.sin(2 * math.pi * t) * np.cos(5 * th + ph + math.pi / 2)
          * (r > 0.24) + 0.010 * env)
    out[:, :2] += rhat(V) * dr[:, None]
    a = math.radians(3.0) * t                      # top section leans, pivot at the band bottom
    x, zz = out[:, 0], out[:, 2] - z0
    out[:, 0], out[:, 2] = x * np.cos(a) + zz * np.sin(a), -x * np.sin(a) + zz * np.cos(a) + z0
    return out


def squashed(V):
    r, th, z = cyl(V)
    out = V.copy()
    w = np.sin(math.pi * np.clip(z / H, 0, 1)) ** 1.2
    k = 0.13
    out[:, 0] = V[:, 0] * (1 - k * w)
    out[:, 1] = V[:, 1] * (1 + 0.55 * k * w)
    xf = 0.2835 * (1 - k * w) - 0.065 * w          # crushing plate on +X
    a, b, s = out[:, 0], xf, 0.008
    smin = -s * np.logaddexp(-a / s, -b / s)
    out[:, 0] = np.where(a > 0, np.minimum(a, smin + (a - smin) * (1 - w)), a)
    return out


VARIANTS = {"DentSide": (dent_side, 21), "CrushedTop": (crushed_top, 22),
            "Buckled": (buckled, 23), "Squashed": (squashed, 24)}


# ------------------------------------------------------------------ strain -> UV-space wear map
def face_strain(rest, deformed):
    """0..1 paint damage per face: sharp bending (change of the dihedral angle to neighbours, i.e.
    creases and dent rims), strong total rotation, and membrane stretch. Smooth ovalisation scores low."""
    n0, n1 = rest.face_normals, deformed.face_normals
    rot = np.degrees(np.arccos(np.clip((n0 * n1).sum(1), -1, 1)))
    adj = rest.face_adjacency
    dih0 = np.degrees(rest.face_adjacency_angles)
    c = np.clip((n1[adj[:, 0]] * n1[adj[:, 1]]).sum(1), -1, 1)
    ddih = np.abs(np.degrees(np.arccos(c)) - dih0)
    crease = np.zeros(len(rest.faces))
    np.maximum.at(crease, adj[:, 0], ddih)
    np.maximum.at(crease, adj[:, 1], ddih)
    l0 = np.linalg.norm(rest.vertices[rest.faces[:, [1, 2, 0]]] - rest.vertices[rest.faces], axis=2)
    l1 = np.linalg.norm(deformed.vertices[rest.faces[:, [1, 2, 0]]] - deformed.vertices[rest.faces], axis=2)
    stretch = np.abs(l1 / np.maximum(l0, 1e-9) - 1).max(1)
    s = np.maximum.reduce([tg.smoothstep(1.2, 6.0, crease), 0.35 * tg.smoothstep(14.0, 35.0, rot),
                           0.6 * tg.smoothstep(0.06, 0.15, stretch)])
    return 0.6 * s ** 1.5            # paint mostly holds on smooth dents; cracks and flakes on creases


def uv_raster(st, faces_mask, values, W, Hp, wrap_u, down=4, blur=2.5):
    w, h = max(W // down, 8), max(Hp // down, 8)
    img = Image.new("L", (w, h), 0)
    d = ImageDraw.Draw(img)
    idx = np.flatnonzero(faces_mask & (values > 0.02))
    idx = idx[np.argsort(values[idx])]                 # higher strain drawn last
    for f in idx:
        pts = np.stack([st[f, :, 0] * w, (1 - st[f, :, 1]) * h], 1)
        v = int(values[f] * 255)
        for sh in ((0, -w) if wrap_u else (0,)):
            d.polygon([(x + sh, y) for x, y in pts], fill=v)
    img = img.filter(ImageFilter.GaussianBlur(blur)).resize((W, Hp), Image.BILINEAR)
    return np.asarray(img, F32) / 255


# ------------------------------------------------------------------ build
def build_variant(root, name, fn, seed, rest, cls, st, H_, D):
    out_dir = os.path.join(root, "assets", "drum_200l_damaged")
    asset = f"Drum200L_Damaged_{name}"
    V = fn(rest.vertices)
    deformed = trimesh.Trimesh(V, rest.faces, process=False)
    strain = face_strain(rest, deformed)
    spec = dict(paint=(233, 174, 22), paint_rough=0.38, wear=0.55, dirt=0.55, rust=0.28,
                side=dict(res=(4096, 2048), bands=[(H_ - 0.032, H_ + 1, "black")],
                          signs=[(0.25, H_ / 2, 0.22), (0.75, H_ / 2, 0.22)]),
                top=dict(res=2048), bottom=dict(res=1024))
    fc = rest.triangles_center
    mid = cls["side"] & (np.abs(fc[:, 2] - H_ / 2) < 0.1 * H_)
    spec["top"]["black_outside"] = float(np.median(np.linalg.norm(fc[mid][:, :2], axis=1))) - 0.004
    spec["side"]["extra_wear"] = uv_raster(st, cls["side"], strain, 4096, 2048, True)
    spec["top"]["extra_wear"] = uv_raster(st, cls["top"], strain, 2048, 2048, False)
    spec["bottom"]["extra_wear"] = uv_raster(st, cls["bottom"], strain, 1024, 1024, False)

    path = os.path.join(out_dir, f"{asset}.usd")          # binary crate: ~120k tris
    stage, root_prim = uk.new_stage(path, asset)
    rng = np.random.default_rng(seed)
    subsets, _ = cylasset.texture_and_bind(stage, rest, H_, D, spec, os.path.join(out_dir, "textures"),
                                           out_dir, f"/{asset}/Looks", f"damaged_{name.lower()}", rng)
    geom = uk.add_mesh(stage, f"/{asset}/geom", deformed, st, normals=uk.corner_normals(deformed, 35.0),
                       subsets=subsets)
    uk.rigid_body(root_prim.GetPrim(), 20.0)
    uk.mesh_collider(geom.GetPrim(), UsdPhysics.Tokens.convexHull)
    uk.bind_physics_material(geom.GetPrim(),
                             uk.physics_material(stage, f"/{asset}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1))
    stage.GetRootLayer().Save()

    os.makedirs(os.path.join(out_dir, "source"), exist_ok=True)
    stl = deformed.copy()
    stl.apply_scale(1000.0)
    stl.export(os.path.join(out_dir, "source", f"{asset}.stl"))
    disp = np.linalg.norm(V - rest.vertices, axis=1)
    ext = deformed.extents * 1000
    print(f"{asset}: max displacement {disp.max() * 1000:.0f} mm, bbox {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm, "
          f"volume {deformed.volume * 1000:.1f} L (intact {rest.volume * 1000:.1f} L), "
          f"watertight={deformed.is_watertight}, damaged-paint faces {(strain > 0.3).sum()}")
    return path


def lineup(root, names):
    sdir = os.path.join(root, "usd")
    path = os.path.join(sdir, "drum_damage_lineup.usda")
    stage, _ = uk.new_stage(path, "World", kind=None)
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    xs, ys = np.arange(-6.0, 6.01, 1.0), np.arange(-3.0, 8.01, 1.0)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    verts = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1)
    ny = len(ys)
    faces = [f for i in range(len(xs) - 1) for j in range(ny - 1)
             for f in ([i * ny + j, (i + 1) * ny + j, (i + 1) * ny + j + 1], [i * ny + j, (i + 1) * ny + j + 1, i * ny + j + 1])]
    floor = trimesh.Trimesh(verts, faces, process=False)
    tex = {k: os.path.join(sdir, "textures", f"floor_{k}.jpg") for k in ("albedo", "orm", "normal")}
    if not all(os.path.exists(p) for p in tex.values()):
        tex = tg.floor_tile(os.path.join(sdir, "textures", "floor"), np.random.default_rng(5))
    mat = uk.pbr_material(stage, "/World/Looks/M_Floor", tex, sdir, ("repeat", "repeat"))
    UsdGeom.Xform.Define(stage, "/World/Ground")
    uk.add_mesh(stage, "/World/Ground/floor", floor, uk.box_uv(floor, 1.0), material=mat)
    uk.box_collider(stage, "/World/Ground/collider", (0, 2.5, -0.05), (12, 11, 0.1))
    UsdGeom.Xform.Define(stage, "/World/Lights")
    UsdLux.DomeLight.Define(stage, "/World/Lights/Dome").CreateIntensityAttr(1000.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(0.53)
    sv = np.array([0.55, -0.35, 0.76]) / np.linalg.norm([0.55, -0.35, 0.76])
    UsdGeom.Xformable(sun).AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*sv)).GetQuat()))
    items = [("Intact", "../assets/drum_200l/Drum200L_Radioactive.usda")] + \
            [(n, f"../assets/drum_200l_damaged/Drum200L_Damaged_{n}.usd") for n in names]
    for k, (n, ref) in enumerate(items):
        x = UsdGeom.Xform.Define(stage, f"/World/Drum_{n}")
        x.GetPrim().GetReferences().AddReference(ref)
        x.AddTranslateOp().Set(Gf.Vec3d(0, 0.85 * k, 0))
    stage.GetRootLayer().Save()
    print(f"wrote {path}")
    return path, len(items)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument("--only", default=",".join(VARIANTS))
    a = ap.parse_args()
    np.seterr(all="ignore")       # spurious Accelerate fp flags in matmul; results are asserted finite
    rest = rest_mesh()
    D = 2 * np.linalg.norm(rest.vertices[:, :2], axis=1).max()
    cls = uk.cyl_classify(rest, H, D / 2)
    st = uk.cyl_uv(rest, cls, H, D)
    print(f"rest mesh: {len(rest.faces)} tris (profile resampled every 6 mm, 224 sections), "
          f"bbox {np.round(rest.extents * 1000, 1)} mm, watertight={rest.is_watertight}")
    names = a.only.split(",")
    for n in names:
        fn, seed = VARIANTS[n]
        build_variant(a.root, n, fn, seed, rest, cls, st, H, D)
    lineup(a.root, names)


if __name__ == "__main__":
    main()
