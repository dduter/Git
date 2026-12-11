"""Convert a drum/barrel STL (any units, any up-axis) into an Isaac Sim ready USD asset:

  * real-world scale in metres (default: 200 L drum, height 0.884 m), Z-up, origin at bottom centre
  * physically based look: yellow enamel (orange peel, mottling), black closing ring, galvanised bungs,
    ISO 7010 W003 radiation sign centred on the side front (+X) and back (-X), vertical weld seam,
    paint worn to bare steel on rolling-hoop crests and rims, scratches, dents, light rust,
    floor grime, dust on the lid. Albedo + ORM + normal maps, UsdPreviewSurface (RTX).
  * rigid body + convex-hull collider + mass + steel physics material

STL carries no units, colour or UVs, so all of that is added here.

usage:
  python stl_to_isaac_usd.py drum.stl OUT_DIR [--height 0.884] [--diameter D] [--up auto|x|y|z] [--flip]
         [--mass 20] [--symbol-style triangle|trefoil] [--symbol 0.22] [--ring-band 0.032] [--lid-symbol 0]
         [--wear 0.45] [--dirt 0.45] [--rust 0.15] [--paint E9AE16] [--seed 7]
"""
import argparse
import math
import os
import sys

import numpy as np
import trimesh
from pxr import UsdPhysics

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # sibling modules (works under python -I)
import cylasset  # noqa: E402
import usdkit as uk  # noqa: E402


def detect_up_axis(ext):
    """The drum's axis is the one whose two companions have (nearly) equal extents."""
    best, best_diff = 2, 1e9
    for i in range(3):
        j, k = [a for a in range(3) if a != i]
        diff = abs(ext[j] - ext[k]) / max(ext[j], ext[k])
        if diff < best_diff:
            best, best_diff = i, diff
    return best


def to_z_up(mesh, up, flip):
    if up == 0:    # X -> Z
        mesh.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [0, 1, 0]))
    elif up == 1:  # Y -> Z
        mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [1, 0, 0]))
    if flip:
        mesh.apply_transform(trimesh.transformations.rotation_matrix(math.pi, [1, 0, 0]))


def guess_units(h):
    """Informational only: the height is always rescaled to --height."""
    for name, ref in [("mm, full size", 884), ("cm full size, or mm 1:10 scale model", 88.4),
                      ("m, full size", 0.884), ("inch, full size", 34.8)]:
        if 0.85 < h / ref < 1.15:
            return name
    return "unknown (rescaled by height)"


def normalise(mesh, height, diameter=None, up="auto", flip=False):
    """Z-up, shell centred on the axis, bottom at z=0, scaled to metres. Returns info dict."""
    src_ext = mesh.extents.copy()
    up_i = detect_up_axis(src_ext) if up == "auto" else "xyz".index(up)
    to_z_up(mesh, up_i, flip)
    lo, hi = mesh.bounds
    V = mesh.vertices
    band = V[np.abs(V[:, 2] - (lo[2] + hi[2]) / 2) < 0.2 * (hi[2] - lo[2])]   # shell only: ignores lugs
    c = (band[:, :2].min(0) + band[:, :2].max(0)) / 2
    mesh.apply_translation([-c[0], -c[1], -lo[2]])
    s = height / mesh.extents[2]
    r_max = np.linalg.norm(mesh.vertices[:, :2], axis=1).max()
    sxy = diameter / (2 * r_max) if diameter else s
    mesh.apply_transform(np.diag([sxy, sxy, s, 1.0]))
    return dict(src_ext=src_ext, up=up_i, s=s, sxy=sxy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("stl")
    ap.add_argument("out_dir")
    ap.add_argument("--name", default="Drum200L_Radioactive")
    ap.add_argument("--height", type=float, default=0.884, help="target height [m] (reference sheet: 884 mm)")
    ap.add_argument("--diameter", type=float, help="optional target max diameter [m] (non-uniform XY scale)")
    ap.add_argument("--up", default="auto", choices=["auto", "x", "y", "z"])
    ap.add_argument("--flip", action="store_true", help="turn upside down after axis fix")
    ap.add_argument("--mass", type=float, default=20.0, help="kg (empty steel drum ~18-22, filled waste ~200-400)")
    ap.add_argument("--symbol-style", default="triangle", choices=["triangle", "trefoil"])
    ap.add_argument("--symbol", type=float, default=0.22, help="side sign size [m]: triangle side / trefoil dia")
    ap.add_argument("--ring-band", type=float, default=0.032, help="black closing-ring band from the top [m], 0=none")
    ap.add_argument("--lid-symbol", type=float, default=0.0, help="lid trefoil outer diameter [m], 0=none")
    ap.add_argument("--paint", default="E9AE16", help="paint colour, sRGB hex (default: golden signal yellow)")
    ap.add_argument("--wear", type=float, default=0.45, help="0 new .. 1 heavily used")
    ap.add_argument("--dirt", type=float, default=0.45)
    ap.add_argument("--rust", type=float, default=0.15)
    ap.add_argument("--seed", type=int, default=7)
    a = ap.parse_args()

    mesh = trimesh.load(a.stl, force="mesh")
    mesh.merge_vertices()
    nfo = normalise(mesh, a.height, a.diameter, a.up, a.flip)
    H = mesh.extents[2]
    D = 2 * np.linalg.norm(mesh.vertices[:, :2], axis=1).max()

    paint = tuple(int(a.paint[i:i + 2], 16) for i in (0, 2, 4))
    style = "w003" if a.symbol_style == "triangle" else "trefoil"
    spec = dict(
        paint=paint, paint_rough=0.36, wear=a.wear, dirt=a.dirt, rust=a.rust,
        side=dict(res=(4096, 2048),
                  bands=[(H - a.ring_band, H + 1, "black")] if a.ring_band > 0 else [],
                  signs=[(0.25, H / 2, a.symbol, style), (0.75, H / 2, a.symbol, style)]),
        top=dict(res=2048, symbol=a.lid_symbol),
        bottom=dict(res=1024),
    )

    os.makedirs(a.out_dir, exist_ok=True)
    usd_path = os.path.join(a.out_dir, f"{a.name}.usda")
    stage, root = uk.new_stage(usd_path, a.name)
    rng = np.random.default_rng(a.seed)
    # black ring on the lid: everything outside the shell radius (computed from the side profile)
    fc = mesh.triangles_center
    cls = uk.cyl_classify(mesh, H, D / 2)
    mid = cls["side"] & (np.abs(fc[:, 2] - H / 2) < 0.1 * H)
    r_shell = float(np.median(np.linalg.norm(fc[mid][:, :2], axis=1)))
    if a.ring_band > 0:
        spec["top"]["black_outside"] = r_shell - 0.004
    looks = f"/{a.name}/Looks"
    subsets, info = cylasset.texture_and_bind(stage, mesh, H, D, spec, os.path.join(a.out_dir, "textures"),
                                              a.out_dir, looks, "drum", rng)
    st = uk.cyl_uv(mesh, uk.cyl_classify(mesh, H, D / 2), H, D)
    geom = uk.add_mesh(stage, f"/{a.name}/geom", mesh, st, subsets=subsets)

    uk.rigid_body(root.GetPrim(), a.mass)
    uk.mesh_collider(geom.GetPrim(), UsdPhysics.Tokens.convexHull)
    steel = uk.physics_material(stage, f"/{a.name}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1)
    uk.bind_physics_material(geom.GetPrim(), steel)
    stage.GetRootLayer().Save()

    ex = mesh.extents * 1000
    print(f"source extents      : {np.round(nfo['src_ext'], 3)}  (up axis = {'xyz'[nfo['up']]}, "
          f"units guess: {guess_units(nfo['src_ext'][nfo['up']])})")
    print(f"scale applied       : z x{nfo['s']:.6g}, xy x{nfo['sxy']:.6g}")
    print(f"result              : height {H * 1000:.1f} mm, bbox XY {ex[0]:.1f} x {ex[1]:.1f} mm, "
          f"shell dia {2 * info['r_shell'] * 1000:.1f} mm")
    if mesh.is_watertight:
        print(f"envelope volume     : {mesh.volume * 1000:.1f} L")
    print(f"faces per class     : {info['counts']}")
    print(f"wrote               : {usd_path}")


if __name__ == "__main__":
    main()
