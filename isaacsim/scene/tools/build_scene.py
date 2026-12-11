"""Compose the reference-sheet line-up as an Isaac Sim scene (usd/radwaste_lineup.usda):

  physics scene, 1 m jointed floor (visual + static collider), dome + sun light, hero camera,
  1. 200 L drum   2. 320 L overpack holding a 200 L drum, lid leaning against it
  3. HIC          4. concrete container loaded with 4 x 4 drums
Drums are instanceable references. Initial poses are checked for interpenetration (2D footprints).

usage: python build_scene.py [ROOT] [--seed 5]
"""
import argparse
import math
import os
import sys

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics
from shapely import affinity
from shapely.geometry import Point, box as sbox
from shapely.ops import unary_union

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # sibling modules (works under python -I)
import texgen as tg  # noqa: E402
import usdkit as uk  # noqa: E402

DRUM = "../assets/drum_200l/Drum200L_Radioactive.usda"
OVERPACK = "../assets/overpack_320l/Overpack320L.usda"
OVERPACK_LID = "../assets/overpack_320l/Overpack320L_Lid.usda"
HIC = "../assets/hic/HIC_750L.usda"
CONCRETE = "../assets/concrete_container_16/ConcreteContainer16.usda"
SUN = np.array([0.55, -0.35, 0.76]) / np.linalg.norm([0.55, -0.35, 0.76])   # towards the sun (matches preview)


def place(stage, path, asset, pos, yaw_deg=0.0, rot=None, instanceable=False):
    x = UsdGeom.Xform.Define(stage, path)
    x.GetPrim().GetReferences().AddReference(asset)
    if instanceable:
        x.GetPrim().SetInstanceable(True)
    xf = UsdGeom.Xformable(x)
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    if rot is not None:
        xf.AddOrientOp().Set(Gf.Quatf(*map(float, rot)))
    else:
        xf.AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw_deg)).GetQuat()))
    return x


def drum_footprint(x, y, yaw_deg):
    """Convex hull of the drum's plan view (ring D600 + closing-ring lug/bolt on local -Y)."""
    shape = unary_union([Point(0, 0).buffer(0.300, 64), sbox(-0.045, -0.315, 0.045, -0.290)]).convex_hull
    return affinity.translate(affinity.rotate(shape, yaw_deg, origin=(0, 0)), x, y)


def lid_pose(op_xy, phi_deg, lean_deg, lid_stl_vertices, r_contact):
    """Overpack lid standing on its rim, top face outward, leaning back against the overpack."""
    phi, beta = math.radians(phi_deg), math.radians(lean_deg)
    n = np.array([math.cos(phi) * math.cos(beta), math.sin(phi) * math.cos(beta), math.sin(beta)])
    rot = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*n))
    q = rot.GetQuat()
    R = np.array(Gf.Matrix4d().SetRotate(rot))[:3, :3]          # row-vector convention
    v = lid_stl_vertices @ R
    h = np.array([math.cos(phi), math.sin(phi), 0.0])
    c = r_contact - (v @ h).min()
    tz = 0.0005 - v[:, 2].min()
    pos = np.array([op_xy[0], op_xy[1], 0.0]) + c * h + np.array([0, 0, tz])
    return pos, (q.GetReal(), *q.GetImaginary())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument("--seed", type=int, default=5)
    a = ap.parse_args()
    np.seterr(all="ignore")
    rng = np.random.default_rng(a.seed)
    sdir = os.path.join(a.root, "usd")
    path = os.path.join(sdir, "radwaste_lineup.usda")
    stage, world = uk.new_stage(path, "World", kind=None)

    # physics + floor
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    xs, ys = np.arange(-14.0, 10.01, 1.0), np.arange(-8.0, 14.01, 1.0)      # 1 m grid (24 x 22 m)
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    verts = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], 1)
    ny = len(ys)
    faces = []
    for i in range(len(xs) - 1):
        for j in range(ny - 1):
            a, b, c, d = i * ny + j, (i + 1) * ny + j, (i + 1) * ny + j + 1, i * ny + j + 1
            faces += [[a, b, c], [a, c, d]]
    floor = trimesh.Trimesh(verts, faces, process=False)
    tex = tg.floor_tile(os.path.join(sdir, "textures", "floor"), rng)
    mat = uk.pbr_material(stage, "/World/Looks/M_Floor", tex, sdir, ("repeat", "repeat"))
    UsdGeom.Xform.Define(stage, "/World/Ground")
    uk.add_mesh(stage, "/World/Ground/floor", floor, uk.box_uv(floor, 1.0), material=mat)
    gc = uk.box_collider(stage, "/World/Ground/collider", (-2, 3, -0.05), (24, 22, 0.1))
    uk.bind_physics_material(gc.GetPrim(), uk.physics_material(stage, "/World/PhysicsMaterials/Floor", 0.6, 0.5, 0.05))

    # lights (UsdLux; Isaac Sim RTX)
    UsdGeom.Xform.Define(stage, "/World/Lights")
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(1000.0)
    dome.CreateColorAttr(Gf.Vec3f(0.95, 0.97, 1.0))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(3000.0)
    sun.CreateAngleAttr(0.53)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.97, 0.92))
    UsdGeom.Xformable(sun).AddOrientOp().Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*SUN)).GetQuat()))

    # 1. standalone drum, sign (+X) towards the camera
    place(stage, "/World/Drum200L", DRUM, (0, 0, 0), yaw_deg=8, instanceable=True)
    feet = [drum_footprint(0, 0, 8)]

    # 2. overpack with a drum inside and its lid leaning against it
    op = (0.0, 1.45)
    place(stage, "/World/Overpack320L", OVERPACK, (op[0], op[1], 0))
    place(stage, "/World/Overpack320L_Drum", DRUM, (op[0], op[1], 0.0135), yaw_deg=-20, instanceable=True)
    lid_v = []
    lstage = Usd.Stage.Open(os.path.join(sdir, OVERPACK_LID))
    lid_v = np.array(UsdGeom.Mesh(lstage.GetPrimAtPath("/Overpack320L_Lid/geom")).GetPointsAttr().Get(), float)
    pos, rot = lid_pose(op, 38, 14, lid_v, 0.3565 + 0.003)
    place(stage, "/World/Overpack320L_Lid", OVERPACK_LID, pos, rot=rot)

    # 3. HIC
    place(stage, "/World/HIC_750L", HIC, (0, 3.05, 0), yaw_deg=0)

    # 4. concrete container + 4x4 drums (lugs point along the diagonals into the gaps)
    cc = np.array([0.15, 5.25])
    place(stage, "/World/ConcreteContainer16", CONCRETE, (cc[0], cc[1], 0))
    UsdGeom.Xform.Define(stage, "/World/ContainerDrums")
    inner = 2.73 / 2 - 0.12
    p = 2 * inner / 4
    k = 0
    for i in range(4):
        for j in range(4):
            lx, ly = -inner + p * (i + 0.5), -inner + p * (j + 0.5)
            alpha = math.degrees(math.atan2(-np.sign(ly), -np.sign(lx)))
            yaw = alpha + 90 + rng.uniform(-6, 6)
            x, y = cc[0] + lx, cc[1] + ly
            place(stage, f"/World/ContainerDrums/drum_{k:02d}", DRUM, (x, y, 0.2005), yaw_deg=yaw, instanceable=True)
            feet.append(drum_footprint(x, y, yaw))
            k += 1
    # interpenetration check of the container load (and against the walls)
    walls = sbox(cc[0] - inner, cc[1] - inner, cc[0] + inner, cc[1] + inner)
    worst = min(feet[i].distance(feet[j]) for i in range(1, len(feet)) for j in range(i + 1, len(feet)))
    inside = min(walls.exterior.distance(f) for f in feet[1:])
    assert all(walls.contains(f) for f in feet[1:]), "drum footprint crosses a container wall"
    assert worst > 0, "drums overlap"

    # hero camera (similar framing to the reference sheet)
    cam = UsdGeom.Camera.Define(stage, "/World/Camera_Hero")
    cam.CreateFocalLengthAttr(30.0)
    cam.CreateHorizontalApertureAttr(36.0)
    cam.CreateVerticalApertureAttr(20.25)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 200))
    eye, tgt = Gf.Vec3d(7.4, 2.2, 3.9), Gf.Vec3d(0.0, 2.75, 0.45)
    view = Gf.Matrix4d().SetLookAt(eye, tgt, Gf.Vec3d(0, 0, 1))
    UsdGeom.Xformable(cam).AddTransformOp().Set(view.GetInverse())

    stage.GetRootLayer().Save()
    print(f"wrote {path}")
    print(f"  18 drums (instanceable), container load: min drum gap {worst * 1000:.1f} mm, "
          f"min gap to wall {inside * 1000:.1f} mm; overpack lid at {np.round(pos, 3)}")


if __name__ == "__main__":
    main()
