"""Flange-bolted 320 L overpack (repackaging drum): a hollow drum and a lid, closed by bolts only.

  Overpack320L_FlangeBody.usda   hollow drum: 320 L shell + welded flange ring with 8 x M16 threaded holes
  Overpack320L_FlangeLid.usda    lid: flange with 8 x D17.5 clearance holes, gasket groove, long centring skirt,
                                 grapple collar (the top of a 200 L drum) for the drum gripper
  M16_Bolt.usda                  grey hex bolt with a pilot point (thread down, head up)
                                 colliders: SDF thread mesh + convex head, shank and pilot
  Overpack320L_FlangeReady.usda  body + lid + 8 bolts standing loose in the lid holes (before tightening)
  Overpack320L_FlangeClosed.usda body + lid + 8 bolts tightened
  flange_closure.json            the numbers a controller needs (bolt positions, heights, thread pitch)

The lid goes on from above and the bolts are driven down from above into the body flange. There are no
nuts and no studs. The lid is made for a robot to put on: the gripper that lifts 200 L drums by their band lifts
the lid by its collar, the bolts ride in the lid holes, and the skirt centres the lid before they reach the flange. Bolt and female thread are the unmodified NVIDIA Isaac Lab Factory M16 assets (SDF thread
colliders): the Factory nut's collider, upside down and fixed in the flange, is the threaded hole.
Cache them first: ~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py

The bolt's SDF thread mesh collides only with the flange thread; the socket, the lid and everything else
meet the bolt's convex head and shank. The assemblies carry the collision groups for that
(flange_closure/collision_groups.py); a scene that adds a robot puts it into the `Other` group with add_to_other().

usage: python build_flange_bolt_overpack.py [SCENE_DIR] [--only body,lid,bolt,ready,closed] [--seed 11]
SCENE_DIR is isaacsim/scene (the default): assets are written to SCENE_DIR/assets/overpack_320l_flange/.
"""
import argparse
import json
import math
import os
import sys

import numpy as np
import trimesh
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

TOOLS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TOOLS)
sys.path.insert(0, os.path.dirname(TOOLS))                      # isaacsim/scene: flange_closure/
import usdkit as uk  # noqa: E402
from container_parts import (MM, bead, convex_collider, cyl_collider, cyl_part, diff, flat_material,  # noqa: E402
                             revolve, save, w_hoop)
from flange_closure.collision_groups import thread_collision_groups  # noqa: E402

FOLDER = "overpack_320l_flange"
BODY, LID, BOLT = "Overpack320L_FlangeBody", "Overpack320L_FlangeLid", "M16_Bolt"
READY, CLOSED = "Overpack320L_FlangeReady", "Overpack320L_FlangeClosed"
BOLT_BODY = "factory_bolt_loose"
FACTORY = "assets/props/nvidia_factory/Isaac/IsaacLab/Factory"       # below isaacsim/scene, not in Git
BOLT_USD, NUT_USD, NUT_BODY = "factory_bolt_m16.usd", "factory_nut_m16.usd", "factory_nut_loose"
PAINT = (222, 142, 40)

# ---- closure geometry (mm) --------------------------------------------------------------------
H = 955.0                 # body height = flange top = lid seating plane
R_SHELL, R_HOOP, R_IN = 350.0, 356.5, 347.0
R_FLANGE, T_FLANGE = 400.0, 14.0          # body flange ring, thick enough to carry the 13 mm thread
N_BOLT, R_BC, BOLT_PHASE = 8, 378.0, 22.5  # bolt circle D756, first bolt at 22.5 deg
HEAD_H, HEAD_AF, THREAD_H, PITCH = 10.0, 24.0, 25.0, 2.0    # Factory M16 bolt
THREAD_R = 7.84
NUT_H, NUT_Z0 = 13.0, 10.0                 # Factory M16 nut: 13 mm of thread, starting 10 mm above its origin
PILOT_R, PILOT_H = 6.3, 4.0                # pilot point below the thread: finds the hole before the thread does
# Simulation mass, ten times a real M16 x 25 bolt. Measured in Isaac Sim 5.1 at 240 Hz with 32 solver
# iterations on an earlier stud-and-nut version: 0.05 kg fasteners let the lid through between 2 and 5 kN of pull.
BOLT_MASS = 0.5
T_LID, R_HOLE = 8.0, 8.75                  # lid flange thickness, clearance hole radius (D17.5, ISO 273 medium)
R_TAP = 7.1                                # drawn radius of the tapped hole in the body flange
R_LID_IN = 338.0
FLOOR = 13.0                               # inner floor of the body: a 200 L drum (884 high) tops out at 897

# ---- lid handling by robot (mm, z from the lid's seating plane) --------------------------------------
# Grapple collar = the top of a 200 L drum, so the radial hook gripper of the FANUC M-900iB/700E lifts the lid
# the way it lifts a drum (isaacsim/fanuc_m900ib700e/gripper/radial_gripper.py: body_radius, band_apex_r/z,
# band_tip_r/z with drum_height 884). The hooks reach 50.6 mm below the top before they seat, so with the top
# at 70 they stay 11 mm above the lid flange; open, their outer face is at r = 348, 16 mm inside the bolt heads.
COLLAR_TOP = 70.0
BAND_APEX_R, BAND_APEX_DROP = 307.5, 15.0  # widest point of the band, below the collar top
BAND_TIP_R, BAND_TIP_DROP = 286.0, 28.0    # lower end of the band's sloped underside (the hooks lift on this face)
NECK_R, NECK_T = 283.5, 4.0                # the "drum body" under the band, and its wall
# Centring skirt: reaches full radius (1 mm radial play in the D694 bore) 26 mm below the seat, 5 mm deeper than
# the tips of the bolts that ride in the lid holes (21 mm), and tapers to r = 332 at 46 mm: it catches a lid that
# comes down up to 15 mm off centre and has it centred before a bolt touches the flange. A drum inside is 12 mm
# below the skirt and 18 mm inside it.
SPIGOT_R, SPIGOT_FULL = 346.0, 26.0
SPIGOT_TIP_R, SPIGOT_TIP, SPIGOT_T = 332.0, 46.0, 6.0


def bolt_angles():
    return [math.radians(BOLT_PHASE + 360.0 * k / N_BOLT) for k in range(N_BOLT)]


def bolt_xy():
    return [(R_BC * MM * math.cos(a), R_BC * MM * math.sin(a)) for a in bolt_angles()]


def factory_ref(out_dir, root_dir, name):
    path = os.path.join(root_dir, FACTORY, name)
    if not os.path.isfile(path):
        raise SystemExit(f"missing {path}: run flange_closure/cache_assets.py with Isaac Sim's python first")
    return os.path.relpath(path, out_dir).replace(os.sep, "/")


def drill(mesh, radius, z0, z1):
    cuts = []
    for x, y in bolt_xy():
        c = trimesh.creation.cylinder(radius=radius * MM, height=(z1 - z0) * MM, sections=48)
        c.apply_translation([x, y, (z0 + z1) * MM / 2])
        cuts.append(c)
    out = diff(mesh, cuts)
    assert out.is_watertight
    return out


def holed_flange_colliders(stage, col, name, r_in, z0, z1, free_r, guide_r=None):
    """Flange ring r_in..R_FLANGE (mm) between z0 and z1 (m) from convex pieces that leave the bolt holes open.

    free_r: half width kept clear around each hole axis. guide_r: if given, a 10-sided bore of that radius
    is added at every hole, so the hole guides the bolt instead of being a wide slot.
    """
    r_slot = (R_BC - free_r - 1.0) * MM
    phi = math.asin((free_r + 1.0) * MM / r_slot)
    uk.ring_colliders(stage, f"{col}/{name}_inner", r_in * MM, r_slot - r_in * MM, z0, z1, n=48)
    step = 2 * math.pi / N_BOLT
    for k, a in enumerate(bolt_angles()):
        lo, hi = a + phi, a + step - phi
        for j in range(2):                            # two convex sectors between neighbouring holes
            a0, a1 = lo + (hi - lo) * j / 2, lo + (hi - lo) * (j + 1) / 2
            pts = [(r_slot * math.cos(x), r_slot * math.sin(x), z) for x in (a0, a1) for z in (z0, z1)]
            pts += [(R_FLANGE * MM * math.cos(x), R_FLANGE * MM * math.sin(x), z)
                    for x in np.linspace(a0, a1, 5) for z in (z0, z1)]
            convex_collider(stage, f"{col}/{name}_sector_{k}_{j}", pts)
        r0 = (R_BC + free_r) * MM + 0.0005            # rim outside each hole
        rc = (r0 + R_FLANGE * MM) / 2
        uk.box_collider(stage, f"{col}/{name}_rim_{k}", (rc * math.cos(a), rc * math.sin(a), (z0 + z1) / 2),
                        (R_FLANGE * MM - r0, 2 * R_BC * MM * math.sin(phi) + 0.002, z1 - z0), math.degrees(a))
        if guide_r:
            cx, cy = R_BC * MM * math.cos(a), R_BC * MM * math.sin(a)
            n, t = 10, 0.003
            w = 2 * (guide_r * MM + t) * math.tan(math.pi / n) * 1.02
            for i in range(n):
                b = 2 * math.pi * i / n
                r = guide_r * MM + t / 2
                uk.box_collider(stage, f"{col}/{name}_bore_{k}_{i}",
                                (cx + r * math.cos(b), cy + r * math.sin(b), (z0 + z1) / 2), (t, w, z1 - z0),
                                math.degrees(b))


# ================================================================== body
def body(root_dir, rng):
    out = os.path.join(root_dir, "assets", FOLDER)
    zf = H - T_FLANGE                                           # flange underside
    prof = [(0, 10), (338, 10), (344, 6), (348, 0), (352, 0), (354, 3), (354, 14), (352, 18), (R_SHELL, 22)]
    prof += bead(R_SHELL, 105) + w_hoop(R_SHELL, R_HOOP, H / 3) + w_hoop(R_SHELL, R_HOOP, 2 * H / 3)
    prof += bead(R_SHELL, 850)
    prof += [(R_SHELL, zf - 50), (R_SHELL + 6, zf - 46), (R_SHELL + 6, zf),           # vertical leg of the angle ring
             (R_FLANGE - 2, zf), (R_FLANGE, zf + 2), (R_FLANGE, H - 2), (R_FLANGE - 2, H),   # flange ring
             (R_IN + 2, H), (R_IN, H - 2), (R_IN, 16), (344, 13), (0, 13)]
    mesh = drill(revolve(prof), R_TAP, zf - 10, H + 10)         # tapped holes, drawn as plain holes
    mesh = drill(mesh, R_HOLE, H - 1.5, H + 10)                 # lead-in counterbore
    spec = dict(paint=PAINT, paint_rough=0.4, wear=0.4, dirt=0.4, rust=0.15,
                side=dict(res=(4096, 2048)), interior=dict(res=(2048, 1024)), top=dict(res=2048),
                bottom=dict(res=1024))
    path = os.path.join(out, f"{BODY}.usda")
    stage, root = uk.new_stage(path, BODY)
    geom, info = cyl_part(stage, f"/{BODY}/geom", mesh, spec, out, f"/{BODY}/Looks", "overpack_flange", rng)

    ring = math.pi * (R_FLANGE ** 2 - R_IN ** 2) * T_FLANGE * 1e-9 * 7850
    collar = 2 * math.pi * (R_SHELL + 3) * 6 * 46 * 1e-9 * 7850
    mass = round(38.0 + ring + collar, 1)
    uk.rigid_body(root.GetPrim(), mass)

    col = f"/{BODY}/collision"
    UsdGeom.Xform.Define(stage, col)
    cyl_collider(stage, f"{col}/floor", 0.352, 0.0, 0.013)
    uk.ring_colliders(stage, f"{col}/shell", R_IN * MM, 0.012, 0.0, zf * MM, n=32)
    holed_flange_colliders(stage, col, "flange", R_IN, zf * MM, H * MM, free_r=9.5)
    steel = uk.physics_material(stage, f"/{BODY}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1)
    uk.bind_physics_material(root.GetPrim(), steel)

    # threaded holes: the Factory nut's SDF collider, upside down, its 13 mm of thread flush with the flange top
    thread = uk.physics_material(stage, f"/{BODY}/PhysicsMaterials/Thread", 0.15, 0.12, 0.0)
    ref = factory_ref(out, root_dir, NUT_USD)
    UsdGeom.Xform.Define(stage, f"/{BODY}/threads")
    for k, (x, y) in enumerate(bolt_xy()):
        t = UsdGeom.Xform.Define(stage, f"/{BODY}/threads/thread_{k}")
        t.AddTranslateOp().Set(Gf.Vec3d(x, y, (H + NUT_Z0) * MM))
        t.AddRotateXOp().Set(180.0)
        m = stage.DefinePrim(f"/{BODY}/threads/thread_{k}/thread", "Mesh")      # a guide mesh: not drawn
        m.GetReferences().AddReference(ref, f"/factory_nut_m16_loose/{NUT_BODY}/collisions")
        uk.bind_physics_material(m, thread)
    save(stage, path)
    print(f"  body: flange D{2 * R_FLANGE:.0f} x {T_FLANGE:.0f} mm at z={H:.0f}, {N_BOLT} x M16 threaded holes on "
          f"D{2 * R_BC:.0f}, inner D {2 * R_IN:.0f} mm, mass {mass} kg, faces {info['counts']}")


# ================================================================== lid
def band_neck_z():
    """Height at which the band's sloped underside, continued inwards, meets the neck (mm)."""
    slope = (BAND_TIP_DROP - BAND_APEX_DROP) / (BAND_APEX_R - BAND_TIP_R)
    return COLLAR_TOP - BAND_TIP_DROP - (BAND_TIP_R - NECK_R) * slope


def lid_mass():
    steel = 1e-9 * 7850
    flange = math.pi * (R_FLANGE ** 2 - R_LID_IN ** 2) * T_LID * steel
    pan = math.pi * 333 ** 2 * 4 * steel
    skirt = 2 * math.pi * SPIGOT_T * ((SPIGOT_R - SPIGOT_T / 2) * SPIGOT_FULL
                                      + (SPIGOT_R + SPIGOT_TIP_R - SPIGOT_T) / 2 * (SPIGOT_TIP - SPIGOT_FULL)) * steel
    neck = 2 * math.pi * (NECK_R - NECK_T / 2) * NECK_T * (band_neck_z() + 18) * steel
    band = 2 * math.pi * 297 * 4 * 50 * steel                   # formed from 4 mm plate, 50 mm developed width
    return round(flange + pan + skirt + neck + band + 1.0, 1)


def sector_colliders(stage, parent, profile_mm, n=48):
    """A ring with the convex cross-section profile_mm [(r, z)], from n convex sectors (corners on the true radius)."""
    UsdGeom.Xform.Define(stage, parent)
    for k in range(n):
        convex_collider(stage, f"{parent}/sector_{k:02d}",
                        [(r * MM * math.cos(a), r * MM * math.sin(a), z * MM)
                         for a in (2 * math.pi * k / n, 2 * math.pi * (k + 1) / n) for r, z in profile_mm])


def lid(root_dir, rng):
    out = os.path.join(root_dir, "assets", FOLDER)
    zt, zn = COLLAR_TOP, band_neck_z()
    skirt = [(SPIGOT_TIP_R - SPIGOT_T, -SPIGOT_TIP), (SPIGOT_TIP_R, -SPIGOT_TIP), (SPIGOT_R, -SPIGOT_FULL), (SPIGOT_R, 0)]
    band = [(NECK_R, zn), (BAND_APEX_R, zt - BAND_APEX_DROP), (BAND_APEX_R, zt - BAND_APEX_DROP + 2), (292, zt)]
    prof = [(0, -22), (SPIGOT_R - SPIGOT_T, -22), (SPIGOT_R - SPIGOT_T, -SPIGOT_FULL)] + skirt   # pan underside, skirt
    prof += [(352, 0), (352, 3), (364, 3), (364, 0),                               # gasket groove
             (R_FLANGE - 2, 0), (R_FLANGE, 2), (R_FLANGE, T_LID - 2), (R_FLANGE - 2, T_LID),
             (R_LID_IN + 1, T_LID), (R_LID_IN - 1, T_LID - 2), (R_LID_IN - 1, -14), (333, -18),   # dish wall, pan top
             (NECK_R, -18)] + band + [(NECK_R - NECK_T, zt), (NECK_R - NECK_T, -18), (0, -18)]    # grapple collar
    mesh = drill(revolve(prof), R_HOLE, -10, T_LID + 10)
    spec = dict(paint=PAINT, paint_rough=0.4, wear=0.35, dirt=0.35, rust=0.1,
                side=dict(res=(2048, 128), weld_seam=False), interior=dict(res=(1024, 128)),
                top=dict(res=2048), bottom=dict(res=1024))
    path = os.path.join(out, f"{LID}.usda")
    stage, root = uk.new_stage(path, LID)
    geom, info = cyl_part(stage, f"/{LID}/geom", mesh, spec, out, f"/{LID}/Looks", "overpack_flange_lid", rng)

    loop = [(352.3, 0.0), (363.7, 0.0), (363.7, 2.9), (352.3, 2.9), (352.3, 0.0)]   # EPDM ring in the groove
    gasket = revolve(loop, sections=96)
    rubber = flat_material(stage, f"/{LID}/Looks/M_Gasket", (0.02, 0.02, 0.02), 0.8, 0.0)
    uk.add_mesh(stage, f"/{LID}/gasket", gasket, np.zeros((len(gasket.faces), 3, 2)), material=rubber)

    mass = lid_mass()
    uk.rigid_body(root.GetPrim(), mass)

    col = f"/{LID}/collision"
    UsdGeom.Xform.Define(stage, col)
    holed_flange_colliders(stage, col, "flange", R_LID_IN, 0.0, T_LID * MM, free_r=R_HOLE + 3.0, guide_r=R_HOLE)
    sector_colliders(stage, f"{col}/skirt", skirt + [(SPIGOT_R - SPIGOT_T, 0)])
    cyl_collider(stage, f"{col}/pan", 0.333, -0.022, -0.018)
    cyl_collider(stage, f"{col}/collar_neck", NECK_R * MM, -0.018, zn * MM)
    sector_colliders(stage, f"{col}/collar_band", band + [(NECK_R - 10, zt), (NECK_R - 10, zn)])
    steel = uk.physics_material(stage, f"/{LID}/PhysicsMaterials/PaintedSteel", 0.5, 0.4, 0.1)
    uk.bind_physics_material(root.GetPrim(), steel)
    save(stage, path)
    print(f"  lid: D{2 * R_FLANGE:.0f} x {T_LID:.0f} mm flange, {N_BOLT} x D{2 * R_HOLE:.1f} holes on D{2 * R_BC:.0f}, "
          f"skirt D{2 * SPIGOT_R:.0f} to {SPIGOT_TIP:.0f} mm below the seat, grapple collar D{2 * BAND_APEX_R:.0f} "
          f"with its top at {COLLAR_TOP:.0f} mm, mass {mass} kg, faces {info['counts']}")


# ================================================================== bolt
def bolt(root_dir, rng):
    """The Factory bolt keeps its own frame: head at z = 0..10 mm, thread at 10..35 mm. It is used head up."""
    out = os.path.join(root_dir, "assets", FOLDER)
    path = os.path.join(out, f"{BOLT}.usda")
    stage, root = uk.new_stage(path, BOLT)
    root.GetPrim().GetReferences().AddReference(factory_ref(out, root_dir, BOLT_USD))
    stage.OverridePrim(f"/{BOLT}/root_joint").SetActive(False)     # the Factory task pins its bolt to the world
    b = stage.OverridePrim(f"/{BOLT}/{BOLT_BODY}")
    b.AddAppliedSchema("PhysxRigidBodyAPI")
    UsdPhysics.MassAPI(b).CreateMassAttr(BOLT_MASS)
    b.CreateAttribute("physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(32)
    b.CreateAttribute("physxRigidBody:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(1)
    b.CreateAttribute("physxRigidBody:sleepThreshold", Sdf.ValueTypeNames.Float).Set(0.0)
    thread = uk.physics_material(stage, f"/{BOLT}/PhysicsMaterials/Thread", 0.15, 0.12, 0.0)
    uk.bind_physics_material(b, thread)
    grey = flat_material(stage, f"/{BOLT}/Looks/M_GreySteel", (0.42, 0.43, 0.45), 0.38, 1.0)
    UsdShade.MaterialBindingAPI.Apply(stage.OverridePrim(f"/{BOLT}/{BOLT_BODY}/visuals")).Bind(
        grey, UsdShade.Tokens.strongerThanDescendants)
    z0, z1 = HEAD_H + THREAD_H, HEAD_H + THREAD_H + PILOT_H
    pilot = revolve([(0, z0 - 1), (PILOT_R, z0 - 1), (PILOT_R, z1 - 1.5), (PILOT_R - 1.5, z1), (0, z1)], sections=32)
    uk.add_mesh(stage, f"/{BOLT}/{BOLT_BODY}/pilot", pilot, np.zeros((len(pilot.faces), 3, 2)), material=grey)
    ring = [(r * MM * math.cos(a), r * MM * math.sin(a), z * MM)
            for r, z in ((PILOT_R, z0 - 1), (PILOT_R, z1 - 1.5), (PILOT_R - 1.5, z1))
            for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    convex_collider(stage, f"/{BOLT}/{BOLT_BODY}/pilot_collision", ring)
    # Convex stand-ins for everything that is not thread contact (see flange_closure/collision_groups.py): the Factory
    # head is a plain hex prism with its corners on +-Y, the shank a cylinder of the thread's major diameter.
    corner = HEAD_AF / math.sqrt(3) * MM
    convex_collider(stage, f"/{BOLT}/{BOLT_BODY}/head_collision",
                    [(corner * math.cos(math.radians(30 + 60 * k)), corner * math.sin(math.radians(30 + 60 * k)), z)
                     for k in range(6) for z in (0.0, HEAD_H * MM)])
    convex_collider(stage, f"/{BOLT}/{BOLT_BODY}/shank_collision",
                    [(THREAD_R * MM * math.cos(a), THREAD_R * MM * math.sin(a), z)
                     for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)
                     for z in (HEAD_H * MM, (HEAD_H + THREAD_H - 1) * MM)])
    save(stage, path)


# ================================================================== assemblies + numbers
def bolt_yaw(origin_z_mm):
    """World yaw (deg) that puts an upside-down bolt, origin at this height, in phase with the flange thread.

    Factory bolt and nut mesh when their origins coincide; one pitch of axial offset is one turn.
    """
    return round(360.0 * (((origin_z_mm - (H + NUT_Z0)) / PITCH) % 1.0), 6)


def closure():
    seated, loose = H + T_LID + HEAD_H, H + HEAD_H + THREAD_H
    return dict(
        units="m", up="Z", origin="bottom centre of the body",
        seat_z=H * MM, flange_radius=R_FLANGE * MM, inner_radius=R_IN * MM, floor_z=FLOOR * MM,
        bolt_circle_radius=R_BC * MM, bolt_count=N_BOLT,
        bolt_xy=[[round(x, 6), round(y, 6)] for x, y in bolt_xy()],
        thread=dict(size="M16", pitch=PITCH * MM, hand="right", depth=NUT_H * MM, top_z=H * MM,
                    tighten="clockwise seen from above"),
        lid=dict(
            seat_local_z=0.0, flange_thickness=T_LID * MM, hole_radius=R_HOLE * MM, mass_kg=lid_mass(),
            spigot_radius=SPIGOT_R * MM,
            # centring skirt: full radius from the seat down to full_radius_below_seat, then a taper to the tip
            skirt=dict(radius=SPIGOT_R * MM, radial_play=(R_IN - SPIGOT_R) * MM,
                       full_radius_below_seat=SPIGOT_FULL * MM, tip_radius=SPIGOT_TIP_R * MM,
                       tip_below_seat=SPIGOT_TIP * MM),
            # grapple collar: grip it as a 200 L drum whose top is at top_local_z
            grapple=dict(interface="top of a 200 L drum (band), for the fanuc_m900ib700e radial hook gripper",
                         top_local_z=COLLAR_TOP * MM, neck_radius=NECK_R * MM,
                         band_apex_radius=BAND_APEX_R * MM, band_apex_local_z=(COLLAR_TOP - BAND_APEX_DROP) * MM,
                         band_tip_radius=BAND_TIP_R * MM, band_tip_local_z=(COLLAR_TOP - BAND_TIP_DROP) * MM),
            # a bolt riding in a lid hole, its head on the lid flange (how the lid is carried and put on)
            carried_bolt=dict(origin_local_z=(T_LID + HEAD_H) * MM,
                              tip_below_seat=(THREAD_H + PILOT_H - T_LID) * MM),
            # lids with their bolts stack pan-on-collar at this pitch
            stack_pitch=(COLLAR_TOP + 22) * MM),
        bolt=dict(across_flats=HEAD_AF * MM, head_height=HEAD_H * MM, thread_length=THREAD_H * MM,
                  pilot_length=PILOT_H * MM, simulation_mass_kg=BOLT_MASS,
                  frame="asset origin is the top of the head; the asset is placed upside down (rotateX 180)",
                  # loose: standing in the lid hole, thread tip on the mouth of the flange thread
                  loose_origin_z=loose * MM, loose_head_top_z=loose * MM,
                  seated_origin_z=seated * MM, seated_head_top_z=seated * MM, seated_yaw_deg=bolt_yaw(seated),
                  travel=(loose - seated) * MM, turns=(loose - seated) / PITCH),
    )


def assembly(root_dir, name, origin_z_mm, yaw):
    out = os.path.join(root_dir, "assets", FOLDER)
    path = os.path.join(out, f"{name}.usda")
    stage, root = uk.new_stage(path, name, kind="assembly")
    for part, asset, pos in [("body", BODY, (0, 0, 0)), ("lid", LID, (0, 0, H * MM))]:
        x = UsdGeom.Xform.Define(stage, f"/{name}/{part}")
        x.GetPrim().GetReferences().AddReference(f"./{asset}.usda")
        x.AddTranslateOp().Set(Gf.Vec3d(*pos))
    for k, (x, y) in enumerate(bolt_xy()):
        n = UsdGeom.Xform.Define(stage, f"/{name}/bolts/bolt_{k}")
        n.GetPrim().GetReferences().AddReference(f"./{BOLT}.usda")
        n.ClearXformOpOrder()                      # the Factory asset's root carries its own ops
        n.AddTranslateOp().Set(Gf.Vec3d(x, y, origin_z_mm * MM))
        n.AddRotateZOp().Set(yaw)
        n.AddRotateXOp().Set(180.0)
    thread_collision_groups(stage, f"/{name}/CollisionGroups",
                            [f"/{name}/bolts/bolt_{k}/{BOLT_BODY}" for k in range(N_BOLT)],
                            f"/{name}/body/threads", f"/{name}/lid", [f"/{name}/body/collision"])
    save(stage, path)


def ready(root_dir, rng):
    assembly(root_dir, READY, H + HEAD_H + THREAD_H + 0.5, 0.0)


def closed(root_dir, rng):
    out = os.path.join(root_dir, "assets", FOLDER)
    c = closure()
    with open(os.path.join(out, "flange_closure.json"), "w") as f:
        json.dump(c, f, indent=1)
    assembly(root_dir, CLOSED, c["bolt"]["seated_origin_z"] / MM, c["bolt"]["seated_yaw_deg"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root", nargs="?", default=os.path.dirname(TOOLS))
    ap.add_argument("--only", default="body,lid,bolt,ready,closed")
    ap.add_argument("--seed", type=int, default=11)
    a = ap.parse_args()
    np.seterr(all="ignore")
    rng = np.random.default_rng(a.seed)
    for k in a.only.split(","):
        {"body": body, "lid": lid, "bolt": bolt, "ready": ready, "closed": closed}[k](os.path.abspath(a.root), rng)


if __name__ == "__main__":
    main()
