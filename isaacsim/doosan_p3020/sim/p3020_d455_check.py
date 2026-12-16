#!/usr/bin/env python3
"""Wrist camera of the P3020 bolt runner: look straight down at a flange bolt and read colour and depth.

bash isaacsim/doosan_p3020/sim/flange_bolt.sh --camera [--bolt 0] [--height 0.45] [--out DIR]

The robot is posed with camera_color_optical_frame `height` above the head of one loose bolt, looking
straight down (bolt_runner/p3020_bolt_runner.py: Kinematics(tip='camera_color_optical_frame').ik_down). The check
passes when every bolt head that should be in the image is found at its predicted pixel at its predicted depth
(within 0.5 mm; the lid around a head is 27 mm farther), i.e. when the camera frames of the URDF, the camera
prims of the USD and the intrinsics agree.

Writes d455_color.png (predicted bolt centres marked), d455_depth.png, d455_tool.png (outside view) and
d455.json to ../artifacts/flange_bolt/. The bolts are kinematic here: nothing is tightened, so no thread contact is simulated.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_p3020
ISAACSIM_DIR = ROBOT_DIR.parent
sys.path.insert(0, str(ISAACSIM_DIR))                           # doosan_p3020.…
ASSETS = ISAACSIM_DIR / 'scene' / 'assets' / 'overpack_320l_flange'
WIDTH, HEIGHT = 1280, 720


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bolt', type=int, default=0)
    ap.add_argument('--height', type=float, default=0.45, help='camera above the bolt head (m); a real D455 measures depth from about 0.4-0.5 m, depending on resolution')
    ap.add_argument('--robot-x', type=float, default=-1.05)
    ap.add_argument('--out', default=str(ROBOT_DIR / 'artifacts' / 'flange_bolt'))
    args = ap.parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'width': 1280, 'height': 900})
    try:
        ok = run(app, args)
    except BaseException:
        import traceback
        traceback.print_exc()
        ok = False
    if not ok:                 # Kit's shutdown ends the process with status 0: leave first when the check failed
        sys.stdout.flush()
        os._exit(1)
    app.close()


def run(app, args):
    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from PIL import Image, ImageDraw
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020

    dims = json.loads((ASSETS / 'flange_closure.json').read_text())
    bolt = dims['bolt']
    tool = p3020.tool_info()
    cam = tool['camera']
    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, '/World')
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(60)
    UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(900)
    sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
    sun.CreateIntensityAttr(2500)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(40, 20, 0))
    floor = UsdGeom.Cube.Define(stage, '/World/Floor')
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(6, 6, 0.1))
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.46, 0.48)])

    def place(path, usd, pos, yaw=0.0, flip=False):
        prim = stage.DefinePrim(path, 'Xform')
        prim.GetReferences().AddReference(str(usd))
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        x.AddRotateZOp().Set(float(yaw))
        if flip:
            x.AddRotateXOp().Set(180.0)
        return prim

    # nothing is tightened here: every body of the drum is fixed, so the scene costs no thread contact
    for name, usd, z in (('body', 'Overpack320L_FlangeBody.usda', 0.0), ('lid', 'Overpack320L_FlangeLid.usda', dims['seat_z'])):
        UsdPhysics.RigidBodyAPI(place(f'/World/Overpack/{name}', ASSETS / usd, (0, 0, z))).CreateKinematicEnabledAttr(True)
    heads = []
    for k, (x, y) in enumerate(dims['bolt_xy']):
        place(f'/World/Overpack/bolts/bolt_{k}', ASSETS / 'M16_Bolt.usda', (x, y, bolt['loose_origin_z']), 37.0 * k, flip=True)
        rb = UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(f'/World/Overpack/bolts/bolt_{k}/factory_bolt_loose'))
        rb.CreateKinematicEnabledAttr(True)
        heads.append((x, y, bolt['loose_head_top_z']))
    heads = np.array(heads)
    place('/World/Robot', p3020.USD, (args.robot_x, 0, 0))
    base = np.array([args.robot_x, 0.0, 0.0])
    for _ in range(3):
        app.update()

    world = World(physics_dt=1 / 60, rendering_dt=1 / 60, stage_units_in_meters=1.0,
                  physics_prim_path='/World/PhysicsScene', backend='numpy', device='cpu')
    robot = Articulation(prim_paths_expr='/World/Robot', name='robot')
    world.scene.add(robot)
    world.reset()

    # ---- pose: colour camera straight above the bolt ------------------------------------------------
    eye = p3020.Kinematics(tip='camera_color_optical_frame')
    target = heads[args.bolt] + [0.0, 0.0, args.height]
    q = eye.ik_down(target - base)
    start = np.zeros((1, robot.num_dof))
    for name in p3020.ARM:
        start[0, robot.get_dof_index(name)] = q[name]
    start[0, robot.get_dof_index(tool['joints']['slide'])] = tool['slide']['stroke']
    robot.set_joint_positions(start)
    robot.set_joint_position_targets(start)
    robot.set_joint_velocities(np.zeros((1, robot.num_dof)))
    arm = [robot.get_dof_index(name) for name in p3020.ARM]
    for i in range(60):
        if i:
            p3020.gravity_feedforward(robot, arm)            # without it joint_2 hangs 0.7 mrad low in this pose
        world.step(render=False)
    joints = robot.get_joint_positions()[0]
    hold = float(np.abs(joints - start[0]).max())
    measured_q = {name: float(joints[robot.get_dof_index(name)]) for name in p3020.ARM}
    masses = dict(zip(robot.body_names, (float(m) for m in robot.get_body_masses()[0])))

    # ---- colour and depth from the camera prims of the D455 ------------------------------------------
    root = '/World/Robot/' + cam['link'] + '/' + cam['usd_mount']['prim'] + '/'
    colour_prim = root + cam['frames']['camera_color_optical_frame']['prim']
    product = rep.create.render_product(colour_prim, (WIDTH, HEIGHT))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    rgb.attach([product])
    depth.attach([product])
    for _ in range(40):
        world.render()
    image = np.asarray(rgb.get_data())[:, :, :3].copy()
    z = np.asarray(depth.get_data()).copy()

    # ---- prediction: URDF frame pose and the asset's focal length -------------------------------------
    c = UsdGeom.Camera(stage.GetPrimAtPath(colour_prim))
    fx = c.GetFocalLengthAttr().Get() / c.GetHorizontalApertureAttr().Get() * WIDTH       # square pixels
    cx, cy = WIDTH / 2, HEIGHT / 2
    frame = eye.fk(measured_q)                               # where the URDF says the camera is
    frame[:3, 3] += base
    world_from_usd = np.array(UsdGeom.Xformable(c.GetPrim()).ComputeLocalToWorldTransform(0)).T
    frame_error = float(np.abs(world_from_usd[:3, 3] - frame[:3, 3]).max())
    local = (np.linalg.inv(frame) @ np.c_[heads, np.ones(len(heads))].T).T          # optical: x right, y down, z ahead
    found = []
    draw_image = Image.fromarray(image)
    draw = ImageDraw.Draw(draw_image)
    for k, (x, y, d) in enumerate(local[:, :3]):
        u, v = cx + fx * x / d, cy + fx * y / d
        if not (12 <= u < WIDTH - 12 and 12 <= v < HEIGHT - 12):
            continue
        measured = float(z[int(round(v)), int(round(u))])
        found.append(dict(bolt=k, pixel=[round(float(u), 1), round(float(v), 1)], depth_expected_m=round(float(d), 4),
                          depth_measured_m=round(measured, 4), error_mm=round(1000 * (measured - float(d)), 2)))
        draw.line([(u - 9, v), (u + 9, v)], fill=(255, 0, 0), width=1)
        draw.line([(u, v - 9), (u, v + 9)], fill=(255, 0, 0), width=1)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    draw_image.save(out / 'd455_color.png')
    finite = np.where(np.isfinite(z), z, 0.0)
    near, far = args.height - 0.05, args.height + 0.25
    Image.fromarray((255 * (1 - np.clip((finite - near) / (far - near), 0, 1))).astype(np.uint8)).save(out / 'd455_depth.png')
    rgb.detach()
    depth.detach()
    product.destroy()

    # ---- outside view of the tool with the camera ------------------------------------------------------
    from isaacsim.core.utils.viewports import set_camera_view
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    flange = p3020.Kinematics(tip='d455_bracket').fk(q)[:3, 3] + base
    set_camera_view(eye=(flange + [0.55, -0.50, 0.12]).tolist(), target=(flange + [0.0, 0.0, -0.14]).tolist(),
                    camera_prim_path='/OmniverseKit_Persp')
    for _ in range(40):
        world.render()
    capture_viewport_to_file(get_active_viewport(), str(out / 'd455_tool.png'))
    for _ in range(10):
        world.render()

    worst = max((abs(f['error_mm']) for f in found), default=float('inf'))
    centre = next((f for f in found if f['bolt'] == args.bolt), None)
    ok = (centre is not None and abs(centre['pixel'][0] - cx) < 5.0 and abs(centre['pixel'][1] - cy) < 5.0
          and worst < 0.5 and frame_error < 1e-4 and hold < 2e-3)
    report = dict(result='PASS' if ok else 'FAIL', bolt=args.bolt, camera_height_m=args.height,
                  camera_prim=colour_prim, resolution=[WIDTH, HEIGHT], fx_fy_px=round(fx, 2), cx_cy_px=[cx, cy],
                  joints_rad={k: round(v, 5) for k, v in q.items()}, joint_hold_error_rad=round(hold, 6),
                  urdf_frame_vs_usd_camera_mm=round(1000 * frame_error, 4), bolts_in_view=found,
                  lid_top_depth_m=round(args.height + bolt['loose_head_top_z'] - dims['seat_z']
                                        - dims['lid']['flange_thickness'], 4),
                  tool_mass_kg={n: round(m, 4) for n, m in masses.items() if n.startswith(('bolt_runner', 'd455', 'camera'))},
                  images=[str((out / f).relative_to(ISAACSIM_DIR)) if out.is_relative_to(ISAACSIM_DIR) else str(out / f)
                          for f in ('d455_color.png', 'd455_depth.png', 'd455_tool.png')])
    (out / 'd455.json').write_text(json.dumps(report, indent=1))
    print('P3020_D455_RESULT', json.dumps(report), flush=True)
    return ok


if __name__ == '__main__':
    main()
