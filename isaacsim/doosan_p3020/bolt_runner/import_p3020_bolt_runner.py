#!/usr/bin/env python3
"""Import ../assets/p3020_bolt_runner_description/urdf/p3020_bolt_runner.urdf with Isaac Sim's URDF importer.

bash isaacsim/doosan_p3020/sim/flange_bolt.sh --import
(or: ~/isaacsim/python.sh isaacsim/doosan_p3020/bolt_runner/import_p3020_bolt_runner.py)

Writes ../usd/p3020_bolt_runner/P3020_BoltRunner.usd. `package://` mesh paths are resolved
against ../assets/doosan_robot2 and ../assets, so no ROS installation is needed. After the
import the joint drives are set:
  joint_1..joint_6      stiff position drives (the robot holds its commanded pose; add
                        p3020_bolt_runner.gravity_feedforward for the weight of the arm)
  bolt_runner_slide     spring: 1000 N/m towards full extension (URDF has no element for a spring)
  bolt_runner_spindle   velocity drive, off; run it as a motor curve (damping = stall torque / free speed)
links that are only frames get a negligible mass (PhysX would give each of them 1 kg),
and NVIDIA's RealSense D455 (scene/assets/sensors/nvidia_realsense, scene/flange_closure/cache_assets.py) is put on the
d455_bracket link the way the M0609 lesson robot carries it (isaacpjt/M0609/robot/m0609_rg2_d455.usd): a payload
under the bracket link, its own rigid body API removed so that it moves with the link, its IMU switched off.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import sys
import tempfile

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_p3020
ISAACSIM_DIR = ROBOT_DIR.parent
DESCRIPTION = ROBOT_DIR / 'assets' / 'p3020_bolt_runner_description'
URDF = DESCRIPTION / 'urdf' / 'p3020_bolt_runner.urdf'
PACKAGES = {'dsr_description2': ROBOT_DIR / 'assets' / 'doosan_robot2' / 'dsr_description2',
            'p3020_bolt_runner_description': DESCRIPTION}
OUT = ROBOT_DIR / 'usd' / 'p3020_bolt_runner' / 'P3020_BoltRunner.usd'
# N m/rad, N m s/rad. The damping gives the drives a time constant of 0.02 s: with 2.0e5 (0.1 s) the arm was
# still 0.1 mm from its target half a second after a 1.5 s move, with 4.0e4 it is there within 0.002 mm.
ARM_KP, ARM_KD = 2.0e6, 4.0e4


def main():
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    try:
        convert()
    except BaseException:
        import traceback
        traceback.print_exc()
        app.close()
        sys.exit(1)
    app.close()


def convert():
    import omni.kit.commands
    from isaacsim.core.utils.extensions import enable_extension
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics
    enable_extension('isaacsim.asset.importer.urdf')
    tool = json.loads((DESCRIPTION / 'config' / 'bolt_runner.json').read_text())

    text = URDF.read_text()
    for name, folder in PACKAGES.items():
        if not folder.is_dir():
            raise SystemExit(f'missing {folder}')
        text = text.replace(f'package://{name}/', f'{folder}/')
    if 'package://' in text:
        raise SystemExit('unresolved package:// path in the URDF')
    with tempfile.TemporaryDirectory() as tmp:
        urdf = Path(tmp) / 'p3020_bolt_runner.urdf'
        urdf.write_text(text)
        _, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
        cfg.merge_fixed_joints = False          # keep link_4, base and bolt_runner_tcp as frames
        cfg.fix_base = True
        cfg.convex_decomp = False               # one convex hull per collision element
        cfg.import_inertia_tensor = True
        cfg.self_collision = False
        cfg.distance_scale = 1.0
        cfg.make_default_prim = True
        cfg.create_physics_scene = False
        cfg.collision_from_visuals = False
        OUT.parent.mkdir(parents=True, exist_ok=True)
        for old in [OUT] + list((OUT.parent / 'configuration').glob('*')) if OUT.parent.is_dir() else []:
            if old.is_file():
                old.unlink()
        ok, path = omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=str(urdf), import_config=cfg,
                                             dest_path=str(OUT))
        if not ok or not OUT.is_file():
            raise SystemExit('URDF import failed')

    stage = Usd.Stage.Open(str(OUT))
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.Joint)}
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    per_deg = math.pi / 180.0
    for name in ('joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6'):
        d = UsdPhysics.DriveAPI.Apply(joints[name], 'angular')
        d.CreateTypeAttr('force')
        d.CreateStiffnessAttr(ARM_KP * per_deg)
        d.CreateDampingAttr(ARM_KD * per_deg)
    spring = UsdPhysics.DriveAPI.Apply(joints[tool['joints']['slide']], 'linear')
    spring.CreateTypeAttr('force')
    spring.CreateStiffnessAttr(tool['slide']['spring_n_per_m'])
    spring.CreateDampingAttr(tool['slide']['damping_n_s_per_m'])
    spring.CreateTargetPositionAttr(tool['slide']['stroke'])
    spring.CreateMaxForceAttr(200.0)
    motor = UsdPhysics.DriveAPI.Apply(joints[tool['joints']['spindle']], 'angular')
    motor.CreateTypeAttr('force')
    motor.CreateStiffnessAttr(0.0)
    motor.CreateDampingAttr(0.0)
    motor.CreateTargetVelocityAttr(0.0)
    motor.CreateMaxForceAttr(tool['spindle']['max_torque_nm'])
    # A URDF link without <inertial> (base, bolt_runner_tcp, camera frames) becomes a body with mass 0, which
    # PhysX reads as "not set" and replaces by 1 kg: four phantom kilograms on the tool. They are frames.
    frames = []
    for body in bodies:
        mass = UsdPhysics.MassAPI(body)
        if not mass.GetMassAttr().Get():
            mass.CreateMassAttr(1.0e-4)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1.0e-8, 1.0e-8, 1.0e-8))
            frames.append(body.GetName())
    camera = tool['camera']
    camera_usd = ISAACSIM_DIR / camera['usd']
    if not camera_usd.is_file():
        raise SystemExit(f'missing {camera_usd}: run ~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py')
    bracket = next(p for p in bodies if p.GetName() == camera['link'])
    mount = camera['usd_mount']
    d455 = stage.DefinePrim(bracket.GetPath().AppendChild(mount['prim']))
    d455.GetPayloads().AddPayload(os.path.relpath(camera_usd, OUT.parent))
    x = UsdGeom.Xformable(d455)
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*mount['translate']))
    x.AddRotateZYXOp().Set(Gf.Vec3f(*mount['rotateZYX_deg']))
    sensor = d455.GetChild('RSD455')
    sensor.RemoveAPI(UsdPhysics.RigidBodyAPI)        # part of the bracket link, not a body of its own
    sensor.RemoveAPI(PhysxSchema.PhysxRigidBodyAPI)
    sensor.RemoveAPI(UsdPhysics.MassAPI)             # its weight is in the bracket link's inertia (URDF)
    sensor.GetChild('Imu_Sensor').SetActive(False)
    cameras = {p.GetName(): str(p.GetPath()) for p in Usd.PrimRange(d455) if p.IsA(UsdGeom.Camera)}
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    for root in roots:
        api = PhysxSchema.PhysxArticulationAPI.Apply(root)
        api.CreateSolverPositionIterationCountAttr(32)     # the socket turns a bolt in an SDF thread
        api.CreateSolverVelocityIterationCountAttr(1)
        api.CreateSleepThresholdAttr(0.0)
        api.CreateEnabledSelfCollisionsAttr(False)
    stage.GetRootLayer().Save()
    info = dict(usd=str(OUT.relative_to(ISAACSIM_DIR)), default_prim=str(stage.GetDefaultPrim().GetPath()),
                articulation_roots=[str(p.GetPath()) for p in roots],
                links=[p.GetName() for p in bodies],
                frame_links=frames, joints={n: p.GetTypeName() for n, p in joints.items()}, cameras=cameras,
                meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage), up=str(UsdGeom.GetStageUpAxis(stage)))
    print('P3020_BOLT_RUNNER_IMPORT', json.dumps(info), flush=True)


if __name__ == '__main__':
    main()
