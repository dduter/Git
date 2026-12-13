#!/usr/bin/env python3
"""Import Doosan's official H2515 URDF with Isaac Sim's URDF importer.

~/isaacsim/python.sh isaacsim/doosan_h2515/drum_wash/import_h2515.py   (or: bash isaacsim/doosan_h2515/sim/drum_decon.sh --import)

Reads ../assets/doosan_robot2 (cache_doosan_h2515.py) and writes ../usd/h2515/H2515.usd (+ H2515.json). `package://` mesh paths are resolved against the cached description, so
no ROS installation is needed. After the import:
  joint_1..joint_6  stiff position drives (the arm holds its commanded pose); torque and speed limits are
                    the URDF's
  articulation      no self collision, never sleeps
The joints live at /h2515/joints/joint_N, the links at /h2515/link_N; link_6 is the tool flange (its z axis
points out of the flange).
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import tempfile

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_h2515
DESCRIPTION = ROBOT_DIR / 'assets' / 'doosan_robot2' / 'dsr_description2'
URDF = DESCRIPTION / 'urdf' / 'h2515.white.urdf'
OUT = ROBOT_DIR / 'usd' / 'h2515' / 'H2515.usd'
ARM_KP, ARM_KD = 1.0e6, 1.0e5            # N m/rad, N m s/rad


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
    import numpy as np
    import omni.kit.commands
    from isaacsim.core.utils.extensions import enable_extension
    from pxr import PhysxSchema, Usd, UsdGeom, UsdPhysics
    enable_extension('isaacsim.asset.importer.urdf')
    if not URDF.is_file():
        raise SystemExit(f'missing {URDF}: run drum_wash/cache_doosan_h2515.py')
    text = URDF.read_text().replace('package://dsr_description2/', f'{DESCRIPTION}/')
    if 'package://' in text:
        raise SystemExit('unresolved package:// path in the URDF')
    with tempfile.TemporaryDirectory() as tmp:
        urdf = Path(tmp) / 'h2515.urdf'
        urdf.write_text(text)
        _, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
        cfg.merge_fixed_joints = False
        cfg.fix_base = True
        cfg.convex_decomp = False               # one convex hull per collision element
        cfg.import_inertia_tensor = True
        cfg.self_collision = False
        cfg.distance_scale = 1.0
        cfg.make_default_prim = True
        cfg.create_physics_scene = False
        cfg.collision_from_visuals = False
        OUT.parent.mkdir(parents=True, exist_ok=True)
        for old in [OUT] + list((OUT.parent / 'configuration').glob('*')):
            if old.is_file():
                old.unlink()
        ok, _ = omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=str(urdf), import_config=cfg,
                                          dest_path=str(OUT))
        if not ok or not OUT.is_file():
            raise SystemExit('URDF import failed')

    stage = Usd.Stage.Open(str(OUT))
    joints = {p.GetName(): p for p in stage.Traverse() if p.IsA(UsdPhysics.RevoluteJoint)}
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    per_deg = math.pi / 180.0
    report = {}
    for name in sorted(joints):
        drive = UsdPhysics.DriveAPI.Apply(joints[name], 'angular')
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr(ARM_KP * per_deg)
        drive.CreateDampingAttr(ARM_KD * per_deg)
        joint = UsdPhysics.RevoluteJoint(joints[name])
        speed = joints[name].GetAttribute('physxJoint:maxJointVelocity')
        report[name] = dict(path=str(joints[name].GetPath()), axis=joint.GetAxisAttr().Get(),
                            limits_deg=[round(joint.GetLowerLimitAttr().Get(), 2), round(joint.GetUpperLimitAttr().Get(), 2)],
                            max_velocity_deg_s=round(float(speed.Get()), 2) if speed and speed.Get() else None,
                            max_torque=drive.GetMaxForceAttr().Get())
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    for root in roots:
        api = PhysxSchema.PhysxArticulationAPI.Apply(root)
        api.CreateSleepThresholdAttr(0.0)
        api.CreateEnabledSelfCollisionsAttr(False)
    stage.GetRootLayer().Save()

    # Link extents in each link's own frame: what the collision capsules of the planner are measured from.
    stage = Usd.Stage.Open(str(OUT))
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
    extents = {}
    bodies = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    roots = [p for p in stage.Traverse() if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    for body in bodies:
        box = cache.ComputeUntransformedBound(body).ComputeAlignedRange()
        extents[body.GetName()] = [np.round(box.GetMin(), 3).tolist(), np.round(box.GetMax(), 3).tolist()]
    mass = sum(float(UsdPhysics.MassAPI(b).GetMassAttr().Get() or 0) for b in bodies)
    info = dict(usd=str(OUT.relative_to(ROBOT_DIR.parent)), default_prim=str(stage.GetDefaultPrim().GetPath()),
                articulation_roots=[str(p.GetPath()) for p in roots], links=[p.GetName() for p in bodies],
                mass_kg=round(mass, 2), joints=report, link_extents_m=extents,
                meters_per_unit=UsdGeom.GetStageMetersPerUnit(stage), up=str(UsdGeom.GetStageUpAxis(stage)))
    (OUT.parent / 'H2515.json').write_text(json.dumps(info, indent=1) + '\n')
    print('H2515_IMPORT', json.dumps(info), flush=True)


if __name__ == '__main__':
    main()
