"""Flange bolts on screw joints instead of thread contact, CPU PhysX: the P3020 bolt runner tightens the eight bolts.

flange_bolt_check.py simulates the thread itself (SDF meshes, GPU dynamics). That is too slow for the intake line
(scene/conveyor_diverter/intake_line.sh), which therefore keeps its CPU scene and holds each bolt with a screw joint
(scene/flange_closure/screw_joint.py). This script checks that stand-in on its own, with the settings the line uses
(scene/conveyor_diverter/config/seal.yaml: speeds, torque, torque stop, bolt order):

  settle    the bolts rest on the thread stops, heads 17 mm above the lid (as after the lid has been put on)
  engage    joints on, stops off: nothing may jump
  tighten   socket over the head at 30 rpm, run down at 240 rpm / 8 N m, torque stop (lid_seal.TorqueStop)
  release   one second without the tool: the bolts may not turn back or rise
  pull      2 kN upward on the lid: it may not lift

    bash isaacsim/doosan_p3020/sim/flange_bolt.sh --screw --headless
    ~/isaacsim/python.sh isaacsim/doosan_p3020/sim/screw_bolt_check.py --headless --robot-xyz -0.25 1.25 0.40

--robot-xyz is the robot base relative to the bottom centre of the overpack; the second line is where the line's
ARM #3 stands (plinth 0.80 m, overpack at the seal stop). Prints SCREW_BOLT_RESULT PASS / FAIL and writes
artifacts/flange_bolt/report_screw.json.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_p3020
ISAACSIM_DIR = ROBOT_DIR.parent
sys.path.insert(0, str(ISAACSIM_DIR))                           # doosan_p3020.…
sys.path.insert(0, str(ISAACSIM_DIR / 'scene'))                 # flange_closure.…, conveyor_diverter.…
ASSETS = ISAACSIM_DIR / 'scene' / 'assets' / 'overpack_320l_flange'


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--physics-hz', type=int, default=120)
    ap.add_argument('--robot-xyz', type=float, nargs=3, default=(-1.05, 0.0, 0.0),
                    help='robot base relative to the bottom centre of the overpack')
    ap.add_argument('--bolts', type=int, default=8, help='how many bolts the robot drives')
    ap.add_argument('--pull', type=float, default=2000.0, help='upward test force on the lid, N')
    ap.add_argument('--stiffness', type=float, default=None, help='slide drive stiffness, N/m (screw_joint.STIFFNESS)')
    ap.add_argument('--render-fps', type=float, default=15.0)
    ap.add_argument('--trace', type=int, nargs='?', const=10, default=0, metavar='HZ',
                    help='print the driven bolt and the tool this many times a second (10)')
    ap.add_argument('--contacts', action='store_true',
                    help='print what touched the socket in every step in which it jumped more than 1 mm')
    ap.add_argument('--report', default=str(ROBOT_DIR / 'artifacts' / 'flange_bolt' / 'report_screw.json'))
    return ap.parse_args()


def main():
    args = parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless, 'width': 1280, 'height': 900})
    failed = False
    try:
        report = run(app, args)
        out = Path(args.report)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, indent=1))
        print('SCREW_BOLT_REPORT', out, flush=True)
        failed = not report['passed']
    except BaseException:
        import traceback
        traceback.print_exc()
        failed = True
    finally:
        app.close()
    sys.exit(1 if failed else 0)


def run(app, args):
    import numpy as np
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation, RigidPrim
    from pxr import Gf, PhysxSchema, UsdGeom, UsdLux, UsdPhysics
    from conveyor_diverter import lid_seal as ls
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020
    from flange_closure import screw_joint

    spec = ls.load_seal()
    dims, bolt, n, hz = spec.dims, spec.dims['bolt'], spec.bolt_count, args.physics_hz
    pitch = screw_joint.PITCH_M
    stiffness = args.stiffness or screw_joint.STIFFNESS
    loose, seated = bolt['loose_origin_z'], bolt['seated_origin_z']

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, '/World')
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    api = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    api.CreateEnableGPUDynamicsAttr(False)                   # the point of the screw joints: CPU PhysX
    api.CreateBroadphaseTypeAttr('MBP')
    api.CreateSolverTypeAttr('TGS')
    api.CreateTimeStepsPerSecondAttr(hz)
    UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(900)
    floor = UsdGeom.Cube.Define(stage, '/World/Floor')
    floor.CreateSizeAttr(1.0)
    floor.AddTranslateOp().Set(Gf.Vec3d(-0.5, 0, -0.05))
    floor.AddScaleOp().Set(Gf.Vec3f(5, 4, 0.1))
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.5, 0.5, 0.5)])
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())

    def place(path, usd, pos, yaw_deg=0.0, flip=False):
        prim = stage.DefinePrim(path, 'Xform')
        prim.GetReferences().AddReference(str(usd))
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
        x.AddRotateZOp().Set(float(yaw_deg))
        if flip:
            x.AddRotateXOp().Set(180.0)
        return prim

    body = place('/World/Overpack/body', ASSETS / 'Overpack320L_FlangeBody.usda', (0, 0, 0))
    UsdPhysics.RigidBodyAPI(body).CreateKinematicEnabledAttr(True)           # as on the line: held while it is bolted
    place('/World/Overpack/lid', ASSETS / 'Overpack320L_FlangeLid.usda', (0, 0, dims['seat_z'] + 0.002))
    rng = np.random.default_rng(3)
    bolt_bodies = []
    for k, (x, y) in enumerate(dims['bolt_xy']):
        a = rng.uniform(0, 2 * math.pi)
        place(f'/World/Overpack/bolts/bolt_{k}', ASSETS / 'M16_Bolt.usda',
              (x + 0.0003 * math.cos(a), y + 0.0003 * math.sin(a), loose + 0.001), rng.uniform(0, 360), flip=True)
        bolt_bodies.append(f'/World/Overpack/bolts/bolt_{k}/factory_bolt_loose')
    parts = screw_joint.author(stage, '/World/Overpack/screws', '/World/Overpack/body', bolt_bodies, dims,
                               stiffness=stiffness)
    tool = p3020.tool_info()
    kin = p3020.Kinematics()
    base = np.array(args.robot_xyz, dtype=float)
    place('/World/Robot', p3020.USD, base)
    for prim in stage.GetPrimAtPath('/World/Robot').GetChildren():           # the base joint is anchored in world coordinates
        joint = UsdPhysics.Joint(prim) if prim.IsA(UsdPhysics.Joint) else None
        if joint is not None and not joint.GetBody0Rel().GetTargets():
            joint.GetLocalPos0Attr().Set(Gf.Vec3f(*map(float, base)))
    pins = p3020.author_cpu_socket(stage, '/World/Robot')
    print('SCREW_BOLT_SOCKET', len(pins['pins']), 'drive pins,', len(pins['walls_off']), 'walls off', flush=True)
    for _ in range(3):
        app.update()

    world = World(physics_dt=1 / hz, rendering_dt=1 / 60, stage_units_in_meters=1.0,
                  physics_prim_path='/World/PhysicsScene', backend='numpy', device='cpu')
    physics = world.get_physics_context()
    physics.enable_gpu_dynamics(False)
    physics.set_broadphase_type('MBP')
    bolts = RigidPrim(prim_paths_expr='/World/Overpack/bolts/bolt_.*/factory_bolt_loose', name='bolts')
    lid = RigidPrim(prim_paths_expr='/World/Overpack/lid', name='lid')
    robot = Articulation(prim_paths_expr='/World/Robot', name='robot')
    socket = RigidPrim(prim_paths_expr='/World/Robot/bolt_runner_socket', name='socket')
    for view in (bolts, lid, robot, socket):
        world.scene.add(view)
    world.reset()

    coupling = screw_joint.ScrewCoupling(n, pitch, travel=loose - seated)
    touched = []
    if args.contacts:
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath('/World/Robot/bolt_runner_socket')).CreateThresholdAttr(0.0)

        def on_contact(headers, data):
            for h in headers:
                pair = (str(PhysicsSchemaTools.intToSdfPath(h.collider0)), str(PhysicsSchemaTools.intToSdfPath(h.collider1)))
                for c in data[h.contact_data_offset:h.contact_data_offset + h.num_contact_data]:
                    touched.append((pair, tuple(round(float(v), 3) for v in c.normal),
                                    tuple(round(float(v), 2) for v in c.impulse), round(1000 * float(c.separation), 3)))

        state_sub = get_physx_simulation_interface().subscribe_contact_report_events(on_contact)
    state = dict(step=0, wall=0.0, drawn=0.0, engaged=False, written=[None] * n, braked=[None] * n, focus=0, stop=None,
                 spin=None, speed=0.0)

    def yaw_of(q):                                           # wxyz; heading of the body X axis
        return np.arctan2(2 * (q[:, 1] * q[:, 2] + q[:, 0] * q[:, 3]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))

    arm = [robot.get_dof_index(name) for name in p3020.ARM]
    i_slide = robot.get_dof_index(tool['joints']['slide'])
    i_spin = robot.get_dof_index(tool['joints']['spindle'])
    kps, kds = robot.get_gains()
    approach_z, transit_z = spec.approach_z(0.0), spec.transit_z(0.0)      # transit: over the lid's collar
    work_z = spec.work_z(0.0, tool['socket']['pocket_depth'])
    seat_slide = tool['slide']['stroke'] - spec.preload
    pose = dict(q=None, xyz=None)

    def command(xyz):
        q = kin.ik_down(np.asarray(xyz) - base, seed=pose['q'])
        pose.update(q=q, xyz=np.asarray(xyz, float))
        robot.set_joint_position_targets(np.array([[q[name] for name in p3020.ARM]]), joint_indices=arm)
        return q

    def motor(rpm, torque):
        w = rpm * math.pi / 30
        kds[0, i_spin] = torque / abs(w) if w else 0.5
        kps[0, i_spin] = 0.0
        robot.set_gains(kps=kps, kds=kds)
        # never more than the stall torque (the velocity drive alone would push harder when the spindle is thrown back)
        robot.set_max_efforts(np.array([[torque if w else spec.torque]]), joint_indices=[i_spin])
        robot.set_joint_velocity_targets(np.array([[w]]), joint_indices=[i_spin])

    def step(lid_force=0.0):
        if lid_force:
            lid.apply_forces_and_torques_at_pos(forces=np.array([[0.0, 0.0, lid_force]]), is_global=True)
        if state['step'] and state['step'] % max(1, hz // 60) == 0:
            p3020.gravity_feedforward(robot, arm)
        t0 = time.perf_counter()
        world.step(render=False)
        if not args.headless and t0 - state['drawn'] >= 1.0 / args.render_fps:
            world.render()
            state['drawn'] = t0
        state['wall'] += time.perf_counter() - t0
        state['step'] += 1
        p, q = bolts.get_world_poses()
        if args.contacts:
            slide = float(robot.get_joint_positions()[0, i_slide])
            if state.get('slide') is not None and abs(slide - state['slide']) > 0.001:
                print(f"CONTACTS t={state['step'] / hz:.3f} slide {1000 * state['slide']:.1f} -> {1000 * slide:.1f} mm", flush=True)
                for pair, normal, impulse, sep in touched:
                    print('   ', pair[0].split('/World/')[-1], '|', pair[1].split('/World/')[-1], 'n', normal, 'J', impulse,
                          'sep', sep, flush=True)
            state['slide'] = slide
            touched.clear()
        spin = float(robot.get_joint_positions()[0, i_spin])  # spindle speed from its encoder, not the solver's velocity
        state['speed'] = 0.0 if state['spin'] is None else (spin - state['spin']) * hz
        state['spin'] = spin
        if state['engaged']:                                 # the screw: turn angle -> slide target (next step)
            for k, x in enumerate(coupling.update(yaw_of(q), p[:, 2] - loose, stiffness)):
                if state['written'][k] is None or abs(x - state['written'][k]) > 1e-7:
                    screw_joint.set_target(stage, parts['joints'][k], x)
                    state['written'][k] = x
                brake = coupling.torque[k]
                if state['braked'][k] is None or abs(brake - state['braked'][k]) > 0.01:
                    screw_joint.set_brake(stage, parts['joints'][k], brake)
                    state['braked'][k] = brake
        if args.trace and state['step'] % max(1, hz // args.trace) == 0:
            k = state['focus']
            jp, jv = robot.get_joint_positions()[0], robot.get_joint_velocities()[0]
            sx = socket.get_world_poses()[0][0]
            print(f"TRACE t={state['step'] / hz:6.2f} bolt{k} z={1000 * (p[k, 2] - seated):+7.3f} mm "
                  f"off={1000 * float(np.hypot(sx[0] - p[k, 0], sx[1] - p[k, 1])):6.1f} mm "
                  f"turns={coupling.turns[k]:+6.3f} target={1000 * coupling.target(k):+7.3f} mm "
                  f"spindle={state['speed'] * 30 / math.pi:+7.1f} ({jv[i_spin] * 30 / math.pi:+7.1f}) rpm "
                  f"brake={state['braked'][k] or 0:5.2f} N m slide={1000 * jp[i_slide]:5.1f} mm "
                  f"{state['stop'].mode if state['stop'] else '-'}", flush=True)
        return p[:, 2].copy()

    def move(target, seconds):
        start = pose['xyz'].copy()
        steps = max(1, int(seconds * hz))
        for i in range(1, steps + 1):
            s = i / steps
            command(start + (np.asarray(target) - start) * (s * s * (3 - 2 * s)))
            z = step()
        return z

    phases = []

    def phase(name, **extra):
        entry = dict(phase=name, **extra)
        phases.append(entry)
        print('SCREW_BOLT_PHASE', json.dumps(entry), flush=True)

    order = list(spec.order)[:max(0, min(args.bolts, n))]
    # ---- settle: the bolts stand on the thread stops ------------------------------------------------
    x0, y0 = dims['bolt_xy'][order[0]]
    q = command((x0, y0, transit_z))
    start = np.zeros((1, robot.num_dof))
    for name, i in zip(p3020.ARM, arm):
        start[0, i] = q[name]
    start[0, i_slide] = tool['slide']['stroke']
    robot.set_joint_positions(start)
    robot.set_joint_velocities(np.zeros((1, robot.num_dof)))
    motor(0.0, 0.0)
    for _ in range(hz // 2):
        z = step()
    rest = z - loose
    lid_z0 = float(lid.get_world_poses()[0][0, 2])
    sp = socket.get_world_poses()[0][0]
    phase('settle', bolt_above_loose_mm=[round(1000 * float(v), 3) for v in rest],
          lid_gap_mm=round(1000 * (lid_z0 - dims['seat_z']), 3),
          tcp_error_mm=round(1000 * float(np.hypot(sp[0] - x0, sp[1] - y0)), 3))
    # ---- engage: joints on, stops off ----------------------------------------------------------------
    p, quat = bolts.get_world_poses()
    coupling.reset(yaw_of(quat))
    for k in range(n):
        screw_joint.set_target(stage, parts['joints'][k], 0.0)
    screw_joint.engage(stage, parts['joints'], parts['stops'])
    state['engaged'] = True
    xy0 = p[:, :2].copy()
    for _ in range(hz // 4):
        z = step()
    p, _ = bolts.get_world_poses()
    jump = z - loose - rest
    phase('engage', max_height_jump_mm=round(1000 * float(np.abs(jump).max()), 3),
          max_side_jump_mm=round(1000 * float(np.hypot(*(p[:, :2] - xy0).T).max()), 3),
          bolt_above_loose_mm=[round(1000 * float(v), 3) for v in z - loose])
    # ---- tighten -------------------------------------------------------------------------------------
    records = {}
    stop = state['stop'] = ls.TorqueStop(spec, hz, seat_slide, motor)
    step0, wall0 = state['step'], state['wall']
    for k in order:
        state['focus'] = k
        x, y = dims['bolt_xy'][k]
        move((x, y, transit_z), 1.5)
        move((x, y, approach_z), 0.5)
        for _ in range(hz // 4):
            z = step()
        sp = socket.get_world_poses()[0][0]
        landing = float(np.hypot(sp[0] - x, sp[1] - y))
        motor(spec.slow_rpm, spec.engage_torque)
        move((x, y, work_z), 1.0)
        for _ in range(int(spec.engage * hz)):
            z = step()
        turns0, t0 = coupling.turns[k], state['step']
        stop.start(state['step'])
        while state['step'] - t0 < spec.bolt_timeout * hz:
            z = step()
            if stop.update(state['step'], state['speed'],
                           float(robot.get_joint_positions()[0, i_slide])):
                break
        motor(0.0, 0.0)
        error = float(z[k] - seated)
        records[k] = dict(bolt=k, seated=bool(abs(error) <= spec.seated_within), head_error_mm=round(1000 * error, 3),
                          seconds=round((state['step'] - t0) / hz, 3), stopped_by=stop.by or 'timeout',
                          torque_nm=round(stop.torque, 2), jams=stop.jams, turns=round(coupling.turns[k], 3),
                          turns_at_slow_start=round(turns0, 3), socket_xy_error_mm=round(1000 * landing, 3),
                          clamp_n=round(coupling.force[k], 1))
        move((x, y, transit_z), 0.8)
    rate = (state['step'] - step0) / max(state['wall'] - wall0, 1e-9)
    z_seated, lid_seated = z.copy(), float(lid.get_world_poses()[0][0, 2])
    phase('tighten', order=order, bolts=[records[k] for k in order], steps_per_second=round(rate, 1),
          realtime_ratio=round(rate / hz, 2), lid_gap_mm=round(1000 * (lid_seated - dims['seat_z']), 3))
    # ---- release -------------------------------------------------------------------------------------
    turns0 = list(coupling.turns)
    for _ in range(hz):
        z = step()
    back = max(abs(coupling.turns[k] - turns0[k]) for k in order) * 360.0
    phase('release', max_back_rotation_deg=round(back, 3),
          max_bolt_rise_mm=round(1000 * float((z - z_seated)[order].max()), 4))
    # ---- pull ----------------------------------------------------------------------------------------
    lift = 0.0
    for i in range(2 * hz):
        z = step(lid_force=args.pull * min(1.0, i / (0.5 * hz)))
        lift = max(lift, float(lid.get_world_poses()[0][0, 2]) - lid_seated)
    for _ in range(hz // 2):
        z = step()
    phase('pull', pull_n=args.pull, max_lid_lift_mm=round(1000 * lift, 4),
          lid_lift_after_mm=round(1000 * (float(lid.get_world_poses()[0][0, 2]) - lid_seated), 4))
    full = len(order) == n
    checks = dict(rest_on_stops=bool(np.abs(rest).max() < 0.0015), engage_without_jump=bool(np.abs(jump).max() < 0.0005),
                  all_seated=all(records[k]['seated'] for k in order), no_back_rotation=bool(back < 5.0),
                  lid_held=bool(lift < 0.0005) or not full)
    passed = all(checks.values())
    print('SCREW_BOLT_RESULT', 'PASS' if passed else 'FAIL', json.dumps(checks), flush=True)
    return dict(passed=bool(passed), checks=checks, physics='CPU PhysX (TGS)', physics_hz=hz, pitch_m=pitch,
                stiffness_n_per_m=stiffness, max_force_n=screw_joint.MAX_FORCE, robot_base_xyz=[float(v) for v in base],
                rpm=spec.rpm, torque_nm=spec.torque, bolts_driven=len(order), steps_per_second=round(rate, 1),
                realtime_ratio=round(rate / hz, 2), phases=phases)


if __name__ == '__main__':
    main()
