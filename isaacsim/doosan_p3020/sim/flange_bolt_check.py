#!/usr/bin/env python3
"""Close the flange-bolted 320 L overpack: a Doosan P3020 with a bolt runner drives the eight lid bolts.

bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless                   # robot drives all eight bolts, cross pattern
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --loosen          # ... and takes them out again
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --driver joint    # no robot: a torque drive on each bolt (checks the closure alone)
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --fast --loosen   # same job at about 1.3 x real time
bash isaacsim/doosan_p3020/sim/flange_bolt.sh                              # watch it

The lid lies on the drum flange and eight grey M16 bolts stand loose in its holes. For every bolt the robot
(imported from ../assets/p3020_bolt_runner_description/urdf/p3020_bolt_runner.urdf) moves the socket over the head,
comes down with the spindle turning slowly until the socket drops over the hex, runs the bolt down until the
motor stalls on the lid, and lifts off. Then:
  release  nothing touches the bolts: do they stay put?
  pull     the lid is pulled up with --pull newtons: does the closure hold?
  loosen   (--loosen) the robot backs every bolt off again, leaving one thread engaged
Bolt and flange thread collide through their SDF meshes (GPU PhysX); nothing is scripted or snapped.

Measured with Isaac Sim 5.1 (240 Hz, 0.5 kg bolts, 8 N m, 240 rpm, drum body fixed):
- robot: 8 of 8 bolts started from loose, seated (7 to 9 turns, about 2 s each), held 2 kN on the lid
  (0.004 mm lift) and came out again at 12 N m. The socket lands within 0.004 mm of the bolt axis
  (gravity feedforward on the arm; without it 0.05 to 0.17 mm, and 0.1 to 0.4 mm low).
- without the shut-off at stall (--no-shutoff) the bolts seat and hold too, but only 1 of 8 came loose.
- about 0.41 x real time headless with the robot in the scene (10 ms a step; 15.5 ms before the bolts' thread
  meshes were kept to the threads, see scene/flange_closure/collision_groups.py, and before Fabric).

--fast = --thread coarse --physics-hz 120 --iterations 16 --stop torque. Measured the same way (eight bolts, then
loosened; physics steps a second, x real time):
  as above (240 Hz, 32 iterations)                            96 steps/s, 0.40 x
  --physics-hz 120                                            89 steps/s, 0.74 x   passes
  --physics-hz 120 --thread coarse                           103 steps/s, 0.86 x   passes
  --fast                                                     157 steps/s, 1.3 x    passes
- Where the step goes (240 Hz, robot tightening): about half is there with a single bolt in the scene (GPU pipeline,
  lid on flange), a third is the robot articulation, a sixth the seven bolts that are not being driven. Halving the
  solver iterations takes a third off the step. Sleeping bolts and switching scene queries off change nothing.
- The coarse thread (scene/flange_closure/coarse_thread.py, pitch 4 mm) halves the turns and the time on each bolt.
- Fewer iterations or a longer step soften the clamp: the head sinks into the lid (0.2 mm at 240 Hz and 32
  iterations, 1 to 2.4 mm at 120 Hz and 16 to 32) and the bolt turns back when the motor lets go. With the speed
  shut-off, --thread coarse --physics-hz 120 passed with 32 and with 16 iterations and failed with 24 (6.4 deg back).
- --stop torque stops that. It uses what a bolt runner knows: the spindle speed (so, by the motor curve, its torque)
  and the slide encoder (how far the socket has followed the head down). Fast until the torque climbs past half the
  stall torque or the head is 1 mm above its seat, then 30 rpm; cut when the torque holds above three quarters
  there (away from the seat only the second time), or 0.3 mm below the seat at the latest. With it 32, 24 and
  16 iterations passed: head 0.01 to 1.0 mm low, 0.04 to 0.28 deg back, lid lift under 2 kN at most 0.013 mm,
  eight of eight loosened.
- Driving all eight bolts with a drive that never shuts off (--driver joint) fails below 32 iterations at 120 Hz
  (5.5 deg back at 24, 12 deg at 16; the lid comes off at 8): --fast leaves that check at 32.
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
sys.path.insert(0, str(ISAACSIM_DIR / 'scene'))                 # flange_closure.…
ASSETS = ISAACSIM_DIR / 'scene' / 'assets' / 'overpack_320l_flange'
STAR = [0, 4, 2, 6, 1, 5, 3, 7]                     # cross pattern
# --stop torque, as fractions of the stall torque: change to the slow speed above LEVEL, cut above FINAL there,
# go back to the fast speed when the spindle turns freely again (below FREE: it was only the thread starting)
STOP_LEVEL, STOP_FINAL, STOP_FREE, SLOW_RPM = 0.5, 0.75, 0.2, 30.0
DEPTH_SLOW, DEPTH_STOP = 0.001, 0.0003              # m: slow down this far above the seat, cut this far below it
X_TO_Z = (0.70710678, 0.0, -0.70710678, 0.0)        # joint frame whose X (twist) axis is world Z


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--headless', action='store_true')
    ap.add_argument('--driver', choices=('robot', 'joint'), default='robot')
    ap.add_argument('--physics-hz', type=int, default=None, help='240, or 120 with --fast')
    ap.add_argument('--thread', choices=('factory', 'coarse'), default=None,
                    help='coarse: pitch 4 mm stand-in for the M16 thread (scene/flange_closure/coarse_thread.py)')
    ap.add_argument('--iterations', type=int, default=None,
                    help='solver position iterations for the whole scene (the assets ask for 32)')
    ap.add_argument('--stop', choices=('speed', 'torque'), default=None,
                    help='speed: cut the motor when the spindle has stalled on the seat. torque: slow down when the '
                         'torque climbs or the head nears its seat, cut on torque (spindle speed and slide only)')
    ap.add_argument('--fast', action='store_true',
                    help='--thread coarse --physics-hz 120 --iterations 16 --stop torque (each can still be given; '
                         '--driver joint keeps 32 iterations)')
    ap.add_argument('--rpm', type=float, default=240.0, help='bolt runner free speed')
    ap.add_argument('--torque', type=float, default=8.0, help='bolt runner stall torque, N m')
    ap.add_argument('--loosen-factor', type=float, default=1.5, help='loosening stall torque / tightening torque')
    ap.add_argument('--engage-seconds', type=float, default=1.0, help='slow start (30 rpm, 2 N m) while the socket lands')
    ap.add_argument('--preload', type=float, default=0.005, help='spring compression left when the bolt is seated, m')
    ap.add_argument('--push', type=float, default=10.0, help='axial force on a driven bolt, N (--driver joint)')
    ap.add_argument('--pull', type=float, default=2000.0, help='upward test force on the lid, N')
    ap.add_argument('--bolts', type=int, default=8, help='how many bolts the robot drives (the rest stay loose)')
    ap.add_argument('--robot-x', type=float, default=-1.05, help='robot base position on the X axis, drum at 0')
    ap.add_argument('--offset', type=float, default=0.0003, help='lateral start error of each bolt in its hole, m')
    ap.add_argument('--prestart-turns', type=float, default=0.0,
                    help='start each bolt already this many threads into the flange (0 = loose in the lid hole)')
    ap.add_argument('--loosen', action='store_true')
    ap.add_argument('--no-shutoff', dest='shutoff', action='store_false',
                    help='keep the motor on for 0.15 s after the bolt stops instead of cutting it at stall')
    ap.add_argument('--render-fps', type=float, default=15.0, help='viewport frames per wall-clock second (not headless)')
    ap.add_argument('--no-fabric', dest='fabric', action='store_false',
                    help='write every pose back to USD each step (slower; needed only if something reads USD xforms)')
    ap.add_argument('--report', default=str(ROBOT_DIR / 'artifacts' / 'flange_bolt' / 'report.json'))
    ap.add_argument('--trace', action='store_true', help='print the driven bolt and the tool ten times a second')
    ap.add_argument('--image', default=None, help='save a viewport image while the tool is on the last bolt')
    args = ap.parse_args()
    preset = dict(thread='coarse', physics_hz=120, iterations=16 if args.driver == 'robot' else None,
                  stop='torque') if args.fast else \
        dict(thread='factory', physics_hz=240, iterations=None, stop='speed')
    for name, value in preset.items():
        if getattr(args, name) is None:
            setattr(args, name, value)
    if args.thread == 'coarse' and args.prestart_turns > 0:
        ap.error('--prestart-turns places the bolts in phase with the Factory thread: not with --thread coarse')
    return args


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
        print('FLANGE_BOLT_REPORT', out, flush=True)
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
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020
    from flange_closure import coarse_thread
    from flange_closure import collision_groups as flange_closure

    dims = json.loads((ASSETS / 'flange_closure.json').read_text())
    n = dims['bolt_count']
    pitch = coarse_thread.PITCH_MM * coarse_thread.MM if args.thread == 'coarse' else dims['thread']['pitch']
    bolt = dims['bolt']
    hz = args.physics_hz
    robot_mode = args.driver == 'robot'

    omni.usd.get_context().new_stage()
    stage = omni.usd.get_context().get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, '/World')
    scene = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    api = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    api.CreateEnableGPUDynamicsAttr(True)                    # SDF mesh contact needs GPU dynamics
    api.CreateBroadphaseTypeAttr('GPU')
    api.CreateTimeStepsPerSecondAttr(hz)
    UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(900)
    sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
    sun.CreateIntensityAttr(2500)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(40, 20, 0))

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
    UsdPhysics.RigidBodyAPI(body).CreateRigidBodyEnabledAttr(False)          # the drum stands clamped
    place('/World/Overpack/lid', ASSETS / 'Overpack320L_FlangeLid.usda', (0, 0, dims['seat_z'] + 0.002))
    rng = np.random.default_rng(3)
    seat_origin, loose_origin = bolt['seated_origin_z'], bolt['loose_origin_z']
    start_z = loose_origin + 0.0005
    bolt_bodies = []
    for k, (x, y) in enumerate(dims['bolt_xy']):
        a, yaw, off = rng.uniform(0, 2 * math.pi), rng.uniform(0, 360), args.offset
        z = start_z
        if args.prestart_turns > 0:
            # bolt and flange thread mesh when the bolt origin is 0.008 m above its seated height with yaw 0;
            # every pitch higher is one more turn (see bolt_yaw in build_flange_bolt_overpack.py)
            z = loose_origin - args.prestart_turns * pitch
            yaw, off = bolt['seated_yaw_deg'] + 360.0 * (((z - seat_origin) / pitch) % 1.0), 0.0
        place(f'/World/Overpack/bolts/bolt_{k}', ASSETS / 'M16_Bolt.usda',
              (x + off * math.cos(a), y + off * math.sin(a), z), yaw, flip=True)
        bolt_bodies.append(f'/World/Overpack/bolts/bolt_{k}/factory_bolt_loose')

    speed = args.rpm * math.pi / 30                           # rad/s
    drives = []
    if robot_mode:
        tool = p3020.tool_info()
        kin = p3020.Kinematics()
        place('/World/Robot', p3020.USD, (args.robot_x, 0, 0))
        base = np.array([args.robot_x, 0.0, 0.0])
    else:
        UsdGeom.Scope.Define(stage, '/World/Drives')
        for k, (x, y) in enumerate(dims['bolt_xy']):
            j = UsdPhysics.Joint.Define(stage, f'/World/Drives/spin_{k}')
            j.CreateBody1Rel().SetTargets([bolt_bodies[k]])
            j.CreateLocalPos0Attr(Gf.Vec3f(x, y, start_z))
            j.CreateLocalRot0Attr(Gf.Quatf(*X_TO_Z))
            j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
            # the bolt is upside down: its local -Z is world +Z
            j.CreateLocalRot1Attr(Gf.Quatf(0.0, 0.70710678, 0.0, 0.70710678) * Gf.Quatf(*X_TO_Z))
            d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), 'rotX')
            d.CreateTypeAttr('force')
            d.CreateStiffnessAttr(0.0)
            d.CreateDampingAttr(0.0)
            d.CreateTargetVelocityAttr(0.0)
            d.CreateMaxForceAttr(float(args.torque * max(1.0, args.loosen_factor)))
            drives.append(d)
    # a bolt's SDF thread mesh meets only the flange thread; socket, lid and floor meet its convex head and shank
    flange_closure.thread_collision_groups(
        stage, '/World/CollisionGroups', bolt_bodies, '/World/Overpack/body/threads', '/World/Overpack/lid',
        ['/World/Overpack/body/collision', '/World/Floor'] + ['/World/Robot'] * robot_mode)
    if args.thread == 'coarse':
        coarse_thread.apply(stage, bolt_bodies, '/World/Overpack/body/threads')
    if args.iterations:
        # the GPU solver runs every body with the largest count in the scene, so the scene limit is what counts;
        # the bolts and the robot are set too so that the stage says what is simulated
        api.CreateMaxPositionIterationCountAttr(args.iterations)
        for path in bolt_bodies:
            stage.GetPrimAtPath(path).GetAttribute('physxRigidBody:solverPositionIterationCount').Set(args.iterations)
        if robot_mode:
            for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/Robot')):
                attr = prim.GetAttribute('physxArticulation:solverPositionIterationCount')
                if attr and attr.HasAuthoredValue():
                    attr.Set(args.iterations)
    for _ in range(3):
        app.update()

    world = World(physics_dt=1 / hz, rendering_dt=1 / 60, stage_units_in_meters=1.0,
                  physics_prim_path='/World/PhysicsScene', backend='numpy', device='cpu')
    physics = world.get_physics_context()
    # Fabric: PhysX no longer writes poses to USD (xformOps keep their start values). The viewport and the
    # RigidPrim / Articulation views used here read the live state either way.
    physics.enable_fabric(args.fabric)
    physics.enable_gpu_dynamics(True)
    physics.set_broadphase_type('GPU')
    bolts = RigidPrim(prim_paths_expr='/World/Overpack/bolts/bolt_.*/factory_bolt_loose', name='bolts')
    lid = RigidPrim(prim_paths_expr='/World/Overpack/lid', name='lid')
    world.scene.add(bolts)
    world.scene.add(lid)
    if robot_mode:
        robot = Articulation(prim_paths_expr='/World/Robot', name='robot')
        socket = RigidPrim(prim_paths_expr='/World/Robot/bolt_runner_socket', name='socket')
        world.scene.add(robot)
        world.scene.add(socket)
    cooking = time.perf_counter()
    world.reset()
    cooking = time.perf_counter() - cooking

    control_every = max(1, hz // 60)
    state = dict(step=0, wall=0.0, drawn=0.0, turns=np.zeros(n), yaw=None, focus=0)

    def yaw_of(q):                                           # wxyz; heading of the body X axis
        return np.arctan2(2 * (q[:, 1] * q[:, 2] + q[:, 0] * q[:, 3]), 1 - 2 * (q[:, 2] ** 2 + q[:, 3] ** 2))

    def read():
        p, q = bolts.get_world_poses()
        yaw = yaw_of(q)
        if state['yaw'] is not None:
            state['turns'] += ((yaw - state['yaw'] + math.pi) % (2 * math.pi) - math.pi) / (2 * math.pi)
        state['yaw'] = yaw
        return p[:, 2].copy()

    # ---- robot interface --------------------------------------------------------------------------
    if robot_mode:
        arm = [robot.get_dof_index(name) for name in p3020.ARM]
        i_slide = robot.get_dof_index(tool['joints']['slide'])
        i_spin = robot.get_dof_index(tool['joints']['spindle'])
        kps, kds = robot.get_gains()
        tcp_len = tool['tcp']['xyz_m'][2]
        approach_z = bolt['loose_head_top_z'] + 0.030
        # seated: the socket crown rests on the head top; the spring is still `preload` short of relaxed
        work_z = bolt['seated_head_top_z'] - tool['socket']['pocket_depth'] - args.preload
        pose = dict(q=None, xyz=None)

        def command(xyz):
            q = kin.ik_down(np.asarray(xyz) - base, seed=pose['q'])
            pose.update(q=q, xyz=np.asarray(xyz, float))
            robot.set_joint_position_targets(np.array([[q[name] for name in p3020.ARM]]), joint_indices=arm)
            return q

        def motor(rpm, torque):
            """Motor curve: stall torque at rest, zero torque at the free speed. rpm > 0 tightens."""
            w = rpm * math.pi / 30
            kds[0, i_spin] = torque / abs(w) if w else 0.5      # stopped: a brake
            kps[0, i_spin] = 0.0
            robot.set_gains(kps=kps, kds=kds)
            robot.set_joint_velocity_targets(np.array([[w]]), joint_indices=[i_spin])

        slow_speed = SLOW_RPM * math.pi / 30
        seat_slide = tool['slide']['stroke'] - args.preload     # slide position with the socket on a seated head

        def torque_stop(run, w, slide):
            """--stop torque: True when the motor is to be cut. w: spindle speed (rad/s), slide: slide position (m).

            The drive follows a motor curve, so its torque is stall torque x (1 - speed / free speed): the speed is
            the torque sensor. The tool is held at a known height and the socket rests on the head, so the slide
            tells how high the head still is. A torque that builds up away from the seat is taken for a jam once
            (the fast speed is tried again); the second time it stops the motor, because a socket that has not
            dropped over the hex reads too high.
            """
            depth = seat_slide - slide                           # head above its seat
            near = depth < DEPTH_SLOW
            if run['mode'] == 'fast':
                torque = args.torque * max(0.0, 1.0 - w / speed)
                run['up'] = run['up'] or w > 0.7 * speed or (state['step'] - run['since']) / hz > 0.3
                if (run['up'] and torque > STOP_LEVEL * args.torque) or near:
                    motor(SLOW_RPM, args.torque)
                    run.update(mode='slow', since=state['step'], high=0, low=0)
                return False
            torque = args.torque * max(0.0, 1.0 - w / slow_speed)
            run['high'] = run['high'] + 1 if torque > STOP_FINAL * args.torque else 0
            run['low'] = run['low'] + 1 if torque < STOP_FREE * args.torque else 0
            if depth < -DEPTH_STOP or (run['high'] >= 2 and (near or run['jams'])):
                return True
            jam = run['high'] >= 2
            run['jams'] += jam
            if (jam or run['low'] >= int(0.1 * hz)) and not near:    # the thread starting, or a jam: run down again
                motor(args.rpm, args.torque)
                run.update(mode='fast', since=state['step'], up=False)
            return False

    def step(bolt_force=None, lid_force=0.0):
        if bolt_force is not None:
            bolts.apply_forces_and_torques_at_pos(forces=bolt_force, is_global=True)
        if lid_force:
            lid.apply_forces_and_torques_at_pos(forces=np.array([[0.0, 0.0, lid_force]]), is_global=True)
        if robot_mode and state['step'] and state['step'] % control_every == 0:    # 60 times a second
            p3020.gravity_feedforward(robot, arm)
        t0 = time.perf_counter()
        world.step(render=False)
        # The picture is drawn on the wall clock, apart from the physics: world.step(render=True) would also
        # run a whole rendering_dt of physics (four more steps), unseen by the step count here.
        if not args.headless and t0 - state['drawn'] >= 1.0 / args.render_fps:
            world.render()
            state['drawn'] = t0
        state['wall'] += time.perf_counter() - t0
        state['step'] += 1
        z = read()
        if args.trace and state['step'] % (hz // 10) == 0:
            k = state['focus']
            line = (f"TRACE t={state['step'] / hz:6.2f} bolt{k} z={1000 * (z[k] - seat_origin):+7.3f} mm "
                    f"turns={-state['turns'][k]:+7.3f}")
            if robot_mode:
                jp, jv = robot.get_joint_positions()[0], robot.get_joint_velocities()[0]
                sp = socket.get_world_poses()[0][0]
                x, y = dims['bolt_xy'][k]
                line += (f" spindle={jv[i_spin] * 30 / math.pi:+7.1f} rpm slide={1000 * jp[i_slide]:5.1f} mm "
                         f"socket xy err=({1000 * (sp[0] - x):+.2f},{1000 * (sp[1] - y):+.2f}) mm")
            print(line, flush=True)
        return z

    def move(target, seconds):
        start = pose['xyz'].copy()
        steps = max(1, int(seconds * hz))
        for i in range(1, steps + 1):
            s = i / steps
            s = s * s * (3 - 2 * s)
            command(start + (np.asarray(target) - start) * s)
            z = step()
        return z

    def set_drive(k, velocity, torque):                      # --driver joint; rad/s about world +Z
        drives[k].GetTargetVelocityAttr().Set(float(math.degrees(velocity)))
        drives[k].GetDampingAttr().Set(float(torque / abs(math.degrees(velocity))) if velocity else 0.0)

    def phase(name):
        mark = dict(step=state['step'], wall=state['wall'])

        def done(**extra):
            steps = state['step'] - mark['step']
            ms = 1000 * (state['wall'] - mark['wall']) / max(steps, 1)
            entry = dict(phase=name, sim_seconds=round(steps / hz, 3), ms_per_step=round(ms, 3),
                         realtime_ratio=round((1000 / hz) / ms, 2) if ms else None, **extra)
            print('FLANGE_BOLT_PHASE', json.dumps(entry), flush=True)
            return entry
        return done

    def stalled(hist, k, low):
        window = int(0.15 * hz)
        if len(hist) <= window:
            return False
        dz = abs(hist[-1][0] - hist[-1 - window][0])
        dturn = abs(hist[-1][1] - hist[-1 - window][1])
        return low and dz < 2e-5 and dturn < 0.01

    def capture():
        from isaacsim.core.utils.viewports import set_camera_view
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        set_camera_view(eye=[1.25, -1.55, 1.95], target=[-0.45, 0.05, 0.95], camera_prim_path='/OmniverseKit_Persp')
        for _ in range(40):
            world.render()
        Path(args.image).parent.mkdir(parents=True, exist_ok=True)
        capture_viewport_to_file(get_active_viewport(), args.image)
        for _ in range(10):
            world.render()

    # ---- settle -----------------------------------------------------------------------------------
    phases = []
    order = STAR[:max(0, min(args.bolts, n))] if robot_mode else list(range(n))
    done = phase('settle')
    if robot_mode:
        x0, y0 = dims['bolt_xy'][order[0]]
        q = command((x0, y0, approach_z + 0.10))
        start = np.zeros((1, robot.num_dof))
        for name, i in zip(p3020.ARM, arm):
            start[0, i] = q[name]
        start[0, i_slide] = tool['slide']['stroke']
        robot.set_joint_positions(start)
        robot.set_joint_velocities(np.zeros((1, robot.num_dof)))
        motor(0.0, 0.0)
    z = read()
    for _ in range(hz // 2):
        z = step()
    lid_z0 = float(lid.get_world_poses()[0][0, 2])
    settle = dict(lid_gap_mm=round(1000 * (lid_z0 - dims['seat_z']), 3),
                  bolt_head_above_seat_mm=[round(1000 * float(v - seat_origin), 2) for v in z])
    if robot_mode:
        sp = socket.get_world_poses()[0][0]
        settle['tcp_error_mm'] = round(1000 * float(np.hypot(sp[0] - x0, sp[1] - y0)), 3)
    phases.append(done(**settle))

    # ---- tighten ----------------------------------------------------------------------------------
    seated_at, seat_turns, landing = [None] * n, [None] * n, [None] * n
    done = phase('tighten')
    if robot_mode:
        for count, k in enumerate(order):
            state['focus'] = k
            x, y = dims['bolt_xy'][k]
            move((x, y, approach_z), 1.5)
            for _ in range(hz // 4):                         # the arm settles
                z = step()
            sp = socket.get_world_poses()[0][0]
            landing[k] = round(1000 * float(np.hypot(sp[0] - x, sp[1] - y)), 3)
            motor(30.0, 2.0)                                 # slow: the socket drops over the hex
            move((x, y, work_z), 1.0)
            for _ in range(int(args.engage_seconds * hz)):
                z = step()
            state['turns'][k] = 0.0
            motor(args.rpm, args.torque)
            t0, hist, slow = state['step'], [], 0
            run = dict(mode='fast', since=t0, up=False, high=0, low=0, jams=0)
            while state['step'] - t0 < 12 * hz:
                z = step()
                hist.append((z[k], state['turns'][k]))
                low = z[k] < seat_origin + 0.5 * pitch
                if args.stop == 'torque':
                    if torque_stop(run, abs(float(robot.get_joint_velocities()[0, i_spin])),
                                   float(robot.get_joint_positions()[0, i_slide])):
                        break
                    continue
                # shut-off: the motor is cut as soon as the spindle has stalled on the seat. Left running, the
                # socket rattles between the flats of the head, each blow tightens a little more, and the
                # bolts then needed far more than 1.5 x the torque to come loose (1 of 8 came out)
                slow = slow + 1 if low and abs(robot.get_joint_velocities()[0, i_spin]) < 0.25 * speed else 0
                if (args.shutoff and slow >= 3) or stalled(hist, k, low):
                    break
            ok = bool(z[k] < seat_origin + 0.5 * pitch)
            seated_at[k] = round((state['step'] - t0) / hz, 3) if ok else None
            seat_turns[k] = round(float(-state['turns'][k]), 2)
            motor(0.0, 0.0)
            if args.image and count == len(order) - 1:
                capture()
            move((x, y, approach_z), 0.8)
    else:
        push = np.zeros((n, 3))
        push[:, 2] = -args.push
        for k in order:
            set_drive(k, -math.pi, 2.0)                      # 30 rpm, clockwise seen from above
        for _ in range(int(args.engage_seconds * hz)):
            z = step(bolt_force=push)
        state['turns'][:] = 0.0
        for k in order:
            set_drive(k, -speed, args.torque)
        t0, hist = state['step'], []
        while state['step'] - t0 < 12 * hz:
            z = step(bolt_force=push)
            hist.append((z.copy(), state['turns'].copy()))
            window = int(0.15 * hz)
            if len(hist) > window:
                dz = np.abs(hist[-1][0] - hist[-1 - window][0])
                dturn = np.abs(hist[-1][1] - hist[-1 - window][1])
                if ((z < seat_origin + 0.5 * pitch) & (dz < 2e-5) & (dturn < 0.01)).all():
                    break
        for k in order:
            ok = bool(z[k] < seat_origin + 0.5 * pitch)
            seated_at[k] = round((state['step'] - t0) / hz, 3) if ok else None
            seat_turns[k] = round(float(-state['turns'][k]), 2)
            set_drive(k, 0.0, 0.0)
    z_seated = z.copy()
    lid_seated = float(lid.get_world_poses()[0][0, 2])
    phases.append(done(order=order, seated=[seated_at[k] is not None for k in order],
                       seconds_to_stall=[seated_at[k] for k in order], turns=[seat_turns[k] for k in order],
                       socket_xy_error_before_landing_mm=[landing[k] for k in order] if robot_mode else None,
                       bolt_height_error_mm=[round(1000 * float(z_seated[k] - seat_origin), 3) for k in order],
                       lid_gap_mm=round(1000 * (lid_seated - dims['seat_z']), 3)))

    # ---- release ----------------------------------------------------------------------------------
    done = phase('release')
    turns0 = state['turns'].copy()
    for _ in range(hz):
        z = step()
    drift_deg = 360 * np.abs(state['turns'] - turns0)[order]
    phases.append(done(max_back_rotation_deg=round(float(drift_deg.max()), 3),
                       max_bolt_rise_mm=round(1000 * float((z - z_seated)[order].max()), 4)))

    # ---- pull -------------------------------------------------------------------------------------
    done = phase('pull')
    lift = 0.0
    for i in range(2 * hz):
        z = step(lid_force=args.pull * min(1.0, i / (0.5 * hz)))
        lift = max(lift, float(lid.get_world_poses()[0][0, 2]) - lid_seated)
        if lift > 0.01:                                      # the lid came off
            break
    for _ in range(hz // 2):
        z = step()
    residual = float(lid.get_world_poses()[0][0, 2]) - lid_seated
    phases.append(done(pull_n=args.pull, max_lid_lift_mm=round(1000 * lift, 4),
                       lid_lift_after_mm=round(1000 * residual, 4),
                       max_bolt_rise_mm=round(1000 * float((z - z_seated)[order].max()), 4)))

    # ---- loosen -----------------------------------------------------------------------------------
    removed = None
    if args.loosen:
        done = phase('loosen')
        target = loose_origin - 2 * pitch                    # backed off, two threads still engaged
        if robot_mode:
            for k in order:
                state['focus'] = k
                x, y = dims['bolt_xy'][k]
                move((x, y, approach_z), 1.5)
                for _ in range(hz // 4):
                    z = step()
                motor(-30.0, 2.0)
                move((x, y, work_z), 1.0)
                for _ in range(int(args.engage_seconds * hz)):
                    z = step()
                motor(-args.rpm, args.loosen_factor * args.torque)
                t0 = state['step']
                while state['step'] - t0 < 12 * hz and z[k] < target:
                    z = step()
                motor(0.0, 0.0)
                move((x, y, approach_z), 0.8)
        else:
            for k in order:
                set_drive(k, speed, args.loosen_factor * args.torque)
            t0, running = state['step'], {k: True for k in order}
            while state['step'] - t0 < 12 * hz and any(running.values()):
                z = step()
                for k in order:
                    if running[k] and z[k] > target:
                        set_drive(k, 0.0, 0.0)
                        running[k] = False
            for k in order:
                set_drive(k, 0.0, 0.0)
        for _ in range(hz):
            z = step()
        removed = [bool(target - pitch < z[k] < target + 3 * pitch) for k in order]
        phases.append(done(backed_off=removed, torque_nm=args.loosen_factor * args.torque,
                           bolt_head_above_seat_mm=[round(1000 * float(z[k] - seat_origin), 2) for k in order]))

    held = lift < 0.0005
    stayed = float(drift_deg.max()) < 5.0
    full = len(order) == n
    passed = all(seated_at[k] is not None for k in order) and stayed and (held or not full) and \
        (removed is None or all(removed))
    report = dict(passed=bool(passed), driver='P3020 + bolt runner (URDF)' if robot_mode else 'joint drive on each bolt',
                  physics_hz=hz, fabric=args.fabric, rpm=args.rpm, torque_nm=args.torque, bolts_driven=len(order),
                  thread=args.thread, thread_pitch_m=pitch, solver_iterations=args.iterations or 32,
                  stop=args.stop if robot_mode else 'stall',
                  pull_test_valid=full, start_offset_mm=1000 * args.offset, prestart_turns=args.prestart_turns,
                  engage_seconds=args.engage_seconds, shutoff_at_stall=args.shutoff, first_reset_seconds=round(cooking, 1),
                  bolt_mass_kg=bolt['simulation_mass_kg'], phases=phases)
    if robot_mode:
        report.update(robot_base_xyz=[args.robot_x, 0.0, 0.0], urdf=str(p3020.URDF.relative_to(ISAACSIM_DIR)),
                      spring_preload_m=args.preload)
    print('FLANGE_BOLT_RESULT', 'PASS' if passed else 'FAIL', flush=True)
    return report


if __name__ == '__main__':
    main()
