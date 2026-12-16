"""Screw joints: the flange bolts without thread contact, for CPU PhysX.

The SDF thread meshes (NVIDIA Factory M16, or coarse_thread.py) need GPU dynamics. A whole production line on the
GPU solver is too slow, so the line keeps its CPU scene and each bolt is held by a joint instead of a thread:

  joint     a D6 joint between the overpack body and the bolt: free to turn about the hole axis, free to slide
            along it against a stiff position drive, locked sideways and in tilt
  coupling  every physics step the bolt's turn angle is read and the slide target is set to
            loose height - pitch x turns (ScrewCoupling). Turning clockwise seen from above screws the bolt in.
            The coupling is one-way (turn -> height), like a self-locking thread: an axial load does not turn the bolt
  seat      the head meets the lid, the drive keeps pulling as the bolt turns on (STIFFNESS x pitch x angle): that
            pull is the clamp force. The torque it takes to turn the bolt on follows the usual relation
            T = NUT_FACTOR x diameter x clamp force, applied as a brake on the turn axis (a velocity drive to zero
            whose torque limit is T), so the spindle stalls at its torque and the bolt stays put afterwards.
            OVERTRAVEL and MAX_FORCE bound the clamp force
  stops     a small collider in every flange hole, where the thread would begin: a bolt carried in the lid lands
            on it with its pilot, at the height of a bolt resting on the first thread (head 17 mm above the lid).
            engage() switches the stops off and the joints on

What is not modelled: thread friction, cross-threading, a bolt missing its hole. The thread contact itself is
checked separately (doosan_p3020/sim/flange_bolt_check.py --fast).

  author(stage, scope, body, bolt_bodies, dims)   stops + joints (disabled), SDF colliders off   (needs pxr)
  engage(stage, parts, on=True)                   joints on, stops off (at run time)
  set_target(stage, joint, x)                     slide target of one joint
  set_brake(stage, joint, torque)                 turn resistance of one joint
  ScrewCoupling(n, pitch, travel)                 turn angle -> slide target, slide position -> brake torque (no pxr)
"""
from __future__ import annotations

import math
from typing import Dict, List, Sequence

PITCH_M = 0.004                     # same lead as coarse_thread.py: 4.25 turns from loose to seated
STIFFNESS = 2.0e6                   # N/m, slide drive: lid + gasket + bolt. 2.5 kN takes 1.25 mm, a third of a turn
DAMPING = 2.0e3                     # N s/m
MAX_FORCE = 8.0e3                   # N, most a bolt can clamp with
OVERTRAVEL_M = 0.004                # the target stops this far below the seated height (MAX_FORCE / STIFFNESS)
BACK_LIMIT_M = 0.002                # and this far above the loose height when turned back
RUN_TORQUE_NM = 0.05                # torque to turn a bolt that clamps nothing
NUT_FACTOR, DIAMETER_M = 0.2, 0.016 # T = K D F: 8 N m clamps 2.5 kN
BRAKE_DAMPING = 20.0                # N m s/rad: the brake holds until its torque limit is reached
STOP_RADIUS_M, STOP_THICKNESS_M = 0.006, 0.003
THREAD_MESH = 'collisions'          # the bolt's SDF mesh (collision_groups.py)
X_TO_Z = (0.70710678, 0.0, -0.70710678, 0.0)             # joint frame whose X (twist) axis is the body Z axis
X_TO_NEG_Z = (0.70710678, 0.0, 0.70710678, 0.0)          # the same axis seen from the bolt, which is upside down (local -Z up)


class ScrewCoupling:
    """Turn angles of n bolts -> slide targets. x is the joint position along the hole axis: 0 at the loose height,
    -travel when seated (the bolt goes down as it is turned clockwise seen from above, i.e. as its yaw decreases)."""

    def __init__(self, n: int, pitch: float = PITCH_M, travel: float = 0.017, overtravel: float = OVERTRAVEL_M,
                 back_limit: float = BACK_LIMIT_M):
        self.n, self.pitch, self.travel = int(n), float(pitch), float(travel)
        self.low, self.high = -(float(travel) + float(overtravel)), float(back_limit)
        self.turns = [0.0] * self.n             # tightening turns since reset()
        self.force = [0.0] * self.n             # clamp force during the last step (N)
        self.torque = [RUN_TORQUE_NM] * self.n  # torque it takes to turn the bolt on (N m)
        self._yaw: List = [None] * self.n

    def reset(self, yaws: Sequence[float]) -> None:
        self.turns = [0.0] * self.n
        self.force = [0.0] * self.n
        self.torque = [RUN_TORQUE_NM] * self.n
        self._yaw = [float(y) for y in yaws]

    def update(self, yaws: Sequence[float], xs: Sequence[float] = None, stiffness: float = STIFFNESS,
               max_force: float = MAX_FORCE) -> List[float]:
        """After a physics step: bolt headings (rad) -> the slide targets for the next step. With xs (the slide
        positions after the step) force and torque are brought up to date first, against the targets that were in
        effect during that step (a bolt running down free lags its new target by one step, which is not a load)."""
        targets = []
        for k, yaw in enumerate(yaws):
            yaw = float(yaw)
            if xs is not None:
                self.force[k] = self.clamp_force(k, xs[k], stiffness, max_force)
                self.torque[k] = RUN_TORQUE_NM + NUT_FACTOR * DIAMETER_M * self.force[k]
            if self._yaw[k] is not None:
                step = (yaw - self._yaw[k] + math.pi) % (2.0 * math.pi) - math.pi
                self.turns[k] -= step / (2.0 * math.pi)
            self._yaw[k] = yaw
            targets.append(self.target(k))
        return targets

    def target(self, k: int) -> float:
        return min(self.high, max(self.low, -self.pitch * self.turns[k]))

    def clamp_force(self, k: int, x: float, stiffness: float = STIFFNESS, max_force: float = MAX_FORCE) -> float:
        """Force the drive pulls bolt k down with, from its slide position x (N)."""
        return min(max_force, max(0.0, stiffness * (float(x) - self.target(k))))


def author(stage, scope, body, bolt_bodies, dims: Dict, *, stiffness: float = STIFFNESS, damping: float = DAMPING,
           max_force: float = MAX_FORCE, everything=None) -> Dict:
    """Author the stops under <body>/thread_stops and the joints under `scope`, and switch the SDF colliders off.

    body: the overpack body prim path (rigid body, origin at its bottom centre). bolt_bodies: rigid body prim path
    of every bolt, in the order of dims['bolt_xy']. Returns dict(joints=[...], stops=[...]).
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    body, scope = str(body), str(scope)
    predicate = everything if everything is not None else Usd.PrimAllPrimsPredicate
    # SDF thread meshes: off (they would need GPU dynamics)
    off = []
    threads = stage.GetPrimAtPath(f'{body}/threads')
    for prim in ([p for p in Usd.PrimRange(threads, predicate) if p.HasAPI(UsdPhysics.CollisionAPI)] if threads else []) + \
            [stage.GetPrimAtPath(f'{b}/{THREAD_MESH}') for b in map(str, bolt_bodies)]:
        if prim:
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            off.append(str(prim.GetPath()))
    seat, loose = float(dims['seat_z']), float(dims['bolt']['loose_origin_z'])
    stop_top = seat - float(dims['bolt']['pilot_length'])
    stage.DefinePrim(f'{body}/thread_stops', 'Scope')
    stage.DefinePrim(scope, 'Scope')
    joints, stops = [], []
    for k, ((x, y), bolt) in enumerate(zip(dims['bolt_xy'], map(str, bolt_bodies))):
        stop = UsdGeom.Cylinder.Define(stage, f'{body}/thread_stops/stop_{k}')
        stop.CreateAxisAttr('Z')
        stop.CreateRadiusAttr(STOP_RADIUS_M)
        stop.CreateHeightAttr(STOP_THICKNESS_M)
        stop.CreateExtentAttr([Gf.Vec3f(-STOP_RADIUS_M, -STOP_RADIUS_M, -STOP_THICKNESS_M / 2),
                               Gf.Vec3f(STOP_RADIUS_M, STOP_RADIUS_M, STOP_THICKNESS_M / 2)])
        stop.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdGeom.Xformable(stop).AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), stop_top - STOP_THICKNESS_M / 2))
        UsdPhysics.CollisionAPI.Apply(stop.GetPrim())
        stops.append(str(stop.GetPath()))

        joint = UsdPhysics.Joint.Define(stage, f'{scope}/screw_{k}')
        joint.CreateBody0Rel().SetTargets([body])
        joint.CreateBody1Rel().SetTargets([bolt])
        joint.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), loose))
        joint.CreateLocalRot0Attr(Gf.Quatf(*X_TO_Z))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        joint.CreateLocalRot1Attr(Gf.Quatf(*X_TO_NEG_Z))     # about the axis the two frames may differ: the twist is free
        joint.CreateJointEnabledAttr(False)
        joint.CreateCollisionEnabledAttr(True)               # the same contacts with and without the joint
        prim = joint.GetPrim()
        for axis in ('transY', 'transZ', 'rotY', 'rotZ'):   # locked
            limit = UsdPhysics.LimitAPI.Apply(prim, axis)
            limit.CreateLowAttr(1.0)
            limit.CreateHighAttr(-1.0)
        slide = UsdPhysics.DriveAPI.Apply(prim, 'transX')
        slide.CreateTypeAttr('force')
        slide.CreateStiffnessAttr(float(stiffness))
        slide.CreateDampingAttr(float(damping))
        slide.CreateMaxForceAttr(float(max_force))
        slide.CreateTargetPositionAttr(0.0)
        turn = UsdPhysics.DriveAPI.Apply(prim, 'rotX')       # brake: holds up to its torque limit (set_brake)
        turn.CreateTypeAttr('force')
        turn.CreateStiffnessAttr(0.0)
        turn.CreateDampingAttr(math.radians(BRAKE_DAMPING))  # per deg/s
        turn.CreateMaxForceAttr(RUN_TORQUE_NM)
        turn.CreateTargetVelocityAttr(0.0)
        joints.append(str(prim.GetPath()))
    return dict(joints=joints, stops=stops, sdf_off=off)


def engage(stage, joints: Sequence[str], stops: Sequence[str], on: bool = True) -> None:
    """Joints on and stops off (on=True), or back (on=False). Set the targets first (set_target)."""
    from pxr import UsdPhysics

    for path in stops:
        prim = stage.GetPrimAtPath(path)
        if prim:
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(not on)
    for path in joints:
        prim = stage.GetPrimAtPath(path)
        if prim:
            UsdPhysics.Joint(prim).CreateJointEnabledAttr(bool(on))


def set_target(stage, joint: str, x: float) -> None:
    prim = stage.GetPrimAtPath(joint)
    if prim:
        prim.GetAttribute('drive:transX:physics:targetPosition').Set(float(x))


def set_brake(stage, joint: str, torque: float) -> None:
    prim = stage.GetPrimAtPath(joint)
    if prim:
        prim.GetAttribute('drive:rotX:physics:maxForce').Set(float(torque))
