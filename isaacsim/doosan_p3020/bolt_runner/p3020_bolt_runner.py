"""Doosan P3020 with the bolt runner: kinematics read from the URDF, and the tool's numbers.

The P3020 has five axes (joint_4 is fixed). joint_2, joint_3 and joint_5 are parallel, so the tool can
always be held pointing straight down, and joint_6 then turns it about the vertical.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_p3020
ISAACSIM_DIR = ROBOT_DIR.parent
DESCRIPTION = ROBOT_DIR / 'assets' / 'p3020_bolt_runner_description'
URDF = DESCRIPTION / 'urdf' / 'p3020_bolt_runner.urdf'
USD = ROBOT_DIR / 'usd' / 'p3020_bolt_runner' / 'P3020_BoltRunner.usd'
ARM = ('joint_1', 'joint_2', 'joint_3', 'joint_5', 'joint_6')


def tool_info():
    return json.loads((DESCRIPTION / 'config' / 'bolt_runner.json').read_text())


DRIVE_PIN_RADIUS_M = 0.0015
DRIVE_PIN_INSIDE_FLAT_M = 0.00015   # the pins stand this far inside the socket's flats: the head meets them first
DRIVE_PIN_FROM_MIDDLE_M = 0.0055    # along the flat, both ways from its middle (one pin for each turning direction)
DRIVE_PIN_LENGTH_M = 0.008          # cylinder part
SOCKET_MAX_DEPENETRATION = 0.5      # m/s


def drive_pins(tool=None):
    """Centres (x, y, z in the socket frame) of the twelve drive pins of author_cpu_socket()."""
    tool = tool or tool_info()
    half = tool['socket']['across_flats'] / 2
    slide = next(j for j in ET.parse(URDF).getroot().iter('joint') if j.get('name') == tool['joints']['slide'])
    mouth = tool['slide']['socket_mouth_z_retracted'] - float(slide.find('origin').get('xyz').split()[2])
    z = mouth - DRIVE_PIN_RADIUS_M - DRIVE_PIN_LENGTH_M / 2
    out = []
    for k in range(6):                                       # the pocket's corners are on +-X: flat k faces 30 + 60 k deg
        a = math.radians(30 + 60 * k)
        n, t = (math.cos(a), math.sin(a)), (-math.sin(a), math.cos(a))
        d = half - DRIVE_PIN_INSIDE_FLAT_M + DRIVE_PIN_RADIUS_M
        for side in (-1.0, 1.0):
            out.append((d * n[0] + side * DRIVE_PIN_FROM_MIDDLE_M * t[0], d * n[1] + side * DRIVE_PIN_FROM_MIDDLE_M * t[1], z))
    return out


def author_cpu_socket(stage, robot_path, link='bolt_runner_socket'):
    """Overrides on the referenced robot for CPU PhysX: the hex pocket's six walls stop colliding and twelve vertical
    capsules ("drive pins", two on every flat) turn the bolt head instead.

    On the CPU a convex wall is checked against the convex hex head with PCM contact generation. Under torque a head
    flat ends up a few hundredths of a millimetre inside the wall that is parallel to it, and for that pair the
    penetration search now and then answers with the wrong axis: 8.6 mm, straight up (seen with
    sim/screw_bolt_check.py --contacts). That throws the socket off the head. A capsule is a line with a radius: the
    line stays a radius away from the head, so no penetration search is made and the contact normal is always the
    right one. The pins stand 0.15 mm inside the flats and end in a half sphere at the mouth of the pocket, so they
    also lead the socket onto the head. GPU dynamics (flange_bolt_check.py) keeps the walls.
    Returns dict(pins=[...], walls_off=[...]).
    """
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

    socket = stage.GetPrimAtPath(f'{robot_path}/{link}')
    if not socket:
        raise RuntimeError(f'{robot_path}/{link}: no such link')
    PhysxSchema.PhysxRigidBodyAPI.Apply(socket).CreateMaxDepenetrationVelocityAttr(SOCKET_MAX_DEPENETRATION)
    for prim in list(Usd.PrimRange(socket)):                 # the colliders are instanced: an override needs its own prim
        if prim.IsInstance():
            prim.SetInstanceable(False)
    walls = []
    for prim in Usd.PrimRange(socket):
        if prim.HasAPI(UsdPhysics.CollisionAPI) and '_wall_' in str(prim.GetPath()):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            walls.append(str(prim.GetPath()))
    if len(walls) != 6:
        raise RuntimeError(f'{robot_path}/{link}: expected the six pocket walls, found {len(walls)}')
    stage.DefinePrim(f'{robot_path}/{link}/drive_pins', 'Scope')
    pins = []
    for k, (x, y, z) in enumerate(drive_pins()):
        pin = UsdGeom.Capsule.Define(stage, f'{robot_path}/{link}/drive_pins/pin_{k:02d}')
        pin.CreateAxisAttr('Z')
        pin.CreateRadiusAttr(DRIVE_PIN_RADIUS_M)
        pin.CreateHeightAttr(DRIVE_PIN_LENGTH_M)
        half = DRIVE_PIN_LENGTH_M / 2 + DRIVE_PIN_RADIUS_M
        pin.CreateExtentAttr([Gf.Vec3f(-DRIVE_PIN_RADIUS_M, -DRIVE_PIN_RADIUS_M, -half),
                              Gf.Vec3f(DRIVE_PIN_RADIUS_M, DRIVE_PIN_RADIUS_M, half)])
        pin.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdGeom.Xformable(pin).AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        UsdPhysics.CollisionAPI.Apply(pin.GetPrim())
        pins.append(str(pin.GetPath()))
    return dict(pins=pins, walls_off=walls)


def gravity_feedforward(robot, joint_indices):
    """Give the arm joints the torque that carries the arm's own weight (isaacsim Articulation, one robot).

    A position drive alone holds its target only as far as its stiffness goes: the tool hangs 0.1 to 0.4 mm
    low, depending on the pose. Call this about 60 times a second while the arm works; with it the socket
    mouth stays within 0.01 mm of the commanded point. A real controller does the same by itself.
    """
    torque = robot.get_generalized_gravity_forces()[0][list(joint_indices)]
    robot.set_joint_efforts(torque[None, :], joint_indices=list(joint_indices))


def _transform(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = xyz
    return m


def _about(axis, angle):
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    m = np.eye(4)
    m[:3, :3] = [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                 [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                 [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
    return m


class Kinematics:
    """Forward and tool-down inverse kinematics of the chain base_link -> tip, in the robot base frame."""

    def __init__(self, urdf=URDF, tip='bolt_runner_tcp'):
        joints = {}
        for j in ET.parse(str(urdf)).getroot().findall('joint'):
            o, a, lim = j.find('origin'), j.find('axis'), j.find('limit')
            xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
            rpy = [float(v) for v in o.get('rpy', '0 0 0').split()]
            axis = [float(v) for v in a.get('xyz').split()] if a is not None else [0.0, 0.0, 1.0]
            limits = (float(lim.get('lower', '-inf')), float(lim.get('upper', 'inf'))) if lim is not None else None
            joints[j.find('child').get('link')] = (j.get('name'), j.get('type'), j.find('parent').get('link'),
                                                   _transform(xyz, rpy), axis, limits)
        self.chain = []
        link = tip
        while link in joints:
            self.chain.append(joints[link])
            link = joints[link][2]
        self.chain.reverse()
        self.limits = {name: lim for name, kind, _, _, _, lim in self.chain if kind == 'revolute'}

    def fk(self, q):
        m = np.eye(4)
        for name, kind, _, origin, axis, _ in self.chain:
            m = m @ origin
            if kind in ('revolute', 'continuous'):
                m = m @ _about(axis, q.get(name, 0.0))
            elif kind == 'prismatic':
                m = m @ _transform(np.array(axis) * q.get(name, 0.0), (0, 0, 0))
        return m

    def ik_down(self, position, joint_6=0.0, seed=None):
        """Joint angles that put the tip at `position` with the tool axis straight down. Raises if unreachable."""
        target = np.asarray(position, float)
        names = ARM[:4]
        x = np.array([seed[n] for n in names]) if seed else np.array(
            [math.atan2(target[1], target[0]), 0.0, math.pi / 2, math.pi / 2])

        def residual(v):
            m = self.fk(dict(zip(names, v), joint_6=joint_6))
            return np.concatenate([m[:3, 3] - target, 0.3 * m[:2, 2], [0.3 * max(0.0, m[2, 2])]])

        for _ in range(60):
            r = residual(x)
            jac = np.empty((len(r), 4))
            for i in range(4):
                d = np.zeros(4)
                d[i] = 1e-6
                jac[:, i] = (residual(x + d) - r) / 1e-6
            step = np.linalg.lstsq(jac, -r, rcond=None)[0]
            n = np.linalg.norm(step)
            if n < 1e-11:
                break
            x = x + step * min(1.0, 0.4 / n)
        m = self.fk(dict(zip(names, x), joint_6=joint_6))
        q = dict(zip(names, (float(v) for v in x)), joint_6=float(joint_6))
        # the URDF's 1.5708 is not exactly pi / 2, so the axis can only be vertical to a few microradians
        if np.abs(m[:3, 3] - target).max() > 1e-5 or np.hypot(m[0, 2], m[1, 2]) > 1e-4 or m[2, 2] > 0:
            raise ValueError(f'no tool-down pose at {target.round(4).tolist()}')
        for n, v in q.items():
            lo, hi = self.limits[n]
            if not lo <= v <= hi:
                raise ValueError(f'{n} = {v:.3f} rad is outside its limits at {target.round(4).tolist()}')
        return q
