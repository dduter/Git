"""Serial-chain FK, collision proxy and a drum washing path. NumPy only.

Inverse kinematics and trajectory interpolation are done with Lula
(lula_robot.py); this module holds what Lula is fed with and checked
against. The chain is read from the USD revolute joints (chain_from_usd,
Isaac side) so the FK matches PhysX: child = parent * T(localPos0) R(localRot0) *
Rot(axis, q) * inverse(T(localPos1) R(localRot1)). Checked against the
simulated FANUC M-900iB/280 emitter pose (direction error < 0.1 deg).

Matrices are 4x4 column-vector transforms (p_world = M @ [p, 1]); USD Gf
matrices are row-vector, so convert with gf_to_numpy.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math

import numpy as np


def gf_to_numpy(matrix):
    return np.array(matrix, dtype=float).T


def quat_matrix(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def transform(rotation=None, translation=(0., 0., 0.)):
    m = np.eye(4)
    if rotation is not None:
        m[:3, :3] = rotation
    m[:3, 3] = translation
    return m


def axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


@dataclass
class ChainJoint:
    name: str
    parent_from_joint: np.ndarray
    child_from_joint: np.ndarray
    axis: np.ndarray
    lower: float                  # rad
    upper: float                  # rad
    max_velocity: float = math.radians(90.)   # rad/s
    path: str = ''


class SerialChain:
    def __init__(self, base, joints, tool, tool_axis):
        self.base = np.asarray(base, dtype=float)
        self.joints = list(joints)
        self.tool = np.asarray(tool, dtype=float)
        tool_axis = np.asarray(tool_axis, dtype=float)
        self.tool_axis = tool_axis / np.linalg.norm(tool_axis)
        self.child_inverse = [np.linalg.inv(j.child_from_joint) for j in self.joints]
        self.lower = np.array([j.lower for j in self.joints])
        self.upper = np.array([j.upper for j in self.joints])
        self.max_velocity = np.array([j.max_velocity for j in self.joints])
        # Roll reference: where the last link (wrist) sits around the spray
        # axis, as a tool-frame unit vector perpendicular to the axis.
        wrist = -self.tool[:3, :3].T @ self.tool[:3, 3]
        perpendicular = wrist - (wrist @ self.tool_axis) * self.tool_axis
        norm = np.linalg.norm(perpendicular)
        if norm <= 1e-6:          # nozzle in line with the last link origin: any side serves as reference
            perpendicular = np.cross(self.tool_axis, np.eye(3)[int(np.argmin(np.abs(self.tool_axis)))])
            norm = np.linalg.norm(perpendicular)
        self.tool_reference = perpendicular / norm

    @property
    def dof(self):
        return len(self.joints)

    def frames(self, q):
        """World link frames [base, link1..linkN] and the joint pivot frames."""
        links, pivots = [self.base], []
        current = self.base
        for joint, inverse, angle in zip(self.joints, self.child_inverse, q):
            pivot = current @ joint.parent_from_joint
            pivots.append(pivot)
            current = pivot @ transform(axis_angle(joint.axis, angle)) @ inverse
            links.append(current)
        return links, pivots

    def tool_pose(self, q, with_frames=False):
        links, pivots = self.frames(q)
        tool = links[-1] @ self.tool
        position, direction = tool[:3, 3], tool[:3, :3] @ self.tool_axis
        return (position, direction, links, pivots) if with_frames else (position, direction)

    def tool_reference_world(self, q):
        links, _ = self.frames(q)
        return (links[-1] @ self.tool)[:3, :3] @ self.tool_reference

    def link_frames_batch(self, q):
        """World link frames for many configurations: q (M, dof) -> list of (M, 4, 4)."""
        q = np.atleast_2d(np.asarray(q, dtype=float))
        current = np.broadcast_to(self.base, (len(q), 4, 4))
        links = [current]
        for i, (joint, inverse) in enumerate(zip(self.joints, self.child_inverse)):
            axis = joint.axis / np.linalg.norm(joint.axis)
            k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
            s, c = np.sin(q[:, i])[:, None, None], np.cos(q[:, i])[:, None, None]
            rotation = np.tile(np.eye(4), (len(q), 1, 1))
            rotation[:, :3, :3] = np.eye(3) + s * k + (1 - c) * (k @ k)
            current = (current @ joint.parent_from_joint) @ rotation @ inverse
            links.append(current)
        return links


def chain_from_usd(stage, joint_paths, tool_path, tool_axis, max_velocity_fraction=1.):
    """Read revolute joints (localPos/Rot, axis, limits, max velocity) from USD."""
    from pxr import UsdGeom, UsdPhysics
    cache = UsdGeom.XformCache()
    axes = {'X': (1., 0., 0.), 'Y': (0., 1., 0.), 'Z': (0., 0., 1.)}
    joints, first_parent, last_child = [], None, None
    for path in joint_paths:
        prim = stage.GetPrimAtPath(path)
        joint = UsdPhysics.RevoluteJoint(prim)
        if not joint:
            raise ValueError(f'Not a revolute joint: {path}')
        body0, body1 = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
        if first_parent is None:
            first_parent = body0[0]
        last_child = body1[0]

        def local(position_attr, rotation_attr):
            p = position_attr.Get()
            r = rotation_attr.Get()
            rotation = np.eye(3) if r is None else quat_matrix(r.GetReal(), *r.GetImaginary())
            return transform(rotation, np.zeros(3) if p is None else np.array(p, dtype=float))

        velocity = prim.GetAttribute('physxJoint:maxJointVelocity')
        vmax = velocity.Get() if velocity and velocity.Get() else 90.
        joints.append(ChainJoint(name=prim.GetName(), path=str(path),
                                 parent_from_joint=local(joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
                                 child_from_joint=local(joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()),
                                 axis=np.array(axes[joint.GetAxisAttr().Get()]),
                                 lower=math.radians(joint.GetLowerLimitAttr().Get()),
                                 upper=math.radians(joint.GetUpperLimitAttr().Get()),
                                 max_velocity=math.radians(float(vmax)) * max_velocity_fraction))
    base = gf_to_numpy(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(first_parent)))
    last = gf_to_numpy(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(last_child)))
    tool = np.linalg.inv(last) @ gf_to_numpy(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(tool_path)))
    return SerialChain(base, joints, tool, tool_axis)


def chain_from_urdf(urdf_path, joint_names, base, tool, tool_axis, max_velocity_fraction=1.):
    """The same chain from a URDF file, for planning without a stage (workspace studies).
    base: world pose of the first joint's parent link; tool: tool frame in the last link (4x4)."""
    import xml.etree.ElementTree as ET
    robot = ET.parse(str(urdf_path)).getroot()
    found = {joint.get('name'): joint for joint in robot.findall('joint')}
    joints = []
    for name in joint_names:
        joint = found[name]
        origin = joint.find('origin')
        roll, pitch, yaw = map(float, origin.get('rpy', '0 0 0').split())
        rotation = axis_angle((0, 0, 1), yaw) @ axis_angle((0, 1, 0), pitch) @ axis_angle((1, 0, 0), roll)
        limit = joint.find('limit')
        joints.append(ChainJoint(name=name, parent_from_joint=transform(rotation, list(map(float, origin.get('xyz').split()))),
                                 child_from_joint=np.eye(4),
                                 axis=np.array(list(map(float, joint.find('axis').get('xyz').split()))),
                                 lower=float(limit.get('lower')), upper=float(limit.get('upper')),
                                 max_velocity=float(limit.get('velocity')) * max_velocity_fraction))
    return SerialChain(base, joints, tool, tool_axis)


# ------------------------------------------------------------ collision proxy

@dataclass
class Capsule:
    """Segment between two points fixed in link frames, with a radius.
    A link is a frame index of SerialChain.frames (0 = base) or 'tool'."""
    link_a: object
    point_a: tuple
    link_b: object
    point_b: tuple
    radius: float
    check_floor: bool = True      # links that never reach down to the basin can skip the floor test

    @classmethod
    def from_config(cls, item):
        return cls(item['link_a'], tuple(item['point_a']), item['link_b'], tuple(item['point_b']),
                   float(item['radius']), bool(item.get('check_floor', True)))


@dataclass
class Cylinder:
    center: np.ndarray            # (x, y) world
    radius: float
    z0: float
    z1: float
    ignore: tuple = ()            # capsule indices not tested against it (links that are attached to it)


def limit_joints(chain, limits_deg):
    """The chain with narrower limits for planning: {joint index: [lower, upper]} in degrees.
    Used to keep the arm in one posture family (a hanging arm cannot swing its shoulder through
    straight-down above the drum, so the two shoulder signs are not connected)."""
    if not limits_deg:
        return chain
    joints = list(chain.joints)
    for index, (lower, upper) in limits_deg.items():
        joint = joints[int(index)]
        joints[int(index)] = replace(joint, lower=max(joint.lower, math.radians(lower)),
                                     upper=min(joint.upper, math.radians(upper)))
    return SerialChain(chain.base, joints, chain.tool, chain.tool_axis)


@dataclass
class Plane:
    """Flat obstacle (wall, ceiling): the free side is where normal . p > offset."""
    normal: np.ndarray            # unit, pointing into the free space
    offset: float
    ignore: tuple = ()


def cell_base(cfg, layout):
    """World pose (4x4) of the robot base for a layout (workspace.chosen or a candidate of the study):
    `distance` from the drum axis toward workspace.robot_side at height `base_z`; a ceiling-mounted
    robot hangs upside down (turned half a turn about its x axis after the yaw)."""
    robot = (cfg.get('scene') or {}).get('robot', {})
    side = np.asarray(cfg['workspace']['robot_side'], dtype=float)
    xy = np.asarray(cfg['drum']['position'][:2], dtype=float) + layout['distance'] * side / np.linalg.norm(side)
    rotation = axis_angle((0, 0, 1), math.radians(robot.get('yaw_deg', 0.)))
    if robot.get('mount', 'floor') == 'ceiling':
        rotation = rotation @ axis_angle((1, 0, 0), math.pi)
    return transform(rotation, [xy[0], xy[1], layout['base_z']])


def booth_planes(cfg, base_z):
    """(ceiling underside z, [(axis index, inner face coordinate, sign)] of the two walls) of scene.booth."""
    booth = cfg['scene']['booth']
    centre = np.asarray(cfg['drum']['position'], dtype=float)
    axis = 'xy'.index(booth['wall_axis'])
    ceiling = base_z + booth['mount_plate']['thickness']
    return ceiling, [(axis, centre[axis] + sign * booth['half_span'], sign) for sign in (1, -1)]


def cell_obstacles(cfg, base):
    """What the arm must keep clear of: the drum, the pedestal it stands on (floor mount), the ceiling
    and the two walls of the booth. base: world pose of the robot base (4x4)."""
    drum = cfg['drum']
    centre = np.asarray(drum['position'], dtype=float)
    obstacles = [Cylinder(centre[:2], drum['clearance_radius'], centre[2], centre[2] + drum['height'])]
    scene = cfg.get('scene') or {}
    column = (cfg.get('workspace') or {}).get('column')
    if scene.get('pedestal') and column:
        obstacles.append(Cylinder(base[:2, 3], column['radius'], 0., base[2, 3] + column['above_base'],
                                  ignore=tuple(column['ignore_capsules'])))
    if scene.get('booth'):
        ceiling, walls = booth_planes(cfg, base[2, 3])
        obstacles.append(Plane(np.array([0., 0., -1.]), -ceiling))
        for axis, face, sign in walls:
            normal = np.zeros(3)
            normal[axis] = -sign
            obstacles.append(Plane(normal, -sign * face))
    return obstacles


def capsule_points(chain, q, capsules):
    """World segment end points of every capsule: list of (a (M,3), b (M,3), radius, check_floor)."""
    links = chain.link_frames_batch(q)
    tool = links[-1] @ chain.tool

    def world(link, point):
        frame = tool if link == 'tool' else links[int(link)]
        return frame[:, :3, :3] @ np.asarray(point, dtype=float) + frame[:, :3, 3]

    return [(world(c.link_a, c.point_a), world(c.link_b, c.point_b), c.radius, c.check_floor) for c in capsules]


def clearance_batch(chain, q, capsules, cylinders=(), floor_z=None, samples=16):
    """Smallest gap (m) between the robot capsules and the obstacles (Cylinder or Plane), per configuration.
    Returns (gap (M,), capsule index (M,), obstacle (M,): -1 floor, i cylinder i)."""
    q = np.atleast_2d(np.asarray(q, dtype=float))
    s = np.linspace(0., 1., samples)[None, :, None]
    best = np.full(len(q), np.inf)
    which = np.full(len(q), -1)
    obstacle = np.full(len(q), -2)
    for k, (a, b, radius, check_floor) in enumerate(capsule_points(chain, q, capsules)):
        segment = a[:, None, :] * (1 - s) + b[:, None, :] * s          # (M, S, 3)
        for i, cylinder in enumerate(cylinders):
            if k in cylinder.ignore:
                continue
            if isinstance(cylinder, Plane):
                gap = (segment @ cylinder.normal - cylinder.offset - radius).min(axis=1)
                better = gap < best
                best[better], which[better], obstacle[better] = gap[better], k, i
                continue
            radial = np.maximum(0., np.linalg.norm(segment[..., :2] - cylinder.center, axis=-1) - cylinder.radius)
            vertical = np.maximum(0., np.maximum(cylinder.z0 - segment[..., 2], segment[..., 2] - cylinder.z1))
            gap = (np.hypot(radial, vertical) - radius).min(axis=1)
            better = gap < best
            best[better], which[better], obstacle[better] = gap[better], k, i
        if floor_z is not None and check_floor:
            gap = (segment[..., 2] - floor_z - radius).min(axis=1)
            better = gap < best
            best[better], which[better], obstacle[better] = gap[better], k, -1
    return best, which, obstacle


def clearance(chain, q, capsules, cylinders=(), floor_z=None, samples=16, detail=False):
    """Smallest gap (m) for one configuration; detail adds (capsule index, 'floor' | 'cylinder')."""
    gap, which, obstacle = clearance_batch(chain, q, capsules, cylinders, floor_z, samples)
    if not detail:
        return float(gap[0])
    return float(gap[0]), (int(which[0]), 'floor' if obstacle[0] == -1 else 'cylinder')


# ------------------------------------------------------------ washing path

@dataclass
class DrumWashSpec:
    center: tuple                 # drum bottom centre, world
    radius: float = .2835         # body radius washed by the side rings
    height: float = .884
    robot_xy: tuple = (0., 0.)    # robot J1 axis, defines the facing angle
    standoff: float = .35         # nozzle to surface along the spray axis
    tilt_deg: float = 10.         # side spray tilted down
    low_tilt_deg: float = 25.     # steeper tilt for the lowest rings (keeps the wrist off the grate)
    low_tilt_below: float = .30   # aim heights below this use more tilt
    ring_step: float = .10
    ring_margin: float = .04      # first/last ring distance from the drum ends
    normal_arc_deg: float = 120.  # straight-on spraying up to this angle from the robot side
    oblique_arc_deg: float = 165. # aim angle reached with oblique spraying at the ring ends
    oblique_approach_deg: float = 60.
    front_arc_deg: float = 0.     # within this angle of the robot side the nozzle swings sideways (0: never)
    front_approach_deg: float = 0.  # ... by up to this much at angle 0; an arm standing close to the drum
                                  # has no room for a nozzle held straight between itself and the drum
    split_front: bool = False     # wash each ring as two arcs that meet in front of the robot, one from
                                  # either side, instead of one sweep through the front
    angular_step_deg: float = 3.
    top_radius: float = .25       # raster lines cover this radius on the lid
    top_standoff: float = .35
    top_line_spacing: float = .10
    top_point_spacing: float = .02
    top_pattern: str = 'raster'   # 'circles': concentric circles about the drum axis (top_circles)
    top_tilt_deg: float = 0.      # lid spray tilted from straight down along the raster's advance direction, so
                                  # each line pushes the standing water off the far edge. The sign picks the
                                  # side: + is to the left seen from the robot, - to the right
    rim_radius: float = .26       # lid edge circle: aim radius on the lid (0 disables the pass)
    rim_tilt_deg: float = 30.     # spray tilted outward from straight down, washes the rolled rim
    rim_arc_deg: float = 360.
    surface_speed: float = .22    # m/s of the aim point while washing
    transit_speed: float = .35    # m/s of the nozzle on approach/departure lines
    retreat_distance: float = .25 # approach/departure line length along the spray axis
    transit_step: float = .03
    max_point_spacing: float = .02

    def ring_heights(self):
        top = self.height - self.ring_margin
        count = max(1, int(math.ceil((top - self.ring_margin) / self.ring_step)) + 1)
        return list(np.linspace(top, self.ring_margin, count))


@dataclass
class PathPoint:
    position: np.ndarray
    direction: np.ndarray
    spray: bool
    label: str
    aim_distance: float = 0.      # aim-point travel from the previous point (washing)


def _unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def _slerp(a, b, t):
    a, b = _unit(a), _unit(b)
    dot = float(np.clip(a @ b, -1, 1))
    angle = math.acos(dot)
    if angle < 1e-6:
        return _unit(a * (1 - t) + b * t)
    return _unit((math.sin((1 - t) * angle) * a + math.sin(t * angle) * b) / math.sin(angle))


def ring_tilt(spec, height):
    blend = float(np.clip((spec.low_tilt_below - height) / max(spec.low_tilt_below, 1e-6), 0, 1))
    return math.radians(spec.tilt_deg + (spec.low_tilt_deg - spec.tilt_deg) * blend)


def ring_point(spec, angle_deg, height, label='ring', side=0):
    """Nozzle pose washing the side at aim angle (deg from the robot-facing
    direction) and aim height above the drum bottom. side (+1 / -1): which way
    the nozzle swings in front of the robot; 0 follows the sign of the angle."""
    c = np.asarray(spec.center, dtype=float)
    facing = math.atan2(spec.robot_xy[1] - c[1], spec.robot_xy[0] - c[0])
    phi = facing + math.radians(angle_deg)
    normal = np.array([math.cos(phi), math.sin(phi), 0.])
    tangent = np.array([-math.sin(phi), math.cos(phi), 0.])
    extra = max(0., abs(angle_deg) - spec.normal_arc_deg) / max(spec.oblique_arc_deg - spec.normal_arc_deg, 1e-6)
    psi = math.radians(spec.oblique_approach_deg) * min(1., extra)
    # Oblique spraying near the far side: the nozzle swings back toward the robot.
    back = -math.copysign(1., angle_deg) * tangent if angle_deg else tangent
    approach = math.cos(psi) * normal + math.sin(psi) * back
    if spec.front_arc_deg > 0 and abs(angle_deg) < spec.front_arc_deg:
        # The nozzle stays on one side of the robot (toward the tangent of that side) and fades back to
        # straight-on spraying at front_arc_deg.
        swing = math.radians(spec.front_approach_deg) * math.cos(.5 * math.pi * angle_deg / spec.front_arc_deg) ** 2
        toward = side or (1 if angle_deg >= 0 else -1)
        approach = math.cos(swing) * normal + math.sin(swing) * toward * tangent
    tilt = ring_tilt(spec, height)
    direction = _unit(-math.cos(tilt) * approach + np.array([0., 0., -math.sin(tilt)]))
    aim = c + np.array([0., 0., height]) + spec.radius * normal
    return PathPoint(aim - direction * spec.standoff, direction, True, label), aim


def ring_pass(spec, height, start_deg, end_deg, label='ring', side=0):
    count = max(2, int(round(abs(end_deg - start_deg) / spec.angular_step_deg)) + 1)
    points, previous = [], None
    for angle in np.linspace(start_deg, end_deg, count):
        point, aim = ring_point(spec, angle, height, label, side)
        point.aim_distance = 0. if previous is None else float(np.linalg.norm(aim - previous))
        points.append(point)
        previous = aim
    return points


def ring_step(spec, from_angle, from_height, to_angle, to_height, label='step', side=0):
    """Short washing move between the ends of two rings, around the drum."""
    distance = math.hypot(math.radians(to_angle - from_angle) * spec.radius, to_height - from_height)
    count = max(2, int(math.ceil(distance / spec.max_point_spacing)))
    points, previous = [], ring_point(spec, from_angle, from_height, side=side)[1]
    for t in np.linspace(0., 1., count + 1)[1:]:
        point, aim = ring_point(spec, from_angle + (to_angle - from_angle) * t,
                                from_height + (to_height - from_height) * t, label, side)
        point.aim_distance = float(np.linalg.norm(aim - previous))
        points.append(point)
        previous = aim
    return points


def step_limits(dof, max_joint_step_deg):
    """Per-joint largest change between neighbouring path points (rad); scalar or per joint (deg)."""
    return np.radians(np.broadcast_to(np.asarray(max_joint_step_deg, dtype=float), (dof,))).copy()


def top_circles(spec, label='top'):
    """Lid washed in concentric circles about the drum axis, from the centre outward. The spray is tilted
    |top_tilt_deg| along the tangent (always the same way round), which sweeps the water round and off
    the edge and keeps the nozzle at least top_standoff * sin(tilt) from the axis. Successive circles
    turn opposite ways, so a robot whose first axis is the drum axis stays within half a turn; a raster
    would take its wrist across that axis. Radii: top_radius, top_radius - top_line_spacing, ..."""
    c = np.asarray(spec.center, dtype=float) + np.array([0., 0., spec.height])
    facing = math.atan2(spec.robot_xy[1] - c[1], spec.robot_xy[0] - c[0])
    tilt = math.radians(abs(spec.top_tilt_deg))
    radii = np.arange(spec.top_radius, 1e-9, -spec.top_line_spacing)[::-1]
    count = max(2, int(round(360. / spec.angular_step_deg)) + 1)
    points, previous = [], None

    def add(radius, angle_deg):
        nonlocal previous
        phi = facing + math.radians(angle_deg)
        outward = np.array([math.cos(phi), math.sin(phi), 0.])
        tangent = np.array([-math.sin(phi), math.cos(phi), 0.])
        aim = c + radius * outward
        direction = _unit(math.sin(tilt) * tangent + np.array([0., 0., -math.cos(tilt)]))
        travel = 0. if previous is None else float(np.linalg.norm(aim - previous))
        points.append(PathPoint(aim - direction * spec.top_standoff, direction, True, label, travel))
        previous = aim

    end = -180.
    for k, radius in enumerate(radii):
        if k:                     # short washing step outward to the next circle
            steps = max(1, int(math.ceil((radius - radii[k - 1]) / spec.max_point_spacing)))
            for t in np.arange(1, steps) / steps:
                add(radii[k - 1] + (radius - radii[k - 1]) * t, end)
        start, end = end, -end
        for angle in np.linspace(start, end, count):
            add(radius, angle)
    return points


def top_pass(spec, label='top'):
    if spec.top_pattern == 'circles':
        return top_circles(spec, label)
    c = np.asarray(spec.center, dtype=float)
    facing = math.atan2(spec.robot_xy[1] - c[1], spec.robot_xy[0] - c[0])
    toward = np.array([math.cos(facing), math.sin(facing), 0.])
    across = np.array([-math.sin(facing), math.cos(facing), 0.])
    offsets = np.arange(-spec.top_radius, spec.top_radius + 1e-9, spec.top_line_spacing)
    tilt = math.radians(spec.top_tilt_deg)
    down = _unit(math.sin(tilt) * across + np.array([0., 0., -math.cos(tilt)]))
    if tilt < 0:                  # the raster advances the way the water is pushed
        offsets = offsets[::-1]
    points, previous = [], None
    for line, y in enumerate(offsets):
        half = math.sqrt(max(spec.top_radius ** 2 - y ** 2, 0.))
        xs = np.linspace(half, -half, max(2, int(math.ceil(2 * half / spec.top_point_spacing)) + 1))
        if line % 2:
            xs = xs[::-1]
        for x in xs:
            aim = c + np.array([0., 0., spec.height]) + x * toward + y * across
            travel = 0. if previous is None else float(np.linalg.norm(aim - previous))
            points.append(PathPoint(aim - down * spec.top_standoff, down, True, label, travel))
            previous = aim
    return points


def rim_pass(spec, label='rim'):
    """Circle over the lid edge, spraying down and outward onto the rolled rim,
    starting on the robot side. Lid raster lines end unevenly at the edge;
    this pass gives the outer lid and the rim a uniform dose."""
    if spec.rim_radius <= 0 or spec.rim_arc_deg <= 0:
        return []
    c = np.asarray(spec.center, dtype=float)
    facing = math.atan2(spec.robot_xy[1] - c[1], spec.robot_xy[0] - c[0])
    tilt = math.radians(spec.rim_tilt_deg)
    count = max(2, int(round(spec.rim_arc_deg / spec.angular_step_deg)) + 1)
    points, previous = [], None
    for angle in np.linspace(-spec.rim_arc_deg / 2, spec.rim_arc_deg / 2, count):
        phi = facing + math.radians(angle)
        outward = np.array([math.cos(phi), math.sin(phi), 0.])
        aim = c + np.array([0., 0., spec.height]) + spec.rim_radius * outward
        direction = _unit(math.sin(tilt) * outward + np.array([0., 0., -math.cos(tilt)]))
        travel = 0. if previous is None else float(np.linalg.norm(aim - previous))
        points.append(PathPoint(aim - direction * spec.top_standoff, direction, True, label, travel))
        previous = aim
    return points


def standoff_line(point, distance, spacing, label, leaving=True):
    """Spray-off nozzle line along the spray axis between `point` and the pose
    backed off by `distance` (for the lid that is straight up). leaving: from
    point outward (point excluded); otherwise inward ending just before point."""
    direction = _unit(point.direction)
    count = max(1, int(math.ceil(distance / spacing)))
    steps = np.arange(1, count + 1) / count if leaving else np.arange(count, 0, -1) / count
    return [PathPoint(point.position - direction * distance * t, direction, False, label) for t in steps]


@dataclass
class WashPass:
    """One continuous washing motion: approach line, washing points, departure line."""
    name: str
    points: list


def drum_wash_passes(spec, arcs=None):
    """Lid raster, lid edge circle, then the side rings top to bottom as one serpentine pass
    (rings joined by short washing steps). arcs: {height: (lo, hi) deg} from
    RollPlanner.probe_ring_arcs; None uses +-oblique_arc_deg for every ring.
    The robot moves between passes in joint space (planner)."""
    heights = spec.ring_heights()
    arcs = arcs or {h: (-spec.oblique_arc_deg, spec.oblique_arc_deg) for h in heights}

    def serpentine(ranges, swing, suffix=''):
        points, previous_end = [], None
        rings = [(i, h, ranges[h]) for i, h in enumerate(heights) if ranges.get(h) is not None]
        for count, (i, height, (lo, hi)) in enumerate(rings):
            if swing:             # an arc of one side starts at its end in front of the robot
                lo, hi = sorted((lo, hi), key=abs)
            a, b = (lo, hi) if count % 2 == 0 else (hi, lo)
            if previous_end is not None:
                points += ring_step(spec, previous_end[0], previous_end[1], a, height, side=swing)
            points += ring_pass(spec, height, a, b, label=f'ring{i}{suffix}', side=swing)
            previous_end = (b, height)
        return points

    if any(isinstance(a, dict) for a in arcs.values()):     # split_front: {height: {+1: (lo, hi), -1: (lo, hi)}}
        sides = [(f'side_{name}', serpentine({h: (a or {}).get(swing) for h, a in arcs.items()}, swing, suffix))
                 for swing, name, suffix in ((1, 'left', 'L'), (-1, 'right', 'R'))]
    else:
        sides = [('side', serpentine(arcs, 0))]
    passes = []
    for name, points in [('top', top_pass(spec)), ('rim', rim_pass(spec))] + sides:
        if not points:
            continue
        points = densify(points, spec.max_point_spacing)
        passes.append(WashPass(name, standoff_line(points[0], spec.retreat_distance, spec.transit_step,
                                                   f'{name}_approach', leaving=False)
                               + points
                               + standoff_line(points[-1], spec.retreat_distance, spec.transit_step,
                                               f'{name}_depart')))
    return passes


def densify(path, max_spacing, first=None):
    """Insert points so consecutive nozzle positions are at most max_spacing apart."""
    result, previous = [], first
    for point in path:
        if previous is not None:
            gap = float(np.linalg.norm(point.position - previous.position))
            pieces = int(math.ceil(gap / max_spacing)) if gap > max_spacing else 1
            for k in range(1, pieces):
                t = k / pieces
                result.append(PathPoint(previous.position + (point.position - previous.position) * t,
                                        _slerp(previous.direction, point.direction, t), point.spray,
                                        point.label, point.aim_distance / pieces))
            if pieces > 1:
                point = PathPoint(point.position, point.direction, point.spray, point.label,
                                  point.aim_distance / pieces)
        result.append(point)
        previous = point
    return result


@dataclass
class JointTrajectory:
    times: np.ndarray
    q: np.ndarray                 # rad
    spray: np.ndarray
    labels: list
    report: dict = field(default_factory=dict)

    @property
    def duration(self):
        return float(self.times[-1])

    def sample(self, t):
        t = float(np.clip(t, 0., self.duration))
        k = int(np.clip(np.searchsorted(self.times, t, side='right') - 1, 0, len(self.times) - 2))
        span = self.times[k + 1] - self.times[k]
        a = 0. if span <= 0 else (t - self.times[k]) / span
        q = self.q[k] * (1 - a) + self.q[k + 1] * a
        qd = (self.q[k + 1] - self.q[k]) / span if span > 0 else np.zeros(self.q.shape[1])
        if t >= self.duration:
            qd = np.zeros(self.q.shape[1])
        return q, qd, bool(self.spray[k + 1] if a > 0 else self.spray[k]), self.labels[k + 1 if a > 0 else k]


def time_parametrize(chain, items, configs, spec, velocity_fraction=.5):
    """Time stamps for configs = [start] + one per item. An item is a PathPoint
    (aim-point speed while washing, nozzle speed otherwise) or None (a joint
    move); no joint ever exceeds velocity_fraction of its limit."""
    configs = np.asarray(configs, dtype=float)
    vmax = chain.max_velocity * velocity_fraction
    times = [0.]
    previous = chain.tool_pose(configs[0])[0]
    for k, item in enumerate(items):
        position = chain.tool_pose(configs[k + 1])[0]
        dt = 0.
        if item is not None:
            if item.spray and item.aim_distance > 0:
                dt = item.aim_distance / spec.surface_speed
            else:
                dt = float(np.linalg.norm(position - previous)) / spec.transit_speed
        dt = max(dt, float((np.abs(configs[k + 1] - configs[k]) / vmax).max()), 1e-3)
        times.append(times[-1] + dt)
        previous = position
    return np.array(times)


def failure_kinds(failures):
    kinds = {}
    for failure in failures:
        key = f"{failure['kind']}:{failure['label']}"
        kinds[key] = kinds.get(key, 0) + 1
    return kinds
