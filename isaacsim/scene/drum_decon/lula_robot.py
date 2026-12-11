"""Lula kinematics and trajectories for a robot read from USD.

The URDF (kinematic tree only) and the Lula robot description YAML are generated
from the serial chain (wash_trajectory.chain_from_usd in the simulator,
chain_from_urdf offline), so no robot description file has to be kept in step.

`import lula` works inside SimulationApp, and also in a bare
~/isaacsim/python.sh when the lula pip_prebundle is on PYTHONPATH.
"""
from __future__ import annotations

import math

import numpy as np

from drum_decon.wash_trajectory import (JointTrajectory, _unit, clearance_batch, failure_kinds, ring_point,
                                     step_limits, time_parametrize)


def rotation_to_rpy(rotation):
    """URDF fixed-axis roll/pitch/yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r = np.asarray(rotation, dtype=float)
    pitch = math.asin(-max(-1., min(1., r[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # gimbal lock: put everything in yaw
        roll = 0.
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return roll, pitch, yaw


def _origin(matrix):
    xyz = ' '.join(f'{v:.9g}' for v in matrix[:3, 3])
    rpy = ' '.join(f'{v:.9g}' for v in rotation_to_rpy(matrix[:3, :3]))
    return f'<origin xyz="{xyz}" rpy="{rpy}"/>'


def urdf_from_chain(chain, joint_names, link_names, tool_frame='nozzle_tip', robot_name='robot', efforts=None,
                    limit_margin=0.):
    """URDF of the serial chain plus a fixed tool frame whose x axis is the spray axis.

    USD: child = parent * P0 * Rot(axis, q) * inverse(C1), C1 = T(localPos1) R(localRot1).
    URDF: child = parent * O * Rot(axis', q) with O = P0 * inverse(C1) and
    axis' = R(C1) axis, valid when localPos1 lies on the joint axis (true here).
    limit_margin (rad) narrows every joint range, so IK keeps clear of the limits.
    """
    if len(link_names) != chain.dof + 1 or len(joint_names) != chain.dof:
        raise ValueError('Need one link name per frame (base + one per joint) and one name per joint')
    lines = [f'<?xml version="1.0"?>', f'<robot name="{robot_name}">']
    for name in list(link_names) + [tool_frame]:
        lines.append(f'  <link name="{name}"/>')
    for k, (joint, name) in enumerate(zip(chain.joints, joint_names)):
        c1 = joint.child_from_joint
        offset = c1[:3, 3]
        axis = c1[:3, :3] @ joint.axis
        if np.linalg.norm(offset - (offset @ axis) * axis) > 1e-6:
            raise ValueError(f'{name}: localPos1 off the joint axis cannot be expressed in URDF')
        origin = joint.parent_from_joint @ np.linalg.inv(c1)
        effort = 1e4 if efforts is None else efforts[k]
        lines += [f'  <joint name="{name}" type="revolute">',
                  f'    <parent link="{link_names[k]}"/>', f'    <child link="{link_names[k + 1]}"/>',
                  f'    {_origin(origin)}',
                  f'    <axis xyz="{" ".join(f"{v:.9g}" for v in _unit(axis))}"/>',
                  f'    <limit lower="{joint.lower + limit_margin:.9g}" upper="{joint.upper - limit_margin:.9g}" '
                  f'velocity="{joint.max_velocity:.9g}" effort="{effort:.9g}"/>',
                  '  </joint>']
    # Tool frame: x = spray axis, z = roll reference (wrist side), y = z cross x.
    reference = chain.tool_reference
    if reference is None:
        raise ValueError('The tool axis is parallel to the last joint offset; no roll reference')
    tool_rotation = chain.tool[:3, :3] @ np.column_stack([chain.tool_axis, np.cross(reference, chain.tool_axis), reference])
    tool = np.eye(4)
    tool[:3, :3] = tool_rotation
    tool[:3, 3] = chain.tool[:3, 3]
    lines += ['  <joint name="tool_mount" type="fixed">', f'    <parent link="{link_names[-1]}"/>',
              f'    <child link="{tool_frame}"/>', f'    {_origin(tool)}', '  </joint>', '</robot>']
    return '\n'.join(lines) + '\n'


def robot_description_yaml(joint_names, root_link, default_q, acceleration_limits, jerk_limits):
    fmt = lambda values: '[' + ', '.join(f'{float(v):.9g}' for v in values) + ']'
    return '\n'.join(['api_version: 1.0', 'cspace:'] + [f'    - {name}' for name in joint_names] + [
        f'root_link: {root_link}', f'default_q: {fmt(default_q)}',
        f'acceleration_limits: {fmt(acceleration_limits)}', f'jerk_limits: {fmt(jerk_limits)}',
        'cspace_to_urdf_rules: []', 'composite_task_spaces: []']) + '\n'


class LulaArm:
    """Lula IK / FK / time-stamped trajectories in world coordinates."""

    def __init__(self, chain, joint_names, link_names, tool_frame='nozzle_tip',
                 acceleration_limits=None, jerk_limits=None, position_tolerance=1e-3,
                 orientation_tolerance_deg=1., efforts=None, limit_margin_deg=2.):
        import lula
        self.lula = lula
        self.chain = chain
        self.joint_names = list(joint_names)
        self.tool_frame = tool_frame
        dof = chain.dof
        acceleration_limits = np.full(dof, 4.) if acceleration_limits is None else np.asarray(acceleration_limits, float)
        jerk_limits = np.full(dof, 1e4) if jerk_limits is None else np.asarray(jerk_limits, float)
        self.acceleration_limits = np.broadcast_to(acceleration_limits, (dof,)).astype(float)
        self.urdf = urdf_from_chain(chain, joint_names, link_names, tool_frame, efforts=efforts,
                                    limit_margin=math.radians(limit_margin_deg))
        self.description = robot_description_yaml(joint_names, link_names[0], np.zeros(dof),
                                                  acceleration_limits, jerk_limits)
        self.robot = lula.load_robot_from_memory(self.description, self.urdf)
        self.kinematics = self.robot.kinematics()
        if self.kinematics.num_c_space_coords() != dof:
            raise RuntimeError('Lula c-space does not match the chain')
        self.base_rotation = chain.base[:3, :3]
        self.base_position = chain.base[:3, 3]
        self.ik_config = lula.CyclicCoordDescentIkConfig()
        self.ik_config.position_tolerance = position_tolerance
        # Lula's orientation tolerance is the largest distance between paired
        # rotation-matrix columns (chord of the angle between them).
        self.ik_config.orientation_tolerance = 2 * math.sin(math.radians(orientation_tolerance_deg) / 2)

    def fk(self, q):
        pose = self.kinematics.pose(np.asarray(q, dtype=np.float64), self.tool_frame)
        position = self.base_rotation @ np.asarray(pose.translation).reshape(3) + self.base_position
        rotation = self.base_rotation @ np.asarray(pose.rotation.matrix())
        return position, rotation

    def spray_pose(self, q):
        position, rotation = self.fk(q)
        return position, rotation[:, 0], rotation[:, 2]

    def ik(self, position, rotation, warm_start=None, seeds=()):
        lula = self.lula
        local_rotation = self.base_rotation.T @ np.asarray(rotation, dtype=float)
        local_position = self.base_rotation.T @ (np.asarray(position, dtype=float) - self.base_position)
        target = lula.Pose3(lula.Rotation3(local_rotation.astype(np.float64)), local_position.astype(np.float64))
        candidates = ([np.asarray(warm_start, dtype=np.float64)] if warm_start is not None else []) + \
            [np.asarray(s, dtype=np.float64) for s in seeds]
        self.ik_config.cspace_seeds = candidates
        result = lula.compute_ik_ccd(self.kinematics, target, self.tool_frame, self.ik_config)
        chord = max(result.x_axis_orientation_error, result.y_axis_orientation_error,
                    result.z_axis_orientation_error)
        return bool(result.success), np.asarray(result.cspace_position, dtype=float), \
            float(result.position_error), math.degrees(2 * math.asin(min(1., chord / 2)))

    @staticmethod
    def limit_duration_ratio(durations, ratio):
        """Lengthen intervals so neighbours differ by at most `ratio` (speed changes gradually)."""
        d = np.asarray(durations, dtype=float).copy()
        for k in range(1, len(d)):
            d[k] = max(d[k], d[k - 1] / ratio)
        for k in range(len(d) - 2, -1, -1):
            d[k] = max(d[k], d[k + 1] / ratio)
        return d

    def time_stamped(self, waypoints, times, max_rounds=40, duration_ratio=1.1, spread=3):
        """Lula cubic spline through every waypoint at (possibly later) times.

        Interval lengths first change by at most `duration_ratio` between
        neighbours. Where the spline then exceeds an acceleration limit (sampled
        at every knot and inside every interval) the intervals within `spread`
        of it are lengthened by sqrt(excess), smoothly, and the spline is rebuilt. The final spline is generated with the real
        joint and acceleration limits, so Lula validates it.
        Returns (lula.Trajectory or None, knot times)."""
        lula = self.lula
        dof = self.chain.dof
        waypoints = [np.asarray(w, dtype=np.float64) for w in waypoints]
        durations = self.limit_duration_ratio(np.diff(np.asarray(times, dtype=float)), duration_ratio)
        mode = lula.CSpaceTrajectoryGenerator.InterpolationMode.CUBIC_SPLINE
        relaxed = lula.create_c_space_trajectory_generator(self.kinematics)
        relaxed.set_position_limits(self.chain.lower - 1., self.chain.upper + 1.)
        relaxed.set_acceleration_limits(np.full(dof, 1e6))
        relaxed.set_jerk_limits(np.full(dof, 1e9))
        for _ in range(max_rounds):
            times = np.r_[0., np.cumsum(durations)]
            trajectory = relaxed.generate_time_stamped_trajectory(waypoints, list(times), mode)
            if trajectory is None:
                return None, times
            # Excess per interval, sampled at its start and inside it.
            samples = times[:-1, None] + durations[:, None] * np.array([0., .25, .5, .75])
            acceleration = np.array([trajectory.eval_all(float(t))[2] for t in samples.ravel()])
            excess = (np.abs(acceleration) / self.acceleration_limits).max(axis=1).reshape(samples.shape).max(axis=1)
            excess = np.maximum(excess, np.r_[excess[1:], 0.])          # the interval's end knot
            if excess.max() <= 1. and (trajectory.max_acceleration_magnitude() <= self.acceleration_limits).all():
                break
            factor = np.ones(len(durations))
            for k in np.flatnonzero(excess > 1.):
                lo, hi = max(0, k - spread), min(len(durations), k + spread + 1)
                factor[lo:hi] = np.maximum(factor[lo:hi], min(2., math.sqrt(excess[k]) * 1.05))
            if not (excess > 1.).any():                                  # peak between samples
                factor *= 1.02
            durations = self.limit_duration_ratio(durations * factor, duration_ratio)
        times = np.r_[0., np.cumsum(durations)]
        final = lula.create_c_space_trajectory_generator(self.kinematics)
        final.set_position_limits(self.chain.lower, self.chain.upper)
        final.set_acceleration_limits(self.acceleration_limits * 1.001)
        final.set_jerk_limits(np.full(dof, 1e9))
        return final.generate_time_stamped_trajectory(waypoints, list(times), mode), times


class LulaJointTrajectory(JointTrajectory):
    """JointTrajectory whose positions/velocities come from a Lula spline
    (times are the spline knots, one per configuration)."""

    def __init__(self, base, lula_trajectory, times):
        super().__init__(np.asarray(times, dtype=float), base.q, base.spray, base.labels, base.report)
        self.lula_trajectory = lula_trajectory
        domain = lula_trajectory.domain()
        self._t0, self._t1 = float(domain.lower), float(domain.upper)

    def sample(self, t):
        _, _, spray, label = JointTrajectory.sample(self, t)
        t = float(np.clip(t, self._t0, self._t1))
        q, qd, _, _ = self.lula_trajectory.eval_all(t)
        return np.asarray(q, dtype=float), np.asarray(qd, dtype=float), spray, label


# ------------------------------------------------------------ roll search

def transport_sides(directions, first_side):
    """Unit vectors perpendicular to each spray direction, parallel-transported
    along the path from first_side (roll 0 changes smoothly point to point)."""
    sides = np.empty((len(directions), 3))
    side = np.asarray(first_side, dtype=float)
    for k, direction in enumerate(np.asarray(directions, dtype=float)):
        d = _unit(direction)
        side = side - (side @ d) * d
        if np.linalg.norm(side) < 1e-6:
            side = np.cross(d, [1., 0., 0.]) if abs(d[0]) < .9 else np.cross(d, [0., 1., 0.])
        side = _unit(side)
        sides[k] = side
    return sides


def spray_rotations(directions, sides, rolls):
    """Tool rotations (N, R, 3, 3): x = spray direction, z = the side vector
    turned by each roll about x. A (N, 1) array of rolls gives one per point."""
    d = np.array([_unit(v) for v in directions])
    cross = np.cross(d, sides)
    rolls = np.asarray(rolls, dtype=float)
    rolls = rolls[None, :] if rolls.ndim == 1 else rolls                       # (1 or N, R)
    z = np.cos(rolls)[..., None] * sides[:, None, :] + np.sin(rolls)[..., None] * cross[:, None, :]
    dd = np.broadcast_to(d[:, None, :], z.shape)
    return np.stack([dd, np.cross(z, dd), z], axis=-1)


def roll_frames(directions, rolls, first_side):
    """Target rotations (N, R, 3, 3) for R roll lanes about the spray axis."""
    return spray_rotations(directions, transport_sides(directions, first_side), rolls)


def smooth(values, sigma):
    """Gaussian smoothing of a 1-D sequence (edges padded with the end values)."""
    values = np.asarray(values, dtype=float)
    if sigma <= 0 or len(values) < 3:
        return values.copy()
    half = int(math.ceil(3 * sigma))
    kernel = np.exp(-.5 * (np.arange(-half, half + 1) / sigma) ** 2)
    kernel /= kernel.sum()
    padded = np.r_[np.full(half, values[0]), values, np.full(half, values[-1])]
    return np.convolve(padded, kernel, mode='valid')


def seed_grid(dof, angles_deg):
    """Joint configurations (rad) from {joint index: [angles in degrees]}; other joints stay at 0."""
    import itertools
    indices = sorted(int(k) for k in angles_deg)
    seeds = []
    for values in itertools.product(*(angles_deg[k] if k in angles_deg else angles_deg[str(k)] for k in indices)):
        q = np.zeros(dof)
        q[indices] = np.radians(values)
        seeds.append(q)
    return seeds


class RollPlanner:
    """Follows a spray path with Lula IK; the roll about the spray axis is chosen.

    Every path point is solved for `rolls` lanes around the spray axis (Lula
    IK, warm-started from the cheapest neighbouring lane of the previous
    point). A dynamic programme over (point, lane) keeps transitions whose
    joint steps stay under the limits and whose clearance is enough, and
    picks the lowest cost: joint travel in seconds at full speed plus soft
    penalties below `soft_clearance` and near joint limits. Lanes may drift by `roll_window` steps
    per point, so the wrist can roll gradually along the path. The chosen roll
    is then smoothed (Gaussian, `roll_smoothing` points) and re-solved, which
    removes the small joint kinks of 10-degree lane changes."""

    def __init__(self, arm, capsules=(), cylinders=(), floor_z=None, min_clearance=.05, soft_clearance=.12,
                 clearance_weight=1., max_joint_step_deg=6., roll_step_deg=10., roll_window=2, ik_descents=4,
                 roll_smoothing=6., limit_zone_deg=25., limit_weight=.2, start_seeds=None):
        self.arm, self.chain = arm, arm.chain
        self.capsules, self.cylinders, self.floor_z = list(capsules), list(cylinders), floor_z
        self.min_clearance, self.soft_clearance, self.clearance_weight = min_clearance, soft_clearance, clearance_weight
        self.limits = step_limits(self.chain.dof, max_joint_step_deg)
        self.weights = 1. / self.chain.max_velocity
        self.rolls = np.radians(np.arange(0., 360. - 1e-9, roll_step_deg))
        self.window = int(roll_window)
        self.roll_smoothing = float(roll_smoothing)
        self.limit_zone = math.radians(limit_zone_deg)
        self.limit_weight = float(limit_weight)
        self.arm.ik_config.max_num_descents = int(ik_descents)
        # Extra IK seeds for the first point of a path, in degrees: {'joint index': [angles]} combined as a
        # grid. Lula's descent is local; an arm whose home pose is straight up needs bent poses to start from.
        self.start_seeds = seed_grid(self.chain.dof, start_seeds) if start_seeds else []
        self.descents = int(ik_descents)

    def _first_ik(self, position, rotation, start):
        """IK from `start`, then from the seed grid until a solution with enough clearance turns up;
        otherwise the solution with the largest clearance (the caller rejects it if that is too small)."""
        best, best_gap = None, -np.inf
        for k in range(-1, len(self.start_seeds), self.descents):
            chunk = [start] if k < 0 else self.start_seeds[k:k + self.descents]
            ok, q, _, _ = self.arm.ik(position, rotation, chunk[0], chunk[1:])
            if not ok:
                continue
            gap = float(self._clearance(q[None])[0])
            if gap > best_gap:
                best, best_gap = q, gap
            if gap >= self.min_clearance:
                break
        return best is not None, best

    def start_branches(self, point, lane_stride=3, apart_deg=40., most=12):
        """Distinct arm configurations that reach a path point with enough clearance: IK from the seed
        grid over the roll lanes, kept when some joint differs by more than apart_deg from those found."""
        side = transport_sides([point.direction], [0., 0., 1.])
        rotations = spray_rotations([point.direction], side, self.rolls)[0]
        found = []
        for rotation in rotations[::lane_stride]:
            for k in range(0, len(self.start_seeds), self.descents):
                chunk = self.start_seeds[k:k + self.descents]
                ok, q, _, _ = self.arm.ik(point.position, rotation, chunk[0], chunk[1:])
                if not ok or float(self._clearance(q[None])[0]) < self.min_clearance:
                    continue
                if all(np.abs(q - other).max() > math.radians(apart_deg) for other in found):
                    found.append(q)
                    if len(found) >= most:
                        return found
        return found

    def _limit_penalty(self, q):
        """Grows quadratically inside `limit_zone` of a joint limit, so the wrist
        (J4/J6 have +-360 deg) does not wind up toward its end stops."""
        margin = np.minimum(q - self.chain.lower, self.chain.upper - q)
        depth = np.clip((self.limit_zone - margin) / self.limit_zone, 0., None)
        return self.limit_weight * (depth ** 2).sum(axis=-1)

    def _clearance(self, q):
        if not self.capsules:
            return np.full(len(q), np.inf)
        return clearance_batch(self.chain, q, self.capsules, self.cylinders, self.floor_z)[0]

    def dynamic_programme(self, positions, rotations, start, start_mode='fixed'):
        """Returns (Q (N,R,dof), cost (N,R), back (N,R), gap (N,R), reached).
        start_mode 'fixed': the first point must be within a joint step of `start`;
        'nearest': any solution, costed by its joint distance from `start` (the
        robot gets there with a joint move); 'free': any solution."""
        n, lanes = rotations.shape[:2]
        dof = self.chain.dof
        Q = np.full((n, lanes, dof), np.nan)
        cost = np.full((n, lanes), np.inf)
        back = np.full((n, lanes), -1, dtype=int)
        gap = np.full((n, lanes), np.nan)
        offsets = np.arange(-self.window, self.window + 1)
        start = np.asarray(start, dtype=float)
        everything = np.arange(lanes)
        for k in range(n):
            for j in range(lanes):
                if k == 0:
                    ok, q = self._first_ik(positions[0], rotations[0, j], start)
                    if ok:
                        Q[0, j] = q
                    continue
                else:
                    previous = (j + offsets) % lanes
                    previous = previous[np.isfinite(cost[k - 1, previous])]
                    if not len(previous):
                        continue
                    previous = previous[np.argsort(cost[k - 1, previous])]
                    warm, seeds = Q[k - 1, previous[0]], [Q[k - 1, p] for p in previous[1:3]]
                ok, q, _, _ = self.arm.ik(positions[k], rotations[k, j], warm, seeds)
                if ok:
                    Q[k, j] = q
            solved = ~np.isnan(Q[k, :, 0])
            if solved.any():
                gap[k, solved] = self._clearance(Q[k, solved])
            usable = solved & (np.nan_to_num(gap[k], nan=-np.inf) >= self.min_clearance)
            penalty = self.clearance_weight * np.maximum(0., self.soft_clearance - np.nan_to_num(gap[k], nan=0.))
            if solved.any():
                penalty[solved] += self._limit_penalty(Q[k, solved])
            if k == 0:
                if start_mode == 'free':
                    cost[0, usable] = penalty[usable]
                else:
                    dq = np.abs(np.nan_to_num(Q[0], nan=np.inf) - start)
                    fine = usable if start_mode == 'nearest' else usable & np.all(dq <= self.limits, axis=1)
                    cost[0, fine] = (dq[fine] * self.weights).sum(axis=1) + penalty[fine]
            else:
                for offset in offsets:
                    previous = (everything + offset) % lanes
                    dq = np.abs(np.nan_to_num(Q[k], nan=np.inf) - np.nan_to_num(Q[k - 1, previous], nan=-np.inf))
                    fine = usable & np.isfinite(cost[k - 1, previous]) & np.all(dq <= self.limits, axis=1)
                    candidate = cost[k - 1, previous] + (np.where(fine[:, None], dq, 0.) * self.weights).sum(axis=1) \
                        + penalty
                    better = fine & (candidate < cost[k])
                    cost[k, better] = candidate[better]
                    back[k, better] = previous[better]
            if not np.isfinite(cost[k]).any():
                return Q, cost, back, gap, k
        return Q, cost, back, gap, n

    @staticmethod
    def backtrack(Q, cost, back, last):
        lane = int(np.argmin(cost[last]))
        lanes = []
        for k in range(last, -1, -1):
            lanes.append(lane)
            lane = back[k, lane]
        lanes.reverse()
        return np.array([Q[k, j] for k, j in enumerate(lanes)]), np.array(lanes)

    @staticmethod
    def _failure_kind(Q, gap, k, min_clearance):
        solved = ~np.isnan(Q[k, :, 0])
        if not solved.any():
            return 'ik'
        if not (np.nan_to_num(gap[k, solved], nan=-np.inf) >= min_clearance).any():
            return 'clearance'
        return 'joint_step'

    def smooth_roll(self, positions, directions, sides, configs, lanes, previous):
        """Re-solve a continuous stretch at a Gaussian-smoothed roll; keep the
        dynamic-programme solution wherever the smoothed one is unusable."""
        if self.roll_smoothing <= 0 or len(configs) < 3:
            return configs
        roll = smooth(np.unwrap(self.rolls[lanes]), self.roll_smoothing)
        rotations = spray_rotations(directions, sides, roll[:, None])[:, 0]
        result = np.array(configs, dtype=float)
        candidates = np.full_like(result, np.nan)
        for k in range(len(configs)):
            ok, q, _, _ = self.arm.ik(positions[k], rotations[k], configs[k])
            if ok and np.all(np.abs(q - configs[k]) <= np.radians(30.)):
                candidates[k] = q
        valid = ~np.isnan(candidates[:, 0])
        if valid.any():
            gap = np.full(len(configs), -np.inf)
            gap[valid] = self._clearance(candidates[valid])
            valid &= gap >= self.min_clearance
        result[valid] = candidates[valid]
        # Mixed neighbours must still be within the step limits; revert until they are.
        for _ in range(len(configs)):
            chain = np.vstack([previous[None], result]) if previous is not None else result
            bad = np.flatnonzero(np.any(np.abs(np.diff(chain, axis=0)) > self.limits, axis=1))
            if previous is None:
                bad = bad + 1
            bad = [k for k in np.unique(np.r_[bad, bad - 1]) if 0 <= k < len(configs) and valid[k]]
            if not bad:
                break
            for k in bad:
                result[k], valid[k] = configs[k], False
        return result

    def follow(self, path, q_start, start_mode='fixed'):
        """One configuration per path point, the roll lanes, and failures.
        A point that cannot be reached continuously restarts the search there
        (a joint jump, reported); a point with no usable solution at all keeps
        the previous configuration (reported)."""
        positions = np.array([p.position for p in path])
        directions = np.array([p.direction for p in path])
        q_start = np.asarray(q_start, dtype=float)
        sides = transport_sides(directions, self.arm.spray_pose(q_start)[2])
        rotations = spray_rotations(directions, sides, self.rolls)
        configs, lanes, failures = [], [], []
        begin, start, mode = 0, q_start, start_mode
        while begin < len(path):
            Q, cost, back, gap, reached = self.dynamic_programme(positions[begin:], rotations[begin:], start, mode)
            if reached:
                sequence, lane = self.backtrack(Q, cost, back, reached - 1)
                span = slice(begin, begin + reached)
                sequence = self.smooth_roll(positions[span], directions[span], sides[span], sequence, lane,
                                            start if mode == 'fixed' else None)
                configs.extend(sequence)
                lanes.extend(lane)
                begin += reached
                start, mode = sequence[-1], 'fixed'
                if begin >= len(path):
                    break
            point = path[begin]
            hold = mode == 'free' and not reached
            failures.append(dict(index=begin, label=point.label, kind=self._failure_kind(Q, gap, reached, self.min_clearance),
                                 action='hold' if hold else 'jump', position=np.round(point.position, 3).tolist()))
            if hold:                            # nothing usable at this point: keep the pose
                configs.append(configs[-1] if configs else q_start)
                lanes.append(lanes[-1] if lanes else 0)
                begin += 1
            else:
                start, mode = (configs[-1] if configs else q_start), 'free'
        return np.array(configs), np.array(lanes), failures

    def joint_move(self, q_from, q_to, max_step_deg=2.):
        """Straight joint-space move: the configurations strictly between the
        ends, and the smallest clearance along it (ends included)."""
        q_from, q_to = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
        count = max(1, int(math.ceil(math.degrees(float(np.abs(q_to - q_from).max())) / max_step_deg)))
        t = np.arange(1, count) / count
        inner = q_from + (q_to - q_from) * t[:, None]
        gap = float(self._clearance(np.vstack([inner, q_from, q_to])).min())
        return inner, gap

    def transit(self, q_from, q_to, via):
        """Joint move from q_from to q_to. When the direct move is too close to an obstacle it goes through
        waypoints: `via` (home); the arm folded like `via` at the start, the base turned, then unfolded;
        or a pose that moves some joints first. Returns (configs ending with q_to, ok, gap, routed)."""
        q_from, q_to = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
        inner, gap = self.joint_move(q_from, q_to)
        if gap >= self.min_clearance:
            return list(inner) + [q_to], True, gap, 'direct'
        best = (list(inner) + [q_to], gap, 'direct')
        routes = []
        if via is not None:
            via = np.asarray(via, dtype=float)
            routes.append(('via', [via]))
            # Fold, turn, unfold: the arm takes the shape of `via` where it is, the base turns with the arm
            # folded (away from the work), and the arm unfolds at the new place. Folding and unfolding go
            # straight, arm first (wrist as it is) or wrist first, whichever keeps clear.
            folded_from, folded_to = via.copy(), via.copy()
            folded_from[0], folded_to[0] = q_from[0], q_to[0]
            wrist = list(range(3, self.chain.dof))

            def partly(q, joints):
                middle = np.array(q, dtype=float)
                middle[joints] = via[joints]
                return middle
            for leave, start in (('', []), ('arm', [partly(q_from, [1, 2])]), ('wrist', [partly(q_from, wrist)])):
                for arrive, finish in (('', []), ('arm', [partly(q_to, [1, 2])]), ('wrist', [partly(q_to, wrist)])):
                    routes.append(('fold' + ''.join(f'_{part}' for part in (leave, arrive) if part) if leave or arrive
                                   else 'folded', start + [folded_from, folded_to] + finish))
        for name, first in (('arm_first', [1, 2]), ('base_last', list(range(1, self.chain.dof))), ('base_first', [0]),
                            ('wrist_first', list(range(3, self.chain.dof)))):
            middle = q_from.copy()
            middle[first] = q_to[first]
            routes.append((name, [middle]))
        for name, waypoints in routes:
            stops = [q_from] + waypoints + [q_to]
            configs, smallest = [], np.inf
            for a, b in zip(stops[:-1], stops[1:]):
                between, leg_gap = self.joint_move(a, b)
                configs += list(between) + [b]
                smallest = min(smallest, leg_gap)
            if smallest > best[1]:
                best = (configs, smallest, name)
            if best[1] >= self.min_clearance:
                break
        if best[1] < self.min_clearance:
            waypoints = self.search_route(q_from, q_to)
            if waypoints is not None:
                stops = [q_from] + waypoints + [q_to]
                configs, smallest = [], np.inf
                for a, b in zip(stops[:-1], stops[1:]):
                    between, leg_gap = self.joint_move(a, b)
                    configs += list(between) + [b]
                    smallest = min(smallest, leg_gap)
                best = (configs, smallest, 'search')
        return best[0], best[1] >= self.min_clearance, best[1], best[2]

    def search_route(self, q_from, q_to, iterations=3000, step_deg=12., margin_deg=60., shortcuts=300, seed=0):
        """Waypoints of a joint-space route with enough clearance, found by growing two trees from the
        ends (RRT-Connect) inside the joint box around them, then cut short. None when none is found.
        The last resort of transit(): the fixed routes cover the usual cases and give simpler motions."""
        rng = np.random.default_rng(seed)
        margin, step = math.radians(margin_deg), math.radians(step_deg)
        low = np.maximum(self.chain.lower, np.minimum(q_from, q_to) - margin)
        high = np.minimum(self.chain.upper, np.maximum(q_from, q_to) + margin)

        def clear(a, b):
            return self.joint_move(a, b)[1] >= self.min_clearance

        def extend(tree, target):
            nodes, parents = tree
            nearest = int(np.argmin(np.abs(np.array(nodes) - target).max(axis=1)))
            delta = target - nodes[nearest]
            reach = float(np.abs(delta).max())
            new = target if reach <= step else nodes[nearest] + delta * (step / reach)
            if not clear(nodes[nearest], new):
                return None
            nodes.append(new)
            parents.append(nearest)
            return new

        def branch(tree, index):
            nodes, parents = tree
            path = []
            while index >= 0:
                path.append(nodes[index])
                index = parents[index]
            return path

        trees = [([np.array(q_from, dtype=float)], [-1]), ([np.array(q_to, dtype=float)], [-1])]
        path = None
        for count in range(iterations):
            grow, other = trees[count % 2], trees[1 - count % 2]
            new = extend(grow, rng.uniform(low, high))
            if new is None:
                continue
            while True:                         # pull the other tree toward the new node
                reached = extend(other, new)
                if reached is None:
                    break
                if np.allclose(reached, new):
                    first, second = branch(grow, len(grow[0]) - 1), branch(other, len(other[0]) - 1)
                    path = first[::-1] + second[1:] if count % 2 == 0 else second[::-1] + first[1:]
                    break
            if path is not None:
                break
        if path is None:
            return None
        for _ in range(shortcuts):
            if len(path) <= 2:
                break
            i, j = sorted(rng.choice(len(path), 2, replace=False))
            if j - i > 1 and clear(path[i], path[j]):
                path = path[:i + 1] + path[j:]
        return path[1:-1]

    def probe_ring_arcs(self, spec, q_seed):
        """Largest aim-angle range per ring that is reachable continuously:
        from the front outward to the negative end, then from there through the
        front to the positive end (so the whole range is one feasible sweep)."""
        radius = spec.radius + spec.standoff
        step = min(spec.angular_step_deg, math.degrees(spec.max_point_spacing / radius))
        arcs, seed = {}, np.asarray(q_seed, dtype=float)

        def sweep(angles, height, start, swing=0):
            points = [ring_point(spec, a, height, side=swing)[0] for a in angles]
            rotations = roll_frames([p.direction for p in points], self.rolls, self.arm.spray_pose(start)[2])
            Q, cost, back, gap, reached = self.dynamic_programme(
                np.array([p.position for p in points]), rotations, start, 'free')
            if not reached:
                return None, None
            sequence, _ = self.backtrack(Q, cost, back, reached - 1)
            return reached, sequence

        if spec.split_front:
            # Two arcs per ring: each starts in front of the robot with the nozzle swung to its own side,
            # goes as far past the front as it can (the overlap of the two) and as far round the back.
            seeds = {1: seed, -1: seed}
            for height in spec.ring_heights():
                arcs[height] = {}
                for swing in (1, -1):
                    inward = swing * np.arange(0., -spec.front_arc_deg - 1e-9, -step)
                    reached, sequence = sweep(inward, height, seeds[swing], swing)
                    if reached is None:
                        arcs[height][swing] = None
                        continue
                    start_angle = float(inward[reached - 1])
                    outward = start_angle + swing * np.arange(0., abs(start_angle) + spec.oblique_arc_deg + 1e-9, step)
                    reached, sequence = sweep(outward, height, sequence[-1], swing)
                    if reached is None or swing * outward[reached - 1] <= 0.:
                        arcs[height][swing] = None
                        continue
                    arcs[height][swing] = tuple(sorted((start_angle, float(outward[reached - 1]))))
                    seeds[swing] = sequence[int(np.argmin(np.abs(outward[:reached])))]
                if not any(arcs[height].values()):
                    arcs[height] = None
            return arcs
        for height in spec.ring_heights():
            down = np.arange(0., -spec.oblique_arc_deg - 1e-9, -step)
            reached, sequence = sweep(down, height, seed)
            if reached is None:
                arcs[height] = None
                continue
            low = float(down[reached - 1])
            up = np.arange(low, spec.oblique_arc_deg + 1e-9, step)
            reached, sequence = sweep(up, height, sequence[-1])
            if reached is None or up[reached - 1] < 0.:
                arcs[height] = None
                continue
            arcs[height] = (low, float(up[reached - 1]))
            seed = sequence[int(np.argmin(np.abs(up[:reached])))]
        return arcs

    def plan(self, passes, q_home, spec, velocity_fraction=.5, spline=True):
        """Home -> each pass (approach, washing, departure) -> home. Passes are
        followed in task space (Lula IK, roll search); the robot moves between
        them in joint space, via home when the direct move comes too close.
        Times come from the washing/transit speeds and joint speed limits; the
        result is interpolated with a Lula cubic spline under the acceleration
        limits (that can only stretch time)."""
        q_home = np.asarray(q_home, dtype=float)
        configs, items, failures, lanes, transits, task = [q_home], [], [], [], [], []
        current = q_home
        for wash in passes:
            sequence, lane, pass_failures = self.follow(wash.points, current, 'nearest')
            if pass_failures:
                # The pose nearest to where the last pass ended can be on an arm branch (shoulder, elbow,
                # wrist turned the other way) that dead-ends further along. Try the other branches that
                # reach the start of the pass, nearest first, and keep the one that gets furthest.
                starts = [q_home] + sorted(self.start_branches(wash.points[0]),
                                           key=lambda q: float((np.abs(q - current) * self.weights).sum()))
                # A first joint with more than a turn of travel reaches the same pose a turn apart; started
                # from the wrong one, a pass that goes round the drum runs into the joint limit halfway.
                turns = []
                for q in [sequence[0]] + starts:
                    for turn in (2 * math.pi, -2 * math.pi):
                        other = np.array(q, dtype=float)
                        other[0] += turn
                        if self.chain.lower[0] < other[0] < self.chain.upper[0]:
                            turns.append(other)
                starts = turns[:2] + starts + turns[2:]
                for start in starts:
                    again = self.follow(wash.points, start, 'nearest')
                    if len(again[2]) < len(pass_failures):
                        sequence, lane, pass_failures = again
                    if not pass_failures:
                        break
            moves, ok, gap, routed = self.transit(current, sequence[0], q_home)
            transits.append(dict(to=wash.name, clearance_m=round(gap, 4), route=routed, ok=ok))
            if not ok:
                failures.append(dict(index=len(items), label=f'{wash.name}_transit', kind='clearance', action='move'))
            configs += moves[:-1]
            items += [None] * (len(moves) - 1)
            base = len(items)
            failures += [dict(f, index=f['index'] + base) for f in pass_failures]
            task.append((len(configs), len(configs) + len(sequence)))
            configs += list(sequence)
            items += list(wash.points)
            lanes += list(lane)
            current = sequence[-1]
        moves, ok, gap, routed = self.transit(current, q_home, None)
        transits.append(dict(to='home', clearance_m=round(gap, 4), route=routed, ok=ok))
        if not ok:
            failures.append(dict(index=len(items), label='home_transit', kind='clearance', action='move'))
        configs += moves
        items += [None] * len(moves)
        configs = np.array(configs)
        times = time_parametrize(self.chain, items, configs, spec, velocity_fraction)
        steps = np.vstack([np.abs(np.diff(configs[a - 1:b], axis=0)) for a, b in task])
        gaps = self._clearance(configs)
        spray = np.r_[False, [bool(item is not None and item.spray) for item in items]]
        labels = ['home'] + [item.label if item is not None else 'joint_move' for item in items]
        report = dict(solver='lula', points=len(items), failures=failures[:50], failure_count=len(failures),
                      failure_kinds=failure_kinds(failures), transits=transits,
                      min_clearance_m=round(float(gaps.min()), 4) if self.capsules else None,
                      max_joint_step_deg=np.round(np.degrees(steps.max(axis=0)), 2).tolist(),
                      roll_lanes_deg=np.round(np.degrees(self.rolls[np.array(lanes, dtype=int)]), 1).tolist()[::25])
        trajectory = JointTrajectory(times, configs, spray, labels, report)
        if spline:
            lula_trajectory, stretched = self.arm.time_stamped(configs, times)
            if lula_trajectory is None:
                report['spline'] = 'failed; linear interpolation'
            else:
                report['spline'] = 'lula cubic'
                report['spline_stretch_s'] = round(float(stretched[-1] - times[-1]), 2)
                trajectory = LulaJointTrajectory(trajectory, lula_trajectory, stretched)
        times = trajectory.times
        report['duration_s'] = round(float(times[-1]), 2)
        report['spray_seconds'] = round(float(sum(b - a for a, b, s in zip(times[:-1], times[1:], spray[1:]) if s)), 2)
        return trajectory
