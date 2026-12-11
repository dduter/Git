"""PhysX PBD nozzle emission, independent of robot task/control code.

Call update(dt) AFTER each completed physics step (fetch/writeback), including
when emission is off. USD writeback must be enabled and Fabric disabled.
Based on the installed omni.physxdemos FluidBallEmitterDemo shared particle set.
"""
from __future__ import annotations

import math
import time
import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, Vt


def validate_config(cfg):
    workers = cfg.get('physics_worker_threads')
    if workers is not None and (type(workers) is not int or workers < 0):
        raise ValueError('physics_worker_threads must be a nonnegative integer or null')
    for key in ('physics_hz', 'render_hz', 'particle_spacing', 'fluid_density',
                'particle_lifetime', 'nozzle_radius', 'nozzle_length', 'basin_wall_thickness'):
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')
    for key in ('spray_velocity', 'emission_rate', 'viscosity', 'cohesion',
                'surface_tension', 'friction', 'damping'):
        if not math.isfinite(cfg[key]) or cfg[key] < 0:
            raise ValueError(f'{key} must be finite and nonnegative')
    contact = cfg.get('collision_contact_offset')
    if contact is not None and (not math.isfinite(contact) or contact <= cfg['particle_spacing']/1.2):
        raise ValueError('collision_contact_offset must be finite and greater than the particle rest offset')
    if not math.isfinite(cfg['spray_angle']) or not 0 <= cfg['spray_angle'] < 180:
        raise ValueError('spray_angle must be a full cone angle in [0, 180)')
    if not isinstance(cfg.get('robot_particle_collision'), bool):
        raise ValueError('robot_particle_collision must be true or false')
    for key in ('max_particles', 'solver_position_iterations', 'max_neighborhood',
                'isosurface_max_vertices', 'isosurface_max_triangles', 'isosurface_max_subgrids'):
        if isinstance(cfg[key], bool) or not isinstance(cfg[key], int) or cfg[key] <= 0:
            raise ValueError(f'{key} must be a positive integer')
    for key in ('mount_translation', 'mount_rotation_xyz_deg', 'local_spray_axis'):
        value = np.asarray(cfg[key], dtype=float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError(f'{key} must contain three finite numbers')
    if np.linalg.norm(cfg['local_spray_axis']) == 0:
        raise ValueError('local_spray_axis cannot be zero')
    bounds = np.asarray(cfg['world_bounds'], dtype=float)
    if bounds.shape != (2, 3) or not np.isfinite(bounds).all() or np.any(bounds[0] >= bounds[1]):
        raise ValueError('world_bounds must be ordered finite min/max coordinates')
    heights = np.asarray(cfg['drain_height_range'], dtype=float)
    if heights.shape != (2,) or not np.isfinite(heights).all() or heights[0] >= heights[1]:
        raise ValueError('drain_height_range must be ordered finite min/max')


class NozzleController:
    def __init__(self, stage, emitter_path, cfg, drain_bounds,
                 particles_path='/World/ParticleSystem/WaterParticles'):
        validate_config(cfg)
        self.stage, self.emitter_path, self.cfg = stage, emitter_path, dict(cfg)
        self.particles = UsdGeom.PointInstancer(stage.GetPrimAtPath(particles_path))
        if not self.particles or not stage.GetPrimAtPath(emitter_path):
            raise ValueError('EmitterOrigin and WaterParticles must exist')
        self.particle_set = PhysxSchema.PhysxParticleSetAPI(self.particles.GetPrim())
        self.isosurface = (PhysxSchema.PhysxParticleIsosurfaceAPI(
            stage.GetPrimAtPath('/World/ParticleSystem')) if cfg['isosurface'] else None)
        # With isosurface, PhysX writes raw positions to the particle prim;
        # simulationPoints is the separate buffer for particle-render smoothing.
        self._separate_simulation_points = cfg['smoothing'] and not cfg['isosurface']
        self._positions_attr = self.particles.GetPositionsAttr()
        self._velocities_attr = self.particles.GetVelocitiesAttr()
        self._sim_positions_attr = self.particle_set.GetSimulationPointsAttr()
        self._indices_attr = self.particles.GetProtoIndicesAttr()
        self._orientations_attr = self.particles.GetOrientationsAttr()
        self._scales_attr = self.particles.GetScalesAttr()
        capacity = cfg['max_particles']
        self._position_work = np.empty((capacity, 3), dtype=np.float32)
        self._velocity_work = np.empty_like(self._position_work)
        self._previous_work = np.empty_like(self._position_work)
        self._movement_work = np.empty_like(self._position_work)
        self._near_work = np.empty_like(self._position_work)
        self._far_work = np.empty_like(self._position_work)
        self._abs_work = np.empty_like(self._position_work)
        self._moving_work = np.empty((capacity, 3), dtype=bool)
        self._enter_work = np.empty(capacity, dtype=np.float32)
        self._leave_work = np.empty(capacity, dtype=np.float32)
        self._age_work = np.empty(capacity, dtype=float)
        self._age_compact = np.empty(capacity, dtype=float)
        self._zero_indices = np.zeros(capacity, dtype=np.int32)
        self._unit_scales = np.ones((capacity, 3), dtype=np.float32)
        self._unit_rotation = Gf.Quath(1)
        self._uniform_count = None
        self.drain_bounds = np.asarray(drain_bounds, dtype=float)
        self.world_bounds = np.asarray(cfg['world_bounds'], dtype=float)
        self.axis = np.asarray(cfg['local_spray_axis'], dtype=float)
        self.axis /= np.linalg.norm(self.axis)
        reference = np.eye(3)[np.argmin(np.abs(self.axis))]
        self.side = np.cross(self.axis, reference)
        self.side /= np.linalg.norm(self.side)
        self.up = np.cross(self.axis, self.side)
        self.profile_enabled = False
        self.timings = {}
        self.reset()

    def record_time(self, name, seconds):
        total, calls = self.timings.get(name, (0., 0))
        self.timings[name] = (total + seconds, calls + 1)

    def start_spray(self):
        self.spray_enabled = True

    def stop_spray(self):
        self.spray_enabled = False
        self._credit = 0.0

    def _set(self, key, value):
        candidate = dict(self.cfg, **{key: float(value)})
        validate_config(candidate)
        self.cfg = candidate

    def set_velocity(self, velocity):
        self._set('spray_velocity', velocity)

    def set_spray_angle(self, angle):
        self._set('spray_angle', angle)

    def set_emission_rate(self, rate):
        self._set('emission_rate', rate)

    def get_emitter_pose(self):
        # New cache each call: don't retain a stale transform across physics steps.
        matrix = UsdGeom.XformCache().GetLocalToWorldTransform(
            self.stage.GetPrimAtPath(self.emitter_path))
        rotation = matrix.ExtractRotation().GetQuat()
        position = np.array(matrix.ExtractTranslation(), dtype=float)
        orientation = np.array([rotation.GetReal(), *rotation.GetImaginary()], dtype=float)
        return position, orientation  # quaternion is scalar-first: w, x, y, z

    @property
    def active_count(self):
        return len(self._ages)

    def _read(self):
        # Smoothing modifies graphics positions; lifecycle must use simulation points.
        points = self._sim_positions_attr.Get() if self._separate_simulation_points else None
        if points is None:
            points = self._positions_attr.Get()
        positions = np.asarray(points, dtype=np.float32).reshape(-1, 3)
        velocities = np.asarray(self._velocities_attr.Get(), dtype=np.float32).reshape(-1, 3)
        if len(positions) != len(self._ages) or len(velocities) != len(positions):
            raise RuntimeError('Particle arrays changed outside NozzleController; call reset after World.reset')
        return positions, velocities

    def _write(self, positions, velocities):
        count = len(positions)
        points_value = Vt.Vec3fArray.FromNumpy(positions)
        velocities_value = Vt.Vec3fArray.FromNumpy(velocities)
        count_changed = count != self._uniform_count
        # Anisotropy owns changing orientations/scales. Reinitialize these as in
        # the reference emitter when editing a particle set with that option.
        update_transforms = count_changed or self.cfg['anisotropy']
        if count_changed:
            indices_value = Vt.IntArray.FromNumpy(self._zero_indices[:count])
        if update_transforms:
            orientations_value = Vt.QuathArray([self._unit_rotation] * count)
            scales_value = Vt.Vec3fArray.FromNumpy(self._unit_scales[:count])
        iso_attr = self.isosurface.GetIsosurfaceEnabledAttr() if self.isosurface else None
        change_iso = iso_attr is not None and iso_attr.Get() != bool(count)
        # All prims/attributes already exist. Batch value edits so PhysX/Hydra
        # see consistent array lengths and one change notification per batch.
        with Sdf.ChangeBlock():
            if change_iso and not count:
                iso_attr.Set(False)
            if self._separate_simulation_points:
                self._sim_positions_attr.Set(points_value)
            self._positions_attr.Set(points_value)
            self._velocities_attr.Set(velocities_value)
            if count_changed:
                self._indices_attr.Set(indices_value)
            if update_transforms:
                self._orientations_attr.Set(orientations_value)
                self._scales_attr.Set(scales_value)
            if change_iso and count:
                iso_attr.Set(True)
        self._uniform_count = count
        np.copyto(self._previous_work[:count], positions)
        self._previous_positions = self._previous_work[:count]

    def update(self, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError('dt must be finite and nonnegative')
        if dt == 0:
            return
        stamp = time.perf_counter() if self.profile_enabled else 0.
        positions, velocities = self._read()
        if self.profile_enabled:
            now = time.perf_counter()
            self.record_time('read_usd', now - stamp)
            stamp = now
        self._ages += dt
        # Swept AABB query catches particles that cross the entire sink volume
        # between two fetches, including a fast particle landing on the bottom.
        previous = self._previous_positions
        size = len(positions)
        # Reject segments whose bounding box cannot touch the sink. Most live
        # particles are above the grate or on the surrounding floor; only the
        # small crossing subset needs the full slab intersection calculation.
        near_all, far_all = self._near_work[:size], self._far_work[:size]
        np.maximum(positions, previous, out=near_all)
        np.minimum(positions, previous, out=far_all)
        candidates = np.flatnonzero(np.all((near_all >= self.drain_bounds[0]) &
                                           (far_all <= self.drain_bounds[1]), axis=1))
        crossings = len(candidates)
        movement, moving = self._movement_work[:crossings], self._moving_work[:crossings]
        absolute = self._abs_work[:crossings]
        np.take(positions, candidates, axis=0, out=movement)
        np.take(previous, candidates, axis=0, out=absolute)
        np.subtract(movement, absolute, out=movement)
        np.absolute(movement, out=absolute)
        np.greater(absolute, 1e-12, out=moving)
        near, far = self._near_work[:crossings], self._far_work[:crossings]
        near.fill(-np.inf)
        far.fill(np.inf)
        previous_candidates = previous[candidates]
        np.divide(self.drain_bounds[0] - previous_candidates, movement, out=near, where=moving)
        np.divide(self.drain_bounds[1] - previous_candidates, movement, out=far, where=moving)
        np.minimum(near, far, out=absolute)
        np.maximum(near, far, out=far)
        enter, leave = self._enter_work[:crossings], self._leave_work[:crossings]
        np.max(absolute, axis=1, out=enter)
        np.maximum(enter, 0., out=enter)
        np.min(far, axis=1, out=leave)
        np.minimum(leave, 1., out=leave)
        valid_axes = np.all(moving | ((previous_candidates >= self.drain_bounds[0]) &
                                     (previous_candidates <= self.drain_bounds[1])), axis=1)
        in_drain = np.zeros(size, dtype=bool)
        in_drain[candidates] = valid_axes & (enter <= leave)
        expired = self._ages >= self.cfg['particle_lifetime']
        outside = ~np.all((positions >= self.world_bounds[0]) & (positions <= self.world_bounds[1]), axis=1)
        invalid = ~np.isfinite(positions).all(axis=1) | ~np.isfinite(velocities).all(axis=1)
        if invalid.any():
            raise RuntimeError('PhysX returned nonfinite particle state')
        keep = ~(in_drain | expired | outside)
        escaped = outside & ~in_drain & ~expired
        self.stats['drained'] += int(in_drain.sum())
        self.stats['expired'] += int((expired & ~in_drain).sum())
        self.stats['escaped'] += int(escaped.sum())
        if escaped.any():
            self._count_escape_faces(positions[escaped])
        kept = int(keep.sum())
        removed = kept != size
        if removed:
            np.compress(keep, positions, axis=0, out=self._position_work[:kept])
            np.compress(keep, velocities, axis=0, out=self._velocity_work[:kept])
            np.compress(keep, self._ages, out=self._age_compact[:kept])
            np.copyto(self._age_work[:kept], self._age_compact[:kept])
        else:
            np.copyto(self._position_work[:kept], positions)
            np.copyto(self._velocity_work[:kept], velocities)
            np.copyto(self._age_work[:kept], self._ages)
        positions, velocities = self._position_work[:kept], self._velocity_work[:kept]
        self._ages = self._age_work[:kept]
        if self.profile_enabled:
            now = time.perf_counter()
            self.record_time('lifecycle', now - stamp)
            stamp = now
        count = 0
        if self.spray_enabled:
            self._credit += self.cfg['emission_rate'] * dt
            requested = math.floor(self._credit + 1e-9)
            self._credit -= requested
            count = min(requested, self.cfg['max_particles'] - len(positions))
            self.stats['capacity_dropped'] += requested - count
        if count:
            matrix = UsdGeom.XformCache().GetLocalToWorldTransform(self.stage.GetPrimAtPath(self.emitter_path))
            # Uniform solid-angle cone, with full angle configured in degrees.
            cos_theta = self._rng.uniform(math.cos(math.radians(self.cfg['spray_angle'] / 2)), 1, count)
            sin_theta = np.sqrt(1 - cos_theta ** 2)
            phi = self._rng.uniform(0, 2 * math.pi, count)
            directions = (cos_theta[:, None] * self.axis + sin_theta[:, None] *
                          (np.cos(phi)[:, None] * self.side + np.sin(phi)[:, None] * self.up))
            # Even disk distribution prevents near-coincident births, which can
            # create large PBD separation impulses with pure random sampling.
            indices = np.arange(count) + .5
            radius = self.cfg['nozzle_radius'] * np.sqrt(indices / count)
            azimuth = indices * (math.pi * (3 - math.sqrt(5))) + self._rng.uniform(0, 2 * math.pi)
            local_positions = radius[:, None] * (np.cos(azimuth)[:, None] * self.side +
                                                np.sin(azimuth)[:, None] * self.up)
            # Gf matrices use row vectors. One NumPy multiplication replaces
            # per-particle Python calls into Boost.Python/Gf.
            transform = np.asarray(matrix, dtype=float)
            new_positions = self._position_work[kept:kept+count]
            new_velocities = self._velocity_work[kept:kept+count]
            np.matmul(local_positions, transform[:3, :3], out=new_positions)
            new_positions += transform[3, :3]
            np.matmul(directions, transform[:3, :3], out=new_velocities)
            new_velocities /= np.linalg.norm(new_velocities, axis=1)[:, None]
            new_velocities *= self.cfg['spray_velocity']
            # Each physics step emits at the outlet plane. No ballistic teleport
            # ahead of the nozzle: every collision is integrated by PhysX.
            positions = self._position_work[:kept+count]
            velocities = self._velocity_work[:kept+count]
            self._age_work[kept:kept+count] = 0.
            self._ages = self._age_work[:kept+count]
            self.stats['emitted'] += count
        if self.profile_enabled:
            now = time.perf_counter()
            self.record_time('emission', now - stamp)
            stamp = now
        if count or removed:
            self._write(positions, velocities)
        else:
            np.copyto(self._previous_work[:kept], positions)
            self._previous_positions = self._previous_work[:kept]
        self.stats['peak_active'] = max(self.stats['peak_active'], len(positions))
        if self.profile_enabled:
            self.record_time('write_usd', time.perf_counter() - stamp)

    ESCAPE_FACES = ('x_min', 'x_max', 'y_min', 'y_max', 'z_min_inside_xy', 'z_max_inside_xy')
    ESCAPE_SAMPLE_LIMIT = 256

    def _count_escape_faces(self, points):
        """Attribute each escape to the first world-bound face it is beyond.

        A sideways face wins over a vertical one, so water that runs off the
        floor edge counts as x/y. z_min_inside_xy is a particle that fell below
        the floor while still inside its footprint, i.e. went through a collider.
        """
        low, high = self.world_bounds
        conditions = [points[:, 0] < low[0], points[:, 0] > high[0],
                      points[:, 1] < low[1], points[:, 1] > high[1],
                      points[:, 2] < low[2]]
        face = np.select(conditions, range(len(conditions)), default=len(conditions))
        counts = np.bincount(face, minlength=len(self.ESCAPE_FACES))
        for name, count in zip(self.ESCAPE_FACES, counts):
            self.stats['escape_faces'][name] += int(count)
        through = points[face == 4]
        room = self.ESCAPE_SAMPLE_LIMIT - len(self.stats['through_floor_xy'])
        if len(through) and room > 0:
            self.stats['through_floor_xy'].extend(np.round(through[:room, :2], 3).tolist())

    def get_spray_direction(self):
        matrix = UsdGeom.XformCache().GetLocalToWorldTransform(
            self.stage.GetPrimAtPath(self.emitter_path))
        direction = np.asarray(matrix.TransformDir(Gf.Vec3d(*self.axis)), dtype=float)
        return direction / np.linalg.norm(direction)

    def reset(self):
        self._rng = np.random.default_rng(self.cfg['random_seed'])
        self._credit = 0.0
        self._ages = np.empty(0)
        self.spray_enabled = bool(self.cfg['spray_enabled'])
        self.stats = dict(emitted=0, drained=0, expired=0, escaped=0, capacity_dropped=0, peak_active=0,
                          escape_faces=dict.fromkeys(self.ESCAPE_FACES, 0), through_floor_xy=[])
        self._write(np.empty((0, 3), dtype=np.float32), np.empty((0, 3), dtype=np.float32))
