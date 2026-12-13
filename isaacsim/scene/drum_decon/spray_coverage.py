"""Spray coverage by texel gather: which texels does the nozzle reach right now?

For every baked texel (object-local position p, outward normal n) and the
nozzle (origin e, unit axis a, full cone angle, outlet radius r):

  v = p - e, d = |v|                       distance (F_distance)
  cos_inc = -n . v / d                     incidence (F_angle), back faces excluded
  w = v - 0.5 * g * (d / speed)^2          optional first-order gravity drop
  s = w . a > 0, rho = |w - s a|           axial / radial distance of the aim point
  rf = rho / (r + s tan(angle / 2)) < 1    inside the footprint (F_spray profile)
  visible: the segment e -> p hits no geometry closer than d - tolerance

Each texel is tested by exactly one ray per update, so overlapping rays
cannot double the removal. The intensity formula itself lives only in
contamination_model.intensity; the backends here return geometry only.

NumpyBackend works anywhere (tests, small meshes). WarpBackend (Isaac Sim
SimulationApp, omni.warp.core) runs the same test on the GPU with a BVH.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

GRAVITY = np.array([0., 0., -9.81])


@dataclass
class SprayState:
    position: np.ndarray          # world, m
    direction: np.ndarray         # world, unit
    full_angle_deg: float
    velocity: float               # m/s
    enabled: bool
    nozzle_radius: float = 0.

    def validated(self):
        position = np.asarray(self.position, dtype=float).reshape(3)
        direction = np.asarray(self.direction, dtype=float).reshape(3)
        norm = np.linalg.norm(direction)
        if not np.isfinite(position).all() or not np.isfinite(direction).all() or norm < 1e-9:
            raise ValueError('Spray pose must be finite with a nonzero direction')
        if not 0 <= self.full_angle_deg < 180 or self.velocity < 0 or self.nozzle_radius < 0:
            raise ValueError('Invalid spray angle, velocity or nozzle radius')
        return SprayState(position, direction / norm, float(self.full_angle_deg), float(self.velocity),
                          bool(self.enabled), float(self.nozzle_radius))


def spray_state_from_controller(controller):
    """Adapter for drum_decon.nozzle_controller.NozzleController (no changes to it)."""
    position, _ = controller.get_emitter_pose()
    return SprayState(position=position, direction=controller.get_spray_direction(),
                      full_angle_deg=float(controller.cfg['spray_angle']),
                      velocity=float(controller.cfg['spray_velocity']),
                      enabled=bool(controller.spray_enabled),
                      nozzle_radius=float(controller.cfg['nozzle_radius']))


@dataclass
class LocalSpray:
    origin: np.ndarray
    axis: np.ndarray
    gravity: np.ndarray
    velocity: float
    tan_half: float
    radius: float


def to_local(spray, world_from_local, gravity=GRAVITY, compensate_gravity=True):
    """Express the spray in object-local coordinates.

    world_from_local: 4x4 column-vector matrix (p_world = M @ [p_local, 1]).
    Rigid transforms only: distances must be the same in both frames.
    """
    m = np.asarray(world_from_local, dtype=float)
    rotation = m[:3, :3]
    scale = np.linalg.norm(rotation, axis=0)
    if np.any(np.abs(scale - 1.) > 1e-4):
        raise ValueError(f'Object transform must be rigid (unit scale), got scale {scale}')
    inverse = rotation.T
    origin = inverse @ (spray.position - m[:3, 3])
    axis = inverse @ spray.direction
    g = inverse @ np.asarray(gravity, dtype=float) if compensate_gravity else np.zeros(3)
    return LocalSpray(origin, axis / np.linalg.norm(axis), g, spray.velocity,
                      math.tan(math.radians(spray.full_angle_deg) / 2), spray.nozzle_radius)


@dataclass
class Hits:
    index: np.ndarray             # texel indices into the object's concatenated texel arrays
    distance: np.ndarray
    cos_incidence: np.ndarray
    radial_fraction: np.ndarray

    @staticmethod
    def empty():
        return Hits(np.empty(0, np.int64), np.empty(0), np.empty(0), np.empty(0))


def cone_candidates(positions, normals, local, d_max, cos_max_incidence):
    """Cone/facing/distance test (no visibility). NumPy reference implementation."""
    v = positions - local.origin
    d = np.linalg.norm(v, axis=1)
    safe = np.maximum(d, 1e-12)
    cos_inc = -np.einsum('ij,ij->i', normals, v) / safe
    aim = v
    if local.velocity > 0 and np.any(local.gravity):
        t = d / local.velocity
        aim = v - .5 * local.gravity[None, :] * (t * t)[:, None]
    s = aim @ local.axis
    rho = np.linalg.norm(aim - s[:, None] * local.axis[None, :], axis=1)
    footprint = local.radius + np.maximum(s, 0.) * local.tan_half
    rf = np.where(footprint > 0, rho / np.maximum(footprint, 1e-12), np.inf)
    keep = (d > 1e-6) & (d <= d_max) & (cos_inc > cos_max_incidence) & (s > 0) & (rf < 1.)
    index = np.flatnonzero(keep)
    return Hits(index, d[index], cos_inc[index], rf[index])


def segment_hits_triangles(origins, targets, triangles, tolerance, chunk=2048):
    """True where the segment origin -> target crosses a triangle before
    reaching (distance - tolerance). Moller-Trumbore, two-sided, vectorised."""
    origins = np.broadcast_to(np.asarray(origins, dtype=float), np.shape(targets))
    targets = np.asarray(targets, dtype=float)
    blocked = np.zeros(len(targets), dtype=bool)
    if not len(targets) or not len(triangles):
        return blocked
    tri = np.asarray(triangles, dtype=float)
    p0, e1, e2 = tri[:, 0], tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]
    for start in range(0, len(targets), chunk):
        o = origins[start:start + chunk]
        v = targets[start:start + chunk] - o
        length = np.linalg.norm(v, axis=1)
        direction = v / np.maximum(length, 1e-12)[:, None]
        pvec = np.cross(direction[:, None, :], e2[None, :, :])
        det = np.einsum('tj,rtj->rt', e1, pvec)
        ok = np.abs(det) > 1e-14
        inv = np.where(ok, 1. / np.where(ok, det, 1.), 0.)
        tvec = o[:, None, :] - p0[None, :, :]
        u = np.einsum('rtj,rtj->rt', tvec, pvec) * inv
        qvec = np.cross(tvec, e1[None, :, :])
        w = np.einsum('rj,rtj->rt', direction, qvec) * inv
        t = np.einsum('tj,rtj->rt', e2, qvec) * inv
        hit = ok & (u >= 0) & (w >= 0) & (u + w <= 1) & (t > 1e-9) & (t < (length - tolerance)[:, None])
        blocked[start:start + chunk] = hit.any(axis=1)
    return blocked


class NumpyBackend:
    """Brute-force visibility; fine for test meshes up to a few thousand triangles."""

    def __init__(self, points, triangles, positions, normals):
        self.points = np.asarray(points, dtype=float)
        self.triangles = np.asarray(triangles, dtype=np.int64)
        self.positions = np.asarray(positions, dtype=float)
        self.normals = np.asarray(normals, dtype=float)
        self.occluders = []

    def set_occluders(self, occluders):
        """occluders: list of (points, triangles, local_from_occluder 4x4)."""
        self.occluders = [(np.asarray(p, float), np.asarray(t, np.int64), np.asarray(m, float))
                          for p, t, m in occluders]

    def query(self, local, params):
        hits = cone_candidates(self.positions, self.normals, local, params.d_max, params.cos_max_incidence)
        if not len(hits.index):
            return hits
        targets = self.positions[hits.index]
        blocked = segment_hits_triangles(local.origin, targets, self.points[self.triangles],
                                         params.visibility_tolerance)
        for points, triangles, local_from_occluder in self.occluders:
            world_points = points @ local_from_occluder[:3, :3].T + local_from_occluder[:3, 3]
            blocked |= segment_hits_triangles(local.origin, targets, world_points[triangles],
                                              params.visibility_tolerance)
        keep = ~blocked
        return Hits(hits.index[keep], hits.distance[keep], hits.cos_incidence[keep], hits.radial_fraction[keep])


class WarpBackend:
    """GPU texel gather with a Warp BVH. Import only inside a running SimulationApp."""

    _kernel = None

    def __init__(self, points, triangles, positions, normals, device='cuda:0', capacity=1 << 17):
        import warp as wp
        wp.init()
        self.wp = wp
        self.device = device
        self.mesh = wp.Mesh(points=wp.array(np.asarray(points, np.float32), dtype=wp.vec3, device=device),
                            indices=wp.array(np.asarray(triangles, np.int32).reshape(-1), dtype=int, device=device))
        self.positions = wp.array(np.asarray(positions, np.float32), dtype=wp.vec3, device=device)
        self.normals = wp.array(np.asarray(normals, np.float32), dtype=wp.vec3, device=device)
        self.count = len(positions)
        self._allocate(capacity)
        self._occluder_meshes = []
        self.set_occluders([])
        if WarpBackend._kernel is None:
            WarpBackend._kernel = _build_kernel(wp)

    def _allocate(self, capacity):
        wp = self.wp
        self.capacity = int(capacity)
        self.out_index = wp.empty(self.capacity, dtype=int, device=self.device)
        self.out_d = wp.empty(self.capacity, dtype=float, device=self.device)
        self.out_cos = wp.empty(self.capacity, dtype=float, device=self.device)
        self.out_rf = wp.empty(self.capacity, dtype=float, device=self.device)
        self.counter = wp.zeros(1, dtype=int, device=self.device)

    def set_occluders(self, occluders):
        """occluders: list of (warp Mesh, local_from_occluder 4x4), as NumpyBackend."""
        wp = self.wp
        self._occluder_meshes = [mesh for mesh, _ in occluders]  # keep BVHs alive
        ids = np.array([mesh.id for mesh, _ in occluders], dtype=np.uint64)
        mats = np.array([np.linalg.inv(np.asarray(m, float)).astype(np.float32) for _, m in occluders],
                        dtype=np.float32).reshape(-1, 4, 4)
        self.occ_ids = wp.array(ids if len(ids) else np.zeros(1, np.uint64), dtype=wp.uint64, device=self.device)
        self.occ_mats = wp.array(mats if len(mats) else np.eye(4, dtype=np.float32)[None], dtype=wp.mat44,
                                 device=self.device)
        self.occ_count = len(ids)

    def query(self, local, params):
        wp = self.wp
        while True:
            self.counter.zero_()
            wp.launch(WarpBackend._kernel, dim=self.count, device=self.device, inputs=[
                self.mesh.id, self.positions, self.normals,
                wp.vec3(*map(float, local.origin)), wp.vec3(*map(float, local.axis)),
                wp.vec3(*map(float, local.gravity)), float(local.velocity), float(local.tan_half),
                float(local.radius), float(params.d_max), float(params.cos_max_incidence),
                float(params.visibility_tolerance), self.occ_ids, self.occ_mats, int(self.occ_count),
                self.capacity, self.counter, self.out_index, self.out_d, self.out_cos, self.out_rf])
            n = int(self.counter.numpy()[0])
            if n <= self.capacity:
                break
            self._allocate(1 << int(math.ceil(math.log2(n))))
        if n == 0:
            return Hits.empty()
        return Hits(self.out_index.numpy()[:n].astype(np.int64), self.out_d.numpy()[:n].astype(float),
                    self.out_cos.numpy()[:n].astype(float), self.out_rf.numpy()[:n].astype(float))


def _build_kernel(wp):
    @wp.kernel
    def gather(mesh: wp.uint64, positions: wp.array(dtype=wp.vec3), normals: wp.array(dtype=wp.vec3),
               origin: wp.vec3, axis: wp.vec3, gravity: wp.vec3, speed: float, tan_half: float,
               radius: float, d_max: float, cos_max: float, tolerance: float,
               occ_ids: wp.array(dtype=wp.uint64), occ_mats: wp.array(dtype=wp.mat44), occ_count: int,
               capacity: int, counter: wp.array(dtype=int), out_index: wp.array(dtype=int),
               out_d: wp.array(dtype=float), out_cos: wp.array(dtype=float), out_rf: wp.array(dtype=float)):
        i = wp.tid()
        p = positions[i]
        v = p - origin
        d = wp.length(v)
        if d <= 1.0e-6 or d > d_max:
            return
        cos_inc = -wp.dot(normals[i], v) / d
        if cos_inc <= cos_max:
            return
        aim = v
        if speed > 0.0:
            t = d / speed
            aim = v - 0.5 * gravity * (t * t)
        s = wp.dot(aim, axis)
        if s <= 0.0:
            return
        rho = wp.length(aim - s * axis)
        footprint = radius + s * tan_half
        if footprint <= 0.0:
            return
        rf = rho / footprint
        if rf >= 1.0:
            return
        direction = v / d
        limit = d - tolerance
        if limit > 0.0:
            query = wp.mesh_query_ray(mesh, origin, direction, limit)
            if query.result:
                return
            for k in range(occ_count):
                m = occ_mats[k]
                o2 = wp.transform_point(m, origin)
                d2 = wp.transform_vector(m, direction)
                q2 = wp.mesh_query_ray(occ_ids[k], o2, wp.normalize(d2), limit)
                if q2.result:
                    return
        slot = wp.atomic_add(counter, 0, 1)
        if slot < capacity:
            out_index[slot] = i
            out_d[slot] = d
            out_cos[slot] = cos_inc
            out_rf[slot] = rf

    return gather
