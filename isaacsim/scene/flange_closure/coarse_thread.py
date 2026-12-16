"""A coarse thread for the flange-bolted 320 L overpack: fewer, thicker threads so the closure can run at 120 Hz.

The assets carry the NVIDIA Factory M16 thread (pitch 2 mm; 22,395-point bolt mesh, 13,089-point flange thread).
`apply()` replaces the points of those SDF collision meshes, on the opened stage only, with a trapezoidal thread
of pitch 4 mm: the same major diameter and thread depth, so the pilot point, the lid hole and the convex shank
still fit, but half the turns (4.25 instead of 8.5 from loose to seated) and 3,170 / 1,760 points.
Nothing on disk changes and the drawn bolt keeps its fine thread (it is hidden in the hole).

    from flange_closure import coarse_thread
    pitch = coarse_thread.apply(stage, bolt_bodies, '/World/Overpack/body/threads')['pitch']    # metres

The mesh functions need numpy only; `apply()` needs pxr.

Frames are those of the Factory assets (metres): the bolt thread is at z = 10..35 mm below the head top, the flange
thread ring at z = 10..23 mm of the nut frame, and z = 10 mm is the mouth the bolt enters. Both are right-handed.

Measured with Isaac Sim 5.1 (doosan_p3020/sim/flange_bolt_check.py, P3020 driving eight bolts, then loosening):
at 120 Hz and 32 solver iterations the coarse thread ran 103 physics steps a second against 89 with the Factory
thread; both passed. See that script for the numbers with fewer iterations.
"""
from __future__ import annotations

import math

import numpy as np

MM = 0.001
PITCH_MM = 4.0
DEPTH_MM = 1.1                  # the Factory thread is about this deep, so the female minor radius stays above the pilot (6.3)
CREST_MM = 7.84                 # male major radius = THREAD_R of build_flange_bolt_overpack.py
CLEAR_RADIAL_MM = 0.08
CLEAR_AXIAL_MM = 0.10           # per flank
RING_OUTER_MM = 12.0            # the lid rests on the top face of this ring, as it did on the Factory nut (apothem 12)
MALE_Z_MM = (10.5, 35.0)
FEMALE_Z_MM = (10.0, 23.0)
THREAD_MESH = 'collisions'      # the bolt's SDF mesh (see collision_groups.py)


def profile(s, pitch, root, crest, thin=0.0, flank_deg=30.0):
    """Radius of the male tooth at helical coordinate s: crest flat, flanks of flank_deg half angle, root flat."""
    depth = crest - root
    w = depth * math.tan(math.radians(flank_deg))
    flat = (pitch - 2 * w) / 2 - 2 * thin                   # crest flat of the male tooth, thinned for axial clearance
    if flat <= 0:
        raise ValueError('pitch too small for this thread depth')
    d = np.abs((s + pitch / 2) % pitch - pitch / 2)         # distance from the middle of the crest
    return crest - depth * np.clip((d - flat / 2) / w, 0.0, 1.0)


def _grid(radius, zs, n_theta, inward):
    theta = np.linspace(0, 2 * math.pi, n_theta, endpoint=False)
    t, z = np.meshgrid(theta, zs, indexing='ij')            # (n_theta, n_z)
    r = radius(t, z)
    pts = np.stack([r * np.cos(t), r * np.sin(t), z], -1).reshape(-1, 3)
    nz = len(zs)

    def idx(i, j):
        return (i % n_theta) * nz + j
    tris = []
    for i in range(n_theta):
        for j in range(nz - 1):
            a, b, c, d = idx(i, j), idx(i + 1, j), idx(i + 1, j + 1), idx(i, j + 1)
            tris += [(a, c, b), (a, d, c)] if inward else [(a, b, c), (a, c, d)]
    return pts, tris, idx


def male(pitch, root, crest, z0, z1, thin, n_theta=32, dz=0.25 * MM, lead_in=1.5 * MM):
    """The threaded shank as a closed mesh (points, triangles). The tip (z1) runs out to the root radius."""
    zs = np.linspace(z0, z1, int(round((z1 - z0) / dz)) + 1)

    def radius(t, z):
        r = profile(z - pitch * t / (2 * math.pi), pitch, root, crest, thin)
        return root + (r - root) * np.clip((z1 - z) / lead_in, 0.0, 1.0)
    pts, tris, idx = _grid(radius, zs, n_theta, inward=False)
    lo, hi = len(pts), len(pts) + 1
    pts = np.vstack([pts, [[0, 0, z0], [0, 0, z1]]])
    last = len(zs) - 1
    for i in range(n_theta):
        tris += [(lo, idx(i + 1, 0), idx(i, 0)), (hi, idx(i, last), idx(i + 1, last))]
    return pts, np.array(tris)


def female(pitch, root, crest, z0, z1, clear_r, r_out, n_theta=32, dz=0.25 * MM, lead_in=1.5 * MM):
    """A ring with the thread cut into its bore: the male tooth (not thinned) grown by clear_r. The mouth (z0)
    opens to the full bore over lead_in."""
    zs = np.linspace(z0, z1, int(round((z1 - z0) / dz)) + 1)
    groove = crest + clear_r

    def radius(t, z):
        r = profile(z - pitch * t / (2 * math.pi), pitch, root, crest) + clear_r
        return groove - (groove - r) * np.clip((z - z0) / lead_in, 0.0, 1.0)
    pts, tris, idx = _grid(radius, zs, n_theta, inward=True)
    theta = np.linspace(0, 2 * math.pi, n_theta, endpoint=False)
    base = len(pts)
    outer = np.array([[r_out * math.cos(t), r_out * math.sin(t), z] for t in theta for z in (z0, z1)])
    pts = np.vstack([pts, outer])

    def o(i, k):
        return base + (i % n_theta) * 2 + k
    last = len(zs) - 1
    for i in range(n_theta):
        tris += [(o(i, 0), o(i + 1, 0), o(i + 1, 1)), (o(i, 0), o(i + 1, 1), o(i, 1))]                 # outer wall
        tris += [(idx(i, 0), idx(i + 1, 0), o(i + 1, 0)), (idx(i, 0), o(i + 1, 0), o(i, 0))]           # z0 face
        tris += [(idx(i, last), o(i + 1, 1), idx(i + 1, last)), (idx(i, last), o(i, 1), o(i + 1, 1))]  # z1 face
    return pts, np.array(tris)


def is_closed(pts, tris):
    """(closed and consistently oriented, enclosed volume in m^3). The volume is positive for outward normals."""
    edges = {}
    for a, b, c in tris:
        for e in ((a, b), (b, c), (c, a)):
            edges[e] = edges.get(e, 0) + 1
    closed = all(n == 1 and edges.get((b, a)) == 1 for (a, b), n in edges.items())
    p = pts[tris]
    return closed, float(np.einsum('ij,ij->i', p[:, 0], np.cross(p[:, 1], p[:, 2])).sum() / 6)


def build(pitch_mm=PITCH_MM, depth_mm=DEPTH_MM, crest_mm=CREST_MM, clear_r_mm=CLEAR_RADIAL_MM,
          clear_a_mm=CLEAR_AXIAL_MM, n_theta=32, dz_mm=0.25, r_out_mm=RING_OUTER_MM):
    """((bolt points, triangles), (flange ring points, triangles)) in the Factory bolt and nut frames, metres."""
    crest, root = crest_mm * MM, (crest_mm - depth_mm) * MM
    m = male(pitch_mm * MM, root, crest, MALE_Z_MM[0] * MM, MALE_Z_MM[1] * MM, clear_a_mm * MM, n_theta, dz_mm * MM)
    f = female(pitch_mm * MM, root, crest, FEMALE_Z_MM[0] * MM, FEMALE_Z_MM[1] * MM, clear_r_mm * MM, r_out_mm * MM,
               n_theta, dz_mm * MM)
    return m, f


def apply(stage, bolt_bodies, threads, **kw):
    """Give every bolt and every flange thread under `threads` the coarse thread, as opinions on this stage.

    bolt_bodies: rigid body prim path of every bolt (.../factory_bolt_loose)
    threads:     prim that holds the flange thread colliders (<body>/threads)
    Call it before the simulation starts (the SDF is cooked from these points). Returns the numbers a controller
    needs: pitch (m), turns from loose to seated, point counts.
    """
    from pxr import Gf, Usd, UsdGeom, Vt

    (mp, mt), (fp, ft) = build(**kw)

    def override(prim, pts, tris):
        mesh = UsdGeom.Mesh(prim)
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray([3] * len(tris)))
        mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray(tris.ravel().tolist()))
        mesh.GetNormalsAttr().Block()                       # the Factory normals and primvars belong to the old points
        for pv in UsdGeom.PrimvarsAPI(prim).GetPrimvars():
            pv.GetAttr().Block()
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.GetExtentAttr().Set(Vt.Vec3fArray([Gf.Vec3f(*pts.min(0).tolist()), Gf.Vec3f(*pts.max(0).tolist())]))

    bolts = [stage.GetPrimAtPath(f'{b}/{THREAD_MESH}') for b in map(str, bolt_bodies)]
    # all prims: under a class prim (the intake line keeps its overpack as one) everything is abstract
    rings = [p for p in Usd.PrimRange(stage.GetPrimAtPath(str(threads)), Usd.PrimAllPrimsPredicate) if p.IsA(UsdGeom.Mesh)]
    if not rings or not all(p and p.IsA(UsdGeom.Mesh) for p in bolts):
        raise ValueError('thread meshes not found: are the Factory assets cached (flange_closure/cache_assets.py)?')
    for prim in bolts:
        override(prim, mp, mt)
    for prim in rings:
        override(prim, fp, ft)
    pitch = kw.get('pitch_mm', PITCH_MM) * MM
    return dict(pitch=pitch, bolt_points=len(mp), flange_thread_points=len(fp), bolts=len(bolts), flange_threads=len(rings))
