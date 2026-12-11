"""Drum decontamination: atlas, law, coverage, manager, washing path, Lula glue.

python3 -m pytest -q isaacsim/scene/drum_decon/tests          (NumPy only)
Lula tests run when `import lula` works, e.g. with
PYTHONPATH=~/isaacsim/exts/isaacsim.robot_motion.lula/pip_prebundle ~/isaacsim/python.sh -m unittest discover \
    -s isaacsim/scene/drum_decon/tests
"""
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[2]                 # isaacsim/scene
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from drum_decon.contamination_emission import EmissionParams, SurfaceEmitter  # noqa: E402
from drum_decon.contamination_manager import ContaminationManager, MeshData  # noqa: E402
from drum_decon.contamination_model import (Classifier, DeconParams, SurfaceMap, decontaminate,  # noqa: E402
                                         decontamination_rate, f_angle, f_distance, generate_initial, intensity)
from drum_decon.spray_coverage import NumpyBackend, SprayState, to_local  # noqa: E402
from drum_decon.surface_atlas import bake, triangle_areas  # noqa: E402
from drum_decon import wash_trajectory as wt  # noqa: E402

try:
    import lula  # noqa: F401
    HAVE_LULA = True
except ImportError:
    HAVE_LULA = False


def cylinder_mesh(radius=.3, height=.9, segments=48, rings=12, cap_rings=6):
    """Open cylinder side (u around, v up) and a top cap (planar UV), triangles."""
    points, triangles, uv, subsets = [], [], [], {'side': [], 'top': []}

    def add(a, b, c, uva, uvb, uvc, subset):
        base = len(points)
        points.extend([a, b, c])
        subsets[subset].append(len(triangles))
        triangles.append([base, base + 1, base + 2])
        uv.append([uva, uvb, uvc])

    for i in range(segments):
        a0, a1 = 2 * math.pi * i / segments, 2 * math.pi * (i + 1) / segments
        for j in range(rings):
            z0, z1 = height * j / rings, height * (j + 1) / rings
            p00 = [radius * math.cos(a0), radius * math.sin(a0), z0]
            p10 = [radius * math.cos(a1), radius * math.sin(a1), z0]
            p01 = [radius * math.cos(a0), radius * math.sin(a0), z1]
            p11 = [radius * math.cos(a1), radius * math.sin(a1), z1]
            u0, u1, v0, v1 = i / segments, (i + 1) / segments, j / rings, (j + 1) / rings
            add(p00, p10, p11, [u0, v0], [u1, v0], [u1, v1], 'side')
            add(p00, p11, p01, [u0, v0], [u1, v1], [u0, v1], 'side')
        for j in range(cap_rings):
            r0, r1 = radius * j / cap_rings, radius * (j + 1) / cap_rings
            q00 = [r0 * math.cos(a0), r0 * math.sin(a0), height]
            q10 = [r1 * math.cos(a0), r1 * math.sin(a0), height]
            q11 = [r1 * math.cos(a1), r1 * math.sin(a1), height]
            q01 = [r0 * math.cos(a1), r0 * math.sin(a1), height]
            t = lambda p: [.5 + .5 * p[0] / radius, .5 + .5 * p[1] / radius]
            add(q00, q10, q11, t(q00), t(q10), t(q11), 'top')
            if j:
                add(q00, q11, q01, t(q00), t(q11), t(q01), 'top')
    points = np.array(points)
    triangles = np.array(triangles)
    return MeshData(points, triangles, np.array(uv), None, {k: np.array(v) for k, v in subsets.items()})


def fanuc_chain():
    """A 6-axis arm with a 3 m reach (FANUC M-900iB/280 joint frames), base at (-12, -10), a 60 degree nozzle."""
    def joint(name, lp0, lr0, axis, lo, hi, v):
        rotation = wt.quat_matrix(*lr0)
        return wt.ChainJoint(name, wt.transform(rotation, lp0), wt.transform(rotation), np.array(axis, float),
                             math.radians(lo), math.radians(hi), math.radians(v))
    joints = [joint('J1', (0, 0, .85), (1, 0, 0, 0), (0, 0, 1), -185, 185, 110),
              joint('J2', (.37, 0, 0), (1, 0, 0, 0), (0, 1, 0), -75, 76, 105),
              joint('J3', (0, 0, 1.05), (0, 1, 0, 0), (0, 1, 0), -66, 66, 100),
              joint('J4', (0, 0, .2), (0, 0, 0, 1), (1, 0, 0), -360, 360, 125),
              joint('J5', (1.25, 0, 0), (0, 1, 0, 0), (0, 1, 0), -125, 125, 125),
              joint('J6', (0, 0, 0), (0, 0, 0, 1), (1, 0, 0), -360, 360, 205)]
    base = wt.transform(wt.quat_matrix(.70710678, 0, 0, -.70710678), (-12, -10, 0))
    c, s = math.cos(math.radians(60)), math.sin(math.radians(60))
    tool = wt.transform(np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]), (.2, 0, 0)) @ wt.transform(None, (.21, 0, 0))
    return wt.SerialChain(base, joints, tool, (1, 0, 0))


class AtlasTest(unittest.TestCase):
    def setUp(self):
        self.mesh = cylinder_mesh()

    def test_area_is_conserved(self):
        for subset, wrap in (('side', (True, False)), ('top', (False, False))):
            atlas = bake(self.mesh.points, self.mesh.triangles, self.mesh.uv, None, self.mesh.subsets[subset],
                         (256, 256), wrap)
            area = triangle_areas(self.mesh.points, self.mesh.triangles[self.mesh.subsets[subset]]).sum()
            self.assertAlmostEqual(atlas.area.sum(), area, delta=1e-9 + 1e-6 * area)
            self.assertEqual(atlas.stats['overlap_texels'], 0)

    def test_overlap_is_detected(self):
        faces = self.mesh.subsets['side'][:2]
        uv = self.mesh.uv.copy()
        uv[faces[1]] = uv[faces[0]]          # second triangle drawn on top of the first
        atlas = bake(self.mesh.points, self.mesh.triangles, uv, None, faces, (256, 256))
        self.assertGreater(atlas.stats['overlap_texels'], 0)

    def test_image_round_trip(self):
        atlas = bake(self.mesh.points, self.mesh.triangles, self.mesh.uv, None, self.mesh.subsets['top'], (64, 64))
        values = np.random.default_rng(0).random(atlas.count)
        np.testing.assert_array_equal(atlas.from_image(atlas.to_image(values)), values.astype(np.float32))


class LawTest(unittest.TestCase):
    def test_classifier_bounds_are_upper_inclusive(self):
        classifier = Classifier()
        values = [0., .05, .0500001, .25, .2500001, .5, .75, .76, 1.]
        self.assertEqual(classifier.classify(values).tolist(), [0, 0, 1, 1, 2, 2, 3, 4, 4])
        self.assertEqual(classifier.name(.3), 'Moderate')
        with self.assertRaises(ValueError):
            Classifier((('A', .5), ('B', .9)))          # must end at 1.0
        custom = Classifier.from_config([{'name': 'ok', 'max': .1}, {'name': 'bad', 'max': 1.}])
        self.assertEqual(custom.clean_threshold, .1)

    def test_decontamination_law(self):
        np.testing.assert_allclose(decontaminate([1., .1, 0.], [.5, 1., 1.], .4, 1.), [.8, 0., 0.])
        np.testing.assert_allclose(decontaminate([.7], [1.], 0., 1.), [.7])

    def test_time_step_invariance(self):
        surface_a = SurfaceMap(_flat_atlas(4))
        surface_b = SurfaceMap(_flat_atlas(4))
        for surface in (surface_a, surface_b):
            surface.set_initial(np.array([1., .8, .5, .3]))
        index, values = np.arange(4), np.array([.2, .4, .1, .0])
        surface_a.apply(index, values, 1., 1.)
        for _ in range(10):
            surface_b.apply(index, values, .1, 1.)
        np.testing.assert_allclose(surface_a.c, surface_b.c, atol=1e-12)
        self.assertAlmostEqual(surface_a.amount(), surface_b.amount(), places=12)

    def test_rate_is_area_weighted_and_undefined_without_contamination(self):
        self.assertIsNone(decontamination_rate(0., 0.))
        surface = SurfaceMap(_flat_atlas(2, areas=[3., 1.]))
        surface.set_initial([1., 1.])
        surface.apply(np.array([1]), np.array([1.]), 1., 1.)          # clean the small texel
        self.assertAlmostEqual(decontamination_rate(surface.amount(True), surface.amount()), 25.)
        self.assertAlmostEqual(surface.amount(), float((surface.c * surface.area).sum()))

    def test_intensity_factors(self):
        params = DeconParams()
        np.testing.assert_allclose(f_distance([.2, .35, .7, 2.], params), [1., 1., .25, 0.])
        np.testing.assert_allclose(f_angle([1., .5, .1], params), [1., .5, 0.])
        spray = SprayState(np.zeros(3), np.array([1., 0, 0]), 15., 10., True, .012)
        centre, edge = intensity(np.array([.35, .35]), np.array([1., 1.]), np.array([0., .99]), spray, params)
        self.assertAlmostEqual(centre, 1.)
        self.assertLess(edge, .1)
        off = SprayState(np.zeros(3), np.array([1., 0, 0]), 15., 10., False, .012)
        self.assertEqual(float(intensity(np.array([.3]), np.array([1.]), np.array([0.]), off, params)[0]), 0.)

    def test_random_initial_hits_requested_coverage(self):
        mesh = cylinder_mesh()
        atlas = bake(mesh.points, mesh.triangles, mesh.uv, None, mesh.subsets['side'], (128, 128), (True, False))
        values = generate_initial(atlas.position, atlas.area, dict(mode='random', seed=2, coverage=.4))
        covered = atlas.area[values > .05].sum() / atlas.area.sum()
        self.assertAlmostEqual(covered, .4, delta=.03)
        self.assertTrue(np.all((values >= 0) & (values <= 1)))


def _flat_atlas(count, areas=None):
    class Atlas:
        pass
    atlas = Atlas()
    atlas.count = count
    atlas.area = np.ones(count) if areas is None else np.asarray(areas, float)
    return atlas


class CoverageTest(unittest.TestCase):
    def test_occluder_blocks_texels_behind_it(self):
        mesh = cylinder_mesh(segments=24, rings=6, cap_rings=3)
        atlas = bake(mesh.points, mesh.triangles, mesh.uv, None, mesh.subsets['side'], (96, 96), (True, False))
        backend = NumpyBackend(mesh.points, mesh.triangles, atlas.position, atlas.normal)
        spray = SprayState(np.array([0., .9, .45]), np.array([0., -1., 0.]), 30., 10., True, .01)
        local = to_local(spray, np.eye(4), compensate_gravity=False)
        free = backend.query(local, DeconParams())
        self.assertGreater(len(free.index), 20)
        self.assertEqual(len(np.unique(free.index)), len(free.index))
        plate = np.array([[-.03, .6, .42], [.03, .6, .42], [.03, .6, .48], [-.03, .6, .48]])
        backend.set_occluders([(plate, np.array([[0, 1, 2], [0, 2, 3]]), np.eye(4))])
        blocked = backend.query(local, DeconParams())
        self.assertLess(len(blocked.index), len(free.index))
        self.assertTrue(set(blocked.index) <= set(free.index))
        # Every removed texel lies in the plate's shadow.
        removed = np.setdiff1d(free.index, blocked.index)
        ray = atlas.position[removed] - local.origin
        cross = local.origin + ray * ((.6 - local.origin[1]) / ray[:, 1])[:, None]
        self.assertTrue(np.all(np.abs(cross[:, 0]) <= .031) and np.all(np.abs(cross[:, 2] - .45) <= .031))

    def test_back_faces_are_not_washed(self):
        mesh = cylinder_mesh(segments=24, rings=6, cap_rings=3)
        atlas = bake(mesh.points, mesh.triangles, mesh.uv, None, mesh.subsets['side'], (96, 96), (True, False))
        backend = NumpyBackend(mesh.points, mesh.triangles, atlas.position, atlas.normal)
        spray = SprayState(np.array([0., .9, .45]), np.array([0., -1., 0.]), 60., 10., True, .01)
        hits = backend.query(to_local(spray, np.eye(4), compensate_gravity=False), DeconParams())
        self.assertTrue(np.all(atlas.position[hits.index][:, 1] > 0))


class ManagerTest(unittest.TestCase):
    def test_spraying_lowers_contamination_only_in_the_footprint(self):
        manager = ContaminationManager(backend='numpy')
        manager.register_mesh('drum', cylinder_mesh(segments=32, rings=8), ['side', 'top'],
                              {'side': (128, 128), 'top': (64, 64)}, {'side': (True, False)})
        manager.initialize_contamination({'mode': 'uniform', 'level': 1.})
        self.assertAlmostEqual(manager.get_decontamination_rate('drum'), 0.)
        spray = SprayState(np.array([0., .65, .45]), np.array([0., -1., 0.]), 15., 10., True, .012)
        counts = manager.update_spray_coverage(spray)
        self.assertGreater(counts['drum'], 0)
        for _ in range(20):
            manager.apply_decontamination(.1)
        rate = manager.get_decontamination_rate('drum')
        self.assertGreater(rate, 0.)
        side = manager.objects['drum'].maps['side']
        hit = manager.objects['drum'].hits.index
        untouched = np.setdiff1d(np.arange(side.atlas.count), hit)
        np.testing.assert_array_equal(side.c[untouched], 1.)
        classes = manager.get_contamination_class('drum')
        self.assertAlmostEqual(sum(classes.values()), sum(m.area.sum() for m in manager.objects['drum'].maps.values()))
        self.assertEqual(manager.get_contamination_class('drum', 'side').shape, (128, 128))
        manager.reset()
        self.assertAlmostEqual(manager.get_decontamination_rate('drum'), 0.)

    def test_spray_off_removes_nothing(self):
        manager = ContaminationManager(backend='numpy')
        manager.register_mesh('drum', cylinder_mesh(segments=16, rings=4), ['side'], (64, 64), (True, False))
        manager.initialize_contamination({'mode': 'uniform', 'level': .5})
        manager.update_spray_coverage(SprayState(np.array([0., .65, .45]), np.array([0., -1., 0.]),
                                                 15., 10., False, .012))
        self.assertEqual(manager.apply_decontamination(1.), 0.)

    def test_no_contamination_gives_no_rate(self):
        manager = ContaminationManager(backend='numpy')
        manager.register_mesh('drum', cylinder_mesh(segments=16, rings=4), ['side'], (64, 64), (True, False))
        manager.initialize_contamination({'mode': 'uniform', 'level': 0.})
        self.assertIsNone(manager.get_decontamination_rate('drum'))


class EmissionTest(unittest.TestCase):
    """The contamination maps as a radiation source."""
    MID = np.array([0., 0., .45])

    def manager(self, level=1., side=(128, 128), subsets=('side',)):
        manager = ContaminationManager(backend='numpy')
        manager.register_mesh('drum', cylinder_mesh(segments=32, rings=8), list(subsets),
                              {'side': side, 'top': (64, 64)}, {'side': (True, False)})
        manager.initialize_contamination({'mode': 'uniform', 'level': level})
        return manager

    def test_scale_states_the_exaggeration(self):
        self.assertAlmostEqual(EmissionParams(exaggeration=1.).usv_h_per_m2, 3.6)
        self.assertAlmostEqual(EmissionParams().usv_h_per_m2, 10.8)
        for bad in ({'exaggeration': 0}, {'block': 2.5}, {'min_distance': float('nan')}):
            with self.assertRaises(ValueError):
                EmissionParams(**bad)
        with self.assertRaises(ValueError):
            EmissionParams.from_config({'strength': 1})

    def test_far_field_is_the_facing_half_over_distance_squared(self):
        emitter = SurfaceEmitter(self.manager().objects['drum'])
        side_area = 2 * math.pi * .3 * .9
        self.assertAlmostEqual(emitter.amount, side_area, delta=.03 * side_area)
        dose = emitter.dose_rate([self.MID + [20., 0, 0], self.MID + [40., 0, 0]])
        expected = emitter.params.usv_h_per_m2 * .5 * emitter.amount / 20. ** 2
        self.assertAlmostEqual(dose[0], expected, delta=.03 * expected)
        self.assertAlmostEqual(dose[0] / dose[1], 4., delta=.05)

    def test_clean_surface_emits_nothing_and_dose_scales_with_contamination(self):
        point = [self.MID + [1., 0, 0]]
        self.assertEqual(SurfaceEmitter(self.manager(0.).objects['drum']).dose_rate(point)[0], 0.)
        full = SurfaceEmitter(self.manager(1.).objects['drum']).dose_rate(point)[0]
        half = SurfaceEmitter(self.manager(.5).objects['drum']).dose_rate(point)[0]
        self.assertGreater(full, 0.)
        self.assertAlmostEqual(half / full, .5)

    def test_the_drum_hides_its_far_side(self):
        manager = self.manager()
        manager.initialize_contamination({'mode': 'patches', 'patches': [
            {'center': [.3, 0., .45], 'radius': .15, 'level': 1.}]})
        emitter = SurfaceEmitter(manager.objects['drum'])
        front, back = emitter.dose_rate([self.MID + [1., 0, 0], self.MID + [-1., 0, 0]])
        self.assertGreater(front, 0.)
        self.assertEqual(back, 0.)

    def test_washing_lowers_the_dose_after_a_refresh(self):
        manager = self.manager(subsets=('side', 'top'))
        emitter = SurfaceEmitter(manager.objects['drum'])
        point = [[0., 1.2, .45]]
        before = emitter.dose_rate(point)[0]
        self.assertFalse(emitter.refresh())
        manager.update_spray_coverage(SprayState(np.array([0., .65, .45]), np.array([0., -1., 0.]),
                                                 15., 10., True, .012))
        for _ in range(20):
            manager.apply_decontamination(.1)
        self.assertEqual(emitter.dose_rate(point)[0], before)   # still the old snapshot
        self.assertTrue(emitter.refresh())
        after = emitter.dose_rate(point)[0]
        self.assertLess(after, before)
        manager.reset()
        self.assertTrue(emitter.refresh())
        self.assertAlmostEqual(emitter.dose_rate(point)[0], before)

    def test_blocks_agree_with_single_texels(self):
        # The facing test is per block, so a block must stay small against the circumference
        # (64 blocks around here; the drum scene has 128).
        manager = ContaminationManager(backend='numpy')
        manager.register_mesh('drum', cylinder_mesh(segments=96, rings=8), ['side'], (256, 256), (True, False))
        obj = manager.objects['drum']
        obj.maps['side'].set_initial(np.random.default_rng(0).random(obj.maps['side'].atlas.count))
        points = [self.MID + [.6, 0, 0], self.MID + [0., 1.5, .2], self.MID + [1.1, .3, 0]]
        fine = SurfaceEmitter(obj, EmissionParams(block=1)).dose_rate(points)
        coarse = SurfaceEmitter(obj, EmissionParams(block=4)).dose_rate(points)
        np.testing.assert_allclose(coarse, fine, rtol=.03)

    def test_field_moves_with_the_object(self):
        obj = self.manager().objects['drum']
        emitter = SurfaceEmitter(obj)
        here = emitter.dose_rate([self.MID + [1., 0, 0]])[0]
        moved = np.eye(4)
        moved[:3, 3] = [5., -2., 1.]
        obj.world_from_local = lambda: moved
        self.assertAlmostEqual(emitter.dose_rate([self.MID + [6., -2., 1.]])[0], here)


class WashPathTest(unittest.TestCase):
    def setUp(self):
        self.chain = fanuc_chain()
        self.spec = wt.DrumWashSpec(center=(-12., -12., .332), robot_xy=(-12., -10.))

    def test_zero_pose_matches_the_simulator(self):
        position, direction = self.chain.tool_pose(np.zeros(6))
        np.testing.assert_allclose(position, [-12., -11.925, 1.9181], atol=2e-3)
        np.testing.assert_allclose(direction, [0., -.5, -.866], atol=1e-3)
        np.testing.assert_allclose(self.chain.tool_reference_world(np.zeros(6)), [0., .866, -.5], atol=1e-3)

    def test_batched_kinematics_match(self):
        q = np.random.default_rng(1).uniform(-1, 1, (5, 6))
        links = self.chain.link_frames_batch(q)
        for k in range(5):
            single, _ = self.chain.frames(q[k])
            for a, b in zip(single, links):
                np.testing.assert_allclose(a, b[k], atol=1e-12)
        capsules = [wt.Capsule(3, (.1, 0, .2), 3, (.975, 0, .2), .19), wt.Capsule(6, (.2, 0, 0), 'tool', (0, 0, 0), .035)]
        cylinders = [wt.Cylinder(np.array([-12., -12.]), .32, .332, 1.216)]
        gaps = wt.clearance_batch(self.chain, q, capsules, cylinders, .33)[0]
        for k in range(5):
            self.assertAlmostEqual(gaps[k], wt.clearance(self.chain, q[k], capsules, cylinders, .33))

    def test_passes_keep_the_standoff(self):
        passes = wt.drum_wash_passes(self.spec)
        self.assertEqual([p.name for p in passes], ['top', 'rim', 'side'])
        for wash in passes:
            self.assertFalse(wash.points[0].spray)
            self.assertFalse(wash.points[-1].spray)
            washing = [p for p in wash.points if p.spray]
            self.assertTrue(washing)
            spacing = np.linalg.norm(np.diff([p.position for p in wash.points], axis=0), axis=1)
            self.assertLessEqual(spacing.max(), max(self.spec.max_point_spacing, self.spec.transit_step) + 1e-9)
            for point in washing[::25]:
                self.assertAlmostEqual(np.linalg.norm(point.direction), 1., places=9)
        centre = np.array(self.spec.center)
        by_name = {wash.name: wash for wash in passes}
        for point in [p for p in by_name['rim'].points if p.spray][::10]:
            aim = point.position + point.direction * self.spec.top_standoff
            self.assertAlmostEqual(aim[2], centre[2] + self.spec.height, places=9)
            self.assertAlmostEqual(np.linalg.norm(aim[:2] - centre[:2]), self.spec.rim_radius, places=9)
        for point in [p for p in by_name['side'].points if p.spray][::40]:
            aim = point.position + point.direction * self.spec.standoff
            self.assertAlmostEqual(np.linalg.norm(aim[:2] - centre[:2]), self.spec.radius, delta=1e-3)  # chords between path points

    def test_lid_tilt_pushes_along_the_raster(self):
        """The tilted lid spray keeps its aim points and stand-off, leans toward
        the side the sign picks, and the raster advances that way."""
        import dataclasses
        centre = np.array(self.spec.center)
        lid = centre[2] + self.spec.height
        straight = wt.top_pass(self.spec)
        np.testing.assert_allclose([p.direction for p in straight], [[0., 0., -1.]] * len(straight), atol=1e-12)
        aims = {}
        for tilt in (30., -30.):
            points = wt.top_pass(dataclasses.replace(self.spec, top_tilt_deg=tilt))
            self.assertEqual(len(points), len(straight))
            aim = np.array([p.position + p.direction * self.spec.top_standoff for p in points])
            np.testing.assert_allclose(aim[:, 2], lid, atol=1e-9)
            direction = np.array([p.direction for p in points])
            np.testing.assert_allclose(direction[:, 2], -math.cos(math.radians(30.)), atol=1e-9)
            # robot at +y of the drum: "left seen from the robot" is -x
            np.testing.assert_allclose(direction[:, 0], -math.copysign(.5, tilt), atol=1e-9)
            advance = aim[-1, 0] - aim[0, 0]
            self.assertGreater(advance * direction[0, 0], 0.)
            aims[tilt] = aim
        np.testing.assert_allclose(aims[30.], [p.position + p.direction * self.spec.top_standoff for p in straight],
                                   atol=1e-9)

    def test_time_parametrization(self):
        passes = wt.drum_wash_passes(self.spec)
        points = passes[0].points[:30]
        configs = np.zeros((31, 6))
        configs[:, 0] = np.linspace(0, .3, 31)
        times = wt.time_parametrize(self.chain, points, configs, self.spec, .5)
        self.assertTrue(np.all(np.diff(times) > 0))
        speed = np.abs(np.diff(configs[:, 0])) / np.diff(times)
        self.assertLessEqual(speed.max(), self.chain.max_velocity[0] * .5 + 1e-9)


class PedestalCellTest(unittest.TestCase):
    """Arm on a pedestal close to a drum that does not turn (the H2515 pedestal cell)."""

    def setUp(self):
        self.spec = wt.DrumWashSpec(center=(-12., -12., .332), robot_xy=(-12., -11.4), normal_arc_deg=60.,
                                    front_arc_deg=40., front_approach_deg=55., split_front=True)

    def test_front_swing_keeps_the_aim_and_stays_on_its_side(self):
        centre = np.array(self.spec.center)
        for height in (.1, .6):
            left, aim = wt.ring_point(self.spec, 0., height, side=1)
            right, aim_right = wt.ring_point(self.spec, 0., height, side=-1)
            np.testing.assert_allclose(aim, aim_right, atol=1e-12)
            np.testing.assert_allclose(left.position + left.direction * self.spec.standoff, aim, atol=1e-12)
            # Robot at +y of the drum: tangent at the front is -x. The two nozzles mirror each other in x.
            self.assertLess(left.position[0], centre[0] - .2)
            self.assertAlmostEqual(left.position[0] - centre[0], centre[0] - right.position[0], places=9)
            # A side keeps its swing a little past the front, so that the two arcs can overlap there.
            past, _ = wt.ring_point(self.spec, -5., height, side=1)
            self.assertLess(past.position[0], centre[0] - .15)
        plain = wt.DrumWashSpec(center=self.spec.center, robot_xy=self.spec.robot_xy, normal_arc_deg=60.)
        for angle in (40., 90., -150.):         # outside the front arc nothing changes
            a, b = wt.ring_point(self.spec, angle, .5)[0], wt.ring_point(plain, angle, .5)[0]
            np.testing.assert_allclose(a.position, b.position, atol=1e-12)
            np.testing.assert_allclose(a.direction, b.direction, atol=1e-12)

    def test_split_passes_start_in_front_on_either_side(self):
        arcs = {h: {1: (-5., 175.), -1: (-175., 5.)} for h in self.spec.ring_heights()}
        arcs[self.spec.ring_heights()[-1]] = {1: (-5., 170.), -1: None}       # one side cannot reach the last ring
        passes = {wash.name: wash for wash in wt.drum_wash_passes(self.spec, arcs)}
        self.assertEqual(list(passes), ['top', 'rim', 'side_left', 'side_right'])
        centre = np.array(self.spec.center)
        for name, sign in (('side_left', 1), ('side_right', -1)):
            washing = [p for p in passes[name].points if p.spray]
            first = washing[0].position + washing[0].direction * self.spec.standoff
            self.assertGreater(first[1], centre[1] + .28)                    # starts on the robot side
            self.assertLess(sign * (washing[0].position[0] - centre[0]), -.15)  # nozzle swung to its own side
            spacing = np.linalg.norm(np.diff([p.position for p in passes[name].points], axis=0), axis=1)
            self.assertLessEqual(spacing.max(), max(self.spec.max_point_spacing, self.spec.transit_step) + 1e-9)
        labels = {p.label for p in passes['side_right'].points}
        self.assertNotIn(f'ring{len(self.spec.ring_heights()) - 1}R', labels)
        self.assertIn(f'ring{len(self.spec.ring_heights()) - 1}L', {p.label for p in passes['side_left'].points})

    def test_pedestal_ignores_the_links_that_stand_on_it(self):
        chain = fanuc_chain()
        capsules = [wt.Capsule(1, (0, 0, 0), 1, (0, 0, .3), .2), wt.Capsule(6, (.2, 0, 0), 'tool', (0, 0, 0), .035)]
        q = np.zeros(6)
        foot = wt.capsule_points(chain, q[None], capsules)[0][0][0]            # world start of the first capsule
        column = wt.Cylinder(foot[:2], .3, foot[2] - .5, foot[2] + .5)
        self.assertLess(wt.clearance(chain, q, capsules, [column]), 0.)        # the base link is inside it
        spared = wt.Cylinder(column.center, column.radius, column.z0, column.z1, ignore=(0,))
        self.assertGreater(wt.clearance(chain, q, capsules, [spared]), 0.)


class CeilingCellTest(unittest.TestCase):
    """Arm hanging from the ceiling of a booth, straight above the drum (the H2515 ceiling cell)."""
    CFG = dict(drum=dict(position=[-12., -12., .332], clearance_radius=.32, height=.884),
               workspace=dict(robot_side=[1., 0.]),
               scene=dict(robot=dict(mount='ceiling', yaw_deg=0.),
                          booth=dict(wall_axis='y', half_span=1.45, mount_plate=dict(radius=.16, thickness=.02))))

    def test_base_hangs_upside_down(self):
        base = wt.cell_base(self.CFG, dict(distance=.2, base_z=2.3))
        np.testing.assert_allclose(base[:3, 3], [-11.8, -12., 2.3])
        np.testing.assert_allclose(base[:3, :3], np.diag([1., -1., -1.]), atol=1e-12)
        floor = dict(self.CFG, scene=dict(robot=dict()))
        np.testing.assert_allclose(wt.cell_base(floor, dict(distance=0., base_z=.75))[:3, :3], np.eye(3), atol=1e-12)

    def test_ceiling_and_walls_are_obstacles(self):
        chain = wt.SerialChain(wt.cell_base(self.CFG, dict(distance=0., base_z=2.3)), fanuc_chain().joints,
                               np.eye(4), [1., 0., 0.])
        obstacles = wt.cell_obstacles(self.CFG, chain.base)
        self.assertEqual([type(o).__name__ for o in obstacles], ['Cylinder', 'Plane', 'Plane', 'Plane'])

        def gap(p):           # a 5 cm ball at a world point
            ball = wt.Capsule(0, tuple(p), 0, tuple(p), .05)
            world = wt.SerialChain(np.eye(4), fanuc_chain().joints, np.eye(4), [1., 0., 0.])
            return wt.clearance(world, np.zeros(6), [ball], obstacles[1:])
        self.assertAlmostEqual(gap([-12., -12., 2.0]), 2.32 - 2.0 - .05, places=9)      # ceiling underside at 2.32
        self.assertAlmostEqual(gap([-12., -11., 1.0]), -12. + 1.45 - -11. - .05, places=9)   # +y wall at -10.55
        self.assertAlmostEqual(gap([-12., -13.2, 1.0]), -13.2 - (-12. - 1.45) - .05, places=9)  # -y wall at -13.45
        self.assertLess(gap([-12., -12., 2.4]), 0.)

    def test_planning_limits_only_narrow(self):
        chain = fanuc_chain()
        limited = wt.limit_joints(chain, {1: [15., 500.]})
        self.assertAlmostEqual(math.degrees(limited.lower[1]), 15.)
        self.assertAlmostEqual(limited.upper[1], chain.upper[1])
        np.testing.assert_allclose(limited.lower[[0, 2, 3, 4, 5]], chain.lower[[0, 2, 3, 4, 5]])
        self.assertIs(wt.limit_joints(chain, None), chain)

    def test_lid_circles(self):
        spec = wt.DrumWashSpec(center=(-12., -12., .332), robot_xy=(-12., -12.), top_pattern='circles',
                               top_radius=.19, top_line_spacing=.07, top_tilt_deg=-30., top_standoff=.35)
        points = wt.top_pass(spec)
        lid = np.array([-12., -12., .332 + spec.height])
        aims = np.array([p.position + p.direction * spec.top_standoff for p in points])
        np.testing.assert_allclose(aims[:, 2], lid[2], atol=1e-9)
        radii = np.linalg.norm(aims[:, :2] - lid[:2], axis=1)
        self.assertAlmostEqual(radii.min(), .05, places=6)
        self.assertAlmostEqual(radii.max(), .19, places=6)
        self.assertTrue(np.all(np.diff(radii) > -1e-9))                      # from the centre outward
        nozzle = np.linalg.norm(np.array([p.position for p in points])[:, :2] - lid[:2], axis=1)
        self.assertGreater(nozzle.min(), .35 * math.sin(math.radians(30.)) - 1e-9)   # never over the axis
        angles = np.unwrap(np.arctan2(aims[:, 1] - lid[1], aims[:, 0] - lid[0]))
        self.assertLessEqual(np.ptp(angles), 2 * math.pi + 1e-6)             # circles alternate: one turn in all
        spacing = np.linalg.norm(np.diff([p.position for p in points], axis=0), axis=1)
        self.assertLess(spacing.max(), .03)


class LulaGlueTest(unittest.TestCase):
    def test_seed_grid(self):
        from drum_decon.lula_robot import seed_grid
        seeds = seed_grid(6, {0: [-90, 90], '2': [30, 60, 90]})
        self.assertEqual(len(seeds), 6)
        np.testing.assert_allclose(np.degrees(seeds[0]), [-90, 0, 30, 0, 0, 0])
        np.testing.assert_allclose(np.degrees(seeds[-1]), [90, 0, 90, 0, 0, 0])

    def test_rpy_round_trip(self):
        from drum_decon.lula_robot import rotation_to_rpy
        rng = np.random.default_rng(3)
        for _ in range(20):
            axis = rng.normal(size=3)
            rotation = wt.axis_angle(axis, rng.uniform(-3, 3))
            roll, pitch, yaw = rotation_to_rpy(rotation)
            rebuilt = wt.axis_angle((0, 0, 1), yaw) @ wt.axis_angle((0, 1, 0), pitch) @ wt.axis_angle((1, 0, 0), roll)
            np.testing.assert_allclose(rebuilt, rotation, atol=1e-9)

    def test_roll_frames_are_rotations_about_the_spray(self):
        from drum_decon.lula_robot import roll_frames, smooth
        directions = np.array([[0., -1., 0.], [0., -.9, -.4], [0., 0., -1.]])
        frames = roll_frames(directions, np.radians([0., 90., 200.]), (0., 0., 1.))
        for k, d in enumerate(directions):
            for rotation in frames[k]:
                np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
                self.assertAlmostEqual(np.linalg.det(rotation), 1., places=12)
                np.testing.assert_allclose(rotation[:, 0], d / np.linalg.norm(d), atol=1e-12)
        np.testing.assert_allclose(smooth(np.full(30, 2.), 4.), 2.)

    def test_urdf_from_chain(self):
        from drum_decon.lula_robot import urdf_from_chain
        chain = fanuc_chain()
        names = [j.name for j in chain.joints]
        urdf = urdf_from_chain(chain, names, ['base_link'] + [f'{n}_link' for n in names], limit_margin=.01)
        root = ET.fromstring(urdf)
        self.assertEqual(len(root.findall('joint')), 7)
        limit = root.find("joint[@name='J2']/limit")
        self.assertAlmostEqual(float(limit.get('upper')), math.radians(76) - .01, places=6)

    @unittest.skipUnless(HAVE_LULA, 'lula not importable')
    def test_lula_matches_the_chain_and_solves_ik(self):
        from drum_decon.lula_robot import LulaArm
        chain = fanuc_chain()
        names = [j.name for j in chain.joints]
        arm = LulaArm(chain, names, ['base_link'] + [f'{n}_link' for n in names], limit_margin_deg=0.)
        rng = np.random.default_rng(4)
        for _ in range(20):
            q = rng.uniform(chain.lower, chain.upper) * .7
            position, direction = chain.tool_pose(q)
            lula_position, lula_direction, side = arm.spray_pose(q)
            np.testing.assert_allclose(lula_position, position, atol=1e-8)
            np.testing.assert_allclose(lula_direction, direction, atol=1e-8)
            np.testing.assert_allclose(side, chain.tool_reference_world(q), atol=1e-8)
            ok, solution, error, _ = arm.ik(*arm.fk(q), warm_start=q + .05)
            self.assertTrue(ok)
            np.testing.assert_allclose(chain.tool_pose(solution)[0], position, atol=2e-3)


if __name__ == '__main__':
    unittest.main()
