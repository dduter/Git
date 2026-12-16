"""Source center follows direct mesh edits as well as parent transforms."""
import unittest
import numpy as np
from pxr import Gf, Usd, UsdGeom
from runtime.radiation_sources import prim_position, source_center


class RadiationSourceTests(unittest.TestCase):
    def setUp(self):
        self.stage = Usd.Stage.CreateInMemory()
        self.root = UsdGeom.Xform.Define(self.stage, '/Drum')
        self.mesh = UsdGeom.Mesh.Define(self.stage, '/Drum/geom')
        self.path = '/Drum/geom'
        self.center = [0, 0, .442]

    def test_parent_and_mesh_moves_invalidate_previous_pose(self):
        np.testing.assert_allclose(source_center(self.stage, self.path, self.center), self.center)
        move = self.root.AddTranslateOp()
        move.Set(Gf.Vec3d(2, 3, 1))
        np.testing.assert_allclose(source_center(self.stage, self.path, self.center), [2, 3, 1.442])
        self.mesh.AddTranslateOp().Set(Gf.Vec3d(.5, 0, 0))
        np.testing.assert_allclose(source_center(self.stage, self.path, self.center), [2.5, 3, 1.442])
        move.Set(Gf.Vec3d(-1, 0, 0))
        np.testing.assert_allclose(source_center(self.stage, self.path, self.center), [-.5, 0, .442])

    def test_tilt_rotates_height_offset(self):
        self.root.AddRotateYOp().Set(90)
        np.testing.assert_allclose(source_center(self.stage, self.path, self.center), [.442, 0, 0], atol=1e-8)

    def test_missing_source_is_explicit(self):
        with self.assertRaises(ValueError):
            source_center(self.stage, '/Missing', self.center)

    def test_probe_position_follows_any_xformable(self):
        probe = UsdGeom.Xform.Define(self.stage, '/Drum/Probe')
        probe.AddTranslateOp().Set(Gf.Vec3d(1, 0, .5))
        self.root.AddRotateZOp().Set(90)
        np.testing.assert_allclose(prim_position(self.stage, '/Drum/Probe'), [0, 1, .5], atol=1e-8)
        np.testing.assert_allclose(prim_position(self.stage, '/Drum/Probe', [0, 0, .1]), [0, 1, .6], atol=1e-8)
        with self.assertRaises(ValueError):
            prim_position(self.stage, '/Missing')


if __name__ == '__main__':
    unittest.main()
