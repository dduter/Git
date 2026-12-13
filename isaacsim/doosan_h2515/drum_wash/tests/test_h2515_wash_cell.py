"""H2515 wash cells: the official URDF as a serial chain and the two cell configs.

python3 -m pytest -q isaacsim/doosan_h2515/drum_wash/tests          (NumPy + PyYAML)
"""
import math
from pathlib import Path
import sys
import unittest

import numpy as np
import yaml

ROBOT_DIR = Path(__file__).resolve().parents[2]                 # isaacsim/doosan_h2515
ISAACSIM_DIR = ROBOT_DIR.parent
if str(ISAACSIM_DIR / 'scene') not in sys.path:
    sys.path.insert(0, str(ISAACSIM_DIR / 'scene'))             # drum_decon.…

from drum_decon import wash_trajectory as wt  # noqa: E402

URDF = ROBOT_DIR / 'assets/doosan_robot2/dsr_description2/urdf/h2515.white.urdf'
CONFIGS = {name: ROBOT_DIR / 'drum_wash/config' / f'drum_decon_{name}.yaml' for name in ('ceiling', 'pedestal')}
JOINTS = [f'joint_{k}' for k in range(1, 7)]


class H2515ChainTest(unittest.TestCase):
    def test_urdf_chain(self):
        chain = wt.chain_from_urdf(URDF, JOINTS, wt.transform(None, [1., 2., .75]), np.eye(4), [0., 0., 1.])
        self.assertEqual(chain.dof, 6)
        position, direction = chain.tool_pose(np.zeros(6))
        # Straight up: 0.3443 + 0.7595 + 0.6195 + 0.121 above the base.
        np.testing.assert_allclose(position, [1., 2., .75 + 1.8443], atol=2e-2)
        np.testing.assert_allclose(direction, [0., 0., 1.], atol=1e-3)
        np.testing.assert_allclose(np.degrees(chain.upper), [360, 125, 160, 360, 360, 360], atol=.01)


class CellConfigTest(unittest.TestCase):
    def setUp(self):
        self.cfg = {name: yaml.safe_load(path.read_text()) for name, path in CONFIGS.items()}

    def test_paths_are_relative_and_exist(self):
        for name, cfg in self.cfg.items():
            for rel in (cfg['nozzle_config'], cfg['drum']['asset'], cfg['scene']['robot']['asset'],
                        cfg['workspace']['urdf']):
                self.assertFalse(Path(rel).is_absolute(), (name, rel))
                self.assertTrue((ISAACSIM_DIR / rel).is_file(), (name, rel))
            self.assertTrue(cfg['scene']['output'].startswith('scene/usd/'), name)

    def test_ceiling_cell(self):
        cfg = self.cfg['ceiling']
        base = wt.cell_base(cfg, cfg['workspace']['chosen'])
        drum = cfg['drum']['position']
        np.testing.assert_allclose(base[:3, 3], [drum[0], drum[1], 2.3], atol=1e-9)     # on the drum axis
        np.testing.assert_allclose(base[:3, :3], np.diag([1., -1., -1.]), atol=1e-12)   # upside down
        chain = wt.limit_joints(wt.chain_from_urdf(URDF, JOINTS, base, np.eye(4), [0., 0., 1.]),
                                cfg['robot'].get('planning_limits_deg'))
        self.assertAlmostEqual(math.degrees(chain.lower[1]), 15.)       # the shoulder never passes straight down
        position, _ = chain.tool_pose(np.zeros(6))
        self.assertAlmostEqual(position[2], 2.3 - 1.8443, delta=.02)    # hanging straight down
        obstacles = wt.cell_obstacles(cfg, chain.base)
        self.assertEqual([type(o).__name__ for o in obstacles], ['Cylinder', 'Plane', 'Plane', 'Plane'])
        self.assertEqual(cfg['nozzle_overrides']['spray_angle'], 30.)
        self.assertEqual(cfg['trajectory']['top_pattern'], 'circles')
        self.assertEqual(len(cfg['robot']['home_deg']), 6)

    def test_pedestal_cell(self):
        cfg = self.cfg['pedestal']
        base = wt.cell_base(cfg, cfg['workspace']['chosen'])
        drum = np.array(cfg['drum']['position'])
        np.testing.assert_allclose(base[:3, :3], np.eye(3), atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.norm(base[:2, 3] - drum[:2])), cfg['workspace']['chosen']['distance'])
        self.assertAlmostEqual(base[2, 3], cfg['workspace']['chosen']['base_z'])
        kinds = [type(o).__name__ for o in wt.cell_obstacles(cfg, base)]
        self.assertEqual(kinds, ['Cylinder', 'Cylinder'])                # the drum and the pedestal column
        self.assertTrue(cfg['trajectory']['split_front'])


if __name__ == '__main__':
    unittest.main()
