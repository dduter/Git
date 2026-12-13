"""CPU tests of the P3020 bolt runner description (numpy only; no Isaac Sim, no ROS)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest

ROBOT_DIR = Path(__file__).resolve().parents[2]                 # isaacsim/doosan_p3020
ISAACSIM_DIR = ROBOT_DIR.parent
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.insert(0, str(ISAACSIM_DIR))

from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020  # noqa: E402

CLOSURE = ISAACSIM_DIR / 'scene' / 'assets' / 'overpack_320l_flange' / 'flange_closure.json'
ROBOT_X = -1.05                                                 # robot base in front of the drum, as in the checks


def test_package_does_not_shadow_isaac_sim():
    assert not (ISAACSIM_DIR / '__init__.py').exists()
    assert not (ISAACSIM_DIR / 'scene' / '__init__.py').exists()


def test_urdf_has_the_tool_and_camera_frames():
    robot = ET.parse(str(p3020.URDF)).getroot()
    links = {link.get('name') for link in robot.findall('link')}
    joints = {j.get('name'): j for j in robot.findall('joint')}
    tool = p3020.tool_info()
    for name in ('link_6', 'bolt_runner_base', 'bolt_runner_quill', 'bolt_runner_socket', tool['tcp']['link'],
                 tool['camera']['link'], 'camera_link', 'camera_color_optical_frame', 'camera_depth_optical_frame'):
        assert name in links
    assert joints[tool['joints']['slide']].get('type') == 'prismatic'
    assert joints[tool['joints']['spindle']].get('type') == 'continuous'
    assert joints['joint_4'].get('type') == 'fixed'             # the P3020 has five axes
    for name in p3020.ARM:
        assert joints[name].get('type') == 'revolute'


def test_mesh_files_of_the_urdf_exist():
    packages = {'dsr_description2': ROBOT_DIR / 'assets' / 'doosan_robot2' / 'dsr_description2',
                'p3020_bolt_runner_description': p3020.DESCRIPTION}
    meshes = [m.get('filename') for m in ET.parse(str(p3020.URDF)).getroot().iter('mesh')]
    assert meshes
    for filename in meshes:
        assert filename.startswith('package://')
        package, _, rel = filename[len('package://'):].partition('/')
        assert (packages[package] / rel).is_file(), filename


def test_tcp_is_on_the_flange_axis():
    tool = p3020.tool_info()
    q = dict(joint_1=0.3, joint_2=0.4, joint_3=0.9, joint_5=1.1, joint_6=-0.7)
    flange = p3020.Kinematics(tip='link_6').fk(q)
    tcp = p3020.Kinematics().fk(q)
    assert np.allclose(np.linalg.inv(flange) @ tcp, np.block([[np.eye(3), np.array([tool['tcp']['xyz_m']]).T],
                                                             [np.zeros((1, 3)), np.ones((1, 1))]]), atol=1e-9)
    assert tool['tcp']['xyz_m'][2] == pytest.approx(tool['slide']['socket_mouth_z_extended'])


def test_tool_down_ik_reaches_every_bolt():
    closure = json.loads(CLOSURE.read_text())
    kin = p3020.Kinematics()
    for x, y in closure['bolt_xy']:
        for z in (closure['bolt']['loose_head_top_z'] + 0.030, closure['bolt']['seated_head_top_z'] - 0.014):
            target = np.array([x - ROBOT_X, y, z])
            q = kin.ik_down(target)
            pose = kin.fk(q)
            assert np.abs(pose[:3, 3] - target).max() < 1e-5
            assert pose[2, 2] < -0.999999                       # tool axis straight down


def test_tool_down_ik_rejects_a_point_out_of_reach():
    with pytest.raises(ValueError):
        p3020.Kinematics().ik_down(np.array([3.5, 0.0, 1.0]))


def test_camera_looks_along_the_spindle():
    tool = p3020.tool_info()
    q = dict(joint_1=-0.1, joint_2=0.6, joint_3=0.5, joint_5=2.0, joint_6=0.0)
    tcp = p3020.Kinematics().fk(q)
    eye = p3020.Kinematics(tip='camera_color_optical_frame').fk(q)
    assert np.allclose(eye[:3, 2], tcp[:3, 2], atol=1e-9)        # optical z = viewing direction = spindle axis
    seen = np.linalg.inv(eye) @ tcp[:, 3]
    assert np.allclose(seen[:3], tool['camera']['color_optical_to_tcp_m'], atol=1e-4)
    depth = p3020.Kinematics(tip='camera_depth_optical_frame').fk(q)
    link = p3020.Kinematics(tip='camera_link').fk(q)
    assert np.allclose(depth[:3, 3], link[:3, 3], atol=1e-9)     # realsense-ros: camera_link is the left imager
    assert np.linalg.norm(eye[:3, 3] - depth[:3, 3]) == pytest.approx(0.059, abs=1e-6)


def test_socket_fits_the_bolt_head():
    closure = json.loads(CLOSURE.read_text())
    tool = p3020.tool_info()
    assert 0.0 < tool['socket']['across_flats'] - closure['bolt']['across_flats'] < 0.001
    assert tool['socket']['pocket_depth'] < closure['bolt']['head_height']   # the socket never rubs the lid
    assert tool['slide']['stroke'] > closure['bolt']['travel']               # the spring follows the bolt down
    assert closure['bolt']['turns'] == pytest.approx(closure['bolt']['travel'] / closure['thread']['pitch'])
    radius = [math.hypot(x, y) for x, y in closure['bolt_xy']]
    assert len(radius) == closure['bolt_count'] == 8
    assert np.allclose(radius, closure['bolt_circle_radius'], atol=1e-6)
