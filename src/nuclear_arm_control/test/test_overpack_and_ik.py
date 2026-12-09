"""CPU-only unit tests for KUKA KR210 #2 DLS IK, zero-drop 320L overpack & lid planner, and safety guards."""

from pathlib import Path
import numpy as np
import pytest
import yaml

from nuclear_arm_control.dls_ik import (
    compute_dls_joint_step,
    compute_downward_target_rot,
    detect_local_approach_axis,
    orientation_error_rotvec,
    quat_wxyz_to_rotmat,
)
from nuclear_arm_control.overpack_planner import (
    OverpackCellGeometry,
    OverpackSequencePlanner,
    interpolate_cartesian_target,
)

REPO_ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def drum_specs():
    return yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))


def test_downward_rot_and_approach_axis_detection():
    # KUKA +X flange pointing along world +X
    rot_id = quat_wxyz_to_rotmat(np.array([1.0, 0.0, 0.0, 0.0]))
    axis_x = detect_local_approach_axis(np.array([1.0, 0.0, 1.0]), np.array([1.2, 0.0, 1.0]), rot_id)
    assert np.allclose(axis_x, [1.0, 0.0, 0.0])

    target_r = compute_downward_target_rot(axis_x)
    # Right-handed rotation matrix & local +X maps strictly to world -Z
    assert np.linalg.det(target_r) == pytest.approx(1.0, abs=1e-6)
    assert np.allclose(target_r @ axis_x, [0.0, 0.0, -1.0], atol=1e-6)
    assert np.linalg.norm(orientation_error_rotvec(target_r, target_r)) < 1e-9

    # tool0 +Z convention also maps cleanly to world -Z
    axis_z = np.array([0.0, 0.0, 1.0])
    target_rz = compute_downward_target_rot(axis_z)
    assert np.allclose(target_rz @ axis_z, [0.0, 0.0, -1.0], atol=1e-6)


def test_dls_joint_step_is_bounded():
    J = np.eye(6, dtype=np.float64)
    dq = compute_dls_joint_step(
        J,
        pos_err=np.array([1.0, -0.5, 0.2]),
        rot_err=np.array([0.1, 0.0, -0.1]),
        max_joint_step_rad=0.03,
    )
    assert dq.shape == (6,)
    assert np.max(np.abs(dq)) <= 0.03 + 1e-9


def test_overpack_zero_drop_sequence_speeds_and_workspace_reach(drum_specs):
    geom = OverpackCellGeometry()
    planner = OverpackSequencePlanner(drum_specs, geom)
    seq = planner.build_sequence()

    phases = {s.phase: s for s in seq}
    assert "SLOW_DESCENT_SEAT" in phases
    assert "SEAT_LID" in phases

    # Strict 0.05 m/s descent rule & 0.0 mm drop height check
    assert phases["SLOW_DESCENT_SEAT"].max_speed_mps == pytest.approx(0.05)
    assert phases["SEAT_LID"].max_speed_mps == pytest.approx(0.05)
    expected_seated_flange_z = (
        geom.pallet_height_m
        + geom.overpack_floor_thickness_m
        + drum_specs["containers"]["drum_200l"]["height_m"]
        + geom.clamp_stalk_length_m
    )
    assert phases["SLOW_DESCENT_SEAT"].target_flange_xyz[2] == pytest.approx(expected_seated_flange_z)

    # Verify clamp lock/release sequence for both 200L drum and 5kg lid
    clamp_cmds = [s.clamp_cmd for s in seq if s.clamp_cmd != "NONE"]
    assert clamp_cmds == ["LOCK_DRUM", "RELEASE_DRUM", "LOCK_LID", "RELEASE_LID"]

    # Every waypoint must lie comfortably inside KUKA KR210 reach envelope (R < 2.2m, Z < 2.65m)
    for step in seq:
        r_xy = float(np.hypot(step.target_flange_xyz[0], step.target_flange_xyz[1]))
        z = float(step.target_flange_xyz[2])
        assert 0.5 <= r_xy <= 2.2, f"{step.phase} horizontal reach out of envelope: {r_xy:.2f}m"
        assert 0.4 <= z <= 2.65, f"{step.phase} vertical reach out of envelope: {z:.2f}m"


def test_overpack_preconditions_and_40mm_clearance(drum_specs):
    planner = OverpackSequencePlanner(drum_specs)

    assert planner.check_preconditions(150.0, False)[0] is True
    assert planner.check_preconditions(180.0, False)[0] is True
    # >180kg exceeds KUKA KR210 net payload (210kg - ~30kg rim clamp)
    assert planner.check_preconditions(195.0, False)[0] is False
    # ISO 10218 dock handoff interlock
    assert planner.check_preconditions(150.0, True)[0] is False

    # 40mm radial clearance check (5mm safety margin -> <= 35mm allowed)
    ok_center, err_center = planner.check_overpack_radial_clearance((1.56, 0.01))
    assert ok_center is True
    assert err_center < 0.02

    ok_edge, err_edge = planner.check_overpack_radial_clearance((1.588, 0.0))
    assert ok_edge is False
    assert err_edge > 0.035


def test_cartesian_interpolator_respects_0_05_mps():
    cur = np.array([1.55, 0.0, 2.0])
    goal = np.array([1.55, 0.0, 1.0])
    nxt, done = interpolate_cartesian_target(cur, goal, max_speed_mps=0.05, dt=1.0 / 120.0)
    assert done is False
    assert np.linalg.norm(nxt - cur) == pytest.approx(0.05 / 120.0)
