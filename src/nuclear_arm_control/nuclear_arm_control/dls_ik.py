"""Damped Least Squares (DLS) Cartesian velocity IK & tool-axis auto-detection utilities.

Pure-NumPy module shared by Isaac Sim controllers and CPU-only unit tests.
Works with PhysX ArticulationView live Jacobians without external URDF/Lula YAML dependencies.
"""

from __future__ import annotations

import numpy as np


def quat_wxyz_to_rotmat(quat_wxyz: np.ndarray) -> np.ndarray:
    """Convert [w, x, y, z] unit quaternion to a 3x3 rotation matrix."""
    q = np.asarray(quat_wxyz, dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    w, x, y, z = q / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def orientation_error_rotvec(current_rot: np.ndarray, target_rot: np.ndarray) -> np.ndarray:
    """Compute world-frame 3D orientation error vector driving current_rot -> target_rot."""
    # Standard cross-product error: 0.5 * sum_i (c_i x t_i), accurate for small-to-moderate angles
    err = 0.5 * (
        np.cross(current_rot[:, 0], target_rot[:, 0])
        + np.cross(current_rot[:, 1], target_rot[:, 1])
        + np.cross(current_rot[:, 2], target_rot[:, 2])
    )
    return err


def detect_local_approach_axis(
    wrist_pos_w: np.ndarray,
    flange_pos_w: np.ndarray,
    flange_rot_w: np.ndarray,
) -> np.ndarray:
    """Identify which canonical local axis (+-X, +-Y, +-Z) points outward from wrist to flange."""
    v_w = np.asarray(flange_pos_w, dtype=np.float64) - np.asarray(wrist_pos_w, dtype=np.float64)
    norm = np.linalg.norm(v_w)
    if norm < 1e-6:
        # Fallback to +X (standard KUKA flange convention)
        return np.array([1.0, 0.0, 0.0], dtype=np.float64)
    v_local = flange_rot_w.T @ (v_w / norm)
    idx = int(np.argmax(np.abs(v_local)))
    sign = 1.0 if v_local[idx] >= 0.0 else -1.0
    axis = np.zeros(3, dtype=np.float64)
    axis[idx] = sign
    return axis


def compute_downward_target_rot(local_approach_axis: np.ndarray) -> np.ndarray:
    """Build a right-handed 3x3 world rotation where `local_approach_axis` points straight down (-Z)."""
    a = np.asarray(local_approach_axis, dtype=np.float64)
    a = a / max(np.linalg.norm(a), 1e-12)
    world_down = np.array([0.0, 0.0, -1.0], dtype=np.float64)

    # Pick a secondary local axis orthogonal to `a` and align it with world +X
    ref_local = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(np.dot(a, ref_local)) > 0.9:
        ref_local = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    b = np.cross(ref_local, a)
    b = b / np.linalg.norm(b)
    c = np.cross(a, b)

    # Local basis L = [a, b, c] maps to world basis W = [world_down, world_x, world_down x world_x]
    world_b = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    world_c = np.cross(world_down, world_b)

    L = np.column_stack([a, b, c])
    W = np.column_stack([world_down, world_b, world_c])
    # R @ L = W  =>  R = W @ L^T
    return W @ L.T


def compute_dls_joint_step(
    jacobian_6xn: np.ndarray,
    pos_err: np.ndarray,
    rot_err: np.ndarray,
    damping: float = 0.08,
    pos_gain: float = 1.0,
    rot_gain: float = 0.5,
    max_joint_step_rad: float = 0.04,
) -> np.ndarray:
    """Compute bounded joint delta dq via Damped Least Squares: dq = J^T (J J^T + lam^2 I)^-1 dx."""
    J = np.asarray(jacobian_6xn, dtype=np.float64)
    dx = np.concatenate(
        [
            pos_gain * np.asarray(pos_err, dtype=np.float64),
            rot_gain * np.asarray(rot_err, dtype=np.float64),
        ]
    )
    JJt = J @ J.T + (damping ** 2) * np.eye(6, dtype=np.float64)
    dq = J.T @ np.linalg.solve(JJt, dx)

    max_abs = float(np.max(np.abs(dq))) if dq.size > 0 else 0.0
    if max_abs > max_joint_step_rad and max_abs > 1e-12:
        dq = dq * (max_joint_step_rad / max_abs)
    return dq
