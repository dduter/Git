"""kinematics (CPU): FK · 그리퍼 수직 역기구학(DLS) · 수직 직선 경로 — FANUC 사슬 JSON 위 (pure numpy).

UsdPhysics 규약 (test_fanuc_chain.py 와 동일):
  child = parent · T(localPos0, localRot0) · R(axis, q) · T(localPos1, localRot1)^-1
사양 출처: motion/tests/test_kinematics.py, 원래 위치 Newton_physics/motion/ (오라클 = 2026-12-11 Isaac 측정).
"""
import json
import math
from pathlib import Path

import numpy as np

_ASSET_NAME = "fanuc_m900ib700e_chain.json"
_AXIS_COL = {"X": 0, "Y": 1, "Z": 2}


def _default_chain_path():
    return Path(__file__).resolve().parents[1] / "assets" / "kinematics" / _ASSET_NAME   # isaacsim/fanuc_m900ib700e/assets/kinematics/


def load_chain(path=None):
    """관절 사슬 JSON 을 dict 로 읽는다. 기본 경로 = isaacsim/fanuc_m900ib700e/assets/kinematics/"""
    p = Path(path) if path is not None else _default_chain_path()
    return json.loads(p.read_text())


def _quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _T(pos, quat):
    T = np.eye(4)
    T[:3, :3] = _quat_to_mat(quat)
    T[:3, 3] = np.asarray(pos, dtype=float)
    return T


def _rot(axis, ang):
    k = np.zeros(3)
    k[_AXIS_COL[axis]] = 1.0
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    T = np.eye(4)
    T[:3, :3] = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    return T


def fk(chain, q_deg):
    """ee_link world pose 를 4x4 행렬로. q_deg = {"J1": .., ...}, 빠진 관절은 0."""
    q_deg = q_deg or {}
    T = _T(chain["base_world"]["pos"], chain["base_world"]["rot"])
    for j in chain["joints"]:
        T = T @ _T(j["local_pos0"], j["local_rot0"]) \
            @ _rot(j["axis"], math.radians(q_deg.get(j["name"], 0.0))) \
            @ np.linalg.inv(_T(j["local_pos1"], j["local_rot1"]))
    return T @ _T(chain["ee_in_j6"]["pos"], chain["ee_in_j6"]["rot"])


def _joint_frames(chain, q_rad):
    """현재 자세에서 각 관절의 world 회전축/원점 + ee pose. 야코비안 계산 기반."""
    n = len(chain["joints"])
    axes = np.zeros((n, 3))
    origins = np.zeros((n, 3))
    T = _T(chain["base_world"]["pos"], chain["base_world"]["rot"])
    for i, j in enumerate(chain["joints"]):
        T0 = T @ _T(j["local_pos0"], j["local_rot0"])
        axes[i] = T0[:3, :3][:, _AXIS_COL[j["axis"]]]
        origins[i] = T0[:3, 3]
        T = T0 @ _rot(j["axis"], q_rad[i]) @ np.linalg.inv(_T(j["local_pos1"], j["local_rot1"]))
    T = T @ _T(chain["ee_in_j6"]["pos"], chain["ee_in_j6"]["rot"])
    return axes, origins, T[:3, :3], T[:3, 3]


def _rot_vec(R):
    """회전행렬 -> 회전벡터 (world 축, |v|=rad). 각이 π 에 가까우면 대칭부 고유벡터로."""
    tr = max(-1.0, min(1.0, 0.5 * (np.trace(R) - 1.0)))
    ang = math.acos(tr)
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if ang < 1e-9 or math.pi - ang < 1e-9:
        if ang < 1e-9:
            return v
        d = np.diag((R + R.T) / 2.0) + 1.0
        k = np.zeros(3)
        i = int(np.argmax(d))
        k[i] = math.sqrt(max(d[i], 1e-12) / 2.0)
        for j in range(3):
            if j != i:
                k[j] = (R[j, i] + R[i, j]) / (4.0 * k[i])
        k /= np.linalg.norm(k)
        return ang * k
    return (ang / (2.0 * math.sin(ang))) * v


def out_axis(chain):
    """ee 프레임에서 '플랜지 바깥' 축 (0 자세에서 world +x 가 되는 ee 축)."""
    return fk(chain, {})[:3, :3].T @ np.array([1.0, 0.0, 0.0])


def tool_x_axis(chain):
    """ee 프레임에서 그리퍼 x 축 (0 자세에서 world -z 가 되는 ee 축)."""
    return fk(chain, {})[:3, :3].T @ np.array([0.0, 0.0, -1.0])


def _target_rot(chain, yaw_deg):
    """out_axis -> world -z, tool_x_axis -> world (cos yaw, sin yaw, 0) 인 ee 회전."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    d_out = np.array([0.0, 0.0, -1.0])
    d_tx = np.array([c, s, 0.0])
    B = np.column_stack([out_axis(chain), tool_x_axis(chain),
                         np.cross(out_axis(chain), tool_x_axis(chain))])
    Bd = np.column_stack([d_out, d_tx, np.cross(d_out, d_tx)])
    return Bd @ B.T


def _pose_err(chain, q_rad, p_d, R_d):
    """6-D 오차 [위치 오차(m); 회전 오차(rad, world 축)] = [p_d - p; rotvec(R_d R^T)]."""
    axes, origins, R, p = _joint_frames(chain, q_rad)
    return np.concatenate([p_d - p, _rot_vec(R_d @ R.T)])


def _dls(chain, q_rad, p_d, R_d, lo, up, tol_m, tol_r, max_iter):
    """감쇠 최소제 squares: dq = J^T (J J^T + lam^2 I)^-1 e, 스텝은 하강/backtracking, 경계 clip."""
    e0 = _pose_err(chain, q_rad, p_d, R_d)
    if float(np.linalg.norm(e0[:3])) < tol_m and float(np.linalg.norm(e0[3:])) < tol_r:
        return q_rad, True
    lam0 = 1e-1
    for _ in range(max_iter):
        axes, origins, R, p = _joint_frames(chain, q_rad)
        e = np.concatenate([p_d - p, _rot_vec(R_d @ R.T)])
        ep, er = float(np.linalg.norm(e[:3])), float(np.linalg.norm(e[3:]))
        if ep < tol_m and er < tol_r:
            return q_rad, True
        J = np.empty((6, len(q_rad)))
        for i in range(len(q_rad)):
            J[:3, i] = np.cross(axes[i], p - origins[i])
            J[3:, i] = axes[i]
        lam = min(lam0, 10.0 * (ep + er)) + 1e-9  # 오차 줄면 감쇠도 줄여 2차 수렴 확보
        try:
            dq = J.T @ np.linalg.solve(J @ J.T + (lam ** 2) * np.eye(6), e)
        except np.linalg.LinAlgError:
            dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(6), e)
        nrm = np.linalg.norm(dq)
        if nrm > 0.52:  # singular 근처 폭주 방지: 스텝 상한 30 deg
            dq *= 0.52 / nrm
        err_cur = float(np.linalg.norm(e))
        step = 1.0
        q_new = np.clip(q_rad + step * dq, lo, up)
        en = float(np.linalg.norm(_pose_err(chain, q_new, p_d, R_d)))
        while en >= err_cur and step > 1e-8:
            step *= 0.5
            q_new = np.clip(q_rad + step * dq, lo, up)
            en = float(np.linalg.norm(_pose_err(chain, q_new, p_d, R_d)))
        q_rad = q_new
    e = _pose_err(chain, q_rad, p_d, R_d)
    return q_rad, float(np.linalg.norm(e[:3])) < tol_m and float(np.linalg.norm(e[3:])) < tol_r


def ik_down(chain, target_xyz, yaw_deg=0.0, q0_deg=None, tol_m=1e-4, max_iter=300):
    """ee 를 target_xyz 에, out_axis 를 world -z 에, tool_x_axis 를 yaw 방향으로 놓는 관절각(dict deg).

    DLS (감쇠 최소제곱) 로 풀고 매 반복 관절 경계 내로 clip. 수렴 못 하면 ValueError.
    """
    lo = np.array([j["lower_deg"] for j in chain["joints"]], dtype=float)
    up = np.array([j["upper_deg"] for j in chain["joints"]], dtype=float)
    q0_deg = q0_deg or {}
    q_rad = np.radians(np.clip(np.array([q0_deg.get(j["name"], 0.0) for j in chain["joints"]],
                                         dtype=float), lo, up))
    p_d = np.asarray(target_xyz, dtype=float)
    R_d = _target_rot(chain, yaw_deg)
    q_rad, ok = _dls(chain, q_rad, p_d, R_d, np.radians(lo), np.radians(up), float(tol_m),
                     math.radians(0.05), int(max_iter))
    if not ok:
        raise ValueError("ik_down: max_iter (%d) 내 수렴 실패 target=%s yaw=%s"
                         % (int(max_iter), tuple(p_d), yaw_deg))
    return {j["name"]: float(math.degrees(q)) for j, q in zip(chain["joints"], q_rad)}


def line_down(chain, xy, z_from, z_to, yaw_deg, q0_deg, step_m=0.01):
    """ee 를 (xy, z_from) -> (xy, z_to) 수직 직선으로 내리는 관절각 목록 (양 끝 포함, 간격 <= step_m)."""
    dz = float(z_to) - float(z_from)
    n = max(1, int(math.ceil(abs(dz) / float(step_m) - 1e-9)))
    path = []
    q = None
    for i in range(n + 1):
        z = float(z_from) + dz * (i / n) if i < n else float(z_to)
        q = ik_down(chain, target_xyz=(float(xy[0]), float(xy[1]), z), yaw_deg=yaw_deg,
                    q0_deg=q if q is not None else q0_deg)
        path.append(q)
    return path
