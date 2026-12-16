"""fanuc_chain: 로봇 USD 에서 뽑은 관절 사슬 JSON 이 Isaac 에서 잰 값과 맞는지 (오라클 = 2026-12-11 Isaac 측정).
- 0 자세 ee_link world = (1.995, 0, 2.31)  (test_gripper_g1g2 build 로그: ee_world (1.99499, 0, 2.30999))
- J5 = -90° 이면 그리퍼 몸체(= ee_link) = (1.695, 0, 2.01), 그리퍼 +z(ee 방향 world +x 였던 축) 가 world -z  (G3 로그)
"""
import json
import math
from pathlib import Path

import numpy as np
import pytest

ROBOT_DIR = Path(__file__).resolve().parents[2]   # isaacsim/fanuc_m900ib700e
CHAIN = ROBOT_DIR / "assets/kinematics/fanuc_m900ib700e_chain.json"


def _quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _T(pos, quat):
    T = np.eye(4); T[:3, :3] = _quat_to_mat(quat); T[:3, 3] = pos
    return T


def _rot(axis, ang):
    k = {"X": np.array([1.0, 0, 0]), "Y": np.array([0, 1.0, 0]), "Z": np.array([0, 0, 1.0])}[axis]
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    T = np.eye(4); T[:3, :3] = np.eye(3) + math.sin(ang) * K + (1 - math.cos(ang)) * K @ K
    return T


def fk_ee(chain, q_deg):
    """UsdPhysics 규약: child = parent · T(localPos0, localRot0) · R(axis, q) · T(localPos1, localRot1)^-1"""
    T = _T(chain["base_world"]["pos"], chain["base_world"]["rot"])
    for j in chain["joints"]:
        T = T @ _T(j["local_pos0"], j["local_rot0"]) @ _rot(j["axis"], math.radians(q_deg.get(j["name"], 0.0))) \
            @ np.linalg.inv(_T(j["local_pos1"], j["local_rot1"]))
    return T @ _T(chain["ee_in_j6"]["pos"], chain["ee_in_j6"]["rot"])


@pytest.fixture(scope="module")
def chain():
    return json.loads(CHAIN.read_text())


def test_structure(chain):
    assert [j["name"] for j in chain["joints"]] == ["J1", "J2", "J3", "J4", "J5", "J6"]
    for j in chain["joints"]:
        for k in ("parent", "child", "axis", "local_pos0", "local_rot0", "local_pos1", "local_rot1", "lower_deg", "upper_deg", "max_vel_deg_s"):
            assert k in j, (j["name"], k)
        assert j["axis"] in ("X", "Y", "Z")
    assert chain["joints"][-1]["child"] == "J6_link"
    assert chain["model"] == "m900ib700e"


def test_limits_match_verified_asset_values(chain):
    lim = {j["name"]: (j["lower_deg"], j["upper_deg"]) for j in chain["joints"]}
    assert lim["J3"] == pytest.approx((-70.0, 70.0)) and lim["J5"] == pytest.approx((-122.0, 122.0))   # verify_fanuc 700E ALL PASS
    assert lim["J4"] == pytest.approx((-360.0, 360.0)) and lim["J6"] == pytest.approx((-360.0, 360.0))


def test_zero_pose_ee_matches_isaac(chain):
    T = fk_ee(chain, {})
    assert T[:3, 3] == pytest.approx([1.995, 0.0, 2.31], abs=0.002)


def test_j5_minus_90_points_gripper_down(chain):
    T0 = fk_ee(chain, {})
    out_axis = T0[:3, :3].T @ np.array([1.0, 0, 0])          # ee 프레임에서 '플랜지 바깥' 축 (0 자세에서 world +x)
    T = fk_ee(chain, {"J5": -90.0})
    assert T[:3, 3] == pytest.approx([1.695, 0.0, 2.01], abs=0.003)
    assert (T[:3, :3] @ out_axis)[2] == pytest.approx(-1.0, abs=1e-3)


def test_j1_rotation_keeps_radius_and_height(chain):
    T = fk_ee(chain, {"J1": 90.0})
    assert math.hypot(*T[:2, 3]) == pytest.approx(1.995, abs=0.003)
    assert T[2, 3] == pytest.approx(2.31, abs=0.002)
    assert abs(T[0, 3]) < 0.01                                 # 90° 돌면 x ≈ 0
