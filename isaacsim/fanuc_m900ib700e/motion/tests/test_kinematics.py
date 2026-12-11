"""kinematics (CPU): 정기구학 · 그리퍼 수직 역기구학 · 수직 직선 경로. 사양 테스트 (planner 작성, executor 수정 금지).
공개 API (키워드 이름 고정):
  load_chain(path=None) -> dict                      기본 경로 = assets/kinematics/fanuc_m900ib700e_chain.json
  fk(chain, q_deg) -> np.ndarray (4x4)                ee_link world pose. q_deg = {"J1": .., ...}, 빠진 관절은 0
  out_axis(chain) -> np.ndarray (3,)                  ee 프레임에서 '플랜지 바깥' 축 (0 자세에서 world +x 가 되는 축)
  ik_down(chain, target_xyz, yaw_deg=0.0, q0_deg=None, tol_m=1e-4, max_iter=300) -> dict
      ee 위치 = target_xyz, out_axis 가 world -z, 그리고 ee 프레임의 '공구 x 축'(아래 tool_x_axis) 이 world 에서
      yaw_deg 방향 (x 축에서 반시계, z 축 둘레) 을 보도록 하는 관절각 (deg). DLS (감쇠 최소제곱).
      관절 한계 안으로 유지. 수렴 못 하면 ValueError.
  tool_x_axis(chain) -> np.ndarray (3,)               ee 프레임에서 그리퍼 x 축 (그리퍼 부착: 그리퍼 +z = out_axis, 그리퍼 = ee 를 y 축으로 +90° 돌린 것
                                                       -> 0 자세에서 그리퍼 x 는 world -z). 즉 0 자세 world -z 에 해당하는 ee 축.
  line_down(chain, xy, z_from, z_to, yaw_deg, q0_deg, step_m=0.01) -> list[dict]
      ee 를 (xy, z_from) 에서 (xy, z_to) 로 수직 직선 이동하는 관절각 목록 (양 끝 포함, 간격 ≤ step_m), 연속 해 (앞 해를 초기값으로)
"""
import math
from pathlib import Path

import numpy as np
import pytest

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import kinematics as K  # noqa: E402


@pytest.fixture(scope="module")
def chain():
    return K.load_chain()


def _down_err(chain, T):
    return float(np.dot(T[:3, :3] @ K.out_axis(chain), [0, 0, -1.0]))


def test_fk_zero_pose(chain):
    T = K.fk(chain, q_deg={})
    assert T[:3, 3] == pytest.approx([1.995, 0.0, 2.31], abs=0.002)
    assert (T[:3, :3] @ K.out_axis(chain)) == pytest.approx([1.0, 0, 0], abs=1e-6)
    assert (T[:3, :3] @ K.tool_x_axis(chain)) == pytest.approx([0, 0, -1.0], abs=1e-6)


def test_fk_j5_down(chain):
    T = K.fk(chain, q_deg={"J5": -90.0})
    assert T[:3, 3] == pytest.approx([1.695, 0.0, 2.01], abs=0.003)
    assert _down_err(chain, T) == pytest.approx(1.0, abs=1e-6)


@pytest.mark.parametrize("target,yaw", [
    ((1.70, 0.0, 1.584), 0.0),           # 픽업: 받침대 0.5 + 드럼 0.884 + 그리퍼 0.20 (assumed)
    ((1.70, 0.0, 1.90), 0.0),            # 픽업 위 접근
    ((0.0, 1.70, 1.234), 90.0),          # 팔레트 칸 중심: 팔레트 0.15 + 0.884 + 0.20, J1 90° 쪽
    ((0.3125, 2.0125, 1.234), 90.0),     # 팔레트 2x2 의 바깥 칸 (간격 0.625, assumed)
    ((0.0, 1.70, 2.10), 90.0),           # 오버팩 위 접근 (오버팩 최상단 0.955 + 드럼 0.884 + 0.20 + 여유)
    ((0.0, 1.70, 1.094), 90.0),          # 오버팩 바닥 (바닥판 0.010 + 0.884 + 0.20)
])
def test_ik_down_reaches_targets(chain, target, yaw):
    q = K.ik_down(chain, target_xyz=target, yaw_deg=yaw, q0_deg={"J5": -90.0, "J1": yaw})
    T = K.fk(chain, q_deg=q)
    assert np.linalg.norm(T[:3, 3] - np.array(target)) < 1e-3
    assert _down_err(chain, T) > math.cos(math.radians(0.1))
    tx = T[:3, :3] @ K.tool_x_axis(chain)
    assert math.degrees(math.atan2(tx[1], tx[0])) == pytest.approx(yaw, abs=0.2) or \
        abs(((math.degrees(math.atan2(tx[1], tx[0])) - yaw + 180) % 360) - 180) < 0.2
    for j in chain["joints"]:
        assert j["lower_deg"] - 1e-6 <= q[j["name"]] <= j["upper_deg"] + 1e-6


def test_pick_to_place_is_90_deg_j1(chain):
    qa = K.ik_down(chain, target_xyz=(1.70, 0.0, 1.584), yaw_deg=0.0, q0_deg={"J5": -90.0})
    qb = K.ik_down(chain, target_xyz=(0.0, 1.70, 1.234), yaw_deg=90.0, q0_deg={"J5": -90.0, "J1": 90.0})
    assert abs(qb["J1"] - qa["J1"]) == pytest.approx(90.0, abs=0.5)


def test_ik_unreachable_raises(chain):
    with pytest.raises(ValueError):
        K.ik_down(chain, target_xyz=(5.0, 0.0, 1.0), yaw_deg=0.0, q0_deg={"J5": -90.0})


def test_line_down_is_vertical_and_continuous(chain):
    q0 = K.ik_down(chain, target_xyz=(0.0, 1.70, 1.40), yaw_deg=90.0, q0_deg={"J5": -90.0, "J1": 90.0})
    path = K.line_down(chain, xy=(0.0, 1.70), z_from=1.40, z_to=1.234, yaw_deg=90.0, q0_deg=q0, step_m=0.01)
    assert len(path) >= 17
    zs = []
    for q in path:
        T = K.fk(chain, q_deg=q)
        assert math.hypot(T[0, 3] - 0.0, T[1, 3] - 1.70) < 1e-3
        assert _down_err(chain, T) > math.cos(math.radians(0.1))
        zs.append(T[2, 3])
    assert zs[0] == pytest.approx(1.40, abs=1e-3) and zs[-1] == pytest.approx(1.234, abs=1e-3)
    assert all(b < a for a, b in zip(zs, zs[1:]))
    for a, b in zip(path, path[1:]):
        assert max(abs(a[n] - b[n]) for n in a) < 3.0          # 이웃 해 사이 큰 관절 점프 없음 (deg)


def test_ik_respects_joint_limits(chain):
    """리뷰에서 찾은 결함 (2026-12-11): 반복 계산 안에서 한계를 deg 값으로 rad 를 자르면 한계가 사실상 없어진다.
    J1 한계를 ±10° 로 좁히면 J1 ≈ 90° 가 필요한 목표에는 닿을 수 없어야 한다."""
    import copy
    narrow = copy.deepcopy(chain)
    for j in narrow["joints"]:
        if j["name"] == "J1":
            j["lower_deg"], j["upper_deg"] = -10.0, 10.0
    with pytest.raises(ValueError):
        K.ik_down(narrow, target_xyz=(0.0, 1.70, 1.234), yaw_deg=90.0, q0_deg={"J5": -90.0})

