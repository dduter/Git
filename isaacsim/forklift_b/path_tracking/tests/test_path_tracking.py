"""path_tracking: 궤적 생성 · 기구학 모델 · Pure Pursuit / Stanley / LQI · 지표 (Isaac Sim 없이).

  python3 -m pytest -q isaacsim/forklift_b/path_tracking/tests
"""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[3]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.path_tracking.path_gen import (  # noqa: E402
    FORWARD, REVERSE, SegmentSpec, SpeedLimits, build_trajectory, random_trajectories, trajectories_from_config,
)
from forklift_b.path_tracking.run_kinematic import evaluate  # noqa: E402
from forklift_b.path_tracking.trackers import (  # noqa: E402
    STOP, TRACK, LqiTracker, PurePursuitTracker, StanleyTracker, dlqr, lqi_model, make_tracker,
)
from forklift_b.path_tracking.tracking_eval import KinematicPlant, compute_errors, run_episode, summarize  # noqa: E402
from forklift_b.path_tracking.vehicle_model import (  # noqa: E402
    ForkliftGeometry, KinematicForklift, VehicleState, geometry_from_config, load_config,
)

CFG = load_config()
GEOM = geometry_from_config(CFG)
LIM = SpeedLimits()


def test_geometry_from_usd_probe():
    # forklift_b.usd: back_wheel_swivel x 0.5775, 앞 롤러 x -0.910 / -0.718
    assert GEOM.wheelbase_m == pytest.approx(0.5775 + 0.814, abs=1e-6)
    assert GEOM.kappa_max == pytest.approx(math.tan(0.82) / 1.3915, rel=1e-3)
    assert GEOM.fork_ahead_of_ref_m == pytest.approx(1.44 - 0.814)
    o = (3.0, -2.0)
    for h in (0.0, 1.0, -2.5):
        p = GEOM.origin_to_ref(o, h)
        # P 는 원점에서 포크 쪽으로 0.814 m
        assert p[0] - o[0] == pytest.approx(0.814 * math.cos(h))
        back = GEOM.ref_to_origin(p, h)
        assert back == pytest.approx(o)


def test_hermite_passes_waypoints_with_heading():
    spec = [SegmentSpec(FORWARD, ((0, 0, 0), (6, 0, 0), (10, 4, 90), (14, 8, 0), (20, 8, 0)))]
    t = build_trajectory("s", spec, LIM, ds=0.05)
    for wx, wy, wh in t.waypoints:
        i = int(np.argmin((t.x - wx) ** 2 + (t.y - wy) ** 2))
        assert math.hypot(t.x[i] - wx, t.y[i] - wy) < 0.03
        assert abs(math.degrees(math.atan2(math.sin(t.heading[i] - wh), math.cos(t.heading[i] - wh)))) < 1.0
    assert np.all(np.diff(t.s) > 0)
    assert np.allclose(np.diff(t.s), 0.05, atol=0.01)


def test_reverse_segment_heading_and_curvature_sign():
    spec = [SegmentSpec(REVERSE, ((10.5, 6.5, 90), (10.5, 4.5, 90), (14, 1, 180)))]
    t = build_trajectory("r", spec, LIM, ds=0.05)
    diff = np.arctan2(np.sin(t.travel_yaw - t.heading - math.pi), np.cos(t.travel_yaw - t.heading - math.pi))
    assert np.max(np.abs(diff)) < 1e-6
    assert t.direction[0] == REVERSE
    # 남쪽으로 가다 동쪽으로: 진행 방향 기준 왼쪽으로 돔
    assert t.kappa[-30] > 0.1
    assert t.v_ref.max() <= LIM.reverse_max_mps + 1e-9


def test_speed_profile_limits():
    for t in trajectories_from_config(CFG, GEOM.kappa_max):
        for lo, hi in t.segment_ranges:
            v = t.v_ref[lo:hi + 1]
            assert v[-1] == 0.0
            assert v[0] <= LIM.min_mps + 1e-9
            vmax = LIM.forward_max_mps if t.direction[lo] == FORWARD else LIM.reverse_max_mps
            assert v.max() <= vmax + 1e-9
            k = np.abs(t.kappa[lo:hi + 1])
            lat = v[:-1] ** 2 * k[:-1]
            assert np.all((lat <= LIM.lateral_accel_mps2 + 1e-6) | (v[:-1] <= LIM.min_mps + 1e-9))


def test_random_paths_deterministic_and_within_curvature():
    kw = dict(waypoints=5, step_m=(5.0, 9.0), turn_deg=(-80.0, 80.0), limits=LIM, kappa_limit=0.46, ds=0.05, tangent_scale=1.15)
    a = random_trajectories(3, 7, **kw)
    b = random_trajectories(3, 7, **kw)
    for ta, tb in zip(a, b):
        assert np.allclose(ta.x, tb.x) and np.allclose(ta.y, tb.y)
        assert np.max(np.abs(ta.kappa)) <= 0.46


def test_kinematic_model_circle_radius():
    delta = 0.3
    m = KinematicForklift(GEOM, VehicleState(0.0, 0.0, 0.0, 0.5, delta), steer_tau_s=1e-3, speed_tau_s=1e-3)
    pts = []
    for _ in range(3000):
        s = m.step(0.5, delta, 0.01)
        pts.append((s.x, s.y))
    pts = np.array(pts)
    r_expected = GEOM.wheelbase_m / math.tan(delta)
    centre = np.array([0.0, r_expected])          # 전진 + 조향 + 이면 반시계 (왼쪽 중심)
    r = np.hypot(*(pts - centre).T)
    assert np.allclose(r, r_expected, atol=0.02)


def _straight(direction):
    if direction == FORWARD:
        poses = ((0, 0, 0), (20, 0, 0))
    else:
        poses = ((20, 0, 0), (0, 0, 0))                 # 후진: 포크가 +X 를 향한 채 (방향 0 도) -X 로 감
    return build_trajectory("line", [SegmentSpec(direction, poses)], LIM, ds=0.05)


@pytest.mark.parametrize("cls", [PurePursuitTracker, StanleyTracker, LqiTracker])
def test_steer_sign_turns_back_toward_path(cls):
    # 전진, 경로 왼쪽 0.5 m -> 오른쪽(시계)으로 돌아야 함 -> 전진에서는 - 조향
    t = _straight(FORWARD)
    tr = cls(t, GEOM)
    cmd = tr.step(VehicleState(2.0, 0.5, 0.0, 0.5, 0.0), 0.02)
    assert cmd.steer_raw < 0
    # 후진, 진행 방향(-X) 기준 왼쪽 = -Y 로 0.5 m -> 진행 방향을 시계로 돌려야 함 -> 지게차 방향도 시계 -> v<0 이라 + 조향
    t = _straight(REVERSE)
    tr = cls(t, GEOM)
    cmd = tr.step(VehicleState(18.0, -0.5, 0.0, -0.2, 0.0), 0.02)
    assert cmd.steer_raw > 0


def test_closed_loop_does_not_stop_at_start():
    t = next(t for t in trajectories_from_config(CFG, GEOM.kappa_max, ["loop"]))
    for name in ("pure_pursuit", "stanley", "lqi"):
        tr = make_tracker(name, t, GEOM, CFG)
        cmd = tr.step(VehicleState(0.0, 0.3, 0.0, 0.0, 0.0), 1 / 60)
        assert cmd.phase == TRACK and cmd.v_cmd > 0


def test_signed_cross_track_metric():
    t = _straight(FORWARD)
    n = 50
    log = {
        "t": np.arange(n) * 0.1, "x": np.linspace(3, 8, n), "y": np.full(n, 0.1), "heading": np.zeros(n),
        "v": np.full(n, 0.5), "steer": np.zeros(n), "v_cmd": np.full(n, 0.5), "steer_cmd": np.zeros(n),
        "steer_raw": np.zeros(n), "segment": np.zeros(n, dtype=int), "phase": np.array([TRACK] * n),
        "ctrl_x": np.zeros(n), "ctrl_y": np.zeros(n), "target_x": np.zeros(n), "target_y": np.zeros(n),
        "completed": False, "dt": 0.1,
    }
    err = compute_errors(t, log, GEOM)
    assert np.allclose(err["cte"], 0.1, atol=1e-6)
    assert np.allclose(err["heading_err"], 0.0, atol=1e-6)
    assert np.allclose(err["fork_cte"], 0.1, atol=1e-6)


def test_both_controllers_complete_all_paths_on_kinematic_model():
    trajs = trajectories_from_config(CFG, GEOM.kappa_max)
    rows = evaluate(CFG, GEOM, trajs, ["pure_pursuit", "stanley"], 1 / 60, None, plots=False, quiet=True)
    assert len(rows) == 2 * len(trajs)
    for r in rows:
        assert r["completed"], r
        assert r["cte_max_m"] < 0.25, r
        assert r["seg_end_pos_err_max_m"] < 0.10, r
        assert r["seg_end_heading_err_max_deg"] < 8.0, r
    # 기구학 모델에서는 Stanley (가상 앞축) 가 옆 오차 RMS 평균이 더 작아야 함
    pp = np.mean([r["cte_rms_m"] for r in rows if r["controller"] == "pure_pursuit"])
    st = np.mean([r["cte_rms_m"] for r in rows if r["controller"] == "stanley"])
    assert st < pp


def test_lqi_riccati_and_closed_loop_stable():
    # 호 길이 기준 모델 [z, e, psi, w]: 리카티 해가 맞고, 닫힌 고리가 모든 속도에서 안정
    tr = make_tracker("lqi", _straight(FORWARD), GEOM, CFG)
    q, r = np.diag(tr.q_diag), np.array([[tr.r]])
    for u in (0.15, 0.3, 0.6, 1.0):
        a, b = lqi_model(u, 1 / 60, tr.tau)
        k, p = dlqr(a, b, q, r)
        resid = q + a.T @ p @ a - a.T @ p @ b @ np.linalg.solve(r + b.T @ p @ b, b.T @ p @ a) - p
        assert np.max(np.abs(resid)) < 1e-6 * max(1.0, np.max(np.abs(p)))
        assert np.max(np.abs(np.linalg.eigvals(a - b @ k))) < 1.0
        # 옆 오차 · 방향 오차 · 적분 모두 + 이득 (왼쪽으로 치우치면 오른쪽 곡률)
        assert k[0, 0] > 0 and k[0, 1] > 0 and k[0, 2] > 0


class _SteerBiasPlant(KinematicPlant):
    """조향 관절이 명령보다 늘 bias 만큼 더 꺾이는 차 (정상 상태 외란)."""

    def __init__(self, model, dt, bias):
        super().__init__(model, dt)
        self.bias = float(bias)

    def apply(self, v_cmd, steer_cmd):
        super().apply(v_cmd, steer_cmd + self.bias)


@pytest.mark.parametrize("direction", [FORWARD, REVERSE])
def test_lqi_integral_removes_constant_steer_bias(direction):
    # Stanley (적분 없음) 는 일정한 조향 치우침을 옆 오차로 버티고, LQI 는 적분으로 지움
    t = _straight(direction)
    x0 = 0.0 if direction == FORWARD else 20.0
    tail = {}
    for name in ("stanley", "lqi"):
        model = KinematicForklift(GEOM, VehicleState(x0, 0.0, 0.0, 0.0, 0.0), steer_tau_s=0.08, speed_tau_s=0.25)
        log = run_episode(make_tracker(name, t, GEOM, CFG), _SteerBiasPlant(model, 1 / 60, 0.05), 1 / 60, 200.0)
        assert log["completed"], name
        err = compute_errors(t, log, GEOM)
        sel = (np.abs(log["x"] - 10.0) < 5.0) & (np.abs(log["x"] - x0) > 12.0)   # 출발에서 12 m 넘게 간 곳
        assert sel.sum() > 20, name
        tail[name] = float(np.mean(np.abs(err["cte"][sel])))
    assert tail["lqi"] < 0.01, tail
    assert tail["stanley"] > 2.0 * tail["lqi"], tail


def test_lqi_completes_all_paths_on_kinematic_model():
    trajs = trajectories_from_config(CFG, GEOM.kappa_max)
    rows = evaluate(CFG, GEOM, trajs, ["lqi"], 1 / 60, None, plots=False, quiet=True)
    assert len(rows) == len(trajs)
    for r in rows:
        assert r["completed"], r
        assert r["cte_max_m"] < 0.25, r
        assert r["seg_end_pos_err_max_m"] < 0.10, r
        assert r["seg_end_heading_err_max_deg"] < 8.0, r
