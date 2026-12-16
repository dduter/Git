"""path_tracking: MPC · 도킹 · G2 경로 · ILC · QP 풀이기 · 외란 모델 (Isaac Sim 없이).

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

from forklift_b.path_tracking.disturbance import DisturbedForklift, disturbance_settings  # noqa: E402
from forklift_b.path_tracking.ilc import ilc_settings, ilc_update  # noqa: E402
from forklift_b.path_tracking.path_gen import (  # noqa: E402
    FORWARD, REVERSE, SegmentSpec, SpeedLimits, build_trajectory, trajectories_from_config,
)
from forklift_b.path_tracking.qp import solve_qp  # noqa: E402
from forklift_b.path_tracking.trackers import (  # noqa: E402
    MpcTracker, MpcDockTracker, _chain_discrete, make_tracker,
)
from forklift_b.path_tracking.tracking_eval import KinematicPlant, compute_errors, run_episode, summarize  # noqa: E402
from forklift_b.path_tracking.vehicle_model import (  # noqa: E402
    KinematicForklift, VehicleState, geometry_from_config, load_config,
)

CFG = load_config()
GEOM = geometry_from_config(CFG)
LIM = SpeedLimits()


def _straight(direction):
    poses = ((0, 0, 0), (20, 0, 0)) if direction == FORWARD else ((20, 0, 0), (0, 0, 0))
    return build_trajectory("line", [SegmentSpec(direction, poses)], LIM, ds=0.05)


class _SteerBiasPlant(KinematicPlant):
    """조향 관절이 명령보다 늘 bias 만큼 더 꺾이는 차."""

    def __init__(self, model, dt, bias):
        super().__init__(model, dt)
        self.bias = float(bias)

    def apply(self, v_cmd, steer_cmd):
        super().apply(v_cmd, steer_cmd + self.bias)


def _run(name, traj, cfg=CFG, bias=0.0, x0=None, ff=None):
    s = VehicleState(float(traj.x[0]) if x0 is None else x0, float(traj.y[0]), float(traj.heading[0]), 0.0, 0.0)
    model = KinematicForklift(GEOM, s, steer_tau_s=0.08, speed_tau_s=0.25)
    tr = make_tracker(name, traj, GEOM, cfg)
    tr.ff = ff
    log = run_episode(tr, _SteerBiasPlant(model, 1 / 60, bias), 1 / 60, 300.0)
    err = compute_errors(traj, log, GEOM)
    return log, err, summarize(traj, log, err, GEOM, controller=name)


def test_qp_matches_projected_gradient():
    rng = np.random.default_rng(3)
    for _ in range(30):
        n = 6
        m = rng.normal(size=(n, n))
        h = m @ m.T + 0.1 * np.eye(n)
        f = rng.normal(size=n) * 3.0
        lo, hi = -np.ones(n) * 0.5, np.ones(n) * 0.5
        res = solve_qp(h, f, np.eye(n), lo, hi, max_iter=4000, eps_abs=1e-9, eps_rel=1e-9)
        x = np.zeros(n)
        step = 1.0 / np.linalg.eigvalsh(h).max()
        for _ in range(20000):
            x = np.clip(x - step * (h @ x + f), lo, hi)
        obj = lambda z: 0.5 * z @ h @ z + f @ z  # noqa: E731
        assert np.all(res.x >= lo - 1e-5) and np.all(res.x <= hi + 1e-5)
        assert obj(res.x) <= obj(x) + 1e-5 * max(1.0, abs(obj(x)))


def test_chain_discrete_matches_fine_euler():
    # de/ds = psi, dpsi/ds = c - kappa, dc/ds = (u - c) / lam : 닫힌 꼴 이산화 = 잘게 나눈 적분
    h, lam, kap, u = 0.08, 0.04, 0.1, 0.3
    ad, bd, gd = _chain_discrete(np.array([h]), np.array([lam]), math.exp(-h / lam))
    x0 = np.array([0.02, -0.01, 0.05])
    x = x0.copy()
    n = 20000
    for _ in range(n):
        dx = np.array([x[1], x[2] - kap, (u - x[2]) / lam])
        x = x + dx * h / n
    pred = ad[0] @ x0 + bd[0] * u - gd[0] * kap
    assert np.allclose(pred, x, atol=1e-5)


@pytest.mark.parametrize("cls", [MpcTracker, MpcDockTracker])
def test_mpc_steer_sign(cls):
    t = _straight(FORWARD)
    cmd = cls(t, GEOM).step(VehicleState(2.0, 0.5, 0.0, 0.5, 0.0), 0.02)
    assert cmd.steer_raw < 0
    t = _straight(REVERSE)
    cmd = cls(t, GEOM).step(VehicleState(18.0, -0.5, 0.0, -0.2, 0.0), 0.02)
    assert cmd.steer_raw > 0


@pytest.mark.parametrize("direction", [FORWARD, REVERSE])
def test_mpc_disturbance_estimate_removes_steer_bias(direction):
    t = _straight(direction)
    cfg_nod = {**CFG, "controllers": {**CFG["controllers"], "mpc": {**CFG["controllers"]["mpc"], "use_disturbance": 0.0}}}
    tail = {}
    for key, cfg in (("mpc", CFG), ("mpc_nod", cfg_nod)):
        log, err, row = _run("mpc", t, cfg, bias=0.05)
        assert log["completed"], key
        x0 = float(t.x[0])
        sel = (np.abs(log["x"] - 10.0) < 5.0) & (np.abs(log["x"] - x0) > 12.0)
        assert sel.sum() > 20
        tail[key] = float(np.mean(np.abs(err["cte"][sel])))
    assert tail["mpc"] < 0.005, tail
    assert tail["mpc_nod"] > 3.0 * tail["mpc"], tail


def test_mpc_completes_all_paths():
    for t in trajectories_from_config(CFG, GEOM.kappa_max):
        log, err, row = _run("mpc", t)
        assert row["completed"], t.name
        assert row["cte_max_m"] < 0.08, (t.name, row["cte_max_m"])
        assert row["step_ms_p99"] < 20.0


def test_dock_removes_end_offset_of_stanley():
    # 적분 없는 Stanley 는 조향 치우침을 끝까지 옆 오차로 남기고, 자세 제어 (도킹) 는 끝에서 지움
    t = _straight(FORWARD)
    _, _, plain = _run("stanley", t, bias=0.05)
    _, _, dock = _run("stanley_dock", t, bias=0.05)
    assert plain["completed"] and dock["completed"]
    assert plain["seg_end_lat_err_max_m"] > 0.02, plain["seg_end_lat_err_max_m"]
    assert dock["seg_end_lat_err_max_m"] < 0.25 * plain["seg_end_lat_err_max_m"], dock["seg_end_lat_err_max_m"]
    assert dock["seg_end_heading_err_max_deg"] < 3.0


def test_dock_zone_only_on_straight_tail():
    t = next(t for t in trajectories_from_config(CFG, GEOM.kappa_max) if t.name == "dock_kturn")
    tr = make_tracker("lqi_dock", t, GEOM, CFG)
    assert len(tr.dock_start_s) == len(t.segment_ranges)
    for (lo, hi), zs in zip(t.segment_ranges, tr.dock_start_s):
        if zs is None:
            continue
        i = int(np.searchsorted(t.s, zs - 1e-9))
        th = t.travel_yaw[hi]
        off = -(t.x[i:hi + 1] - t.x[hi]) * math.sin(th) + (t.y[i:hi + 1] - t.y[hi]) * math.cos(th)
        assert np.max(np.abs(off)) <= 0.02 + 1e-6
        assert t.s[hi] - zs <= 2.0 + 1e-6
    # 닫힌 고리 (끝이 곡선) 에는 도킹 구역이 없거나 곡선 밖에만
    loop = next(t for t in trajectories_from_config(CFG, GEOM.kappa_max) if t.name == "loop")
    tr = make_tracker("lqi_dock", loop, GEOM, CFG)
    for (lo, hi), zs in zip(loop.segment_ranges, tr.dock_start_s):
        if zs is not None:
            i = int(np.searchsorted(loop.s, zs - 1e-9))
            assert np.max(np.abs(loop.kappa[i:hi + 1])) < 0.1


def test_g2_curvature_is_continuous():
    g1 = trajectories_from_config(CFG, GEOM.kappa_max)
    cfg2 = {**CFG, "path_gen": {**(CFG.get("path_gen") or {}), "continuity": "g2"}}
    g2 = trajectories_from_config(cfg2, GEOM.kappa_max)
    for a, b in zip(g1, g2):
        assert a.name == b.name
        for (lo, hi), (lo2, hi2) in zip(a.segment_ranges, b.segment_ranges):
            ja = np.max(np.abs(np.diff(a.kappa[lo:hi + 1])))
            jb = np.max(np.abs(np.diff(b.kappa[lo2:hi2 + 1])))
            assert jb < 0.05, (a.name, jb)
            assert jb <= ja + 1e-9
        for wx, wy, _ in b.waypoints:
            assert np.min(np.hypot(b.x - wx, b.y - wy)) < 0.03


def test_ilc_reduces_repeated_error():
    t = next(t for t in trajectories_from_config(CFG, GEOM.kappa_max) if t.name == "s_curve")
    kw = ilc_settings(CFG)
    ff, rms = None, []
    for _ in range(5):
        log, err, row = _run("stanley", t, bias=0.03, ff=ff)
        assert row["completed"]
        rms.append(row["cte_rms_m"])
        ff = ilc_update(t, log, err, ff, **kw)
    assert rms[-1] < 0.4 * rms[0], rms
    assert np.max(np.abs(ff)) <= kw["ff_limit_rad"] + 1e-9


def test_disturbed_model_noise_and_bias():
    d = disturbance_settings(CFG)
    a = DisturbedForklift(GEOM, VehicleState(0, 0, 0, 0, 0), seed=1, **d)
    b = DisturbedForklift(GEOM, VehicleState(0, 0, 0, 0, 0), seed=1, **d)
    for _ in range(300):
        a.step(0.5, 0.0, 1 / 60)
        b.step(0.5, 0.0, 1 / 60)
    assert a.state().x == b.state().x                       # 같은 seed 면 같은 결과
    tr = a.true_state()
    # 조향 0 명령에도 바퀴 치우침 · 곡률 치우침으로 왼쪽으로 돌고, 측정값은 참값과 조금 다름
    assert tr.heading > 0.01 and tr.y > 0.0
    assert a.state().x != tr.x
