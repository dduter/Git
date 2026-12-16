"""forklift_nav: Isaac Sim 없이 도는 확인 (지도 읽기, 차체 외곽, Hybrid A*, 팔레트 진입 자세, 속도 PID, 기구학 주행).

  python3 -m pytest -q isaacsim/scene/forklift_nav/tests
"""
from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.append(str(SCENE_DIR))

from forklift_nav import nav_task as nt  # noqa: E402
from forklift_nav.hybrid_astar import HybridAStar, PlannerConfig  # noqa: E402
from forklift_nav.occupancy import Footprint, OccupancyGrid, footprint_clearance, footprint_free  # noqa: E402
from forklift_nav.speed_pid import SpeedPID  # noqa: E402


@pytest.fixture(scope="module")
def cfg():
    return nt.load_config()


@pytest.fixture(scope="module")
def zones():
    return nt.load_facility()


def test_amr_map_orientation(cfg):
    amr = nt.load_map_yaml(nt.repo_path(cfg["map"]["yaml"]))
    assert amr.occ.shape == (560, 864)                # 2026-12-16 북쪽 4 m 확장 맵 (43.2 x 28 m)
    assert amr.resolution == pytest.approx(0.05)
    x0, y0, x1, y1 = amr.bounds
    assert (x1, y1) == pytest.approx((43.2, 28.0))
    ix, iy = amr.cell_of(np.array([0.2, 20.0, 27.6]), np.array([12.0, 10.0, 8.0]))
    assert amr.occ[iy[0], ix[0]]          # 서쪽 벽
    assert not amr.occ[iy[1], ix[1]]      # 청정 홀 가운데 (지게차 기본 자리 근처)
    assert amr.occ[iy[2], ix[2]]          # 가운데 벽 (문 아닌 곳)


def test_scene_obstacles_fill_doors_and_pallets(cfg, zones):
    amr, grid, added = nt.planning_grid(cfg, zones, ["a", "b"])
    for name in ("pallet_a", "pallet_b", "clean_auto_door", "quarantine_auto_door"):
        assert added[name] > 0, name
    load_a = zones["pallet_zones"]["load_a"]["center_xy"]          # 확장 맵에서 (13.6, 22.45)
    ix, iy = grid.cell_of(np.array([27.6, float(load_a[0])]), np.array([15.6, float(load_a[1])]))
    assert not amr.occ[iy[0], ix[0]] and grid.occ[iy[0], ix[0]]    # AMR 지도는 문을 비워 둠
    assert not amr.occ[iy[1], ix[1]] and grid.occ[iy[1], ix[1]]    # 팔레트 A
    _, grid_none, _ = nt.planning_grid(cfg, zones, [])
    assert not grid_none.occ[iy[1], ix[1]]


def test_disc_cover_is_conservative():
    occ = np.zeros((200, 200), bool)
    occ[90:110, 90:110] = True
    grid = OccupancyGrid(occ, 0.05, (0.0, 0.0))
    fp = Footprint(margin_m=0.1)
    rng = np.random.default_rng(0)
    xs, ys, ths = rng.uniform(1, 9, 400), rng.uniform(1, 9, 400), rng.uniform(-math.pi, math.pi, 400)
    ok = footprint_free(grid, fp, xs, ys, ths)
    clr = footprint_clearance(grid, fp, xs, ys, ths, step=0.05)
    assert ok.any() and (~ok).any()
    # 원 덮개가 비었다고 한 자세는 실제 사각형도 여유(margin) 만큼 떨어져 있어야 함 (격자 반 칸 오차)
    assert np.all(clr[ok] >= fp.margin_m - 0.03)


def _corridor(gap_m: float) -> OccupancyGrid:
    """가로 20 x 세로 12 m, 가운데 y=6 에 벽, 벽에 gap_m 폭 틈."""
    res = 0.05
    occ = np.zeros((240, 400), bool)
    occ[:, :2] = occ[:, -2:] = True
    occ[:2, :] = occ[-2:, :] = True
    occ[115:125, :] = True
    a = int((10.0 - gap_m / 2) / res)
    b = int((10.0 + gap_m / 2) / res)
    occ[115:125, a:b] = False
    return OccupancyGrid(occ, res, (0.0, 0.0))


def test_planner_respects_body_width(cfg):
    geom = nt.geometry(cfg)
    fp = Footprint(margin_m=0.1)
    pc = PlannerConfig(kappa_max=0.7 * geom.kappa_max, max_time_s=20.0, max_expansions=60000)
    start, goal = (10.0, 2.5, math.pi / 2), (10.0, 9.5, math.pi / 2)
    narrow = HybridAStar(_corridor(1.2), fp, pc).plan(start, goal)       # 차 폭 1.13 + 여유 0.2 보다 좁음
    assert not narrow.found
    wide = HybridAStar(_corridor(2.4), fp, pc).plan(start, goal)
    assert wide.found
    d = wide.dense
    grid = _corridor(2.4)
    assert np.all(footprint_clearance(grid, fp, d[:, 0], d[:, 1], d[:, 2]) >= fp.margin_m - 0.06)


def test_planner_uses_reverse_when_goal_is_behind(cfg):
    geom = nt.geometry(cfg)
    occ = np.zeros((200, 300), bool)
    occ[:, :2] = occ[:, -2:] = occ[:2, :] = occ[-2:, :] = True
    grid = OccupancyGrid(occ, 0.05, (0.0, 0.0))
    pc = PlannerConfig(kappa_max=0.7 * geom.kappa_max, max_time_s=20.0)
    plan = HybridAStar(grid, Footprint(), pc).plan((7.0, 5.0, 0.0), (4.0, 5.0, 0.0))   # 3 m 뒤, 같은 방향
    assert plan.found
    assert -1 in plan.dirs


def test_dock_pose_standoff(cfg, zones):
    geom, fp = nt.geometry(cfg), nt.footprint_from_config(cfg)
    d = nt.dock_poses(zones, "a", geom, fp, cfg)
    cx, cy = zones["pallet_zones"]["load_a"]["center_xy"]
    half = zones["pallet_zones"]["pallet_size_m"][0] / 2.0
    assert d["heading"] == pytest.approx(math.pi / 2)
    tip_y = d["pre_dock"][1] + fp.front_m
    assert (cy - half) - tip_y == pytest.approx(cfg["dock"]["standoff_m"], abs=1e-9)
    assert d["pre_dock"][1] - d["approach"][1] == pytest.approx(cfg["dock"]["run_in_m"])
    stop = nt.insert_stop_ahead_m(cfg, geom)                  # 운전석(cab) 충돌 형상이 있으면 팔레트 앞면이 그 앞에서 멈춤
    ahead = geom.fork_ahead_of_ref_m if stop is None else max(geom.fork_ahead_of_ref_m, stop + half)
    assert d["engaged"][1] + ahead == pytest.approx(cy)
    if stop is not None:                                      # 포크는 팔레트에 0.9 m 넘게 들어감 (1.36 m 중)
        assert (d["engaged"][1] + fp.front_m) - (cy - half) > 0.9


def test_speed_pid_removes_slip_error():
    pid = SpeedPID(kp=0.6, ki=0.4, kd=0.0)
    v, dt, slip = 0.0, 1.0 / 60.0, 0.15
    for _ in range(int(20.0 / dt)):
        wheel = pid.update(0.5, v, 0.0, dt)
        v += (wheel * (1.0 - slip) - v) * min(1.0, dt / 0.25)
    assert v == pytest.approx(0.5, abs=0.01)
    assert pid.update(0.0, v, 0.0, dt) == 0.0 and pid.i_term == 0.0


def test_end_to_end_kinematic(cfg, zones, tmp_path):
    from forklift_nav.run_cpu import main

    rc = main(["--pallets", "ab", "--target", "b", "--seed", "4", "--trials", "2", "--no-plots", "--no-viewer",
               "--out", str(tmp_path)])
    import json

    rows = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    assert rc == 0, rows
    for r in rows:
        assert r["completed"]
        assert r["clearance_min_m"] > 0.2
        assert r["actual_clearance_min_m"] > 0.1
        assert abs(r["dock_lateral_err_m"]) < 0.03
        assert abs(r["dock_heading_err_deg"]) < 1.5


def test_controller_comparison_same_start(cfg, zones, tmp_path):
    # --controllers stanley lqi: 같은 계획 · 출발 자세로 둘 다 돌고, summary.md 끝에 제어기별 표
    from forklift_nav.run_cpu import main

    rc = main(["--pallets", "ab", "--target", "a", "--seed", "4", "--trials", "1", "--no-plots", "--no-viewer",
               "--controllers", "stanley", "lqi", "--out", str(tmp_path)])
    import json

    rows = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    assert rc == 0, rows
    assert [r["controller"] for r in rows] == ["stanley+pid", "lqi+pid"]
    assert [r["trial"] for r in rows] == ["trial_00_stanley", "trial_00_lqi"]
    assert rows[0]["start"] == rows[1]["start"] and rows[0]["plan_length_m"] == rows[1]["plan_length_m"]
    for r in rows:
        assert r["completed"]
        assert abs(r["dock_lateral_err_m"]) < 0.03
        assert abs(r["dock_heading_err_deg"]) < 1.5
    assert (tmp_path / "trial_00_lqi.csv").is_file()
    assert "## 제어기별" in (tmp_path / "summary.md").read_text(encoding="utf-8")


def test_smooth_g2_keeps_clearance_or_falls_back(cfg, zones):
    # --smooth: 곡률이 이어지는 궤적. 차체 여유가 모자라면 g1 로 되돌림
    import copy

    c2 = copy.deepcopy(cfg)
    c2.setdefault("path_gen", {})["continuity"] = "g2"
    for seed in (1, 2, 3):
        g1 = nt.prepare(cfg, zones, pallets=["a", "b"], target="a", seed=seed, log=lambda *a: None)
        g2 = nt.prepare(c2, zones, pallets=["a", "b"], target="a", seed=seed, log=lambda *a: None)
        assert g1["continuity"] == "g1"
        assert g2["continuity"] in ("g1", "g2")
        assert g2["start"] == g1["start"]
        if g2["continuity"] == "g2":
            t1, t2 = g1["traj"], g2["traj"]
            for (lo, hi), (lo2, hi2) in zip(t1.segment_ranges, t2.segment_ranges):
                assert np.max(np.abs(np.diff(t2.kappa[lo2:hi2 + 1]))) <= np.max(np.abs(np.diff(t1.kappa[lo:hi + 1]))) + 1e-9
            assert g2["clearance_min_m"] >= min(0.10, g1["clearance_min_m"]) - 1e-9


def test_new_controllers_and_disturbance(cfg, zones, tmp_path):
    # mpc · lqi_dock 이 같은 출발로 완주하고, --disturb 면 참값으로 지표를 셈
    from forklift_nav.run_cpu import main
    import json

    rc = main(["--pallets", "ab", "--target", "a", "--seed", "4", "--trials", "1", "--no-plots", "--no-viewer",
               "--controllers", "mpc", "lqi_dock", "--disturb", "--out", str(tmp_path)])
    rows = json.loads((tmp_path / "summary.json").read_text(encoding="utf-8"))
    assert rc == 0, rows
    assert [r["controller"] for r in rows] == ["mpc+pid", "lqi_dock+pid"]
    for r in rows:
        assert r["completed"]
        assert abs(r["dock_lateral_err_m"]) < 0.05
        assert abs(r["dock_heading_err_deg"]) < 5.0


def test_map_viewer_draws_offscreen(cfg, zones, tmp_path):
    """지도 창: 창 없이 메시지를 넣어 그림을 만들고, 지게차가 그려진 자리와 끝 그림 저장을 확인."""
    cv2 = pytest.importorskip("cv2")
    sys.path.append(str(Path(nt.FEATURE_DIR)))
    import json

    import map_viewer
    from forklift_nav import viewer_link

    v = map_viewer.Viewer()

    class FakeStdin:
        def write(self, s):
            for line in s.splitlines():
                if line.strip():
                    v.handle(json.loads(line))

        def flush(self):
            pass

        def close(self):
            v.handle({"type": "eof"})

    class FakeProc:
        stdin = FakeStdin()

        def poll(self):
            return None

    link = viewer_link.ViewerLink(enabled=False)
    link.proc = FakeProc()
    prep = nt.prepare(cfg, zones, pallets=["a", "b"], target="a", start=(20.0, 8.0, math.pi), log=lambda *a: None)
    link.scene(prep["amr"], prep["grid"], prep["footprint"], prep["geom"], tmp_path, scale=1.0)
    link.trial("t0", prep)
    from forklift_b.path_tracking.trackers import TrackerCommand
    from forklift_b.path_tracking.vehicle_model import VehicleState

    st = VehicleState(20.0, 8.0, math.pi, 0.0, 0.0)
    cmd = TrackerCommand(0.1, 0.0, 0.0, "TRACK", 0, False, (18.6, 8.0), (18.6, 8.0), 0.0, 0.0)
    link.state(0.0, st, cmd)
    link.end(tmp_path / "t0_map.png", "[done] test")
    link.close()
    img = v.frame()
    assert img.shape == (560 + map_viewer.PANEL_H, 864, 3)
    u, w = v.px(20.0, 8.0)
    assert tuple(int(c) for c in img[w + 6, u + 6]) != (255, 255, 255)   # 차체 칠 (흰 바탕이 아님)
    assert v.finished and (tmp_path / "t0_map.png").is_file()
    assert v.path_error(v.state)[0] == pytest.approx(0.0, abs=0.03)
