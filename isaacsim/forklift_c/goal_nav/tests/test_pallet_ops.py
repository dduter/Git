"""팔레트 작업 임무 (pallet_ops.py) CPU 시험: 작은 격자 + 기구학 모델로 포크 넣기 · 들기 · 옮기기 · 내리기 · 빼기 (Isaac Sim 없이).

  python3 -m pytest -q isaacsim/forklift_c/goal_nav/tests
"""
from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[3]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_c.goal_nav import nav_config as nc  # noqa: E402
from forklift_c.goal_nav import pallet_ops as po  # noqa: E402
from forklift_c.goal_nav.destinations import pose_destination  # noqa: E402
from forklift_c.goal_nav.forklift_c_model import origin_from_ref, spec_from_config  # noqa: E402
from forklift_c.goal_nav.goal_navigator import GoalNavigator, escape_start  # noqa: E402
from forklift_nav import nav_task as nt  # noqa: E402
from forklift_nav.occupancy import OccupancyGrid, footprint_clearance, footprint_free  # noqa: E402
from forklift_nav.run_cpu import PidKinematicPlant  # noqa: E402
from forklift_nav.speed_pid import pid_from_config  # noqa: E402
from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState  # noqa: E402

PALLET = 1.36
ZONES = {"pallet_zones": {"pallet_size_m": [PALLET, PALLET]}}


def open_grid(w_m=30.0, h_m=20.0, res=0.05, boxes=()):
    occ = np.zeros((int(h_m / res), int(w_m / res)), bool)
    occ[0, :] = occ[-1, :] = True
    occ[:, 0] = occ[:, -1] = True
    grid = OccupancyGrid(occ, res, (0.0, 0.0))
    for b in boxes:
        grid.fill_rect(*b)
    return grid


def make_world(grid, start, dt=0.05):
    cfg = nc.load_config()
    cfg = dict(cfg, planner=dict(cfg["planner"], max_time_s=20.0))
    geom = nt.geometry(cfg)
    fp = nt.footprint_from_config(cfg)
    model = spec_from_config(cfg)
    h = po.ForkHandling()
    fp_loaded = po.loaded_footprint(fp, h, model.ref_ahead_of_origin_m, PALLET)
    navs = {lo: GoalNavigator(cfg, grid=grid, amr=grid, footprint=f, geom=geom, destinations={}, controller="lqi", dt=dt,
                              threaded=False, log=lambda *a, **k: None) for lo, f in ((False, fp), (True, fp_loaded))}
    runner = po.MissionRunner(navs, h, model.ref_ahead_of_origin_m, geom.steer_limit_rad, log=lambda *a, **k: None)
    kin = KinematicForklift(geom, VehicleState(start[0], start[1], start[2], 0.0, 0.0))
    plant = PidKinematicPlant(kin, dt, pid_from_config(cfg))
    return cfg, model, fp, fp_loaded, h, runner, plant


def pallet_box(xy, half=PALLET / 2 + 0.05):
    return (xy[0] - half, xy[1] - half, xy[0] + half, xy[1] + half)


def test_loaded_footprint_reaches_the_pallet_end():
    cfg = nc.load_config()
    fp = nt.footprint_from_config(cfg)
    model = spec_from_config(cfg)
    h = po.ForkHandling()
    lf = po.loaded_footprint(fp, h, model.ref_ahead_of_origin_m, PALLET)
    assert lf.front_m == pytest.approx(h.hold_x_m + PALLET / 2 - model.ref_ahead_of_origin_m)
    assert lf.front_m > fp.front_m and lf.rear_m == fp.rear_m and lf.half_width_m >= PALLET / 2
    # 실은 팔레트 가까운 면이 캐리지 앞면 (x 0.821) 보다 앞, 포크 끝 (1.867) 은 팔레트 안
    assert h.hold_x_m - PALLET / 2 > 0.821 and h.hold_x_m + PALLET / 2 > h.fork_tip_x_m
    assert po.handling_from_config({"hold_x_m": 1.6, "unknown": 3}).hold_x_m == 1.6


def test_pickup_and_drop_destinations_put_the_pallet_on_the_forks():
    cfg = nc.load_config()
    fp = nt.footprint_from_config(cfg)
    model = spec_from_config(cfg)
    h = po.ForkHandling()
    xy = (10.0, 10.0)
    pick = po.pickup_destination("p", xy, "+x", cfg, ZONES, fp.front_m)
    drop = po.drop_destination("d", xy, "+x", cfg, ZONES, h, model.ref_ahead_of_origin_m)
    # pickup: 포크 끝이 팔레트 앞면에서 standoff 만큼
    tip = pick.final[0] + fp.front_m
    assert xy[0] - PALLET / 2 - tip == pytest.approx(float(cfg["dock"]["standoff_m"]))
    # drop: 실은 팔레트 가운데 (원점 + hold_x) 가 목표 위
    ox, _ = origin_from_ref(model, drop.final[0], drop.final[1], drop.final[2])
    assert ox + h.hold_x_m == pytest.approx(xy[0])
    assert pick.approach[0] < pick.final[0] and drop.approach[0] < drop.final[0]


def test_exchange_mission_moves_a_pallet_and_returns_home():
    src, dst = (20.0, 6.0), (20.0, 14.0)
    home = (8.0, 10.0, 0.0)
    grid = open_grid()
    occ0 = grid.occ.copy()
    cfg, model, fp, fp_loaded, h, runner, plant = make_world(grid, home)
    pallets = {"src": src}

    def sync():
        grid.occ[...] = occ0
        for xy in pallets.values():
            grid.fill_rect(*pallet_box(xy))
        grid._dist = None

    sync()
    pick = po.pickup_destination("src", src, "+x", cfg, ZONES, fp.front_m)
    drop = po.drop_destination("dst", dst, "+x", cfg, ZONES, h, model.ref_ahead_of_origin_m)
    runner.add("EXCHANGE", po.exchange_steps(pick, drop, pose_destination(home, "home"), h, PALLET,
                                             pick_event="PICK", drop_event="DROP"), grade="A")
    dt, t, lift, carried, rel, events = 0.05, 0.0, 0.0, None, None, []
    while runner.busy and t < 400.0:
        st = plant.state()
        out = runner.step(st, t, lift, dt)
        lift += max(-0.3 * dt, min(0.3 * dt, out.lift_target - lift))
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        ox, oy = origin_from_ref(model, st.x, st.y, st.heading)
        c, s = math.cos(st.heading), math.sin(st.heading)
        if carried is not None:
            carried = (ox + rel[0] * c - rel[1] * s, oy + rel[0] * s + rel[1] * c)
        for ev in runner.pop_events():
            events.append(ev)
            if ev["event"] == "PICK":
                carried = pallets.pop("src")
                dx, dy = carried[0] - ox, carried[1] - oy
                rel = (dx * c + dy * s, -dx * s + dy * c)
                assert rel[0] == pytest.approx(h.hold_x_m, abs=0.05) and abs(rel[1]) < 0.05
                assert lift < 0.05                            # 포크를 넣을 때는 리프트 0
                sync()
            elif ev["event"] == "DROP":
                assert lift < 0.02
                assert math.hypot(carried[0] - dst[0], carried[1] - dst[1]) < 0.15
                assert ev["drop_xy"] == list(dst)
                pallets["dst"], carried = carried, None
                sync()
        t += dt
    kinds = [e["event"] for e in events]
    assert kinds == ["PICK", "DROP", po.DONE], (kinds, runner.failed)
    assert runner.completed == ["EXCHANGE"] and not runner.failed
    st = plant.state()
    assert math.hypot(st.x - home[0], st.y - home[1]) < 0.4
    assert all(e.get("grade") == "A" for e in events)          # 임무 정보가 알림에 붙음


def test_arc_escape_leaves_a_pocket_that_straight_backing_cannot():
    # 포크 쪽에 팔레트, 차체 뒤에 다른 더미: 곧게는 원판 덮개가 어느 쪽으로도 비지 않음
    cfg = nc.load_config()
    fp = nt.footprint_from_config(cfg)
    geom = nt.geometry(cfg)
    x, y, th = 15.0, 10.0, math.pi
    front = x - fp.front_m - 0.30                              # 포크 끝 앞 0.30 m 에 팔레트
    rear = x + fp.rear_m + 0.55                                # 차체 뒤 0.55 m 에 더미 (차체 옆으로 0.4 m 걸침)
    grid = open_grid(boxes=[(front - PALLET, y - 0.68, front, y + 0.68), (rear, y + 0.30, rear + 1.4, y + 1.7)])
    start = (x, y, th)
    assert not footprint_free(grid, fp, *start)[0]
    assert escape_start(grid, fp, start, max_m=2.5) is None
    res = po.arc_escape(grid, fp, start, geom.wheelbase_m, geom.steer_limit_rad, max_m=4.0)
    assert res is not None
    dist, d, delta, end = res
    assert d == -1 and 0.0 < dist <= 4.0 and abs(delta) > 0.0
    assert footprint_free(grid, fp, *end)[0]
    assert footprint_clearance(grid, fp, *end)[0] > 0.0


def test_runner_holds_without_timing_out_and_fails_cleanly():
    grid = open_grid()
    cfg, model, fp, fp_loaded, h, runner, plant = make_world(grid, (5.0, 10.0, 0.0))
    runner.add("PARK", [po.Step(po.GOTO, dest=pose_destination((14.0, 10.0, 0.0), "east"))])
    st = plant.state()
    for k in range(200):                                       # 비상 정지 · 문 앞 대기: 명령 0, 실패하지 않음
        out = runner.step(st, k * 0.05, 0.0, 0.05, hold=True)
        assert out.v_cmd == 0.0
    assert runner.busy and not runner.failed
    # 갈 수 없는 목적지 (격자 밖) -> MISSION_FAILED 하나, 줄은 비움
    runner.abort(10.0, "시험")
    runner.add("BAD", [po.Step(po.GOTO, dest=pose_destination((100.0, 10.0, 0.0), "outside"))])
    runner.add("NEXT", [po.Step(po.LIFT, height=0.1)])
    t = 10.0
    events = []
    while runner.busy and t < 40.0:
        out = runner.step(plant.state(), t, 0.0, 0.05)
        events += runner.pop_events()
        t += 0.05
        if any(e["event"] == po.FAILED for e in events):
            runner.abort(t, "다른 임무 실패")
    assert any(e["event"] == po.FAILED and e["mission"] == "BAD" for e in events)
    assert not runner.busy and "NEXT" not in runner.completed


def test_replan_around_a_robot_that_stops_in_the_path():
    grid = open_grid()
    occ0 = grid.occ.copy()
    cfg, model, fp, fp_loaded, h, runner, plant = make_world(grid, (5.0, 10.0, 0.0))
    runner.add("PARK", [po.Step(po.GOTO, dest=pose_destination((24.0, 10.0, 0.0), "east"))])
    dt, t, replanned, events = 0.05, 0.0, False, []
    robot = (14.0, 10.0)                                         # 경로 한가운데에 선 다른 로봇
    while runner.busy and t < 200.0:
        st = plant.state()
        path = runner.path_ahead(st, 6.0)
        if not replanned and path is not None and path.size:
            if np.min(np.hypot(path[:, 0] - robot[0], path[:, 1] - robot[1])) < 1.2:
                grid.fill_rect(robot[0] - 0.45, robot[1] - 0.45, robot[0] + 0.45, robot[1] + 0.45)
                assert runner.replan(t)
                replanned = True
        out = runner.step(st, t, 0.0, dt)
        events += runner.pop_events()
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        if replanned:                                            # 다시 계획한 경로는 로봇을 피함
            assert math.hypot(st.x - robot[0], st.y - robot[1]) > 0.45 + fp.half_width_m - 0.05
        t += dt
    assert replanned and runner.completed == ["PARK"] and not runner.failed, (runner.failed, [e["event"] for e in events])
    assert not runner.replan(t)                                  # 끝난 뒤에는 다시 계획할 것이 없음
    grid.occ[...] = occ0
