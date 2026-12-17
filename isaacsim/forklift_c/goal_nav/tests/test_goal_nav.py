"""goal_nav CPU 시험 (Isaac Sim 없이): 애커먼 · 바퀴 속도, 명령 해석, 목적지 자세, 상태 기계 (작은 빈 격자 + 기구학 모델).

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
from forklift_c.goal_nav.command_link import parse_command  # noqa: E402
from forklift_c.goal_nav.destinations import load_destinations, pose_destination, resolve_heading  # noqa: E402
from forklift_c.goal_nav.forklift_c_model import (  # noqa: E402
    ForkliftCSpec, ackermann_angles, bicycle_steer_from_joints, max_bicycle_steer, origin_from_ref, ref_from_origin,
    steer_joint_targets, wheel_rates,
)
from forklift_c.goal_nav.goal_navigator import GoalNavigator, escape_start  # noqa: E402
from forklift_nav import nav_task as nt  # noqa: E402
from forklift_nav.occupancy import OccupancyGrid, footprint_free  # noqa: E402
from forklift_nav.run_cpu import PidKinematicPlant  # noqa: E402
from forklift_nav.speed_pid import pid_from_config  # noqa: E402
from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState  # noqa: E402

SPEC = ForkliftCSpec()


# ---------------- 기하 · 애커먼 ----------------
def test_ackermann_turn_center_on_front_axle():
    assert ackermann_angles(SPEC, 0.0) == (0.0, 0.0)
    d = 0.3
    a_l, a_r = ackermann_angles(SPEC, d)
    assert a_l < 0.0 and a_r < 0.0                 # 뒷바퀴 조향: 왼쪽으로 돌 때 바퀴는 시계 방향으로 꺾임
    assert abs(a_l) > abs(a_r)                     # 안쪽 (왼쪽) 이 더 꺾임
    L = SPEC.wheelbase_m
    R = L / math.tan(d)                            # 회전 중심 (0, R) 은 앞바퀴 축 연장선 위
    for phi, y in ((a_l, SPEC.kingpin_half_m), (a_r, -SPEC.kingpin_half_m)):
        assert math.isclose(math.tan(-phi), L / (R - y), rel_tol=1e-9)


def test_steer_inverse_and_limit():
    for d in (-0.6, -0.2, 0.0, 0.15, 0.5):
        ql, qr = steer_joint_targets(SPEC, d)
        assert math.isclose(bicycle_steer_from_joints(SPEC, ql, qr), d, abs_tol=1e-9)
    dmax = max_bicycle_steer(SPEC)
    assert 0.6 < dmax < 0.7
    ql, qr = steer_joint_targets(SPEC, dmax)
    assert math.isclose(max(abs(ql), abs(qr)), SPEC.steer_joint_limit_rad, rel_tol=1e-9)


def test_wheel_rates_match_rigid_motion():
    straight = wheel_rates(SPEC, 0.5, 0.0)
    assert math.isclose(straight["front_left"], 0.5 / SPEC.front_wheel_radius_m, rel_tol=1e-12)
    assert math.isclose(straight["rear_right"], 0.5 / SPEC.rear_wheel_radius_m, rel_tol=1e-12)
    v, d = 0.6, 0.35
    L = SPEC.wheelbase_m
    w = v * math.tan(d) / L
    r = wheel_rates(SPEC, v, d)
    vl = r["front_left"] * SPEC.front_wheel_radius_m
    vr = r["front_right"] * SPEC.front_wheel_radius_m
    assert math.isclose((vr - vl) / (2.0 * SPEC.front_track_half_m), w, rel_tol=1e-9)
    R = L / math.tan(d)
    phis = ackermann_angles(SPEC, d)
    ox = SPEC.rear_wheel_x_m - SPEC.kingpin_x_m
    for name, y_p, y_w, phi in (("rear_left", SPEC.kingpin_half_m, SPEC.rear_wheel_half_m, phis[0]),
                                ("rear_right", -SPEC.kingpin_half_m, -SPEC.rear_wheel_half_m, phis[1])):
        oy = y_w - y_p
        cx = -L + ox * math.cos(phi) - oy * math.sin(phi)
        cy = y_p + ox * math.sin(phi) + oy * math.cos(phi)
        assert math.isclose(r[name] * SPEC.rear_wheel_radius_m, w * math.hypot(cx, cy - R), rel_tol=1e-4)


def test_origin_ref_round_trip():
    ox, oy = origin_from_ref(SPEC, 3.0, 4.0, 0.7)
    assert np.allclose(ref_from_origin(SPEC, ox, oy, 0.7), (3.0, 4.0))


def test_config_uses_forklift_c_geometry():
    cfg = nc.load_config()
    geom = nt.geometry(cfg)
    fp = nt.footprint_from_config(cfg)
    assert math.isclose(geom.wheelbase_m, SPEC.wheelbase_m, rel_tol=1e-9)
    assert geom.steer_limit_rad <= max_bicycle_steer(SPEC) + 1e-12
    assert math.isclose(fp.front_m, SPEC.body_front_x_m - SPEC.front_axle_x_m, rel_tol=1e-9)
    assert math.isclose(fp.rear_m, SPEC.front_axle_x_m - SPEC.body_rear_x_m, rel_tol=1e-9)
    assert math.isclose(geom.fork_ahead_of_ref_m, SPEC.fork_center_x_m - SPEC.front_axle_x_m, rel_tol=1e-9)


# ---------------- 명령 ----------------
@pytest.mark.parametrize("text, want", [
    ("load_a", {"cmd": "goto", "goal": "load_a"}),
    ("goto load_b", {"cmd": "goto", "goal": "load_b"}),
    ("queue storage_a1", {"cmd": "queue", "goal": "storage_a1"}),
    ("pose 20 6 90", {"cmd": "goto", "pose": [20.0, 6.0, 90.0]}),
    ("20,6,90", {"cmd": "goto", "pose": [20.0, 6.0, 90.0]}),
    ("stop", {"cmd": "stop"}),
    ("cancel", {"cmd": "stop"}),
    ("cancel job-1", {"cmd": "cancel", "id": "job-1"}),
    ('{"cmd": "cancel", "id": "x"}', {"cmd": "cancel", "id": "x"}),
    ("list", {"cmd": "list"}),
    ('{"goal": "home", "id": "x"}', {"cmd": "goto", "goal": "home", "id": "x"}),
    ("", {}),
])
def test_parse_command(text, want):
    assert parse_command(text) == want


@pytest.mark.parametrize("text", ["goto", "pose load_a", "load_a now please", "[1, 2]"])
def test_parse_command_rejects(text):
    with pytest.raises(ValueError):
        parse_command(text)


# ---------------- 목적지 ----------------
def test_destinations_from_facility_zones():
    cfg = nc.load_config()
    zones = nt.load_facility()
    geom = nt.geometry(cfg)
    fp = nt.footprint_from_config(cfg)
    dests = load_destinations(cfg, zones, fork_ahead_m=geom.fork_ahead_of_ref_m, front_m=fp.front_m)
    assert {"home", "load_a", "load_b", "storage_a1", "storage_b3", "storage_q1", "storage_q2"} <= set(dests)
    a = dests["load_a"]
    cx, cy = zones["pallet_zones"]["load_a"]["center_xy"]
    half = 0.5 * float(zones["pallet_zones"]["pallet_size_m"][0])
    assert a.kind == "pickup" and math.isclose(a.final[2], resolve_heading(zones, "+y"))
    assert math.isclose(a.final[0], cx, abs_tol=1e-9)
    assert math.isclose((cy - half) - (a.final[1] + fp.front_m), float(cfg["dock"]["standoff_m"]), abs_tol=1e-9)
    assert math.isclose(a.final[1] - a.approach[1], float(cfg["dock"]["run_in_m"]), abs_tol=1e-9)
    s = dests["storage_a1"]
    sx, sy = zones["storage_zones"]["A"]["floor_slot_markers_xy"][2]
    d = geom.fork_ahead_of_ref_m
    assert np.allclose((s.final[0] + d * math.cos(s.final[2]), s.final[1] + d * math.sin(s.final[2])), (sx, sy))
    assert math.isclose(s.final[1] - s.approach[1], float(cfg["dock"]["run_in_m"]), abs_tol=1e-9)
    q = dests["storage_q1"]
    assert math.isclose(q.final[1] - q.approach[1], 1.5, abs_tol=1e-9)             # 목적지마다 run_in_m
    h = dests["home"]
    hx, hy = zones["robots"]["forklift_b"]["home_xy"]
    assert h.kind == "park" and h.approach is None and np.allclose(h.final[:2], (hx, hy))


# ---------------- 상태 기계 ----------------
def open_grid(w_m=30.0, h_m=20.0, res=0.05, boxes=()):
    occ = np.zeros((int(h_m / res), int(w_m / res)), bool)
    occ[0, :] = occ[-1, :] = True
    occ[:, 0] = occ[:, -1] = True
    grid = OccupancyGrid(occ, res, (0.0, 0.0))
    for b in boxes:
        grid.fill_rect(*b)
    return grid


def make_nav(grid, dests, start, dt=0.05):
    cfg = nc.load_config()
    cfg = dict(cfg, planner=dict(cfg["planner"], max_time_s=20.0))
    geom = nt.geometry(cfg)
    fp = nt.footprint_from_config(cfg)
    model = KinematicForklift(geom, VehicleState(start[0], start[1], start[2], 0.0, 0.0))
    plant = PidKinematicPlant(model, dt, pid_from_config(cfg))
    nav = GoalNavigator(cfg, grid=grid, amr=grid, footprint=fp, geom=geom, destinations=dests, controller="lqi", dt=dt,
                        threaded=False, log=lambda *a, **k: None)
    return nav, plant, fp


def run(nav, plant, dt=0.05, t_end=120.0, until=None):
    t, evs = 0.0, []
    while t < t_end:
        st = plant.state()
        out = nav.step(st, t)
        evs += nav.drain_events()
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        t += dt
        if until is not None and until(evs, st):
            break
        if until is None and nav.idle:
            break
    return evs


def test_navigator_drives_to_named_pose():
    grid = open_grid()
    dests = {"east": pose_destination((16.0, 10.0, 0.0), "east")}
    nav, plant, _ = make_nav(grid, dests, (5.0, 10.0, 0.0))
    reply = nav.submit({"cmd": "goto", "goal": "east"})
    assert reply["ok"] and reply["goal"] == "east"
    evs = run(nav, plant)
    kinds = [e["event"] for e in evs]
    assert "planned" in kinds and kinds[-1] == "arrived", kinds
    pe = evs[-1]["pose_err"]
    assert abs(pe["lateral_m"]) < 0.10 and abs(pe["along_m"]) < 0.15 and abs(pe["heading_deg"]) < 3.0
    assert evs[-1]["_log"] is not None and evs[-1]["_prep"]["traj"].n > 10


def test_navigator_rejects_unknown_and_preempts():
    grid = open_grid()
    dests = {"east": pose_destination((20.0, 10.0, 0.0), "east"), "back": pose_destination((6.0, 10.0, 0.0), "back")}
    nav, plant, _ = make_nav(grid, dests, (5.0, 10.0, 0.0))
    assert not nav.submit({"cmd": "goto", "goal": "nowhere"})["ok"]
    nav.submit({"cmd": "goto", "goal": "east", "id": "first"})
    evs = run(nav, plant, until=lambda evs, st: st.v > 0.3)
    nav.submit({"cmd": "goto", "goal": "back", "id": "second"})
    evs += run(nav, plant)
    by_id = [(e["id"], e["event"]) for e in evs]
    assert ("first", "preempted") in by_id
    assert ("second", "stopping") in by_id
    assert by_id[-1] == ("second", "arrived"), by_id


def test_queue_runs_in_order_and_stop_clears():
    grid = open_grid()
    dests = {"a": pose_destination((12.0, 10.0, 0.0), "a"), "b": pose_destination((18.0, 10.0, 0.0), "b")}
    nav, plant, _ = make_nav(grid, dests, (5.0, 10.0, 0.0))
    nav.submit({"cmd": "queue", "goal": "a", "id": "1"})
    nav.submit({"cmd": "queue", "goal": "b", "id": "2"})
    assert [x["goal"] for x in nav.status()["queue"]] == ["a", "b"]
    evs = run(nav, plant)
    arrived = [e["id"] for e in evs if e["event"] == "arrived"]
    assert arrived == ["1", "2"]
    nav.submit({"cmd": "queue", "goal": "a", "id": "3"})
    nav.submit({"cmd": "queue", "goal": "b", "id": "4"})
    nav.submit({"cmd": "queue", "goal": "a", "id": "5"})
    nav.drain_events()
    reply = nav.submit({"cmd": "cancel", "id": "4"})                 # 줄 가운데 하나만 뺌
    assert reply["ok"] and reply["where"] == "queue"
    assert [x["id"] for x in nav.status()["queue"]] == ["3", "5"]
    assert not nav.submit({"cmd": "cancel", "id": "nope"})["ok"]
    reply = nav.submit({"cmd": "stop"})
    assert reply["ok"] and nav.idle and reply["dropped"] == ["3", "5"]
    cancelled = [e["id"] for e in nav.drain_events() if e["event"] == "cancelled"]
    assert cancelled == ["4", "3", "5"]                             # 줄에서 뺀 것도 끝을 알림 (ROS 액션이 매달리지 않게)


def test_escape_from_start_too_close_ahead():
    grid = open_grid(boxes=[(11.70, 9.0, 12.0, 11.0)])          # 포크 끝 (x 11.60) 바로 앞 0.10 m
    nav, plant, fp = make_nav(grid, {}, (10.0, 10.0, 0.0))
    assert not footprint_free(grid, fp, 10.0, 10.0, 0.0)[0]     # 계획기 (원 덮개) 는 닿았다고 봄
    esc = escape_start(grid, fp, (10.0, 10.0, 0.0), max_m=2.5)
    assert esc is not None
    (x, y, th), d = esc
    assert d == -1 and x < 10.0 and math.isclose(y, 10.0)
    assert footprint_free(grid, fp, x, y, th)[0]
