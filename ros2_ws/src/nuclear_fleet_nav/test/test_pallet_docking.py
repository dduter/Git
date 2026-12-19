import importlib.util
import math
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
if str(PKG) not in sys.path:
    sys.path.insert(0, str(PKG))

from nuclear_fleet_nav import pallet_docking as dock  # noqa: E402
from nuclear_fleet_nav.pallet_inspection import (  # noqa: E402
    build_viewpoints,
    estimate_quarantine_zone_dose,
    estimate_viewpoint_dose,
    evaluate,
    storage_radiation_sources,
)

CFG = yaml.safe_load((PKG / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
SPECS = yaml.safe_load((PKG / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))


def _scan(centers, radius=dock.DRUM_RADIUS_M, noise=0.003):
    """원 위를 향해 2D LiDAR 광선을 쏜 결과 (base_link 좌표)."""
    rng = np.random.default_rng(1)
    angles = np.linspace(-math.pi, math.pi, 3200, endpoint=False)
    ranges = np.full(angles.shape, 8.0)
    ox = dock.LIDAR_FORWARD_M
    for cx, cy in centers:
        dx, dy = cx - ox, cy
        along = dx * np.cos(angles) + dy * np.sin(angles)
        disc = along**2 - (dx**2 + dy**2 - radius**2)
        hit = (disc > 0) & (along > 0)
        ranges[hit] = np.minimum(ranges[hit], (along - np.sqrt(np.where(hit, disc, 0.0)))[hit])
    ranges += rng.normal(0.0, noise, ranges.shape)
    return dock.scan_to_points(ranges, -math.pi, 2 * math.pi / 3200, 30.0)


@pytest.mark.parametrize("dx,dy,turn", [(0.0, 0.0, 0.0), (0.15, -0.20, 0.12), (-0.18, 0.25, -0.15)])
def test_finds_shifted_and_rotated_pallet(dx, dy, turn):
    mid = np.array((1.14 + dx, dy))
    along = np.array((math.sin(turn), -math.cos(turn)))
    drums = [mid + along * 0.34, mid - along * 0.34]
    neighbor = [d + np.array((0.0, -1.65)) for d in drums]  # 옆 팔레트는 고르지 않아야 함
    found = dock.find_pallet(_scan(drums + neighbor), (1.14, 0.0))
    assert found is not None
    got_mid, normal = found
    assert np.linalg.norm(got_mid - mid) < 0.02
    expected_normal = np.array((-math.cos(turn), -math.sin(turn)))
    assert np.dot(normal, expected_normal) > math.cos(math.radians(2))


def test_flat_wall_or_single_drum_is_not_a_pallet():
    ys = np.linspace(-1.0, 1.0, 600)
    assert dock.find_pallet(np.column_stack((np.full_like(ys, 1.0), ys)), (1.14, 0.0)) is None
    assert dock.find_pallet(_scan([(1.14, 0.34)]), (1.14, 0.0)) is None


def test_frame_conversion_round_trip():
    pose = (3.0, -2.0, 1.1)
    assert dock.from_frame(pose, dock.to_frame(pose, (0.4, -0.7))) == pytest.approx((0.4, -0.7))


def test_viewpoints_match_the_simulator_copy():
    sim = PKG.parents[2] / "isaacsim" / "nova_carter" / "pallet_inspection.py"
    spec = importlib.util.spec_from_file_location("sim_pallet_inspection", sim)
    module = importlib.util.module_from_spec(spec)
    import sys
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    ours = [
        (v.vid, v.stand_xy, v.look_at, [(d.serial, d.center_xyz, d.surface_dose_msvh) for d in v.drums])
        for v in build_viewpoints(CFG)
    ]
    theirs = [
        (v.vid, v.stand_xy, v.look_at, [(d.serial, d.center_xyz, d.surface_dose_msvh) for d in v.drums])
        for v in module.build_viewpoints(CFG)
    ]
    assert ours == theirs


def test_corridor_walls_recovers_axis_error():
    import numpy as np
    u = np.linspace(-1.3, 1.3, 80)
    walls = np.vstack([np.column_stack([u, 0.1 * u + 0.2 + side * 0.9]) for side in (1.0, -1.0)])
    angle, offset = dock.corridor_walls(walls)
    assert abs(angle - np.arctan(0.1)) < 1e-3 and abs(offset - 0.2) < 1e-3
    assert dock.corridor_walls(walls[:80]) is None


def test_storage_drum_radiation_catches_demo_anomaly_without_neighbor_false_alarm():
    import copy
    import sys

    scene_dir = PKG.parents[2] / "isaacsim" / "scene"
    if str(scene_dir) not in sys.path:
        sys.path.insert(0, str(scene_dir))
    from facility.radiation_overlay import (
        build_storage_radiation_sources,
        collect_facility_radiation_sources,
        evaluate_dose_msvh_at_xy,
        extract_shielding_walls,
    )

    # Expanded 56m layout: 68 individual storage sources (A 32 + B 32 + Q2 4), matching simulator 1:1
    nav_sources = storage_radiation_sources(CFG, apply_overrides=True)
    sim_sources = build_storage_radiation_sources(CFG, apply_overrides=True)
    assert len(nav_sources) == 68 and nav_sources == sim_sources

    walls = extract_shielding_walls(CFG)
    centers, strengths = collect_facility_radiation_sources(CFG, include_storage_background=True)
    views = {v.vid: v for v in build_viewpoints(CFG)}

    for vid, view in views.items():
        ambient = evaluate_dose_msvh_at_xy(view.stand_xy, centers, strengths, shielding_walls=walls)
        upper = evaluate_dose_msvh_at_xy(view.stand_xy, centers, strengths, sensor_z_m=1.58, shielding_walls=walls)
        assert ambient < 1.0  # 주행 · 정차 중 HIGH_DOSE_RETREAT(>=2.0) 나 통로 스파이크(>=1.0) 오작동 없음
        mid_dist = abs(view.stand_xy[1] - view.look_at[1])
        dose_check = estimate_viewpoint_dose(view, ambient, CFG, SPECS, mid_dist_m=mid_dist, upper_dose_msvh=upper)
        good_labels = [{"status": "PASS", "serial": d.serial} for d in view.drums]
        report = evaluate(view, good_labels, dose_check=dose_check)
        if vid == "A1_FRONT":
            # 시연용 이상 드럼(2026100011 = 1.25 mSv/h): 라벨은 저준위 PASS 여도 방사선량으로 등급 불일치 검출
            assert not dose_check["ok"]
            assert dose_check["alert_type"] == "GRADE_MISMATCH"
            assert dose_check["recommended_action"] == "RELOCATE_TO_BAY_B"
            assert dose_check["estimated_surface_dose_msvh"] >= 0.50
            assert report["status"] == "ALARM"
        else:
            # 옆 팔레트와 B 구역 정상 팔레트는 모두 정상(오경보 없음)
            assert dose_check["ok"], f"unexpected alarm on {vid}: {dose_check}"
            assert report["status"] == "OK"

    # B 구역 드럼이 2.0 mSv/h 를 넘는 경우 QUARANTINE_TRANSFER_REQUIRED 경보, A2_FRONT는 정상 유지
    cfg_high = copy.deepcopy(CFG)
    cfg_high["storage_zones"]["B"]["drum_dose_overrides_msvh"] = {"2026200001": 3.80}
    c_hi, s_hi = collect_facility_radiation_sources(cfg_high, include_storage_background=True)
    amb_b1 = evaluate_dose_msvh_at_xy(views["B1_FRONT"].stand_xy, c_hi, s_hi, shielding_walls=walls)
    amb_b1_up = evaluate_dose_msvh_at_xy(views["B1_FRONT"].stand_xy, c_hi, s_hi, sensor_z_m=1.58, shielding_walls=walls)
    amb_a2 = evaluate_dose_msvh_at_xy(views["A2_FRONT"].stand_xy, c_hi, s_hi, shielding_walls=walls)
    chk_b1 = estimate_viewpoint_dose(
        views["B1_FRONT"], amb_b1, cfg_high, SPECS, sensor_xy=views["B1_FRONT"].stand_xy, upper_dose_msvh=amb_b1_up
    )
    chk_a2 = estimate_viewpoint_dose(views["A2_FRONT"], amb_a2, cfg_high, SPECS, sensor_xy=views["A2_FRONT"].stand_xy)
    assert not chk_b1["ok"] and chk_b1["alert_type"] == "QUARANTINE_TRANSFER_REQUIRED"
    assert chk_b1["recommended_action"] == "RELOCATE_TO_QUARANTINE"
    assert chk_a2["ok"]

    # 격리 구역 Q2 320L 오버팩 차폐 정상 확인 및 차폐 손상 시 경보 확인
    q2_xy = tuple(map(float, CFG["storage_zones"]["Q2"]["entry_xy"]))
    q2_amb = evaluate_dose_msvh_at_xy(q2_xy, centers, strengths, shielding_walls=walls)
    q2_chk = estimate_quarantine_zone_dose("Q2", q2_amb, CFG, SPECS, sensor_xy=q2_xy)
    assert q2_chk["ok"] and q2_chk["estimated_surface_dose_msvh"] <= 2.0
    cfg_leak = copy.deepcopy(CFG)
    cfg_leak["storage_zones"]["Q2"]["drum_dose_overrides_msvh"] = {"Q2_1": 3.60, "Q2_2": 3.60}
    c_lk, s_lk = collect_facility_radiation_sources(cfg_leak, include_storage_background=True)
    q2_amb_lk = evaluate_dose_msvh_at_xy(q2_xy, c_lk, s_lk, shielding_walls=walls)
    q2_chk_lk = estimate_quarantine_zone_dose("Q2", q2_amb_lk, cfg_leak, SPECS, sensor_xy=q2_xy)
    assert not q2_chk_lk["ok"] and q2_chk_lk["alert_type"] == "QUARANTINE_OVERPACK_HIGH_DOSE"

    # 초기 slots_xy 가 비어 있는 Q1 구역: floor_slot_markers_xy 기준 감쇠 이득으로 역산 폭주(166 mSv/h 오경보) 방지
    q1_xy = tuple(map(float, CFG["storage_zones"]["Q1"]["entry_xy"]))
    q1_amb = evaluate_dose_msvh_at_xy(q1_xy, centers, strengths, shielding_walls=walls)
    q1_chk = estimate_quarantine_zone_dose("Q1", q1_amb + 0.0002, CFG, SPECS, sensor_xy=q1_xy)
    assert q1_chk["ok"] and q1_chk["estimated_surface_dose_msvh"] < 0.2
    q1_leak = estimate_quarantine_zone_dose("Q1", q1_amb + 0.25, CFG, SPECS, sensor_xy=q1_xy)
    assert not q1_leak["ok"] and q1_leak["alert_type"] == "QUARANTINE_OVERPACK_HIGH_DOSE"


def test_airlock_entry_uses_shutter_and_inner_wall_with_partial_occlusion():
    # 반대편 셔터 오른쪽 35 cm가 가려지고 AMCL 축이 어긋난 북쪽 접근.
    frame = (-0.55, -1.50, -0.22)
    wall = np.column_stack((np.linspace(-1.3, 1.39, 70), np.full(70, -0.99)))
    door = np.column_stack((np.full(100, 1.40), np.linspace(-0.99, 0.64, 100)))
    points = np.array([dock.to_frame(frame, p) for p in np.vstack((wall, door))])
    assert dock.airlock_entry_frame(points) == pytest.approx(frame, abs=0.04)
    assert dock.airlock_entry_frame(points[len(wall):]) is None
    assert dock.airlock_entry_frame(points[:len(wall)]) is None


def test_corridor_gap_center_recovers_amcl_lateral_drift_and_occluded_wall():
    from nuclear_fleet_nav import pallet_docking as dock

    # 2.00 m doorway opening centered at true v_center = -0.45 m (simulating +0.45 m AMCL X drift)
    # West inner wall visible along u in [-1.6, 1.0], east inner wall occluded (only jamb at u=-1.55)
    # Plus closed exit door at u=+1.50 (must be ignored because u_max=1.10)
    u_west = np.linspace(-1.60, 1.00, 35)
    west_wall = np.column_stack((u_west, np.full_like(u_west, -1.45)))
    u_jamb_e = np.linspace(-1.65, -1.45, 10)
    east_jamb = np.column_stack((u_jamb_e, np.full_like(u_jamb_e, 0.55)))
    v_door = np.linspace(-1.45, 0.55, 40)
    closed_exit_door = np.column_stack((np.full_like(v_door, 1.50), v_door))
    pts = np.vstack((west_wall, east_jamb, closed_exit_door))

    assert dock.corridor_walls(pts) is None  # east inner wall occluded -> corridor_walls cannot fit
    gap_v = dock.corridor_gap_center(pts)
    assert gap_v is not None
    assert abs(gap_v - (-0.45)) < 0.08


def test_plan_detour_on_block_aborts_on_airlock_waypoint():
    from pathlib import Path
    import yaml
    from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint

    cfg = yaml.safe_load(
        (Path(__file__).resolve().parents[1] / "config" / "facility_zones.yaml").read_text(encoding="utf-8")
    )
    planner = PatrolPlanner(cfg, {})
    blocked = PatrolWaypoint("AIRLOCK_INSIDE", 29.20, 11.52, -1.57, "CROSS_AISLE", is_transition=True)
    rem = [PatrolWaypoint("Q2", 34.0, 3.0, 0.0, "QUARANTINE_LANE")]
    dec = planner.plan_detour_on_block(blocked, rem, (29.60, 12.40))
    assert dec.action == "ABORT"
    assert dec.detour_waypoints == []


def test_corridor_gap_center_rejects_far_offcenter_gap():
    from nuclear_fleet_nav import pallet_docking as dock

    # Obstacle/opening way off-center (v in [-2.2, -0.5] -> center -1.35 m, |center| > 0.90 m)
    u = np.linspace(-1.5, 0.5, 30)
    left = np.column_stack((u, np.full_like(u, -2.2)))
    right = np.column_stack((u, np.full_like(u, -0.5)))
    pts = np.vstack((left, right))
    assert dock.corridor_gap_center(pts) is None


def test_quarantine_inspection_emits_lane_blocked_and_skips_dose_when_drive_fails():
    from pathlib import Path
    from types import SimpleNamespace
    import yaml
    from nuclear_fleet_nav.pallet_inspect_runner import PalletInspectRunner

    cfg = yaml.safe_load(
        (Path(__file__).resolve().parents[1] / "config" / "facility_zones.yaml").read_text(encoding="utf-8")
    )
    alerts, audits, dose_calls = [], [], []

    class FakeLogger:
        def info(self, *_):
            pass

        def warn(self, *_):
            pass

    node = SimpleNamespace(
        patrol_xy=(29.2, 11.5),
        planner=SimpleNamespace(classify_lane=lambda *_a: "QUARANTINE"),
        safety=SimpleNamespace(is_motion_blocked=lambda: (False, ""), latest_dose_msvh=0.05),
        _pending_retreat_reason=None,
        manual_teleop_override=False,
        _publish_zero_cmd_vel=lambda: None,
        _drive_to_waypoint=lambda *_a: False,
        _publish_patrol_alert=lambda kind, zone, sev, msg: alerts.append((kind, zone, sev, msg)),
        _audit=lambda ev, zone, detail="": audits.append((ev, zone, detail)),
        _publish_cmd_vel=lambda *_a: None,
        create_publisher=lambda *_a: SimpleNamespace(publish=lambda _m: None),
        get_logger=lambda: FakeLogger(),
    )
    runner = PalletInspectRunner(
        node,
        cfg,
        None,
        Path("/tmp"),
        drum_specs={},
        inspector_rpc=lambda payload: dose_calls.append(payload) or {"alarm": 0},
    )
    runner.scan_empty_slots = lambda: 0
    alarms = runner.inspect_quarantine_zone("Q2", SimpleNamespace(is_cancel_requested=False))
    assert alarms == 1
    assert any(a[0] == "LANE_BLOCKED" and a[1] == "Q2_AISLE_SOUTH" for a in alerts)
    assert any(a[0] == "LANE_BLOCKED" and a[1] == "Q2" for a in audits)
    assert dose_calls == []
