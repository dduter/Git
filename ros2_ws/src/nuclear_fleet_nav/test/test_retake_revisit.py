"""재촬영(옮겨서)·재방문 흐름과 한 줄 시연 배치. 주행·카메라·판독은 대역입니다."""
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

import yaml

pytest.importorskip("geometry_msgs")  # ROS 2 를 source 한 셸에서 실행
from nuclear_fleet_nav import pallet_inspect_runner as runner_mod  # noqa: E402
from nuclear_fleet_nav.pallet_inspection import (
    STORAGE_SENSOR_Z_M,
    STORAGE_UPPER_SENSOR_Z_M,
    SlotRecord,
    YamlSlotManifestProvider,
    build_viewpoints,
    detect_unregistered_slots,
    empty_slot_markers,
    estimate_viewpoint_dose,
    is_slot_empty_in_scan,
    localize_hot_drum,
    storage_radiation_sources,
)

CFG_DIR = Path(__file__).resolve().parents[1] / "config"
DEMO = yaml.safe_load((CFG_DIR / "facility_zones_patrol_demo.yaml").read_text(encoding="utf-8"))


def _runner(tmp_path, readable_after):
    """`readable_after[vid]` 번째 촬영부터 라벨이 다 읽힙니다."""
    log, alerts, shots = [], [], {}
    node = SimpleNamespace(
        get_logger=lambda: SimpleNamespace(info=lambda m: None, warn=lambda m: None),
        safety=SimpleNamespace(latest_dose_msvh=0.02),
        planner=None,
        _audit=lambda *a: None,
        _publish_patrol_alert=lambda kind, *a: alerts.append(kind),
        _drive_to_waypoint=lambda wp, gh: log.append(("drive", wp.zone_id)) or True,
    )
    r = runner_mod.PalletInspectRunner.__new__(runner_mod.PalletInspectRunner)
    r.node, r.facility_zones, r.drum_specs, r.out_dir = node, DEMO, {}, tmp_path
    r._photo_dose = r._photo_upper_dose = r._photo_xy = None
    r._allowed = lambda gh: True
    r.dock_to = lambda view, gh, offset=0.0: log.append(("dock", view.vid, offset)) or {"ok": True}

    def photo(view, attempt, tier=1):
        key = (view.vid, tier)
        shots[key] = shots.get(key, 0) + 1
        log.append(("photo", view.vid, tier))
        return f"{view.vid}:{tier}:{shots[key]}"

    def read(path, view):
        vid, tier_s, n = path.split(":")
        tier = int(tier_s)
        needed = readable_after.get((vid, tier), readable_after.get(vid, 1))
        if int(n) < needed:
            return [], {}
        return [
            {"status": "PASS", "serial": d.serial, "kind": d.level, "label_px": 80, "reason": ""}
            for d in view.drums
            if d.tier == tier
        ], {}

    r._photo, r._read = photo, read
    return r, log, alerts


def _front_a():
    return [v for v in build_viewpoints(DEMO) if v.zone == "A" and v.side == "FRONT"]


def _records(path):
    return {d["viewpoint"] if "viewpoint" in d else d["vid"]: d
            for d in map(json.loads, (path / "inspections.jsonl").read_text().splitlines())}


def test_demo_layout_has_front_and_rear_only():
    views = build_viewpoints(DEMO)
    assert sorted(v.side for v in views if v.zone == "A") == ["FRONT", "FRONT", "REAR", "REAR"]
    assert sorted(v.side for v in views if v.zone == "B") == ["FRONT", "REAR"]
    by_vid = {v.vid: v for v in views}
    assert by_vid["A1_FRONT"].tiers == (1, 2) and len(by_vid["A1_FRONT"].drums) == 4
    assert by_vid["A2_FRONT"].tiers == (1,) and len(by_vid["A2_FRONT"].drums) == 2
    assert by_vid["B1_FRONT"].tiers == (1, 2) and len(by_vid["B1_FRONT"].drums) == 4
    seen = [d.serial for v in views if v.zone in ("A", "B") for d in v.drums]
    assert len(seen) == len(set(seen)) == 20
    q_sources = [s for s in storage_radiation_sources(DEMO) if s["zone"] in ("Q1", "Q2")]
    assert len(q_sources) == 2 and all(s["zone"] == "Q2" for s in q_sources)
    assert set(seen) == {s["serial"] for s in storage_radiation_sources(DEMO) if s["zone"] in ("A", "B")}


def test_retake_moves_to_other_position(tmp_path):
    view = _front_a()[1]   # A2_FRONT (1-tier)
    r, log, alerts = _runner(tmp_path, {view.vid: 3})     # 정면 두 장 실패, 옮겨서 성공
    assert r._inspect_viewpoint_list("A", [view], None) == 0
    assert [e[2] for e in log if e[0] == "dock"] == [0.0, 0.35]
    assert alerts == []


def test_two_tier_view_shoots_tier1_and_tier2_and_retakes_missing_tier_only(tmp_path):
    view = _front_a()[0]   # A1_FRONT (2-tier)
    # 1단은 첫 장에 성공, 2단은 정면 두 장 실패 후 +0.35 m 옮겨서 성공
    r, log, alerts = _runner(tmp_path, {(view.vid, 1): 1, (view.vid, 2): 3})
    assert r._inspect_viewpoint_list("A", [view], None) == 0
    assert [e[2] for e in log if e[0] == "dock"] == [0.0, 0.35]
    assert [(e[1], e[2]) for e in log if e[0] == "photo"] == [
        ("A1_FRONT", 1),
        ("A1_FRONT", 2),
        ("A1_FRONT", 2),
        ("A1_FRONT", 2),
    ]
    assert alerts == []


def test_revisit_after_the_other_pallets_and_report_once(tmp_path):
    first, second = _front_a()[1], _front_a()[0]
    r, log, alerts = _runner(tmp_path, {first.vid: 6})    # 첫 방문(4장)에서는 못 읽음
    assert r._inspect_viewpoint_list("A", [first, second], None) == 0
    order = [e[1] for e in log if e[0] == "dock"]
    assert order.index(second.vid) < len(order) - 1 and order[-1] == first.vid
    assert len((tmp_path / "inspections.jsonl").read_text().splitlines()) == 2
    assert alerts == []


def test_alarm_only_after_revisit_fails(tmp_path):
    view = _front_a()[1]   # A2_FRONT (1-tier)
    r, log, alerts = _runner(tmp_path, {view.vid: 99})
    assert r._inspect_viewpoint_list("A", [view], None) == 1
    offsets = [e[2] for e in log if e[0] == "dock"]
    assert offsets == list(runner_mod.RETAKE_OFFSETS_M) + list(runner_mod.REVISIT_OFFSETS_M)
    assert alerts.count("LABEL_CHECK") == 1
    assert len((tmp_path / "inspections.jsonl").read_text().splitlines()) == 1


def test_demo_layout_rear_clearance_within_target_band():
    fac = DEMO["facility"]
    assert fac["bounds_m"]["x_max"] == 43.2 and fac["bounds_m"]["y_max"] == 24.0
    north_wall = float(fac["bounds_m"]["y_max"]) - float(fac["shielding_wall_thickness_m"])
    for zone in ("A", "B"):
        for _, py in DEMO["storage_zones"][zone]["slots_xy"]:
            rear_gap = north_wall - (float(py) + 0.65)
            assert 1.80 <= rear_gap <= 2.00, f"{zone} rear_gap={rear_gap:.2f}m"


def test_single_row_inspect_zones_sweeps_all_fronts_then_all_rears(tmp_path):
    r, log, alerts = _runner(tmp_path, {})
    r.viewpoints = build_viewpoints(DEMO)
    r._stop = lambda: None
    assert r.inspect_zones(["A", "B"], None) == 0
    docked = [e[1] for e in log if e[0] == "dock"]
    assert docked == [
        "A1_REAR", "A2_REAR", "B1_REAR",
        "B1_FRONT", "A2_FRONT", "A1_FRONT",
    ]
    drives = [e[1] for e in log if e[0] == "drive"]
    assert drives.count("AB_EAST_REAR") == 1
    assert drives.count("AB_EAST_FRONT") == 1
    assert alerts == []


def test_demo_case1_and_case3_two_channel_tier2_grade_mismatch_and_single_drum_localization(tmp_path):
    """시연 케이스 1(저준위 구역 중준위 표면선량) + 케이스 3(1·2층 분리 측정 & 단일 드럼 특정) 검증."""
    import sys

    sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "isaacsim" / "scene"))
    from facility.radiation_overlay import (
        collect_facility_radiation_sources,
        evaluate_dose_msvh_at_xy,
        extract_shielding_walls,
    )

    centers, strengths = collect_facility_radiation_sources(DEMO, include_storage_background=True)
    walls = extract_shielding_walls(DEMO)
    views = {v.vid: v for v in build_viewpoints(DEMO)}

    # 1) 정상 2단(B1_FRONT): 1·2층 모두 중준위 정상 범위(<= 2.0 mSv/h) -> OK
    b1 = views["B1_FRONT"]
    b1_lo = evaluate_dose_msvh_at_xy(b1.stand_xy, centers, strengths, sensor_z_m=STORAGE_SENSOR_Z_M, shielding_walls=walls)
    b1_hi = evaluate_dose_msvh_at_xy(b1.stand_xy, centers, strengths, sensor_z_m=STORAGE_UPPER_SENSOR_Z_M, shielding_walls=walls)
    b1_chk = estimate_viewpoint_dose(b1, b1_lo, DEMO, sensor_xy=b1.stand_xy, upper_dose_msvh=b1_hi)
    assert b1_chk["ok"] is True
    assert set(b1_chk["tier_surface_doses_msvh"].keys()) == {1, 2}

    # 2) 이상 2단(A1_FRONT, 2층 우측 2026100011 = 1.25 mSv/h): 2채널로 GRADE_MISMATCH 즉시 감지
    a1 = views["A1_FRONT"]
    a1_lo = evaluate_dose_msvh_at_xy(a1.stand_xy, centers, strengths, sensor_z_m=STORAGE_SENSOR_Z_M, shielding_walls=walls)
    a1_hi = evaluate_dose_msvh_at_xy(a1.stand_xy, centers, strengths, sensor_z_m=STORAGE_UPPER_SENSOR_Z_M, shielding_walls=walls)
    a1_chk = estimate_viewpoint_dose(a1, a1_lo, DEMO, sensor_xy=a1.stand_xy, upper_dose_msvh=a1_hi)
    assert a1_chk["ok"] is False
    assert a1_chk["alert_type"] == "GRADE_MISMATCH"
    assert a1_chk["tier_surface_doses_msvh"][1] < 0.35
    assert a1_chk["tier_surface_doses_msvh"][2] >= 0.50

    # 3) 좌(-0.34 m)·정면(0.0 m)·우(+0.34 m) 2채널 샘플로 단일 드럼 2026100011 (2단) 정확히 특정
    samples = []
    for dx in (-0.34, 0.0, 0.34):
        xy = (a1.stand_xy[0] + dx, a1.stand_xy[1])
        lo = evaluate_dose_msvh_at_xy(xy, centers, strengths, sensor_z_m=STORAGE_SENSOR_Z_M, shielding_walls=walls)
        hi = evaluate_dose_msvh_at_xy(xy, centers, strengths, sensor_z_m=STORAGE_UPPER_SENSOR_Z_M, shielding_walls=walls)
        samples.append((xy, lo, hi))
    loc = localize_hot_drum(a1, samples, DEMO)
    assert loc is not None
    assert loc["serial"] == "2026100011"
    assert loc["tier"] == 2
    assert 1.10 <= loc["estimated_surface_dose_msvh"] <= 1.40
    assert loc["confidence"] > 0.90


def test_hybrid_manifest_empty_markers_and_lidar_unregistered_detection():
    provider = YamlSlotManifestProvider(DEMO)
    occ = provider.occupied_slots(("A", "B"))
    assert len(occ) == 3 and isinstance(occ[0], SlotRecord)
    empties = provider.empty_markers(("A", "B", "Q1", "Q2"))
    # 청정 8칸 중 3칸 적재 -> 5칸 빈칸, 격리 4칸(북쪽 가로라인) 중 2칸 적재 -> 2칸 빈칸 => 총 7빈칸
    assert len(empties) == 7
    target_zone, target_xy = empties[0]
    pose = (target_xy[0] - 1.5, target_xy[1], 0.0)
    # 로봇 앞 1.5 m 위치(target_xy)에 팔레트 크기 점군 12개 시뮬레이션
    pts = [(1.5 + (i % 4) * 0.08, -0.2 + (i // 4) * 0.1) for i in range(12)]
    hits = detect_unregistered_slots(pts, pose, empties)
    assert any(z == target_zone and xy == target_xy and cnt == 12 for z, xy, cnt in hits)
    assert not is_slot_empty_in_scan(pts, pose, target_xy)
    assert is_slot_empty_in_scan([(4.0, 0.0)], pose, target_xy)


def test_dock_to_centers_x_on_initial_pan_tilt_arrival():
    import threading

    view = _front_a()[0]  # A1_FRONT
    state = {"pose": [view.stand_xy[0] + 0.45, view.stand_xy[1], math.pi]}
    cmds = []
    stopped = []

    r = runner_mod.PalletInspectRunner.__new__(runner_mod.PalletInspectRunner)
    r.node = SimpleNamespace(planner=SimpleNamespace(classify_lane=lambda x, y: "CLEAN"))
    r._lock = threading.Lock()
    r._scan = None
    r._allowed = lambda gh: True
    r.map_pose = lambda: tuple(state["pose"])
    r._stop = lambda: stopped.append(True)

    def fake_cmd(vx, wz):
        cmds.append((vx, wz))
        state["pose"][0] += vx * math.cos(state["pose"][2]) * 0.4

    r._cmd = fake_cmd

    res = r.dock_to(view, None, offset=0.0)
    assert res["ok"] is True
    assert res["pan_tilt"] is True
    assert cmds and all(vx > 0.0 and wz == 0.0 for vx, wz in cmds)
    assert stopped
    assert abs(state["pose"][0] - view.stand_xy[0]) <= 0.06
