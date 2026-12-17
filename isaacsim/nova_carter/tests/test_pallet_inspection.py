import json
import math
from pathlib import Path
import subprocess
import sys

import pytest

ISAACSIM = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ISAACSIM), str(ISAACSIM / "scene")]

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from nova_carter.pallet_inspection import build_viewpoints, database, evaluate  # noqa: E402
from nova_carter.standalone_patrol_driver import StandalonePatrolPlanner  # noqa: E402


def test_viewpoints_cover_clean_pallets_only():
    views = build_viewpoints(load_facility_config())
    assert sorted(v.zone for v in views) == ["A"] * 4 + ["B"] * 2
    assert sum(v.side == "FRONT" for v in views) == 3
    assert sum(v.side == "REAR" for v in views) == 3
    assert len(database(views)) == 20  # Option B: A1(2단 8) + A2(1단 4) + B1(2단 8) = 20 드럼 전수 점검


def test_evaluate_reports_missing_and_wrong_labels():
    view = build_viewpoints(load_facility_config())[0]
    good = [{"status": "PASS", "serial": d.serial} for d in view.drums]
    assert evaluate(view, good)["status"] == "OK"
    one = evaluate(view, good[:1])
    assert one["status"] == "RECHECK_NEEDED" and one["missing"] == [d.serial for d in view.drums[1:]]
    assert evaluate(view, good + [{"status": "MISMATCH", "serial": "1"}])["status"] == "ALARM"


class _FakeInspector:
    def __init__(self):
        self.seen = []

    def request(self, view):
        xy, yaw = self.pose
        facing = math.atan2(view.look_at[1] - xy[1], view.look_at[0] - xy[0])
        assert abs(math.atan2(math.sin(facing - yaw), math.cos(facing - yaw))) <= 0.06
        self.seen.append(view.vid)

    def poll(self, vid):
        return {"viewpoint": vid, "status": "OK"}


def test_patrol_reads_clean_labels_and_visits_quarantine_without_capturing():
    cfg = load_facility_config()
    doors, inspector = AutoDoorController(cfg), _FakeInspector()
    patrol = StandalonePatrolPlanner(cfg)
    quarantine_stages = {"PATROL_Q1_OVERPACKS", "PATROL_Q2_OVERPACKS"}
    visited = set()
    x, y = map(float, cfg["robots"]["patrol_carter"]["home_safe_xy"])
    yaw = -math.pi / 2.0
    for _ in range(20):
        v, w, status = patrol.step(0.1, (x, y), yaw, door_ctrl=doors, inspector=inspector)
        assert (v, w) == (0.0, 0.0)
        assert status["state"] == "AT_HOME_SAFE_START"
    assert not inspector.seen
    boxes = [
        (sx - half, sy - half, sx + half, sy + half)
        for zone, half in (("A", 0.68), ("B", 0.68), ("Q1", 0.55), ("Q2", 0.55))
        for sx, sy in cfg["storage_zones"][zone]["slots_xy"]
    ]
    for _ in range(80000):
        inspector.pose = ((x, y), yaw)
        v, w, st = patrol.step(0.1, (x, y), yaw, door_ctrl=doors, inspector=inspector)
        visited.add(st["target_stage"])
        if st["state"] == "PATROL_INTERVAL_WAIT":
            break
        yaw += w * 0.1
        x += v * math.cos(yaw) * 0.1
        y += v * math.sin(yaw) * 0.1
        doors.step(0.1)
        assert doors.check_airlock_invariant()
        for x0, y0, x1, y1 in boxes:
            assert not (x0 - 0.35 < x < x1 + 0.35 and y0 - 0.35 < y < y1 + 0.35), f"hit at ({x:.2f}, {y:.2f}) {st['target_stage']}"
        b = cfg["facility"]["bounds_m"]
        t_outer = float(cfg["facility"]["shielding_wall_thickness_m"])
        assert x < float(b["x_max"]) - t_outer - 0.35 and y < float(b["y_max"]) - t_outer - 0.35
    assert patrol.laps_completed == 3
    assert quarantine_stages <= visited
    expected = {view.vid for view in build_viewpoints(cfg)}
    assert set(inspector.seen) == expected
    assert all(inspector.seen.count(vid) == 3 for vid in expected)


def test_label_worker_reads_a_composed_label(tmp_path):
    cv2 = pytest.importorskip("cv2")
    np = pytest.importorskip("numpy")
    pytest.importorskip("PIL")
    tex = ISAACSIM / "scene" / "assets" / "drum_overpack_band" / "textures"
    sys.path.insert(0, str(tex.parent))
    import label_tex

    label = np.array(label_tex.compose_label("low", "2026200000", str(tex)).resize((360, 240)))[:, :, ::-1]
    scene = np.full((720, 1280, 3), (40, 170, 210), np.uint8)  # 노란 드럼 바탕 (BGR)
    scene[240:480, 460:820] = label
    png = tmp_path / "shot.png"
    cv2.imwrite(str(png), scene)
    request = json.dumps({"id": "v", "image": str(png), "db": {"2026200000": "low"}}) + "\n"
    worker = ISAACSIM / "nova_carter" / "label_worker.py"
    out = subprocess.run([sys.executable, str(worker)], input=request, capture_output=True, text=True, timeout=60, check=True)
    reply = json.loads(out.stdout.splitlines()[-1])
    assert [(r["status"], r["serial"]) for r in reply["results"]] == [("PASS", "2026200000")], reply


def test_unconfirmed_drum_is_retaken_once_then_alarmed(tmp_path):
    from nova_carter.inspection_camera_usd import PalletInspector

    view = build_viewpoints(load_facility_config())[0]
    inspector = PalletInspector.__new__(PalletInspector)  # Isaac 없이 판정 흐름만
    inspector.out_dir, inspector._reports, inspector._first_try = tmp_path, {}, {}
    retaken = []
    inspector.request = lambda v: retaken.append(v.vid)
    first = [{"status": "PASS", "serial": view.drums[0].serial}]
    inspector._report(view, first)
    assert retaken == [view.vid] and inspector.poll(view.vid) is None
    inspector._report(view, [])
    report = inspector.poll(view.vid)
    assert report["status"] == "ALARM" and report["confirmed"] == 1 and len(retaken) == 1


def test_pallet_inspector_records_surface_dose_and_flags_anomaly(tmp_path):
    from facility.radiation_overlay import (
        collect_facility_radiation_sources,
        evaluate_dose_msvh_at_xy,
        extract_shielding_walls,
    )
    from nova_carter.inspection_camera_usd import PalletInspector

    cfg = load_facility_config()
    walls = extract_shielding_walls(cfg)
    centers, strengths = collect_facility_radiation_sources(cfg, include_storage_background=True)
    views = {v.vid: v for v in build_viewpoints(cfg)}

    inspector = PalletInspector.__new__(PalletInspector)
    inspector.cfg = cfg
    inspector.out_dir = tmp_path
    inspector._reports = {}
    inspector._first_try = {}
    inspector._dose_samples = {}

    for vid in ("A1_FRONT", "A2_FRONT", "B1_FRONT"):
        v = views[vid]
        amb = evaluate_dose_msvh_at_xy(v.stand_xy, centers, strengths, shielding_walls=walls)
        amb_up = evaluate_dose_msvh_at_xy(v.stand_xy, centers, strengths, sensor_z_m=1.58, shielding_walls=walls)
        inspector.record_dose(v, amb, v.stand_xy, upper_dose_msvh=amb_up)
        inspector._report(v, [{"status": "PASS", "serial": d.serial} for d in v.drums])

    a1 = inspector.poll("A1_FRONT")
    assert a1["status"] == "ALARM"
    assert a1["dose"]["alert_type"] == "GRADE_MISMATCH"
    assert a1["dose"]["recommended_action"] == "RELOCATE_TO_BAY_B"
    assert inspector.poll("A2_FRONT")["status"] == "OK"
    assert inspector.poll("B1_FRONT")["status"] == "OK"
    rows = [json.loads(line) for line in (tmp_path / "inspections.jsonl").read_text(encoding="utf-8").splitlines()]
    assert len(rows) == 3 and "dose" in rows[-1]


def test_mast_tilt_camera_tier_pitch_and_forward_offset():
    from nova_carter.carter_usd_setup import (
        MAST_PIVOT_XYZ_M,
        MAST_TIER1_PITCH_DEG,
        MAST_TIER2_PITCH_DEG,
        pitch_deg_for_tier,
    )
    from nova_carter.pallet_inspection import CAMERA_FORWARD_M

    assert math.isclose(MAST_PIVOT_XYZ_M[0], CAMERA_FORWARD_M, abs_tol=1e-6)
    assert pitch_deg_for_tier(1) == MAST_TIER1_PITCH_DEG < 0.0
    assert pitch_deg_for_tier(2) == MAST_TIER2_PITCH_DEG > 0.0
    assert pitch_deg_for_tier(None) == MAST_TIER1_PITCH_DEG
