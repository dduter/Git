"""Unit tests for CV drum-label storage inspection and patrol-only rear aisle routing."""

from pathlib import Path
import numpy as np
import yaml

from nuclear_fleet_nav.patrol_planner import PatrolPlanner
from nuclear_fleet_nav.storage_inspector import (
    detect_drum_label_from_image,
    evaluate_storage_compliance,
    inspect_storage_snapshot,
)


def _load_configs():
    cfg_dir = Path(__file__).resolve().parents[1] / "config"
    zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
    return zones, specs


def test_detect_drum_label_colors_and_tilt():
    # Horizontal red band -> grade A (ILW), aligned
    img_red = np.zeros((120, 160, 3), dtype=np.uint8)
    img_red[55:65, 30:130] = (220, 30, 30)
    grade, color, misaligned = detect_drum_label_from_image(img_red)
    assert grade == "A"
    assert color == "red"
    assert misaligned is False

    # Horizontal yellow band -> grade B (LLW), aligned
    img_yellow = np.zeros((120, 160, 3), dtype=np.uint8)
    img_yellow[55:65, 30:130] = (230, 210, 30)
    grade_y, color_y, misaligned_y = detect_drum_label_from_image(img_yellow)
    assert grade_y == "B"
    assert color_y == "yellow"
    assert misaligned_y is False

    # Tilted red band (~45 deg) -> misaligned=True
    img_tilt = np.zeros((120, 160, 3), dtype=np.uint8)
    for i in range(70):
        img_tilt[20 + i : 26 + i, 30 + i : 36 + i] = (220, 30, 30)
    _, _, misaligned_t = detect_drum_label_from_image(img_tilt)
    assert misaligned_t is True


def test_storage_compliance_triggers_quarantine_and_grade_mismatch_alarms():
    zones, specs = _load_configs()

    # 1. Matching Bay B yellow label + low dose -> OK
    img_b = np.zeros((120, 160, 3), dtype=np.uint8)
    img_b[55:65, 30:130] = (230, 210, 30)
    ok_res = inspect_storage_snapshot(img_b, "B", 0.25, zones, specs)
    assert ok_res.alarm_active is False

    # 2. Bay B has red (ILW) label -> GRADE_MISMATCH alarm -> RELOCATE_TO_BAY_A
    img_a = np.zeros((120, 160, 3), dtype=np.uint8)
    img_a[55:65, 30:130] = (220, 30, 30)
    mismatch_res = inspect_storage_snapshot(img_a, "B", 0.75, zones, specs)
    assert mismatch_res.alarm_active is True
    assert mismatch_res.alert_type == "GRADE_MISMATCH"
    assert mismatch_res.recommended_action == "RELOCATE_TO_BAY_A"
    assert mismatch_res.severity == "HIGH"

    # 3. Clean Bay A has dose > 2.0 mSv/h -> QUARANTINE_TRANSFER_REQUIRED
    quar_res = evaluate_storage_compliance(
        "A",
        detected_grade="A",
        detected_band_color="red",
        misaligned=False,
        dose_msvh=2.65,
        facility_zones=zones,
        drum_specs=specs,
    )
    assert quar_res.alarm_active is True
    assert quar_res.alert_type == "QUARANTINE_TRANSFER_REQUIRED"
    assert quar_res.recommended_action == "RELOCATE_TO_QUARANTINE"
    assert quar_res.severity == "HIGH"


def test_patrol_only_rear_aisle_waypoints_stay_clear_of_pallets_and_north_wall():
    zones, specs = _load_configs()
    planner = PatrolPlanner(zones, specs)

    route = planner.build_route(["B", "A"], start_xy=(33.60, 13.20), include_rear_aisle=True)
    rear_wps = [w for w in route if w.patrol_only]
    assert len(rear_wps) > 0

    north_inner_wall = float(zones["facility"]["bounds_m"]["y_max"]) - float(zones["facility"]["shielding_wall_thickness_m"])
    for wp in rear_wps:
        assert wp.lane == "CLEAN"
        assert wp.y <= north_inner_wall - 0.45
        if not wp.is_transition:
            assert wp.y >= 17.78 + 0.45
