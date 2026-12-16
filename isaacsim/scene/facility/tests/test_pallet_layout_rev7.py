"""Focused CPU unit tests for Revision 7 ARM-only evaluator and optimizer in pallet_layout.py.

Leaves the fixed-spec test_pallet_layout.py untouched.
"""
from __future__ import annotations

import copy
import inspect
import sys
import time
from pathlib import Path

import pytest
import yaml

FACILITY_DIR = Path(__file__).resolve().parents[1]
SCENE_DIR = FACILITY_DIR.parent
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from facility import pallet_layout as pl  # noqa: E402

CONFIG_PATH = FACILITY_DIR / "config" / "facility_zones.yaml"


def _load_cfg() -> dict:
    return yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))


@pytest.mark.parametrize("tcp", pl.PALLET_TOP_TCP_CANDIDATES_M)
def test_committed_rev7_config_passes_evaluate_layout_arm_only(tcp: float):
    cfg = _load_cfg()
    rep = pl.evaluate_layout_arm_only(cfg, pallet_top_tcp_m=tcp)
    assert rep["feasible"], f"Unexpected failures for tcp={tcp}: {rep['failures']}"
    assert rep["failures"] == []
    assert rep["min_joint_margin_deg"] >= pl.JOINT_MARGIN_MIN_DEG
    for joint_name in ("J1", "J2", "J3", "J4", "J5", "J6"):
        assert rep["joint_margin_deg"][joint_name] >= pl.JOINT_MARGIN_MIN_DEG


def test_evaluate_layout_arm_only_rejects_stack_in_cam2_sightline():
    cfg = copy.deepcopy(_load_cfg())
    cam = cfg["vision_cameras"]["cam_2_clean_pickup"]
    # Place stack right between Cam #2 eye and look_at_xyz along the sightline
    mid_xy = [
        0.5 * (float(cam["position_xyz"][0]) + float(cam["look_at_xyz"][0])),
        0.5 * (float(cam["position_xyz"][1]) + float(cam["look_at_xyz"][1])),
    ]
    cfg["pallet_zones"]["arm1_pallet_stack"]["center_xy"] = mid_xy
    rep = pl.evaluate_layout_arm_only(cfg, pallet_top_tcp_m=0.260)
    assert not rep["feasible"]
    assert any(
        f.startswith(("CAM2_OCCLUSION", "CAM2_HOUSING", "ARRIVAL_CLEARANCE"))
        for f in rep["failures"]
    ), f"Expected Cam #2 or arrival failure, got: {rep['failures']}"


def test_evaluate_layout_arm_only_rejects_overlap_with_buffer_b():
    cfg = copy.deepcopy(_load_cfg())
    buf_xy = list(cfg["pallet_zones"]["buffer_b"]["center_xy"])
    # Move load_b within < 0.30 m edge gap of buffer_b
    cfg["pallet_zones"]["load_b"]["center_xy"] = [buf_xy[0] - 1.40, buf_xy[1]]
    rep = pl.evaluate_layout_arm_only(cfg, pallet_top_tcp_m=0.260)
    assert not rep["feasible"]
    assert any(
        f.startswith("FOOTPRINT_PALLET:") and "buffer_b" in f
        for f in rep["failures"]
    ), f"Expected FOOTPRINT_PALLET vs buffer_b, got: {rep['failures']}"


def test_evaluate_layout_arm_only_rejects_buffer_b_inside_arm1_swing():
    cfg = copy.deepcopy(_load_cfg())
    base_xy = cfg["cells"]["kuka_1_sorter"]["base_xyz"][:2]
    # Place buffer_b well inside ARM #1 reach + 0.30 m clearance
    cfg["pallet_zones"]["buffer_b"]["center_xy"] = [float(base_xy[0]) + 1.50, float(base_xy[1]) - 1.50]
    rep = pl.evaluate_layout_arm_only(cfg, pallet_top_tcp_m=0.260)
    assert not rep["feasible"]
    assert any(f.startswith("BUFFER_SWING:") for f in rep["failures"]), (
        f"Expected BUFFER_SWING failure, got: {rep['failures']}"
    )


def test_rev7_closed_form_prefilter_fast_and_untruncated_signature():
    cfg = _load_cfg()
    base, _ = pl._arm1(cfg)
    pz_cfg = cfg["pallet_zones"]
    fixed_rects = [
        pl._pallet_rect(pz_cfg[k]["center_xy"])
        for k in ("buffer_b", "empty_pallet_stack")
        if k in pz_cfg
    ]

    t0 = time.perf_counter()
    grid = tuple(
        xy for xy in pl._directionless_candidates(cfg, pl._zone_grid(cfg, 0.10))
        if all(pl._rect_gap(pl._pallet_rect(xy), fr) >= pl.PALLET_EDGE_GAP_M - 1e-9 for fr in fixed_rects)
    )
    ab = pl._make_rev7_approach_bounds(base)
    ok_a = [
        xy for xy in grid
        if xy[0] <= pl.REV7_LOAD_A_X_MAX_M + 1e-9
        and pl.REV7_LOAD_A_Y_MIN_M - 1e-9 <= xy[1] <= pl.REV7_LOAD_B_Y_MAX_M + 1e-9
        and pl._rev7_endpoint_j2_to_6_margin(ab, xy, 0.0, "load_a", pl.STACK_COUNT_TEST) >= pl.JOINT_MARGIN_MIN_DEG
    ]
    ok_s = [
        xy for xy in grid
        if xy[0] >= pl.REV7_STACK_X_MIN_M - 1e-9
        and xy[1] <= pl.REV7_STACK_Y_MAX_M + 1e-9
        and pl._rev7_endpoint_j2_to_6_margin(ab, xy, 0.0, "arm1_pallet_stack", pl.STACK_COUNT_TEST) >= pl.JOINT_MARGIN_MIN_DEG
    ]
    elapsed = time.perf_counter() - t0
    assert elapsed < 2.0, f"Closed-form prefilter took {elapsed:.3f}s >= 2.0s"
    assert len(ok_a) > 0 and len(ok_s) > 0

    sig = inspect.signature(pl.optimize_layout_arm_only)
    assert sig.parameters["max_full_evals"].default is None

    pickup = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    a_xy = tuple(map(float, pz_cfg["load_a"]["center_xy"]))
    b_xy = tuple(map(float, pz_cfg["load_b"]["center_xy"]))
    s_xy = tuple(map(float, pz_cfg["arm1_pallet_stack"]["center_xy"]))
    scored_yaws = pl._rev7_best_yaws(base, pickup, a_xy, b_xy, s_xy)
    assert len(scored_yaws) > 2
    assert all(scored_yaws[i][0] >= scored_yaws[i + 1][0] for i in range(len(scored_yaws) - 1))
