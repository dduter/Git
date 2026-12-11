"""Standalone CPU unit tests for `isaacsim/scene/facility` & `isaacsim/nova_carter` (100% ROS 2 independent)."""

from __future__ import annotations

import ast
from pathlib import Path
import py_compile
import sys

SCENE_DIR = Path(__file__).resolve().parents[1]
ISAACSIM_ROOT = SCENE_DIR.parent
for _p in (SCENE_DIR, ISAACSIM_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter  # noqa: E402
from facility.layout_spec import (  # noqa: E402
    compute_facility_walls,
    load_facility_config,
    validate_facility_layout,
)
from nova_carter.carter_usd_setup import (  # noqa: E402
    configure_carter_ros2_namespace,
    configure_on_demand_snapshot_camera,
    prune_unused_carter_sensors,
)


def test_facility_36x20m_shielded_layout_lead_glass_and_32_slots():
    cfg = load_facility_config()
    m = validate_facility_layout(cfg)

    assert cfg["facility"]["bounds_m"]["x_max"] == 36.0
    assert cfg["facility"]["bounds_m"]["y_max"] == 20.0
    assert cfg["facility"]["central_wall_x_m"] == 19.6
    assert m["outer_wall_t_m"] == 0.80
    assert m["central_wall_t_m"] == 1.00
    assert m["hotcell_wall_t_m"] == 0.60
    assert m["total_storage_slots"] == 32
    assert all(len(z["slots_xy"]) == 8 for z in cfg["storage_zones"].values())

    assert m["arm1_pickup_m"] == 1.85
    assert m["arm1_load_a_m"] < 2.20 and m["arm1_load_b_m"] < 2.20
    assert m["arm1_load_a_max_drum_m"] < 2.80 and m["arm1_load_b_max_drum_m"] < 2.80
    assert abs(m["buffer_edge_gap_m"] - 0.70) < 1e-6
    assert m["buffer_nearest_arm1_m"] > 2.80
    assert m["load_a_west_clearance_m"] >= 4.00
    assert m["load_b_east_clearance_m"] >= 4.50
    assert m["forklift_corridor_m"] >= 7.20

    walls = compute_facility_walls(cfg)
    by_name = {w.name: w for w in walls}
    assert "NorthWall_Solid" in by_name
    assert not any("LintelA" in n or "LintelB" in n for n in by_name)
    assert by_name["NorthWall_Solid"].sy == 0.80
    assert by_name["CentralWall_Mid"].sx == 1.00 and by_name["CentralWall_Mid"].material == "concrete_heavy"
    assert by_name["StorageDivider_Main"].sy == 1.00 and by_name["StorageDivider_Main"].material == "concrete_heavy"
    assert "HotCell_North_LeadGlass" in by_name and "HotCell_East_LeadGlass" in by_name
    assert by_name["HotCell_North_LeadGlass"].material == "lead_glass"
    assert by_name["HotCell_North_LeadGlass"].collide is False
    assert by_name["HotCell_East_LeadGlass"].collide is False


def test_auto_door_interlocks_3stage_decon_and_time_scaling():
    # 1. Default 15.0x demo time-scaling (60.0s real plant cycle -> 4.0s demo wall time)
    ctrl = AutoDoorController()
    assert ctrl.decon_time_scale == 15.0
    assert ctrl.doors["patrol_airlock_north"].decon_real_spec_sec == 60.0
    assert ctrl.doors["patrol_airlock_north"].decon_dwell_sec == 4.0

    ctrl.set_rpm_alarm(True)
    res = ctrl.request_open("clean_auto_door", "forklift_b")
    assert not res.approved and "RPM" in res.reason
    ctrl.set_rpm_alarm(False)
    assert ctrl.request_open("clean_auto_door", "forklift_b").approved
    ctrl.step(3.0)
    assert ctrl.doors["clean_auto_door"].is_open

    assert ctrl.request_open("patrol_airlock_north", "nova_carter").approved
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    blocked = ctrl.request_open("patrol_airlock_south", "nova_carter")
    assert not blocked.approved and "INTERLOCK" in blocked.reason
    assert ctrl.check_airlock_invariant()

    ctrl.request_close("patrol_airlock_north", "nova_carter")
    ctrl.step(3.0)
    assert ctrl.doors["patrol_airlock_north"].is_closed
    assert ctrl.request_open("patrol_airlock_south", "nova_carter").approved
    ctrl.step(3.0)
    ctrl.request_close("patrol_airlock_south", "nova_carter")
    ctrl.step(3.0)

    # Exit Quarantine -> Clean: verify 3-Stage WASH (25s) -> AIR_DRY (20s) -> RPM_VERIFY (15s) -> PASS
    exit_res = ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    assert exit_res.approved and exit_res.action == "DECON_DWELL"
    d_north = ctrl.doors["patrol_airlock_north"]
    assert d_north.decon_substage == "WASH"

    ctrl.step(1.0)  # 15.0s real elapsed -> still [1/3 WASH]
    assert d_north.is_closed and d_north.decon_substage == "WASH"
    assert "[1/3 WASH]" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(1.0)  # 30.0s real elapsed -> [2/3 AIR_DRY]
    assert d_north.is_closed and d_north.decon_substage == "AIR_DRY"
    assert "[2/3 AIR_DRY]" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(1.5)  # 52.5s real elapsed -> [3/3 RPM_VERIFY]
    assert d_north.is_closed and d_north.decon_substage == "RPM_VERIFY"
    assert "PASS" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(0.6)  # >60.0s real elapsed -> dwell done, target_open=True, substage=PASS
    assert d_north.decon_substage == "PASS" and d_north.target_open is True
    ctrl.step(2.0)
    assert d_north.is_open
    assert ctrl.check_airlock_invariant()

    logged_events = [e["event"] for e in ctrl.event_log]
    assert "DECON_STAGE_1_WASH" in logged_events
    assert "DECON_STAGE_2_AIR_DRY" in logged_events
    assert "DECON_STAGE_3_RPM_VERIFY" in logged_events
    assert "DECON_PASS_VERIFIED_OPEN" in logged_events

    # 2. Real-time 1.0x plant mode (60.0s full wall dwell)
    ctrl_rt = AutoDoorController(decon_time_scale=1.0)
    assert ctrl_rt.doors["quarantine_auto_door"].decon_dwell_sec == 60.0
    res_rt = ctrl_rt.request_open("quarantine_auto_door", "forklift_b", from_quarantine=True)
    assert res_rt.approved and res_rt.decon_dwell_sec == 60.0
    ctrl_rt.step(30.0)
    assert ctrl_rt.doors["quarantine_auto_door"].is_closed
    assert ctrl_rt.doors["quarantine_auto_door"].decon_substage == "AIR_DRY"
    ctrl_rt.step(20.0)
    assert ctrl_rt.doors["quarantine_auto_door"].decon_substage == "RPM_VERIFY"
    ctrl_rt.step(13.0)
    assert ctrl_rt.doors["quarantine_auto_door"].is_open

    assert not ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=False).approved
    assert ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=True).approved

    ctrl.set_estop(True)
    ctrl.step(5.0)
    assert all(d.is_closed for d in ctrl.doors.values())
    assert not ctrl.request_open("clean_auto_door", "forklift_b").approved


def test_conveyor_4_drum_cases_and_3step_forklift_exchange():
    router = FacilityConveyorRouter()
    init_empty = router.empty_stack_remaining
    init_lids = router.lid_magazine.remaining_lids

    drums = [
        DrumSpecInput("D_HIGH", legal_grade="A", dose_msvh=3.2, surface_bq_cm2=0.8),
        DrumSpecInput("D_DMG", legal_grade="B", dose_msvh=0.4, surface_bq_cm2=0.5, damaged=True),
        DrumSpecInput("D_PASS_A", legal_grade="A", dose_msvh=0.7, surface_bq_cm2=12.0, post_decon_bq_cm2=1.0),
        DrumSpecInput("D_PASS_B", legal_grade="B", dose_msvh=0.3, surface_bq_cm2=9.5, post_decon_bq_cm2=2.0),
        DrumSpecInput("D_FAIL", legal_grade="B", dose_msvh=0.6, surface_bq_cm2=15.0, post_decon_bq_cm2=6.5),
        DrumSpecInput("D_CLEAN_A1", legal_grade="A", dose_msvh=0.6, surface_bq_cm2=0.3),
        DrumSpecInput("D_CLEAN_A2", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=0.2),
        DrumSpecInput("D_CLEAN_A3", legal_grade="A", dose_msvh=0.4, surface_bq_cm2=0.1),
    ]
    for d in drums:
        router.inject_drum(d)

    for _ in range(1600):
        router.step(0.1)
        assert router.doors.check_airlock_invariant()
        if len(router.completed_drums) == len(drums) and router.active_exchange is None and not router.exchange_queue:
            break

    by_id = {c["drum_id"]: c for c in router.completed_drums}
    assert len(by_id) == len(drums)
    assert by_id["D_HIGH"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_HIGH"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert by_id["D_DMG"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_DMG"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert by_id["D_PASS_A"]["route"] == "DECON_PASS" and by_id["D_PASS_A"]["delivered_target"] == "LOAD_A"
    assert by_id["D_PASS_B"]["route"] == "DECON_PASS" and by_id["D_PASS_B"]["delivered_target"] == "LOAD_B"
    assert by_id["D_FAIL"]["route"] == "DECON_FAIL" and by_id["D_FAIL"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert not by_id["D_FAIL"]["exposed_to_open_air_while_contam"]
    assert router.lid_magazine.remaining_lids == init_lids - 3
    assert len(router.outfeed_sealed_320l) == 3

    steps = [h["step"] for h in router.exchange_history]
    assert steps == ["STEP1_TO_BUFFER", "STEP2_REFILL_EMPTY", "STEP3_DELIVER_BAY"]
    assert router.exchange_history[1]["approach_dir"] == "+x"
    assert router.empty_stack_remaining == init_empty - 1
    assert len(router.delivered_bay_a) == 1
    assert router.buffer_a_pallet is None


def test_carter_usd_setup_and_isaacsim_package_isolation():
    assert callable(prune_unused_carter_sensors)
    assert callable(configure_carter_ros2_namespace)
    assert callable(configure_on_demand_snapshot_camera)

    # CRITICAL: neither isaacsim/ nor isaacsim/scene/ may have __init__.py
    assert not (ISAACSIM_ROOT / "__init__.py").exists(), "isaacsim/__init__.py must NOT exist!"
    assert not (SCENE_DIR / "__init__.py").exists(), "isaacsim/scene/__init__.py must NOT exist!"

    forbidden_roots = {"isaacpjt", "nuclear_manager", "nuclear_fleet_nav", "nuclear_decon_arm", "nuclear_interfaces"}
    forbidden_isaacsim_subpkgs = {"scene", "facility", "nova_carter", "assets", "config"}
    pure_builder_files = {
        "layout_spec.py",
        "facility_builder.py",
        "auto_door_controller.py",
        "conveyor_router.py",
        "mockup_pallet_factory.py",
        "render_floorplan.py",
        "carter_usd_setup.py",
    }

    target_dirs = (SCENE_DIR / "facility", ISAACSIM_ROOT / "nova_carter")
    py_files = sorted(
        p for d in target_dirs for p in d.rglob("*.py") if "__pycache__" not in p.parts
    )
    assert len(py_files) >= 10

    for py_path in py_files:
        py_compile.compile(str(py_path), doraise=True)
        src_text = py_path.read_text(encoding="utf-8")
        if py_path.name in pure_builder_files:
            assert "import rclpy" not in src_text and "from rclpy" not in src_text, (
                f"ROS 2 rclpy leaked into pure Isaac builder {py_path}"
            )
        tree = ast.parse(src_text, filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split(".")[0]
                    assert top not in forbidden_roots, f"{py_path} imports forbidden ROS/legacy module {alias.name}"
                    if top == "isaacsim" and "." in alias.name:
                        sub = alias.name.split(".")[1]
                        assert sub not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder via 'isaacsim.{sub}'"
                        )
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split(".")[0]
                assert top not in forbidden_roots, f"{py_path} imports forbidden ROS/legacy module {node.module}"
                if top == "isaacsim":
                    parts = node.module.split(".")
                    if len(parts) > 1:
                        assert parts[1] not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder via '{node.module}'"
                        )
