"""Standalone CPU unit tests for `isaacsim/` (29.5m x 17.8m scene, 100% independent of ROS 2 `src/`)."""

from __future__ import annotations

import ast
from pathlib import Path
import py_compile
import sys

ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
if str(ISAACSIM_ROOT) not in sys.path:
    sys.path.insert(0, str(ISAACSIM_ROOT))

from decon_booth.decon_booth_builder import (  # noqa: E402
    load_decon_booth_config,
    local_point_to_world,
    solve_ur10_planar_6dof_ik,
)
from decon_booth.decon_fsm import (  # noqa: E402
    KORAD_SURFACE_LIMIT_BQ_CM2,
    DeconProcessFSM,
)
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


def test_facility_29_5m_layout_geometry_reach_and_solid_north_wall():
    cfg = load_facility_config()
    m = validate_facility_layout(cfg)

    assert cfg["facility"]["bounds_m"]["x_max"] == 29.5
    assert cfg["facility"]["central_wall_x_m"] == 18.6
    assert m["arm1_pickup_m"] == 1.85
    assert m["arm1_load_a_m"] < 2.20 and m["arm1_load_b_m"] < 2.20
    assert m["arm1_load_a_max_drum_m"] < 2.80 and m["arm1_load_b_max_drum_m"] < 2.80
    assert abs(m["buffer_edge_gap_m"] - 0.70) < 1e-6
    assert m["buffer_nearest_arm1_m"] > 2.80
    assert m["load_a_west_clearance_m"] >= 3.85
    assert m["load_b_east_clearance_m"] >= 4.10
    assert m["forklift_corridor_m"] >= 7.00

    walls = compute_facility_walls(cfg)
    wall_names = {w.name for w in walls}
    assert "NorthWall_Solid" in wall_names
    assert not any("LintelA" in n or "LintelB" in n for n in wall_names)
    assert len(walls) >= 36


def test_auto_door_interlocks_and_decon_dwell():
    ctrl = AutoDoorController()

    # 1. RPM radiation alarm blocks Clean Auto-Door
    ctrl.set_rpm_alarm(True)
    res = ctrl.request_open("clean_auto_door", "forklift_b")
    assert not res.approved and "RPM" in res.reason
    ctrl.set_rpm_alarm(False)
    assert ctrl.request_open("clean_auto_door", "forklift_b").approved
    ctrl.step(3.0)
    assert ctrl.doors["clean_auto_door"].is_open

    # 2. Patrol Airlock strict mutual exclusion (ZERO simultaneous open)
    assert ctrl.request_open("patrol_airlock_north", "nova_carter").approved
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    blocked = ctrl.request_open("patrol_airlock_south", "nova_carter")
    assert not blocked.approved and "INTERLOCK" in blocked.reason
    assert ctrl.check_airlock_invariant()

    # Close North -> open South -> enter -> close South -> exit Quarantine (mandatory 3s decon!)
    ctrl.request_close("patrol_airlock_north", "nova_carter")
    ctrl.step(3.0)
    assert ctrl.doors["patrol_airlock_north"].is_closed
    assert ctrl.request_open("patrol_airlock_south", "nova_carter").approved
    ctrl.step(3.0)
    ctrl.request_close("patrol_airlock_south", "nova_carter")
    ctrl.step(3.0)

    exit_res = ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    assert exit_res.approved and exit_res.action == "DECON_DWELL"
    ctrl.step(1.5)
    assert ctrl.doors["patrol_airlock_north"].is_closed
    ctrl.step(2.0)
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    assert ctrl.check_airlock_invariant()

    # 3. Hot Cell Exit Airlock requires lid_sealed=True AND decon_fail_shutter closed
    assert not ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=False).approved
    assert ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=True).approved

    # 4. Global E-Stop closes every door & rejects opens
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

    for _ in range(1500):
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

    # Verify exact 3-step Forklift exchange order for Grade A (4 drums: D_PASS_A + D_CLEAN_A1..3):
    # STEP1_TO_BUFFER (0.70m straight South) -> STEP2_REFILL_EMPTY (from +x West!) -> STEP3_DELIVER_BAY
    steps = [h["step"] for h in router.exchange_history]
    assert steps == ["STEP1_TO_BUFFER", "STEP2_REFILL_EMPTY", "STEP3_DELIVER_BAY"]
    assert router.exchange_history[1]["approach_dir"] == "+x"
    assert router.empty_stack_remaining == init_empty - 1
    assert len(router.delivered_bay_a) == 1
    assert router.buffer_a_pallet is None


def test_decon_booth_builder_and_fsm_standalone():
    cfg = load_decon_booth_config()
    assert cfg["booth_prim_path"] == "/World/Facility/Enclosures/DeconBooth"
    assert cfg["booth_rect_xy"] == [3.90, 3.80, 7.20, 8.50]
    assert cfg["turntable_center_xyz"] == (5.55, 5.80, 0.0)
    assert cfg["default_spray_mode"] == "cone"

    world_pt = local_point_to_world(cfg["turntable_center_xyz"], cfg["yaw_deg"], (0.0, 1.55, 0.16))
    assert abs(world_pt[0] - 5.55) < 1e-6
    assert abs(world_pt[1] - 7.35) < 1e-6

    q = solve_ur10_planar_6dof_ik((-1.15, 0.0, 0.42), (-0.60, 0.0, 0.65), (1.0, 0.0, 0.0))
    assert q.shape == (6,)
    assert all(abs(float(v)) <= 3.2 for v in q)

    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    assert fsm.start("DRUM_STANDALONE_01", scenario="loose", seed=42)
    tel = None
    for _ in range(700):
        tel = fsm.step(0.05)
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break
    assert tel is not None and tel.stage == "DECON_PASS"
    assert tel.clean_cells == 36 and tel.max_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2


def test_carter_usd_setup_and_isaacsim_package_isolation():
    """Verify zero package shadowing, zero src/ nuclear_* imports, zero rclpy in pure builders, and 100% py_compile."""
    assert callable(prune_unused_carter_sensors)
    assert callable(configure_carter_ros2_namespace)
    assert callable(configure_on_demand_snapshot_camera)

    # CRITICAL: isaacsim/ root MUST NEVER have __init__.py (would shadow NVIDIA's `isaacsim` package)
    assert not (ISAACSIM_ROOT / "__init__.py").exists(), "isaacsim/__init__.py must NOT exist!"

    forbidden_roots = {"isaacpjt", "nuclear_manager", "nuclear_fleet_nav", "nuclear_decon_arm", "nuclear_interfaces"}
    forbidden_isaacsim_subpkgs = {"facility", "decon_booth", "nova_carter", "assets", "config"}
    pure_builder_files = {
        "layout_spec.py",
        "facility_builder.py",
        "auto_door_controller.py",
        "conveyor_router.py",
        "mockup_pallet_factory.py",
        "render_floorplan.py",
        "decon_booth_builder.py",
        "carter_usd_setup.py",
    }

    py_files = sorted(p for p in ISAACSIM_ROOT.rglob("*.py") if "__pycache__" not in p.parts)
    assert len(py_files) >= 15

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
                            f"{py_path} imports local folder via 'isaacsim.{sub}' (breaks under NVIDIA Isaac Sim)"
                        )
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split(".")[0]
                assert top not in forbidden_roots, f"{py_path} imports forbidden ROS/legacy module {node.module}"
                if top == "isaacsim":
                    parts = node.module.split(".")
                    if len(parts) > 1:
                        assert parts[1] not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder via '{node.module}' (breaks under NVIDIA Isaac Sim)"
                        )
                    for alias in node.names:
                        assert alias.name not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder 'from isaacsim import {alias.name}'"
                        )
