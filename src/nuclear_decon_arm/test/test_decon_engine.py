"""Unit tests for UR10 36-cell (32 side + 4 top-lid) decon engine, Spot Re-Spray, Airlock & LRS Sump."""

from pathlib import Path
import py_compile
import pytest

from nuclear_decon_arm.decon_engine import (
    KORAD_SURFACE_LIMIT_BQ_CM2,
    DeconProcessFSM,
    DrumSurfaceGrid,
)

PKG_ROOT = Path(__file__).resolve().parents[1]


def test_spray_away_or_backface_does_not_clean_drum():
    """Prove contamination ONLY decreases where nozzle 3D ray physically strikes exposed front/top faces."""
    grid = DrumSurfaceGrid(scenario="loose", seed=10)
    assert len(grid.cells) == 36
    before = [c.current_bq_cm2 for c in grid.cells]

    hits_away = grid.apply_nozzle_spray(
        nozzle_pos_xyz=(-0.60, 0.0, 0.60),
        nozzle_dir_xyz=(-1.0, 0.0, 0.0),
        drum_center_xy=(0.0, 0.0),
        drum_base_z=0.16,
        drum_yaw_rad=0.0,
        dt=1.0,
        stage="RINSE_SPRAY",
    )
    assert hits_away == []
    assert [c.current_bq_cm2 for c in grid.cells] == pytest.approx(before)

    hits_far = grid.apply_nozzle_spray(
        nozzle_pos_xyz=(-2.0, 0.0, 0.60),
        nozzle_dir_xyz=(1.0, 0.0, 0.0),
        drum_center_xy=(0.0, 0.0),
        drum_base_z=0.16,
        drum_yaw_rad=0.0,
        dt=1.0,
        stage="RINSE_SPRAY",
    )
    assert hits_far == []
    assert [c.current_bq_cm2 for c in grid.cells] == pytest.approx(before)


def test_full_loose_decon_cycle_cleans_all_36_cells_including_top_lid_and_passes():
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    assert fsm.start(drum_id="DRUM_LOOSE_01", scenario="loose", seed=42) is True

    stages_seen = set()
    tel = None
    for _ in range(700):
        tel = fsm.step(0.05)
        stages_seen.add(tel.stage)
        # Airlock invariant: North & East shutters NEVER open simultaneously
        assert not (tel.north_shutter_open and tel.east_shutter_open)
        if tel.tank1_chem_valve_open or tel.tank2_rinse_valve_open:
            assert tel.north_shutter_open is False and tel.east_shutter_open is False
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break

    assert tel is not None
    assert {"LOADING", "CHEM_SPRAY", "RINSE_SPRAY", "AIR_DRY", "VERIFY", "UNLOADING", "DECON_PASS"}.issubset(stages_seen)
    assert tel.stage == "DECON_PASS"
    assert tel.clean_cells == 36
    assert tel.coverage_pct == pytest.approx(100.0)
    assert tel.max_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2
    assert tel.drum_world_xy[0] > 0.8  # Discharged out East Exit Dock
    assert tel.drain_effluent_l > 2.0


def test_adaptive_spot_respray_recovers_heavy_removable_hotspot():
    """6-DOF UR10 detects residual hotspot on VERIFY -> runs 1x targeted close-range SPOT_RESPRAY -> PASS."""
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=1.5)
    assert fsm.start(drum_id="DRUM_SPOT_01", scenario="spot", seed=42) is True

    saw_spot = False
    tel = None
    for _ in range(800):
        tel = fsm.step(0.05)
        if tel.stage == "SPOT_RESPRAY":
            saw_spot = True
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break

    assert tel is not None
    assert saw_spot is True
    assert tel.spot_respray_count == 1
    assert tel.stage == "DECON_PASS"
    assert tel.clean_cells == 36


def test_stubborn_fixed_contamination_fails_even_after_spot_respray():
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=1.5)
    assert fsm.start(drum_id="DRUM_FIXED_01", scenario="fixed", seed=42) is True

    tel = None
    for _ in range(800):
        tel = fsm.step(0.05)
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break

    assert tel is not None
    assert tel.spot_respray_count == 1
    assert tel.stage == "DECON_FAIL_OVERPACK"
    assert tel.verdict == "DECON_FAIL_OVERPACK"
    assert tel.max_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2
    assert tel.clean_cells < 36


def test_estop_abort_closes_both_valves_and_locks_shutters():
    fsm = DeconProcessFSM(load_duration_sec=0.0, chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    assert fsm.start(drum_id="DRUM_ABORT_01", scenario="loose", seed=7) is True

    for _ in range(30):
        fsm.step(0.05)
    tel = fsm.abort("FACILITY_ESTOP")

    assert tel.stage == "ABORTED"
    assert tel.tank1_chem_valve_open is False
    assert tel.tank2_rinse_valve_open is False
    assert tel.north_shutter_open is False
    assert tel.east_shutter_open is False
    assert tel.max_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2


def test_lrs_drain_sump_interlock():
    fsm = DeconProcessFSM(drain_sump_capacity_l=10.0)
    fsm.lrs_pump_fault = True
    fsm.drain_effluent_l = 9.5  # 95% >= 90% interlock
    ok, msg = fsm.can_start()
    assert ok is False and "90%" in msg
    assert fsm.start(drum_id="DRUM_BLOCKED") is False

    fsm.lrs_pump_fault = False
    fsm._update_sump_and_lrs(dt=15.0, added_l=0.0)
    assert fsm.sump_level_pct <= 30.0
    assert fsm.can_start()[0] is True


def test_decon_arm_package_is_pure_ros2_and_synced_with_isaacsim_if_present():
    """Ensure nuclear_decon_arm has zero Isaac Sim dependencies while staying synced when monorepo is present."""
    import ast
    import sys

    forbidden = {"isaacsim", "omni", "pxr", "isaacpjt"}
    py_files = sorted(p for p in PKG_ROOT.rglob("*.py") if "__pycache__" not in p.parts)
    assert len(py_files) >= 4
    for py_path in py_files:
        py_compile.compile(str(py_path), doraise=True)
        tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert alias.name.split(".")[0] not in forbidden, f"{py_path} imports {alias.name}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] not in forbidden, f"{py_path} imports {node.module}"

    isaac_dir = PKG_ROOT.parents[1] / "isaacsim"
    if (isaac_dir / "decon_booth" / "decon_fsm.py").is_file():
        if str(isaac_dir) not in sys.path:
            sys.path.insert(0, str(isaac_dir))
        from decon_booth.decon_fsm import DeconProcessFSM as SimDeconFSM

        ros_fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
        sim_fsm = SimDeconFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
        ros_fsm.start("SYNC_CHK", scenario="spot", seed=42)
        sim_fsm.start("SYNC_CHK", scenario="spot", seed=42)
        for _ in range(50):
            t1 = ros_fsm.step(0.1)
            t2 = sim_fsm.step(0.1)
            assert t1.stage == t2.stage
            assert t1.max_bq_cm2 == pytest.approx(t2.max_bq_cm2)


def test_decon_ros_bridge_estop_aborts_loading_and_blocks_duplicate_start():
    import rclpy
    from std_msgs.msg import Bool
    from nuclear_decon_arm.decon_ros_bridge import ACTIVE_DECON_STAGES, DeconRosBridge

    assert "LOADING" in ACTIVE_DECON_STAGES
    assert "SPOT_RESPRAY" in ACTIVE_DECON_STAGES
    assert "UNLOADING" in ACTIVE_DECON_STAGES

    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    node = None
    try:
        fsm = DeconProcessFSM(load_duration_sec=2.0, chem_duration_sec=4.0, rinse_duration_sec=4.0, dry_duration_sec=1.0)
        node = DeconRosBridge(fsm=fsm, default_scenario="loose", node_name="test_decon_bridge")

        ok1, _ = node.start_cycle(drum_id="DRUM_BRIDGE_01", scenario="spot")
        assert ok1 is True
        assert fsm.stage == "LOADING"

        # Duplicate start while active must be rejected
        ok_dup, msg_dup = node.start_cycle(drum_id="DRUM_BRIDGE_02")
        assert ok_dup is False and "진행 중" in msg_dup

        # E-Stop during LOADING (previously missed!) must immediately abort
        node._on_estop(Bool(data=True))
        assert fsm.stage == "ABORTED"
        assert fsm.north_shutter_open is False
        assert fsm.east_shutter_open is False

        # Start while E-Stop active must be blocked
        ok_estop, _ = node.start_cycle(drum_id="DRUM_BRIDGE_03")
        assert ok_estop is False
    finally:
        if node is not None:
            node.destroy_node()
        if inited_here and rclpy.ok():
            rclpy.shutdown()
