"""Unit tests for 32-cell 3D geometric coverage decon engine & 2-tank wet spray FSM."""

from pathlib import Path
import py_compile
import pytest

from nuclear_decon_arm.decon_engine import (
    KORAD_SURFACE_LIMIT_BQ_CM2,
    DeconProcessFSM,
    DrumSurfaceGrid,
)

REPO_ROOT = Path(__file__).resolve().parents[3]


def test_spray_away_or_backface_does_not_clean_drum():
    """Prove contamination ONLY decreases where nozzle 3D ray physically strikes front face."""
    grid = DrumSurfaceGrid(scenario="loose", seed=10)
    before = [c.current_bq_cm2 for c in grid.cells]

    # Spray pointing away (-X instead of +X toward drum at origin)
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

    # Spray from too far away (> 0.65m max range)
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


def test_full_loose_decon_cycle_cleans_all_32_cells_and_passes():
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    fsm.start(drum_id="DRUM_LOOSE_01", scenario="loose", seed=42)

    saw_tank1 = False
    saw_tank2 = False
    saw_dry = False
    dt = 0.05
    tel = None
    for _ in range(500):
        tel = fsm.step(dt)
        if tel.tank1_chem_valve_open:
            saw_tank1 = True
            assert tel.tank2_rinse_valve_open is False
        if tel.tank2_rinse_valve_open:
            saw_tank2 = True
            assert tel.tank1_chem_valve_open is False
        if tel.air_knife_active:
            saw_dry = True
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break

    assert tel is not None
    assert saw_tank1 and saw_tank2 and saw_dry
    assert tel.stage == "DECON_PASS"
    assert tel.verdict == "DECON_PASS"
    assert tel.clean_cells == 32
    assert tel.coverage_pct == pytest.approx(100.0)
    assert tel.max_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2
    assert tel.drain_effluent_l > 2.0


def test_stubborn_fixed_contamination_fails_and_routes_to_overpack():
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    fsm.start(drum_id="DRUM_FIXED_01", scenario="fixed", seed=42)

    tel = None
    for _ in range(500):
        tel = fsm.step(0.05)
        if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK"):
            break

    assert tel is not None
    assert tel.stage == "DECON_FAIL_OVERPACK"
    assert tel.verdict == "DECON_FAIL_OVERPACK"
    assert tel.max_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2
    assert tel.clean_cells < 32


def test_estop_abort_closes_both_valves_and_leaves_contamination():
    fsm = DeconProcessFSM(chem_duration_sec=8.0, rinse_duration_sec=8.0, dry_duration_sec=2.0)
    fsm.start(drum_id="DRUM_ABORT_01", scenario="loose", seed=7)

    for _ in range(30):  # 1.5s into chem spray
        fsm.step(0.05)
    tel = fsm.abort("FACILITY_ESTOP")

    assert tel.stage == "ABORTED"
    assert tel.verdict == "ABORTED"
    assert tel.tank1_chem_valve_open is False
    assert tel.tank2_rinse_valve_open is False
    assert tel.max_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2


def test_poc6_script_compiles_cleanly():
    poc6 = REPO_ROOT / "src" / "nuclear_decon_arm" / "scripts" / "poc6_decon_arm_sim.py"
    assert poc6.is_file()
    py_compile.compile(str(poc6), doraise=True)
