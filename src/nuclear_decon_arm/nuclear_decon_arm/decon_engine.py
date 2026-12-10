"""32-Cell 3D Geometric Coverage Decontamination Engine & 2-Tank Wet Spray FSM.

Models real KORAD / KHNP 200L drum outer surface decontamination:
- Standard 200L drum: diameter 0.600m (radius 0.300m), height 0.884m
- Surface divided into n_theta (8) azimuthal sectors x n_z (4) vertical bands = 32 cells
- Removable beta/gamma surface contamination acceptance threshold: <= 4.0 Bq/cm^2
- 2-Tank Wet Spray Process:
    1. CHEM_SPRAY  (Tank 1: chemical/foam agent)  -> loosens surface contamination
    2. RINSE_SPRAY (Tank 2: demineralized water)  -> high-pressure flush into drain sump (LRS)
    3. AIR_DRY     (Air knife drying)
    4. VERIFY      (Post-decon surface smear/monitor check against 4.0 Bq/cm^2)
       -> DECON_PASS (cleared for Clean Bay A/B) OR DECON_FAIL_OVERPACK (route to 320L overpack)
- Contamination ONLY decreases on cells physically struck by the nozzle 3D spray cone
  (distance, spray half-angle, and front-face surface normal verified every tick).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple
import numpy as np


DRUM_RADIUS_M = 0.300
DRUM_HEIGHT_M = 0.884
KORAD_SURFACE_LIMIT_BQ_CM2 = 4.0  # Korean regulatory / KORAD beta-gamma removable limit


@dataclass
class SurfaceCell:
    index: int
    theta_idx: int
    z_idx: int
    local_theta_rad: float
    local_z_m: float
    initial_bq_cm2: float
    current_bq_cm2: float
    floor_bq_cm2: float = 0.35
    chem_exposure_sec: float = 0.0
    rinse_exposure_sec: float = 0.0

    @property
    def is_clean(self) -> bool:
        return self.current_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2

    @property
    def removal_ratio(self) -> float:
        denom = max(1e-6, self.initial_bq_cm2 - self.floor_bq_cm2)
        val = (self.initial_bq_cm2 - self.current_bq_cm2) / denom
        return max(0.0, min(1.0, val))


@dataclass
class DeconTelemetry:
    stage: str
    drum_id: str
    scenario: str
    elapsed_sec: float
    stage_elapsed_sec: float
    tank1_chem_valve_open: bool
    tank2_rinse_valve_open: bool
    air_knife_active: bool
    turntable_yaw_rad: float
    nozzle_target_xyz: Tuple[float, float, float]
    nozzle_target_dir: Tuple[float, float, float]
    hit_cell_indices: List[int] = field(default_factory=list)
    clean_cells: int = 0
    total_cells: int = 32
    coverage_pct: float = 0.0
    max_bq_cm2: float = 0.0
    mean_bq_cm2: float = 0.0
    drain_effluent_l: float = 0.0
    verdict: str = "IN_PROGRESS"  # IN_PROGRESS, DECON_PASS, DECON_FAIL_OVERPACK, ABORTED
    note: str = ""

    def to_dict(self) -> Dict:
        return {
            "stage": self.stage,
            "drum_id": self.drum_id,
            "scenario": self.scenario,
            "elapsed_sec": round(self.elapsed_sec, 2),
            "stage_elapsed_sec": round(self.stage_elapsed_sec, 2),
            "tank1_chem_valve_open": self.tank1_chem_valve_open,
            "tank2_rinse_valve_open": self.tank2_rinse_valve_open,
            "air_knife_active": self.air_knife_active,
            "turntable_yaw_deg": round(math.degrees(self.turntable_yaw_rad) % 360.0, 1),
            "clean_cells": self.clean_cells,
            "total_cells": self.total_cells,
            "coverage_pct": round(self.coverage_pct, 1),
            "max_bq_cm2": round(self.max_bq_cm2, 2),
            "mean_bq_cm2": round(self.mean_bq_cm2, 2),
            "surface_limit_bq_cm2": KORAD_SURFACE_LIMIT_BQ_CM2,
            "drain_effluent_l": round(self.drain_effluent_l, 2),
            "verdict": self.verdict,
            "note": self.note,
        }


class DrumSurfaceGrid:
    """32-cell cylindrical surface contamination model with 3D nozzle ray/cone intersection."""

    def __init__(
        self,
        drum_radius_m: float = DRUM_RADIUS_M,
        drum_height_m: float = DRUM_HEIGHT_M,
        n_theta: int = 8,
        n_z: int = 4,
        scenario: str = "loose",
        seed: int = 42,
    ):
        self.drum_radius_m = float(drum_radius_m)
        self.drum_height_m = float(drum_height_m)
        self.n_theta = int(n_theta)
        self.n_z = int(n_z)
        self.scenario = str(scenario).lower()
        self.cells: List[SurfaceCell] = []
        self._init_cells(seed)

    def _init_cells(self, seed: int) -> None:
        rng = np.random.default_rng(seed)
        self.cells.clear()
        idx = 0
        dz = self.drum_height_m / self.n_z
        dtheta = (2.0 * math.pi) / self.n_theta
        for iz in range(self.n_z):
            z_center = (iz + 0.5) * dz
            for it in range(self.n_theta):
                theta_center = it * dtheta
                init_bq = float(rng.uniform(16.0, 26.0))
                floor_bq = 0.35
                # "fixed" scenario: stubborn embedded contamination on 3 cells that wet spray cannot clear
                if self.scenario == "fixed" and iz in (1, 2) and it in (0, 1):
                    init_bq = float(rng.uniform(24.0, 32.0))
                    floor_bq = 6.8
                self.cells.append(
                    SurfaceCell(
                        index=idx,
                        theta_idx=it,
                        z_idx=iz,
                        local_theta_rad=theta_center,
                        local_z_m=z_center,
                        initial_bq_cm2=init_bq,
                        current_bq_cm2=init_bq,
                        floor_bq_cm2=floor_bq,
                    )
                )
                idx += 1

    def get_cell_world_pose(
        self,
        cell: SurfaceCell,
        drum_center_xy: Tuple[float, float],
        drum_base_z: float,
        drum_yaw_rad: float,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return (world_position_xyz, outward_unit_normal_xyz) of a cylindrical cell."""
        ang = cell.local_theta_rad + drum_yaw_rad
        nx = math.cos(ang)
        ny = math.sin(ang)
        pos = np.array(
            [
                drum_center_xy[0] + self.drum_radius_m * nx,
                drum_center_xy[1] + self.drum_radius_m * ny,
                drum_base_z + cell.local_z_m,
            ],
            dtype=np.float64,
        )
        normal = np.array([nx, ny, 0.0], dtype=np.float64)
        return pos, normal

    def apply_nozzle_spray(
        self,
        nozzle_pos_xyz: Tuple[float, float, float] | np.ndarray,
        nozzle_dir_xyz: Tuple[float, float, float] | np.ndarray,
        drum_center_xy: Tuple[float, float],
        drum_base_z: float,
        drum_yaw_rad: float,
        dt: float,
        stage: str,
        max_range_m: float = 0.65,
        min_range_m: float = 0.08,
        cone_half_angle_deg: float = 28.0,
    ) -> List[int]:
        """Update contamination ONLY for cells physically hit by the nozzle 3D spray cone."""
        if dt <= 0.0 or stage not in ("CHEM_SPRAY", "RINSE_SPRAY"):
            return []

        npos = np.asarray(nozzle_pos_xyz, dtype=np.float64)
        ndir = np.asarray(nozzle_dir_xyz, dtype=np.float64)
        norm_d = float(np.linalg.norm(ndir))
        if norm_d < 1e-6:
            return []
        ndir = ndir / norm_d

        cos_half = math.cos(math.radians(cone_half_angle_deg))
        hit_indices: List[int] = []

        for cell in self.cells:
            cpos, cnormal = self.get_cell_world_pose(cell, drum_center_xy, drum_base_z, drum_yaw_rad)
            vec = cpos - npos
            dist = float(np.linalg.norm(vec))
            if dist < min_range_m or dist > max_range_m:
                continue
            ray = vec / dist

            # 1. Must lie inside nozzle spray cone
            cone_align = float(np.dot(ray, ndir))
            if cone_align < cos_half:
                continue

            # 2. Must hit front side of steel drum (cannot spray through drum body)
            front_align = float(np.dot(-ray, cnormal))
            if front_align < 0.25:
                continue

            # Distance & angle efficiency factor (optimal around 0.25~0.35m)
            dist_eff = max(0.25, 1.0 - abs(dist - 0.30) / 0.40)
            eff = dist_eff * max(0.3, front_align)

            if stage == "CHEM_SPRAY":
                cell.chem_exposure_sec += dt * eff
                # Chemical foam loosens and removes initial ~45-55% of loose contamination
                decay = 1.35 * eff * dt
                cell.current_bq_cm2 = cell.floor_bq_cm2 + (cell.current_bq_cm2 - cell.floor_bq_cm2) * math.exp(-decay)
            elif stage == "RINSE_SPRAY":
                cell.rinse_exposure_sec += dt * eff
                # Chemical pretreatment significantly boosts high-pressure pure water rinse efficiency
                chem_boost = 1.0 + min(2.4, cell.chem_exposure_sec * 2.2)
                decay = 3.2 * chem_boost * eff * dt
                cell.current_bq_cm2 = cell.floor_bq_cm2 + (cell.current_bq_cm2 - cell.floor_bq_cm2) * math.exp(-decay)

            hit_indices.append(cell.index)

        return hit_indices

    def summary(self) -> Tuple[int, float, float, float]:
        """Return (clean_cells, coverage_pct, max_bq_cm2, mean_bq_cm2)."""
        n = len(self.cells)
        clean = sum(1 for c in self.cells if c.is_clean)
        max_bq = max(c.current_bq_cm2 for c in self.cells)
        mean_bq = sum(c.current_bq_cm2 for c in self.cells) / max(1, n)
        cov_pct = 100.0 * clean / max(1, n)
        return clean, cov_pct, max_bq, mean_bq


class DeconProcessFSM:
    """Deterministic 2-Tank Wet Spray Decontamination Process + Trajectory Controller."""

    def __init__(
        self,
        drum_center_xy: Tuple[float, float] = (0.0, 0.0),
        drum_base_z: float = 0.16,
        standoff_dist_m: float = 0.30,
        chem_duration_sec: float = 8.0,
        rinse_duration_sec: float = 8.0,
        dry_duration_sec: float = 2.0,
    ):
        self.drum_center_xy = (float(drum_center_xy[0]), float(drum_center_xy[1]))
        self.drum_base_z = float(drum_base_z)
        self.standoff_dist_m = float(standoff_dist_m)
        self.chem_duration_sec = float(chem_duration_sec)
        self.rinse_duration_sec = float(rinse_duration_sec)
        self.dry_duration_sec = float(dry_duration_sec)

        self.stage: str = "IDLE"
        self.drum_id: str = ""
        self.scenario: str = "loose"
        self.grid: DrumSurfaceGrid = DrumSurfaceGrid(scenario="loose")
        self.elapsed_sec: float = 0.0
        self.stage_elapsed_sec: float = 0.0
        self.turntable_yaw_rad: float = 0.0
        self.drain_effluent_l: float = 0.0
        self.verdict: str = "IDLE"
        self.note: str = "제염 대기"

    def start(self, drum_id: str = "DRUM_CONTAM_01", scenario: str = "loose", seed: int = 42) -> None:
        self.drum_id = str(drum_id)
        self.scenario = str(scenario).lower()
        self.grid = DrumSurfaceGrid(scenario=self.scenario, seed=seed)
        self.stage = "CHEM_SPRAY"
        self.elapsed_sec = 0.0
        self.stage_elapsed_sec = 0.0
        self.turntable_yaw_rad = 0.0
        self.drain_effluent_l = 0.0
        self.verdict = "IN_PROGRESS"
        self.note = "1단계: 탱크 1 약품/폼 분사 시작"

    def abort(self, reason: str = "ESTOP_ABORT") -> DeconTelemetry:
        self.stage = "ABORTED"
        self.verdict = "ABORTED"
        self.note = f"제염 비상 중단 ({reason}) — 양측 탱크 밸브 즉시 차단"
        return self._build_telemetry([])

    def compute_desired_nozzle_pose(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """Compute ideal nozzle TCP pose facing the -X side of the rotating drum (turntable handles 360 deg)."""
        cx, cy = self.drum_center_xy
        # Nozzle stays on -X side of drum at standoff distance, sweeping smoothly across all 4 vertical bands
        nozzle_x = cx - (self.grid.drum_radius_m + self.standoff_dist_m)
        nozzle_y = cy
        z_low = self.drum_base_z + 0.11
        z_high = self.drum_base_z + self.grid.drum_height_m - 0.11
        z_mid = 0.5 * (z_low + z_high)
        z_amp = 0.5 * (z_high - z_low)

        dz = self.grid.drum_height_m / self.grid.n_z
        band_zs = [self.drum_base_z + (i + 0.5) * dz for i in range(self.grid.n_z)]

        def _stepped_band_z(frac: float, reverse: bool = False) -> float:
            """Hold centered on each vertical band for 1 full turntable turn with smooth inter-band transition."""
            seq = list(reversed(band_zs)) if reverse else band_zs
            n = len(seq)
            u = max(0.0, min(n - 1e-6, frac * n))
            idx = int(u)
            local = u - idx
            if idx < n - 1 and local > 0.85:
                blend = (local - 0.85) / 0.15
                return seq[idx] + blend * (seq[idx + 1] - seq[idx])
            return seq[idx]

        if self.stage == "CHEM_SPRAY":
            # 4-band stepped raster scan: bottom-to-top (1 full 360-deg revolution per band -> zero edge blind spots)
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.chem_duration_sec))
            nozzle_z = _stepped_band_z(frac, reverse=False)
        elif self.stage == "RINSE_SPRAY":
            # 4-band stepped rinse: top-to-bottom (washes loosened foam downward into drain sump)
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.rinse_duration_sec))
            nozzle_z = _stepped_band_z(frac, reverse=True)
        elif self.stage == "AIR_DRY":
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.dry_duration_sec))
            nozzle_z = z_high - frac * (z_high - z_low)
        else:
            nozzle_z = z_mid

        return (nozzle_x, nozzle_y, nozzle_z), (1.0, 0.0, 0.0)

    def step(
        self,
        dt: float,
        actual_nozzle_pos: Optional[Tuple[float, float, float] | np.ndarray] = None,
        actual_nozzle_dir: Optional[Tuple[float, float, float] | np.ndarray] = None,
    ) -> DeconTelemetry:
        """Advance decontamination FSM by dt using actual (or ideal) 3D nozzle pose."""
        if self.stage in ("IDLE", "DECON_PASS", "DECON_FAIL_OVERPACK", "ABORTED"):
            return self._build_telemetry([])

        dt = max(0.0, float(dt))
        self.elapsed_sec += dt
        self.stage_elapsed_sec += dt

        desired_pos, desired_dir = self.compute_desired_nozzle_pose()
        npos = desired_pos if actual_nozzle_pos is None else actual_nozzle_pos
        ndir = desired_dir if actual_nozzle_dir is None else actual_nozzle_dir

        hit_cells: List[int] = []
        if self.stage == "CHEM_SPRAY":
            # 4 full revolutions (1 per vertical band) for zero-blind-spot helical coverage
            self.turntable_yaw_rad += (4.0 * 2.0 * math.pi / max(0.1, self.chem_duration_sec)) * dt
            self.drain_effluent_l += 0.14 * dt
            hit_cells = self.grid.apply_nozzle_spray(
                npos, ndir, self.drum_center_xy, self.drum_base_z, self.turntable_yaw_rad, dt, "CHEM_SPRAY"
            )
            if self.stage_elapsed_sec >= self.chem_duration_sec:
                self.stage = "RINSE_SPRAY"
                self.stage_elapsed_sec = 0.0
                self.note = "2단계: 탱크 2 순수 고압 린스 세척 전환 (상단→하단 배수 방향)"

        elif self.stage == "RINSE_SPRAY":
            # 4 full revolutions top-to-bottom flushing loosened contamination downward into sump
            self.turntable_yaw_rad += (4.0 * 2.0 * math.pi / max(0.1, self.rinse_duration_sec)) * dt
            self.drain_effluent_l += 0.22 * dt
            hit_cells = self.grid.apply_nozzle_spray(
                npos, ndir, self.drum_center_xy, self.drum_base_z, self.turntable_yaw_rad, dt, "RINSE_SPRAY"
            )
            if self.stage_elapsed_sec >= self.rinse_duration_sec:
                self.stage = "AIR_DRY"
                self.stage_elapsed_sec = 0.0
                self.note = "3단계: 에어 나이프 표면 건조 중"

        elif self.stage == "AIR_DRY":
            self.turntable_yaw_rad += (math.pi / max(0.1, self.dry_duration_sec)) * dt
            if self.stage_elapsed_sec >= self.dry_duration_sec:
                self.stage = "VERIFY"
                self.stage_elapsed_sec = 0.0
                self._evaluate_verification()

        return self._build_telemetry(hit_cells)

    def _evaluate_verification(self) -> None:
        clean_cells, cov_pct, max_bq, mean_bq = self.grid.summary()
        if max_bq <= KORAD_SURFACE_LIMIT_BQ_CM2:
            self.stage = "DECON_PASS"
            self.verdict = "DECON_PASS"
            self.note = (
                f"제염 합격: 최대 잔류오염 {max_bq:.2f} Bq/cm^2 (기준 <= {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) · "
                f"정상 저장고(중/저준위) 반입 승인"
            )
        else:
            self.stage = "DECON_FAIL_OVERPACK"
            self.verdict = "DECON_FAIL_OVERPACK"
            self.note = (
                f"제염 불합격(고착성 오염 잔존): 최대 {max_bq:.2f} Bq/cm^2 (> {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) · "
                f"320L 오버팩 재포장 라인 이송 필요"
            )

    def _build_telemetry(self, hit_cells: List[int]) -> DeconTelemetry:
        clean, cov, max_bq, mean_bq = self.grid.summary()
        des_pos, des_dir = self.compute_desired_nozzle_pose()
        return DeconTelemetry(
            stage=self.stage,
            drum_id=self.drum_id,
            scenario=self.scenario,
            elapsed_sec=self.elapsed_sec,
            stage_elapsed_sec=self.stage_elapsed_sec,
            tank1_chem_valve_open=(self.stage == "CHEM_SPRAY"),
            tank2_rinse_valve_open=(self.stage == "RINSE_SPRAY"),
            air_knife_active=(self.stage == "AIR_DRY"),
            turntable_yaw_rad=self.turntable_yaw_rad,
            nozzle_target_xyz=des_pos,
            nozzle_target_dir=des_dir,
            hit_cell_indices=hit_cells,
            clean_cells=clean,
            total_cells=len(self.grid.cells),
            coverage_pct=cov,
            max_bq_cm2=max_bq,
            mean_bq_cm2=mean_bq,
            drain_effluent_l=self.drain_effluent_l,
            verdict=self.verdict,
            note=self.note,
        )
