"""Standalone 36-Cell 3D Decontamination FSM & Optional Live ROS 2 Bridge for Isaac Sim.

Self-contained inside `isaacsim/decon_booth/` so Isaac Sim scenes, USD exporters,
and `poc6_decon_arm_sim.py` run 100% independently of the ROS 2 `src/` workspace.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
import threading
import time
from typing import Dict, List, Optional, Tuple

import numpy as np


DRUM_RADIUS_M = 0.300
DRUM_HEIGHT_M = 0.884
KORAD_SURFACE_LIMIT_BQ_CM2 = 4.0

ACTIVE_DECON_STAGES = (
    "LOADING",
    "CHEM_SPRAY",
    "RINSE_SPRAY",
    "AIR_DRY",
    "VERIFY",
    "SPOT_RESPRAY",
    "UNLOADING",
)
VALID_SCENARIOS = ("loose", "spot", "fixed")


@dataclass
class SurfaceCell:
    index: int
    theta_idx: int
    z_idx: int  # 0..3 for side bands, -1 for top-lid quadrant
    local_theta_rad: float
    local_z_m: float
    initial_bq_cm2: float
    current_bq_cm2: float
    floor_bq_cm2: float = 0.35
    is_top_lid: bool = False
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
    probe_scan_active: bool
    turntable_yaw_rad: float
    drum_world_xy: Tuple[float, float]
    nozzle_target_xyz: Tuple[float, float, float]
    nozzle_target_dir: Tuple[float, float, float]
    hit_cell_indices: List[int] = field(default_factory=list)
    clean_cells: int = 0
    total_cells: int = 36
    coverage_pct: float = 0.0
    max_bq_cm2: float = 0.0
    mean_bq_cm2: float = 0.0
    spot_respray_count: int = 0
    drain_effluent_l: float = 0.0
    sump_level_pct: float = 0.0
    lrs_pump_active: bool = False
    sump_interlock_active: bool = False
    north_shutter_open: bool = False
    east_shutter_open: bool = False
    verdict: str = "IN_PROGRESS"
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
            "probe_scan_active": self.probe_scan_active,
            "turntable_yaw_deg": round(math.degrees(self.turntable_yaw_rad) % 360.0, 1),
            "drum_world_xy": [round(self.drum_world_xy[0], 3), round(self.drum_world_xy[1], 3)],
            "clean_cells": self.clean_cells,
            "total_cells": self.total_cells,
            "coverage_pct": round(self.coverage_pct, 1),
            "max_bq_cm2": round(self.max_bq_cm2, 2),
            "mean_bq_cm2": round(self.mean_bq_cm2, 2),
            "surface_limit_bq_cm2": KORAD_SURFACE_LIMIT_BQ_CM2,
            "spot_respray_count": self.spot_respray_count,
            "drain_effluent_l": round(self.drain_effluent_l, 2),
            "sump_level_pct": round(self.sump_level_pct, 1),
            "lrs_pump_active": self.lrs_pump_active,
            "sump_interlock_active": self.sump_interlock_active,
            "north_shutter_open": self.north_shutter_open,
            "east_shutter_open": self.east_shutter_open,
            "verdict": self.verdict,
            "note": self.note,
        }


class DrumSurfaceGrid:
    """36-cell cylindrical + top-lid surface contamination model with 3D nozzle cone intersection."""

    def __init__(
        self,
        drum_radius_m: float = DRUM_RADIUS_M,
        drum_height_m: float = DRUM_HEIGHT_M,
        n_theta: int = 8,
        n_z: int = 4,
        n_top: int = 4,
        scenario: str = "loose",
        seed: int = 42,
    ):
        self.drum_radius_m = float(drum_radius_m)
        self.drum_height_m = float(drum_height_m)
        self.n_theta = int(n_theta)
        self.n_z = int(n_z)
        self.n_top = int(n_top)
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
                if self.scenario == "fixed" and iz in (1, 2) and it in (0, 1):
                    init_bq = float(rng.uniform(24.0, 32.0))
                    floor_bq = 6.8
                elif self.scenario == "spot" and iz == 2 and it in (1, 2):
                    init_bq = 165.0
                    floor_bq = 0.5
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
                        is_top_lid=False,
                    )
                )
                idx += 1

        dtop = (2.0 * math.pi) / max(1, self.n_top)
        for it in range(self.n_top):
            theta_center = it * dtop + 0.25 * math.pi
            init_bq = float(rng.uniform(14.0, 22.0))
            self.cells.append(
                SurfaceCell(
                    index=idx,
                    theta_idx=it,
                    z_idx=-1,
                    local_theta_rad=theta_center,
                    local_z_m=self.drum_height_m,
                    initial_bq_cm2=init_bq,
                    current_bq_cm2=init_bq,
                    floor_bq_cm2=0.35,
                    is_top_lid=True,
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
        ang = cell.local_theta_rad + drum_yaw_rad
        nx = math.cos(ang)
        ny = math.sin(ang)
        if cell.is_top_lid:
            r_lid = self.drum_radius_m * 0.52
            pos = np.array(
                [
                    drum_center_xy[0] + r_lid * nx,
                    drum_center_xy[1] + r_lid * ny,
                    drum_base_z + self.drum_height_m,
                ],
                dtype=np.float64,
            )
            normal = np.array([0.0, 0.0, 1.0], dtype=np.float64)
            return pos, normal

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
        max_range_m: float = 0.72,
        min_range_m: float = 0.08,
        cone_half_angle_deg: float = 28.0,
    ) -> List[int]:
        if dt <= 0.0 or stage not in ("CHEM_SPRAY", "RINSE_SPRAY", "SPOT_RESPRAY"):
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

            if float(np.dot(ray, ndir)) < cos_half:
                continue

            front_align = float(np.dot(-ray, cnormal))
            if front_align < 0.25:
                continue

            dist_eff = max(0.25, 1.0 - abs(dist - 0.28) / 0.48)
            eff = dist_eff * max(0.3, front_align)

            if stage == "CHEM_SPRAY":
                cell.chem_exposure_sec += dt * eff
                decay = 1.85 * eff * dt
                cell.current_bq_cm2 = cell.floor_bq_cm2 + (cell.current_bq_cm2 - cell.floor_bq_cm2) * math.exp(-decay)
            elif stage == "RINSE_SPRAY":
                cell.rinse_exposure_sec += dt * eff
                chem_boost = 1.0 + min(2.4, cell.chem_exposure_sec * 2.4)
                decay = 4.8 * chem_boost * eff * dt
                cell.current_bq_cm2 = cell.floor_bq_cm2 + (cell.current_bq_cm2 - cell.floor_bq_cm2) * math.exp(-decay)
            elif stage == "SPOT_RESPRAY":
                cell.rinse_exposure_sec += dt * eff
                decay = 8.0 * eff * dt
                cell.current_bq_cm2 = cell.floor_bq_cm2 + (cell.current_bq_cm2 - cell.floor_bq_cm2) * math.exp(-decay)

            hit_indices.append(cell.index)

        return hit_indices

    def get_dirty_cells(self) -> List[SurfaceCell]:
        return sorted([c for c in self.cells if not c.is_clean], key=lambda c: c.current_bq_cm2, reverse=True)

    def summary(self) -> Tuple[int, float, float, float]:
        n = len(self.cells)
        clean = sum(1 for c in self.cells if c.is_clean)
        max_bq = max(c.current_bq_cm2 for c in self.cells)
        mean_bq = sum(c.current_bq_cm2 for c in self.cells) / max(1, n)
        cov_pct = 100.0 * clean / max(1, n)
        return clean, cov_pct, max_bq, mean_bq


class DeconProcessFSM:
    """Deterministic Powered Roller Turntable + 6-DOF UR10 Wet Spray Decontamination FSM."""

    def __init__(
        self,
        drum_center_xy: Tuple[float, float] = (0.0, 0.0),
        drum_base_z: float = 0.16,
        standoff_dist_m: float = 0.30,
        load_duration_sec: float = 1.5,
        chem_duration_sec: float = 8.0,
        rinse_duration_sec: float = 8.0,
        dry_duration_sec: float = 2.0,
        verify_duration_sec: float = 1.0,
        spot_respray_duration_sec: float = 3.0,
        unload_duration_sec: float = 1.8,
        drain_sump_capacity_l: float = 40.0,
    ):
        self.drum_center_xy = (float(drum_center_xy[0]), float(drum_center_xy[1]))
        self.drum_base_z = float(drum_base_z)
        self.standoff_dist_m = float(standoff_dist_m)
        self.load_duration_sec = float(load_duration_sec)
        self.chem_duration_sec = float(chem_duration_sec)
        self.rinse_duration_sec = float(rinse_duration_sec)
        self.dry_duration_sec = float(dry_duration_sec)
        self.verify_duration_sec = float(verify_duration_sec)
        self.spot_respray_duration_sec = float(spot_respray_duration_sec)
        self.unload_duration_sec = float(unload_duration_sec)
        self.drain_sump_capacity_l = max(5.0, float(drain_sump_capacity_l))

        self.stage: str = "IDLE"
        self.drum_id: str = ""
        self.scenario: str = "loose"
        self.grid: DrumSurfaceGrid = DrumSurfaceGrid(scenario="loose")
        self.elapsed_sec: float = 0.0
        self.stage_elapsed_sec: float = 0.0
        self.turntable_yaw_rad: float = 0.0
        self.drum_world_xy: Tuple[float, float] = self.drum_center_xy
        self.drain_effluent_l: float = 0.0
        self.lrs_pump_active: bool = False
        self.lrs_pump_fault: bool = False
        self.sump_interlock_active: bool = False
        self.north_shutter_open: bool = False
        self.east_shutter_open: bool = False
        self.spot_respray_count: int = 0
        self._pending_verdict: str = "IN_PROGRESS"
        self._spot_target_z: float = self.drum_base_z + 0.55
        self._spot_target_is_top: bool = False
        self.verdict: str = "IDLE"
        self.note: str = "제염 대기"

    @property
    def sump_level_pct(self) -> float:
        return min(100.0, 100.0 * self.drain_effluent_l / self.drain_sump_capacity_l)

    def _update_sump_and_lrs(self, dt: float, added_l: float = 0.0) -> None:
        self.drain_effluent_l = min(self.drain_sump_capacity_l, self.drain_effluent_l + max(0.0, added_l))
        if self.sump_level_pct >= 80.0 and not self.lrs_pump_fault:
            self.lrs_pump_active = True
        if self.lrs_pump_active and not self.lrs_pump_fault:
            self.drain_effluent_l = max(0.0, self.drain_effluent_l - 0.55 * dt)
            if self.sump_level_pct <= 30.0:
                self.lrs_pump_active = False
        elif self.lrs_pump_fault:
            self.lrs_pump_active = False
        self.sump_interlock_active = self.sump_level_pct >= 90.0

    def can_start(self) -> Tuple[bool, str]:
        if self.sump_interlock_active or self.sump_level_pct >= 90.0:
            self.sump_interlock_active = True
            return False, f"배수 집수조 수위 과다 ({self.sump_level_pct:.1f}% >= 90%) — LRS 배수 완료 전 신규 제염 차단"
        return True, "OK"

    def start(self, drum_id: str = "DRUM_CONTAM_01", scenario: str = "loose", seed: int = 42) -> bool:
        ok, msg = self.can_start()
        if not ok:
            self.note = msg
            return False
        self.drum_id = str(drum_id)
        self.scenario = str(scenario).lower()
        self.grid = DrumSurfaceGrid(scenario=self.scenario, seed=seed)
        self.elapsed_sec = 0.0
        self.stage_elapsed_sec = 0.0
        self.turntable_yaw_rad = 0.0
        self.spot_respray_count = 0
        self._pending_verdict = "IN_PROGRESS"
        self.verdict = "IN_PROGRESS"

        if self.load_duration_sec > 0.0:
            self.stage = "LOADING"
            self.north_shutter_open = True
            self.east_shutter_open = False
            self.drum_world_xy = (self.drum_center_xy[0], self.drum_center_xy[1] + 0.90)
            self.note = "입고 중: 북쪽 셔터 개방 및 롤러 턴테이블 중앙 반입"
        else:
            self.stage = "CHEM_SPRAY"
            self.north_shutter_open = False
            self.east_shutter_open = False
            self.drum_world_xy = self.drum_center_xy
            self.note = "1단계: 양측 셔터 밀폐 확인 후 탱크 1 약품/폼 분사 시작"
        return True

    def abort(self, reason: str = "ESTOP_ABORT") -> DeconTelemetry:
        self.stage = "ABORTED"
        self.verdict = "ABORTED"
        self.north_shutter_open = False
        self.east_shutter_open = False
        self.note = f"제염 비상 중단 ({reason}) — 양측 탱크 밸브 차단 및 부스 셔터 잠금"
        return self._build_telemetry([])

    def compute_desired_nozzle_pose(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        cx, cy = self.drum_center_xy
        nozzle_x = cx - (self.grid.drum_radius_m + self.standoff_dist_m)
        nozzle_y = cy
        z_low = self.drum_base_z + 0.11
        z_high = self.drum_base_z + self.grid.drum_height_m - 0.11
        z_mid = 0.5 * (z_low + z_high)
        dz = self.grid.drum_height_m / self.grid.n_z
        band_zs = [self.drum_base_z + (i + 0.5) * dz for i in range(self.grid.n_z)]

        top_pos = (cx - 0.34, cy, self.drum_base_z + self.grid.drum_height_m + 0.24)
        inv_s2 = 1.0 / math.sqrt(2.0)
        top_dir = (inv_s2, 0.0, -inv_s2)

        def _stepped_band_z(frac: float, reverse: bool = False) -> float:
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
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.chem_duration_sec))
            if frac < 0.80:
                return (nozzle_x, nozzle_y, _stepped_band_z(frac / 0.80, reverse=False)), (1.0, 0.0, 0.0)
            return top_pos, top_dir

        if self.stage == "RINSE_SPRAY":
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.rinse_duration_sec))
            if frac < 0.20:
                return top_pos, top_dir
            return (nozzle_x, nozzle_y, _stepped_band_z((frac - 0.20) / 0.80, reverse=True)), (1.0, 0.0, 0.0)

        if self.stage == "SPOT_RESPRAY":
            if self._spot_target_is_top:
                return top_pos, top_dir
            spot_x = cx - (self.grid.drum_radius_m + 0.20)
            return (spot_x, nozzle_y, self._spot_target_z), (1.0, 0.0, 0.0)

        if self.stage == "AIR_DRY":
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.dry_duration_sec))
            return (nozzle_x, nozzle_y, z_high - frac * (z_high - z_low)), (1.0, 0.0, 0.0)

        if self.stage == "VERIFY":
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.verify_duration_sec))
            probe_x = cx - (self.grid.drum_radius_m + 0.12)
            return (probe_x, nozzle_y, z_low + frac * (z_high - z_low)), (1.0, 0.0, 0.0)

        return (cx - (self.grid.drum_radius_m + 0.45), nozzle_y, z_mid), (1.0, 0.0, 0.0)

    def step(
        self,
        dt: float,
        actual_nozzle_pos: Optional[Tuple[float, float, float] | np.ndarray] = None,
        actual_nozzle_dir: Optional[Tuple[float, float, float] | np.ndarray] = None,
    ) -> DeconTelemetry:
        if self.stage in ("IDLE", "DECON_PASS", "DECON_FAIL_OVERPACK", "ABORTED"):
            return self._build_telemetry([])

        dt = max(0.0, float(dt))
        self.elapsed_sec += dt
        self.stage_elapsed_sec += dt

        desired_pos, desired_dir = self.compute_desired_nozzle_pose()
        npos = desired_pos if actual_nozzle_pos is None else actual_nozzle_pos
        ndir = desired_dir if actual_nozzle_dir is None else actual_nozzle_dir

        hit_cells: List[int] = []

        if self.stage == "LOADING":
            self.north_shutter_open = True
            self.east_shutter_open = False
            self.turntable_yaw_rad = 0.0
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.load_duration_sec))
            self.drum_world_xy = (self.drum_center_xy[0], self.drum_center_xy[1] + 0.90 * (1.0 - frac))
            if self.stage_elapsed_sec >= self.load_duration_sec:
                self.drum_world_xy = self.drum_center_xy
                self.north_shutter_open = False
                self.stage = "CHEM_SPRAY"
                self.stage_elapsed_sec = 0.0
                self.note = "1단계: 양측 셔터 밀폐 확인 후 탱크 1 약품/폼 분사 (측면 4단 + 상단 뚜껑 45°)"

        elif self.stage == "CHEM_SPRAY":
            self.north_shutter_open = False
            self.east_shutter_open = False
            self.turntable_yaw_rad += (5.0 * 2.0 * math.pi / max(0.1, self.chem_duration_sec)) * dt
            self._update_sump_and_lrs(dt, added_l=0.14 * dt)
            hit_cells = self.grid.apply_nozzle_spray(
                npos, ndir, self.drum_center_xy, self.drum_base_z, self.turntable_yaw_rad, dt, "CHEM_SPRAY"
            )
            if self.stage_elapsed_sec >= self.chem_duration_sec:
                self.stage = "RINSE_SPRAY"
                self.stage_elapsed_sec = 0.0
                self.note = "2단계: 탱크 2 순수 고압 린스 (상단 뚜껑 → 측면 상→하 배수 방향)"

        elif self.stage == "RINSE_SPRAY":
            self.north_shutter_open = False
            self.east_shutter_open = False
            self.turntable_yaw_rad += (5.0 * 2.0 * math.pi / max(0.1, self.rinse_duration_sec)) * dt
            self._update_sump_and_lrs(dt, added_l=0.22 * dt)
            hit_cells = self.grid.apply_nozzle_spray(
                npos, ndir, self.drum_center_xy, self.drum_base_z, self.turntable_yaw_rad, dt, "RINSE_SPRAY"
            )
            if self.stage_elapsed_sec >= self.rinse_duration_sec:
                self.stage = "AIR_DRY"
                self.stage_elapsed_sec = 0.0
                self.note = "3단계: 에어 나이프 표면 건조 중"

        elif self.stage == "AIR_DRY":
            self.north_shutter_open = False
            self.east_shutter_open = False
            self._update_sump_and_lrs(dt, added_l=0.0)
            self.turntable_yaw_rad += (math.pi / max(0.1, self.dry_duration_sec)) * dt
            if self.stage_elapsed_sec >= self.dry_duration_sec:
                self.stage = "VERIFY"
                self.stage_elapsed_sec = 0.0
                self.note = "4단계: 비접촉 표면오염 검출 프로브 36셀 스캔 계측 중"

        elif self.stage == "VERIFY":
            self.north_shutter_open = False
            self.east_shutter_open = False
            self.turntable_yaw_rad += (2.0 * math.pi / max(0.1, self.verify_duration_sec)) * dt
            if self.stage_elapsed_sec >= self.verify_duration_sec:
                self._evaluate_verification()

        elif self.stage == "SPOT_RESPRAY":
            self.north_shutter_open = False
            self.east_shutter_open = False
            self.turntable_yaw_rad += (2.0 * 2.0 * math.pi / max(0.1, self.spot_respray_duration_sec)) * dt
            self._update_sump_and_lrs(dt, added_l=0.22 * dt)
            hit_cells = self.grid.apply_nozzle_spray(
                npos, ndir, self.drum_center_xy, self.drum_base_z, self.turntable_yaw_rad, dt, "SPOT_RESPRAY"
            )
            if self.stage_elapsed_sec >= self.spot_respray_duration_sec:
                self.stage = "VERIFY"
                self.stage_elapsed_sec = 0.0
                self.note = "국소 재분사 완료 — 표면오염 최종 재측정 중"

        elif self.stage == "UNLOADING":
            self.north_shutter_open = False
            frac = min(1.0, self.stage_elapsed_sec / max(0.1, self.unload_duration_sec))
            if frac < 0.35:
                self.east_shutter_open = False
                self.turntable_yaw_rad = math.pi / 2.0
            else:
                self.east_shutter_open = True
                slide = (frac - 0.35) / 0.65
                self.drum_world_xy = (self.drum_center_xy[0] + 0.95 * slide, self.drum_center_xy[1])
            if self.stage_elapsed_sec >= self.unload_duration_sec:
                self.drum_world_xy = (self.drum_center_xy[0] + 0.95, self.drum_center_xy[1])
                self.east_shutter_open = True
                self.stage = self._pending_verdict
                self.verdict = self._pending_verdict
                self.stage_elapsed_sec = 0.0

        return self._build_telemetry(hit_cells)

    def _evaluate_verification(self) -> None:
        _, _, max_bq, _ = self.grid.summary()
        dirty = self.grid.get_dirty_cells()
        if max_bq <= KORAD_SURFACE_LIMIT_BQ_CM2:
            self._pending_verdict = "DECON_PASS"
            self.note = (
                f"제염 합격: 최대 잔류오염 {max_bq:.2f} Bq/cm^2 (기준 <= {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) · "
                f"턴테이블 90° 정렬 후 동쪽 출하 도크 배출"
            )
            self._enter_unloading_or_finish()
        elif self.spot_respray_count == 0 and dirty:
            self.spot_respray_count += 1
            worst = dirty[0]
            self._spot_target_is_top = worst.is_top_lid
            self._spot_target_z = self.drum_base_z + worst.local_z_m
            self.stage = "SPOT_RESPRAY"
            self.stage_elapsed_sec = 0.0
            self.note = (
                f"잔류 오염 감지({max_bq:.2f} Bq/cm^2 > {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) · "
                f"6축 UR10 국소 집중 재분사 1회 수행"
            )
        else:
            self._pending_verdict = "DECON_FAIL_OVERPACK"
            self.note = (
                f"제염 불합격(고착성 오염 잔존): 최대 {max_bq:.2f} Bq/cm^2 (> {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) · "
                f"동쪽 출하 도크 배출 → 로봇팔 #2 320L 오버팩 재포장 인계"
            )
            self._enter_unloading_or_finish()

    def _enter_unloading_or_finish(self) -> None:
        if self.unload_duration_sec > 0.0:
            self.stage = "UNLOADING"
            self.stage_elapsed_sec = 0.0
        else:
            self.north_shutter_open = False
            self.east_shutter_open = True
            self.stage = self._pending_verdict
            self.verdict = self._pending_verdict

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
            tank2_rinse_valve_open=(self.stage in ("RINSE_SPRAY", "SPOT_RESPRAY")),
            air_knife_active=(self.stage == "AIR_DRY"),
            probe_scan_active=(self.stage == "VERIFY"),
            turntable_yaw_rad=self.turntable_yaw_rad,
            drum_world_xy=self.drum_world_xy,
            nozzle_target_xyz=des_pos,
            nozzle_target_dir=des_dir,
            hit_cell_indices=hit_cells,
            clean_cells=clean,
            total_cells=len(self.grid.cells),
            coverage_pct=cov,
            max_bq_cm2=max_bq,
            mean_bq_cm2=mean_bq,
            spot_respray_count=self.spot_respray_count,
            drain_effluent_l=self.drain_effluent_l,
            sump_level_pct=self.sump_level_pct,
            lrs_pump_active=self.lrs_pump_active,
            sump_interlock_active=self.sump_interlock_active,
            north_shutter_open=self.north_shutter_open,
            east_shutter_open=self.east_shutter_open,
            verdict=self.verdict,
            note=self.note,
        )


def create_decon_sim_ros_bridge(
    fsm: DeconProcessFSM,
    default_scenario: str = "loose",
    node_name: str = "decon_arm_sim_bridge",
    publish_hz: float = 5.0,
):
    """Create a self-contained ROS 2 bridge node using Isaac Sim's built-in rclpy (zero src/ dependency)."""
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    class _DeconSimRosBridge(Node):
        def __init__(self) -> None:
            super().__init__(node_name)
            self.fsm = fsm
            self.default_scenario = default_scenario if default_scenario in VALID_SCENARIOS else "loose"
            self.publish_period_sec = 1.0 / max(0.5, float(publish_hz))
            self.lock = threading.Lock()
            self.estop_active = False
            self._drum_seq = 0
            self._last_pub_t = 0.0
            self._last_stage = ""
            self._last_verdict = ""

            self.status_pub = self.create_publisher(String, "/decon_arm/status_json", 10)
            self.create_subscription(Bool, "/nova_carter/estop", self._on_estop, 10)
            self.create_subscription(String, "/decon_arm/command_json", self._on_command_json, 10)
            self.create_service(Trigger, "/decon_arm/start_decon", self._on_start_srv)
            self.create_service(Trigger, "/decon_arm/abort_decon", self._on_abort_srv)

        def start_cycle(self, drum_id: str = "", scenario: str = "") -> Tuple[bool, str]:
            with self.lock:
                if self.estop_active:
                    return False, "비상정지 작동 중 — 제염 시작 불가"
                if self.fsm.stage in ACTIVE_DECON_STAGES:
                    return False, f"제염 진행 중 ({self.fsm.stage}) — 중복 시작 차단"
                ok_sump, msg_sump = self.fsm.can_start()
                if not ok_sump:
                    return False, msg_sump
                self._drum_seq += 1
                did = drum_id.strip() if drum_id and drum_id.strip() else f"DRUM_DECON_{self._drum_seq:03d}"
                scen = scenario.strip() if scenario and scenario.strip() in VALID_SCENARIOS else self.default_scenario
                self.fsm.start(drum_id=did, scenario=scen, seed=40 + self._drum_seq)
                return True, f"{did} 36셀 2액형 습식 제염 개시 (scenario={scen})"

        def abort_cycle(self, reason: str = "OPERATOR_ABORT") -> Tuple[bool, str]:
            with self.lock:
                if self.fsm.stage in ACTIVE_DECON_STAGES:
                    self.fsm.abort(reason)
                    return True, f"제염 즉시 중단({reason}) 및 양측 탱크 밸브·셔터 차단 완료"
                return True, f"제염 대기 상태({self.fsm.stage}) — 밸브 차단 유지"

        def _on_estop(self, msg: Bool) -> None:
            with self.lock:
                self.estop_active = bool(msg.data)
                if self.estop_active and self.fsm.stage in ACTIVE_DECON_STAGES:
                    self.fsm.abort("FACILITY_ESTOP")

        def _on_command_json(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            cmd = str(data.get("cmd", "")).strip().lower()
            if cmd == "start":
                self.start_cycle(str(data.get("drum_id", "")), str(data.get("scenario", "")))
            elif cmd == "abort":
                self.abort_cycle(str(data.get("reason", "COMMAND_ABORT")))

        def _on_start_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
            res.success, res.message = self.start_cycle()
            return res

        def _on_abort_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
            res.success, res.message = self.abort_cycle("OPERATOR_ABORT")
            return res

        def publish_telemetry(self, tel: DeconTelemetry, force: bool = False) -> bool:
            now = time.monotonic()
            changed = (tel.stage != self._last_stage) or (tel.verdict != self._last_verdict)
            if not force and not changed and (now - self._last_pub_t) < self.publish_period_sec:
                return False
            payload = tel.to_dict()
            with self.lock:
                payload["estop_active"] = self.estop_active
            self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            self._last_pub_t = now
            self._last_stage = tel.stage
            self._last_verdict = tel.verdict
            return True

        def spin_once_nonblocking(self) -> None:
            rclpy.spin_once(self, timeout_sec=0.0)

    return _DeconSimRosBridge()
