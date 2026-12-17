"""Live 3D Dynamic Radiation Scalar Field Overlay & Shielded Overpack Attenuation for 36x20m Facility.

100% CPU import-safe (reuses `isaacsim/scene/runtime/radiation_field.py`: `evaluate`, `color_bins`, `sample_grid`).
- Tracks all live radioactive drums (conveyor belt drums, ARM #1/#2 carried drums, Load A/B & Buffer pallets,
  Hot Cell 320L Overpack, and East Storage Bay A / Quarantine Q1-Q2).
- Applies physical 320L Shielded Overpack attenuation (`shielding_factor = 0.14`, ~86% dose reduction) the
  exact instant `ARM #3` closes & latches the V-Band Over-Center Toggle Lever (`overpack_lid_sealed == True`).
- Renders in Isaac Sim via a single zero-collision `UsdGeom.PointInstancer` updated at `4.0 Hz` (< 0.5 FPS cost).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from runtime.radiation_field import FieldNoise, color_bins, evaluate, sample_grid  # noqa: E402
from runtime.radiation_sensor import DetectorConfig, GeigerCounter  # noqa: E402


UNSEALED_OVERPACK_FACTOR: float = 1.00
SEALED_OVERPACK_SHIELD_FACTOR: float = 0.14  # ~86% gamma dose attenuation once 320L V-band lid is lever-locked
ILW_LLW_DOSE_THRESHOLD_MSVH: float = 0.50    # < 0.50 mSv/h -> Grade A (LLW), >= 0.50 -> Grade B (ILW) (drum_specs.yaml)
STORAGE_DRUM_OFFSET_M: float = 0.340
STORAGE_DRUM_SURFACE_R_M: float = 0.30
STORAGE_OVERPACK_SURFACE_R_M: float = 0.36
STORAGE_SOURCE_Z_M: float = 0.60
_DEFAULT_ZONE_DRUM_DOSES = {
    "A": (0.20, 0.24, 0.28, 0.32),
    "B": (0.90, 1.05, 1.15, 1.30),
    "Q1": (0.48, 0.52),
    "Q2": (0.46, 0.50),
}


@dataclass(frozen=True)
class ShieldingWall:
    """2D axis-aligned concrete shielding wall segment with gamma transmission factor."""

    x0: float
    y0: float
    x1: float
    y1: float
    transmission: float


def _segment_intersects_aabb(
    ax: float, ay: float, bx: float, by: float, wx0: float, wy0: float, wx1: float, wy1: float
) -> bool:
    """Fast Liang-Barsky 2D segment-vs-AABB intersection check (< 1 us per call)."""
    dx = bx - ax
    dy = by - ay
    tmin, tmax = 0.0, 1.0
    for p, q in ((-dx, ax - wx0), (dx, wx1 - ax), (-dy, ay - wy0), (dy, wy1 - ay)):
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                if t > tmax:
                    return False
                if t > tmin:
                    tmin = t
            else:
                if t < tmin:
                    return False
                if t < tmax:
                    tmax = t
    return tmin <= tmax


def extract_shielding_walls(facility_cfg: Dict) -> Tuple[ShieldingWall, ...]:
    """Extract major concrete shielding walls from `facility_zones.yaml` for 0%-cost 2D attenuation."""
    fac = facility_cfg.get("facility", {})
    bounds = fac.get("bounds_m", {})
    y_min = float(bounds.get("y_min", 0.0))
    y_max = float(bounds.get("y_max", 20.0))
    x_max = float(bounds.get("x_max", 36.0))

    walls: List[ShieldingWall] = []
    cx = float(fac.get("central_wall_x_m", 23.0))
    ct = float(fac.get("central_wall_thickness_m", 1.0))
    walls.append(ShieldingWall(cx - 0.5 * ct, y_min, cx + 0.5 * ct, y_max, transmission=0.03))

    sy = float(fac.get("storage_divider_y_m", 9.6))
    st = float(fac.get("storage_divider_thickness_m", 1.0))
    walls.append(ShieldingWall(cx + 0.5 * ct, sy - 0.5 * st, x_max, sy + 0.5 * st, transmission=0.03))

    enc = facility_cfg.get("enclosures", {})
    hc = enc.get("overpack_hot_cell", {})
    hc_rect = hc.get("rect_xy")
    if hc_rect and len(hc_rect) == 4:
        hx0, hy0, hx1, hy1 = map(float, hc_rect)
        ht = float(hc.get("wall_thickness_m", 0.60))
        walls.extend(
            (
                ShieldingWall(hx0 - ht, hy0 - ht, hx1 + ht, hy0, transmission=0.08),
                ShieldingWall(hx0 - ht, hy1, hx1 + ht, hy1 + ht, transmission=0.08),
                ShieldingWall(hx0 - ht, hy0, hx0, hy1, transmission=0.08),
                ShieldingWall(hx1, hy0, hx1 + ht, hy1, transmission=0.08),
            )
        )

    db = enc.get("decon_booth", {})
    db_rect = db.get("rect_xy")
    if db_rect and len(db_rect) == 4:
        dx0, dy0, dx1, dy1 = map(float, db_rect)
        dt_w = 0.25
        walls.extend(
            (
                ShieldingWall(dx0 - dt_w, dy0 - dt_w, dx1 + dt_w, dy0, transmission=0.25),
                ShieldingWall(dx0 - dt_w, dy1, dx1 + dt_w, dy1 + dt_w, transmission=0.25),
                ShieldingWall(dx0 - dt_w, dy0, dx0, dy1, transmission=0.25),
                ShieldingWall(dx1, dy0, dx1 + dt_w, dy1, transmission=0.25),
            )
        )
    return tuple(walls)


def build_storage_radiation_sources(facility_cfg: Dict, *, apply_overrides: bool = True) -> List[Dict]:
    """보관 구역(A·B 200L 드럼 32개 + Q1·Q2 320L 차폐 오버팩 4기)의 개별 점선원 목록을 만듭니다.

    드럼 표면 선량 `D_surf` (mSv/h)에서 1 m 기준 점선원 세기는 `S = D_surf * r_surf^2` 입니다.
    `facility_zones.yaml` 의 `storage_zones.<zone>.drum_dose_overrides_msvh` 로 시연용 이상 드럼을 덮어쓸 수 있습니다.
    """
    sz = facility_cfg.get("storage_zones", {})
    sources: List[Dict] = []

    for z_index, zone in enumerate(("A", "B"), start=1):
        zcfg = sz.get(zone, {})
        slots = [tuple(map(float, s)) for s in zcfg.get("slots_xy", [])]
        if not slots:
            continue
        low, high = min(y for _, y in slots), max(y for _, y in slots)
        row_split = high + 1.0 if high - low < 0.5 else (low + high) / 2.0   # 한 줄 배치면 모두 앞줄
        nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES[zone]))
        overrides = {str(k): float(v) for k, v in (zcfg.get("drum_dose_overrides_msvh") or {}).items()} if apply_overrides else {}
        slot_tiers = zcfg.get("slot_tiers") or ()
        for i, (px, py) in enumerate(slots):
            tiers = max(1, int(slot_tiers[i])) if i < len(slot_tiers) else 1
            sign = -1.0 if py < row_split else 1.0
            offsets = (
                (-STORAGE_DRUM_OFFSET_M, sign * STORAGE_DRUM_OFFSET_M),
                (STORAGE_DRUM_OFFSET_M, sign * STORAGE_DRUM_OFFSET_M),
                (-STORAGE_DRUM_OFFSET_M, -sign * STORAGE_DRUM_OFFSET_M),
                (STORAGE_DRUM_OFFSET_M, -sign * STORAGE_DRUM_OFFSET_M),
            )
            for tier in range(1, tiers + 1):
                z_m = STORAGE_SOURCE_Z_M + (tier - 1) * 1.034
                for k, (dx, dy) in enumerate(offsets):
                    serial = f"2026{z_index}{i:02d}{(tier - 1) * 10 + k:03d}"
                    surf_dose = overrides.get(serial, nominals[(i + k + tier - 1) % len(nominals)])
                    if surf_dose > 0.0:
                        sources.append({
                            "zone": zone,
                            "slot_index": i,
                            "tier": tier,
                            "drum_index": k,
                            "serial": serial,
                            "xyz": (px + dx, py + dy, z_m),
                            "surface_radius_m": STORAGE_DRUM_SURFACE_R_M,
                            "surface_dose_msvh": float(surf_dose),
                            "strength": float(surf_dose) * (STORAGE_DRUM_SURFACE_R_M ** 2),
                        })

    for zone in ("Q1", "Q2"):
        zcfg = sz.get(zone, {})
        slots = [tuple(map(float, s)) for s in zcfg.get("slots_xy", [])]
        if not slots:
            continue
        nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES[zone]))
        overrides = {str(k): float(v) for k, v in (zcfg.get("drum_dose_overrides_msvh") or {}).items()} if apply_overrides else {}
        for i, (px, py) in enumerate(slots):
            serial = f"{zone}_{i + 1}"
            surf_dose = overrides.get(serial, nominals[i % len(nominals)])
            if surf_dose > 0.0:
                sources.append({
                    "zone": zone,
                    "slot_index": i,
                    "drum_index": 0,
                    "serial": serial,
                    "xyz": (px, py, STORAGE_SOURCE_Z_M),
                    "surface_radius_m": STORAGE_OVERPACK_SURFACE_R_M,
                    "surface_dose_msvh": float(surf_dose),
                    "strength": float(surf_dose) * (STORAGE_OVERPACK_SURFACE_R_M ** 2),
                })

    return sources


def collect_facility_radiation_sources(
    facility_cfg: Dict,
    *,
    conveyor_drums: Sequence[Tuple[float, float, float, float]] = (),
    carried_drums: Sequence[Tuple[float, float, float, float]] = (),
    seated_clean_drums: Sequence[Tuple[float, float, float, float]] = (),
    hotcell_overpack_xyz: Optional[Tuple[float, float, float]] = None,
    hotcell_has_drum: bool = False,
    hotcell_drum_dose_msvh: float = 3.10,
    hotcell_lid_sealed: bool = False,
    include_storage_background: bool = True,
) -> Tuple[np.ndarray, np.ndarray]:
    """Assemble `(centers_Nx3, strengths_N)` for all live radioactive sources in the facility."""
    centers: List[Tuple[float, float, float]] = []
    strengths: List[float] = []

    for x, y, z, dose in conveyor_drums:
        if dose > 0.02:
            centers.append((float(x), float(y), float(z) + 0.44))
            strengths.append(max(0.08, float(dose) * 0.85))

    for x, y, z, dose in carried_drums:
        if dose > 0.02:
            centers.append((float(x), float(y), float(z) + 0.44))
            strengths.append(max(0.10, float(dose) * 0.85))

    for x, y, z, dose in seated_clean_drums:
        if dose > 0.02:
            centers.append((float(x), float(y), float(z) + 0.44))
            strengths.append(max(0.08, float(dose) * 0.70))

    if hotcell_overpack_xyz is not None and hotcell_has_drum:
        att = SEALED_OVERPACK_SHIELD_FACTOR if hotcell_lid_sealed else UNSEALED_OVERPACK_FACTOR
        centers.append((float(hotcell_overpack_xyz[0]), float(hotcell_overpack_xyz[1]), float(hotcell_overpack_xyz[2]) + 0.55))
        strengths.append(max(0.12, float(hotcell_drum_dose_msvh) * 0.90 * att))

    if include_storage_background:
        for src in build_storage_radiation_sources(facility_cfg, apply_overrides=True):
            centers.append(src["xyz"])
            strengths.append(src["strength"])

    if not centers:
        return (np.zeros((0, 3), dtype=float), np.zeros((0,), dtype=float))
    return (np.asarray(centers, dtype=float), np.asarray(strengths, dtype=float))


def evaluate_dose_msvh_at_xy(
    xy: Tuple[float, float],
    centers: np.ndarray,
    strengths: np.ndarray,
    *,
    sensor_z_m: float = 0.55,
    background_msvh: float = 0.02,
    shielding_walls: Sequence[ShieldingWall] = (),
) -> float:
    """Evaluate real-time ambient radiation dose rate (`mSv/h`) at `(x, y)` with optional 2D wall shielding."""
    if len(centers) == 0:
        return float(background_msvh)
    px, py = float(xy[0]), float(xy[1])
    eff_strengths = strengths
    if shielding_walls:
        eff = np.asarray(strengths, dtype=float).copy()
        for i in range(len(centers)):
            sx, sy = float(centers[i, 0]), float(centers[i, 1])
            att = 1.0
            for w in shielding_walls:
                if _segment_intersects_aabb(px, py, sx, sy, w.x0, w.y0, w.x1, w.y1):
                    att *= w.transmission
            eff[i] *= att
        eff_strengths = eff
    pt = np.array([[px, py, float(sensor_z_m)]], dtype=float)
    return float(evaluate(pt, centers, eff_strengths, background=background_msvh, min_radius=0.35)[0])


class FacilitySurveyMeter:
    """Virtual Geiger-Mueller survey meter coupled to the live 3D radiation field + FieldNoise."""

    def __init__(
        self,
        *,
        probe_distance_m: float = 0.40,
        source_scale: float = 0.85,
        background_msvh: float = 0.02,
        grade_threshold_msvh: float = ILW_LLW_DOSE_THRESHOLD_MSVH,
        seed: Optional[int] = 42,
    ):
        self.probe_distance_m = float(probe_distance_m)
        self.source_scale = float(source_scale)
        self.background_msvh = float(background_msvh)
        self.grade_threshold_msvh = float(grade_threshold_msvh)
        self.calibration_factor = (self.probe_distance_m ** 2) / max(1e-6, self.source_scale)
        self.noise = FieldNoise(source_sigma=0.04, sample_sigma=0.02, correlation_time=2.0, seed=seed)
        cfg = DetectorConfig(
            usv_h_per_unit=1000.0,
            background_usv_h=0.0,
            sensitivity_cps_per_usv_h=2.9,
            intrinsic_cps=0.2,
            dead_time_s=190e-6,
            dead_time_correction=True,
            time_constant_s=0.18,
            report_period_s=0.15,
            gain_sigma=0.02,
            drift_sigma=0.005,
            max_usv_h=100000.0,
            alarm_usv_h=2000.0,
        )
        self.counter = GeigerCounter(cfg, seed=seed)
        self._last_field_msvh: float = self.background_msvh

    def reset_window(self) -> None:
        self.counter.reset()

    def step(self, dt: float, field_dose_msvh: float):
        dt = max(1e-4, float(dt))
        self.noise.step(dt)
        noisy = max(0.0, float(field_dose_msvh) * float(self.noise.source_multipliers(1)[0]))
        self._last_field_msvh = noisy
        return self.counter.step(dt, noisy)

    def read_drum_dose_and_grade(self) -> Tuple[float, str]:
        """Return `(measured_drum_dose_msvh, legal_grade ['A'|'B'])` from live GeigerCounter reading."""
        if self.counter.reading is not None:
            field_msvh = self.counter.reading.dose_rate_usv_h / 1000.0
        else:
            field_msvh = self._last_field_msvh
        net_field = max(0.0, field_msvh - self.background_msvh)
        drum_dose = round(net_field * self.calibration_factor, 2)
        grade = "B" if drum_dose >= self.grade_threshold_msvh else "A"
        return drum_dose, grade


class FacilityRadiationFieldOverlay:
    """Lightweight 4 Hz USD `PointInstancer` 3D radiation field visualizer (`collide=False`)."""

    def __init__(
        self,
        stage,
        prim_path: str = "/World/Facility/RadiationField/Points",
        *,
        radius_m: float = 1.65,
        spacing_m: float = 0.38,
        point_radius_m: float = 0.019,
        color_min: float = 0.16,
        color_max: float = 3.20,
        update_interval_sec: float = 0.25,
    ):
        from pxr import Gf, Sdf, UsdGeom, UsdShade

        self.stage = stage
        self.prim_path = prim_path
        self.color_min = float(color_min)
        self.color_max = float(color_max)
        self.update_interval_sec = float(update_interval_sec)
        self._accum_sec: float = self.update_interval_sec
        self._offsets = sample_grid(radius=radius_m, spacing=spacing_m)

        _, palette = color_bins(np.array([1.0]), self.color_min, self.color_max, count=16)
        self.instancer = UsdGeom.PointInstancer.Define(stage, prim_path)
        prototypes = []
        for i, color in enumerate(palette):
            p_path = f"{prim_path}/Prototypes/P{i:02d}"
            sph = UsdGeom.Sphere.Define(stage, p_path)
            sph.CreateRadiusAttr(float(point_radius_m))
            mat_path = f"/World/Facility/RadiationField/Looks/M{i:02d}"
            mat = UsdShade.Material.Define(stage, mat_path)
            sh = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
            sh.CreateIdAttr("UsdPreviewSurface")
            rgb_d = (float(color[0] * 0.20), float(color[1] * 0.20), float(color[2] * 0.20))
            rgb_e = (float(color[0] * 0.90), float(color[1] * 0.90), float(color[2] * 0.90))
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb_d))
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb_e))
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.60)
            sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.72)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(sph.GetPrim()).Bind(mat)
            prototypes.append(sph.GetPath())

        self.instancer.CreatePrototypesRel().SetTargets(prototypes)
        self.instancer.CreatePositionsAttr([])
        self.instancer.CreateProtoIndicesAttr([])
        self._pos_attr = self.instancer.GetPositionsAttr()
        self._idx_attr = self.instancer.GetProtoIndicesAttr()
        self.active_point_count: int = 0

    def step(self, dt: float, centers: np.ndarray, strengths: np.ndarray, *, force: bool = False) -> int:
        self._accum_sec += max(0.0, float(dt))
        if (not force) and self._accum_sec < self.update_interval_sec:
            return self.active_point_count
        self._accum_sec = 0.0

        if len(centers) == 0:
            self._pos_attr.Set([])
            self._idx_attr.Set([])
            self.active_point_count = 0
            return 0

        # Generate spherical sample cloud around each active source (clipped above floor z >= 0.08m)
        clouds = [c.reshape(1, 3) + self._offsets for c in centers]
        pts = np.vstack(clouds)
        pts = pts[pts[:, 2] >= 0.08]
        if len(pts) == 0:
            self._pos_attr.Set([])
            self._idx_attr.Set([])
            self.active_point_count = 0
            return 0

        vals = evaluate(pts, centers, strengths, background=0.0, min_radius=0.32)
        keep = vals >= self.color_min
        pts = pts[keep]
        vals = vals[keep]
        if len(pts) == 0:
            self._pos_attr.Set([])
            self._idx_attr.Set([])
            self.active_point_count = 0
            return 0

        bins, _ = color_bins(vals, self.color_min, self.color_max, count=16)
        self._pos_attr.Set(pts.astype(np.float32))
        self._idx_attr.Set(bins.astype(np.int32).tolist())
        self.active_point_count = int(len(pts))
        return self.active_point_count
