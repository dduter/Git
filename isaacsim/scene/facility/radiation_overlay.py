"""Live 3D Dynamic Radiation Scalar Field Overlay & Shielded Overpack Attenuation for 36x20m Facility.

100% CPU import-safe (reuses `isaacsim/scene/runtime/radiation_field.py`: `evaluate`, `color_bins`, `sample_grid`).
- Tracks all live radioactive drums (conveyor belt drums, ARM #1/#2 carried drums, Load A/B & Buffer pallets,
  Hot Cell 320L Overpack, and East Storage Bay A / Quarantine Q1-Q2).
- Applies physical 320L Shielded Overpack attenuation (`shielding_factor = 0.14`, ~86% dose reduction) the
  exact instant `ARM #3` closes & latches the V-Band Over-Center Toggle Lever (`overpack_lid_sealed == True`).
- Renders in Isaac Sim via a single zero-collision `UsdGeom.PointInstancer` updated at `4.0 Hz` (< 0.5 FPS cost).
"""

from __future__ import annotations

from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from runtime.radiation_field import color_bins, evaluate, sample_grid  # noqa: E402


UNSEALED_OVERPACK_FACTOR: float = 1.00
SEALED_OVERPACK_SHIELD_FACTOR: float = 0.14  # ~86% gamma dose attenuation once 320L V-band lid is lever-locked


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
        sz = facility_cfg.get("storage_zones", {})
        # Bay A (ILW intermediate-level storage) & Quarantine Q1/Q2 (sealed 320L overpacks)
        for z_key, s_val in (("A", 0.34), ("Q1", 0.30), ("Q2", 0.26)):
            slots = sz.get(z_key, {}).get("slots_xy", [])
            if slots:
                cx = sum(float(p[0]) for p in slots) / len(slots)
                cy = sum(float(p[1]) for p in slots) / len(slots)
                centers.append((cx, cy, 0.60))
                strengths.append(s_val)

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
) -> float:
    """Evaluate real-time ambient radiation dose rate (`mSv/h`) at a mobile robot `(x, y)` coordinate."""
    if len(centers) == 0:
        return float(background_msvh)
    pt = np.array([[float(xy[0]), float(xy[1]), float(sensor_z_m)]], dtype=float)
    return float(evaluate(pt, centers, strengths, background=background_msvh, min_radius=0.35)[0])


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
