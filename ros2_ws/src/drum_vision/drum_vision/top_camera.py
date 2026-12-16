"""천장에서 똑바로 내려다본 RGB-D 카메라: 깊이 영상으로 받침의 드럼 · 적재 지점의 오버팩 · 덮개 볼트를 추정합니다.

numpy 만 씁니다 (OpenCV 는 볼트 구멍 허프 원 검출에서만, PyYAML 은 load_config 에서만 함수 안에서 import).
반입 라인 재포장 공간의 상단 카메라 (isaacsim/scene/conveyor_diverter/repack_camera.py 가 설정 파일
config/repack_camera.yaml 경로를 넣어 이것을 다시 내보냄, 촬영은 repack_camera_usd.py) 가 씁니다.

카메라는 천장에서 똑바로 아래를 봅니다. 깊이(영상 평면까지의 거리)를 세계 좌표 점으로 바꾸고 높이로 대상을 골라냅니다:

  estimate_drum      윗 테두리의 원 (중심 · 반지름 · 둘레에서 보인 비율), 테두리 높이 · 기울기, 내려앉거나 반지름이 어긋난
                     테두리 구간, 발자국 (수직으로 내릴 때 오버팩 입구를 지나야 하는 것: 드럼 전체를 위에서 본 둘레 원)
  lean_from_mid      측정 커튼이 잰 아래 몸통의 중심을 더해 윗부분이 기운 양과 발자국을 다시 구함
  estimate_overpack  플랜지 윗면 고리의 안쪽 가장자리 원 (중심 · 반지름)
  choose_tool_yaw    갈고리 4 개가 성한 테두리에 걸리는 공구 회전각
  place_plan         넣는 자리 옮김 · 안벽과의 틈

발자국: 드럼 바로 위의 카메라에는 윗면보다 아래의 옆면이 윗면에 가려 보이지 않습니다 (밴드처럼 15 mm 튀어나온 것은 1.8 m
위에서 보이지 않음). 그래서 윗 테두리의 모양(찌그러진 타원 포함)에 밴드가 튀어나온 만큼을 더하고, 윗부분이 기운 만큼 늘립니다.
기운 양(윗 테두리 중심 - 아래 몸통 중심)은 측정 커튼이 잰 아래 몸통의 중심이 있으면 그것과의 차이이고, 없으면 테두리 면의
기울기로 어림합니다 (드럼 높이의 가운데에서 꺾였다고 봄).

밝기 · 색은 쓰지 않습니다. 설정 파일은 쓰는 쪽에 둡니다 (load_config(path)).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np

STAND, LOAD, LID = "stand", "load", "lid"
BINS = 90                                   # 둘레를 4 도씩
HOOK_ANGLES_DEG = (45.0, 135.0, 225.0, 315.0)   # 공구 회전각 0 일 때 갈고리 (facility_arm_controller: 격자에 45 도)


@dataclass(frozen=True)
class CameraSpec:
    name: str
    prim_path: str
    xyz: Tuple[float, float, float]         # 렌즈 (세계 좌표). 똑바로 아래를 봄: 영상 오른쪽 = +x, 위 = +y
    resolution: Tuple[int, int]             # (가로, 세로)
    focal_length_mm: float
    horizontal_aperture_mm: float

    @property
    def fx(self) -> float:
        return self.focal_length_mm / self.horizontal_aperture_mm * self.resolution[0]

    @property
    def vertical_aperture_mm(self) -> float:
        return self.horizontal_aperture_mm * self.resolution[1] / self.resolution[0]

    def window(self, xy, radius: float, top_z: float) -> Tuple[int, int, int, int]:
        """xy 둘레 radius 안, 높이 top_z 아래의 것이 찍히는 화소 범위 (u0, v0, u1, v1)."""
        w, h = self.resolution
        half = radius / max(self.xyz[2] - top_z, 0.1) * self.fx + 2.0
        u, v = self.pixel((xy[0], xy[1], top_z))
        return (max(0, int(u - half)), max(0, int(v - half)), min(w, int(u + half) + 1), min(h, int(v + half) + 1))

    def world_points(self, depth: np.ndarray, window=None) -> np.ndarray:
        """깊이 영상 (세로 x 가로, m) -> 세계 좌표 점 (N, 3). 값이 없는 화소(0, inf, nan)는 뺍니다. window 면 그 범위만."""
        depth = np.asarray(depth, dtype=np.float64)
        h, w = depth.shape
        u0, v0, u1, v1 = window or (0, 0, w, h)
        part = depth[v0:v1, u0:u1]
        v, u = np.nonzero(np.isfinite(part) & (part > 0.05) & (part < self.xyz[2] + 1.0))
        d = part[v, u]
        u, v = u + u0, v + v0
        x = self.xyz[0] + (u - (w - 1) / 2.0) / self.fx * d
        y = self.xyz[1] - (v - (h - 1) / 2.0) / self.fx * d
        return np.stack([x, y, self.xyz[2] - d], axis=1)

    def pixel(self, xyz) -> Tuple[float, float]:
        """세계 좌표 점이 찍히는 화소 (u, v)."""
        d = self.xyz[2] - float(xyz[2])
        w, h = self.resolution
        return ((float(xyz[0]) - self.xyz[0]) / d * self.fx + (w - 1) / 2.0, (self.xyz[1] - float(xyz[1])) / d * self.fx + (h - 1) / 2.0)


HOUSING_TOP_M = 0.05                    # 렌즈에서 함체 윗면까지


@dataclass(frozen=True)
class CameraConfig:
    enabled: bool
    root_path: str
    mount_z: float
    resolution: Tuple[int, int]
    focal_length_mm: float
    horizontal_aperture_mm: float
    warmup_frames: int
    timeout: float
    max_attempts: int
    retry: float
    save_shots: bool
    depth_noise: float
    search_radius: float
    drum_min_height: float
    min_coverage: float
    max_rim_rms: float
    max_offset: float
    rim_drop: float
    rim_radial: float
    hook_window_deg: float
    max_place_shift: float
    min_margin: float
    min_lean: float
    free_margin: float = 0.025
    mount_offsets: Tuple[Tuple[str, Tuple[float, float]], ...] = ()    # 카메라 이름 -> 보는 자리에서 옮겨 단 거리 (x, y)
    ceiling_z: Optional[float] = None       # 천장 밑면 높이: 있으면 함체를 천장에 다는 브래킷을 그립니다

    def camera(self, name: str, xy) -> CameraSpec:
        dx, dy = dict(self.mount_offsets).get(name, (0.0, 0.0))      # 보는 자리 바로 위가 아니어도 됩니다 (똑바로 아래를 봄)
        return CameraSpec(name=name, prim_path=f"{self.root_path}/{name.capitalize()}/Camera",
                          xyz=(float(xy[0]) + dx, float(xy[1]) + dy, self.mount_z), resolution=self.resolution,
                          focal_length_mm=self.focal_length_mm, horizontal_aperture_mm=self.horizontal_aperture_mm)


def load_config(path) -> CameraConfig:
    """설정 파일 (repack_camera: 아래) -> CameraConfig. 반입 라인은 conveyor_diverter/config/repack_camera.yaml."""
    import yaml

    cfg = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["repack_camera"]
    out = CameraConfig(
        enabled=bool(cfg.get("enabled", True)), root_path=str(cfg["root_path"]), mount_z=float(cfg["mount_z_m"]),
        resolution=(int(cfg["resolution"][0]), int(cfg["resolution"][1])), focal_length_mm=float(cfg["focal_length_mm"]),
        horizontal_aperture_mm=float(cfg["horizontal_aperture_mm"]), warmup_frames=int(cfg["warmup_frames"]),
        timeout=float(cfg["timeout_s"]), max_attempts=int(cfg.get("max_attempts", 1)), retry=float(cfg.get("retry_s", 1.0)),
        save_shots=bool(cfg.get("save_shots", True)), depth_noise=float(cfg.get("depth_noise_m", 0.0)),
        search_radius=float(cfg["search_radius_m"]), drum_min_height=float(cfg["drum_min_height_m"]),
        min_coverage=float(cfg["min_coverage"]), max_rim_rms=float(cfg["max_rim_rms_m"]), max_offset=float(cfg["max_offset_m"]),
        rim_drop=float(cfg["rim_drop_m"]), rim_radial=float(cfg["rim_radial_m"]), hook_window_deg=float(cfg["hook_window_deg"]),
        max_place_shift=float(cfg["max_place_shift_m"]), min_margin=float(cfg["min_margin_m"]),
        min_lean=float(cfg.get("min_lean_m", 0.0)), free_margin=float(cfg.get("free_margin_m", 0.025)),
        mount_offsets=tuple(sorted((str(k), (float(v[0]), float(v[1]))) for k, v in (cfg.get("mount_offset_xy_m") or {}).items())),
        ceiling_z=None if cfg.get("ceiling_z_m") is None else float(cfg["ceiling_z_m"]))
    if not out.root_path.startswith("/") or out.mount_z <= 0.0 or min(out.resolution) <= 0:
        raise ValueError("repack_camera: root_path 는 prim 경로, mount_z_m · resolution 은 0 보다 커야 합니다")
    if out.ceiling_z is not None and out.ceiling_z < out.mount_z + HOUSING_TOP_M:
        raise ValueError("repack_camera: ceiling_z_m 는 함체 윗면 (mount_z_m + 0.05) 보다 높아야 합니다")
    if not 0.0 < out.min_coverage <= 1.0 or out.warmup_frames < 1 or out.timeout <= 0.0:
        raise ValueError("repack_camera: min_coverage 는 0 ~ 1, warmup_frames 는 1 이상, timeout_s 는 0 보다 커야 합니다")
    return out


# ---------------------------------------------------------------------------------------------------------------- 기하
def fit_circle(xy: np.ndarray) -> Tuple[np.ndarray, float]:
    """점들에 맞는 원 (최소 제곱, Kasa): 중심, 반지름."""
    a = np.column_stack([2.0 * xy[:, 0], 2.0 * xy[:, 1], np.ones(len(xy))])
    cx, cy, c = np.linalg.lstsq(a, (xy ** 2).sum(axis=1), rcond=None)[0]
    return np.array([cx, cy]), float(math.sqrt(max(c + cx * cx + cy * cy, 0.0)))


def enclosing_circle(xy: np.ndarray, iterations: int = 400) -> Tuple[np.ndarray, float]:
    """점들을 모두 감싸는 가장 작은 원 (Badoiu-Clarkson 반복): 중심, 반지름."""
    c = xy.mean(axis=0)
    for i in range(1, iterations + 1):
        far = xy[np.argmax(((xy - c) ** 2).sum(axis=1))]
        c = c + (far - c) / (i + 1.0)
    return c, float(np.sqrt(((xy - c) ** 2).sum(axis=1).max()))


def _polar(xy: np.ndarray, center) -> Tuple[np.ndarray, np.ndarray]:
    d = xy - np.asarray(center)
    return np.hypot(d[:, 0], d[:, 1]), (np.degrees(np.arctan2(d[:, 1], d[:, 0])) % 360.0 / (360.0 / BINS)).astype(int) % BINS


def _boundary(xy: np.ndarray, center, outer: bool, min_points: int = 4) -> Tuple[np.ndarray, np.ndarray]:
    """둘레 구간마다 가장 바깥(outer) 또는 가장 안쪽 점들의 대표 반지름. (반지름 [BINS] (없으면 nan), 그 점의 xy [BINS, 2])."""
    r, b = _polar(xy, center)
    radius, points = np.full(BINS, np.nan), np.full((BINS, 2), np.nan)
    order = np.argsort(b, kind="stable")
    starts = np.searchsorted(b[order], np.arange(BINS + 1))
    for k in range(BINS):
        idx = order[starts[k]:starts[k + 1]]
        if len(idx) < min_points:
            continue
        rk = float(np.percentile(r[idx], 97.0 if outer else 3.0))
        a = math.radians((k + 0.5) * 360.0 / BINS)
        radius[k] = rk
        points[k] = (center[0] + rk * math.cos(a), center[1] + rk * math.sin(a))
    return radius, points


def _fit_boundary(xy: np.ndarray, start, outer: bool, tol: float):
    """가장자리 점에 원을 맞춥니다 (두 번 다시 잡고, 크게 벗어난 구간은 뺌). 중심, 반지름, 구간 반지름, 쓴 구간, 잔차."""
    center = np.asarray(start, dtype=float)
    radius, keep, r_fit = None, None, 0.0
    for _ in range(3):
        radius, points = _boundary(xy, center, outer)
        keep = np.isfinite(radius)
        if keep.sum() < 8:
            return None
        for _ in range(2):
            c, r_fit = fit_circle(points[keep])
            res = np.abs(np.hypot(points[:, 0] - c[0], points[:, 1] - c[1]) - r_fit)
            keep = np.isfinite(radius) & (res <= max(tol, 2.5 * float(np.nanmedian(res[keep]))))
            if keep.sum() < 8:
                return None
        center = c
    radius, points = _boundary(xy, center, outer)
    keep &= np.isfinite(radius)
    if keep.sum() < 8:
        return None
    rms = float(np.sqrt(np.mean((radius[keep] - r_fit) ** 2)))
    return center, float(r_fit), radius, keep, rms


@dataclass
class DrumEstimate:
    ok: bool
    reason: Optional[str] = None
    xy: Optional[Tuple[float, float]] = None            # 윗 테두리 원의 중심 (갈고리가 잡는 자리)
    radius: Optional[float] = None
    rms: Optional[float] = None
    coverage: float = 0.0                               # 둘레에서 테두리가 보인 비율
    rim_z: Optional[float] = None                       # 테두리 높이 (세계 좌표)
    tilt_deg: Optional[float] = None                    # 테두리 면의 기울기
    footprint_xy: Optional[Tuple[float, float]] = None  # 드럼 전체를 위에서 본 둘레 원 (수직으로 내릴 때 지나는 자리)
    footprint_radius: Optional[float] = None
    footprint_source: str = "rim"                       # rim | rim+tilt | rim+curtain
    lean_xy: Tuple[float, float] = (0.0, 0.0)           # 윗면 중심 - 밑면 중심 (드럼이 기운 양)
    envelope_xy: Optional[Tuple[float, float]] = None   # 윗 테두리를 감싸는 원 (밴드 포함)
    envelope_radius: Optional[float] = None
    bad_deg: List[Tuple[float, float]] = field(default_factory=list)    # 갈고리를 걸 수 없는 테두리 구간 (각도, 정도)
    ovality: Optional[float] = None                     # 테두리 반지름의 최대 - 최소
    short: float = 0.0                                  # 명목 키보다 낮은 양 (좌굴된 드럼은 40 ~ 65 mm 줄어듦)
    tilt_dir_deg: Optional[float] = None                # 윗면이 기운 쪽 (테두리가 낮은 쪽)의 방위. 안 기울었으면 None
    hang_xy: Tuple[float, float] = (0.0, 0.0)           # 테두리를 수평으로 잡아 들면 밑면 중심이 옮겨 가는 양
    points: int = 0

    def record(self) -> Dict:
        out = dict(ok=self.ok, reason=self.reason, points=self.points, coverage=round(self.coverage, 3))
        if self.ok:
            out.update(xy=[round(v, 4) for v in self.xy], radius_mm=round(self.radius * 1000.0, 1), rms_mm=round(self.rms * 1000.0, 2),
                       rim_z=round(self.rim_z, 4), tilt_deg=round(self.tilt_deg, 2),
                       footprint_xy=[round(v, 4) for v in self.footprint_xy],
                       footprint_radius_mm=round(self.footprint_radius * 1000.0, 1), footprint_source=self.footprint_source,
                       lean_mm=[round(v * 1000.0, 1) for v in self.lean_xy], short_mm=round(self.short * 1000.0, 1),
                       tilt_dir_deg=None if self.tilt_dir_deg is None else round(self.tilt_dir_deg, 1),
                       hang_mm=[round(v * 1000.0, 1) for v in self.hang_xy],
                       ovality_mm=round(self.ovality * 1000.0, 1), bad_sectors_deg=[round(a, 0) for a, _ in self.bad_deg])
        return out


SHORT_MIN_M = 0.008                         # 키가 이보다 줄었으면 그만큼 낮춰 잡습니다 (멀쩡한 드럼의 측정값은 1 mm 안)
SHORT_EXTRA_M = 0.002                       # 낮춰 잡을 때 더하는 여유 (기운 테두리의 낮은 쪽 갈고리가 립 아래로 들어가게)
SHIFT_FREE_M = 0.004                        # 공구를 이보다 옮기면 갈고리가 오버팩 입구 안으로 들어가지 못합니다 (갈고리와 안벽의 틈)
TILT_MIN_DEG = 1.0                          # 테두리 면이 이보다 기울어야 드럼이 기운 것으로 봅니다 (깊이 잡음)


def _set_footprint(out: "DrumEstimate", lean, source: str) -> None:
    """윗 테두리 둘레 원을 밑면까지 기운 만큼 쓸어 내린 자리를 감싸는 원."""
    lean = (float(lean[0]), float(lean[1]))
    out.lean_xy, out.footprint_source = lean, source
    out.footprint_xy = (out.envelope_xy[0] - lean[0] / 2.0, out.envelope_xy[1] - lean[1] / 2.0)
    out.footprint_radius = out.envelope_radius + math.hypot(*lean) / 2.0


def lean_from_mid(drum: "DrumEstimate", mid_xy, max_lean: float = 0.08, min_lean: float = 0.0) -> bool:
    """측정 커튼이 잰 아래 몸통의 중심으로 기울기 · 발자국을 다시 구합니다 (좌굴된 드럼: 아래 몸통은 바로 서 있고 윗부분만
    기울어 윗 테두리 중심이 치우침). 발자국은 윗 테두리 원과 아래 몸통 원을 함께 감싸는 원입니다. 말이 안 되는 값이면 False.
    min_lean 보다 작으면 (두 측정의 오차 범위) 기울지 않은 것으로 둡니다."""
    if not drum.ok or mid_xy is None:
        return False
    lean = (drum.xy[0] - float(mid_xy[0]), drum.xy[1] - float(mid_xy[1]))
    if math.hypot(*lean) > max_lean:
        return False
    if math.hypot(*lean) < min_lean:
        lean = (0.0, 0.0)
    _set_footprint(drum, lean, "rim+curtain")
    return True


def estimate_drum(points: np.ndarray, cfg: CameraConfig, nominal_xy, base_z: float, drum_height: float,
                  rim_radius: float, band_radius: Optional[float] = None) -> DrumEstimate:
    """받침면(base_z) 위에 선 드럼. points 는 CameraSpec.world_points 의 결과. band_radius 는 몸통에서 가장 굵은 곳 (밴드)."""
    near = np.hypot(points[:, 0] - nominal_xy[0], points[:, 1] - nominal_xy[1]) <= cfg.search_radius
    tall = (points[:, 2] >= base_z + cfg.drum_min_height) & (points[:, 2] <= base_z + drum_height + 0.10)
    body = points[near & tall]
    if len(body) < 400:
        return DrumEstimate(False, f"드럼 높이의 점이 {len(body)} 개뿐", points=int(len(body)))
    top_z = float(np.percentile(body[:, 2], 99.0))
    if top_z < base_z + 0.6 * drum_height:
        return DrumEstimate(False, f"윗면이 받침 위 {top_z - base_z:.2f} m (드럼이 아님)", points=int(len(body)))
    top = body[body[:, 2] >= top_z - 0.12]
    fit = _fit_boundary(top[:, :2], np.median(top[:, :2], axis=0), True, 0.012)
    if fit is None:
        return DrumEstimate(False, "윗 테두리 가장자리를 찾지 못함", points=int(len(body)))
    center, radius, edge, used, rms = fit
    seen = np.isfinite(edge)
    out = DrumEstimate(True, None, (float(center[0]), float(center[1])), radius, rms, float(seen.mean()), points=int(len(body)))
    if out.coverage < cfg.min_coverage:
        out.ok, out.reason = False, f"테두리가 둘레의 {out.coverage * 100.0:.0f} % 만 보임 (가림)"
    elif abs(radius - rim_radius) > 0.03 or rms > cfg.max_rim_rms:
        out.ok, out.reason = False, f"테두리 원이 드럼과 다름 (반지름 {radius * 1000.0:.0f} mm, 잔차 {rms * 1000.0:.1f} mm)"
    elif math.hypot(center[0] - nominal_xy[0], center[1] - nominal_xy[1]) > cfg.max_offset:
        out.ok, out.reason = False, "명목 자리에서 너무 멂"
    # 테두리 높이: 구간마다 가장자리 안쪽 3 cm 띠의 높이
    r, b = _polar(top[:, :2], center)
    ring = r >= np.where(np.isfinite(edge[b]), edge[b], radius) - 0.03
    height = np.full(BINS, np.nan)
    for k in np.nonzero(seen)[0]:
        z = top[ring & (b == k), 2]
        if len(z) >= 3:
            height[k] = float(np.percentile(z, 90.0))
    good = np.isfinite(height)
    out.rim_z = float(np.nanmedian(height)) if good.any() else top_z
    angles = np.radians((np.arange(BINS) + 0.5) * 360.0 / BINS)
    gx = gy = 0.0
    if good.sum() >= 8:
        level = good & (np.abs(height - out.rim_z) <= 0.03)
        if level.sum() >= 6:
            a = np.column_stack([np.cos(angles[level]) * edge[level], np.sin(angles[level]) * edge[level], np.ones(level.sum())])
            gx, gy, _ = (float(v) for v in np.linalg.lstsq(a, height[level], rcond=None)[0])
    out.tilt_deg = math.degrees(math.atan(math.hypot(gx, gy)))
    typical = float(np.nanmedian(edge))
    out.ovality = float(np.nanmax(edge) - np.nanmin(edge))
    for k in range(BINS):
        if not seen[k]:
            continue
        plane = out.rim_z + (gx * math.cos(angles[k]) + gy * math.sin(angles[k])) * edge[k]     # 기운 면에서 내려앉은 양
        drop = 0.0 if not good[k] else max(0.0, plane - height[k]) / cfg.rim_drop
        radial = abs(edge[k] - typical) / cfg.rim_radial
        if max(drop, radial) >= 1.0:
            out.bad_deg.append(((k + 0.5) * 360.0 / BINS, float(max(drop, radial))))
    # 발자국: 윗 테두리를 감싸는 원 + 밴드가 튀어나온 만큼, 기운 만큼 밑면 쪽으로 늘림
    rim_points = np.column_stack([center[0] + edge[seen] * np.cos(angles[seen]), center[1] + edge[seen] * np.sin(angles[seen])])
    ec, erad = enclosing_circle(rim_points)
    out.envelope_xy = (float(ec[0]), float(ec[1]))
    out.envelope_radius = erad + max(0.0, (band_radius or rim_radius) - rim_radius)
    out.short = base_z + drum_height - out.rim_z
    if out.tilt_deg >= TILT_MIN_DEG:                                 # 테두리가 낮은 쪽으로 윗면이 치우쳐 있음 (가운데에서 꺾였다고 봄)
        _set_footprint(out, (-gx * drum_height / 2.0, -gy * drum_height / 2.0), "rim+tilt")
        out.tilt_dir_deg = math.degrees(math.atan2(-gy, -gx))
        tall = out.rim_z - base_z                                    # 갈고리가 테두리를 수평으로 들면 드럼이 그만큼 돌아 밑면이 옮겨 감
        out.hang_xy = (-gx * tall, -gy * tall)
    else:
        _set_footprint(out, (0.0, 0.0), "rim")
    return out


@dataclass
class OverpackEstimate:
    ok: bool
    reason: Optional[str] = None
    xy: Optional[Tuple[float, float]] = None
    radius: Optional[float] = None
    rms: Optional[float] = None
    coverage: float = 0.0
    points: int = 0

    def record(self) -> Dict:
        out = dict(ok=self.ok, reason=self.reason, points=self.points, coverage=round(self.coverage, 3))
        if self.xy is not None:
            out.update(xy=[round(v, 4) for v in self.xy], radius_mm=round(self.radius * 1000.0, 1), rms_mm=round(self.rms * 1000.0, 2))
        return out


def estimate_overpack(points: np.ndarray, cfg: CameraConfig, nominal_xy, rim_z: float, inner_radius: float) -> OverpackEstimate:
    """적재 지점의 빈 오버팩: 윗면(rim_z) 고리의 안쪽 가장자리."""
    near = np.hypot(points[:, 0] - nominal_xy[0], points[:, 1] - nominal_xy[1]) <= cfg.search_radius
    ring = points[near & (np.abs(points[:, 2] - rim_z) <= 0.02)]
    if len(ring) < 200:
        return OverpackEstimate(False, f"윗면 높이의 점이 {len(ring)} 개뿐", points=int(len(ring)))
    fit = _fit_boundary(ring[:, :2], np.median(ring[:, :2], axis=0), False, 0.008)
    if fit is None:
        return OverpackEstimate(False, "입구 가장자리를 찾지 못함", points=int(len(ring)))
    center, radius, edge, _, rms = fit
    out = OverpackEstimate(True, None, (float(center[0]), float(center[1])), radius, rms, float(np.isfinite(edge).mean()), int(len(ring)))
    if out.coverage < cfg.min_coverage:
        out.ok, out.reason = False, f"입구가 둘레의 {out.coverage * 100.0:.0f} % 만 보임 (가림)"
    elif abs(radius - inner_radius) > 0.012 or rms > 0.006:
        out.ok, out.reason = False, f"입구 원이 오버팩과 다름 (반지름 {radius * 1000.0:.0f} mm, 잔차 {rms * 1000.0:.1f} mm)"
    elif math.hypot(center[0] - nominal_xy[0], center[1] - nominal_xy[1]) > cfg.max_offset:
        out.ok, out.reason = False, "명목 자리에서 너무 멂"
    return out


def tilt_yaw(tilt_dir_deg: Optional[float]) -> float:
    """기운 테두리를 잡는 공구 회전각: 갈고리 4 개가 기운 방향의 +-45 도에 오게 해서 갈고리마다 테두리 높이 차이를 줄입니다
    (기운 방향에 하나를 두면 +-r tan(기울기), 45 도에 두면 그 0.71 배)."""
    if tilt_dir_deg is None:
        return 0.0
    return (float(tilt_dir_deg) + 45.0) % 90.0 - 45.0


def choose_tool_yaw(bad_deg, window_deg: float, default: float = 0.0) -> Tuple[float, float]:
    """갈고리 4 개가 상한 테두리 구간을 가장 덜 밟는 공구 회전각 (default +- 45 도 안, 1 도 단위)과 그때 밟는 정도 (0 = 안 밟음)."""
    if not bad_deg:
        return float(default), 0.0
    best = (None, float("inf"))
    for step in sorted(range(-45, 45), key=abs):                 # 같으면 기본 각에 가까운 쪽
        yaw = default + step
        cost = 0.0
        for hook in HOOK_ANGLES_DEG:
            for angle, weight in bad_deg:
                gap = abs((angle - (yaw + hook) + 180.0) % 360.0 - 180.0)
                if gap <= window_deg:
                    cost += weight
        if cost < best[1] - 1e-9:
            best = (float(yaw), cost)
    return best


def place_plan(drum: DrumEstimate, cfg: CameraConfig, inner_radius: float) -> Dict:
    """넣는 자리: 내려놓은 드럼의 발자국 중심이 오버팩 중심에 오도록 공구를 옮길 양 (shift: 오버팩 중심에 더함), 안벽과의 틈.
    공구는 윗 테두리 중심(drum.xy)을 잡고 있으므로, 테두리 중심이 발자국 중심에서 벗어난 만큼 같은 쪽으로 옮깁니다.
    윗면이 기운 드럼(좌굴)은 테두리를 수평으로 들면 몸통이 돌아 밑면이 hang_xy 만큼 옮겨 가므로 그만큼 되돌립니다:
    밑면이 닿는 자리 = 공구 + (hang - lean), 내려놓으면 다시 서서 테두리가 밑면 + lean 에 옵니다.
    안 기울었고 옮기지 않아도 틈이 free_margin 이상이면 (멀쩡한 드럼의 조임 고리 돌기 정도) 가운데에 그대로 넣습니다.

    lower_m   명목 높이보다 낮춰 잡을 양 (키가 줄어든 드럼)
    leaning   윗면이 기울어 있음 -> 갈고리 안에서 드럼이 돌 수 있게 위에서 놓아야 함
    shifted   공구가 오버팩 중심에서 벗어남 -> 갈고리가 입구 안으로 내려가면 안벽에 닿으므로 위에서 놓아야 함"""
    leaning = math.hypot(*drum.hang_xy) > 1e-9
    dx = drum.xy[0] - drum.footprint_xy[0] - drum.hang_xy[0]
    dy = drum.xy[1] - drum.footprint_xy[1] - drum.hang_xy[1]
    off = math.hypot(dx, dy)
    scale = min(1.0, cfg.max_place_shift / off) if off > 1e-9 else 0.0
    if not leaning and inner_radius - drum.footprint_radius - off >= cfg.free_margin:
        scale = 0.0
    shift = (dx * scale, dy * scale)
    # 내려놓은 뒤: 옮기고 남은 치우침만큼 한쪽 틈이 줄어듭니다. 내려가는 동안: 공구에 매달린 윗 테두리 원이 입구를 지납니다
    stand = inner_radius - drum.footprint_radius - off * (1.0 - scale)
    hand = inner_radius - drum.envelope_radius - math.hypot(shift[0] + drum.envelope_xy[0] - drum.xy[0],
                                                            shift[1] + drum.envelope_xy[1] - drum.xy[1])
    margin = min(stand, hand)
    lower = drum.short + SHORT_EXTRA_M if drum.short > SHORT_MIN_M else 0.0
    return dict(shift=shift, shift_mm=round(off * scale * 1000.0, 1), footprint_offset_mm=round(off * 1000.0, 1),
                footprint_radius_mm=round(drum.footprint_radius * 1000.0, 1), footprint_source=drum.footprint_source,
                margin_mm=round(margin * 1000.0, 1), margin_hand_mm=round(hand * 1000.0, 1), tight=bool(margin < cfg.min_margin),
                lower_m=round(lower, 4), leaning=leaning, shifted=bool(off * scale > SHIFT_FREE_M))


# ---------------------------------------------------------------------------- 볼트 · 암나사 구멍의 방위
HOLE_DROP_M = 0.008                 # 플랜지 면보다 이만큼 넘게 꺼진 화소 = 구멍 (깊이 잡음 2 mm 의 4 배)
HEAD_RISE_M = 0.010                 # 덮개 플랜지 면보다 이만큼 넘게 솟은 화소 = 볼트 머리 (머리 윗면은 면 위 30 mm 남짓)
HEAD_RISE_MAX_M = 0.060             # 그보다 높으면 다른 것 (칼라 · 로봇)
HOUGH_MM_PER_PX = 1.0               # 허프 변환에 넣는 그림의 눈금 (위에서 본 평면도)


@dataclass
class RingPhase:
    """볼트 원 둘레에 같은 간격으로 놓인 구멍(볼트 머리). angles_deg 는 찾은 것 하나하나의 방위 (중심 기준),
    phase_deg 는 그것을 한 칸(360 / count) 안으로 접어 평균한 값입니다."""
    ok: bool
    reason: Optional[str] = None
    phase_deg: Optional[float] = None
    strength: float = 0.0                               # 1 이면 찾은 것이 모두 count 겹 대칭의 한 방위에 모임
    points: int = 0                                     # 구멍(머리)으로 본 화소 수
    xy: Optional[Tuple[float, float]] = None            # 중심 (덮개는 여기서 구함)
    method: str = "none"                                # hough: 허프 원 검출, pixels: 화소 방위 평균 (원을 못 찾았을 때)
    angles_deg: Tuple[float, ...] = ()
    radius_mm: Optional[float] = None                   # 찾은 원들의 평균 반지름 (hough)

    def record(self) -> Dict:
        out = dict(ok=self.ok, reason=self.reason, points=self.points, strength=round(self.strength, 3), method=self.method,
                   found=len(self.angles_deg))
        if self.phase_deg is not None:
            out["phase_deg"] = round(self.phase_deg, 2)
            out["angles_deg"] = [round(a, 2) for a in self.angles_deg]
        if self.radius_mm is not None:
            out["circle_radius_mm"] = round(self.radius_mm, 1)
        if self.xy is not None:
            out["xy"] = [round(v, 4) for v in self.xy]
        return out


def _fold_phase(angles_rad: np.ndarray, count: int) -> Tuple[float, float]:
    """방위들을 count 겹 대칭으로 접은 평균 (도, 0 ~ 360 / count)과 모인 정도 (0 ~ 1)."""
    mean = np.exp(1j * count * np.asarray(angles_rad, dtype=float)).mean()
    return float(np.degrees(np.angle(mean)) / count % (360.0 / count)), float(abs(mean))


def _hough_circles(xy: np.ndarray, center, radius: float, band: float, feature_radius: float, pixel_m: float, count: int,
                   debug: Optional[Dict] = None):
    """표시된 화소들(위에서 본 자리 xy)을 평면도 그림으로 그려 허프 변환으로 원을 찾습니다. (각도 rad, 원 반지름 m) 목록.
    OpenCV 가 없으면 None."""
    try:
        import cv2
    except Exception:
        return None
    res = HOUGH_MM_PER_PX / 1000.0
    half = radius + band + 2.0 * feature_radius + 0.01
    size = int(round(2.0 * half / res)) + 1
    image = np.zeros((size, size), dtype=np.uint8)
    dot = max(1, int(math.ceil(0.62 * pixel_m / res)))          # 카메라 화소 하나가 덮는 넓이만큼 찍어 빈틈 없이 메움
    for x, y in xy:
        cv2.circle(image, (int(round((x - center[0] + half) / res)), int(round((half - (y - center[1])) / res))), dot, 255, -1)
    image = cv2.GaussianBlur(image, (0, 0), 1.6)
    chord = 2.0 * radius * math.sin(math.pi / count)
    found = cv2.HoughCircles(image, cv2.HOUGH_GRADIENT, dp=1.0, minDist=0.6 * chord / res, param1=120.0, param2=7.0,
                             minRadius=max(2, int(0.45 * feature_radius / res)), maxRadius=int(2.0 * feature_radius / res) + 1)
    out, seen = [], []
    for cx, cy, cr in (found[0] if found is not None else []):
        x, y = cx * res - half, half - cy * res
        keep = abs(math.hypot(x, y) - radius) <= band
        seen.append((float(x), float(y), float(cr) * res, bool(keep)))
        if keep:
            out.append((math.atan2(y, x), float(cr) * res))
    if debug is not None:                               # 확인용 그림 (hole_detect_check.py)
        debug.update(image=image, half=half, res=res, circles=seen)
    return out


def ring_features(points: np.ndarray, center, radius: float, count: int, *, eye=None, pixel_m: float = 0.003,
                  low: Optional[float] = None, high: Optional[float] = None, band: float = 0.010,
                  feature_radius: float = 0.007, min_points: int = 16, min_strength: float = 0.6,
                  debug: Optional[Dict] = None) -> RingPhase:
    """center 둘레 볼트 원(반지름 radius)에서 암나사 구멍(low: 면보다 그만큼 꺼진 화소) 또는 볼트 머리(high: 그만큼 솟은 화소)를
    찾아 하나하나의 방위를 구합니다. 깊이의 기하만 씁니다 (밝기 · 색 규칙 없음).

      1. 면 높이 = 볼트 원 둘레 점들의 중앙값 (구멍 · 머리는 둘레의 일부뿐).
      2. 구멍: 화소가 면을 지나는 자리를 씁니다 (eye = 렌즈 자리). 구멍 속을 들여다본 화소는 더 먼 곳에 맺히므로
         잰 점의 xy 가 아니라 그 시선이 플랜지 면을 뚫는 자리가 구멍 자리입니다. 머리: 잰 점의 xy 그대로.
      3. 표시된 화소를 평면도로 그려 허프 변환(cv2.HoughCircles)으로 원을 찾고, 볼트 원 위에 있는 것만 남깁니다.
      4. 원을 3 개 넘게 못 찾으면 (가림 · OpenCV 없음) 표시된 화소의 방위를 그대로 씁니다 (method = pixels).
    """
    xyz = np.asarray(points, dtype=float)
    true_r = np.hypot(xyz[:, 0] - center[0], xyz[:, 1] - center[1])
    ring = np.abs(true_r - radius) <= band
    if int(ring.sum()) < 200:
        return RingPhase(False, f"볼트 원 둘레의 점이 {int(ring.sum())} 개뿐", points=int(ring.sum()))
    plane = float(np.median(xyz[ring, 2]))
    dz = xyz[:, 2] - plane
    if low is not None:
        mark = dz <= -float(low)
        if eye is not None:                             # 시선이 면을 지나는 자리
            t = (float(eye[2]) - plane) / np.maximum(float(eye[2]) - xyz[:, 2], 1e-6)
            xy = np.column_stack([eye[0] + (xyz[:, 0] - eye[0]) * t, eye[1] + (xyz[:, 1] - eye[1]) * t])
        else:
            xy = xyz[:, :2]
    else:
        mark = (dz >= float(high)) & (dz <= HEAD_RISE_MAX_M)
        xy = xyz[:, :2]
    near = np.abs(np.hypot(xy[:, 0] - center[0], xy[:, 1] - center[1]) - radius) <= band + feature_radius
    marked = xy[mark & near]
    what = "구멍" if low is not None else "볼트 머리"
    if debug is not None:
        debug.update(plane_z=plane, marked=marked, marked_z=xyz[mark & near, 2], center=(float(center[0]), float(center[1])),
                     radius=radius, band=band)
    if len(marked) < min_points:
        return RingPhase(False, f"{what}로 보이는 화소가 {len(marked)} 개뿐", points=int(len(marked)))
    circles = _hough_circles(marked, center, radius, band, feature_radius, pixel_m, count, debug)
    if circles is not None and len(circles) >= 3:
        angles = np.array([a for a, _ in circles])
        phase, strength = _fold_phase(angles, count)
        out = RingPhase(True, None, phase, strength, int(len(marked)), method="hough",
                        angles_deg=tuple(sorted(float(np.degrees(a)) % 360.0 for a in angles)),
                        radius_mm=float(np.mean([r for _, r in circles]) * 1000.0))
    else:
        phase, strength = _fold_phase(np.arctan2(marked[:, 1] - center[1], marked[:, 0] - center[0]), count)
        step = 360.0 / count
        out = RingPhase(True, None, phase, strength, int(len(marked)), method="pixels",
                        angles_deg=tuple(phase + k * step for k in range(count)))
    if out.strength < min_strength:
        out.ok, out.reason = False, f"{what} {count} 개가 같은 간격으로 보이지 않음 (모임 {out.strength:.2f})"
    return out


def estimate_lid(points: np.ndarray, nominal_xy, seat_z: float, lid_radius: float, bolt_radius: float, count: int,
                 pixel_m: float = 0.003, head_radius: float = 0.012, max_offset: float = 0.10,
                 debug: Optional[Dict] = None) -> RingPhase:
    """받침에 놓인 덮개를 위에서 본 것: 덮개 원의 중심과 볼트 머리 하나하나의 방위.
    seat_z 는 그 덮개의 자리 면 높이 (쌓인 장수로 앎): 그 아래 것(아래 덮개 · 받침)은 보지 않습니다."""
    near = np.hypot(points[:, 0] - nominal_xy[0], points[:, 1] - nominal_xy[1]) <= lid_radius + max_offset
    disc = points[near & (points[:, 2] >= seat_z - 0.004) & (points[:, 2] <= seat_z + 0.12)]
    if len(disc) < 2000:
        return RingPhase(False, f"덮개 높이의 점이 {len(disc)} 개뿐", points=int(len(disc)))
    center = disc[:, :2].mean(axis=0)
    # 덮개 판의 바깥 가장자리 원. 한쪽이 가려 (ARM #3 의 공구) 점들의 무게중심이 치우쳐도 보이는 가장자리는 제자리입니다
    edge = _fit_boundary(disc[:, :2], center, True, 0.008)
    if edge is not None and abs(edge[1] - lid_radius) <= 0.012:
        center = edge[0]
        inside = np.hypot(disc[:, 0] - center[0], disc[:, 1] - center[1]) <= lid_radius + 0.01
    else:
        for _ in range(2):                              # 덮개 밖의 점을 빼고 다시
            inside = np.hypot(disc[:, 0] - center[0], disc[:, 1] - center[1]) <= lid_radius + 0.01
            center = disc[inside, :2].mean(axis=0)
        edge = _fit_boundary(disc[inside, :2], center, True, 0.008)
        if edge is not None and abs(edge[1] - lid_radius) <= 0.012:
            center = edge[0]
    spread = float(np.percentile(np.hypot(disc[inside, 0] - center[0], disc[inside, 1] - center[1]), 99.0))
    if abs(spread - lid_radius) > 0.02:
        return RingPhase(False, f"덮개 판이 다 보이지 않음 (반지름 {spread * 1000.0:.0f} mm)", points=int(inside.sum()))
    if math.hypot(center[0] - nominal_xy[0], center[1] - nominal_xy[1]) > max_offset:
        return RingPhase(False, "받침에서 너무 멂", points=int(inside.sum()))
    out = ring_features(disc[inside], center, bolt_radius, count, pixel_m=pixel_m, high=HEAD_RISE_M, band=0.012,
                        feature_radius=head_radius, debug=debug)
    out.xy = (float(center[0]), float(center[1]))
    return out


# ------------------------------------------------------------------------------------------ 손목 카메라 (ARM #3): 볼트 자리
def cylinder_window(shape, fx: float, pose, center_xy, radius: float, z_low: float, z_high: float, margin_px: int = 3):
    """세계의 세운 원기둥 (중심 center_xy, 반지름 radius, 높이 z_low ~ z_high) 이 영상에 맺히는 범위 (행 시작, 행 끝, 열 시작, 열 끝).
    원기둥이 카메라 뒤로 걸치면 None (영상 전체를 씀). 둘레는 외접 다각형으로 잡아 범위가 실제보다 좁아지지 않습니다."""
    h, w = shape
    pose = np.asarray(pose, dtype=float)
    sides = 32
    a = np.arange(sides) * (2.0 * math.pi / sides)
    r = radius / math.cos(math.pi / sides)
    ring = np.column_stack([center_xy[0] + r * np.cos(a), center_xy[1] + r * np.sin(a)])
    world = np.vstack([np.column_stack([ring, np.full(sides, z)]) for z in (z_low, z_high)])
    cam = (world - pose[:3, 3]) @ pose[:3, :3]                  # 세계 -> 광학 좌표
    if float(cam[:, 2].min()) <= 0.05:
        return None
    u = cam[:, 0] / cam[:, 2] * fx + (w - 1) / 2.0
    v = cam[:, 1] / cam[:, 2] * fx + (h - 1) / 2.0
    r0, r1 = int(math.floor(v.min())) - margin_px, int(math.ceil(v.max())) + margin_px + 1
    c0, c1 = int(math.floor(u.min())) - margin_px, int(math.ceil(u.max())) + margin_px + 1
    return max(0, r0), min(h, r1), max(0, c0), min(w, c1)


def posed_points(depth: np.ndarray, fx: float, pose, max_range: float = 5.0, window=None) -> np.ndarray:
    """자세가 있는 카메라의 깊이 영상 (세로 x 가로, m) -> 세계 좌표 점 (N, 3).
    pose 는 광학 좌표 (x 영상 오른쪽, y 영상 아래, z 보는 방향) -> 세계 좌표의 4x4 행렬 (로봇 손목 카메라: 관절각의 정기구학).
    window (cylinder_window 의 행 · 열 범위) 를 주면 그 안의 화소만 바꿉니다 (보려는 것 밖의 점은 어차피 버리므로 결과는 같고 빠름)."""
    depth = np.asarray(depth)
    h, w = depth.shape
    r0, c0 = 0, 0
    if window is not None:
        r0, r1, c0, c1 = window
        depth = depth[r0:r1, c0:c1]
    v, u = np.nonzero(np.isfinite(depth) & (depth > 0.05) & (depth < max_range))
    d = depth[v, u].astype(np.float64)
    cam = np.stack([(u + c0 - (w - 1) / 2.0) / fx * d, (v + r0 - (h - 1) / 2.0) / fx * d, d], axis=1)
    pose = np.asarray(pose, dtype=float)
    return cam @ pose[:3, :3].T + pose[:3, 3]


def bolt_window(shape, fx: float, pose, nominal_xy, seat_z: float, lid_radius: float, max_offset: float = 0.10):
    """locate_bolts 가 보는 범위 (estimate_lid: 정지 지점에서 lid_radius + max_offset 안, 자리 면 - 4 mm ~ + 120 mm) 의 영상 범위."""
    return cylinder_window(shape, fx, pose, nominal_xy, lid_radius + max_offset, seat_z - 0.004, seat_z + 0.12)


def _center_on_circle(xy: np.ndarray, radius: float, start) -> np.ndarray:
    """반지름을 아는 원 위의 점들에 맞는 중심 (Gauss-Newton). 점들이 둘레의 1/3 도 못 덮으면 start 그대로."""
    c = np.asarray(start, dtype=float).copy()
    angles = np.sort(np.arctan2(xy[:, 1] - c[1], xy[:, 0] - c[0]))
    if len(xy) < 3 or float(np.max(np.diff(np.append(angles, angles[0] + 2.0 * math.pi)))) > math.radians(240.0):
        return c
    for _ in range(20):
        d = xy - c
        r = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)
        step = np.linalg.lstsq(-d / r[:, None], radius - r, rcond=None)[0]
        c = c + step
        if float(np.linalg.norm(step)) < 1e-8:
            break
    return c


@dataclass
class BoltView:
    """덮은 덮개를 위에서 한 장 찍어 구한 볼트 자리. center · yaw_deg 는 찾은 머리들에 볼트 원(반지름 · 간격은 도면값)을 맞춘 것,
    bolts[k]["xy"] 는 그 원 위의 k 번 자리 (조일 때 쓰는 좌표), bolts[k]["seen_xy"] 는 허프 변환이 찾은 그 머리의 중심 (못 봤으면 None)."""
    ok: bool
    reason: Optional[str] = None
    center: Optional[Tuple[float, float]] = None
    yaw_deg: Optional[float] = None                     # 도면의 0 번 자리에서 돌아 있는 각 (-반 칸 ~ +반 칸)
    plane_z: Optional[float] = None                     # 덮개 플랜지 윗면 높이
    found: int = 0                                      # 허프 변환이 찾은 머리 수
    rms_mm: Optional[float] = None                      # 찾은 머리와 맞춘 자리의 차이
    bolts: Tuple[Dict, ...] = ()

    def record(self) -> Dict:
        out = dict(ok=self.ok, reason=self.reason, found=self.found)
        if self.center is not None:
            out.update(center=[round(v, 4) for v in self.center], yaw_deg=round(self.yaw_deg, 3), plane_z=round(self.plane_z, 4),
                       rms_mm=None if self.rms_mm is None else round(self.rms_mm, 2),
                       bolts=[dict(bolt=b["bolt"], xy=[round(v, 4) for v in b["xy"]],
                                   seen_xy=None if b["seen_xy"] is None else [round(v, 4) for v in b["seen_xy"]],
                                   miss_mm=None if b["miss_mm"] is None else round(b["miss_mm"], 2)) for b in self.bolts])
        return out


def locate_bolts(points: np.ndarray, nominal_xy, seat_z: float, lid_radius: float, bolt_radius: float, count: int,
                 first_deg: float, *, pixel_m: float, head_radius: float, max_offset: float = 0.10, min_found: int = 4,
                 debug: Optional[Dict] = None) -> BoltView:
    """오버팩에 덮인 덮개를 위에서 본 점들 -> 볼트 count 개의 자리.

      1. 덮개 원의 중심을 잡고 (estimate_lid) 볼트 머리를 허프 변환으로 찾습니다 (ring_features).
      2. 찾은 머리 중심들에 반지름 bolt_radius 인 원을 맞춰 중심을 다시 잡습니다 (공구에 가려 덮개 한쪽이 안 보여도 됨).
      3. 머리들의 방위를 한 칸(360 / count)으로 접어 돌아 있는 각을 구하고, 도면의 k 번 자리(first_deg + k 칸)를 그만큼 돌립니다.
         못 본 머리의 자리도 이 원에서 나옵니다.
    """
    debug = {} if debug is None else debug
    lid = estimate_lid(points, nominal_xy, seat_z, lid_radius, bolt_radius, count, pixel_m=pixel_m, head_radius=head_radius,
                       max_offset=max_offset, debug=debug)
    if not lid.ok:
        return BoltView(False, lid.reason)
    seen = np.array([(lid.xy[0] + x, lid.xy[1] + y) for x, y, _, keep in debug.get("circles", []) if keep], dtype=float).reshape(-1, 2)
    if lid.method != "hough" or len(seen) < min_found:
        return BoltView(False, f"볼트 머리를 {len(seen)} 개만 찾음 ({min_found} 개는 보여야 함)", found=int(len(seen)))
    # 허프 원의 중심을 머리 윗면 점들의 무게중심으로 다듬습니다. 비스듬히 보면 머리 옆면도 찍혀 (카메라 쪽 모서리에 몰림)
    # 원이 몇 mm 카메라 쪽으로 치우치므로, 그 머리에서 가장 높은 면(윗면)에서 6 mm 안의 점만 씁니다.
    marked, marked_z = np.asarray(debug["marked"], dtype=float), np.asarray(debug["marked_z"], dtype=float)
    for i in range(len(seen)):
        mine = np.hypot(marked[:, 0] - seen[i, 0], marked[:, 1] - seen[i, 1]) <= 1.25 * head_radius
        if int(mine.sum()) < 20:
            continue
        top = mine & (marked_z >= float(np.percentile(marked_z[mine], 80.0)) - 0.006)
        if int(top.sum()) >= 20:
            seen[i] = marked[top].mean(axis=0)
    center = _center_on_circle(seen, bolt_radius, lid.xy)
    if math.hypot(center[0] - nominal_xy[0], center[1] - nominal_xy[1]) > max_offset:
        return BoltView(False, "정지 지점에서 너무 멂", found=int(len(seen)))
    step = 360.0 / count
    angles = np.degrees(np.arctan2(seen[:, 1] - center[1], seen[:, 0] - center[0]))
    phase, strength = _fold_phase(np.radians(angles), count)
    if strength < 0.6:
        return BoltView(False, f"볼트 머리가 같은 간격으로 보이지 않음 (모임 {strength:.2f})", found=int(len(seen)))
    yaw = (phase - first_deg + step / 2.0) % step - step / 2.0
    bolts, misses = [], []
    for k in range(count):
        a = first_deg + yaw + k * step
        xy = (float(center[0] + bolt_radius * math.cos(math.radians(a))), float(center[1] + bolt_radius * math.sin(math.radians(a))))
        gap = np.abs((angles - a + 180.0) % 360.0 - 180.0)
        i = int(np.argmin(gap))
        if gap[i] < step / 4.0:
            miss = math.hypot(seen[i, 0] - xy[0], seen[i, 1] - xy[1]) * 1000.0
            bolts.append(dict(bolt=k, xy=xy, seen_xy=(float(seen[i, 0]), float(seen[i, 1])), miss_mm=miss))
            misses.append(miss)
        else:
            bolts.append(dict(bolt=k, xy=xy, seen_xy=None, miss_mm=None))
    return BoltView(True, None, (float(center[0]), float(center[1])), float(yaw), float(debug["plane_z"]), int(len(seen)),
                    float(np.sqrt(np.mean(np.square(misses)))) if misses else None, tuple(bolts))
