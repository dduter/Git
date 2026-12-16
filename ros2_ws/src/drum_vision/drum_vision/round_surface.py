"""위에서 똑바로 내려다본 깊이 영상으로 둥근 윗면(드럼 윗면)의 중심 · 높이 · 기울기를 잽니다 (numpy 만 씀).

  measure_round_surface(depth, camera_z, focal_ratio, expected_z, radius)  -> (dx, dy, 높이, 기울기 도) | None
  check_pickup(depth, spec, camera_xy, camera_z, expected_z)               -> 픽업 확인 결과 (허용치 판정 포함)

시설 실행기의 Cam2 픽업 확인 (isaacsim/scene/facility/workcell_vision.py) 과 반입 라인 ROS 2 의 cam2 노드
(ros2_ws/src/nuclear_intake 의 logic/pickup.py) 가 함께 씁니다. 오염 · 손상 판정이 아니라 드럼 자리 · 높이 · 기울기를 재는 기하
측정입니다 (밝기 · 색은 쓰지 않음).
"""
from __future__ import annotations

import math
from typing import Dict, Optional, Tuple

import numpy as np


def measure_round_surface(depth, *, camera_z: float, focal_ratio: float, expected_z: float, radius: float,
                          inner_fraction: float = 0.70) -> Optional[Tuple[float, float, float, float]]:
    """수직 광축 기준 원형 윗면: (dx, dy, 높이, 기울기 도). 영상 오른쪽 = +x, 위쪽 = +y. 못 맞추면 None."""
    if depth is None:
        return None
    depth = np.squeeze(np.asarray(depth, dtype=float))
    if depth.ndim != 2:
        return None
    rows, cols = np.indices(depth.shape)
    focal_pixels = focal_ratio * depth.shape[1]
    valid = np.isfinite(depth) & (depth > 0)
    distance = np.where(valid, depth, 0.0)
    x = (cols + 0.5 - depth.shape[1] / 2) * distance / focal_pixels
    y = (depth.shape[0] / 2 - rows - 0.5) * distance / focal_pixels
    z = camera_z - distance
    r = np.hypot(x, y)
    top = valid & (np.abs(z - expected_z) <= 0.065) & (r < radius + 0.09)
    annulus = top & (r > radius * inner_fraction) & (r < radius * 0.96)
    if annulus.sum() < 100 or any(
        (annulus & (x * sx > 0) & (y * sy > 0)).sum() < 50
        for sx, sy in ((1, 1), (-1, 1), (1, -1), (-1, -1))
    ):
        return None
    a, b, height = np.linalg.lstsq(
        np.column_stack((x[annulus], y[annulus], np.ones(annulus.sum()))), z[annulus], rcond=None
    )[0]
    residual = np.abs(z - (a * x + b * y + height))
    surface = top & (residual < 0.004)
    if surface.sum() < 300:
        return None
    theta = np.arctan2(y[surface], x[surface])
    radius_samples = r[surface]
    angles = np.linspace(-np.pi, np.pi, 73)
    bins = np.clip(np.searchsorted(angles, theta, side="right") - 1, 0, 71)
    rim_r = np.full(72, np.nan)
    for index in np.unique(bins):
        rim_r[index] = np.max(radius_samples[bins == index])
    phi = (angles[:-1] + angles[1:]) / 2
    use = np.isfinite(rim_r) & (np.abs(rim_r - radius) < 0.055)
    design = np.column_stack((np.cos(phi), np.sin(phi), np.ones(phi.size)))
    for _ in range(3):
        if use.sum() < 45:
            return None
        dx, dy, fitted_radius = np.linalg.lstsq(design[use], rim_r[use], rcond=None)[0]
        use &= np.abs(rim_r - design @ (dx, dy, fitted_radius)) < 0.010
    if abs(fitted_radius - radius) > 0.025:
        return None
    return float(dx), float(dy), float(height), float(np.degrees(np.arctan(np.hypot(a, b))))


def check_pickup(depth, spec: Dict, camera_xy, camera_z: float, expected_z: float) -> Dict:
    """spec = layout 의 cameras.pickup (radius_m, max_offset_m, max_height_error_m, max_tilt_deg, focal_ratio).
    -> {measured, ok, x, y, offset_m, height_error_m, tilt_deg, detail}."""
    out = dict(measured=False, ok=False, x=0.0, y=0.0, offset_m=0.0, height_error_m=0.0, tilt_deg=0.0, detail="")
    fit = measure_round_surface(depth, camera_z=camera_z, focal_ratio=float(spec["focal_ratio"]), expected_z=expected_z,
                                radius=float(spec["radius_m"]))
    if fit is None:
        out["detail"] = "드럼 윗면 원을 맞추지 못함"
        return out
    dx, dy, height, tilt = fit
    out.update(measured=True, x=float(camera_xy[0]) + dx, y=float(camera_xy[1]) + dy, offset_m=math.hypot(dx, dy),
               height_error_m=height - expected_z, tilt_deg=tilt)
    bad = []
    if out["offset_m"] > float(spec["max_offset_m"]):
        bad.append(f"중심 {out['offset_m'] * 1000.0:.0f} mm")
    if abs(out["height_error_m"]) > float(spec["max_height_error_m"]):
        bad.append(f"높이 {out['height_error_m'] * 1000.0:+.0f} mm")
    if tilt > float(spec["max_tilt_deg"]):
        bad.append(f"기울기 {tilt:.1f} 도")
    out["ok"] = not bad
    out["detail"] = "허용치 안" if not bad else "허용치 밖: " + ", ".join(bad)
    return out
