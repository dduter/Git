"""2D LiDAR 로 팔레트 앞줄 드럼 2 개를 찾아 정차 위치를 구하는 순수 기하 (ROS 없음).

앞쪽 2D LiDAR 높이(약 0.42 m)에서는 팔레트 테두리가 아니라 드럼 몸통이 잡힙니다. 반지름과
중심 간격을 아는 원 2 개를 맞춰, 팔레트가 설정 좌표에서 조금 벗어나 있어도 실제 위치를 구합니다.
좌표는 모두 base_link 기준(x 앞, y 왼쪽)입니다.
"""

from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

LIDAR_FORWARD_M = 0.026      # base_link -> front_2d_lidar
DRUM_RADIUS_M = 0.2835
DRUM_SPACING_M = 0.680       # 팔레트 위 두 드럼 중심 간격
SPACING_TOL_M = 0.08
SEARCH_RADIUS_M = 0.70       # 예상 중점에서 이 거리 안의 쌍만 인정 (옆 팔레트 배제)


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_max: float) -> np.ndarray:
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r > 0.05) & (r < range_max)
    return np.column_stack((r[ok] * np.cos(a[ok]) + LIDAR_FORWARD_M, r[ok] * np.sin(a[ok])))


def _clusters(points: np.ndarray, gap: float = 0.07) -> List[np.ndarray]:
    """각도 순서의 점을 거리 끊김에서 자릅니다."""
    if len(points) == 0:
        return []
    jumps = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > gap) + 1
    return np.split(points, jumps)


def _fit_drum(points: np.ndarray, radius: float) -> Optional[np.ndarray]:
    """반지름이 정해진 원의 중심 (Gauss-Newton). 원호가 아니면 None."""
    mean = points.mean(axis=0)
    center = mean + mean / np.linalg.norm(mean) * radius * 0.8  # 센서에서 본 방향으로 뒤쪽
    for _ in range(20):
        diff = points - center
        dist = np.hypot(diff[:, 0], diff[:, 1])
        if np.any(dist < 1e-6):
            return None
        step = np.linalg.lstsq(-diff / dist[:, None], radius - dist, rcond=None)[0]
        center = center + step
        if np.linalg.norm(step) < 1e-5:
            break
    diff = points - center
    dist = np.hypot(diff[:, 0], diff[:, 1])
    rms = math.sqrt(float(np.mean((dist - radius) ** 2)))
    # 평평한 면(벽·상자)은 원 위에 올라가지 않거나 중심이 센서 쪽으로 옵니다
    if rms > 0.015 or np.linalg.norm(center) <= np.linalg.norm(mean):
        return None
    return center


def find_pallet(points: np.ndarray, expected_mid: Tuple[float, float],
                radius: float = DRUM_RADIUS_M) -> Optional[Tuple[np.ndarray, np.ndarray]]:
    """드럼 쌍을 찾아 `(두 중심의 중점, 로봇 쪽을 향한 면 법선)` 을 돌려줍니다."""
    expected = np.asarray(expected_mid, dtype=float)
    near = points[np.hypot(*(points - expected).T) < SEARCH_RADIUS_M + 0.6] if len(points) else points
    drums = []
    for cluster in _clusters(near):
        span = np.linalg.norm(cluster[-1] - cluster[0]) if len(cluster) else 0.0
        if len(cluster) < 20 or span < 0.15 or span > 2.0 * radius + 0.05:
            continue
        center = _fit_drum(cluster, radius)
        if center is not None:
            drums.append(center)
    best = None
    for i, a in enumerate(drums):
        for b in drums[i + 1:]:
            if abs(np.linalg.norm(a - b) - DRUM_SPACING_M) > SPACING_TOL_M:
                continue
            mid = (a + b) / 2.0
            off = np.linalg.norm(mid - expected)
            if off > SEARCH_RADIUS_M or (best is not None and off >= best[0]):
                continue
            along = (b - a) / np.linalg.norm(b - a)
            normal = np.array((-along[1], along[0]))
            if np.dot(normal, -mid) < 0.0:
                normal = -normal
            best = (off, mid, normal)
    return None if best is None else (best[1], best[2])


def to_frame(pose: Tuple[float, float, float], local: Sequence[float]) -> Tuple[float, float]:
    """`pose` 좌표계의 점을 그 상위 좌표계로."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * local[0] - s * local[1], y + s * local[0] + c * local[1])


def from_frame(pose: Tuple[float, float, float], point: Sequence[float]) -> Tuple[float, float]:
    """상위 좌표계의 점을 `pose` 좌표계로."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = point[0] - x, point[1] - y
    return (c * dx + s * dy, -s * dx + c * dy)


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def corridor_walls(points_uv: np.ndarray, half_length: float = 1.35) -> Optional[Tuple[float, float]]:
    """복도 좌표(u=진행, v=왼쪽)의 점에서 양옆 벽을 찾아 (축 각도 오차, 중심선 v 오차)를 돌려줍니다.

    양쪽 벽이 모두 보이지 않거나 폭이 맞지 않으면 None. 문틀 면은 `half_length` 로 걸러냅니다.
    """
    u, v = points_uv[:, 0], points_uv[:, 1]
    slopes, offsets = [], []
    for side in (1.0, -1.0):
        mask = (np.abs(u) < half_length) & (np.abs(v - side) < 0.65)
        if mask.sum() < 15 or np.ptp(u[mask]) < 0.4:
            return None
        su, sv = u[mask], v[mask]
        slope, offset = np.polyfit(su, sv, 1)
        keep = np.abs(sv - (slope * su + offset)) < 0.05
        if keep.sum() < 15 or np.ptp(su[keep]) < 0.4:
            return None
        slope, offset = np.polyfit(su[keep], sv[keep], 1)
        slopes.append(math.atan(slope))
        offsets.append(offset)
    if not 1.5 < offsets[0] - offsets[1] < 2.35 or abs(slopes[0] - slopes[1]) > 0.15:
        return None
    return float(np.mean(slopes)), float(np.mean(offsets))


def airlock_entry_frame(points_uv: np.ndarray) -> Optional[Tuple[float, float, float]]:
    """닫힌 반대편 셔터의 면과 양옆 내벽의 간격으로 에어록 중심과 축을 구합니다."""
    u, v = points_uv.T
    # 3 m 에어록의 반대편 문 안쪽 면은 중심에서 1.40 m. AMCL 오차만큼 탐색 범위를 둡니다.
    indices = np.flatnonzero((u > 0.45) & (u < 2.45) & (np.abs(v) < 3.2))
    if len(indices) < 12:
        return None
    points = points_uv[indices]
    breaks = (np.diff(indices) > 1) | (np.linalg.norm(np.diff(points, axis=0), axis=1) > 0.12)
    segments = list(np.split(points, np.flatnonzero(breaks) + 1))
    matches = []
    while segments:
        segment = segments.pop()
        if len(segment) < 12:
            continue
        du, dv = segment[-1] - segment[0]
        span = math.hypot(du, dv)
        if span < 0.05:
            continue
        delta = segment - segment[0]
        residual = np.abs(delta[:, 0] * dv - delta[:, 1] * du) / span
        corner = int(np.argmax(residual))
        if residual[corner] > 0.075:
            segments.extend((segment[:corner + 1], segment[corner:]))
            continue
        # 폭 1.96 m 셔터가 충분히 보일 때만 방향을 잽니다.
        if not 1.2 < span < 2.04 or abs(du) > 0.45 * abs(dv):
            continue
        slope, _ = np.polyfit(segment[:, 1], segment[:, 0], 1)
        yaw = -math.atan(slope)
        c, s = math.cos(yaw), math.sin(yaw)
        along, across = c * u + s * v, -s * u + c * v
        face = np.median(c * segment[:, 0] + s * segment[:, 1])
        edge = -s * segment[:, 0] + c * segment[:, 1]
        # 셔터 양끝에서 앞쪽으로 이어지는 내벽을 확인합니다. 가려진 셔터 끝을 중심으로 쓰지 않습니다.
        inside = (along > face - 2.65) & (along < face - 0.12)
        centers = []
        for endpoint, side in ((edge.min(), -1), (edge.max(), 1)):
            wall = inside & (np.abs(across - endpoint) < 0.10)
            if wall.sum() >= 8 and np.ptp(along[wall]) > 0.8:
                centers.append(float(np.median(across[wall])) - side * 0.99)
        if not centers or np.ptp(centers) > 0.15:
            continue
        lateral = float(np.mean(centers))
        matches.append(to_frame((0.0, 0.0, yaw), (face - 1.40, lateral)) + (yaw,))
    return matches[0] if len(matches) == 1 else None


def corridor_gap_center(
    points_uv: np.ndarray,
    u_min: float = -1.75,
    u_max: float = 1.10,
    v_limit: float = 2.4,
    bin_m: float = 0.05,
    min_width: float = 1.4,
    max_width: float = 2.5,
    max_abs_center: float = 0.90,
) -> Optional[float]:
    """문 밖에서 접근할 때 한쪽 내벽이 문틀에 가려져도, 문 개구부(가장 넓은 빈 구간)의 중심 v 를 구합니다.

    AMCL 횡방향 오차가 ±0.8 m 수준이어도 양쪽 문틀·벽 사이의 빈 폭으로 실제 중심선을 찾습니다.
    """
    if len(points_uv) == 0:
        return None
    u, v = points_uv[:, 0], points_uv[:, 1]
    mask = (u >= u_min) & (u <= u_max) & (np.abs(v) <= v_limit)
    if mask.sum() < 10:
        return None
    n_bins = int(round(2.0 * v_limit / bin_m))
    counts, edges = np.histogram(v[mask], bins=n_bins, range=(-v_limit, v_limit))
    occ = counts >= 2
    occ_idx = np.flatnonzero(occ)
    if len(occ_idx) < 2:
        return None
    best_width = 0.0
    best_center: Optional[float] = None
    for left_i, right_i in zip(occ_idx[:-1], occ_idx[1:]):
        if right_i <= left_i + 1:
            continue
        v_low = float(edges[left_i + 1])
        v_high = float(edges[right_i])
        width = v_high - v_low
        center = 0.5 * (v_low + v_high)
        if min_width <= width <= max_width and abs(center) <= max_abs_center and width > best_width:
            best_width = width
            best_center = center
    return best_center
