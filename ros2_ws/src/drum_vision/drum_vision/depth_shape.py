"""외형 검사의 형상 채널 (파손과 겉면 오염을 가름) 에 넣을 깊이 그림 · 드럼 영역 · 임계값 (numpy, OpenCV 는 함수 안에서 import).

밝기 · 색 규칙으로 오염 · 손상을 판정하지 않습니다: 여기서는 깊이 영상을 모델(AnomalyDINO 등) 입력 그림으로 바꿀 뿐이고,
판정은 drum_vision.anomaly 의 모델 점수와 그 기준(threshold)으로 합니다.

반입 검사 (isaacsim/scene/intake_inspection/inspection.py) 의 같은 이름 함수가 설정(plan)의 값을 넣어 이것을 부릅니다.
"""
from __future__ import annotations

from typing import List, Optional, Sequence, Tuple

import numpy as np


def outline_mask(box, outline, grow_px: int = 0) -> np.ndarray:
    """계산한 드럼 외곽선으로 만든 마스크 (잘라 낸 영역 크기, bool). box = (x0, y0, x1, y1), outline = 영상 좌표 다각형."""
    import cv2

    x0, y0, x1, y1 = box
    mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
    polygon = np.round(np.array(outline) - [x0, y0]).astype(np.int32)
    cv2.fillConvexPoly(mask, polygon, 1)
    if grow_px > 0:
        mask = cv2.dilate(mask, np.ones((2 * grow_px + 1, 2 * grow_px + 1), np.uint8))
    return mask.astype(bool)


def depth_mask(normal_depths: Sequence[np.ndarray], background_depth: np.ndarray, *, depth_step: float,
               grow_px: int) -> np.ndarray:
    """정상 드럼의 깊이 영상들과 빈 벨트의 깊이 영상(모두 잘라 낸 영역)으로 드럼이 차지하는 영역을 구합니다.

    절반 넘는 영상에서 빈 벨트보다 가까운 픽셀 -> 가장 큰 덩어리 -> grow_px 만큼 넓힘.
    깊이 값이 없는 픽셀(0)은 세지 않고, 빈 벨트 영상의 빈 곳은 둘레의 먼 값으로 메웁니다. 차이의 기준은
    depth_step 과 배경 거리의 3 % 중 큰 쪽입니다 (먼 배경일수록 깊이 잡음이 커지므로).
    """
    import cv2

    background = np.nan_to_num(np.asarray(background_depth, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
    for _ in range(64):                                          # 값 없는 곳을 이웃의 가장 먼 값으로
        empty = background <= 0.0
        if not empty.any():
            break
        background = np.where(empty, cv2.dilate(background, np.ones((3, 3), np.uint8)), background)
    step = np.maximum(depth_step, 0.03 * background)
    count = np.zeros(background.shape, np.float32)
    for depth in normal_depths:
        depth = np.nan_to_num(np.asarray(depth, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
        count += (background - depth > step) & (depth > 0.0)
    mask = (count > 0.5 * len(normal_depths)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if n <= 1:
        raise ValueError("깊이 영상에서 드럼 영역을 찾지 못했습니다")
    mask = (labels == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
    if grow_px > 0:
        size = 2 * grow_px + 1
        mask = cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size)))
    return mask.astype(bool)


def depth_range(normal_depths: Sequence[np.ndarray], mask: np.ndarray, *, grow_px: int, margin: float) -> Tuple[float, float]:
    """형상 채널의 회색 그림이 나타낼 깊이 범위 (m): 정상 드럼 표면의 깊이 범위에 margin 을 더한 것."""
    import cv2

    size = 2 * grow_px + 9                                       # 넓혀 둔 드럼 영역에서 배경이 섞이는 가장자리를 뺌
    core = cv2.erode(np.asarray(mask, np.uint8), np.ones((size, size), np.uint8)).astype(bool)
    values = np.concatenate([np.asarray(d, np.float32)[core] for d in normal_depths])
    values = values[np.isfinite(values) & (values > 0.0)]
    if values.size < 100:
        raise ValueError("드럼 영역에 깊이 값이 거의 없어 형상 채널의 범위를 정할 수 없습니다")
    return float(np.percentile(values, 0.5)) - margin, float(np.percentile(values, 99.5)) + margin


def depth_image(depth_crop: np.ndarray, lo: float, hi: float, blur_px: float = 0.0) -> np.ndarray:
    """잘라 낸 깊이 영상 -> 형상 채널에 넣을 회색 그림 (H x W x 3 uint8, 가까울수록 밝게, 범위 밖과 값 없는 곳은 검게)."""
    import cv2

    depth = np.nan_to_num(np.asarray(depth_crop, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
    valid = ((depth > 0.0) & (depth < hi)).astype(np.float32)
    if blur_px > 0.0:                                            # 값 있는 픽셀끼리만 평균 (배경 · 값 없는 곳과 섞이지 않게)
        total = cv2.GaussianBlur(depth * valid, (0, 0), float(blur_px))
        weight = cv2.GaussianBlur(valid, (0, 0), float(blur_px))
        depth = np.where(weight > 0.3, total / np.maximum(weight, 1e-6), hi)
    else:
        depth = np.where(valid > 0.0, depth, hi)
    gray = np.uint8(np.round(255.0 * (1.0 - (np.clip(depth, lo, hi) - lo) / (hi - lo))))
    return np.repeat(gray[..., None], 3, axis=-1)


INPUTS = ("depth", "normals", "residual")       # 형상 채널에 넣는 그림 (contamination.shape_model.input)


def smooth_depth(depth_crop: np.ndarray, hi: float, blur_px: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """잘라 낸 깊이 영상 -> (흐린 깊이 m, 값 있는 픽셀 bool). 값 있는 픽셀 (0 < 깊이 < hi) 끼리만 평균합니다. 값 없는 곳은 0."""
    import cv2

    depth = np.nan_to_num(np.asarray(depth_crop, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
    valid = ((depth > 0.0) & (depth < hi)).astype(np.float32)
    if blur_px <= 0.0:
        return np.where(valid > 0.0, depth, 0.0).astype(np.float32), valid > 0.0
    total = cv2.GaussianBlur(depth * valid, (0, 0), float(blur_px))
    weight = cv2.GaussianBlur(valid, (0, 0), float(blur_px))
    good = weight > 0.3
    return np.where(good, total / np.maximum(weight, 1e-6), 0.0).astype(np.float32), good


def normal_image(xyz: np.ndarray, valid: np.ndarray, step_px: int = 3) -> np.ndarray:
    """점 맵 (H x W x 3, 카메라 광학 좌표 m) -> 표면 법선 그림 (H x W x 3 uint8, 법선 성분 -1 ~ 1 -> 0 ~ 255).

    이웃 점 (step_px 떨어진 좌우 · 상하) 으로 접선 두 개를 구해 외적합니다. 법선은 카메라 쪽을 보게 맞춥니다.
    드럼이 카메라 쪽으로 몇 mm 다가와도 표면의 기울기는 그대로라 그림이 거의 바뀌지 않습니다 (깊이 회색 그림은 밝기가 바뀜).
    값이 없거나 이웃에 값 없는 픽셀이 있는 곳은 검게 (0) 둡니다.
    """
    import cv2

    p = np.asarray(xyz, np.float32)
    k = max(1, int(step_px))
    du = np.roll(p, -k, 1) - np.roll(p, k, 1)
    dv = np.roll(p, -k, 0) - np.roll(p, k, 0)
    n = np.cross(du, dv)
    n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-12)
    n = np.where(np.sum(n * p, axis=-1, keepdims=True) > 0.0, -n, n)      # 카메라 (원점) 쪽을 보게
    size = 2 * k + 1
    ok = cv2.erode(np.asarray(valid, np.uint8), np.ones((size, size), np.uint8)).astype(bool)
    ok[:k], ok[-k:], ok[:, :k], ok[:, -k:] = False, False, False, False      # np.roll 이 반대쪽을 끌어오는 가장자리
    image = np.uint8(np.round(127.5 + 127.5 * np.clip(n, -1.0, 1.0)))
    image[~ok] = 0
    return image


def residual_image(depth: np.ndarray, valid: np.ndarray, sigma_px: float, scale_m: float) -> np.ndarray:
    """흐린 깊이 (smooth_depth) -> 고역 잔차 그림 (H x W x 3 uint8): 깊이 - 넓게 흐린 깊이 (sigma_px) 를 ±scale_m -> 0 ~ 255.

    둘레보다 카메라 쪽으로 튀어나온 곳이 밝습니다 (평평한 곳 = 128). 드럼 전체가 몇 mm 다가오거나 멀어져도 잔차는 그대로입니다.
    값이 없는 곳은 검게 (0) 둡니다.
    """
    import cv2

    z = np.asarray(depth, np.float32)
    good = np.asarray(valid, bool)
    weight = cv2.GaussianBlur(good.astype(np.float32), (0, 0), float(sigma_px))
    base = cv2.GaussianBlur(np.where(good, z, 0.0).astype(np.float32), (0, 0), float(sigma_px)) / np.maximum(weight, 1e-6)
    gray = np.uint8(np.round(np.clip(127.5 - 127.5 * (z - base) / float(scale_m), 0.0, 255.0)))
    gray[~good | (weight < 0.3)] = 0
    return np.repeat(gray[..., None], 3, axis=-1)


def gap_threshold(normal_scores: Sequence[float], damaged_scores: Sequence[float], *, position: float = 0.5,
                  damaged_quantile: float = 0.1) -> Tuple[Optional[float], dict]:
    """정상 점수와 파손 점수 사이의 간격에 임계값을 둡니다 (로그 눈금에서 position: 0 = 정상 최댓값, 1 = 파손 하위 분위).

    정상 쪽 최댓값 바로 위에 두는 규칙 (threshold) 은 정상 점수가 한데 몰려 있으면 (같은 자리 · 잡음 없는 합성 영상) 임계값이
    지나치게 낮아, 드럼이 몇 mm 다른 자리에서 찍히기만 해도 넘습니다. 파손 점수가 정상보다 한참 크면 그 사이 가운데에 둡니다.
    돌려주는 값: (임계값 또는 None = 간격이 없음 (정상 최댓값 >= 파손 하위 분위), 정보 dict).
    """
    normal = np.asarray([float(s) for s in normal_scores], np.float64)
    damaged = np.asarray([float(s) for s in damaged_scores], np.float64)
    if normal.size < 3 or damaged.size < 3:
        raise ValueError("간격 임계값에는 정상 · 파손 점수가 3 개 이상씩 필요합니다")
    if not 0.0 <= position <= 1.0 or not 0.0 <= damaged_quantile < 0.5:
        raise ValueError("position 은 0 ~ 1, damaged_quantile 은 0 ~ 0.5 입니다")
    top, low = float(normal.max()), float(np.quantile(damaged, damaged_quantile))
    info = dict(normal_max=top, damaged_low=low, damaged_quantile=float(damaged_quantile), position=float(position),
                gap_ratio=float(low / top) if top > 0.0 else None)
    if top <= 0.0 or low <= top:
        return None, info
    return float(np.exp((1.0 - position) * np.log(top) + position * np.log(low))), info


def shifted(image: np.ndarray, dx: int, dy: int) -> np.ndarray:
    """그림을 (dx, dy) 픽셀 민 것 (가장자리는 이어 붙임). 형상 채널의 기준에 넣는 변형입니다."""
    import cv2

    return cv2.warpAffine(image, np.float32([[1, 0, dx], [0, 1, dy]]), (image.shape[1], image.shape[0]),
                          flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def shift_sizes(px) -> List[int]:
    """기준에 넣을 민 거리들 (px). 정수 하나 또는 목록을 받아 0 보다 큰 값만 겹치지 않게 작은 것부터 돌려줍니다."""
    values = [px] if isinstance(px, (int, float)) else list(px or [])
    return sorted({int(v) for v in values if int(v) > 0})


def shape_shifts(px) -> List[Tuple[int, int]]:
    """정상 영상을 상하좌우로 민 변형들 (dx, dy). px 는 정수 하나 또는 목록 (예: [2, 4, 8])."""
    return [shift for p in shift_sizes(px) for shift in ((p, 0), (-p, 0), (0, p), (0, -p))]


def inner_mask(mask: np.ndarray, edge_px: float) -> np.ndarray:
    """드럼 영역에서 경계로부터 edge_px 안쪽만 남긴 마스크 (bool). edge_px 가 0 이하면 그대로 돌려줍니다.

    드럼 윤곽선 근처는 비스듬히 보여 깊이가 픽셀마다 크게 바뀝니다. 드럼이 1 ~ 3 픽셀만 다른 자리에서 찍혀도 그 띠의
    회색값이 크게 달라져 형상 채널이 정상 드럼을 이상으로 봅니다. 그래서 형상 채널은 이 띠를 빼고 봅니다.
    잘라 낸 영역의 가장자리는 경계로 치지 않습니다 (드럼이 영역 밖으로 이어지는 쪽은 깎지 않음).
    """
    mask = np.asarray(mask, bool)
    if edge_px <= 0 or not mask.any():
        return mask
    import cv2

    padded = np.pad(mask, 1, mode="edge").astype(np.uint8)
    dist = cv2.distanceTransform(padded, cv2.DIST_L2, 5)[1:-1, 1:-1]
    return dist > float(edge_px)
