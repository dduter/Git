"""외형 검사 모델을 장면(카메라 + 드럼 위치)마다 하나씩 다루는 부분. 모델용 venv 에서만 import 합니다 (torch, timm).

코드는 ros2_ws/src/drum_vision 의 drum_vision.anomaly.bank 에 있습니다. 여기서는 반입 검사의 기준 폴더(inspection.WEIGHTS_DIR)와
CFM 입력 점 맵 (게이트 카메라 내부값, inspection.crop_points) 을 넣어 줍니다.

    bank = ModelBank(plan, masks)                 # masks: {장면 이름: 드럼 영역}
    bank.fit("anomalydino", view, samples)        # samples: [(잘라 낸 RGB, 잘라 낸 깊이), ...]  정상 드럼만
    bank.score("anomalydino", view, rgb, depth)   # -> models.Result (score, map, patches)
    bank.save(model, view) / bank.load(model, view)

형상 채널: bank.depth_ranges = {장면 이름: (lo, hi)}, bank.fit_shape(view, depths), bank.score_shape(view, depth),
저장 이름은 plan.shape_name (shape_<모델>) 입니다.
"""
from __future__ import annotations

from pathlib import Path
import zlib
from typing import Dict, Optional, Tuple

import numpy as np

from drum_vision.anomaly import bank as _bank
from drum_vision.anomaly.bank import read_rgb  # noqa: F401  (다시 내보냄)

from . import inspection as ins
from . import models  # noqa: F401  (가중치 폴더 models/weights 를 drum_vision.anomaly 에 알려 줌)


class ModelBank(_bank.ModelBank):
    def __init__(self, plan: ins.Plan, masks: Dict[str, np.ndarray], weights_dir: Optional[Path] = None,
                 depth_ranges: Optional[Dict[str, Tuple[float, float]]] = None):
        super().__init__(plan, masks, Path(weights_dir or ins.WEIGHTS_DIR), depth_ranges,
                         points=lambda view, depth: ins.crop_points(plan.cameras[view.camera], view, depth),
                         depth_noise=lambda view, depth, k: noisy_depth(plan, view, depth, k))


_DEPTH_NOISE = []


def noisy_depth(plan: ins.Plan, view, depth: np.ndarray, k: int, seed: int = 0) -> np.ndarray:
    """잘라 낸 깊이 영상에 D455 깊이 잡음 (sensor_noise.depth_model) 을 넣은 사본 k. 같은 영상 · k · seed 면 같은 잡음.

    잡음은 원래 전체 영상에 넣고 잘라 내지만 (가림 그림자), 여기서는 잘라 낸 영상에 넣습니다 (가장자리 몇 픽셀만 다름)."""
    from . import gate_camera as gc
    from . import sensor_noise

    if not _DEPTH_NOISE:
        _DEPTH_NOISE.append(sensor_noise.depth_model())
    depth = np.asarray(depth, np.float32)
    key = (int(seed), view.name, int(k), int(np.nan_to_num(depth[::17, ::13], nan=0.0).sum() * 1e3) & 0x7FFFFFFF)
    rng = np.random.default_rng([zlib.crc32(repr(key).encode("utf-8")), int(k)])
    return sensor_noise.apply_depth(depth, _DEPTH_NOISE[0], rng, gc.intrinsics(plan.cameras[view.camera])[0])


def load_masks(weights_dir: Optional[Path] = None) -> Dict[str, np.ndarray]:
    return _bank.load_masks(Path(weights_dir or ins.WEIGHTS_DIR))
