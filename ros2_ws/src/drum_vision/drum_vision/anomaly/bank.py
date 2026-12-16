"""외형 검사 모델을 장면(카메라 + 드럼 위치)마다 하나씩 다루는 부분 (torch, timm).

    bank = ModelBank(plan, masks, weights_dir, points=...)   # masks: {장면 이름: 드럼 영역}
    bank.fit("anomalydino", view, samples)        # samples: [(잘라 낸 RGB, 잘라 낸 깊이), ...]  정상 드럼만
    bank.score("anomalydino", view, rgb, depth)   # -> Result (score, map, patches)
    bank.save(model, view) / bank.load(model, view)

형상 채널 (파손과 겉면 오염을 가르는 데 씀): 깊이 영상을 회색 그림으로 바꿔 plan.shape_options["model"] 의 모델
(anomalydino 또는 subspacead)에 넣습니다. 저장 이름은 plan.shape_name (shape_<모델>) 입니다. 드럼 영역 중 경계에서
shape_options["edge_px"] 안쪽만 봅니다 (윤곽선 띠는 드럼이 몇 픽셀만 다른 자리에서 찍혀도 크게 바뀝니다).

드럼이 찍히는 자리는 실행 조건(창, 프레임 속도, ROS)에 따라 몇 픽셀씩 달라집니다. 그래서 기준을 만들 때 정상 영상을
상하좌우로 민 것도 함께 기억합니다: 색 영상은 model_options[모델]["shift_px"], 형상 채널은 shape_options["shift_px"]
(정수 하나 또는 목록, 예: [2, 4, 8]).

    bank.depth_ranges = {장면 이름: (lo, hi)}     # drum_vision.depth_shape.depth_range 로 구한 값
    bank.fit_shape(view, depths)                  # 정상 드럼의 잘라 낸 깊이 영상들
    bank.score_shape(view, depth)                 # -> Result

형상 채널에 넣는 그림은 shape_options["input"] 으로 고릅니다 (drum_vision.depth_shape.INPUTS). 장면마다 다르게 하려면
shape_options["input_by_view"] = {장면 이름: 입력} (없는 장면은 input):
  depth     깊이 회색 그림 (가까울수록 밝게). 드럼이 카메라 쪽으로 몇 mm 다가오면 그림 전체가 밝아집니다.
  normals   표면 법선 그림 (점 맵의 기울기, points 필요). 드럼이 다가오거나 멀어져도 거의 그대로입니다.
  residual  고역 잔차 그림 (깊이 - 넓게 흐린 깊이). 드럼 전체가 옮겨진 만큼은 빠지고 국소 요철만 남습니다.
shape_options["noise_copies"] > 0 이면 기준에 센서 잡음을 넣은 사본을 더 넣습니다 (depth_noise(view, depth, k) 필요).

plan 은 반입 검사 계획 (isaacsim/scene/intake_inspection/inspection.Plan) 과 같은 꼴이면 됩니다: shape_name, shape_options
(model, backbone, resolution, blur_px, shift_px, edge_px, input, input_by_view, normal_step_px, residual_sigma_px,
residual_scale_m, noise_copies), model_options. view 는 name 이 있으면 됩니다.
points(view, depth) 는 광학 좌표 점 맵 (H x W x 3) 을 돌려줍니다 (카메라 내부값은 쓰는 쪽이 앎). CFM 과 normals 입력에만 필요.
같은 백본을 쓰는 모델과 장면은 백본 하나를 함께 씁니다.
"""
from __future__ import annotations

from pathlib import Path
from typing import Callable, Dict, Optional, Sequence, Tuple

import numpy as np

from .. import depth_shape
from . import CFM, AnomalyDINO, Backbone, SubspaceAD


class ModelBank:
    def __init__(self, plan, masks: Dict[str, np.ndarray], weights_dir, depth_ranges: Optional[Dict[str, Tuple[float, float]]] = None,
                 points: Optional[Callable[[object, np.ndarray], np.ndarray]] = None,
                 depth_noise: Optional[Callable[[object, np.ndarray, int], np.ndarray]] = None):
        self.plan = plan
        self.masks = masks
        self.depth_ranges = dict(depth_ranges or {})
        self.weights_dir = Path(weights_dir)
        self.points = points
        self.depth_noise = depth_noise
        self._backbones: Dict[str, Backbone] = {}
        self._models: Dict[Tuple[str, str], object] = {}
        self._shape_masks: Dict[str, np.ndarray] = {}

    def _backbone(self, name: str) -> Backbone:
        if name not in self._backbones:
            self._backbones[name] = Backbone(name)
        return self._backbones[name]

    def _new(self, model: str):
        if model == self.plan.shape_name:                        # 형상 채널: 같은 모델을 깊이 그림에 씁니다
            options = self.plan.shape_options
            kind = AnomalyDINO if options["model"] == "anomalydino" else SubspaceAD
            return kind(self._backbone(options["backbone"]), resolution=int(options["resolution"]))
        options = self.plan.model_options.get(model, {})
        if model == "anomalydino":
            return AnomalyDINO(self._backbone(options.get("backbone", "dinov2_vits14")), resolution=int(options.get("resolution", 448)))
        if model == "subspacead":
            return SubspaceAD(self._backbone(options.get("backbone", "dinov2_vitl14_reg")), resolution=int(options.get("resolution", 448)))
        if model == "cfm":
            return CFM(self._backbone(options.get("backbone", "dino_vitb8")))
        raise ValueError(f"없는 모델 {model!r}")

    def path(self, model: str, view) -> Path:
        return self.weights_dir / model / f"{view.name}.pt"

    def _xyz(self, view, depth: np.ndarray) -> np.ndarray:
        """CFM 입력: 드럼 영역 밖은 점이 없는 것으로 둔 점 맵."""
        if self.points is None:
            raise ValueError("cfm 은 점 맵이 필요합니다 (ModelBank(points=...))")
        xyz = self.points(view, depth)
        return np.where(self.masks[view.name][..., None], xyz, 0.0).astype(np.float32)

    def _masked_rgb(self, view, rgb: np.ndarray) -> np.ndarray:
        return np.where(self.masks[view.name][..., None], rgb, 0).astype(np.uint8)

    def fit(self, model: str, view, samples: Sequence[Tuple[np.ndarray, np.ndarray]]):
        instance = self._new(model)
        if model == "cfm":
            epochs = int(self.plan.model_options.get("cfm", {}).get("epochs", 30))
            instance.fit([(self._masked_rgb(view, rgb), self._xyz(view, depth)) for rgb, depth in samples], epochs=epochs)
        else:
            mask = self.masks[view.name]
            images = [rgb for rgb, _ in samples]
            shifts = depth_shape.shape_shifts(self.plan.model_options.get(model, {}).get("shift_px", 0))
            images += [depth_shape.shifted(image, dx, dy) for image in list(images) for dx, dy in shifts]
            instance.fit(images, masks=[mask] * len(images))
        self._models[(model, view.name)] = instance
        return instance

    def score(self, model: str, view, rgb: np.ndarray, depth: Optional[np.ndarray]):
        instance = self._models[(model, view.name)]
        if model == "cfm":
            if depth is None:
                raise ValueError("cfm 은 깊이 영상이 필요합니다")
            return instance.score(self._masked_rgb(view, rgb), self._xyz(view, depth))
        return instance.score(rgb, mask=self.masks[view.name])

    def shape_image(self, view, depth: np.ndarray) -> np.ndarray:
        """깊이 영상 -> 형상 채널에 넣을 그림 (shape_options["input_by_view"][장면] 또는 ["input"])."""
        options = self.plan.shape_options
        lo, hi = self.depth_ranges[view.name]
        blur = float(options["blur_px"])
        kind = (options.get("input_by_view") or {}).get(view.name, options.get("input", "depth"))
        if kind == "depth":
            return depth_shape.depth_image(depth, lo, hi, blur)
        z, valid = depth_shape.smooth_depth(depth, hi, blur)
        if kind == "normals":
            if self.points is None:
                raise ValueError("normals 입력은 점 맵이 필요합니다 (ModelBank(points=...))")
            return depth_shape.normal_image(self.points(view, z), valid, int(options.get("normal_step_px", 3)))
        if kind == "residual":
            return depth_shape.residual_image(z, valid, float(options.get("residual_sigma_px", 12.0)),
                                              float(options.get("residual_scale_m", 0.01)))
        raise ValueError(f"형상 채널 입력 {kind!r} 은 {depth_shape.INPUTS} 중 하나입니다")

    def shape_mask(self, view) -> np.ndarray:
        """형상 채널이 보는 영역: 드럼 영역에서 윤곽선 띠(shape_options["edge_px"])를 뺀 것."""
        if view.name not in self._shape_masks:
            edge = float(self.plan.shape_options.get("edge_px", 0) or 0)
            self._shape_masks[view.name] = depth_shape.inner_mask(self.masks[view.name], edge)
        return self._shape_masks[view.name]

    def fit_shape(self, view, depths: Sequence[np.ndarray]):
        images = [self.shape_image(view, depth) for depth in depths]
        copies = int(self.plan.shape_options.get("noise_copies", 0) or 0)
        if copies > 0:                                           # 센서 잡음을 넣은 사본 (실제 깊이 센서의 영상도 정상으로 보게)
            if self.depth_noise is None:
                raise ValueError("noise_copies 는 깊이 잡음 함수가 필요합니다 (ModelBank(depth_noise=...))")
            images += [self.shape_image(view, self.depth_noise(view, depth, k)) for depth in depths for k in range(copies)]
        shifts = depth_shape.shape_shifts(self.plan.shape_options["shift_px"])
        images += [depth_shape.shifted(image, dx, dy) for image in list(images) for dx, dy in shifts]
        instance = self._new(self.plan.shape_name)
        instance.fit(images, masks=[self.shape_mask(view)] * len(images))
        self._models[(self.plan.shape_name, view.name)] = instance
        return instance

    def score_shape(self, view, depth: np.ndarray):
        return self._models[(self.plan.shape_name, view.name)].score(self.shape_image(view, depth), mask=self.shape_mask(view))

    def save(self, model: str, view) -> Path:
        path = self.path(model, view)
        path.parent.mkdir(parents=True, exist_ok=True)
        self._models[(model, view.name)].save(str(path))
        return path

    def load(self, model: str, view):
        instance = self._new(model).load(str(self.path(model, view)))
        self._models[(model, view.name)] = instance
        return instance


def load_masks(weights_dir) -> Dict[str, np.ndarray]:
    with np.load(Path(weights_dir) / "masks.npz") as data:
        return {name: data[name].astype(bool) for name in data.files}


def read_rgb(path) -> np.ndarray:
    import cv2

    bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(f"영상을 읽지 못했습니다: {path}")
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
