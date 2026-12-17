"""반입 검사 판정기: 기준 폴더의 모델로 외형(파손 · 겉면 오염)을 재고 라벨을 읽습니다.

검사 서버 (isaacsim/scene/intake_inspection/inspection_server.py) 와 ROS 2 카메라 노드 (ros2_ws/src/nuclear_intake 의
camera 노드) 가 같은 판정기를 씁니다. 둘의 차이는 영상을 받는 길뿐입니다 (서버는 파일 경로, 카메라 노드는 ROS 2 토픽).

    spec = Spec.from_dict(검사 설정)         # Isaac Sim 이 layout 의 cameras.inspection 으로 보냄 (intake_inspection.inspection.model_spec)
    inspector = Inspector(spec, weights)     # weights: 기준 폴더 (models/weights/inspection: calibration.json, masks.npz, 모델별 .pt)
    reply, overlay = inspector.damage("cam1_075", rgb_crop, depth_crop)    # 잘라 낸 영상 (crop(spec.view(...), 영상))
    reply, overlay = inspector.label(bgr, db, shot="label_075")            # 영상 전체 (BGR), db = {일련번호: 라벨 종류}

답은 검사 서버의 답과 같은 dict 입니다. overlay 는 이상 맵 · 라벨 판독 표시 그림 (BGR, draw=False 면 None).

import 할 때는 numpy 만 씁니다. torch · timm (외형 모델) 과 OpenCV · zxing-cpp (라벨) 는 Inspector 를 만들 때 불러옵니다.
가중치는 넣지 않고 경로로 받습니다. 백본 캐시 (hub) 폴더는 쓰는 쪽이 drum_vision.anomaly.set_weights_dir() 로 알려 줍니다.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading
import time
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

# 형상 채널 설정 중 나중에 생긴 항목과 그 전의 동작에 해당하는 값: 이 항목이 없는 기준 (calibration.json) 은 이 값으로 만든 것입니다
SHAPE_LEGACY = dict(input="depth", input_by_view={}, normal_step_px=3, residual_sigma_px=12.0, residual_scale_m=0.01,
                    noise_copies=0, threshold="holdout", gap_position=0.5, gap_damaged_quantile=0.1)
REMAKE = "Isaac Sim PC 에서 intake_line.sh --calibrate 로 다시 만드세요"


def same_shape_options(stored: Optional[Dict], current: Dict) -> bool:
    """기준에 적힌 형상 채널 설정이 지금 설정과 같은지. 나중에 생긴 항목이 없는 기준은 그 항목을 SHAPE_LEGACY 값으로 봅니다."""
    return stored is not None and dict(SHAPE_LEGACY, **stored) == dict(current)


@dataclass(frozen=True)
class View:
    """외형 장면 하나 (카메라 + 드럼 위치). box = 잘라 낼 영역 (x0, y0, x1, y1)."""
    name: str
    camera: str
    box: Tuple[int, int, int, int]
    upstream: float = 0.0


@dataclass(frozen=True)
class Spec:
    """판정기 설정. intake_inspection.inspection.Plan 에서 판정에 쓰는 것만 (JSON 으로 주고받음)."""
    views: Tuple[View, ...]
    models: Tuple[str, ...]
    model_options: Dict[str, Dict]
    vote: str
    shape_enabled: bool
    shape_options: Dict
    intrinsics: Dict[str, Tuple[float, float, float, float]]    # 카메라 이름 -> (fx, fy, cx, cy)
    sensor_noise: Dict
    appearance_threshold_scale: float = 1.0     # 형상 채널 사용 시 RGB 오염 판정 여유 (학습 기준은 변경하지 않음)

    def __post_init__(self):
        if not math.isfinite(self.appearance_threshold_scale) or self.appearance_threshold_scale < 1.0:
            raise ValueError("appearance_threshold_scale 은 1 이상의 유한값이어야 합니다")

    @property
    def shape_name(self) -> str:
        """형상 채널 기준의 이름 (weights/<이름>/, calibration.json 의 shape.<모델>)."""
        return f"shape_{self.shape_options['model']}"

    def view(self, name: str) -> View:
        for view in self.views:
            if view.name == name:
                return view
        raise KeyError(f"없는 장면 {name!r}; {[v.name for v in self.views]}")

    def to_dict(self) -> Dict:
        return dict(views=[dict(name=v.name, camera=v.camera, box=list(v.box), upstream=v.upstream) for v in self.views],
                    models=list(self.models), model_options=self.model_options, vote=self.vote,
                    shape=dict(enabled=self.shape_enabled, options=self.shape_options),
                    intrinsics={k: list(v) for k, v in self.intrinsics.items()}, sensor_noise=self.sensor_noise, appearance_threshold_scale=self.appearance_threshold_scale)

    @classmethod
    def from_dict(cls, data: Dict) -> "Spec":
        views = tuple(View(name=str(v["name"]), camera=str(v["camera"]), box=tuple(int(b) for b in v["box"]),
                           upstream=float(v.get("upstream", 0.0))) for v in data["views"])
        if not views:
            raise ValueError("검사 설정에 외형 장면이 없습니다")
        for view in views:
            x0, y0, x1, y1 = view.box
            if not (0 <= x0 < x1 and 0 <= y0 < y1):
                raise ValueError(f"장면 {view.name} 의 자르기 상자가 맞지 않습니다: {view.box}")
        shape = data.get("shape") or {}
        intrinsics = {str(k): tuple(float(x) for x in v) for k, v in (data.get("intrinsics") or {}).items()}
        if any(len(v) != 4 for v in intrinsics.values()):
            raise ValueError(f"intrinsics 는 카메라마다 (fx, fy, cx, cy) 입니다: {intrinsics}")
        return cls(views=views, models=tuple(str(m) for m in data["models"]), model_options=dict(data.get("model_options") or {}),
                   vote=str(data.get("vote", "any")), shape_enabled=bool(shape.get("enabled")),
                   shape_options=dict(shape.get("options") or {}), intrinsics=intrinsics,
                   sensor_noise=dict(data.get("sensor_noise") or dict(enabled=False)),
                   appearance_threshold_scale=float(data.get("appearance_threshold_scale", 1.0)))


def shrink_view(image: np.ndarray, size: Tuple[int, int], *, depth: bool = False) -> np.ndarray:
    """렌더 해상도 영상 -> 판정 해상도 size (가로, 세로). 색은 INTER_AREA (픽셀 평균), 깊이는 INTER_NEAREST.
    깊이를 bilinear 로 보간하면 드럼과 벨트 경계에 그 사이 거리 (떠 있는 점) 가 생겨 형상 채널 점수가 크게 오릅니다 (2026-12-17 측정).
    기준선도 이 함수로 줄인 영상으로 만들어야 합니다 (처음부터 판정 해상도로 렌더한 깊이와는 점수가 2 ~ 4 배 다름)."""
    import cv2

    interpolation = cv2.INTER_NEAREST if depth else cv2.INTER_AREA
    return cv2.resize(image, (int(size[0]), int(size[1])), interpolation=interpolation)


def to_view_size(intrinsics: Optional[Sequence[float]], image: Optional[np.ndarray], *, depth: bool = False):
    """렌더 해상도가 판정 해상도보다 큰 영상 (INTAKE_CAMERA_RENDER) -> 판정 해상도 (2 cx x 2 cy). 자르기 상자 · 기준선이
    판정 해상도 기준이라 외형 판정 전에 줄입니다 (shrink_view). 크기가 같거나 내부 파라미터가 없으면 그대로."""
    if image is None or not intrinsics:
        return image
    width, height = int(round(2.0 * float(intrinsics[2]))), int(round(2.0 * float(intrinsics[3])))
    if (image.shape[1], image.shape[0]) == (width, height) or image.shape[1] < width:
        return image
    return shrink_view(image, (width, height), depth=depth)


def crop(view: View, image: np.ndarray) -> np.ndarray:
    x0, y0, x1, y1 = view.box
    return image[y0:y1, x0:x1]


def crop_points(intrinsics: Sequence[float], view: View, depth_crop: np.ndarray) -> np.ndarray:
    """잘라 낸 깊이 영상 (영상 평면까지 거리 m) -> 광학 좌표 점 맵 H x W x 3. 깊이가 없는 픽셀은 0 (CFM 의 xyz, normals 입력)."""
    z = np.asarray(depth_crop, np.float32)
    valid = np.isfinite(z) & (z > 0.0)
    z = np.where(valid, z, 0.0)
    fx, fy, cx, cy = (float(v) for v in intrinsics)
    v, u = np.mgrid[0:z.shape[0], 0:z.shape[1]].astype(np.float32)
    u, v = u + view.box[0] + 0.5, v + view.box[1] + 0.5
    xyz = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], -1)
    return np.where(valid[..., None], xyz, 0.0).astype(np.float32)


def check_calibration(spec: Spec, calibration: Dict) -> None:
    """기준 (calibration.json) 이 지금 검사 설정으로 만든 것인지. 아니면 RuntimeError (무엇이 다른지)."""
    stored = calibration.get("views") or {}
    for view in spec.views:
        if view.name not in stored or list(view.box) != list(stored[view.name]["box"]):
            raise RuntimeError(f"기준을 만든 뒤 장면 {view.name} 의 설정(카메라 해상도 · 위치)이 바뀌었습니다: {REMAKE}.")
    if calibration.get("sensor_noise", dict(enabled=False)) != spec.sensor_noise:
        raise RuntimeError(f"기준을 만든 뒤 센서 잡음 설정(gate_camera.yaml 의 sensor.noise)이 바뀌었습니다: {REMAKE}.")
    if spec.shape_enabled:
        kind = spec.shape_options["model"]
        shape = (calibration.get("shape") or {}).get(kind)
        if not shape or any(view.name not in shape["views"] for view in spec.views):
            raise RuntimeError(f"형상 채널(겉면 오염 판정, {kind})의 기준이 없습니다: {REMAKE} (--model {kind}).")
        if not same_shape_options(shape.get("options"), spec.shape_options):
            raise RuntimeError(f"기준을 만든 뒤 contamination.shape_model 설정이 바뀌었습니다: {REMAKE}.")
    for model in spec.models:
        if model not in (calibration.get("models") or {}):
            raise RuntimeError(f"모델 {model} 의 기준이 없습니다: {REMAKE} (--models {model}).")
        views = calibration["models"][model]["views"]
        missing = [view.name for view in spec.views if view.name not in views]
        if missing:
            raise RuntimeError(f"모델 {model} 의 기준에 장면 {missing} 이 없습니다: {REMAKE}.")


class Inspector:
    """기준 폴더의 모델 · 임계값 · 라벨 판독기. damage() 는 GPU 를 쓰는 일을 하나씩 합니다 (여러 스레드에서 불러도 됨)."""

    def __init__(self, spec: Spec, weights_dir, *, label_textures=None, warm_up: bool = True):
        from .anomaly.bank import ModelBank, load_masks

        self.spec = spec
        self.weights_dir = Path(weights_dir)
        path = self.weights_dir / "calibration.json"
        if not path.is_file():
            raise FileNotFoundError(f"기준이 없습니다: {path} ({REMAKE}, 만든 기준 폴더를 이 PC 로 옮겨 오세요)")
        self.calibration = json.loads(path.read_text(encoding="utf-8"))
        check_calibration(spec, self.calibration)
        self.bank = ModelBank(spec, load_masks(self.weights_dir), self.weights_dir,
                              points=lambda view, depth: crop_points(spec.intrinsics[view.camera], view, depth))
        self.thresholds: Dict[Tuple[str, str], float] = {}
        if spec.shape_enabled:
            stored = self.calibration["shape"][spec.shape_options["model"]]
            for view in spec.views:
                self.bank.depth_ranges[view.name] = tuple(stored["views"][view.name]["depth_range"])
                self.bank.load(spec.shape_name, view)
                self.thresholds[(spec.shape_name, view.name)] = float(stored["views"][view.name]["threshold"])
        for model in spec.models:
            for view in spec.views:
                self.bank.load(model, view)
                base_limit = float(self.calibration["models"][model]["views"][view.name]["threshold"])
                self.thresholds[(model, view.name)] = base_limit * (spec.appearance_threshold_scale if spec.shape_enabled else 1.0)
        self.gpu_lock = threading.Lock()
        self.label_lock = threading.Lock()
        self.reader = None
        self.templates = None
        if label_textures is not None:
            from . import label_reader

            self.reader = label_reader
            self.templates = label_reader.Templates(str(label_textures))
        self.count = dict(damage=0, label=0)
        if warm_up:
            self.warm_up()

    def warm_up(self) -> None:
        """첫 요청이 느리지 않게 장면마다 한 번씩 돌려 둡니다."""
        for view in self.spec.views:
            x0, y0, x1, y1 = view.box
            rgb = np.zeros((y1 - y0, x1 - x0, 3), np.uint8)
            depth = np.ones((y1 - y0, x1 - x0), np.float32)
            with self.gpu_lock:
                for model in self.spec.models:
                    self.bank.score(model, view, rgb, depth)
                if self.spec.shape_enabled:
                    self.bank.score_shape(view, depth)

    @property
    def barcode(self) -> bool:
        return bool(self.reader is not None and self.reader.zxingcpp is not None)

    def info(self) -> Dict:
        """검사 서버의 hello 답과 같은 값."""
        spec = self.spec
        return dict(ok=True, models=list(spec.models), views=[v.name for v in spec.views], vote=spec.vote,
                    shape_channel=spec.shape_enabled, shape_model=spec.shape_options.get("model") if spec.shape_enabled else None,
                    label_reader=self.reader is not None, barcode=self.barcode, calibrated=self.calibration.get("created"))

    # ------------------------------------------------------------------ 외형
    def damage(self, view_name: str, rgb: np.ndarray, depth: Optional[np.ndarray], *, draw: bool = True
               ) -> Tuple[Dict, Optional[np.ndarray]]:
        """잘라 낸 RGB (H x W x 3 uint8) · 깊이 (H x W float32 m, 없으면 None) -> (답, 이상 맵 그림 BGR | None)."""
        start = time.perf_counter()
        view = self.spec.view(view_name)
        scores, limits, flags, first_map = {}, {}, {}, None
        with self.gpu_lock:
            for model in self.spec.models:
                result = self.bank.score(model, view, rgb, depth)
                limit = self.thresholds[(model, view.name)]
                if self.spec.shape_enabled and depth is None:
                    limit /= self.spec.appearance_threshold_scale  # 깊이가 없으면 RGB 파손 대체 판정은 예전 기준
                scores[model], limits[model], flags[model] = float(result.score), limit, bool(result.score > limit)
                if first_map is None:
                    first_map = (model, result.map)
            shape = None
            if self.spec.shape_enabled and depth is not None:   # 형상 채널: 파손과 겉면 오염을 가릅니다
                result = self.bank.score_shape(view, depth)
                limit = self.thresholds[(self.spec.shape_name, view.name)]
                shape = dict(score=float(result.score), threshold=limit, flag=bool(result.score > limit))
        self.count["damage"] += 1
        overlay = None
        if draw and first_map is not None:
            model, amap = first_map
            text = f"{model} {scores[model] / limits[model]:.2f}x {'ANOMALY' if flags[model] else 'normal'}"
            if shape is not None:
                text += f" | shape {shape['score'] / shape['threshold']:.2f}x"
            overlay = anomaly_overlay(rgb, amap, text, flags[model])
        return (dict(ok=True, view=view.name, scores=scores, thresholds=limits, flags=flags, shape=shape,
                     ms=round((time.perf_counter() - start) * 1000.0, 1)), overlay)

    # ------------------------------------------------------------------ 라벨
    def label(self, bgr: np.ndarray, db: Dict[str, str], *, shot: Optional[str] = None, draw: bool = True
              ) -> Tuple[Dict, Optional[np.ndarray]]:
        """영상 전체 (BGR uint8) 와 반입 목록 {일련번호: 라벨 종류} -> (답, 판독 표시 그림 BGR | None)."""
        if self.reader is None:
            return dict(ok=False, shot=shot, error="라벨 판독기를 쓰지 않는 판정기입니다"), None
        start = time.perf_counter()
        with self.label_lock:
            results = self.reader.read_labels(bgr, self.templates, db)
        self.count["label"] += 1
        best = max(results, key=lambda r: r["label_px"]) if results else None
        overlay = self.reader.draw(bgr, results) if draw and results else None
        reply = dict(ok=True, shot=shot, found=best is not None, ms=round((time.perf_counter() - start) * 1000.0, 1))
        if best is not None:
            reply.update(status=best["status"], kind=best["kind"], serial=best["serial"], barcode=best["barcode"],
                         digits=best["digits"], label_px=best["label_px"], note=best["reason"],
                         quad=best.get("quad"), box=best.get("box"))   # 검사 모니터가 라벨을 정면으로 펼 때 씀
        return reply, overlay


def anomaly_overlay(rgb: np.ndarray, amap: np.ndarray, text: str, flagged: bool) -> np.ndarray:
    """잘라 낸 RGB 위에 이상 맵을 겹친 그림 (BGR)."""
    import cv2

    heat = cv2.applyColorMap(np.uint8(255 * np.clip(amap / max(float(amap.max()), 1e-12), 0, 1)), cv2.COLORMAP_JET)
    if heat.shape[:2] != rgb.shape[:2]:
        heat = cv2.resize(heat, (rgb.shape[1], rgb.shape[0]))
    shown = cv2.addWeighted(cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2BGR), 0.55, heat, 0.45, 0)
    cv2.rectangle(shown, (0, 0), (shown.shape[1], 22), (0, 0, 0), -1)
    cv2.putText(shown, text, (5, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (80, 80, 255) if flagged else (120, 255, 120), 1)
    return shown


def encode_jpeg(bgr: np.ndarray, quality: int = 85) -> bytes:
    import cv2

    ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    if not ok:
        raise ValueError("JPEG 로 바꾸지 못했습니다")
    return data.tobytes()
