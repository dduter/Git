"""반입 검사 연동의 공통 부분: 어디서 찍는지, 영상의 어느 영역을 보는지, 결과를 어떻게 합치는지.

Isaac Sim 없이 import 할 수 있습니다 (numpy, PyYAML 만 사용). 시뮬레이터 쪽(live_inspection.py)과 검사 서버 쪽
(inspection_server.py, inspection_fit.py)이 같은 계획을 쓰도록 여기서 한 번만 계산합니다.
판정 합치기 · 임계값 · 형상 채널 깊이 그림은 ros2_ws/src/drum_vision (verdicts, depth_shape) 에 있고, 여기서는 설정(plan)의 값을 넣어
부릅니다.

    plan = inspection.load_plan()
    plan.views            # 외형 검사 장면들: (카메라, 드럼 위치) 마다 잘라 낼 영역과 드럼 외곽선
    plan.label_shots      # 라벨 판독 장면들
    plan.shots            # 위 둘을 지나는 순서대로 (시뮬레이터가 이 위치에서 찍습니다)
    inspection.combine(plan, flags)   # 장면 · 모델별 이상 여부 -> 드럼의 파손 판정
"""
from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from drum_vision import depth_shape, verdicts     # 검출 코드는 ros2_ws/src/drum_vision (이 패키지의 __init__ 이 sys.path 에 넣음)
from drum_vision.inspector import SHAPE_LEGACY, same_shape_options  # noqa: F401  (판정기와 같은 규칙, 다시 내보냄)

from . import gate_camera as gc
from .drum_mix import BYPASS, DECON, STRAIGHT

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "inspection.yaml"
ARTIFACTS = SCENE_DIR / "artifacts" / "intake_inspection"
CALIBRATION_DIR = ARTIFACTS / "calibration"            # 기준을 만들 때 모은 영상
LIVE_DIR = ARTIFACTS / "live"                          # 실행 중 찍은 영상과 판정
WEIGHTS_DIR = FEATURE_DIR / "models" / "weights" / "inspection"     # 만든 기준 (Git 제외)
LABEL_READER_DIR = SCENE_DIR / "assets" / "drum_overpack_band"      # 드럼 에셋 폴더 (라벨 판독기 코드는 ros2_ws/src/drum_vision 의 label_reader)
LABEL_TEXTURES = LABEL_READER_DIR / "textures"                      # 판독기가 쓰는 라벨 기준 그림

MODELS = ("anomalydino", "subspacead", "cfm")
SHAPE_MODELS = ("anomalydino", "subspacead")           # 그림 한 장으로 도는(학습 없는) 모델: 형상 채널에 쓸 수 있습니다
SHAPE_THRESHOLDS = ("holdout", "gap")                  # 형상 채널 임계값: 정상 점수만 (threshold) | 정상과 파손 점수 사이 (depth_shape.gap_threshold)
SHAPE_DEFAULTS = {"anomalydino": dict(backbone="dinov2_vits14", resolution=448),
                  "subspacead": dict(backbone="dinov2_vitl14_reg", resolution=448)}
VOTES = ("any", "majority", "all")
PORT_ENV = "INTAKE_INSPECTION_PORT"


@dataclass(frozen=True)
class View:
    """외형 검사 장면 하나: 어느 카메라로, 드럼이 어디 있을 때 찍는지."""
    name: str                               # "gate_115" 처럼 카메라 + 위치(cm)
    camera: str
    upstream: float                         # 게이트 중심에서 입구 쪽으로 잰 드럼 중심 위치 (m)
    drum_xy: Tuple[float, float]
    box: Tuple[int, int, int, int]          # 잘라 낼 영역 (x0, y0, x1, y1), 영상 안으로 잘라 둠
    outline: Tuple[Tuple[float, float], ...]    # 드럼 외곽선 (볼록 다각형, 영상 좌표)
    visible: float                          # 드럼이 화면 안에 들어오는 비율 (외곽 상자 넓이 기준)


@dataclass(frozen=True)
class LabelShot:
    name: str                               # "label_060"
    camera: str
    upstream: float


@dataclass(frozen=True)
class Shot:
    """시뮬레이터가 찍는 한 번. kind: "damage" | "label"."""
    name: str
    kind: str
    camera: str
    upstream: float


@dataclass(frozen=True)
class Plan:
    host: str
    port: int
    connect_timeout: float
    gate_wait: float
    views: Tuple[View, ...]
    label_shots: Tuple[LabelShot, ...]
    models: Tuple[str, ...]
    vote: str
    threshold_sigma: float
    threshold_max_ratio: float
    model_options: Dict[str, Dict]
    mask_depth_step: float
    mask_grow_px: int
    label_divert_on: Tuple[str, ...]
    on_no_result: str
    calibration: Dict
    keep_drums: int
    cameras: Dict[str, gc.GateCameraSpec]
    appearance_threshold_scale: float = 1.0      # RGB 오염 판정의 실행 여유 (형상 임계값은 유지)
    shape_enabled: bool = False                 # 형상 채널(깊이 그림)로 파손과 겉면 오염을 가를지
    shape_options: Dict = None                  # model, backbone, resolution, depth_margin_m, blur_px, shift_px, edge_px, input, ... (load_plan)

    @property
    def shape_name(self) -> str:
        """형상 채널 기준의 이름 (weights/<이름>/, calibration.json 의 shape.<모델>)."""
        return f"shape_{self.shape_options['model']}"

    @property
    def shots(self) -> Tuple[Shot, ...]:
        """찍는 순서 (입구에서 먼 것부터)."""
        shots = [Shot(v.name, "damage", v.camera, v.upstream) for v in self.views]
        shots += [Shot(s.name, "label", s.camera, s.upstream) for s in self.label_shots]
        return tuple(sorted(shots, key=lambda s: -s.upstream))

    def view(self, name: str) -> View:
        for view in self.views:
            if view.name == name:
                return view
        raise KeyError(f"없는 장면 {name!r}; {[v.name for v in self.views]}")


def _hull(points: np.ndarray) -> np.ndarray:
    """2D 점들의 볼록 껍질 (반시계 방향)."""
    pts = sorted(set(map(tuple, np.round(points, 3))))
    if len(pts) < 3:
        return np.array(pts, float)

    def half(seq):
        out: List[Tuple[float, float]] = []
        for p in seq:
            while len(out) >= 2 and ((out[-1][0] - out[-2][0]) * (p[1] - out[-2][1])
                                     - (out[-1][1] - out[-2][1]) * (p[0] - out[-2][0])) <= 0:
                out.pop()
            out.append(p)
        return out[:-1]

    return np.array(half(pts) + half(reversed(pts)), float)


def shot_name(prefix: str, upstream: float) -> str:
    cm = int(round(upstream * 100))
    return f"{prefix}_{'m' if cm < 0 else ''}{abs(cm):03d}"


def make_view(spec: gc.GateCameraSpec, upstream: float, margin_px: int) -> View:
    gate, up = np.array(spec.gate_xy), np.array(spec.upstream_dir)
    xy = tuple(float(v) for v in gate + up * upstream)
    pixels, depth = gc.project(spec, gc.drum_outline(spec, xy))
    if np.any(depth <= 0.05):
        raise ValueError(f"{spec.name}: 드럼이 게이트 앞 {upstream:g} m 에 있을 때 카메라 뒤로 넘어갑니다")
    width, height = spec.resolution
    u0, v0, u1, v1 = pixels[:, 0].min(), pixels[:, 1].min(), pixels[:, 0].max(), pixels[:, 1].max()
    box = (int(max(0, np.floor(u0 - margin_px))), int(max(0, np.floor(v0 - margin_px))),
           int(min(width, np.ceil(u1 + margin_px))), int(min(height, np.ceil(v1 + margin_px))))
    inside = max(0.0, min(u1, width) - max(u0, 0.0)) * max(0.0, min(v1, height) - max(v0, 0.0))
    visible = float(inside / max((u1 - u0) * (v1 - v0), 1e-9))
    return View(name=shot_name(spec.name, upstream), camera=spec.name, upstream=float(upstream), drum_xy=xy, box=box,
                outline=tuple(map(tuple, _hull(pixels))), visible=visible)


def load_plan(config_path: Optional[Path] = None, camera_config_path: Optional[Path] = None,
              facility_config_path: Optional[Path] = None, models: Optional[Sequence[str]] = None) -> Plan:
    """검사 계획 (config/inspection.yaml, 카메라는 gate_camera.yaml · 시설 설정)."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    cameras = gc.load_specs(camera_config_path, facility_config_path)
    damage, label, server = cfg["damage"], cfg["label"], cfg["server"]
    margin = float(damage["earliest_decision_margin_m"])
    views = []
    for spec in cameras.values():
        gate, up = np.array(spec.gate_xy), np.array(spec.upstream_dir)
        for xy in spec.captures:
            upstream = float(np.dot(np.array(xy) - gate, up))
            if upstream < margin:
                continue                                     # 게이트를 지났거나 너무 가까워 판정이 늦는 장면
            views.append(make_view(spec, round(upstream, 4), int(damage["crop_margin_px"])))
    if not views:
        raise ValueError("외형 검사에 쓸 장면이 없습니다 (gate_camera.yaml 의 capture_upstream_from_gate_m)")
    if label["camera"] not in cameras:
        raise KeyError(f"label.camera {label['camera']!r} 가 gate_camera.yaml 에 없습니다")
    shots = tuple(LabelShot(shot_name("label", float(d)), str(label["camera"]), float(d))
                  for d in label["capture_upstream_from_gate_m"])
    if any(s.upstream < margin for s in shots):
        raise ValueError(f"label.capture_upstream_from_gate_m 은 {margin:g} m 이상이어야 판정이 게이트 전에 끝납니다")
    chosen = tuple(models) if models else tuple(damage["models"])
    unknown = [m for m in chosen if m not in MODELS]
    if unknown or not chosen:
        raise ValueError(f"damage.models: {unknown or '비어 있음'}; {MODELS} 중에서 고르세요")
    if damage["vote"] not in VOTES:
        raise ValueError(f"damage.vote 는 {VOTES} 중 하나입니다")
    if cfg["on_no_result"] not in ("divert", "straight"):
        raise ValueError("on_no_result 는 divert 또는 straight 입니다")
    contamination = cfg.get("contamination") or {}
    scale = float(contamination.get("appearance_threshold_scale", 1.0))
    if not np.isfinite(scale) or scale < 1.0:
        raise ValueError("contamination.appearance_threshold_scale 은 1 이상의 유한값이어야 합니다")
    shape = dict(model="auto", depth_margin_m=0.06, blur_px=3.0, shift_px=0, edge_px=0, input="depth", input_by_view={},
                 normal_step_px=3,
                 residual_sigma_px=12.0, residual_scale_m=0.01, noise_copies=0, threshold="holdout", gap_position=0.5,
                 gap_damaged_quantile=0.1)
    unknown = set(contamination.get("shape_model") or {}) - set(shape)
    if unknown:
        raise ValueError(f"contamination.shape_model: 모르는 항목 {sorted(unknown)}")
    shape.update(contamination.get("shape_model") or {})
    if (float(shape["depth_margin_m"]) <= 0.0 or float(shape["blur_px"]) < 0.0 or float(shape["edge_px"]) < 0.0
            or any(v < 0 for v in _shift_list(shape["shift_px"]))):
        raise ValueError("contamination.shape_model: depth_margin_m 은 0 보다 크고 blur_px, shift_px, edge_px 는 0 이상이어야 합니다")
    by_view = dict(shape["input_by_view"] or {})
    for name, kind in [("", shape["input"])] + sorted(by_view.items()):
        if kind not in depth_shape.INPUTS:
            raise ValueError(f"contamination.shape_model.input{'_by_view.' + name if name else ''} 은 {depth_shape.INPUTS} "
                             f"중 하나입니다: {kind!r}")
    unknown = set(by_view) - {v.name for v in views}
    if unknown:
        raise ValueError(f"contamination.shape_model.input_by_view: 없는 장면 {sorted(unknown)}")
    if shape["threshold"] not in SHAPE_THRESHOLDS:
        raise ValueError(f"contamination.shape_model.threshold 는 {SHAPE_THRESHOLDS} 중 하나입니다: {shape['threshold']!r}")
    if (int(shape["normal_step_px"]) < 1 or float(shape["residual_sigma_px"]) <= 0.0 or float(shape["residual_scale_m"]) <= 0.0
            or int(shape["noise_copies"]) < 0 or not 0.0 <= float(shape["gap_position"]) <= 1.0
            or not 0.0 <= float(shape["gap_damaged_quantile"]) < 0.5):
        raise ValueError("contamination.shape_model: normal_step_px >= 1, residual_sigma_px · residual_scale_m > 0, noise_copies >= 0, "
                         "gap_position 0 ~ 1, gap_damaged_quantile 0 ~ 0.5 이어야 합니다")
    for name, options in damage["model_options"].items():
        if any(v < 0 for v in _shift_list(options.get("shift_px", 0))):
            raise ValueError(f"damage.model_options.{name}.shift_px 는 0 이상이어야 합니다")
    kind = shape["model"]
    if kind == "auto":                                           # 고른 외형 모델 중 학습 없이 도는 첫 모델
        kind = next((m for m in chosen if m in SHAPE_MODELS), SHAPE_MODELS[0])
    if kind not in SHAPE_MODELS:
        raise ValueError(f"contamination.shape_model.model 은 auto 또는 {SHAPE_MODELS} 중 하나입니다: {kind!r}")
    base = dict(SHAPE_DEFAULTS[kind], **{k: v for k, v in damage["model_options"].get(kind, {}).items() if k in ("backbone", "resolution")})
    shape = dict(model=kind, backbone=str(base["backbone"]), resolution=int(base["resolution"]),
                 depth_margin_m=float(shape["depth_margin_m"]), blur_px=float(shape["blur_px"]),
                 shift_px=depth_shape.shift_sizes(shape["shift_px"]), edge_px=int(shape["edge_px"]), input=str(shape["input"]),
                 input_by_view={str(k): str(v) for k, v in sorted(by_view.items())},
                 normal_step_px=int(shape["normal_step_px"]), residual_sigma_px=float(shape["residual_sigma_px"]),
                 residual_scale_m=float(shape["residual_scale_m"]), noise_copies=int(shape["noise_copies"]),
                 threshold=str(shape["threshold"]), gap_position=float(shape["gap_position"]),
                 gap_damaged_quantile=float(shape["gap_damaged_quantile"]))
    port = int(os.environ.get(PORT_ENV) or server["port"])
    return Plan(
        host=str(server["host"]), port=port, connect_timeout=float(server["connect_timeout_sec"]),
        gate_wait=float(server["gate_wait_sec"]), views=tuple(sorted(views, key=lambda v: -v.upstream)),
        label_shots=shots, models=chosen, vote=str(damage["vote"]),
        threshold_sigma=float(damage["threshold"]["sigma"]), threshold_max_ratio=float(damage["threshold"]["max_ratio"]),
        model_options={k: dict(v) for k, v in damage["model_options"].items()},
        mask_depth_step=float(damage["mask_depth_step_m"]), mask_grow_px=int(damage["mask_grow_px"]),
        label_divert_on=tuple(label["divert_on"]),
        on_no_result=str(cfg["on_no_result"]), calibration=dict(cfg["calibration"]), keep_drums=int(cfg["keep_drums"]),
        cameras=cameras,
        appearance_threshold_scale=float(contamination.get("appearance_threshold_scale", 1.0)),
        shape_enabled=bool(contamination.get("enabled", False)), shape_options=shape,
    )


def missing_references(plan: Plan, calibration: Optional[Dict]) -> List[str]:
    """plan 의 모델로 돌리는 데 기준이 없는 모델 이름들 (inspection_fit --models 에 넘길 값).

    형상 채널을 쓰는데 그 기준(shape.<모델>)이 없으면 그 모델도 넣습니다: 형상 채널의 기준은 그 모델을 fit 할 때 같이 만듭니다.
    """
    calibration = calibration or {}
    have = calibration.get("models", {})
    missing = [m for m in plan.models if m not in have]
    kind = plan.shape_options["model"]
    if plan.shape_enabled and kind not in (calibration.get("shape") or {}) and kind not in missing:
        missing.append(kind)
    return missing


def outline_mask(view: View, grow_px: int = 0) -> np.ndarray:
    """계산한 드럼 외곽선으로 만든 마스크 (잘라 낸 영역 크기, bool). 깊이 영상이 없을 때 씁니다."""
    return depth_shape.outline_mask(view.box, view.outline, grow_px)


def depth_mask(plan: Plan, normal_depths: Sequence[np.ndarray], background_depth: np.ndarray) -> np.ndarray:
    """정상 드럼의 깊이 영상들과 빈 벨트의 깊이 영상으로 드럼이 차지하는 영역 (drum_vision.depth_shape.depth_mask)."""
    return depth_shape.depth_mask(normal_depths, background_depth, depth_step=plan.mask_depth_step, grow_px=plan.mask_grow_px)


def depth_range(plan: Plan, normal_depths: Sequence[np.ndarray], mask: np.ndarray) -> Tuple[float, float]:
    """형상 채널의 회색 그림이 나타낼 깊이 범위 (m): 정상 드럼 표면의 깊이 범위에 depth_margin_m 을 더한 것."""
    return depth_shape.depth_range(normal_depths, mask, grow_px=plan.mask_grow_px,
                                   margin=float(plan.shape_options["depth_margin_m"]))


depth_image = depth_shape.depth_image     # 잘라 낸 깊이 영상 -> 형상 채널에 넣을 회색 그림


shifted = depth_shape.shifted             # 그림을 (dx, dy) 픽셀 민 것 (형상 채널의 기준에 넣는 변형)


def shape_shifts(plan: Plan) -> List[Tuple[int, int]]:
    return depth_shape.shape_shifts(plan.shape_options["shift_px"])


def _shift_list(px) -> List[int]:
    """설정의 shift_px (정수 하나 또는 목록) -> 정수 목록 (검사용, 음수도 그대로)."""
    return [int(px)] if isinstance(px, (int, float)) else [int(v) for v in (px or [])]


def model_spec(plan: Plan) -> Dict:
    """판정기 설정 (drum_vision.inspector.Spec 의 dict): 검사 서버와 ROS 2 카메라 노드가 같은 기준으로 판정하도록 넘기는 값.
    ROS 2 제어 (cams) 에서는 Isaac Sim 이 layout 의 cameras.inspection 으로 보냅니다 (카메라 노드는 isaacsim/ 을 읽지 않음)."""
    from . import sensor_noise

    views = [dict(name=v.name, camera=v.camera, box=[int(b) for b in v.box], upstream=round(float(v.upstream), 4))
             for v in plan.views]
    used = sorted({v.camera for v in plan.views})
    return dict(views=views, models=list(plan.models), model_options={m: dict(plan.model_options.get(m, {})) for m in plan.models},
                vote=str(plan.vote), shape=dict(enabled=bool(plan.shape_enabled), options=dict(plan.shape_options or {})),
                intrinsics={name: [float(x) for x in gc.intrinsics(plan.cameras[name])] for name in used},
                sensor_noise=sensor_noise.load().describe(), appearance_threshold_scale=plan.appearance_threshold_scale)


def crop(view: View, image: np.ndarray) -> np.ndarray:
    x0, y0, x1, y1 = view.box
    return image[y0:y1, x0:x1]


def crop_points(spec: gc.GateCameraSpec, view: View, depth_crop: np.ndarray) -> np.ndarray:
    """잘라 낸 깊이 영상 (영상 평면까지 거리 m) -> 광학 좌표 점 맵 H x W x 3. 깊이가 없는 픽셀은 0 (models.CFM 의 xyz 입력)."""
    z = np.asarray(depth_crop, np.float32)
    valid = np.isfinite(z) & (z > 0.0)
    z = np.where(valid, z, 0.0)
    fx, fy, cx, cy = gc.intrinsics(spec)
    v, u = np.mgrid[0:z.shape[0], 0:z.shape[1]].astype(np.float32)
    u, v = u + view.box[0] + 0.5, v + view.box[1] + 0.5
    xyz = np.stack([(u - cx) / fx * z, (v - cy) / fy * z, z], -1)
    return np.where(valid[..., None], xyz, 0.0).astype(np.float32)


def threshold(plan: Plan, normal_scores: Sequence[float]) -> float:
    """기준에 넣지 않은 정상 영상의 점수로 임계값을 정합니다."""
    return verdicts.threshold(list(normal_scores), plan.threshold_sigma, plan.threshold_max_ratio)


vote = verdicts.vote
LABEL_RANK = verdicts.LABEL_RANK
best_label = verdicts.best_label          # 여러 번 찍어 읽은 라벨 결과 중 하나 (DB 와 맞은 것 > 어긋난 것 > 다시 찍기)


def combine(plan: Plan, flags: Dict[str, Dict[str, bool]]) -> Tuple[Optional[bool], List[str]]:
    """장면별 · 모델별 이상 여부 {장면: {모델: bool}} -> (파손 여부, 이상이라고 한 장면 목록). 장면 안은 plan.vote 로."""
    return verdicts.combine_views(plan.vote, flags)


def judge(plan: Plan, flags: Dict[str, Dict[str, bool]], shape: Optional[Dict[str, bool]] = None) -> Dict:
    """장면별 판정 -> 드럼 하나의 판정 (damaged, contaminated, hits, stain_hits). 규칙은 drum_vision.verdicts.judge_views."""
    return verdicts.judge_views(plan.vote, plan.shape_enabled, flags, shape)


def decide(plan: Plan, dose_measured: float, dose_limit: float, damaged: Optional[bool],
           label_status: Optional[str] = None, hits: Sequence[str] = (),
           contaminated: Optional[bool] = None) -> Tuple[str, List[str]]:
    """게이트 판정 (모델 연동): (경로, 사유 목록). 경로는 drum_mix 의 STRAIGHT | BYPASS | DECON 입니다.

    damaged: 외형 모델의 판정. None = 판정이 오지 않음 (on_no_result 에 따라 처리).
    contaminated: 겉면 오염 판정. None = 판정 없음 (오염으로 보지 않음).
    label_status: 라벨 판독 상태. divert_on 에 든 상태면 우회 터널로 보냅니다.

      파손 (또는 외형 판정 없음 + on_no_result = divert)  -> BYPASS (첫 분기)
      파손은 아니고 겉면 오염                              -> DECON  (둘째 분기)
      둘 다 아니고 선량 한도 초과 · 라벨 불일치            -> BYPASS
    """
    reasons, route = [], STRAIGHT
    if damaged:
        reasons.append("외형 이상 검출" + (f" ({', '.join(hits)})" if hits else ""))
        route = BYPASS
    elif damaged is None and plan.on_no_result == "divert":
        reasons.append("외형 판정 없음")
        route = BYPASS
    if contaminated:
        reasons.append("겉면 오염 검출")
        if route == STRAIGHT:
            route = DECON
    if dose_measured > dose_limit:
        reasons.append(f"선량 {dose_measured:.2f} > {dose_limit:g} mSv/h")
        if route == STRAIGHT:
            route = BYPASS
    if label_status in plan.label_divert_on:
        reasons.append(f"라벨 {label_status}")
        if route == STRAIGHT:
            route = BYPASS
    return route, reasons
