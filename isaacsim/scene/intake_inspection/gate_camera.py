"""반입 검사 D455 (게이트 · 입구 위 두 대): 설정 읽기, 장착 자세, 투영 계산, 드럼 옆면이 보이는 범위.

pxr · Isaac Sim 없이 import 할 수 있습니다 (numpy, PyYAML 만 사용). USD 에 다는 쪽은 gate_camera_usd.py.

좌표계
  센서 좌표 (D455 에셋의 /Root):  x 앞(보는 방향), y 왼쪽, z 위
  광학 좌표 (영상 처리 관례):      x 오른쪽, y 아래, z 앞   ->  optical = (-y, -z, x) of sensor
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
import os
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np
import yaml

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "gate_camera.yaml"
FACILITY_CONFIG = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"


CAMERA_NAMES = ("cam1", "entrance")
# 카메라 해상도를 설정 파일 대신 이 값으로 (conveyor_diverter/intake_line.sh). 예: "cam1=1280x800,entrance=1280x800"
# 가로 화각은 그대로 두고 세로 화각을 해상도의 가로세로 비에 맞춥니다 (정사각 픽셀). D455 는 sensor.resolution 과 같은 비여야 합니다.
RESOLUTION_ENV = "INTAKE_CAMERA_RESOLUTION"
# 렌더 해상도만 따로 (예: "cam1=1280x800"). 외형 판정 · 자르기 상자 · 내부 파라미터는 위의 해상도 (resolution) 그대로 쓰고,
# 렌더한 영상을 외형 장면에서는 그 해상도로 줄여 쓰며 라벨 장면은 렌더 해상도 그대로 읽습니다 (화각은 같고 픽셀만 많음).
# 800 x 500 렌더에서 라벨 판독이 드럼당 92 %, 장면당 52 % 로 떨어져 (2026-12-17) Cam1 라벨만 더 큰 영상으로 읽게 둡니다.
RENDER_ENV = "INTAKE_CAMERA_RENDER"


def _env_size(env: str, name: str) -> Optional[Tuple[int, int]]:
    for item in os.environ.get(env, "").split(","):
        if not item.strip():
            continue
        key, _, size = item.partition("=")
        try:
            width, height = (int(v) for v in size.lower().split("x"))
        except ValueError:
            raise ValueError(f"{env} 는 이름=가로x세로 를 쉼표로 이은 값입니다: {item.strip()!r}") from None
        if width <= 0 or height <= 0:
            raise ValueError(f"{env}: 해상도는 양수입니다: {item.strip()!r}")
        if key.strip() == name:
            return width, height
    return None


def resolution_override(name: str) -> Optional[Tuple[int, int]]:
    """환경 변수 INTAKE_CAMERA_RESOLUTION 에 이 카메라가 있으면 (가로, 세로), 없으면 None."""
    return _env_size(RESOLUTION_ENV, name)


def render_override(name: str) -> Optional[Tuple[int, int]]:
    """환경 변수 INTAKE_CAMERA_RENDER 에 이 카메라가 있으면 렌더 해상도 (가로, 세로), 없으면 None."""
    return _env_size(RENDER_ENV, name)


def with_render(spec: "GateCameraSpec") -> "GateCameraSpec":
    """INTAKE_CAMERA_RENDER 를 spec 에 적용 (가로세로 비가 같고 resolution 보다 작지 않아야 함)."""
    render = render_override(spec.name)
    if render is None or tuple(render) == tuple(spec.resolution):
        return spec
    width, height = spec.resolution
    if render[0] * height != render[1] * width or render[0] < width:
        raise ValueError(f"{spec.name}: {RENDER_ENV} {render[0]}x{render[1]} 는 resolution {width}x{height} 와 "
                         "가로세로 비가 같고 그보다 커야 합니다")
    return replace(spec, render_resolution=(int(render[0]), int(render[1])))


@dataclass(frozen=True)
class GateCameraSpec:
    name: str                               # 설정의 cameras 아래 이름 ("cam1", "entrance")
    model: str
    prim_path: str
    body: str                               # 본체를 그리는 방법: "simple" (상자 + 카메라 prim) | "asset" (NVIDIA 에셋) | "camera" (시설 카메라: 함체 + 카메라 prim, 받침 없음)
    asset_usd: Path                         # 절대 경로 (SCENE_DIR 기준으로 풀어 둠). body 가 asset 일 때만 씁니다
    color_camera_prim: str                  # 센서 prim 아래 상대 경로
    color_camera_offset: Tuple[float, float, float]
    focal_length_mm: float
    horizontal_aperture_mm: float
    vertical_aperture_mm: float
    resolution: Tuple[int, int]             # (width, height)
    position: Tuple[float, float, float]    # 센서 원점 (월드, m)
    look_at: Tuple[float, float, float]     # 검사 지점의 드럼 라벨 높이 (월드, m)
    gate_xy: Tuple[float, float]
    upstream_dir: Tuple[float, float]       # 게이트에서 입구를 향하는 단위 벡터 (xy)
    belt_z: float
    body_min: Tuple[float, float, float]    # D455 본체가 차지하는 상자 (센서 좌표: x 앞, y 왼쪽, z 위)
    body_max: Tuple[float, float, float]
    surface_upstream: float                 # 받침을 고정하는 면: 게이트 중심에서 입구 쪽으로 잰 위치 (면은 벨트 축에 수직)
    bracket_plate: Tuple[float, float, float]   # 면에 붙는 판 (두께, 폭, 높이)
    bracket_arm_radius: float
    bracket_ball_radius: float
    bracket_cradle: Tuple[float, float, float]  # 카메라 뒷면에 붙는 받이 (두께, 폭, 높이)
    bracket_stem_length: float              # 받이에서 볼 조인트 중심까지
    bracket_color: Tuple[float, float, float]
    captures: Tuple[Tuple[float, float], ...]   # 찍을 때 드럼 중심이 놓이는 벨트 위 위치들 (보는 지점 look_at 과 달라도 됨)
    drum_radius: float                      # 가장 넓은 곳 (바닥 이음부)
    drum_body_radius: float
    drum_height: float
    render_resolution: Optional[Tuple[int, int]] = None     # 렌더 해상도 (None = resolution). INTAKE_CAMERA_RENDER

    @property
    def render_size(self) -> Tuple[int, int]:
        """렌더 제품의 해상도. 외형 판정은 resolution 으로 줄여 씁니다."""
        return tuple(self.render_resolution or self.resolution)

    @property
    def sensor_prim_path(self) -> str:
        return f"{self.prim_path}/Sensor"

    @property
    def color_camera_path(self) -> str:
        return f"{self.sensor_prim_path}/{self.color_camera_prim}"

    @property
    def inspection_xy(self) -> Tuple[float, float]:
        """검사 지점에서 드럼 중심이 놓이는 벨트 위 위치."""
        return (self.look_at[0], self.look_at[1])


def load_spec(name: str = "cam1", config_path: Optional[Path] = None,
              facility_config_path: Optional[Path] = None) -> GateCameraSpec:
    """설정의 cameras.<name> 을 읽어 월드 좌표로 풉니다."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    if name not in cfg["cameras"]:
        raise KeyError(f"설정에 없는 카메라 {name!r}; {sorted(cfg['cameras'])} 중에서 고르세요")
    sensor, cam, drum, hardware = cfg["sensor"], cfg["cameras"][name], cfg["drum"], cfg["mount_hardware"]
    conveyors = fac["conveyors"]
    mainline = conveyors["intake_mainline"]
    gate = np.array(mainline["scanner_xy"], float)
    upstream = np.array(mainline["spawn_xy"], float) - gate
    upstream /= np.linalg.norm(upstream)
    right = np.array([upstream[1], -upstream[0]])           # 입구를 볼 때 오른쪽 (z 위 기준)
    belt_z = float(conveyors["surface_z_m"])

    if cam.get("facility_camera"):
        return with_render(_facility_camera_spec(name, cam, sensor, drum, hardware, fac, gate, upstream, belt_z))
    mount, look = cam["mount"], cam["look_at"]
    pos_xy = gate + upstream * float(mount["upstream_from_gate_m"]) + right * float(mount["lateral_from_belt_axis_m"])
    look_xy = gate + upstream * float(look["upstream_from_gate_m"])
    captures = tuple(tuple(float(v) for v in gate + upstream * float(d)) for d in cam["capture_upstream_from_gate_m"])
    if not captures:                                             # 찍는 위치는 보는 지점(look_at)과 달라도 됩니다
        raise ValueError(f"{name}: capture_upstream_from_gate_m 에 찍는 위치가 하나는 있어야 합니다")
    body = str(sensor.get("body", "simple"))
    if body not in ("simple", "asset"):
        raise ValueError(f"sensor.body 는 simple 또는 asset 입니다: {body!r}")
    resolution = resolution_override(name) or cam.get("resolution", sensor["resolution"])
    resolution = (int(resolution[0]), int(resolution[1]))
    base = sensor["resolution"]
    if resolution[0] * int(base[1]) != resolution[1] * int(base[0]):
        raise ValueError(f"{name}: resolution {list(resolution)} 의 가로세로 비가 sensor.resolution {list(base)} 과 달라 화각이 달라집니다")
    return GateCameraSpec(
        name=str(name),
        model=str(sensor["model"]),
        body=body,
        prim_path=str(cam["prim_path"]),
        asset_usd=(SCENE_DIR / sensor["asset_usd"]).resolve(),
        color_camera_prim=str(sensor["color_camera_prim"]),
        color_camera_offset=tuple(float(v) for v in sensor["color_camera_offset_m"]),
        focal_length_mm=float(sensor["focal_length_mm"]),
        horizontal_aperture_mm=float(sensor["horizontal_aperture_mm"]),
        vertical_aperture_mm=float(sensor["vertical_aperture_mm"]),
        resolution=resolution,
        position=(float(pos_xy[0]), float(pos_xy[1]), float(mount["height_m"])),
        look_at=(float(look_xy[0]), float(look_xy[1]), belt_z + float(look["height_above_belt_m"])),
        gate_xy=(float(gate[0]), float(gate[1])),
        upstream_dir=(float(upstream[0]), float(upstream[1])),
        belt_z=belt_z,
        body_min=tuple(float(v) for v in sensor["body_box_m"]["min"]),
        body_max=tuple(float(v) for v in sensor["body_box_m"]["max"]),
        surface_upstream=float(cam["mount"]["surface_upstream_from_gate_m"]),
        bracket_plate=tuple(float(v) for v in hardware["plate_m"]),
        bracket_arm_radius=float(hardware["arm_radius_m"]),
        bracket_ball_radius=float(hardware["ball_radius_m"]),
        bracket_cradle=tuple(float(v) for v in hardware["cradle_m"]),
        bracket_stem_length=float(hardware["stem_length_m"]),
        bracket_color=tuple(float(v) for v in hardware["color_rgb"]),
        captures=captures,
        drum_radius=float(drum["radius_m"]),
        drum_body_radius=float(drum["body_radius_m"]),
        drum_height=float(drum["height_m"]),
    )


@dataclass(frozen=True)
class GateStructure:
    """옮겨 세운 스캐너 게이트 (기둥 둘, 상판, 띠). 상자는 (이름, 중심, 크기, 재질을 물려받을 시설 prim) 입니다."""
    prim_path: str
    source_prims: Tuple[str, ...]           # 이 라인의 USD 에서 끄는 시설 prim (원래 게이트)
    center_xy: Tuple[float, float]          # 게이트 구조물 중심 (월드)
    yaw_deg: float                          # 벨트 진행 방향의 방위 (상자의 x 축)
    upstream_face: float                    # 상판의 입구 쪽 면: 기준점에서 입구 쪽으로 잰 위치
    top_bottom_z: float
    top_top_z: float
    post_inner: float                       # 벨트 축에서 기둥 안쪽 면까지
    boxes: Tuple[Tuple[str, Tuple[float, float, float], Tuple[float, float, float], str], ...]


def load_gate_structure(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None) -> GateStructure:
    """설정의 gate_structure 를 월드 좌표로 풉니다. 드럼이 상판 아래로 지나갈 수 있는지도 확인합니다."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    g, conveyors = cfg["gate_structure"], fac["conveyors"]
    mainline = conveyors["intake_mainline"]
    gate = np.array(mainline["scanner_xy"], float)
    upstream = np.array(mainline["spawn_xy"], float) - gate
    upstream /= np.linalg.norm(upstream)
    right = np.array([upstream[1], -upstream[0]])
    shift = float(g["shift_downstream_m"])
    center = gate - upstream * shift
    lateral, (post_x, post_y), post_h = float(g["post_lateral_m"]), [float(v) for v in g["post_section_m"]], float(g["post_height_m"])
    top, top_z, trim = [float(v) for v in g["top_m"]], float(g["top_center_height_m"]), [float(v) for v in g["trim_m"]]
    bottom, top_top = top_z - top[2] / 2.0, top_z + top[2] / 2.0
    drum_top = float(conveyors["surface_z_m"]) + float(cfg["drum"]["height_m"])
    if bottom - drum_top < float(g["drum_clearance_m"]):
        raise ValueError(f"gate_structure: 상판 아래({bottom:.2f} m)와 드럼 위 끝({drum_top:.2f} m) 사이가 "
                         f"{g['drum_clearance_m']} m 보다 좁습니다")
    if not bottom < post_h <= top_top + 1e-9:
        raise ValueError("gate_structure: 기둥 위 끝이 상판 높이 안에 있어야 합니다")
    if lateral - post_y / 2.0 < float(conveyors["belt_width_m"]) / 2.0:
        raise ValueError("gate_structure: 기둥이 벨트 위에 걸칩니다")
    src = g["source_prims"]

    def at(side: float, z: float) -> Tuple[float, float, float]:
        xy = center + right * side
        return (float(xy[0]), float(xy[1]), float(z))

    boxes = (
        ("PostN", at(lateral, post_h / 2.0), (post_x, post_y, post_h), str(src["post_north"])),
        ("PostS", at(-lateral, post_h / 2.0), (post_x, post_y, post_h), str(src["post_south"])),
        ("Top", at(0.0, top_z), tuple(top), str(src["top"])),
        ("HazardTrim", at(0.0, top_top + trim[2] / 2.0 - 0.02), tuple(trim), str(src["trim"])),
    )
    return GateStructure(prim_path=str(g["prim_path"]), source_prims=tuple(str(v) for v in src.values()),
                         center_xy=(float(center[0]), float(center[1])),
                         yaw_deg=math.degrees(math.atan2(-upstream[1], -upstream[0])),
                         upstream_face=-shift + top[0] / 2.0, top_bottom_z=bottom, top_top_z=top_top,
                         post_inner=lateral - post_y / 2.0, boxes=boxes)


def _facility_camera_spec(name, cam, sensor, drum, hardware, fac, gate, upstream, belt_z) -> GateCameraSpec:
    """시설 설정의 카메라(vision_cameras.<facility_camera>)를 광학계와 자세 그대로, 보는 지점만 상류로 옮겨 답니다."""
    key = str(cam["facility_camera"])
    if key not in fac.get("vision_cameras", {}):
        raise KeyError(f"{name}: facility_zones.yaml 의 vision_cameras 에 {key!r} 가 없습니다")
    src = fac["vision_cameras"][key]
    position, look_at = np.array(src["position_xyz"], float), np.array(src["look_at_xyz"], float)
    width, height = resolution_override(name) or (int(src["resolution"][0]), int(src["resolution"][1]))
    look_xy = gate + upstream * float(cam["look_at_upstream_from_gate_m"])
    shift = look_xy - look_at[:2]                               # 자세를 통째로 옮기는 양 (xy)
    captures = tuple(tuple(float(v) for v in gate + upstream * float(d)) for d in cam["capture_upstream_from_gate_m"])
    if not captures or np.linalg.norm(np.array(captures[0]) - look_xy) > 1e-9:
        raise ValueError(f"{name}: capture_upstream_from_gate_m 의 첫 값은 look_at_upstream_from_gate_m 과 같아야 합니다")
    housing = [float(v) for v in cam.get("housing_m", (0.14, 0.16, 0.14))]
    aperture = float(src["horizontal_aperture_mm"])
    return GateCameraSpec(
        name=str(name),
        model=f"facility {key}",
        body="camera",
        prim_path=str(cam["prim_path"]),
        asset_usd=(SCENE_DIR / sensor["asset_usd"]).resolve(),
        color_camera_prim="Camera",
        color_camera_offset=(0.0, 0.0, 0.0),
        focal_length_mm=float(src["focal_length_mm"]),
        horizontal_aperture_mm=aperture,
        vertical_aperture_mm=aperture * height / width,
        resolution=(width, height),
        position=(float(position[0] + shift[0]), float(position[1] + shift[1]), float(position[2])),
        look_at=(float(look_xy[0]), float(look_xy[1]), float(look_at[2])),
        gate_xy=(float(gate[0]), float(gate[1])),
        upstream_dir=(float(upstream[0]), float(upstream[1])),
        belt_z=belt_z,
        body_min=(-housing[0], -housing[1] / 2.0, -housing[2] / 2.0),
        body_max=(0.0, housing[1] / 2.0, housing[2] / 2.0),
        surface_upstream=float(cam["look_at_upstream_from_gate_m"]),
        bracket_plate=tuple(float(v) for v in hardware["plate_m"]),
        bracket_arm_radius=float(hardware["arm_radius_m"]),
        bracket_ball_radius=float(hardware["ball_radius_m"]),
        bracket_cradle=tuple(float(v) for v in hardware["cradle_m"]),
        bracket_stem_length=float(hardware["stem_length_m"]),
        bracket_color=tuple(float(v) for v in hardware["color_rgb"]),
        captures=captures,
        drum_radius=float(drum["radius_m"]),
        drum_body_radius=float(drum["body_radius_m"]),
        drum_height=float(drum["height_m"]),
    )


@dataclass(frozen=True)
class InspectionLight:
    """검사 조명 하나 (월드 좌표). 판 조명이 aim 방향으로 비추고, 판의 가로(width)는 along 방향입니다."""
    name: str
    position: Tuple[float, float, float]
    aim: Tuple[float, float, float]                  # 빛이 나가는 방향 (단위 벡터)
    along: Tuple[float, float, float]                # 판의 width 방향 (벨트 방향을 aim 에 수직으로 맞춘 것)
    size: Tuple[float, float]                        # width (along), height
    intensity: float
    color: Tuple[float, float, float]
    fixture: bool


def load_lighting(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None) -> Tuple[str, Tuple[InspectionLight, ...]]:
    """설정의 lighting 을 월드 좌표로 풉니다. (prim 경로, 조명들). 끄면 조명이 없습니다."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    light_cfg = cfg.get("lighting") or {}
    prim_path = str(light_cfg.get("prim_path", "/World/Facility/Equipment/IntakeInspectionLights"))
    if not light_cfg.get("enabled", False):
        return prim_path, ()
    mainline = fac["conveyors"]["intake_mainline"]
    gate = np.array(mainline["scanner_xy"], float)
    upstream = np.array(mainline["spawn_xy"], float) - gate
    upstream /= np.linalg.norm(upstream)
    right = np.array([upstream[1], -upstream[0]])
    belt_z = float(fac["conveyors"]["surface_z_m"])
    color = tuple(float(v) for v in light_cfg.get("color_rgb", (1.0, 1.0, 1.0)))

    def at(d: Dict, z: float) -> np.ndarray:
        xy = gate + upstream * float(d["upstream_from_gate_m"]) + right * float(d.get("lateral_from_belt_axis_m", 0.0))
        return np.array((xy[0], xy[1], z))

    lights = []
    for name, d in (light_cfg.get("lights") or {}).items():
        pos = at(d, float(d["height_m"]))
        if d.get("look_at"):
            target = at(d["look_at"], belt_z + float(d["look_at"]["height_above_belt_m"]))
            aim = target - pos
        else:
            aim = np.array((0.0, 0.0, -1.0))
        aim /= np.linalg.norm(aim)
        belt = np.array((-upstream[0], -upstream[1], 0.0))                 # 하류 방향
        along = belt - aim * float(belt @ aim)
        if np.linalg.norm(along) < 1e-6:
            raise ValueError(f"lighting.{name}: 벨트 방향을 똑바로 비추는 조명은 판 방향을 정할 수 없습니다")
        along /= np.linalg.norm(along)
        size = tuple(float(v) for v in d["size_m"])
        if len(size) != 2 or min(size) <= 0.0 or float(d["intensity"]) <= 0.0:
            raise ValueError(f"lighting.{name}: size_m 은 양수 두 개, intensity 는 양수")
        lights.append(InspectionLight(name=str(name), position=tuple(float(v) for v in pos), aim=tuple(float(v) for v in aim),
                                      along=tuple(float(v) for v in along), size=size, intensity=float(d["intensity"]),
                                      color=color, fixture=bool(d.get("fixture", False))))
    return prim_path, tuple(lights)


def load_specs(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None) -> Dict[str, GateCameraSpec]:
    """설정에 있는 카메라 전부 {이름: spec}."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    return {name: load_spec(name, config_path, facility_config_path) for name in cfg["cameras"]}


def sensor_matrix(spec: GateCameraSpec) -> np.ndarray:
    """world_from_sensor 4x4 (열 벡터 관례). 센서 x 축이 look_at 을 향하고 z 축이 위를 향합니다."""
    pos = np.array(spec.position, float)
    forward = np.array(spec.look_at, float) - pos
    forward /= np.linalg.norm(forward)
    left = np.cross([0.0, 0.0, 1.0], forward)
    if np.linalg.norm(left) < 1e-6:
        raise ValueError("look_at 이 센서 바로 위/아래입니다: 수평 방향이 정해지지 않습니다")
    left /= np.linalg.norm(left)
    up = np.cross(forward, left)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = forward, left, up, pos
    return m


def body_corners(spec: GateCameraSpec) -> np.ndarray:
    """D455 본체 상자의 꼭짓점 8 개 (월드)."""
    lo, hi = spec.body_min, spec.body_max
    local = np.array([[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    return (sensor_matrix(spec) @ local.T).T[:, :3]


def surface_distance(spec: GateCameraSpec, points_world) -> np.ndarray:
    """받침을 고정하는 면에서 점까지의 거리 (m). 양수 = 카메라가 있는 쪽, 음수 = 면 안쪽(기둥 · 벽 속)."""
    pts = np.atleast_2d(np.asarray(points_world, float))
    along = (pts[:, :2] - np.array(spec.gate_xy)) @ np.array(spec.upstream_dir)
    own = (np.array(spec.position[:2]) - np.array(spec.gate_xy)) @ np.array(spec.upstream_dir)
    side = 1.0 if own >= spec.surface_upstream else -1.0
    return (along - spec.surface_upstream) * side


def bracket_parts(spec: GateCameraSpec) -> Dict[str, Dict]:
    """받침의 부품 형상 (월드 좌표). 기둥 · 벽에서 카메라까지 차례로:

      plate   면에 붙는 판            center, size(두께, 폭, 높이), yaw_deg (두께 방향이 면의 법선)
      arm     판에서 볼까지의 봉       start, end, radius (면에 수직)
      ball    볼 조인트               center, radius (여기서 카메라 방향을 맞춥니다)
      stem    볼에서 받이까지의 봉     start, end, radius (카메라 축과 나란함)
      cradle  카메라 뒷면에 붙는 받이  center, size(두께, 폭, 높이) 는 센서 좌표, matrix 는 world_from_sensor

    카메라 본체는 받이의 앞면에 닿기만 하고 어느 부품과도 겹치지 않습니다.
    """
    m = sensor_matrix(spec)
    back = spec.body_min[0]                                     # 본체 뒷면의 센서 좌표 x
    y_mid, z_mid = (spec.body_min[1] + spec.body_max[1]) / 2.0, (spec.body_min[2] + spec.body_max[2]) / 2.0
    cradle_t = spec.bracket_cradle[0]
    cradle_center = (back - cradle_t / 2.0, y_mid, z_mid)
    stem_start_local = np.array([back - cradle_t, y_mid, z_mid, 1.0])
    ball_local = np.array([back - cradle_t - spec.bracket_stem_length, y_mid, z_mid, 1.0])
    ball = (m @ ball_local)[:3]
    gap = float(surface_distance(spec, ball)[0])
    up = np.array(spec.upstream_dir)
    own = (np.array(spec.position[:2]) - np.array(spec.gate_xy)) @ up
    normal = np.array([*(up * (1.0 if own >= spec.surface_upstream else -1.0)), 0.0])   # 면에서 카메라 쪽으로
    foot = ball - normal * gap                                  # 볼을 면에 내린 발
    plate_t = spec.bracket_plate[0]
    return dict(
        plate=dict(center=tuple(foot + normal * plate_t / 2.0), size=spec.bracket_plate,
                   yaw_deg=math.degrees(math.atan2(normal[1], normal[0]))),
        arm=dict(start=tuple(foot + normal * plate_t), end=tuple(ball), radius=spec.bracket_arm_radius),
        ball=dict(center=tuple(ball), radius=spec.bracket_ball_radius),
        stem=dict(start=tuple(ball), end=tuple((m @ stem_start_local)[:3]), radius=spec.bracket_arm_radius),
        cradle=dict(center=cradle_center, size=spec.bracket_cradle, matrix=m),
    )


def optical_matrix(spec: GateCameraSpec) -> np.ndarray:
    """world_from_optical 4x4: 컬러 카메라의 광학 좌표 (x 오른쪽, y 아래, z 앞)."""
    sensor = sensor_matrix(spec)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = -sensor[:3, 1], -sensor[:3, 2], sensor[:3, 0]
    m[:3, 3] = (sensor @ np.array([*spec.color_camera_offset, 1.0]))[:3]
    return m


def intrinsics(spec: GateCameraSpec) -> Tuple[float, float, float, float]:
    """(fx, fy, cx, cy) 픽셀 단위."""
    width, height = spec.resolution
    fx = spec.focal_length_mm / spec.horizontal_aperture_mm * width
    fy = spec.focal_length_mm / spec.vertical_aperture_mm * height
    return fx, fy, width / 2.0, height / 2.0


def field_of_view_deg(spec: GateCameraSpec) -> Tuple[float, float]:
    return (
        math.degrees(2.0 * math.atan(spec.horizontal_aperture_mm / (2.0 * spec.focal_length_mm))),
        math.degrees(2.0 * math.atan(spec.vertical_aperture_mm / (2.0 * spec.focal_length_mm))),
    )


def project(spec: GateCameraSpec, points_world) -> Tuple[np.ndarray, np.ndarray]:
    """월드 점 N x 3 -> (픽셀 N x 2, 영상 평면까지 거리 N). 거리가 0 이하인 점은 카메라 뒤입니다."""
    pts = np.atleast_2d(np.asarray(points_world, float))
    local = (np.linalg.inv(optical_matrix(spec)) @ np.c_[pts, np.ones(len(pts))].T).T[:, :3]
    fx, fy, cx, cy = intrinsics(spec)
    z = local[:, 2]
    safe = np.where(np.abs(z) < 1e-9, 1e-9, z)
    return np.c_[cx + fx * local[:, 0] / safe, cy + fy * local[:, 1] / safe], z


def depth_to_points(spec: GateCameraSpec, depth) -> np.ndarray:
    """깊이 영상 (H x W, 영상 평면까지 거리 m) -> 광학 좌표 점 맵 H x W x 3. 깊이가 없는 픽셀(0, inf, nan)은 0.

    RGB 와 픽셀이 맞는 점 맵이라 models.CFM 의 xyz 입력으로 그대로 쓸 수 있습니다.
    """
    z = np.asarray(depth, np.float32)
    valid = np.isfinite(z) & (z > 0.0)
    z = np.where(valid, z, 0.0)
    fx, fy, cx, cy = intrinsics(spec)
    v, u = np.mgrid[0:z.shape[0], 0:z.shape[1]].astype(np.float32)
    # 픽셀 (u, v) 는 그 픽셀의 중심을 가리키므로 0.5 를 더합니다.
    xyz = np.stack([(u + 0.5 - cx) / fx * z, (v + 0.5 - cy) / fy * z, z], -1)
    return np.where(valid[..., None], xyz, 0.0).astype(np.float32)


def drum_outline(spec: GateCameraSpec, center_xy=None, samples: int = 72) -> np.ndarray:
    """벨트 위에 선 드럼의 위 · 아래 테두리 점 (월드, 2*samples x 3). 기본 위치는 검사 지점."""
    cx, cy = center_xy if center_xy is not None else spec.inspection_xy
    theta = np.linspace(0.0, 2.0 * math.pi, samples, endpoint=False)
    ring = np.c_[cx + spec.drum_radius * np.cos(theta), cy + spec.drum_radius * np.sin(theta)]
    return np.concatenate([np.c_[ring, np.full(samples, z)] for z in (spec.belt_z, spec.belt_z + spec.drum_height)])


def drum_pixel_box(spec: GateCameraSpec, center_xy=None) -> Tuple[float, float, float, float]:
    """드럼이 영상에서 차지하는 범위 (u_min, v_min, u_max, v_max)."""
    pixels, _ = project(spec, drum_outline(spec, center_xy))
    return (float(pixels[:, 0].min()), float(pixels[:, 1].min()), float(pixels[:, 0].max()), float(pixels[:, 1].max()))


def drum_facing_point(spec: GateCameraSpec, center_xy=None) -> np.ndarray:
    """드럼 몸체에서 카메라 쪽을 향한 점 (라벨 높이, 월드). 깊이 값이 맞는지 확인할 때 씁니다."""
    cx, cy = center_xy if center_xy is not None else spec.inspection_xy
    eye = optical_matrix(spec)[:3, 3]
    toward = np.array([eye[0] - cx, eye[1] - cy])
    toward /= np.linalg.norm(toward)
    return np.array([cx + spec.drum_body_radius * toward[0], cy + spec.drum_body_radius * toward[1], spec.look_at[2]])


def camera_azimuth_deg(spec: GateCameraSpec, center_xy=None) -> float:
    """드럼 중심에서 본 카메라의 방위 (도, 월드 +X 기준 반시계)."""
    cx, cy = center_xy if center_xy is not None else spec.inspection_xy
    eye = optical_matrix(spec)[:3, 3]
    return math.degrees(math.atan2(eye[1] - cy, eye[0] - cx))


def side_incidence_deg(spec: GateCameraSpec, azimuth_deg, center_xy=None,
                       heights: Sequence[float] = (0.15, 0.44, 0.75), margin_px: float = 20.0) -> np.ndarray:
    """드럼 옆면의 방위별 입사각 (도). 0 = 정면으로 봄, 90 = 스치듯 봄, 그 이상이거나 화면 밖이면 보이지 않음(180).

    heights 는 벨트 위 높이들이고, 그중 가장 나쁜(큰) 값을 돌려줍니다. 방위는 월드 기준입니다.
    """
    cx, cy = center_xy if center_xy is not None else spec.inspection_xy
    az = np.radians(np.atleast_1d(np.asarray(azimuth_deg, float)))
    normal = np.c_[np.cos(az), np.sin(az), np.zeros(len(az))]
    eye = optical_matrix(spec)[:3, 3]
    width, height = spec.resolution
    worst = np.zeros(len(az))
    for h in heights:
        points = np.c_[cx + spec.drum_body_radius * normal[:, 0], cy + spec.drum_body_radius * normal[:, 1],
                       np.full(len(az), spec.belt_z + h)]
        view = eye - points
        cosine = np.einsum("ij,ij->i", normal, view) / np.linalg.norm(view, axis=1)
        pixels, distance = project(spec, points)
        inside = ((distance > 0.0) & (pixels[:, 0] >= margin_px) & (pixels[:, 0] <= width - margin_px)
                  & (pixels[:, 1] >= margin_px) & (pixels[:, 1] <= height - margin_px))
        angle = np.where(inside & (cosine > 0.0), np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))), 180.0)
        worst = np.maximum(worst, angle)
    return worst


def side_coverage(specs: Sequence[GateCameraSpec], step_deg: float = 2.0):
    """모든 카메라 · 모든 촬영 위치를 합쳤을 때 방위별로 가장 좋은(작은) 입사각. (방위 배열, 입사각 배열) 을 돌려줍니다."""
    azimuth = np.arange(0.0, 360.0, step_deg)
    best = np.full(len(azimuth), 180.0)
    for spec in specs:
        for xy in spec.captures:
            best = np.minimum(best, side_incidence_deg(spec, azimuth, xy))
    return azimuth, best


def blind_ranges(azimuth, incidence, limit_deg: float = 80.0):
    """입사각이 limit 를 넘는(사실상 안 보이는) 방위 구간들 [(시작, 끝), ...]. 360 도를 넘어 이어지는 구간은 합칩니다."""
    azimuth, bad = np.asarray(azimuth, float), np.asarray(incidence, float) > limit_deg
    if bad.all():
        return [(0.0, 360.0)]
    if not bad.any():
        return []
    step = float(azimuth[1] - azimuth[0])
    start = int(np.argmin(bad))                               # 보이는 방위에서 시작해 한 바퀴
    order = np.r_[np.arange(start, len(bad)), np.arange(0, start)]
    runs, current = [], None
    for index in order:
        if bad[index]:
            current = [azimuth[index], azimuth[index]] if current is None else [current[0], azimuth[index]]
        elif current is not None:
            runs.append(current)
            current = None
    if current is not None:
        runs.append(current)
    return [(float(a), float((b + step) % 360.0)) for a, b in runs]
