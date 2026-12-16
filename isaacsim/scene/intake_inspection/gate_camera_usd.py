"""반입 검사 D455 (게이트 · 입구 위)를 USD 스테이지에 달고, 그 컬러 카메라에서 영상을 읽습니다.

  attach_gate_structure(stage)            스캐너 게이트를 설정(gate_structure)대로 옮겨 세웁니다 (시설의 게이트 prim 은 끔).
  attach_gate_camera(stage, spec)         열려 있는 스테이지에 D455 한 대와 받침을 답니다 (시설 실행기에 붙일 때도 이 함수).
  write_overlay(facility_usd, out, specs) 내보낸 시설 USD 위에 옮긴 게이트와 D455 들만 얹은 USD 를 씁니다 (시설 USD 는 건드리지 않음).
  GateCameraStream(spec)                 컬러 + 깊이 프레임을 numpy 로 돌려줍니다 (Isaac Sim 실행 중에만).

pxr 가 필요하므로 Isaac Sim 파이썬에서만 import 합니다. 계산만 필요하면 gate_camera.py 를 씁니다.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Dict, Iterable, Optional, Union

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

try:  # Isaac Sim 밖의 순수 USD 에는 없습니다. 없으면 PhysX 스키마 제거만 건너뜁니다.
    from pxr import PhysxSchema
except ImportError:  # pragma: no cover
    PhysxSchema = None

from .gate_camera import GateCameraSpec, GateStructure, bracket_parts, load_gate_structure, load_lighting, sensor_matrix


def _asset_reference(spec: GateCameraSpec, stage) -> str:
    """에셋 경로를 스테이지 파일 기준 상대 경로로. 파일이 없는(메모리) 스테이지면 절대 경로."""
    if not spec.asset_usd.is_file():
        raise FileNotFoundError(
            f"D455 에셋이 없습니다: {spec.asset_usd}\n"
            "  ~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py 로 받으세요."
        )
    real = stage.GetEditTarget().GetLayer().realPath
    if not real:
        return str(spec.asset_usd)
    return os.path.relpath(spec.asset_usd, Path(real).parent)


def _matrix(m: np.ndarray) -> Gf.Matrix4d:
    """numpy (열 벡터 관례) -> Gf.Matrix4d (행 벡터 관례)."""
    return Gf.Matrix4d(*np.asarray(m, float).T.reshape(-1).tolist())


def _segment_matrix(start, end) -> np.ndarray:
    """z 축이 start -> end 를 향하고 원점이 그 가운데인 world_from_local (원기둥 · 봉을 놓을 때)."""
    start, end = np.asarray(start, float), np.asarray(end, float)
    z = end - start
    z /= np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    if np.linalg.norm(x) < 1e-6:
        x = np.array([1.0, 0.0, 0.0])
    x /= np.linalg.norm(x)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, np.cross(z, x), z, (start + end) / 2.0
    return m


def _build_bracket(stage, path: str, spec: GateCameraSpec) -> None:
    """받침: 면에 붙는 판 -> 봉 -> 볼 조인트 -> 봉 -> 카메라 뒷면 받이 (gate_camera.bracket_parts 의 형상 그대로).

    보이기만 하는 형상입니다 (충돌체 없음). 카메라 본체는 받이 앞면에 닿기만 하고 어느 부품과도 겹치지 않습니다.
    """
    stage.RemovePrim(path)
    UsdGeom.Xform.Define(stage, path)
    parts = bracket_parts(spec)
    color = [Gf.Vec3f(*spec.bracket_color)]

    def place(prim, matrix):
        xform = UsdGeom.Xformable(prim)
        xform.ClearXformOpOrder()
        xform.AddTransformOp().Set(_matrix(matrix))

    def box(name, matrix, size):
        cube = UsdGeom.Cube.Define(stage, f"{path}/{name}")
        cube.CreateSizeAttr(1.0)
        cube.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        cube.CreateDisplayColorAttr(color)
        place(cube.GetPrim(), np.asarray(matrix, float) @ np.diag([*size, 1.0]))

    def rod(name, part):
        cylinder = UsdGeom.Cylinder.Define(stage, f"{path}/{name}")
        length = float(np.linalg.norm(np.subtract(part["end"], part["start"])))
        cylinder.CreateAxisAttr(UsdGeom.Tokens.z)
        cylinder.CreateRadiusAttr(part["radius"])
        cylinder.CreateHeightAttr(length)
        cylinder.CreateExtentAttr([Gf.Vec3f(-part["radius"], -part["radius"], -length / 2.0),
                                   Gf.Vec3f(part["radius"], part["radius"], length / 2.0)])
        cylinder.CreateDisplayColorAttr(color)
        place(cylinder.GetPrim(), _segment_matrix(part["start"], part["end"]))

    plate = parts["plate"]
    yaw = math.radians(plate["yaw_deg"])
    plate_m = np.eye(4)
    plate_m[:3, 0], plate_m[:3, 1] = (math.cos(yaw), math.sin(yaw), 0.0), (-math.sin(yaw), math.cos(yaw), 0.0)
    plate_m[:3, 3] = plate["center"]
    box("Plate", plate_m, plate["size"])
    # 판을 면에 조이는 볼트 머리 네 개
    t, w, h = plate["size"]
    for k, (sy, sz) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):
        offset = np.eye(4)
        offset[:3, 3] = (t / 2.0 + 0.0015, sy * (w / 2.0 - 0.012), sz * (h / 2.0 - 0.012))
        box(f"Bolt_{k}", plate_m @ offset, (0.003, 0.009, 0.009))
    rod("Arm", parts["arm"])
    ball = UsdGeom.Sphere.Define(stage, f"{path}/Ball")
    ball.CreateRadiusAttr(parts["ball"]["radius"])
    ball.CreateExtentAttr([Gf.Vec3f(-parts["ball"]["radius"]), Gf.Vec3f(parts["ball"]["radius"])])
    ball.CreateDisplayColorAttr(color)
    ball_m = np.eye(4)
    ball_m[:3, 3] = parts["ball"]["center"]
    place(ball.GetPrim(), ball_m)
    rod("Stem", parts["stem"])
    cradle = parts["cradle"]
    local = np.eye(4)
    local[:3, 3] = cradle["center"]
    box("Cradle", cradle["matrix"] @ local, cradle["size"])


LENS_MARKS = ((0.0475, 0.0045), (0.019, 0.0035), (-0.0115, 0.004), (-0.0475, 0.0045))   # (센서 y, 반지름): IR, 투광기, 컬러, IR


def _build_simple_body(stage, spec: GateCameraSpec) -> None:
    """NVIDIA 에셋 대신: 본체 상자 + 앞 유리 + 렌즈 자리 표시 + 컬러 카메라 prim 하나. 물리 스키마는 없습니다.

    prim 이름은 에셋과 같게 둡니다 (<Sensor>/RSD455/<컬러 카메라>), 그래서 spec.color_camera_path 가 그대로입니다.
    """
    body_path = f"{spec.sensor_prim_path}/{spec.color_camera_prim.split('/')[0]}"
    UsdGeom.Xform.Define(stage, body_path)
    lo, hi = np.array(spec.body_min, float), np.array(spec.body_max, float)

    def box(name, center, size, color):
        cube = UsdGeom.Cube.Define(stage, f"{body_path}/{name}")
        cube.CreateSizeAttr(1.0)
        cube.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        m = np.eye(4)
        m[:3, :3] = np.diag(size)
        m[:3, 3] = center
        UsdGeom.Xformable(cube).AddTransformOp().Set(_matrix(m))

    glass = 0.001
    size = hi - lo
    box("Case", (lo + hi) / 2.0 - [glass / 2.0, 0.0, 0.0], size - [glass, 0.0, 0.0], (0.62, 0.63, 0.65))
    box("Glass", (hi[0] - glass / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0), (glass, size[1] - 0.008, size[2] - 0.006),
        (0.02, 0.02, 0.025))
    for k, (y, radius) in enumerate(LENS_MARKS):                 # 유리 면과 같은 높이의 얇은 원판 (카메라 앞을 가리지 않음)
        disc = UsdGeom.Cylinder.Define(stage, f"{body_path}/Lens_{k}")
        disc.CreateAxisAttr("X")
        disc.CreateRadiusAttr(radius)
        disc.CreateHeightAttr(0.0004)
        disc.CreateExtentAttr([Gf.Vec3f(-0.0002, -radius, -radius), Gf.Vec3f(0.0002, radius, radius)])
        disc.CreateDisplayColorAttr([Gf.Vec3f(0.10, 0.11, 0.16)])
        UsdGeom.Xformable(disc).AddTranslateOp().Set(Gf.Vec3d(hi[0] - 0.0002, y, 0.0))

    _define_camera(stage, spec)


def _define_camera(stage, spec: GateCameraSpec) -> None:
    """spec 의 광학계로 카메라 prim 을 센서 좌표에 맞춰 만듭니다."""
    camera = UsdGeom.Camera.Define(stage, spec.color_camera_path)
    camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    camera.CreateFocalLengthAttr(spec.focal_length_mm)
    camera.CreateHorizontalApertureAttr(spec.horizontal_aperture_mm)
    camera.CreateVerticalApertureAttr(spec.vertical_aperture_mm)
    camera.CreateFStopAttr(0.0)                                  # 심도 흐림 없음
    camera.CreateClippingRangeAttr(Gf.Vec2f(0.02, 100.0))
    # USD 카메라는 -Z 를 보고 +Y 가 위입니다. 센서 좌표(x 앞, y 왼쪽, z 위)에 맞춰 놓습니다.
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2] = (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0)
    m[:3, 3] = spec.color_camera_offset
    UsdGeom.Xformable(camera).AddTransformOp().Set(_matrix(m))


def _build_facility_camera(stage, spec: GateCameraSpec) -> None:
    """시설 카메라(body = "camera"): 카메라 prim 과 그 뒤의 함체, 바닥에서 올라온 기둥. 받침 · 물리 스키마는 없습니다."""
    lo, hi = np.array(spec.body_min, float), np.array(spec.body_max, float)
    housing = UsdGeom.Cube.Define(stage, f"{spec.sensor_prim_path}/Housing")
    housing.CreateSizeAttr(1.0)
    housing.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
    housing.CreateDisplayColorAttr([Gf.Vec3f(0.10, 0.10, 0.11)])
    m = np.eye(4)
    m[:3, :3] = np.diag(hi - lo)
    m[:3, 3] = (lo + hi) / 2.0 - [0.01, 0.0, 0.0]               # 렌즈보다 1 cm 뒤 (카메라 앞을 가리지 않게)
    UsdGeom.Xformable(housing).AddTransformOp().Set(_matrix(m))
    _define_camera(stage, spec)
    # 기둥: 함체 뒤쪽 아래에서 바닥까지 (월드 좌표, 카메라 루트 아래)
    back = (sensor_matrix(spec) @ np.array([lo[0] / 2.0, 0.0, lo[2], 1.0]))[:3]
    post = UsdGeom.Cylinder.Define(stage, f"{spec.prim_path}/Post")
    post.CreateAxisAttr("Z")
    post.CreateRadiusAttr(0.025)
    post.CreateHeightAttr(float(back[2]))
    post.CreateExtentAttr([Gf.Vec3f(-0.025, -0.025, -float(back[2]) / 2.0), Gf.Vec3f(0.025, 0.025, float(back[2]) / 2.0)])
    post.CreateDisplayColorAttr([Gf.Vec3f(0.18, 0.18, 0.19)])
    UsdGeom.Xformable(post).AddTranslateOp().Set(Gf.Vec3d(float(back[0]), float(back[1]), float(back[2]) / 2.0))


def attach_gate_camera(stage, spec: GateCameraSpec) -> str:
    """D455 한 대를 spec 의 자리에 답니다. 컬러 카메라 prim 경로를 돌려줍니다.

    spec.body 가 "simple" 이면 상자 형상과 카메라 prim 하나만 만듭니다. "asset" 이면 NVIDIA 에셋을 불러옵니다:
    에셋의 RSD455 는 강체로 저장돼 있어서 그대로 두면 재생할 때 떨어지므로, 강체 · 질량 스키마를 떼고 IMU 를 끕니다
    (doosan_p3020 손목 카메라와 같은 처리).
    """
    root = UsdGeom.Xform.Define(stage, spec.prim_path)

    sensor = stage.DefinePrim(spec.sensor_prim_path, "Xform")
    xform = UsdGeom.Xformable(sensor)
    xform.ClearXformOpOrder()
    xform.AddTransformOp().Set(_matrix(sensor_matrix(spec)))
    if spec.body == "camera":                                   # 시설 카메라 (Cam1): D455 본체 · 받침 없이
        _build_facility_camera(stage, spec)
        return spec.color_camera_path
    if spec.body == "asset":
        sensor.GetPayloads().ClearPayloads()
        sensor.GetPayloads().AddPayload(_asset_reference(spec, stage))
        body = sensor.GetChild("RSD455")
        if body:
            body.RemoveAPI(UsdPhysics.RigidBodyAPI)
            body.RemoveAPI(UsdPhysics.MassAPI)
            if PhysxSchema is not None:
                body.RemoveAPI(PhysxSchema.PhysxRigidBodyAPI)
            imu = body.GetChild("Imu_Sensor")
            if imu:
                imu.SetActive(False)
    else:
        _build_simple_body(stage, spec)

    _build_bracket(stage, f"{root.GetPath()}/Bracket", spec)

    camera = stage.GetPrimAtPath(spec.color_camera_path)
    if not camera or not camera.IsA(UsdGeom.Camera):
        raise RuntimeError(f"D455 컬러 카메라 prim 이 없습니다: {spec.color_camera_path}")
    return spec.color_camera_path


def attach_gate_structure(stage, gate: Optional[GateStructure] = None) -> str:
    """스캐너 게이트를 옮겨 세웁니다: 시설의 게이트 prim 은 지금 편집 레이어에서만 끄고, 같은 재질로 새 게이트를 만듭니다.

    시설 USD 파일은 바꾸지 않습니다. 새 게이트는 충돌체가 없는 보이는 형상입니다 (시설의 게이트와 같음).
    """
    gate = gate or load_gate_structure()
    UsdGeom.Xform.Define(stage, gate.prim_path)
    for name, center, size, source in gate.boxes:
        cube = UsdGeom.Cube.Define(stage, f"{gate.prim_path}/{name}")
        cube.CreateSizeAttr(1.0)
        xform = UsdGeom.Xformable(cube.GetPrim())
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(*center))
        xform.AddRotateZOp().Set(float(gate.yaw_deg))
        xform.AddScaleOp().Set(Gf.Vec3f(*size))
        old = stage.GetPrimAtPath(source)
        material = UsdShade.MaterialBindingAPI(old).GetDirectBinding().GetMaterial() if old else None
        if material:
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(material)
        else:
            cube.CreateDisplayColorAttr([Gf.Vec3f(0.86, 0.63, 0.10) if name == "HazardTrim" else Gf.Vec3f(0.35, 0.37, 0.40)])
    for source in gate.source_prims:
        old = stage.GetPrimAtPath(source)
        if old:
            old.SetActive(False)
    return gate.prim_path


def attach_inspection_lights(stage) -> Optional[str]:
    """첫 검출부 검사 조명 (config/gate_camera.yaml 의 lighting)을 답니다. 끄면 None.

    판 조명은 UsdLux.RectLight (지역 -Z 로 비춤, width 가 지역 X)입니다. fixture 면 시설 등기구처럼 함체 · 확산판을 그 위에 그립니다
    (충돌체 없음). 조명은 카메라 화각 밖에 있습니다."""
    from pxr import UsdLux

    prim_path, lights = load_lighting()
    if not lights:
        return None
    UsdGeom.Xform.Define(stage, prim_path)
    for light in lights:
        base = f"{prim_path}/{light.name}"
        z_axis = -np.array(light.aim)                            # 지역 +Z 는 빛과 반대쪽
        x_axis = np.array(light.along)
        y_axis = np.cross(z_axis, x_axis)
        m = np.eye(4)                                            # 열 벡터 관례 (_matrix 가 USD 의 행 벡터로 바꿈)
        m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x_axis, y_axis, z_axis, light.position
        root = UsdGeom.Xform.Define(stage, base)
        root.ClearXformOpOrder()
        root.AddTransformOp().Set(_matrix(m))
        lamp = UsdLux.RectLight.Define(stage, f"{base}/Lamp")
        lamp.CreateWidthAttr(light.size[0])
        lamp.CreateHeightAttr(light.size[1])
        lamp.CreateIntensityAttr(light.intensity)
        lamp.CreateColorAttr(Gf.Vec3f(*light.color))
        if light.fixture:                                        # 확산판 바로 위에 함체 (지역 좌표, +Z 가 위)
            for name, center, size, color in (("Housing", (0.0, 0.0, 0.07), (light.size[0] + 0.10, light.size[1] + 0.06, 0.10), (0.30, 0.31, 0.33)),
                                              ("Diffuser", (0.0, 0.0, 0.012), (light.size[0], light.size[1], 0.02), (0.91, 0.93, 0.90))):
                cube = UsdGeom.Cube.Define(stage, f"{base}/{name}")
                cube.CreateSizeAttr(1.0)
                xform = UsdGeom.Xformable(cube.GetPrim())
                xform.AddTranslateOp().Set(Gf.Vec3d(*center))
                xform.AddScaleOp().Set(Gf.Vec3f(*size))
                cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    return prim_path


def write_overlay(facility_usd: Path, out_usd: Path, specs: Union[GateCameraSpec, Iterable[GateCameraSpec]]) -> Path:
    """시설 USD 를 sublayer 로 깔고 옮긴 게이트와 D455 들만 정의한 USD 를 out_usd 에 씁니다. 참조는 모두 상대 경로입니다."""
    specs = [specs] if isinstance(specs, GateCameraSpec) else list(specs)
    facility_usd, out_usd = Path(facility_usd).resolve(), Path(out_usd).resolve()
    if not facility_usd.is_file():
        raise FileNotFoundError(
            f"시설 USD 가 없습니다: {facility_usd}\n"
            "  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --only scene --headless "
            "--duration-sec 1 --export-usd isaacsim/scene/facility/facility.usd 로 내보내세요."
        )
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    if out_usd.exists():
        out_usd.unlink()
    stage = Usd.Stage.CreateNew(str(out_usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.GetRootLayer().subLayerPaths.append(os.path.relpath(facility_usd, out_usd.parent))
    attach_gate_structure(stage)
    attach_inspection_lights(stage)
    for spec in specs:
        attach_gate_camera(stage, spec)
    stage.GetRootLayer().Save()
    return out_usd


class GateCameraStream:
    """게이트 D455 컬러 카메라의 프레임을 읽습니다.

    깊이는 컬러 카메라 시점에서 잰 영상 평면까지 거리(m)라서 컬러 영상과 픽셀이 맞습니다 (실기의 align_depth 에 해당).
    gate_camera.depth_to_points 로 점 맵으로 바꿀 수 있습니다.
    """

    def __init__(self, spec: GateCameraSpec, camera_path: Optional[str] = None):
        import omni.replicator.core as rep

        self.spec = spec
        self._product = rep.create.render_product(camera_path or spec.color_camera_path, spec.resolution)
        self._rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self._depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        self._rgb.attach([self._product])
        self._depth.attach([self._product])

    def grab(self, frames: int = 4) -> Dict[str, np.ndarray]:
        """한 프레임을 렌더링해 돌려줍니다. frames 는 누적할 RTX 서브프레임 수로, 장면을 바꾼 직후에는 넉넉히 줍니다.

        시뮬레이션 시간은 흐르지 않습니다 (delta_time=0). 타임라인이 멈춰 있어도 읽을 수 있습니다.
        """
        import omni.replicator.core as rep

        rep.orchestrator.step(rt_subframes=max(1, int(frames)), delta_time=0.0)
        rgb = np.asarray(self._rgb.get_data())
        depth = np.asarray(self._depth.get_data())
        if rgb.ndim != 3 or rgb.size == 0 or depth.size == 0:
            raise RuntimeError("게이트 카메라 프레임이 비어 있습니다 (렌더 제품이 아직 준비되지 않음)")
        return {"rgb": rgb[:, :, :3].astype(np.uint8).copy(), "depth": depth.astype(np.float32).copy()}

    def close(self) -> None:
        for annotator in (self._rgb, self._depth):
            try:
                annotator.detach()
            except Exception:
                pass
        try:
            self._product.destroy()
        except Exception:
            pass
