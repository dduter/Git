"""반입 라인(벨트 · 레일 · 광전 센서 · 스윙 암)을 USD 스테이지에 만들고, 센서를 읽고, 암을 움직입니다
(Isaac Sim 파이썬에서만 import).

  attach_diverter(stage, spec)           분기점 하나: 벨트 · 레일 충돌체, 스윙 암, 광전 센서를 그 prim 아래에 만듭니다
  attach_line(stage, specs)              라인 전체: 분기점마다 attach_diverter (첫 분기점이 본선 벨트 · 레일을 가짐)
  write_overlay(facility_usd, out, spec) 내보낸 시설 USD 위에 분기 장치만 얹은 USD 를 씁니다 (시설 USD 는 건드리지 않음)
  set_arm_angle(stage, spec, deg)        암 각도 (0 = 닫힘)
  BeamReader(spec)                       광전 센서 값 {이름: 가려짐} (시뮬레이션이 재생 중일 때)

쓰는 Isaac Sim API
  광전 센서   isaacsim.sensors.physx 의 Lightbeam Sensor (IsaacLightBeamSensor prim + _range_sensor 인터페이스).
              PhysX 레이캐스트라서 충돌체가 있는 물체만 잡습니다. 수광기는 따로 없고, 투광기에서 수광기 자리까지만
              (maxRange) 쏴서 그 안에 맞는 것이 있으면 "빔이 끊김"입니다.
  벨트        PhysxSurfaceVelocityAPI (isaacsim.asset.gen.conveyor 가 쓰는 것과 같은 방식): kinematic 강체의 표면 속도
  암          kinematic 강체. 각도를 직접 써 주면 PhysX 가 그 움직임으로 드럼을 밉니다.

시설의 컨베이어(facility_builder.py)는 충돌체가 없는 보이는 형상이라, 이 구간의 벨트 · 레일 충돌체를 같은 자리에
보이지 않게(purpose = guide) 겹쳐 놓습니다.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Dict

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema

from .diverter import Box, DiverterSpec

BEAM_MIN_RANGE = 0.01


def _light_beam_schema():
    """IsaacLightBeamSensor 스키마 (isaacsim.sensors.physx 확장이 켜져 있어야 합니다)."""
    try:
        import omni.isaac.IsaacSensorSchema as schema
    except ImportError:
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.sensors.physx")
        import omni.isaac.IsaacSensorSchema as schema
    return schema.IsaacLightBeamSensor


def define_light_beam(stage, path, emitter, yaw_deg, max_range, schema=None):
    """광선 하나짜리 IsaacLightBeamSensor 를 만듭니다: emitter(월드)에서 yaw_deg 방향(수평)으로 max_range 까지."""
    sensor = (schema or _light_beam_schema()).Define(stage, path)
    # 스키마 버전에 따라 없는 속성이 있어 있는 것만 씁니다 (Isaac Sim 의 setup_base_prim 과 같은 방식).
    # maxRange 는 수광기 자리까지만: 그 안에서 맞으면 빔이 끊긴 것입니다.
    for setter, value in (("CreateEnabledAttr", True), ("CreateDrawPointsAttr", False), ("CreateDrawLinesAttr", False),
                          ("CreateMinRangeAttr", BEAM_MIN_RANGE), ("CreateMaxRangeAttr", float(max_range))):
        if hasattr(sensor, setter):
            getattr(sensor, setter)(value)
    sensor.CreateNumRaysAttr(1)
    sensor.CreateCurtainLengthAttr(0.0)
    sensor.CreateForwardAxisAttr(Gf.Vec3f(1, 0, 0))
    sensor.CreateCurtainAxisAttr(Gf.Vec3f(0, 0, 1))
    half = math.radians(yaw_deg) / 2.0
    xform = UsdGeom.Xformable(sensor.GetPrim())
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in emitter]))
    xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))
    return sensor


def _place(prim, center, yaw_deg=0.0, scale=None):
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in center]))
    xform.AddRotateZOp().Set(float(yaw_deg))
    if scale is not None:
        xform.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in scale]))


def _cube(stage, path, center, size, yaw_deg=0.0, color=None, guide=False):
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
    _place(cube.GetPrim(), center, yaw_deg, size)
    if color is not None:
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if guide:
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
    return cube.GetPrim()


def _physics_material(stage, path, static, dynamic, combine=None):
    material = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    api.CreateStaticFrictionAttr(float(static))
    api.CreateDynamicFrictionAttr(float(dynamic))
    api.CreateRestitutionAttr(0.0)
    if combine:
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def _collider(prim, material):
    UsdPhysics.CollisionAPI.Apply(prim)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")


def _box_collider(stage, path, box: Box, material, **kwargs):
    prim = _cube(stage, path, box.center, box.size, box.yaw_deg, **kwargs)
    _collider(prim, material)
    return prim


def _belt_velocity(box: Box, velocity, factor: float):
    """벨트 강체 좌표로 본 표면 속도 (강체는 본선 방향으로 돌려 놓았으므로 월드 속도를 그만큼 되돌림)."""
    yaw = math.radians(box.yaw_deg)
    local = (velocity[0] * math.cos(yaw) + velocity[1] * math.sin(yaw), -velocity[0] * math.sin(yaw) + velocity[1] * math.cos(yaw))
    return Gf.Vec3f(float(local[0] * factor), float(local[1] * factor), 0.0)


def set_belt_speed(stage, spec: DiverterSpec, name: str, factor: float) -> None:
    """벨트 하나의 표면 속도를 정격의 factor 배로 씁니다 (0 = 정지). 재생 중에 바꾸면 PhysX 가 그 값으로 드럼을 나릅니다."""
    box, velocity = spec.belts()[name]
    stage.GetPrimAtPath(f"{spec.prim_path}/Belts/{name}").GetAttribute("physxSurfaceVelocity:surfaceVelocity").Set(
        _belt_velocity(box, velocity, float(factor)))


def attach_diverter(stage, spec: DiverterSpec) -> str:
    """분기점 하나를 만듭니다: 벨트와 레일, 광전 센서, 스윙 암. 그 분기점의 prim 경로를 돌려줍니다.

    모두 spec.prim_path 아래에 둡니다 (첫 분기점은 /World/Facility/Conveyors/IntakeLine, 둘째는 그 아래의 Decon):
      Belts/Main, Belts/Branch   표면 속도를 가진 벨트 충돌체 (보이지 않음. 그림은 시설의 벨트). Main 은 첫 분기점에만.
                                 끝 구간 정지를 쓰면 Main 이 마지막 분기점 뒤에서 끝나고 Belts/Outfeed 가 이어집니다
      Rails/*                    가이드 레일 충돌체 (보이지 않음)
      Beams/<이름>               광전 센서 (IsaacLightBeamSensor) 와 투광기 · 수광기 · 기둥 (끝 구간 정지를 쓰면 Beams/end 도)
      Arm, PivotPost, Actuator   스윙 암
    """
    root = spec.prim_path
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Scope.Define(stage, f"{root}/Looks")
    belt_material = _physics_material(stage, f"{root}/Looks/BeltPhysics", spec.friction_belt_static, spec.friction_belt_dynamic)
    guide_material = _physics_material(stage, f"{root}/Looks/GuidePhysics", spec.friction_guide, spec.friction_guide, "min")

    # ---- 벨트: 표면 속도를 가진 kinematic 강체 ----------------------------------------------------
    UsdGeom.Xform.Define(stage, f"{root}/Belts")
    for name, (box, velocity) in spec.belts().items():
        body = UsdGeom.Xform.Define(stage, f"{root}/Belts/{name}").GetPrim()
        _place(body, box.center, box.yaw_deg)
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(body)
        surface.CreateSurfaceVelocityEnabledAttr(True)
        surface.CreateSurfaceVelocityLocalSpaceAttr(True)
        surface.CreateSurfaceVelocityAttr(_belt_velocity(box, velocity, 1.0))
        pieces = spec.belt_pieces(name)
        if len(pieces) == 1 and abs(pieces[0][1] - pieces[0][0] - box.size[0]) < 1e-9:
            _collider(_cube(stage, f"{root}/Belts/{name}/Collider", (0.0, 0.0, 0.0), box.size, guide=True), belt_material)
        else:                                                   # 다른 모듈이 놓이는 자리를 비운 조각들 (belt_gaps)
            for k, (a, b) in enumerate(pieces):
                _collider(_cube(stage, f"{root}/Belts/{name}/Collider" + ("" if k == 0 else f"_{k}"), ((a + b) / 2.0, 0.0, 0.0),
                                (b - a, box.size[1], box.size[2]), guide=True), belt_material)

    # ---- 레일: 고정 충돌체 (보이는 레일은 시설 쪽에 이미 있음) ---------------------------------------
    UsdGeom.Xform.Define(stage, f"{root}/Rails")
    for box in spec.rails():
        _box_collider(stage, f"{root}/Rails/{box.name}", box, guide_material, guide=True)

    # ---- 픽업 가이드: 깔때기 · 평행 레일 · 멈춤판 (보이는 노란 충돌체, pickup_guide.py) ------------------
    from .pickup_guide import GUIDE_RGB

    UsdGeom.Xform.Define(stage, f"{root}/PickupGuide")
    for box in spec.pickup_guides():
        _box_collider(stage, f"{root}/PickupGuide/{box.name}", box, guide_material, color=GUIDE_RGB)

    # ---- 스윙 암 -----------------------------------------------------------------------------
    arm = UsdGeom.Xform.Define(stage, f"{root}/Arm").GetPrim()
    _place(arm, spec.arm_pivot, spec.arm_yaw_deg(0.0))
    UsdPhysics.RigidBodyAPI.Apply(arm).CreateKinematicEnabledAttr(True)
    blade = _cube(stage, f"{root}/Arm/Blade", (spec.arm_length / 2.0, 0.0, 0.0),
                  (spec.arm_length, spec.arm_thickness, spec.arm_height), color=spec.arm_color)
    _collider(blade, guide_material)
    # 드럼이 닿는 면의 라이너(검정)와 회전축 허브: 보이기만 합니다.
    _cube(stage, f"{root}/Arm/Liner", (spec.arm_length / 2.0, 0.0, 0.0),
          (spec.arm_length - 0.06, spec.arm_thickness + 0.004, spec.arm_height * 0.45), color=(0.07, 0.07, 0.08))
    hub = UsdGeom.Cylinder.Define(stage, f"{root}/Arm/Hub")
    hub.CreateRadiusAttr(0.05)
    hub.CreateHeightAttr(spec.arm_height + 0.04)
    hub.CreateDisplayColorAttr([Gf.Vec3f(0.20, 0.21, 0.23)])
    # 회전축 기둥과 구동기 상자 (고정, 보이기만 함): 분기 입구 모서리의 벨트 바깥쪽
    px, py, pz = spec.arm_pivot
    post_top = pz + spec.arm_height / 2.0 + 0.02
    post = UsdGeom.Cylinder.Define(stage, f"{root}/PivotPost")
    post.CreateRadiusAttr(0.03)
    post.CreateHeightAttr(post_top)
    post.CreateDisplayColorAttr([Gf.Vec3f(0.20, 0.21, 0.23)])
    _place(post.GetPrim(), (px, py, post_top / 2.0))
    out = spec.world_xy(spec.arm_pivot_st[0] + 0.13, spec.arm_pivot_st[1] + 0.13)
    _cube(stage, f"{root}/Actuator", (out[0], out[1], spec.belt_z - 0.10), (0.20, 0.20, 0.24),
          spec.heading_deg(1.0, 0.0), color=(0.16, 0.30, 0.52))

    # ---- 광전 센서 ---------------------------------------------------------------------------
    LightBeam = _light_beam_schema()
    UsdGeom.Xform.Define(stage, f"{root}/Beams")
    for name, beam in spec.beams().items():
        dx, dy, _ = beam.direction
        yaw = math.degrees(math.atan2(dy, dx))
        define_light_beam(stage, f"{root}/Beams/{name}", beam.emitter, yaw, beam.length, LightBeam)
        # 투광기 · 수광기 머리와 기둥, 빔이 지나는 선 (모두 보이기만 함. 충돌체가 없어 센서에 잡히지 않습니다)
        for tag, point, color in (("Emitter", beam.emitter, (0.85, 0.45, 0.08)), ("Receiver", beam.receiver, (0.15, 0.16, 0.18))):
            _cube(stage, f"{root}/Beams/{name}_{tag}", point, (0.05, 0.06, 0.08), yaw, color=color)
            _cube(stage, f"{root}/Beams/{name}_{tag}Post", (point[0], point[1], point[2] / 2.0 - 0.02),
                  (0.03, 0.03, point[2] - 0.04), yaw, color=(0.30, 0.31, 0.33))
        middle = [(a + b) / 2.0 for a, b in zip(beam.emitter, beam.receiver)]
        _cube(stage, f"{root}/Beams/{name}_Ray", middle, (beam.length, 0.004, 0.004), yaw, color=(1.0, 0.05, 0.05))
    return root


def deactivate_facility_prims(stage, paths=None) -> list:
    """시설 USD 의 prim 을 지금 편집 중인 레이어에서만 끕니다 (시설 USD 는 그대로). 끈 경로들을 돌려줍니다."""
    from .diverter import load_facility_overrides

    done = []
    for path in load_facility_overrides() if paths is None else paths:
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid():                              # 시설을 다시 내보내 이름이 바뀌었으면 넘어감
            prim.SetActive(False)
            done.append(path)
    return done


def attach_line(stage, specs) -> str:
    """라인의 분기점을 모두 만들고 라인 루트 prim 경로를 돌려줍니다. 시설의 잠금 바 · 가상 센서 기둥은 이 USD 에서 끕니다."""
    deactivate_facility_prims(stage)
    for spec in specs:
        attach_diverter(stage, spec)
    return specs[0].line_prim_path


def write_overlay(facility_usd: Path, out_usd: Path, spec: DiverterSpec) -> Path:
    """시설 USD 를 sublayer 로 깔고 분기 장치만 정의한 USD 를 out_usd 에 씁니다. 참조는 상대 경로입니다."""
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
    attach_diverter(stage, spec)
    set_physics_rate(stage)
    stage.GetRootLayer().Save()
    return out_usd


def set_physics_rate(stage, steps_per_second: int = 120) -> str:
    """스테이지의 물리 장면을 찾아(없으면 만들어) 초당 스텝 수를 정합니다. 장면 prim 경로를 돌려줍니다.

    시설 USD 의 물리 장면은 60 Hz 입니다. 드럼이 암에 밀려 꺾이는 접촉은 120 Hz 로 확인했으므로 그 값으로 덮어씁니다
    (시설 USD 파일은 건드리지 않고 지금 스테이지의 편집 레이어에만 씁니다).
    """
    scene = next((prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)), None)
    if scene is None:
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene").GetPrim()
        UsdPhysics.Scene(scene).CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        UsdPhysics.Scene(scene).CreateGravityMagnitudeAttr(9.81)
    PhysxSchema.PhysxSceneAPI.Apply(scene).CreateTimeStepsPerSecondAttr(int(steps_per_second))
    return str(scene.GetPath())


def set_arm_angle(stage, spec: DiverterSpec, angle_deg: float) -> None:
    """암 각도를 씁니다 (0 = 닫힘, spec.arm_open_deg = 열림). 재생 중이면 PhysX 가 이 움직임으로 드럼을 밉니다."""
    stage.GetPrimAtPath(f"{spec.prim_path}/Arm").GetAttribute("xformOp:rotateZ").Set(float(spec.arm_yaw_deg(angle_deg)))


class BeamReader:
    """광전 센서 값을 읽습니다. 시뮬레이션이 재생 중이고 물리 스텝이 한 번 이상 지난 뒤에 값이 나옵니다."""

    def __init__(self, spec: DiverterSpec):
        from isaacsim.sensors.physx import _range_sensor

        self._interface = _range_sensor.acquire_lightbeam_sensor_interface()
        self.paths = {name: f"{spec.prim_path}/Beams/{name}" for name in spec.beams()}

    def read(self) -> Dict[str, bool]:
        """{이름: 빔이 가려졌는지}."""
        out = {}
        for name, path in self.paths.items():
            hits = self._interface.get_beam_hit_data(path)
            out[name] = bool(len(hits) and hits.any())
        return out

    def distance(self, name: str) -> float:
        """빔이 맞은 곳까지 거리 (m). 안 가려졌으면 빔 길이."""
        depth = self._interface.get_linear_depth_data(self.paths[name])
        return float(depth[0]) if len(depth) else float("nan")
