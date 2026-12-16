"""우회 터널의 나머지 구간(굽이 · 굽이 뒤 벨트 · 받침)을 USD 스테이지에 만들고, 재생 중에 벨트와 셔터를 움직입니다
(Isaac Sim 파이썬에서만 import).

  attach_tunnel(stage, spec)               벨트 · 레일 충돌체를 spec.prim_path 아래에 만듭니다
  set_tunnel_belt(stage, spec, name, f)    벨트 하나를 정격의 f 배로 (Corner 는 회전 표면의 각속도)
  set_shutter(stage, spec, opening, z0)    핫셀 입구 셔터를 opening(0 ~ 1) 만큼 올림

굽이는 PhysxSurfaceVelocityAPI 의 surfaceAngularVelocity(도/초) 를 가진 kinematic 강체입니다. 강체의 원점(과 질량 중심)을
굽이 안쪽 모서리에 두어, 표면이 그 점을 중심으로 돕니다. 시설의 굽이 모듈 · 벨트는 충돌체가 없는 그림이라 같은 자리에
보이지 않는 충돌체(purpose = guide)를 겹칩니다 (diverter_usd.py 와 같은 방식).
"""
from __future__ import annotations

from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

import math

from .bypass_tunnel import CORNER_BELT, STAND_BEAM, TunnelSpec
from .diverter_usd import _box_collider, _belt_velocity, _collider, _cube, _physics_material, _place, define_light_beam

ANGULAR_ATTR = "physxSurfaceVelocity:surfaceAngularVelocity"
LINEAR_ATTR = "physxSurfaceVelocity:surfaceVelocity"


def _surface(body, linear, angular) -> None:
    surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(body)
    surface.CreateSurfaceVelocityEnabledAttr(True)
    surface.CreateSurfaceVelocityLocalSpaceAttr(True)
    surface.CreateSurfaceVelocityAttr(Gf.Vec3f(*linear))
    if hasattr(surface, "CreateSurfaceAngularVelocityAttr"):
        surface.CreateSurfaceAngularVelocityAttr(Gf.Vec3f(*angular))
    else:                                                       # 스키마 파이썬 바인딩이 오래된 경우
        from pxr import Sdf

        body.CreateAttribute(ANGULAR_ATTR, Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*angular))


def attach_tunnel(stage, spec: TunnelSpec) -> str:
    """굽이 · 굽이 뒤 벨트(East, Stand) · 레일 · 막음판을 만듭니다. 터널 prim 경로를 돌려줍니다.

      <터널>/Belts/Corner           회전 표면 (원점 = 굽이 안쪽 모서리)
      <터널>/Belts/East, Stand      표면 속도를 가진 벨트. Stand 는 받침에서 섭니다
      <터널>/Rails/*                굽이 바깥 두 면, 안쪽 기둥, 굽이 뒤 양쪽 레일, 끝 막음판
      <터널>/Beams/stand            받침 정지 빔 (tunnel.stand_beam_height_m > 0 일 때. ARM #1 의 끝 빔과 같은 광전 센서)
    """
    root = spec.prim_path
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Scope.Define(stage, f"{root}/Looks")
    belt_material = _physics_material(stage, f"{root}/Looks/BeltPhysics", spec.friction_belt_static, spec.friction_belt_dynamic)
    guide_material = _physics_material(stage, f"{root}/Looks/GuidePhysics", spec.friction_guide, spec.friction_guide, "min")
    UsdGeom.Xform.Define(stage, f"{root}/Belts")

    origin, yaw, local, size = spec.corner_body()
    corner = UsdGeom.Xform.Define(stage, f"{root}/Belts/{CORNER_BELT}").GetPrim()
    _place(corner, origin, yaw)
    UsdPhysics.RigidBodyAPI.Apply(corner).CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(corner).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.0))     # 회전 중심 = 원점
    _surface(corner, (0.0, 0.0, 0.0), (0.0, 0.0, spec.angular_speed_deg))
    _collider(_cube(stage, f"{root}/Belts/{CORNER_BELT}/Collider", local, size, guide=True), belt_material)

    for name, (box, velocity) in spec.belts().items():
        body = UsdGeom.Xform.Define(stage, f"{root}/Belts/{name}").GetPrim()
        _place(body, box.center, box.yaw_deg)
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        v = _belt_velocity(box, velocity, 1.0)
        _surface(body, (v[0], v[1], v[2]), (0.0, 0.0, 0.0))
        for k, (a, b) in enumerate(spec.belt_pieces(name)):    # 합류 모듈 자리(belt_gaps)를 비운 조각들 (없으면 한 조각)
            _collider(_cube(stage, f"{root}/Belts/{name}/Collider" + ("" if k == 0 else f"_{k}"), ((a + b) / 2.0, 0.0, 0.0),
                            (b - a, box.size[1], box.size[2]), guide=True), belt_material)

    UsdGeom.Xform.Define(stage, f"{root}/Rails")
    for box in spec.rails():
        _box_collider(stage, f"{root}/Rails/{box.name}", box, guide_material, guide=True)

    # ---- 픽업 가이드: 깔때기 · 평행 레일 · 멈춤판 (보이는 노란 충돌체, pickup_guide.py) ------------------
    from .pickup_guide import GUIDE_RGB

    UsdGeom.Xform.Define(stage, f"{root}/PickupGuide")
    for box in spec.pickup_guides():
        _box_collider(stage, f"{root}/PickupGuide/{box.name}", box, guide_material, color=GUIDE_RGB)

    beam = spec.stand_beam()
    if beam is not None:
        UsdGeom.Xform.Define(stage, f"{root}/Beams")
        dx, dy, _ = beam.direction
        yaw = math.degrees(math.atan2(dy, dx))
        define_light_beam(stage, stand_beam_path(spec), beam.emitter, yaw, beam.length)
        # 투광기 · 수광기 머리와 기둥, 빔이 지나는 선 (보이기만 함. 충돌체가 없어 센서에 잡히지 않습니다)
        for tag, point, color in (("Emitter", beam.emitter, (0.85, 0.45, 0.08)), ("Receiver", beam.receiver, (0.15, 0.16, 0.18))):
            _cube(stage, f"{root}/Beams/{STAND_BEAM}_{tag}", point, (0.05, 0.06, 0.08), yaw, color=color)
            _cube(stage, f"{root}/Beams/{STAND_BEAM}_{tag}Post", (point[0], point[1], point[2] / 2.0 - 0.02),
                  (0.03, 0.03, point[2] - 0.04), yaw, color=(0.30, 0.31, 0.33))
        middle = [(a + b) / 2.0 for a, b in zip(beam.emitter, beam.receiver)]
        _cube(stage, f"{root}/Beams/{STAND_BEAM}_Ray", middle, (beam.length, 0.004, 0.004), yaw, color=(1.0, 0.05, 0.05))
    return root


def stand_beam_path(spec: TunnelSpec) -> str:
    return f"{spec.prim_path}/Beams/{STAND_BEAM}"


def set_tunnel_belt(stage, spec: TunnelSpec, name: str, factor: float) -> None:
    """터널 벨트 하나를 정격의 factor 배로 씁니다 (0 = 정지). Branch 는 diverter_usd.set_belt_speed 로."""
    prim = stage.GetPrimAtPath(f"{spec.prim_path}/Belts/{name}")
    if name == CORNER_BELT:
        prim.GetAttribute(ANGULAR_ATTR).Set(Gf.Vec3f(0.0, 0.0, float(spec.angular_speed_deg * factor)))
        return
    box, velocity = spec.belts()[name]
    prim.GetAttribute(LINEAR_ATTR).Set(_belt_velocity(box, velocity, float(factor)))


def shutter_leaf(stage, spec: TunnelSpec):
    """셔터 날개의 translate 속성과 닫힌 높이 (시설 USD 에 없으면 None)."""
    leaf = stage.GetPrimAtPath(f"{spec.shutter_path}/ShutterLeaf")
    if not leaf:
        return None
    attr = leaf.GetAttribute("xformOp:translate")
    if not attr or attr.Get() is None:
        return None
    return attr


def set_shutter(stage, spec: TunnelSpec, attr, closed, opening: float) -> None:
    """셔터 날개를 닫힌 자리(closed, Gf.Vec3d)에서 opening * 셔터 높이만큼 올립니다."""
    attr.Set(Gf.Vec3d(closed[0], closed[1], closed[2] + float(opening) * spec.shutter_height))
