"""재생 중에 강체 prim 을 지우지 않고 치워 두기, 자리 잡은 강체를 kinematic 으로 굳히기 (Isaac Sim 안에서만: pxr 은 함수 안에서).

재생 중에 prim 을 지우면 (RemovePrim · SetActive(False)) Isaac Sim 의 Articulation 이 물리 뷰를 버리고 (articulation.py 의
_on_prim_deletion) ARM #1 · #2 · #3 · Forklift C 가 다음 명령에서 뷰를 다시 잡느라 85~220 ms 가 걸립니다. 지우는 일 자체도
PhysX 가 장면을 다시 읽어 한 프레임이 깁니다. 그래서 다 쓴 강체는 지우지 않고 바닥 아래로 치워 둡니다 (stow). 닫을 때 지웁니다.
자리를 잡고 더 움직일 일이 없는 강체는 그 자세 그대로 kinematic 으로 굳혀 (freeze) 물리 계산 · 접촉에서 뺍니다.

  stow(stage, path)                     path 아래 강체를 모두 kinematic · 충돌 끔으로 하고 바닥 아래 (PARK_Z) 로 옮기고 숨김
  set_visible(stage, path, visible)     prim 을 보이거나 숨김 (렌더에서만 뺌, 물리는 그대로). 미리 만든 드럼도 투입 전까지 숨김
  set_body_enabled(stage, path, on)     path 아래 강체를 켜거나 끔 (physics:rigidBodyEnabled). 끈 강체는 PhysX 에서 정적 물체라
                                        물리 스텝마다 자세를 Fabric 에 쓰지 않음. 미리 만든 드럼을 투입 전까지 끔 (pool_static)
  freeze(stage, path, pose)             강체 하나를 PhysX 자세 그대로 kinematic 으로 (pose = ((x, y, z), (qx, qy, qz, qw)))
  thaw(stage, path)                     다시 동적으로 (자세는 PhysX 가 가진 그대로)
  write_pose(stage, prim, xyz, quat)    세계 자세를 그 prim 의 xformOp 에 적음 (부모 변환을 뺌), 속도 0

USD 되쓰기를 끈 실행 (INTAKE_PHYSX_FABRIC=on) 에서는 USD 의 강체 자세 · 속도가 처음 값 그대로라 physx_output.set_changed 로
적습니다. 치울 때의 xy 는 USD 에 남은 값 (처음 자리일 수 있음) 을 그대로 씁니다: 바닥 아래면 어디든 상관없습니다.
"""
from __future__ import annotations

import os
from typing import Optional, Sequence

from .physx_output import set_changed

PARK_Z = -4.0                       # 치운 강체 · 미리 만든 드럼을 두는 높이 (m, 시설 바닥 아래: 카메라 · 광선에 걸리지 않음)
POOL_STATIC_ENV = "INTAKE_POOL_STATIC"


def pool_static() -> bool:
    """미리 만든 드럼의 강체를 투입 전까지 끌지 (INTAKE_POOL_STATIC, intake_line.sh 기본 on). 환경 변수가 없으면 끄지 않음 (예전).

    omni.physx.fabric 은 kinematic 강체의 자세도 물리 스텝마다 Fabric 에 씁니다 (enable_kinematic_body_transformation_update,
    Isaac Sim 기본 켬). 바닥 아래에 숨겨 세워 둔 드럼 (feed_buffer.yaml 의 prebuild, 70 개) 도 kinematic 이라 움직이지 않아도
    스텝마다 (프레임마다 2 번) 자세가 Fabric 과 렌더 동기화로 넘어갑니다. 강체를 끄면 PhysX 에서 정적 물체가 되어 빠집니다."""
    text = os.environ.get(POOL_STATIC_ENV, "").strip().lower()
    if text in ("", "0", "off", "false", "no"):
        return False
    if text in ("1", "on", "true", "yes"):
        return True
    raise ValueError(f"{POOL_STATIC_ENV} 는 on 또는 off 입니다: {text!r}")


def write_pose(stage, prim, xyz, quat_wxyz: Optional[Sequence[float]] = None, cache=None) -> None:
    """prim 을 세계 좌표 xyz (와 자세 quat_wxyz, 없으면 지금 USD 의 자세) 로 옮기고 속도를 0 으로 둡니다.
    xformOpOrder 를 translate · orient (· scale) 로 바꿉니다 (lid_seal_runtime._teleport 와 같음)."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

    cache = cache if cache is not None else UsdGeom.XformCache(Usd.TimeCode.Default())
    if quat_wxyz is None:
        rotation = cache.GetLocalToWorldTransform(prim).ExtractRotationQuat()
    else:
        rotation = Gf.Quatd(*(float(v) for v in quat_wxyz))
    world = Gf.Matrix4d(Gf.Rotation(rotation), Gf.Vec3d(*(float(v) for v in xyz)))
    local = world * cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
    t, q = local.ExtractTranslation(), local.ExtractRotationQuat()
    with Usd.EditContext(stage, stage.GetRootLayer()):
        translate = prim.GetAttribute("xformOp:translate") or prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
        orient = prim.GetAttribute("xformOp:orient") or prim.CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatd)
        set_changed(translate, Gf.Vec3f(t) if translate.GetTypeName() == Sdf.ValueTypeNames.Float3 else Gf.Vec3d(t))
        orient.Set(Gf.Quatf(q) if orient.GetTypeName() == Sdf.ValueTypeNames.Quatf else Gf.Quatd(q))
        order = ["xformOp:translate", "xformOp:orient"]
        scale = prim.GetAttribute("xformOp:scale")
        if scale and scale.HasAuthoredValue():
            order.append("xformOp:scale")
        UsdGeom.Xformable(prim).GetXformOpOrderAttr().Set(order)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            body = UsdPhysics.RigidBodyAPI(prim)
            set_changed(body.CreateVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))
            set_changed(body.CreateAngularVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))


def freeze(stage, path: str, pose) -> bool:
    """강체 하나를 PhysX 자세 (pose = ((x, y, z), (qx, qy, qz, qw))) 그대로 kinematic 으로. 굳혔으면 True."""
    from pxr import Usd, UsdPhysics

    prim = stage.GetPrimAtPath(path)
    if not prim or pose is None:
        return False
    (x, y, z), (qx, qy, qz, qw) = pose
    with Usd.EditContext(stage, stage.GetRootLayer()):
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
    write_pose(stage, prim, (x, y, z), (qw, qx, qy, qz))      # kinematic 의 목표 자세 = 지금 자세 (USD 에는 처음 값이 남아 있을 수 있음)
    return True


def thaw(stage, path: str) -> bool:
    """freeze 한 강체를 다시 동적으로. 풀었으면 True."""
    from pxr import Usd, UsdPhysics

    prim = stage.GetPrimAtPath(path)
    if not prim:
        return False
    with Usd.EditContext(stage, stage.GetRootLayer()):
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(False)
    return True


def stow(stage, path: str, z: float = PARK_Z) -> int:
    """path 아래 (path 포함) 강체를 모두 kinematic, 충돌체를 모두 끔으로 하고 바닥 아래 높이 z 로 옮깁니다 (지우는 대신).
    옮긴 강체 수를 돌려줍니다 (prim 이 없으면 0). 인스턴스 안의 충돌체는 고칠 수 없어 두지만, kinematic 끼리 · 정적 물체와는
    접촉을 만들지 않으므로 바닥 아래에서 걸릴 것이 없습니다."""
    from pxr import Usd, UsdGeom, UsdPhysics

    root = stage.GetPrimAtPath(path)
    if not root:
        return 0
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    bodies = []
    with Usd.EditContext(stage, stage.GetRootLayer()):
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
                bodies.append(prim)
    where = [cache.GetLocalToWorldTransform(prim).ExtractTranslation() for prim in bodies]      # 옮기기 전에 다 읽음
    for prim, here in zip(bodies, where):
        write_pose(stage, prim, (here[0], here[1], z))
    set_visible(stage, path, False)
    return len(bodies)


def set_body_enabled(stage, path: str, enabled: bool) -> int:
    """path 아래 (path 포함) 강체를 모두 켜거나 끕니다 (physics:rigidBodyEnabled). 바꾼 강체 수 (prim 이 없으면 0).

    끈 강체는 PhysX 에서 정적 물체 (충돌체는 그대로) 가 되어 물리 스텝마다 자세를 Fabric 에 쓰지 않습니다. 다시 켜면 PhysX 가
    그 강체를 USD 의 지금 자세에서 새로 만듭니다 (kinematicEnabled 등 다른 값은 그대로). 재생 중 켜고 끄기는 prim 을 지우지
    않으므로 로봇 관절 뷰 (Articulation) 를 다시 잡게 하지 않습니다 (모듈 설명의 RemovePrim 과 다름)."""
    from pxr import Usd, UsdPhysics

    root = stage.GetPrimAtPath(path)
    if not root:
        return 0
    count = 0
    with Usd.EditContext(stage, stage.GetRootLayer()):
        for prim in Usd.PrimRange(root):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                UsdPhysics.RigidBodyAPI(prim).CreateRigidBodyEnabledAttr().Set(bool(enabled))
                count += 1
    return count


def set_visible(stage, path: str, visible: bool) -> bool:
    """path prim 을 보이거나 (inherited) 숨깁니다 (invisible). 바닥 아래에 둔 강체도 렌더 장면 (RTX 가속 구조 · 재질 ·
    라벨 · 얼룩 텍스처) 에는 그대로 들어가므로 숨겨서 뺍니다. 물리 · 충돌에는 상관없습니다. prim 이 없으면 False."""
    from pxr import Usd, UsdGeom

    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsA(UsdGeom.Imageable):
        return False
    with Usd.EditContext(stage, stage.GetRootLayer()):
        UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible)
    return True
