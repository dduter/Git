"""ARM #2 오버팩 셀을 반입 라인 USD 에 얹습니다 (Isaac Sim 파이썬에서만 import).

  ARM #2       FANUC M-900iB/700E + 방사형 갈고리 그리퍼 (ARM #1 과 같은 조립: palletizer_usd.attach_fanuc), ARM #2 받침대 위
  팔레트 레인  <cell>/Lane/Belts/{LaneIn, Transfer, LaneExit}: 표면 속도를 가진 kinematic 강체 (보이지 않음. 그림은 시설의
               롤러 베드). <cell>/Lane/Guides/*: 안내 레일과 출구 끝 막음판
  오버팩 팔레트 원형  <unit_class_path> (class prim): Pallet = 시설의 오버팩 팔레트 모양(내부 참조, 모형 오버팩은 뺌)에
               강체 · 질량 · 충돌체(판 17 장), Overpack = scene/assets/drum_overpack_band 의 Overpack320L (바닥 + 벽 32 장
               충돌체, 덮개 없음). 재생 중에 이 원형을 참조해 <cell>/Units/Unit_NNN 을 만듭니다 (repack_runtime.OverpackCell)
  시설 모형    적재 지점 · 출구 도크의 모형 오버팩 팔레트와 출구 도크의 고정 충돌체를 이 USD 에서 끄고, 핫셀 출구 에어록 문짝의
               충돌체를 끕니다 (문은 재생 중에 팔레트가 오면 그림만 엽니다)
참조는 상대 경로입니다. 시설 USD 는 건드리지 않습니다 (이 USD 의 루트 레이어에만 씀).
"""
from __future__ import annotations

import os
from pathlib import Path
from typing import Dict

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

from .diverter_usd import _belt_velocity, _box_collider, _collider, _cube, _physics_material, _place
from .overpack_cell import LANE_BELTS, CellSpec
from .palletizer_usd import attach_fanuc, planner

FEATURE_DIR = Path(__file__).resolve().parent
DRUM_USD = FEATURE_DIR.parent / "assets" / "drum_overpack_band" / "assets_drums_packs.usd"
OVERPACK_PRIM = "/Overpack320L"
DOOR_LEAVES = ("LeafNorth", "LeafSouth")


def lane_path(cell: CellSpec) -> str:
    return f"{cell.cell_path}/Lane"


def units_path(cell: CellSpec) -> str:
    return f"{cell.cell_path}/Units"


def set_lane_belt(stage, cell: CellSpec, name: str, direction, factor: float) -> None:
    """레인 벨트 하나를 direction(xy 단위 벡터) 방향 정격 속도의 factor 배로 씁니다."""
    box, _ = cell.lane_belts()[name]
    velocity = (cell.lane_speed * direction[0], cell.lane_speed * direction[1])
    stage.GetPrimAtPath(f"{lane_path(cell)}/Belts/{name}").GetAttribute("physxSurfaceVelocity:surfaceVelocity").Set(
        _belt_velocity(box, velocity, float(factor)))


def _attach_lane(stage, cell: CellSpec) -> None:
    root = lane_path(cell)
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Scope.Define(stage, f"{root}/Looks")
    material = _physics_material(stage, f"{root}/Looks/LanePhysics", cell.friction_static, cell.friction_dynamic)
    UsdGeom.Xform.Define(stage, f"{root}/Belts")
    for name, (box, direction) in cell.lane_belts().items():
        body = UsdGeom.Xform.Define(stage, f"{root}/Belts/{name}").GetPrim()
        _place(body, box.center, box.yaw_deg)
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        surface = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(body)
        surface.CreateSurfaceVelocityEnabledAttr(True)
        surface.CreateSurfaceVelocityLocalSpaceAttr(True)
        surface.CreateSurfaceVelocityAttr(_belt_velocity(box, (cell.lane_speed * direction[0], cell.lane_speed * direction[1]), 1.0))
        _collider(_cube(stage, f"{root}/Belts/{name}/Collider", (0.0, 0.0, 0.0), box.size, guide=True), material)
    UsdGeom.Xform.Define(stage, f"{root}/Guides")
    for box in cell.lane_guides():
        _box_collider(stage, f"{root}/Guides/{box.name}", box, material, guide=True)


def _attach_unit_class(stage, cell: CellSpec, here: Path) -> None:
    """오버팩 팔레트 원형: class prim 이라 그려지지도, 물리에 들어가지도 않습니다. 재생 중에 참조해 씁니다."""
    source = stage.GetPrimAtPath(cell.pallet_source)
    if not source:
        raise RuntimeError(f"시설 USD 에 오버팩 팔레트 {cell.pallet_source} 가 없습니다")
    stage.CreateClassPrim(cell.unit_class_path).SetTypeName("Xform")
    looks = f"{cell.unit_class_path}/Looks"
    UsdGeom.Scope.Define(stage, looks)
    pallet_material = _physics_material(stage, f"{looks}/PalletPhysics", cell.friction_static, cell.friction_dynamic)

    pallet = stage.DefinePrim(f"{cell.unit_class_path}/Pallet", "Xform")
    pallet.SetActive(True)
    pallet_xf = UsdGeom.Xformable(pallet)
    pallet_xf.ClearXformOpOrder()
    pallet_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, cell.lane_z))
    pallet_xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
    UsdPhysics.RigidBodyAPI.Apply(pallet)
    UsdPhysics.MassAPI.Apply(pallet).CreateMassAttr(cell.pallet_mass)
    rigid = PhysxSchema.PhysxRigidBodyAPI.Apply(pallet)
    rigid.CreateSleepThresholdAttr(0.0)                         # 선 벨트 위에서 잠들면 벨트가 다시 돌아도 깨지 않음
    rigid.CreateSolverPositionIterationCountAttr(16)
    colliders = 0
    # 비활성화되는 ActiveOverpackInCell 내부 참조 대신 팔레트 판(Cube)을 직접 정의합니다:
    # 재생 중 동적 스폰(INTAKE_PHYSX_FABRIC=on) 시에도 omni.physx.fabric 이 _rigidBodyWorldPosition 을 바로 바인딩하도록 함.
    for src_child in source.GetAllChildren():
        name = src_child.GetName()
        if not src_child.IsA(UsdGeom.Cube) or name in cell.pallet_hide:
            continue
        cube = UsdGeom.Cube.Define(stage, f"{cell.unit_class_path}/Pallet/{name}")
        size_attr = src_child.GetAttribute("size")
        size_val = float(size_attr.Get()) if (size_attr and size_attr.Get() is not None) else 1.0
        cube.CreateSizeAttr(size_val)
        half_ext = 0.5 * size_val
        cube.CreateExtentAttr([Gf.Vec3f(-half_ext), Gf.Vec3f(half_ext)])
        cube_xf = UsdGeom.Xformable(cube.GetPrim())
        cube_xf.ClearXformOpOrder()
        src_t = src_child.GetAttribute("xformOp:translate")
        if src_t and src_t.Get() is not None:
            cube_xf.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in src_t.Get()]))
        src_s = src_child.GetAttribute("xformOp:scale")
        if src_s and src_s.Get() is not None:
            cube_xf.AddScaleOp().Set(Gf.Vec3f(*[float(v) for v in src_s.Get()]))
        targets = UsdShade.MaterialBindingAPI(src_child).GetDirectBindingRel().GetTargets()
        if targets:
            mat_prim = stage.GetPrimAtPath(targets[0])
            if mat_prim:
                UsdShade.MaterialBindingAPI(cube.GetPrim()).Bind(UsdShade.Material(mat_prim))
        _collider(cube.GetPrim(), pallet_material)
        colliders += 1
    if colliders == 0:
        raise RuntimeError(f"{cell.pallet_source} 에서 팔레트 판(Cube)을 찾지 못했습니다")

    overpack = stage.DefinePrim(f"{cell.unit_class_path}/Overpack", "Xform")
    overpack.GetReferences().AddReference(os.path.relpath(DRUM_USD, here), Sdf.Path(OVERPACK_PRIM))
    overpack.GetAttribute("xformOp:translate").Set(Gf.Vec3d(0.0, 0.0, cell.overpack_base_z))
    overpack.GetVariantSets().GetVariantSet("lid").SetVariantSelection("none")
    body = stage.GetPrimAtPath(f"{cell.unit_class_path}/Overpack/Body")
    if not body or not body.HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError(f"{DRUM_USD} 의 {OVERPACK_PRIM}/Body 강체를 찾지 못했습니다")
    PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateSleepThresholdAttr(0.0)


def attach_overpack_cell(stage, cell: CellSpec) -> Dict:
    here = Path(stage.GetRootLayer().realPath).parent
    if not DRUM_USD.is_file():
        raise FileNotFoundError(f"오버팩 에셋이 없습니다: {DRUM_USD}")
    arm = attach_fanuc(stage, cell.robot_path, cell.gripper_path, planner().arm2_base_xyz)
    UsdGeom.Xform.Define(stage, cell.cell_path)
    _attach_lane(stage, cell)
    _attach_unit_class(stage, cell, here)
    # 시설 모형 끄기 (원형이 참조하는 팔레트도 여기서 끄지만, 원형의 Pallet 은 따로 켭니다)
    hidden = []
    for path in cell.deactivate:
        prim = stage.GetPrimAtPath(path)
        if prim:
            prim.SetActive(False)
            hidden.append(path)
    # 핫셀 출구 에어록 문짝의 충돌체: 재생 중에 문을 그림으로만 여닫으므로 끕니다 (닫힌 문짝이 팔레트를 막지 않게)
    door_colliders = []
    for leaf in DOOR_LEAVES:
        prim = stage.GetPrimAtPath(f"{cell.door_path}/{leaf}")
        for child in Usd.PrimRange(prim) if prim else []:
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(child).CreateCollisionEnabledAttr(False)
                door_colliders.append(child.GetPath().pathString)
    return dict(**arm, lane=lane_path(cell), unit_class=cell.unit_class_path, hidden=hidden, door_colliders_off=door_colliders,
                belts=list(LANE_BELTS))
