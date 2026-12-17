"""덮개 · 볼트 체결을 반입 라인 USD 에 얹습니다 (Isaac Sim 파이썬에서만 import).

overpack_cell_usd.attach_overpack_cell 뒤에 부릅니다. 이 USD 의 루트 레이어에만 쓰고, 시설 USD · 에셋 파일은 건드리지 않습니다.
물리 장면은 건드리지 않습니다 (재포장 라인과 같은 CPU PhysX).

  오버팩 원형    <unit_class>/Overpack 을 밴드형에서 플랜지 볼트 체결형 본체로 바꿉니다 (Overpack/Body 가 강체인 것은 같음)
                 <unit_class>/Seal = 덮개(Lid) + 볼트 8 개(Bolts/bolt_k) + 나사 관절(Screws/screw_k) + 덮개 고정 관절(Weld).
                 꺼 둔 채로 두고, 재생 중에 오버팩마다 켜서 덮개 받침에 놓습니다 (lid_seal_runtime.LidSealer).
                 오버팩을 치우면 덮개 · 볼트도 같이 없어집니다
  나사 관절      나사산 mesh(SDF, GPU PhysX 에서만 접촉)의 충돌을 끄고, 볼트마다 본체와 잇는 관절을 꺼 둔 채로 만듭니다
                 (flange_closure/screw_joint.py). 암나사 입구에는 멈춤 충돌체를 두어 덮개에 실려 온 볼트가 풀린 높이에 얹힙니다
  덮개 받침      시설 받침 기둥 위의 밴드형 모형 덮개 · 안내 기둥을 끄고, 기둥 윗면에 충돌체를 둡니다
  ARM #3         Doosan P3020 + 볼트 러너 (doosan_p3020/usd/p3020_bolt_runner). 시설의 지정 자리 (ARM3_Pedestal) 위 올림대에 세우고,
                 소켓의 육각 벽 대신 구동 핀이 볼트 머리를 돌리게 합니다 (p3020_bolt_runner.author_cpu_socket: CPU 접촉용)
"""
from __future__ import annotations

import os
from pathlib import Path
import sys
from typing import Dict

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

from . import lid_seal as ls
from . import overpack_kind
from .overpack_cell import CellSpec

P3020_USD = ls.P3020_DIR / "usd" / "p3020_bolt_runner" / "P3020_BoltRunner.usd"
CONVEX = ("head_collision", "shank_collision")   # 볼트의 볼록 머리 · 몸통


def seal_prim_path(unit_path: str) -> str:
    return f"{unit_path}/Seal"


def lid_path(unit_path: str) -> str:
    return f"{unit_path}/Seal/Lid"


def bolt_path(unit_path: str, k: int) -> str:
    return f"{unit_path}/Seal/Bolts/bolt_{k}"


def bolt_body_path(unit_path: str, k: int) -> str:
    return f"{bolt_path(unit_path, k)}/{ls.BOLT_BODY}"


def screw_path(unit_path: str, k: int) -> str:
    return f"{unit_path}/Seal/Screws/screw_{k}"


def thread_stop_path(unit_path: str, k: int) -> str:
    return f"{unit_path}/Overpack/Body/thread_stops/stop_{k}"


def weld_path(unit_path: str) -> str:
    return f"{unit_path}/Seal/Weld"


# 볼트 쪽에서 본 붙듦 관절의 틀. 볼트는 뒤집혀 있어 (lid_seal_runtime._flipped = Rx(180)) 덮개 쪽 틀 X_TO_Z 와 세 축이 모두
# 겹치려면 Rx(180)^-1 * X_TO_Z 여야 합니다. screw_joint.X_TO_NEG_Z 는 나사 축만 겹치고 나머지 두 축이 180 도 어긋나 있어,
# 여섯 축을 다 잠그면 켜는 순간 볼트마다 180 도를 돌리려는 힘이 걸려 덮개 · 볼트가 날아갑니다.
KEEPER_ROT1 = (0.0, -0.70710678, 0.0, 0.70710678)


def keeper_path(unit_path: str, k: int) -> str:
    """볼트를 덮개 구멍에 붙들어 두는 관절 (축 방향 이동 · 회전만 자유). 나사 관절을 켤 때 끕니다."""
    return f"{unit_path}/Seal/Keepers/keeper_{k}"


def stack_slot_path(seal: ls.SealSpec, slot: int) -> str:
    """받침에 쌓아 둔 덮개 (그림만, 물리 없음). slot 0 이 맨 아래."""
    return f"{seal.seal_path}/LidStack/slot_{slot}"


def lid_rest_path(seal: ls.SealSpec) -> str:
    """맨 위 덮개를 받치는 충돌체. 쌓인 장수에 맞춰 재생 중에 높이를 옮깁니다 (lid_seal_runtime)."""
    return f"{seal.seal_path}/LidRest"


def _visual_only(prim) -> int:
    """참조한 에셋의 물리를 끕니다 (강체 · 충돌체): 그림만 남습니다."""
    off = 0
    for p in Usd.PrimRange(prim, Usd.TraverseInstanceProxies(Usd.PrimAllPrimsPredicate)):
        if p.IsInstanceProxy():
            continue
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(p).CreateRigidBodyEnabledAttr(False)
            off += 1
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr(False)
            off += 1
    return off


def _attach_lid_stack(stage, seal: ls.SealSpec, here: Path) -> Dict:
    """덮개 받침에 덮개 lid_stack_count 장을 쌓아 둡니다 (볼트를 붙든 채, 그림만). 재생 중에 맨 위 것부터 한 장씩 그 오버팩의
    진짜 덮개(강체)로 바뀝니다: lid_seal_runtime 이 그 칸의 그림을 숨기고 같은 자리에 덮개 · 볼트를 놓습니다."""
    x, y = seal.lid_stand_xy
    UsdGeom.Xform.Define(stage, f"{seal.seal_path}/LidStack")
    off = 0
    for slot in range(seal.lid_stack_count):
        root = UsdGeom.Xform.Define(stage, stack_slot_path(seal, slot))
        root.AddTranslateOp().Set(Gf.Vec3d(x, y, seal.stack_lid_z(slot)))
        root.AddRotateZOp().Set(float(seal.lid_stage_yaw_deg))
        off += _visual_only(_reference(stage, f"{root.GetPath()}/Lid", ls.LID_USD, here, (0.0, 0.0, 0.0)))
        for k, (bx, by) in enumerate(seal.dims["bolt_xy"]):
            off += _visual_only(_reference(stage, f"{root.GetPath()}/bolt_{k}", ls.BOLT_USD, here,
                                           (float(bx), float(by), seal.kept_head_local_z), flip=True))
    return dict(lids=seal.lid_stack_count, pitch_m=float(seal.dims["lid"]["stack_pitch"]), physics_off=off)


def _reference(stage, path: str, usd: Path, here: Path, pos, yaw_deg: float = 0.0, flip: bool = False):
    """usd 를 참조하는 Xform. 변환은 translate, rotateZ (, rotateX 180) 순서로 다시 적습니다 (재생 중에 이 값을 씁니다)."""
    prim = stage.DefinePrim(path, "Xform")
    prim.GetReferences().AddReference(os.path.relpath(usd, here))
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(*(float(v) for v in pos)))
    xform.AddRotateZOp().Set(float(yaw_deg))
    if flip:
        xform.AddRotateXOp().Set(180.0)                        # 볼트 에셋은 머리가 원점: 뒤집어 머리를 위로
    return prim


def _attach_unit_class(stage, cell: CellSpec, seal: ls.SealSpec, here: Path) -> Dict:
    cls, dims = cell.unit_class_path, seal.dims
    if not stage.GetPrimAtPath(f"{cls}/Pallet"):
        raise RuntimeError(f"{cls} 에 오버팩 팔레트 원형이 없습니다 (attach_overpack_cell 뒤에 부르세요)")
    if overpack_kind.selected() is not overpack_kind.FLANGE:
        raise RuntimeError("오버팩 치수가 플랜지형이 아닙니다: overpack_kind.select('flange') 뒤에 셀을 만드세요 (build_intake_line.py --seal)")
    stage.GetPrimAtPath(cls).CreateAttribute(overpack_kind.ATTR, Sdf.ValueTypeNames.Token).Set(overpack_kind.FLANGE.name)
    stage.RemovePrim(f"{cls}/Overpack")                         # 밴드형 오버팩 (이 레이어에 적힌 것)
    overpack = stage.DefinePrim(f"{cls}/Overpack", "Xform")
    UsdGeom.Xformable(overpack).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, cell.overpack_base_z))
    body = _reference(stage, f"{cls}/Overpack/Body", ls.BODY_USD, here, (0.0, 0.0, 0.0))
    if not body.HasAPI(UsdPhysics.RigidBodyAPI):
        raise RuntimeError(f"{ls.BODY_USD} 의 본체가 강체가 아닙니다")
    PhysxSchema.PhysxRigidBodyAPI.Apply(body).CreateSleepThresholdAttr(0.0)

    # 덮개 + 볼트: 자리는 재생 중에 강체마다 적습니다 (LidSealer._teleport). 볼트 에셋은 머리가 원점이라 부모에서 뒤집어 둡니다
    seal_root = stage.DefinePrim(seal_prim_path(cls), "Xform")
    lid = _reference(stage, lid_path(cls), ls.LID_USD, here, (0.0, 0.0, cell.overpack_base_z + dims["seat_z"]))
    PhysxSchema.PhysxRigidBodyAPI.Apply(lid).CreateSleepThresholdAttr(0.0)
    stage.DefinePrim(f"{cls}/Seal/Bolts", "Scope")
    for k in range(seal.bolt_count):
        _reference(stage, bolt_path(cls, k), ls.BOLT_USD, here, (0.0, 0.0, 0.0), flip=True)
    bolt_bodies = [bolt_body_path(cls, k) for k in range(seal.bolt_count)]
    everything = Usd.PrimAllPrimsPredicate                      # 원형(class prim) 아래는 abstract 라 기본 순회에 나오지 않습니다
    threads_root = stage.GetPrimAtPath(f"{cls}/Overpack/Body/threads")
    threads = [p for p in Usd.PrimRange(threads_root, everything) if p.IsA(UsdGeom.Mesh)] if threads_root else []
    heads = [stage.GetPrimAtPath(f"{b}/{name}") for b in bolt_bodies for name in CONVEX]
    if len(threads) != seal.bolt_count or not all(heads):
        raise RuntimeError("볼트 · 암나사 충돌체를 찾지 못했습니다: NVIDIA Factory 에셋을 먼저 받으세요 "
                           "(~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py)")
    # 나사 관절: 나사산 mesh 의 충돌을 끄고, 암나사 입구의 멈춤 충돌체와 꺼 둔 관절을 만듭니다. 관절의 두 강체는 원형 안의
    # 경로로 적으므로 재생 중에 만든 오버팩마다 그 오버팩의 본체 · 볼트로 바뀝니다.
    from flange_closure import screw_joint

    screws = screw_joint.author(stage, f"{cls}/Seal/Screws", body.GetPath(), bolt_bodies, dims)
    # 볼트를 덮개에 붙들어 두는 관절 (캡티브 볼트): 끝이 덮개 자리 면 위 1 mm 에 오도록 들어 올린 채 고정합니다 (볼트 축 회전만
    # 자유). 구멍에 그냥 꽂혀 있으면 ARM #2 가 덮개를 옮기는 동안 흔들리고, 덮을 때 끝이 암나사 입구(틈 1 mm 안팎)를 놓쳐
    # 덮개에 깔려 튕겨 나갑니다 (실행에서 오버팩 5 개 가운데 3 개). 붙들린 동안은 덮개 · 볼트끼리 충돌하지 않습니다.
    # 나사 관절을 켤 때 끕니다 (lid_seal_runtime._engage): 볼트가 풀린 높이로 5 mm 내려가 암나사 입구에 들어갑니다.
    stage.DefinePrim(f"{cls}/Seal/Keepers", "Scope")
    carried_z = seal.kept_head_local_z
    for k, (x, y) in enumerate(dims["bolt_xy"]):
        keeper = UsdPhysics.Joint.Define(stage, keeper_path(cls, k))
        keeper.CreateBody0Rel().SetTargets([lid.GetPath()])
        keeper.CreateBody1Rel().SetTargets([Sdf.Path(bolt_bodies[k])])
        keeper.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), carried_z))
        keeper.CreateLocalRot0Attr(Gf.Quatf(*screw_joint.X_TO_Z))
        keeper.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
        keeper.CreateLocalRot1Attr(Gf.Quatf(*KEEPER_ROT1))
        keeper.CreateJointEnabledAttr(True)
        keeper.CreateCollisionEnabledAttr(False)
        for axis in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):   # 모두 잠금: 덮는 동안 덮개 + 볼트는 한 덩어리
            limit = UsdPhysics.LimitAPI.Apply(keeper.GetPrim(), axis)
            limit.CreateLowAttr(1.0)
            limit.CreateHighAttr(-1.0)
    # 다 조인 뒤 덮개를 본체에 고정하는 관절 (꺼 둠. lid_seal_runtime 이 켬)
    weld = UsdPhysics.FixedJoint.Define(stage, weld_path(cls))
    weld.CreateBody0Rel().SetTargets([body.GetPath()])
    weld.CreateBody1Rel().SetTargets([lid.GetPath()])
    weld.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(dims["seat_z"])))
    weld.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    weld.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
    weld.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    weld.CreateJointEnabledAttr(False)
    seal_root.SetActive(False)                                  # 재생 중에 오버팩마다 켭니다
    return dict(body=str(body.GetPath()), lid=str(lid.GetPath()), bolts=len(bolt_bodies), threads=len(threads),
                sdf_colliders_off=len(screws["sdf_off"]), screw_joints=len(screws["joints"]), thread_stops=len(screws["stops"]),
                pitch_m=screw_joint.PITCH_M, stiffness_n_per_m=screw_joint.STIFFNESS, weld=weld_path(cls),
                keepers=len(dims["bolt_xy"]))


def _attach_lid_stand(stage, seal: ls.SealSpec) -> Dict:
    stand = stage.GetPrimAtPath(seal.lid_stand_path)
    hidden = []
    for child in (stand.GetChildren() if stand else []):
        if seal.lid_stand_hide and child.GetName().startswith(seal.lid_stand_hide):
            child.SetActive(False)
            hidden.append(child.GetPath().pathString)
    height = 0.10
    rest = UsdGeom.Cylinder.Define(stage, lid_rest_path(seal))
    rest.CreateAxisAttr("Z")
    rest.CreateRadiusAttr(seal.lid_rest_radius)
    rest.CreateHeightAttr(height)
    rest.CreateExtentAttr([Gf.Vec3f(-seal.lid_rest_radius, -seal.lid_rest_radius, -height / 2.0),
                           Gf.Vec3f(seal.lid_rest_radius, seal.lid_rest_radius, height / 2.0)])
    rest.CreatePurposeAttr(UsdGeom.Tokens.guide)                # 그림은 시설의 받침 기둥
    UsdGeom.Xformable(rest).AddTranslateOp().Set(
        Gf.Vec3d(seal.lid_stand_xy[0], seal.lid_stand_xy[1], seal.lid_stand_top_z - height / 2.0))
    UsdPhysics.CollisionAPI.Apply(rest.GetPrim())
    return dict(stand=bool(stand), hidden=hidden, rest=str(rest.GetPath()))


def _attach_robot(stage, seal: ls.SealSpec, here: Path) -> Dict:
    if not P3020_USD.is_file():
        raise FileNotFoundError(f"ARM #3 USD 가 없습니다: {P3020_USD} (bash isaacsim/doosan_p3020/sim/flange_bolt.sh --import)")
    # 시설 USD 의 모형 ARM #3 (캐시된 NVIDIA Kawasaki 에셋이 있으면 생성됨) 은 실제 ARM #3 과 같은 자리라 끕니다
    ph = stage.GetPrimAtPath("/World/Facility/TeammateRobots/ARM3_KawasakiLidSealer")
    if ph and ph.IsValid():
        ph.SetActive(False)
    x, y, z = seal.robot_base
    robot = _reference(stage, seal.robot_path, P3020_USD, here, (x, y, z))
    roots = [p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not roots:
        raise RuntimeError(f"{P3020_USD} 에 ArticulationRoot 가 없습니다")
    # 바닥을 world 에 고정하는 관절(body0 없음)의 localPos0 는 세계 좌표라 prim 을 옮겨도 따라오지 않습니다 (FANUC 과 같음)
    for prim in Usd.PrimRange(robot):
        joint = UsdPhysics.Joint(prim) if prim.IsA(UsdPhysics.Joint) else None
        if joint is not None and not joint.GetBody0Rel().GetTargets() and joint.GetLocalPos0Attr().Get() is not None:
            p0 = joint.GetLocalPos0Attr().Get()
            joint.GetLocalPos0Attr().Set(Gf.Vec3f(float(p0[0]) + x, float(p0[1]) + y, float(p0[2]) + z))
    if str(ls.P3020_DIR.parent) not in sys.path:               # isaacsim/ (doosan_p3020.… 로 import. isaacsim 패키지를 가리지 않음)
        sys.path.insert(0, str(ls.P3020_DIR.parent))
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020

    socket = p3020.author_cpu_socket(stage, seal.robot_path)
    # 올림대: 시설 받침대(ARM3_Pedestal) 윗면에서 로봇 바닥까지
    z_from = min(seal.pedestal_from_z, z - 0.04)
    for name, radius, z0, z1 in (("Column", seal.pedestal_radius, z_from, z - 0.03), ("Cap", seal.pedestal_radius + 0.06, z - 0.03, z)):
        part = UsdGeom.Cylinder.Define(stage, f"{seal.seal_path}/Pedestal/{name}")
        part.CreateAxisAttr("Z")
        part.CreateRadiusAttr(radius)
        part.CreateHeightAttr(z1 - z0)
        part.CreateExtentAttr([Gf.Vec3f(-radius, -radius, -(z1 - z0) / 2.0), Gf.Vec3f(radius, radius, (z1 - z0) / 2.0)])
        part.CreateDisplayColorAttr([Gf.Vec3f(0.22, 0.24, 0.27)])
        UsdGeom.Xformable(part).AddTranslateOp().Set(Gf.Vec3d(x, y, (z0 + z1) / 2.0))
    return dict(robot=seal.robot_path, articulation=roots[0].GetPath().pathString, base=[x, y, z],
                drive_pins=len(socket["pins"]), socket_walls_off=len(socket["walls_off"]))


def attach_seal(stage, cell: CellSpec, seal: ls.SealSpec) -> Dict:
    here = Path(stage.GetRootLayer().realPath).parent
    if not seal.enabled:
        raise RuntimeError("config/seal.yaml 의 seal.enabled 가 꺼져 있습니다: 덮개 없이 돌리려면 INTAKE_SEAL=off intake_line.sh --rebuild")
    for usd in (ls.BODY_USD, ls.LID_USD, ls.BOLT_USD):
        if not usd.is_file():
            raise FileNotFoundError(f"플랜지 오버팩 에셋이 없습니다: {usd}")
    UsdGeom.Xform.Define(stage, seal.seal_path)
    UsdGeom.Xform.Define(stage, f"{seal.seal_path}/Pedestal")
    return dict(physics="CPU PhysX (나사 관절)", unit=_attach_unit_class(stage, cell, seal, here),
                lid_stand=_attach_lid_stand(stage, seal), lid_stack=_attach_lid_stack(stage, seal, here), stop_xy=list(seal.stop_xy(cell.load_xy, cell.out_dir)),
                **_attach_robot(stage, seal, here))
