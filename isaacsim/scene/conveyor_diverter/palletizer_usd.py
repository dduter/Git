"""팔레타이저를 반입 라인 USD 에 얹습니다: ARM #1 (FANUC M-900iB/700E) + 방사형 갈고리 그리퍼, 팔레트 충돌체.

조립 방식은 fanuc_m900ib700e/sim/gripper_rig.build 와 같습니다 (그쪽은 열려 있는 Isaac 스테이지에만 쓰므로, 파일로 쓰는
스테이지용으로 같은 순서를 옮겼습니다): 로봇을 받침대 위에 놓고, 그리퍼를 ee_link 자리에 놓아 J6_link 에 고정 관절로 붙이고,
그리퍼 쪽 ArticulationRoot 를 지워 갈고리 관절 4 개가 로봇 articulation 에 들어가게 합니다. 참조는 상대 경로입니다.

시설의 팔레트(ActiveLoadA/B)는 충돌체가 없는 모형이라, 그 위의 모형 드럼을 이 USD 에서만 끄고 윗면에 보이지 않는
충돌체를 둡니다 (시설 USD 는 그대로).
"""
from __future__ import annotations

import os
from pathlib import Path
import sys
from typing import Dict, Optional

FEATURE_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FEATURE_DIR.parent.parent
CELL_PATH = "/World/Robots/ARM1_PalletCell"


def planner():
    """시설 설정으로 만든 FANUC 두 대의 계획기 (facility_arm_controller.DualFanucSafetyPlanner)."""
    if str(ISAACSIM_DIR) not in sys.path:
        sys.path.append(str(ISAACSIM_DIR))
    import yaml
    from fanuc_m900ib700e import facility_arm_controller as fac

    from .palletizer import FACILITY_CONFIG

    return fac.DualFanucSafetyPlanner(yaml.safe_load(FACILITY_CONFIG.read_text(encoding="utf-8")))


def attach_fanuc(stage, robot_path: str, gripper_path: str, base, yaw_deg: float = 0.0) -> Dict:
    """FANUC M-900iB/700E 를 base(x, y, z) 에 놓고 방사형 갈고리 그리퍼를 J6_link 에 고정 관절로 붙입니다.

    yaw_deg 는 받침대 위 장착 각도 (시설 cells.kuka_1_sorter.yaw_deg, ARM #1 만 씀): 그리퍼까지 붙인 뒤 받침 중심으로 돌립니다.

    그리퍼 쪽 ArticulationRoot 를 지워 갈고리 관절 4 개가 로봇 articulation 에 들어갑니다. 참조는 상대 경로.
    ARM #1 (attach_palletizer) 과 ARM #2 (repack_cell_usd.py) 가 씁니다.
    """
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics

    if str(ISAACSIM_DIR) not in sys.path:
        sys.path.append(str(ISAACSIM_DIR))
    from fanuc_m900ib700e import facility_arm_controller as fac
    import gripper_rig as grig

    here = Path(stage.GetRootLayer().realPath).parent
    model = grig.fanuc_asset.select([])[0]
    for usd in (model.LOCAL_USD, grig.GRIPPER_USD):
        if not Path(usd).is_file():
            raise FileNotFoundError(f"로봇 에셋이 없습니다: {usd}")
    base = tuple(float(v) for v in base)

    def reference(path, usd):
        prim = stage.DefinePrim(path, "Xform")
        prim.GetReferences().AddReference(os.path.relpath(usd, here))
        return prim

    robot = reference(robot_path, model.LOCAL_USD)
    if not UsdGeom.XformCommonAPI(robot).SetTranslate(Gf.Vec3d(*base)):
        xform = UsdGeom.Xformable(robot)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*base))
    grig._shift_world_anchored_joints(stage, robot_path, base)          # 바닥을 world 에 고정하는 관절도 같이 옮김
    roots = [p for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    if not roots:
        raise RuntimeError(f"{model.LOCAL_USD} 에 ArticulationRoot 가 없습니다")

    gripper = reference(gripper_path, grig.GRIPPER_USD)
    for prim in Usd.PrimRange(gripper):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        if prim.HasAPI(PhysxSchema.PhysxArticulationAPI):
            prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    ee = grig._find(stage, robot_path, "ee_link")
    j6 = grig._find(stage, robot_path, "J6_link", UsdPhysics.RigidBodyAPI)
    body = grig._find(stage, gripper_path, "gripper_body", UsdPhysics.RigidBodyAPI)
    p_ee = UsdGeom.XformCache().GetLocalToWorldTransform(ee).ExtractTranslation()
    xform = UsdGeom.Xformable(gripper)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(p_ee))
    xform.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.0).GetQuat()))   # 그리퍼 +z -> world +x
    cache = UsdGeom.XformCache()
    relative = cache.GetLocalToWorldTransform(body) * cache.GetLocalToWorldTransform(j6).GetInverse()
    mount = UsdPhysics.FixedJoint.Define(stage, robot_path + "_gripper_mount")
    mount.CreateBody0Rel().SetTargets([j6.GetPath()])
    mount.CreateBody1Rel().SetTargets([body.GetPath()])
    mount.CreateLocalPos0Attr(Gf.Vec3f(relative.ExtractTranslation()))
    mount.CreateLocalRot0Attr(Gf.Quatf(relative.ExtractRotationQuat()))
    mount.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    mount.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    for name in grig.HOOKS:
        hook = grig._find(stage, gripper_path, name.removesuffix("_joint"), UsdPhysics.RigidBodyAPI)
        grig.enable_contact_colliders(hook)
        drive = UsdPhysics.DriveAPI.Apply(grig._find(stage, gripper_path, name, None), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(grig.HOOK_KP)
        drive.CreateDampingAttr(grig.HOOK_KD)
        drive.CreateMaxForceAttr(grig.SPEC["joints"]["effort_N"])
        drive.CreateTargetPositionAttr(float(fac.HOOK_TARGETS_M["open"]))
    articulation = PhysxSchema.PhysxArticulationAPI.Apply(roots[0])
    articulation.CreateSleepThresholdAttr(0.0)
    articulation.CreateStabilizationThresholdAttr(0.0)
    if yaw_deg:
        fac._apply_arm1_mount_yaw(stage, robot_path, gripper_path, base, float(yaw_deg))
        p_ee = UsdGeom.XformCache().GetLocalToWorldTransform(ee).ExtractTranslation()
    try:
        fac.sync_gripper_colors_to_fanuc_arm(stage, robot_path, gripper_path)
    except Exception:                                            # 색만 못 맞춘 것: 동작과 무관
        pass
    return dict(articulation_root=roots[0].GetPath().pathString, base_xyz=base, ee_world=tuple(p_ee))


def attach_palletizer(stage, spec=None) -> Optional[Dict]:
    """로봇 · 그리퍼 · 팔레트 충돌체를 만듭니다. 설정에서 껐으면 None."""
    from pxr import Gf, UsdGeom, UsdPhysics

    from .palletizer import load_spec

    spec = spec or load_spec()
    if not spec.enabled:
        return None
    plan = planner()
    # 시설 USD 의 모형 ARM #1 (캐시된 NVIDIA FANUC 에셋이 있으면 생성됨) 은 실제 ARM #1 과 같은 자리라 끕니다
    hidden_placeholders = []
    for ph_path in ("/World/Facility/TeammateRobots/ARM1_CleanSorter",):
        ph = stage.GetPrimAtPath(ph_path)
        if ph and ph.IsValid():
            ph.SetActive(False)
            hidden_placeholders.append(ph_path)
    arm = attach_fanuc(stage, spec.robot_path, spec.gripper_path, plan.arm1_base_xyz, plan.arm1_yaw_deg)

    # 팔레트: 모형 드럼을 끄고 윗면 충돌체를 둡니다
    UsdGeom.Scope.Define(stage, CELL_PATH)
    sx, sy, sz = spec.deck_size
    hidden, decks = [], {}
    for grade, pallet_path in sorted(spec.pallets.items()):
        pallet = stage.GetPrimAtPath(pallet_path)
        if pallet and pallet.IsValid():
            for child in pallet.GetChildren():
                if child.GetName().startswith("Drum"):
                    child.SetActive(False)
                    hidden.append(child.GetPath().pathString)
        cx, cy = plan.load_a_xy if grade == "A" else plan.load_b_xy
        deck = UsdGeom.Cube.Define(stage, f"{CELL_PATH}/Deck_{grade}")
        deck.CreateSizeAttr(1.0)
        deck.AddTranslateOp().Set(Gf.Vec3d(float(cx), float(cy), spec.deck_top_z - sz / 2.0))
        deck.AddScaleOp().Set(Gf.Vec3f(sx, sy, sz))
        deck.MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(deck.GetPrim())
        decks[grade] = deck.GetPath().pathString
    return dict(**arm, decks=decks, hidden_mock_drums=hidden, hidden_placeholders=hidden_placeholders)
