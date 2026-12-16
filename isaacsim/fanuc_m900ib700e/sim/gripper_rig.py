"""로봇 + 그리퍼 조립 공통 코드 (Isaac Sim 5.1). G 시험 스크립트들이 같이 쓴다.

- import_gripper(): usd/<그리퍼>/<그리퍼>.usd (GRIPPER_VERSION 에 따라 radial_gripper 또는 radial_gripper_v2) 가 없거나 환경변수 REIMPORT_GRIPPER=1 일 때만 radial_gripper.urdf 에서 다시 만든다
  (git checkout 뒤 mtime 은 임의라 mtime 비교는 하지 않는다). SimulationApp 생성 후, World 생성 전에 부른다.
- build(world): 로봇(fanuc_asset 기본 700E)을 넣고, 그리퍼를 ee_link 위치에 놓아 J6_link 에 고정 관절로 붙인다.
  그리퍼 쪽 ArticulationRoot 를 지워서 그리퍼 관절 4개가 로봇 articulation 에 들어가게 한다 (Robot Assembler 방식).
  그리퍼 +z (플랜지에서 멀어지는 쪽) = 0 자세에서 플랜지 바깥 방향 = world +x (HANDOFF_ARM: J5 (1.695,0,2.31) -> flange (1.995,0,2.31)).
- 갈고리 구동: prismatic 관절 위치 드라이브 (나사 위치 제어 흉내). 자기 잠금은 G5 에서 따로 본다.
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fanuc_asset  # noqa: E402

ROBOT_DIR = HERE.parent                      # isaacsim/fanuc_m900ib700e
ROOT = ROBOT_DIR
ISAACSIM_DIR = ROBOT_DIR.parent              # isaacsim/
MOTION_DIR = ROBOT_DIR / "motion"            # kinematics.py (sys.path 에 넣어 `import kinematics`)
ART_DIR = ROBOT_DIR / "artifacts"            # 시험 로그
# 그리퍼 버전: 환경변수 GRIPPER_VERSION = "v1" (기본, 허브 + 상자 막대) / "v2" (산업용 형상: 낮은 캐리어 · 보강판 · 로봇 색, assets/radial_gripper_v2)
GRIPPER_VERSION = os.environ.get("GRIPPER_VERSION", "v1")
if GRIPPER_VERSION not in ("v1", "v2"):
    raise ValueError(f"GRIPPER_VERSION must be v1 or v2, got {GRIPPER_VERSION!r}")
_GNAME = "radial_gripper" if GRIPPER_VERSION == "v1" else "radial_gripper_v2"
G_DIR = ROBOT_DIR / f"assets/{_GNAME}"
URDF = G_DIR / f"{_GNAME}.urdf"
SPEC = json.loads((G_DIR / f"{_GNAME}.json").read_text())
GRIPPER_USD = ROBOT_DIR / f"usd/{_GNAME}/{_GNAME}.usd"
DEFAULT_DRUM_DIR = ISAACSIM_DIR / "scene/assets/drum_overpack_band"
HOOKS = [f"hook_{i}_joint" for i in range(1, 5)]
TARGETS = SPEC["joint_targets_m"]          # grip 0 / release_in_overpack / open
HOOK_KP, HOOK_KD = 2.0e6, 2.0e4            # N/m, N*s/m (assumed: 나사 위치 제어를 단단한 위치 드라이브로)

# 드럼 · 오버팩 자산 선택: 기본은 isaacsim/scene/assets/drum_overpack_band/ (팀원 자산), 환경변수 TEAM_DRUM_DIR (assets_drums_packs.usd + overpack_320L.usd 가 든 폴더) 가 있으면 그 폴더
TEAM_DRUM_DIR = os.environ.get("TEAM_DRUM_DIR")
DRUM_DIR = Path(TEAM_DRUM_DIR) if TEAM_DRUM_DIR else DEFAULT_DRUM_DIR


def drum_asset(mass):
    """드럼 USD 경로 (문자열)."""
    return str(DRUM_DIR / "assets_drums_packs.usd")      # 질량은 prepare_drum 이 덮어쓴다 (mass 인자는 호환용)


def overpack_asset():
    """(오버팩 USD 경로, 바닥판 윗면 높이 m). 팀원 바닥 콜라이더 윗면은 10 mm (그쪽 README)."""
    return str(DRUM_DIR / "overpack_320L.usd"), 0.010


def asset_label():
    return ("TEAM_DRUM_DIR: " if TEAM_DRUM_DIR else "default: ") + str(DRUM_DIR)


def prepare_drum(stage, prim_path, mass):
    """prim_path 아래 RigidBody 에 질량을 정하고 sleep 을 끈다 (팀 자산 기본 240 kg; 우리 자산은 이미 맞아서 다시 써도 무해)."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    found = [p for p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not found:
        raise LookupError(f"RigidBodyAPI prim not found under {prim_path}")
    for p in found:
        UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass))
        PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateSleepThresholdAttr(0.0)
    return [p.GetPath().pathString for p in found]


def enable_contact_colliders(prim):
    """Verify and enable G11 collision shapes on this prim (including instance proxies)."""
    from pxr import Usd, UsdPhysics

    if hasattr(Usd, "TraverseInstanceProxies"):
        prim_range = Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
    else:
        prim_range = Usd.PrimRange(prim)
    colliders = [p for p in prim_range if p.HasAPI(UsdPhysics.CollisionAPI)]
    if not colliders:
        raise LookupError(f"No G11 collision shapes under {prim.GetPath()}")

    def _is_proxy(p):
        fn = getattr(p, "IsInstanceProxy", None)
        return bool(fn()) if callable(fn) else False

    def _is_instance(p):
        fn = getattr(p, "IsInstance", None)
        return bool(fn()) if callable(fn) else False

    disabled_instances = {}
    to_enable = []
    for collider in colliders:
        if _is_proxy(collider):
            attr = UsdPhysics.CollisionAPI(collider).GetCollisionEnabledAttr()
            val = attr.Get() if attr else None
            if val is False:
                anc = collider.GetParent()
                found_inst = False
                while anc and anc.IsValid():
                    if _is_instance(anc):
                        disabled_instances[str(anc.GetPath())] = anc
                        found_inst = True
                    if anc.GetPath() == prim.GetPath():
                        break
                    anc = anc.GetParent()
                if not found_inst:
                    raise RuntimeError(f"Cannot enable disabled instance-proxy collider {collider.GetPath()}")
                to_enable.append(collider.GetPath())
        else:
            to_enable.append(collider)

    stage = prim.GetStage() if hasattr(prim, "GetStage") else None
    for key in sorted(disabled_instances, key=len):
        disabled_instances[key].SetInstanceable(False)

    for item in to_enable:
        target = stage.GetPrimAtPath(item) if (stage is not None and not hasattr(item, "HasAPI")) else item
        UsdPhysics.CollisionAPI(target).CreateCollisionEnabledAttr().Set(True)

    return len(colliders)


def prepare_contact_drum(stage, prim_path, mass):
    """Use the standard drum's convex body, top band, chime and ring shapes."""
    from pxr import UsdPhysics

    paths = prepare_drum(stage, prim_path, mass)
    if paths != [prim_path]:
        raise ValueError(f"Expected one drum rigid body at {prim_path}, got {paths}")
    prim = stage.GetPrimAtPath(prim_path)
    enable_contact_colliders(prim)
    body = UsdPhysics.RigidBodyAPI(prim)
    body.CreateRigidBodyEnabledAttr().Set(True)
    body.CreateKinematicEnabledAttr().Set(False)


def prepare_overpack_kinematic(stage, prim_path):
    """오버팩을 kinematic 으로. 아래에 RigidBody 가 있으면 그것들, 없으면 prim_path 자신. 반환: kinematic 이 된 경로 목록."""
    from pxr import Usd, UsdPhysics
    found = [p for p in Usd.PrimRange(stage.GetPrimAtPath(prim_path)) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not found:
        found = [stage.GetPrimAtPath(prim_path)]
        UsdPhysics.RigidBodyAPI.Apply(found[0])
    for p in found:
        UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(True)
    return [p.GetPath().pathString for p in found]


def import_gripper(force=False):
    """GRIPPER_USD 가 없거나 force / 환경변수 REIMPORT_GRIPPER=1 일 때만 URDF 에서 다시 만든다 (저장소에 커밋된 USD 를 지우지 않도록 mtime 은 보지 않는다)."""
    if GRIPPER_USD.exists() and not force and os.environ.get("REIMPORT_GRIPPER") != "1":
        return GRIPPER_USD
    import omni.kit.commands
    import omni.usd
    import shutil
    # 기존 변환 결과(설정 sublayer 포함)를 지우고 새로 만든다. 2026-12-11: 덮어쓰기 변환 뒤 그리퍼가 articulation 밖으로 빠졌다
    if GRIPPER_USD.parent.exists():
        shutil.rmtree(GRIPPER_USD.parent)
    GRIPPER_USD.parent.mkdir(parents=True, exist_ok=True)
    ok, cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    cfg.fix_base = False
    cfg.merge_fixed_joints = False
    cfg.import_inertia_tensor = True
    cfg.convex_decomp = False
    cfg.self_collision = False
    cfg.make_default_prim = True
    cfg.distance_scale = 1.0
    omni.usd.get_context().new_stage()
    omni.kit.commands.execute("URDFParseAndImportFile", urdf_path=str(URDF), import_config=cfg, dest_path=str(GRIPPER_USD))
    omni.usd.get_context().new_stage()
    return GRIPPER_USD


def _find(stage, under, name, api=None):
    from pxr import Usd
    for p in Usd.PrimRange(stage.GetPrimAtPath(under)):
        if p.GetName() == name and (api is None or p.HasAPI(api)):
            return p
    raise LookupError(f"{name} not found under {under}")


def _shift_world_anchored_joints(stage, robot_path, base_xyz):
    """body0 가 비어 있는 관절 (= 로봇 바닥을 world 에 고정하는 관절) 의 localPos0 는 world 좌표라 prim 이동을 따라가지 않는다.
    base_xyz 만큼 같이 옮겨 주지 않으면 reset 때 로봇이 원래 자리로 끌려간다."""
    from pxr import Gf, Usd, UsdPhysics
    moved = []
    for p in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if not p.IsA(UsdPhysics.Joint):
            continue
        j = UsdPhysics.Joint(p)
        if j.GetBody0Rel().GetTargets():
            continue
        attr = j.GetLocalPos0Attr()
        v = attr.Get() if attr else None
        if v is None:
            continue
        attr.Set(Gf.Vec3f(float(v[0]) + float(base_xyz[0]), float(v[1]) + float(base_xyz[1]), float(v[2]) + float(base_xyz[2])))
        moved.append(p.GetPath().pathString)
    return moved


def build(robot_path="/World/Robot", gripper_path="/World/Gripper", base_xyz=(0.0, 0.0, 0.0), *,
          contact_hooks=False):
    """현재 stage 에 로봇 + 그리퍼. 반환: (articulation root 경로, 정보 dict).
    base_xyz: 로봇 바닥 위치 (world, m). 기본 (0,0,0) 이면 기존 시험과 같다. 그리퍼는 옮겨진 ee 위치에 놓인다."""
    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
    from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
    root = fanuc_asset.select([])[0].add_robot(robot_path)
    stage = get_current_stage()
    if any(float(v) != 0.0 for v in base_xyz):
        # ee_link / J6 변환을 읽기 전에 로봇을 옮긴다 (그리퍼가 옮겨진 ee 에 놓이도록)
        rprim = stage.GetPrimAtPath(robot_path)
        if not UsdGeom.XformCommonAPI(rprim).SetTranslate(Gf.Vec3d(*map(float, base_xyz))):
            xf = UsdGeom.Xformable(rprim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, base_xyz)))
        moved = _shift_world_anchored_joints(stage, robot_path, base_xyz)
        print(f"[rig] robot base moved to {tuple(base_xyz)}; world-anchored joints shifted: {moved}", flush=True)
    add_reference_to_stage(str(GRIPPER_USD), gripper_path)
    for p in Usd.PrimRange(stage.GetPrimAtPath(gripper_path)):
        if p.HasAPI(UsdPhysics.ArticulationRootAPI):
            p.RemoveAPI(UsdPhysics.ArticulationRootAPI)
        if p.HasAPI(PhysxSchema.PhysxArticulationAPI):
            p.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
    ee = _find(stage, robot_path, "ee_link")
    j6 = _find(stage, robot_path, "J6_link", UsdPhysics.RigidBodyAPI)
    body = _find(stage, gripper_path, "gripper_body", UsdPhysics.RigidBodyAPI)
    xc = UsdGeom.XformCache()
    T_ee = xc.GetLocalToWorldTransform(ee)
    p_ee = T_ee.ExtractTranslation()
    q_g = Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.0)                      # 그리퍼 +z -> world +x
    gx = UsdGeom.Xformable(stage.GetPrimAtPath(gripper_path))
    gx.ClearXformOpOrder()
    # importer · reference 가 남긴 xformOp 속성이 double 이라 정밀도를 맞춘다
    gx.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(p_ee))
    gx.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(q_g.GetQuat()))
    xc = UsdGeom.XformCache()
    T_body = xc.GetLocalToWorldTransform(body)
    T_j6 = xc.GetLocalToWorldTransform(j6)
    T_rel = T_body * T_j6.GetInverse()                               # body 를 J6 프레임으로 (Gf 는 행벡터 규약)
    fj = UsdPhysics.FixedJoint.Define(stage, robot_path + "_gripper_mount")
    fj.CreateBody0Rel().SetTargets([j6.GetPath()])
    fj.CreateBody1Rel().SetTargets([body.GetPath()])
    fj.CreateLocalPos0Attr(Gf.Vec3f(T_rel.ExtractTranslation()))
    fj.CreateLocalRot0Attr(Gf.Quatf(T_rel.ExtractRotationQuat()))
    fj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    effort = SPEC["joints"]["effort_N"]
    for name in HOOKS:
        j = _find(stage, gripper_path, name, None)
        if contact_hooks:
            hook = _find(stage, gripper_path, name.removesuffix("_joint"), UsdPhysics.RigidBodyAPI)
            enable_contact_colliders(hook)
        d = UsdPhysics.DriveAPI.Apply(j, "linear")
        d.CreateTypeAttr("force")
        d.CreateStiffnessAttr(HOOK_KP)
        d.CreateDampingAttr(HOOK_KD)
        d.CreateMaxForceAttr(effort)
        d.CreateTargetPositionAttr(0.0)
    # sleep 끔: 2026-12-11 G3 에서 로봇이 잠들어 갈고리 드라이브가 목표 0 · 힘 0 인 채 20 mm 에서 멈췄다
    pa = PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root))
    pa.CreateSleepThresholdAttr(0.0)
    pa.CreateStabilizationThresholdAttr(0.0)
    mass = sum((UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0.0) for p in Usd.PrimRange(stage.GetPrimAtPath(gripper_path))
               if p.HasAPI(UsdPhysics.MassAPI))
    return root, {"ee": ee.GetPath().pathString, "j6": j6.GetPath().pathString, "body": body.GetPath().pathString,
                  "ee_world": tuple(p_ee), "gripper_mass_usd": mass, "base_xyz": tuple(base_xyz)}


def gui_setup(world=None, eye=(3.6, 2.4, 2.6), target=(1.7, 0.0, 1.6)):
    """ISAAC_GUI=1 일 때 카메라를 손목 · 그리퍼 쪽으로."""
    import os
    if os.environ.get("ISAAC_GUI") != "1":
        return
    try:
        from isaacsim.core.utils.viewports import set_camera_view
        set_camera_view(eye=list(eye), target=list(target))
    except Exception as e:  # noqa: BLE001
        print("[gui] 카메라 설정 실패:", repr(e), flush=True)
    try:
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import UsdGeom, UsdLux
        stage = get_current_stage()
        if not stage.GetPrimAtPath("/World/GuiDomeLight"):
            UsdLux.DomeLight.Define(stage, "/World/GuiDomeLight").CreateIntensityAttr(1500.0)
        if not stage.GetPrimAtPath("/World/GuiSunLight"):
            sun = UsdLux.DistantLight.Define(stage, "/World/GuiSunLight")
            sun.CreateIntensityAttr(3000.0)
            sun.CreateAngleAttr(1.0)
            UsdGeom.XformCommonAPI(sun).SetRotate((-45.0, 0.0, 30.0))
    except Exception as e:  # noqa: BLE001
        print("[gui] 조명 설정 실패:", repr(e), flush=True)


def gui_hold(world, sec=15.0):
    """ISAAC_GUI=1 일 때 마지막 장면을 sec 초 보여 준다 (창을 닫으면 바로 끝)."""
    import os
    if os.environ.get("ISAAC_GUI") != "1":
        return
    import omni.kit.app
    app = omni.kit.app.get_app()
    for _ in range(int(sec * 60)):
        if not app.is_running():
            break
        world.step(render=True)


def quat_axis_z(q):
    """(w, x, y, z) 회전에서 로컬 +z 의 world 방향."""
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
