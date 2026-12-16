"""팀 공용 환경 (isaacsim/scene) 위에 로봇 + 그리퍼와 드럼 · 받침대 · 팔레트 · 오버팩을 임의로 놓아 Isaac Sim 창에 보여 준다. 작업 동작은 없다.
실행 (저장소 루트에서): ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/show_scene_cob.py [scene_usd] [hold_minutes=30]
scene_usd 를 생략하면 기본 바닥 · 조명 스테이지를 새로 만든다. 드럼 · 오버팩 에셋은 기본으로 isaacsim/scene/assets/drum_overpack_band/ (TEAM_DRUM_DIR 로 바꿀 수 있다).
순서: import_gripper (stage 를 만들고 지운다) -> 팀원 scene 열기 -> World (scene 의 /World/PhysicsScene 재사용, 바닥은 /World/Ground 가 이미 있음)
      -> 로봇 · 드럼 · 받침대 · 팔레트 · 오버팩을 USD 변환으로 최종 자세에 놓기 -> world.reset() 한 번 -> 로봇을 드럼 위 자세로 부드럽게 이동 -> 물리 정지 후 화면 유지.
규칙 (G11 시험과 같음): reset 은 한 번, 물체는 reset 전에 USD 변환으로 놓는다 (원점에 만들지 않음), 관절은 순간이동 없이 apply_action.
"""
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gripper_rig as rig  # noqa: E402  (SimulationApp 없이도 import 된다)
sys.path.insert(0, str(rig.MOTION_DIR))
import kinematics as K  # noqa: E402

USAGE = "usage: show_scene_cob.py [scene_usd] [hold_minutes=30]"
SCENE_USD = str(Path(sys.argv[1]).expanduser()) if len(sys.argv) > 1 else ""
HOLD_MIN = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
if SCENE_USD and not Path(SCENE_USD).exists():
    print("scene 파일이 없다:", SCENE_USD)
    sys.exit(2)

# ---- 장면 상수: 모두 임의 배치 (assumed) ----
R = (4.5, 0.5, 0.0)              # 로봇 바닥 위치 (scene 의 컨테이너가 x=-1.2..1.5 부근이라 빈 곳)
PICK_DX = 1.70                   # 로봇 기준 받침대 / 집는 드럼 거리
STAND_TOP, STAND_SIZE = 0.50, 0.50
PITCH, PALLET_TOP = 0.625, 0.15
PLACE_DY = 1.70                  # 로봇 기준 팔레트 · 오버팩 자리 (+y: 팔레트, -y: 오버팩)
MASS = 380                       # 드럼 질량 kg
HOVER = 0.15                     # 앉은 높이보다 위로 띄우는 높이 m
S = rig.SPEC["spec"]
H, DRUM_TOP_TCP = S["drum_height"], S["drum_top"]

# ---- 로봇 자세 (CPU, Isaac 없이). 로봇 좌표 = world - R ----
chain = K.load_chain()
ARM_N = ["J1", "J2", "J3", "J4", "J5", "J6"]
target = (PICK_DX, 0.0, STAND_TOP + H + DRUM_TOP_TCP + HOVER)
q_ik = K.ik_down(chain, target_xyz=target, yaw_deg=0.0, q0_deg={"J5": -90.0})
Q_POSE = np.array([q_ik[n] for n in ARM_N], float)
print("[show] robot base R =", R)
print("[show] IK target (robot frame):", target, "-> world", tuple(np.round(np.array(target) + np.array(R), 4)))
print("[show] IK joints [deg]:", {n: round(float(v), 2) for n, v in zip(ARM_N, Q_POSE)})

# ---- Isaac ----
from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({"headless": False})
rig.import_gripper()                                  # stage 를 만들고 지우므로 scene 을 열기 전에

import omni.usd  # noqa: E402
ctx = omni.usd.get_context()
if SCENE_USD:
    ctx.open_stage(SCENE_USD)
    for k in range(600):                              # 로딩이 끝날 때까지 (최소 30 번, 최대 600 번 update)
        app.update()
        try:
            if k >= 30 and ctx.get_stage_loading_status()[2] == 0:
                break
        except Exception:  # noqa: BLE001
            if k >= 60:
                break
    print("[show] scene opened:", SCENE_USD)
else:
    ctx.new_stage()
    for _ in range(10):
        app.update()
    print("[show] created standalone workcell stage (no scene_usd argument)")

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import FixedCuboid  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux  # noqa: E402

DT = 1.0 / 120.0
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=1.0 / 60.0, physics_prim_path="/World/PhysicsScene")
stage = get_current_stage()
if not SCENE_USD:
    world.scene.add_default_ground_plane()
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1200.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2400.0)
    UsdGeom.XformCommonAPI(sun).SetRotate((-45.0, 0.0, 30.0))
print("[show] drum asset:", rig.asset_label())


def at(dx, dy, z):
    """로봇 기준 (dx, dy) 와 높이 z (world) -> world 좌표."""
    return (R[0] + dx, R[1] + dy, z)


def place_prim(path, xyz, yaw_deg=0.0):
    """참조한 prim 의 USD 변환을 최종 자세로 쓴다 (world.reset 전)."""
    prim = stage.GetPrimAtPath(path)
    api = UsdGeom.XformCommonAPI(prim)
    ok = api.SetTranslate(Gf.Vec3d(*map(float, xyz))) and api.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)))
    if not ok:
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, xyz)))
        xf.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble).Set(float(yaw_deg))


placed = {}                                           # 경로 -> 놓은 위치 (world)
drums = {}                                            # 경로 -> SingleRigidPrim


def add_drum(path, xyz):
    add_reference_to_stage(rig.drum_asset(MASS), path)
    place_prim(path, xyz)
    rb = rig.prepare_drum(stage, path, MASS)[0]
    prim = SingleRigidPrim(rb, name=path.strip("/").replace("/", "_"))
    world.scene.add(prim)
    placed[path] = xyz
    drums[path] = prim


# 로봇 + 그리퍼 (R 로 옮김)
root, info = rig.build(robot_path="/World/Robot", gripper_path="/World/Gripper", base_xyz=R)
placed["/World/Robot"] = R
print("[show] robot ee at zero pose (world):", tuple(np.round(info["ee_world"], 4)))

# 받침대 + 집는 드럼
stand_xyz = at(PICK_DX, 0.0, STAND_TOP / 2)
world.scene.add(FixedCuboid("/World/ShowStand", name="show_stand", position=np.array(stand_xyz),
                            scale=np.array([STAND_SIZE, STAND_SIZE, STAND_TOP]), color=np.array([0.3, 0.3, 0.3])))
placed["/World/ShowStand"] = stand_xyz
add_drum("/World/ShowDrumPick", at(PICK_DX, 0.0, STAND_TOP))

# 팔레트 (2x2, 3칸 점유 — 로봇이 놓을 자리 (0, PLACE_DY) 는 비워 둠)
pallet_xyz = at(PITCH / 2, PLACE_DY + PITCH / 2, PALLET_TOP / 2)
world.scene.add(FixedCuboid("/World/ShowPallet", name="show_pallet", position=np.array(pallet_xyz),
                            scale=np.array([2 * PITCH + 0.1, 2 * PITCH + 0.1, PALLET_TOP]), color=np.array([0.55, 0.4, 0.2])))
placed["/World/ShowPallet"] = pallet_xyz
for k, (dx, dy) in enumerate([(PITCH, 0.0), (0.0, PITCH), (PITCH, PITCH)]):
    add_drum(f"/World/ShowDrumPallet{k + 1}", at(dx, PLACE_DY + dy, PALLET_TOP))

# 오버팩 (kinematic 으로 제자리)
op_usd, _ = rig.overpack_asset()
add_reference_to_stage(op_usd, "/World/ShowOverpack")
op_xyz = at(0.0, -PLACE_DY, 0.0)
place_prim("/World/ShowOverpack", op_xyz)
rig.prepare_overpack_kinematic(stage, "/World/ShowOverpack")
placed["/World/ShowOverpack"] = op_xyz

art = SingleArticulation(prim_path=root, name="fanuc_gripper")
world.scene.add(art)
world.reset()                                         # 단 한 번
art.initialize()
set_camera_view(eye=[R[0] + 4.5, R[1] - 4.0, 3.2], target=[R[0] + 0.3, R[1] + 0.3, 1.0])

names = list(art.dof_names)
idx = {n: i for i, n in enumerate(names)}
if not all(h in idx for h in rig.HOOKS) or not all(n in idx for n in ARM_N):
    print("[show] 관절을 찾지 못함:", names)
    app.close()
    sys.exit(1)
fa = rig.fanuc_asset.select([])[0]
ctrl = art.get_articulation_controller()
kp, kd = [np.array(x, float).reshape(-1) for x in ctrl.get_gains()]
for n in ARM_N:
    kp[idx[n]], kd[idx[n]] = 1e8, 1e7                 # G 시험과 같은 단단한 팔 게인
ctrl.set_gains(kp, kd)
HK = [idx[n] for n in rig.HOOKS]
PREV = [None]


def drive(q6, moving=False):
    """팔 관절 목표 (deg) + 갈고리 열림 목표. moving 이면 속도 feed-forward 도 준다."""
    full = np.array(fa.full_positions(names, {n: math.radians(float(v)) for n, v in zip(ARM_N, q6)}), float)
    for i in HK:
        full[i] = rig.TARGETS["open"]
    dq = np.zeros_like(full)
    if moving and PREV[0] is not None:
        dq = (full - PREV[0]) / DT
        for i in HK:
            dq[i] = 0.0
    PREV[0] = full.copy()
    ctrl.apply_action(ArticulationAction(joint_positions=full, joint_velocities=dq))


def step(q6, moving=False):
    drive(q6, moving)
    world.step(render=True)


# 현재 관절 -> 목표 자세: 관절 공간 smoothstep 3 s, 그 뒤 1.5 s 더 (드럼이 가라앉도록)
q_now = np.degrees(np.array(art.get_joint_positions(), float)[[idx[n] for n in ARM_N]])
n_move = int(round(3.0 / DT))
for k in range(n_move):
    s = (k + 1) / n_move
    s = 3 * s * s - 2 * s * s * s
    step(q_now + (Q_POSE - q_now) * s, moving=(k < n_move - 1))
for _ in range(int(round(1.5 / DT))):
    step(Q_POSE)

# 놓인 물체 위치 출력 (드럼은 가라앉은 뒤 실제 위치)
for path, xyz in placed.items():
    if path in drums:
        p, _ = drums[path].get_world_pose()
        print(f"[show] {path}: {tuple(np.round(np.array(p, float), 4))} (placed {tuple(np.round(xyz, 4))})")
    else:
        print(f"[show] {path}: {tuple(np.round(np.array(xyz, float), 4))}")
jq = np.degrees(np.array(art.get_joint_positions(), float)[[idx[n] for n in ARM_N]])
print("[show] final joints [deg]:", {n: round(float(v), 2) for n, v in zip(ARM_N, jq)})

world.pause()
print("[show] ready: robot + drums placed, physics paused. Close the window to exit.", flush=True)
t_end = time.time() + HOLD_MIN * 60.0
while app.is_running() and time.time() < t_end:
    app.update()
app.close()
