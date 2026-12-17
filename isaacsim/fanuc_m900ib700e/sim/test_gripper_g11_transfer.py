"""G11/G13: 로봇이 직접 200L 드럼을 받침대에서 집어 J1 90° 로 옮겨 팔레트(2x2, 3칸 점유) 또는 320L 오버팩에 놓는다 (headless).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g11_transfer.py <pallet|overpack> [이송 시간 s, 기본 4.0] [질량 kg, 기본 380]
결과: isaacsim/fanuc_m900ib700e/artifacts/gripper_g11_<mode>_<이송 s>s_<kg>[_<Hz>hz][_spin<각>at<도/s>].log
이송 시간을 바꿔 가며 돌리면 이송 속도 시험 (G13) 이 된다.
환경 변수 (시설 시뮬레이션 조건 맞추기, 2026-12-17):
  G11_PHYSICS_HZ   물리 스텝 (기본 120, 반입 라인은 60)
  G11_SPIN_DEG     이송 뒤 놓을 자리 위에서 드럼을 든 채 J6 를 이만큼 돌림 (기본 0 = 안 돌림, 라벨 바깥 돌리기는 180)
  G11_SPIN_PEAK    그 회전의 smoothstep 최고 속도 [도/s] (기본 25 = facility_arm_controller.LOAD_SPIN_PEAK_DEG_S)
  선회 시간: 시설은 1.5 x J1 각 / 45 도/s (J1_LOADED_PEAK_DEG_S) 이므로 90 도면 이송 시간 3.0 s 와 같다.
  G11_STOP_AT      선회 시작에서 이 초 뒤 보호정지 (제어 정지, 시설 ArmTaskExecutor 와 같은 궤적 시간 배율 감속). 없으면 안 멈춤
  G11_STOP_RAMP    감속 · 재가속 시간 [s] (기본 0.16 = facility_arm_controller.PROTECTIVE_STOP_RAMP_SEC)
  G11_STOP_HOLD    멈춰 있는 시간 [s] (기본 4)

장면 (값은 아래 상수, 모두 assumed (팀 확인 TODO)):
  받침대 윗면 z 0.50 m, (1.70, 0) 위에 드럼. 놓는 자리 (0, 1.70) = J1 +90°. 이송 높이는 플랜지 z 2.25 m.
  팔레트 모드: 팔레트 윗면 0.15 m, 옆 칸 3개에 드럼 (380 kg) 이 이미 서 있고 로봇 드럼은 남은 한 칸.
  오버팩 모드: 오버팩을 (0, 1.70) 에 키네마틱으로 두고 바닥판 위에 놓는다.
동작: 영점 -> (관절 보간) 집기 위 접근 -> 수직 하강 -> 갈고리 닫기 -> 수직 상승 -> J1 90° 이송 (관절 보간, T 초)
      -> 놓을 자리 수직 하강 (접촉 5 mm 뒤까지) -> 갈고리 열기 -> 수직 상승.
규칙 (2026-12-11 앞선 시험에서 배운 것): 모든 물체는 첫 world.reset() 전에 최종 자세로 만든다 (USD 변환으로, 원점에 만들지 않음).
      reset 은 한 번만. 관절은 순간이동하지 않고 apply_action 으로 매 스텝 구동한다.
판정: G11a 픽업 · G11b 경로 추종 · G11c~g 놓기 (모드별) · G13a~e 이송 중 드럼 걸림 · 손목 토크 · 관절 속도
"""
import math
import os
import sys
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gripper_rig as rig  # noqa: E402  (SimulationApp 없이도 import 된다)
sys.path.insert(0, str(rig.MOTION_DIR))
import kinematics as K  # noqa: E402

# ---- 명령행 ----
USAGE = "usage: test_gripper_g11_transfer.py <pallet|overpack> [transfer_sec=4.0] [mass_kg=380]"
if len(sys.argv) < 2 or sys.argv[1] not in ("pallet", "overpack"):
    print(USAGE)
    sys.exit(2)
MODE = sys.argv[1]
TRANSFER_SEC = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
MASS = int(float(sys.argv[3])) if len(sys.argv) > 3 else 380
PHYSICS_HZ = int(os.environ.get("G11_PHYSICS_HZ", "120"))
SPIN_DEG = float(os.environ.get("G11_SPIN_DEG", "0"))
SPIN_PEAK = float(os.environ.get("G11_SPIN_PEAK", "25"))
if PHYSICS_HZ <= 0 or SPIN_PEAK <= 0:
    print("G11_PHYSICS_HZ 와 G11_SPIN_PEAK 는 양수여야 합니다")
    sys.exit(2)
SPIN_SEC = 1.5 * abs(SPIN_DEG) / SPIN_PEAK              # smoothstep 최고 속도 = 1.5 x 각 / 시간
STOP_AT = float(os.environ["G11_STOP_AT"]) if os.environ.get("G11_STOP_AT") else None
STOP_RAMP = float(os.environ.get("G11_STOP_RAMP", "0.16"))
STOP_HOLD = float(os.environ.get("G11_STOP_HOLD", "4"))
if STOP_AT is not None and not (0.0 < STOP_AT < TRANSFER_SEC and STOP_RAMP > 0.0 and STOP_HOLD >= 0.0):
    print("G11_STOP_AT 은 0 과 이송 시간 사이, G11_STOP_RAMP > 0, G11_STOP_HOLD >= 0")
    sys.exit(2)

# ---- 장면 상수: assumed (팀 확인 TODO) ----
PICK_XY = (1.70, 0.0)            # assumed (팀 확인 TODO): 받침대 중심 = 집는 드럼 중심
STAND_TOP = 0.50                 # assumed (팀 확인 TODO): 받침대 윗면 높이 (받침대 0.5 x 0.5 x 0.5 m)
STAND_SIZE = 0.5                 # assumed (팀 확인 TODO)
PLACE_XY = (0.0, 1.70)           # assumed (팀 확인 TODO): J1 +90° 쪽 놓는 자리
YAW_PICK, YAW_PLACE = 0.0, 90.0  # assumed (팀 확인 TODO): 공구 x 축이 world 에서 향하는 방향 [deg]
PITCH = 0.625                    # assumed (팀 확인 TODO): 팔레트 2x2 드럼 간격
PALLET_TOP = 0.15                # assumed (팀 확인 TODO)
TRAVEL_Z_EE = 2.25               # assumed (팀 확인 TODO): 이송 중 플랜지 높이 (드럼 바닥 ~1.17 m > 옆 드럼 1.034 · 오버팩 테두리 0.955)
NEIGHBOUR_MASS = 380             # assumed (팀 확인 TODO)
SPEED_FAST, SPEED_SLOW = 0.10, 0.05      # assumed (팀 확인 TODO): 집기 접근 · 상승 / 집기 마지막 50 mm
SPEED_PLACE_FAST, SPEED_PLACE_SLOW = 0.20, 0.05   # assumed (팀 확인 TODO): 놓기 하강 (접촉 50 mm 위까지 / 그 뒤)
SLOW_ZONE = 0.05
OVERSHOOT = 0.005                # 접촉 높이보다 5 mm 더 내려 입술 하중을 푼다
APPROACH_ABOVE = 0.15
STEP_M = 0.005                   # 직선 경로 IK 간격

S = rig.SPEC["spec"]
SEAT_DROP, DRUM_TOP_TCP, H = S["seat_drop"], S["drum_top"], S["drum_height"]   # H 는 SPEC (0.884)
ENGAGEMENT_MM = rig.SPEC["sizing"]["engagement_mm"]
SPEC_NM = {"J4": 5000.0, "J5": 5000.0, "J6": 2800.0}      # FANUC 700E 손목 허용 모멘트 (G4 와 같은 값)

if MODE == "pallet":
    FLOOR = PALLET_TOP
else:
    FLOOR = rig.overpack_asset()[1]
Z_CONTACT = FLOOR + H + DRUM_TOP_TCP                     # 드럼 바닥이 바닥에 닿는 플랜지 높이
Z_PLACE_END = Z_CONTACT - OVERSHOOT
Z_APP = STAND_TOP + H + DRUM_TOP_TCP + APPROACH_ABOVE
Z_CLOSE = STAND_TOP + H + DRUM_TOP_TCP - SEAT_DROP

rig.ART_DIR.mkdir(parents=True, exist_ok=True)
SUFFIX = (f"_{PHYSICS_HZ}hz" if PHYSICS_HZ != 120 else "") + (f"_spin{SPIN_DEG:g}at{SPIN_PEAK:g}" if SPIN_DEG else "") + (
    f"_stop{STOP_AT:g}r{STOP_RAMP:g}" if STOP_AT is not None else "")
LOG = open(rig.ART_DIR / f"gripper_g11_{MODE}_{TRANSFER_SEC:g}s_{MASS}{SUFFIX}.log", "w")
fails = []


def out(*a):
    s = " ".join(map(str, a))
    LOG.write(s + "\n"); LOG.flush(); print(s, flush=True)


def check(name, ok, detail=""):
    out(("PASS " if ok else "FAIL ") + name + (" | " + detail if detail else ""))
    if not ok:
        fails.append(name)


def finish_fail(app=None):
    out("RESULT:", f"FAIL {len(fails)}: {fails}")
    if app is not None:
        app.close()
    sys.exit(1)


# ---- 경로 계산 (CPU, Isaac 없이) : 하나라도 도달 못 하면 바로 FAIL ----
chain = K.load_chain()
MAXVEL = {j["name"]: float(j["max_vel_deg_s"]) for j in chain["joints"]}
ARM_N = ["J1", "J2", "J3", "J4", "J5", "J6"]


def arr(q):
    return np.array([q[n] for n in ARM_N], float)


def to_dict(a):
    return {n: float(v) for n, v in zip(ARM_N, a)}


def ee_pos(a):
    return K.fk(chain, q_deg=to_dict(a))[:3, 3]


def seed(yaw):
    return {"J5": -90.0, "J1": yaw}


try:
    q_trav_pick = K.ik_down(chain, target_xyz=(*PICK_XY, TRAVEL_Z_EE), yaw_deg=YAW_PICK, q0_deg=seed(YAW_PICK))
    q_app = K.ik_down(chain, target_xyz=(*PICK_XY, Z_APP), yaw_deg=YAW_PICK, q0_deg=seed(YAW_PICK))
    q_trav_place = K.ik_down(chain, target_xyz=(*PLACE_XY, TRAVEL_Z_EE), yaw_deg=YAW_PLACE, q0_deg=seed(YAW_PLACE))
    # 든 채 돌리기: 이송 끝 자세에서 J6 만 SPIN_DEG 돌린 자세 -> 그 공구 방향 그대로 내려간다 (ee 위치는 그대로)
    q_spun = dict(q_trav_place, J6=q_trav_place["J6"] + SPIN_DEG)
    R_spun = K.fk(chain, q_deg=q_spun)[:3, :3] @ np.asarray(K.tool_x_axis(chain), float)
    yaw_place_spun = math.degrees(math.atan2(R_spun[1], R_spun[0]))
    pick_desc = [arr(q) for q in K.line_down(chain, xy=PICK_XY, z_from=Z_APP, z_to=Z_CLOSE, yaw_deg=YAW_PICK,
                                             q0_deg=q_app, step_m=STEP_M)]
    pick_up_rev = [arr(q) for q in K.line_down(chain, xy=PICK_XY, z_from=TRAVEL_Z_EE, z_to=Z_CLOSE, yaw_deg=YAW_PICK,
                                               q0_deg=q_trav_pick, step_m=STEP_M)]
    place_desc = [arr(q) for q in K.line_down(chain, xy=PLACE_XY, z_from=TRAVEL_Z_EE, z_to=Z_PLACE_END, yaw_deg=yaw_place_spun,
                                              q0_deg=q_spun, step_m=STEP_M)]
except Exception as e:  # noqa: BLE001  (ValueError: 수렴 실패 · 도달 불가)
    check("G11 IK 도달", False, repr(e))
    finish_fail()
Q_APP, Q_TRAV_PICK, Q_TRAV_PLACE, Q_SPUN = arr(q_app), arr(q_trav_pick), arr(q_trav_place), arr(q_spun)
spin_gap = float(np.abs(place_desc[0] - Q_SPUN).max())
out(f"조건: 물리 {PHYSICS_HZ} Hz, 이송 {TRANSFER_SEC:g} s (J1 최고 {1.5 * abs(Q_TRAV_PLACE[0] - Q_TRAV_PICK[0]) / TRANSFER_SEC:.1f} 도/s), "
    f"든 채 회전 {SPIN_DEG:g} 도 / 최고 {SPIN_PEAK:g} 도/s ({SPIN_SEC:.2f} s), 놓기 공구 방향 {yaw_place_spun:.1f} 도, "
    f"회전 끝 자세와 놓기 하강 첫 해의 최대 관절 차 {spin_gap:.3f} deg")
if spin_gap > 1.0:
    check("G11 IK 해 연속 (회전 끝 vs 놓기 하강 시작)", False, f"{spin_gap:.2f} deg")
    finish_fail()
# 상승 경로: 하강 끝 자세에서 시작해 위로 (위로 가는 IK 는 아래로 가는 경로를 뒤집어 쓴다)
pick_up = [pick_desc[-1]] + pick_up_rev[::-1][1:]
gap = float(np.abs(pick_desc[-1] - pick_up_rev[-1]).max())
out(f"IK: 집기 접근 z {Z_APP:.3f} -> 닫기 z {Z_CLOSE:.3f} -> 이송 z {TRAVEL_Z_EE:.3f}, 놓기 접촉 z {Z_CONTACT:.4f} (끝 {Z_PLACE_END:.4f}), "
    f"J1 {Q_TRAV_PICK[0]:.1f} -> {Q_TRAV_PLACE[0]:.1f} deg, 하강 끝 해와 상승 시작 해의 최대 관절 차 {gap:.3f} deg")
check("G11 IK 도달", True, f"점 {len(pick_desc)} + {len(pick_up)} + {len(place_desc)}")
if gap > 3.0:
    check("G11 IK 해 연속 (하강 끝 vs 상승 시작)", False, f"{gap:.2f} deg")
    finish_fail()


def time_param(path, speed_fn):
    """수직 직선 경로 -> (시각, 관절각, z). 구간 시간 = 구간 길이 / 구간 가운데 높이의 속도."""
    zs = np.array([ee_pos(q)[2] for q in path])
    ts = [0.0]
    for i in range(len(path) - 1):
        d = abs(zs[i + 1] - zs[i])
        ts.append(ts[-1] + d / speed_fn(0.5 * (zs[i] + zs[i + 1])))
    return np.array(ts), np.array(path), zs


def pick_speed(z):
    return SPEED_SLOW if z < Z_CLOSE + SLOW_ZONE else SPEED_FAST


def place_speed(z):
    return SPEED_PLACE_SLOW if z < Z_CONTACT + SLOW_ZONE else SPEED_PLACE_FAST


def cut_path(tp, z_cut):
    """상승 경로를 z_cut 에서 둘로 나눈다 (경계 점은 양쪽에 포함)."""
    ts, qs, zs = tp
    i = int(np.argmax(zs >= z_cut - 1e-6))
    return (ts[:i + 1], qs[:i + 1], zs[:i + 1]), (ts[i:] - ts[i], qs[i:], zs[i:])


TP_PICK_DESC = time_param(pick_desc, pick_speed)
TP_PICK_UP1, TP_PICK_UP2 = cut_path(time_param(pick_up, lambda z: SPEED_FAST), Z_CLOSE + 0.10)
TP_PLACE_DESC = time_param(place_desc, place_speed)
TP_PLACE_UP = time_param(place_desc[::-1], lambda z: SPEED_FAST)

# ---- Isaac ----
from isaacsim import SimulationApp  # noqa: E402
GUI = os.environ.get("ISAAC_GUI") == "1"            # 화면 띄우기: ISAAC_GUI=1 DISPLAY=:1
app = SimulationApp({"headless": not GUI})
rig.import_gripper()

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import FixedCuboid  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rig.quat_axis_z(q)[2]))))


DT = 1.0 / PHYSICS_HZ
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
world.scene.add_default_ground_plane()
root, info = rig.build()
out("drum asset:", rig.asset_label())
stage = get_current_stage()


def place_prim(path, xyz, yaw_deg=0.0):
    """참조한 prim 의 USD 변환을 최종 자세로 쓴다 (world.reset 전). 원점에 만들지 않는다."""
    prim = stage.GetPrimAtPath(path)
    api = UsdGeom.XformCommonAPI(prim)
    ok = api.SetTranslate(Gf.Vec3d(*map(float, xyz))) and api.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)))
    if not ok:                                       # 참조 자산에 이미 다른 xformOp 순서가 있으면 새로 쓴다
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*map(float, xyz)))
        xf.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble).Set(float(yaw_deg))


def add_drum(path, xyz, mass, name):
    add_reference_to_stage(rig.drum_asset(mass), path)
    place_prim(path, xyz)
    rb = rig.prepare_drum(stage, path, mass)[0]
    prim = SingleRigidPrim(rb, name=name)
    world.scene.add(prim)
    return prim


world.scene.add(FixedCuboid("/World/Stand", name="stand", position=np.array([PICK_XY[0], PICK_XY[1], STAND_TOP / 2]),
                            scale=np.array([STAND_SIZE, STAND_SIZE, STAND_TOP]), color=np.array([0.3, 0.3, 0.3])))
drum = add_drum("/World/Drum", (*PICK_XY, STAND_TOP), MASS, "drum")
neigh = []
if MODE == "pallet":
    world.scene.add(FixedCuboid("/World/Pallet", name="pallet",
                                position=np.array([PLACE_XY[0] + PITCH / 2, PLACE_XY[1] + PITCH / 2, PALLET_TOP / 2]),
                                scale=np.array([2 * PITCH + 0.1, 2 * PITCH + 0.1, PALLET_TOP]), color=np.array([0.55, 0.4, 0.2])))
    for k, (dx, dy) in enumerate([(PITCH, 0.0), (0.0, PITCH), (PITCH, PITCH)]):
        neigh.append(add_drum(f"/World/DrumN{k + 1}", (PLACE_XY[0] + dx, PLACE_XY[1] + dy, PALLET_TOP), NEIGHBOUR_MASS, f"drum_n{k + 1}"))
else:
    op_usd, _ = rig.overpack_asset()
    add_reference_to_stage(op_usd, "/World/Overpack")
    place_prim("/World/Overpack", (*PLACE_XY, 0.0))
    rig.prepare_overpack_kinematic(stage, "/World/Overpack")
art = SingleArticulation(prim_path=root, name="fanuc_gripper")
world.scene.add(art)
world.reset()                                        # 단 한 번
art.initialize()
rig.gui_setup(world, eye=(4.5, 3.5, 2.8), target=(0.8, 0.9, 1.0))
names = list(art.dof_names)
idx = {n: i for i, n in enumerate(names)}
fa = rig.fanuc_asset.select([])[0]
check("G 준비: 갈고리 관절 4개가 로봇 articulation 안", all(h in idx for h in rig.HOOKS), f"dofs={names}")
if not all(h in idx for h in rig.HOOKS):
    finish_fail(app)
HK = [idx[n] for n in rig.HOOKS]
JI = [idx[n] for n in ARM_N]
ctrl = art.get_articulation_controller()
kp, kd = [np.array(x, float).reshape(-1) for x in ctrl.get_gains()]
for n in ARM_N:
    kp[idx[n]], kd[idx[n]] = 1e8, 1e7                # G3/G4 와 같은 단단한 팔 게인
ctrl.set_gains(kp, kd)
body = SingleXFormPrim(info["body"])

# ---- 구동 · 감시 ----
HOOK_T = rig.TARGETS["open"]
Q_CMD = np.zeros(6)                                  # 마지막 명령 (deg)
M = {"track": False, "stat": False, "neigh": False, "touch": False, "retreat": False,
     "err": 0.0, "seg": None, "segerr": {}, "lat": 0.0, "axial": 0.0, "tilt": 0.0, "hook": 0.0,
     "peak": {n: 0.0 for n in SPEC_NM}, "vel": {n: 0.0 for n in ARM_N},
     "touched": False, "touch_speed": None, "neigh_shift": 0.0, "retreat_dz": 0.0, "retreat_z0": 0.0}
zhist = deque(maxlen=7)
REL0 = None
NEIGH0 = []


def rel_pose():
    """G4 와 같은 방법: 드럼 윗면 중심을 그리퍼 몸체 좌표계로 + 드럼 축과 그리퍼 -z 의 사이각."""
    pb_, qb_ = body.get_world_pose(); pd_, qd_ = drum.get_world_pose()
    Rb = Gf.Rotation(Gf.Quatd(float(qb_[0]), Gf.Vec3d(*map(float, qb_[1:]))))
    Rd = Gf.Rotation(Gf.Quatd(float(qd_[0]), Gf.Vec3d(*map(float, qd_[1:]))))
    top = np.array(pd_) + np.array(Rd.TransformDir(Gf.Vec3d(0, 0, H)))
    rel = Rb.GetInverse().TransformDir(Gf.Vec3d(*map(float, top - pb_)))
    zb_, zd_ = rig.quat_axis_z(qb_), rig.quat_axis_z(qd_)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(-zb_, zd_))))))
    return np.array(rel), ang


def monitor():
    if M["track"]:                                   # 직선 구간: 명령 ee 위치 (K.fk) 대 실제 그리퍼 몸체 위치
        pb, _ = body.get_world_pose()
        e_ = float(np.linalg.norm(ee_pos(Q_CMD) - np.array(pb)))
        M["err"] = max(M["err"], e_)
        if M["seg"]:
            M["segerr"][M["seg"]] = max(M["segerr"].get(M["seg"], 0.0), e_)
    pd, _ = drum.get_world_pose()
    if M["touch"]:                                   # 처음 닿는 순간의 수직 속도 (최근 6 스텝 평균 하강 속도)
        zhist.append(float(pd[2]))
        if not M["touched"] and pd[2] - FLOOR < 0.002 and len(zhist) == zhist.maxlen:
            M["touched"] = True
            M["touch_speed"] = (zhist[0] - zhist[-1]) / ((len(zhist) - 1) * DT)
            pbt, _ = body.get_world_pose()
            h_ = lambda a, b: 1000 * float(np.hypot(a[0] - b[0], a[1] - b[1]))
            out(f"place offsets [mm]: drum_vs_gripper_axis={h_(pd, pbt):.2f} gripper_vs_target={h_(pbt, PLACE_XY):.2f} "
                f"drum_vs_target={h_(pd, PLACE_XY):.2f}")
    if M["stat"]:
        try:
            e = art.get_measured_joint_efforts(); v = art.get_joint_velocities()
            for n in SPEC_NM:
                M["peak"][n] = max(M["peak"][n], abs(float(e[idx[n]])))
            for n in ARM_N:
                M["vel"][n] = max(M["vel"][n], abs(math.degrees(float(v[idx[n]]))))
        except Exception:  # noqa: BLE001
            pass
        if not M["touched"]:                         # 닿기 전까지: 드럼이 갈고리에 매달려 가는 동안의 상대 이동
            rel, ang = rel_pose()
            d = rel - REL0
            M["lat"] = max(M["lat"], float(np.hypot(d[0], d[1])))
            M["axial"] = max(M["axial"], abs(float(d[2])))
            M["tilt"] = max(M["tilt"], abs(ang - REL0_ANG))
            M["hook"] = max(M["hook"], float(np.abs(art.get_joint_positions()[HK] - rig.TARGETS["grip"]).max()))
    if M["neigh"] and neigh:
        for n0, d in zip(NEIGH0, neigh):
            p, _ = d.get_world_pose()
            M["neigh_shift"] = max(M["neigh_shift"], float(np.hypot(p[0] - n0[0], p[1] - n0[1])))
    if M["retreat"]:
        M["retreat_dz"] = max(M["retreat_dz"], abs(float(pd[2]) - M["retreat_z0"]))


PREV_FULL = None


def drive(q6, moving=False):
    """관절 목표 (deg) + 갈고리 목표를 한 번 준다. 순간이동 없이 드라이브 목표만 바꾼다.
    moving=True 면 속도 목표 (직전 명령과의 차분 / DT) 도 같이 준다. 정지 · 구간 마지막 스텝은 0."""
    global Q_CMD, PREV_FULL
    Q_CMD = np.array(q6, float)
    full = np.array(fa.full_positions(names, {n: math.radians(float(v)) for n, v in zip(ARM_N, Q_CMD)}), float)
    for i in HK:
        full[i] = HOOK_T
    dq = np.zeros_like(full)
    # 위치 목표만 주면 감쇠가 움직임을 붙잡아 지연 = 속도 × kd/kp (kd/kp = 0.1 s, 0.2 m/s 에서 20 mm).
    # 2026-12-11 G11 첫 실행에서 경로 추종 오차 19 mm -> 속도 feed-forward 로 보상한다.
    if moving and PREV_FULL is not None:
        dq = (full - PREV_FULL) / DT
        for i in HK:
            dq[i] = 0.0                                  # 갈고리는 움직이지 않는 동안 속도 0
    PREV_FULL = full.copy()
    ctrl.apply_action(ArticulationAction(joint_positions=full, joint_velocities=dq))


def tick(q6=None, moving=False):
    drive(Q_CMD if q6 is None else q6, moving)
    world.step(render=GUI)
    monitor()


def hold(sec):
    for _ in range(int(round(sec / DT))):
        tick()


def smooth_move(q_from, q_to, sec):
    """관절 공간 smoothstep."""
    n = int(round(sec / DT))
    for k in range(n):
        s = (k + 1) / n
        s = 3 * s * s - 2 * s * s * s
        tick(q_from + (q_to - q_from) * s, moving=(k < n - 1))


def swing_with_stop(q_from, q_to, sec):
    """관절 공간 smoothstep 선회를 STOP_AT 초에 제어 정지 (궤적 시간 배율 1 -> 0, STOP_RAMP 초) -> STOP_HOLD 멈춤 ->
    다시 0 -> 1. 시설 ArmTaskExecutor.step 의 보호정지와 같은 방식. 정지 구간 (감속 시작 ~ 재가속 끝) 의 걸림 · 토크를 따로 잼."""
    tau, scale, t, phase, held = 0.0, 1.0, 0.0, "run", 0.0
    q_prev = q_from.copy()
    stop_j1 = None
    while tau < sec - 1e-9:
        t += DT
        if phase == "run" and t >= STOP_AT:
            phase = "decel"
            for k_ in ("lat", "axial", "tilt", "hook"):
                M[k_ + "_before_stop"] = M[k_]
            M["peak_before_stop"] = dict(M["peak"])
            stop_j1 = float(q_prev[0])
            out(f"  보호정지 시작: t={t:.3f}s 선회 {100 * tau / sec:.0f} %, J1 {stop_j1:.2f} deg")
        if phase == "decel":
            scale = max(0.0, scale - DT / STOP_RAMP)
            if scale <= 0.0:
                phase, held = "hold", 0.0
                out(f"  멈춤: J1 {float(q_prev[0]):.2f} deg (정지 시작에서 {float(q_prev[0]) - stop_j1:+.2f} deg)")
        elif phase == "hold":
            held += DT
            if held >= STOP_HOLD:
                phase = "accel"
        elif phase == "accel":
            scale = min(1.0, scale + DT / STOP_RAMP)
            if scale >= 1.0:
                phase = "after"
        tau = min(sec, tau + DT * scale)
        s_ = tau / sec
        s_ = 3 * s_ * s_ - 2 * s_ * s_ * s_
        q = q_from + (q_to - q_from) * s_
        tick(q, moving=phase in ("run", "decel", "accel", "after") and tau < sec)
        if phase == "after" and "lat_after_restart" not in M:
            M["lat_after_restart"] = True
            out(f"  재가속 끝: 정지 구간 옆 이동 최대 {M['lat'] * 1000:.2f}mm (정지 전 {M['lat_before_stop'] * 1000:.2f}), "
                f"축 들림 {M['axial'] * 1000:.2f}mm (정지 전 {M['axial_before_stop'] * 1000:.2f}), "
                f"갈고리 {M['hook'] * 1000:.3f}mm, 손목 { {n: round(M['peak'][n]) for n in SPEC_NM} } "
                f"(정지 전 { {n: round(M['peak_before_stop'][n]) for n in SPEC_NM} }) N*m")
        q_prev = q
    tick(q_to)


def play(tp, seg=None):
    """시간 매개화된 경로를 따라 간다 (이웃 IK 해 사이 선형 보간)."""
    ts, qs, _ = tp
    M["seg"] = seg
    n = int(math.ceil(ts[-1] / DT))
    for k in range(1, n + 1):
        t = min(k * DT, ts[-1])
        i = min(max(int(np.searchsorted(ts, t, side="right")) - 1, 0), len(ts) - 2)
        f = (t - ts[i]) / (ts[i + 1] - ts[i]) if ts[i + 1] > ts[i] else 1.0
        tick(qs[i] + (qs[i + 1] - qs[i]) * f, moving=(k < n))
    tick(qs[-1])
    M["seg"] = None


def move_hooks(target, label):
    global HOOK_T
    HOOK_T = target
    wait = abs(target - float(np.mean(art.get_joint_positions()[HK]))) / rig.SPEC["joints"]["velocity_m_s"] + 1.0
    hold(wait)
    hk = art.get_joint_positions()[HK]
    out(f"  {label}: 갈고리 [mm] {np.round(hk * 1000, 2)}")
    return hk


def wait_still(label, tol=0.0005, window=0.5, limit=5.0):
    t = 0.0; last, _ = body.get_world_pose()
    while t < limit:
        hold(window); t += window
        now, _ = body.get_world_pose()
        if np.linalg.norm(now - last) < tol:
            out(f"  {label}: 팔 정지 확인 {t:.1f}s, 그리퍼 z {now[2]:.4f}"); return True
        last = now
    out(f"  {label}: {limit}s 안에 멈추지 않음"); return False


# 0. reset 직후: 영점을 그대로 유지하며 장면이 가라앉기를 기다린 뒤 기준 위치를 적는다
drive(np.zeros(6))
hold(1.0)
NEIGH0 = [np.array(d.get_world_pose()[0]) for d in neigh]
p_drum0, q_drum0 = drum.get_world_pose()
out(f"settle 뒤 드럼 원점 {np.round(p_drum0, 4)}, 기울기 {tilt_deg(q_drum0):.2f} deg" +
    (f", 옆 드럼 {[list(np.round(n, 3)) for n in NEIGH0]}" if NEIGH0 else ""))

# 1. 영점 -> 집기 접근 (관절 보간 3 s), 갈고리는 열림
smooth_move(np.zeros(6), Q_APP, 3.0)
move_hooks(rig.TARGETS["open"], "접근 중 열기")
check("G11 준비: 접근 자세에서 팔 정지", wait_still("접근"))
pb, _ = body.get_world_pose()
out(f"  접근 자세 그리퍼 몸체 {np.round(pb, 4)} (명령 ee {np.round(ee_pos(Q_CMD), 4)})")

# 2. 수직 하강 -> 닫기 -> 수직 상승 (0.10 m 에서 G11a)
M["track"] = True
play(TP_PICK_DESC, "집기 하강")
M["track"] = False
hold(0.5)
move_hooks(rig.TARGETS["grip"], "닫기")
M["track"] = True
play(TP_PICK_UP1, "집기 상승")
M["track"] = False
hold(0.5)
pb, qb = body.get_world_pose(); pd, qd = drum.get_world_pose()
top_z = float(pd[2] + H * rig.quat_axis_z(qd)[2])
check("G11a 픽업: 드럼이 갈고리에 걸림", abs(top_z - (pb[2] - DRUM_TOP_TCP)) < 0.005 and tilt_deg(qd) < 1.0,
      f"윗면 z {top_z:.4f} / 기대 {pb[2] - DRUM_TOP_TCP:.4f} (차 {1000 * (top_z - (pb[2] - DRUM_TOP_TCP)):+.1f} mm), 기울기 {tilt_deg(qd):.3f} deg")
M["track"] = True
play(TP_PICK_UP2, "집기 상승")
M["track"] = False
hold(0.5)

# 3. 이송: 관절 보간 J1 90° (T 초) + 놓을 자리 수직 하강. 걸림 · 토크 · 속도 기록
REL0, REL0_ANG = rel_pose()
M["stat"] = True
if STOP_AT is None:
    smooth_move(Q_CMD, Q_TRAV_PLACE, TRANSFER_SEC)
else:
    swing_with_stop(Q_CMD.copy(), Q_TRAV_PLACE, TRANSFER_SEC)
hold(0.5)
if SPIN_DEG:                                          # 이송 중 걸림을 따로 적고, 든 채 J6 회전 (G13f)
    out(f"swing only: lateral_max={M['lat'] * 1000:.2f}mm axial_max={M['axial'] * 1000:.2f}mm tilt_change={M['tilt']:.3f}deg")
    smooth_move(Q_CMD, Q_SPUN, SPIN_SEC)
    hold(0.5)
M["touch"] = True
M["neigh"] = True
M["track"] = True
play(TP_PLACE_DESC, "놓기 하강")
M["track"] = False
hold(0.5)
M["stat"] = False
M["touch"] = False
wp = "{" + ", ".join(f"{n}:{M['peak'][n]:.0f}" for n in SPEC_NM) + "}"
pct = "{" + ", ".join(f"{n}:{100 * M['peak'][n] / SPEC_NM[n]:.1f}" for n in SPEC_NM) + "}"
jv = "{" + ", ".join(f"{n}:{M['vel'][n]:.1f}" for n in ARM_N) + "}"
remaining = ENGAGEMENT_MM - M["lat"] * 1000
out(f"transfer: T={TRANSFER_SEC:g}s spin={SPIN_DEG:g}@{SPIN_PEAK:g} hz={PHYSICS_HZ} "
    f"stop={'none' if STOP_AT is None else f'{STOP_AT:g}s/ramp{STOP_RAMP:g}s/hold{STOP_HOLD:g}s'} lateral_max={M['lat'] * 1000:.2f}mm axial_max={M['axial'] * 1000:.2f}mm "
    f"remaining_engagement={remaining:.2f}mm tilt_change={M['tilt']:.3f}deg wrist_peak={wp} spec%={pct} joint_vel_peak_deg_s={jv}")
check("G13a 남은 걸림 ≥ 6 mm", remaining >= 6.0, f"{remaining:.2f} mm (걸림 {ENGAGEMENT_MM} - 옆 이동 {M['lat'] * 1000:.2f})")
check("G13b 축 방향 들림 ≤ 2 mm", M["axial"] <= 0.002, f"{M['axial'] * 1000:.2f} mm")
check("G13c 손목 토크 ≤ 700E 사양", all(M["peak"][n] <= SPEC_NM[n] for n in SPEC_NM), f"{wp} N*m (한도 {SPEC_NM})")
over = {n: (round(M["vel"][n], 1), round(MAXVEL[n], 1)) for n in ARM_N if n in MAXVEL and M["vel"][n] > MAXVEL[n]}
check("G13d 관절 속도 ≤ 에셋 한도", not over, f"최대 {jv} deg/s, 한도 { {n: round(MAXVEL[n], 1) for n in ARM_N if n in MAXVEL} }, 초과 {over}")
check("G13e 갈고리 파지 위치 유지 ± 1 mm", M["hook"] < 0.001, f"{M['hook'] * 1000:.3f} mm")
check("G11g 안착 속도 ≤ 0.06 m/s", M["touch_speed"] is not None and M["touch_speed"] <= 0.06,
      "접촉 미검출" if M["touch_speed"] is None else f"{M['touch_speed']:.4f} m/s")

# 4. 놓기: 갈고리 열기 -> 드럼 확인 -> 수직 상승
if MODE == "pallet":
    hk = move_hooks(rig.TARGETS["open"], "열기")
    hk_target = rig.TARGETS["open"]
else:
    hk = move_hooks(rig.TARGETS["release_in_overpack"], "오버팩 안에서 풀기")
    hk_target = rig.TARGETS["release_in_overpack"]
hold(1.0)
pd, qd = drum.get_world_pose()
dz = float(pd[2] - FLOOR)
if MODE == "pallet":
    check("G11c 놓기: 드럼 바닥 - 팔레트 윗면 0 ± 3 mm", abs(dz) <= 0.003, f"{dz * 1000:+.2f} mm")
else:
    check("G11c 놓기: 드럼 바닥 - 오버팩 바닥 0 ± 3 mm", abs(dz) <= 0.003, f"{dz * 1000:+.2f} mm")
    off = float(np.hypot(pd[0] - PLACE_XY[0], pd[1] - PLACE_XY[1]))
    check("G11d 드럼 중심 - 오버팩 중심 < 5 mm", off < 0.005, f"{off * 1000:.2f} mm (오버팩 원점 = 중심으로 가정)")
hk = art.get_joint_positions()[HK]
hk_err = float(np.abs(hk - hk_target).max())
check("G11e 갈고리 열림 도달 ± 1 mm" if MODE == "pallet" else "G11e 오버팩 안 해제 위치 도달 ± 1 mm", hk_err < 0.001,
      f"{np.round(hk * 1000, 2)} mm (목표 {hk_target * 1000:.2f} mm)")
M["retreat_z0"] = float(pd[2])
M["retreat"] = True
M["track"] = True
play(TP_PLACE_UP, "놓기 상승")
M["track"] = False
hold(1.0)
M["retreat"] = False
M["neigh"] = False
check("G11f 물러난 뒤 드럼이 그대로 (들리지 않음)", M["retreat_dz"] < 0.003, f"z 변화 최대 {M['retreat_dz'] * 1000:.2f} mm")
if MODE == "pallet":
    check("G11d 옆 드럼 3개 수평 이동 < 2 mm", M["neigh_shift"] < 0.002, f"최대 {M['neigh_shift'] * 1000:.2f} mm")
out("tracking [mm]: {" + ", ".join(f"{k}: {1000 * v:.2f}" for k, v in M["segerr"].items()) + "}")
check("G11b 경로 추종 오차 < 5 mm", M["err"] < 0.005, f"최대 {M['err'] * 1000:.2f} mm (직선 구간: 집기 하강 · 상승, 놓기 하강 · 상승)")

out("RESULT:", "ALL PASS" if not fails else f"FAIL {len(fails)}: {fails}")
rig.gui_hold(world)
app.close()
