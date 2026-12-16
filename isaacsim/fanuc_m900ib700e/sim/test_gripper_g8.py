"""G8: 매단 200L 드럼을 320L 오버팩에 넣고 갈고리를 '오버팩 안 해제' 위치로 풀기 (headless).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g8.py [질량 kg, 기본 380]
결과: isaacsim/fanuc_m900ib700e/artifacts/gripper_g8_<kg>.log

장면: G3 와 같이 드럼을 갈고리에 매단 뒤(팔은 고정), 오버팩(키네마틱)을 아래에서 올려 드럼을 넣는다.
      (로봇이 내려가는 것과 상대 운동이 같다. IK 없이 오버팩 쪽을 움직인다.)
      빠르게 0.2 m/s 로 올리다 바닥판-드럼 바닥 50 mm 전부터 0.05 m/s (청사진의 무충격 안착 규칙),
      바닥판이 드럼에 닿은 뒤 5 mm 더 올려 입술을 경사면에서 띄우고, 갈고리를 '오버팩 안 해제' 위치로 연다.
      그다음 오버팩을 0.2 m 내려 드럼이 오버팩과 함께 내려가는지(갈고리에 안 걸려 있는지) 본다.
판정 a. 넣는 동안 갈고리 위치 변화 < 1 mm · 드럼 수평 어긋남 < 5 mm (갈고리 · 드럼이 오버팩 벽에 안 닿음)
     b. 해제 위치(14.0 mm) 도달 ± 1 mm (막대가 안벽에 안 걸림, 막대-안벽 여유 3.9 mm 설계)
     c. 오버팩을 내리면 드럼이 함께 내려감: 드럼 바닥 - 오버팩 바닥판 윗면 = 0 ± 3 mm
     d. 드럼 낙하 충격: 안착 순간 드럼 수직 속도 ≤ 0.06 m/s
"""
import math
import sys
from pathlib import Path

from isaacsim import SimulationApp
import os
GUI = os.environ.get("ISAAC_GUI") == "1"            # 화면 띄우기: ISAAC_GUI=1 DISPLAY=:1
app = SimulationApp({"headless": not GUI})

import numpy as np  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gripper_rig as rig  # noqa: E402
rig.import_gripper()

from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.objects import FixedCuboid  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import PhysxSchema, Usd, UsdPhysics  # noqa: E402

MASS = int(float(sys.argv[1])) if len(sys.argv) > 1 else 380
S = rig.SPEC["spec"]
SEAT_DROP, DRUM_TOP, H = S["seat_drop"], S["drum_top"], S["drum_height"]
rig.ART_DIR.mkdir(parents=True, exist_ok=True)
LOG = open(rig.ART_DIR / f"gripper_g8_{MASS}.log", "w")
fails = []


def out(*a):
    s = " ".join(map(str, a))
    LOG.write(s + "\n"); LOG.flush(); print(s, flush=True)


def check(name, ok, detail=""):
    out(("PASS " if ok else "FAIL ") + name + (" | " + detail if detail else ""))
    if not ok:
        fails.append(name)


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rig.quat_axis_z(q)[2]))))


DT = 1.0 / 120.0
world = World(stage_units_in_meters=1.0, physics_dt=DT, rendering_dt=DT)
world.scene.add_default_ground_plane()
root, info = rig.build()
out("drum asset:", rig.asset_label())
FAR = np.array([6.0, 0.0, 0.0])
drum_path = "/World/Drum"
add_reference_to_stage(rig.drum_asset(MASS), drum_path)
rig.prepare_drum(get_current_stage(), drum_path, MASS)
stand = world.scene.add(FixedCuboid("/World/Stand", name="stand", position=FAR + np.array([0, 0, -1.0]),
                                    scale=np.array([0.5, 0.5, 0.5]), color=np.array([0.3, 0.3, 0.3])))
UsdPhysics.RigidBodyAPI.Apply(get_current_stage().GetPrimAtPath("/World/Stand")).CreateKinematicEnabledAttr(True)
art = SingleArticulation(prim_path=root, name="fanuc_gripper"); world.scene.add(art)
drum = SingleRigidPrim(drum_path, name="drum"); world.scene.add(drum)
world.reset(); art.initialize()
rig.gui_setup(world)
names = list(art.dof_names); idx = {n: i for i, n in enumerate(names)}
ARM_N = rig.fanuc_asset.select([])[0].ARM
check("G 준비: 갈고리 관절 4개가 로봇 articulation 안", all(h in idx for h in rig.HOOKS), f"dofs={names}")
if not all(h in idx for h in rig.HOOKS):
    out("RESULT:", f"FAIL {len(fails)}: {fails}"); app.close(); sys.exit(1)
ARM = [idx[n] for n in ARM_N]
HK = [idx[n] for n in rig.HOOKS]
ctrl = art.get_articulation_controller()
kp, kd = [np.array(x, float).reshape(-1) for x in ctrl.get_gains()]
for n in ARM_N:
    kp[idx[n]], kd[idx[n]] = 1e8, 1e7                       # 팔은 단단히 고정 (그리퍼 거동만 본다, play_fanuc B 와 같은 값)
ctrl.set_gains(kp, kd)
body = SingleXFormPrim(info["body"])
drum.set_world_pose(position=FAR + np.array([0, 0, 0.2]))

# 진단: 갈고리 링크에 접촉 기록 (첫 실행 2026-12-11 에 갈고리가 20.5 mm 에서 멈춰서 원인을 찍는다)
stage = get_current_stage()
hook_links = [p for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Gripper")) if p.GetName().startswith("hook_") and p.HasAPI(UsdPhysics.RigidBodyAPI)]
for p in hook_links:
    PhysxSchema.PhysxContactReportAPI.Apply(p).CreateThresholdAttr(0.0)
world.reset(); art.initialize(); ctrl.set_gains(kp, kd)


def contacts():
    try:
        from omni.physx import get_physx_simulation_interface
        from pxr import PhysicsSchemaTools
        rep = get_physx_simulation_interface().get_full_contact_report()   # 5.1: (headers, data, friction anchors)
        headers = rep[0]
        pairs = set()
        for h in headers:
            a = str(PhysicsSchemaTools.intToSdfPath(h.actor0)); b = str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            ca = str(PhysicsSchemaTools.intToSdfPath(h.collider0)); cb = str(PhysicsSchemaTools.intToSdfPath(h.collider1))
            pairs.add(f"{ca} <-> {cb}")
        return sorted(pairs)
    except Exception as e:  # noqa: BLE001
        return [f"contact report 실패: {e!r}"]


def move_hooks(q_base, target, label):
    q = q_base.copy()
    for i in HK:
        q[i] = target
    ctrl.apply_action(ArticulationAction(joint_positions=q))
    wait = abs(target - float(np.mean(art.get_joint_positions()[HK]))) / rig.SPEC["joints"]["velocity_m_s"] + 1.0
    seen = set()
    for k in range(int(wait / DT)):
        world.step(render=GUI)
        seen.update(contacts())
        if k % 12 == 0:
            out(f"  {label} t={k * DT:.2f}s hooks [mm] {np.round(art.get_joint_positions()[HK] * 1000, 2)}")
    out(f"  {label} 접촉 쌍:", sorted(seen)[:12] if seen else "없음")
    return art.get_joint_positions()[HK]


def settle(q, sec):
    """목표를 주고 기다린다 (순간이동 안 함)."""
    ctrl.apply_action(ArticulationAction(joint_positions=q))
    for _ in range(int(sec / DT)):
        world.step(render=GUI)


# 1. 손목을 -90° 로 (그리퍼가 아래). 순간이동 대신 2초 동안 구동한다.
#    2026-12-11: world.reset 직후 첫 set_joint_positions 순간이동에서 그리퍼가 튕겨 나갔다 (갈고리 끼임 · 팔 처짐의 원인)
pose = np.zeros(len(names)); pose[idx["J5"]] = -math.pi / 2
for i in HK:
    pose[i] = rig.TARGETS["open"]
q0 = art.get_joint_positions().copy()
for k in range(int(2.0 / DT)):
    s = (k + 1) * DT / 2.0
    s = 3 * s * s - 2 * s * s * s
    ctrl.apply_action(ArticulationAction(joint_positions=q0 + (pose - q0) * s))
    world.step(render=GUI)
for _ in range(int(0.5 / DT)):
    world.step(render=GUI)
pb_try, qb = body.get_world_pose()
out(f"  J5 -90°: 그리퍼 +z {np.round(rig.quat_axis_z(qb), 3)}, 위치 {np.round(pb_try, 3)}")
if rig.quat_axis_z(qb)[2] >= -0.99:
    pose = None
check("G3 준비: 그리퍼가 아래를 봄", pose is not None, f"J5 = {None if pose is None else round(pose[idx['J5']], 3)}")


def wait_still(label, tol=0.0005, window=0.5, limit=5.0):
    """팔이 멈출 때까지 (그리퍼 위치 변화 < tol / window). 2026-12-11: 순간이동 직후 0.5초만 기다려 TCP 가 실행마다 최대 70 mm 달랐다."""
    t = 0.0; last, _ = body.get_world_pose()
    while t < limit:
        for _ in range(int(window / DT)):
            world.step(render=GUI)
        t += window
        now, _ = body.get_world_pose()
        if np.linalg.norm(now - last) < tol:
            out(f"  {label}: 팔 정지 확인 {t:.1f}s, 그리퍼 z {now[2]:.4f}"); return True
        last = now
    out(f"  {label}: {limit}s 안에 멈추지 않음 (마지막 변화 {np.linalg.norm(now - last) * 1000:.2f} mm)"); return False


if pose is not None:
    settle(pose, 0.5)
    check("G3 준비: 팔 정지", wait_still("아래 자세"))
if pose is None:
    out("RESULT:", f"FAIL {len(fails)}: {fails}"); app.close(); sys.exit(1)
hk0 = move_hooks(pose, rig.TARGETS["grip"], "드럼 없이 닫기")
check("G3 진단: 드럼 없이 아래 자세에서 끝까지 닫힘", float(np.abs(hk0).max()) < 0.001, f"{np.round(hk0 * 1000, 2)} mm")
hk0 = move_hooks(pose, rig.TARGETS["open"], "드럼 없이 열기")
wait_still("드럼 놓기 전")
pb, qb = body.get_world_pose()
down = rig.quat_axis_z(qb)
tcp = pb + DRUM_TOP * down                                   # 파지 기준: 앉았을 때 드럼 윗면 중심
out(f"gripper body {np.round(pb, 4)}, +z {np.round(down, 4)}, TCP (seated drum top) {np.round(tcp, 4)}")

# 2. 드럼을 '닫기 전 자세' 로: 윗면 = TCP 보다 seat_drop 위 (그리퍼 쪽)
top0 = tcp[2] + SEAT_DROP
drum_pos = np.array([tcp[0], tcp[1], top0 - H])
stand.set_world_pose(position=np.array([tcp[0], tcp[1], drum_pos[2] - 0.25]))
drum.set_world_pose(position=drum_pos, orientation=np.array([1.0, 0, 0, 0]))
drum.set_linear_velocity(np.zeros(3)); drum.set_angular_velocity(np.zeros(3))
settle(pose, 1.0)
wait_still("드럼 놓은 뒤")
pb2, _ = body.get_world_pose()
check("G3 준비: 드럼 놓는 동안 그리퍼 위치 그대로", np.linalg.norm(pb2 - pb) < 0.001, f"{np.linalg.norm(pb2 - pb) * 1000:.2f} mm")
p, q = drum.get_world_pose()
out(f"drum on stand: top z {p[2] + H:.4f} (기대 {top0:.4f}), tilt {tilt_deg(q):.2f}°")

# 3. 닫기
hk = move_hooks(pose, rig.TARGETS["grip"], "드럼 앞에서 닫기")
out("hooks after close [mm]:", np.round(hk * 1000, 2))
# 진단: 갈고리 1 방향으로 바깥(0.5 m)에서 축 쪽으로 쏜 광선이 지나는 콜라이더 전부 (높이별)
try:
    from omni.physx import get_physx_scene_query_interface
    sq = get_physx_scene_query_interface()
    h1 = SingleXFormPrim([p for p in hook_links if p.GetName() == "hook_1"][0].GetPath().pathString)
    hp, _ = h1.get_world_pose()
    dp, _ = drum.get_world_pose()
    u = np.array([hp[0] - dp[0], hp[1] - dp[1], 0.0]); u /= np.linalg.norm(u)
    for zd in (0.830, 0.845, 0.855, 0.862, 0.869, 0.880, 0.900):
        o = np.array([dp[0], dp[1], dp[2] + zd]) + 0.5 * u
        hits = []
        sq.raycast_all(tuple(o), tuple(-u), 0.5, lambda h: hits.append((round((0.5 - h.distance) * 1000, 1), str(h.collision).split("/World/")[-1])) or True)
        out(f"  ray z_d={zd * 1000:.0f}: " + ", ".join(f"r={r} {c}" for r, c in sorted(hits, reverse=True)[:6]))
except Exception as e:  # noqa: BLE001
    out("  ray 진단 실패:", repr(e))
# 진단 2: 멈춘 상태의 갈고리 힘 · 적용된 목표, 그리고 드럼을 치우면 다시 닫히는지
try:
    eff = art.get_measured_joint_efforts()
    out("  stuck hook efforts [N]:", np.round(eff[HK], 1), "| applied targets:", np.round(np.array(ctrl.get_applied_action().joint_positions)[HK], 4))
except Exception as e:  # noqa: BLE001
    out("  effort 진단 실패:", repr(e))
q_grip = pose.copy()
for i in HK:
    q_grip[i] = rig.TARGETS["grip"]

# 4. 받침대 내리기 (2초 동안 0.10 m)
sp, _ = stand.get_world_pose()
for k in range(int(2.0 / DT)):
    stand.set_world_pose(position=sp - np.array([0, 0, 0.10 * (k + 1) * DT / 2.0]))
    world.step(render=GUI)
for _ in range(int(1.0 / DT)):
    world.step(render=GUI)
p_start, q_start = drum.get_world_pose()
top_start = p_start[2] + H
check("G3a 드럼이 갈고리에 걸림 (윗면 ≈ 파지 기준)", abs(top_start - tcp[2]) < 0.005,
      f"윗면 z {top_start:.4f} / 파지 기준 {tcp[2]:.4f} (차 {1000 * (top_start - tcp[2]):+.1f} mm)")

# ---- G8 ----
OP = "/World/Overpack"
_op_usd, FLOOR = rig.overpack_asset()
add_reference_to_stage(_op_usd, OP)
_kin = rig.prepare_overpack_kinematic(get_current_stage(), OP)
out("overpack kinematic:", _kin)
p_hang, _ = drum.get_world_pose()
stand.set_world_pose(position=FAR + np.array([0, 0, -1.0]))       # 받침대 치우기
from isaacsim.core.prims import SingleXFormPrim as _X  # noqa: E402
op = _X(_kin[0])                                   # 키네마틱 강체 prim 을 직접 움직인다 (팀 에셋은 /Overpack320L/Body)
z_contact = p_hang[2] - FLOOR                                      # 오버팩 원점 z 가 이 값이면 바닥판이 드럼 바닥에 닿음
z = z_contact - 0.95
op.set_world_pose(position=np.array([p_hang[0], p_hang[1], z]))
for _ in range(10):
    world.step(render=GUI)
hk_ref = art.get_joint_positions()[HK].copy()
worst_hk = worst_off = 0.0; v_touch = None
while z < z_contact + 0.005:
    v = 0.2 if z < z_contact - 0.05 else 0.05
    z = min(z + v * DT, z_contact + 0.005)
    op.set_world_pose(position=np.array([p_hang[0], p_hang[1], z]))
    world.step(render=GUI)
    pd, _ = drum.get_world_pose()
    worst_hk = max(worst_hk, float(np.abs(art.get_joint_positions()[HK] - hk_ref).max()))
    worst_off = max(worst_off, float(np.hypot(pd[0] - p_hang[0], pd[1] - p_hang[1])))
    if v_touch is None and z >= z_contact:
        v_touch = float(abs(drum.get_linear_velocity()[2])) if hasattr(drum, "get_linear_velocity") else None
for _ in range(int(0.5 / DT)):
    world.step(render=GUI)
check("G8a 넣는 동안 갈고리 · 드럼이 벽에 안 닿음", worst_hk < 0.001 and worst_off < 0.005,
      f"갈고리 변화 최대 {worst_hk * 1000:.2f} mm, 드럼 어긋남 최대 {worst_off * 1000:.2f} mm")
pd, _ = drum.get_world_pose()
out(f"오버팩 바닥판 닿은 뒤: 드럼 바닥 - 바닥판 = {1000 * (pd[2] - (z + FLOOR)):+.2f} mm, 안착 속도 {v_touch}")
check("G8d 안착 속도 ≤ 0.06 m/s", v_touch is not None and v_touch <= 0.06, f"{v_touch}")
q_rel = q_grip.copy()
for i in HK:
    q_rel[i] = rig.TARGETS["release_in_overpack"]
ctrl.apply_action(ArticulationAction(joint_positions=q_rel))
for _ in range(int((rig.TARGETS["release_in_overpack"] / rig.SPEC["joints"]["velocity_m_s"] + 1.0) / DT)):
    world.step(render=GUI)
hk = art.get_joint_positions()[HK]
check("G8b 오버팩 안 해제 위치 도달 ± 1 mm", float(np.abs(hk - rig.TARGETS["release_in_overpack"]).max()) < 0.001,
      f"{np.round(hk * 1000, 2)} mm (목표 {rig.TARGETS['release_in_overpack'] * 1000:.1f})")
z_top = z
for k in range(int(4.0 / DT)):                                     # 0.2 m 를 4초에
    z = z_top - 0.05 * (k + 1) * DT
    op.set_world_pose(position=np.array([p_hang[0], p_hang[1], z]))
    world.step(render=GUI)
for _ in range(int(1.0 / DT)):
    world.step(render=GUI)
pd, qd = drum.get_world_pose()
gap = pd[2] - (z + FLOOR)
check("G8c 드럼이 오버팩과 함께 내려감 (갈고리에서 빠짐)", abs(gap) < 0.003 and tilt_deg(qd) < 2.0,
      f"드럼 바닥 - 바닥판 {gap * 1000:+.2f} mm, 오버팩 {1000 * (z - z_top):+.0f} mm 이동, 기울기 {tilt_deg(qd):.2f}°")
out("RESULT:", "ALL PASS" if not fails else f"FAIL {len(fails)}: {fails}")
rig.gui_hold(world)
app.close()
