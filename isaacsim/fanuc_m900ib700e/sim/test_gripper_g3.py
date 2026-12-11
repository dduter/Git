"""G3: 200L 드럼 (기본 380 kg) 을 갈고리로 걸어 10초 매달기 (headless).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g3.py [질량 kg: 100|380|420]
결과: isaacsim/fanuc_m900ib700e/artifacts/gripper_g3_<kg>.log

장면: 손목을 꺾어 그리퍼가 아래(-z)를 보게 하고(J5 = ±90°, 부호는 실행 중 확인), 드럼을 받침대(키네마틱) 위에
      '닫기 전 자세' (입술이 밴드 경사면보다 seat_drop 아래) 로 놓는다. 갈고리를 열림 -> 파지로 닫은 뒤 받침대를 0.10 m 내린다.
      드럼이 seat_drop 만큼 내려앉아 갈고리에 걸리고, 10초 매달린다. 팔은 움직이지 않는다 (IK 불필요).
판정 a. 받침대를 내린 뒤 드럼이 떨어지지 않음 (드럼 윗면이 파지 기준 위치 ± 5 mm)
     b. 10초 동안 미끄러짐 ≤ 2 mm (PLAN G3)
     c. 기울기 < 1° — 갈고리 4개가 고르게 앉았다는 간접 증거 (하나라도 빠지면 기운다)
     d. 드럼 축과 그리퍼 축의 수평 어긋남 < 5 mm (입술 끝-몸체 14 mm 여유 안 -> 몸체 벽 접촉 없음)
     e. 갈고리 관절이 파지 위치 유지 (± 1 mm) — 경사면이 바깥으로 미는 힘을 드라이브(나사 흉내)가 버팀
기록: 갈고리 관절 힘 (예상: 정하중 바깥 힘 = m g/4 · tan 31.2° ≈ 564 N @ 380 kg, 마찰이 있으면 더 작음), 팔 관절 토크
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
LOG = open(rig.ART_DIR / f"gripper_g3_{MASS}.log", "w")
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

# 5. 10초 매달기
worst = 0.0; eff_log = []
for k in range(int(10.0 / DT)):
    world.step(render=GUI)
    p, q = drum.get_world_pose()
    worst = max(worst, float(np.linalg.norm(p - p_start)))
    if k % 120 == 0:
        try:
            eff_log.append(art.get_measured_joint_efforts().copy())
        except Exception:  # noqa: BLE001
            pass
p_end, q_end = drum.get_world_pose()
check("G3b 10초 미끄러짐 ≤ 2 mm", worst <= 0.002, f"최대 {worst * 1000:.2f} mm")
check("G3c 기울기 < 1°", tilt_deg(q_end) < 1.0, f"{tilt_deg(q_end):.3f}°")
pb, _ = body.get_world_pose()
off = float(np.hypot(p_end[0] - tcp[0], p_end[1] - tcp[1]))
check("G3d 드럼 축 어긋남 < 5 mm (몸체 벽 접촉 없음)", off < 0.005, f"{off * 1000:.2f} mm")
hk = art.get_joint_positions()[HK]
check("G3e 갈고리 파지 위치 유지 ± 1 mm", float(np.abs(hk - rig.TARGETS["grip"]).max()) < 0.001, f"{np.round(hk * 1000, 3)} mm")
if eff_log:
    e = np.mean(eff_log[-5:], axis=0)
    expect = MASS * 9.81 / 4 * math.tan(math.radians(rig.SPEC["sizing"]["slope_deg"]))
    out(f"hook forces [N] (평균 마지막 5초): {np.round(e[HK], 1)} | 마찰 없는 예상 바깥 힘 {expect:.0f} N")
    out("arm efforts [N*m]:", {n: round(float(e[idx[n]]), 1) for n in ARM_N})
out("RESULT:", "ALL PASS" if not fails else f"FAIL {len(fails)}: {fails}")
rig.gui_hold(world)
app.close()
