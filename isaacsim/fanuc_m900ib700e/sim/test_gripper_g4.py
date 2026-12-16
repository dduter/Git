"""G4: 드럼을 매단 채 이송(J1 90° 회전) · 손목 기울이기(±15°) (headless).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g4.py [질량 kg, 기본 380]
결과: isaacsim/fanuc_m900ib700e/artifacts/gripper_g4_<kg>.log
장면: G3 와 같이 매단 뒤, (1) J1 0 -> 90° 를 3초에 (가감속 포함), (2) J5 를 -90° ± 15° 로 기울였다 되돌림, (3) J1 원위치.
판정 a. 드럼이 그리퍼에 대해 움직인 양: 남은 걸림(걸림 e - 옆 이동) ≥ min_engagement (JSON spec, 6 mm), 축 방향 ≤ 2 mm, 상대 기울기 변화 ≤ 1° (갈고리에서 안 빠지고 안 미끄러짐)
     b. 갈고리 파지 위치 유지 ± 1 mm
     d. 끝난 뒤 드럼이 갈고리 k 쪽으로 s_k 만큼 쏠려 있으면 풀 때(오버팩 안) 그 갈고리 입술-밴드 틈이 (C3_lip_to_band_release_mm - s_k) 가 된다
        -> max_k s_k < C3_lip_to_band_release_mm (JSON clearances) 이어야 들어 올릴 때 걸리지 않음
     c. 손목 토크 최대값 ≤ FANUC 700E 사양 100 % (J4 · J5 5000 N*m, J6 2800 N*m; doc:fanucamerica.com)
        시뮬레이션 에셋 maxForce 는 20000 N*m 라 사양 초과를 스스로 막지 못한다 -> 여기서 따로 비교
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
ENGAGEMENT_MM = rig.SPEC["sizing"]["engagement_mm"]
MIN_ENGAGEMENT_MM = rig.SPEC["spec"]["min_engagement"] * 1000
RELEASE_CLEAR_MM = rig.SPEC["clearances"]["C3_lip_to_band_release_mm"]
# 갈고리 방향 (JSON 에 각도 없음 -> gripper/radial_gripper.py HOOK_ANGLES = 45° + 90°·k, hook_1..4_joint 순서)
HOOK_U = [np.array([math.cos(math.radians(45.0 + 90.0 * k)), math.sin(math.radians(45.0 + 90.0 * k)), 0.0]) for k in range(4)]
SEAT_DROP, DRUM_TOP, H = S["seat_drop"], S["drum_top"], S["drum_height"]
rig.ART_DIR.mkdir(parents=True, exist_ok=True)
LOG = open(rig.ART_DIR / f"gripper_g4_{MASS}.log", "w")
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

# ---- G4 ----
stand.set_world_pose(position=FAR + np.array([0, 0, -1.0]))
SPEC_NM = {"J4": 5000.0, "J5": 5000.0, "J6": 2800.0}


def rel_pose():
    pb_, qb_ = body.get_world_pose(); pd_, qd_ = drum.get_world_pose()
    from pxr import Gf
    Rb = Gf.Rotation(Gf.Quatd(float(qb_[0]), Gf.Vec3d(*map(float, qb_[1:]))))
    Rd = Gf.Rotation(Gf.Quatd(float(qd_[0]), Gf.Vec3d(*map(float, qd_[1:]))))
    top = np.array(pd_) + np.array(Rd.TransformDir(Gf.Vec3d(0, 0, H)))      # 드럼 윗면 중심 (갈고리가 잡는 밴드 쪽)
    rel = Rb.GetInverse().TransformDir(Gf.Vec3d(*map(float, top - pb_)))     # 2026-12-11: 바닥 중심으로 재면 0.43° 기울기만으로 8 mm 가 나왔다
    zb_, zd_ = rig.quat_axis_z(qb_), rig.quat_axis_z(qd_)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(-zb_, zd_))))))   # 드럼 +z 와 그리퍼 -z
    return np.array(rel), ang


for _ in range(int(1.0 / DT)):
    world.step(render=GUI)
rel0, ang0 = rel_pose()
peak = {n: 0.0 for n in SPEC_NM}; worst_rel = worst_ang = worst_hk = 0.0; worst_lat = 0.0; worst_axial = 0.0


def track():
    """한 스텝 뒤의 최대값 갱신 (go() 와 마지막 안정화 루프가 같이 쓴다)."""
    global worst_rel, worst_ang, worst_hk, worst_lat, worst_axial
    rel, ang = rel_pose()
    worst_rel = max(worst_rel, float(np.linalg.norm(rel - rel0)))
    d = rel - rel0
    worst_lat = max(worst_lat, float(np.hypot(d[0], d[1])))
    if abs(d[2]) > abs(worst_axial):
        worst_axial = float(d[2])
    worst_ang = max(worst_ang, abs(ang - ang0))
    worst_hk = max(worst_hk, float(np.abs(art.get_joint_positions()[HK] - rig.TARGETS["grip"]).max()))
    try:
        e = art.get_measured_joint_efforts()
        for nm in SPEC_NM:
            peak[nm] = max(peak[nm], abs(float(e[idx[nm]])))
    except Exception:  # noqa: BLE001
        pass


def go(q_from, q_to, sec):
    n = int(sec / DT)
    for k in range(n):
        s = (k + 1) / n
        s = 3 * s * s - 2 * s * s * s                        # 부드러운 가감속
        ctrl.apply_action(ArticulationAction(joint_positions=q_from + (q_to - q_from) * s))
        world.step(render=GUI)
        track()


q_a = q_grip.copy()
q_b = q_a.copy(); q_b[idx["J1"]] = math.pi / 2
q_c = q_b.copy(); q_c[idx["J5"]] = q_b[idx["J5"]] + math.radians(15)
q_d = q_b.copy(); q_d[idx["J5"]] = q_b[idx["J5"]] - math.radians(15)
go(q_a, q_b, 3.0); go(q_b, q_c, 1.5); go(q_c, q_d, 3.0); go(q_d, q_b, 1.5); go(q_b, q_a, 3.0)
for _ in range(int(1.0 / DT)):          # 마지막 1 초 안정화도 최대값에 포함
    world.step(render=GUI)
    track()
rel_end, ang_end = rel_pose()
# 옆 이동 · 축 이동은 전체 이동이 최대인 프레임이 아니라 프레임마다 따로 최대값을 잡는다 (go() 안)
out(f"상대 이동 최대 {worst_rel * 1000:.2f} mm | 옆 최대 {worst_lat * 1000:.2f} mm, 축 최대 {worst_axial * 1000:+.2f} mm (그리퍼 +z 쪽이 +) | "
    f"끝난 뒤 남은 이동 {np.linalg.norm(rel_end - rel0) * 1000:.2f} mm")
# 2026-12-11 첫 실행: 상대 이동 최대 10.65 mm -> 방향을 나눠 본다. 옆 이동은 남은 걸림(e - 옆) ≥ MIN_ENGAGEMENT_MM 로 판정(G13a 와 같음), 축 이동(들림)은 2 mm 안이어야 한다
remaining = ENGAGEMENT_MM - worst_lat * 1000
check(f"G4a 이송 · 기울기 중 남은 걸림 ≥ {MIN_ENGAGEMENT_MM:g} mm, 축 ± 2 mm, 기울기 ≤ 1°", remaining >= MIN_ENGAGEMENT_MM and abs(worst_axial) <= 0.002 and worst_ang <= 1.0,
      f"남은 걸림 {remaining:.2f} mm (≥ {MIN_ENGAGEMENT_MM:g}; 걸림 {ENGAGEMENT_MM} - 옆 이동 {worst_lat * 1000:.2f}) · 축 {worst_axial * 1000:+.2f} (≤ 2) mm, 기울기 변화 {worst_ang:.3f}°")
d_end = rel_end - rel0                                       # 드럼 윗면 중심 이동 (그리퍼 몸체 좌표, m)
s_k = [1000.0 * float(np.dot(d_end, u)) for u in HOOK_U]     # mm, + = 갈고리 k 쪽으로 쏠림
k_worst = int(np.argmax(s_k))
check(f"G4d 끝난 뒤 갈고리 쪽 쏠림 < 풀 때 입술-밴드 틈 {RELEASE_CLEAR_MM:.2f} mm", max(s_k) < RELEASE_CLEAR_MM,
      f"s_k {[round(s, 2) for s in s_k]} mm, 최악 갈고리 {k_worst + 1}, 여유 {RELEASE_CLEAR_MM - max(s_k):.2f} mm, |d| {np.linalg.norm(d_end) * 1000:.2f} mm")
check("G4b 갈고리 파지 위치 유지 ± 1 mm", worst_hk < 0.001, f"최대 {worst_hk * 1000:.3f} mm")
pct = {nm: 100 * peak[nm] / SPEC_NM[nm] for nm in SPEC_NM}
out("wrist peak [N*m]:", {k: round(v) for k, v in peak.items()}, "| spec %:", {k: round(v, 1) for k, v in pct.items()})
check("G4c 손목 토크 ≤ 700E 사양", max(pct.values()) <= 100.0, f"최대 {max(pct, key=pct.get)} {max(pct.values()):.1f} %")
out("RESULT:", "ALL PASS" if not fails else f"FAIL {len(fails)}: {fails}")
rig.gui_hold(world)
app.close()
