"""G10: 팔레트 2x2 의 마지막 칸에 매단 드럼 놓기 (headless).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g10.py [질량 kg, 기본 380] [드럼 간격 m, 기본 0.625]
결과: isaacsim/fanuc_m900ib700e/artifacts/gripper_g10_<kg>.log
장면: G3 와 같이 드럼을 매단 뒤, 드럼 3개가 이미 놓인 팔레트(키네마틱)를 아래에서 올려 남은 칸에 넣는다 (G8 과 같은 상대 운동).
      옆 드럼은 그리퍼 x · y 축 방향 (갈고리는 대각선 45° 방향, PLAN v4 C7). 간격 0.625 m 는 assumed (팔레트 크기 TODO).
      바닥에 닿은 뒤 5 mm 더 올리고 갈고리를 '열림' 까지 연 다음 팔레트를 0.2 m 내린다.
판정 a. 놓는 동안 갈고리 위치 변화 < 1 mm, 매단 드럼 수평 어긋남 < 5 mm
     b. 열림 위치 도달 ± 1 mm (옆 드럼에 안 걸림)
     c. 옆 드럼 3개가 팔레트에 대해 움직인 양 < 2 mm (갈고리 · 드럼이 안 부딪힘)
     d. 팔레트를 내리면 놓은 드럼도 함께 내려감 (바닥 - 팔레트 윗면 0 ± 3 mm)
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
LOG = open(rig.ART_DIR / f"gripper_g10_{MASS}.log", "w")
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
# 팔레트 · 옆 드럼은 처음부터 만들어 멀리 둔다. 2026-12-11: 중간에 world.reset + 순간이동으로 되살리면 매단 드럼이 튕겼다 (팀 에셋에서 재현)
PITCH = float(sys.argv[2]) if len(sys.argv) > 2 else 0.625
PT = 0.10                                                            # 팔레트 두께
pallet = world.scene.add(FixedCuboid("/World/Pallet", name="pallet", position=FAR + np.array([0, 0, -3.0]),
                                      scale=np.array([2 * PITCH + 0.1, 2 * PITCH + 0.1, PT]), color=np.array([0.55, 0.4, 0.25])))
UsdPhysics.RigidBodyAPI.Apply(get_current_stage().GetPrimAtPath("/World/Pallet")).CreateKinematicEnabledAttr(True)
nb_prims = []
for k in range(3):
    path = f"/World/Neighbor{k}"
    add_reference_to_stage(rig.drum_asset(380), path)
    rig.prepare_drum(get_current_stage(), path, 380)
    nb = SingleRigidPrim(path, name=f"nb{k}"); world.scene.add(nb)
    nb_prims.append(nb)
art = SingleArticulation(prim_path=root, name="fanuc_gripper"); world.scene.add(art)
drum = SingleRigidPrim(drum_path, name="drum"); world.scene.add(drum)
world.reset(); art.initialize()
for k, nb in enumerate(nb_prims):
    nb.set_world_pose(position=FAR + np.array([0.0, 2.0 + 1.0 * k, 0.05]))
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

# ---- G10 ----
stand.set_world_pose(position=FAR + np.array([0, 0, -1.0]))
p_hang, _ = drum.get_world_pose()
_, qb = body.get_world_pose()
from pxr import Gf  # noqa: E402
Rb = Gf.Rotation(Gf.Quatd(float(qb[0]), Gf.Vec3d(*map(float, qb[1:]))))
ex = np.array(Rb.TransformDir(Gf.Vec3d(1, 0, 0))); ex[2] = 0; ex /= np.linalg.norm(ex)
ey = np.array(Rb.TransformDir(Gf.Vec3d(0, 1, 0))); ey[2] = 0; ey /= np.linalg.norm(ey)
c_xy = np.array([p_hang[0], p_hang[1], 0.0])
centre = c_xy + 0.5 * PITCH * (ex + ey)                              # 2x2 의 가운데
nbs = [(nb_prims[k], PITCH * off) for k, off in enumerate((ex, ey, ex + ey))]
z_contact = p_hang[2] - PT / 2                                       # 팔레트 중심 z 가 이 값이면 윗면 = 드럼 바닥
z = z_contact - 0.95


def place(zc):
    pallet.set_world_pose(position=np.array([centre[0], centre[1], zc]))


place(z)
for nb, off in nbs:
    nb.set_world_pose(position=np.array([c_xy[0] + off[0], c_xy[1] + off[1], z + PT / 2 + 0.002]))
for _ in range(int(1.0 / DT)):
    world.step(render=GUI)
wait_still("팔레트 준비 뒤")


def nb_rel():
    return [nb.get_world_pose()[0] - np.array([centre[0], centre[1], z]) for nb, _ in nbs]


rel0 = nb_rel()
_pd0 = drum.get_world_pose()[0]
for _k, (_nb, _) in enumerate(nbs):
    _pn = _nb.get_world_pose()[0]
    out(f"  diag start: nb{_k} pos [mm] {np.round(np.array(_pn) * 1000, 1)} horiz dist to hanging drum {float(np.hypot(_pn[0] - _pd0[0], _pn[1] - _pd0[1])) * 1000:.1f} mm")
hk_ref = art.get_joint_positions()[HK].copy(); worst_hk = worst_off = 0.0
p_hang, _ = drum.get_world_pose(); z_contact = p_hang[2] - PT / 2
diag_n = 0; diag_jumped = False
while z < z_contact + 0.005:
    v = 0.2 if z < z_contact - 0.05 else 0.05
    z = min(z + v * DT, z_contact + 0.005); place(z)
    world.step(render=GUI)
    pd, _ = drum.get_world_pose()
    diag_n += 1
    _hk_now = art.get_joint_positions()[HK]
    if (not diag_jumped) and float(np.abs(_hk_now - hk_ref).max()) > 0.001:
        diag_jumped = True
        out(f"  diag JUMP t={diag_n * DT:.3f}s z={z:.4f} hooks [mm] {np.round(_hk_now * 1000, 2)} drum [mm] {np.round(np.array(pd) * 1000, 1)} nb rel [mm] {[np.round(np.array(r) * 1000, 1).tolist() for r in nb_rel()]}")
    if diag_n % 30 == 0:
        out(f"  diag t={diag_n * DT:.2f}s z={z:.4f} hooks [mm] {np.round(_hk_now * 1000, 2)} drum [mm] {np.round(np.array(pd) * 1000, 1)} nb rel [mm] {[np.round(np.array(r) * 1000, 1).tolist() for r in nb_rel()]}")
    worst_hk = max(worst_hk, float(np.abs(art.get_joint_positions()[HK] - hk_ref).max()))
    worst_off = max(worst_off, float(np.hypot(pd[0] - p_hang[0], pd[1] - p_hang[1])))
for _ in range(int(0.5 / DT)):
    world.step(render=GUI)
check("G10a 놓는 동안 갈고리 · 매단 드럼 그대로", worst_hk < 0.001 and worst_off < 0.005,
      f"갈고리 변화 {worst_hk * 1000:.2f} mm, 드럼 어긋남 {worst_off * 1000:.2f} mm")
q_open = q_grip.copy()
for i in HK:
    q_open[i] = rig.TARGETS["open"]
ctrl.apply_action(ArticulationAction(joint_positions=q_open))
for _ in range(int((rig.TARGETS["open"] / rig.SPEC["joints"]["velocity_m_s"] + 1.0) / DT)):
    world.step(render=GUI)
hk = art.get_joint_positions()[HK]
check("G10b 열림 위치 도달 ± 1 mm", float(np.abs(hk - rig.TARGETS["open"]).max()) < 0.001, f"{np.round(hk * 1000, 2)} mm")
r1 = nb_rel()
hor = [float(np.hypot(*(a - b)[:2])) for a, b in zip(r1, rel0)]
gaps = [float(nb.get_world_pose()[0][2] - (z + PT / 2)) for nb, _ in nbs]
out("옆 드럼: rel0", [np.round(v * 1000, 1).tolist() for v in rel0], "-> rel1", [np.round(v * 1000, 1).tolist() for v in r1])
# 2026-12-11 첫 실행: 셋 다 24.41 mm 로 같았다 -> 수평 이동과 바닥 틈을 나눠 본다
check("G10c 옆 드럼 3개가 팔레트 위에서 수평으로 그대로 (< 2 mm), 바닥에 앉아 있음 (틈 ± 3 mm)", max(hor) < 0.002 and max(abs(g) for g in gaps) < 0.003,
      "수평 mm " + ", ".join(f"{m * 1000:.2f}" for m in hor) + " | 바닥 틈 mm " + ", ".join(f"{g * 1000:+.2f}" for g in gaps))
z_top = z
for k in range(int(4.0 / DT)):
    z = z_top - 0.05 * (k + 1) * DT; place(z); world.step(render=GUI)
for _ in range(int(1.0 / DT)):
    world.step(render=GUI)
pd, qd = drum.get_world_pose()
gap = pd[2] - (z + PT / 2)
check("G10d 놓은 드럼이 팔레트와 함께 내려감", abs(gap) < 0.003 and tilt_deg(qd) < 2.0, f"드럼 바닥 - 팔레트 윗면 {gap * 1000:+.2f} mm, 기울기 {tilt_deg(qd):.2f}°")
out(f"드럼 간격 {PITCH} m")
out("RESULT:", "ALL PASS" if not fails else f"FAIL {len(fails)}: {fails}")
rig.gui_hold(world)
app.close()
