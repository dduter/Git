"""ARM #1 팔레트 보충 배치 평가기 (순수 Python/NumPy — isaacsim · omni · pxr · rclpy import 금지).

배치 = 중준위 적재 위치 load_a, 저준위 적재 위치 load_b, ARM #1 팔레트 보충 스택 arm1_pallet_stack.
판정 코드 접두어: REACH_ · SWING_ · FOOTPRINT_ · FORKLIFT_ · PAYLOAD_ · CONFIG_.
장착 yaw (cells.kuka_1_sorter.yaw_deg) 는 최적화 대상: IK 좌표계는 월드 → 베이스 변환
(XY 를 -장착 yaw 로 회전, z 는 base z 를 뺌), 툴 월드 yaw 0 → IK yaw = -장착 yaw.

높이 규칙 (기존 DualFanucSafetyPlanner 와 동일):
- 컨베이어 픽업 접근 2.38 m, 닫힘 = 표면 0.65 + 드럼 0.884 + 드럼상단 TCP 0.200 - 안착하강 0.012 = 1.722 m.
- 드럼 안착 = floor_z + 0.15(팔레트) + 0.884 + 0.200 - 0.005 m.
- 팔레트 운반(다른 도크 위) 플랜지 z = 다른 도크 floor_z + 0.15 + 0.884 + 0.10 + 0.15 + TCP.
- 스택 k 단 집기 플랜지 z = floor_z + k*0.15 + TCP.

지게차 판정(_forklift_report)은 forklift_safety 의 실제 도킹 계획(dock_points/_dock_steps)을
사용해 진입 축·정렬 회전·미션 외피·스윕·차선 연결을 검사한다. 미션 오라클은
plan_clean_pallet_exchange_mission(만재 팔레트를 저장 슬롯으로),
plan_arm1_stack_local_unload(ARM #1 스택 진입), plan_buffer_local_dock(임시 거치)이다.
최적화기(optimize_layout)는
격자 탐색 + 장착 yaw 5° 전 범위 + 바닥 우선으로 두 툴 오프셋(0.185/0.260) 모두 통과하는 배치를 반환한다.
"""
from __future__ import annotations

import copy
import json
import math
import os
import sys
from functools import lru_cache
from itertools import product
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

FACILITY_DIR = Path(__file__).resolve().parent          # isaacsim/scene/facility
SCENE_DIR = FACILITY_DIR.parent                          # isaacsim/scene
ISAACSIM_ROOT = SCENE_DIR.parent                         # isaacsim
FANUC_DIR = ISAACSIM_ROOT / "fanuc_m900ib700e"

for _p in (SCENE_DIR, ISAACSIM_ROOT, FANUC_DIR, FANUC_DIR / "motion", FANUC_DIR / "gripper"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import kinematics as K                                    # noqa: E402
import payload_check as PC                                # noqa: E402
from facility.layout_spec import compute_facility_walls   # noqa: E402
from forklift_b import forklift_safety as FS              # noqa: E402

# --------------------------------------------------------------------------------------
# 상수 (사양 테스트 test_pallet_layout.py 가 고정)
# --------------------------------------------------------------------------------------
PALLET_SIZE_M = 1.36
PALLET_HEIGHT_M = 0.15
PALLET_MASS_KG = 55.0
PALLET_TOP_TCP_CANDIDATES_M = (0.185, 0.260)
JOINT_MARGIN_MIN_DEG = 5.0
STACK_COUNT_TEST = 5

# 기하·간격 (HANDOFF 개정 1)
PLINTH_RADIUS_M = 0.58          # ARM #1 받침 원 반경
PALLET_EDGE_GAP_M = 0.30        # 팔레트끼리 / 받침 / 벽·문 최소 간격
CONVEYOR_GAP_M = 0.20           # 컨베이어 벨트와 최소 간격
FORKLIFT_GAP_M = 0.30           # 지게차 주행 외피와 최소 간격
CONVEYOR_BELT_WIDTH_M = 0.88
PICKUP_APPROACH_Z_M = 2.38      # HIGH_CLEARANCE_EE_Z_WORLD_M
PICKUP_SURFACE_Z_M = 0.65       # 컨베이어 표면
DRUM_H_M = 0.884
DRUM_TOP_TCP_M = 0.200
SEAT_DROP_M = 0.012
DRUM_BOTTOM_MIN_M = 1.24        # 든 드럼 바닥 하한
CONVEYOR_NORTH_Y_MAX_M = 20.20  # 컨베이어 북쪽 이송 한계 (pickup_y 20.00 + 0.20)
FLOOR_Z_MIN_M = 0.0
FLOOR_Z_MAX_M = 0.60
FLOOR_STEP_M = 0.05
STACK_APPROACH_CLEAR_M = 0.30   # 스택 집기 위 접근 여유
PAYLOAD_MAX_PCT = 85.0
ZONE_KEYS = ("load_a", "load_b", "arm1_pallet_stack")

# --------------------------------------------------------------------------------------
# 그리퍼 사양: 기본 v2 JSON, CLI 환경 GRIPPER_VERSION (v1/v2 만 허용, 폴백 없음)
# --------------------------------------------------------------------------------------
_GRIPPER_VERSION = os.environ.get("GRIPPER_VERSION", "v2").strip().lower()
_GRIPPER_SPEC_PATHS = {
    "v1": FANUC_DIR / "assets" / "radial_gripper" / "radial_gripper.json",
    "v2": FANUC_DIR / "assets" / "radial_gripper_v2" / "radial_gripper_v2.json",
}


def _load_gripper_spec() -> dict:
    if _GRIPPER_VERSION not in _GRIPPER_SPEC_PATHS:
        raise ValueError(f"GRIPPER_VERSION 은 v1 또는 v2 여야 한다 (받음 {_GRIPPER_VERSION!r})")
    path = _GRIPPER_SPEC_PATHS[_GRIPPER_VERSION]
    if not path.exists():
        raise FileNotFoundError(f"그리퍼 사양 JSON 이 없다: {path}")
    return json.loads(path.read_text(encoding="utf-8"))


GRIPPER_SPEC = _load_gripper_spec()
GRIPPER_SPEC_JSON = GRIPPER_SPEC

# --------------------------------------------------------------------------------------
# 베이스 좌표계 (장착 yaw 적용)
# --------------------------------------------------------------------------------------
_CHAIN = K.load_chain()
_JOINT_NAMES = tuple(j["name"] for j in _CHAIN["joints"])
_JOINT_LO = np.array([float(j["lower_deg"]) for j in _CHAIN["joints"]])
_JOINT_UP = np.array([float(j["upper_deg"]) for j in _CHAIN["joints"]])


def _arm1(cfg: dict) -> Tuple[Tuple[float, float, float], float]:
    """(베이스 XYZ, 장착 yaw deg)."""
    c = cfg["cells"]["kuka_1_sorter"]
    return (float(c["base_xyz"][0]), float(c["base_xyz"][1]), float(c["base_xyz"][2])), float(c.get("yaw_deg", 0.0))


def _world_to_base(base: Tuple[float, float, float], yaw_deg: float, xyz: Sequence[float]) -> Tuple[float, float, float]:
    """월드 XY 에서 베이스 XY 를 뺀 뒤 -장착 yaw 회전, 월드 z 에서 base z 를 뺀다."""
    dx = float(xyz[0]) - base[0]
    dy = float(xyz[1]) - base[1]
    dz = float(xyz[2]) - base[2]
    a = math.radians(-yaw_deg)
    ca, sa = math.cos(a), math.sin(a)
    return (dx * ca - dy * sa, dx * sa + dy * ca, dz)


def _ik_yaw(yaw_deg: float) -> float:
    """툴 월드 yaw 0 → 베이스 좌표계 IK yaw = -장착 yaw."""
    return -float(yaw_deg)


def _seed_j1(base: Tuple[float, float, float], yaw_deg: float, world_xy: Sequence[float]) -> float:
    """베이스 좌표에서 atan2 로 J1 초기 방향 (deg)."""
    lx, ly, _ = _world_to_base(base, yaw_deg, (world_xy[0], world_xy[1], 0.0))
    return math.degrees(math.atan2(ly, lx))


def _seed(q_j1: float) -> Dict[str, float]:
    return {"J1": float(q_j1), "J2": 30.0, "J3": -10.0, "J5": -90.0}


# --------------------------------------------------------------------------------------
# 관절 여유
# --------------------------------------------------------------------------------------
def _joint_margins(q: Dict[str, float]) -> Dict[str, float]:
    out = {}
    for i, name in enumerate(_JOINT_NAMES):
        v = float(q[name])
        out[name] = min(v - float(_JOINT_LO[i]), float(_JOINT_UP[i]) - v)
    return out


def _min_margin(q: Dict[str, float]) -> float:
    return min(_joint_margins(q).values())

# --------------------------------------------------------------------------------------
# 자세 경로 빌더 (연속 IK, ±180° 랩 없음 — DLS 가 한계 내 clip 하므로 J1 은 연속 유지)
# --------------------------------------------------------------------------------------
def _chain_reach_upper():
    # Each adjacent pair of rotation origins is connected by a rigid link.
    positions = K._joint_frames(_CHAIN, np.zeros(len(_JOINT_NAMES)))[1]
    ee = K.fk(_CHAIN, q_deg={})[:3, 3]
    return math.hypot(*positions[0][:2]) + sum(
        math.dist(a, b) for a, b in zip(positions, [*positions[1:], ee])
    ) + 1e-4


_CHAIN_REACH_UPPER_M = _chain_reach_upper()


def _line_path(chain, base, yaw_deg, xy_world, z_from_w, z_to_w, q0, step_m=0.02):
    """월드 xy, 월드 z 직선 하강/상승 경로를 베이스 좌표로 바꿔 line_down 으로 푼다."""
    lx, ly, _ = _world_to_base(base, yaw_deg, (xy_world[0], xy_world[1], 0.0))
    if math.hypot(lx, ly) > _CHAIN_REACH_UPPER_M:
        raise ValueError("수평 거리가 체인 링크 길이의 합을 초과")
    zf = z_from_w - base[2]
    zt = z_to_w - base[2]
    result = _cached_line((lx, ly), zf, zt, _ik_yaw(yaw_deg),
                          tuple(q0.get(name, 0.0) for name in _JOINT_NAMES), step_m)
    if isinstance(result, str):
        aligned = _seed(_seed_j1(base, yaw_deg, xy_world))
        retry = _cached_line((lx, ly), zf, zt, _ik_yaw(yaw_deg),
                             tuple(aligned.get(name, 0.0) for name in _JOINT_NAMES), step_m)
        if isinstance(retry, str):
            raise ValueError(retry)
        result = retry
    return [dict(zip(_JOINT_NAMES, sample)) for sample in result]


@lru_cache(maxsize=4096)
def _cached_line(xy, z_from, z_to, yaw, seed, step_m):
    try:
        path = K.line_down(_CHAIN, xy=xy, z_from=z_from, z_to=z_to, yaw_deg=yaw,
                           q0_deg=dict(zip(_JOINT_NAMES, seed)), step_m=step_m)
    except ValueError as exc:
        return str(exc)
    return tuple(tuple(q[name] for name in _JOINT_NAMES) for q in path)


def _ik_point(chain, base, yaw_deg, world_xyz, q0):
    loc = _world_to_base(base, yaw_deg, world_xyz)
    return K.ik_down(chain, target_xyz=loc, yaw_deg=_ik_yaw(yaw_deg), q0_deg=q0)


def _check_path(chain, path, failures, code, detail, margin_acc):
    """경로 전 샘플의 6관절 여유를 누적하고, 수렴 실패·여유 부족을 code 로 보고한다."""
    ok = True
    for q in path:
        m = _joint_margins(q)
        for name, val in m.items():
            if val < margin_acc[name]:
                margin_acc[name] = val
        worst = min(m.values())
        if worst < JOINT_MARGIN_MIN_DEG and ok:
            jw = min(m, key=m.get)
            failures.append(f"{code}: {detail} — {jw} 여유 {worst:.2f}° < {JOINT_MARGIN_MIN_DEG:.0f}°")
            ok = False
    return ok


def _safe_line(chain, base, yaw_deg, xy_world, z_from_w, z_to_w, q0, code, detail, failures):
    """_line_path 를 감싼다: IK 수렴 실패는 예외 대신 코드로 보고하고 빈 경로를 돌려준다."""
    try:
        return _line_path(chain, base, yaw_deg, xy_world, z_from_w, z_to_w, q0)
    except ValueError as exc:
        failures.append(f"{code}: {detail} — IK 수렴 실패 ({exc})")
        return []


# --------------------------------------------------------------------------------------
# 스윙 (이송) 검사: 출발·도착 xy 와 (>60° 이면) J1 원호 중간점이 운반 높이에서 도달 가능해야 한다.
# 중간점 방위각 = (J1 중간 + 장착 yaw) → 월드. J1/J6 는 연속 가지를 고르고 전 점 FK 로 검증한다.
# --------------------------------------------------------------------------------------
def _j6_branch(q: Dict[str, float], prev_j6: float) -> Dict[str, float]:
    """한계 내 J6 등가 회전 중 prev_j6 에 가장 가까운 가지를 고른다 (연속 손목)."""
    lo, up = float(_JOINT_LO[5]), float(_JOINT_UP[5])
    j6 = float(q["J6"])
    best, best_d = j6, abs(j6 - prev_j6)
    for n in (1, -1, 2, -2):
        cand = j6 + 360.0 * n
        if lo - 1e-9 <= cand <= up + 1e-9 and abs(cand - prev_j6) < best_d:
            best, best_d = cand, abs(cand - prev_j6)
    out = dict(q)
    out["J6"] = best
    return out


def _fk_world_xyz(chain, base, yaw_deg, q):
    x, y, z = K.fk(chain, q_deg=q)[:3, 3]
    h = math.radians(yaw_deg)
    c, s = math.cos(h), math.sin(h)
    return base[0] + c * x - s * y, base[1] + s * x + c * y, base[2] + z


_JOINT_VEL = np.array([float(j["max_vel_deg_s"]) for j in _CHAIN["joints"]])
_SMOOTHSTEP_PEAK_FACTOR = 1.5   # smoothstep s(t)=3t²-2t³ 의 최고 속도는 평균의 1.5 배


def _smoothstep_time_s(q_a: Dict[str, float], q_b: Dict[str, float]) -> float:
    """전 관절 smoothstep 최고 명령 속도가 한계의 80 % 이하가 되는 이동 시간 (s)."""
    t = 0.0
    for i, name in enumerate(_JOINT_NAMES):
        d = abs(float(q_b[name]) - float(q_a[name]))
        t = max(t, _SMOOTHSTEP_PEAK_FACTOR * d / (0.8 * float(_JOINT_VEL[i])))
    return t


def _swing_check(chain, base, yaw_deg, xy_a, xy_b, z_carry, q_seed, failures, code, margin_acc,
                 *, kind="drum", pallet_top_tcp_m=None, min_bottom_z=None):
    """Check world-frame carry poses and the joint interpolation the arm commands."""
    def solve(xy, previous):
        seed = {**previous, "J1": _seed_j1(base, yaw_deg, xy)}
        q = _ik_point(chain, base, yaw_deg, (*xy, z_carry), seed)
        return _j6_branch(q, previous.get("J6", 0.0))

    try:
        qa = solve(xy_a, q_seed)
        qb = solve(xy_b, qa)
        points = [qa]
        if abs(qb["J1"] - qa["J1"]) > 60.0:
            radii = [math.dist(xy, base[:2]) for xy in (xy_a, xy_b)]
            radius = max(1.45, min(1.95, sum(radii) / 2))
            azimuth = math.radians((qa["J1"] + qb["J1"]) / 2 + yaw_deg)
            xy_mid = (base[0] + radius * math.cos(azimuth), base[1] + radius * math.sin(azimuth))
            points.append(solve(xy_mid, qa))
            qb = _j6_branch(qb, points[-1]["J6"])
        points.append(qb)
    except ValueError as exc:
        failures.append(f"{code}: 이송 도달 실패 {xy_a}→{xy_b} z={z_carry:.3f} ({exc})")
        return None

    _check_path(chain, points, failures, code, "이송 자세", margin_acc)
    offset = DRUM_TOP_TCP_M + DRUM_H_M if kind == "drum" else pallet_top_tcp_m + PALLET_HEIGHT_M
    min_bottom = DRUM_BOTTOM_MIN_M if kind == "drum" else min_bottom_z
    transfer_j1 = transfer_time = 0.0
    for start, end in zip(points, points[1:]):
        delta = {name: end[name] - start[name] for name in _JOINT_NAMES}
        transfer_j1 += abs(delta["J1"])
        transfer_time += _smoothstep_time_s(start, end)
        n = max(1, math.ceil(max(map(abs, delta.values())) / 0.5))
        for i in range(n + 1):
            q = {name: start[name] + (i / n) * delta[name] for name in _JOINT_NAMES}
            _, y, flange_z = _fk_world_xyz(chain, base, yaw_deg, q)
            bottom = flange_z - offset
            if bottom < min_bottom - 1e-4:
                failures.append(f"{code}: 이송 바닥 {bottom:.3f} m < {min_bottom:.3f} m")
                return None
            if kind == "drum" and y > CONVEYOR_NORTH_Y_MAX_M + 1e-6:
                failures.append(f"{code}: 이송 y={y:.3f} m > {CONVEYOR_NORTH_Y_MAX_M:.2f} m")
                return None
    return transfer_j1, transfer_time

# --------------------------------------------------------------------------------------
# FOOTPRINT: 팔레트 사각형 · 받침 원 · 컨베이어 · 벽/문/셀 외곽 간격
# --------------------------------------------------------------------------------------
def _pallet_rect(center_xy) -> Tuple[float, float, float, float]:
    h = PALLET_SIZE_M / 2.0
    return (float(center_xy[0]) - h, float(center_xy[1]) - h, float(center_xy[0]) + h, float(center_xy[1]) + h)


def _rect_gap(r1, r2) -> float:
    """두 축정렬 사각형 사이 거리 (겹치면 0)."""
    gx = max(0.0, max(r1[0] - r2[2], r2[0] - r1[2]))
    gy = max(0.0, max(r1[1] - r2[3], r2[1] - r1[3]))
    return math.hypot(gx, gy)


def _circle_rect_gap(center, radius, rect) -> float:
    cx = min(max(center[0], rect[0]), rect[2])
    cy = min(max(center[1], rect[1]), rect[3])
    return math.hypot(center[0] - cx, center[1] - cy) - radius


def _conveyor_rects(cfg: dict) -> List[Tuple[float, float, float, float]]:
    """모든 컨베이어 분기의 waypoints 를 폭 CONVEYOR_BELT_WIDTH_M.Strip 으로 만든다."""
    half = CONVEYOR_BELT_WIDTH_M / 2.0
    rects = []
    conv = cfg.get("conveyors", {})
    branches = [conv.get("intake_mainline")] + [
        conv.get(k) for k in ("enclosed_bypass_tunnel", "decon_intake_branch",
                              "decon_pass_return_branch", "decon_fail_direct_branch")
    ]
    for br in branches:
        if not br:
            continue
        wps = br.get("waypoints_xy")
        if not wps:
            sp, ep = br.get("spawn_xy"), br.get("clean_pickup_xy")
            wps = [sp, ep] if sp and ep else None
        if not wps:
            continue
        for i in range(len(wps) - 1):
            x0, y0 = float(wps[i][0]), float(wps[i][1])
            x1, y1 = float(wps[i + 1][0]), float(wps[i + 1][1])
            if abs(y1 - y0) < 1e-9:      # X 방향
                rects.append((min(x0, x1) - half, y0 - half, max(x0, x1) + half, y0 + half))
            elif abs(x1 - x0) < 1e-9:    # Y 방향
                rects.append((x0 - half, min(y0, y1) - half, x0 + half, max(y0, y1) + half))
    return rects


def _wall_rects(cfg: dict) -> List[Tuple[str, Tuple[float, float, float, float]]]:
    """layout_spec 벽 목록 + 게이트(문) 사각형. 셀 외곽(핫셀·데콘·에어락)은 벽 목록에 포함된다."""
    out = []
    for w in compute_facility_walls(cfg):
        out.append((w.name, (w.cx - w.sx / 2.0, w.cy - w.sy / 2.0, w.cx + w.sx / 2.0, w.cy + w.sy / 2.0)))
    for name, gate in cfg.get("gates", {}).items():
        c = gate.get("center_xy")
        if not c:
            continue
        wdt = float(gate.get("width_m", 1.0))
        thk = float(gate.get("thickness_m", 0.2))
        if str(gate.get("axis", "y")) == "y":
            out.append((f"gate:{name}", (float(c[0]) - thk / 2, float(c[1]) - wdt / 2,
                                         float(c[0]) + thk / 2, float(c[1]) + wdt / 2)))
        else:
            out.append((f"gate:{name}", (float(c[0]) - wdt / 2, float(c[1]) - thk / 2,
                                         float(c[0]) + wdt / 2, float(c[1]) + thk / 2)))
    return out


def _footprint_failures(cfg: dict, zones: Dict[str, dict]) -> List[str]:
    """팔레트·받침·컨베이어·벽 간격 검사. zones = {키: {center_xy, floor_z_m}}."""
    fails: List[str] = []
    rects = {k: _pallet_rect(z["center_xy"]) for k, z in zones.items()}
    keys = list(rects)
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            gap = _rect_gap(rects[keys[i]], rects[keys[j]])
            if gap < PALLET_EDGE_GAP_M - 1e-9:
                fails.append(f"FOOTPRINT_PALLET: {keys[i]}·{keys[j]} 간격 {gap:.2f} m < {PALLET_EDGE_GAP_M} m")
    base, _ = _arm1(cfg)
    for k, r in rects.items():
        gap = _circle_rect_gap((base[0], base[1]), PLINTH_RADIUS_M, r)
        if gap < PALLET_EDGE_GAP_M - 1e-9:
            fails.append(f"FOOTPRINT_PLINTH: {k} 가 ARM #1 받침 원(r={PLINTH_RADIUS_M}) 과 간격 {gap:.2f} m < {PALLET_EDGE_GAP_M} m")
    for k, r in rects.items():
        for cr in _conveyor_rects(cfg):
            gap = _rect_gap(r, cr)
            if gap < CONVEYOR_GAP_M - 1e-9:
                fails.append(f"FOOTPRINT_CONVEYOR: {k} 가 컨베이어와 간격 {gap:.2f} m < {CONVEYOR_GAP_M} m")
                break
    for k, r in rects.items():
        for name, wr in _wall_rects(cfg):
            gap = _rect_gap(r, wr)
            if gap < PALLET_EDGE_GAP_M - 1e-9:
                fails.append(f"FOOTPRINT_WALL: {k} 가 {name} 과 간격 {gap:.2f} m < {PALLET_EDGE_GAP_M} m")
                break
    return fails


# --------------------------------------------------------------------------------------
# PAYLOAD: 팔레트 55 kg + 장착 그리퍼 손목 사용률 ≤ 85 %
# --------------------------------------------------------------------------------------
def _payload_failures(pallet_top_tcp_m: float) -> List[str]:
    robot = PC.ROBOTS["m900ib700e"]
    grip = PC.Body("radial_gripper",
                   float(GRIPPER_SPEC["mass_kg"]["total"]),
                   float(GRIPPER_SPEC["com_tool0_m"][2]))
    pallet = PC.Body("pallet", PALLET_MASS_KG,
                     float(pallet_top_tcp_m) + PALLET_HEIGHT_M / 2.0, 0.0)
    rep = PC.usage(robot, [grip, pallet])
    if rep["worst_pct"] > PAYLOAD_MAX_PCT:
        return [f"PAYLOAD_PALLET: {rep['worst']} 사용률 {rep['worst_pct']:.1f}% > {PAYLOAD_MAX_PCT}%"]
    return []


# --------------------------------------------------------------------------------------
# CPU bicycle model used by test_forklift_b, with the actual planner commands.
FORK_BODY_REAR_M = 0.90
FORK_BODY_FRONT_M = 0.81  # Front of the lift carriage in forklift_rig.
FORK_BODY_HALF_WIDTH_M = 1.172 / 2
FORK_TINE_TIP_M = 1.548 + 1.196 / 2
FORK_TINE_REAR_M = 1.548 - 1.196 / 2
FORK_TINE_OFFSET_M = 0.304
FORK_TINE_HALF_WIDTH_M = 0.108 / 2
_FORK_PARTS = (
    (-FORK_BODY_REAR_M, -FORK_BODY_HALF_WIDTH_M, FORK_BODY_FRONT_M, FORK_BODY_HALF_WIDTH_M),
    *((FORK_TINE_REAR_M, offset - FORK_TINE_HALF_WIDTH_M,
       FORK_TINE_TIP_M, offset + FORK_TINE_HALF_WIDTH_M)
      for offset in (-FORK_TINE_OFFSET_M, FORK_TINE_OFFSET_M)),
    (FS.FORK_CENTER_FROM_ORIGIN_M - PALLET_SIZE_M / 2, -PALLET_SIZE_M / 2,
     FS.FORK_CENTER_FROM_ORIGIN_M + PALLET_SIZE_M / 2, PALLET_SIZE_M / 2),
)



def forklift_exchange_path(cfg: dict, grade: str):
    return FS.ForkliftAutonomousPlanner(cfg).plan_clean_pallet_exchange_mission(
        grade=grade, target_zone=grade, slot_index=0)


def _forklift_obstacles(cfg, zones):
    # The clean gate is traversed open under the existing door interlock. Its
    # fixed wall jambs remain in compute_facility_walls.
    obstacles = [(name, rect) for name, rect in _wall_rects(cfg)
                 if name not in ("gate:clean_auto_door", "CentralWall_CleanLintel")]
    obstacles.extend((f"벨트:{i}", rect) for i, rect in enumerate(_conveyor_rects(cfg)))
    obstacles.extend((name, _pallet_rect(zone["center_xy"]))
                     for name, zone in cfg["pallet_zones"].items()
                     if name == "buffer_b")
    obstacles.extend((name, _pallet_rect(zone["center_xy"])) for name, zone in zones.items())
    base, _ = _arm1(cfg)
    circles = [("ARM #1 받침", (base[:2], PLINTH_RADIUS_M))]
    for name, spec in cfg.get("vision_cameras", {}).items():
        if spec["position_xyz"][2] <= 2.20:
            circles.append((name, (spec["position_xyz"][:2], 0.045)))
    for i, spec in enumerate(cfg.get("camera_posts", ())):
        circles.append((f"카메라 기둥:{i}", (spec["center_xy"], spec["radius_m"])))
    return obstacles, circles


def _point_segment_gap(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    fraction = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - fraction * dx, p[1] - a[1] - fraction * dy)


def _rect_vertices(rect):
    x0, y0, x1, y1 = rect
    return ((x0, y0), (x1, y0), (x1, y1), (x0, y1))


def _oriented_rect_gap(a, b, axes):
    overlap = True
    for ux, uy in axes:
        ap = [x * ux + y * uy for x, y in a]
        bp = [x * ux + y * uy for x, y in b]
        if max(ap) < min(bp) or max(bp) < min(ap):
            overlap = False
            break
    if overlap:
        return 0.0
    return min(_point_segment_gap(p, poly[i - 1], poly[i])
               for points, poly in ((a, b), (b, a))
               for p in points for i in range(4))


def _part_clearance(x, y, h, carrying, obstacles, circles, ignored):
    c, s = math.cos(h), math.sin(h)
    parts = _FORK_PARTS if carrying else _FORK_PARTS[:-1]
    axes = ((1, 0), (0, 1), (c, s), (-s, c))
    closest = ("", math.inf)
    for part in parts:
        verts = [(x + c * u - s * v, y + s * u + c * v) for u, v in _rect_vertices(part)]
        bounds = (min(p[0] for p in verts), min(p[1] for p in verts),
                  max(p[0] for p in verts), max(p[1] for p in verts))
        for name, rect in obstacles:
            if name not in ignored and _rect_gap(bounds, rect) < closest[1]:
                gap = _oriented_rect_gap(verts, _rect_vertices(rect), axes)
                if gap < closest[1]:
                    closest = name, gap
        for name, (center, radius) in circles:
            dx, dy = center[0] - x, center[1] - y
            gap = _circle_rect_gap((dx * c + dy * s, -dx * s + dy * c), radius, part)
            if gap < closest[1]:
                closest = name, gap
    return closest


def _interval_clearance(pose, change, motion, carrying, obstacles, circles, ignored):
    midpoint = tuple(p + d / 2 for p, d in zip(pose, change))
    name, gap = _part_clearance(*midpoint, carrying, obstacles, circles, ignored)
    lower = gap - motion / 2
    if lower >= FORKLIFT_GAP_M:
        return lower, None
    if gap < FORKLIFT_GAP_M - 1e-9 or motion <= 1e-6:
        return lower, (
            f"{name} 스윕 여유 하한 {lower:.3f} m (표본 {gap:.3f} m), "
            f"원점 ({midpoint[0]:.3f}, {midpoint[1]:.3f})"
        )
    half = tuple(d / 2 for d in change)
    left, failure = _interval_clearance(pose, half, motion / 2, carrying, obstacles, circles, ignored)
    if failure:
        return left, failure
    right, failure = _interval_clearance(midpoint, half, motion / 2, carrying, obstacles, circles, ignored)
    return min(left, right), failure


def _lane_contains(cfg, xy):
    lane = cfg["lanes"]["clean_lane"]
    x0, x1 = lane["x_range_m"]
    return x0 <= xy[0] <= x1 and abs(xy[1] - lane["y_center_m"]) <= lane["width_m"] / 2


def _drive_trace(planner, cfg, source, destination, start_pose, *, fixed_collision=None,
                 return_to_lane=False):
    """Record motion intervals from the controller, including shunts and reversals."""
    steps = list(planner.queue)
    dock_events = [step for step in steps if step.on_arrive_event]
    dock_targets = [(steps.index(step), target)
                    for step, target in zip(dock_events, (key for key in (source, destination) if key))]
    destination_rect = _pallet_rect(dock_events[-1].event_meta["pallet_xy"])
    allowed = {}
    for dock_index, target in dock_targets:
        for step in steps[dock_index - 1:dock_index + 2]:
            allowed[id(step)] = target

    if start_pose is None:
        fcfg = cfg.get("robots", {}).get("forklift_b", {})
        x, y = planner._home_xy()
        h = math.radians(float(fcfg.get("fork_heading_deg", 90.0)))
    else:
        x, y, h = start_pose
    speed = steer = 0.0
    dt = 0.05
    carrying = source is None
    lane_out = lane_back = False
    dropped = False
    sweep = []
    for tick in range(int(1400.0 / dt)):
        if not planner.is_busy:
            if not lane_out or (source is not None and destination is not None and not lane_back):
                return sweep, destination_rect, "clean_lane과 반출·복귀 궤적이 연결되지 않음"
            if return_to_lane and not _lane_contains(cfg, (x, y)):
                return sweep, destination_rect, "버퍼 도킹 후 clean_lane 복귀 실패"
            alignments = {tuple(record["target"]): record["aligned"]
                          for record in planner.dock_alignment_log}
            if not all(alignments.values()):
                return sweep, destination_rect, "포크 도킹 정렬 실패"
            if return_to_lane:
                ignored = {source} if carrying else set()
                sweep.append(((x, y, h), (0., 0., 0.), 0., carrying, ignored, dropped))
            return sweep, destination_rect, None
        step = planner.queue[0]
        target = allowed.get(id(step))
        if step.line_origin_xy is not None and target is None:
            # Retries copy the run-in and insert its reversed segment.
            axis = {step.line_origin_xy, step.target_xy}
            for idx, name in dock_targets:
                original = steps[idx - 1]
                if axis == {original.line_origin_xy, original.target_xy}:
                    target = name
                    break
        ignored = {target}
        if carrying or dropped:
            ignored.add(source)
        if fixed_collision is not None and tick % 8 == 0:
            failure = fixed_collision(x, y, h, carrying)
            if failure:
                return sweep, destination_rect, failure
        if _lane_contains(cfg, (x, y)):
            lane_out |= carrying
            lane_back |= dropped
        linear, turn, _ = planner.compute_command(dt, (x, y), h, max_steer_rad=0.82)
        if planner.dock_fault:
            return sweep, destination_rect, planner.dock_fault
        was_carrying, was_dropped = carrying, dropped
        events = planner.pop_events()
        for event in events:
            if source is not None and event["event"] == dock_events[0].on_arrive_event:
                carrying = True
            elif destination is not None and event["event"] == dock_events[-1].on_arrive_event:
                carrying, dropped = False, True
        speed += (linear - speed) * dt / 0.25
        steer += (turn - steer) * dt / 0.15
        angle = speed * math.tan(steer) / 1.4 * dt
        dx, dy = speed * math.cos(h + angle) * dt, speed * math.sin(h + angle) * dt
        # A polygon vertex moves by no more than translation plus arc length.
        # Refine only intervals whose endpoints alone cannot certify clearance.
        radius = math.hypot(FORK_TINE_TIP_M, PALLET_SIZE_M / 2)
        motion = math.hypot(dx, dy) + radius * abs(angle)
        if events:
            sweep.append(((x, y, h), (0., 0., 0.), 0., was_carrying, ignored, was_dropped))
        segment = ((x, y, h), (dx, dy, angle), motion, carrying, ignored, dropped)
        if not sweep or sweep[-1] != segment:
            sweep.append(segment)
        x, y, h = x + dx, y + dy, h + angle
    return sweep, destination_rect, "CPU 주행 모델 시간 한도 내 미션 미완료"


def _sweep_bounds(sweep):
    """World AABBs expanded by the maximum vertex motion in each interval."""
    poses = np.array([row[0] for row in sweep])
    x, y, h = poses.T
    c, s = np.cos(h), np.sin(h)
    motion = np.array([row[2] for row in sweep])
    boxes = []
    for part in _FORK_PARTS:
        u, v = np.array(_rect_vertices(part)).T
        px = x[:, None] + c[:, None] * u - s[:, None] * v
        py = y[:, None] + s[:, None] * u + c[:, None] * v
        boxes.append(np.array((px.min(1) - motion, py.min(1) - motion,
                               px.max(1) + motion, py.max(1) + motion)))
    absent = [not row[3] for row in sweep]
    boxes[-1][:, absent] = np.array([[math.inf], [math.inf], [-math.inf], [-math.inf]])
    return np.array(boxes)


def _midpoint_rect_gaps(samples, rect):
    """Exact rectangle distances at the time midpoints of a batch of intervals."""
    poses = np.array([row[0] for row in samples]) + np.array([row[1] for row in samples]) / 2
    x, y, heading = poses.T[:, :, None]
    c, s = np.cos(heading), np.sin(heading)
    wx, wy = np.array(_rect_vertices(rect)).T
    local_x = (wx - x) * c + (wy - y) * s
    local_y = -(wx - x) * s + (wy - y) * c
    x0, y0, x1, y1 = rect
    gaps = []
    for u0, v0, u1, v1 in _FORK_PARTS:
        u, v = np.array(_rect_vertices((u0, v0, u1, v1))).T
        px, py = x + c * u - s * v, y + s * u + c * v
        world_dx = np.maximum(x0 - px, px - x1)
        world_dy = np.maximum(y0 - py, py - y1)
        local_dx = np.maximum(u0 - local_x, local_x - u1)
        local_dy = np.maximum(v0 - local_y, local_y - v1)
        world_gap = np.hypot(np.maximum(0., world_dx), np.maximum(0., world_dy)).min(1)
        local_gap = np.hypot(np.maximum(0., local_dx), np.maximum(0., local_dy)).min(1)
        overlap = (
            (px.max(1) >= x0) & (px.min(1) <= x1) & (py.max(1) >= y0) & (py.min(1) <= y1)
            & (local_x.max(1) >= u0) & (local_x.min(1) <= u1)
            & (local_y.max(1) >= v0) & (local_y.min(1) <= v1)
        )
        gaps.append(np.where(overlap, 0., np.minimum(world_gap, local_gap)))
    gaps[-1][[not row[3] for row in samples]] = math.inf
    return np.min(gaps, axis=0)


def _obstacle_sweep(sweep, bounds, name, rect, *, circle=None, after_drop=False):
    x0, y0, x1, y1 = rect
    left, bottom, right, top = bounds.transpose(1, 0, 2)
    broad_gap = np.hypot(np.maximum(0., np.maximum(left - x1, x0 - right)),
                         np.maximum(0., np.maximum(bottom - y1, y0 - top))).min(0)
    # Use the broad phase as a lower bound for distant intervals. Near the
    # requirement, certify the actual oriented polygons with subdivision.
    near = broad_gap < FORKLIFT_GAP_M
    lowest = float(broad_gap[~near].min(initial=math.inf))
    obstacles = [(name, rect)] if circle is None else []
    circles = [(name, circle)] if circle is not None else []
    samples = [sweep[i] for i in np.flatnonzero(near)
               if name not in sweep[i][4] and (not after_drop or sweep[i][5])]
    if samples and circle is None:
        gaps = _midpoint_rect_gaps(samples, rect)
        lower = gaps - np.array([sample[2] / 2 for sample in samples])
        i = int(gaps.argmin())
        if gaps[i] < FORKLIFT_GAP_M - 1e-9:
            pose = tuple(p + d / 2 for p, d in zip(samples[i][0], samples[i][1]))
            return float(lower[i]), f"{name} 외피 표본 {gaps[i]:.3f} m, 원점 ({pose[0]:.3f}, {pose[1]:.3f})"
        certified = lower >= FORKLIFT_GAP_M
        lowest = min(lowest, float(lower[certified].min(initial=math.inf)))
        samples = [sample for sample, ok in zip(samples, certified) if not ok]
    for pose, change, motion, carrying, ignored, _ in samples:
        gap, failure = _interval_clearance(pose, change, motion, carrying, obstacles, circles, ignored)
        if failure:
            return gap, failure
        lowest = min(lowest, gap)
    return lowest, None


def _trace_envelope(planner, cfg, zones, source, destination, *, start_pose=None):
    """Replay controller motion and certify the swept geometry."""
    sweep, rect, failure = _drive_trace(planner, cfg, source, destination, start_pose)
    if failure:
        return math.inf, failure
    bounds = _sweep_bounds(sweep)
    obstacles, circles = _forklift_obstacles(cfg, zones)
    lowest = math.inf
    for name, obstacle in obstacles:
        if name == destination:
            continue
        gap, failure = _obstacle_sweep(sweep, bounds, name, obstacle)
        if failure:
            return gap, failure
        lowest = min(lowest, gap)
    for name, circle in circles:
        (x, y), radius = circle
        gap, failure = _obstacle_sweep(sweep, bounds, name, (x-radius, y-radius, x+radius, y+radius),
                                       circle=circle)
        if failure:
            return gap, failure
        lowest = min(lowest, gap)
    gap, failure = _obstacle_sweep(sweep, bounds, destination, rect, after_drop=True)
    return min(lowest, gap), failure


def _stack_capacity_failure(floor, stack_count):
    capacity = FS.ForkliftSafetySpec().allowed_load_kg(FS.FORK_CARRY_H_2X2_M + floor)
    if stack_count * PALLET_MASS_KG > capacity:
        return f"팔레트 묶음 {stack_count * PALLET_MASS_KG:g} kg > 허용 적재 {capacity:g} kg"
    return None


def _stack_envelope(cfg, zones, stack_count):
    failure = _stack_capacity_failure(zones["arm1_pallet_stack"]["floor_z_m"], stack_count)
    if failure:
        return math.inf, failure
    planner = FS.ForkliftAutonomousPlanner(cfg)
    start_pose = planner.plan_arm1_stack_local_unload()
    return _trace_envelope(planner, cfg, zones, None, "arm1_pallet_stack", start_pose=start_pose)


def _forklift_geometry(cfg):
    keys = ("facility", "gates", "conveyors", "enclosures", "vision_cameras",
            "camera_posts", "storage_zones", "lanes", "robots", "pallet_lanes")
    geometry = {key: cfg[key] for key in keys if key in cfg}
    geometry["cells"] = {"kuka_1_sorter": {"base_xyz": _arm1(cfg)[0]}}
    geometry["pallet_zones"] = {}
    return json.dumps(geometry, sort_keys=True)


@lru_cache(maxsize=16)
def _fixed_collision_probe(geometry):
    cfg = json.loads(geometry)
    obstacles, _ = _forklift_obstacles(cfg, {})
    bins = {}
    for name, rect in obstacles:
        x0, y0, x1, y1 = rect
        for ix in range(math.floor(x0 - FORKLIFT_GAP_M), math.floor(x1 + FORKLIFT_GAP_M) + 1):
            for iy in range(math.floor(y0 - FORKLIFT_GAP_M), math.floor(y1 + FORKLIFT_GAP_M) + 1):
                bins.setdefault((ix, iy), []).append((name, rect))

    points = (*_rect_vertices((-FORK_BODY_REAR_M, -FORK_BODY_HALF_WIDTH_M,
                               FORK_BODY_FRONT_M, FORK_BODY_HALF_WIDTH_M)),
              (FORK_TINE_TIP_M, FORK_TINE_OFFSET_M), (FORK_TINE_TIP_M, -FORK_TINE_OFFSET_M))
    half = PALLET_SIZE_M / 2
    loaded_points = (*points, *_rect_vertices((FS.FORK_CENTER_FROM_ORIGIN_M - half, -half,
                                              FS.FORK_CENTER_FROM_ORIGIN_M + half, half)))

    def probe(x, y, h, carrying):
        c, s = math.cos(h), math.sin(h)
        for u, v in loaded_points if carrying else points:
            px, py = x + c * u - s * v, y + s * u + c * v
            for name, (x0, y0, x1, y1) in bins.get((math.floor(px), math.floor(py)), ()):
                gap = math.hypot(max(0.0, x0 - px, px - x1), max(0.0, y0 - py, py - y1))
                if gap < FORKLIFT_GAP_M - 1e-9:
                    # A vertex is part of the hull, so this sampled gap is
                    # sufficient to reject. Passing samples still need the full sweep.
                    return f"{name} 외피 표본 {gap:.3f} m, 원점 ({x:.3f}, {y:.3f})"
        return None

    return probe


def _bucketed_sweep_vertices(sweep):
    # A vertex actually visited by the truck can reject a buffer. The
    # continuous swept check is still required for buffers that survive.
    buckets = {}
    for pose, _, _, carrying, _, _ in sweep[::10]:
        x, y, heading = pose
        c, s = math.cos(heading), math.sin(heading)
        for part in (_FORK_PARTS if carrying else _FORK_PARTS[:-1]):
            for u, v in _rect_vertices(part):
                px, py = x + c * u - s * v, y + s * u + c * v
                buckets.setdefault((math.floor(px), math.floor(py)), []).append((px, py))
    return {cell: np.asarray(vertices) for cell, vertices in buckets.items()}


def _buffer_vertex_gap(buckets, rect):
    x0, y0, x1, y1 = rect
    for ix in range(math.floor(x0 - FORKLIFT_GAP_M), math.floor(x1 + FORKLIFT_GAP_M) + 1):
        for iy in range(math.floor(y0 - FORKLIFT_GAP_M), math.floor(y1 + FORKLIFT_GAP_M) + 1):
            points = buckets.get((ix, iy))
            if points is None:
                continue
            px, py = points.T
            distances = np.hypot(np.maximum(0., np.maximum(x0 - px, px - x1)),
                                 np.maximum(0., np.maximum(y0 - py, py - y1)))
            gap = float(distances.min())
            if gap < FORKLIFT_GAP_M - 1e-9:
                return gap
    return None


@lru_cache(maxsize=128)
def _route_checks(geometry, key, center, direction, early=False, start_pose=None):
    """Check fixed obstacles once, then reuse the same motion for each pallet."""
    cfg = json.loads(geometry)
    # Lift heights do not enter the planar controller or its projected hull.
    cfg["pallet_zones"][key] = {"center_xy": center, "refill_approach_dir": direction}
    planner = FS.ForkliftAutonomousPlanner(cfg)
    try:
        if key == "arm1_pallet_stack":
            source, destination = None, key
            start = planner.plan_arm1_stack_local_unload()
        else:
            source, destination = key, "storage_slot"
            grade = key[-1].upper()
            planner.plan_clean_pallet_exchange_mission(grade, grade, 0)
            start = start_pose
    except (KeyError, ValueError) as exc:
        return (math.inf, str(exc)), None, None
    sweep, rect, failure = _drive_trace(planner, cfg, source, destination, start,
                                        fixed_collision=_fixed_collision_probe(geometry) if early else None)
    if failure:
        return (math.inf, failure), None, None
    bounds = _sweep_bounds(sweep)
    end = tuple(value + change for value, change in zip(sweep[-1][0], sweep[-1][1]))
    vertices = None

    @lru_cache(maxsize=4096)
    def check(name, obstacle):
        nonlocal vertices
        if early and name == "buffer_b":
            if vertices is None:
                vertices = _bucketed_sweep_vertices(sweep)
            gap = _buffer_vertex_gap(vertices, obstacle)
            if gap is not None:
                return gap, f"{name} 외피 표본 {gap:.3f} m"
        return _obstacle_sweep(sweep, bounds, name, obstacle)

    obstacles, circles = _forklift_obstacles(cfg, {})
    lowest, failure = _obstacle_sweep(sweep, bounds, destination, rect, after_drop=True)
    if failure:
        return (lowest, failure), None, None
    for name, obstacle in obstacles:
        gap, failure = check(name, obstacle)
        lowest = min(lowest, gap)
        if failure:
            return (lowest, failure), None, None
    for name, circle in circles:
        (x, y), radius = circle
        gap, failure = _obstacle_sweep(sweep, bounds, name, (x-radius, y-radius, x+radius, y+radius),
                                       circle=circle)
        lowest = min(lowest, gap)
        if failure:
            return (lowest, failure), None, None
    return (lowest, None), check, end


def _zone_route_args(key, zone):
    defaults = {"load_a": "+x", "load_b": "-x", "arm1_pallet_stack": "+y"}
    return key, tuple(zone["center_xy"]), zone.get("refill_approach_dir", defaults[key])


def _zone_route(geometry, key, zone, *, early=False):
    return _route_checks(geometry, *_zone_route_args(key, zone), early)[:2]


def _repeated_routes(geometry, zones, *, early):
    loads = ("load_a", "load_b")
    if not all(key in zones for key in loads):
        return
    for first in loads:
        _, _, end = _route_checks(geometry, *_zone_route_args(first, zones[first]), early)
        if end is None:
            continue
        for second in loads:
            result, check, _ = _route_checks(geometry, *_zone_route_args(second, zones[second]), early, end)
            yield first, second, result, check


def _horizontal_sweep_rects(sweep):
    """Enclose a straight sweep and identify rectangles covered by its motion."""
    first = sweep[0][0]
    sign = 1 if math.cos(first[2]) > 0 else -1
    axis = 0.0 if sign == 1 else math.pi
    poses = np.array([row[0] for row in sweep])
    endpoints = poses + np.array([row[1] for row in sweep])
    samples = np.vstack((poses, endpoints))
    angle_error = np.max(np.abs((samples[:, 2] - axis + math.pi) % (2 * math.pi) - math.pi))
    padding = 2 * (np.max(np.abs(samples[:, 1] - first[1])) + 3 * angle_error) + 1e-10
    if padding > 1e-6:
        return None
    body_x = samples[:, 0]
    loaded = [i for i, row in enumerate(sweep) if row[3]]
    if not loaded or loaded[-1] - loaded[0] + 1 != len(loaded):
        return None
    load_x = np.concatenate((poses[loaded, 0], endpoints[loaded, 0]))
    covered, enclosing = [], []
    for i, (u0, v0, u1, v1) in enumerate(_FORK_PARTS):
        xs = load_x if i == len(_FORK_PARTS) - 1 else body_x
        dx0, dx1 = sorted((sign * u0, sign * u1))
        dy0, dy1 = sorted((sign * v0, sign * v1))
        x0, x1 = xs.min() + dx0, xs.max() + dx1
        y0, y1 = first[1] + dy0, first[1] + dy1
        covered.append((x0 + padding, y0 + padding, x1 - padding, y1 - padding))
        enclosing.append((x0 - padding, y0 - padding, x1 + padding, y1 + padding))
    return covered, enclosing


@lru_cache(maxsize=128)
def _buffer_route(geometry, key, center, *, keep_sweeps=False):
    cfg = json.loads(geometry)
    cfg["pallet_zones"][key] = {"center_xy": center}
    obstacles, circles = _forklift_obstacles(cfg, {})
    planner = FS.ForkliftAutonomousPlanner(cfg)
    routes = []
    lowest = math.inf
    previous_end = None
    for pick in (False, True):
        try:
            start = planner.plan_buffer_local_dock(key, pick=pick)
        except ValueError as exc:
            return (math.inf, str(exc)), None
        sweep, _, failure = _drive_trace(
            planner, cfg, key if pick else None, None if pick else key,
            previous_end if pick else start,
            fixed_collision=_fixed_collision_probe(geometry), return_to_lane=True,
        )
        if failure:
            return (math.inf, failure), None
        bounds = _sweep_bounds(sweep)
        straight = _horizontal_sweep_rects(sweep)
        if straight is None or keep_sweeps:
            routes.append((sweep, bounds, straight))
        else:
            routes.append((None, None, straight))
        previous_end = sweep[-1][0]
        for name, rect in obstacles:
            gap, failure = _obstacle_sweep(sweep, bounds, name, rect, after_drop=name == key and not pick)
            lowest = min(lowest, gap)
            if failure:
                return (lowest, failure), None
        for name, circle in circles:
            (x, y), radius = circle
            gap, failure = _obstacle_sweep(
                sweep, bounds, name, (x-radius, y-radius, x+radius, y+radius), circle=circle,
            )
            lowest = min(lowest, gap)
            if failure:
                return (lowest, failure), None

    @lru_cache(maxsize=512)
    def check(name, rect):
        minimum = math.inf
        for sweep, bounds, straight in routes:
            if straight is not None:
                covered, enclosing = straight
                gap = min(_rect_gap(part, rect) for part in enclosing)
                if gap >= FORKLIFT_GAP_M:
                    minimum = min(minimum, gap)
                    continue
                sample = min(_rect_gap(part, rect) for part in covered)
                if sample < FORKLIFT_GAP_M - 1e-9:
                    return min(minimum, gap), f"{name} 직선 스윕 여유 ≤ {sample:.3f} m"
            if sweep is None:
                _, full_check = _buffer_route(geometry, key, center, keep_sweeps=True)
                return full_check(name, rect)
            gap, failure = _obstacle_sweep(sweep, bounds, name, rect)
            minimum = min(minimum, gap)
            if failure:
                return minimum, failure
        return minimum, None

    return (lowest, None), check


def _buffer_swing_gap(cfg, center):
    base, _ = _arm1(cfg)
    reach = cfg["cells"]["kuka_1_sorter"]["reach_m"]
    return _circle_rect_gap(base[:2], reach, _pallet_rect(center))


def _forklift_report(cfg, zones, stack_count):
    geometry = _forklift_geometry(cfg)
    buffers = {key: cfg["pallet_zones"][key] for key in ("buffer_b",)
               if key in cfg["pallet_zones"]}
    docks = {**zones, **buffers}
    rects = {name: _pallet_rect(zone["center_xy"]) for name, zone in docks.items()}
    failures = []
    lowest = math.inf
    for key, zone in docks.items():
        code = "FORKLIFT_STACK" if key == "arm1_pallet_stack" else f"FORKLIFT_EXCHANGE_{key[-1].upper()}"
        if key == "arm1_pallet_stack":
            failure = _stack_capacity_failure(zone["floor_z_m"], stack_count)
            if failure:
                failures.append(f"{code}: {failure}")
                continue
        if key in buffers:
            code = f"FORKLIFT_BUFFER_{key[-1].upper()}"
            if zone.get("floor_z_m", 0.0) != 0.0:
                failures.append(f"{code}: 버퍼는 바닥에 배치해야 함")
            swing_gap = _buffer_swing_gap(cfg, zone["center_xy"])
            if swing_gap < FORKLIFT_GAP_M:
                failures.append(f"{code}: ARM #1 스윙 이격 {swing_gap:.3f} m")
            for other, rect in rects.items():
                if other != key and _rect_gap(rects[key], rect) < PALLET_EDGE_GAP_M - 1e-9:
                    failures.append(f"{code}: {other} 팔레트와 이격 {PALLET_EDGE_GAP_M:.2f} m 미달")
            (gap, failure), check = _buffer_route(geometry, key, tuple(zone["center_xy"]))
        else:
            (gap, failure), check = _zone_route(geometry, key, zone)
        lowest = min(lowest, gap)
        if not failure:
            for name, rect in rects.items():
                if name == key:
                    continue
                gap, failure = check(name, rect)
                lowest = min(lowest, gap)
                if failure:
                    break
        if failure:
            failures.append(f"{code}: {failure}")
    for first, second, (gap, failure), check in _repeated_routes(geometry, zones, early=False):
        lowest = min(lowest, gap)
        if not failure:
            for key, rect in rects.items():
                if key != second:
                    gap, failure = check(key, rect)
                    lowest = min(lowest, gap)
                    if failure:
                        break
        if failure:
            failures.append(f"FORKLIFT_REPEAT_{first[-1].upper()}{second[-1].upper()}: {failure}")
    return tuple(failures), lowest


# --------------------------------------------------------------------------------------
# 평가기
# --------------------------------------------------------------------------------------
_SLOT_OFF = 0.3125   # SAFE_2X2_SLOT_OFFSETS_XY: 피치 0.625 m 의 절반
_SLOT_OFFSETS_XY = ((-_SLOT_OFF, -_SLOT_OFF), (_SLOT_OFF, -_SLOT_OFF),
                    (-_SLOT_OFF, _SLOT_OFF), (_SLOT_OFF, _SLOT_OFF))


def evaluate_layout(cfg: dict, *, pallet_top_tcp_m: float, stack_count: int = STACK_COUNT_TEST) -> dict:
    """배치 타당성 평가. 키워드 전용. 반환: feasible, failures, min_joint_margin_deg,
    joint_margin_deg (J1–J6), poses (conveyor_pick · load_a_slots · load_b_slots ·
    stack_levels · pallet_place_a · pallet_place_b)."""
    return _evaluate_layout(cfg, pallet_top_tcp_m, stack_count, check_forklift=True)


def _evaluate_layout(cfg, pallet_top_tcp_m, stack_count, *, check_forklift):
    if stack_count < 1:
        raise ValueError(f"stack_count 는 1 이상이어야 한다 (받음 {stack_count})")
    tcp = float(pallet_top_tcp_m)

    zones: Dict[str, dict] = {}
    config_fails: List[str] = []
    for key in ZONE_KEYS:
        z = cfg.get("pallet_zones", {}).get(key)
        if z is None:
            if key == "arm1_pallet_stack":
                config_fails.append("CONFIG_STACK: pallet_zones.arm1_pallet_stack 가 설정에 없다 "
                                    "(현재 설정은 기준 커밋 상태 — 최적화기가 생성한다)")
            continue
        fz = float(z.get("floor_z_m", 0.0))
        if not (FLOOR_Z_MIN_M <= fz <= FLOOR_Z_MAX_M):
            raise ValueError(f"{key} floor_z_m={fz} 가 [{FLOOR_Z_MIN_M}, {FLOOR_Z_MAX_M}] 밖이다")
        entry = {"center_xy": (float(z["center_xy"][0]), float(z["center_xy"][1])), "floor_z_m": fz}
        if "refill_approach_dir" in z:
            entry["refill_approach_dir"] = str(z["refill_approach_dir"])
        if "refill_approach_xy" in z:
            entry["refill_approach_xy"] = (float(z["refill_approach_xy"][0]), float(z["refill_approach_xy"][1]))
        zones[key] = entry

    base, yaw = _arm1(cfg)
    chain = _CHAIN
    pickup_xy = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    failures: List[str] = list(config_fails)
    margin_acc: Dict[str, float] = {n: math.inf for n in _JOINT_NAMES}
    poses: Dict[str, list] = {}

    # 1) 컨베이어 픽업: 접근 2.38 → 닫힘 1.722 m. 도달 실패는 예외 대신 REACH_PICKUP 코드.
    z_close = PICKUP_SURFACE_Z_M + DRUM_H_M + DRUM_TOP_TCP_M - SEAT_DROP_M
    q_seed = _seed(_seed_j1(base, yaw, pickup_xy))
    pick_path = _safe_line(chain, base, yaw, pickup_xy, PICKUP_APPROACH_Z_M, z_close, q_seed,
                           "REACH_PICKUP", "컨베이어 픽업", failures)
    _check_path(chain, pick_path, failures, "REACH_PICKUP", "컨베이어 픽업", margin_acc)
    poses["conveyor_pick"] = ([{"path": pick_path, "j1_deg": float(pick_path[0]["J1"]),
                                "transfer_time_s": _smoothstep_time_s(pick_path[0], pick_path[-1])}] if pick_path else [])
    q_after_pick = pick_path[-1] if pick_path else q_seed

    # 2) 적재 위치 슬롯 4개 (드럼 안착)
    for zone_key, poses_key, code in (("load_a", "load_a_slots", "REACH_LOAD_A"),
                                      ("load_b", "load_b_slots", "REACH_LOAD_B")):
        z = zones.get(zone_key)
        entries = []
        if z is not None:
            seat_z = z["floor_z_m"] + PALLET_HEIGHT_M + DRUM_H_M + DRUM_TOP_TCP_M - 0.005
            for idx, (ox, oy) in enumerate(_SLOT_OFFSETS_XY):
                xy = (z["center_xy"][0] + ox, z["center_xy"][1] + oy)
                path = _safe_line(chain, base, yaw, xy, PICKUP_APPROACH_Z_M, seat_z, q_after_pick,
                                  code, f"{zone_key} 슬롯 {idx}", failures)
                _check_path(chain, path, failures, code, f"{zone_key} 슬롯 {idx}", margin_acc)
                entries.append({"slot": idx, "xy": xy, "path": path,
                                "j1_deg": float(path[0]["J1"]) if path else None,
                                "transfer_time_s": _smoothstep_time_s(path[0], path[-1]) if path else None})
        poses[poses_key] = entries

    # 3) 스택 집기: k 단 = floor_z + k*0.15 + TCP, 그 위 접근.
    #    도달 실패도 REACH_STACK 코드로 보고하고 stack_levels 는 항상 stack_count 길이.
    stack = zones.get("arm1_pallet_stack")
    stack_entries = []
    q_after_stack = q_after_pick
    if stack is not None:
        for k in range(1, stack_count + 1):
            pick_z = stack["floor_z_m"] + k * PALLET_HEIGHT_M + tcp
            path = _safe_line(chain, base, yaw, stack["center_xy"],
                              pick_z + STACK_APPROACH_CLEAR_M, pick_z, q_after_stack,
                              "REACH_STACK", f"스택 {k} 단 집기", failures)
            _check_path(chain, path, failures, "REACH_STACK", f"스택 {k} 단 집기", margin_acc)
            stack_entries.append({"level": k, "xy": stack["center_xy"], "path": path,
                                  "j1_deg": float(path[0]["J1"]) if path else None,
                                  "transfer_time_s": _smoothstep_time_s(path[0], path[-1]) if path else None})
            if path:
                q_after_stack = path[-1]
    if stack is None:
        stack_entries = [{"level": k, "xy": None, "path": [], "j1_deg": None, "transfer_time_s": None}
                         for k in range(1, stack_count + 1)]
    poses["stack_levels"] = stack_entries

    # 4) 팔레트 놓기 (적재 위치) — poses 그룹 값은 모두 목록
    for zone_key, poses_key, code in (("load_a", "pallet_place_a", "REACH_PLACE_A"),
                                      ("load_b", "pallet_place_b", "REACH_PLACE_B")):
        z = zones.get(zone_key)
        if z is None:
            poses[poses_key] = []
            continue
        place_z = z["floor_z_m"] + PALLET_HEIGHT_M + tcp
        path = _safe_line(chain, base, yaw, z["center_xy"],
                          place_z + STACK_APPROACH_CLEAR_M, place_z, q_after_stack,
                          code, f"{zone_key} 팔레트 놓기", failures)
        _check_path(chain, path, failures, code, f"{zone_key} 팔레트 놓기", margin_acc)
        poses[poses_key] = [{"path": path, "j1_deg": float(path[0]["J1"]) if path else None,
                             "transfer_time_s": _smoothstep_time_s(path[0], path[-1]) if path else None}]

    # 5) 스윙: 드럼 픽업→슬롯 (운반 z 2.38, 월드 Y 한계 + FK 로 드럼 바닥 확인),
    #    팔레트 스택→적재 (타 도크 floor 기준 + 운반 높이의 스택 lift clearance 포함)
    j1_sum = 0.0
    longest_swing = 0.0
    for zone_key, code in (("load_a", "SWING_DRUM_A"), ("load_b", "SWING_DRUM_B")):
        z = zones.get(zone_key)
        if z is None:
            continue
        for idx, (ox, oy) in enumerate(_SLOT_OFFSETS_XY):
            xy = (z["center_xy"][0] + ox, z["center_xy"][1] + oy)
            r = _swing_check(chain, base, yaw, pickup_xy, xy, PICKUP_APPROACH_Z_M,
                             q_after_pick, failures, f"{code}_S{idx}", margin_acc, kind="drum")
            if r:
                j1_sum += r[0]
                longest_swing = max(longest_swing, r[1])
    if stack is not None:
        for zone_key, other_key, code in (("load_a", "load_b", "SWING_PALLET_A"),
                                          ("load_b", "load_a", "SWING_PALLET_B")):
            z = zones.get(zone_key)
            if z is None:
                continue
            other_floor = zones.get(other_key, {}).get("floor_z_m", 0.0)
            min_bottom = other_floor + PALLET_HEIGHT_M + DRUM_H_M + 0.10
            z_carry = max(min_bottom + PALLET_HEIGHT_M + tcp,
                          stack["floor_z_m"] + stack_count * PALLET_HEIGHT_M + tcp + STACK_APPROACH_CLEAR_M,
                          z["floor_z_m"] + PALLET_HEIGHT_M + tcp + STACK_APPROACH_CLEAR_M)
            r = _swing_check(chain, base, yaw, stack["center_xy"], z["center_xy"], z_carry,
                             q_after_stack, failures, code, margin_acc,
                             kind="pallet", pallet_top_tcp_m=tcp, min_bottom_z=min_bottom)
            if r:
                j1_sum += r[0]
                longest_swing = max(longest_swing, r[1])

    # 6) 정적 제약: footprint · 지게차 · payload
    failures.extend(_footprint_failures(cfg, zones))
    forklift_clearance = None
    if check_forklift:
        forklift_failures, forklift_clearance = _forklift_report(cfg, zones, stack_count)
        failures.extend(forklift_failures)
    failures.extend(_payload_failures(tcp))

    finite = [v for v in margin_acc.values() if math.isfinite(v)]
    min_margin = min(finite) if finite else float("inf")
    zones_out = {}
    for k, v in zones.items():
        e = {"center_xy": [v["center_xy"][0], v["center_xy"][1]], "floor_z_m": v["floor_z_m"]}
        if "refill_approach_dir" in v:
            e["refill_approach_dir"] = v["refill_approach_dir"]
        if "refill_approach_xy" in v:
            e["refill_approach_xy"] = [v["refill_approach_xy"][0], v["refill_approach_xy"][1]]
        zones_out[k] = e
    t_max = longest_swing
    for _grp, _entries in poses.items():
        for _e in _entries:
            _t = _e.get("transfer_time_s")
            if _t:
                t_max = max(t_max, float(_t))
    return {
        "feasible": not failures,
        "failures": failures,
        "min_joint_margin_deg": float(min_margin),
        "joint_margin_deg": {n: float(margin_acc[n]) for n in _JOINT_NAMES},
        "transfer_j1_sum_deg": float(j1_sum),
        "transfer_time_s": float(t_max),
        "min_forklift_clearance_m": forklift_clearance,
        "poses": poses,
        "zones": zones_out,
    }


# --------------------------------------------------------------------------------------
# 최적화기
# --------------------------------------------------------------------------------------
_YAW_CANDIDATES = tuple(float(y) for y in range(-180, 180, 5))
_DIRECTIONS = ("+x", "-x", "+y", "-y")


def _zone_grid(cfg, grid_step_m):
    reach = _CHAIN_REACH_UPPER_M
    base, _ = _arm1(cfg)
    bounds = cfg["facility"]["bounds_m"]
    axes = []
    for i, axis in enumerate(("x", "y")):
        lo = max(bounds[f"{axis}_min"], base[i] - reach)
        hi = min(bounds[f"{axis}_max"], base[i] + reach)
        axes.append(range(math.ceil(lo / grid_step_m), math.floor(hi / grid_step_m) + 1))
    return [(round(i * grid_step_m, 9), round(j * grid_step_m, 9))
            for i, j in product(*axes)]


def _floor_orders():
    maximum = round(FLOOR_Z_MAX_M / FLOOR_STEP_M)
    for level_sum in range(len(ZONE_KEYS) * maximum + 1):
        group = (levels for levels in product(range(maximum + 1), repeat=len(ZONE_KEYS))
                 if sum(levels) == level_sum)
        yield level_sum, tuple(tuple(round(level * FLOOR_STEP_M, 2) for level in levels)
                               for levels in group)


def _trial_cfg(cfg, zones, yaw, stack_count):
    trial = copy.deepcopy(cfg)
    for key, values in zones.items():
        zone = trial["pallet_zones"].setdefault(key, {})
        if key in ("load_a", "load_b"):
            dx, dy = (b - a for a, b in zip(zone["center_xy"], values["center_xy"]))
            if "seating_sensor_xy" in zone:
                x, y = zone["seating_sensor_xy"]
                zone["seating_sensor_xy"] = [round(x + dx, 9), round(y + dy, 9)]
            arm = trial["cells"]["kuka_1_sorter"]
            arm.setdefault("clean_pallet_docks_xy", {})[key[-1].upper()] = list(values["center_xy"])
        zone.update(values)
    stack = trial["pallet_zones"]["arm1_pallet_stack"]
    stack["initial_count"] = stack_count
    stack.setdefault("display_name", "ARM #1 빈 팔레트 보충 스택")
    trial["cells"]["kuka_1_sorter"]["yaw_deg"] = yaw
    return trial


def _axis_options(center, floor, key=None):
    for direction in _DIRECTIONS:
        heading = FS.ForkliftAutonomousPlanner.refill_heading({}, direction)
        stage_len, pre_align = FS.ForkliftAutonomousPlanner.clean_pick_run_in(
            "A" if key == "load_a" else "", heading,
        )
        _, stage = FS.ForkliftAutonomousPlanner.dock_points(center, heading, stage_len)
        h = math.radians(heading)
        yield {
            "center_xy": list(center),
            "floor_z_m": floor,
            "refill_approach_dir": direction,
            "refill_approach_xy": [stage[0] - pre_align * math.cos(h), stage[1] - pre_align * math.sin(h)],
        }


def _directionless_candidates(cfg, grid):
    base, _ = _arm1(cfg)
    conveyors = _conveyor_rects(cfg)
    walls = _wall_rects(cfg)
    for xy in grid:
        rect = _pallet_rect(xy)
        if _circle_rect_gap(base[:2], PLINTH_RADIUS_M, rect) < PALLET_EDGE_GAP_M - 1e-9:
            continue
        if any(_rect_gap(rect, obstacle) < CONVEYOR_GAP_M - 1e-9 for obstacle in conveyors):
            continue
        if any(_rect_gap(rect, obstacle) < PALLET_EDGE_GAP_M - 1e-9 for _, obstacle in walls):
            continue
        yield xy


def _load_center_allowed(cfg, key, xy):
    sorter = cfg["cells"]["kuka_1_sorter"]
    ax, ay = sorter["base_xyz"][:2]
    if math.hypot(abs(xy[0] - ax) + 0.32, abs(xy[1] - ay) + 0.32) >= sorter["reach_m"]:
        return False
    half = cfg["pallet_zones"]["pallet_size_m"][0] / 2
    if key == "load_a":
        conveyors = cfg["conveyors"]
        boundary = conveyors["intake_mainline"]["return_merge_xy"][0] + conveyors["belt_width_m"] / 2
        return xy[0] - half - boundary >= 3.20
    facility = cfg["facility"]
    thickness = facility.get("central_wall_thickness_m", facility["shielding_wall_thickness_m"])
    return facility["central_wall_x_m"] - thickness / 2 - (xy[0] + half) >= 3.20


def _vertical_margin(base, yaw, xy, top, bottom, seed, best_margin):
    try:
        path = _line_path(_CHAIN, base, yaw, xy, top, bottom, seed)
    except ValueError:
        return -math.inf, seed
    margin = min(best_margin, min(map(_min_margin, path)))
    return margin, path[-1]


def optimize_layout(cfg: dict, *, stack_count: int = STACK_COUNT_TEST, grid_step_m: float = FLOOR_STEP_M) -> dict:
    """Search the floor, yaw, center and approach grid in score order.

    The returned zones and yaw replay against the input's buffer placement.
    """
    if stack_count < 1:
        raise ValueError("stack_count must be at least one")
    if not math.isfinite(grid_step_m) or grid_step_m <= 0:
        raise ValueError("grid_step_m must be positive and finite")

    for tcp in PALLET_TOP_TCP_CANDIDATES_M:
        failure = _payload_failures(tcp)
        if failure:
            raise RuntimeError(failure[0])

    base, _ = _arm1(cfg)
    pickup = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    close = PICKUP_SURFACE_Z_M + DRUM_H_M + DRUM_TOP_TCP_M - SEAT_DROP_M
    @lru_cache(maxsize=None)
    def pickup_candidate(yaw):
        margin, seed = _vertical_margin(base, yaw, pickup, PICKUP_APPROACH_Z_M, close,
                                        _seed(_seed_j1(base, yaw, pickup)), math.inf)
        return margin, seed

    grid = tuple(_directionless_candidates(cfg, _zone_grid(cfg, grid_step_m)))
    rects = {xy: _pallet_rect(xy) for xy in grid}

    _, origins, _, flange = K._joint_frames(_CHAIN, np.zeros(len(_JOINT_NAMES)))
    shoulder_radius = math.dist(origins[0], origins[1])
    wrist_z_offset = math.dist(origins[-1], flange)
    upper_link = math.dist(origins[1], origins[2])
    forearm = math.dist(origins[2], origins[4])
    forearm_vector = origins[4] - origins[2]
    elbow_zero = math.degrees(math.atan2(forearm_vector[0], forearm_vector[2]))
    ik_wrist_tolerance = 0.001  # 0.1 mm translation plus 0.05° over the flange offset.

    def interval_margin(joint, lo, hi):
        center = (_JOINT_LO[joint] + _JOINT_UP[joint]) / 2
        q = max(lo, min(hi, center))
        return min(q - _JOINT_LO[joint], _JOINT_UP[joint] - q)

    @lru_cache(maxsize=131072)
    def approach_bounds(xy, world_z):
        # The J2/J3 links and the J6 origin are coplanar with J1. The
        # down-facing flange puts J6 directly above the target within IK tolerance.
        dx, dy = xy[0] - base[0], xy[1] - base[1]
        radius = math.hypot(dx, dy)
        azimuth = math.degrees(math.atan2(dy, dx))
        azimuth_error = math.degrees(math.asin(min(1.0, ik_wrist_tolerance / max(radius, 1e-12))))
        z = world_z - base[2] + wrist_z_offset - origins[1][2]
        bounds = []
        for r, angle in ((radius, azimuth), (-radius, azimuth + 180.0)):
            distance = math.hypot(r - shoulder_radius, z)
            near = max(0.0, distance - ik_wrist_tolerance)
            far = distance + ik_wrist_tolerance
            if near > upper_link + forearm or far < abs(upper_link - forearm):
                continue

            def bend(length):
                cosine = (length**2 - upper_link**2 - forearm**2) / (2 * upper_link * forearm)
                return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))

            # Both elbow branches are included. J4 rolls along the axis
            # leading to J5, so it does not change the J3-to-wrist distance.
            open_angle, closed_angle = bend(far), bend(near)
            alpha = math.degrees(math.atan2(r - shoulder_radius, z))
            alpha_error = (180.0 if distance <= ik_wrist_tolerance else
                           math.degrees(math.asin(ik_wrist_tolerance / distance)))

            def shoulder_angle(length):
                if length <= 1e-12:
                    return 180.0
                cosine = (upper_link**2 + length**2 - forearm**2) / (2 * upper_link * length)
                return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))

            # The upper arm is shorter than the forearm on this chain,
            # making the shoulder triangle angle monotone in wrist distance.
            beta_lo, beta_hi = shoulder_angle(far), shoulder_angle(near)
            branch_bounds = []
            for elbow_lo, elbow_hi, shoulder_lo, shoulder_hi in (
                (elbow_zero - closed_angle, elbow_zero - open_angle, alpha - beta_hi, alpha - beta_lo),
                (elbow_zero + open_angle, elbow_zero + closed_angle, alpha + beta_lo, alpha + beta_hi),
            ):
                lo, hi = shoulder_lo - alpha_error, shoulder_hi + alpha_error
                shoulder_margin = max(interval_margin(1, lo + turn, hi + turn)
                                      for turn in (-360.0, 0.0, 360.0))
                # J5 bends the J4 axis to point the flange down. The maximum
                # dot product over the J2/J3 intervals bounds its smallest bend.
                wrist_lo, wrist_hi = lo - elbow_hi, hi - elbow_lo
                dot = max(math.sin(math.radians(wrist_lo)), math.sin(math.radians(wrist_hi)))
                if 90.0 + 360.0 * math.ceil((wrist_lo - 90.0) / 360.0) <= wrist_hi:
                    dot = 1.0
                min_bend = max(0.0, math.degrees(math.acos(dot)) - 0.05)
                wrist_margin = min(-_JOINT_LO[4], _JOINT_UP[4]) - min_bend
                branch_bounds.append(min(shoulder_margin, interval_margin(2, elbow_lo, elbow_hi),
                                         wrist_margin))
            if radius <= ik_wrist_tolerance:
                azimuth_error = 180.0
            bounds.append((angle, azimuth_error, max(branch_bounds)))
        return bounds

    def approach_margin(xy, height, yaw):
        return max((
            min(elbow, 180.0 - abs((azimuth - yaw + 180.0) % 360.0 - 180.0) + error)
            for azimuth, error, elbow in approach_bounds(xy, height)
        ), default=-math.inf)

    geometry = _forklift_geometry(cfg)

    @lru_cache(maxsize=None)
    def load_allowed(name, xy):
        return _load_center_allowed(cfg, name, xy)

    # The public candidate changes only ZONE_KEYS and mounting yaw. Test
    # routes against the same buffer that callers will retain on replay.
    buffer = cfg["pallet_zones"].get("buffer_b")
    buffer_rect = None
    buffer_clearance = math.inf
    buffer_check = None
    if buffer is not None:
        buffer_xy = tuple(buffer["center_xy"])
        buffer_rect = _pallet_rect(buffer_xy)
        if buffer.get("floor_z_m", 0.0) != 0.0 or _buffer_swing_gap(cfg, buffer_xy) < FORKLIFT_GAP_M:
            raise RuntimeError("optimize_layout: buffer_b must be on the floor and clear of the arm swing")
        (buffer_clearance, failure), buffer_check = _buffer_route(geometry, "buffer_b", buffer_xy)
        if failure:
            raise RuntimeError(f"optimize_layout: FORKLIFT_BUFFER_B: {failure}")

    @lru_cache(maxsize=None)
    def directions(name, xy):
        usable = []
        for option in _axis_options(xy, 0.0, name):
            (gap, failure), check = _zone_route(geometry, name, option, early=True)
            if failure is None and buffer_rect is not None:
                buffer_gap, failure = check("buffer_b", buffer_rect)
                gap = min(gap, buffer_gap)
            if failure is None:
                usable.append((option, gap, check))
        return usable

    @lru_cache(maxsize=16384)
    def forklift_solution(positions):
        rects_by_name = {key: rects[xy] for key, xy in zip(ZONE_KEYS, positions)}
        clearance = buffer_clearance
        if buffer_rect is not None:
            south_gap = positions[1][1] - buffer_xy[1] - cfg["pallet_zones"]["pallet_size_m"][1]
            if not 0.50 - 1e-9 <= south_gap <= 1.00 + 1e-9:
                return None
            for name, rect in rects_by_name.items():
                if _rect_gap(buffer_rect, rect) < PALLET_EDGE_GAP_M - 1e-9:
                    return None
                gap, failure = buffer_check(name, rect)
                if failure:
                    return None
                clearance = min(clearance, gap)
            rects_by_name["buffer_b"] = buffer_rect

        compatible = []
        for key, xy in zip(ZONE_KEYS, positions):
            options = []
            for option, gap, check in directions(key, xy):
                gaps = [check(other, rect) for other, rect in rects_by_name.items()
                        if other not in (key, "buffer_b")]
                if all(failure is None for _, failure in gaps):
                    options.append((option, min([gap, *(distance for distance, _ in gaps)])))
            if not options:
                return None
            compatible.append(options)

        for combination in product(*compatible):
            options, gaps = zip(*combination)
            route_clearance = min(clearance, *gaps)
            route_zones = dict(zip(ZONE_KEYS, options))
            for _, second, (gap, failure), check in _repeated_routes(geometry, route_zones, early=True):
                if failure:
                    break
                route_clearance = min(route_clearance, gap)
                for name, rect in rects_by_name.items():
                    if name == second:
                        continue
                    gap, failure = check(name, rect)
                    if failure:
                        break
                    route_clearance = min(route_clearance, gap)
                if failure:
                    break
            else:
                return options, route_clearance
        return None

    @lru_cache(maxsize=32768)
    def vertical_candidate(floor, yaw, name, xy):
        is_stack = name == "arm1_pallet_stack"
        seed = pickup_candidate(yaw)[1]
        margin = math.inf
        if is_stack:
            for tcp in PALLET_TOP_TCP_CANDIDATES_M:
                previous = seed
                for level in range(1, stack_count + 1):
                    z = floor + level * PALLET_HEIGHT_M + tcp
                    margin, previous = _vertical_margin(base, yaw, xy, z + STACK_APPROACH_CLEAR_M,
                                                        z, previous, margin)
                    if margin < JOINT_MARGIN_MIN_DEG:
                        break
                if margin < JOINT_MARGIN_MIN_DEG:
                    break
        else:
            # Even at the accepted IK position tolerance, this endpoint
            # would put the drum beyond the conveyor-side Y limit.
            if xy[1] + _SLOT_OFF > CONVEYOR_NORTH_Y_MAX_M + 1.01e-4:
                return -math.inf
            seat = floor + PALLET_HEIGHT_M + DRUM_H_M + DRUM_TOP_TCP_M - 0.005
            for dx, dy in _SLOT_OFFSETS_XY:
                margin, _ = _vertical_margin(base, yaw, (xy[0] + dx, xy[1] + dy),
                                             PICKUP_APPROACH_Z_M, seat, seed, margin)
                if margin < JOINT_MARGIN_MIN_DEG:
                    break
        return margin

    # Prefer the neighborhood with the known side dock and north-stack geometry
    # to establish an incumbent. The complete grid is searched afterward.
    seed_offsets = dict(zip(ZONE_KEYS, ((-1.10, -1.48), (1.00, -1.58), (-1.00, 1.62))))

    def geometric_candidates(floor, yaw, name, stride, score_floor, warm):
        seed_xy = cfg["pallet_zones"].get(name, {}).get("center_xy")
        if seed_xy is None:
            seed_xy = tuple(base[i] + seed_offsets[name][i] for i in range(2))
        candidates = []
        for xy in grid:
            if stride > 1 and any(round(axis / grid_step_m) % stride for axis in xy):
                continue
            if warm and math.dist(xy, seed_xy) > 0.16:
                continue
            if name == "arm1_pallet_stack":
                poses = ((xy, floor + level * PALLET_HEIGHT_M + tcp + clearance)
                         for level in (1, stack_count) for tcp in PALLET_TOP_TCP_CANDIDATES_M
                         for clearance in (0.0, STACK_APPROACH_CLEAR_M))
            else:
                if not load_allowed(name, xy) or xy[1] + _SLOT_OFF > CONVEYOR_NORTH_Y_MAX_M + 1.01e-4:
                    continue
                seat = floor + PALLET_HEIGHT_M + DRUM_H_M + DRUM_TOP_TCP_M - 0.005
                poses = (((xy[0] + dx, xy[1] + dy), z) for dx, dy in _SLOT_OFFSETS_XY
                         for z in (seat, PICKUP_APPROACH_Z_M))
            bound = min(approach_margin(point, z, yaw) for point, z in poses)
            if bound >= score_floor:
                candidates.append((bound, xy))
        if warm:
            return sorted(candidates, key=lambda row: math.dist(row[1], seed_xy))
        return sorted(candidates, key=lambda row: -row[0])

    @lru_cache(maxsize=65536)
    def separated(a, b):
        return _rect_gap(rects[a], rects[b]) >= PALLET_EDGE_GAP_M - 1e-9

    load_width = cfg["pallet_zones"]["pallet_size_m"][0]

    @lru_cache(maxsize=16384)
    def route_pair_compatible(a_name, a, b_name, b):
        return (any(check(b_name, rects[b])[1] is None for _, _, check in directions(a_name, a))
                and any(check(a_name, rects[a])[1] is None for _, _, check in directions(b_name, b)))

    @lru_cache(maxsize=8192)
    def drum_swing_score(yaw, center):
        seed = pickup_candidate(yaw)[1]
        margins = dict.fromkeys(_JOINT_NAMES, math.inf)
        travel = 0.0
        for dx, dy in _SLOT_OFFSETS_XY:
            xy = (center[0] + dx, center[1] + dy)
            failures = []
            swing = _swing_check(_CHAIN, base, yaw, pickup, xy, PICKUP_APPROACH_Z_M,
                                 seed, failures, "SWING_DRUM", margins, kind="drum")
            if failures:
                return -math.inf, 0.0
            travel += swing[0]
        return min(margins.values()), travel

    def pallet_swing_bound(yaw, floors, positions):
        stack = positions[2]
        stack_top = floors[2] + stack_count * PALLET_HEIGHT_M + STACK_APPROACH_CLEAR_M
        bound = math.inf
        for i, load in enumerate(positions[:2]):
            floor = max(floors[1 - i] + 2 * PALLET_HEIGHT_M + DRUM_H_M + 0.10,
                        floors[i] + PALLET_HEIGHT_M + STACK_APPROACH_CLEAR_M, stack_top)
            for tcp in PALLET_TOP_TCP_CANDIDATES_M:
                bound = min(bound, approach_margin(stack, floor + tcp, yaw),
                            approach_margin(load, floor + tcp, yaw))
        return bound

    @lru_cache(maxsize=8192)
    def j1_intervals(xy, height, yaw, minimum):
        # A contender must leave at least the incumbent's margin at both
        # transfer endpoints. Keep both IK branches and the angle wrap.
        lower = float(_JOINT_LO[0]) + minimum - 1e-9
        upper = float(_JOINT_UP[0]) - minimum + 1e-9
        intervals = []
        for azimuth, error, margin_bound in approach_bounds(xy, height):
            if margin_bound < minimum - 1e-9:
                continue
            center = (azimuth - yaw + 180.0) % 360.0 - 180.0
            for turn in (-360.0, 0.0, 360.0):
                lo = max(lower, center + turn - error - 1e-9)
                hi = min(upper, center + turn + error + 1e-9)
                if lo <= hi:
                    intervals.append((lo, hi))
        return intervals

    def pallet_travel_lower_bound(yaw, floors, positions, minimum):
        # Total J1 travel via any intermediate point is at least the
        # distance between the endpoint intervals. Each TCP must qualify.
        stack = positions[2]
        per_tcp = []
        for tcp in PALLET_TOP_TCP_CANDIDATES_M:
            travel = 0.0
            for i, load in enumerate(positions[:2]):
                other_bottom = floors[1 - i] + PALLET_HEIGHT_M + DRUM_H_M + 0.10
                height = max(other_bottom + PALLET_HEIGHT_M + tcp,
                             floors[2] + stack_count * PALLET_HEIGHT_M + tcp + STACK_APPROACH_CLEAR_M,
                             floors[i] + PALLET_HEIGHT_M + tcp + STACK_APPROACH_CLEAR_M)
                start = j1_intervals(stack, height, yaw, minimum)
                end = j1_intervals(load, height, yaw, minimum)
                travel += min((
                    max(0.0, end_lo - start_hi, start_lo - end_hi)
                    for start_lo, start_hi in start for end_lo, end_hi in end
                ), default=0.0)
            per_tcp.append(travel)
        return max(per_tcp)

    def search(floor_group, best, *, stride, warm=False):
        best_score = None if best is None else (
            -best["score"]["min_joint_margin_deg"], best["score"]["transfer_j1_sum_deg"],
        )
        # Try promising yaw first to set a score floor. Pickup margin remains
        # a bound per yaw, independent of this ordering.
        configured_yaw = _arm1(cfg)[1]
        orientation_order = sorted(_YAW_CANDIDATES, key=lambda yaw: (
            warm and yaw != configured_yaw, abs(yaw + 90.0),
        ))
        for yaw in orientation_order:
            minimum = JOINT_MARGIN_MIN_DEG if best_score is None else -best_score[0]
            if min(approach_margin(pickup, z, yaw) for z in (PICKUP_APPROACH_Z_M, close)) < minimum:
                continue
            pickup_margin, _ = pickup_candidate(yaw)
            if pickup_margin < minimum:
                continue
            for floors in floor_group:
                if _stack_capacity_failure(floors[2], stack_count):
                    continue
                score_floor = JOINT_MARGIN_MIN_DEG if best_score is None else -best_score[0]
                loads_a, loads_b, stacks = (
                    geometric_candidates(floor, yaw, name, stride, score_floor, warm)
                    for name, floor in zip(ZONE_KEYS, floors)
                )
                for ma, a_xy in loads_a:
                    if best_score is not None and ma < -best_score[0]:
                        break
                    if not directions("load_a", a_xy):
                        continue
                    for mb, b_xy in loads_b:
                        if best_score is not None and min(ma, mb) < -best_score[0]:
                            break
                        if (b_xy[0] - load_width / 2) - (a_xy[0] + load_width / 2) < 0.70:
                            continue
                        if not route_pair_compatible("load_a", a_xy, "load_b", b_xy):
                            continue
                        current_floor = JOINT_MARGIN_MIN_DEG if best_score is None else -best_score[0]
                        a_margin = vertical_candidate(floors[0], yaw, "load_a", a_xy)
                        if a_margin < current_floor:
                            continue
                        b_margin = vertical_candidate(floors[1], yaw, "load_b", b_xy)
                        if b_margin < current_floor:
                            continue
                        drum_a_margin, drum_a_travel = drum_swing_score(yaw, a_xy)
                        if drum_a_margin < current_floor:
                            continue
                        drum_b_margin, drum_b_travel = drum_swing_score(yaw, b_xy)
                        margin_upper = min(pickup_margin, a_margin, b_margin, drum_a_margin, drum_b_margin)
                        if margin_upper < current_floor:
                            continue
                        for ms, stack_xy in stacks:
                            if best_score is not None and min(ma, mb, ms) < -best_score[0]:
                                break
                            if not (separated(a_xy, stack_xy) and separated(b_xy, stack_xy)):
                                continue
                            positions = (a_xy, b_xy, stack_xy)
                            current_floor = JOINT_MARGIN_MIN_DEG if best_score is None else -best_score[0]
                            if pallet_swing_bound(yaw, floors, positions) < current_floor:
                                continue
                            if best_score is not None and margin_upper <= current_floor:
                                lower_travel = drum_a_travel + drum_b_travel + pallet_travel_lower_bound(
                                    yaw, floors, positions, current_floor,
                                )
                                # Drum travel was summed separately by dock.
                                # Leave room for floating-point summation order.
                                if lower_travel > best_score[1] + 1e-7:
                                    continue
                            if not (route_pair_compatible("load_a", a_xy, "arm1_pallet_stack", stack_xy)
                                    and route_pair_compatible("load_b", b_xy, "arm1_pallet_stack", stack_xy)):
                                continue
                            if vertical_candidate(floors[2], yaw, ZONE_KEYS[2], stack_xy) < current_floor:
                                continue
                            zones = {name: {"center_xy": xy, "floor_z_m": floor}
                                     for name, xy, floor in zip(ZONE_KEYS, positions, floors)}
                            trial = _trial_cfg(cfg, zones, yaw, stack_count)
                            reports = []
                            for tcp in PALLET_TOP_TCP_CANDIDATES_M:
                                report = _evaluate_layout(trial, tcp, stack_count, check_forklift=False)
                                if not report["feasible"] or (
                                    best_score is not None and report["min_joint_margin_deg"] < -best_score[0]
                                ):
                                    break
                                reports.append(report)
                            if len(reports) != len(PALLET_TOP_TCP_CANDIDATES_M):
                                continue
                            margin = min(report["min_joint_margin_deg"] for report in reports)
                            travel = max(report["transfer_j1_sum_deg"] for report in reports)
                            score = (-margin, travel)
                            if best_score is not None and score >= best_score:
                                continue
                            solution = forklift_solution(positions)
                            if solution is None:
                                continue
                            options, clearance = solution
                            pz = trial["pallet_zones"]
                            for name, floor, option in zip(ZONE_KEYS, floors, options):
                                pz[name].update(option, floor_z_m=floor)
                            best_score = score
                            best = {
                                "zones": {name: pz[name] for name in ZONE_KEYS},
                                "buffers": {"buffer_b": pz["buffer_b"]} if "buffer_b" in pz else {},
                                "clean_pallet_docks_xy": trial["cells"]["kuka_1_sorter"]["clean_pallet_docks_xy"],
                                "arm1_yaw_deg": yaw,
                                "min_forklift_clearance_m": clearance,
                                "score": {"floor_sum": round(sum(floors), 2), "min_joint_margin_deg": margin,
                                          "transfer_j1_sum_deg": travel, "yaw_deg": yaw},
                            }
                            if warm or stride > 1:
                                return best
        return best

    for level_sum, floor_group in _floor_orders():
        stride = max(1, round(0.10 / grid_step_m))
        seed = search(floor_group, None, stride=1, warm=True) if level_sum == 0 else None
        if stride > 1 and seed is None:
            seed = search(floor_group, seed, stride=stride)
        best = search(floor_group, seed, stride=1)
        if best is not None:
            return best
    raise RuntimeError("optimize_layout: 두 툴 오프셋 모두 통과하는 후보를 찾지 못했다")


# --------------------------------------------------------------------------------------
# Revision 7 ARM-only evaluator & optimizer (forklift checks/objectives/audits ignored)
# --------------------------------------------------------------------------------------
REV7_LOAD_A_X_MAX_M = 13.80
REV7_LOAD_A_Y_MIN_M = 18.35
REV7_LOAD_B_X_MAX_M = 16.30
REV7_LOAD_B_Y_MAX_M = 19.75
REV7_STACK_X_MIN_M = 13.60
REV7_STACK_Y_MAX_M = 21.65
REV7_STACK_TARGET_XY = (16.30, 19.75)
REV7_STACK_RADIUS_PREF_M = 0.60


_ARM1_LINK_RADII = (0.47, 0.26, 0.30, 0.29, 0.27, 0.20)
_ARM1_LEVER_ARMS = np.array(
    [
        sum(float(np.linalg.norm(j["local_pos0"])) for j in _CHAIN["joints"][i + 1:])
        + float(np.linalg.norm(_CHAIN["ee_in_j6"]["pos"]))
        + 0.50
        for i in range(len(_CHAIN["joints"]))
    ],
    dtype=float,
)
_ARM1_OUT_AXIS = K.out_axis(_CHAIN)
_ARM1_TOOL_X_AXIS = K.tool_x_axis(_CHAIN)
_CAM2_FRUSTUM_CLEARANCE_M = 0.02
_CAM2_HOUSING_CLEARANCE_M = 0.05
_ARRIVAL_BOX_CLEARANCE_M = 0.05
_ENVELOPE_CLEARANCE_M = 0.02


def _box3d(x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> np.ndarray:
    return np.array([[x0, y0, z0], [x1, y1, z1]], dtype=float)


def _box_gap_3d(a: np.ndarray, b: np.ndarray) -> float:
    """Largest separating interval of two world-aligned 3D boxes."""
    return float(np.max(np.maximum(a[0] - b[1], b[0] - a[1])))


def _camera_gap_boxes(boxes: np.ndarray, cam2: dict) -> float:
    """Minimum separation from (B, 2, 3) boxes to Cam #2 sight frustum (positive = outside)."""
    eye = cam2["eye"]
    normals = cam2["normals"]
    plane_offsets = cam2["plane_offsets"]
    normal_lengths = cam2["normal_lengths"]
    sight = cam2["sight_bounds"]
    lo = boxes[:, None, 0, :] - eye
    hi = boxes[:, None, 1, :] - eye
    closest = np.where(normals[None, :, :] >= 0.0, lo, hi)
    plane_gap = np.max(
        (np.sum(closest * normals[None, :, :], axis=2) - plane_offsets[None, :]) / normal_lengths[None, :],
        axis=1,
    )
    sight_gap = np.max(np.maximum(boxes[:, 0, :] - sight[1], sight[0] - boxes[:, 1, :]), axis=1)
    return float(np.min(np.maximum(plane_gap, sight_gap)))


def _arm1_envelope_boxes(base_arr: np.ndarray, rot: np.ndarray, q_deg: np.ndarray) -> np.ndarray:
    """Return (N, 2, 3) world-aligned bounding boxes enclosing ARM #1 links and radial gripper."""
    _, joints, rotation, tcp = K._joint_frames(_CHAIN, np.deg2rad(q_deg))
    joints = joints @ rot.T + base_arr
    tcp = rot @ tcp + base_arr
    rotation = rot @ rotation

    starts = np.vstack((base_arr, joints[[0, 1, 2, 3, 4]]))
    ends = np.vstack((joints[[0, 1, 2, 3, 4]], tcp))
    t = np.linspace(0.0, 1.0, 9)[:, None]
    boxes_lo = []
    boxes_hi = []
    for start, end, radius in zip(starts, ends, _ARM1_LINK_RADII):
        pts = start[None, :] * (1.0 - t) + end[None, :] * t
        a, b = pts[:-1], pts[1:]
        boxes_lo.append(np.minimum(a, b) - radius)
        boxes_hi.append(np.maximum(a, b) + radius)

    tool_z = rotation @ _ARM1_OUT_AXIS
    tool_x = rotation @ _ARM1_TOOL_X_AXIS
    tool_y = np.cross(tool_z, tool_x)
    radial_extent = 0.43 * np.hypot(tool_x, tool_y)
    tip = tcp + 0.25 * tool_z
    boxes_lo.append((np.minimum(tcp, tip) - radial_extent)[None, :])
    boxes_hi.append((np.maximum(tcp, tip) + radial_extent)[None, :])

    return np.stack((np.vstack(boxes_lo), np.vstack(boxes_hi)), axis=1)


def _min_boxes_obstacle_gap(boxes: np.ndarray, obstacles: np.ndarray) -> float:
    sep = np.maximum(
        boxes[:, None, 0, :] - obstacles[None, :, 1, :],
        obstacles[None, :, 0, :] - boxes[:, None, 1, :],
    )
    return float(np.min(np.max(sep, axis=2)))


def _rev7_workcell_geometry(cfg: dict, zones: Dict[str, dict], stack_count: int) -> dict:
    pz = cfg.get("pallet_zones", {})
    px, py = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    surface = float(cfg.get("conveyors", {}).get("surface_z_m", PICKUP_SURFACE_Z_M))
    half_belt = float(cfg.get("conveyors", {}).get("belt_width_m", CONVEYOR_BELT_WIDTH_M)) / 2.0
    belt = _box3d(px - 2.0, py - half_belt, 0.0, px + 0.41, py + half_belt, surface + 0.08)
    drum_r = float(GRIPPER_SPEC["spec"]["body_radius"]) + 0.015
    arrival = _box3d(
        px - 0.45 - drum_r, py - drum_r, surface,
        px + drum_r, py + drum_r, surface + DRUM_H_M + 0.01,
    )

    psize = pz.get("pallet_size_m", [PALLET_SIZE_M, PALLET_SIZE_M])
    hw, hd = float(psize[0]) / 2.0, float(psize[1]) / 2.0

    def pallet_box(zone: dict, height: float) -> np.ndarray:
        x, y = float(zone["center_xy"][0]), float(zone["center_xy"][1])
        z = float(zone.get("floor_z_m", 0.0))
        return _box3d(x - hw, y - hd - 0.01, z, x + hw, y + hd, z + height)

    zone_boxes: Dict[str, np.ndarray] = {}
    if "arm1_pallet_stack" in zones:
        zone_boxes["arm1_pallet_stack"] = pallet_box(
            zones["arm1_pallet_stack"], stack_count * PALLET_HEIGHT_M + 0.036,
        )
    for key in ("load_a", "load_b"):
        if key in zones:
            zone_boxes[key] = pallet_box(zones[key], PALLET_HEIGHT_M)

    fixed_docks = [
        pallet_box(pz[key], PALLET_HEIGHT_M)
        for key in ("buffer_b", "empty_pallet_stack")
        if key in pz
    ]
    drums = []
    for key in ("load_a", "load_b"):
        if key not in zones:
            continue
        cx, cy = zones[key]["center_xy"]
        fz = float(zones[key]["floor_z_m"])
        for ox, oy in _SLOT_OFFSETS_XY:
            drums.append(_box3d(
                cx + ox - drum_r, cy + oy - drum_r, fz + PALLET_HEIGHT_M,
                cx + ox + drum_r, cy + oy + drum_r, max(0.31, fz + PALLET_HEIGHT_M) + DRUM_H_M,
            ))

    obstacles = [belt, arrival, *fixed_docks, *drums]
    for key in ("load_a", "load_b", "arm1_pallet_stack"):
        if key in zone_boxes:
            obstacles.append(zone_boxes[key])

    cam_data = None
    cam = cfg.get("vision_cameras", {}).get("cam_2_clean_pickup")
    if cam is not None:
        eye = np.array(cam["position_xyz"], dtype=float)
        toward = np.array(cam["look_at_xyz"], dtype=float) - eye
        toward = toward / np.linalg.norm(toward)
        right = np.cross(toward, [0.0, 0.0, 1.0])
        right = right / np.linalg.norm(right)
        up = np.cross(right, toward)
        hfov_slope = float(cam["horizontal_aperture_mm"]) / (2.0 * float(cam["focal_length_mm"]))
        vfov_slope = hfov_slope * float(cam["resolution"][1]) / float(cam["resolution"][0])
        normals = np.array([
            right - hfov_slope * toward, -right - hfov_slope * toward,
            up - vfov_slope * toward, -up - vfov_slope * toward,
            toward, -toward,
        ], dtype=float)
        far_depth = float(np.where(toward >= 0.0, arrival[1] - eye, arrival[0] - eye) @ toward)
        plane_offsets = np.array([0.0, 0.0, 0.0, 0.0, far_depth, 0.10], dtype=float)
        normal_lengths = np.linalg.norm(normals, axis=1)
        sight_bounds = np.array([np.minimum(eye, arrival[0]), np.maximum(eye, arrival[1])], dtype=float)
        housing = _box3d(
            float(eye[0] - 0.08), float(eye[1] - 0.11), 0.0,
            float(eye[0] + 0.08), float(eye[1] + 0.11), float(eye[2] + 0.11),
        )
        cam_data = {
            "eye": eye,
            "normals": normals,
            "plane_offsets": plane_offsets,
            "normal_lengths": normal_lengths,
            "sight_bounds": sight_bounds,
            "housing": housing,
        }

    return {
        "arrival": arrival,
        "zone_boxes": zone_boxes,
        "obstacles": np.array(obstacles, dtype=float),
        "cam2": cam_data,
    }


def _arm_only_extra_checks(
    cfg: dict,
    zones: Dict[str, dict],
    poses: Dict[str, list],
    stack_count: int,
    margin_acc: Dict[str, float],
) -> List[str]:
    """Additional ARM #1 hard gates for evaluate_layout_arm_only:
    - Fixed-pallet footprint edge gap (>= 0.30 m vs buffer_b and empty_pallet_stack)
    - buffer_b ARM #1 swing clearance (>= 0.30 m)
    - Drum-arrival box clearance & Cam #2 sight-frustum / housing non-occlusion
    - ARM #1 standby, APPROACH_PICK, and RETURN_STANDBY link+gripper envelope separation (> 0.02 m)
      plus J1-J6 joint margins (>= 5.0 deg).
    """
    failures: List[str] = []
    pz = cfg.get("pallet_zones", {})

    # 1) Fixed-pallet footprint edge gaps & buffer_b ARM #1 swing clearance
    for fixed_key in ("buffer_b", "empty_pallet_stack"):
        if fixed_key not in pz:
            continue
        fixed_rect = _pallet_rect(pz[fixed_key]["center_xy"])
        for k, z in zones.items():
            gap = _rect_gap(_pallet_rect(z["center_xy"]), fixed_rect)
            if gap < PALLET_EDGE_GAP_M - 1e-9:
                failures.append(
                    f"FOOTPRINT_PALLET: {k}·{fixed_key} 간격 {gap:.2f} m < {PALLET_EDGE_GAP_M} m"
                )
    if "buffer_b" in pz:
        swing_gap = _buffer_swing_gap(cfg, pz["buffer_b"]["center_xy"])
        if swing_gap < PALLET_EDGE_GAP_M - 1e-9:
            failures.append(
                f"BUFFER_SWING: buffer_b ARM #1 스윙 이격 {swing_gap:.3f} m < {PALLET_EDGE_GAP_M:.2f} m"
            )

    # 2) Drum-arrival box clearance & Cam #2 frustum / housing non-occlusion
    geom = _rev7_workcell_geometry(cfg, zones, stack_count)
    arrival = geom["arrival"]
    cam2 = geom["cam2"]
    for key, zbox in geom["zone_boxes"].items():
        arr_gap = _box_gap_3d(zbox, arrival)
        if arr_gap <= _ARRIVAL_BOX_CLEARANCE_M:
            failures.append(
                f"ARRIVAL_CLEARANCE: {key} 가 드럼 도착 영역과 간격 {arr_gap:.3f} m <= {_ARRIVAL_BOX_CLEARANCE_M:.2f} m"
            )
        if cam2 is not None:
            cam_gap = _camera_gap_boxes(zbox[None, :, :], cam2)
            if cam_gap <= _CAM2_FRUSTUM_CLEARANCE_M:
                failures.append(
                    f"CAM2_OCCLUSION: {key} 가 Cam #2 시야 절두체와 간격 {cam_gap:.3f} m <= {_CAM2_FRUSTUM_CLEARANCE_M:.2f} m"
                )
            house_gap = _box_gap_3d(zbox, cam2["housing"])
            if house_gap <= _CAM2_HOUSING_CLEARANCE_M:
                failures.append(
                    f"CAM2_HOUSING: {key} 가 Cam #2 하우징과 간격 {house_gap:.3f} m <= {_CAM2_HOUSING_CLEARANCE_M:.2f} m"
                )

    # 3) ARM #1 standby, APPROACH_PICK, and RETURN_STANDBY envelope separation + J1-J6 margins
    base, yaw = _arm1(cfg)
    base_arr = np.array(base, dtype=float)
    yaw_rad = math.radians(yaw)
    rot = np.array([
        [math.cos(yaw_rad), -math.sin(yaw_rad), 0.0],
        [math.sin(yaw_rad), math.cos(yaw_rad), 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=float)
    px, py = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    standby_world = (px + 0.75, py - 0.20, PICKUP_APPROACH_Z_M)
    try:
        q_standby_dict = _ik_point(
            _CHAIN, base, yaw, standby_world, _seed(_seed_j1(base, yaw, standby_world[:2])),
        )
    except ValueError as exc:
        failures.append(f"STANDBY_REACH: ARM #1 대기 자세 IK 실패 ({exc})")
        return failures
    q_standby = np.array([float(q_standby_dict[n]) for n in _JOINT_NAMES], dtype=float)

    segments: List[Tuple[str, np.ndarray, np.ndarray]] = [("STANDBY", q_standby, q_standby)]
    if poses.get("conveyor_pick") and poses["conveyor_pick"][0].get("path"):
        q_pick = np.array(
            [float(poses["conveyor_pick"][0]["path"][0][n]) for n in _JOINT_NAMES], dtype=float,
        )
        segments.append(("APPROACH_PICK", q_standby, q_pick))
    for zone_key, poses_key in (("load_a", "load_a_slots"), ("load_b", "load_b_slots")):
        for entry in poses.get(poses_key, []):
            if entry.get("path"):
                q_slot = np.array(
                    [float(entry["path"][0][n]) for n in _JOINT_NAMES], dtype=float,
                )
                segments.append((f"RETURN_STANDBY_{zone_key.upper()}_S{entry['slot']}", q_slot, q_standby))

    obstacles = geom["obstacles"]
    for seg_name, qa, qb in segments:
        travel = float(np.deg2rad(np.abs(qb - qa)) @ _ARM1_LEVER_ARMS)
        subdivisions = max(1, int(math.ceil(travel / 0.040)))
        samples = [qa] if subdivisions == 1 and np.allclose(qa, qb) else [
            qa + (qb - qa) * (i / subdivisions) for i in range(subdivisions + 1)
        ]
        min_obs_gap = math.inf
        min_cam_gap = math.inf
        margin_failed = False
        for q in samples:
            for idx, name in enumerate(_JOINT_NAMES):
                m = min(float(q[idx]) - _JOINT_LO[idx], _JOINT_UP[idx] - float(q[idx]))
                if m < margin_acc[name]:
                    margin_acc[name] = m
                if m < JOINT_MARGIN_MIN_DEG - 1e-9 and not margin_failed:
                    failures.append(
                        f"STANDBY_MARGIN: {seg_name} {name} 여유 {m:.2f}° < {JOINT_MARGIN_MIN_DEG}°"
                    )
                    margin_failed = True
            boxes = _arm1_envelope_boxes(base_arr, rot, q)
            obs_gap = _min_boxes_obstacle_gap(boxes, obstacles)
            if obs_gap < min_obs_gap:
                min_obs_gap = obs_gap
            if cam2 is not None:
                c_gap = _camera_gap_boxes(boxes, cam2)
                if c_gap < min_cam_gap:
                    min_cam_gap = c_gap
        if min_obs_gap <= _ENVELOPE_CLEARANCE_M:
            failures.append(
                f"STANDBY_INTERFERENCE: {seg_name} 링크·그리퍼 장애물 간격 {min_obs_gap:.3f} m <= {_ENVELOPE_CLEARANCE_M:.2f} m"
            )
        if cam2 is not None and min_cam_gap <= _CAM2_FRUSTUM_CLEARANCE_M:
            failures.append(
                f"CAM2_ARM_OCCLUSION: {seg_name} 링크·그리퍼 Cam #2 시야 간격 {min_cam_gap:.3f} m <= {_CAM2_FRUSTUM_CLEARANCE_M:.2f} m"
            )

    return failures


def evaluate_layout_arm_only(cfg: dict, *, pallet_top_tcp_m: float, stack_count: int = STACK_COUNT_TEST) -> dict:
    """Evaluate ARM #1 hard criteria only (both TCPs, 6-joint margins >= 5 deg, floor, payload,
    swing, footprint vs conveyor/plinth/walls/other pallets incl. fixed pallets, buffer_b swing,
    Cam #2 & drum-arrival non-occlusion, and standby/approach/return interference).
    Ignores all forklift routing/docking checks."""
    rep = _evaluate_layout(cfg, pallet_top_tcp_m, stack_count, check_forklift=False)
    margin_acc = dict(rep["joint_margin_deg"])
    extra_failures = _arm_only_extra_checks(cfg, rep["zones"], rep["poses"], stack_count, margin_acc)
    if extra_failures or margin_acc != rep["joint_margin_deg"]:
        failures = list(rep["failures"]) + extra_failures
        finite = [v for v in margin_acc.values() if math.isfinite(v)]
        min_margin = min(finite) if finite else float("inf")
        rep = {
            **rep,
            "feasible": not failures,
            "failures": failures,
            "min_joint_margin_deg": float(min_margin),
            "joint_margin_deg": {n: float(margin_acc[n]) for n in _JOINT_NAMES},
        }
    return rep


def _make_rev7_approach_bounds(base: Tuple[float, float, float]):
    """Closed-form J2/J3/J5 margin upper bound for down-facing poses (matches optimize_layout)."""
    origins = K._joint_frames(_CHAIN, np.zeros(len(_JOINT_NAMES)))[1]
    wrist_z_offset = float(np.linalg.norm(_CHAIN["ee_in_j6"]["pos"]))
    shoulder_radius = float(origins[1][0])
    upper_link = math.dist(origins[1], origins[2])
    forearm = math.dist(origins[2], origins[4])
    forearm_vector = origins[4] - origins[2]
    elbow_zero = math.degrees(math.atan2(forearm_vector[0], forearm_vector[2]))
    ik_wrist_tolerance = 0.001

    def interval_margin(joint: int, lo: float, hi: float) -> float:
        center = (_JOINT_LO[joint] + _JOINT_UP[joint]) / 2.0
        q = max(lo, min(hi, center))
        return min(q - _JOINT_LO[joint], _JOINT_UP[joint] - q)

    @lru_cache(maxsize=131072)
    def bound(xy: Tuple[float, float], world_z: float) -> float:
        dx, dy = xy[0] - base[0], xy[1] - base[1]
        radius = math.hypot(dx, dy)
        z = world_z - base[2] + wrist_z_offset - origins[1][2]
        best = -math.inf
        for r in (radius, -radius):
            distance = math.hypot(r - shoulder_radius, z)
            near = max(0.0, distance - ik_wrist_tolerance)
            far = distance + ik_wrist_tolerance
            if near > upper_link + forearm or far < abs(upper_link - forearm):
                continue

            def bend(length: float) -> float:
                cosine = (length**2 - upper_link**2 - forearm**2) / (2.0 * upper_link * forearm)
                return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))

            open_angle, closed_angle = bend(far), bend(near)
            alpha = math.degrees(math.atan2(r - shoulder_radius, z))
            alpha_error = (
                180.0 if distance <= ik_wrist_tolerance
                else math.degrees(math.asin(ik_wrist_tolerance / distance))
            )

            def shoulder_angle(length: float) -> float:
                if length <= 1e-12:
                    return 180.0
                cosine = (upper_link**2 + length**2 - forearm**2) / (2.0 * upper_link * length)
                return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))

            beta_lo, beta_hi = shoulder_angle(far), shoulder_angle(near)
            for elbow_lo, elbow_hi, shoulder_lo, shoulder_hi in (
                (elbow_zero - closed_angle, elbow_zero - open_angle, alpha - beta_hi, alpha - beta_lo),
                (elbow_zero + open_angle, elbow_zero + closed_angle, alpha + beta_lo, alpha + beta_hi),
            ):
                lo, hi = shoulder_lo - alpha_error, shoulder_hi + alpha_error
                shoulder_margin = max(
                    interval_margin(1, lo + turn, hi + turn) for turn in (-360.0, 0.0, 360.0)
                )
                wrist_lo, wrist_hi = lo - elbow_hi, hi - elbow_lo
                dot = max(math.sin(math.radians(wrist_lo)), math.sin(math.radians(wrist_hi)))
                if 90.0 + 360.0 * math.ceil((wrist_lo - 90.0) / 360.0) <= wrist_hi:
                    dot = 1.0
                min_bend = max(0.0, math.degrees(math.acos(dot)) - 0.05)
                wrist_margin = min(-_JOINT_LO[4], _JOINT_UP[4]) - min_bend
                best = max(best, min(shoulder_margin, interval_margin(2, elbow_lo, elbow_hi), wrist_margin))
        return best

    return bound


def _rev7_endpoint_j2_to_6_margin(approach_bound, xy, floor_z, kind, stack_count):
    """Fast closed-form yaw-independent J2/J3/J5 endpoint margin upper bound."""
    best_m = math.inf
    if kind in ("load_a", "load_b"):
        seat_z = floor_z + PALLET_HEIGHT_M + DRUM_H_M + DRUM_TOP_TCP_M - 0.005
        for ox, oy in _SLOT_OFFSETS_XY:
            sxy = (xy[0] + ox, xy[1] + oy)
            for z in (PICKUP_APPROACH_Z_M, seat_z):
                m = approach_bound(sxy, z)
                if m < JOINT_MARGIN_MIN_DEG:
                    return -math.inf
                if m < best_m:
                    best_m = m
        for z in (
            floor_z + PALLET_HEIGHT_M + min(PALLET_TOP_TCP_CANDIDATES_M),
            floor_z + PALLET_HEIGHT_M + max(PALLET_TOP_TCP_CANDIDATES_M) + STACK_APPROACH_CLEAR_M,
        ):
            m = approach_bound(xy, z)
            if m < JOINT_MARGIN_MIN_DEG:
                return -math.inf
            if m < best_m:
                best_m = m
        return best_m
    for z in (
        floor_z + PALLET_HEIGHT_M + min(PALLET_TOP_TCP_CANDIDATES_M),
        floor_z + stack_count * PALLET_HEIGHT_M + max(PALLET_TOP_TCP_CANDIDATES_M) + STACK_APPROACH_CLEAR_M,
    ):
        m = approach_bound(xy, z)
        if m < JOINT_MARGIN_MIN_DEG:
            return -math.inf
        if m < best_m:
            best_m = m
    return best_m


def _rev7_best_yaws(base, pickup, a_xy, b_xy, s_xy):
    """Rank all feasible 5-deg mount yaws by worst J1 margin across pickup, standby, 8 slots, and stack."""
    standby_xy = (pickup[0] + 0.75, pickup[1] - 0.20)
    pts = [pickup, standby_xy, a_xy, b_xy, s_xy]
    for c in (a_xy, b_xy):
        for ox, oy in _SLOT_OFFSETS_XY:
            pts.append((c[0] + ox, c[1] + oy))
    azs = [math.degrees(math.atan2(p[1] - base[1], p[0] - base[0])) for p in pts]
    scored = []
    for yaw in _YAW_CANDIDATES:
        j1s = [((a - yaw + 180.0) % 360.0) - 180.0 for a in azs]
        j1_margin = min(180.0 - abs(j) for j in j1s)
        span = max(j1s) - min(j1s)
        if j1_margin >= JOINT_MARGIN_MIN_DEG and span < 350.0:
            scored.append((j1_margin, yaw))
    scored.sort(reverse=True)
    return scored


def optimize_layout_arm_only(
    cfg: dict,
    *,
    stack_count: int = STACK_COUNT_TEST,
    grid_step_m: float = FLOOR_STEP_M,
    max_full_evals: Optional[int] = None,
) -> dict:
    """Revision 7 ARM-only layout optimizer (ignores all forklift checks, objectives, and audits).

    Constraints:
      - load_a.center_xy[1] == load_b.center_xy[1] (exact equality on grid)
      - load_a: x <= 13.80, y >= 14.20
      - load_b: x <= 16.30, y <= 15.60
      - arm1_pallet_stack: x >= 13.60, y <= 17.50, within ~0.60 m of [16.30, 15.60] if feasible
        (otherwise nearest feasible)
      - buffer_b left unchanged
      - All ARM #1 hard criteria (both TCPs 0.185/0.260, 6-joint margins >= 5 deg, 5 deg yaw sweep,
        floor first, payload, swing, footprint vs conveyor/plinth/walls/other pallets incl. fixed
        pallets, buffer_b swing, Cam #2 & drum-arrival non-occlusion, standby/approach/return).
    """
    if stack_count < 1:
        raise ValueError("stack_count must be at least one")
    if not math.isfinite(grid_step_m) or grid_step_m <= 0:
        raise ValueError("grid_step_m must be positive and finite")
    for tcp in PALLET_TOP_TCP_CANDIDATES_M:
        failure = _payload_failures(tcp)
        if failure:
            raise RuntimeError(failure[0])

    pz_cfg = cfg.get("pallet_zones", {})
    if "buffer_b" in pz_cfg:
        swing_gap = _buffer_swing_gap(cfg, pz_cfg["buffer_b"]["center_xy"])
        if swing_gap < PALLET_EDGE_GAP_M - 1e-9:
            raise RuntimeError(
                f"optimize_layout_arm_only: buffer_b ARM #1 스윙 이격 {swing_gap:.3f} m < {PALLET_EDGE_GAP_M:.2f} m"
            )

    base, _ = _arm1(cfg)
    pickup = tuple(map(float, cfg["cells"]["kuka_1_sorter"]["pickup_xy"]))
    reach_cfg = float(cfg["cells"]["kuka_1_sorter"]["reach_m"])
    fixed_rects = [
        _pallet_rect(pz_cfg[k]["center_xy"])
        for k in ("buffer_b", "empty_pallet_stack")
        if k in pz_cfg
    ]
    grid = tuple(
        xy for xy in _directionless_candidates(cfg, _zone_grid(cfg, grid_step_m))
        if all(_rect_gap(_pallet_rect(xy), fr) >= PALLET_EDGE_GAP_M - 1e-9 for fr in fixed_rects)
    )
    rects = {xy: _pallet_rect(xy) for xy in grid}

    static_geom = _rev7_workcell_geometry(cfg, {}, stack_count)
    arrival_box = static_geom["arrival"]
    cam2 = static_geom["cam2"]
    psize = pz_cfg.get("pallet_size_m", [PALLET_SIZE_M, PALLET_SIZE_M])
    hw, hd = float(psize[0]) / 2.0, float(psize[1]) / 2.0

    def zone_box_clear(xy: Tuple[float, float], floor_z: float, height: float) -> bool:
        zbox = _box3d(xy[0] - hw, xy[1] - hd - 0.01, floor_z, xy[0] + hw, xy[1] + hd, floor_z + height)
        if _box_gap_3d(zbox, arrival_box) <= _ARRIVAL_BOX_CLEARANCE_M:
            return False
        if cam2 is not None:
            if _camera_gap_boxes(zbox[None, :, :], cam2) <= _CAM2_FRUSTUM_CLEARANCE_M:
                return False
            if _box_gap_3d(zbox, cam2["housing"]) <= _CAM2_HOUSING_CLEARANCE_M:
                return False
        return True

    def within_reach(xy, is_load):
        if is_load:
            return math.hypot(abs(xy[0] - base[0]) + 0.32, abs(xy[1] - base[1]) + 0.32) < reach_cfg
        return math.hypot(xy[0] - base[0], xy[1] - base[1]) <= _CHAIN_REACH_UPPER_M

    raw_a = [
        xy for xy in grid
        if xy[0] <= REV7_LOAD_A_X_MAX_M + 1e-9
        and REV7_LOAD_A_Y_MIN_M - 1e-9 <= xy[1] <= REV7_LOAD_B_Y_MAX_M + 1e-9
        and within_reach(xy, True)
    ]
    raw_b = [
        xy for xy in grid
        if xy[0] <= REV7_LOAD_B_X_MAX_M + 1e-9
        and REV7_LOAD_A_Y_MIN_M - 1e-9 <= xy[1] <= REV7_LOAD_B_Y_MAX_M + 1e-9
        and within_reach(xy, True)
    ]
    raw_s = [
        xy for xy in grid
        if xy[0] >= REV7_STACK_X_MIN_M - 1e-9
        and xy[1] <= REV7_STACK_Y_MAX_M + 1e-9
        and within_reach(xy, False)
    ]

    approach_bound = _make_rev7_approach_bounds(base)
    stack_h = stack_count * PALLET_HEIGHT_M + 0.036

    for _level_sum, floor_group in _floor_orders():
        for floors in floor_group:
            fa, fb, fs = floors
            ok_a = [
                (m, xy) for xy in raw_a
                if zone_box_clear(xy, fa, PALLET_HEIGHT_M)
                and (m := _rev7_endpoint_j2_to_6_margin(approach_bound, xy, fa, "load_a", stack_count)) >= JOINT_MARGIN_MIN_DEG
            ]
            ok_b = [
                (m, xy) for xy in raw_b
                if zone_box_clear(xy, fb, PALLET_HEIGHT_M)
                and (m := _rev7_endpoint_j2_to_6_margin(approach_bound, xy, fb, "load_b", stack_count)) >= JOINT_MARGIN_MIN_DEG
            ]
            ok_s = [
                (m, math.hypot(xy[0] - REV7_STACK_TARGET_XY[0], xy[1] - REV7_STACK_TARGET_XY[1]), xy)
                for xy in raw_s
                if zone_box_clear(xy, fs, stack_h)
                and (m := _rev7_endpoint_j2_to_6_margin(approach_bound, xy, fs, "arm1_pallet_stack", stack_count)) >= JOINT_MARGIN_MIN_DEG
            ]
            if not (ok_a and ok_b and ok_s):
                continue

            by_y_a: Dict[float, List[Tuple[float, Tuple[float, float]]]] = {}
            for m, xy in ok_a:
                by_y_a.setdefault(xy[1], []).append((m, xy))
            by_y_b: Dict[float, List[Tuple[float, Tuple[float, float]]]] = {}
            for m, xy in ok_b:
                by_y_b.setdefault(xy[1], []).append((m, xy))

            preferred_s = [item for item in ok_s if item[1] <= REV7_STACK_RADIUS_PREF_M + 1e-9]
            stack_pools = [preferred_s, ok_s] if preferred_s else [ok_s]

            for pool in stack_pools:
                triples = []
                for y in sorted(set(by_y_a) & set(by_y_b)):
                    for ma, a_xy in by_y_a[y]:
                        ra = rects[a_xy]
                        for mb, b_xy in by_y_b[y]:
                            if b_xy[0] <= a_xy[0]:
                                continue
                            rb = rects[b_xy]
                            if _rect_gap(ra, rb) < PALLET_EDGE_GAP_M - 1e-9:
                                continue
                            for ms, d_target, s_xy in pool:
                                rs = rects[s_xy]
                                if _rect_gap(ra, rs) < PALLET_EDGE_GAP_M - 1e-9:
                                    continue
                                if _rect_gap(rb, rs) < PALLET_EDGE_GAP_M - 1e-9:
                                    continue
                                triples.append((min(ma, mb, ms), -d_target, a_xy, b_xy, s_xy))
                if not triples:
                    continue
                triples.sort(reverse=True)

                best = None
                best_score = None
                evals = 0
                for m_est, neg_d, a_xy, b_xy, s_xy in triples:
                    if max_full_evals is not None and evals >= max_full_evals:
                        break
                    if best_score is not None and m_est < -best_score[0] - 1e-4:
                        break
                    scored_yaws = _rev7_best_yaws(base, pickup, a_xy, b_xy, s_xy)
                    for j1_upper, yaw in scored_yaws:
                        if max_full_evals is not None and evals >= max_full_evals:
                            break
                        if best_score is not None and min(m_est, j1_upper) < -best_score[0] - 1e-4:
                            break
                        evals += 1
                        zones = {
                            "load_a": {"center_xy": [a_xy[0], a_xy[1]], "floor_z_m": fa},
                            "load_b": {"center_xy": [b_xy[0], b_xy[1]], "floor_z_m": fb},
                            "arm1_pallet_stack": {"center_xy": [s_xy[0], s_xy[1]], "floor_z_m": fs},
                        }
                        trial = _trial_cfg(cfg, zones, yaw, stack_count)
                        reports = []
                        for tcp in PALLET_TOP_TCP_CANDIDATES_M:
                            rep = evaluate_layout_arm_only(trial, pallet_top_tcp_m=tcp, stack_count=stack_count)
                            if not rep["feasible"]:
                                break
                            reports.append(rep)
                        if len(reports) != len(PALLET_TOP_TCP_CANDIDATES_M):
                            continue
                        margin = min(r["min_joint_margin_deg"] for r in reports)
                        travel = max(r["transfer_j1_sum_deg"] for r in reports)
                        score = (-round(margin, 4), round(travel, 4), round(-neg_d, 4))
                        if best_score is None or score < best_score:
                            best_score = score
                            pz = trial["pallet_zones"]
                            best = {
                                "zones": {name: pz[name] for name in ZONE_KEYS},
                                "buffers": {"buffer_b": pz["buffer_b"]} if "buffer_b" in pz else {},
                                "clean_pallet_docks_xy": trial["cells"]["kuka_1_sorter"]["clean_pallet_docks_xy"],
                                "arm1_yaw_deg": float(yaw),
                                "stack_dist_to_target_m": round(-neg_d, 4),
                                "joint_margin_deg": {
                                    j: min(r["joint_margin_deg"][j] for r in reports) for j in _JOINT_NAMES
                                },
                                "score": {
                                    "floor_sum": round(sum(floors), 2),
                                    "min_joint_margin_deg": margin,
                                    "transfer_j1_sum_deg": travel,
                                    "yaw_deg": float(yaw),
                                },
                            }
                if best is not None:
                    return best
    raise RuntimeError("optimize_layout_arm_only: Rev 7 제약과 두 툴 오프셋을 만족하는 후보를 찾지 못했다")
