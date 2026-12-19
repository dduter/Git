"""Dual FANUC M-900iB/700E + 4-Hook Radial Drum Gripper Facility Workcell Controller (`ARM #1` & `ARM #2`).

CPU import-safe at module top-level (zero `SimulationApp`, `omni`, `pxr`, or `rclpy` top-level imports;
100% decoupled from `src/` ROS 2 packages).

Integrates `isaacsim/fanuc_m900ib700e` (M-900iB/700E + radial 4-hook V-band drum gripper) and
`isaacsim/scene/assets/drum_overpack_band` (`assets_drums_packs.usd` + `overpack_320L.usd`) into the
`36.0m x 20.0m` nuclear waste facility:
- `ARM #1` (`(12.70, 15.55, 0.35)` steel mounting plinth): Clean 2x2 Palletizer
  (`CleanPickup (10.85, 15.55, Z=0.65)` -> `Load A (11.60, 13.70)` / `Load B (13.80, 13.70)`).
- `ARM #2` (`(9.20, 5.40, 0.35)` Hot Cell mounting plinth): Sealed Hot Cell 320L Overpack Encapsulator
  (`Bypass (7.95, 3.50, Z=0.65)` or `DeconFail (7.95, 6.60, Z=0.65)` -> `OverpackLoad (10.30, 4.80, Z=0.25)`).

Industrial & Nuclear Safety Rules Enforced:
1. 350 mm Steel Mounting Plinth + Back-to-Front 2x2 Pallet Loading Order (`south outer row -> north inner row`)
   so all 13 facility stations converge within M-900iB/700E's vertical-downward wrist envelope.
2. C7 45-deg Diagonal Hook Alignment (`yaw_deg = 0.0` world-grid aligned): preserves `+35.0 mm` clearance
   from adjacent drums on 0.625 m 2x2 pallets (preventing `-33.0 mm` grid-axis hook collision).
3. Overpack Annulus Release Stroke (`release_in_overpack`, NOT full `open`; v2 15.9 / 31.8 mm, v1 14.0 / 29.6 mm)
   inside 320L Overpacks so hook shanks keep their clearance to the hollow inner wall (v2 3.05 mm, v1 3.9 mm).

Gripper version: `GRIPPER_VERSION` env var (`v2` default = industrial carrier gripper, `v1` = original hub gripper).
The same variable selects the USD in `sim/gripper_rig.py`, so the spec JSON and the spawned USD always match.
4. Payload & Wrist Moment Guard (`<= 380 kg` rated / `400 kg` max design, J4/J5 <= 5000 N*m) +
   100 mm Test-Lift Lug-Snag / Tilt Verification (`tilt <= 1.5 deg`, `|dz| <= 12 mm`) before swinging.
5. S-Curve Smoothstep Joint Transfer (`>= 4.0 s`) + Final 50 mm Zero-Drop Slow Descent (`0.05 m/s` + 5 mm unseat)
   to limit 2 mm steel band dynamic bending stress and keep touchdown impact `<= 0.06 m/s`.
6. ISO 10218-2 Forklift Workcell Handoff Pause, `-40 Pa` Hot Cell Containment Airlock Interlock, and
   Global E-Stop Self-Locking Lead-Screw Hold (never drops a suspended radioactive drum).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field, replace
import json
import math
import os
from pathlib import Path
import sys
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np


FANUC_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FANUC_DIR.parent
MOTION_DIR = FANUC_DIR / "motion"
GRIPPER_DIR = FANUC_DIR / "gripper"
SIM_DIR = FANUC_DIR / "sim"
DRUM_BAND_DIR = ISAACSIM_DIR / "scene" / "assets" / "drum_overpack_band"

for _p in (MOTION_DIR, GRIPPER_DIR, SIM_DIR, ISAACSIM_DIR / "scene"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import kinematics as K  # noqa: E402
import payload_check as PC  # noqa: E402
from facility.overpack_lid_asset import add_vband_closure_hardware  # noqa: E402


ARM_JOINT_NAMES: Tuple[str, ...] = ("J1", "J2", "J3", "J4", "J5", "J6")
HOOK_JOINT_NAMES: Tuple[str, ...] = ("hook_1_joint", "hook_2_joint", "hook_3_joint", "hook_4_joint")
ARM_MOUNT_PLINTH_Z_M: float = 0.35
GRID_ALIGNED_TOOL_YAW_DEG: float = 0.0  # Keeps 4 diagonal hooks at 45 deg to X/Y pallet grid (+35 mm C7 clearance)
# [한글] ARM #1 이 든 물체를 돌리는 속도 상한 (smoothstep 최고 속도). 갈고리는 드럼 테를 마찰로 잡으므로 공중에서 드럼이 빨리
# 돌면 미끄러져 놓칩니다 (2026-12-16 라벨 정렬 180 도를 4 s 에 돌려 드럼을 떨어뜨림: 최고 약 67 도/s).
#   LOAD_SPIN_PEAK_DEG_S  든 물체의 월드 yaw 변화 (도구가 아래를 볼 때 = J1 + J6 변화)
#   J6_PEAK_DEG_S         손목 J6 관절 자체
LOAD_SPIN_PEAK_DEG_S: float = 25.0
J6_PEAK_DEG_S: float = 60.0
# [한글] 드럼을 든 선회의 J1 최고 속도: G13 (README, 380 kg, 90 도) 에서 PASS 한 가장 빠른 값 45 도/s (3 s).
# 선회 시간은 고정 4 s 대신 회전각으로 정합니다 (작은 각은 빨라지고, 135 ~ 162 도는 시험 범위 안으로 느려짐).
# 2026-12-17: 45 -> 30 도/s. 45 도/s 로 360 kg 을 나르다 보호정지 0.16 s (ISO 13855 안전 거리) 로 멈추면 G11 에서 손목 J4 110 %,
# 갈고리 1.54 mm 로 사양 밖 (README G13 "선회 중 정지"). 정지 감속도는 속도에 비례하므로 속도를 낮춤.
J1_LOADED_PEAK_DEG_S: float = 30.0
J1_PEAK_DEG_S: float = 64.0          # 빈 공구 (80 도/s 의 80 %)
MIN_SWING_SEC: float = 1.5           # 선회 시간 하한 (설정 transfer_s 가 이보다 크면 그 값이 하한)
# [한글] 빈 공구 상하 직선 이동 (집으러 내려가기의 빠른 구간, 놓은 뒤 올라가기): 짐이 없어 미끄러짐 위험이 없으므로
# 1.6 배, 최고 0.30 m/s. 접촉 직전 0.05 m/s 구간은 그대로. 드럼을 든 구간은 시험 (2 단계) 전까지 그대로.
EMPTY_LINE_SPEED_SCALE: float = 1.6
EMPTY_LINE_SPEED_MAX_MPS: float = 0.30
# [한글] 보호정지 (라이트 커튼 · 지게차 적재 자리 인터록) = 제어 정지 IEC 60204-1 Stop Category 2: 궤적을 따라 이 시간 동안
# 속도 배율을 1 -> 0 으로 줄여 멈추고, 풀리면 같은 시간 동안 0 -> 1 로 다시 올립니다 (경로를 벗어나지 않음).
# 정지 시간은 ISO 13855 안전 거리에서: 커튼 선 ~ ARM #1 작업 반경 끝 S = 0.48 m, S = 2000 T + 8 (d - 14) (S < 500 mm),
# 커튼 해상도 d = 30 mm -> T <= 0.176 s, 커튼 반응 약 15 ms 를 빼 로봇 정지 0.16 s. 선회 중 (J1 45 도/s) 이면 J1 이 약 3.6 도 더 돎.
# 비상정지는 즉시 그 자리 (그대로).
PROTECTIVE_STOP_RAMP_SEC: float = 0.16
FANUC_ARM_YELLOW_RGB: Tuple[float, float, float] = (0.97, 0.78, 0.02)
FANUC_JOINT_BLACK_RGB: Tuple[float, float, float] = (0.08, 0.08, 0.09)
HIGH_CLEARANCE_EE_Z_WORLD_M: float = 2.38  # Drum bottom = 1.296m (> 1.194m standing drums + 102mm; > 0.65m conveyor + 646mm!)


def sync_gripper_colors_to_fanuc_arm(
    stage,
    robot_path: str,
    gripper_path: str,
    fallback_yellow: Tuple[float, float, float] = FANUC_ARM_YELLOW_RGB,
    fallback_black: Tuple[float, float, float] = FANUC_JOINT_BLACK_RGB,
) -> Dict[str, Tuple[float, float, float]]:
    """Match radial gripper body beige -> FANUC robot arm yellow & end-effector hooks -> FANUC joint black."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    arm_yellow = fallback_yellow
    joint_black = fallback_black

    r_root = stage.GetPrimAtPath(robot_path)
    if r_root and r_root.IsValid():
        best_y_score = -1.0
        best_b_luma = 999.0
        for p in Usd.PrimRange(r_root):
            if p.GetTypeName() != "Shader":
                continue
            for attr_name in ("inputs:diffuse_color_constant", "inputs:diffuseColor"):
                attr = p.GetAttribute(attr_name)
                if not attr or not attr.IsValid():
                    continue
                val = attr.Get()
                if val is None or len(val) < 3:
                    continue
                r, g, b = float(val[0]), float(val[1]), float(val[2])
                y_score = (r + g) * 0.5 - b
                luma = 0.299 * r + 0.587 * g + 0.114 * b
                if r > 0.65 and g > 0.45 and b < 0.25 and y_score > best_y_score:
                    best_y_score = y_score
                    arm_yellow = (round(r, 4), round(g, 4), round(b, 4))
                if 0.01 <= luma < 0.22 and abs(r - b) < 0.06 and luma < best_b_luma:
                    best_b_luma = luma
                    joint_black = (round(r, 4), round(g, 4), round(b, 4))

    g_root = stage.GetPrimAtPath(gripper_path)
    if g_root and g_root.IsValid():
        for p in Usd.PrimRange(g_root):
            p_low = p.GetPath().pathString.lower()
            if p.GetTypeName() == "Shader":
                target_rgb = arm_yellow if "yellow" in p_low else (joint_black if "black" in p_low else None)
                if target_rgb is not None:
                    c3 = Gf.Vec3f(*target_rgb)
                    for attr_name in ("inputs:diffuse_color_constant", "inputs:diffuseColor"):
                        attr = p.GetAttribute(attr_name)
                        if attr and attr.IsValid():
                            attr.Set(c3)
                    sh = UsdShade.Shader(p)
                    if not p.GetAttribute("inputs:diffuse_color_constant") and not p.GetAttribute("inputs:diffuseColor"):
                        sh.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(c3)
            elif p.IsA(UsdGeom.Gprim):
                is_black_part = ("/hook_" in p_low) or p.IsA(UsdGeom.Cylinder)
                rgb = joint_black if is_black_part else arm_yellow
                UsdGeom.Gprim(p).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])

    return {"arm_yellow_rgb": arm_yellow, "joint_black_rgb": joint_black}

# Facility default is v2. setdefault() runs before `gripper_rig` is imported (lazily in FacilityArmManager),
# so gripper_rig reads the same version and spawns the matching USD. Override with GRIPPER_VERSION=v1.
GRIPPER_VERSION: str = os.environ.setdefault("GRIPPER_VERSION", "v2")
if GRIPPER_VERSION not in ("v1", "v2"):
    raise ValueError(f"GRIPPER_VERSION must be v1 or v2, got {GRIPPER_VERSION!r}")
GRIPPER_NAME: str = "radial_gripper" if GRIPPER_VERSION == "v1" else "radial_gripper_v2"
GRIPPER_ASSET_DIR = FANUC_DIR / "assets" / GRIPPER_NAME
GRIPPER_URDF_PATH = GRIPPER_ASSET_DIR / f"{GRIPPER_NAME}.urdf"
GRIPPER_USD_PATH = FANUC_DIR / "usd" / GRIPPER_NAME / f"{GRIPPER_NAME}.usd"
GRIPPER_SPEC_JSON = json.loads((GRIPPER_ASSET_DIR / f"{GRIPPER_NAME}.json").read_text())
HOOK_TARGETS_M: Dict[str, float] = {k: float(v) for k, v in GRIPPER_SPEC_JSON["joint_targets_m"].items()}

# Back-to-front 2x2 slot offsets (0.625 m pitch from the gripper spec JSON):
#   Slots 0, 1: South outer row (y - 0.3125) filled FIRST while North inner row is empty
#   Slots 2, 3: North inner row (y + 0.3125) filled SECOND without crossing over South outer drums
PALLET_PITCH_M: float = float(GRIPPER_SPEC_JSON["spec"]["pallet_pitch"])
SAFE_2X2_SLOT_OFFSETS_XY: Tuple[Tuple[float, float], ...] = (
    (-PALLET_PITCH_M / 2.0, -PALLET_PITCH_M / 2.0),  # Slot 0: SW (outer)
    (PALLET_PITCH_M / 2.0, -PALLET_PITCH_M / 2.0),   # Slot 1: SE (outer)
    (-PALLET_PITCH_M / 2.0, PALLET_PITCH_M / 2.0),   # Slot 2: NW (inner)
    (PALLET_PITCH_M / 2.0, PALLET_PITCH_M / 2.0),    # Slot 3: NE (inner)
)


@dataclass
class ArmPhaseSegment:
    """Single deterministic motion or gripper phase in a pick-and-place / overpack cycle."""

    name: str
    duration_sec: float
    hook_target_m: float
    times_sec: np.ndarray          # shape (N,)
    joints_deg: np.ndarray         # shape (N, 6) in ARM_JOINT_NAMES order
    is_test_lift_check: bool = False


@dataclass
class ArmTrajectoryPlan:
    arm_id: str                    # "arm_1" | "arm_2"
    task_type: str                 # "PALLETIZE_CLEAN" | "OVERPACK_ENCAPSULATE"
    source_name: str
    target_name: str
    pick_xy: Tuple[float, float]
    place_xy: Tuple[float, float]
    drum_mass_kg: float
    release_mode: str              # "open" | "release_in_overpack"
    lid_seal_on_complete: bool = False
    segments: List[ArmPhaseSegment] = field(default_factory=list)

    @property
    def total_duration_sec(self) -> float:
        return float(sum(s.duration_sec for s in self.segments))


def _q_dict_to_arr(q_deg: Dict[str, float]) -> np.ndarray:
    return np.array([float(q_deg[n]) for n in ARM_JOINT_NAMES], dtype=float)


def _q_arr_to_dict(q_arr: Sequence[float]) -> Dict[str, float]:
    return {n: float(v) for n, v in zip(ARM_JOINT_NAMES, q_arr)}


def _smoothstep_segment(
    name: str,
    q_from_deg: np.ndarray,
    q_to_deg: np.ndarray,
    duration_sec: float,
    hook_target_m: float,
    samples: int = 40,
) -> ArmPhaseSegment:
    dur = max(0.05, float(duration_sec))
    n = max(2, int(samples))
    ts = np.linspace(0.0, dur, n)
    s = ts / dur
    u = 3.0 * s * s - 2.0 * s * s * s
    qs = q_from_deg[None, :] + u[:, None] * (q_to_deg - q_from_deg)[None, :]
    return ArmPhaseSegment(name=name, duration_sec=dur, hook_target_m=hook_target_m, times_sec=ts, joints_deg=qs)


def _hold_segment(
    name: str,
    q_hold_deg: np.ndarray,
    duration_sec: float,
    hook_target_m: float,
    is_test_lift_check: bool = False,
) -> ArmPhaseSegment:
    dur = max(0.05, float(duration_sec))
    qs = np.vstack([q_hold_deg, q_hold_deg])
    return ArmPhaseSegment(
        name=name,
        duration_sec=dur,
        hook_target_m=hook_target_m,
        times_sec=np.array([0.0, dur], dtype=float),
        joints_deg=qs,
        is_test_lift_check=is_test_lift_check,
    )


def _time_param_line_segment(
    chain: Dict,
    name: str,
    path_dicts: List[Dict[str, float]],
    speed_fn: Callable[[float], float],
    hook_target_m: float,
) -> ArmPhaseSegment:
    qs = np.array([_q_dict_to_arr(q) for q in path_dicts], dtype=float)
    zs = np.array([float(K.fk(chain, q_deg=q)[:3, 3][2]) for q in path_dicts], dtype=float)
    ts = [0.0]
    for i in range(len(zs) - 1):
        dz = abs(float(zs[i + 1] - zs[i]))
        spd = max(0.01, float(speed_fn(0.5 * float(zs[i] + zs[i + 1]))))
        ts.append(ts[-1] + max(1e-3, dz / spd))
    if ts[-1] < 0.05:
        ts[-1] = 0.05
    return ArmPhaseSegment(
        name=name,
        duration_sec=float(ts[-1]),
        hook_target_m=hook_target_m,
        times_sec=np.array(ts, dtype=float),
        joints_deg=qs,
    )


class DualFanucSafetyPlanner:
    """Pure-Python kinematics, payload/moment validator, and safety trajectory planner for ARM #1 & ARM #2."""

    def __init__(self, facility_cfg: Dict, plinth_z_m: float = ARM_MOUNT_PLINTH_Z_M):
        self.cfg = facility_cfg
        self.chain = K.load_chain()
        self.spec = GRIPPER_SPEC_JSON["spec"]
        self.plinth_z_m = float(plinth_z_m)

        self.drum_h = float(self.spec["drum_height"])       # 0.884 m
        self.drum_top_tcp = float(self.spec["drum_top"])    # 0.200 m
        self.seat_drop = float(self.spec["seat_drop"])      # 0.012 m
        self.rated_drum_mass_kg = float(self.spec["rated_mass"])   # 380.0 kg
        self.design_drum_mass_kg = float(self.spec["design_mass"]) # 400.0 kg
        self.gripper_mass_kg = float(GRIPPER_SPEC_JSON["mass_kg"]["total"])
        self.gripper_com_z_m = float(GRIPPER_SPEC_JSON["com_tool0_m"][2])

        c1 = facility_cfg["cells"]["kuka_1_sorter"]
        c2 = facility_cfg["cells"]["kuka_2_overpack"]
        self.arm1_base_xyz: Tuple[float, float, float] = (
            float(c1["base_xyz"][0]),
            float(c1["base_xyz"][1]),
            self.plinth_z_m,
        )
        self.arm1_yaw_deg = float(c1.get("yaw_deg", 0.0))
        yaw = math.radians(self.arm1_yaw_deg)
        cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
        self.arm1_rotation = np.array([
            [cos_yaw, -sin_yaw, 0.0],
            [sin_yaw, cos_yaw, 0.0],
            [0.0, 0.0, 1.0],
        ])
        self.arm2_base_xyz: Tuple[float, float, float] = (
            float(c2["base_xyz"][0]),
            float(c2["base_xyz"][1]),
            self.plinth_z_m,
        )
        self.clean_pickup_xy: Tuple[float, float] = tuple(map(float, c1["pickup_xy"]))
        self.nominal_clean_pickup_xy: Tuple[float, float] = self.clean_pickup_xy
        pz = facility_cfg["pallet_zones"]
        self.load_a_xy: Tuple[float, float] = tuple(map(float, pz["load_a"]["center_xy"]))
        self.load_b_xy: Tuple[float, float] = tuple(map(float, pz["load_b"]["center_xy"]))

        hc = facility_cfg["enclosures"]["overpack_hot_cell"]
        self.bypass_handoff_xy: Tuple[float, float] = (
            float(facility_cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"][-1][0]),
            float(facility_cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"][-1][1]),
        )
        self.decon_fail_handoff_xy: Tuple[float, float] = (
            float(facility_cfg["conveyors"]["decon_fail_direct_branch"]["waypoints_xy"][-1][0]),
            float(facility_cfg["conveyors"]["decon_fail_direct_branch"]["waypoints_xy"][-1][1]),
        )
        self.overpack_load_xy: Tuple[float, float] = tuple(map(float, hc["overpack_load_xy"]))
        self.lid_station_xy: Tuple[float, float] = tuple(map(float, hc["lid_magazine_xy"]))

    def validate_drum_payload(self, drum_mass_kg: float) -> Tuple[bool, str, Dict]:
        """Verify 200L drum mass & FANUC M-900iB/700E J4/J5 wrist moment usage (`<= 85%` design limit)."""
        m = float(drum_mass_kg)
        if m <= 0.0:
            return (False, f"INVALID_DRUM_MASS({m:.1f}kg)", {})
        robot = PC.ROBOTS["m900ib700e"]
        g_body = PC.Body(GRIPPER_NAME, self.gripper_mass_kg, self.gripper_com_z_m)
        d_body = PC.overpack(
            m,
            flange_to_top=self.drum_top_tcp,
            height=self.drum_h,
            radius=float(self.spec["body_radius"]),
            com_frac=0.5,
            name="drum_200l",
        )
        rep = PC.usage(robot, [g_body, d_body])
        if m > self.design_drum_mass_kg:
            return (False, f"PAYLOAD_EXCEEDS_GRIPPER_DESIGN_MAX({m:.1f}kg>{self.design_drum_mass_kg:.0f}kg)", rep)
        if rep["worst_pct"] > 85.0:
            return (False, f"WRIST_MOMENT_OVER_LIMIT({rep['worst']}={rep['worst_pct']:.1f}%>85.0%)", rep)
        return (True, "OK", rep)

    def pallet_slot_world_xy(self, grade: str, slot_index: int) -> Tuple[float, float]:
        if slot_index < 0 or slot_index >= 4:
            raise ValueError(f"slot_index must be in 0..3, got {slot_index}")
        center = self.load_a_xy if grade.upper() == "A" else self.load_b_xy
        ox, oy = SAFE_2X2_SLOT_OFFSETS_XY[slot_index]
        return (round(center[0] + ox, 5), round(center[1] + oy, 5))

    def ordered_pallet_slots_far_to_near(self, grade: str = "A") -> List[int]:
        """Return 2x2 pallet slot indices [0..3] sorted strictly FARTHEST -> NEAREST from ARM #1 base `(14.60, 15.88)`."""
        bx, by = float(self.arm1_base_xyz[0]), float(self.arm1_base_xyz[1])
        g = grade.upper()
        dists = []
        for idx in range(4):
            sx, sy = self.pallet_slot_world_xy(g, idx)
            dists.append((math.hypot(sx - bx, sy - by), idx))
        dists.sort(key=lambda item: (-item[0], item[1]))
        return [idx for _, idx in dists]

    @staticmethod
    def tool_yaw(tool_yaw_deg: Optional[float]) -> float:
        """World yaw of the tool for a transfer. None = grid aligned (`GRID_ALIGNED_TOOL_YAW_DEG`).

        The four hooks repeat every 90 deg, so the request is folded into +-45 deg about the grid-aligned yaw
        (same grip, least J6 travel).
        """
        if tool_yaw_deg is None:
            return GRID_ALIGNED_TOOL_YAW_DEG
        return GRID_ALIGNED_TOOL_YAW_DEG + (float(tool_yaw_deg) - GRID_ALIGNED_TOOL_YAW_DEG + 45.0) % 90.0 - 45.0

    @staticmethod
    def label_outward_turn(slot_index: int, label_world_deg: float) -> Tuple[float, float]:
        """[한글] 팔레트에 놓을 때 드럼 라벨이 바깥을 보게 하는 (집을 때 공구 yaw, 이송 중 돌릴 각) (월드, 도).

        팔레트 북쪽 두 자리(2, 3)는 라벨이 북(+Y, 90 도), 남쪽 두 자리(0, 1)는 남(-Y, -90 도)을 봅니다.
        label_world_deg = 지금(픽업 지점에서) 라벨이 보는 월드 방위. 드럼을 turn 만큼 돌려 놓고, 갈고리는 90 도마다
        같으므로 집을 때 공구를 -turn 쪽으로 틀어 두면 놓을 때 공구 yaw 는 평소(격자 정렬)와 같습니다
        (이웃 드럼과의 갈고리 여유가 바뀌지 않음).
        """
        if not 0 <= int(slot_index) < len(SAFE_2X2_SLOT_OFFSETS_XY):
            raise ValueError(f"slot_index must be in 0..3, got {slot_index}")
        target = 90.0 if SAFE_2X2_SLOT_OFFSETS_XY[int(slot_index)][1] > 0.0 else -90.0
        turn = (target - float(label_world_deg) + 180.0) % 360.0 - 180.0
        return GRID_ALIGNED_TOOL_YAW_DEG - turn, turn

    @staticmethod
    def _point_to_segment_dist_xy(
        pt: Tuple[float, float],
        a: Tuple[float, float],
        b: Tuple[float, float],
    ) -> float:
        vx, vy = b[0] - a[0], b[1] - a[1]
        wx, wy = pt[0] - a[0], pt[1] - a[1]
        seg_len_sq = vx * vx + vy * vy
        if seg_len_sq <= 1e-12:
            return math.hypot(wx, wy)
        t = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len_sq))
        return math.hypot(pt[0] - (a[0] + t * vx), pt[1] - (a[1] + t * vy))

    def pallet_fill_order_metrics(self, grade: str = "A") -> List[Dict[str, object]]:
        """Revision 7 planner-derived fill order per pallet.

        Ranks 2x2 slots by:
          1) Largest actual planned J1 rotation from conveyor pickup pose to slot place pose
             (measured directly from `plan_arm1_palletize` SWING_TRANSFER* segments, accounting
             for mount yaw and J1 limits).
          2) Tie-break 1: fewest already-placed drums under the planned carry path (J1 arc + radial moves).
          3) Tie-break 2: larger straight-line distance from pickup_xy (`cells.kuka_1_sorter.pickup_xy`).
        """
        g = grade.upper()
        px, py = float(self.clean_pickup_xy[0]), float(self.clean_pickup_xy[1])
        drum_overlap_d = 2.0 * float(self.spec["body_radius"])

        slot_data: Dict[int, Dict[str, object]] = {}
        for idx in range(4):
            plan = self.plan_arm1_palletize(g, idx)
            swing_segs = [seg for seg in plan.segments if seg.name.startswith("SWING_TRANSFER")]
            j1_rot_deg = sum(
                float(np.sum(np.abs(np.diff(seg.joints_deg[:, 0]))))
                for seg in swing_segs
            )
            path_xy: List[Tuple[float, float]] = []
            for seg in swing_segs:
                for q in seg.joints_deg:
                    tx, ty, _ = self.tool_world_xyz("arm_1", q)
                    path_xy.append((tx, ty))
            sx, sy = self.pallet_slot_world_xy(g, idx)
            slot_data[idx] = {
                "slot": idx,
                "xy": (sx, sy),
                "j1_rotation_deg": j1_rot_deg,
                "pickup_distance_m": math.hypot(sx - px, sy - py),
                "path_xy": path_xy,
            }

        def count_under_path(path_xy: List[Tuple[float, float]], placed_slots: List[int]) -> int:
            count = 0
            for p_idx in placed_slots:
                ox, oy = slot_data[p_idx]["xy"]
                if len(path_xy) < 2:
                    min_d = math.hypot(ox - path_xy[0][0], oy - path_xy[0][1]) if path_xy else math.inf
                else:
                    min_d = min(
                        self._point_to_segment_dist_xy((ox, oy), a, b)
                        for a, b in zip(path_xy, path_xy[1:])
                    )
                if min_d < drum_overlap_d:
                    count += 1
            return count

        remaining = [0, 1, 2, 3]
        placed: List[int] = []
        ordered: List[Dict[str, object]] = []
        while remaining:
            scored = []
            for idx in remaining:
                d = slot_data[idx]
                under = count_under_path(d["path_xy"], placed)
                scored.append((
                    round(float(d["j1_rotation_deg"]), 4),
                    -under,
                    round(float(d["pickup_distance_m"]), 6),
                    -idx,
                    idx,
                    under,
                ))
            scored.sort(reverse=True)
            _, _, _, _, best_idx, best_under = scored[0]
            remaining.remove(best_idx)
            placed.append(best_idx)
            d = slot_data[best_idx]
            ordered.append({
                "slot": int(best_idx),
                "j1_rotation_deg": round(float(d["j1_rotation_deg"]), 4),
                "drums_under_path": int(best_under),
                "pickup_distance_m": round(float(d["pickup_distance_m"]), 4),
            })
        return ordered

    def ordered_pallet_slots_by_j1_rotation(self, grade: str = "A") -> List[int]:
        """Return 2x2 pallet slot indices [0..3] in Revision 7 planner-derived J1-rotation fill order."""
        return [int(item["slot"]) for item in self.pallet_fill_order_metrics(grade)]

    def _ik_local(self, local_xyz, local_yaw_deg, j1_hint=None):
        if j1_hint is None:
            j1_hint = math.degrees(math.atan2(local_xyz[1], local_xyz[0]))
        seed = {"J1": float(j1_hint), "J2": 30.0, "J3": -10.0, "J5": -90.0}
        return K.ik_down(self.chain, target_xyz=local_xyz, yaw_deg=local_yaw_deg, q0_deg=seed)

    def _build_transfer_plan(
        self,
        *,
        arm_id: str,
        task_type: str,
        base_xyz: Tuple[float, float, float],
        source_name: str,
        target_name: str,
        pick_xy: Tuple[float, float],
        pick_surface_z_m: float,
        pick_approach_z_world_m: float,
        place_xy: Tuple[float, float],
        place_floor_z_m: float,
        place_approach_z_world_m: float,
        drum_mass_kg: float,
        release_mode: str,
        transfer_sec: float,
        pick_j1_hint: Optional[float] = None,
        lid_seal_on_complete: bool = False,
        standby_q_deg: Optional[np.ndarray] = None,
        tool_yaw_deg: Optional[float] = None,
        place_turn_deg: float = 0.0,
        line_speed_scale: float = 1.0,
    ) -> ArmTrajectoryPlan:
        # line_speed_scale: speeds up the free vertical line moves only (not the 0.05 m/s contact zone or the test lift)
        fast = max(0.1, float(line_speed_scale))
        yaw_deg = self.tool_yaw(tool_yaw_deg)  # kept from pick to place: the load is not turned on the way,
        yaw_place_deg = yaw_deg + float(place_turn_deg)  # unless place_turn_deg asks for it (world yaw, + = counter-clockwise)
        ok, reason, _ = self.validate_drum_payload(drum_mass_kg)
        if not ok:
            raise ValueError(f"{arm_id} payload check rejected: {reason}")

        # 선회 시간 하한. 실제 시간은 move() 의 J1 · J6 · 공중 회전 상한이 회전각으로 정함 (J1_LOADED_PEAK_DEG_S)
        safe_transfer_sec = max(MIN_SWING_SEC, float(transfer_sec))
        empty_fast = lambda v: min(v * EMPTY_LINE_SPEED_SCALE, max(v, EMPTY_LINE_SPEED_MAX_MPS))  # noqa: E731

        z_close_w = float(pick_surface_z_m) + self.drum_h + self.drum_top_tcp - self.seat_drop
        z_contact_w = float(place_floor_z_m) + self.drum_h + self.drum_top_tcp
        z_place_end_w = z_contact_w - 0.005  # 5 mm unseat overshoot so hook lips unload cleanly

        arm1 = arm_id == "arm_1"
        # IK works in the robot's own frame: ARM #1 is mounted turned by arm1_yaw_deg, so world tool yaw and the
        # pick / place points are turned back by that much.
        mount_yaw = self.arm1_yaw_deg if arm1 else 0.0
        local_yaw = yaw_deg - mount_yaw
        local_yaw_place = yaw_place_deg - mount_yaw
        pick_local = np.asarray((*pick_xy, pick_approach_z_world_m)) - base_xyz
        place_local = np.asarray((*place_xy, place_approach_z_world_m)) - base_xyz
        if arm1:
            pick_local = self.arm1_rotation.T @ pick_local
            place_local = self.arm1_rotation.T @ place_local
        q_pick_app = self._ik_local(pick_local, local_yaw, pick_j1_hint)
        q_place_app = self._ik_local(place_local, local_yaw_place)

        def move(name, start, end, seconds, hook):
            # 두 팔 공통 (ARM #1 · ARM #2 같은 로봇 · 그리퍼). Smoothstep peaks at 1.5 x average speed.
            loaded = abs(hook - HOOK_TARGETS_M["grip"]) < 1e-9                     # 들고 있을 때
            seconds = max(seconds, 1.5 * abs(end[0] - start[0]) / (J1_LOADED_PEAK_DEG_S if loaded else J1_PEAK_DEG_S))
            # 손목 J6 와, 들고 있는 물체가 공중에서 도는 속도 (J1 + J6) 를 제한합니다
            seconds = max(seconds, 1.5 * abs(end[5] - start[5]) / J6_PEAK_DEG_S)
            if loaded:
                spin = abs((end[0] - start[0]) + (end[5] - start[5]))
                seconds = max(seconds, 1.5 * spin / LOAD_SPIN_PEAK_DEG_S)
            return _smoothstep_segment(name, start, end, seconds, hook)

        pick_desc = K.line_down(
            self.chain,
            xy=pick_local[:2],
            z_from=pick_approach_z_world_m - base_xyz[2],
            z_to=z_close_w - base_xyz[2],
            yaw_deg=local_yaw,
            q0_deg=q_pick_app,
            step_m=0.02,
        )
        place_desc = K.line_down(
            self.chain,
            xy=place_local[:2],
            z_from=place_approach_z_world_m - base_xyz[2],
            z_to=z_place_end_w - base_xyz[2],
            yaw_deg=local_yaw_place,
            q0_deg=q_place_app,
            step_m=0.02,
        )

        # Split pick ascent at +100 mm above grip height for mandatory ISO/crane Test-Lift check
        z_close_loc = z_close_w - base_xyz[2]
        z_test_loc = z_close_loc + 0.10
        pick_up_all = list(reversed(pick_desc))
        split_idx = 1
        for idx, qd in enumerate(pick_up_all):
            if float(K.fk(self.chain, q_deg=qd)[:3, 3][2]) >= z_test_loc - 1e-4:
                split_idx = max(1, idx)
                break
        pick_up_1 = pick_up_all[: split_idx + 1]
        pick_up_2 = pick_up_all[split_idx:]
        if len(pick_up_2) < 2:
            pick_up_2 = [pick_up_1[-1], pick_up_all[-1]]

        q_zero = standby_q_deg if standby_q_deg is not None else np.zeros(6, dtype=float)
        h_open = HOOK_TARGETS_M["open"]
        h_grip = HOOK_TARGETS_M["grip"]
        h_rel = HOOK_TARGETS_M[release_mode]

        z_contact_loc = z_contact_w - base_xyz[2]
        q_up_end = _q_dict_to_arr(pick_up_2[-1])
        q_place_start = _q_dict_to_arr(place_desc[0])

        # Obstacle-free high-clearance overhead arch: if J1 swing > 60 deg, route via an elevated mid-azimuth waypoint
        # so the suspended 200L drum stays at Z_ee >= 2.38m (drum bottom >= 1.296m) above all drums & conveyor frames!
        swing_segs: List[ArmPhaseSegment] = []
        dj1 = float(q_place_start[0] - q_up_end[0])
        transfer_start = q_up_end
        if abs(dj1) > 60.0:
            r_pick = math.hypot(*pick_local[:2])
            r_place = math.hypot(*place_local[:2])
            r_mid = max(1.45, min(1.95, 0.5 * (r_pick + r_place)))
            ang_mid_deg = float(q_up_end[0]) + 0.5 * dj1
            ang_mid_rad = math.radians(ang_mid_deg)
            z_arc_w = max(float(pick_approach_z_world_m), float(place_approach_z_world_m))
            mid_local = (
                r_mid * math.cos(ang_mid_rad),
                r_mid * math.sin(ang_mid_rad),
                z_arc_w - base_xyz[2],
            )
            q_mid = _q_dict_to_arr(self._ik_local(mid_local, 0.5 * (local_yaw + local_yaw_place), ang_mid_deg))
            # IK gives J6 within one turn: take the turn nearest the wrist angle the load is carried at
            q_mid[5] += 360.0 * round((q_up_end[5] - q_mid[5]) / 360.0)
            swing_segs.append(move("SWING_TRANSFER_ARC_1", q_up_end, q_mid, safe_transfer_sec * 0.5, h_grip))
            transfer_start = q_mid

        if task_type in ("OVERPACK_ENCAPSULATE", "PLACE_LID"):
            # IK may return J6 ~= +180 at set-down while the carrying wrist approaches from -110.
            # Select one equivalent turn for the entire approach, descent and release, within wrist travel.
            wrist_index = ARM_JOINT_NAMES.index("J6")
            wrist = self.chain["joints"][wrist_index]
            angles = [q["J6"] for q in place_desc]
            first_turn = math.ceil((wrist["lower_deg"] - min(angles)) / 360.0)
            last_turn = math.floor((wrist["upper_deg"] - max(angles)) / 360.0)
            turn = min(
                range(first_turn, last_turn + 1),
                key=lambda n: abs(angles[0] + 360.0 * n - transfer_start[wrist_index]),
            )
            if turn:
                place_desc = [{**q, "J6": q["J6"] + 360.0 * turn} for q in place_desc]
                q_place_start = _q_dict_to_arr(place_desc[0])

        if task_type == "PALLET_REFILL":
            # 빈 팔레트와 v2 갈고리는 90 도마다 같은 모양이므로, 내려놓을 때 J6 를 90 도 단위로 골라
            # 들어 올린 손목 각도에서 가장 적게 돌도록 합니다 (팔레트를 들고 크게 회전하지 않게).
            wrist_index = ARM_JOINT_NAMES.index("J6")
            wrist = self.chain["joints"][wrist_index]
            angles = [q["J6"] for q in place_desc]
            first = math.ceil((wrist["lower_deg"] - min(angles)) / 90.0)
            last = math.floor((wrist["upper_deg"] - max(angles)) / 90.0)
            turn = min(range(first, last + 1), key=lambda n: abs(angles[0] + 90.0 * n - q_up_end[wrist_index]))
            if turn:
                place_desc = [{**q, "J6": q["J6"] + 90.0 * turn} for q in place_desc]
                q_place_start = _q_dict_to_arr(place_desc[0])
            if swing_segs:                                      # 중간점 손목도 두 끝의 가운데로 (한 방향으로 조금만)
                q_mid = np.array(swing_segs[0].joints_deg[-1], dtype=float)
                q_mid[wrist_index] = 0.5 * (q_up_end[wrist_index] + q_place_start[wrist_index])
                swing_segs[0] = move("SWING_TRANSFER_ARC_1", q_up_end, q_mid, safe_transfer_sec * 0.5, h_grip)
                transfer_start = q_mid

        place_retreat = None
        if task_type == "PALLETIZE_CLEAN":
            # [한글] 드럼을 돌려 놓을 때 (라벨 정렬): 같은 자세가 되는 J6 (360 도 단위) 중 손목이 가장 적게 도는 것을 고르고,
            # 드럼이 공중에서 도는 양(J1 + J6)을 두 호에 반씩 나눠 한 구간에 몰리지 않게 합니다 (LOAD_SPIN_PEAK_DEG_S).
            wrist_index = ARM_JOINT_NAMES.index("J6")
            wrist = self.chain["joints"][wrist_index]
            angles = [q["J6"] for q in place_desc]
            first = math.ceil((wrist["lower_deg"] - min(angles)) / 360.0)
            last = math.floor((wrist["upper_deg"] - max(angles)) / 360.0)
            if first <= last:
                turn = min(range(first, last + 1), key=lambda n: abs(angles[0] + 360.0 * n - q_up_end[wrist_index]))
                if turn:
                    place_desc = [{**q, "J6": q["J6"] + 360.0 * turn} for q in place_desc]
                    q_place_start = _q_dict_to_arr(place_desc[0])

        if task_type in ("PALLETIZE_CLEAN", "PLACE_LID"):
            # [한글] 든 물체의 회전 (ARM #1 라벨 정렬, ARM #2 덮개 볼트 방위) 을 들고 올라가기 · 놓으러 내려가기에도 나눠 싣습니다
            # (선회만으로 돌리면 선회가 길어짐). 공구가 아래를 볼 때 J6 는 수직축이라 J6 만 바꿔도 공구 끝 위치는 그대로입니다.
            # 각 구간에서 회전 속도는 LOAD_SPIN_PEAK_DEG_S 의 80 % 이하, 내려가기는 접촉 0.30 m 위에서 회전을 끝냅니다
            # (놓기 직전에는 돌지 않음). 오버팩 넣기는 드럼을 돌리지 않으므로 (공구 방위 그대로) 해당 없음.
            wrist_index = ARM_JOINT_NAMES.index("J6")
            spin_total = (q_place_start[0] - q_up_end[0]) + (q_place_start[wrist_index] - q_up_end[wrist_index])
            if abs(spin_total) > 1.0:
                sgn = 1.0 if spin_total > 0 else -1.0
                rate = 0.8 * LOAD_SPIN_PEAK_DEG_S
                t_up = _time_param_line_segment(self.chain, "_", pick_up_2, lambda _z: 0.16 * fast, h_grip).duration_sec
                k = 1
                while k < len(place_desc) and \
                        float(K.fk(self.chain, q_deg=place_desc[k])[:3, 3][2]) > z_contact_loc + 0.30:
                    k += 1
                t_dn = (_time_param_line_segment(self.chain, "_", place_desc[:k], lambda _z: 0.18 * fast, h_grip).duration_sec
                        if k >= 2 else 0.0)
                up_part = min(rate * t_up, 0.4 * abs(spin_total))
                dn_part = min(rate * t_dn, 0.4 * abs(spin_total))
                n = len(pick_up_2)
                pick_up_2 = [{**q, "J6": q["J6"] + sgn * up_part * i / max(1, n - 1)} for i, q in enumerate(pick_up_2)]
                if k >= 2:
                    place_retreat = place_desc                  # 놓은 뒤 올라가기는 회전 없이 (빈 공구)
                    place_desc = [({**q, "J6": q["J6"] - sgn * dn_part * (1.0 - i / (k - 1))} if i < k else q)
                                  for i, q in enumerate(place_desc)]
                q_up_end = _q_dict_to_arr(pick_up_2[-1])
                q_place_start = _q_dict_to_arr(place_desc[0])
            if swing_segs:
                q_mid = np.array(swing_segs[0].joints_deg[-1], dtype=float)
                spin = (q_place_start[0] - q_up_end[0]) + (q_place_start[wrist_index] - q_up_end[wrist_index])
                q_mid[wrist_index] = q_up_end[wrist_index] + 0.5 * spin - (q_mid[0] - q_up_end[0])
                swing_segs[0] = move("SWING_TRANSFER_ARC_1", q_up_end, q_mid, safe_transfer_sec * 0.5, h_grip)
                transfer_start = q_mid

        if swing_segs:
            swing_segs.append(move("SWING_TRANSFER_ARC_2", transfer_start, q_place_start, safe_transfer_sec * 0.5, h_grip))
        else:
            swing_segs.append(move("SWING_TRANSFER", q_up_end, q_place_start, safe_transfer_sec, h_grip))

        segs: List[ArmPhaseSegment] = [
            move("APPROACH_PICK", q_zero, _q_dict_to_arr(pick_desc[0]), 2.4, h_open),
            _time_param_line_segment(
                self.chain,
                "DESCEND_PICK",
                pick_desc,
                lambda z: 0.05 if z < (z_close_loc + 0.05) else empty_fast(0.14 * fast),
                h_open,
            ),
            _hold_segment("CLOSE_HOOKS", _q_dict_to_arr(pick_desc[-1]), 1.6, h_grip),
            _time_param_line_segment(self.chain, "TEST_LIFT_ASCENT", pick_up_1, lambda _z: 0.08, h_grip),
            _hold_segment("TEST_LIFT_VERIFY", _q_dict_to_arr(pick_up_1[-1]), 0.45, h_grip, is_test_lift_check=True),
            _time_param_line_segment(self.chain, "ASCEND_PICK_CLEAR", pick_up_2, lambda _z: 0.16 * fast, h_grip),
            *swing_segs,
            _time_param_line_segment(
                self.chain,
                "DESCEND_PLACE_ZERO_DROP",
                place_desc,
                lambda z: 0.05 if z < (z_contact_loc + 0.05) else 0.18 * fast,
                h_grip,
            ),
            _hold_segment("RELEASE_HOOKS", _q_dict_to_arr(place_desc[-1]), 1.4, h_rel),
            _time_param_line_segment(
                self.chain,
                "RETREAT_VERTICAL",
                list(reversed(place_retreat if place_retreat is not None else place_desc)),
                lambda _z: empty_fast(0.16 * fast),
                h_rel,
            ),
            move("RETURN_STANDBY", _q_dict_to_arr((place_retreat if place_retreat is not None else place_desc)[0]), q_zero, 2.4, h_open),
        ]

        return ArmTrajectoryPlan(
            arm_id=arm_id,
            task_type=task_type,
            source_name=source_name,
            target_name=target_name,
            pick_xy=pick_xy,
            place_xy=place_xy,
            drum_mass_kg=float(drum_mass_kg),
            release_mode=release_mode,
            lid_seal_on_complete=lid_seal_on_complete,
            segments=segs,
        )

    def tool_world_xyz(
        self, arm_key: str, q_deg: Sequence[float],
    ) -> Tuple[float, float, float]:
        """Return the world tool position for joints in ARM_JOINT_NAMES order."""
        local_xyz = K.fk(self.chain, q_deg=_q_arr_to_dict(q_deg))[:3, 3]
        if arm_key == "arm_1":
            x, y, z = self.arm1_rotation @ local_xyz + self.arm1_base_xyz
        else:
            x, y, z = local_xyz + self.arm2_base_xyz
        return float(x), float(y), float(z)

    def arm1_standby_joints(self) -> np.ndarray:
        """Park on the arm side of the pickup pocket, clear of the incoming drum."""
        x, y = self.nominal_clean_pickup_xy
        standby = (x + 0.75, y - 0.20, HIGH_CLEARANCE_EE_Z_WORLD_M)
        local = self.arm1_rotation.T @ (np.asarray(standby) - self.arm1_base_xyz)
        return _q_dict_to_arr(self._ik_local(local, GRID_ALIGNED_TOOL_YAW_DEG - self.arm1_yaw_deg))

    def plan_arm1_palletize(
        self,
        grade: str = "A",
        slot_index: int = 3,
        *,
        drum_mass_kg: float = 240.0,
        pallet_surface_z_m: float = 0.31,
        pickup_surface_z_m: float = 0.65,
        transfer_sec: float = 4.0,
        tool_yaw_deg: Optional[float] = None,
        place_turn_deg: float = 0.0,
    ) -> ArmTrajectoryPlan:
        """Plan `ARM #1` Clean 2x2 palletizing from `CleanPickup` onto `Load A` or `Load B`.

        `tool_yaw_deg` / `place_turn_deg` turn the drum on the way (see `label_outward_turn`).
        """
        g = grade.upper()
        if g not in ("A", "B"):
            raise ValueError(f"ARM #1 clean palletizer accepts grade 'A' or 'B', got {grade!r}")
        place_xy = self.pallet_slot_world_xy(g, slot_index)
        return self._build_transfer_plan(
            arm_id="arm_1",
            task_type="PALLETIZE_CLEAN",
            base_xyz=self.arm1_base_xyz,
            source_name="CleanPickup",
            target_name=f"Load{g}_Slot{slot_index}",
            pick_xy=self.clean_pickup_xy,
            pick_surface_z_m=pickup_surface_z_m,
            pick_approach_z_world_m=HIGH_CLEARANCE_EE_Z_WORLD_M,
            place_xy=place_xy,
            place_floor_z_m=pallet_surface_z_m,
            tool_yaw_deg=tool_yaw_deg,
            place_turn_deg=place_turn_deg,
            place_approach_z_world_m=HIGH_CLEARANCE_EE_Z_WORLD_M,
            drum_mass_kg=drum_mass_kg,
            release_mode="open",
            transfer_sec=transfer_sec,
            lid_seal_on_complete=False,
            standby_q_deg=self.arm1_standby_joints(),
        )

    def plan_arm1_pallet_refill(
        self,
        grade: str,
        stack_xy: Tuple[float, float],
        *,
        stack_top_z_m: float,
        dock_floor_z_m: float = 0.0,
        pallet_height_m: float = 0.31,
        pallet_top_tcp_m: float = 0.260,
        pallet_mass_kg: float = 55.0,
        transfer_sec: float = 5.0,
        line_speed_scale: float = 1.0,
    ) -> ArmTrajectoryPlan:
        """Plan `ARM #1` moving the top empty pallet of `arm1_pallet_stack` onto an emptied `Load A` / `Load B` dock.

        Revision 7 refill (facility/pallet_layout.py): the tool holds the pallet with its top `pallet_top_tcp_m` below the
        TCP, picked at `stack_top_z_m + pallet_top_tcp_m` and seated at `dock_floor_z_m + pallet_height_m + pallet_top_tcp_m`.
        The drum transfer is reused (test lift, high-clearance arch, J1 speed cap) by expressing both heights as the
        equivalent drum surface heights.
        """
        g = grade.upper()
        if g not in ("A", "B"):
            raise ValueError(f"ARM #1 pallet refill accepts grade 'A' or 'B', got {grade!r}")
        tcp = float(pallet_top_tcp_m)
        drum_offset = self.drum_h + self.drum_top_tcp            # surface -> TCP in the drum transfer
        return self._build_transfer_plan(
            arm_id="arm_1",
            task_type="PALLET_REFILL",
            base_xyz=self.arm1_base_xyz,
            source_name="Arm1PalletStack",
            target_name=f"Load{g}_Pallet",
            pick_xy=(float(stack_xy[0]), float(stack_xy[1])),
            pick_surface_z_m=float(stack_top_z_m) + tcp - drum_offset + self.seat_drop,
            pick_approach_z_world_m=max(HIGH_CLEARANCE_EE_Z_WORLD_M, float(stack_top_z_m) + tcp + 0.30),
            place_xy=self.load_b_xy if g == "B" else self.load_a_xy,
            place_floor_z_m=float(dock_floor_z_m) + float(pallet_height_m) + tcp - drum_offset,
            place_approach_z_world_m=HIGH_CLEARANCE_EE_Z_WORLD_M,
            drum_mass_kg=float(pallet_mass_kg),
            release_mode="open",
            transfer_sec=transfer_sec,
            lid_seal_on_complete=False,
            standby_q_deg=self.arm1_standby_joints(),
            tool_yaw_deg=45.0,
            line_speed_scale=line_speed_scale,
        )

    def plan_arm2_overpack(
        self,
        source: str = "BYPASS",
        *,
        drum_mass_kg: float = 260.0,
        overpack_roller_z_m: float = 0.25,
        overpack_pallet_height_m: float = 0.15,
        overpack_floor_thickness_m: float = 0.010,
        pickup_surface_z_m: float = 0.65,
        transfer_sec: float = 4.5,
        lid_seal_on_complete: bool = False,
        tool_yaw_deg: Optional[float] = None,
    ) -> ArmTrajectoryPlan:
        """Plan `ARM #2` Hot Cell encapsulation of a high-dose/failed 200L drum into a 320L Overpack on a 1x1 pallet.

        By default `lid_seal_on_complete=False`: after lowering & releasing the 200L drum inside the 320L Overpack,
        `ARM #2` retracts completely to its West safe home pose so `ARM #3` (`Kawasaki RS080N`) can pick up, seat,
        and fasten the 320L lid!

        `tool_yaw_deg` (world, deg) turns the 4-hook tool about the vertical for this transfer, e.g. to put the
        hooks clear of a dented sector of the drum (`None` = grid aligned, see `tool_yaw`).
        """
        src = source.upper()
        if src == "BYPASS":
            pick_xy = self.bypass_handoff_xy
        elif src in ("DECON_FAIL", "FAIL"):
            pick_xy = self.decon_fail_handoff_xy
        else:
            raise ValueError(f"ARM #2 source must be 'BYPASS' or 'DECON_FAIL', got {source!r}")

        return self._build_transfer_plan(
            arm_id="arm_2",
            task_type="OVERPACK_ENCAPSULATE",
            base_xyz=self.arm2_base_xyz,
            source_name=src,
            target_name="HotCell_Overpack320L",
            pick_xy=pick_xy,
            pick_surface_z_m=pickup_surface_z_m,
            pick_approach_z_world_m=HIGH_CLEARANCE_EE_Z_WORLD_M,
            place_xy=self.overpack_load_xy,
            place_floor_z_m=float(overpack_roller_z_m) + float(overpack_pallet_height_m) + float(overpack_floor_thickness_m),
            place_approach_z_world_m=2.52,  # Clears Z=1.348m 320L Overpack rim (0.25m roller + 0.15m 1x1 pallet + 0.948m) by +88 mm!
            drum_mass_kg=drum_mass_kg,
            release_mode="release_in_overpack",  # CRITICAL: partial stroke (v2 15.9 mm / v1 14.0 mm) keeps inner-wall clearance!
            transfer_sec=transfer_sec,
            lid_seal_on_complete=bool(lid_seal_on_complete),
            tool_yaw_deg=tool_yaw_deg,
            # Fold ARM #2 cleanly WEST (-160 deg) away from OverpackLoad so ARM #3 Kawasaki has 100% clear Hot Cell!
            standby_q_deg=np.array([-160.0, -15.0, 15.0, 0.0, -30.0, 0.0], dtype=float),
        )

    def plan_arm2_lid_place(
        self,
        *,
        stand_collar_top_z_m: float,
        seated_collar_top_z_m: float,
        lid_mass_kg: float = 6.0,
        transfer_sec: float = 4.0,
        tool_yaw_deg: Optional[float] = None,
        place_turn_deg: float = 0.0,
    ) -> ArmTrajectoryPlan:
        """Plan `ARM #2` 320L lid placement: lid stand (J1=+90 deg) -> seat lid on the filled overpack (J1=0 deg).

        The team lid carries a remote-handling grapple collar whose flange (`r = 0.3075 m`) mirrors the 200L drum
        top chime, so the *same* 4-hook radial gripper grips it (hooks close to `r = 0.2975 m` under the flange) -
        no tool change. Collar heights are passed as world Z; the generic drum transfer planner is reused by
        expressing them as a virtual object of height `drum_h` whose top is the collar top.
        """
        if lid_mass_kg <= 0.0 or lid_mass_kg > 40.0:
            raise ValueError(f"ARM #2 lid mass out of range: {lid_mass_kg}")
        return self._build_transfer_plan(
            arm_id="arm_2",
            task_type="PLACE_LID",
            base_xyz=self.arm2_base_xyz,
            source_name="LidStand320L",
            target_name="HotCell_Overpack320L_Lid",
            pick_xy=self.lid_station_xy,
            pick_surface_z_m=float(stand_collar_top_z_m) - self.drum_h,
            pick_approach_z_world_m=HIGH_CLEARANCE_EE_Z_WORLD_M,
            place_xy=self.overpack_load_xy,
            place_floor_z_m=float(seated_collar_top_z_m) - self.drum_h,
            place_approach_z_world_m=2.52,
            drum_mass_kg=float(lid_mass_kg),
            release_mode="open",
            transfer_sec=transfer_sec,
            tool_yaw_deg=tool_yaw_deg,
            place_turn_deg=place_turn_deg,
            standby_q_deg=np.array([-160.0, -15.0, 15.0, 0.0, -30.0, 0.0], dtype=float),
        )


class ArmTaskExecutor:
    """Deterministic step-by-step trajectory executor with ISO 10218-2, Hot Cell & E-Stop safety pauses."""

    def __init__(self, arm_id: str):
        self.arm_id = arm_id
        self.active_plan: Optional[ArmTrajectoryPlan] = None
        self.seg_idx: int = 0
        self.seg_elapsed: float = 0.0
        self.current_q_deg: np.ndarray = np.zeros(6, dtype=float)
        self.current_hook_m: float = HOOK_TARGETS_M["open"]
        self.paused_reason: str = ""
        self.aborted_reason: str = ""
        self.completed_count: int = 0
        self.completed_by_task: Dict[str, int] = {}
        self.last_completed_task_type: str = ""
        self.overpack_lid_sealed: bool = False
        self.test_lift_checked_for_plan: bool = False
        self.speed_scale: float = 1.0       # 궤적 시간 배율 (제어 정지 · 재기동 때 0 과 1 사이를 오감)

    @property
    def is_busy(self) -> bool:
        return self.active_plan is not None

    @property
    def current_phase(self) -> str:
        if self.aborted_reason:
            return f"ABORTED:{self.aborted_reason}"
        if self.active_plan is None:
            return "IDLE"
        if self.paused_reason:
            return f"PAUSED:{self.paused_reason}"
        return self.active_plan.segments[self.seg_idx].name

    def start_plan(self, plan: ArmTrajectoryPlan) -> None:
        self.active_plan = plan
        self.seg_idx = 0
        self.seg_elapsed = 0.0
        self.paused_reason = ""
        self.aborted_reason = ""
        self.test_lift_checked_for_plan = False
        if plan.lid_seal_on_complete:
            self.overpack_lid_sealed = False

    def verify_test_lift(self, drum_tilt_deg: float, height_error_m: float) -> bool:
        """Verify 100 mm test lift before swinging a 380 kg drum; abort safely if hook snagged on band lug."""
        if drum_tilt_deg > 1.5 or abs(height_error_m) > 0.012:
            self.aborted_reason = f"LUG_SNAG_OR_TILT(tilt={drum_tilt_deg:.2f}deg,dz={height_error_m*1000:.1f}mm)"
            self.active_plan = None
            return False
        return True

    def step(
        self,
        dt: float,
        *,
        estop_active: bool = False,
        forklift_in_dock_roi: bool = False,
        pallet_seated_ok: bool = True,
        hotcell_containment_breach: bool = False,
        arm3_in_shared_zone: bool = False,
        live_test_lift_feedback: Optional[Tuple[float, float]] = None,
    ) -> Tuple[np.ndarray, float, bool]:
        """Advance trajectory by `dt` seconds. Returns `(q6_deg, hook_target_m, is_moving)`."""
        if estop_active:
            self.paused_reason = "GLOBAL_ESTOP_SELF_LOCK_HOLD"
            self.speed_scale = 0.0                                    # 풀리면 제어 정지처럼 천천히 다시 올림
            return (self.current_q_deg.copy(), self.current_hook_m, False)

        if self.active_plan is None:
            self.paused_reason = ""
            self.speed_scale = 1.0
            return (self.current_q_deg.copy(), self.current_hook_m, False)

        # 보호정지 (라이트 커튼 · 지게차 인터록): 제어 정지 (Stop Category 2). 궤적을 따라 감속해 멈추고, 풀리면 다시 가속
        ramp = max(0.0, float(dt)) / max(1e-6, PROTECTIVE_STOP_RAMP_SEC)
        if forklift_in_dock_roi:
            self.speed_scale = max(0.0, self.speed_scale - ramp)
            if self.speed_scale <= 0.0:
                self.paused_reason = "ISO10218_FORKLIFT_DOCK_INTERLOCK"
                return (self.current_q_deg.copy(), self.current_hook_m, False)
        else:
            self.speed_scale = min(1.0, self.speed_scale + ramp)

        if arm3_in_shared_zone and self.arm_id == "arm_2":
            self.paused_reason = "ISO10218_ARM3_HOTCELL_ZONE_INTERLOCK"
            return (self.current_q_deg.copy(), self.current_hook_m, False)

        if not pallet_seated_ok and self.active_plan.task_type == "PALLETIZE_CLEAN":
            self.paused_reason = "PALLET_SEATING_SENSOR_MISSING_INTERLOCK"
            return (self.current_q_deg.copy(), self.current_hook_m, False)

        if hotcell_containment_breach:
            self.paused_reason = "HOTCELL_NEGATIVE_PRESSURE_INTERLOCK"
            return (self.current_q_deg.copy(), self.current_hook_m, False)

        self.paused_reason = ""
        seg = self.active_plan.segments[self.seg_idx]
        self.current_hook_m = seg.hook_target_m

        if seg.is_test_lift_check and not self.test_lift_checked_for_plan and live_test_lift_feedback is not None:
            self.test_lift_checked_for_plan = True
            if not self.verify_test_lift(live_test_lift_feedback[0], live_test_lift_feedback[1]):
                return (self.current_q_deg.copy(), self.current_hook_m, False)

        import os
        try:
            _arm_env_scale = max(0.25, min(float(os.environ.get("ARM_SPEED_SCALE", "2.5")), 4.0))
        except ValueError:
            _arm_env_scale = 2.5
        self.seg_elapsed += max(0.0, float(dt)) * self.speed_scale * _arm_env_scale
        while self.active_plan is not None and self.seg_elapsed >= seg.duration_sec:
            overflow = self.seg_elapsed - seg.duration_sec
            self.current_q_deg = seg.joints_deg[-1].copy()
            self.seg_idx += 1
            if self.seg_idx >= len(self.active_plan.segments):
                if self.active_plan.lid_seal_on_complete:
                    self.overpack_lid_sealed = True
                tt = self.active_plan.task_type
                if tt != "RECOVER_ARM1_CONTACT":
                    self.completed_count += 1
                    self.completed_by_task[tt] = self.completed_by_task.get(tt, 0) + 1
                    self.last_completed_task_type = tt
                self.active_plan = None
                return (self.current_q_deg.copy(), self.current_hook_m, False)
            seg = self.active_plan.segments[self.seg_idx]
            self.current_hook_m = seg.hook_target_m
            self.seg_elapsed = overflow

        ts = seg.times_sec
        qs = seg.joints_deg
        t = min(max(0.0, self.seg_elapsed), float(ts[-1]))
        i = min(max(int(np.searchsorted(ts, t, side="right")) - 1, 0), len(ts) - 2)
        span = float(ts[i + 1] - ts[i])
        f = (t - float(ts[i])) / span if span > 1e-9 else 1.0
        self.current_q_deg = qs[i] + (qs[i + 1] - qs[i]) * f
        is_moving = len(qs) > 2 or not np.allclose(qs[0], qs[-1])
        return (self.current_q_deg.copy(), self.current_hook_m, is_moving)

    def get_status_dict(self) -> Dict:
        return {
            "arm_id": self.arm_id,
            "phase": self.current_phase,
            "busy": self.is_busy,
            "task_type": self.active_plan.task_type if self.active_plan else "NONE",
            "target": self.active_plan.target_name if self.active_plan else "",
            "hook_target_mm": round(self.current_hook_m * 1000.0, 2),
            "joints_deg": {n: round(float(v), 2) for n, v in zip(ARM_JOINT_NAMES, self.current_q_deg)},
            "paused_reason": self.paused_reason,
            "aborted_reason": self.aborted_reason,
            "completed_count": self.completed_count,
            "completed_by_task": dict(self.completed_by_task),
            "overpack_lid_sealed": self.overpack_lid_sealed,
        }


def spawn_team_band_drum(
    stage,
    prim_path: str,
    xyz: Tuple[float, float, float],
    *,
    mass_kg: float = 240.0,
    label: str = "intermediate",
    dented: bool = False,
    dent_seed: int = 7,
    serial: Optional[str] = None,
    yaw_deg: float = 0.0,
    kinematic: bool = False,
) -> Optional[str]:
    """Spawn `isaacsim/scene/assets/drum_overpack_band/assets_drums_packs.usd` before `world.reset()`.

    Supports v3 Code128 10-digit serial barcode labeling (`drum_dent.apply_label`) + runtime denting (`dent_drum`).
    Returns the RigidBody prim path (or None if the USD file is missing).
    """
    usd_file = DRUM_BAND_DIR / "assets_drums_packs.usd"
    if not usd_file.is_file():
        return None

    from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
    from isaacsim.core.utils.stage import add_reference_to_stage

    add_reference_to_stage(str(usd_file), prim_path)
    prim = stage.GetPrimAtPath(prim_path)
    t_attr = prim.GetAttribute("xformOp:translate")
    o_attr = prim.GetAttribute("xformOp:orient")
    half_rad = math.radians(float(yaw_deg)) * 0.5
    if t_attr and t_attr.IsValid() and o_attr and o_attr.IsValid():
        t_attr.Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
        o_attr.Set(Gf.Quatd(math.cos(half_rad), 0.0, 0.0, math.sin(half_rad)))
    else:
        api = UsdGeom.XformCommonAPI(prim)
        if not api.SetTranslate(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2]))):
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(
                Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2]))
            )
            if abs(float(yaw_deg)) > 1e-4:
                xf.AddRotateZOp().Set(float(yaw_deg))
        elif abs(float(yaw_deg)) > 1e-4:
            api.SetRotate(Gf.Vec3f(0.0, 0.0, float(yaw_deg)), UsdGeom.XformCommonAPI.RotationOrderXYZ)

    if str(DRUM_BAND_DIR) not in sys.path:
        sys.path.insert(0, str(DRUM_BAND_DIR))

    applied_serial = False
    if serial:
        try:
            import drum_dent

            drum_dent.apply_label(stage, prim_path, label, str(serial))
            applied_serial = True
        except Exception as exc:
            print(f"[facility_arm_controller] apply_label warning ({prim_path}): {exc}")

    if not applied_serial:
        try:
            vsets = prim.GetVariantSets()
            if vsets.HasVariantSet("label"):
                vsets.GetVariantSet("label").SetVariantSelection(label)
        except Exception:
            pass

    if dented:
        try:
            import drum_dent

            drum_dent.dent_drum(stage, prim_path, seed=int(dent_seed))
        except Exception as exc:
            print(f"[facility_arm_controller] dent_drum warning ({prim_path}): {exc}")

    rb_paths: List[str] = []
    for p in Usd.PrimRange(prim):
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass_kg))
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(p)
            prb.CreateSolverPositionIterationCountAttr(24)
            prb.CreateSolverVelocityIterationCountAttr(8)
            prb.CreateMaxDepenetrationVelocityAttr(0.5)
            prb.CreateSleepThresholdAttr(0.004)
            prb.CreateStabilizationThresholdAttr(0.002)
            if kinematic:
                UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(True)
            rb_paths.append(p.GetPath().pathString)
    return rb_paths[0] if rb_paths else prim_path


def spawn_overpack_on_1x1_pallet_unit(
    stage,
    unit_prim_path: str,
    xyz: Tuple[float, float, float],
    *,
    pallet_size_xy_m: float = 1.14,
    pallet_height_m: float = 0.15,
    lid_variant: str = "none",
    prepare_kinematic_fn=None,
):
    """Spawn a unified `[1x1 Slatted Pallet + 1 Empty 320L Overpack]` assembly for South Tunnel auto-supply.

    Returns `(unit_translate_op, overpack_prim_path)` so the entire pallet+overpack assembly glides
    kinematically along `SouthOverpack_In` rollers as one unit!
    """
    from pxr import Gf, UsdGeom, UsdPhysics
    from isaacsim.core.utils.stage import add_reference_to_stage

    unit_xf = UsdGeom.Xform.Define(stage, unit_prim_path)
    unit_xf.ClearXformOpOrder()
    t_op = unit_xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    t_op.Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))

    # [한글] 지게차 Load A/B 팔레트와 같은 모양. 충돌체는 만들되 꺼 둔다:
    #        출고 도크에 서 있는 동안만 sim_runner 가 켠다 (롤러로 흘러가거나 지게차가 나를 때는 꺼짐).
    from forklift_b.forklift_rig import build_4way_dynamic_pallet_usd

    pallet_path = f"{unit_prim_path}/Pallet1x1"
    build_4way_dynamic_pallet_usd(
        stage, pallet_path, (0.0, 0.0), size_xy_m=float(pallet_size_xy_m),
        block_h_m=float(pallet_height_m) - 0.03 - 0.026, deck_h_m=0.026,
        lip_rgb=(0.86, 0.60, 0.10), rim_h_m=0.06, rigid=False,
    )
    for prim in stage.GetPrimAtPath(pallet_path).GetChildren():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(False)

    op_prim_path = f"{unit_prim_path}/Overpack320L"
    op_usd = DRUM_BAND_DIR / "overpack_320L.usd"
    if op_usd.is_file():
        add_reference_to_stage(str(op_usd), op_prim_path)
        op_prim = stage.GetPrimAtPath(op_prim_path)
        op_t_attr = op_prim.GetAttribute("xformOp:translate")
        op_o_attr = op_prim.GetAttribute("xformOp:orient")
        if op_t_attr and op_t_attr.IsValid():
            op_t_attr.Set(Gf.Vec3d(0.0, 0.0, float(pallet_height_m)))
            if op_o_attr and op_o_attr.IsValid():
                op_o_attr.Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        else:
            api = UsdGeom.XformCommonAPI(op_prim)
            if not api.SetTranslate(Gf.Vec3d(0.0, 0.0, float(pallet_height_m))):
                xf = UsdGeom.Xformable(op_prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(0.0, 0.0, float(pallet_height_m)))
        try:
            vsets = op_prim.GetVariantSets()
            if vsets.HasVariantSet("lid"):
                vsets.GetVariantSet("lid").SetVariantSelection(str(lid_variant))
        except Exception:
            pass
        # The captive clamp arrives open with the empty overpack and travels with its body.
        add_vband_closure_hardware(stage, op_prim_path)
        if prepare_kinematic_fn is not None:
            prepare_kinematic_fn(stage, op_prim_path)

    return t_op, op_prim_path


def _apply_arm1_mount_yaw(stage, robot_path, gripper_path, base_xyz, yaw_deg):
    """Rotate the built assembly about its base, including world-side joint frames."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    if yaw_deg == 0.0:
        return
    rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw_deg)
    pivot = Gf.Vec3d(*base_xyz)
    transform = Gf.Matrix4d(1.0).SetRotate(rotation)
    transform.SetTranslateOnly(pivot - rotation.TransformDir(pivot))

    for path in (robot_path, gripper_path):
        prim = stage.GetPrimAtPath(path)
        xform = UsdGeom.Xformable(prim)
        ops = xform.GetOrderedXformOps()
        mount = xform.AddTransformOp(opSuffix="arm1MountYaw")
        mount.Set(transform)
        xform.SetXformOpOrder([mount, *ops], xform.GetResetXformStack())
        for child in Usd.PrimRange(prim):
            if not child.IsA(UsdPhysics.Joint):
                continue
            joint = UsdPhysics.Joint(child)
            for body, pos, rot in (
                (joint.GetBody0Rel(), joint.GetLocalPos0Attr(), joint.GetLocalRot0Attr()),
                (joint.GetBody1Rel(), joint.GetLocalPos1Attr(), joint.GetLocalRot1Attr()),
            ):
                if body.GetTargets():
                    continue
                pos.Set(Gf.Vec3f(transform.Transform(Gf.Vec3d(pos.Get()))))
                orientation = Gf.Matrix4d(1.0).SetRotate(Gf.Quatd(rot.Get()))
                orientation = orientation * transform
                rot.Set(Gf.Quatf(orientation.ExtractRotationQuat()))


I1_PLACE_XY_TOL_M = 0.015
I1_PLACE_TILT_MAX_DEG = 2.0


def _inv_rotate_vec_wxyz(quat_wxyz: Tuple[float, float, float, float], vec: np.ndarray) -> np.ndarray:
    """Rotate `vec` by the inverse of unit quaternion `(w, x, y, z)` without requiring `pxr`."""
    w, x, y, z = quat_wxyz
    q = np.array([-x, -y, -z], dtype=float)
    v = np.asarray(vec, dtype=float)
    return v + 2.0 * np.cross(q, np.cross(q, v) + w * v)


@dataclass
class Arm1ContactPick:
    """Measured state for one integrated ARM #1 drum."""

    path: str
    pickup_z: float
    place_xyz: Tuple[float, float, float]
    min_lift: float
    place_tolerance: float
    remaining_engagement_m: float
    place_tilt_max_deg: float = I1_PLACE_TILT_MAX_DEG
    lifted: bool = False
    seated: bool = False
    xyz: Optional[Tuple[float, float, float]] = None
    last_xy_error_m: Optional[float] = None
    last_tilt_deg: Optional[float] = None
    seated_xy_error_m: Optional[float] = None
    seated_tilt_deg: Optional[float] = None
    carry_reference: Optional[np.ndarray] = None
    commanded_phase: Optional[str] = None
    commanded_ending: bool = False
    touchdown: bool = False
    release_z: Optional[float] = None
    descent_time: float = 0.0
    descent_samples: deque = field(default_factory=deque)
    recovery: Optional[ArmTrajectoryPlan] = None

    def check(
        self, phase, ending, dt, *, xyz, tilt, top_error, relative_top, grip_error, open_error,
    ) -> Optional[str]:
        """Apply the G11 lift/seating, I1 placement, and G13 geometric engagement checks."""
        self.xyz = xyz
        x, y, z = xyz
        px, py, deck_z = self.place_xyz
        xy_error = math.hypot(x - px, y - py)
        self.last_xy_error_m = xy_error
        self.last_tilt_deg = float(tilt)
        above_slot = xy_error <= self.place_tolerance
        on_deck = above_slot and abs(z - deck_z) <= 0.003 and tilt <= self.place_tilt_max_deg

        if phase == "TEST_LIFT_VERIFY" and ending and not self.lifted:
            if z - self.pickup_z < self.min_lift or abs(top_error) >= 0.005 or tilt >= 1.0 or grip_error >= 0.001:
                return f"TEST_LIFT(lift={z - self.pickup_z:.4f}, top_error={top_error:.4f}, tilt={tilt:.2f}, hook_error={grip_error:.4f})"
            self.lifted = True
            self.carry_reference = np.asarray(relative_top, dtype=float).copy()

        descending_to_deck = phase in ("DESCEND_PLACE_ZERO_DROP", "SETTLE_ON_DECK")
        if descending_to_deck and not self.touchdown:
            # G11 measures over the last six 120 Hz physics steps, prior to unseating the hooks.
            self.descent_time += dt
            self.descent_samples.append((self.descent_time, z))
            while len(self.descent_samples) > 2 and self.descent_time - self.descent_samples[1][0] >= 0.05:
                self.descent_samples.popleft()
            if above_slot and z - deck_z < 0.002:
                time0, z0 = self.descent_samples[0]
                window = self.descent_time - time0
                if window < 0.05 or (z0 - z) / window > 0.06:
                    return "TOUCHDOWN_SPEED"
                self.touchdown = True

        swinging = phase.startswith("SWING_TRANSFER")
        if self.lifted and not self.touchdown and (
            swinging or descending_to_deck or phase == "ASCEND_PICK_CLEAR"
        ):
            if self.carry_reference is None:
                self.carry_reference = np.asarray(relative_top, dtype=float).copy()
            if grip_error >= 0.001 or abs(top_error) >= 0.005:
                return "HOOK_ENGAGEMENT_LOST"
            slip = np.asarray(relative_top, dtype=float) - self.carry_reference
            if np.linalg.norm(slip[:2]) > self.remaining_engagement_m or abs(slip[2]) > 0.002:
                return "DRUM_SLIP"

        if phase == "SETTLE_ON_DECK" and ending and not (self.lifted and self.touchdown and on_deck):
            return "DECK_NOT_REACHED"
        if phase == "RELEASE_HOOKS" and ending:
            if not (on_deck and open_error < 0.001):
                return "RELEASE_NOT_SEATED"
            self.release_z = z
        if phase in ("RETREAT_VERTICAL", "RETURN_STANDBY"):
            if self.release_z is None or not on_deck or abs(z - self.release_z) >= 0.003:
                return "DRUM_MOVED_AFTER_RELEASE"
            if phase == "RETURN_STANDBY" and ending:
                self.seated = True
                self.seated_xy_error_m = xy_error
                self.seated_tilt_deg = float(tilt)
        return None


class FacilityDualArmRig:
    """Live Isaac Sim 5.1 Articulation Manager for `ARM #1` (Clean Palletizer) & `ARM #2` (Hot Cell Overpack)."""

    def __init__(
        self,
        world,
        stage,
        facility_cfg: Dict,
        *,
        spawn_workcell_drums: bool = True,
        spawn_initial_stand_drums: bool = True,
        spawn_clean_pickup_stand: bool = True,
        enable_arm1: bool = True,
        enable_arm2: bool = True,
        contact_arm1: bool = False,
    ):
        import gripper_rig as grig
        from isaacsim.core.prims import SingleArticulation

        if grig.GRIPPER_VERSION != GRIPPER_VERSION:
            raise RuntimeError(
                f"gripper_rig loaded gripper {grig.GRIPPER_VERSION} but facility spec is {GRIPPER_VERSION}: "
                "gripper_rig was imported before GRIPPER_VERSION was set; set GRIPPER_VERSION explicitly"
            )

        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.grig = grig
        self.enable_arm1 = bool(enable_arm1)
        self.enable_arm2 = bool(enable_arm2)
        self.contact_arm1 = bool(contact_arm1)
        self.arm1_contact_pick: Optional[Arm1ContactPick] = None
        self.planner = DualFanucSafetyPlanner(facility_cfg)
        self.exec_arm1 = ArmTaskExecutor("arm_1")
        if self.enable_arm1:
            self.exec_arm1.current_q_deg = self.planner.arm1_standby_joints()
        self.exec_arm2 = ArmTaskExecutor("arm_2")

        if self.contact_arm1:
            if not grig.GRIPPER_USD.is_file():
                raise FileNotFoundError(grig.GRIPPER_USD)
            from omni.physx import get_physx_interface

            self._arm1_physx = get_physx_interface()
        else:
            grig.import_gripper(force=False)

        static_op = stage.GetPrimAtPath("/World/Facility/Pallets/ActiveOverpackInCell")
        if static_op and static_op.IsValid() and self.enable_arm2:
            static_op.SetActive(False)

        self.root1 = self.root2 = None
        self.art1 = self.art2 = None

        if self.enable_arm1:
            robot_path = "/World/Robots/ARM1_Fanuc700E"
            gripper_path = "/World/Robots/ARM1_RadialGripper"
            self.root1, self.info1 = grig.build(
                robot_path=robot_path,
                gripper_path=gripper_path,
                base_xyz=self.planner.arm1_base_xyz,
                contact_hooks=self.contact_arm1,
            )
            _apply_arm1_mount_yaw(
                stage, robot_path, gripper_path, self.planner.arm1_base_xyz, self.planner.arm1_yaw_deg,
            )
            sync_gripper_colors_to_fanuc_arm(stage, robot_path, gripper_path)
            self.art1 = world.scene.add(SingleArticulation(prim_path=self.root1, name="arm1_fanuc_700e"))

        if self.enable_arm2:
            self.root2, self.info2 = grig.build(
                robot_path="/World/Robots/ARM2_Fanuc700E",
                gripper_path="/World/Robots/ARM2_RadialGripper",
                base_xyz=self.planner.arm2_base_xyz,
            )
            sync_gripper_colors_to_fanuc_arm(stage, "/World/Robots/ARM2_Fanuc700E", "/World/Robots/ARM2_RadialGripper")
            self.art2 = world.scene.add(SingleArticulation(prim_path=self.root2, name="arm2_fanuc_700e"))

        self._fa = grig.fanuc_asset.select([])[0]
        self._arm_handles = {}
        self.hotcell_overpack_unit_path = "/World/Robots/WorkcellObjects/HotCell_OverpackUnit_001"
        self.hotcell_overpack_prim_path = f"{self.hotcell_overpack_unit_path}/Overpack320L"
        self._active_overpack_t_op = None
        self._exiting_overpack_t_op = None
        self._exiting_overpack_xy: Optional[List[float]] = None
        self.exit_dock_occupied: bool = False      # sim_runner 가 매 프레임 갱신: 도크에 통/지게차가 있음
        self.outfeed_pending: bool = False         # 밀봉 완료된 통이 핫셀에서 도크가 비기를 기다리는 중
        self._supplying_overpack_xy: Optional[List[float]] = None
        self._overpack_unit_seq: int = 1
        self._arm2_prev_completed: int = 0
        self._arm2_prev_encap: int = 0
        self._arm2_prev_lid: int = 0
        self.pending_arm3_lid_seals: int = 0          # = ARM #3 V-band fastening requests (lid already seated by ARM #2)
        hc_cfg = self.cfg["enclosures"]["overpack_hot_cell"]
        self.arm2_places_lid: bool = True
        self.lid_stand_top_z: float = float(hc_cfg.get("lid_stand_top_z_m", 0.90))
        self.lid_stand_capacity: int = int(hc_cfg.get("lid_stand_count", 6))
        self.lid_stand_remaining: int = self.lid_stand_capacity
        self.active_lid_stand_index: int = -1
        self.lid_stand_restock_events: int = 0
        self.lid_seated_on_active_overpack: bool = False
        self.exiting_overpack_unit_path: Optional[str] = None
        self.exit_dock_arrivals: List[Dict] = []
        self._spawn_initial_stand_drums: bool = bool(spawn_initial_stand_drums)
        self._spawn_clean_pickup_stand: bool = bool(spawn_clean_pickup_stand)

        if spawn_workcell_drums:
            self._spawn_workcell_drums_and_overpack()

    def _spawn_workcell_drums_and_overpack(self) -> None:
        from pxr import Gf, UsdGeom
        from isaacsim.core.api.objects import FixedCuboid
        from isaacsim.core.utils.stage import add_reference_to_stage

        UsdGeom.Xform.Define(self.stage, "/World/Robots/WorkcellObjects")
        conv_z = float(self.cfg["conveyors"]["surface_z_m"])

        if self.enable_arm1 and self._spawn_clean_pickup_stand:
            self.world.scene.add(
                FixedCuboid(
                    "/World/Robots/WorkcellObjects/CleanPickupStand",
                    name="cleanpickupstand",
                    position=np.array([self.planner.clean_pickup_xy[0], self.planner.clean_pickup_xy[1], conv_z / 2.0]),
                    scale=np.array([0.62, 0.62, conv_z]),
                    size=1.0,
                    visible=False,
                )
            )
        if self.enable_arm1 and self._spawn_initial_stand_drums:
            spawn_team_band_drum(
                self.stage,
                "/World/Robots/WorkcellObjects/CleanPickup_Drum200L",
                (self.planner.clean_pickup_xy[0], self.planner.clean_pickup_xy[1], conv_z + 0.002),
                mass_kg=240.0,
                label="intermediate",
                dented=False,
                serial="2026000801",
                yaw_deg=90.0,  # Faces +Y directly toward Cam2_CleanPickupVerifier (1.25m close-range barcode read!)
            )

        if self.enable_arm2:
            for sname, sxy in (
                ("HotCellBypassStand", self.planner.bypass_handoff_xy),
                ("HotCellFailStand", self.planner.decon_fail_handoff_xy),
            ):
                self.world.scene.add(
                    FixedCuboid(
                        f"/World/Robots/WorkcellObjects/{sname}",
                        name=sname.lower(),
                        position=np.array([sxy[0], sxy[1], conv_z / 2.0]),
                        scale=np.array([0.62, 0.62, conv_z]),
                        size=1.0,
                        visible=False,
                    )
                )
            if self._spawn_initial_stand_drums:
                spawn_team_band_drum(
                    self.stage,
                    "/World/Robots/WorkcellObjects/HotCellBypass_DamagedDrum200L",
                    (self.planner.bypass_handoff_xy[0], self.planner.bypass_handoff_xy[1], conv_z + 0.002),
                    mass_kg=260.0,
                    label="intermediate",
                    dented=True,
                    dent_seed=11,
                    serial="2026000802",
                )
            op_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"])
            ox, oy = self.planner.overpack_load_xy
            self._active_overpack_t_op, self.hotcell_overpack_prim_path = spawn_overpack_on_1x1_pallet_unit(
                self.stage,
                self.hotcell_overpack_unit_path,
                (ox, oy, op_z),
                pallet_size_xy_m=1.14,
                pallet_height_m=0.15,
                lid_variant="none",
                prepare_kinematic_fn=self.grig.prepare_overpack_kinematic,
            )

    def initialize_after_reset(self) -> None:
        """Initialize active articulations and apply stiff FANUC + radial hook gains."""
        for key, art in (("arm_1", self.art1), ("arm_2", self.art2)):
            if art is None:
                continue
            art.initialize()
            names = list(art.dof_names)
            idx = {n: i for i, n in enumerate(names)}
            ctrl = art.get_articulation_controller()
            kp, kd = [np.array(x, float).reshape(-1) for x in ctrl.get_gains()]
            for jn in ARM_JOINT_NAMES:
                if jn in idx:
                    kp[idx[jn]], kd[idx[jn]] = 1.0e8, 1.0e7
            ctrl.set_gains(kp, kd)
            hook_indices = [idx[h] for h in HOOK_JOINT_NAMES if h in idx]
            if key == "arm_1" and self.contact_arm1 and len(hook_indices) != len(HOOK_JOINT_NAMES):
                raise RuntimeError("ARM #1 contact carry requires all four hook joints")
            self._arm_handles[key] = {
                "art": art,
                "ctrl": ctrl,
                "names": names,
                "hook_indices": hook_indices,
                "prev_full": None,
            }
        if self.enable_arm1:
            self._drive_arm(
                "arm_1", self.exec_arm1.current_q_deg, self.exec_arm1.current_hook_m,
                False, 0.0, initialize_positions=True,
            )
        print(
            f"[FacilityDualArmRig] Initialized active arms={list(self._arm_handles.keys())} "
            f"(ARM #1 {self.planner.arm1_base_xyz}, ARM #2 {self.planner.arm2_base_xyz})"
        )

    def start_demo_cycles(self) -> None:
        """Start `ARM #1` Clean Palletizing (Load A Slot 3) & `ARM #2` Hot Cell 320L Overpack insertion."""
        if self.enable_arm1:
            self.exec_arm1.start_plan(self.planner.plan_arm1_palletize(grade="A", slot_index=3, drum_mass_kg=240.0))
        if self.enable_arm2:
            self.exec_arm2.start_plan(self.planner.plan_arm2_overpack(source="BYPASS", drum_mass_kg=260.0))
        print("[FacilityDualArmRig] Started live collision-free arch demo cycles")

    def handle_json_command(self, arm_id: str, payload: str) -> Dict:
        """Handle ROS 2 `/arm_1/cmd` or `/arm_2/cmd` JSON trigger."""
        try:
            data = json.loads(payload)
        except Exception as exc:
            return {"ok": False, "reason": f"JSON_ERROR:{exc}"}
        action = str(data.get("action", "")).upper()
        try:
            if arm_id == "arm_1" and action in ("PALLETIZE", "START"):
                if self.contact_arm1:
                    return {"ok": False, "reason": "ARM1_CONTROLLED_BY_INTAKE_LINE"}
                plan = self.planner.plan_arm1_palletize(
                    grade=str(data.get("grade", "A")),
                    slot_index=int(data.get("slot_index", 3)),
                    drum_mass_kg=float(data.get("drum_mass_kg", 240.0)),
                    transfer_sec=float(data.get("transfer_sec", 4.0)),
                )
                self.exec_arm1.start_plan(plan)
                return {"ok": True, "arm_id": "arm_1", "plan": plan.target_name}
            if arm_id == "arm_2" and action in ("OVERPACK", "START"):
                plan = self.planner.plan_arm2_overpack(
                    source=str(data.get("source", "BYPASS")),
                    drum_mass_kg=float(data.get("drum_mass_kg", 260.0)),
                    transfer_sec=float(data.get("transfer_sec", 4.5)),
                )
                self.exec_arm2.start_plan(plan)
                return {"ok": True, "arm_id": "arm_2", "plan": plan.target_name}
        except Exception as exc:
            return {"ok": False, "arm_id": arm_id, "reason": str(exc)}
        return {"ok": False, "arm_id": arm_id, "reason": f"UNKNOWN_ACTION:{action}"}

    def start_arm1_contact_pick(self, plan, path, pickup_z, place_xyz, palletizer_spec) -> None:
        self.grig.prepare_contact_drum(self.stage, path, plan.drum_mass_kg)
        open_time = self.grig.TARGETS["open"] / self.grig.SPEC["joints"]["velocity_m_s"]
        # G11 waits for a full stroke plus one second, then settles for one more second after opening.
        hold_extra = {"CLOSE_HOOKS": 1.0, "RELEASE_HOOKS": 2.0}
        settle_after = {"DESCEND_PICK": "SETTLE_AT_PICKUP", "DESCEND_PLACE_ZERO_DROP": "SETTLE_ON_DECK"}
        segments = []
        for seg in plan.segments:
            if seg.name in hold_extra:
                seg = _hold_segment(seg.name, seg.joints_deg[-1], open_time + hold_extra[seg.name], seg.hook_target_m)
            segments.append(seg)
            if seg.name in settle_after:
                segments.append(_hold_segment(settle_after[seg.name], seg.joints_deg[-1], 0.5, seg.hook_target_m))
        self.arm1_contact_pick = Arm1ContactPick(
            path,
            pickup_z,
            place_xyz,
            palletizer_spec.min_lift,
            min(float(palletizer_spec.place_tolerance), I1_PLACE_XY_TOL_M),
            (self.grig.SPEC["sizing"]["engagement_mm"] - 6.0) / 1000.0,
            place_tilt_max_deg=I1_PLACE_TILT_MAX_DEG,
        )
        self.exec_arm1.start_plan(replace(plan, segments=segments))

    def finish_arm1_contact_pick(self) -> None:
        pick = self.arm1_contact_pick
        self.arm1_contact_pick = None
        if pick is not None and pick.recovery is not None:
            self.exec_arm1.start_plan(pick.recovery)

    def contact_drum_pose(self, path):
        return self._arm1_physx.get_rigidbody_transformation(path)

    def abort_arm1_contact(self, reason: str) -> None:
        ex = self.exec_arm1
        plan = ex.active_plan
        phase = plan.segments[ex.seg_idx].name
        by_name = {seg.name: seg for seg in plan.segments}
        opened = self.grig.TARGETS["open"]
        approach = by_name["APPROACH_PICK"]
        return_move = by_name["RETURN_STANDBY"]
        q = ex.current_q_deg
        recovery = []

        def retreat_vertical(path):
            nearest = int(np.argmin(np.linalg.norm(path - q, axis=1)))
            waypoints = [q, *path[nearest + 1:]]
            if len(waypoints) > 1:
                recovery.append(_time_param_line_segment(
                    self.planner.chain, "RECOVER_VERTICAL",
                    [_q_arr_to_dict(pose) for pose in waypoints], lambda _z: 0.16, opened,
                ))
            return waypoints[-1]

        if phase in ("DESCEND_PLACE_ZERO_DROP", "SETTLE_ON_DECK", "RELEASE_HOOKS", "RETREAT_VERTICAL", "RETURN_STANDBY"):
            if phase != "RETURN_STANDBY":
                q = retreat_vertical(by_name["RETREAT_VERTICAL"].joints_deg)
            standby = return_move.joints_deg[-1]
            standby_sec = return_move.duration_sec
        else:
            if phase.startswith("SWING_TRANSFER"):
                for swing in reversed(plan.segments[:ex.seg_idx + 1]):
                    if swing.name.startswith("SWING_TRANSFER"):
                        recovery.append(_smoothstep_segment(
                            "RECOVER_SWING", q, swing.joints_deg[0], swing.duration_sec, opened,
                        ))
                        q = swing.joints_deg[0]
            elif phase != "APPROACH_PICK":
                q = retreat_vertical(by_name["DESCEND_PICK"].joints_deg[::-1])
            standby = approach.joints_deg[0]
            standby_sec = approach.duration_sec
        recovery.append(_smoothstep_segment("RECOVER_STANDBY", q, standby, standby_sec, opened))
        self.arm1_contact_pick.recovery = replace(plan, task_type="RECOVER_ARM1_CONTACT", segments=recovery)
        ex.aborted_reason = reason
        ex.active_plan = None

    def _check_arm1_contact(self, dt: float, paused: bool) -> None:
        pick = self.arm1_contact_pick
        ex = self.exec_arm1
        if pick is None or ex.active_plan is None or paused or dt <= 0.0 or pick.commanded_phase is None:
            return

        drum = self.contact_drum_pose(pick.path)
        tool = self._arm1_physx.get_rigidbody_transformation(self.info1["body"])
        if not (drum.get("ret_val") and tool.get("ret_val")):
            self.abort_arm1_contact("MISSING_CONTACT_BODY_POSE")
            return
        xyz = tuple(map(float, drum["position"]))
        dx, dy, dz, dw = map(float, drum["rotation"])
        drum_axis = self.grig.quat_axis_z((dw, dx, dy, dz))
        tilt = math.degrees(math.acos(float(np.clip(drum_axis[2], -1.0, 1.0))))
        top = np.asarray(xyz) + self.planner.drum_h * drum_axis
        tool_xyz = np.asarray(tool["position"])
        tx, ty, tz, tw = map(float, tool["rotation"])
        relative_top = _inv_rotate_vec_wxyz((tw, tx, ty, tz), top - tool_xyz)
        hooks = np.asarray(self.art1.get_joint_positions())[self._arm_handles["arm_1"]["hook_indices"]]
        reason = pick.check(
            pick.commanded_phase, pick.commanded_ending, dt, xyz=xyz, tilt=tilt,
            top_error=float(top[2] - tool_xyz[2] + self.planner.drum_top_tcp),
            relative_top=relative_top,
            grip_error=float(np.max(np.abs(hooks - self.grig.TARGETS["grip"]))),
            open_error=float(np.max(np.abs(hooks - self.grig.TARGETS["open"]))),
        )
        if reason:
            self.abort_arm1_contact(reason)

    def _step_arm1(
        self,
        dt: float,
        *,
        estop_active: bool,
        forklift_in_dock_roi: bool,
        pallet_seated_ok: bool,
    ) -> Tuple[np.ndarray, float, bool]:
        pick = self.arm1_contact_pick
        ex = self.exec_arm1
        if pick is None or ex.active_plan is None:
            return ex.step(
                dt,
                estop_active=estop_active,
                forklift_in_dock_roi=forklift_in_dock_roi,
                pallet_seated_ok=pallet_seated_ok,
            )
        if estop_active or forklift_in_dock_roi or (
            not pallet_seated_ok and ex.active_plan.task_type == "PALLETIZE_CLEAN"
        ):
            return ex.step(
                dt,
                estop_active=estop_active,
                forklift_in_dock_roi=forklift_in_dock_roi,
                pallet_seated_ok=pallet_seated_ok,
            )
        if dt <= 0.0:
            return (ex.current_q_deg.copy(), ex.current_hook_m, False)

        # Previous tick commanded this segment's endpoint; `_check_arm1_contact` just verified
        # PhysX feedback from that executed endpoint command, so it is now safe to advance.
        if pick.commanded_ending:
            pick.commanded_ending = False
            pick.commanded_phase = None
            seg = ex.active_plan.segments[ex.seg_idx]
            ex.current_q_deg = seg.joints_deg[-1].copy()
            ex.current_hook_m = seg.hook_target_m
            ex.seg_idx += 1
            ex.seg_elapsed = 0.0
            if ex.seg_idx >= len(ex.active_plan.segments):
                if ex.active_plan.lid_seal_on_complete:
                    ex.overpack_lid_sealed = True
                tt = ex.active_plan.task_type
                if tt != "RECOVER_ARM1_CONTACT":
                    ex.completed_count += 1
                    ex.completed_by_task[tt] = ex.completed_by_task.get(tt, 0) + 1
                    ex.last_completed_task_type = tt
                ex.active_plan = None
                return (ex.current_q_deg.copy(), ex.current_hook_m, False)

        seg = ex.active_plan.segments[ex.seg_idx]
        if ex.seg_elapsed + dt >= seg.duration_sec:
            ex.paused_reason = ""
            ex.seg_elapsed = seg.duration_sec
            ex.current_q_deg = seg.joints_deg[-1].copy()
            ex.current_hook_m = seg.hook_target_m
            pick.commanded_phase = seg.name
            pick.commanded_ending = True
            is_moving = len(seg.joints_deg) > 2 or not np.allclose(seg.joints_deg[0], seg.joints_deg[-1])
            return (ex.current_q_deg.copy(), ex.current_hook_m, is_moving)

        q1, hk1, mv1 = ex.step(
            dt,
            estop_active=False,
            forklift_in_dock_roi=False,
            pallet_seated_ok=True,
        )
        pick.commanded_phase = seg.name
        pick.commanded_ending = False
        return (q1, hk1, mv1)

    def _drive_arm(
        self, key: str, q6_deg: np.ndarray, hook_m: float, is_moving: bool, dt: float,
        *, initialize_positions: bool = False,
    ) -> None:
        from isaacsim.core.utils.types import ArticulationAction

        h = self._arm_handles.get(key)
        if h is None:
            return
        full = np.array(
            self._fa.full_positions(
                h["names"],
                {n: math.radians(float(v)) for n, v in zip(ARM_JOINT_NAMES, q6_deg)},
            ),
            dtype=float,
        )
        for hi in h["hook_indices"]:
            full[hi] = float(hook_m)

        dq = np.zeros_like(full)
        if is_moving and h["prev_full"] is not None and dt > 1e-5:
            dq = (full - h["prev_full"]) / float(dt)
            for hi in h["hook_indices"]:
                dq[hi] = 0.0
        if initialize_positions:
            h["art"].set_joint_positions(full)
        h["prev_full"] = full.copy()
        h["ctrl"].apply_action(ArticulationAction(joint_positions=full, joint_velocities=dq))

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        forklift_handoff_arm1: bool = False,
        forklift_handoff_arm2: bool = False,
        pallet_seated_arm1: bool = True,
        arm3_in_shared_zone: bool = False,
        delegate_lid_to_arm3: bool = True,
        arm1_physics_dt: Optional[float] = None,
    ) -> Tuple[Dict, Dict]:
        estop = bool(getattr(door_ctrl, "estop_active", False)) if door_ctrl is not None else False
        hotcell_breach = False
        if door_ctrl is not None and "hotcell_exit_airlock" in door_ctrl.doors:
            exit_door = door_ctrl.doors["hotcell_exit_airlock"]
            # Block unsealed waste manipulation if the Hot Cell exit airlock is open
            if not exit_door.is_closed and not self.exec_arm2.overpack_lid_sealed:
                hotcell_breach = True

        arm1_dt = dt if arm1_physics_dt is None else arm1_physics_dt
        self._check_arm1_contact(arm1_dt, estop or forklift_handoff_arm1 or not pallet_seated_arm1)
        q1, hk1, mv1 = self._step_arm1(
            arm1_dt,
            estop_active=estop,
            forklift_in_dock_roi=forklift_handoff_arm1,
            pallet_seated_ok=pallet_seated_arm1,
        )
        q2, hk2, mv2 = self.exec_arm2.step(
            dt,
            estop_active=estop,
            forklift_in_dock_roi=forklift_handoff_arm2,
            hotcell_containment_breach=hotcell_breach,
            arm3_in_shared_zone=arm3_in_shared_zone,
        )
        self._drive_arm("arm_1", q1, hk1, mv1, arm1_dt)
        self._drive_arm("arm_2", q2, hk2, mv2, dt)
        self._step_hotcell_overpack_auto_supply(
            dt, door_ctrl=door_ctrl, delegate_lid_to_arm3=delegate_lid_to_arm3
        )
        return (self.exec_arm1.get_status_dict(), self.exec_arm2.get_status_dict())

    def notify_arm3_lid_sealed_and_clear(self, door_ctrl=None) -> None:
        """Called once `ARM #3` (`Kawasaki RS080N`) verified & locked the V-band lever and returned NE clear."""
        self.exec_arm2.overpack_lid_sealed = True
        self.lid_seated_on_active_overpack = False
        self._trigger_overpack_outfeed_and_resupply(door_ctrl=door_ctrl)

    def seated_lid_collar_top_z(self) -> float:
        op_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"])
        # roller deck + 1x1 pallet (0.15 m) + overpack body (0.948 m) + 1 mm seat gap + lid 7 mm + collar 28 mm
        return op_z + 0.15 + 0.948 + 0.001 + 0.035

    def lid_stand_collar_top_z(self, remaining: Optional[int] = None) -> float:
        n = max(1, int(self.lid_stand_remaining if remaining is None else remaining))
        return self.lid_stand_top_z + (n - 1) * 0.045 + 0.010 + 0.035

    def _start_arm2_lid_place(self) -> bool:
        if self.lid_stand_remaining <= 0:
            self.lid_stand_remaining = self.lid_stand_capacity
            self.lid_stand_restock_events += 1
        plan = self.planner.plan_arm2_lid_place(
            stand_collar_top_z_m=self.lid_stand_collar_top_z(),
            seated_collar_top_z_m=self.seated_lid_collar_top_z(),
        )
        self.active_lid_stand_index = self.lid_stand_remaining - 1
        self.lid_stand_remaining -= 1
        self.exec_arm2.start_plan(plan)
        return True

    def _trigger_overpack_outfeed_and_resupply(self, door_ctrl=None) -> None:
        pl = self.cfg["pallet_lanes"]
        op_z = float(pl["pallet_surface_z_m"])
        spawn_xy = tuple(map(float, pl["south_overpack_lane"]["spawn_xy"]))
        load_xy = self.planner.overpack_load_xy
        if self._active_overpack_t_op is None:
            return
        if self.exit_dock_occupied or self._exiting_overpack_t_op is not None:
            self.outfeed_pending = True
            return
        self.outfeed_pending = False
        op_prim = self.stage.GetPrimAtPath(self.hotcell_overpack_prim_path)
        if op_prim and op_prim.IsValid():
            try:
                vsets = op_prim.GetVariantSets()
                if vsets.HasVariantSet("lid"):
                    vsets.GetVariantSet("lid").SetVariantSelection("on")
            except Exception:
                pass
        if door_ctrl is not None:
            door_ctrl.request_open("hotcell_exit_airlock", "arm_3", lid_sealed=True)
        self._exiting_overpack_t_op = self._active_overpack_t_op
        self._exiting_overpack_xy = [float(load_xy[0]), float(load_xy[1])]
        self.exiting_overpack_unit_path = self.hotcell_overpack_unit_path

        self._overpack_unit_seq += 1
        next_unit_path = f"/World/Robots/WorkcellObjects/HotCell_OverpackUnit_{self._overpack_unit_seq:03d}"
        self.hotcell_overpack_unit_path = next_unit_path
        self._active_overpack_t_op, self.hotcell_overpack_prim_path = spawn_overpack_on_1x1_pallet_unit(
            self.stage,
            next_unit_path,
            (spawn_xy[0], spawn_xy[1], op_z),
            pallet_size_xy_m=1.14,
            pallet_height_m=0.15,
            lid_variant="none",
            prepare_kinematic_fn=self.grig.prepare_overpack_kinematic,
        )
        self._supplying_overpack_xy = [float(spawn_xy[0]), float(spawn_xy[1])]

    def _step_hotcell_overpack_auto_supply(
        self, dt: float, door_ctrl=None, delegate_lid_to_arm3: bool = True
    ) -> None:
        """Coordinate `ARM #2 -> ARM #3` handoff and auto-feed fresh `[1x1 Pallet + Empty 320L Overpack]`."""
        from pxr import Gf

        pl = self.cfg["pallet_lanes"]
        op_z = float(pl["pallet_surface_z_m"])
        load_xy = self.planner.overpack_load_xy
        exit_xy = tuple(map(float, pl["south_overpack_lane"]["exit_dock_xy"]))
        spd = 1.15

        if self.enable_arm2:
            enc_done = int(self.exec_arm2.completed_by_task.get("OVERPACK_ENCAPSULATE", 0))
            if enc_done > self._arm2_prev_encap:
                self._arm2_prev_encap = enc_done
                if self.arm2_places_lid and not self.exec_arm2.is_busy:
                    # ARM #2 keeps the hot-cell token: 200L drum in -> immediately places the 320L lid from the stand
                    self._start_arm2_lid_place()
                elif delegate_lid_to_arm3:
                    self.pending_arm3_lid_seals += 1
                else:
                    self._trigger_overpack_outfeed_and_resupply(door_ctrl=door_ctrl)
            lid_done = int(self.exec_arm2.completed_by_task.get("PLACE_LID", 0))
            if lid_done > self._arm2_prev_lid:
                self._arm2_prev_lid = lid_done
                self.lid_seated_on_active_overpack = True
                if delegate_lid_to_arm3:
                    # Lid seated by ARM #2 -> request ARM #3 wrist-vision verify + V-band lever lock
                    self.pending_arm3_lid_seals += 1
                else:
                    self._trigger_overpack_outfeed_and_resupply(door_ctrl=door_ctrl)

        if self.outfeed_pending and not self.exit_dock_occupied:
            self._trigger_overpack_outfeed_and_resupply(door_ctrl=door_ctrl)

        if self._exiting_overpack_t_op is not None and self._exiting_overpack_xy is not None:
            dx = float(exit_xy[0]) - self._exiting_overpack_xy[0]
            dy = float(exit_xy[1]) - self._exiting_overpack_xy[1]
            dist = math.hypot(dx, dy)
            step_d = spd * float(dt)
            if dist <= step_d + 1e-5:
                self._exiting_overpack_xy = [float(exit_xy[0]), float(exit_xy[1])]
                self._exiting_overpack_t_op.Set(Gf.Vec3d(exit_xy[0], exit_xy[1], op_z))
                self.exit_dock_arrivals.append(
                    {
                        "unit_path": self.exiting_overpack_unit_path,
                        "t_op": self._exiting_overpack_t_op,
                        "xy": (float(exit_xy[0]), float(exit_xy[1])),
                        "z": op_z,
                    }
                )
                self._exiting_overpack_t_op = None
                self._exiting_overpack_xy = None
                self.exiting_overpack_unit_path = None
                if door_ctrl is not None:
                    door_ctrl.request_close("hotcell_exit_airlock", "arm_2")
            else:
                self._exiting_overpack_xy[0] += dx / dist * step_d
                self._exiting_overpack_xy[1] += dy / dist * step_d
                self._exiting_overpack_t_op.Set(Gf.Vec3d(self._exiting_overpack_xy[0], self._exiting_overpack_xy[1], op_z))

        if self._active_overpack_t_op is not None and self._supplying_overpack_xy is not None:
            dx = float(load_xy[0]) - self._supplying_overpack_xy[0]
            dy = float(load_xy[1]) - self._supplying_overpack_xy[1]
            dist = math.hypot(dx, dy)
            step_d = spd * float(dt)
            if dist <= step_d + 1e-5:
                self._active_overpack_t_op.Set(Gf.Vec3d(load_xy[0], load_xy[1], op_z))
                self._supplying_overpack_xy = None
            else:
                self._supplying_overpack_xy[0] += dx / dist * step_d
                self._supplying_overpack_xy[1] += dy / dist * step_d
                self._active_overpack_t_op.Set(Gf.Vec3d(self._supplying_overpack_xy[0], self._supplying_overpack_xy[1], op_z))
