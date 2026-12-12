"""Kawasaki RS080N (`ARM #3`) Hot Cell 320L Overpack Lid Pickup, Seating & Modular Fastening Controller.

CPU import-safe at module top-level (zero `SimulationApp`, `omni`, `pxr`, or `rclpy` top-level imports;
100% decoupled from `src/` ROS 2 packages).

Role in the Enlarged `7.60m x 7.80m` Repackaging Hot Cell (`rect_xy: [7.20, 1.40, 14.80, 9.20]`):
- `ARM #2` (`FANUC M-900iB/700E` at `(10.30, 5.20, 0.35)`): Picks high-dose / damaged / decon-failed 200L
  waste drums (`100..380 kg`) from `Bypass (8.85, 4.00)` or `DeconFail (8.85, 6.40)`, lowers them into the
  hollow `320L Overpack` at `OverpackLoad (11.95, 5.20)`, releases hooks (`14.0 mm`), and retracts completely
  to its safe West home zone (`ARM2_CLEAR = True`).
- `ARM #3` (`Kawasaki RS080N`, `80 kg` payload / `2.10 m` reach, mounted on a `0.35 m` steel plinth at
  NE diagonal `(13.15, 6.45, 0.35)`, `base_yaw_deg = 180.0` facing West):
  1. Waits at safe NE park posture (`joint1 = +90 deg`, `ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK`) until `ARM #2`
     finishes 200L drum encapsulation and clears `OverpackLoad`.
  2. Picks a `6.0 kg` 320L steel lid from the adjacent NE `LidMagazine (13.15, 7.95)` (`r = 1.50 m`), lifts
     straight up above the `1.30 m` alignment guide posts (`Z_tcp = 1.72 m`), and swings along an interior
     S-curve arch to `OverpackLoad (11.95, 5.20)` (`r = 1.733 m`).
  3. Descends vertically with final `0.045 m/s` slow touchdown to seat the lid cleanly onto the `320L`
     Overpack rim (`Z_seat = 1.355 m`, switching `/Overpack320L` variant `lid: none -> on`).
  4. Executes a plug-and-play **Modular Fastening Stage** (`fastening_mode = "PLACEHOLDER_HOLD"` by default
     while C/D/E/F fastening head selection is under team evaluation), latches `overpack_lid_sealed = True`,
     and retracts back to NE safe home (`ARM3_CLEAR = True`) — unlocking `hotcell_exit_airlock` outfeed and
     automatic South Tunnel `[1x1 Pallet + Empty 320L Overpack]` supply.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np


KAWASAKI_DIR = Path(__file__).resolve().parent
CHAIN_JSON_PATH = KAWASAKI_DIR / "assets" / "kinematics" / "kawasaki_rs080n_chain.json"

DEFAULT_ARM3_PRIM_PATH = "/World/Robots/ARM3_KawasakiRS080N"
KAWASAKI_USD_REL_PATH = "Isaac/Robots/Kawasaki/RS080N/rs080n_onrobot_rg2.usd"
KAWASAKI_REMOTE_S3_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/"
    + KAWASAKI_USD_REL_PATH
)

KAWASAKI_JOINT_NAMES: Tuple[str, ...] = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")

# Built-in tiny OnRobot RG2 2-finger gripper prims in NVIDIA's `rs080n_onrobot_rg2.usd`
# that must be deactivated before `world.reset()` so `ARM #3` runs pure 6-DOF with our modular lid head.
BUILTIN_RG2_REL_PRIMS: Tuple[str, ...] = (
    "link6/rs080n2rg2",
    "onrobot_rg2_base_link",
    "left_outer_knuckle",
    "left_inner_finger",
    "gripper_center",
    "left_inner_knuckle",
    "right_inner_knuckle",
    "right_outer_knuckle",
    "right_inner_finger",
)

# Plug-and-play fastening modes (Boltless 3-Jaw Rim Clamp + Over-Center Toggle Lever-Lock V-Band Ring locked as default)
FASTENING_MODES: Tuple[str, ...] = (
    "LEVER_LOCK_BAND",    # LOCKED DEFAULT: 31kg 3-Jaw Rim-Clamping Spider + Over-Center Toggle Lever-Lock V-Band (matches overpack_320L.usd)
    "BAYONET_LOCK_BOLT",  # Optional: 34kg Hot-Cell Bayonet Twist-Lock (25 deg, 95 Nm) + 2x Safety Lock-Bolts
    "PLACEHOLDER_HOLD",   # Lightweight baseline: clean lid seating + 1.2s seal dwell
    "C_SPLIT_CLAMP",      # Option C: 35kg hydraulic split-ring C-clamp + toggle lever lock
    "D_COLLET_CRIMP",     # Option D: 32kg 8-jaw radial collet crimping bell
    "E_ORBITAL_WELD",     # Option E: 22kg orbital circumferential seam welding torch
    "F_SERVO_CGUN",       # Option F: 45kg 4-point (90-deg) servo C-frame clinching gun
)
FASTENING_TOOL_MASS_KG: Dict[str, float] = {
    "LEVER_LOCK_BAND": 31.0,
    "BAYONET_LOCK_BOLT": 34.0,
    "PLACEHOLDER_HOLD": 18.0,
    "C_SPLIT_CLAMP": 35.0,
    "D_COLLET_CRIMP": 32.0,
    "E_ORBITAL_WELD": 22.0,
    "F_SERVO_CGUN": 45.0,
}
# Boltless 3-Jaw Rim-Clamping Spider + Over-Center Toggle Lever-Lock V-Band parameters (UN 1A2 / overpack_320L.usd V-band)
RIM_JAW_OPEN_R_M: float = 0.415            # Clears 356.5 mm V-band outer radius by +58.5 mm on approach/retract
RIM_JAW_GRIP_R_M: float = 0.352            # Bottom L-hooks engage underneath 356.5 mm V-band rim during lift/carry
LEVER_OPEN_ANGLE_DEG: float = 105.0        # Unlatched over-center toggle lever angle protruding from V-band clevis
LEVER_HOLD_DOWN_FORCE_N: float = 1100.0    # Center spring platen axial gasket hold-down force
LEVER_BAND_HOOP_TENSION_N: float = 4200.0  # Closed V-band circumferential hoop clamping tension
# Real Hot-Cell Bayonet / Breech-Lock + Dual Anti-Rotation Safety Lock-Bolt parameters
BAYONET_NUM_LUGS: int = 6
BAYONET_TWIST_ANGLE_DEG: float = 25.0      # 6-lug breech-lock rotation angle (entry -25 deg -> locked 0 deg)
BAYONET_GASKET_PRELOAD_M: float = 0.008    # 8 mm axial EPDM/metal O-ring gasket compression
BAYONET_PRELOAD_FORCE_N: float = 1200.0    # Nominal axial preload during bayonet twist
BAYONET_NOMINAL_TORQUE_NM: float = 95.0    # Cam-lock seating torque at 25.0 deg stop
BAYONET_LOCK_BOLT_RADIUS_M: float = 0.305  # Diametrically opposed safety lock-bolts on lid rim
BAYONET_LOCK_BOLT_ANGLES_DEG: Tuple[float, float] = (-45.0, 135.0)  # SE & NW (180 deg apart, optimal RS080N reach)
BAYONET_LOCK_BOLT_TORQUE_NM: float = 45.0  # Captive M12 anti-rotation lock-bolt target torque
BAYONET_LOCK_BOLT_TRAVEL_M: float = 0.018  # 18 mm physical downward thread engagement
COLLET_NUM_JAWS: int = 8
COLLET_JAW_OPEN_R_M: float = 0.445
COLLET_JAW_CRIMP_R_M: float = 0.365
COLLET_NOMINAL_PRESSURE_BAR: float = 180.0

ARM3_PLINTH_Z_M: float = 0.35
MODULAR_TOOL_TCP_Z_M: float = 0.180        # Distance from `link6` wrist flange to vacuum/adapter pad face
MODULAR_ADAPTER_MASS_KG: float = 18.0      # Base quick-change + vacuum/magnetic lid handling head mass
OVERPACK_LID_MASS_KG: float = 6.0          # From v3 `overpack_320L.usd` spec (35 kg = 29 kg body + 6 kg lid)
OVERPACK_LID_THICKNESS_M: float = 0.055
OVERPACK_LID_RADIUS_M: float = 0.3565
LID_MAGAZINE_BASE_TOP_Z_M: float = 0.440
LID_MAGAZINE_PITCH_Z_M: float = 0.067      # 0.055m lid + 0.012m spacer (`mockup_pallet_factory.py`)
SAFE_LID_TRANSFER_Z_WORLD_M: float = 1.720 # Clears 1.30m magazine guide posts (+420mm) & 1.355m overpack (+310mm)

_AXIS_COL = {"X": 0, "Y": 1, "Z": 2}


def load_rs080n_chain(path: Optional[Path] = None, tcp_offset_z_m: float = MODULAR_TOOL_TCP_Z_M) -> Dict:
    """Load the official Kawasaki RS080N 6-DOF joint chain JSON (extracted from NVIDIA USD via `usd-core`)."""
    p = Path(path) if path is not None else CHAIN_JSON_PATH
    data = json.loads(p.read_text(encoding="utf-8"))
    data["ee_in_link6"] = {"pos": [0.0, 0.0, float(tcp_offset_z_m)], "rot": [1.0, 0.0, 0.0, 0.0]}
    return data


def _quat_to_mat(q: Sequence[float]) -> np.ndarray:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def _T(pos: Sequence[float], quat: Sequence[float]) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = _quat_to_mat(quat)
    T[:3, 3] = np.asarray(pos, dtype=float)
    return T


def _rot(axis: str, ang_rad: float) -> np.ndarray:
    k = np.zeros(3, dtype=float)
    k[_AXIS_COL[axis]] = 1.0
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=float)
    T = np.eye(4, dtype=float)
    T[:3, :3] = np.eye(3, dtype=float) + math.sin(ang_rad) * K + (1.0 - math.cos(ang_rad)) * (K @ K)
    return T


def _rot_vec(R: np.ndarray) -> np.ndarray:
    tr = max(-1.0, min(1.0, 0.5 * (float(np.trace(R)) - 1.0)))
    ang = math.acos(tr)
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]], dtype=float)
    if ang < 1e-9:
        return v
    if math.pi - ang < 1e-7:
        d = np.diag((R + R.T) * 0.5) + 1.0
        k = np.zeros(3, dtype=float)
        i = int(np.argmax(d))
        k[i] = math.sqrt(max(float(d[i]), 1e-12) * 0.5)
        for j in range(3):
            if j != i:
                k[j] = (R[j, i] + R[i, j]) / (4.0 * k[i])
        k /= max(float(np.linalg.norm(k)), 1e-12)
        return ang * k
    return (ang / (2.0 * math.sin(ang))) * v


def _world_from_robot_base(base_xyz: Tuple[float, float, float], base_yaw_deg: float) -> np.ndarray:
    rad = math.radians(float(base_yaw_deg))
    c, s = math.cos(rad), math.sin(rad)
    T = np.eye(4, dtype=float)
    T[:3, :3] = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    T[:3, 3] = np.array([float(base_xyz[0]), float(base_xyz[1]), float(base_xyz[2])], dtype=float)
    return T


def _joint_frames_local(chain: Dict, q_rad: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    n = len(chain["joints"])
    axes = np.zeros((n, 3), dtype=float)
    origins = np.zeros((n, 3), dtype=float)
    T = _T(chain["base_world"]["pos"], chain["base_world"]["rot"])
    for i, j in enumerate(chain["joints"]):
        T0 = T @ _T(j["local_pos0"], j["local_rot0"])
        axes[i] = T0[:3, :3][:, _AXIS_COL[j["axis"]]]
        origins[i] = T0[:3, 3]
        T = T0 @ _rot(j["axis"], float(q_rad[i])) @ np.linalg.inv(_T(j["local_pos1"], j["local_rot1"]))
    ee = chain["ee_in_link6"]
    T = T @ _T(ee["pos"], ee["rot"])
    return axes, origins, T[:3, :3], T[:3, 3]


def fk_rs080n(
    chain: Dict,
    q_deg: Dict[str, float],
    *,
    base_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    base_yaw_deg: float = 0.0,
) -> np.ndarray:
    """Compute 4x4 world TCP pose for Kawasaki RS080N (`joint1..joint6` in degrees)."""
    q_rad = np.array([math.radians(float(q_deg.get(j["name"], 0.0))) for j in chain["joints"]], dtype=float)
    _, _, R_loc, p_loc = _joint_frames_local(chain, q_rad)
    T_loc = np.eye(4, dtype=float)
    T_loc[:3, :3] = R_loc
    T_loc[:3, 3] = p_loc
    return _world_from_robot_base(base_xyz, base_yaw_deg) @ T_loc


def ik_down_rs080n(
    chain: Dict,
    target_world_xyz: Tuple[float, float, float],
    *,
    base_xyz: Tuple[float, float, float] = (13.15, 6.45, ARM3_PLINTH_Z_M),
    base_yaw_deg: float = 180.0,
    tool_yaw_world_deg: float = 180.0,
    q0_deg: Optional[Dict[str, float]] = None,
    pos_tol_m: float = 1e-4,
    rot_tol_rad: float = 1e-4,
    max_iter: int = 160,
) -> Dict[str, float]:
    """Damped Least-Squares 6-DOF IK keeping RS080N tool TCP pointing vertically DOWN (`world -Z`)."""
    T_wb = _world_from_robot_base(base_xyz, base_yaw_deg)
    T_bw = np.linalg.inv(T_wb)
    p_w = np.array([float(target_world_xyz[0]), float(target_world_xyz[1]), float(target_world_xyz[2]), 1.0], dtype=float)
    p_d = (T_bw @ p_w)[:3]

    low = np.array([math.radians(float(j["lower_deg"])) for j in chain["joints"]], dtype=float)
    high = np.array([math.radians(float(j["upper_deg"])) for j in chain["joints"]], dtype=float)
    margin = math.radians(1.0)

    if q0_deg is not None:
        q = np.array([math.radians(float(q0_deg.get(j["name"], 0.0))) for j in chain["joints"]], dtype=float)
    else:
        # In RS080N robot frame, joint1 rotates around -Z, and elbow-up downward posture has j2>0, j3<0, j5<0.
        j1_seed = -math.atan2(float(p_d[1]), float(p_d[0]))
        q = np.array(
            [j1_seed, math.radians(35.0), math.radians(-75.0), 0.0, math.radians(-70.0), 0.0],
            dtype=float,
        )
    q = np.clip(q, low + margin, high - margin)

    rel_yaw_rad = math.radians(float(tool_yaw_world_deg) - float(base_yaw_deg))
    cy, sy = math.cos(rel_yaw_rad), math.sin(rel_yaw_rad)
    # Right-handed target rotation in robot frame: local +Z -> (0,0,-1), local +X -> (cy, sy, 0)
    R_d = np.column_stack(
        [
            np.array([cy, sy, 0.0], dtype=float),
            np.array([sy, -cy, 0.0], dtype=float),
            np.array([0.0, 0.0, -1.0], dtype=float),
        ]
    )

    lam = 1.0e-2
    eye6 = np.eye(6, dtype=float)
    for _ in range(max_iter):
        axes, origins, R, p = _joint_frames_local(chain, q)
        err = np.concatenate([p_d - p, _rot_vec(R_d @ R.T)])
        if float(np.linalg.norm(err[:3])) <= pos_tol_m and float(np.linalg.norm(err[3:])) <= rot_tol_rad:
            return {j["name"]: float(math.degrees(v)) for j, v in zip(chain["joints"], q)}
        J = np.vstack([np.cross(axes, p - origins).T, axes.T])
        dq = J.T @ np.linalg.solve(J @ J.T + (lam * lam) * eye6, err)
        nrm = float(np.linalg.norm(dq))
        if nrm > 0.28:
            dq *= 0.28 / nrm
        q = np.clip(q + dq, low + margin, high - margin)

    axes, origins, R, p = _joint_frames_local(chain, q)
    p_err = float(np.linalg.norm(p_d - p))
    r_err = float(np.linalg.norm(_rot_vec(R_d @ R.T)))
    raise ValueError(
        f"Kawasaki RS080N IK failed to converge for world target {target_world_xyz}: "
        f"pos_err={p_err*1000:.2f}mm, rot_err={math.degrees(r_err):.3f}deg"
    )


def line_z_rs080n(
    chain: Dict,
    xy_world: Tuple[float, float],
    z_start_m: float,
    z_end_m: float,
    *,
    base_xyz: Tuple[float, float, float],
    base_yaw_deg: float = 180.0,
    step_m: float = 0.025,
    q_seed_deg: Optional[Dict[str, float]] = None,
) -> List[Dict[str, float]]:
    """Generate a straight vertical (`world Z`) Cartesian joint path with continuous warm-started IK."""
    dist = abs(float(z_end_m) - float(z_start_m))
    n_steps = max(2, int(math.ceil(dist / max(0.005, float(step_m)))) + 1)
    zs = np.linspace(float(z_start_m), float(z_end_m), n_steps)
    path: List[Dict[str, float]] = []
    seed = q_seed_deg
    for z_val in zs:
        sol = ik_down_rs080n(
            chain,
            (float(xy_world[0]), float(xy_world[1]), float(z_val)),
            base_xyz=base_xyz,
            base_yaw_deg=base_yaw_deg,
            q0_deg=seed,
        )
        path.append(sol)
        seed = sol
    return path


@dataclass
class LidPhaseSegment:
    name: str
    duration_sec: float
    lid_grasped: bool
    seals_overpack_on_end: bool
    times_sec: np.ndarray
    joints_deg: np.ndarray  # shape (N, 6) in KAWASAKI_JOINT_NAMES order


@dataclass
class KawasakiLidTrajectoryPlan:
    fastening_mode: str
    lid_magazine_xy: Tuple[float, float]
    overpack_load_xy: Tuple[float, float]
    lid_pick_z_m: float
    lid_seat_z_m: float
    tool_plus_lid_mass_kg: float
    segments: List[LidPhaseSegment] = field(default_factory=list)

    @property
    def total_duration_sec(self) -> float:
        return float(sum(s.duration_sec for s in self.segments))


def _q_to_arr(q_deg: Dict[str, float]) -> np.ndarray:
    return np.array([float(q_deg[n]) for n in KAWASAKI_JOINT_NAMES], dtype=float)


def _smoothstep_seg(
    name: str,
    q_from: np.ndarray,
    q_to: np.ndarray,
    duration_sec: float,
    *,
    lid_grasped: bool,
    seals_overpack_on_end: bool = False,
    samples: int = 36,
) -> LidPhaseSegment:
    dur = max(0.05, float(duration_sec))
    n = max(2, int(samples))
    ts = np.linspace(0.0, dur, n)
    s = ts / dur
    u = 3.0 * s * s - 2.0 * s * s * s
    qs = q_from[None, :] + u[:, None] * (q_to - q_from)[None, :]
    return LidPhaseSegment(
        name=name,
        duration_sec=dur,
        lid_grasped=lid_grasped,
        seals_overpack_on_end=seals_overpack_on_end,
        times_sec=ts,
        joints_deg=qs,
    )


def _hold_seg(
    name: str,
    q_hold: np.ndarray,
    duration_sec: float,
    *,
    lid_grasped: bool,
    seals_overpack_on_end: bool = False,
) -> LidPhaseSegment:
    dur = max(0.05, float(duration_sec))
    return LidPhaseSegment(
        name=name,
        duration_sec=dur,
        lid_grasped=lid_grasped,
        seals_overpack_on_end=seals_overpack_on_end,
        times_sec=np.array([0.0, dur], dtype=float),
        joints_deg=np.vstack([q_hold, q_hold]),
    )


def _vertical_line_seg(
    chain: Dict,
    name: str,
    path_dicts: List[Dict[str, float]],
    base_xyz: Tuple[float, float, float],
    base_yaw_deg: float,
    speed_fn: Callable[[float], float],
    *,
    lid_grasped: bool,
) -> LidPhaseSegment:
    qs = np.array([_q_to_arr(q) for q in path_dicts], dtype=float)
    zs = np.array(
        [float(fk_rs080n(chain, q, base_xyz=base_xyz, base_yaw_deg=base_yaw_deg)[2, 3]) for q in path_dicts],
        dtype=float,
    )
    ts = [0.0]
    for i in range(len(zs) - 1):
        dz = abs(float(zs[i + 1] - zs[i]))
        spd = max(0.01, float(speed_fn(0.5 * float(zs[i] + zs[i + 1]))))
        ts.append(ts[-1] + max(1e-3, dz / spd))
    if ts[-1] < 0.05:
        ts[-1] = 0.05
    return LidPhaseSegment(
        name=name,
        duration_sec=float(ts[-1]),
        lid_grasped=lid_grasped,
        seals_overpack_on_end=False,
        times_sec=np.array(ts, dtype=float),
        joints_deg=qs,
    )


class KawasakiLidPlanner:
    """Pure-Python trajectory & payload validator for `ARM #3` (`Kawasaki RS080N` Hot Cell Lid Robot)."""

    RATED_PAYLOAD_KG: float = 80.0
    DESIGN_USAGE_LIMIT_PCT: float = 80.0       # Max 64.0 kg continuous nuclear duty budget
    RATED_J5_WRIST_TORQUE_NM: float = 392.0   # Kawasaki RS080N J4/J5 wrist torque spec

    def __init__(self, facility_cfg: Dict):
        self.cfg = facility_cfg
        self.chain = load_rs080n_chain()
        c3 = facility_cfg["cells"]["kawasaki_3_lid_sealer"]
        hc = facility_cfg["enclosures"]["overpack_hot_cell"]

        self.base_xyz: Tuple[float, float, float] = (
            float(c3["base_xyz"][0]),
            float(c3["base_xyz"][1]),
            float(c3["base_xyz"][2]),
        )
        self.base_yaw_deg: float = float(c3.get("yaw_deg", 180.0))
        self.reach_m: float = float(c3.get("reach_m", 2.10))
        self.fastening_mode: str = str(c3.get("fastening_mode", "LEVER_LOCK_BAND")).upper()
        if self.fastening_mode not in FASTENING_MODES:
            self.fastening_mode = "LEVER_LOCK_BAND"

        self.lid_magazine_xy: Tuple[float, float] = tuple(map(float, hc["lid_magazine_xy"]))
        self.overpack_load_xy: Tuple[float, float] = tuple(map(float, hc["overpack_load_xy"]))

        # Safe NE home pose: parked straight toward NE Lid Magazine (`joint1 = +90 deg`), completely clear of OverpackLoad!
        self.home_q_dict: Dict[str, float] = ik_down_rs080n(
            self.chain,
            (self.lid_magazine_xy[0], self.lid_magazine_xy[1], SAFE_LID_TRANSFER_Z_WORLD_M),
            base_xyz=self.base_xyz,
            base_yaw_deg=self.base_yaw_deg,
        )
        self.home_q_arr: np.ndarray = _q_to_arr(self.home_q_dict)

    def validate_lid_tool_payload(
        self,
        tool_mass_kg: float = MODULAR_ADAPTER_MASS_KG,
        lid_mass_kg: float = OVERPACK_LID_MASS_KG,
        com_offset_from_j5_m: float = 0.28,
    ) -> Tuple[bool, str, Dict]:
        """Verify combined fastening head + 6.0 kg 320L lid stays within 80% of RS080N's 80 kg / 392 N*m envelope."""
        total_kg = float(tool_mass_kg) + float(lid_mass_kg)
        if total_kg <= 0.0:
            return (False, f"INVALID_MASS({total_kg:.1f}kg)", {})
        mass_pct = (total_kg / self.RATED_PAYLOAD_KG) * 100.0
        j5_moment_nm = total_kg * 9.80665 * float(com_offset_from_j5_m)
        moment_pct = (j5_moment_nm / self.RATED_J5_WRIST_TORQUE_NM) * 100.0
        worst_pct = max(mass_pct, moment_pct)
        report = {
            "tool_mass_kg": round(float(tool_mass_kg), 2),
            "lid_mass_kg": round(float(lid_mass_kg), 2),
            "total_mass_kg": round(total_kg, 2),
            "mass_usage_pct": round(mass_pct, 2),
            "j5_moment_nm": round(j5_moment_nm, 2),
            "j5_moment_usage_pct": round(moment_pct, 2),
            "worst_pct": round(worst_pct, 2),
        }
        if worst_pct > self.DESIGN_USAGE_LIMIT_PCT:
            return (
                False,
                f"RS080N_PAYLOAD_OVER_80PCT_LIMIT(worst={worst_pct:.1f}%>{self.DESIGN_USAGE_LIMIT_PCT:.0f}%)",
                report,
            )
        return (True, "OK", report)

    @staticmethod
    def lid_stack_top_z_m(remaining_lids: int = 6) -> float:
        slot = max(1, min(6, int(remaining_lids)))
        return float(LID_MAGAZINE_BASE_TOP_Z_M + slot * LID_MAGAZINE_PITCH_Z_M)

    def plan_lid_pick_and_seal(
        self,
        *,
        remaining_lids: int = 6,
        overpack_roller_z_m: float = 0.25,
        overpack_pallet_height_m: float = 0.15,
        overpack_closed_height_m: float = 0.955,
        fastening_mode: Optional[str] = None,
        tool_mass_kg: Optional[float] = None,
        transfer_sec: float = 3.2,
    ) -> KawasakiLidTrajectoryPlan:
        """Plan full `ARM #3` cycle: Lid Pickup -> High Swing -> Vertical Lid Seat -> Modular Fastening -> NE Home."""
        mode = str(fastening_mode or self.fastening_mode).upper()
        if mode not in FASTENING_MODES:
            raise ValueError(f"Unsupported fastening_mode {mode!r}; expected one of {FASTENING_MODES}")

        eff_tool_mass = float(tool_mass_kg) if tool_mass_kg is not None else float(FASTENING_TOOL_MASS_KG.get(mode, MODULAR_ADAPTER_MASS_KG))
        ok, reason, rep = self.validate_lid_tool_payload(tool_mass_kg=eff_tool_mass)
        if not ok:
            raise ValueError(f"Kawasaki RS080N payload check rejected cycle: {reason}")

        z_pick = self.lid_stack_top_z_m(remaining_lids)
        z_high = SAFE_LID_TRANSFER_Z_WORLD_M
        z_seat = float(overpack_roller_z_m) + float(overpack_pallet_height_m) + float(overpack_closed_height_m)

        # 1) Vertical descent into NE Lid Magazine (between +-0.42m alignment posts)
        down_pick = line_z_rs080n(
            self.chain,
            self.lid_magazine_xy,
            z_high,
            z_pick,
            base_xyz=self.base_xyz,
            base_yaw_deg=self.base_yaw_deg,
            q_seed_deg=self.home_q_dict,
        )
        # 2) Vertical lift clear of 1.30m magazine guide posts
        up_pick = list(reversed(down_pick))

        # 3) Approach & precision vertical seating onto 320L Overpack at `OverpackLoad`
        q_op_high = ik_down_rs080n(
            self.chain,
            (self.overpack_load_xy[0], self.overpack_load_xy[1], z_high),
            base_xyz=self.base_xyz,
            base_yaw_deg=self.base_yaw_deg,
        )
        down_seat = line_z_rs080n(
            self.chain,
            self.overpack_load_xy,
            z_high,
            z_seat,
            base_xyz=self.base_xyz,
            base_yaw_deg=self.base_yaw_deg,
            q_seed_deg=q_op_high,
        )
        up_retract = list(reversed(down_seat))

        q_pick_bot = _q_to_arr(down_pick[-1])
        q_pick_top = _q_to_arr(up_pick[-1])
        q_op_top = _q_to_arr(down_seat[0])
        q_op_seat = _q_to_arr(down_seat[-1])

        slow_zone_z = z_seat + 0.055  # Final 55 mm gasket seating at 0.045 m/s (zero drop / bounce)

        if mode == "LEVER_LOCK_BAND":
            # Physically authentic Boltless 3-Jaw Rim-Clamping Spider + Over-Center Toggle Lever-Lock V-Band Ring:
            #   1) Press center hold-down platen (-6 mm, 1,100 N) onto lid gasket & ease 3 rim hooks (0.60s)
            #   2) Tangential Cam-Lever Closer Arm sweeps across V-band clevis, folding Toggle Lever 105 -> 0 deg (1.30s)
            #   3) Snap spring safety keeper latch, verify 4,200 N V-band hoop tension, retract closer arm & open 3 jaws (0.65s)
            q_press_dict = ik_down_rs080n(
                self.chain,
                (self.overpack_load_xy[0], self.overpack_load_xy[1], z_seat - 0.006),
                base_xyz=self.base_xyz,
                base_yaw_deg=self.base_yaw_deg,
                q0_deg=down_seat[-1],
            )
            q_press = _q_to_arr(q_press_dict)
            # Subtle +6 deg J6 follow-through while tangential lever actuator arm folds the over-center toggle lever flush
            q_lever_sweep = q_press.copy()
            q_lever_sweep[5] = max(-350.0, min(350.0, float(q_press[5]) + 6.0))
            fasten_segments: List[LidPhaseSegment] = [
                _smoothstep_seg("FASTEN_LEVER_HOLD_DOWN_PRESS", q_op_seat, q_press, 0.60, lid_grasped=False),
                _smoothstep_seg("FASTEN_LEVER_OVER_CENTER_CLOSE", q_press, q_lever_sweep, 1.30, lid_grasped=False),
                _smoothstep_seg(
                    "FASTEN_LEVER_LATCH_VERIFY_OPEN_JAWS",
                    q_lever_sweep,
                    q_op_seat,
                    0.65,
                    lid_grasped=False,
                    seals_overpack_on_end=True,
                ),
            ]
            post_fasten_segments: List[LidPhaseSegment] = [
                _vertical_line_seg(
                    self.chain,
                    "RETRACT_ABOVE_SEALED_OVERPACK",
                    up_retract,
                    self.base_xyz,
                    self.base_yaw_deg,
                    lambda _z: 0.24,
                    lid_grasped=False,
                ),
                _smoothstep_seg("RETURN_NE_SAFE_HOME", q_op_top, self.home_q_arr, 2.20, lid_grasped=False),
            ]
        elif mode == "BAYONET_LOCK_BOLT":
            # Real Hot-Cell Bayonet / Breech-Lock Twist (25 deg) + 2x Anti-Rotation Safety Lock-Bolts (SE & NW):
            #   1) Align wrist to -25 deg lug entry phase at Z_seat
            #   2) Apply -8 mm axial EPDM/metal O-ring gasket preload (1,200 N)
            #   3) Twist J6 by +25.0 deg under preload -> 6 bayonet lugs cam-lock under breech collar (95 Nm)
            #   4) Release lid lifter, lift +145 mm, transit & torque Safety Lock-Bolt #1 (SE, -45 deg, 45 Nm)
            #   5) Transit across lid & torque Safety Lock-Bolt #2 (NW, +135 deg, 45 Nm) -> verify & seal!
            q_preload_dict = ik_down_rs080n(
                self.chain,
                (self.overpack_load_xy[0], self.overpack_load_xy[1], z_seat - BAYONET_GASKET_PRELOAD_M),
                base_xyz=self.base_xyz,
                base_yaw_deg=self.base_yaw_deg,
                q0_deg=down_seat[-1],
            )
            q_preload = _q_to_arr(q_preload_dict)
            base_j6 = float(q_op_seat[5])
            j6_entry = max(-345.0, min(320.0, base_j6 - BAYONET_TWIST_ANGLE_DEG))
            j6_locked = j6_entry + BAYONET_TWIST_ANGLE_DEG

            q_seat_entry = q_op_seat.copy()
            q_seat_entry[5] = j6_entry
            q_preload_entry = q_preload.copy()
            q_preload_entry[5] = j6_entry
            q_preload_locked = q_preload.copy()
            q_preload_locked[5] = j6_locked

            z_bolt_hover = z_seat + 0.145
            z_bolt_engage = z_seat + 0.030
            q_center_hover = _q_to_arr(
                ik_down_rs080n(
                    self.chain,
                    (self.overpack_load_xy[0], self.overpack_load_xy[1], z_bolt_hover),
                    base_xyz=self.base_xyz,
                    base_yaw_deg=self.base_yaw_deg,
                    q0_deg=q_preload_dict,
                )
            )
            q_center_hover[5] = j6_locked

            def _bolt_qs(ang_deg: float, seed_arr: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
                rad = math.radians(ang_deg)
                bx = self.overpack_load_xy[0] + BAYONET_LOCK_BOLT_RADIUS_M * math.cos(rad)
                by = self.overpack_load_xy[1] + BAYONET_LOCK_BOLT_RADIUS_M * math.sin(rad)
                seed_d = {n: float(v) for n, v in zip(KAWASAKI_JOINT_NAMES, seed_arr)}
                qh_d = ik_down_rs080n(
                    self.chain, (bx, by, z_bolt_hover), base_xyz=self.base_xyz, base_yaw_deg=self.base_yaw_deg, q0_deg=seed_d
                )
                qb_d = ik_down_rs080n(
                    self.chain, (bx, by, z_bolt_engage), base_xyz=self.base_xyz, base_yaw_deg=self.base_yaw_deg, q0_deg=qh_d
                )
                qh = _q_to_arr(qh_d)
                qb = _q_to_arr(qb_d)
                # Spin nutrunner J6 safely by +/-180 deg inside [-350, +350] limits
                spin_dir = 1.0 if (float(qb[5]) + 180.0) <= 350.0 else -1.0
                qb_spun = qb.copy()
                qb_spun[5] = float(qb[5]) + spin_dir * 180.0
                qh_out = qh.copy()
                qh_out[5] = qb_spun[5]
                return qh, qb, qb_spun, qh_out

            qb1_h, qb1_down, qb1_spun, qb1_h_out = _bolt_qs(BAYONET_LOCK_BOLT_ANGLES_DEG[0], q_center_hover)
            qb2_h, qb2_down, qb2_spun, qb2_h_out = _bolt_qs(BAYONET_LOCK_BOLT_ANGLES_DEG[1], qb1_h_out)

            fasten_segments: List[LidPhaseSegment] = [
                _smoothstep_seg("FASTEN_BAYONET_LUG_ALIGN", q_op_seat, q_seat_entry, 0.55, lid_grasped=True),
                _smoothstep_seg("FASTEN_BAYONET_PRELOAD", q_seat_entry, q_preload_entry, 0.60, lid_grasped=True),
                _smoothstep_seg("FASTEN_BAYONET_TWIST_LOCK", q_preload_entry, q_preload_locked, 1.35, lid_grasped=True),
                _smoothstep_seg("FASTEN_BAYONET_RELEASE_LIFT", q_preload_locked, q_center_hover, 0.45, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT1_APPROACH", q_center_hover, qb1_h, 0.80, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT1_DESCEND", qb1_h, qb1_down, 0.45, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT1_TORQUE", qb1_down, qb1_spun, 0.95, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT1_RETRACT", qb1_spun, qb1_h_out, 0.40, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT2_APPROACH", qb1_h_out, qb2_h, 0.90, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT2_DESCEND", qb2_h, qb2_down, 0.45, lid_grasped=False),
                _smoothstep_seg("FASTEN_BOLT2_TORQUE", qb2_down, qb2_spun, 0.95, lid_grasped=False),
                _smoothstep_seg(
                    "FASTEN_BOLT2_VERIFY_RETRACT",
                    qb2_spun,
                    qb2_h_out,
                    0.45,
                    lid_grasped=False,
                    seals_overpack_on_end=True,
                ),
            ]
            post_fasten_segments: List[LidPhaseSegment] = [
                _smoothstep_seg("RETRACT_ABOVE_SEALED_OVERPACK", qb2_h_out, q_op_top, 0.90, lid_grasped=False),
                _smoothstep_seg("RETURN_NE_SAFE_HOME", q_op_top, self.home_q_arr, 2.20, lid_grasped=False),
            ]
        elif mode == "D_COLLET_CRIMP":
            q_j6_cw = q_op_seat.copy()
            q_j6_cw[5] = max(-355.0, min(355.0, float(q_op_seat[5]) + 8.0))
            fasten_segments = [
                _hold_seg("FASTEN_D_COLLET_CLOSE", q_op_seat, 0.80, lid_grasped=True),
                _smoothstep_seg("FASTEN_D_COLLET_VERIFY", q_op_seat, q_j6_cw, 0.48, lid_grasped=True),
                _smoothstep_seg("FASTEN_D_COLLET_LOCK", q_j6_cw, q_op_seat, 0.47, lid_grasped=True),
                _hold_seg("FASTEN_D_COLLET_OPEN", q_op_seat, 0.65, lid_grasped=True, seals_overpack_on_end=True),
            ]
            post_fasten_segments = [
                _hold_seg("RELEASE_LID_PICKUP_PAD", q_op_seat, 0.35, lid_grasped=False),
                _vertical_line_seg(
                    self.chain,
                    "RETRACT_ABOVE_SEALED_OVERPACK",
                    up_retract,
                    self.base_xyz,
                    self.base_yaw_deg,
                    lambda _z: 0.24,
                    lid_grasped=False,
                ),
                _smoothstep_seg("RETURN_NE_SAFE_HOME", q_op_top, self.home_q_arr, 2.40, lid_grasped=False),
            ]
        else:
            fasten_seg_name = (
                "FASTEN_PLACEHOLDER_HOLD" if mode == "PLACEHOLDER_HOLD" else f"FASTEN_{mode}"
            )
            fasten_dwell_sec = 1.20 if mode == "PLACEHOLDER_HOLD" else 2.20
            fasten_segments = [
                _hold_seg(fasten_seg_name, q_op_seat, fasten_dwell_sec, lid_grasped=True, seals_overpack_on_end=True),
            ]
            post_fasten_segments = [
                _hold_seg("RELEASE_LID_PICKUP_PAD", q_op_seat, 0.35, lid_grasped=False),
                _vertical_line_seg(
                    self.chain,
                    "RETRACT_ABOVE_SEALED_OVERPACK",
                    up_retract,
                    self.base_xyz,
                    self.base_yaw_deg,
                    lambda _z: 0.24,
                    lid_grasped=False,
                ),
                _smoothstep_seg("RETURN_NE_SAFE_HOME", q_op_top, self.home_q_arr, 2.40, lid_grasped=False),
            ]

        segments: List[LidPhaseSegment] = [
            _smoothstep_seg("ALIGN_LID_MAGAZINE_HIGH", self.home_q_arr, q_pick_top, 0.45, lid_grasped=False),
            _vertical_line_seg(
                self.chain,
                "DESCEND_LID_MAGAZINE",
                down_pick,
                self.base_xyz,
                self.base_yaw_deg,
                lambda z: 0.06 if z <= (z_pick + 0.05) else 0.22,
                lid_grasped=False,
            ),
            _hold_seg("ENGAGE_LID_PICKUP_PAD", q_pick_bot, 0.55, lid_grasped=True),
            _vertical_line_seg(
                self.chain,
                "LIFT_LID_CLEAR_POSTS",
                up_pick,
                self.base_xyz,
                self.base_yaw_deg,
                lambda _z: 0.22,
                lid_grasped=True,
            ),
            _smoothstep_seg("SWING_LID_TO_OVERPACK", q_pick_top, q_op_top, transfer_sec, lid_grasped=True),
            _vertical_line_seg(
                self.chain,
                "DESCEND_SEAT_LID_ON_OVERPACK",
                down_seat,
                self.base_xyz,
                self.base_yaw_deg,
                lambda z: 0.045 if z <= slow_zone_z else 0.18,
                lid_grasped=True,
            ),
            *fasten_segments,
            *post_fasten_segments,
        ]

        return KawasakiLidTrajectoryPlan(
            fastening_mode=mode,
            lid_magazine_xy=self.lid_magazine_xy,
            overpack_load_xy=self.overpack_load_xy,
            lid_pick_z_m=z_pick,
            lid_seat_z_m=z_seat,
            tool_plus_lid_mass_kg=rep["total_mass_kg"],
            segments=segments,
        )


class KawasakiLidExecutor:
    """Deterministic `ARM #3` executor enforcing mutual `ARM #2 <-> ARM #3` Hot Cell Zone Interlock."""

    def __init__(self, home_q_deg: Optional[np.ndarray] = None):
        self.active_plan: Optional[KawasakiLidTrajectoryPlan] = None
        self.seg_idx: int = 0
        self.seg_elapsed: float = 0.0
        self.current_q_deg: np.ndarray = (
            home_q_deg.copy() if home_q_deg is not None else np.array([90.0, 19.6, -58.9, 0.0, -101.5, -180.0])
        )
        self.lid_grasped: bool = False
        self.overpack_lid_seated: bool = False
        self.overpack_lid_sealed: bool = False
        # Boltless 3-Jaw Rim-Clamping Spider + Over-Center Toggle Lever-Lock V-Band telemetry
        self.rim_jaw_stroke: float = 0.0           # 0.0 = open (R=0.415m), 1.0 = clamped under V-band rim (R=0.352m)
        self.hold_down_force_n: float = 0.0        # Center spring platen gasket press force (1,100 N)
        self.toggle_lever_angle_deg: float = LEVER_OPEN_ANGLE_DEG  # 105 deg = open -> 0 deg = folded flush against V-band
        self.lever_actuator_stroke: float = 0.0    # 0.0 = retracted -> 1.0 = full tangential close sweep
        self.band_hoop_tension_n: float = 0.0      # V-band hoop clamping tension (4,200 N locked)
        self.lever_latch_verified: bool = False
        # Optional Bayonet / Collet telemetry
        self.bayonet_twist_deg: float = 0.0
        self.bayonet_preload_n: float = 0.0
        self.bayonet_torque_nm: float = 0.0
        self.lock_bolt_1_progress: float = 0.0
        self.lock_bolt_1_nm: float = 0.0
        self.lock_bolt_2_progress: float = 0.0
        self.lock_bolt_2_nm: float = 0.0
        self.bayonet_lock_verified: bool = False
        self.nutrunner_spindle_extended: bool = False
        # Optional legacy Option D collet telemetry
        self.collet_jaw_stroke: float = 0.0
        self.collet_pressure_bar: float = 0.0
        self.collet_lock_verified: bool = False
        self.paused_reason: str = ""
        self.completed_count: int = 0

    @property
    def is_busy(self) -> bool:
        return self.active_plan is not None

    @property
    def current_phase(self) -> str:
        if self.active_plan is None:
            return "IDLE_NE_SAFE"
        if self.paused_reason:
            return f"PAUSED:{self.paused_reason}"
        return self.active_plan.segments[self.seg_idx].name

    def start_plan(self, plan: KawasakiLidTrajectoryPlan) -> None:
        self.active_plan = plan
        self.seg_idx = 0
        self.seg_elapsed = 0.0
        self.lid_grasped = False
        self.overpack_lid_seated = False
        self.overpack_lid_sealed = False
        self.rim_jaw_stroke = 0.0
        self.hold_down_force_n = 0.0
        self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
        self.lever_actuator_stroke = 0.0
        self.band_hoop_tension_n = 0.0
        self.lever_latch_verified = False
        self.bayonet_twist_deg = 0.0
        self.bayonet_preload_n = 0.0
        self.bayonet_torque_nm = 0.0
        self.lock_bolt_1_progress = 0.0
        self.lock_bolt_1_nm = 0.0
        self.lock_bolt_2_progress = 0.0
        self.lock_bolt_2_nm = 0.0
        self.bayonet_lock_verified = False
        self.nutrunner_spindle_extended = False
        self.collet_jaw_stroke = 0.0
        self.collet_pressure_bar = 0.0
        self.collet_lock_verified = False
        self.paused_reason = ""

    def step(
        self,
        dt: float,
        *,
        estop_active: bool = False,
        arm2_in_shared_zone: bool = False,
        hotcell_containment_breach: bool = False,
    ) -> Tuple[np.ndarray, bool, bool]:
        """Advance `ARM #3` by `dt` s. Returns `(q6_deg, lid_grasped, is_moving)`."""
        if estop_active:
            self.paused_reason = "GLOBAL_ESTOP_HOLD"
            return (self.current_q_deg.copy(), self.lid_grasped, False)

        if self.active_plan is None:
            self.paused_reason = ""
            return (self.current_q_deg.copy(), False, False)

        if arm2_in_shared_zone:
            self.paused_reason = "ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK"
            return (self.current_q_deg.copy(), self.lid_grasped, False)

        if hotcell_containment_breach:
            self.paused_reason = "HOTCELL_NEGATIVE_PRESSURE_INTERLOCK"
            return (self.current_q_deg.copy(), self.lid_grasped, False)

        self.paused_reason = ""
        seg = self.active_plan.segments[self.seg_idx]
        self.lid_grasped = seg.lid_grasped

        self.seg_elapsed += max(0.0, float(dt))
        while self.active_plan is not None and self.seg_elapsed >= seg.duration_sec:
            overflow = self.seg_elapsed - seg.duration_sec
            self.current_q_deg = seg.joints_deg[-1].copy()
            if seg.seals_overpack_on_end:
                self.overpack_lid_seated = True
                self.overpack_lid_sealed = True
            self.seg_idx += 1
            if self.seg_idx >= len(self.active_plan.segments):
                self.lid_grasped = False
                self.completed_count += 1
                self.active_plan = None
                return (self.current_q_deg.copy(), False, False)
            seg = self.active_plan.segments[self.seg_idx]
            self.lid_grasped = seg.lid_grasped
            self.seg_elapsed = overflow

        ts = seg.times_sec
        qs = seg.joints_deg
        t = min(max(0.0, self.seg_elapsed), float(ts[-1]))
        i = min(max(int(np.searchsorted(ts, t, side="right")) - 1, 0), len(ts) - 2)
        span = float(ts[i + 1] - ts[i])
        f = (t - float(ts[i])) / span if span > 1e-9 else 1.0
        self.current_q_deg = qs[i] + (qs[i + 1] - qs[i]) * f
        # Update Boltless 3-Jaw Rim Clamp + Over-Center Lever-Lock V-Band (and optional Bayonet/Collet) telemetry
        seg_frac = min(1.0, max(0.0, self.seg_elapsed / max(1e-6, seg.duration_sec)))
        if seg.name in ("ALIGN_LID_MAGAZINE_HIGH", "DESCEND_LID_MAGAZINE"):
            self.rim_jaw_stroke = 0.0
            self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
            self.lever_actuator_stroke = 0.0
        elif seg.name == "ENGAGE_LID_PICKUP_PAD":
            self.rim_jaw_stroke = seg_frac
            self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
            self.lever_actuator_stroke = 0.0
        elif seg.name in ("LIFT_LID_CLEAR_POSTS", "SWING_LID_TO_OVERPACK", "DESCEND_SEAT_LID_ON_OVERPACK"):
            self.rim_jaw_stroke = 1.0
            self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
            self.lever_actuator_stroke = 0.0
        elif seg.name == "FASTEN_LEVER_HOLD_DOWN_PRESS":
            self.overpack_lid_seated = True
            # Center platen presses lid gasket down (1,100 N) while 3 rim hooks ease slightly so V-band can cinch
            self.hold_down_force_n = LEVER_HOLD_DOWN_FORCE_N * seg_frac
            self.rim_jaw_stroke = 1.0 - 0.65 * seg_frac
            self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
            self.lever_actuator_stroke = 0.15 * seg_frac
        elif seg.name == "FASTEN_LEVER_OVER_CENTER_CLOSE":
            self.overpack_lid_seated = True
            self.hold_down_force_n = LEVER_HOLD_DOWN_FORCE_N
            self.rim_jaw_stroke = 0.35
            # Smooth over-center cam curve: folds toggle lever from 105 deg (OPEN) -> 0 deg (FLUSH LOCKED)
            s_cam = seg_frac * seg_frac * (3.0 - 2.0 * seg_frac)
            self.lever_actuator_stroke = 0.15 + 0.85 * s_cam
            self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG * (1.0 - s_cam)
            self.band_hoop_tension_n = LEVER_BAND_HOOP_TENSION_N * (s_cam ** 1.2)
        elif seg.name == "FASTEN_LEVER_LATCH_VERIFY_OPEN_JAWS":
            self.overpack_lid_seated = True
            self.toggle_lever_angle_deg = 0.0
            self.band_hoop_tension_n = LEVER_BAND_HOOP_TENSION_N
            self.lever_latch_verified = True
            self.hold_down_force_n = LEVER_HOLD_DOWN_FORCE_N * (1.0 - seg_frac)
            self.lever_actuator_stroke = 1.0 - seg_frac
            self.rim_jaw_stroke = 0.35 * (1.0 - seg_frac)
        elif seg.name in ("RETRACT_ABOVE_SEALED_OVERPACK", "RETURN_NE_SAFE_HOME"):
            self.rim_jaw_stroke = 0.0
            self.lever_actuator_stroke = 0.0
            self.hold_down_force_n = 0.0
        elif seg.name == "FASTEN_BAYONET_LUG_ALIGN":
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = 0.0
            self.bayonet_preload_n = 0.0
            self.bayonet_torque_nm = 0.0
            self.nutrunner_spindle_extended = False
        elif seg.name == "FASTEN_BAYONET_PRELOAD":
            self.overpack_lid_seated = True
            self.bayonet_preload_n = BAYONET_PRELOAD_FORCE_N * seg_frac
            self.nutrunner_spindle_extended = False
        elif seg.name == "FASTEN_BAYONET_TWIST_LOCK":
            self.overpack_lid_seated = True
            self.bayonet_preload_n = BAYONET_PRELOAD_FORCE_N
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG * seg_frac
            self.bayonet_torque_nm = BAYONET_NOMINAL_TORQUE_NM * (seg_frac ** 1.35)
            self.nutrunner_spindle_extended = False
        elif seg.name == "FASTEN_BAYONET_RELEASE_LIFT":
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.bayonet_preload_n = BAYONET_PRELOAD_FORCE_N * (1.0 - seg_frac)
            self.bayonet_torque_nm = 0.0
            self.nutrunner_spindle_extended = seg_frac >= 0.4
        elif seg.name in ("FASTEN_BOLT1_APPROACH", "FASTEN_BOLT1_DESCEND"):
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.nutrunner_spindle_extended = True
        elif seg.name == "FASTEN_BOLT1_TORQUE":
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.nutrunner_spindle_extended = True
            self.lock_bolt_1_progress = seg_frac
            self.lock_bolt_1_nm = BAYONET_LOCK_BOLT_TORQUE_NM * seg_frac
        elif seg.name in ("FASTEN_BOLT1_RETRACT", "FASTEN_BOLT2_APPROACH", "FASTEN_BOLT2_DESCEND"):
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.lock_bolt_1_progress = 1.0
            self.lock_bolt_1_nm = BAYONET_LOCK_BOLT_TORQUE_NM
            self.nutrunner_spindle_extended = True
        elif seg.name == "FASTEN_BOLT2_TORQUE":
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.lock_bolt_1_progress = 1.0
            self.lock_bolt_1_nm = BAYONET_LOCK_BOLT_TORQUE_NM
            self.nutrunner_spindle_extended = True
            self.lock_bolt_2_progress = seg_frac
            self.lock_bolt_2_nm = BAYONET_LOCK_BOLT_TORQUE_NM * seg_frac
        elif seg.name == "FASTEN_BOLT2_VERIFY_RETRACT":
            self.overpack_lid_seated = True
            self.bayonet_twist_deg = BAYONET_TWIST_ANGLE_DEG
            self.lock_bolt_1_progress = 1.0
            self.lock_bolt_1_nm = BAYONET_LOCK_BOLT_TORQUE_NM
            self.lock_bolt_2_progress = 1.0
            self.lock_bolt_2_nm = BAYONET_LOCK_BOLT_TORQUE_NM
            self.bayonet_lock_verified = True
            self.nutrunner_spindle_extended = seg_frac < 0.7
        elif seg.name == "FASTEN_D_COLLET_CLOSE":
            self.overpack_lid_seated = True
            self.collet_jaw_stroke = seg_frac
            self.collet_pressure_bar = COLLET_NOMINAL_PRESSURE_BAR * seg_frac
        elif seg.name in ("FASTEN_D_COLLET_VERIFY", "FASTEN_D_COLLET_LOCK"):
            self.overpack_lid_seated = True
            self.collet_jaw_stroke = 1.0
            self.collet_pressure_bar = COLLET_NOMINAL_PRESSURE_BAR
            if seg.name == "FASTEN_D_COLLET_LOCK":
                self.collet_lock_verified = True
        elif seg.name == "FASTEN_D_COLLET_OPEN":
            self.collet_jaw_stroke = 1.0 - seg_frac
            self.collet_pressure_bar = COLLET_NOMINAL_PRESSURE_BAR * (1.0 - seg_frac)
        else:
            self.collet_jaw_stroke = 0.0
            self.collet_pressure_bar = 0.0
            self.nutrunner_spindle_extended = False

        is_moving = len(qs) > 2 or not np.allclose(qs[0], qs[-1])
        return (self.current_q_deg.copy(), self.lid_grasped, is_moving)

    def get_status_dict(self) -> Dict:
        return {
            "arm_id": "arm_3",
            "model": "Kawasaki_RS080N",
            "phase": self.current_phase,
            "busy": self.is_busy,
            "fastening_mode": self.active_plan.fastening_mode if self.active_plan else "LEVER_LOCK_BAND",
            "lid_grasped": self.lid_grasped,
            "overpack_lid_seated": self.overpack_lid_seated,
            "overpack_lid_sealed": self.overpack_lid_sealed,
            "rim_jaw_stroke": round(float(self.rim_jaw_stroke), 3),
            "hold_down_force_n": round(float(self.hold_down_force_n), 1),
            "toggle_lever_angle_deg": round(float(self.toggle_lever_angle_deg), 1),
            "band_hoop_tension_n": round(float(self.band_hoop_tension_n), 1),
            "lever_latch_verified": self.lever_latch_verified,
            "bayonet_twist_deg": round(float(self.bayonet_twist_deg), 2),
            "bayonet_preload_n": round(float(self.bayonet_preload_n), 1),
            "bayonet_torque_nm": round(float(self.bayonet_torque_nm), 1),
            "lock_bolt_1_nm": round(float(self.lock_bolt_1_nm), 1),
            "lock_bolt_2_nm": round(float(self.lock_bolt_2_nm), 1),
            "bayonet_lock_verified": self.bayonet_lock_verified,
            "collet_jaw_stroke": round(float(self.collet_jaw_stroke), 3),
            "collet_pressure_bar": round(float(self.collet_pressure_bar), 1),
            "collet_lock_verified": self.collet_lock_verified,
            "joints_deg": {n: round(float(v), 2) for n, v in zip(KAWASAKI_JOINT_NAMES, self.current_q_deg)},
            "paused_reason": self.paused_reason,
            "completed_count": self.completed_count,
        }


class KawasakiLidRig:
    """Live Isaac Sim 5.1 Articulation Controller for `ARM #3` (`Kawasaki RS080N` + Modular Lid Tool Adapter)."""

    def __init__(
        self,
        world,
        stage,
        facility_cfg: Dict,
        *,
        prim_path: str = DEFAULT_ARM3_PRIM_PATH,
        enable_arm3: bool = True,
    ):
        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.prim_path = prim_path
        self.enable_arm3 = bool(enable_arm3)
        self.planner = KawasakiLidPlanner(facility_cfg)
        self.executor = KawasakiLidExecutor(home_q_deg=self.planner.home_q_arr)

        self.art = None
        self._ctrl = None
        self._dof_indices: List[int] = []
        self._prev_full: Optional[np.ndarray] = None
        self._carried_lid_prim_path = f"{prim_path}/link6/ModularLidToolAdapter/CarriedOverpackLid"
        self._rim_jaw_ops: List[Tuple[float, float, object]] = []
        self._lever_pusher_rot_op = None
        self._seated_lever_rot_op = None
        self._keeper_clip_op = None
        self._status_led_shader = None
        self._last_anim_key: Tuple = ()
        self._remaining_magazine_lids: int = 6
        self._seal_latched_this_cycle: bool = False

        if self.enable_arm3:
            self._spawn_rs080n_and_modular_adapter()

    def _resolve_usd_url(self) -> str:
        local_cache = (
            KAWASAKI_DIR.parent
            / "scene"
            / "assets"
            / "robots"
            / "nvidia_kawasaki"
            / KAWASAKI_USD_REL_PATH
        )
        if local_cache.is_file():
            return str(local_cache)
        try:
            from isaacsim.storage.native import get_assets_root_path

            assets_root = get_assets_root_path()
            if assets_root:
                return assets_root.rstrip("/") + "/" + KAWASAKI_USD_REL_PATH
        except Exception:
            pass
        return KAWASAKI_REMOTE_S3_URL

    def _spawn_rs080n_and_modular_adapter(self) -> None:
        from isaacsim.core.api.objects import FixedCylinder
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

        bx, by, bz = self.planner.base_xyz
        # 0.35 m heavy steel mounting pedestal under Kawasaki RS080N
        if not self.stage.GetPrimAtPath("/World/Facility/TeammateRobots/ARM3_Pedestal").IsValid():
            self.world.scene.add(
                FixedCylinder(
                    "/World/Robots/ARM3_Pedestal",
                    name="arm3_kawasaki_pedestal",
                    position=np.array([bx, by, bz / 2.0]),
                    radius=0.38,
                    height=bz,
                    color=np.array([0.20, 0.22, 0.25]),
                )
            )

        add_reference_to_stage(self._resolve_usd_url(), self.prim_path)
        rprim = self.stage.GetPrimAtPath(self.prim_path)

        # Apply base translation (13.15, 6.45, 0.35) + base yaw (180 deg facing West into Hot Cell)
        half_yaw = math.radians(self.planner.base_yaw_deg) * 0.5
        q_base = Gf.Quatd(math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw))
        q_base_f = Gf.Quatf(float(math.cos(half_yaw)), 0.0, 0.0, float(math.sin(half_yaw)))
        t_attr = rprim.GetAttribute("xformOp:translate")
        o_attr = rprim.GetAttribute("xformOp:orient")
        if t_attr and t_attr.IsValid() and o_attr and o_attr.IsValid():
            t_attr.Set(Gf.Vec3d(bx, by, bz))
            o_attr.Set(q_base)
        else:
            xf = UsdGeom.Xformable(rprim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(bx, by, bz))
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(q_base)

        # Shift world-anchored `root_joint` (`body0 = []`) to match plinth position & 180-deg yaw!
        for p in Usd.PrimRange(rprim):
            if p.IsA(UsdPhysics.Joint):
                j = UsdPhysics.Joint(p)
                if not j.GetBody0Rel().GetTargets():
                    j.CreateLocalPos0Attr().Set(Gf.Vec3f(float(bx), float(by), float(bz)))
                    j.CreateLocalRot0Attr().Set(q_base_f)

        # Strip the tiny built-in OnRobot RG2 2-finger gripper before `world.reset()`
        for rel_name in BUILTIN_RG2_REL_PRIMS:
            gp = self.stage.GetPrimAtPath(f"{self.prim_path}/{rel_name}")
            if gp and gp.IsValid():
                gp.SetActive(False)

        # Build clean modular Lid Handling & Fastening Adapter Plate (`collide=False`) on `link6`
        link6_path = f"{self.prim_path}/link6"
        if self.stage.GetPrimAtPath(link6_path).IsValid():
            ad_root = f"{link6_path}/ModularLidToolAdapter"
            UsdGeom.Xform.Define(self.stage, ad_root)

            def _mat(mpath: str, rgb: Tuple[float, float, float], metal: float, rough: float):
                mp = self.stage.GetPrimAtPath(mpath)
                if mp and mp.IsValid():
                    return UsdShade.Material(mp)
                m = UsdShade.Material.Define(self.stage, mpath)
                sh = UsdShade.Shader.Define(self.stage, f"{mpath}/Shader")
                sh.CreateIdAttr("UsdPreviewSurface")
                sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
                sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
                sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
                m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
                return m

            m_dark = _mat("/World/Robots/Looks/KawasakiToolDark", (0.14, 0.16, 0.18), 0.45, 0.55)
            m_steel = _mat("/World/Robots/Looks/KawasakiToolSteel", (0.48, 0.52, 0.56), 0.65, 0.38)
            m_accent = _mat("/World/Robots/Looks/KawasakiToolOrange", (0.92, 0.38, 0.08), 0.20, 0.55)
            m_lid = _mat("/World/Robots/Looks/CarriedOverpackLidSilver", (0.66, 0.69, 0.73), 0.40, 0.48)

            def _cyl(sub: str, z_c: float, rad: float, h: float, mat):
                c = UsdGeom.Cylinder.Define(self.stage, f"{ad_root}/{sub}")
                c.CreateAxisAttr("Z")
                c.CreateRadiusAttr(float(rad))
                c.CreateHeightAttr(float(h))
                UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, float(z_c)))
                UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
                return c

            # 1) Heavy-Duty 3-Arm Spider Frame + Center Spring Hold-Down Platen (`collide=False`)
            _cyl("IsoFlangePlate", 0.020, 0.095, 0.040, m_dark)
            _cyl("CentralActuatorHousing", 0.072, 0.125, 0.068, m_dark)
            _cyl("CenterHoldDownPlaten", 0.165, 0.160, 0.028, m_dark)
            for g_idx in range(3):
                ga = (2.0 * math.pi * g_idx) / 3.0 + math.pi / 3.0
                rod = UsdGeom.Cylinder.Define(self.stage, f"{ad_root}/PlatenGuideRod_{g_idx}")
                rod.CreateAxisAttr("Z")
                rod.CreateRadiusAttr(0.012)
                rod.CreateHeightAttr(0.065)
                UsdGeom.Xformable(rod).AddTranslateOp().Set(
                    Gf.Vec3d(0.105 * math.cos(ga), 0.105 * math.sin(ga), 0.128)
                )
                UsdShade.MaterialBindingAPI.Apply(rod.GetPrim()).Bind(m_steel)

            # 3 Radial Spider Arms (0, 120, 240 deg) + 3 Sliding L-Profile Rim-Clamping Jaws
            self._rim_jaw_ops = []
            for j_idx in range(3):
                ang_deg = 120.0 * j_idx
                ang = math.radians(ang_deg)
                ca, sa = math.cos(ang), math.sin(ang)
                beam = UsdGeom.Cube.Define(self.stage, f"{ad_root}/SpiderArm_{j_idx}")
                beam.CreateSizeAttr(1.0)
                bxf = UsdGeom.Xformable(beam)
                bxf.AddTranslateOp().Set(Gf.Vec3d(ca * 0.235, sa * 0.235, 0.108))
                bxf.AddRotateZOp().Set(ang_deg)
                bxf.AddScaleOp().Set(Gf.Vec3f(0.350, 0.064, 0.036))
                UsdShade.MaterialBindingAPI.Apply(beam.GetPrim()).Bind(m_dark)

                jaw_root = f"{ad_root}/RimClampJaw_{j_idx}"
                j_xf = UsdGeom.Xform.Define(self.stage, jaw_root)
                jt_op = UsdGeom.Xformable(j_xf).AddTranslateOp()
                jt_op.Set(Gf.Vec3d(ca * RIM_JAW_OPEN_R_M, sa * RIM_JAW_OPEN_R_M, 0.0))
                UsdGeom.Xformable(j_xf).AddRotateZOp().Set(ang_deg)

                slider = UsdGeom.Cube.Define(self.stage, f"{jaw_root}/SliderBlock")
                slider.CreateSizeAttr(1.0)
                sxf = UsdGeom.Xformable(slider)
                sxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.142))
                sxf.AddScaleOp().Set(Gf.Vec3f(0.056, 0.070, 0.036))
                UsdShade.MaterialBindingAPI.Apply(slider.GetPrim()).Bind(m_steel)

                cheek = UsdGeom.Cube.Define(self.stage, f"{jaw_root}/VerticalCheek")
                cheek.CreateSizeAttr(1.0)
                cxf = UsdGeom.Xformable(cheek)
                cxf.AddTranslateOp().Set(Gf.Vec3d(0.012, 0.0, 0.198))
                cxf.AddScaleOp().Set(Gf.Vec3f(0.026, 0.072, 0.098))
                UsdShade.MaterialBindingAPI.Apply(cheek.GetPrim()).Bind(m_dark)

                # Inward L-hook lip that slides directly underneath the 356.5 mm V-band rim!
                hook = UsdGeom.Cube.Define(self.stage, f"{jaw_root}/BottomHookLip")
                hook.CreateSizeAttr(1.0)
                hxf = UsdGeom.Xformable(hook)
                hxf.AddTranslateOp().Set(Gf.Vec3d(-0.014, 0.0, 0.242))
                hxf.AddScaleOp().Set(Gf.Vec3f(0.052, 0.072, 0.016))
                UsdShade.MaterialBindingAPI.Apply(hook.GetPrim()).Bind(m_steel)
                self._rim_jaw_ops.append((ca, sa, jt_op))

            # 2) Tangential Over-Center Cam-Lever Closer Arm at +60 deg in link6 (+120 deg NW in world)
            lev_ang = math.radians(60.0)
            lca, lsa = math.cos(lev_ang), math.sin(lev_ang)
            strut = UsdGeom.Cube.Define(self.stage, f"{ad_root}/LeverActuatorStrut")
            strut.CreateSizeAttr(1.0)
            stxf = UsdGeom.Xformable(strut)
            stxf.AddTranslateOp().Set(Gf.Vec3d(lca * 0.245, lsa * 0.245, 0.112))
            stxf.AddRotateZOp().Set(60.0)
            stxf.AddScaleOp().Set(Gf.Vec3f(0.280, 0.048, 0.030))
            UsdShade.MaterialBindingAPI.Apply(strut.GetPrim()).Bind(m_dark)

            piv_path = f"{ad_root}/LeverPusherPivot"
            piv_xf = UsdGeom.Xform.Define(self.stage, piv_path)
            UsdGeom.Xformable(piv_xf).AddTranslateOp().Set(Gf.Vec3d(lca * 0.378, lsa * 0.378, 0.205))
            UsdGeom.Xformable(piv_xf).AddRotateZOp().Set(60.0)
            self._lever_pusher_rot_op = UsdGeom.Xformable(piv_xf).AddRotateZOp(opSuffix="sweep")
            self._lever_pusher_rot_op.Set(0.0)

            pusher = UsdGeom.Cube.Define(self.stage, f"{piv_path}/PusherArm")
            pusher.CreateSizeAttr(1.0)
            pxf = UsdGeom.Xformable(pusher)
            pxf.AddTranslateOp().Set(Gf.Vec3d(0.025, 0.065, 0.0))
            pxf.AddScaleOp().Set(Gf.Vec3f(0.045, 0.140, 0.036))
            UsdShade.MaterialBindingAPI.Apply(pusher.GetPrim()).Bind(m_accent)

            roller = UsdGeom.Cylinder.Define(self.stage, f"{piv_path}/CamRoller")
            roller.CreateAxisAttr("Z")
            roller.CreateRadiusAttr(0.020)
            roller.CreateHeightAttr(0.052)
            UsdGeom.Xformable(roller).AddTranslateOp().Set(Gf.Vec3d(0.005, 0.125, 0.0))
            UsdShade.MaterialBindingAPI.Apply(roller.GetPrim()).Bind(m_steel)

            # 360-degree Seal Status LED Ring (Blue Idle -> Amber Clamping/Lever Sweep -> Green Verified)
            led_mpath = "/World/Robots/Looks/KawasakiLeverLockLed"
            led_mat = UsdShade.Material.Define(self.stage, led_mpath)
            led_sh = UsdShade.Shader.Define(self.stage, f"{led_mpath}/Shader")
            led_sh.CreateIdAttr("UsdPreviewSurface")
            led_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.25, 0.72, 0.95))
            led_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.10, 0.35, 0.50))
            led_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.30)
            led_mat.CreateSurfaceOutput().ConnectToSource(led_sh.ConnectableAPI(), "surface")
            self._status_led_shader = led_sh
            _cyl("SealStatusLedRing", 0.095, 0.132, 0.016, led_mat)

            # Carried Lid Assembly (includes V-band rim + open 105-deg Toggle Lever while carried!)
            clid_root = f"{ad_root}/CarriedOverpackLid"
            UsdGeom.Xform.Define(self.stage, clid_root)
            c_disc = UsdGeom.Cylinder.Define(self.stage, f"{clid_root}/LidDisc")
            c_disc.CreateAxisAttr("Z")
            c_disc.CreateRadiusAttr(float(OVERPACK_LID_RADIUS_M - 0.006))
            c_disc.CreateHeightAttr(float(OVERPACK_LID_THICKNESS_M))
            UsdGeom.Xformable(c_disc).AddTranslateOp().Set(
                Gf.Vec3d(0.0, 0.0, MODULAR_TOOL_TCP_Z_M + OVERPACK_LID_THICKNESS_M * 0.5)
            )
            UsdShade.MaterialBindingAPI.Apply(c_disc.GetPrim()).Bind(m_lid)
            c_vband = UsdGeom.Cylinder.Define(self.stage, f"{clid_root}/VBandCollar")
            c_vband.CreateAxisAttr("Z")
            c_vband.CreateRadiusAttr(float(OVERPACK_LID_RADIUS_M + 0.004))
            c_vband.CreateHeightAttr(0.028)
            UsdGeom.Xformable(c_vband).AddTranslateOp().Set(
                Gf.Vec3d(0.0, 0.0, MODULAR_TOOL_TCP_Z_M + 0.032)
            )
            UsdShade.MaterialBindingAPI.Apply(c_vband.GetPrim()).Bind(m_steel)
            c_lev = UsdGeom.Cube.Define(self.stage, f"{clid_root}/OpenToggleLever")
            c_lev.CreateSizeAttr(1.0)
            clxf = UsdGeom.Xformable(c_lev)
            clxf.AddTranslateOp().Set(Gf.Vec3d(lca * 0.435, lsa * 0.435, MODULAR_TOOL_TCP_Z_M + 0.032))
            clxf.AddRotateZOp().Set(75.0)
            clxf.AddScaleOp().Set(Gf.Vec3f(0.165, 0.026, 0.024))
            UsdShade.MaterialBindingAPI.Apply(c_lev.GetPrim()).Bind(m_accent)
            UsdGeom.Imageable(self.stage.GetPrimAtPath(clid_root)).MakeInvisible()

        art_roots = [
            p.GetPath().pathString
            for p in Usd.PrimRange(rprim)
            if p.HasAPI(UsdPhysics.ArticulationRootAPI)
        ]
        art_path = art_roots[0] if art_roots else self.prim_path
        self.art = self.world.scene.add(SingleArticulation(art_path, name="arm_3_kawasaki_rs080n"))

    def initialize_after_reset(self) -> None:
        if not self.enable_arm3 or self.art is None:
            return
        self.art.initialize()
        names = list(self.art.dof_names)
        idx_map = {n: i for i, n in enumerate(names)}
        self._dof_indices = [idx_map[jn] for jn in KAWASAKI_JOINT_NAMES if jn in idx_map]
        self._ctrl = self.art.get_articulation_controller()

        # Park immediately at safe NE home posture (`joint1 = +90 deg`) so ARM #2 has 100% clear Hot Cell access!
        full = np.zeros(len(names), dtype=float)
        for jn, q_deg in zip(KAWASAKI_JOINT_NAMES, self.planner.home_q_arr):
            if jn in idx_map:
                full[idx_map[jn]] = math.radians(float(q_deg))
        self.art.set_joint_positions(full)
        self._prev_full = full.copy()
        print(
            f"[KawasakiLidRig] Initialized ARM #3 Kawasaki RS080N at {self.planner.base_xyz} "
            f"(mode={self.planner.fastening_mode}, DOFs={names})"
        )

    def start_lid_cycle(self, *, fastening_mode: Optional[str] = None) -> KawasakiLidTrajectoryPlan:
        plan = self.planner.plan_lid_pick_and_seal(
            remaining_lids=self._remaining_magazine_lids,
            fastening_mode=fastening_mode,
        )
        self._seal_latched_this_cycle = False
        self._seated_lever_rot_op = None
        self._keeper_clip_op = None
        self._last_anim_key = ()
        self.executor.start_plan(plan)
        return plan

    def handle_json_command(self, payload: str) -> Dict:
        try:
            data = json.loads(payload)
        except Exception as exc:
            return {"ok": False, "arm_id": "arm_3", "reason": f"JSON_ERROR:{exc}"}
        action = str(data.get("action", "")).upper()
        if action in ("SEAL_LID", "START"):
            mode = data.get("fastening_mode")
            try:
                plan = self.start_lid_cycle(fastening_mode=mode)
                return {"ok": True, "arm_id": "arm_3", "fastening_mode": plan.fastening_mode}
            except Exception as exc:
                return {"ok": False, "arm_id": "arm_3", "reason": str(exc)}
        return {"ok": False, "arm_id": "arm_3", "reason": f"UNKNOWN_ACTION:{action}"}

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        arm2_busy: bool = False,
        overpack_prim_path: str = "",
    ) -> Tuple[Dict, bool]:
        """Advance `ARM #3` by `dt`. Returns `(status_dict, cycle_finished_and_clear)`."""
        if not self.enable_arm3:
            return (self.executor.get_status_dict(), False)

        from isaacsim.core.utils.types import ArticulationAction
        from pxr import UsdGeom

        estop = bool(getattr(door_ctrl, "estop_active", False)) if door_ctrl is not None else False
        hotcell_breach = False
        if door_ctrl is not None and "hotcell_exit_airlock" in door_ctrl.doors:
            if not door_ctrl.doors["hotcell_exit_airlock"].is_closed and not self.executor.overpack_lid_sealed:
                hotcell_breach = True

        prev_grasped = self.executor.lid_grasped
        prev_completed = self.executor.completed_count

        q6_deg, grasped, is_moving = self.executor.step(
            dt,
            estop_active=estop,
            arm2_in_shared_zone=bool(arm2_busy),
            hotcell_containment_breach=hotcell_breach,
        )

        # Visual lid transfer: hide top lid in LidMagazine on pickup, show CarriedOverpackLid on TCP,
        # then switch Overpack320L `lid` variant from `none` -> `on` at the exact seating instant!
        carried_prim = self.stage.GetPrimAtPath(self._carried_lid_prim_path)
        if grasped and not prev_grasped:
            top_idx = max(0, self._remaining_magazine_lids - 1)
            mag_lid = self.stage.GetPrimAtPath(f"/World/Facility/LidMagazine/Lid_{top_idx}")
            if mag_lid and mag_lid.IsValid():
                UsdGeom.Imageable(mag_lid).MakeInvisible()
            if self._remaining_magazine_lids > 1:
                self._remaining_magazine_lids -= 1
            if carried_prim and carried_prim.IsValid():
                UsdGeom.Imageable(carried_prim).MakeVisible()

        if self.executor.overpack_lid_seated and not self._seal_latched_this_cycle:
            self._seal_latched_this_cycle = True
            if carried_prim and carried_prim.IsValid():
                UsdGeom.Imageable(carried_prim).MakeInvisible()
            if overpack_prim_path:
                op_prim = self.stage.GetPrimAtPath(overpack_prim_path)
                if op_prim and op_prim.IsValid():
                    from pxr import Gf, UsdShade

                    switched = False
                    try:
                        vsets = op_prim.GetVariantSets()
                        if vsets.HasVariantSet("lid"):
                            vsets.GetVariantSet("lid").SetVariantSelection("on")
                            switched = True
                    except Exception:
                        pass
                    rim_z = 0.955 if overpack_prim_path.endswith("Overpack320L") else (0.15 + 0.955)
                    m_lid = self.stage.GetPrimAtPath("/World/Robots/Looks/CarriedOverpackLidSilver")
                    m_steel = self.stage.GetPrimAtPath("/World/Robots/Looks/KawasakiToolSteel")
                    m_acc = self.stage.GetPrimAtPath("/World/Robots/Looks/KawasakiToolOrange")
                    if not switched:
                        lid_p = f"{overpack_prim_path}/SeatedVBandLid"
                        if not self.stage.GetPrimAtPath(lid_p).IsValid():
                            lc = UsdGeom.Cylinder.Define(self.stage, lid_p)
                            lc.CreateAxisAttr("Z")
                            lc.CreateRadiusAttr(float(OVERPACK_LID_RADIUS_M + 0.004))
                            lc.CreateHeightAttr(float(OVERPACK_LID_THICKNESS_M))
                            UsdGeom.Xformable(lc).AddTranslateOp().Set(
                                Gf.Vec3d(0.0, 0.0, rim_z - OVERPACK_LID_THICKNESS_M * 0.5)
                            )
                            if m_lid and m_lid.IsValid():
                                UsdShade.MaterialBindingAPI.Apply(lc.GetPrim()).Bind(UsdShade.Material(m_lid))
                        else:
                            UsdGeom.Imageable(self.stage.GetPrimAtPath(lid_p)).MakeVisible()

                    # Spawn realistic V-Band Split Clevis + Pivoting Over-Center Toggle Lever + Spring Keeper Latch at +120 deg NW!
                    vlev_root = f"{overpack_prim_path}/VBandLeverLockAssembly"
                    if not self.stage.GetPrimAtPath(vlev_root).IsValid():
                        w_ang = math.radians(120.0)
                        wca, wsa = math.cos(w_ang), math.sin(w_ang)
                        r_band = OVERPACK_LID_RADIUS_M + 0.006
                        v_xf = UsdGeom.Xform.Define(self.stage, vlev_root)
                        UsdGeom.Xformable(v_xf).AddTranslateOp().Set(
                            Gf.Vec3d(wca * r_band, wsa * r_band, rim_z - 0.016)
                        )
                        UsdGeom.Xformable(v_xf).AddRotateZOp().Set(120.0)

                        # Fixed split-band clevis ears & drawbar link on the V-band ring
                        for s_idx, y_off in enumerate((-0.028, 0.028)):
                            ear = UsdGeom.Cube.Define(self.stage, f"{vlev_root}/ClevisEar_{s_idx}")
                            ear.CreateSizeAttr(1.0)
                            exf = UsdGeom.Xformable(ear)
                            exf.AddTranslateOp().Set(Gf.Vec3d(0.016, y_off, 0.0))
                            exf.AddScaleOp().Set(Gf.Vec3f(0.032, 0.016, 0.030))
                            if m_steel and m_steel.IsValid():
                                UsdShade.MaterialBindingAPI.Apply(ear.GetPrim()).Bind(UsdShade.Material(m_steel))

                        piv_p = f"{vlev_root}/ToggleLeverPivot"
                        lp_xf = UsdGeom.Xform.Define(self.stage, piv_p)
                        UsdGeom.Xformable(lp_xf).AddTranslateOp().Set(Gf.Vec3d(0.022, -0.024, 0.0))
                        # 0 deg = folded flush along +Y tangent of V-band; -105 deg = swung radially outward (OPEN)
                        self._seated_lever_rot_op = UsdGeom.Xformable(lp_xf).AddRotateZOp()
                        self._seated_lever_rot_op.Set(-float(LEVER_OPEN_ANGLE_DEG))

                        handle = UsdGeom.Cube.Define(self.stage, f"{piv_p}/ToggleLeverHandle")
                        handle.CreateSizeAttr(1.0)
                        h_xf = UsdGeom.Xformable(handle)
                        h_xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.085, 0.0))
                        h_xf.AddScaleOp().Set(Gf.Vec3f(0.024, 0.175, 0.026))
                        if m_acc and m_acc.IsValid():
                            UsdShade.MaterialBindingAPI.Apply(handle.GetPrim()).Bind(UsdShade.Material(m_acc))

                        keeper = UsdGeom.Cube.Define(self.stage, f"{vlev_root}/SafetyKeeperClip")
                        keeper.CreateSizeAttr(1.0)
                        k_xf = UsdGeom.Xformable(keeper)
                        self._keeper_clip_op = k_xf.AddTranslateOp()
                        self._keeper_clip_op.Set(Gf.Vec3d(0.022, 0.155, 0.028))
                        k_xf.AddScaleOp().Set(Gf.Vec3f(0.034, 0.022, 0.032))
                        if m_steel and m_steel.IsValid():
                            UsdShade.MaterialBindingAPI.Apply(keeper.GetPrim()).Bind(UsdShade.Material(m_steel))

        if not grasped and prev_grasped and carried_prim and carried_prim.IsValid():
            UsdGeom.Imageable(carried_prim).MakeInvisible()

        # Animate 3-Jaw Rim Clamping Stroke, Tangential Cam-Lever Closer Sweep, V-Band Toggle Lever (105 -> 0 deg), & LED
        anim_key = (
            round(float(self.executor.rim_jaw_stroke), 2),
            round(float(self.executor.lever_actuator_stroke), 2),
            round(float(self.executor.toggle_lever_angle_deg), 1),
            bool(self.executor.overpack_lid_sealed or self.executor.lever_latch_verified),
        )
        if anim_key != self._last_anim_key:
            from pxr import Gf

            r_jaw = RIM_JAW_OPEN_R_M - (RIM_JAW_OPEN_R_M - RIM_JAW_GRIP_R_M) * float(self.executor.rim_jaw_stroke)
            for ca, sa, jt_op in self._rim_jaw_ops:
                jt_op.Set(Gf.Vec3d(ca * r_jaw, sa * r_jaw, 0.0))
            if self._lever_pusher_rot_op is not None:
                self._lever_pusher_rot_op.Set(-38.0 * float(self.executor.lever_actuator_stroke))
            if self._seated_lever_rot_op is not None:
                self._seated_lever_rot_op.Set(-float(self.executor.toggle_lever_angle_deg))
            if self._keeper_clip_op is not None:
                z_keep = 0.002 if self.executor.lever_latch_verified or self.executor.toggle_lever_angle_deg < 8.0 else 0.028
                self._keeper_clip_op.Set(Gf.Vec3d(0.022, 0.155, z_keep))
            if self._status_led_shader is not None:
                if self.executor.overpack_lid_sealed or self.executor.lever_latch_verified:
                    rgb, em = Gf.Vec3f(0.12, 0.88, 0.34), Gf.Vec3f(0.06, 0.55, 0.18)  # Green: Lever Latched & Sealed
                elif self.executor.lever_actuator_stroke > 0.05 or self.executor.hold_down_force_n > 50.0:
                    rgb, em = Gf.Vec3f(0.98, 0.52, 0.08), Gf.Vec3f(0.65, 0.28, 0.04)  # Orange-Amber: Lever Closing
                else:
                    rgb, em = Gf.Vec3f(0.25, 0.72, 0.95), Gf.Vec3f(0.10, 0.35, 0.50)  # Blue: Standby / 3-Jaw Carry
                self._status_led_shader.GetInput("diffuseColor").Set(rgb)
                self._status_led_shader.GetInput("emissiveColor").Set(em)
            self._last_anim_key = anim_key

        if self.art is not None and self._ctrl is not None:
            full = np.zeros(len(self.art.dof_names), dtype=float)
            for idx_dof, q_val in zip(self._dof_indices, q6_deg):
                full[idx_dof] = math.radians(float(q_val))
            dq = np.zeros_like(full)
            if is_moving and self._prev_full is not None and dt > 1e-5:
                dq = (full - self._prev_full) / float(dt)
            self._prev_full = full.copy()
            self._ctrl.apply_action(ArticulationAction(joint_positions=full, joint_velocities=dq))

        finished_and_clear = (self.executor.completed_count > prev_completed) and (not self.executor.is_busy)
        return (self.executor.get_status_dict(), finished_and_clear)
