"""Kawasaki RS080N (`ARM #3`) Hot Cell V-Band Lever Fastener + Wrist-Camera Lid-Seating Verification.

CPU import-safe at module top-level (no `SimulationApp`, `omni`, `pxr`, `rclpy` imports; decoupled from `src/`).

Division of labour inside the `7.60 m x 7.80 m` Repackaging Hot Cell (redesigned per team review):
- `ARM #2` (`FANUC M-900iB/700E` + 4-hook radial gripper, `(10.30, 5.20, 0.35)`): lowers the 200L waste drum into the
  320L overpack, **then picks a 320L lid from the lid stand `(10.30, 7.20)` and seats it** (the team lid carries a
  remote-handling grapple collar matching the 200L drum chime, so the same gripper grips it - no tool change).
- `ARM #3` (`Kawasaki RS080N`, `80 kg / 2.10 m`, `(13.15, 6.45, 0.35)`, yaw 180 deg): **fastening only**.
  A compact `14 kg` head (cam-roller lever closer + wrist camera + status LED) replaces the oversized 3-jaw lid
  spider. Cycle:
    1. Waits at NE park (`joint1 = +90 deg`) while `ARM #2` holds the hot-cell zone token.
    2. Hovers above the V-band over-center toggle lever (+120 deg NW on the lid rim) and descends.
    3. `VISION_VERIFY_LID_SEATED`: wrist camera checks lid concentricity / seat gap / tilt
       (`LidSeatingVerifier`; `fake` backend uses simulated poses today, `callable` backend plugs in an image model).
       FAIL -> abort fastening, retract, raise `LID_SEATING_VISION_FAIL` (never locks a mis-seated lid).
    4. `FASTEN_LEVER_OVER_CENTER_CLOSE`: cam roller sweeps an arc around the lever pivot, folding it `105 -> 0 deg`.
    5. `FASTEN_LEVER_LATCH_VERIFY`: spring keeper snaps, `4,200 N` band hoop tension verified -> `overpack_lid_sealed`.
    6. Retracts vertically and returns to NE park -> hot-cell exit airlock may open.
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

# Built-in OnRobot RG2 2-finger gripper prims in NVIDIA's `rs080n_onrobot_rg2.usd` (deactivated before reset)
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

FASTENING_MODE: str = "LEVER_LOCK_BAND"
ARM3_PLINTH_Z_M: float = 0.35
FASTENER_TOOL_TCP_Z_M: float = 0.215        # link6 flange -> cam-roller centre
FASTENER_TOOL_MASS_KG: float = 14.0         # 9.0 kg roller closer + 1.2 kg wrist camera + 3.8 kg ISO flange/cabling
LEVER_OPEN_ANGLE_DEG: float = 105.0
LEVER_BAND_HOOP_TENSION_N: float = 4200.0
LEVER_PIVOT_ANGLE_WORLD_DEG: float = 120.0  # Must match `overpack_lid_asset.VBAND_LEVER_ANGLE_DEG`
VBAND_LEVER_RADIUS_M: float = 0.3625        # V-band outer r (0.3565) + 6 mm clevis offset
LEVER_PIVOT_LOCAL_XY: Tuple[float, float] = (0.022, -0.024)
ROLLER_ARC_RADIUS_M: float = 0.100          # Roller rides 100 mm from pivot (lever handle mid-span = 85 mm)
ROLLER_ARC_START_DEG: float = -118.0        # Starts 13 deg behind the open lever (105 deg)
ROLLER_ARC_END_DEG: float = 4.0             # Over-centre by 4 deg -> lever snaps flush against the band
NE_PARK_XYZ: Tuple[float, float, float] = (13.15, 7.95, 1.72)

_AXIS_COL = {"X": 0, "Y": 1, "Z": 2}


def load_rs080n_chain(path: Optional[Path] = None, tcp_offset_z_m: float = FASTENER_TOOL_TCP_Z_M) -> Dict:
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
    """Damped Least-Squares 6-DOF IK keeping the RS080N tool axis vertically DOWN (`world -Z`)."""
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
        # RS080N robot frame: joint1 rotates around -Z; elbow-up downward posture has j2>0, j3<0, j5<0.
        j1_seed = -math.atan2(float(p_d[1]), float(p_d[0]))
        q = np.array(
            [j1_seed, math.radians(35.0), math.radians(-75.0), 0.0, math.radians(-70.0), 0.0],
            dtype=float,
        )
    q = np.clip(q, low + margin, high - margin)

    rel_yaw_rad = math.radians(float(tool_yaw_world_deg) - float(base_yaw_deg))
    cy, sy = math.cos(rel_yaw_rad), math.sin(rel_yaw_rad)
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
    """Straight vertical (`world Z`) Cartesian joint path with continuous warm-started IK."""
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


# --------------------------------------------------------------------------------------------------------------
# Wrist-camera lid seating verification ("fake signal" today, image-model hook ready)
# --------------------------------------------------------------------------------------------------------------
@dataclass
class LidSeatingObservation:
    """Lid measurements available before fastening."""

    lid_center_xy: Tuple[float, float]
    overpack_center_xy: Tuple[float, float]
    lid_bottom_z_m: float
    overpack_rim_z_m: float
    lid_tilt_deg: float = 0.0
    lid_present: bool = True
    image_rgb: Optional[np.ndarray] = None   # HxWx3 uint8 wrist-camera frame (used by the `callable` backend)


class LidSeatingVerifier:
    """Decide whether the 320L lid is properly seated before `ARM #3` locks the V-band.

    Backends:
      * `fake`     - geometric check on simulator poses (concentricity, seat gap, tilt). Default today.
      * `callable` - `image_fn(obs) -> dict(pass=bool, center_offset_mm=..., gap_mm=..., tilt_deg=..., reason=...)`,
                     i.e. drop in a segmentation / keypoint model on the wrist-camera image later.
    """

    def __init__(
        self,
        backend: str = "fake",
        *,
        max_center_offset_m: float = 0.004,
        max_seat_gap_m: float = 0.003,
        max_tilt_deg: float = 0.8,
        image_fn: Optional[Callable[[LidSeatingObservation], Dict]] = None,
    ):
        self.backend = str(backend).lower()
        if self.backend not in ("fake", "depth", "callable"):
            raise ValueError(f"Unsupported lid verifier backend {backend!r}")
        if self.backend == "callable" and image_fn is None:
            raise ValueError("backend='callable' requires image_fn")
        self.max_center_offset_m = float(max_center_offset_m)
        self.max_seat_gap_m = float(max_seat_gap_m)
        self.max_tilt_deg = float(max_tilt_deg)
        self.image_fn = image_fn

    def verify(self, obs: Optional[LidSeatingObservation]) -> Dict:
        if obs is None:
            reason = "NO_LID_DEPTH_OBSERVATION" if self.backend == "depth" else "NO_WRIST_CAMERA_OBSERVATION"
            return {"pass": False, "backend": self.backend, "reason": reason}
        if self.backend == "callable":
            res = dict(self.image_fn(obs) or {})
            res.setdefault("pass", False)
            res["backend"] = "callable"
            return res
        if not obs.lid_present:
            return {"pass": False, "backend": self.backend, "reason": "LID_NOT_PRESENT"}
        off = math.hypot(obs.lid_center_xy[0] - obs.overpack_center_xy[0], obs.lid_center_xy[1] - obs.overpack_center_xy[1])
        gap = float(obs.lid_bottom_z_m) - float(obs.overpack_rim_z_m)
        tilt = abs(float(obs.lid_tilt_deg))
        reasons = []
        if off > self.max_center_offset_m:
            reasons.append(f"CENTER_OFFSET({off*1000:.1f}mm>{self.max_center_offset_m*1000:.1f}mm)")
        if gap > self.max_seat_gap_m or gap < -0.002:
            reasons.append(f"SEAT_GAP({gap*1000:.1f}mm)")
        if tilt > self.max_tilt_deg:
            reasons.append(f"TILT({tilt:.2f}deg>{self.max_tilt_deg:.2f}deg)")
        return {
            "pass": not reasons,
            "backend": self.backend,
            "center_offset_mm": round(off * 1000.0, 2),
            "seat_gap_mm": round(gap * 1000.0, 2),
            "tilt_deg": round(tilt, 3),
            "reason": "OK" if not reasons else ";".join(reasons),
        }


# --------------------------------------------------------------------------------------------------------------
# Trajectory planning
# --------------------------------------------------------------------------------------------------------------
@dataclass
class FastenerPhaseSegment:
    name: str
    duration_sec: float
    seals_overpack_on_end: bool
    times_sec: np.ndarray
    joints_deg: np.ndarray  # shape (N, 6) in KAWASAKI_JOINT_NAMES order
    lever_from_deg: Optional[float] = None
    lever_to_deg: Optional[float] = None


@dataclass
class KawasakiFastenTrajectoryPlan:
    fastening_mode: str
    overpack_load_xy: Tuple[float, float]
    lever_pivot_xy: Tuple[float, float]
    engage_z_m: float
    tool_mass_kg: float
    segments: List[FastenerPhaseSegment] = field(default_factory=list)

    @property
    def total_duration_sec(self) -> float:
        return float(sum(s.duration_sec for s in self.segments))


def _q_to_arr(q_deg: Dict[str, float]) -> np.ndarray:
    return np.array([float(q_deg[n]) for n in KAWASAKI_JOINT_NAMES], dtype=float)


def _arr_to_q(q: np.ndarray) -> Dict[str, float]:
    return {n: float(v) for n, v in zip(KAWASAKI_JOINT_NAMES, q)}


def _smoothstep_seg(name: str, q_from: np.ndarray, q_to: np.ndarray, duration_sec: float, *, samples: int = 36, **kw) -> FastenerPhaseSegment:
    dur = max(0.05, float(duration_sec))
    n = max(2, int(samples))
    ts = np.linspace(0.0, dur, n)
    s = ts / dur
    u = 3.0 * s * s - 2.0 * s * s * s
    qs = q_from[None, :] + u[:, None] * (q_to - q_from)[None, :]
    return FastenerPhaseSegment(name=name, duration_sec=dur, seals_overpack_on_end=bool(kw.get("seals", False)),
                                times_sec=ts, joints_deg=qs,
                                lever_from_deg=kw.get("lever_from"), lever_to_deg=kw.get("lever_to"))


def _hold_seg(name: str, q_hold: np.ndarray, duration_sec: float, *, seals: bool = False) -> FastenerPhaseSegment:
    dur = max(0.05, float(duration_sec))
    return FastenerPhaseSegment(name=name, duration_sec=dur, seals_overpack_on_end=seals,
                                times_sec=np.array([0.0, dur], dtype=float), joints_deg=np.vstack([q_hold, q_hold]))


def _path_seg(name: str, qs_list: List[Dict[str, float]], duration_sec: float, **kw) -> FastenerPhaseSegment:
    qs = np.array([_q_to_arr(q) for q in qs_list], dtype=float)
    dur = max(0.05, float(duration_sec))
    n = len(qs)
    s = np.linspace(0.0, 1.0, n)
    ts = dur * (s * s * (3.0 - 2.0 * s))  # smoothstep time law -> zero velocity at both ends
    ts[-1] = dur
    for i in range(1, n):
        ts[i] = max(ts[i], ts[i - 1] + 1e-4)
    return FastenerPhaseSegment(name=name, duration_sec=float(ts[-1]), seals_overpack_on_end=False,
                                times_sec=ts, joints_deg=qs,
                                lever_from_deg=kw.get("lever_from"), lever_to_deg=kw.get("lever_to"))


class KawasakiFastenerPlanner:
    """Pure-Python V-band lever fastening planner & payload validator for `ARM #3` (Kawasaki RS080N)."""

    RATED_PAYLOAD_KG: float = 80.0
    DESIGN_USAGE_LIMIT_PCT: float = 80.0
    RATED_J5_WRIST_TORQUE_NM: float = 392.0

    def __init__(self, facility_cfg: Dict):
        self.cfg = facility_cfg
        self.chain = load_rs080n_chain()
        c3 = facility_cfg["cells"]["kawasaki_3_lid_sealer"]
        hc = facility_cfg["enclosures"]["overpack_hot_cell"]
        self.base_xyz: Tuple[float, float, float] = tuple(float(v) for v in c3["base_xyz"][:3])  # type: ignore[assignment]
        self.base_yaw_deg: float = float(c3.get("yaw_deg", 180.0))
        self.reach_m: float = float(c3.get("reach_m", 2.10))
        self.fastening_mode: str = FASTENING_MODE
        self.overpack_load_xy: Tuple[float, float] = tuple(map(float, hc["overpack_load_xy"]))  # type: ignore[assignment]
        self.home_q_dict: Dict[str, float] = ik_down_rs080n(
            self.chain, NE_PARK_XYZ, base_xyz=self.base_xyz, base_yaw_deg=self.base_yaw_deg
        )
        self.home_q_arr: np.ndarray = _q_to_arr(self.home_q_dict)

    # -- geometry ------------------------------------------------------------------------------------------
    def lever_frame(self) -> Tuple[np.ndarray, float]:
        """World origin (xy) of the V-band closure frame and its yaw (rad)."""
        a = math.radians(LEVER_PIVOT_ANGLE_WORLD_DEG)
        origin = np.array(
            [self.overpack_load_xy[0] + VBAND_LEVER_RADIUS_M * math.cos(a), self.overpack_load_xy[1] + VBAND_LEVER_RADIUS_M * math.sin(a)]
        )
        return origin, a

    def lever_pivot_xy(self) -> Tuple[float, float]:
        origin, a = self.lever_frame()
        lx, ly = LEVER_PIVOT_LOCAL_XY
        c, s = math.cos(a), math.sin(a)
        return (float(origin[0] + c * lx - s * ly), float(origin[1] + s * lx + c * ly))

    def roller_arc_xy(self, theta_deg: float) -> Tuple[float, float]:
        """World xy of the cam roller when it sits at lever-angle `theta_deg` around the pivot (closure frame)."""
        _, a = self.lever_frame()
        px, py = self.lever_pivot_xy()
        th = math.radians(theta_deg)
        # Lever handle direction at angle th (rotateZ(th) of local +Y): (-sin th, cos th)
        lx, ly = -math.sin(th) * ROLLER_ARC_RADIUS_M, math.cos(th) * ROLLER_ARC_RADIUS_M
        c, s = math.cos(a), math.sin(a)
        return (px + c * lx - s * ly, py + s * lx + c * ly)

    @staticmethod
    def band_z_m(overpack_roller_z_m: float = 0.25, overpack_pallet_height_m: float = 0.15) -> float:
        return float(overpack_roller_z_m) + float(overpack_pallet_height_m) + 0.948 + 0.001 - 0.008

    def validate_tool_payload(self, tool_mass_kg: float = FASTENER_TOOL_MASS_KG, com_offset_from_j5_m: float = 0.24) -> Tuple[bool, str, Dict]:
        m = float(tool_mass_kg)
        if m <= 0.0:
            return (False, f"INVALID_MASS({m:.1f}kg)", {})
        mass_pct = m / self.RATED_PAYLOAD_KG * 100.0
        j5_nm = m * 9.80665 * float(com_offset_from_j5_m)
        moment_pct = j5_nm / self.RATED_J5_WRIST_TORQUE_NM * 100.0
        worst = max(mass_pct, moment_pct)
        rep = {"tool_mass_kg": round(m, 2), "mass_usage_pct": round(mass_pct, 2), "j5_moment_nm": round(j5_nm, 2),
               "j5_moment_usage_pct": round(moment_pct, 2), "worst_pct": round(worst, 2)}
        if worst > self.DESIGN_USAGE_LIMIT_PCT:
            return (False, f"RS080N_PAYLOAD_OVER_80PCT_LIMIT(worst={worst:.1f}%)", rep)
        return (True, "OK", rep)

    def plan_vband_fasten(
        self,
        *,
        overpack_roller_z_m: float = 0.25,
        overpack_pallet_height_m: float = 0.15,
        hover_clearance_m: float = 0.16,
        sweep_sec: float = 1.8,
    ) -> KawasakiFastenTrajectoryPlan:
        ok, reason, _ = self.validate_tool_payload()
        if not ok:
            raise ValueError(f"Kawasaki RS080N payload check rejected cycle: {reason}")
        z_eng = self.band_z_m(overpack_roller_z_m, overpack_pallet_height_m)
        z_hov = z_eng + float(hover_clearance_m)
        start_xy = self.roller_arc_xy(ROLLER_ARC_START_DEG)

        q_hover = ik_down_rs080n(self.chain, (start_xy[0], start_xy[1], z_hov), base_xyz=self.base_xyz,
                                 base_yaw_deg=self.base_yaw_deg, q0_deg=self.home_q_dict)
        down = line_z_rs080n(self.chain, start_xy, z_hov, z_eng, base_xyz=self.base_xyz,
                             base_yaw_deg=self.base_yaw_deg, step_m=0.02, q_seed_deg=q_hover)
        arc: List[Dict[str, float]] = [down[-1]]
        seed = down[-1]
        for th in np.linspace(ROLLER_ARC_START_DEG, ROLLER_ARC_END_DEG, 25)[1:]:
            xy = self.roller_arc_xy(float(th))
            sol = ik_down_rs080n(self.chain, (xy[0], xy[1], z_eng), base_xyz=self.base_xyz,
                                 base_yaw_deg=self.base_yaw_deg, q0_deg=seed)
            arc.append(sol)
            seed = sol
        end_xy = self.roller_arc_xy(ROLLER_ARC_END_DEG)
        up = line_z_rs080n(self.chain, end_xy, z_eng, z_hov, base_xyz=self.base_xyz,
                           base_yaw_deg=self.base_yaw_deg, step_m=0.02, q_seed_deg=arc[-1])

        q_home = self.home_q_arr
        segs = [
            _smoothstep_seg("APPROACH_VBAND_HOVER", q_home, _q_to_arr(q_hover), 2.6),
            _path_seg("DESCEND_TO_LEVER", down, 1.4),
            _hold_seg("VISION_VERIFY_LID_SEATED", _q_to_arr(down[-1]), 0.9),
            _path_seg("FASTEN_LEVER_OVER_CENTER_CLOSE", arc, sweep_sec, lever_from=LEVER_OPEN_ANGLE_DEG, lever_to=0.0),
            _hold_seg("FASTEN_LEVER_LATCH_VERIFY", _q_to_arr(arc[-1]), 0.6, seals=True),
            _path_seg("RETRACT_ABOVE_SEALED_OVERPACK", up, 1.0),
            _smoothstep_seg("RETURN_NE_SAFE_HOME", _q_to_arr(up[-1]), q_home, 2.2),
        ]
        return KawasakiFastenTrajectoryPlan(
            fastening_mode=self.fastening_mode,
            overpack_load_xy=self.overpack_load_xy,
            lever_pivot_xy=self.lever_pivot_xy(),
            engage_z_m=z_eng,
            tool_mass_kg=FASTENER_TOOL_MASS_KG,
            segments=segs,
        )

    def plan_abort_retract(self, q_from: np.ndarray, z_lift_m: float = 0.16) -> List[FastenerPhaseSegment]:
        fk = fk_rs080n(self.chain, _arr_to_q(q_from), base_xyz=self.base_xyz, base_yaw_deg=self.base_yaw_deg)
        x, y, z = float(fk[0, 3]), float(fk[1, 3]), float(fk[2, 3])
        up = line_z_rs080n(self.chain, (x, y), z, z + float(z_lift_m), base_xyz=self.base_xyz,
                           base_yaw_deg=self.base_yaw_deg, step_m=0.02, q_seed_deg=_arr_to_q(q_from))
        return [
            _path_seg("ABORT_RETRACT_VISION_FAIL", up, 1.0),
            _smoothstep_seg("RETURN_NE_SAFE_HOME", _q_to_arr(up[-1]), self.home_q_arr, 2.2),
        ]


# --------------------------------------------------------------------------------------------------------------
# Execution with interlocks
# --------------------------------------------------------------------------------------------------------------
class KawasakiFastenerExecutor:
    """Deterministic step executor with ISO 10218-2 zone token, hot-cell containment & vision gating."""

    def __init__(self, planner: KawasakiFastenerPlanner, verifier: Optional[LidSeatingVerifier] = None):
        self.planner = planner
        self.verifier = verifier if verifier is not None else LidSeatingVerifier("fake")
        self.home_q_arr = planner.home_q_arr.copy()
        self.current_q_deg: np.ndarray = planner.home_q_arr.copy()
        self.active_plan: Optional[KawasakiFastenTrajectoryPlan] = None
        self.seg_idx: int = 0
        self.seg_elapsed: float = 0.0
        self.paused_reason: str = ""
        self.aborted_reason: str = ""
        self.completed_count: int = 0
        self.vision_fail_count: int = 0
        self.overpack_lid_sealed: bool = False
        self.lid_seating_verified: bool = False
        self.last_vision: Dict = {}
        self.toggle_lever_angle_deg: float = LEVER_OPEN_ANGLE_DEG
        self.band_hoop_tension_n: float = 0.0
        self.lever_latch_verified: bool = False
        self._vision_done_for_plan: bool = False

    @property
    def is_busy(self) -> bool:
        return self.active_plan is not None

    @property
    def current_phase(self) -> str:
        if self.active_plan is None:
            return "IDLE_NE_SAFE" if not self.aborted_reason else f"IDLE_ABORTED:{self.aborted_reason}"
        if self.paused_reason:
            return f"PAUSED:{self.paused_reason}"
        return self.active_plan.segments[self.seg_idx].name

    def start_plan(self, plan: KawasakiFastenTrajectoryPlan) -> None:
        self.active_plan = plan
        self.seg_idx = 0
        self.seg_elapsed = 0.0
        self.paused_reason = ""
        self.aborted_reason = ""
        self.overpack_lid_sealed = False
        self.lid_seating_verified = False
        self.lever_latch_verified = False
        self.band_hoop_tension_n = 0.0
        self.toggle_lever_angle_deg = LEVER_OPEN_ANGLE_DEG
        self._vision_done_for_plan = False
        self.last_vision = {}

    def step(
        self,
        dt: float,
        *,
        estop_active: bool = False,
        arm2_in_shared_zone: bool = False,
        hotcell_containment_breach: bool = False,
        lid_observation_fn: Optional[Callable[[], Optional[LidSeatingObservation]]] = None,
    ) -> Tuple[np.ndarray, bool]:
        """Advance by `dt`. Returns `(q6_deg, is_moving)`."""
        if estop_active:
            self.paused_reason = "GLOBAL_ESTOP_SELF_LOCK_HOLD"
            return (self.current_q_deg.copy(), False)
        if self.active_plan is None:
            self.paused_reason = ""
            return (self.current_q_deg.copy(), False)
        if arm2_in_shared_zone:
            self.paused_reason = "ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK"
            return (self.current_q_deg.copy(), False)
        if hotcell_containment_breach:
            self.paused_reason = "HOTCELL_NEGATIVE_PRESSURE_INTERLOCK"
            return (self.current_q_deg.copy(), False)
        self.paused_reason = ""

        seg = self.active_plan.segments[self.seg_idx]
        if seg.name == "VISION_VERIFY_LID_SEATED" and not self._vision_done_for_plan:
            self._vision_done_for_plan = True
            obs = lid_observation_fn() if lid_observation_fn is not None else None
            self.last_vision = self.verifier.verify(obs)
            self.lid_seating_verified = bool(self.last_vision.get("pass", False))
            if not self.lid_seating_verified:
                # Never lock a mis-seated lid: abort fastening, retract and raise the alarm to the operator.
                self.vision_fail_count += 1
                self.aborted_reason = f"LID_SEATING_VISION_FAIL:{self.last_vision.get('reason', '')}"
                abort_segs = self.planner.plan_abort_retract(self.current_q_deg)
                self.active_plan.segments = self.active_plan.segments[: self.seg_idx] + abort_segs
                seg = self.active_plan.segments[self.seg_idx]

        self.seg_elapsed += max(0.0, float(dt))
        while self.active_plan is not None and self.seg_elapsed >= seg.duration_sec:
            overflow = self.seg_elapsed - seg.duration_sec
            self.current_q_deg = seg.joints_deg[-1].copy()
            self._apply_segment_side_effects(seg, 1.0)
            if seg.seals_overpack_on_end:
                self.lever_latch_verified = True
                self.band_hoop_tension_n = LEVER_BAND_HOOP_TENSION_N
                self.overpack_lid_sealed = True
            self.seg_idx += 1
            if self.seg_idx >= len(self.active_plan.segments):
                if not self.aborted_reason:
                    self.completed_count += 1
                self.active_plan = None
                return (self.current_q_deg.copy(), False)
            seg = self.active_plan.segments[self.seg_idx]
            self.seg_elapsed = overflow
            if seg.name == "VISION_VERIFY_LID_SEATED" and not self._vision_done_for_plan:
                # Vision must run at the *start* of its segment; re-enter on the next tick
                self.seg_elapsed = 0.0
                return (self.current_q_deg.copy(), False)

        ts, qs = seg.times_sec, seg.joints_deg
        t = min(max(0.0, self.seg_elapsed), float(ts[-1]))
        i = min(max(int(np.searchsorted(ts, t, side="right")) - 1, 0), len(ts) - 2)
        span = float(ts[i + 1] - ts[i])
        f = (t - float(ts[i])) / span if span > 1e-9 else 1.0
        self.current_q_deg = qs[i] + (qs[i + 1] - qs[i]) * f
        self._apply_segment_side_effects(seg, t / max(1e-6, float(ts[-1])))
        is_moving = len(qs) > 2 or not np.allclose(qs[0], qs[-1])
        return (self.current_q_deg.copy(), is_moving)

    def _apply_segment_side_effects(self, seg: FastenerPhaseSegment, progress: float) -> None:
        if seg.lever_from_deg is not None and seg.lever_to_deg is not None:
            # Roller first travels 13 deg of free stroke before contacting the open lever, then folds it over-centre
            p = max(0.0, min(1.0, float(progress)))
            free = 13.0 / (abs(ROLLER_ARC_START_DEG - ROLLER_ARC_END_DEG))
            pl = 0.0 if p <= free else (p - free) / (1.0 - free)
            self.toggle_lever_angle_deg = float(seg.lever_from_deg + (seg.lever_to_deg - seg.lever_from_deg) * pl)
            self.band_hoop_tension_n = LEVER_BAND_HOOP_TENSION_N * max(0.0, (pl - 0.6) / 0.4) if pl > 0.6 else 0.0

    def get_status_dict(self) -> Dict:
        return {
            "arm_id": "arm_3",
            "model": "Kawasaki_RS080N",
            "role": "VBAND_LEVER_FASTENER",
            "phase": self.current_phase,
            "busy": self.is_busy,
            "fastening_mode": FASTENING_MODE,
            "tool_mass_kg": FASTENER_TOOL_MASS_KG,
            "lid_seating_verified": self.lid_seating_verified,
            "vision": dict(self.last_vision),
            "toggle_lever_angle_deg": round(float(self.toggle_lever_angle_deg), 1),
            "band_hoop_tension_n": round(float(self.band_hoop_tension_n), 1),
            "lever_latch_verified": self.lever_latch_verified,
            "overpack_lid_sealed": self.overpack_lid_sealed,
            "joints_deg": {n: round(float(v), 2) for n, v in zip(KAWASAKI_JOINT_NAMES, self.current_q_deg)},
            "paused_reason": self.paused_reason,
            "aborted_reason": self.aborted_reason,
            "vision_fail_count": self.vision_fail_count,
            "completed_count": self.completed_count,
        }


# --------------------------------------------------------------------------------------------------------------
# Isaac Sim live rig
# --------------------------------------------------------------------------------------------------------------
class KawasakiFastenerRig:
    """Live Isaac Sim 5.1 articulation for `ARM #3` (RS080N + compact cam-roller closer + wrist camera)."""

    def __init__(self, world, stage, facility_cfg: Dict, *, prim_path: str = DEFAULT_ARM3_PRIM_PATH,
                 enable_arm3: bool = True, verifier: Optional[LidSeatingVerifier] = None):
        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.prim_path = prim_path
        self.enable_arm3 = bool(enable_arm3)
        self.planner = KawasakiFastenerPlanner(facility_cfg)
        self.executor = KawasakiFastenerExecutor(self.planner, verifier=verifier)
        self.art = None
        self._ctrl = None
        self._dof_indices: List[int] = []
        self._prev_full: Optional[np.ndarray] = None
        self._status_led_shader = None
        self._last_anim_key: Tuple = ()
        self.wrist_camera_path: str = f"{prim_path}/link6/FastenerTool/WristCamera/Camera"
        if self.enable_arm3:
            self._spawn_rs080n_and_tool()

    def _resolve_usd_url(self) -> str:
        local_cache = KAWASAKI_DIR.parent / "scene" / "assets" / "robots" / "nvidia_kawasaki" / KAWASAKI_USD_REL_PATH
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

    def _spawn_rs080n_and_tool(self) -> None:
        from isaacsim.core.api.objects import FixedCylinder
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

        bx, by, bz = self.planner.base_xyz
        if not self.stage.GetPrimAtPath("/World/Facility/TeammateRobots/ARM3_Pedestal").IsValid():
            self.world.scene.add(
                FixedCylinder("/World/Robots/ARM3_Pedestal", name="arm3_kawasaki_pedestal",
                              position=np.array([bx, by, bz / 2.0]), radius=0.38, height=bz,
                              color=np.array([0.20, 0.22, 0.25]))
            )
        add_reference_to_stage(self._resolve_usd_url(), self.prim_path)
        rprim = self.stage.GetPrimAtPath(self.prim_path)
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
        for p in Usd.PrimRange(rprim):
            if p.IsA(UsdPhysics.Joint):
                j = UsdPhysics.Joint(p)
                if not j.GetBody0Rel().GetTargets():
                    j.CreateLocalPos0Attr().Set(Gf.Vec3f(float(bx), float(by), float(bz)))
                    j.CreateLocalRot0Attr().Set(q_base_f)
        for rel_name in BUILTIN_RG2_REL_PRIMS:
            gp = self.stage.GetPrimAtPath(f"{self.prim_path}/{rel_name}")
            if gp and gp.IsValid():
                gp.SetActive(False)

        link6 = f"{self.prim_path}/link6"
        if self.stage.GetPrimAtPath(link6).IsValid():
            root = f"{link6}/FastenerTool"
            UsdGeom.Xform.Define(self.stage, root)

            def _mat(path: str, rgb, metal: float, rough: float):
                mp = self.stage.GetPrimAtPath(path)
                if mp and mp.IsValid():
                    return UsdShade.Material(mp)
                m = UsdShade.Material.Define(self.stage, path)
                sh = UsdShade.Shader.Define(self.stage, f"{path}/Shader")
                sh.CreateIdAttr("UsdPreviewSurface")
                sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
                sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
                sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
                m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
                return m

            m_dark = _mat("/World/Robots/Looks/FastenerToolDark", (0.14, 0.16, 0.18), 0.45, 0.55)
            m_steel = _mat("/World/Robots/Looks/FastenerToolSteel", (0.50, 0.54, 0.58), 0.70, 0.36)
            m_orange = _mat("/World/Robots/Looks/FastenerToolOrange", (0.92, 0.38, 0.08), 0.2, 0.55)
            m_glass = _mat("/World/Robots/Looks/WristCamLens", (0.04, 0.05, 0.08), 0.1, 0.08)

            def _cyl(sub: str, xyz, rad: float, h: float, mat):
                c = UsdGeom.Cylinder.Define(self.stage, f"{root}/{sub}")
                c.CreateAxisAttr("Z")
                c.CreateRadiusAttr(float(rad))
                c.CreateHeightAttr(float(h))
                UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*xyz))
                UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(mat)
                return c

            def _box(sub: str, xyz, size, mat):
                b = UsdGeom.Cube.Define(self.stage, f"{root}/{sub}")
                b.CreateSizeAttr(1.0)
                bxf = UsdGeom.Xformable(b)
                bxf.AddTranslateOp().Set(Gf.Vec3d(*xyz))
                bxf.AddScaleOp().Set(Gf.Vec3f(*size))
                UsdShade.MaterialBindingAPI.Apply(b.GetPrim()).Bind(mat)
                return b

            # link6 +Z points along the tool axis (world DOWN when ik_down). Compact closer: flange -> body -> roller.
            _cyl("IsoFlangePlate", (0.0, 0.0, 0.015), 0.080, 0.030, m_dark)
            _box("CloserActuatorBody", (0.0, 0.0, 0.085), (0.110, 0.090, 0.110), m_dark)
            _box("RollerFork", (0.0, 0.0, 0.170), (0.050, 0.060, 0.060), m_steel)
            _cyl("CamRoller", (0.0, 0.0, FASTENER_TOOL_TCP_Z_M - 0.008), 0.026, 0.050, m_orange)
            # Wrist camera module looking along the tool axis at the lid rim / V-band clevis
            _box("WristCamera/Housing", (0.085, 0.0, 0.070), (0.050, 0.060, 0.070), m_dark)
            _cyl("WristCamera/Lens", (0.085, 0.0, 0.110), 0.017, 0.014, m_glass)
            cam = UsdGeom.Camera.Define(self.stage, self.wrist_camera_path)
            cam.GetFocalLengthAttr().Set(10.0)
            cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.02, 20.0))
            cxf = UsdGeom.Xformable(cam)
            cxf.AddTranslateOp().Set(Gf.Vec3d(0.085, 0.0, 0.118))
            cxf.AddRotateXOp().Set(180.0)  # camera looks along its -Z -> flip to look along link6 +Z (down)
            led = UsdShade.Material.Define(self.stage, "/World/Robots/Looks/FastenerStatusLED")
            led_sh = UsdShade.Shader.Define(self.stage, "/World/Robots/Looks/FastenerStatusLED/Shader")
            led_sh.CreateIdAttr("UsdPreviewSurface")
            led_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.25, 0.72, 0.95))
            led_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.10, 0.35, 0.50))
            led.CreateSurfaceOutput().ConnectToSource(led_sh.ConnectableAPI(), "surface")
            _cyl("StatusLEDRing", (0.0, 0.0, 0.034), 0.084, 0.008, led)
            self._status_led_shader = led_sh

        art_roots = [p.GetPath().pathString for p in Usd.PrimRange(rprim) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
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
        full = np.zeros(len(names), dtype=float)
        for jn, q_deg in zip(KAWASAKI_JOINT_NAMES, self.planner.home_q_arr):
            if jn in idx_map:
                full[idx_map[jn]] = math.radians(float(q_deg))
        self.art.set_joint_positions(full)
        self._prev_full = full.copy()
        print(f"[KawasakiFastenerRig] ARM #3 RS080N ready at {self.planner.base_xyz} (V-band lever fastener + wrist camera)")

    def start_fasten_cycle(self) -> KawasakiFastenTrajectoryPlan:
        plan = self.planner.plan_vband_fasten()
        self._last_anim_key = ()
        self.executor.start_plan(plan)
        return plan

    def handle_json_command(self, payload: str) -> Dict:
        try:
            data = json.loads(payload)
        except Exception as exc:
            return {"ok": False, "arm_id": "arm_3", "reason": f"JSON_ERROR:{exc}"}
        action = str(data.get("action", "")).upper()
        if action in ("FASTEN_VBAND", "SEAL_LID", "START"):
            if self.executor.is_busy:
                return {"ok": False, "arm_id": "arm_3", "reason": "BUSY"}
            plan = self.start_fasten_cycle()
            return {"ok": True, "arm_id": "arm_3", "fastening_mode": plan.fastening_mode, "duration_sec": round(plan.total_duration_sec, 2)}
        return {"ok": False, "arm_id": "arm_3", "reason": f"UNKNOWN_ACTION:{action}"}

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        arm2_busy: bool = False,
        vband_closure: Optional[Dict[str, object]] = None,
        lid_observation_fn: Optional[Callable[[], Optional[LidSeatingObservation]]] = None,
    ) -> Tuple[Dict, bool]:
        """Advance `ARM #3`. Returns `(status_dict, cycle_finished_and_clear)`."""
        if not self.enable_arm3:
            return (self.executor.get_status_dict(), False)
        from isaacsim.core.utils.types import ArticulationAction

        estop = bool(getattr(door_ctrl, "estop_active", False)) if door_ctrl is not None else False
        breach = False
        if door_ctrl is not None and "hotcell_exit_airlock" in door_ctrl.doors:
            breach = (not door_ctrl.doors["hotcell_exit_airlock"].is_closed) and (not self.executor.overpack_lid_sealed)
        prev_completed = self.executor.completed_count
        q6, is_moving = self.executor.step(
            dt, estop_active=estop, arm2_in_shared_zone=bool(arm2_busy),
            hotcell_containment_breach=breach, lid_observation_fn=lid_observation_fn,
        )

        anim_key = (round(self.executor.toggle_lever_angle_deg, 1), self.executor.lever_latch_verified,
                    self.executor.current_phase.split(":")[0])
        if anim_key != self._last_anim_key:
            from pxr import Gf

            self._last_anim_key = anim_key
            if vband_closure:
                rot = vband_closure.get("lever_rot_op")
                kop = vband_closure.get("keeper_op")
                if rot is not None:
                    rot.Set(-float(self.executor.toggle_lever_angle_deg))
                if kop is not None:
                    kop.Set(Gf.Vec3d(0.022, 0.155, 0.002 if self.executor.lever_latch_verified else 0.028))
            if self._status_led_shader is not None:
                phase = self.executor.current_phase
                if self.executor.overpack_lid_sealed:
                    rgb, em = Gf.Vec3f(0.12, 0.88, 0.34), Gf.Vec3f(0.06, 0.55, 0.18)   # green: latched & sealed
                elif self.executor.aborted_reason:
                    rgb, em = Gf.Vec3f(0.95, 0.12, 0.10), Gf.Vec3f(0.60, 0.04, 0.03)   # red: vision FAIL abort
                elif phase.startswith("VISION_VERIFY"):
                    rgb, em = Gf.Vec3f(0.85, 0.25, 0.95), Gf.Vec3f(0.45, 0.10, 0.55)   # violet: wrist-cam inspecting
                elif phase.startswith("FASTEN_LEVER"):
                    rgb, em = Gf.Vec3f(0.98, 0.52, 0.08), Gf.Vec3f(0.65, 0.28, 0.04)   # amber: closing lever
                else:
                    rgb, em = Gf.Vec3f(0.25, 0.72, 0.95), Gf.Vec3f(0.10, 0.35, 0.50)   # blue: standby / transit
                self._status_led_shader.GetInput("diffuseColor").Set(rgb)
                self._status_led_shader.GetInput("emissiveColor").Set(em)

        if self.art is not None and self._ctrl is not None:
            full = np.zeros(len(self.art.dof_names), dtype=float)
            for idx_dof, q_val in zip(self._dof_indices, q6):
                full[idx_dof] = math.radians(float(q_val))
            dq = np.zeros_like(full)
            if is_moving and self._prev_full is not None and dt > 1e-5:
                dq = (full - self._prev_full) / float(dt)
            self._prev_full = full.copy()
            self._ctrl.apply_action(ArticulationAction(joint_positions=full, joint_velocities=dq))

        finished_ok = (self.executor.completed_count > prev_completed) and not self.executor.is_busy
        return (self.executor.get_status_dict(), finished_ok)
