"""Built-in Standalone Closed-Loop Autonomous Patrol Driver for Nova Carter AMR.

100% CPU import-safe (zero top-level `pxr`, `omni`, or `rclpy` imports).
Drives `Nova Carter` smoothly around Clean Bays (`Bay B -> Bay A`) and Quarantine Isolation Bays (`Q2 -> Q1`)
via the interlocked Dual-Door Patrol Airlock (`patrol_airlock_north` / `patrol_airlock_south`) whenever external
ROS 2 `Nav2` is not driving `/nova_carter/cmd_vel` (e.g., `--no-ros2` or `--demo-patrol` live GUI mode):
- Enforces strict Dual-Door Airlock Interlock (never requests one door open until partner door is 100% closed)
  and mandatory 3-Stage Decontamination (`from_quarantine=True`) when returning South -> North.
- Automatically yields right-of-way (`0.0 m/s` smooth brake) whenever `Forklift B` is within `2.60 m`.
- Computes Differential-Drive wheel velocities `(omega_left, omega_right)` with smooth acceleration/deceleration.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple


CARTER_WHEEL_RADIUS_M: float = 0.140
CARTER_WHEEL_BASE_M: float = 0.4132


def _wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class PatrolStageSpec:
    name: str
    xy: Tuple[float, float]
    max_speed_mps: float = 0.52
    gate_action: str = ""  # "" | "ENTER_AIRLOCK_FROM_NORTH" | "EXIT_AIRLOCK_TO_SOUTH" | "CLOSE_SOUTH_AFTER_EXIT" | "ENTER_AIRLOCK_FROM_SOUTH" | "EXIT_AIRLOCK_TO_NORTH_DECON" | "CLOSE_NORTH_AFTER_EXIT"
    dwell_sec: float = 0.35


class StandalonePatrolPlanner:
    """Closed-loop patrol state machine with Dual-Door Airlock handshake & Forklift B yielding."""

    def __init__(self, facility_cfg: Dict, *, yield_dist_m: float = 2.60):
        self.cfg = facility_cfg
        self.yield_dist_m = float(yield_dist_m)
        pc = facility_cfg.get("robots", {}).get("patrol_carter", {})
        home = tuple(map(float, pc.get("home_safe_xy", [33.60, 13.20])))
        n_wait = tuple(map(float, pc.get("airlock_north_wait_xy", [33.60, 12.35])))
        inside = tuple(map(float, pc.get("airlock_inside_xy", [33.60, 9.60])))
        s_wait = tuple(map(float, pc.get("airlock_south_wait_xy", [33.60, 6.85])))
        q_safe = tuple(map(float, pc.get("q_safe_xy", [33.60, 2.50])))

        sz = facility_cfg.get("storage_zones", {})
        bay_b = tuple(map(float, sz.get("B", {}).get("entry_xy", [29.92, 12.35])))
        bay_a = tuple(map(float, sz.get("A", {}).get("entry_xy", [25.72, 12.35])))
        q2 = tuple(map(float, sz.get("Q2", {}).get("entry_xy", [29.92, 2.50])))
        q1 = tuple(map(float, sz.get("Q1", {}).get("entry_xy", [25.72, 2.50])))

        self.route: List[PatrolStageSpec] = [
            PatrolStageSpec("CLEAN_AISLE_ENTRY", n_wait, max_speed_mps=0.45, dwell_sec=0.20),
            PatrolStageSpec("PATROL_BAY_B_LOW", bay_b, max_speed_mps=0.55, dwell_sec=0.80),
            PatrolStageSpec("PATROL_BAY_A_MID", bay_a, max_speed_mps=0.55, dwell_sec=0.90),
            PatrolStageSpec("RETURN_BAY_B", bay_b, max_speed_mps=0.55, dwell_sec=0.20),
            PatrolStageSpec("AIRLOCK_NORTH_APPROACH", n_wait, max_speed_mps=0.40, gate_action="ENTER_AIRLOCK_FROM_NORTH", dwell_sec=0.25),
            PatrolStageSpec("AIRLOCK_VESTIBULE_SOUTHBOUND", inside, max_speed_mps=0.32, gate_action="EXIT_AIRLOCK_TO_SOUTH", dwell_sec=0.30),
            PatrolStageSpec("AIRLOCK_SOUTH_CLEAR", s_wait, max_speed_mps=0.36, gate_action="CLOSE_SOUTH_AFTER_EXIT", dwell_sec=0.20),
            PatrolStageSpec("QUARANTINE_EAST_CORNER", q_safe, max_speed_mps=0.52, dwell_sec=0.20),
            PatrolStageSpec("PATROL_Q2_OVERPACKS", q2, max_speed_mps=0.52, dwell_sec=0.80),
            PatrolStageSpec("PATROL_Q1_OVERPACKS", q1, max_speed_mps=0.52, dwell_sec=0.90),
            PatrolStageSpec("RETURN_QUARANTINE_CORNER", q_safe, max_speed_mps=0.52, dwell_sec=0.20),
            PatrolStageSpec("AIRLOCK_SOUTH_APPROACH", s_wait, max_speed_mps=0.40, gate_action="ENTER_AIRLOCK_FROM_SOUTH", dwell_sec=0.25),
            PatrolStageSpec("AIRLOCK_VESTIBULE_3STAGE_DECON", inside, max_speed_mps=0.32, gate_action="EXIT_AIRLOCK_TO_NORTH_DECON", dwell_sec=0.30),
            PatrolStageSpec("AIRLOCK_NORTH_CLEAR", n_wait, max_speed_mps=0.36, gate_action="CLOSE_NORTH_AFTER_EXIT", dwell_sec=0.20),
            PatrolStageSpec("HOME_SAFE_CHECKPOINT", home, max_speed_mps=0.42, dwell_sec=0.80),
        ]
        self.stage_idx: int = 0
        self.state: str = "PATROLLING"
        self._dwell_remaining: float = 0.0
        self._arrived_current: bool = False
        self.current_v_mps: float = 0.0
        self.current_w_radps: float = 0.0
        self.laps_completed: int = 0
        self.last_dose_msvh: float = 0.02
        self.dose_spike_alert: bool = False

    def _gate_ready_to_leave(self, gate_action: str, door_ctrl) -> bool:
        if not gate_action or door_ctrl is None:
            return True
        dn = door_ctrl.doors.get("patrol_airlock_north")
        ds = door_ctrl.doors.get("patrol_airlock_south")
        if dn is None or ds is None:
            return True

        if gate_action == "ENTER_AIRLOCK_FROM_NORTH":
            if not ds.is_closed:
                door_ctrl.request_close("patrol_airlock_south", "nova_carter")
                return False
            if not dn.target_open:
                door_ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=False)
            return dn.open_fraction >= 0.88

        if gate_action == "EXIT_AIRLOCK_TO_SOUTH":
            if not dn.is_closed:
                door_ctrl.request_close("patrol_airlock_north", "nova_carter")
                return False
            if not ds.target_open:
                door_ctrl.request_open("patrol_airlock_south", "nova_carter", from_quarantine=False)
            return ds.open_fraction >= 0.88

        if gate_action == "CLOSE_SOUTH_AFTER_EXIT":
            if not ds.is_closed and ds.target_open:
                door_ctrl.request_close("patrol_airlock_south", "nova_carter")
            return True

        if gate_action == "ENTER_AIRLOCK_FROM_SOUTH":
            if not dn.is_closed:
                door_ctrl.request_close("patrol_airlock_north", "nova_carter")
                return False
            if not ds.target_open:
                door_ctrl.request_open("patrol_airlock_south", "nova_carter", from_quarantine=False)
            return ds.open_fraction >= 0.88

        if gate_action == "EXIT_AIRLOCK_TO_NORTH_DECON":
            if not ds.is_closed:
                door_ctrl.request_close("patrol_airlock_south", "nova_carter")
                return False
            if not dn.target_open and dn.decon_timer_remaining <= 0.0:
                door_ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
            return dn.open_fraction >= 0.88

        if gate_action == "CLOSE_NORTH_AFTER_EXIT":
            if not dn.is_closed and dn.target_open:
                door_ctrl.request_close("patrol_airlock_north", "nova_carter")
            return True

        return True

    def step(
        self,
        dt: float,
        carter_xy: Tuple[float, float],
        carter_yaw_rad: float,
        *,
        door_ctrl=None,
        forklift_xy: Optional[Tuple[float, float]] = None,
        ambient_dose_msvh: float = 0.02,
    ) -> Tuple[float, float, Dict]:
        """Compute smooth `(v_mps, w_radps, status_dict)` for Nova Carter."""
        dt = max(1e-4, float(dt))
        self.last_dose_msvh = float(ambient_dose_msvh)
        self.dose_spike_alert = self.last_dose_msvh >= 1.0

        if door_ctrl is not None and getattr(door_ctrl, "estop_active", False):
            self.state = "ESTOP_HOLD"
            self.current_v_mps = 0.0
            self.current_w_radps = 0.0
            return (0.0, 0.0, self.get_status_dict(carter_xy))

        # Right-of-way yield when Forklift B is within 2.60 m
        if forklift_xy is not None:
            d_fk = math.hypot(carter_xy[0] - forklift_xy[0], carter_xy[1] - forklift_xy[1])
            if d_fk <= self.yield_dist_m:
                self.state = "YIELD_TO_FORKLIFT"
                self.current_v_mps = max(0.0, self.current_v_mps - 0.90 * dt)
                self.current_w_radps = 0.0
                return (self.current_v_mps, 0.0, self.get_status_dict(carter_xy))

        stg = self.route[self.stage_idx]
        dx = stg.xy[0] - carter_xy[0]
        dy = stg.xy[1] - carter_xy[1]
        dist = math.hypot(dx, dy)

        if dist <= 0.22 or self._arrived_current:
            self._arrived_current = True
            self.current_v_mps = max(0.0, self.current_v_mps - 1.1 * dt)
            self.current_w_radps = 0.0
            if self._dwell_remaining <= 0.0:
                self._dwell_remaining = max(0.05, stg.dwell_sec)
            self._dwell_remaining = max(0.0, self._dwell_remaining - dt)
            gate_ok = self._gate_ready_to_leave(stg.gate_action, door_ctrl)
            self.state = f"HOLD_AIRLOCK:{stg.name}" if not gate_ok else f"AT_{stg.name}"
            if self._dwell_remaining <= 0.0 and gate_ok:
                self._arrived_current = False
                self._dwell_remaining = 0.0
                self.stage_idx = (self.stage_idx + 1) % len(self.route)
                if self.stage_idx == 0:
                    self.laps_completed += 1
            return (0.0, 0.0, self.get_status_dict(carter_xy))

        self.state = f"TRANSIT:{stg.name}"
        desired_yaw = math.atan2(dy, dx)
        yaw_err = _wrap_pi(desired_yaw - carter_yaw_rad)

        # Pivot smoothly in place when heading error > 32 deg so Carter stays centered in 2.0m airlock doors!
        w_cmd = max(-1.25, min(1.25, 2.2 * yaw_err))
        if abs(yaw_err) > 0.56:
            v_target = 0.0
        else:
            v_brake = math.sqrt(max(0.0, 2.0 * 0.45 * dist))
            align_scale = max(0.25, math.cos(yaw_err))
            v_target = min(stg.max_speed_mps, v_brake) * align_scale

        if self.current_v_mps < v_target:
            self.current_v_mps = min(v_target, self.current_v_mps + 0.55 * dt)
        else:
            self.current_v_mps = max(v_target, self.current_v_mps - 0.80 * dt)
        self.current_w_radps = w_cmd
        return (self.current_v_mps, self.current_w_radps, self.get_status_dict(carter_xy))

    @staticmethod
    def twist_to_wheel_radps(v_mps: float, w_radps: float) -> Tuple[float, float]:
        wl = (float(v_mps) - 0.5 * float(w_radps) * CARTER_WHEEL_BASE_M) / CARTER_WHEEL_RADIUS_M
        wr = (float(v_mps) + 0.5 * float(w_radps) * CARTER_WHEEL_BASE_M) / CARTER_WHEEL_RADIUS_M
        return (wl, wr)

    def get_status_dict(self, xy: Tuple[float, float]) -> Dict:
        return {
            "state": self.state,
            "target_stage": self.route[self.stage_idx].name,
            "xy": [round(float(xy[0]), 3), round(float(xy[1]), 3)],
            "speed_mps": round(float(self.current_v_mps), 3),
            "dose_msvh": round(float(self.last_dose_msvh), 3),
            "dose_spike_alert": self.dose_spike_alert,
            "laps_completed": self.laps_completed,
        }


class StandalonePatrolRig:
    """Isaac Sim 5.1 Differential-Wheel Articulation Driver for Nova Carter in standalone (`--no-ros2`) mode."""

    def __init__(self, world, stage, facility_cfg: Dict, carter_prim_path: str = "/World/Robots/NovaCarter"):
        from isaacsim.core.prims import SingleArticulation
        from pxr import Usd, UsdPhysics

        self.world = world
        self.stage = stage
        self.prim_path = carter_prim_path
        self.planner = StandalonePatrolPlanner(facility_cfg)
        self.art = None
        self.left_idx: int = -1
        self.right_idx: int = -1

        rprim = stage.GetPrimAtPath(carter_prim_path)
        if rprim and rprim.IsValid():
            # Deactivate built-in ROS 2 twist / DifferentialController ActionGraphs so they don't write 0.0 wheel velocity!
            for p in Usd.PrimRange(rprim):
                tname = p.GetTypeName()
                pname = p.GetName().lower()
                if tname == "OmniGraph" and any(k in pname for k in ("ros", "differential", "twist", "control", "action")):
                    p.SetActive(False)
            art_roots = [
                p.GetPath().pathString
                for p in Usd.PrimRange(rprim)
                if p.HasAPI(UsdPhysics.ArticulationRootAPI)
            ]
            art_path = art_roots[0] if art_roots else f"{carter_prim_path}/chassis_link"
            if stage.GetPrimAtPath(art_path).IsValid():
                self.art = world.scene.add(SingleArticulation(art_path, name="nova_carter_standalone_patrol"))

    def initialize_after_reset(self) -> None:
        import numpy as np

        if self.art is None:
            return
        self.art.initialize()
        names = list(self.art.dof_names)
        for cand_l in ("joint_wheel_left", "left_wheel_joint"):
            if cand_l in names:
                self.left_idx = names.index(cand_l)
                break
        for cand_r in ("joint_wheel_right", "right_wheel_joint"):
            if cand_r in names:
                self.right_idx = names.index(cand_r)
                break
        if self.left_idx >= 0 and self.right_idx >= 0:
            ctrl = self.art.get_articulation_controller()
            kp, kd = [np.array(x, float).reshape(-1) for x in ctrl.get_gains()]
            kp[self.left_idx] = 0.0
            kp[self.right_idx] = 0.0
            kd[self.left_idx] = max(1.0e4, float(kd[self.left_idx]))
            kd[self.right_idx] = max(1.0e4, float(kd[self.right_idx]))
            ctrl.set_gains(kp, kd)
        print(
            f"[StandalonePatrolRig] Nova Carter autonomous patrol active "
            f"(wheels=({self.left_idx}, {self.right_idx}), DOFs={names})",
            flush=True,
        )

    def get_world_xy_and_yaw(self) -> Tuple[Tuple[float, float], float]:
        from isaacsim.core.utils.rotations import quat_to_euler_angles

        if self.art is not None:
            pos, quat = self.art.get_world_pose()
            yaw = float(quat_to_euler_angles(quat, degrees=False)[2])
            return ((float(pos[0]), float(pos[1])), yaw)
        return ((33.60, 13.20), math.pi)

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        forklift_xy: Optional[Tuple[float, float]] = None,
        ambient_dose_msvh: float = 0.02,
    ) -> Dict:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        xy, yaw = self.get_world_xy_and_yaw()
        v, w, status = self.planner.step(
            dt,
            xy,
            yaw,
            door_ctrl=door_ctrl,
            forklift_xy=forklift_xy,
            ambient_dose_msvh=ambient_dose_msvh,
        )
        if self.art is not None and self.left_idx >= 0 and self.right_idx >= 0:
            wl, wr = self.planner.twist_to_wheel_radps(v, w)
            self.art.apply_action(
                ArticulationAction(
                    joint_velocities=np.array([wl, wr], dtype=float),
                    joint_indices=np.array([self.left_idx, self.right_idx]),
                )
            )
        return status
