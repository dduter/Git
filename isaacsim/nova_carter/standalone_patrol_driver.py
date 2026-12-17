"""Built-in Standalone Closed-Loop Autonomous Patrol Driver for Nova Carter AMR.

100% CPU import-safe (zero top-level `pxr`, `omni`, or `rclpy` imports).
Drives `Nova Carter` smoothly around Clean Bays (`Bay B -> Bay A`) and Quarantine Isolation Bays (`Q2 -> Q1`)
via the interlocked Dual-Door Patrol Airlock (`patrol_airlock_north` / `patrol_airlock_south`) whenever external
ROS 2 `Nav2` is not driving `/nova_carter/cmd_vel` (e.g., `--no-ros2` or `--demo-patrol` live GUI mode):
- Enforces strict Dual-Door Airlock Interlock (never requests one door open until partner door is 100% closed)
  and mandatory 3-Stage Decontamination (`from_quarantine=True`) when returning South -> North.
- Automatically yields right-of-way (`0.0 m/s` smooth brake) whenever `Forklift B` is within `2.60 m`.
- [한글] 지게차가 임무 중(`forklift_busy`)이면 순찰로봇이 멈춰 서서 길을 막지 않고 가장 가까운 에어락 안으로 피한다.
  지게차는 AMR 이 1.45 m 안이면 안전 정지하므로, 둘 다 멈추면 서로 기다리는 교착이 생긴다 (Isaac에서 확인).
- Computes Differential-Drive wheel velocities `(omega_left, omega_right)` with smooth acceleration/deceleration.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple

from nova_carter.pallet_inspection import Viewpoint, build_viewpoints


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
    view: Optional[Viewpoint] = None  # 있으면 팔레트를 향해 돌아선 뒤 촬영·판독
    arrive_tol_m: float = 0.22


class StandalonePatrolPlanner:
    """Closed-loop patrol state machine with Dual-Door Airlock handshake & Forklift B yielding."""

    def __init__(self, facility_cfg: Dict, *, yield_dist_m: float = 2.60, patrol_interval_sec: float = 600.0, laps_per_patrol: int = 3, inspect_pallets: bool = True):
        self.cfg = facility_cfg
        self.yield_dist_m = float(yield_dist_m)
        self.patrol_interval_sec = max(0.0, float(patrol_interval_sec))
        self.laps_per_patrol = max(1, int(laps_per_patrol))
        pc = facility_cfg.get("robots", {}).get("patrol_carter", {})
        self.home_xy = tuple(map(float, pc.get("home_safe_xy", [25.20, 17.80])))
        n_wait = tuple(map(float, pc.get("airlock_north_wait_xy", [24.60, 12.35])))
        inside = tuple(map(float, pc.get("airlock_inside_xy", [24.60, 9.60])))
        s_wait = tuple(map(float, pc.get("airlock_south_wait_xy", [24.60, 6.85])))
        q_safe = tuple(map(float, pc.get("q_safe_xy", [24.60, 5.20])))

        views = build_viewpoints(facility_cfg) if inspect_pallets else []
        front = sorted((v for v in views if v.side == "FRONT"), key=lambda v: v.stand_xy[0])
        mid = sorted(
            (v for v in views if v.side in ("MID_S", "MID_N")),
            key=lambda v: (-round(v.stand_xy[0], 2), v.side),
        )
        rear = sorted((v for v in views if v.side == "REAR"), key=lambda v: v.stand_xy[0])

        def stop(v: Viewpoint, tol: float = 0.08) -> PatrolStageSpec:
            return PatrolStageSpec(f"INSPECT_{v.vid}", v.stand_xy, max_speed_mps=0.45, dwell_sec=0.30, view=v, arrive_tol_m=tol)

        def move(name: str, x: float, y: float, tol: float = 0.04) -> PatrolStageSpec:
            return PatrolStageSpec(name, (x, y), max_speed_mps=0.45, dwell_sec=0.05, arrive_tol_m=tol)

        sz = facility_cfg.get("storage_zones", {})
        clean: List[PatrolStageSpec] = []
        if front and rear:
            cols = sorted({round(v.stand_xy[0], 3) for v in front + rear})
            west_x = min(self.home_xy[0], cols[0] - 1.35)
            bay_a_aisle_x = 0.5 * (cols[0] + cols[1]) if len(cols) >= 2 else west_x
            bay_b_aisle_x = 0.5 * (cols[-2] + cols[-1]) if len(cols) >= 4 else bay_a_aisle_x
            rear_y = rear[0].stand_xy[1]
            front_y = front[0].stand_xy[1]
            mid_y = sum(v.stand_xy[1] for v in mid) / len(mid) if mid else 0.5 * (front_y + rear_y)

            # 북쪽 뒤 통로(서->동) -> B 팔레트 사이 세로 통로 -> 가운데 통로 양면 점검(동->서) -> A 팔레트 사이 세로 통로 -> 앞줄(서->동)
            clean.append(move("REAR_AISLE_ENTRY", west_x, rear_y))
            clean.extend(stop(v) for v in rear)
            if mid:
                clean.append(move("BAY_B_AISLE_TOP", bay_b_aisle_x, rear_y))
                clean.append(move("BAY_B_AISLE_MID", bay_b_aisle_x, mid_y))
                clean.extend(stop(v) for v in mid)
                clean.append(move("BAY_A_AISLE_MID", bay_a_aisle_x, mid_y))
                clean.append(move("BAY_A_AISLE_FRONT", bay_a_aisle_x, front_y))
            else:
                clean.append(move("REAR_AISLE_EXIT", west_x, rear_y))
                clean.append(move("FRONT_ROW_ENTRY", west_x, front_y))
            clean.extend(stop(v) for v in front)
        if not clean:
            clean = [
                PatrolStageSpec("PATROL_BAY_B_MID", tuple(map(float, sz["B"]["entry_xy"])), 0.55, dwell_sec=0.80),
                PatrolStageSpec("PATROL_BAY_A_LOW", tuple(map(float, sz["A"]["entry_xy"])), 0.55, dwell_sec=0.90),
            ]

        q1_slots = [tuple(map(float, s)) for s in sz.get("Q1", {}).get("slots_xy", [])]
        q2_slots = [tuple(map(float, s)) for s in sz.get("Q2", {}).get("slots_xy", [])]
        if len(q1_slots) >= 2 and len(q2_slots) >= 2 and abs(q1_slots[1][0] - q1_slots[0][0]) >= 2.10:
            q1_aisle_x = 0.5 * (q1_slots[0][0] + q1_slots[1][0])
            q2_aisle_x = 0.5 * (q2_slots[0][0] + q2_slots[1][0])
            q_slot_y = 0.5 * (q1_slots[0][1] + q2_slots[0][1])
            q_south_y = max(2.50, q_slot_y - 1.70)
            q_rear_y = min(8.20, q_slot_y + 1.25)
            q_stops = [
                move("Q_SOUTH_WEST", q_safe[0], q_south_y, tol=0.04),
                move("Q1_AISLE_SOUTH", q1_aisle_x, q_south_y, tol=0.04),
                PatrolStageSpec("PATROL_Q1_OVERPACKS", (q1_aisle_x, q_slot_y), 0.42, dwell_sec=0.50, arrive_tol_m=0.05),
                move("Q1_AISLE_REAR", q1_aisle_x, q_rear_y, tol=0.04),
                move("Q2_AISLE_REAR", q2_aisle_x, q_rear_y, tol=0.04),
                PatrolStageSpec("PATROL_Q2_OVERPACKS", (q2_aisle_x, q_slot_y), 0.42, dwell_sec=0.50, arrive_tol_m=0.05),
                move("Q2_AISLE_SOUTH", q2_aisle_x, q_south_y, tol=0.04),
                move("Q_SOUTH_RETURN", q_safe[0], q_south_y, tol=0.04),
            ]
        else:
            q_stops = [
                PatrolStageSpec("PATROL_Q2_OVERPACKS", tuple(map(float, sz["Q2"]["entry_xy"])), 0.52, dwell_sec=0.80),
                PatrolStageSpec("PATROL_Q1_OVERPACKS", tuple(map(float, sz["Q1"]["entry_xy"])), 0.52, dwell_sec=0.90),
            ]

        self.route: List[PatrolStageSpec] = [
            # HOME(북쪽 벽 쪽)에서 뒤쪽 통로 -> 앞줄 -> 청정 레인 -> 에어록 -> 격리 오버팩 순서
            PatrolStageSpec("HOME_SAFE_START", self.home_xy, max_speed_mps=0.42, dwell_sec=3.0),
            *clean,
            PatrolStageSpec("CLEAN_LANE_RETURN", (float(sz["B"]["entry_xy"][0]), n_wait[1]), max_speed_mps=0.55, dwell_sec=0.05),
            PatrolStageSpec("AIRLOCK_NORTH_APPROACH", n_wait, max_speed_mps=0.40, gate_action="ENTER_AIRLOCK_FROM_NORTH", dwell_sec=0.25),
            PatrolStageSpec("AIRLOCK_VESTIBULE_SOUTHBOUND", inside, max_speed_mps=0.32, gate_action="EXIT_AIRLOCK_TO_SOUTH", dwell_sec=0.30),
            PatrolStageSpec("AIRLOCK_SOUTH_CLEAR", s_wait, max_speed_mps=0.36, gate_action="CLOSE_SOUTH_AFTER_EXIT", dwell_sec=0.20),
            PatrolStageSpec("QUARANTINE_SAFE_POINT", q_safe, max_speed_mps=0.52, dwell_sec=0.20),
            *q_stops,
            PatrolStageSpec("RETURN_QUARANTINE_SAFE_POINT", q_safe, max_speed_mps=0.52, dwell_sec=0.20),
            PatrolStageSpec("AIRLOCK_SOUTH_APPROACH", s_wait, max_speed_mps=0.40, gate_action="ENTER_AIRLOCK_FROM_SOUTH", dwell_sec=0.25),
            PatrolStageSpec("AIRLOCK_VESTIBULE_3STAGE_DECON", inside, max_speed_mps=0.32, gate_action="EXIT_AIRLOCK_TO_NORTH_DECON", dwell_sec=0.30),
            PatrolStageSpec("AIRLOCK_NORTH_CLEAR", n_wait, max_speed_mps=0.36, gate_action="CLOSE_NORTH_AFTER_EXIT", dwell_sec=0.20),
            PatrolStageSpec("HOME_SAFE_CHECKPOINT", self.home_xy, max_speed_mps=0.42, dwell_sec=0.80),
        ]
        names = [st.name for st in self.route]
        # [한글] 지게차가 임무 중일 때 피신하는 곳: 에어락 안(통로가 아님). 북쪽에서는 4 -> 5, 남쪽에서는 11 -> 12 단계.
        self._refuge_north = (names.index("AIRLOCK_NORTH_APPROACH"), names.index("AIRLOCK_VESTIBULE_SOUTHBOUND"))
        self._refuge_south = (names.index("AIRLOCK_SOUTH_APPROACH"), names.index("AIRLOCK_VESTIBULE_3STAGE_DECON"))
        self._refuge_hold_names = {names[self._refuge_north[1]], names[self._refuge_south[1]]}
        rect = facility_cfg.get("enclosures", {}).get("patrol_airlock", {}).get("rect_xy", [39.22, 10.02, 41.42, 13.02])
        self._airlock_y = (float(rect[1]), float(rect[3]))
        self.stage_idx: int = 0
        self.state: str = "PATROLLING"
        self._dwell_remaining: float = 0.0
        self._cooldown_remaining: float = 0.0
        self._arrived_current: bool = False
        self.current_v_mps: float = 0.0
        self.current_w_radps: float = 0.0
        self.laps_completed: int = 0
        self.last_dose_msvh: float = 0.02
        self.dose_spike_alert: bool = False
        self._inspect_requested: bool = False
        self._inspect_wait_sec: float = 0.0
        self.inspections: List[Dict] = []

    def _inspect(self, dt: float, view: Viewpoint, carter_xy, yaw: float, inspector) -> Tuple[float, bool]:
        """팔레트를 향해 돌아선 뒤 촬영·판독. 반환 `(w_radps, 끝났는가)`."""
        err = _wrap_pi(math.atan2(view.look_at[1] - carter_xy[1], view.look_at[0] - carter_xy[0]) - yaw)
        if not self._inspect_requested and abs(err) > 0.05:
            self.state = f"FACE:{view.vid}"
            return (math.copysign(max(0.15, min(1.0, 2.2 * abs(err))), err), False)
        if inspector is None:
            return (0.0, True)
        if not self._inspect_requested:
            if hasattr(inspector, "record_dose"):
                inspector.record_dose(view, self.last_dose_msvh, carter_xy)
            inspector.request(view)
            self._inspect_requested = True
            self._inspect_wait_sec = 0.0
        self.state = f"INSPECT:{view.vid}"
        self._inspect_wait_sec += dt
        report = inspector.poll(view.vid)
        if report is None and self._inspect_wait_sec < 20.0:
            return (0.0, False)
        self.inspections.append(report or {"viewpoint": view.vid, "status": "TIMEOUT"})
        self.inspections = self.inspections[-64:]
        return (0.0, True)

    def _redirect_to_refuge(self, carter_xy: Tuple[float, float]) -> None:
        """[한글] 지게차가 임무를 시작하면 지금 있는 쪽(북쪽 청정 / 남쪽 격리 / 에어락 안)의 에어락 안쪽으로 단계를 돌린다."""
        y = float(carter_xy[1])
        y0, y1 = self._airlock_y
        if y > y1 + 0.1:
            approach, inside = self._refuge_north
        elif y < y0 - 0.1:
            approach, inside = self._refuge_south
        else:
            # 이미 에어락 안: 지나온 방향의 안쪽 단계로 (이미 그 단계들 중이면 그대로)
            approach, inside = self._refuge_north if self.stage_idx <= self._refuge_south[0] else self._refuge_south
            if self.stage_idx in (approach, inside):
                return
            self.stage_idx, self._arrived_current, self._dwell_remaining = inside, False, 0.0
            return
        if self.stage_idx not in (approach, inside):
            self.stage_idx, self._arrived_current, self._dwell_remaining = approach, False, 0.0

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
            # 일반 열림 상태로 이미 열려 있더라도 제염 통과 기록이 없으면 닫고 3단계 제염을 거칩니다.
            if not dn.decon_completed_pass:
                if dn.decon_timer_remaining <= 0.0:
                    door_ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
                return False
            return dn.open_fraction >= 0.88 and dn.decon_completed_pass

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
        inspector=None,
        forklift_busy: bool = False,
    ) -> Tuple[float, float, Dict]:
        """Compute smooth `(v_mps, w_radps, status_dict)` for Nova Carter.

        `forklift_busy=True`: 적재·하차가 먼저다. 제자리에서 양보하며 멈추지 않고 가장 가까운 에어락 안으로 피해 있다가,
        지게차가 쉬면 순찰을 이어간다.
        """
        dt = max(1e-4, float(dt))
        self.last_dose_msvh = float(ambient_dose_msvh)
        self.dose_spike_alert = self.last_dose_msvh >= 1.0

        if self._cooldown_remaining > 0.0:
            self._cooldown_remaining = max(0.0, self._cooldown_remaining - dt)
            self.state = "PATROL_INTERVAL_WAIT"
            self.current_v_mps = 0.0
            self.current_w_radps = 0.0
            return (0.0, 0.0, self.get_status_dict(carter_xy))

        if door_ctrl is not None and getattr(door_ctrl, "estop_active", False):
            self.state = "ESTOP_HOLD"
            self.current_v_mps = 0.0
            self.current_w_radps = 0.0
            return (0.0, 0.0, self.get_status_dict(carter_xy))

        if forklift_busy:
            self._redirect_to_refuge(carter_xy)

        # Right-of-way yield when Forklift B is within 2.60 m
        # [한글] 지게차가 임무 중이면 양보하며 멈추지 않는다: 피신하러 계속 움직여야 지게차의 안전 정지가 풀린다
        if forklift_xy is not None and not forklift_busy:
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

        if dist <= stg.arrive_tol_m or self._arrived_current:
            self._arrived_current = True
            self.current_v_mps = max(0.0, self.current_v_mps - 1.1 * dt)
            self.current_w_radps = 0.0
            if stg.view is not None and not (self._inspect_requested and self._dwell_remaining > 0.0):
                w_face, done = self._inspect(dt, stg.view, carter_xy, carter_yaw_rad, inspector)
                if not done:
                    self.current_w_radps = w_face
                    return (self.current_v_mps, w_face, self.get_status_dict(carter_xy))
            if self._dwell_remaining <= 0.0:
                self._dwell_remaining = max(0.05, stg.dwell_sec)
            self._dwell_remaining = max(0.0, self._dwell_remaining - dt)
            if forklift_busy and stg.name in self._refuge_hold_names:
                # [한글] 에어락 안에 들어왔다: 지게차 임무가 끝날 때까지 문을 닫고 기다린다
                self._dwell_remaining = max(self._dwell_remaining, 0.05)
                if door_ctrl is not None:
                    for door in ("patrol_airlock_north", "patrol_airlock_south"):
                        d = door_ctrl.doors.get(door)
                        if d is not None and not d.is_closed and d.target_open:
                            door_ctrl.request_close(door, "nova_carter")
                self.state = "REFUGE_FOR_FORKLIFT"
                return (0.0, 0.0, self.get_status_dict(carter_xy))
            gate_ok = self._gate_ready_to_leave(stg.gate_action, door_ctrl)
            self.state = f"HOLD_AIRLOCK:{stg.name}" if not gate_ok else f"AT_{stg.name}"
            if self._dwell_remaining <= 0.0 and gate_ok:
                self._arrived_current = False
                self._inspect_requested = False
                self._dwell_remaining = 0.0
                self.stage_idx += 1
                if self.stage_idx == len(self.route):
                    self.stage_idx = 1  # HOME_SAFE_CHECKPOINT가 이미 홈 복귀 정차를 처리함
                    self.laps_completed += 1
                    # 한 번의 순찰은 laps_per_patrol 바퀴를 연속으로 돈 뒤에 쉽니다.
                    if self.patrol_interval_sec > 0.0 and self.laps_completed % self.laps_per_patrol == 0:
                        self._cooldown_remaining = self.patrol_interval_sec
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
            "inspections_done": len(self.inspections),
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
        self.inspector = None  # sim_runner 가 PalletInspector 를 넣습니다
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
        position, orientation = self.art.get_world_pose()
        home_xy = self.planner.home_xy
        if not np.allclose(position[:2], home_xy, rtol=0.0, atol=0.001):
            self.art.set_world_pose(position=np.array((*home_xy, position[2])), orientation=orientation)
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
        return (self.planner.home_xy, math.pi)

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        forklift_xy: Optional[Tuple[float, float]] = None,
        ambient_dose_msvh: float = 0.02,
        hold: bool = False,
        forklift_busy: bool = False,
    ) -> Dict:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        xy, yaw = self.get_world_xy_and_yaw()
        if hold:
            # ROS 비상정지(순찰·시설) 또는 워치독 정지: 경로 진행 없이 바퀴 속도 0 을 계속 넣습니다.
            self.planner.state = "ESTOP_HOLD"
            self.planner.current_v_mps = 0.0
            self.planner.current_w_radps = 0.0
            if self.art is not None and self.left_idx >= 0 and self.right_idx >= 0:
                self.art.apply_action(
                    ArticulationAction(
                        joint_velocities=np.array([0.0, 0.0], dtype=float),
                        joint_indices=np.array([self.left_idx, self.right_idx]),
                    )
                )
            return self.planner.get_status_dict(xy)
        v, w, status = self.planner.step(
            dt,
            xy,
            yaw,
            door_ctrl=door_ctrl,
            forklift_xy=forklift_xy,
            ambient_dose_msvh=ambient_dose_msvh,
            inspector=self.inspector,
            forklift_busy=forklift_busy,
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
