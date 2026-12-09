"""ROS 2 Central Facility Control, Safety Supervisor & Multi-Robot Orchestrator Node.

Implements the complete nuclear_manager contract (config/ros_contract.yaml) plus industrial SCADA hardening:
- Duplicate Drum ID Idempotency Guard (prevents high-rate /vision/drum_inspection double-reservation)
- ISO 10218-2 Live Dock Interlock Wait (blocks KUKA #1/#2 while Forklift B occupies target dock)
- Pre-Reset Hazard Verification + Operator Audit Trail (logs/operator_audit.jsonl)
- Patrol Robot Heartbeat Watchdog (5.0s silence -> COMM_LOST + WARNING)
- Slot Rollback Transaction Safety (clears reserved slot if KUKA/Forklift action fails or cancels)
- ISA-18.2 Alarm Flooding Deduplication (5.0s window merge)
- Atomic Facility State Snapshot Persistence (logs/facility_state_snapshot.json, restore_state:=true)
"""

from __future__ import annotations

import json
from pathlib import Path
import queue
import threading
import time
from typing import List, Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from nuclear_interfaces.action import ExecuteOverpack, ForkliftTransport, PatrolZone, ScanAndSort
from nuclear_interfaces.msg import DoseReading, DrumInspection, FacilityState, PatrolAlert, SortDecision
from nuclear_interfaces.srv import EvaluateDrum, QuerySlot

from nuclear_manager.audit_logger import AuditLogger
from nuclear_manager.dashboard_server import DashboardServer
from nuclear_manager.debug_logger import SystemDebugLogger
from nuclear_manager.facility_safety import FacilitySafetyEngine
from nuclear_manager.rule_validator import EvaluationOutput, InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard


def _find_workspace_root() -> Path:
    """Locate the repository root containing config/drum_specs.yaml regardless of colcon install layout."""
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "drum_specs.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[4]


def _xyz_to_pose(xyz: List[float]) -> Pose:
    p = Pose()
    p.position.x = float(xyz[0])
    p.position.y = float(xyz[1])
    p.position.z = float(xyz[2]) if len(xyz) > 2 else 0.0
    p.orientation.w = 1.0
    return p


class NuclearManagerNode(Node):
    def __init__(self):
        super().__init__("nuclear_manager_node")

        default_root = _find_workspace_root()
        self.declare_parameter("config_dir", str(default_root / "config"))
        self.declare_parameter("audit_dir", str(default_root / "logs"))
        self.declare_parameter("auto_orchestrate", True)
        self.declare_parameter("action_server_wait_sec", 2.0)
        self.declare_parameter("dock_interlock_wait_sec", 30.0)
        self.declare_parameter("restore_state", False)
        self.declare_parameter("enable_dashboard", True)
        self.declare_parameter("dashboard_host", "127.0.0.1")
        self.declare_parameter("dashboard_port", 8090)
        self.declare_parameter("default_patrol_zones", ["A", "B", "Q2", "Q1"])

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        audit_dir = Path(self.get_parameter("audit_dir").get_parameter_value().string_value)
        self.auto_orchestrate = bool(self.get_parameter("auto_orchestrate").value)
        self.action_server_wait_sec = float(self.get_parameter("action_server_wait_sec").value)
        self.dock_interlock_wait_sec = float(self.get_parameter("dock_interlock_wait_sec").value)
        self.restore_state = bool(self.get_parameter("restore_state").value)
        self.enable_dashboard = bool(self.get_parameter("enable_dashboard").value)
        self.dashboard_host = str(self.get_parameter("dashboard_host").value)
        self.dashboard_port = int(self.get_parameter("dashboard_port").value)
        self.default_patrol_zones: List[str] = list(self.get_parameter("default_patrol_zones").value)

        self.drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))

        self.guard = SafetyGuard(self.drum_specs)
        self.validator = RuleValidator(self.drum_specs, self.facility_zones, self.guard)
        self.audit = AuditLogger(audit_dir)
        self.debug_logger = SystemDebugLogger(audit_dir, "nuclear_manager_node")
        self.safety_engine = FacilitySafetyEngine(
            self.drum_specs, self.facility_zones, self.guard, self.validator, log_dir=audit_dir
        )

        if self.restore_state:
            loaded, saved_msv = self.safety_engine.load_state_snapshot()
            if loaded:
                self.audit.total_human_dose_saved_msv = saved_msv
                self.get_logger().info(
                    f"Restored persisted facility state (processed={self.safety_engine.total_drums_processed}, "
                    f"ALARA_saved={saved_msv:.4f}mSv)"
                )

        self._state_lock = threading.RLock()
        self._drum_queue: "queue.Queue[Tuple[InspectionInput, EvaluationOutput, Pose]]" = queue.Queue()
        self._mock_drum_seq: int = 0
        self.cb_group = ReentrantCallbackGroup()

        # --- Publishers ---
        self.state_pub = self.create_publisher(FacilityState, "/manager/facility_state", 10)
        self.status_json_pub = self.create_publisher(String, "/manager/status_json", 10)
        self.patrol_estop_pub = self.create_publisher(Bool, "/nova_carter/estop", 10)

        # --- Services ---
        self.eval_srv = self.create_service(
            EvaluateDrum, "/manager/evaluate_drum", self._on_evaluate_drum, callback_group=self.cb_group
        )
        self.slot_srv = self.create_service(
            QuerySlot, "/manager/query_slot", self._on_query_slot, callback_group=self.cb_group
        )
        self.estop_srv = self.create_service(
            Trigger, "/manager/emergency_stop", self._on_emergency_stop_srv, callback_group=self.cb_group
        )
        self.reset_srv = self.create_service(
            Trigger, "/manager/reset_all", self._on_reset_all_srv, callback_group=self.cb_group
        )
        self.patrol_srv = self.create_service(
            Trigger, "/manager/dispatch_patrol", self._on_dispatch_patrol_srv, callback_group=self.cb_group
        )

        # --- Service Client to Patrol Reset ---
        self.patrol_reset_client = self.create_client(
            Trigger, "/nova_carter/reset_estop", callback_group=self.cb_group
        )

        # --- Action Clients (Central Multi-Robot Orchestrator) ---
        self.kuka1_client = ActionClient(self, ScanAndSort, "/kuka_sorter/scan_and_sort", callback_group=self.cb_group)
        self.kuka2_client = ActionClient(self, ExecuteOverpack, "/kuka_overpack/execute_overpack", callback_group=self.cb_group)
        self.forklift_client = ActionClient(self, ForkliftTransport, "/forklift_b/transport", callback_group=self.cb_group)
        self.patrol_client = ActionClient(self, PatrolZone, "/nova_carter/patrol_zone", callback_group=self.cb_group)

        # --- Subscriptions ---
        self.create_subscription(
            DrumInspection, "/vision/drum_inspection", self._on_drum_inspection, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PatrolAlert, "/vision/patrol_alert", self._on_patrol_alert, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/nova_carter/safety_status", self._on_patrol_safety_status, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/sim/collision_event", self._on_collision_event, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Float32, "/sim/conveyor/weight_kg", self._on_conveyor_weight, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            DoseReading, "/sim/conveyor/dose_msvh", self._on_conveyor_dose, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            DoseReading, "/sim/patrol/dose_msvh", self._on_patrol_dose, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Odometry, "/forklift_b/odom", self._on_forklift_odom, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/nova_carter/amcl_pose", self._on_patrol_amcl, 10, callback_group=self.cb_group
        )

        # --- Background Workers (wall-clock safe under use_sim_time) ---
        self._stop_event = threading.Event()
        self._state_thread = threading.Thread(target=self._publish_state_loop, name="manager_state_pub", daemon=True)
        self._state_thread.start()

        self._orch_thread = threading.Thread(target=self._orchestrator_worker, name="manager_orchestrator", daemon=True)
        self._orch_thread.start()

        # --- Optional Embedded SCADA Web Dashboard ---
        self.dashboard: Optional[DashboardServer] = None
        if self.enable_dashboard:
            self.dashboard = DashboardServer(
                host=self.dashboard_host,
                port=self.dashboard_port,
                get_status_cb=self.get_dashboard_snapshot,
                estop_cb=self.trigger_facility_estop,
                reset_cb=self.reset_facility_all,
                patrol_cb=self.dispatch_patrol,
                clear_lanes_cb=self.clear_blocked_lanes,
                mock_drum_cb=self.inject_mock_drum,
            )
            self.dashboard.start()

        msg = (
            f"NuclearManagerNode ready (config={cfg_dir}, auto_orchestrate={self.auto_orchestrate}, "
            f"restore_state={self.restore_state}, "
            f"dashboard={'http://'+self.dashboard_host+':'+str(self.dashboard_port) if self.enable_dashboard else 'disabled'})"
        )
        self.get_logger().info(msg)
        self.debug_logger.log_debug("INFO", msg, robot_id="nuclear_manager", state_phase="INIT")

    def destroy_node(self):
        self._stop_event.set()
        if self.dashboard is not None:
            self.dashboard.stop()
        super().destroy_node()

    # ------------------------------------------------------------------
    # Core Safety & Control Actions (callable by ROS services OR Web UI)
    # ------------------------------------------------------------------
    def get_dashboard_snapshot(self) -> dict:
        with self._state_lock:
            return self.safety_engine.build_dashboard_snapshot(self.audit.total_human_dose_saved_msv)

    def trigger_facility_estop(
        self, reason: str = "OPERATOR_ESTOP", operator_id: str = "OPERATOR"
    ) -> Tuple[bool, str]:
        with self._state_lock:
            self.safety_engine.trigger_estop(reason, source="OPERATOR", operator_id=operator_id)
        self.patrol_estop_pub.publish(Bool(data=True))
        self.get_logger().error(f"[FACILITY E-STOP] ({operator_id}) {reason} -> broadcast /nova_carter/estop=True")
        self.debug_logger.log_debug(
            "ERROR", f"Facility E-Stop by {operator_id}: {reason}", robot_id="nuclear_manager", state_phase="ESTOP"
        )
        return True, f"Facility E-Stop latched ({reason}) & broadcast to Nova Carter"

    def reset_facility_all(
        self, operator_id: str = "OPERATOR", note: str = ""
    ) -> Tuple[bool, str]:
        with self._state_lock:
            ok, msg = self.safety_engine.reset_all(operator_id=operator_id, note=note)
            if ok:
                self.safety_engine.save_state_snapshot(self.audit.total_human_dose_saved_msv)
        if not ok:
            self.get_logger().warn(f"[FACILITY RESET REFUSED] ({operator_id}) {msg}")
            return False, msg

        patrol_note = ""
        if self.patrol_reset_client.wait_for_service(timeout_sec=1.0):
            fut = self.patrol_reset_client.call_async(Trigger.Request())
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2.5:
                time.sleep(0.05)
            if fut.done() and fut.result() is not None:
                pr = fut.result()
                patrol_note = f" | Nova Carter reset: {pr.success} ({pr.message})"
            else:
                patrol_note = " | Nova Carter reset timeout"
        full_msg = msg + patrol_note
        self.get_logger().info(f"[FACILITY RESET] ({operator_id}) ok={ok} | {full_msg}")
        self.debug_logger.log_debug(
            "INFO", f"Facility reset by {operator_id}: {full_msg}", robot_id="nuclear_manager", state_phase="RESET"
        )
        return ok, full_msg

    def clear_blocked_lanes(self, operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        with self._state_lock:
            self.safety_engine.clear_blocked_lanes(operator_id=operator_id)
        return True, "Blocked lane flags cleared"

    def dispatch_patrol(
        self,
        zones: Optional[List[str]] = None,
        stop_on_alert: bool = False,
        operator_id: str = "OPERATOR",
    ) -> Tuple[bool, str]:
        with self._state_lock:
            if self.safety_engine.estop_latched:
                return False, f"Cannot dispatch patrol while Facility E-Stop is active ({self.safety_engine.estop_reason})"
        target_zones = list(zones) if zones else list(self.default_patrol_zones)
        if not self.patrol_client.wait_for_server(timeout_sec=2.0):
            return False, "Nova Carter patrol server (/nova_carter/patrol_zone) is offline"

        goal = PatrolZone.Goal()
        goal.target_zones = target_zones
        goal.stop_on_alert = bool(stop_on_alert)
        send_future = self.patrol_client.send_goal_async(goal)
        t0 = time.monotonic()
        while not send_future.done() and time.monotonic() - t0 < 3.0:
            time.sleep(0.05)
        if not send_future.done():
            return False, "Timed out waiting for Nova Carter patrol goal acceptance"
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return False, "Nova Carter rejected patrol goal (check E-Stop or active safety latch)"

        with self._state_lock:
            self.safety_engine.set_pipeline_job("nova_carter", "DISPATCHED", detail=f"zones={target_zones}")
            self.safety_engine.record_alert(
                "MANAGER", "PATROL_DISPATCHED", "INFO", ",".join(target_zones), f"Dispatched patrol: {target_zones}"
            )
            self.safety_engine.operator_audit.record(
                operator_id, "DISPATCH_PATROL", True, f"zones={target_zones}",
                self.safety_engine.safety_state, self.safety_engine.safety_state,
            )
        self.get_logger().info(f"[Orchestrator] ({operator_id}) Dispatched Nova Carter patrol: {target_zones}")
        return True, f"Dispatched Nova Carter patrol to {target_zones}"

    def inject_mock_drum(self, preset: str = "PASS_A", operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        """Inject a preset drum inspection into the central evaluation & orchestration pipeline."""
        with self._state_lock:
            if self.safety_engine.estop_latched:
                return False, f"Blocked by Facility E-Stop ({self.safety_engine.estop_reason})"
            self._mock_drum_seq += 1
            seq = self._mock_drum_seq

        presets = {
            "PASS_A": (f"DEMO_A_{seq:03d}", "drum_normal", "A", 160.0, 1.2, 10),
            "PASS_B": (f"DEMO_B_{seq:03d}", "drum_normal", "B", 145.0, 0.25, 20),
            "RECLASS": (f"DEMO_RC_{seq:03d}", "drum_normal", "B", 150.0, 1.35, 11),
            "FAIL_LEAK": (f"DEMO_Q_{seq:03d}", "drum_leaking", "A", 155.0, 1.6, 12),
            "OVERLOAD": (f"DEMO_OV_{seq:03d}", "drum_normal", "B", 195.0, 0.3, 21),
        }
        drum_id, defect, label, weight, dose, tag = presets.get(preset, presets["PASS_A"])
        inp = InspectionInput(
            drum_id=drum_id,
            defect_class=defect,
            label_grade=label,
            measured_weight_kg=weight,
            measured_dose_msvh=dose,
            apriltag_id=tag,
        )
        out, saved = self._evaluate_and_record(inp)
        if self.auto_orchestrate and out.result != "SAFETY_STOP":
            self._drum_queue.put((inp, out, _xyz_to_pose([-4.5, 4.2, 0.6])))
        return True, f"{drum_id} -> {out.result} ({out.target_lane}/{out.target_zone}, dispatch={out.dispatch_forklift_now}, saved={saved:.4f}mSv)"

    # ------------------------------------------------------------------
    # Evaluation, ISO 10218-2 Dock Interlock & Orchestration Pipeline
    # ------------------------------------------------------------------
    def _evaluate_and_record(self, inp: InspectionInput) -> Tuple[EvaluationOutput, float]:
        with self._state_lock:
            out = self.validator.evaluate(inp, reserve=True)
            saved = self.audit.record(inp, out)
            self.safety_engine.record_drum_decision(
                drum_id=out.drum_id,
                result=out.result,
                target_lane=out.target_lane,
                target_zone=out.target_zone,
                note=out.decision_note,
                dose_msvh=inp.measured_dose_msvh,
            )
            self.safety_engine.save_state_snapshot(self.audit.total_human_dose_saved_msv)
        if out.result == "SAFETY_STOP":
            self.trigger_facility_estop(
                f"DRUM_SAFETY_STOP:{out.drum_id}:{','.join(out.fail_reasons)}", operator_id="SYSTEM"
            )
        return out, saved

    def _wait_for_dock_interlock(self, dock_name: str, robot_id: str, drum_id: str) -> bool:
        """ISO 10218-2 handoff interlock: wait until Forklift B vacates the target KUKA dock ROI."""
        t0 = time.monotonic()
        logged = False
        while rclpy.ok() and not self._stop_event.is_set():
            if self.safety_engine.estop_latched:
                return False
            with self._state_lock:
                chk = self.guard.can_kuka_move(dock_name)
            if chk.approved:
                if logged:
                    self.get_logger().info(f"[ISO 10218-2] Dock {dock_name} cleared; releasing {robot_id} for {drum_id}")
                return True
            if not logged:
                with self._state_lock:
                    self.safety_engine.set_pipeline_job(robot_id, "INTERLOCK_WAIT", drum_id, chk.reason)
                    self.safety_engine.record_alert(
                        "INTERLOCK", "HANDOFF_INTERLOCK", "MEDIUM", dock_name,
                        f"Holding {robot_id} ({drum_id}): {chk.reason}",
                    )
                self.get_logger().warn(f"[ISO 10218-2] Holding {robot_id} ({drum_id}): {chk.reason}")
                logged = True
            if time.monotonic() - t0 > self.dock_interlock_wait_sec:
                self.get_logger().error(f"[ISO 10218-2] Dock {dock_name} interlock timeout ({self.dock_interlock_wait_sec}s)")
                return False
            time.sleep(0.25)
        return False

    def _run_action_sync(self, client: ActionClient, goal_msg, robot_id: str, drum_id: str, label: str) -> Tuple[bool, str]:
        if not client.wait_for_server(timeout_sec=self.action_server_wait_sec):
            with self._state_lock:
                self.safety_engine.set_pipeline_job(robot_id, "OFFLINE", drum_id, f"{label} server offline (skipped)")
            self.get_logger().warn(f"[Orchestrator] {robot_id} action server offline; skipping {label} for {drum_id}")
            return False, "SERVER_OFFLINE"

        with self._state_lock:
            self.safety_engine.set_pipeline_job(robot_id, "RUNNING", drum_id, label)

        send_future = client.send_goal_async(goal_msg)
        t0 = time.monotonic()
        while not send_future.done() and not self._stop_event.is_set() and time.monotonic() - t0 < 5.0:
            time.sleep(0.05)
        if not send_future.done():
            return False, "SEND_TIMEOUT"
        handle = send_future.result()
        if handle is None or not handle.accepted:
            with self._state_lock:
                self.safety_engine.set_pipeline_job(robot_id, "REJECTED", drum_id, f"{label} rejected")
            return False, "REJECTED"

        res_future = handle.get_result_async()
        t_exec = time.monotonic()
        while not res_future.done() and not self._stop_event.is_set() and time.monotonic() - t_exec < 120.0:
            if self.safety_engine.estop_latched:
                handle.cancel_goal_async()
                with self._state_lock:
                    self.safety_engine.set_pipeline_job(robot_id, "ESTOP_CANCELED", drum_id, "Canceled on E-Stop")
                return False, "ESTOP_CANCELED"
            time.sleep(0.1)

        if not res_future.done():
            handle.cancel_goal_async()
            return False, "EXEC_TIMEOUT"

        wrapped = res_future.result()
        ok = bool(wrapped is not None and getattr(wrapped.result, "success", False))
        err = str(getattr(wrapped.result, "error_code", "UNKNOWN")) if wrapped is not None else "NO_RESULT"
        with self._state_lock:
            self.safety_engine.set_pipeline_job(
                robot_id, "DONE" if ok else "FAILED", drum_id, f"{label} -> {err}"
            )
        return ok, err

    def _rollback_reservation(self, out: EvaluationOutput, reason: str) -> None:
        with self._state_lock:
            rolled = self.safety_engine.rollback_slot(
                zone=out.target_zone,
                slot_idx=out.target_slot_index,
                drum_id=out.drum_id,
                lane=out.target_lane,
                reason=reason,
            )
            if rolled:
                self.safety_engine.save_state_snapshot(self.audit.total_human_dose_saved_msv)
        if rolled:
            self.get_logger().warn(f"[Orchestrator] Rolled back slot for {out.drum_id} ({out.target_zone}[{out.target_slot_index}]): {reason}")

    def _orchestrator_worker(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            try:
                inp, out, drum_pose = self._drum_queue.get(timeout=0.5)
            except queue.Empty:
                continue

            if self.safety_engine.estop_latched:
                self._rollback_reservation(out, "ESTOP_ACTIVE_BEFORE_EXEC")
                continue

            self.get_logger().info(
                f"[Orchestrator] Running pipeline for {out.drum_id}: result={out.result} lane={out.target_lane} "
                f"zone={out.target_zone} dispatch_forklift={out.dispatch_forklift_now}"
            )

            # Stage 1: KUKA #1 Scan & Sort (with ISO 10218-2 dock interlock check for CLEAN pallet docks)
            if out.target_lane == "CLEAN" and out.target_zone in ("A", "B", "C"):
                dock_k1 = f"clean_pallet_dock_{out.target_zone}"
                if not self._wait_for_dock_interlock(dock_k1, "kuka_sorter", out.drum_id):
                    self._rollback_reservation(out, f"DOCK_INTERLOCK_TIMEOUT:{dock_k1}")
                    continue

            g1 = ScanAndSort.Goal()
            g1.drum_id = out.drum_id
            g1.scan_only = False
            g1.target_lane = out.target_lane
            g1.drum_pose_world = drum_pose
            ok1, err1 = self._run_action_sync(self.kuka1_client, g1, "kuka_sorter", out.drum_id, f"Sort -> {out.target_lane}")
            if not ok1 and err1 != "SERVER_OFFLINE":
                self._rollback_reservation(out, f"KUKA1_FAILED:{err1}")
                continue

            # Stage 2: KUKA #2 Overpack (only on FAIL, with ISO 10218-2 overpack_pallet_dock interlock check)
            if out.result == "FAIL":
                if not self._wait_for_dock_interlock("overpack_pallet_dock", "kuka_overpack", out.drum_id):
                    self._rollback_reservation(out, "DOCK_INTERLOCK_TIMEOUT:overpack_pallet_dock")
                    continue
                dock_ov = self.safety_engine.get_dock_xy("overpack_pallet_dock")
                g2 = ExecuteOverpack.Goal()
                g2.drum_id = out.drum_id
                g2.drum_pose_world = _xyz_to_pose([-4.5, -0.3, 0.5])
                g2.overpack_pose_world = _xyz_to_pose([dock_ov[0], dock_ov[1], 0.0])
                ok2, err2 = self._run_action_sync(
                    self.kuka2_client, g2, "kuka_overpack", out.drum_id, "320L Overpack Seal"
                )
                if not ok2 and err2 != "SERVER_OFFLINE":
                    self._rollback_reservation(out, f"KUKA2_FAILED:{err2}")
                    continue

            # Stage 3: Forklift B Transport (on 4-drum Clean batch OR immediate Quarantine FAIL)
            if out.dispatch_forklift_now and out.target_zone in self.facility_zones.get("storage_zones", {}):
                zcfg = self.facility_zones["storage_zones"][out.target_zone]
                slot_idx = max(0, out.target_slot_index)
                slot_xy = zcfg["slots_xy"][slot_idx]
                dock_key = (
                    "overpack_pallet_dock" if out.target_lane == "QUARANTINE" else f"clean_pallet_dock_{out.target_zone}"
                )
                dock_xy = self.safety_engine.get_dock_xy(dock_key)

                gf = ForkliftTransport.Goal()
                gf.drum_ids = list(out.batch_drum_ids) if out.batch_drum_ids else [out.drum_id]
                gf.lane = out.target_lane
                gf.target_zone = out.target_zone
                gf.target_slot_index = int(slot_idx)
                gf.pickup_dock_pose = _xyz_to_pose([dock_xy[0], dock_xy[1], 0.0])
                gf.dropoff_slot_pose = _xyz_to_pose([float(slot_xy[0]), float(slot_xy[1]), 0.0])
                gf.payload_mass_kg = float(240.0 if out.target_lane == "QUARANTINE" else 745.0)
                gf.strap_lock_required = True
                okf, errf = self._run_action_sync(
                    self.forklift_client,
                    gf,
                    "forklift_b",
                    ",".join(gf.drum_ids),
                    f"Transport -> Bay {out.target_zone}[{slot_idx}]",
                )
                if not okf and errf != "SERVER_OFFLINE":
                    self._rollback_reservation(out, f"FORKLIFT_FAILED:{errf}")

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _on_evaluate_drum(self, req: EvaluateDrum.Request, res: EvaluateDrum.Response):
        ins = req.inspection
        inp = InspectionInput(
            drum_id=ins.drum_id,
            defect_class=ins.defect_class,
            label_grade=ins.label_grade,
            measured_weight_kg=ins.measured_weight_kg,
            measured_dose_msvh=ins.measured_dose_msvh,
            apriltag_id=ins.apriltag_id if ins.apriltag_id >= 0 else None,
        )
        out, saved = self._evaluate_and_record(inp)

        dec = SortDecision()
        dec.header.stamp = self.get_clock().now().to_msg()
        dec.drum_id = out.drum_id
        dec.result = out.result
        dec.fail_reasons = out.fail_reasons
        dec.target_lane = out.target_lane
        dec.target_zone = out.target_zone
        dec.pallet_slot_index = out.pallet_slot_index
        dec.target_slot_index = out.target_slot_index
        dec.dispatch_forklift_now = out.dispatch_forklift_now
        dec.batch_drum_ids = out.batch_drum_ids
        dec.safety_guard_approved = out.safety_guard_approved
        dec.decision_note = f"{out.decision_note} | ALARA_saved={saved:.4f}mSv"
        res.decision = dec

        log_msg = (
            f"[Evaluate] {out.drum_id} -> {out.result} ({out.target_lane}/{out.target_zone} "
            f"pallet_slot={out.pallet_slot_index} dispatch={out.dispatch_forklift_now})"
        )
        if out.result in ("RECLASSIFIED_PASS", "SAFETY_STOP"):
            self.get_logger().warn(f"{log_msg} | {out.fail_reasons}")
        else:
            self.get_logger().info(log_msg)
        return res

    def _on_query_slot(self, req: QuerySlot.Request, res: QuerySlot.Response):
        with self._state_lock:
            zone, idx = self.validator.find_available_slot(req.requested_lane, req.requested_grade)
            if zone is None:
                res.available = False
                res.assigned_zone = "NONE"
                res.slot_index = -1
                res.trigger_interlock = self.validator.intake_interlock_active
                res.message = f"No slot available for {req.requested_lane}/{req.requested_grade}"
                return res

            xy = self.validator.facility_zones["storage_zones"][zone]["slots_xy"][idx]
            res.available = True
            res.assigned_zone = zone
            res.slot_index = idx
            res.slot_xy.x = float(xy[0])
            res.slot_xy.y = float(xy[1])
            res.slot_xy.z = 0.0
            res.trigger_interlock = False
            res.message = "OK"
            return res

    def _on_emergency_stop_srv(self, _req: Trigger.Request, res: Trigger.Response):
        ok, msg = self.trigger_facility_estop("SERVICE_/manager/emergency_stop", operator_id="ROS_SERVICE")
        res.success = ok
        res.message = msg
        return res

    def _on_reset_all_srv(self, _req: Trigger.Request, res: Trigger.Response):
        ok, msg = self.reset_facility_all(operator_id="ROS_SERVICE", note="Trigger service")
        res.success = ok
        res.message = msg
        return res

    def _on_dispatch_patrol_srv(self, _req: Trigger.Request, res: Trigger.Response):
        ok, msg = self.dispatch_patrol(self.default_patrol_zones, operator_id="ROS_SERVICE")
        res.success = ok
        res.message = msg
        return res

    def _on_drum_inspection(self, msg: DrumInspection) -> None:
        if not self.auto_orchestrate:
            return
        with self._state_lock:
            if self.safety_engine.estop_latched:
                return
            if not msg.drum_id or self.safety_engine.is_duplicate_drum(msg.drum_id):
                # Idempotency guard: ignore repeated frames for an already-processed drum_id
                return
            self.safety_engine.mark_drum_processed(msg.drum_id)

        inp = InspectionInput(
            drum_id=msg.drum_id,
            defect_class=msg.defect_class,
            label_grade=msg.label_grade,
            measured_weight_kg=msg.measured_weight_kg,
            measured_dose_msvh=msg.measured_dose_msvh,
            apriltag_id=msg.apriltag_id if msg.apriltag_id >= 0 else None,
        )
        out, _ = self._evaluate_and_record(inp)
        if out.result != "SAFETY_STOP":
            self._drum_queue.put((inp, out, msg.pose_world))

    def _on_patrol_alert(self, msg: PatrolAlert) -> None:
        self.get_logger().warn(
            f"[PATROL ALARM] type={msg.alert_type} zone={msg.zone_id} "
            f"pos=({msg.position_map.x:.2f},{msg.position_map.y:.2f}) "
            f"dose={msg.zone_dose_msvh:.2f}mSv/h severity={msg.severity} | {msg.summary}"
        )
        with self._state_lock:
            should_estop = self.safety_engine.handle_patrol_alert(
                alert_type=msg.alert_type,
                zone_id=msg.zone_id,
                severity=msg.severity,
                summary=msg.summary,
                dose_msvh=float(msg.zone_dose_msvh),
            )
        if should_estop:
            self.patrol_estop_pub.publish(Bool(data=True))

    def _on_patrol_safety_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._state_lock:
            self.safety_engine.update_patrol_status(data)

    def _on_collision_event(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            payload = {"event_type": "COLLISION", "detail": msg.data, "contact_force_n": 100.0}
        with self._state_lock:
            triggered = self.safety_engine.handle_collision_event(payload)
        self.debug_logger.log_event(
            event_type=str(payload.get("event_type", "COLLISION")),
            robot_id=str(payload.get("robot_id", "unknown")),
            object_pair=str(payload.get("object_pair", "")),
            contact_force_n=float(payload.get("contact_force_n", 0.0)),
            detail=str(payload.get("detail", "")),
        )
        if triggered:
            self.patrol_estop_pub.publish(Bool(data=True))
            self.get_logger().error(f"[COLLISION E-STOP] Severe collision escalated to Facility E-Stop: {payload}")

    def _on_conveyor_weight(self, msg: Float32) -> None:
        with self._state_lock:
            triggered = self.safety_engine.update_conveyor_weight(float(msg.data))
        if triggered:
            self.patrol_estop_pub.publish(Bool(data=True))
            self.get_logger().error(f"[OVERLOAD E-STOP] Conveyor weight {msg.data:.1f}kg exceeded limit")

    def _on_conveyor_dose(self, msg: DoseReading) -> None:
        with self._state_lock:
            self.safety_engine.update_conveyor_dose(float(msg.dose_rate_msvh))

    def _on_patrol_dose(self, msg: DoseReading) -> None:
        with self._state_lock:
            self.safety_engine.update_zone_dose(msg.target_id, float(msg.dose_rate_msvh), time.monotonic())

    def _on_forklift_odom(self, msg: Odometry) -> None:
        with self._state_lock:
            self.safety_engine.update_robot_position(
                "forklift_b", float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
            )

    def _on_patrol_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        with self._state_lock:
            self.safety_engine.update_robot_position(
                "nova_carter", float(msg.pose.pose.position.x), float(msg.pose.pose.position.y)
            )

    def _publish_state_loop(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            with self._state_lock:
                # Heartbeat watchdog check (5.0s silence -> COMM_LOST)
                if self.safety_engine.check_heartbeats():
                    self.get_logger().warn("[WATCHDOG] Nova Carter heartbeat lost (>5s) -> COMM_LOST")

                msg = FacilityState()
                msg.header.stamp = self.get_clock().now().to_msg()
                for zone_id, slots in self.validator.zone_slots.items():
                    msg.zone_ids.append(zone_id)
                    msg.slots_occupied.append(sum(1 for s in slots if s is not None))
                    msg.slots_capacity.append(len(slots))
                    msg.zone_cumulative_msv.append(float(self.safety_engine.zone_cumulative_msv.get(zone_id, 0.0)))
                msg.human_dose_saved_msv = float(self.audit.total_human_dose_saved_msv)
                msg.blocked_lanes = sorted(self.safety_engine.blocked_lanes)
                msg.intake_interlock_active = bool(
                    self.validator.intake_interlock_active or self.safety_engine.estop_latched
                )
                msg.active_gate_holder = self.safety_engine.get_active_gate_holder()
                snapshot = self.safety_engine.build_dashboard_snapshot(self.audit.total_human_dose_saved_msv)

            self.state_pub.publish(msg)
            self.status_json_pub.publish(String(data=json.dumps(snapshot, ensure_ascii=False)))
            time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = NuclearManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
