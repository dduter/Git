"""ROS 2 Central Facility Control, Safety Supervisor & Multi-Robot Orchestrator Node.

Implements the complete nuclear_manager contract (config/ros_contract.yaml) plus industrial SCADA hardening:
- Duplicate Drum ID Idempotency Guard (prevents high-rate /vision/drum_inspection double-reservation)
- ISO 10218-2 Live Dock Interlock Wait (blocks KUKA #1/#2 while Forklift B occupies target dock)
- Pre-Reset Hazard Verification + Operator Audit Trail (logs/operator_audit.jsonl)
- Patrol Robot Heartbeat Watchdog (5.0s silence -> COMM_LOST + WARNING)
- Slot Rollback Transaction Safety (clears reserved slot if KUKA/Forklift action fails or cancels)
- ISA-18.2 Alarm Flooding Deduplication (5.0s window merge)
- Atomic Facility State Snapshot Persistence (logs/facility_state_snapshot.json, restore_state:=true)
- 반입 라인 연결 (intake_link.py, intake_link:=true): 컨베이어 (/intake/manager/*), 웹 브리지 (/manager/monitor/*),
  Forklift C 임무 (/intake/sim/forklift/request -> mission). AMR 은 위의 /patrol/manager/* 그대로.
  시설 비상정지 · 리셋이 반입 라인에도 걸립니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import base64
import math
from pathlib import Path
import queue
import re
import threading
import time
from typing import Dict, List, Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Pose, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

try:
    import io
    import numpy as np
    from PIL import Image as PILImage
    from PIL import ImageDraw
except Exception:
    io = None
    np = None
    PILImage = None
    ImageDraw = None


CAMERA_QUALITY_PRESETS: Dict[str, Tuple[int, int, float]] = {
    # preset: (max_width_px, jpeg_quality, max_fps)
    "low": (240, 45, 3.0),
    "medium": (480, 70, 5.0),
    "high": (800, 85, 8.0),
}


def _quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (float(q.w) * float(q.z) + float(q.x) * float(q.y)),
        1.0 - 2.0 * (float(q.y) * float(q.y) + float(q.z) * float(q.z)),
    )

from nuclear_interfaces.action import ExecuteOverpack, ForkliftTransport, PatrolZone, ScanAndSort
from nuclear_interfaces.msg import DoseReading, DrumInspection, FacilityState, PatrolAlert, SortDecision
from nuclear_interfaces.srv import EvaluateDrum, QuerySlot

from nuclear_manager.audit_logger import AuditLogger
from nuclear_manager.dashboard_server import DashboardServer
from nuclear_manager.debug_logger import SystemDebugLogger
from nuclear_manager.facility_safety import FacilitySafetyEngine
from nuclear_manager.intake_link import IntakeLink
from nuclear_manager.rule_validator import EvaluationOutput, InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard


def _find_workspace_root() -> Path:
    """Locate workspace root for logs/ regardless of colcon install layout."""
    candidates = [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]
    for candidate in candidates:                    # 저장소 루트 (isaacsim/ 와 ros2_ws/ 가 함께 있는 곳)
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate
    for candidate in candidates:
        if (candidate / "src" / "nuclear_manager").is_dir() or (candidate / ".git").exists():
            return candidate
    return Path.cwd()


def _default_config_dir() -> Path:
    src_cfg = Path(__file__).resolve().parents[1] / "config"
    if (src_cfg / "drum_specs.yaml").is_file():
        return src_cfg
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("nuclear_manager")) / "config"
        if (share_cfg / "drum_specs.yaml").is_file():
            return share_cfg
    except Exception:
        pass
    return src_cfg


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
        self.declare_parameter("config_dir", str(_default_config_dir()))
        self.declare_parameter("audit_dir", str(default_root / "logs"))
        self.declare_parameter("auto_orchestrate", True)
        self.declare_parameter("action_server_wait_sec", 2.0)
        self.declare_parameter("dock_interlock_wait_sec", 30.0)
        self.declare_parameter("restore_state", False)
        self.declare_parameter("enable_dashboard", True)
        self.declare_parameter("dashboard_host", "0.0.0.0")
        self.declare_parameter("dashboard_port", 8090)
        self.declare_parameter("camera_topic", "/nova_carter/front_stereo_camera/left/image_raw")
        self.declare_parameter("camera_max_fps", 5.0)
        self.declare_parameter("default_patrol_zones", ["A", "B", "Q2", "Q1"])
        self.declare_parameter("intake_link", True)            # 반입 라인 (컨베이어 · 웹 브리지 · 지게차) 을 이 노드에 잇기
        self.declare_parameter("drum_db_path", "")             # 드럼 DB (drums.db). 비우면 facility_zones.yaml 사전 적재분만 표시
        self.intake: Optional[IntakeLink] = None

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        audit_dir = Path(self.get_parameter("audit_dir").get_parameter_value().string_value)
        self.auto_orchestrate = bool(self.get_parameter("auto_orchestrate").value)
        self.action_server_wait_sec = float(self.get_parameter("action_server_wait_sec").value)
        self.dock_interlock_wait_sec = float(self.get_parameter("dock_interlock_wait_sec").value)
        self.restore_state = bool(self.get_parameter("restore_state").value)
        self.enable_dashboard = bool(self.get_parameter("enable_dashboard").value)
        self.dashboard_host = str(self.get_parameter("dashboard_host").value)
        self.dashboard_port = int(self.get_parameter("dashboard_port").value)
        self.camera_topic = str(self.get_parameter("camera_topic").value)
        self.camera_min_interval_sec = 1.0 / max(0.5, float(self.get_parameter("camera_max_fps").value))
        self.default_patrol_zones: List[str] = list(self.get_parameter("default_patrol_zones").value)

        self.drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))

        self.guard = SafetyGuard(self.drum_specs)
        self.validator = RuleValidator(self.drum_specs, self.facility_zones, self.guard)
        self.audit = AuditLogger(audit_dir)
        self.debug_logger = SystemDebugLogger(audit_dir, "nuclear_manager_node")
        self.snapshots_dir = audit_dir / "snapshots"
        self.snapshots_dir.mkdir(parents=True, exist_ok=True)
        self.incident_log_path = audit_dir / "incident_records.jsonl"
        self.safety_engine = FacilitySafetyEngine(
            self.drum_specs, self.facility_zones, self.guard, self.validator, log_dir=audit_dir,
        )
        drum_db_path = str(self.get_parameter("drum_db_path").value or "").strip()
        if drum_db_path:
            self.safety_engine.drum_db_path = Path(drum_db_path)

        if self.restore_state:
            loaded, saved_msv = self.safety_engine.load_state_snapshot()
            if loaded:
                self.audit.total_human_dose_saved_msv = saved_msv
                self.get_logger().info(
                    f"Restored persisted facility state (processed={self.safety_engine.total_drums_processed}, "
                    f"ALARA_saved={saved_msv:.4f}mSv)"
                )

        self._state_lock = threading.RLock()
        self._camera_lock = threading.Lock()
        self._camera_quality: str = "medium"
        self._camera_max_width: int = CAMERA_QUALITY_PRESETS["medium"][0]
        self._camera_jpeg_quality: int = CAMERA_QUALITY_PRESETS["medium"][1]
        self._latest_camera_jpeg: Optional[bytes] = None
        self._latest_camera_t: float = 0.0
        self._last_camera_encode_t: float = 0.0
        self._incident_seq: int = 0
        self._drum_queue: "queue.Queue[Tuple[InspectionInput, EvaluationOutput, Pose]]" = queue.Queue()
        self._mock_drum_seq: int = 0
        self.cb_group = ReentrantCallbackGroup()

        # --- Publishers ---
        self.state_pub = self.create_publisher(FacilityState, "/manager/facility_state", 10)
        self.status_json_pub = self.create_publisher(String, "/manager/status_json", 10)
        self.patrol_cmd_pub = self.create_publisher(String, "/patrol/manager/command", 10)
        self.patrol_manifest_pub = self.create_publisher(String, "/patrol/manager/slot_manifest", 10)
        self._estop_generation = 0
        facility_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.patrol_sim_estop_pub = self.create_publisher(Bool, "/patrol/sim/facility_estop", facility_qos)
        self._facility_estop_published = bool(self.safety_engine.estop_latched)
        self.patrol_sim_estop_pub.publish(Bool(data=self._facility_estop_published))
        self.gate_cmd_pub = self.create_publisher(String, "/facility/gate/cmd", 10)
        self._last_gate_cmd_json: str = ""
        self.forklift_mission_pub = self.create_publisher(String, "/forklift_b/mission_cmd", 10)
        self.conveyor_cmd_pub = self.create_publisher(String, "/facility/conveyor/cmd", 10)
        self._facility_gate_state: Dict[str, Any] = {}
        self._facility_conveyor_state: Dict[str, Any] = {}
        self._facility_snapshots: List[Dict[str, str]] = []
        self._facility_snapshot_dir: Path = self.snapshots_dir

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

        # --- Service Clients (3-Tier Patrol Manager & Decon Booth Trigger) ---
        self.patrol_start_client = self.create_client(
            Trigger, "/patrol/manager/start", callback_group=self.cb_group
        )
        self.patrol_stop_client = self.create_client(
            Trigger, "/patrol/manager/stop", callback_group=self.cb_group
        )
        self.patrol_estop_client = self.create_client(
            Trigger, "/patrol/manager/estop", callback_group=self.cb_group
        )
        self.patrol_reset_client = self.create_client(
            Trigger, "/patrol/manager/reset", callback_group=self.cb_group
        )
        self.decon_start_client = self.create_client(
            Trigger, "/decon_arm/start_decon", callback_group=self.cb_group
        )

        # --- Action Clients (Central Multi-Robot Orchestrator) ---
        self.kuka1_client = ActionClient(self, ScanAndSort, "/kuka_sorter/scan_and_sort", callback_group=self.cb_group)
        self.kuka2_client = ActionClient(self, ExecuteOverpack, "/kuka_overpack/execute_overpack", callback_group=self.cb_group)
        self.forklift_client = ActionClient(self, ForkliftTransport, "/forklift_b/transport", callback_group=self.cb_group)

        # --- Subscriptions ---
        self.create_subscription(
            DrumInspection, "/vision/drum_inspection", self._on_drum_inspection, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PatrolAlert, "/vision/patrol_alert", self._on_patrol_alert, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/patrol/manager/status", self._on_patrol_manager_status, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/patrol/manager/alerts", self._on_patrol_manager_alert, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/patrol/manager/inspection_log", self._on_patrol_inspection_log, 10, callback_group=self.cb_group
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
            Float32, "/sim/conveyor/surface_bq_cm2", self._on_conveyor_surface_bq, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Float32, "/sim/conveyor/drum_tilt_deg", self._on_conveyor_drum_tilt, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/decon_arm/status_json", self._on_decon_status, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/facility/gate/state", self._on_facility_gate_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/facility/conveyor/state", self._on_facility_conveyor_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/patrol/sim/cam/captures", self._on_facility_snapshot_saved, 10, callback_group=self.cb_group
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
        self.create_subscription(
            String, "/patrol/sim/gates/state", self._on_patrol_sim_gates_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/patrol/sim/state", self._on_patrol_sim_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/forklift_b/state", self._on_forklift_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/intake/sim/forklift/state", self._on_intake_forklift_state, 10, callback_group=self.cb_group
        )
        self._last_amcl_mono: float = 0.0
        if self.camera_topic:
            self.create_subscription(
                Image,
                self.camera_topic,
                self._on_patrol_camera_image,
                qos_profile_sensor_data,
                callback_group=self.cb_group,
            )

        # --- 반입 라인 연결 (intake_line.sh --control ros): 컨베이어 · 웹 브리지 · 지게차 ---
        if bool(self.get_parameter("intake_link").value):
            self.intake = IntakeLink(self, facility_latched=lambda: bool(self.safety_engine.estop_latched))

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
                get_camera_jpeg_cb=self.get_latest_camera_jpeg,
                set_camera_quality_cb=self.set_camera_quality,
                get_snapshot_cb=self.get_snapshot_bytes,
                get_incidents_cb=self.get_incident_records,
                facility_gate_cb=self.command_facility_gate,
                facility_snapshot_cb=self.request_patrol_snapshot,
                facility_conveyor_cb=self.inject_facility_conveyor_drum,
                facility_snapshot_file_cb=self.get_facility_snapshot_bytes,
                intake_control_cb=self.set_intake_running,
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
    def set_camera_quality(self, quality: str) -> Tuple[bool, str]:
        key = str(quality or "").strip().lower()
        if key not in CAMERA_QUALITY_PRESETS:
            return False, f"지원하지 않는 화질 설정입니다: {quality}"
        max_w, jpeg_q, max_fps = CAMERA_QUALITY_PRESETS[key]
        with self._camera_lock:
            self._camera_quality = key
            self._camera_max_width = max_w
            self._camera_jpeg_quality = jpeg_q
            self.camera_min_interval_sec = 1.0 / max_fps
        label = {"low": "저화질 (240p)", "medium": "표준 화질 (480p)", "high": "고화질 (800p)"}[key]
        return True, f"순찰 카메라 화질 변경: {label}"

    def _render_telemetry_snapshot_jpeg(
        self, alert_type: str, severity: str, zone_id: str, summary: str, snap: dict
    ) -> Optional[bytes]:
        """Generate a real archival JPEG snapshot with facility map & telemetry when camera is offline."""
        if PILImage is None or ImageDraw is None or io is None:
            return None
        w, h = 640, 360
        img = PILImage.new("RGB", (w, h), (16, 18, 23))
        draw = ImageDraw.Draw(img)
        hdr_col = (180, 32, 32) if severity == "HIGH" else (180, 110, 12)
        draw.rectangle([0, 0, w, 42], fill=hdr_col)
        draw.text((14, 12), f"RWMS INCIDENT SNAPSHOT | {severity} | {alert_type} ({zone_id})", fill=(255, 255, 255))

        # Mini facility map box
        mx0, my0, mx1, my1 = 20, 58, 410, 275
        draw.rectangle([mx0, my0, mx1, my1], outline=(80, 88, 102), width=2)
        def _tx(x):
            return int(mx0 + ((x + 7.5) / 18.5) * (mx1 - mx0))
        def _ty(y):
            return int(my1 - ((y + 6.5) / 13.0) * (my1 - my0))
        # Keepout boundary & central divider
        draw.line([(_tx(0.35), my0), (_tx(0.35), my1)], fill=(200, 50, 50), width=2)
        draw.line([(_tx(0.0), _ty(-0.3)), (_tx(7.6), _ty(-0.3))], fill=(120, 128, 140), width=3)

        ppos = snap.get("robots", {}).get("patrol_status", {}).get("position_xy") or [1.2, -2.5]
        pyaw = float(snap.get("robots", {}).get("yaws_rad", {}).get("nova_carter", 0.0))
        px, py = _tx(float(ppos[0])), _ty(float(ppos[1]))
        draw.ellipse([px - 7, py - 7, px + 7, py + 7], fill=(235, 240, 248), outline=(255, 255, 255))
        draw.line([(px, py), (int(px + 18 * math.cos(pyaw)), int(py - 18 * math.sin(pyaw)))], fill=(240, 180, 40), width=2)
        draw.text((px + 10, py - 6), "NC", fill=(230, 234, 240))

        fpos = snap.get("robots", {}).get("positions_xy", {}).get("forklift_b")
        if fpos:
            fx, fy = _tx(float(fpos[0])), _ty(float(fpos[1]))
            draw.rectangle([fx - 6, fy - 6, fx + 6, fy + 6], fill=(220, 150, 20), outline=(0, 0, 0))
            draw.text((fx + 9, fy - 6), "FB", fill=(230, 234, 240))

        # Telemetry side column
        pstat = snap.get("robots", {}).get("patrol_status", {})
        ts = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
        lines = [
            f"TIME: {ts}",
            f"STATE: {snap.get('safety_state', 'UNKNOWN')}",
            f"PATROL FSM: {pstat.get('fsm_state', 'UNKNOWN')}",
            f"POS: ({ppos[0]:.2f}, {ppos[1]:.2f})",
            f"DOSE: {float(pstat.get('latest_dose_msvh', 0.0)):.4f} mSv/h",
            f"CUM:  {float(pstat.get('cumulative_msv', 0.0)):.5f} mSv",
            f"BAT:  {float(pstat.get('battery_pct', 0.0)):.1f}%",
            "SOURCE: TELEMETRY_FALLBACK",
            "(Camera offline at incident time)",
        ]
        y_cur = 60
        for ln in lines:
            draw.text((425, y_cur), ln, fill=(210, 215, 224))
            y_cur += 22

        draw.text((20, 292), f"DETAIL: {summary[:92]}", fill=(235, 238, 244))
        draw.text((20, 318), "Saved automatically to logs/snapshots/ & logs/incident_records.jsonl", fill=(140, 148, 162))

        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=80)
        return buf.getvalue()

    def capture_incident_snapshot(
        self, alert_type: str, severity: str, zone_id: str, summary: str, operator_id: str = "SYSTEM"
    ) -> str:
        """Persist actual JPEG snapshot (live camera or telemetry fallback) + JSONL incident record."""
        if severity not in ("HIGH", "MEDIUM"):
            return ""
        self._incident_seq += 1
        ts_slug = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        safe_type = re.sub(r"[^A-Za-z0-9_-]+", "_", str(alert_type))[:24]
        safe_zone = re.sub(r"[^A-Za-z0-9_-]+", "_", str(zone_id or "FAC"))[:16]
        filename = f"INC_{ts_slug}_{self._incident_seq:03d}_{safe_type}_{safe_zone}.jpg"
        out_path = self.snapshots_dir / filename

        snap = self.get_dashboard_snapshot()
        live_jpeg = self.get_latest_camera_jpeg()
        patrol_jpeg, capture_meta = self.get_patrol_incident_photo(summary)
        if patrol_jpeg:
            jpeg_bytes = patrol_jpeg
            source = "PATROL_INSPECTION"
        elif live_jpeg:
            jpeg_bytes = live_jpeg
            source = "CAMERA_LIVE"
        else:
            jpeg_bytes = self._render_telemetry_snapshot_jpeg(alert_type, severity, zone_id, summary, snap)
            source = "TELEMETRY_FALLBACK"

        saved_name = ""
        if jpeg_bytes:
            try:
                out_path.write_bytes(jpeg_bytes)
                saved_name = filename
            except Exception:
                saved_name = ""

        pstat = snap.get("robots", {}).get("patrol_status", {})
        rec = {
            "incident_id": f"INC_{ts_slug}_{self._incident_seq:03d}",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "alert_type": alert_type,
            "severity": severity,
            "zone_id": zone_id,
            "operator_id": operator_id,
            "summary": summary,
            "safety_state": snap.get("safety_state"),
            "patrol_position_xy": pstat.get("position_xy"),
            "patrol_dose_msvh": pstat.get("latest_dose_msvh"),
            "snapshot_file": saved_name,
            "snapshot_source": source,
            **capture_meta,
        }
        try:
            with self.incident_log_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except Exception:
            pass

        if saved_name:
            with self._state_lock:
                self.safety_engine.attach_latest_alert_snapshot(alert_type, saved_name)
        return saved_name

    def get_patrol_incident_photo(self, summary: str) -> Tuple[Optional[bytes], dict]:
        """같은 점검 위치에서 최근 수신한 실제 사진을 사건에 연결합니다. 다른 위치 사진은 쓰지 않습니다."""
        match = re.search(r"\[INSPECT\]\s+([A-Za-z0-9_]+)", str(summary))
        if match is None:
            return None, {}
        viewpoint = match.group(1)
        now = time.monotonic()
        with self._state_lock:
            rows = list(self._facility_snapshots)
        for record in reversed(rows):
            if record.get("viewpoint") != viewpoint:
                continue
            age = now - float(record.get("received_at", -1e9))
            if not 0.0 <= age <= 120.0:
                continue
            path = self._facility_snapshot_dir / Path(record["filename"]).name
            try:
                import io
                from PIL import Image as PilImage
                with PilImage.open(path) as image:
                    buffer = io.BytesIO()
                    image.convert("RGB").save(buffer, format="JPEG", quality=90)
                return buffer.getvalue(), {"snapshot_capture_file": path.name,
                    "snapshot_viewpoint": viewpoint, "snapshot_age_sec": round(age, 2)}
            except (OSError, ValueError):
                continue
        return None, {}

    def get_snapshot_bytes(self, filename: str) -> Optional[bytes]:
        safe_name = Path(filename).name
        if not safe_name or not safe_name.endswith(".jpg"):
            return None
        target = self.snapshots_dir / safe_name
        if not target.is_file():
            return None
        try:
            return target.read_bytes()
        except Exception:
            return None

    def get_incident_records(self) -> List[dict]:
        if not self.incident_log_path.is_file():
            return []
        try:
            lines = self.incident_log_path.read_text(encoding="utf-8").strip().splitlines()
            records = [json.loads(ln) for ln in lines[-30:] if ln.strip()]
            records.reverse()
            return records
        except Exception:
            return []

    def get_latest_camera_jpeg(self) -> Optional[bytes]:
        with self._camera_lock:
            if self._latest_camera_jpeg is None:
                return None
            if (time.monotonic() - self._latest_camera_t) > 5.0:
                return None
            return self._latest_camera_jpeg

    def _on_patrol_camera_image(self, msg: Image) -> None:
        if PILImage is None or np is None or io is None:
            return
        now = time.monotonic()
        with self._camera_lock:
            min_interval = self.camera_min_interval_sec
            max_w = self._camera_max_width
            jpeg_q = self._camera_jpeg_quality
        if (now - self._last_camera_encode_t) < min_interval:
            return
        self._last_camera_encode_t = now
        try:
            enc = (msg.encoding or "").lower()
            h, w = int(msg.height), int(msg.width)
            if h <= 0 or w <= 0:
                return
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ("rgb8", "rgba8"):
                ch = 4 if enc == "rgba8" else 3
                img = PILImage.fromarray(arr.reshape(h, w, ch)[:, :, :3], mode="RGB")
            elif enc in ("bgr8", "bgra8"):
                ch = 4 if enc == "bgra8" else 3
                img = PILImage.fromarray(arr.reshape(h, w, ch)[:, :, 2::-1], mode="RGB")
            elif enc == "mono8":
                img = PILImage.fromarray(arr.reshape(h, w), mode="L").convert("RGB")
            else:
                return
            if w > max_w:
                new_h = max(1, int(round(h * (float(max_w) / w))))
                img = img.resize((max_w, new_h))
            buf = io.BytesIO()
            img.save(buf, format="JPEG", quality=jpeg_q)
            with self._camera_lock:
                self._latest_camera_jpeg = buf.getvalue()
                self._latest_camera_t = now
        except Exception:
            return

    def set_intake_running(self, running: bool, operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        if self.intake is None:
            return False, "반입 라인 연결이 꺼져 있습니다"
        result = self.intake.set_running(running)
        self.get_logger().info(f"[WEB] {operator_id}: 반입 {'시작' if running else '투입 중지'} — {result[1]}")
        return result

    def get_dashboard_snapshot(self) -> dict:
        with self._state_lock:
            snap = self.safety_engine.build_dashboard_snapshot(self.audit.total_human_dose_saved_msv)
        with self._camera_lock:
            age = (time.monotonic() - self._latest_camera_t) if self._latest_camera_t > 0.0 else -1.0
            cam_online = self._latest_camera_jpeg is not None and 0.0 <= age <= 5.0
            cam_quality = self._camera_quality
        snap["camera"] = {
            "online": cam_online,
            "topic": self.camera_topic,
            "quality": cam_quality,
            "age_sec": round(age, 2) if cam_online else -1.0,
        }
        with self._state_lock:
            snap["facility_automation"] = {
                "doors": dict(self._facility_gate_state),
                "conveyor": dict(self._facility_conveyor_state),
                "snapshots": list(self._facility_snapshots[-10:]),
            }
        if self.intake is not None:
            snap["intake_line"] = self.intake.snapshot()
        return snap

    def _on_facility_gate_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self._state_lock:
                self._facility_gate_state = data
                self.safety_engine.update_live_doors(data)
        except Exception:
            pass

    def _on_patrol_sim_gates_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            with self._state_lock:
                self.safety_engine.update_live_doors(data)
        except Exception:
            pass

    def _on_patrol_sim_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        xy = data.get("xy")
        if isinstance(xy, (list, tuple)) and len(xy) >= 2:
            now_m = time.monotonic()
            with self._state_lock:
                if (now_m - self._last_amcl_mono) > 2.0:
                    self.safety_engine.update_robot_position("nova_carter", float(xy[0]), float(xy[1]))

    def _on_intake_forklift_state(self, msg: String) -> None:
        """반입 라인 Forklift C 의 실시간 위치·방위를 관제 지도에 반영합니다."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        origin = data.get("origin") or data.get("ref")
        if isinstance(origin, (list, tuple)) and len(origin) >= 2:
            yaw = float(origin[2]) if len(origin) >= 3 else 0.0
            with self._state_lock:
                self.safety_engine.update_robot_position(
                    "forklift_b", float(origin[0]), float(origin[1]), yaw_rad=yaw
                )

    def _on_forklift_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        st_name = str(data.get("mission") or data.get("state") or "IDLE")
        busy = bool(data.get("busy", False))
        with self._state_lock:
            self.safety_engine.pipeline_jobs["forklift_b"] = {
                "state": "RUNNING" if busy else "IDLE",
                "drum_id": "",
                "detail": st_name,
            }

    def _on_facility_conveyor_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        with self._state_lock:
            self._facility_conveyor_state = data
        requests = data.get("forklift_requests")
        if isinstance(requests, list):
            for action in ("DELIVER_SEALED_OVERPACK", "EXCHANGE_CLEAN_PALLET"):
                for request in requests:
                    if isinstance(request, dict) and request.get("request_id") and request.get("action") == action:
                        self.forklift_mission_pub.publish(String(data=json.dumps(request)))

    def _on_facility_snapshot_saved(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            path = str(data.get("path") or data.get("image") or "")
            reason = str(data.get("reason") or data.get("viewpoint") or "ALERT")
            viewpoint = str(data.get("viewpoint") or "")
            encoded = data.get("png_base64")
            if path and isinstance(encoded, str) and len(encoded) <= 12 * 1024 * 1024:
                image = base64.b64decode(encoded, validate=True)
                if image.startswith(b"\x89PNG\r\n\x1a\n") and len(image) <= 8 * 1024 * 1024:
                    self._facility_snapshot_dir.mkdir(parents=True, exist_ok=True)
                    local = self._facility_snapshot_dir / Path(path).name
                    local.write_bytes(image)
                    path = str(local)
        except Exception:
            path = str(msg.data)
            reason = "ALERT"
            viewpoint = ""
        if path:
            with self._state_lock:
                self._facility_snapshots.append({
                    "filename": Path(path).name,
                    "path": path,
                    "reason": reason,
                    "viewpoint": viewpoint,
                    "received_at": time.monotonic(),
                })
                if len(self._facility_snapshots) > 50:
                    self._facility_snapshots = self._facility_snapshots[-50:]

    def command_facility_gate(
        self,
        gate_id: str,
        action: str,
        operator_id: str = "OPERATOR",
        from_quarantine: bool = False,
        lid_sealed: bool = False,
    ) -> Tuple[bool, str]:
        payload = json.dumps({
            "gate_id": gate_id,
            "action": str(action).upper(),
            "robot_id": operator_id,
            "from_quarantine": bool(from_quarantine),
            "lid_sealed": bool(lid_sealed),
        }, ensure_ascii=False)
        self.gate_cmd_pub.publish(String(data=payload))
        return True, f"자동문 명령 전송: {gate_id} -> {str(action).upper()}"

    def request_patrol_snapshot(self, reason: str = "SCADA_OPERATOR", operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        payload = json.dumps({"action": "SNAPSHOT", "reason": reason, "operator_id": operator_id}, ensure_ascii=False)
        self.patrol_cmd_pub.publish(String(data=payload))
        return True, f"Nova Carter On-Demand 1프레임 스냅샷 요청 전송 ({reason})"

    def inject_facility_conveyor_drum(self, spec: Dict[str, Any], operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        self._mock_drum_seq += 1
        body = {
            "drum_id": str(spec.get("drum_id") or f"DRUM_{self._mock_drum_seq:04d}"),
            "legal_grade": str(spec.get("legal_grade", "A")),
            "dose_msvh": float(spec.get("dose_msvh", 0.35)),
            "surface_bq_cm2": float(spec.get("surface_bq_cm2", 0.5)),
            "damaged": bool(spec.get("damaged", False)),
            "post_decon_bq_cm2": float(spec.get("post_decon_bq_cm2", 1.0)),
            "operator_id": operator_id,
        }
        self.conveyor_cmd_pub.publish(String(data=json.dumps(body, ensure_ascii=False)))
        return True, f"컨베이어 드럼 투입: {body['drum_id']} (등급 {body['legal_grade']})"

    def get_facility_snapshot_bytes(self, filename: str) -> Optional[bytes]:
        safe_name = Path(filename).name
        target = self._facility_snapshot_dir / safe_name
        if target.is_file():
            return target.read_bytes()
        return None

    def _broadcast_patrol_estop(self, reason: str) -> None:
        """Broadcast E-Stop to `/patrol/sim/facility_estop` and `/patrol/manager` (command + service)."""
        self._estop_generation += 1
        self._facility_estop_published = False
        try:
            self.patrol_sim_estop_pub.publish(Bool(data=True))
            self._facility_estop_published = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[ESTOP] facility_estop publish failed: {exc!r}")
        self._relatch_patrol_estop(reason)
        if self.intake is not None:                     # 시설 정지는 반입 라인 (벨트 · 지게차 임무) 에도
            try:
                self.intake.facility_estop(reason)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"[ESTOP] intake line estop failed: {exc!r}")

    def trigger_facility_estop(
        self, reason: str = "OPERATOR_ESTOP", operator_id: str = "OPERATOR"
    ) -> Tuple[bool, str]:
        with self._state_lock:
            try:
                self.safety_engine.trigger_estop(reason, source="OPERATOR", operator_id=operator_id)
            finally:
                # 엔진 기록이 예외를 내도 정지 전파는 반드시 합니다.
                self._broadcast_patrol_estop(reason)
        try:
            self.capture_incident_snapshot("FACILITY_ESTOP", "HIGH", "FACILITY", f"Facility E-Stop: {reason}", operator_id)
            self.debug_logger.log_debug(
                "ERROR", f"Facility E-Stop by {operator_id}: {reason}", robot_id="nuclear_manager", state_phase="ESTOP"
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[FACILITY E-STOP] incident logging failed: {exc!r}")
        self.get_logger().error(f"[FACILITY E-STOP] ({operator_id}) {reason} -> broadcast /patrol/manager/estop & /patrol/sim/facility_estop=True")
        return True, f"전사 비상정지 작동 및 스냅샷 저장 완료 ({reason})"

    def _relatch_patrol_estop(self, reason: str) -> None:
        """순찰 비상정지를 다시 겁니다 (시설 래치 토픽은 건드리지 않음). 각 경로를 따로 시도합니다."""
        try:
            self.patrol_cmd_pub.publish(
                String(
                    data=json.dumps(
                        {"action": "ESTOP", "reason": str(reason), "source": "FACILITY_MANAGER"},
                        ensure_ascii=False,
                    )
                )
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[ESTOP] patrol command publish failed: {exc!r}")
        try:
            if self.patrol_estop_client.service_is_ready():
                self.patrol_estop_client.call_async(Trigger.Request())
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"[ESTOP] patrol estop service call failed: {exc!r}")

    def _call_patrol_reset(self, timeout_sec: float = 4.0) -> Tuple[bool, str]:
        """순찰 비상정지 해제를 요청합니다. 순찰이 시설 정지 해제를 아직 못 받았으면 잠시 뒤 다시 요청합니다."""
        if not self.patrol_reset_client.wait_for_service(timeout_sec=1.0):
            return False, "순찰 리셋 서비스 연결 실패"
        deadline = time.monotonic() + float(timeout_sec)
        last_msg = "응답 없음"
        while time.monotonic() < deadline:
            try:
                future = self.patrol_reset_client.call_async(Trigger.Request())
            except Exception as exc:  # noqa: BLE001
                return False, f"순찰 리셋 요청 오류: {exc}"
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not future.done():
                future.cancel()
                return False, "순찰 리셋 응답 시간 초과"
            try:
                response = future.result()
            except Exception as exc:  # noqa: BLE001
                return False, f"순찰 리셋 응답 오류: {exc}"
            if response is not None and response.success:
                return True, str(response.message)
            last_msg = str(getattr(response, "message", "응답 없음"))
            if "FACILITY_ESTOP_ACTIVE" not in last_msg:
                break
            time.sleep(0.2)
        return False, "순찰 리셋 실패: " + last_msg

    def reset_facility_all(
        self, operator_id: str = "OPERATOR", note: str = "", approver_id: str = ""
    ) -> Tuple[bool, str]:
        """시설 래치를 먼저 풀고(검증 후) 순찰 래치를 풉니다.

        순서를 시설 → 순찰로 둬서, 순찰 리셋 응답이 늦게 도착해도 시설이 정지 중이면 순찰이 움직일 수 없습니다
        (순찰 매니저는 시설 정지 중 리셋을 거부하고, 시설 정지가 켜지면 출발을 막습니다).
        """
        # 1) 시설 해제 (검증 포함). 실패하면 순찰은 그대로 정지.
        with self._state_lock:
            generation = self._estop_generation
            try:
                blockers = self.safety_engine.reset_blockers()
                if blockers:
                    return False, "시설 위험 지속: " + ", ".join(blockers)
                ok, msg = self.safety_engine.reset_all(
                    operator_id=operator_id, note=note, approver_id=approver_id
                )
            except Exception as exc:  # noqa: BLE001
                # 해제 도중 예외: 상태를 알 수 없으므로 다시 정지로 둡니다.
                self.get_logger().error(f"[RESET] reset_all raised: {exc!r} -> re-latch")
                try:
                    self.safety_engine.trigger_estop(f"RESET_ERROR:{exc!r}", source="MANAGER", operator_id=operator_id)
                finally:
                    self._broadcast_patrol_estop("FACILITY_RESET_ERROR")
                return False, f"시설 리셋 오류: {exc} (비상정지 유지)"
            if not ok:
                return False, msg
            try:
                self.safety_engine.save_state_snapshot(self.audit.total_human_dose_saved_msv)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"[RESET] state snapshot save failed: {exc!r}")
            self._facility_estop_published = False
            self.patrol_sim_estop_pub.publish(Bool(data=False))
            if self.intake is not None:
                self.intake.facility_reset()

        # 2) 순찰 해제. 실패해도 순찰은 정지 상태로 남으므로 안전 쪽입니다.
        patrol_ok, patrol_msg = self._call_patrol_reset()

        # 3) 그 사이 새 비상정지가 났으면 순찰을 다시 정지시킵니다.
        with self._state_lock:
            if generation != self._estop_generation or self.safety_engine.estop_latched:
                self._relatch_patrol_estop("ESTOP_DURING_RESET")
                if self.intake is not None:
                    self.intake.facility_estop("ESTOP_DURING_RESET")
                return False, "리셋 처리 중 새 비상정지 발생 (순찰 비상정지 재설정)"
        if not patrol_ok:
            return False, f"{msg} · 단, 순찰 해제 미확인: {patrol_msg} (순찰은 정지 유지 — 순찰 리셋을 다시 하세요)"
        return True, msg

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
        if not self.patrol_start_client.wait_for_service(timeout_sec=2.0):
            return False, "Nova Carter patrol manager (/patrol/manager/start) is offline"

        cmd = {
            "action": "DISPATCH",
            "target_zones": target_zones,
            "laps": 1,
            "stop_on_alert": bool(stop_on_alert),
            "operator_id": operator_id,
        }
        self.patrol_cmd_pub.publish(String(data=json.dumps(cmd, ensure_ascii=False)))

        with self._state_lock:
            self.safety_engine.set_pipeline_job("nova_carter", "DISPATCHED", detail=f"zones={target_zones}")
            self.safety_engine.record_alert(
                "MANAGER", "PATROL_DISPATCHED", "INFO", ",".join(target_zones), f"Dispatched patrol: {target_zones}"
            )
            self.safety_engine.operator_audit.record(
                operator_id, "DISPATCH_PATROL", True, f"zones={target_zones}",
                self.safety_engine.safety_state, self.safety_engine.safety_state,
            )
        self.get_logger().info(f"[Orchestrator] ({operator_id}) Dispatched Nova Carter patrol via /patrol/manager/command: {target_zones}")
        return True, f"Dispatched Nova Carter patrol to {target_zones}"

    def inject_mock_drum(self, preset: str = "PASS_A", operator_id: str = "OPERATOR") -> Tuple[bool, str]:
        """Inject a preset drum inspection into the central evaluation & orchestration pipeline."""
        with self._state_lock:
            if self.safety_engine.estop_latched:
                return False, f"Blocked by Facility E-Stop ({self.safety_engine.estop_reason})"
            self._mock_drum_seq += 1
            seq = self._mock_drum_seq

        presets = {
            "PASS_A": (f"DEMO_A_{seq:03d}", "drum_normal", "A", 145.0, 0.25, 10, 0.1),
            "PASS_B": (f"DEMO_B_{seq:03d}", "drum_normal", "B", 160.0, 1.2, 20, 0.2),
            "RECLASS": (f"DEMO_RC_{seq:03d}", "drum_normal", "A", 150.0, 1.35, 21, 0.2),
            "DECON_CONTAM": (f"DEMO_DC_{seq:03d}", "drum_contaminated", "A", 150.0, 0.35, 11, 18.5),
            "FAIL_LEAK": (f"DEMO_Q_{seq:03d}", "drum_leaking", "B", 155.0, 1.6, 22, 22.0),
            "OVERLOAD": (f"DEMO_OV_{seq:03d}", "drum_normal", "A", 195.0, 0.3, 10, 0.1),
        }
        drum_id, defect, label, weight, dose, tag, surf_bq = presets.get(preset, presets["PASS_A"])
        inp = InspectionInput(
            drum_id=drum_id,
            defect_class=defect,
            label_grade=label,
            measured_weight_kg=weight,
            measured_dose_msvh=dose,
            apriltag_id=tag,
            surface_bq_cm2=surf_bq,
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
                batch_drum_ids=out.batch_drum_ids,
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

            # Stage 0: Surface-contaminated intact drum -> Pop-up Diverter #2 to Enclosed Glass Decon Booth
            # (KUKA #1 Clean Sorter NEVER touches contaminated drums!)
            if out.result == "DECON_REQUIRED":
                with self._state_lock:
                    self.safety_engine.register_decon_drum(
                        out.drum_id,
                        {
                            "drum_id": out.drum_id,
                            "label_grade": inp.label_grade,
                            "measured_weight_kg": inp.measured_weight_kg,
                            "measured_dose_msvh": inp.measured_dose_msvh,
                            "apriltag_id": inp.apriltag_id,
                            "activity_bq_per_g": inp.activity_bq_per_g,
                        },
                    )
                    self.safety_engine.set_pipeline_job("decon_arm", "DISPATCHED", out.drum_id, "밀폐 제염부스 투입 지령")
                if self.decon_start_client.wait_for_service(timeout_sec=1.5):
                    fut = self.decon_start_client.call_async(Trigger.Request())
                    t0 = time.monotonic()
                    while not fut.done() and time.monotonic() - t0 < 2.5:
                        time.sleep(0.05)
                    if fut.done() and fut.result() is not None:
                        dr = fut.result()
                        with self._state_lock:
                            self.safety_engine.set_pipeline_job(
                                "decon_arm", "RUNNING" if dr.success else "INTERLOCK_WAIT", out.drum_id, dr.message
                            )
                else:
                    with self._state_lock:
                        self.safety_engine.set_pipeline_job("decon_arm", "OFFLINE", out.drum_id, "제염 노드 미연결")
                continue

            # Stage 1: KUKA #1 Scan & Sort (skip when drum already exited Decon Booth East Exit Dock!)
            skip_kuka1 = inp.defect_class in ("drum_decon_passed", "drum_decon_failed")
            if not skip_kuka1:
                if out.target_lane == "CLEAN" and out.target_zone in ("A", "B"):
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
                slot_coords = zcfg.get("floor_slot_markers_xy") or zcfg["slots_xy"]
                slot_xy = slot_coords[slot_idx]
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

            zcfg = self.validator.facility_zones["storage_zones"][zone]
            slot_coords = zcfg.get("floor_slot_markers_xy") or zcfg["slots_xy"]
            xy = slot_coords[idx]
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
                self._broadcast_patrol_estop(f"PATROL_ALERT:{msg.alert_type}")
        if msg.severity in ("HIGH", "MEDIUM"):
            self.capture_incident_snapshot(msg.alert_type, msg.severity, msg.zone_id, msg.summary, "PATROL")

    def _on_patrol_manager_status(self, msg: String) -> None:
        """Translate `/patrol/manager/status` JSON snapshot into `safety_engine.update_patrol_status`."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        nav = data.get("devices", {}).get("navigator", {})
        translated = {
            "robot_id": "nova_carter",
            "mode": data.get("mode", "IDLE"),
            "estop_latched": bool(data.get("estop_latched", False)),
            "estop_reason": str(data.get("estop_reason", "")),
            "fsm_state": str(nav.get("fsm_state") or data.get("mode") or "IDLE"),
            "active_zone": str(nav.get("active_zone", "")),
            "position_xy": nav.get("position_xy"),
            "in_keepout": bool(nav.get("in_keepout", False)),
            "battery_pct": nav.get("battery_pct") if nav.get("battery_pct") is not None else 100.0,
            "latest_dose_msvh": float(nav.get("dose_msvh") or 0.0),
            "upper_dose_msvh": float(nav.get("upper_dose_msvh") or 0.0),
            "dependency_check": data.get("dependency_check", {}),
            "devices": data.get("devices", {}),
            "active_mission_id": str(data.get("active_mission_id", "")),
        }
        with self._state_lock:
            self.safety_engine.update_patrol_status(translated)

    def _on_patrol_manager_alert(self, msg: String) -> None:
        """Ingest `/patrol/manager/alerts` JSON alerts from the 3-tier patrol manager."""
        try:
            alert = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(alert, dict):
            return
        alert_type = str(alert.get("alert_type") or "PATROL_ALERT")
        alert_source = str(alert.get("source") or "").upper()
        zone_id = str(alert.get("zone_id") or "PATROL")
        severity = str(alert.get("severity") or "MEDIUM").upper()
        summary = str(alert.get("summary") or "")
        dose_msvh = float(alert.get("dose_msvh") or 0.0)
        # 중앙 매니저 자신이 보낸 시설 비상정지의 반향(echo)은 새 순찰 고장으로 재처리하지 않습니다.
        if alert_source == "FACILITY_MANAGER" or alert_type == "FACILITY_ESTOP":
            return
        self.get_logger().warn(
            f"[PATROL MANAGER ALERT] type={alert_type} zone={zone_id} "
            f"dose={dose_msvh:.2f}mSv/h severity={severity} | {summary}"
        )
        with self._state_lock:
            was_estop = bool(self.safety_engine.estop_latched)
            should_estop = self.safety_engine.handle_patrol_alert(
                alert_type=alert_type,
                zone_id=zone_id,
                severity=severity,
                summary=summary,
                dose_msvh=dose_msvh,
            )
            if should_estop:
                self._broadcast_patrol_estop(f"PATROL_ALERT:{alert_type}")
        if severity in ("HIGH", "MEDIUM") and not (alert_type == "ESTOP_TRIGGERED" and was_estop):
            self.capture_incident_snapshot(alert_type, severity, zone_id, summary, "PATROL")

    def _on_patrol_inspection_log(self, msg: String) -> None:
        try:
            verdict = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(verdict, dict):
            return
        with self._state_lock:
            self.safety_engine.record_patrol_inspection(verdict)

    def _on_collision_event(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            payload = {"event_type": "COLLISION", "detail": msg.data, "contact_force_n": 100.0}
        with self._state_lock:
            triggered = self.safety_engine.handle_collision_event(payload)
            if triggered:
                self._broadcast_patrol_estop("COLLISION_ESTOP")
        self.debug_logger.log_event(
            event_type=str(payload.get("event_type", "COLLISION")),
            robot_id=str(payload.get("robot_id", "unknown")),
            object_pair=str(payload.get("object_pair", "")),
            contact_force_n=float(payload.get("contact_force_n", 0.0)),
            detail=str(payload.get("detail", "")),
        )
        if triggered:
            self.get_logger().error(f"[COLLISION E-STOP] Severe collision escalated to Facility E-Stop: {payload}")
        self.capture_incident_snapshot(
            str(payload.get("event_type", "COLLISION")),
            "HIGH",
            str(payload.get("robot_id", "unknown")),
            str(payload.get("detail", "Collision detected")),
            "SIM_COLLISION",
        )

    def _on_conveyor_weight(self, msg: Float32) -> None:
        with self._state_lock:
            triggered = self.safety_engine.update_conveyor_weight(float(msg.data))
            if triggered:
                self._broadcast_patrol_estop(f"CONVEYOR_OVERLOAD:{msg.data:.1f}kg")
        if triggered:
            self.capture_incident_snapshot(
                "FACILITY_ESTOP", "HIGH", "FACILITY", f"Conveyor overload {msg.data:.1f}kg", "CONVEYOR_SCALE"
            )
            self.get_logger().error(f"[OVERLOAD E-STOP] Conveyor weight {msg.data:.1f}kg exceeded limit")

    def _on_conveyor_dose(self, msg: DoseReading) -> None:
        with self._state_lock:
            self.safety_engine.update_conveyor_dose(float(msg.dose_rate_msvh))

    def _on_conveyor_surface_bq(self, msg: Float32) -> None:
        with self._state_lock:
            self.safety_engine.update_conveyor_surface_bq(float(msg.data))

    def _on_conveyor_drum_tilt(self, msg: Float32) -> None:
        with self._state_lock:
            self.safety_engine.update_conveyor_drum_tilt(float(msg.data))

    def _on_decon_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        with self._state_lock:
            completion = self.safety_engine.update_decon_status(payload)
        if completion is None or not self.auto_orchestrate:
            return

        verdict, meta = completion
        did = str(meta.get("drum_id", ""))
        post_bq = float(meta.get("post_decon_max_bq_cm2", 0.0))
        # Build post-decon authoritative inspection input for automatic downstream dispatch
        post_inp = InspectionInput(
            drum_id=did,
            defect_class="drum_normal" if verdict == "DECON_PASS" else "drum_decon_failed",
            label_grade=str(meta.get("label_grade", "B")),
            measured_weight_kg=float(meta.get("measured_weight_kg", 150.0)),
            measured_dose_msvh=float(meta.get("measured_dose_msvh", 0.35)),
            apriltag_id=meta.get("apriltag_id"),
            activity_bq_per_g=meta.get("activity_bq_per_g"),
            surface_bq_cm2=post_bq,
        )
        out, _ = self._evaluate_and_record(post_inp)
        # Mark defect_class tag so orchestrator skips KUKA #1 and dispatches straight from Decon East Exit Dock
        post_inp.defect_class = "drum_decon_passed" if verdict == "DECON_PASS" else "drum_decon_failed"
        if out.result != "SAFETY_STOP":
            self._drum_queue.put((post_inp, out, _xyz_to_pose([-3.2, -3.5, 0.5])))
        self.get_logger().info(
            f"[Post-Decon Auto-Dispatch] {did} ({verdict}) -> {out.result} ({out.target_lane}/{out.target_zone})"
        )

    def _on_patrol_dose(self, msg: DoseReading) -> None:
        with self._state_lock:
            self.safety_engine.update_zone_dose(msg.target_id, float(msg.dose_rate_msvh), time.monotonic())

    def _on_forklift_odom(self, msg: Odometry) -> None:
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        with self._state_lock:
            self.safety_engine.update_robot_position(
                "forklift_b", float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw_rad=yaw
            )

    def _on_patrol_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        with self._state_lock:
            self._last_amcl_mono = time.monotonic()
            self.safety_engine.update_robot_position(
                "nova_carter", float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw_rad=yaw
            )

    def _publish_state_loop(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            comm_lost_now = False
            with self._state_lock:
                # Heartbeat watchdog check (5.0s silence -> COMM_LOST)
                if self.safety_engine.check_heartbeats():
                    comm_lost_now = True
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
                bp_hold, _ = self.safety_engine.compute_backpressure_hold()
                msg.intake_interlock_active = bool(
                    self.validator.intake_interlock_active or self.safety_engine.estop_latched or bp_hold
                )
                msg.active_gate_holder = self.safety_engine.get_active_gate_holder()
                snapshot = self.safety_engine.build_dashboard_snapshot(self.audit.total_human_dose_saved_msv)
                # 안전망: 엔진이 정지 상태인데 시설 정지 토픽이 False 로 남아 있으면 다시 전파합니다.
                if self.safety_engine.estop_latched and not self._facility_estop_published:
                    self._broadcast_patrol_estop(self.safety_engine.estop_reason or "ENGINE_LATCHED")

            if comm_lost_now:
                self.capture_incident_snapshot(
                    "PATROL_COMM_LOST", "HIGH", "nova_carter", "Nova Carter heartbeat silent >5s", "WATCHDOG"
                )
            if self.intake is not None:
                snapshot["intake_line"] = self.intake.snapshot()
            self.state_pub.publish(msg)
            self.status_json_pub.publish(String(data=json.dumps(snapshot, ensure_ascii=False)))
            gate_cmd_json = json.dumps(snapshot.get("automated_gates", {}), ensure_ascii=False)
            if gate_cmd_json != self._last_gate_cmd_json:
                self._last_gate_cmd_json = gate_cmd_json
                self.gate_cmd_pub.publish(String(data=gate_cmd_json))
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
