"""ROS 2 `/patrol/manager` 노드 (`patrol_manager_node.py`).

반입 라인 아키텍처의 `/intake/manager` 에 대응하는 순찰 최상위 제어·종속성 판정·기록 집계 노드입니다:
- 운영자 · 대시보드 · 향후 전사 통합 매니저와 `std_srvs/Trigger` 서비스
  (`/patrol/manager/{start, stop, estop, reset}`) 및 JSON 토픽(`/patrol/manager/{command, slot_manifest}`)으로 소통합니다.
- 하위 두 노드(`navigator`, `inspector`)의 하트비트·상태(`READY/BUSY/BLOCKED/FAULT/OFFLINE`)를 수집하고
  종속성 표(`patrol_route: [navigator, inspector]`, `return_home: [navigator]`, `snapshot: [inspector]`)를 판정해
  조건이 충족될 때만 작업을 배차합니다.
- 점검 판정(`/patrol/inspect/verdict`)과 주행·안전 이벤트(`/patrol/nav/events`)를 모아
  `/patrol/manager/{status, inspection_log, alerts}` 로 발행하고 `logs/` 아래 JSONL 로 영구 기록합니다.
"""

from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple
from uuid import uuid4

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from nuclear_fleet_nav.patrol_safety import PATROL_DEPENDENCIES, PatrolDependencyEngine
from nuclear_fleet_nav import patrol_topics as pt


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE,
    )


def _find_workspace_root() -> Path:
    candidates = [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]
    for candidate in candidates:                    # 저장소 루트 (isaacsim/ 와 ros2_ws/ 가 함께 있는 곳)
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate
    for candidate in candidates:
        if (candidate / "src" / "nuclear_fleet_nav").is_dir() or (candidate / ".git").exists():
            return candidate
    return Path.cwd()


class PatrolManagerNode(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("manager", namespace="/patrol", **kwargs)

        ws_root = _find_workspace_root()
        self.declare_parameter("sim_namespace", pt.DEFAULT_SIM_NAMESPACE)
        self.declare_parameter("navigator_status_topic", pt.TOPIC_NAV_STATUS)
        self.declare_parameter("navigator_events_topic", pt.TOPIC_NAV_EVENTS)
        self.declare_parameter("inspector_status_topic", pt.TOPIC_INSPECT_STATUS)
        self.declare_parameter("inspector_verdict_topic", pt.TOPIC_INSPECT_VERDICT)
        self.declare_parameter("log_dir", str(ws_root / "logs"))
        self.declare_parameter("default_zones", ["B", "A", "Q2", "Q1"])
        self.declare_parameter("default_laps", 1)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("continuous_patrol", False)
        self.declare_parameter("continuous_interval_sec", 600.0)
        self.declare_parameter("offline_timeout_sec", 3.0)
        self.declare_parameter("status_hz", 1.0)
        # true: 중앙 매니저의 시설 비상정지 값을 한 번 받기 전까지 출발 금지.
        # false(기본): 퍼블리셔(중앙 매니저)가 보이는데 값을 아직 못 받았을 때만 출발 금지 (단독 시연 허용).
        self.declare_parameter("require_facility_estop", False)
        use_sim_time_on = bool(self.get_parameter("use_sim_time").value)
        # 시뮬레이션(use_sim_time=true)에서는 매 실행이 새 세션이므로 이전 종료 시 남은 래치 파일을 복구하지 않습니다.
        self.declare_parameter("restore_estop_latch", not use_sim_time_on)

        sim_ns = str(self.get_parameter("sim_namespace").value)
        nav_status_topic = str(self.get_parameter("navigator_status_topic").value)
        nav_events_topic = str(self.get_parameter("navigator_events_topic").value)
        insp_status_topic = str(self.get_parameter("inspector_status_topic").value)
        insp_verdict_topic = str(self.get_parameter("inspector_verdict_topic").value)
        self.status_period_sec = 1.0 / max(0.1, float(self.get_parameter("status_hz").value))

        log_dir = Path(str(self.get_parameter("log_dir").value))
        log_dir.mkdir(parents=True, exist_ok=True)
        self.verdict_log_path = log_dir / "patrol_manager_verdicts.jsonl"
        self.alert_log_path = log_dir / "patrol_manager_alerts.jsonl"
        self.estop_latch_path = log_dir / "patrol_estop_latch.json"

        self.default_zones: List[str] = list(self.get_parameter("default_zones").value)
        self.default_laps = max(1, int(self.get_parameter("default_laps").value))
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.continuous_patrol = bool(self.get_parameter("continuous_patrol").value)
        self.continuous_interval_sec = float(self.get_parameter("continuous_interval_sec").value)
        self.dep = PatrolDependencyEngine(float(self.get_parameter("offline_timeout_sec").value))

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._session_id: str = uuid4().hex[:12]
        self._cmd_seq: int = 0
        self._reset_seq: int = 0
        self._mission_seq: int = 0
        self._snap_seq: int = 0

        self.mode: str = "IDLE"          # IDLE | RUN | STOP | ESTOP | RETURN_HOME
        self.run_active: bool = False
        self.estop_latched: bool = False
        self.estop_reason: str = ""
        if bool(self.get_parameter("restore_estop_latch").value):
            self._restore_estop_latch()
        else:
            self._clear_estop_latch_locked()
        # 중앙 시설 비상정지(/patrol/sim/facility_estop, 래치). 켜져 있으면 순찰 리셋 여부와 무관하게 출발 금지.
        self.facility_estop_active: bool = False
        self.facility_estop_known: bool = False
        self.require_facility_estop: bool = bool(self.get_parameter("require_facility_estop").value)
        self._facility_estop_topic: str = pt.sim_topic("facility_estop", sim_ns)
        self.active_mission_id: str = ""
        self.active_target_zones: List[str] = list(self.default_zones)
        self.active_laps: int = self.default_laps
        self.stop_on_alert: bool = False
        self.pending_mission: Optional[Dict[str, Any]] = None
        self._last_mission_done_t: float = 0.0
        self._auto_started_once: bool = False

        self.latest_manifest: Optional[Dict[str, Any]] = None
        self.recent_verdicts: Deque[Dict[str, Any]] = deque(maxlen=40)
        self.recent_alerts: Deque[Dict[str, Any]] = deque(maxlen=40)

        self.cb_group = ReentrantCallbackGroup()

        # Publishers (~/... relative names under /patrol/manager, matching project IntakeManager)
        self.nav_cmd_pub = self.create_publisher(String, "~/patrol_mode", _qos(1, latched=True))
        self.inspect_manifest_pub = self.create_publisher(String, pt.TOPIC_INSPECT_MANIFEST, _qos(1, latched=True))
        self.inspect_req_pub = self.create_publisher(String, pt.TOPIC_INSPECT_REQUEST, _qos(10))
        self.sim_estop_pub = self.create_publisher(Bool, pt.sim_topic("estop", sim_ns), _qos(10))
        self.sim_drive_cmd_pub = self.create_publisher(String, pt.sim_topic("drive_cmd", sim_ns), _qos(10))

        self.status_pub = self.create_publisher(String, "~/status", _qos(5))
        self.inspection_log_pub = self.create_publisher(String, "~/inspection_log", _qos(50))
        self.alerts_pub = self.create_publisher(String, "~/alerts", _qos(50))

        # Subscriptions
        self.create_subscription(String, nav_status_topic, self._on_nav_status, _qos(5), callback_group=self.cb_group)
        self.create_subscription(String, nav_events_topic, self._on_nav_event, _qos(50), callback_group=self.cb_group)
        self.create_subscription(
            String, insp_status_topic, self._on_inspect_status, _qos(5), callback_group=self.cb_group
        )
        self.create_subscription(
            String, insp_verdict_topic, self._on_inspect_verdict, _qos(50), callback_group=self.cb_group
        )
        self.create_subscription(
            String, "~/command", self._on_manager_command, _qos(20), callback_group=self.cb_group
        )
        self.create_subscription(
            String, "~/slot_manifest", self._on_slot_manifest, _qos(5), callback_group=self.cb_group
        )
        self.create_subscription(
            Bool,
            pt.sim_topic("facility_estop", sim_ns),
            self._on_facility_estop,
            _qos(1, latched=True),
            callback_group=self.cb_group,
        )

        # Services (~/start, ~/stop, ~/estop, ~/reset)
        self.create_service(Trigger, "~/start", self._srv_start, callback_group=self.cb_group)
        self.create_service(Trigger, "~/stop", self._srv_stop, callback_group=self.cb_group)
        self.create_service(Trigger, "~/estop", self._srv_estop, callback_group=self.cb_group)
        self.create_service(Trigger, "~/reset", self._srv_reset, callback_group=self.cb_group)
        self._publish_control_now()

        self._loop_thread = threading.Thread(target=self._control_and_status_loop, name="patrol_manager_loop", daemon=True)
        self._loop_thread.start()
        self.get_logger().info(
            f"/patrol/manager ready (services: start|stop|estop|reset, auto_start={self.auto_start}, "
            f"continuous={self.continuous_patrol})"
        )

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()

    # ------------------------------------------------------------------
    # Core State Transitions (Services & JSON Commands share these)
    # ------------------------------------------------------------------
    def start_patrol(
        self,
        target_zones: Optional[Sequence[str]] = None,
        *,
        laps: Optional[int] = None,
        stop_on_alert: bool = False,
    ) -> Tuple[bool, str]:
        now_m = time.monotonic()
        with self._lock:
            if self._motion_inhibited_locked():
                return (False, self._inhibit_reason_locked())
            zones = list(target_zones) if target_zones else list(self.default_zones)
            use_laps = max(1, int(laps)) if laps is not None else self.default_laps
            ok, dep_state, dep_why = self.dep.check_task("patrol_route", now_m, estop_latched=self.estop_latched)
            if not ok:
                # 하위 노드가 아직 준비 중이거나 직전 작업 마무리 중이면 보류 목록에 올리고 복구 즉시 자동 발송
                self.pending_mission = {
                    "kind": "RUN",
                    "target_zones": zones,
                    "laps": use_laps,
                    "stop_on_alert": bool(stop_on_alert),
                    "queued_reason": dep_why,
                }
                return (False, f"순찰 대기({dep_state}): {dep_why} — 준비 즉시 자동 시작됩니다")

            self._dispatch_locked("RUN", zones, use_laps, bool(stop_on_alert))
            msg = f"순찰 시작 ({self.active_mission_id}): zones={zones}, laps={use_laps}"
        self._publish_control_now()
        self.get_logger().info(f"[MANAGER] {msg}")
        return (True, msg)

    def stop_patrol(self, reason: str = "OPERATOR_STOP") -> Tuple[bool, str]:
        with self._lock:
            self.pending_mission = None
            self.continuous_patrol = False
            if not self.estop_latched:
                self.mode = "STOP"
            self.run_active = False
        self._publish_control_now()
        msg = f"순찰 정지 요청 반영 ({reason})"
        self.get_logger().info(f"[MANAGER] {msg}")
        return (True, msg)

    def _restore_estop_latch(self) -> None:
        """순찰 매니저 재시작 시 이전 비상정지 래치 파일이 있거나 손상됐으면 정지 상태로 복구합니다."""
        path = self.estop_latch_path
        if not path.exists():
            return
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            reason = str(data.get("estop_reason") or "RESTORED_PATROL_LATCH") if isinstance(data, dict) else ""
            if not reason:
                raise ValueError("latch file is not a JSON object")
        except (OSError, ValueError):
            reason = "PATROL_LATCH_FILE_UNREADABLE"
        self.estop_latched = True
        self.estop_reason = f"{reason} (재시작 후 유지)"
        self.mode = "ESTOP"
        self.run_active = False

    def _write_estop_latch_locked(self) -> bool:
        path = self.estop_latch_path
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(
                json.dumps(
                    {
                        "estop_latched": True,
                        "estop_reason": self.estop_reason,
                        "session_id": self._session_id,
                        "latched_at_utc": datetime.now(timezone.utc).isoformat(),
                    },
                    ensure_ascii=False,
                ),
                encoding="utf-8",
            )
            tmp.replace(path)
            return True
        except OSError:
            return False

    def _clear_estop_latch_locked(self) -> bool:
        try:
            self.estop_latch_path.unlink(missing_ok=True)
            return True
        except OSError:
            return False

    def trigger_estop(self, reason: str = "OPERATOR_ESTOP", *, source: str = "OPERATOR") -> Tuple[bool, str]:
        with self._lock:
            newly = not self.estop_latched
            self.estop_latched = True
            if newly or not self.estop_reason:
                self.estop_reason = str(reason)
            self.mode = "ESTOP"
            self.run_active = False
            self.pending_mission = None
            persist_ok = self._write_estop_latch_locked()
        self._publish_control_now()
        if not persist_ok:
            self.get_logger().error("[MANAGER ESTOP] patrol_estop_latch.json 기록 실패")
        # 이미 정지 중이거나 중앙 매니저의 시설 정지 전파인 경우 ESTOP_TRIGGERED 반향 경보를 중복 발행하지 않습니다.
        if newly and str(source).upper() != "FACILITY_MANAGER":
            self._record_alert(
                "ESTOP_TRIGGERED",
                "PATROL",
                "HIGH",
                f"순찰 비상정지 작동: {reason}",
                source=str(source).upper(),
            )
            self.get_logger().error(f"[MANAGER ESTOP] {reason}")
        return (True, f"순찰 비상정지 작동 ({self.estop_reason})")

    def reset_estop(self) -> Tuple[bool, str]:
        now_m = time.monotonic()
        with self._lock:
            nav_st, nav_why = self.dep.effective_device_state("navigator", now_m)
            insp_st, insp_why = self.dep.effective_device_state("inspector", now_m)
            nav_raw = self.dep.devices["navigator"]["raw"]
            if self.facility_estop_active or self._facility_unknown_hold_locked():
                return (False, "해제 거부 — FACILITY_ESTOP_ACTIVE: 중앙 시설 비상정지가 먼저 해제되어야 합니다")
            if bool(nav_raw.get("in_keepout", False)):
                return (False, "해제 거부 — KEEPOUT_ACTIVE: 노바카터가 금지구역(KUKA 작업셀) 안에 있습니다")
            if nav_st in ("FAULT", "OFFLINE"):
                return (False, f"해제 거부 — navigator {nav_st} ({nav_why})")
            if insp_st == "FAULT":
                return (False, f"해제 거부 — inspector 고장 지속 ({insp_why})")
            if not self._clear_estop_latch_locked():
                return (False, "해제 거부 — patrol_estop_latch.json 삭제 실패")
            self.estop_latched = False
            self.estop_reason = ""
            self.mode = "IDLE"
            self.run_active = False
            self._reset_seq += 1
        self._publish_control_now()
        msg = "순찰 비상정지 및 대기 상태 해제 완료"
        self.get_logger().info(f"[MANAGER] {msg}")
        return (True, msg)

    def request_return_home(self) -> Tuple[bool, str]:
        now_m = time.monotonic()
        with self._lock:
            if self._motion_inhibited_locked():
                return (False, "귀환 불가: " + self._inhibit_reason_locked())
            ok, dep_state, dep_why = self.dep.check_task("return_home", now_m, estop_latched=self.estop_latched)
            if not ok and dep_state == "BLOCKED":
                return (False, f"귀환 불가: {dep_why}")
            self.pending_mission = None
            self._dispatch_locked("RETURN_HOME", [], 1, False)
            msg = f"안전 거점 귀환 지시 ({self.active_mission_id})"
        self._publish_control_now()
        return (True, msg)

    def request_snapshot(self, cmd: Dict[str, Any]) -> Tuple[bool, str]:
        now_m = time.monotonic()
        with self._lock:
            ok, _, dep_why = self.dep.check_task("snapshot", now_m, estop_latched=self.estop_latched)
            if not ok:
                return (False, f"스냅샷 불가: {dep_why}")
            self._snap_seq += 1
            req_id = str(cmd.get("request_id") or f"MGR_SNAP_{self._snap_seq:04d}")
        req = {
            "req_id": req_id,
            "kind": "OPERATOR_SNAPSHOT",
            "reason": str(cmd.get("reason") or "MANAGER_SNAPSHOT"),
            "zone_id": str(cmd.get("zone_id") or ""),
            "tier": cmd.get("tier"),
            "camera_pan_deg": cmd.get("camera_pan_deg"),
            "camera_pitch_deg": cmd.get("camera_pitch_deg"),
        }
        self.inspect_req_pub.publish(String(data=json.dumps(req, ensure_ascii=False)))
        return (True, f"스냅샷 요청 전송 ({req_id})")

    def _facility_unknown_hold_locked(self) -> bool:
        """시설 비상정지 값을 아직 못 받았는데, 필수이거나 퍼블리셔가 보이면 True (정지 유지)."""
        if self.facility_estop_known:
            return False
        if self.require_facility_estop:
            return True
        try:
            return int(self.count_publishers(self._facility_estop_topic)) > 0
        except Exception:  # noqa: BLE001
            return True

    def _facility_hold_locked(self) -> bool:
        return bool(self.facility_estop_active or self._facility_unknown_hold_locked())

    def _motion_inhibited_locked(self) -> bool:
        return bool(self.estop_latched or self._facility_hold_locked())

    def _inhibit_reason_locked(self) -> str:
        if self.estop_latched:
            return f"비상정지 활성 상태입니다 ({self.estop_reason}); 먼저 reset 하세요"
        if not self.facility_estop_active:
            return "중앙 시설 비상정지 상태를 아직 받지 못했습니다; 중앙 매니저 연결을 확인하세요"
        return "중앙 시설 비상정지 유지 중입니다; 중앙 매니저에서 reset_all 하세요"

    def _on_facility_estop(self, msg: Bool) -> None:
        active = bool(msg.data)
        with self._lock:
            changed = (active != self.facility_estop_active) or not self.facility_estop_known
            self.facility_estop_active = active
            self.facility_estop_known = True
            if active:
                self.run_active = False
                self.pending_mission = None
        if changed:
            self._publish_control_now()
            if active:
                self._record_alert(
                    "FACILITY_ESTOP",
                    "PATROL",
                    "HIGH",
                    "중앙 시설 비상정지 수신: 순찰 정지",
                    source="FACILITY_MANAGER",
                )
            self.get_logger().warn(f"[MANAGER] facility E-Stop {'ACTIVE' if active else 'cleared'}")

    def _dispatch_locked(self, mode: str, zones: List[str], laps: int, stop_on_alert: bool) -> None:
        self._mission_seq += 1
        self.active_mission_id = f"PATROL_{self._mission_seq:04d}"
        self.mode = mode
        self.run_active = True
        self.active_target_zones = list(zones)
        self.active_laps = max(1, int(laps))
        self.stop_on_alert = bool(stop_on_alert)

    def _publish_control_now(self) -> None:
        # 순번 부여와 발행을 같은 잠금 안에서 해서, 다른 스레드의 옛 명령이 최신 정지 뒤에 나가지 않게 합니다.
        with self._lock:
            self._cmd_seq += 1
            estop = bool(self.estop_latched)
            facility_hold = self._facility_hold_locked()
            hold = bool(estop or facility_hold)
            nav_cmd = {
                "seq": self._cmd_seq,
                "mode": "ESTOP" if estop else ("STOP" if hold else self.mode),
                "run": bool(self.run_active and not hold),
                "estop": estop,
                "facility_estop": bool(facility_hold),
                "reason": self.estop_reason,
                "mission_id": self.active_mission_id,
                "target_zones": self.active_target_zones,
                "laps": self.active_laps,
                "stop_on_alert": self.stop_on_alert,
            }
            # 시뮬레이터 경계는 순찰 비상정지뿐 아니라 시설 정지 · 미수신 보류(require_facility_estop) 중에도
            # estop=True 를 내려 주행 그래프 차단을 확실히 겁니다 (수동 cmd_vel 포함 완전 정지).
            sim_estop = bool(hold)
            sim_drive = {
                "seq": self._cmd_seq,
                "session_id": self._session_id,
                "reset_seq": self._reset_seq,
                "mode": "ESTOP" if sim_estop else self.mode,
                "run": bool(self.run_active and not hold),
                "estop": sim_estop,
            }
            self.sim_estop_pub.publish(Bool(data=sim_estop))
            self.sim_drive_cmd_pub.publish(String(data=json.dumps(sim_drive, ensure_ascii=False)))
            self.nav_cmd_pub.publish(String(data=json.dumps(nav_cmd, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # ROS 2 Services & Topic Callbacks
    # ------------------------------------------------------------------
    def _srv_start(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.start_patrol()
        resp.success, resp.message = ok, msg
        return resp

    def _srv_stop(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.stop_patrol("SERVICE_STOP")
        resp.success, resp.message = ok, msg
        return resp

    def _srv_estop(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.trigger_estop("SERVICE_ESTOP")
        resp.success, resp.message = ok, msg
        return resp

    def _srv_reset(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, msg = self.reset_estop()
        resp.success, resp.message = ok, msg
        return resp

    def _on_manager_command(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(cmd, dict):
            return
        action = str(cmd.get("action") or cmd.get("cmd") or "").strip().upper()
        if action in ("START", "DISPATCH", "PATROL"):
            if "continuous" in cmd:
                self.continuous_patrol = bool(cmd["continuous"])
            self.start_patrol(
                cmd.get("target_zones"),
                laps=int(cmd["laps"]) if cmd.get("laps") is not None else None,
                stop_on_alert=bool(cmd.get("stop_on_alert", False)),
            )
        elif action == "RECHECK":
            targets = cmd.get("target_viewpoints") or cmd.get("target_zones") or []
            if isinstance(targets, str):
                targets = [targets]
            self.start_patrol(targets, laps=1, stop_on_alert=bool(cmd.get("stop_on_alert", False)))
        elif action in ("STOP", "CANCEL", "ABORT"):
            self.stop_patrol("TOPIC_COMMAND_STOP")
        elif action in ("RETURN_HOME", "RETREAT"):
            self.request_return_home()
        elif action == "ESTOP":
            self.trigger_estop(
                str(cmd.get("reason") or "TOPIC_COMMAND_ESTOP"),
                source=str(cmd.get("source") or "TOPIC_COMMAND"),
            )
        elif action == "RESET":
            self.reset_estop()
        elif action in ("SNAPSHOT", "CAPTURE_SNAPSHOT"):
            self.request_snapshot(cmd)

    def _on_slot_manifest(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(payload, dict):
            return
        with self._lock:
            self.latest_manifest = payload
        self.inspect_manifest_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _on_nav_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            with self._lock:
                self.dep.update_device("navigator", data, time.monotonic())

    def _on_inspect_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            with self._lock:
                self.dep.update_device("inspector", data, time.monotonic())

    def _on_nav_event(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(ev, dict):
            return
        ev_type = str(ev.get("event_type") or "")
        if ev.get("is_alert"):
            self._record_alert(
                ev_type,
                str(ev.get("zone_id") or "PATROL"),
                str(ev.get("severity") or "MEDIUM"),
                str(ev.get("summary") or ""),
                snapshot_path=str(ev.get("snapshot_path") or ""),
                dose_msvh=ev.get("dose_msvh"),
            )
            if ev_type in ("KEEPOUT_VIOLATION", "SENSOR_FAULT", "LOCALIZATION_LOST"):
                self.trigger_estop(f"NAV_{ev_type}")
        if ev_type == "MISSION_DONE":
            with self._lock:
                if str(ev.get("mission_id") or "") == self.active_mission_id:
                    self.run_active = False
                    if not self.estop_latched:
                        self.mode = "IDLE"
                    self._last_mission_done_t = time.monotonic()

    def _on_inspect_verdict(self, msg: String) -> None:
        try:
            verdict = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(verdict, dict):
            return
        with self._lock:
            self.recent_verdicts.appendleft(verdict)
        try:
            with self.verdict_log_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(verdict, ensure_ascii=False) + "\n")
        except OSError:
            pass
        self.inspection_log_pub.publish(String(data=json.dumps(verdict, ensure_ascii=False)))

        if verdict.get("status") == "ALARM":
            snaps = verdict.get("snapshot_paths") or []
            atype = str(verdict.get("verdict") or "INSPECTION_ALARM")
            if atype in ("QUARANTINE_TRANSFER_REQUIRED", "DOSE_DRIFT"):
                atype = "GRADE_MISMATCH"
            self._record_alert(
                atype,
                str(verdict.get("zone_id") or ""),
                str(verdict.get("severity") or "MEDIUM"),
                str(verdict.get("summary") or ""),
                snapshot_path=str(snaps[-1]) if snaps else "",
                dose_msvh=verdict.get("ambient_dose_msvh"),
            )

    def _record_alert(
        self,
        alert_type: str,
        zone_id: str,
        severity: str,
        summary: str,
        *,
        snapshot_path: str = "",
        dose_msvh: Optional[float] = None,
        source: str = "PATROL",
    ) -> None:
        now_m = time.monotonic()
        norm_sum = str(summary or "").strip()
        with self._lock:
            for prev in list(self.recent_alerts)[:6]:
                if (
                    norm_sum
                    and str(prev.get("zone_id") or "") == zone_id
                    and str(prev.get("summary") or "").strip() == norm_sum
                    and (now_m - float(prev.get("_mono", 0.0))) <= 5.0
                ):
                    return
            rec = {
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                "alert_type": alert_type,
                "source": str(source).upper(),
                "zone_id": zone_id,
                "severity": severity,
                "summary": summary,
                "snapshot_path": snapshot_path,
                "dose_msvh": dose_msvh,
                "_mono": now_m,
            }
            self.recent_alerts.appendleft(rec)
        pub_rec = {k: v for k, v in rec.items() if k != "_mono"}
        try:
            with self.alert_log_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(pub_rec, ensure_ascii=False) + "\n")
        except OSError:
            pass
        self.alerts_pub.publish(String(data=json.dumps(pub_rec, ensure_ascii=False)))

    # ------------------------------------------------------------------
    # 4 Hz Control Heartbeat & 1 Hz Aggregated Status Loop
    # ------------------------------------------------------------------
    def _control_and_status_loop(self) -> None:
        last_status_t = 0.0
        while rclpy.ok() and not self._stop_event.is_set():
            now_m = time.monotonic()
            dispatch_now = False
            with self._lock:
                ok_route, route_gate, route_why = self.dep.check_task(
                    "patrol_route", now_m, estop_latched=self.estop_latched
                )
                ok_route = ok_route and not self._facility_hold_locked()
                # 1. 보류된 순찰/재점검 작업이 있고 하위 노드가 모두 READY 가 되면 즉시 배차
                if ok_route and self.pending_mission is not None and not self.run_active:
                    pm = self.pending_mission
                    self.pending_mission = None
                    self._dispatch_locked(pm["kind"], pm["target_zones"], pm["laps"], pm["stop_on_alert"])
                    dispatch_now = True
                # 2. auto_start 옵션 시 최초 READY 달성 즉시 1회 출발
                elif ok_route and self.auto_start and not self._auto_started_once and not self.run_active:
                    self._auto_started_once = True
                    self._dispatch_locked("RUN", list(self.default_zones), self.default_laps, False)
                    dispatch_now = True
                # 3. continuous_patrol 옵션 시 이전 미션 완료 후 interval 경과 시 재출발
                elif (
                    ok_route
                    and self.continuous_patrol
                    and not self.run_active
                    and self._last_mission_done_t > 0.0
                    and (now_m - self._last_mission_done_t) >= self.continuous_interval_sec
                ):
                    self._dispatch_locked("RUN", list(self.default_zones), self.default_laps, False)
                    dispatch_now = True

            try:
                self._publish_control_now()
                if dispatch_now:
                    self.get_logger().info(f"[MANAGER] Auto-dispatched {self.active_mission_id}: {self.active_target_zones}")

                if (now_m - last_status_t) >= self.status_period_sec:
                    last_status_t = now_m
                    status_msg = self.build_status_snapshot(now_m)
                    self.status_pub.publish(String(data=json.dumps(status_msg, ensure_ascii=False)))
            except Exception:
                if self._stop_event.is_set() or not rclpy.ok():
                    break

            if self._stop_event.wait(0.25):
                break

    def build_status_snapshot(self, now_sec: Optional[float] = None) -> Dict[str, Any]:
        now_m = time.monotonic() if now_sec is None else float(now_sec)
        with self._lock:
            nav_st, nav_why = self.dep.effective_device_state("navigator", now_m)
            insp_st, insp_why = self.dep.effective_device_state("inspector", now_m)
            ok_route, route_gate, route_why = self.dep.check_task(
                "patrol_route", now_m, estop_latched=self.estop_latched
            )
            nav_raw = self.dep.devices["navigator"]["raw"]
            insp_raw = self.dep.devices["inspector"]["raw"]
            return {
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                "mode": "ESTOP" if (self.estop_latched or self._facility_hold_locked()) else self.mode,
                "run": bool(self.run_active and not (self.estop_latched or self._facility_hold_locked())),
                "estop_latched": self.estop_latched,
                "estop_reason": self.estop_reason,
                "facility_estop_active": self.facility_estop_active,
                "facility_estop_known": self.facility_estop_known,
                "continuous_patrol": self.continuous_patrol,
                "active_mission_id": self.active_mission_id,
                "active_target_zones": list(self.active_target_zones),
                "pending_mission": dict(self.pending_mission) if self.pending_mission else None,
                "dependency_check": {
                    "patrol_route_ready": ok_route,
                    "gate": route_gate,
                    "blocked_by": "" if ok_route else route_why,
                },
                "devices": {
                    "navigator": {
                        "state": nav_st,
                        "reason": nav_why,
                        "fsm_state": nav_raw.get("fsm_state", "UNKNOWN"),
                        "active_zone": nav_raw.get("active_zone", ""),
                        "position_xy": nav_raw.get("position_xy"),
                        "in_keepout": bool(nav_raw.get("in_keepout", False)),
                        "battery_pct": nav_raw.get("battery_pct"),
                        "dose_msvh": nav_raw.get("dose_msvh"),
                        "upper_dose_msvh": nav_raw.get("upper_dose_msvh"),
                    },
                    "inspector": {
                        "state": insp_st,
                        "reason": insp_why,
                        "manifest_source": insp_raw.get("manifest_source", "yaml"),
                        "inspected_count": insp_raw.get("inspected_count", 0),
                    },
                },
                "recent_verdicts": list(self.recent_verdicts)[:10],
                "recent_alerts": list(self.recent_alerts)[:10],
            }


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolManagerNode()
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
