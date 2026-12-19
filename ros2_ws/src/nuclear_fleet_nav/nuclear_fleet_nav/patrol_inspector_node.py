"""ROS 2 `/patrol/inspector` 노드 (`patrol_inspector_node.py`).

반입 라인 아키텍처의 `camera_node` 에 대응하는 순찰 시각·선량 판정 전담 노드입니다:
- `/patrol/navigator` 의 점검 요청(`/patrol/inspect/request`)을 받아
  Isaac Sim 경계(`/patrol/sim/cam/request` -> `/patrol/sim/cam/captures`)로 마스트 2축 Pan-Tilt 촬영을 지시합니다.
- 별도 프로세스에서 OpenCV/ZXing 바코드·숫자 판독과 2채널(하단 0.55 m · 상단 1.58 m) 선량 역산 및
  NNLS 단일 이상 드럼 특정을 수행하고, 최종 정형 판정(`/patrol/inspect/verdict`)을 `/patrol/manager` 로 올립니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import threading
import time
from typing import Any, Dict, Optional, Tuple
import yaml

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from nuclear_fleet_nav.inspector_engine import PatrolInspectorEngine, localize_capture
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


def _default_config_dir() -> Path:
    src_cfg = Path(__file__).resolve().parents[1] / "config"
    if (src_cfg / "facility_zones.yaml").is_file():
        return src_cfg
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("nuclear_fleet_nav")) / "config"
        if (share_cfg / "facility_zones.yaml").is_file():
            return share_cfg
    except Exception:
        pass
    return src_cfg


class PatrolInspectorNode(Node):
    def __init__(self) -> None:
        super().__init__("inspector", namespace="/patrol")

        ws_root = _find_workspace_root()
        self.declare_parameter("sim_namespace", pt.DEFAULT_SIM_NAMESPACE)
        self.declare_parameter("status_hz", 1.0)
        self.declare_parameter("config_dir", str(_default_config_dir()))
        self.declare_parameter("facility_zones_file", "facility_zones.yaml")
        self.declare_parameter("log_dir", str(ws_root / "logs"))
        self.declare_parameter(
            "label_reader_dir",
            str(ws_root / "isaacsim" / "scene" / "assets" / "drum_overpack_band"),
        )
        self.declare_parameter("capture_timeout_sec", 25.0)

        sim_ns = str(self.get_parameter("sim_namespace").value)
        self.status_period_sec = 1.0 / max(0.2, float(self.get_parameter("status_hz").value))

        cfg_dir = Path(str(self.get_parameter("config_dir").value))
        zones_file = str(self.get_parameter("facility_zones_file").value)
        log_dir = Path(str(self.get_parameter("log_dir").value))
        reader_dir = Path(str(self.get_parameter("label_reader_dir").value))
        self.capture_timeout_sec = float(self.get_parameter("capture_timeout_sec").value)

        facility_zones = yaml.safe_load((cfg_dir / zones_file).read_text(encoding="utf-8"))
        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))

        self._dose_lock = threading.Lock()
        self._latest_dose_msvh: float = 0.0002
        self._latest_upper_dose_msvh: Optional[float] = None
        self._latest_dose_xy: Optional[Tuple[float, float]] = None
        self._last_dose_t: float = 0.0

        self._cap_lock = threading.Lock()
        self._pending_captures: Dict[str, Tuple[threading.Event, Dict[str, Any]]] = {}
        self._busy_count: int = 0
        self._verdict_seq: int = 0
        self._stop_event = threading.Event()

        self.sim_layout: Optional[Dict[str, Any]] = None
        self.cb_group = ReentrantCallbackGroup()
        self.cam_req_pub = self.create_publisher(String, pt.sim_topic("cam/request", sim_ns), _qos(20))
        self.resp_pub = self.create_publisher(String, "~/response", _qos(50))
        self.verdict_pub = self.create_publisher(String, "~/verdict", _qos(50))
        self.status_pub = self.create_publisher(String, "~/status", _qos(5))

        # Isaac Sim 이 다른 PC 면 촬영 사진을 메시지 (png_base64) 에서 꺼내 여기에 저장해 판독 · 기록에 씀
        self.capture_dir = log_dir / "snapshots" / "patrol_captures"
        self.engine = PatrolInspectorEngine(
            facility_zones,
            drum_specs,
            log_dir / "snapshots" / "pallet_inspection",
            reader_dir=reader_dir,
            capture_fn=self._request_sim_capture,
            live_dose_fn=self._get_live_dose,
        )

        self.create_subscription(
            String, pt.sim_topic("layout", sim_ns), self._on_sim_layout, _qos(1, latched=True), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.sim_topic("cam/captures", sim_ns), self._on_sim_capture, _qos(50), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.sim_topic("dose", sim_ns), self._on_sim_dose, _qos(10), callback_group=self.cb_group
        )
        self.create_subscription(
            String, "~/manifest", self._on_manifest, _qos(1, latched=True), callback_group=self.cb_group
        )
        self.create_subscription(
            String, "~/request", self._on_inspect_request, _qos(20), callback_group=self.cb_group
        )

        self._status_thread = threading.Thread(
            target=self._status_heartbeat_worker, name="patrol_inspector_status", daemon=True
        )
        self._status_thread.start()
        self.get_logger().info(
            f"/patrol/inspector ready (zones={zones_file}, viewpoints={len(self.engine.viewpoints)}, "
            f"reader_ok={not bool(self.engine.reader_error)})"
        )

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()

    def _get_live_dose(self) -> Tuple[float, Optional[float], Optional[Tuple[float, float]]]:
        t_prev = self._last_dose_t
        if t_prev > 0.0:
            deadline = time.monotonic() + 0.6
            while time.monotonic() < deadline and self._last_dose_t <= t_prev and not self._stop_event.is_set():
                time.sleep(0.05)
        with self._dose_lock:
            return (self._latest_dose_msvh, self._latest_upper_dose_msvh, self._latest_dose_xy)

    def _request_sim_capture(self, req: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        req_id = str(req.get("request_id") or f"snap-{time.monotonic_ns()}")
        req = {**req, "request_id": req_id}
        ev = threading.Event()
        holder: Dict[str, Any] = {}
        with self._cap_lock:
            self._pending_captures[req_id] = (ev, holder)
        try:
            self.cam_req_pub.publish(String(data=json.dumps(req, ensure_ascii=False)))
            if not ev.wait(timeout=self.capture_timeout_sec):
                self.get_logger().warn(f"[INSPECTOR] 카메라 캡처 응답 시간 초과 ({req_id})")
                return None
            return dict(holder)
        finally:
            with self._cap_lock:
                self._pending_captures.pop(req_id, None)

    def _on_sim_layout(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.sim_layout = data

    def _on_sim_capture(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        req_id = str(data.get("request_id") or "")
        with self._cap_lock:
            entry = self._pending_captures.get(req_id)
        if entry is None:
            return
        try:
            data = localize_capture(data, self.capture_dir)
        except OSError as exc:
            self.get_logger().warn(f"[INSPECTOR] 촬영 사진 저장 실패 ({req_id}): {exc}")
            data = {k: v for k, v in data.items() if k != "png_base64"}
        ev, holder = entry
        holder.update(data)
        ev.set()

    def _on_sim_dose(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            lo = float(data["dose_msvh"])
        except (KeyError, TypeError, ValueError):
            return
        raw_hi = data.get("upper_dose_msvh")
        raw_xy = data.get("xy")
        with self._dose_lock:
            self._latest_dose_msvh = lo
            if raw_hi is not None:
                try:
                    self._latest_upper_dose_msvh = float(raw_hi)
                except (TypeError, ValueError):
                    pass
            if isinstance(raw_xy, (list, tuple)) and len(raw_xy) >= 2:
                try:
                    self._latest_dose_xy = (float(raw_xy[0]), float(raw_xy[1]))
                except (TypeError, ValueError):
                    pass
            self._last_dose_t = time.monotonic()

    def _on_manifest(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(payload, dict):
            self.engine.apply_manifest_update(payload)

    def _publish_verdict(self, report: Dict[str, Any]) -> None:
        self._verdict_seq += 1
        enriched = {
            "report_id": f"INSP_{self._verdict_seq:05d}",
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            **report,
        }
        self.verdict_pub.publish(String(data=json.dumps(enriched, ensure_ascii=False)))

    def _on_inspect_request(self, msg: String) -> None:
        try:
            req = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(req, dict):
            return
        threading.Thread(
            target=self._handle_request_worker,
            args=(req,),
            name="inspector_req_worker",
            daemon=True,
        ).start()

    def _handle_request_worker(self, req: Dict[str, Any]) -> None:
        req_id = str(req.get("req_id") or "")
        kind = str(req.get("kind") or "").upper()
        with self._cap_lock:
            self._busy_count += 1
        try:
            if kind == "VIEWPOINT_STEP":
                out = self.engine.step_viewpoint(
                    session_id=str(req.get("session_id") or req.get("viewpoint") or ""),
                    viewpoint_id=str(req.get("viewpoint") or ""),
                    offset_m=float(req.get("offset_m", 0.0)),
                    max_shots_per_tier=int(req.get("max_shots_per_tier", 1)),
                    robot_pose_map=req.get("robot_pose_map"),
                    docking=req.get("docking") or {},
                )
            elif kind == "DOSE_SAMPLE":
                out = self.engine.record_dose_sample(
                    session_id=str(req.get("session_id") or req.get("viewpoint") or ""),
                    viewpoint_id=str(req.get("viewpoint") or ""),
                    offset_m=float(req.get("offset_m", 0.0)),
                    robot_pose_map=req.get("robot_pose_map"),
                )
            elif kind == "FINALIZE_VIEWPOINT":
                out = self.engine.finalize_viewpoint(
                    session_id=str(req.get("session_id") or req.get("viewpoint") or ""),
                    viewpoint_id=str(req.get("viewpoint") or ""),
                    revisited=bool(req.get("revisited", False)),
                    fail=str(req.get("fail") or ""),
                    docking=req.get("docking"),
                    allow_dose_localize_request=bool(req.get("allow_dose_localize", True)),
                )
                if not out.get("need_dose_localize") and isinstance(out.get("report"), dict):
                    self._publish_verdict(out["report"])
                    for rev in out.get("revisions") or []:
                        self._publish_verdict(rev)
            elif kind == "QUARANTINE_CHECK":
                out = self.engine.check_quarantine_zone(
                    zone_id=str(req.get("zone_id") or "Q1"),
                    sensor_xy=req.get("sensor_xy"),
                )
                if isinstance(out.get("report"), dict):
                    self._publish_verdict(out["report"])
            elif kind == "OPERATOR_SNAPSHOT":
                cap = self._request_sim_capture(
                    {
                        "request_id": req_id or f"op-{time.monotonic_ns()}",
                        "reason": str(req.get("reason") or "OPERATOR_SNAPSHOT"),
                        "zone_id": str(req.get("zone_id") or ""),
                        "tier": req.get("tier"),
                        "camera_pan_deg": req.get("camera_pan_deg"),
                        "camera_pitch_deg": req.get("camera_pitch_deg"),
                    }
                )
                out = {"ok": cap is not None, "capture": cap}
                if cap is not None:
                    self._publish_verdict(
                        {
                            "report_type": "OPERATOR_SNAPSHOT",
                            "zone_id": str(req.get("zone_id") or ""),
                            "status": "OK",
                            "verdict": "SNAPSHOT_SAVED",
                            "severity": "INFO",
                            "recommended_action": "NONE",
                            "snapshot_paths": [cap.get("path")] if cap.get("path") else [],
                            "ambient_dose_msvh": cap.get("ambient_dose_msvh"),
                            "upper_dose_msvh": cap.get("upper_dose_msvh"),
                            "summary": f"Operator snapshot saved: {cap.get('path', '')}",
                        }
                    )
            else:
                out = {"ok": False, "error": f"UNKNOWN_KIND:{kind}"}
        except Exception as exc:
            out = {"ok": False, "error": str(exc)}
        finally:
            with self._cap_lock:
                self._busy_count = max(0, self._busy_count - 1)

        if req_id:
            resp = {"req_id": req_id, "kind": kind, **out}
            self.resp_pub.publish(String(data=json.dumps(resp, ensure_ascii=False)))

    def _status_heartbeat_worker(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            with self._cap_lock:
                busy = self._busy_count > 0
            if self.engine.reader_error:
                state, reason = "FAULT", self.engine.reader_error
            elif busy:
                state, reason = "BUSY", "INSPECTING"
            else:
                state, reason = "READY", "OK"
            payload = {
                "device_id": "inspector",
                "state": state,
                "reason": reason,
                "manifest_source": self.engine.manifest_source,
                "viewpoints_count": len(self.engine.viewpoints),
                "inspected_count": self.engine.inspected_count,
            }
            try:
                self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
            except Exception:
                if self._stop_event.is_set() or not rclpy.ok():
                    break
            if self._stop_event.wait(self.status_period_sec):
                break


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolInspectorNode()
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
