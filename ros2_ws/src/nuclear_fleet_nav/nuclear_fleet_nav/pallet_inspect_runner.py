"""ROS 2 순찰의 팔레트별 점검: Nav2 로 근처까지 → LiDAR 정차 보정 → 노바 카메라 촬영 → 라벨 판독.

`patrol_node` 에서 호출합니다. 정차 보정은 `/nova_carter/scan` 과 `/nova_carter/odom` 만 씁니다.
"""

from __future__ import annotations

import importlib.util
import json
import math
from pathlib import Path
import threading
import time
from typing import Callable, Dict, List, Optional, Set

from geometry_msgs.msg import Twist
import numpy as np

from nuclear_fleet_nav import pallet_docking as dock
from nuclear_fleet_nav.inspector_engine import merge_single_photo_reads
from nuclear_fleet_nav.pallet_inspection import (
    CAMERA_FORWARD_M,
    DRUM_RADIUS_M,
    FRONT_VIEW_DIST_M,
    Viewpoint,
    YamlSlotManifestProvider,
    apply_dose_check,
    build_viewpoints,
    database,
    detect_unregistered_slots,
    estimate_quarantine_zone_dose,
    DoseReconciler,
    estimate_viewpoint_dose,
    evaluate,
    is_slot_empty_in_scan,
    localize_hot_drum,
)
from nuclear_fleet_nav.patrol_planner import PatrolWaypoint

# 드럼 중심선에서 로봇 중심까지의 기본 정차 거리 (실제 도킹 시에는 viewpoint 별 stand_xy - look_at 거리를 사용)
STAND_M = DRUM_RADIUS_M + FRONT_VIEW_DIST_M + CAMERA_FORWARD_M
NAV_BACKOFF_M = 0.06      # Nav2 목표는 살짝 뒤로 (벽·맞은편 팔레트 간섭 방지)
PRE_DOCK_M = 0.06         # 마지막 직진 구간
FRONT_STOP_M, REAR_STOP_M, SIDE_M = 0.42, 0.52, 0.30
AIRLOCK_SCAN_STALE_ABORT_S = 10.0     # 에어록 통과 중 스캔이 이만큼(벽시계) 안 오면 포기 (순찰 LiDAR 감시 10 s 와 같음)
MID_SIDES = ("MID_N", "MID_S")
AISLE_VIEW_RANGE_M = (0.86, 1.30)
AISLE_MAX_VIEW_ANGLE_RAD = math.radians(20.0)
# 팔레트 면을 따라 옮겨 서는 거리 (m, 0 은 정면). 옮기면 라벨을 보는 각도가 달라집니다.
RETAKE_OFFSETS_M = (0.0, 0.35, -0.35)    # 도착해서 바로
REVISIT_OFFSETS_M = (0.50, -0.50, 0.0)   # 같은 면의 다른 팔레트를 본 뒤 다시 와서
DOSE_LOCALIZE_OFFSETS_M = (-0.34, 0.34)  # 선량 이상 시 좌·우 2점 측정으로 단일 드럼 특정


class PalletInspectRunner:
    def __init__(
        self,
        node,
        facility_zones: Dict,
        reader_dir: Optional[Path],
        out_dir: Path,
        drum_specs: Optional[Dict] = None,
        *,
        inspector_rpc: Optional[Callable[[Dict], Optional[Dict]]] = None,
    ):
        self.node = node
        self.facility_zones = facility_zones
        self.drum_specs = drum_specs
        self.inspector_rpc = inspector_rpc
        # Nav2 의 velocity_smoother → collision_monitor 를 거치게 보냅니다. cmd_vel 에 직접 쓰면
        # 그쪽의 정지 명령과 번갈아 들어가 로봇이 거의 움직이지 않습니다.
        self.cmd_pub = node.create_publisher(Twist, "/nova_carter/cmd_vel_nav", 10)
        self.manifest = YamlSlotManifestProvider(facility_zones)
        self.manifest_source: str = "yaml"
        self._manifest_lock = threading.Lock()
        self._manifest_revision: int = getattr(self.manifest, "revision", 0)
        self.viewpoints = build_viewpoints(facility_zones, manifest=self.manifest)
        self.empty_markers = self.manifest.empty_markers()
        self._reported_unregistered = set()
        self.db = database(self.viewpoints)
        self.out_dir = Path(out_dir)
        self.reader = None
        self.templates = None
        if self.inspector_rpc is None and reader_dir is not None:
            spec = importlib.util.spec_from_file_location("opencv_label_reader", str(Path(reader_dir) / "label_reader.py"))
            self.reader = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self.reader)
            self.templates = self.reader.Templates(str(Path(reader_dir) / "textures"))
        self._lock = threading.Lock()
        self._scan = None            # (수신 시각, 점)
        self._odom = None            # (x, y, yaw)
        self._anchor = None          # (map 자세, 그때의 odom 자세)
        self._corridor = None
        self._target = None          # 지게차 양보 판단에 쓰는 현재 목적지
        self._photo_id = ""
        self._photo_path = ""
        self._photo_dose: Optional[float] = None
        self._photo_upper_dose: Optional[float] = None
        self._photo_xy: Optional[tuple] = None
        self._photo_ready = threading.Event()

    def set_manifest_provider(self, provider, source_name: str = "manager") -> None:
        """`nuclear_manager` 또는 YAML 적재 목록 공급자를 교체하고 다음 점검 전에 반영되도록 표시합니다."""
        lock = getattr(self, "_manifest_lock", None)
        if lock is not None:
            with lock:
                self.manifest = provider
                self.manifest_source = str(source_name)
                self._manifest_revision = -1
        else:
            self.manifest = provider
            self.manifest_source = str(source_name)
            self._manifest_revision = -1
        self.refresh_manifest()

    def refresh_manifest(self) -> bool:
        """매니페스트 공급자의 변경 버전을 확인해 촬영 위치(`viewpoints`), 빈 슬롯(`empty_markers`), 라벨 DB를 갱신합니다."""
        manifest = getattr(self, "manifest", None)
        if manifest is None:
            return False
        lock = getattr(self, "_manifest_lock", None)
        if lock is not None:
            with lock:
                rev = int(getattr(manifest, "revision", 0))
                if rev == getattr(self, "_manifest_revision", None) and getattr(self, "viewpoints", None) is not None:
                    return False
                views = build_viewpoints(self.facility_zones, manifest=manifest)
                empties = manifest.empty_markers()
                db_map = database(views)
                self.viewpoints = views
                self.empty_markers = empties
                self.db = db_map
                self._manifest_revision = rev
                return True
        views = build_viewpoints(self.facility_zones, manifest=manifest)
        self.viewpoints = views
        self.empty_markers = manifest.empty_markers()
        self.db = database(views)
        self._manifest_revision = int(getattr(manifest, "revision", 0))
        return True

    def _emit_inspection_report(self, payload: Dict) -> None:
        cb = getattr(self.node, "_publish_inspection_report", None)
        if callable(cb):
            cb(payload)

    # --- 구독 콜백에서 호출 -------------------------------------------------
    def on_scan(self, msg) -> None:
        pts = dock.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_max)
        with self._lock:
            self._scan = (time.monotonic(), pts)

    def on_odom(self, msg) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._odom = (float(p.x), float(p.y), yaw)

    def on_amcl(self, msg) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            if self._odom is not None:
                self._anchor = ((float(p.x), float(p.y), yaw), self._odom)

    def on_snapshot_saved(self, data: Dict) -> bool:
        """점검 촬영 응답이면 True (구역 단위 점검에는 넘기지 않음)."""
        rid = str(data.get("request_id", ""))
        if not rid:
            return False
        if rid == self._photo_id:
            self._photo_path = str(data.get("path", ""))
            raw_dose = data.get("ambient_dose_msvh")
            self._photo_dose = float(raw_dose) if raw_dose is not None else None
            raw_upper = data.get("upper_dose_msvh")
            self._photo_upper_dose = float(raw_upper) if raw_upper is not None else None
            raw_xy = data.get("xy")
            self._photo_xy = (
                (float(raw_xy[0]), float(raw_xy[1]))
                if isinstance(raw_xy, (list, tuple)) and len(raw_xy) >= 2
                else None
            )
            self._photo_ready.set()
        return True

    # --- 자세 ----------------------------------------------------------------
    def odom_pose(self):
        with self._lock:
            return self._odom

    def map_pose(self):
        """마지막 AMCL 자세에 그 뒤의 odom 이동량을 더합니다."""
        with self._lock:
            if self._anchor is None or self._odom is None:
                return None
            (mx, my, myaw), then = self._anchor
            rx, ry = dock.from_frame(then, self._odom[:2])
            x, y = dock.to_frame((mx, my, myaw), (rx, ry))
            return (x, y, dock.wrap(myaw + self._odom[2] - then[2]))

    # --- 저속 직접 주행 -------------------------------------------------------
    def _stop(self) -> None:
        self.cmd_pub.publish(Twist())

    def _cmd(self, v: float, w: float) -> None:
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def _allowed(self, goal_handle) -> bool:
        blocked, _ = self.node.safety.is_motion_blocked()
        return not (blocked or goal_handle.is_cancel_requested or self.node.manual_teleop_override
                    or self.node._pending_retreat_reason is not None
                    or getattr(self.node, "_yield_timeout", None) is not None)   # 양보 대기 상한을 넘은 구역은 그만 둠

    def _yield_forklift(self, goal_handle) -> float:
        """지게차 우선 통행 규칙에 걸리면 정지하고 기다립니다. 기다린 시간(초)을 돌려줍니다.

        좁은 곳에서 우회를 시도하지 않고 지게차가 비킬 때까지 섭니다. 정지 · 취소 조건이면 바로 풀립니다.
        """
        node, t0, alerted, reason = self.node, time.monotonic(), False, None
        now_sim = getattr(node, "_now_sec", time.monotonic)
        t0_sim, max_wait = now_sim(), float(getattr(node, "yield_max_wait_sec", float("inf")))
        evaluate = getattr(node, "_eval_forklift_yield", None)     # 위치 끊김 · 임무 레인 잠금 · 지게차 정지를 같은 규칙으로
        zone_budget = getattr(node, "_zone_yield_budget", None)     # 같은 보관 구역에서 이미 기다린 시간과 합쳐 상한을 셈
        budget = zone_budget(getattr(self._target, "zone_id", None)) if callable(zone_budget) else {"spent": 0.0}
        spent_before = float(budget.get("spent", 0.0))
        while self._allowed(goal_handle):
            if callable(evaluate):
                decision = evaluate(next_wp=self._target)
            else:
                decision = node.planner.evaluate_forklift_yield(node.patrol_xy, node.forklift_xy, next_wp=self._target)
            if not decision.should_yield:
                break
            self._stop()
            if reason is None:
                reason = decision.reason
                node.get_logger().info(f"[YIELD] 직접 주행 중 지게차 양보: {reason}")
            if not alerted and time.monotonic() - t0 > node.yield_wait_limit_sec:
                alerted = True
                node._publish_patrol_alert("LANE_BLOCKED", self._target.zone_id, "HIGH", f"지게차 대기 중: {decision.reason}")
            waited = spent_before + max(0.0, now_sim() - t0_sim)
            if waited > max_wait:
                node._yield_timeout = {"zone_id": getattr(self._target, "zone_id", "UNKNOWN"), "reason": decision.reason, "waited_sec": round(waited, 1)}
                node.get_logger().warn(
                    f"[YIELD] 직접 주행 양보 대기 {waited:.0f} s 가 상한 {max_wait:.0f} s 를 넘음 ({decision.reason}) -> 구역 보류"
                )
                break
            time.sleep(0.1)
        if reason is None:
            return 0.0
        budget["spent"] = spent_before + max(0.0, now_sim() - t0_sim)
        node.get_logger().info("[YIELD] 직접 주행 재개" if self._allowed(goal_handle) else "[YIELD] 대기 중단")
        return time.monotonic() - t0

    def _obstacle(self, v: float) -> bool:
        with self._lock:
            scan = self._scan
        if scan is None or time.monotonic() - scan[0] > 1.0:
            return True
        x, y = scan[1][:, 0], scan[1][:, 1]
        side = abs(y) < SIDE_M
        if v > 0:
            return bool((side & (x > 0.15) & (x < FRONT_STOP_M)).sum() > 3)
        return bool((side & (x < -0.45) & (x > -REAR_STOP_M)).sum() > 3)

    def _turn_to(self, point_odom, goal_handle, timeout: float = 35.0) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end and self._allowed(goal_handle):
            end += self._yield_forklift(goal_handle)
            if not self._allowed(goal_handle):
                break
            pose = self.odom_pose()
            err = dock.wrap(math.atan2(point_odom[1] - pose[1], point_odom[0] - pose[0]) - pose[2])
            if abs(err) < 0.05:
                self._stop()
                return True
            # 감속 영역(65%) 및 시뮬레이션 시간 배율에서도 180° 회전이 제한 시간 안에 끝나도록 최저 0.30 rad/s
            self._cmd(0.0, math.copysign(max(0.30, min(0.70, 1.8 * abs(err))), err))
            time.sleep(0.05)
        self._stop()
        pose = self.odom_pose()
        err = dock.wrap(math.atan2(point_odom[1] - pose[1], point_odom[0] - pose[0]) - pose[2])
        self.node.get_logger().warn(
            f"[DOCK] 회전 중단: 남은 각 {math.degrees(err):.1f}°, motion={self.node.safety.is_motion_blocked()}, "
            f"cancel={goal_handle.is_cancel_requested}, retreat={self.node._pending_retreat_reason}")
        return False

    def _go_to(self, point_odom, goal_handle, timeout: float = 35.0) -> bool:
        """odom 좌표의 점까지 저속 이동. 뒤에 있으면 후진합니다."""
        start = self.odom_pose()
        ahead = dock.from_frame(start, point_odom)
        if math.hypot(*ahead) < 0.03:
            return True
        direction = -1.0 if ahead[0] < 0.0 else 1.0
        aim = point_odom if direction > 0 else (2 * start[0] - point_odom[0], 2 * start[1] - point_odom[1])
        if not self._turn_to(aim, goal_handle):
            return False
        end = time.monotonic() + timeout
        while time.monotonic() < end and self._allowed(goal_handle):
            end += self._yield_forklift(goal_handle)
            if not self._allowed(goal_handle):
                break
            pose = self.odom_pose()
            x, y = dock.from_frame(pose, point_odom)
            along = x * direction
            if along < 0.02:
                self._stop()
                return True
            if self._obstacle(direction):
                self.node.get_logger().warn(f"[DOCK] 장애물로 정지: 방향 {direction:+.0f}, 남은 거리 {along:.2f} m")
                break
            heading = math.atan2(y * direction, along) if math.hypot(x, y) > 0.10 else 0.0
            self._cmd(direction * max(0.05, min(0.15, 0.8 * along)), max(-0.4, min(0.4, 1.5 * heading)))
            time.sleep(0.05)
        self._stop()
        return False

    def _locate(self, expected_local, goal_handle):
        """정지 후 새 스캔에서 팔레트를 찾습니다."""
        since = time.monotonic() + 0.4
        end = since + 4.0
        while time.monotonic() < end and self._allowed(goal_handle):
            with self._lock:
                scan = self._scan
            if scan is not None and scan[0] >= since:
                found = dock.find_pallet(scan[1], expected_local)
                if found is not None:
                    return found
                since = scan[0] + 1e-3
            time.sleep(0.05)
        return None

    @staticmethod
    def _uses_pan_tilt(view: Viewpoint) -> bool:
        """모든 통로에서 차체를 90° 틀지 않고 2축 Pan-Tilt 마스트로 측면 촬영합니다."""
        return view.side in ("FRONT", "REAR", *MID_SIDES)

    def dock_to(self, view: Viewpoint, goal_handle, offset: float = 0.0) -> Dict:
        """정해진 거리에 팔레트를 보고 섭니다. `offset` 만큼 면을 따라 옮겨 섭니다. 반환에 팔레트 이탈량이 들어갑니다."""
        pose = self.map_pose()
        if pose is None:
            return {"ok": False, "reason": "NO_LOCALIZATION"}
        x, y = view.stand_xy
        self._target = PatrolWaypoint(view.zone, x, y, 0.0, self.node.planner.classify_lane(x, y))
        if self._uses_pan_tilt(view):
            # Nav2 정차 시 통로 축(0° 또는 180°)에서 6° 넘게 틀어져 있으면 먼저 통로 축과 평행하게 미세 정렬합니다.
            if abs(math.cos(pose[2])) < 0.994:
                aisle_yaw = 0.0 if math.cos(pose[2]) >= 0.0 else math.pi
                yaw_deadline = time.monotonic() + 4.0
                try:
                    while time.monotonic() < yaw_deadline and self._allowed(goal_handle):
                        cur = self.map_pose()
                        if cur is None:
                            break
                        yerr = dock.wrap(aisle_yaw - cur[2])
                        if abs(yerr) <= 0.05:
                            break
                        self._cmd(0.0, math.copysign(max(0.25, min(0.60, 1.6 * abs(yerr))), yerr))
                        time.sleep(0.05)
                finally:
                    self._stop()
                pose = self.map_pose() or pose

            target_x = view.stand_xy[0] + float(offset)
            dx0 = target_x - pose[0]
            # Nav2 도착 허용오차로 팔레트 정면에서 좌우로 치우쳐 멈춘 경우(offset=0.0 포함)
            # 통로 방향(|cos(yaw)|>=0.8)으로 직선 미세이동해 정중앙(±5 cm)에 맞춘 뒤 촬영합니다.
            need_align = abs(offset) > 1e-3 or (
                abs(math.cos(pose[2])) >= 0.8 and 0.12 < abs(dx0) <= 0.80
            )
            if need_align:
                deadline = time.monotonic() + 6.0
                try:
                    while time.monotonic() < deadline and self._allowed(goal_handle):
                        cur = self.map_pose()
                        if cur is None:
                            break
                        dx = target_x - cur[0]
                        if abs(dx) <= 0.05:
                            break
                        if abs(math.cos(cur[2])) < 0.7:
                            break
                        fwd_sign = 1.0 if (dx * math.cos(cur[2])) >= 0.0 else -1.0
                        if getattr(self, "_scan", None) is not None and self._obstacle(fwd_sign):
                            break
                        self._cmd(0.25 * fwd_sign, 0.0)
                        time.sleep(0.05)
                finally:
                    self._stop()
                pose = self.map_pose() or pose
            with self._lock:
                scan = self._scan
            slot_xy = (
                view.look_at[0],
                view.look_at[1] - (1.0 if view.stand_xy[1] > view.look_at[1] else -1.0) * 0.34,
            )
            if scan is not None and is_slot_empty_in_scan(scan[1], pose, slot_xy):
                # 정지 직후 단일 스캔의 AMCL 미세 흔들림 오판을 막기 위해 새 스캔 1회 재확인
                prev_t = scan[0]
                wait_until = time.monotonic() + 0.45
                while time.monotonic() < wait_until and self._allowed(goal_handle):
                    with self._lock:
                        cur_scan = self._scan
                    if cur_scan is not None and cur_scan[0] > prev_t:
                        scan = cur_scan
                        break
                    time.sleep(0.05)
                pose = self.map_pose() or pose
                if scan is not None and is_slot_empty_in_scan(scan[1], pose, slot_xy):
                    return {"ok": False, "reason": "MISSING_PALLET"}
            mid_dist_m = math.hypot(view.look_at[0] - pose[0], view.look_at[1] - pose[1])
            return {"ok": True, "shift_m": [0.0, 0.0], "error_m": 0.0, "mid_dist_m": round(mid_dist_m, 4), "pan_tilt": True}
        stand_m = math.dist(view.stand_xy, view.look_at)
        pre_dock_m = 0.04 if view.side in MID_SIDES else PRE_DOCK_M
        expected = dock.from_frame(pose, view.look_at)
        if not self._turn_to(dock.to_frame(self.odom_pose(), expected), goal_handle):
            return {"ok": False, "reason": "DOCK_INTERRUPTED"}
        shift = None
        for attempt in range(4):
            pose = self.map_pose()
            found = self._locate(dock.from_frame(pose, view.look_at), goal_handle)
            if found is None:
                with self._lock:
                    scan = self._scan
                slot_xy = (
                    view.look_at[0],
                    view.look_at[1] - (1.0 if view.stand_xy[1] > view.look_at[1] else -1.0) * 0.34,
                )
                if scan is not None and is_slot_empty_in_scan(scan[1], pose, slot_xy):
                    return {"ok": False, "reason": "MISSING_PALLET", "shift_m": shift}
                return {"ok": False, "reason": "PALLET_NOT_FOUND", "shift_m": shift}
            mid, normal = found
            if shift is None:
                found_map = dock.to_frame(pose, mid)
                shift = [round(float(found_map[0] - view.look_at[0]), 3), round(float(found_map[1] - view.look_at[1]), 3)]
            odom = self.odom_pose()
            tangent = np.array((-normal[1], normal[0])) * offset
            target = mid + normal * stand_m + tangent
            dist_err = float(math.hypot(*target))
            yaw_err = abs(math.atan2(mid[1], mid[0]))
            self.node.get_logger().info(
                f"[DOCK] {view.vid} 시도 {attempt}: 위치 오차 {dist_err:.3f} m, 방향 {math.degrees(yaw_err):.1f}°"
            )
            done = {
                "ok": True,
                "shift_m": shift,
                "error_m": round(dist_err, 3),
                "mid_dist_m": round(float(math.hypot(*mid)), 4),
            }
            if dist_err < 0.05 and yaw_err < math.radians(4):
                return done
            if attempt == 3:
                break
            mid_odom = dock.to_frame(odom, mid)
            target_odom = dock.to_frame(odom, target)
            if dist_err >= 0.05:
                if (self._go_to(dock.to_frame(odom, mid + normal * (stand_m + pre_dock_m) + tangent), goal_handle)
                        and self._turn_to(target_odom, goal_handle)):
                    self._go_to(target_odom, goal_handle)
            self._turn_to(mid_odom, goal_handle)
            if not self._allowed(goal_handle):
                return {"ok": False, "reason": "DOCK_INTERRUPTED", "shift_m": shift}
        # 라벨이 읽히는 범위면 촬영합니다
        if dist_err < 0.10 and yaw_err < math.radians(10):
            return done
        return {"ok": False, "reason": "DOCK_BLOCKED", "shift_m": shift}

    def _face_pallet_from_aisle(self, view: Viewpoint, goal_handle) -> Dict:
        """통로 중앙에서 정지한 채 팔레트 방향만 맞추고 촬영 거리를 실측합니다."""
        pose = self.map_pose()
        expected = dock.from_frame(pose, view.look_at)
        # 반대편 팔레트를 본 직후에는 센서 뒤쪽 경계에 드럼 쌍이 걸릴 수 있습니다.
        if not self._turn_to(dock.to_frame(self.odom_pose(), expected), goal_handle):
            return {"ok": False, "reason": "DOCK_INTERRUPTED"}
        pose = self.map_pose()
        found = self._locate(dock.from_frame(pose, view.look_at), goal_handle)
        if not self._allowed(goal_handle):
            return {"ok": False, "reason": "DOCK_INTERRUPTED"}
        if found is None:
            return {"ok": False, "reason": "PALLET_NOT_FOUND"}
        mid, normal = found
        distance = math.hypot(*mid)
        mid_map = dock.to_frame(pose, mid)
        shift = [round(actual - planned, 3) for actual, planned in zip(mid_map, view.look_at)]
        # 정밀 도킹을 위해 평행 이동하면 맞은편 팔레트나 벽에 차체가 닿을 수 있습니다.
        # 촬영 거리와 팔레트 정면 각도가 벗어나면 그 자리에서 점검 실패로 기록합니다.
        view_angle = math.atan2(abs(mid[0] * normal[1] - mid[1] * normal[0]), -float(mid @ normal))
        self.node.get_logger().info(
            f"[DOCK] {view.vid} 통로 중앙: 드럼 중심 거리 {distance:.3f} m, 팔레트 정면 각도 {math.degrees(view_angle):.1f}°"
        )
        if not AISLE_VIEW_RANGE_M[0] <= distance <= AISLE_VIEW_RANGE_M[1] or view_angle > AISLE_MAX_VIEW_ANGLE_RAD:
            return {"ok": False, "reason": "DOCK_OUTSIDE_VIEW", "shift_m": shift}
        if not self._turn_to(dock.to_frame(self.odom_pose(), mid), goal_handle):
            return {"ok": False, "reason": "DOCK_INTERRUPTED", "shift_m": shift}
        range_error = abs(distance - math.dist(view.stand_xy, view.look_at))
        return {"ok": True, "shift_m": shift, "error_m": round(range_error, 3), "mid_dist_m": round(distance, 4)}

    # --- 에어록 -------------------------------------------------------------
    # --- 에어록 통과 -----------------------------------------------------------
    def _axis_frame(self, center_map, yaw_map: float):
        """에어록 중심과 진행 방향을 odom 좌표의 (x, y, yaw) 로 옮깁니다."""
        pose, odom = self.map_pose(), self.odom_pose()
        if pose is None:
            return None
        x, y = dock.to_frame(odom, dock.from_frame(pose, center_map))
        return (x, y, dock.wrap(odom[2] + yaw_map - pose[2]))

    def cross_airlock(self, center_map, yaw_map: float, goal_handle, exit_u: Optional[float] = None) -> bool:
        """양옆 벽의 중앙을 따라 에어록을 직진합니다. 좁은 안쪽에서 제자리 회전을 하지 않기 위한 주행입니다.

        `exit_u` 가 없으면 닫혀 있는 출구 문 앞 1.30 m 까지 들어가고, 있으면 중심에서 그 거리까지 나갑니다.
        """
        kept = self._corridor
        goal_y = center_map[1] + (0.0 if exit_u is None else math.copysign(exit_u, yaw_map))
        self._target = PatrolWaypoint("AIRLOCK", center_map[0], goal_y, yaw_map,
                                      self.node.planner.classify_lane(center_map[0], goal_y))
        if exit_u is not None and kept is not None and abs(dock.wrap(kept[1] - yaw_map)) < 0.1:
            frame = kept[0]
        else:
            frame = self._axis_frame(center_map, yaw_map)
        if frame is None:
            return False
        # 문 밖의 넓은 곳에서만 방향을 먼저 맞춥니다.
        u, _ = dock.from_frame(frame, self.odom_pose()[:2])
        if u < -1.9:
            odom = self.odom_pose()
            if not self._turn_to((odom[0] + math.cos(frame[2]), odom[1] + math.sin(frame[2])), goal_handle):
                return False
        # 제한 시간은 시뮬레이션 시각으로 셉니다: 실시간 배율이 0.2 면 벽시계 90 s 는 시뮬레이션 18 s 라 문 앞에서 끊겼습니다.
        now_sim = getattr(self.node, "_now_sec", time.monotonic)
        end, seen, why, stale_since = now_sim() + 90.0, 0.0, "정지 · 취소", None
        entry_aligned = False
        while self._allowed(goal_handle):
            if now_sim() >= end:
                why = "시간 초과 (시뮬레이션 90 s)"
                break
            t_yield = now_sim()
            if self._yield_forklift(goal_handle) > 0.0:
                end += now_sim() - t_yield
            if not self._allowed(goal_handle):
                break
            with self._lock:
                scan = self._scan
            if scan is None or time.monotonic() - scan[0] > 1.0:
                # 시뮬레이션이 느려 스캔이 늦으면 멈춰 서서 기다립니다 (예전에는 바로 포기 -> 순찰 실패).
                # 오래 끊기면 포기하고, 그 전에 순찰 안전 감시(LiDAR 10 s)가 정지시킵니다.
                self._stop()
                stale_since = time.monotonic() if stale_since is None else stale_since
                if time.monotonic() - stale_since > AIRLOCK_SCAN_STALE_ABORT_S:
                    why = f"LiDAR 스캔 {AIRLOCK_SCAN_STALE_ABORT_S:.0f} s 끊김"
                    break
                time.sleep(0.05)
                continue
            stale_since = None
            odom = self.odom_pose()
            u, v = dock.from_frame(frame, odom[:2])
            psi = dock.wrap(odom[2] - frame[2])
            door_gap = None
            if scan[0] > seen:
                seen = scan[0]
                points = np.array([dock.to_frame((u, v, psi), p) for p in scan[1]]).reshape(-1, 2)
                entry = (dock.airlock_entry_frame(points)
                         if exit_u is None and not entry_aligned and u < -1.8 else None)
                walls = dock.corridor_walls(points)
                if entry is not None:
                    cx, cy = dock.to_frame(frame, entry[:2])
                    frame = (cx, cy, dock.wrap(frame[2] + entry[2]))
                    entry_aligned = True
                    self.node.get_logger().info(f"[AIRLOCK] 셔터·내벽 기준 진입 정렬: 횡보정 {entry[1]:+.2f} m")
                elif walls is not None:
                    cx, cy = dock.to_frame(frame, (0.0, 0.5 * walls[1]))
                    frame = (cx, cy, dock.wrap(frame[2] + 0.5 * walls[0]))
                elif not entry_aligned and u < -1.35:
                    gap_v = dock.corridor_gap_center(points)
                    if gap_v is not None:
                        step_v = max(-0.25, min(0.25, 0.5 * gap_v))
                        cx, cy = dock.to_frame(frame, (0.0, step_v))
                        frame = (cx, cy, frame[2])
                if exit_u is None and entry is None:
                    face = points[(np.abs(points[:, 1]) < 0.6) & (points[:, 0] > 0.8) & (points[:, 0] < 2.2), 0]
                    if len(face) >= 20:
                        door_u = float(np.median(face))
                        door_gap = door_u - u
                        # 출구 문은 중심에서 1.5 m: 진행 방향 위치를 문 면에 맞춰 보정합니다.
                        cx, cy = dock.to_frame(frame, (door_u - 1.5, 0.0))
                        frame = (cx, cy, frame[2])
                self._corridor = (frame, yaw_map)
                u, v = dock.from_frame(frame, odom[:2])
                psi = dock.wrap(odom[2] - frame[2])
            if exit_u is None:
                if (door_gap is not None and door_gap <= 1.33) or u >= 0.30:
                    self._stop()
                    return True
                remaining = 0.20 - u
            else:
                remaining = exit_u - u
                if remaining <= 0.02:
                    self._stop()
                    return True
            if self._obstacle(1.0):
                why = "앞 장애물"
                break
            if u < -1.80 and abs(v) > 0.12:
                # 문틀(u=-1.5) 밖에서 중심선(v=0)으로 먼저 붙습니다 (AMCL 횡방향 오차 보정).
                desired_psi = max(-0.75, min(0.75, math.atan2(-v, 0.45)))
                steer = dock.wrap(desired_psi - psi)
                speed = 0.08 if abs(steer) > 0.35 else (0.12 if abs(v) > 0.20 else 0.18)
            else:
                steer = dock.wrap(max(-0.5, min(0.5, math.atan2(-v, 0.6))) - psi)
                speed = max(0.07, min(0.25 if abs(steer) < 0.3 else 0.10, 0.6 * remaining + 0.05))
            self._cmd(speed, max(-0.4, min(0.4, 1.5 * steer)))
            time.sleep(0.05)
        self._stop()
        self.node.get_logger().warn(f"[AIRLOCK] 통과 주행 중단 ({why}): u={u:.2f} m, 방향 {yaw_map:+.2f} rad")
        return False

    # --- 촬영과 판독 ----------------------------------------------------------
    def _photo(self, view: Viewpoint, attempt: int, tier: int = 1) -> Optional[str]:
        self._photo_id = f"{view.vid}-t{tier}-{time.monotonic_ns()}-{attempt}"
        self._photo_path = ""
        self._photo_dose = None
        self._photo_upper_dose = None
        self._photo_xy = None
        self._photo_ready.clear()
        pan_deg = 0.0
        if self._uses_pan_tilt(view):
            pose = self.map_pose()
            if pose is not None:
                target_yaw = math.atan2(view.look_at[1] - pose[1], view.look_at[0] - pose[0])
                pan_deg = math.degrees(math.atan2(math.sin(target_yaw - pose[2]), math.cos(target_yaw - pose[2])))
            else:
                pan_deg = -90.0 if view.look_at[1] < view.stand_xy[1] else 90.0
        self.node._request_on_demand_snapshot(
            "PALLET_INSPECTION",
            view.zone,
            request_id=self._photo_id,
            tier=tier,
            camera_pan_deg=round(pan_deg, 2),
        )
        if not self._photo_ready.wait(timeout=25.0):
            return None
        return self._photo_path or None

    def _read(self, path: str, view: Viewpoint, *, tier: Optional[int] = None) -> tuple[List[Dict], Dict[str, Dict]]:
        import cv2

        bgr = cv2.imread(path)
        if bgr is None:
            return [], {}
        keys = ("status", "serial", "kind", "label_px", "reason")
        all_expected = {d.serial for d in view.drums}
        tier_expected = {d.serial for d in view.drums if tier is None or d.tier == int(tier)} or all_expected

        def _tier_done(items) -> bool:
            passed = {str(r.get("serial")) for r in items if r.get("status") == "PASS" and r.get("serial") in all_expected}
            return bool(tier_expected) and tier_expected <= passed

        raw_list = list(self.reader.read_labels(bgr, self.templates, self.db))
        results = merge_single_photo_reads(raw_list, all_expected)
        serial_reads = {}
        if not _tier_done(results):
            # 한 장에서만 읽힌 숫자는 보류하고, 독립된 두 번째 촬영에서도 같을 때 사용합니다.
            for result in raw_list:
                if result["status"] != "RETAKE" or result["serial"] is not None:
                    continue
                serial, confidence = self.reader.read_digits(result["_img"], self.templates)
                if serial is None or confidence < self.reader.DIGIT_MIN_MARGIN:
                    continue
                status, serial, reason = self.reader.decide(
                    result["kind"], None, serial, self.db, result["label_px"]
                )
                serial_reads[serial] = {
                    **{k: result[k] for k in keys},
                    "status": status,
                    "serial": serial,
                    "reason": f"{reason} (두 촬영의 숫자 판독 일치)",
                }
            # 뒤쪽 통로의 그림자(0.6) 또는 천장 조명 하이라이트 반사(1.8, 2.2)로 흐려지면 톤을 보정해 재판독합니다.
            for gamma in (0.6, 1.8, 2.2):
                curve = np.rint(255.0 * (np.arange(256) / 255.0) ** gamma).astype(np.uint8)
                raw_list += list(self.reader.read_labels(cv2.LUT(bgr, curve), self.templates, self.db))
                results = merge_single_photo_reads(raw_list, all_expected)
                if _tier_done(results):
                    break
        cleaned = []
        for r in results:
            entry = {k: r[k] for k in keys}
            if r.get("digits"):
                entry["digits"] = r["digits"]
            cleaned.append(entry)
        return cleaned, serial_reads

    def _single_row(self) -> bool:
        """청정 팔레트가 구역마다 한 줄이면 True (앞뒤 통로가 넓어 어디서든 돌 수 있음)."""
        for zone in ("A", "B"):
            ys = [float(s[1]) for s in self.facility_zones["storage_zones"][zone]["slots_xy"]]
            if max(ys) - min(ys) >= 0.5:
                return False
        return True

    @staticmethod
    def _unread(state: Dict) -> bool:
        if state.get("_remote"):
            return not bool(state.get("_remote_complete", False))
        return not state["photos"] or bool(evaluate(state["view"], state["results"])["missing"])

    @staticmethod
    def _unread_tiers(state: Dict) -> List[int]:
        view = state["view"]
        if not state["photos"]:
            return list(view.tiers)
        report = evaluate(view, state["results"])
        missing = set(report["missing"])
        return [t for t in view.tiers if any(d.tier == t and d.serial in missing for d in view.drums)]

    def _try_view(self, state: Dict, offsets, goal_handle) -> None:
        """위치를 바꿔 가며 다 읽힐 때까지 단별(1단·2단) 틸트 촬영합니다. 판독은 `state` 에 쌓입니다."""
        view = state["view"]
        rpc = getattr(self, "inspector_rpc", None)
        if callable(rpc):
            state["_remote"] = True
            session_id = state.setdefault("_session_id", f"{view.vid}-{time.monotonic_ns()}")
            for offset in offsets:
                if not self._allowed(goal_handle):
                    return
                docked = self.dock_to(view, goal_handle, offset)
                state["docking"] = docked
                if not docked["ok"]:
                    state["fail"] = docked["reason"]
                    if docked["reason"] == "MISSING_PALLET":
                        return
                    continue
                pose_now = self.map_pose() if hasattr(self, "_lock") else None
                resp = rpc({
                    "kind": "VIEWPOINT_STEP",
                    "session_id": session_id,
                    "viewpoint": view.vid,
                    "zone_id": view.zone,
                    "offset_m": float(offset),
                    "max_shots_per_tier": 2 if offset == 0.0 else 1,
                    "robot_pose_map": list(pose_now) if pose_now is not None else None,
                    "docking": docked,
                })
                if resp and resp.get("complete"):
                    state["_remote_complete"] = True
                    return
                self.node.get_logger().info(f"[RETAKE] {view.vid}: 위치 {offset:+.2f} m 에서 다 읽지 못함")
            return

        for offset in offsets:
            if not self._allowed(goal_handle):
                return
            docked = self.dock_to(view, goal_handle, offset)
            state["docking"] = docked
            if not docked["ok"]:
                state["fail"] = docked["reason"]
                if docked["reason"] == "MISSING_PALLET":
                    return
                continue
            # 정면에서는 단별 두 장까지(숫자 판독은 두 장이 일치해야 인정), 옮긴 위치에서는 단별 한 장
            for tier in self._unread_tiers(state):
                for _ in range(2 if offset == 0.0 else 1):
                    if not self._allowed(goal_handle):
                        return
                    path = self._photo(view, len(state["photos"]), tier=tier)
                    if path is None or path in state["photos"]:
                        break
                    state["photos"].append(path)
                    state["offsets"].append(offset)
                    if state["dose"] is None and self._photo_dose is not None:
                        state["dose"] = (
                            self._photo_dose,
                            self._photo_upper_dose,
                            self._photo_xy,
                            docked.get("mid_dist_m"),
                        )
                    if self._photo_dose is not None and self._photo_xy is not None:
                        samples = state.setdefault("dose_samples", [])
                        if not samples or math.dist(samples[-1][0], self._photo_xy) > 0.08:
                            samples.append((self._photo_xy, self._photo_dose, self._photo_upper_dose))
                    photo_idx = len(state["photos"]) - 1
                    try:
                        reads, serial_reads = self._read(path, view, tier=tier)
                    except TypeError:
                        reads, serial_reads = self._read(path, view)
                    state["results"] += [{**r, "photo": photo_idx} for r in reads]
                    for serial, read in serial_reads.items():
                        previous = state["digits"].get(serial)
                        if previous is not None and previous["kind"] == read["kind"]:
                            state["results"].append({**read, "photo": photo_idx})
                    state["digits"].update(serial_reads)
                    if not self._unread(state):
                        return
                    if tier not in self._unread_tiers(state):
                        break
            self.node.get_logger().info(f"[RETAKE] {view.vid}: 위치 {offset:+.2f} m 에서 다 읽지 못함")

    def _sample_live_dose(self, view: Viewpoint, offset: float) -> Optional[tuple]:
        """정차 직후 최신 상·하 2채널 선량과 좌표를 읽습니다."""
        t_start = float(getattr(self.node, "_last_raw_dose_t", 0.0))
        if t_start > 0.0:
            deadline = time.monotonic() + 0.6
            while time.monotonic() < deadline and float(getattr(self.node, "_last_raw_dose_t", 0.0)) <= t_start:
                time.sleep(0.05)
        low_d = float(self.node.safety.latest_dose_msvh)
        high_d = getattr(self.node, "latest_upper_dose_msvh", None)
        xy = getattr(self.node, "latest_dose_xy", None)
        if xy is None:
            pose = self.map_pose() if hasattr(self, "_lock") else None
            if pose is not None:
                xy = (pose[0], pose[1])
            else:
                sign = -1.0 if view.stand_xy[1] < view.look_at[1] else 1.0
                xy = (view.stand_xy[0] + (-sign) * offset, view.stand_xy[1])
        return (xy, low_d, float(high_d) if high_d is not None else None)

    def _localize_dose_anomaly(self, state: Dict, dose_check: Dict, goal_handle) -> None:
        """선량 이상 시 좌·우 2점 추가 측정 + 상·하 2채널 역산으로 단일 이상 드럼을 특정합니다."""
        view = state["view"]
        samples = list(state.get("dose_samples") or [])
        xs = [float(s[0][0]) for s in samples]
        ys = [float(s[0][1]) for s in samples]
        has_wide_span = len(samples) >= 2 and math.hypot(max(xs) - min(xs), max(ys) - min(ys)) >= 0.45
        if not has_wide_span and hasattr(self, "dock_to"):
            for offset in DOSE_LOCALIZE_OFFSETS_M:
                if not self._allowed(goal_handle):
                    break
                docked = self.dock_to(view, goal_handle, offset)
                if not docked.get("ok"):
                    continue
                sample = self._sample_live_dose(view, offset)
                if sample is not None:
                    samples.append(sample)
        state["dose_samples"] = samples
        loc = localize_hot_drum(view, samples, self.facility_zones, self.drum_specs,
                               neighbor_doses_msvh=state.get("neighbor_doses"))
        if loc is not None:
            dose_check["localized_drum"] = loc
            dose_check["summary"] = (
                f"{dose_check['summary']} | 특정 드럼: {loc['serial']} "
                f"({loc['tier']}단, 추정 표면 {loc['estimated_surface_dose_msvh']:.2f} mSv/h, "
                f"신뢰도 {loc['confidence']:.2f})"
            )

    def _finish(self, state: Dict, goal_handle=None) -> int:
        """한 면의 판정을 기록하고 필요하면 경보를 냅니다. 경보면 1."""
        view, zone = state["view"], state["view"].zone
        rpc = getattr(self, "inspector_rpc", None)
        if callable(rpc):
            session_id = state.setdefault("_session_id", f"{view.vid}-{time.monotonic_ns()}")
            resp = rpc({
                "kind": "FINALIZE_VIEWPOINT",
                "session_id": session_id,
                "viewpoint": view.vid,
                "zone_id": zone,
                "revisited": bool(state["revisited"]),
                "fail": str(state.get("fail") or ""),
                "docking": state["docking"],
                "allow_dose_localize": True,
            })
            if resp and resp.get("need_dose_localize"):
                for offset in (resp.get("offsets_m") or DOSE_LOCALIZE_OFFSETS_M):
                    if not self._allowed(goal_handle):
                        break
                    docked = self.dock_to(view, goal_handle, float(offset))
                    if not docked.get("ok"):
                        continue
                    pose_now = self.map_pose() if hasattr(self, "_lock") else None
                    rpc({
                        "kind": "DOSE_SAMPLE",
                        "session_id": session_id,
                        "viewpoint": view.vid,
                        "offset_m": float(offset),
                        "robot_pose_map": list(pose_now) if pose_now is not None else None,
                    })
                resp = rpc({
                    "kind": "FINALIZE_VIEWPOINT",
                    "session_id": session_id,
                    "viewpoint": view.vid,
                    "zone_id": zone,
                    "revisited": bool(state["revisited"]),
                    "fail": str(state.get("fail") or ""),
                    "docking": state["docking"],
                    "allow_dose_localize": False,
                })
            rep = (resp or {}).get("report") or {}
            summary = str(rep.get("summary") or f"[INSPECT] {view.vid}: inspector timeout")
            self.node.get_logger().info(summary)
            self.node._audit("PALLET_INSPECTION", zone, summary)
            alarm_cnt = int((resp or {}).get("alarm", 1))
            if alarm_cnt > 0:
                verdict = str(rep.get("verdict") or "LABEL_CHECK")
                alert_type = "LABEL_CHECK" if verdict in ("LABEL_MISMATCH", "NO_PHOTO") else verdict
                sev = str(rep.get("severity") or "MEDIUM")
                snaps = rep.get("snapshot_paths") or []
                self.node._publish_patrol_alert(alert_type, zone, sev, summary, str(snaps[-1]) if snaps else "")
            return alarm_cnt

        report = evaluate(view, state["results"])
        if not state["photos"]:
            report["status"] = "ALARM"
            report["problems"].append(state["fail"] or "NO_PHOTO")
        else:
            if report["status"] == "RECHECK_NEEDED":
                report["status"] = "ALARM"
            dose, upper_dose, xy, mid_dist = state["dose"] or (
                float(self.node.safety.latest_dose_msvh),
                getattr(self.node, "latest_upper_dose_msvh", None),
                getattr(self.node, "latest_dose_xy", None),
                state["docking"].get("mid_dist_m"),
            )
            # 이웃 드럼을 공칭으로 가정하면 이상 이웃이 있을 때 먼 곳일수록 오차가 커집니다. 다른 정차 위치 추정값을 이웃 값으로 씁니다.
            if getattr(self, "dose_reconciler", None) is None:
                self.dose_reconciler = DoseReconciler()
            self.dose_reconciler.add(view, dose, upper_dose_msvh=upper_dose, sensor_xy=xy, mid_dist_m=mid_dist)
            self.dose_reconciler.resolve(self.facility_zones, self.drum_specs)
            state["neighbor_doses"] = self.dose_reconciler.neighbor_doses()
            dose_check = estimate_viewpoint_dose(
                view,
                dose,
                self.facility_zones,
                self.drum_specs,
                sensor_xy=xy,
                mid_dist_m=mid_dist,
                upper_dose_msvh=upper_dose,
                baseline_dose_msvh=getattr(view, "baseline_dose_msvh", None),
                neighbor_doses_msvh=state["neighbor_doses"],
            )
            if not dose_check["ok"]:
                self._localize_dose_anomaly(state, dose_check, goal_handle)
            apply_dose_check(report, dose_check)
        # docking.shift_m 은 지도상 로봇 위치 기준이라 AMCL 오차(시험에서 최대 0.6 m)가 섞입니다.
        # 기록만 하고 팔레트 이탈 경보에는 쓰지 않습니다.
        report.update(docking=state["docking"], photos=state["photos"], offsets_m=state["offsets"],
                      revisited=state["revisited"])
        self.out_dir.mkdir(parents=True, exist_ok=True)
        with (self.out_dir / "inspections.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps({**report, "results": state["results"]}, ensure_ascii=False) + "\n")
        mark = "정상" if report["status"] == "OK" else "경보"
        dose_info = report.get("dose")
        tier_doses = (dose_info or {}).get("tier_surface_doses_msvh")
        tier_str = (
            f" tiers={{{','.join(f'T{t}:{v:.2f}' for t, v in sorted(tier_doses.items()))}}}"
            if tier_doses
            else ""
        )
        loc_info = (dose_info or {}).get("localized_drum")
        loc_str = (
            f" hot={loc_info['serial']}(T{loc_info['tier']},{loc_info['estimated_surface_dose_msvh']:.2f}mSv/h)"
            if loc_info
            else ""
        )
        dose_str = (
            f" surf_dose={dose_info['estimated_surface_dose_msvh']:.2f}/{dose_info['zone_limit_msvh']:.2f}mSv/h"
            f"(ambient={dose_info['ambient_dose_msvh']:.3f}){tier_str}{loc_str}"
            if dose_info is not None
            else ""
        )
        text = (
            f"[INSPECT] {view.vid}: {mark} {report['confirmed']}/{report['expected']}{dose_str} "
            f"photos={len(state['photos'])} revisit={state['revisited']} problems={report['problems']}"
        )
        self.node.get_logger().info(text)
        self.node._audit("PALLET_INSPECTION", zone, text)

        label_problems = [
            p for p in report["problems"]
            if not (dose_info and dose_info["alert_type"] and p.startswith(dose_info["alert_type"]))
        ]
        if report["status"] == "OK":
            verdict = "OK"
            rec_action = "NONE"
        elif dose_info is not None and not dose_info["ok"]:
            verdict = str(dose_info["alert_type"])
            rec_action = str(dose_info.get("recommended_action") or "INSPECT_DOSE_ANOMALY")
        elif state.get("fail") == "MISSING_PALLET":
            verdict = "MISSING_PALLET"
            rec_action = "VERIFY_SLOT_INVENTORY"
        elif not state["photos"]:
            verdict = str(state.get("fail") or "NO_PHOTO")
            rec_action = "RECHECK_VIEWPOINT"
        elif any(p.startswith(("WRONG_PLACE", "MISMATCH", "UNREGISTERED", "CODE_CONFLICT")) for p in label_problems):
            verdict = "LABEL_MISMATCH"
            rec_action = "VERIFY_DRUM_LABEL"
        else:
            verdict = "LABEL_CHECK"
            rec_action = "RECHECK_VIEWPOINT"

        snap_path = str(state["photos"][-1]) if state["photos"] else ""
        expected_set = {d.serial for d in view.drums}
        missing_list = list(report["missing"])
        self._emit_inspection_report({
            "report_type": "PALLET_VIEWPOINT",
            "zone_id": zone,
            "slot_index": int(getattr(view, "slot_index", 0)),
            "viewpoint": view.vid,
            "side": view.side,
            "status": report["status"],
            "verdict": verdict,
            "recommended_action": rec_action,
            "expected": int(report["expected"]),
            "confirmed": int(report["confirmed"]),
            "confirmed_serials": sorted(expected_set - set(missing_list)),
            "missing_serials": missing_list,
            "problems": list(report["problems"]),
            "ambient_dose_msvh": dose_info.get("ambient_dose_msvh") if dose_info else None,
            "upper_dose_msvh": dose_info.get("upper_dose_msvh") if dose_info else None,
            "estimated_surface_dose_msvh": dose_info.get("estimated_surface_dose_msvh") if dose_info else None,
            "tier_surface_doses_msvh": tier_doses,
            "localized_drum": loc_info,
            "docking": dict(state["docking"] or {}),
            "snapshot_paths": list(state["photos"]),
            "offsets_m": list(state["offsets"]),
            "revisited": bool(state["revisited"]),
            "manifest_source": str(getattr(self, "manifest_source", "yaml")),
            "summary": text,
        })

        if report["status"] == "OK":
            return 0
        if dose_info is not None and not dose_info["ok"]:
            dose_atype = str(dose_info["alert_type"] or "GRADE_MISMATCH")
            if dose_atype in ("QUARANTINE_TRANSFER_REQUIRED", "DOSE_DRIFT"):
                dose_atype = "GRADE_MISMATCH"
            self.node._publish_patrol_alert(
                dose_atype, zone, dose_info["severity"], dose_info["summary"], snap_path)
            self.node._audit(dose_atype, zone, dose_info["summary"])
        if state.get("fail") == "MISSING_PALLET":
            self.node._publish_patrol_alert("MISSING_PALLET", zone, "HIGH", text, snap_path)
        elif label_problems or report["missing"]:
            self.node._publish_patrol_alert("LABEL_CHECK", zone, "MEDIUM", text, snap_path)
        return 1

    def _drive_to_view(
        self,
        zone: str,
        view: Viewpoint,
        goal_handle,
        aisle_y: Optional[float],
        *,
        x_offset: float = 0.0,
        aisle_yaw: Optional[float] = None,
    ) -> bool:
        sx, sy = view.stand_xy[0] + x_offset, view.stand_xy[1]
        if aisle_yaw is not None:
            yaw = float(aisle_yaw)
        else:
            yaw = math.atan2(view.look_at[1] - sy, view.look_at[0] - sx)
        if aisle_y is not None:
            sy = aisle_y
        elif aisle_yaw is None and view.side not in MID_SIDES:
            sx -= NAV_BACKOFF_M * math.cos(yaw)
            sy -= NAV_BACKOFF_M * math.sin(yaw)
        goal = PatrolWaypoint(zone, sx, sy, yaw, "CLEAN", is_transition=True, patrol_only=True)
        return self.node._drive_to_waypoint(goal, goal_handle)

    def _inspect_viewpoint_list(
        self,
        zone: str,
        ordered_views: List[Viewpoint],
        goal_handle,
        *,
        aisle_y: Optional[float] = None,
        aisle_yaw: Optional[float] = None,
    ) -> int:
        """한쪽 면을 차례로 점검하고, 덜 읽힌 팔레트는 다음 팔레트들을 본 뒤 다시 방문합니다."""
        alarms, pending = 0, []
        for revisit, views in ((False, ordered_views), (True, pending)):
            for item in list(views):
                if not self._allowed(goal_handle):
                    return alarms
                state = item if revisit else {
                    "view": item, "results": [], "photos": [], "offsets": [], "digits": {},
                    "dose": None, "docking": {}, "fail": "", "revisited": False}
                view = state["view"]
                vzone = view.zone or zone
                if revisit:
                    state["revisited"] = True
                    self.node.get_logger().info(f"[REVISIT] {view.vid} 다시 방문")
                if self._drive_to_view(vzone, view, goal_handle, aisle_y, aisle_yaw=aisle_yaw):
                    self._try_view(state, REVISIT_OFFSETS_M if revisit else RETAKE_OFFSETS_M, goal_handle)
                elif self._allowed(goal_handle):
                    self.node.get_logger().warn(f"[INSPECT] {view.vid}: 접근 실패")
                    self.node._publish_patrol_alert("LANE_BLOCKED", vzone, "HIGH", f"{view.vid} 점검 위치에 갈 수 없음")
                    state["fail"] = "LANE_BLOCKED"
                if not self._allowed(goal_handle):
                    return alarms
                if self._unread(state) and not revisit and state.get("fail") != "MISSING_PALLET":
                    pending.append(state)
                else:
                    alarms += self._finish(state, goal_handle)
                alarms += self.scan_empty_slots()
        return alarms

    def scan_empty_slots(self) -> int:
        """이미 켜져 있는 2D LiDAR 점군으로 DB상 빈 구획에 미등록 팔레트가 놓였는지 확인합니다."""
        markers = getattr(self, "empty_markers", None)
        if not markers or not hasattr(self, "_lock"):
            return 0
        pose = self.map_pose()
        with self._lock:
            scan = self._scan
        if pose is None or scan is None:
            return 0
        hits = detect_unregistered_slots(scan[1], pose, markers)
        alarms = 0
        reported = getattr(self, "_reported_unregistered", set())
        for zone, mxy, cnt in hits:
            key = (zone, round(mxy[0], 2), round(mxy[1], 2))
            if key in reported:
                continue
            reported.add(key)
            alarms += 1
            msg = f"DB상 빈 구획 ({mxy[0]:.2f}, {mxy[1]:.2f})에서 미등록 적재물 감지 (LiDAR {cnt}pts)"
            self.node.get_logger().warn(f"[UNREGISTERED_PALLET] zone={zone} | {msg}")
            self.node._publish_patrol_alert("UNREGISTERED_PALLET", zone, "HIGH", msg)
            self.node._audit("UNREGISTERED_PALLET", zone, msg)
            self._emit_inspection_report({
                "report_type": "EMPTY_SLOT_SCAN",
                "zone_id": zone,
                "slot_xy": [round(float(mxy[0]), 3), round(float(mxy[1]), 3)],
                "lidar_points": int(cnt),
                "status": "ALARM",
                "verdict": "UNREGISTERED_PALLET",
                "recommended_action": "VERIFY_UNREGISTERED_LOAD",
                "manifest_source": str(getattr(self, "manifest_source", "yaml")),
                "summary": msg,
            })
        self._reported_unregistered = reported
        return alarms

    def _drive_transition_waypoints(self, waypoints, zone_id: str, goal_handle) -> tuple[bool, int]:
        """중간 전환 웨이포인트 주행 결과와 막힘(LANE_BLOCKED) 경보를 반환합니다."""
        for wp in waypoints:
            if not self._allowed(goal_handle):
                return False, 0
            if not self.node._drive_to_waypoint(wp, goal_handle):
                if self._allowed(goal_handle):
                    self.node._publish_patrol_alert(
                        "LANE_BLOCKED",
                        wp.zone_id,
                        "HIGH",
                        f"Unable to reach {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f})",
                    )
                    self.node._audit("LANE_BLOCKED", zone_id, f"blocked_wp={wp.zone_id}")
                    return False, 1
                return False, 0
        return True, 0

    def inspect_zones(
        self,
        zones: List[str],
        goal_handle,
        *,
        viewpoint_filter: Optional[Set[str]] = None,
    ) -> int:
        """한 줄 배치에서는 여러 청정 구역(A·B)의 전면을 모두 점검한 뒤 뒤통로로 한 번만 진입해 후면을 일괄 점검합니다."""
        if not zones:
            return 0
        self.refresh_manifest()
        alarms = self.scan_empty_slots()
        if not self._single_row():
            for z in zones:
                if not self._allowed(goal_handle):
                    break
                alarms += self.inspect_zone(z, goal_handle, viewpoint_filter=viewpoint_filter)
            return alarms

        zone_set = set(zones)
        tag = "".join(zones)
        views = [
            v for v in self.viewpoints
            if v.zone in zone_set and (viewpoint_filter is None or v.vid in viewpoint_filter)
        ]
        if not views:
            self._stop()
            return alarms
        slots = [
            s
            for z in zones
            for s in self.facility_zones.get("storage_zones", {}).get(z, {}).get("slots_xy", [])
        ]
        xs = [float(s[0]) for s in slots] if slots else [v.stand_xy[0] for v in views]
        ys = [float(s[1]) for s in slots] if slots else [v.look_at[1] for v in views]
        clean_y = float(self.facility_zones["lanes"]["clean_lane"]["y_center_m"])
        facility = self.facility_zones["facility"]
        wall_t = float(facility["shielding_wall_thickness_m"])
        north_wall_y = float(facility["bounds_m"]["y_max"]) - wall_t
        east_wall_x = float(facility["bounds_m"]["x_max"]) - wall_t
        east_turn_x = min(east_wall_x - 0.90, max(xs) + 1.60)
        rear_y = (max(ys) + 0.65 + north_wall_y) / 2.0

        # 일방향 루프(180° 유턴 없음): 후면(서->동) → 동쪽 끝 회전 → 전면(동->서) → 에어록
        front_views = sorted((v for v in views if v.side == "FRONT"), key=lambda v: -v.stand_xy[0])
        rear_views = sorted((v for v in views if v.side == "REAR"), key=lambda v: v.stand_xy[0])

        front_ok = True
        if rear_views and self._allowed(goal_handle):
            alarms += self._inspect_viewpoint_list(zones[0], rear_views, goal_handle, aisle_y=rear_y, aisle_yaw=0.0)
            front_turn_y = float(front_views[0].stand_xy[1]) if front_views else clean_y
            front_ok, trans_alarms = self._drive_transition_waypoints(
                (
                    PatrolWaypoint(f"{tag}_EAST_REAR", east_turn_x, rear_y, -math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                    PatrolWaypoint(f"{tag}_EAST_FRONT", east_turn_x, front_turn_y, math.pi, "CLEAN", is_transition=True, patrol_only=True),
                ),
                zones[0],
                goal_handle,
            )
            alarms += trans_alarms

        if front_views and front_ok and self._allowed(goal_handle):
            alarms += self._inspect_viewpoint_list(zones[0], front_views, goal_handle, aisle_yaw=math.pi)

        self._stop()
        return alarms

    def inspect_zone(
        self,
        zone: str,
        goal_handle,
        *,
        viewpoint_filter: Optional[Set[str]] = None,
    ) -> int:
        """팔레트 사이 세로·가로 통로를 통과하며 구역 내 모든 팔레트 양면(바깥·안쪽)을 전수 점검합니다."""
        self.refresh_manifest()
        if self._single_row():
            return self.inspect_zones([zone], goal_handle, viewpoint_filter=viewpoint_filter)
        alarms = 0
        views = [
            v for v in self.viewpoints
            if v.zone == zone and (viewpoint_filter is None or v.vid in viewpoint_filter)
        ]
        if not views:
            self._stop()
            return 0
        slots = self.facility_zones.get("storage_zones", {}).get(zone, {}).get("slots_xy", [])
        xs = [float(s[0]) for s in slots] if slots else [v.stand_xy[0] for v in views]
        ys = [float(s[1]) for s in slots] if slots else [v.look_at[1] for v in views]
        aisle_x = (min(xs) + max(xs)) / 2.0
        exit_x = min(xs) - 1.18
        clean_y = float(self.facility_zones["lanes"]["clean_lane"]["y_center_m"])
        mid_y = (min(ys) + max(ys)) / 2.0

        front_views = sorted((v for v in views if v.side == "FRONT"), key=lambda v: v.stand_xy[0])
        # 가운데 통로에서는 같은 방향(남향 MID_N 서->동)을 먼저 본 뒤 한 번만 돌아 북향(MID_S 동->서)을 점검해 180° 회전을 최소화합니다
        mid_views = (
            sorted((v for v in views if v.side == "MID_N"), key=lambda v: v.stand_xy[0])
            + sorted((v for v in views if v.side == "MID_S"), key=lambda v: -v.stand_xy[0])
        )
        rear_views = sorted((v for v in views if v.side == "REAR"), key=lambda v: -v.stand_xy[0])
        stationary_aisles = zone == "A" and not self._single_row()
        mid_entry_y = mid_y
        rear_entry_x = aisle_x
        rear_y = rear_views[0].stand_xy[1] if rear_views else max(ys) + 1.47
        if stationary_aisles:
            facility = self.facility_zones["facility"]
            north_wall_y = float(facility["bounds_m"]["y_max"]) - float(facility["shielding_wall_thickness_m"])
            # 시설 충돌체와 Nav2 지도의 청정 팔레트 절반 폭은 0.65 m입니다.
            rear_y = (max(ys) + 0.65 + north_wall_y) / 2.0
            # 북향 진입에서 Nav2가 목표 허용 오차만큼 일찍 서도 첫 횡이동을 중앙에서 시작합니다.
            mid_entry_y += 0.10
            rear_entry_x = exit_x

        if self._single_row():
            # 뒤쪽 통로는 서쪽 끝 넓은 곳에서 A·B 를 지나 이어집니다.
            rear_entry_x = exit_x = min(
                float(x) for z in ("A", "B") for x, _ in self.facility_zones["storage_zones"][z]["slots_xy"]) - 1.50
            mid_y = clean_y
        alarms += self._inspect_viewpoint_list(zone, front_views, goal_handle)

        if mid_views and self._allowed(goal_handle):
            for wp in (
                PatrolWaypoint(f"{zone}_AISLE_TO_MID_S", aisle_x, clean_y, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_AISLE_AT_MID", aisle_x, mid_entry_y, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
            ):
                if not self._allowed(goal_handle):
                    break
                self.node._drive_to_waypoint(wp, goal_handle)
            alarms += self._inspect_viewpoint_list(
                zone,
                [v for v in mid_views if v.side == "MID_N"],
                goal_handle,
                aisle_y=mid_y if stationary_aisles else None,
                aisle_yaw=0.0,
            )
            alarms += self._inspect_viewpoint_list(
                zone,
                [v for v in mid_views if v.side == "MID_S"],
                goal_handle,
                aisle_y=mid_y if stationary_aisles else None,
                aisle_yaw=math.pi,
            )

        if rear_views and self._allowed(goal_handle):
            for wp in (
                PatrolWaypoint(f"{zone}_AISLE_MID_CENTER", rear_entry_x, mid_y, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_AISLE_AT_REAR", rear_entry_x, rear_y, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
            ):
                if not self._allowed(goal_handle):
                    break
                self.node._drive_to_waypoint(wp, goal_handle)
            alarms += self._inspect_viewpoint_list(zone, rear_views, goal_handle, aisle_y=rear_y if stationary_aisles else None, aisle_yaw=math.pi)
            for wp in (
                PatrolWaypoint(f"{zone}_REAR_EXIT_TOP", exit_x, rear_y, -math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_REAR_EXIT_LANE", exit_x, clean_y, math.pi, "CLEAN", is_transition=True, patrol_only=True),
            ):
                if not self._allowed(goal_handle):
                    break
                self.node._drive_to_waypoint(wp, goal_handle)

        self._stop()
        return alarms

    def inspect_quarantine_zone(self, zone: str, goal_handle) -> int:
        """격리 구역 320L 오버팩 팔레트 사이 통로를 통과하며 차폐 선량을 점검합니다."""
        self.refresh_manifest()
        alarms = self.scan_empty_slots()
        manifest = getattr(self, "manifest", None)
        if manifest is not None:
            slots = [r.xy for r in manifest.occupied_slots((zone,))]
        else:
            slots = self.facility_zones.get("storage_zones", {}).get(zone, {}).get("slots_xy", [])
        if not slots:
            return alarms
        xs = [float(s[0]) for s in slots]
        ys = [float(s[1]) for s in slots]
        aisle_x = (xs[0] + 1.15) if len(slots) == 1 else (min(xs) + max(xs)) / 2.0
        exit_x = min(xs) - 1.15
        slot_y = sum(ys) / len(ys)
        south_y = max(float(self.facility_zones["lanes"]["quarantine_lane"]["y_center_m"]), slot_y - 1.70)
        divider_south_y = float(self.facility_zones["facility"]["storage_divider_y_m"]) - 0.25
        rear_y = (slot_y + 0.65 + divider_south_y) / 2.0

        entry_ok, trans_alarms = self._drive_transition_waypoints(
            (
                PatrolWaypoint(f"{zone}_AISLE_SOUTH", aisle_x, south_y, math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_INTER_OVERPACK", aisle_x, slot_y, math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True),
            ),
            zone,
            goal_handle,
        )
        alarms += trans_alarms
        if not entry_ok:
            self._stop()
            return alarms

        rpc = getattr(self, "inspector_rpc", None)
        if callable(rpc):
            resp = rpc({
                "kind": "QUARANTINE_CHECK",
                "zone_id": zone,
                "sensor_xy": list(self.node.patrol_xy),
            })
            rep = (resp or {}).get("report") or {}
            summary = str(rep.get("summary") or f"{zone}: inspector quarantine check")
            self.node.get_logger().info(f"[INSPECT] {summary}")
            self.node._audit("QUARANTINE_DOSE_CHECK", zone, summary)
            if int((resp or {}).get("alarm", 0)) > 0:
                alarms += 1
                verdict = str(rep.get("verdict") or "QUARANTINE_OVERPACK_HIGH_DOSE")
                self.node._publish_patrol_alert(verdict, zone, str(rep.get("severity") or "HIGH"), summary)
                self.node._audit(verdict, zone, summary)
        else:
            q_dose = estimate_quarantine_zone_dose(
                zone,
                self.node.safety.latest_dose_msvh,
                self.facility_zones,
                self.drum_specs,
                sensor_xy=self.node.patrol_xy,
            )
            self.node.get_logger().info(f"[INSPECT] {q_dose['summary']}")
            self.node._audit("QUARANTINE_DOSE_CHECK", zone, q_dose["summary"])
            self._emit_inspection_report({
                "report_type": "QUARANTINE_ZONE",
                "zone_id": zone,
                "status": "OK" if q_dose["ok"] else "ALARM",
                "verdict": "OK" if q_dose["ok"] else str(q_dose["alert_type"]),
                "recommended_action": "NONE" if q_dose["ok"] else str(q_dose.get("recommended_action") or "CHECK_OVERPACK_SHIELDING"),
                "ambient_dose_msvh": q_dose.get("ambient_dose_msvh"),
                "estimated_surface_dose_msvh": q_dose.get("estimated_surface_dose_msvh"),
                "manifest_source": str(getattr(self, "manifest_source", "yaml")),
                "summary": q_dose["summary"],
            })
            if not q_dose["ok"]:
                alarms += 1
                self.node._publish_patrol_alert(q_dose["alert_type"], zone, q_dose["severity"], q_dose["summary"])
                self.node._audit(q_dose["alert_type"], zone, q_dose["summary"])

        _, exit_alarms = self._drive_transition_waypoints(
            (
                PatrolWaypoint(f"{zone}_AISLE_REAR", aisle_x, rear_y, math.pi, "QUARANTINE", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_EXIT_REAR", exit_x, rear_y, -math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True),
                PatrolWaypoint(f"{zone}_EXIT_SOUTH", exit_x, south_y, -math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True),
            ),
            zone,
            goal_handle,
        )
        alarms += exit_alarms

        self._stop()
        return alarms
