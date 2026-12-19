"""Nova Carter 순찰 물리·센서·카메라·에어록 런타임 (`isaacsim/nova_carter/patrol_runtime.py`).

원칙 ("ROS 2 노드가 판단하고, Isaac Sim 이 움직입니다"):
- 이 모듈은 **판단·경로 계획·바코드 판독을 하지 않습니다.**
- 받은 명령을 물리 스텝에 반영해 마스트 2축 Pan-Tilt 구동, 1프레임 캡처(`TriggeredFrame`),
  하단(0.55 m)·상단(1.58 m) 2채널 선량 프로브 측정, 순찰 에어록 문 구동, 비상정지 바퀴 제동만 수행합니다.
- 모듈 import 시점에 `SimulationApp`·`pxr`·`omni`·`rclpy`를 불러오지 않아 CPU 단위 테스트가 가능합니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

_ISAACSIM_DIR = Path(__file__).resolve().parents[1]
_SCENE_DIR = _ISAACSIM_DIR / "scene"
for _p in (_ISAACSIM_DIR, _SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from nova_carter.carter_usd_setup import (  # noqa: E402
    CarterDriveGate,
    configure_carter_ros2_namespace,
    configure_on_demand_snapshot_camera,
    create_ros2_clock_graph,
    pitch_deg_for_tier,
    prune_unused_carter_sensors,
    set_mast_camera_pan_deg,
    set_mast_camera_pitch_deg,
)
from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.radiation_overlay import (  # noqa: E402
    collect_facility_radiation_sources,
    evaluate_dose_msvh_at_xy,
    extract_shielding_walls,
)

LOWER_PROBE_Z_M: float = 0.55
UPPER_PROBE_Z_M: float = 1.58


class PatrolRuntime:
    """Isaac Sim 내 Nova Carter 물리·센서·에어록 실행기 (타 통합 씬에 그대로 이식 가능)."""

    def __init__(
        self,
        cfg: Dict[str, Any],
        *,
        stage: Any = None,
        carter_prim_path: str = "/World/Robots/NovaCarter",
        carter_cam_path: Optional[str] = None,
        door_ctrl: Optional[AutoDoorController] = None,
        door_ops: Optional[Dict[str, Any]] = None,
        owns_doors: bool = False,
        snap_dir: Optional[Path] = None,
        rad_sources: Optional[Tuple[Any, Any]] = None,
        shielding_walls: Optional[Any] = None,
        pose_provider: Optional[Callable[[], Optional[Tuple[float, float]]]] = None,
        capture_backend: Optional[Any] = None,
    ) -> None:
        self.cfg = cfg
        self.stage = stage
        self.carter_prim_path = str(carter_prim_path)
        self.carter_cam_path = carter_cam_path
        self.door_ctrl = door_ctrl if door_ctrl is not None else AutoDoorController(cfg)
        self.door_ops = door_ops or {}
        self.owns_doors = bool(owns_doors)
        default_root = _ISAACSIM_DIR.parent
        self.snap_dir = Path(snap_dir) if snap_dir is not None else (default_root / "logs" / "snapshots")
        if rad_sources is not None:
            self.rad_centers, self.rad_strengths = rad_sources
        else:
            self.rad_centers, self.rad_strengths = collect_facility_radiation_sources(
                cfg, include_storage_background=True
            )
        self.shielding_walls = shielding_walls if shielding_walls is not None else extract_shielding_walls(cfg)
        self._pose_provider = pose_provider
        self._capture = capture_backend
        self._physx: Any = None

        self.estop_active: bool = False
        self.watchdog_hold: bool = False
        # 정지 중 Nav2 cmd_vel 이 바퀴에 닿지 않게 주행 그래프 입력을 끊는 차단기 (스테이지 없으면 None)
        self.drive_gate: Optional[CarterDriveGate] = (
            CarterDriveGate(stage, self.carter_prim_path) if stage is not None else None
        )
        # 정지 요청 중 주행 그래프 차단이 확인됐는지: "ENGAGED" | "UNVERIFIED" | "RELEASED" | "NO_STAGE"
        self.drive_gate_state: str = "RELEASED" if stage is not None else "NO_STAGE"
        self._drive_gate_warned: bool = False
        self.last_pan_deg: float = 0.0
        self.last_pitch_deg: float = pitch_deg_for_tier(1)

        self._active_capture_req: Optional[Dict[str, Any]] = None
        self._capture_frames: int = 0
        self._pending_capture_reqs: List[Dict[str, Any]] = []
        self._completed_captures: List[Dict[str, Any]] = []
        self._gate_events: List[Dict[str, Any]] = []

    @classmethod
    def spawn_in_stage(
        cls,
        world: Any,
        stage: Any,
        cfg: Dict[str, Any],
        *,
        use_ros2: bool = True,
        ros_namespace: str = "/nova_carter",
        carter_prim_path: str = "/World/Robots/NovaCarter",
        attach_storage_labels: bool = True,
        door_ctrl: Optional[AutoDoorController] = None,
        door_ops: Optional[Dict[str, Any]] = None,
        owns_doors: bool = False,
        snap_dir: Optional[Path] = None,
        spawn_override_xyz: Optional[Sequence[float]] = None,
        spawn_override_yaw_deg: float = 0.0,
    ) -> "PatrolRuntime":
        """스테이지에 `Nova_Carter_ROS.usd`와 마스트 2축 Pan-Tilt 카메라·라벨을 올리고 런타임을 반환합니다."""
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.storage.native import get_assets_root_path
        from pxr import Gf, UsdGeom

        _ = world
        assets_root = get_assets_root_path()
        cam_path: Optional[str] = None
        if assets_root:
            carter_usd = f"{assets_root}/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
            add_reference_to_stage(carter_usd, carter_prim_path)
            carter_cfg = cfg["robots"]["patrol_carter"]
            if spawn_override_xyz is not None and len(spawn_override_xyz) >= 2:
                p_spawn = (
                    float(spawn_override_xyz[0]),
                    float(spawn_override_xyz[1]),
                    float(spawn_override_xyz[2]) if len(spawn_override_xyz) >= 3 else float(carter_cfg["spawn_xyz"][2]),
                )
                yaw_deg = float(spawn_override_yaw_deg)
                spawn_label = "CHECKPOINT"
            else:
                p_spawn = (*carter_cfg["home_safe_xy"], carter_cfg["spawn_xyz"][2])
                yaw_deg = 0.0
                spawn_label = "HOME_SAFE"
            c_prim = stage.GetPrimAtPath(carter_prim_path)
            if c_prim and c_prim.IsValid():
                xf = UsdGeom.Xformable(c_prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(float(p_spawn[0]), float(p_spawn[1]), float(p_spawn[2])))
                xf.AddRotateZOp().Set(yaw_deg)
            prune_unused_carter_sensors(stage, carter_prim_path, keep_front_left_camera=False)
            if use_ros2:
                configure_carter_ros2_namespace(stage, carter_prim_path, ros_namespace)
                create_ros2_clock_graph(stage)
            cam_path = configure_on_demand_snapshot_camera(stage, carter_prim_path)
            print(
                f"[PatrolRuntime] Spawned Nova Carter at {spawn_label} {p_spawn} (yaw={yaw_deg:.1f}deg) | "
                f"ns={ros_namespace if use_ros2 else 'none'} | mast_cam={cam_path}",
                flush=True,
            )
        else:
            print("[PatrolRuntime] WARNING: Omniverse assets_root unavailable; Nova Carter USD skipped", flush=True)

        root_dir = _ISAACSIM_DIR.parent
        resolved_snap_dir = Path(snap_dir) if snap_dir is not None else (root_dir / "logs" / "snapshots")
        if attach_storage_labels:
            from nova_carter.inspection_camera_usd import add_serial_labels

            add_serial_labels(stage, cfg, resolved_snap_dir / "pallet_inspection")

        return cls(
            cfg,
            stage=stage,
            carter_prim_path=carter_prim_path,
            carter_cam_path=cam_path,
            door_ctrl=door_ctrl,
            door_ops=door_ops,
            owns_doors=owns_doors,
            snap_dir=resolved_snap_dir,
        )

    # ------------------------------------------------------------------
    # Hardware / Pose / Sensor Queries
    # ------------------------------------------------------------------
    def query_xy(self) -> Optional[Tuple[float, float]]:
        if self._pose_provider is not None:
            return self._pose_provider()
        if self.stage is None:
            pc = self.cfg.get("robots", {}).get("patrol_carter", {})
            home = pc.get("home_safe_xy")
            return (float(home[0]), float(home[1])) if home else None

        # INTAKE_PHYSX_FABRIC=on 에서는 PhysX 가 USD 에 되쓰지 않으므로 PhysX 실시간 강체 자세를 먼저 읽습니다.
        if self._physx is None:
            try:
                import omni.physx

                self._physx = omni.physx.get_physx_interface()
            except Exception:
                self._physx = False
        if self._physx:
            for cand in (f"{self.carter_prim_path}/chassis_link", self.carter_prim_path):
                try:
                    pose = self._physx.get_rigidbody_transformation(cand)
                except Exception:
                    pose = None
                if isinstance(pose, dict) and pose.get("ret_val"):
                    pos = pose.get("position")
                    if pos is not None and len(pos) >= 2:
                        return (float(pos[0]), float(pos[1]))

        from pxr import UsdGeom

        cache = UsdGeom.XformCache()
        for cand in (f"{self.carter_prim_path}/chassis_link", self.carter_prim_path):
            prim = self.stage.GetPrimAtPath(cand)
            if prim and prim.IsValid():
                tr = cache.GetLocalToWorldTransform(prim).ExtractTranslation()
                return (float(tr[0]), float(tr[1]))
        return None

    def sample_dose(self, xy: Optional[Tuple[float, float]] = None) -> Optional[Dict[str, Any]]:
        pos = xy if xy is not None else self.query_xy()
        if pos is None:
            return None
        lower = evaluate_dose_msvh_at_xy(
            pos,
            self.rad_centers,
            self.rad_strengths,
            sensor_z_m=LOWER_PROBE_Z_M,
            shielding_walls=self.shielding_walls,
        )
        upper = evaluate_dose_msvh_at_xy(
            pos,
            self.rad_centers,
            self.rad_strengths,
            sensor_z_m=UPPER_PROBE_Z_M,
            shielding_walls=self.shielding_walls,
        )
        return {
            "dose_msvh": round(float(lower), 5),
            "upper_dose_msvh": round(float(upper), 5),
            "xy": [round(float(pos[0]), 3), round(float(pos[1]), 3)],
        }

    def build_layout_snapshot(self, zones_file: str = "facility_zones.yaml") -> Dict[str, Any]:
        fac = self.cfg.get("facility", {})
        sz = self.cfg.get("storage_zones", {})
        pc = self.cfg.get("robots", {}).get("patrol_carter", {})
        return {
            "zones_file": str(zones_file),
            "bounds_m": dict(fac.get("bounds_m", {})),
            "central_wall_x_m": fac.get("central_wall_x_m"),
            "storage_divider_y_m": fac.get("storage_divider_y_m"),
            "storage_zones": {
                z: {
                    "grade": zcfg.get("grade"),
                    "lane": zcfg.get("lane"),
                    "slots_xy": list(zcfg.get("slots_xy", [])),
                    "slot_tiers": list(zcfg.get("slot_tiers", [])),
                    "floor_slot_markers_xy": list(zcfg.get("floor_slot_markers_xy", [])),
                }
                for z, zcfg in sz.items()
            },
            "patrol_carter": {
                "home_safe_xy": list(pc.get("home_safe_xy", [])),
                "q_safe_xy": list(pc.get("q_safe_xy", [])),
                "airlock_inside_xy": list(pc.get("airlock_inside_xy", [])),
            },
        }

    # ------------------------------------------------------------------
    # Actuation Commands (applied on physics step)
    # ------------------------------------------------------------------
    def set_estop(self, active: bool) -> None:
        active_b = bool(active)
        if active_b != self.estop_active:
            self.estop_active = active_b
            self.door_ctrl.set_estop(active_b, source="patrol_sim")
        self._apply_drive_hold()

    def set_watchdog_hold(self, active: bool) -> None:
        self.watchdog_hold = bool(active)
        self._apply_drive_hold()

    def _apply_drive_hold(self) -> None:
        """비상정지 또는 워치독 정지면 주행 입력을 끊고 바퀴를 세웁니다. 둘 다 풀려야 다시 연결합니다."""
        if self.estop_active or self.watchdog_hold:
            if self.drive_gate is not None:
                if self.drive_gate.engage():
                    self.drive_gate_state = (
                        "ENGAGED_FALLBACK" if getattr(self.drive_gate, "fallback_engaged", False) else "ENGAGED"
                    )
                    self._drive_gate_warned = False
                else:
                    # 차단을 확인하지 못함: 바퀴 목표 0 은 계속 넣고, 상태로 알리고 한 번 경고합니다.
                    self.drive_gate_state = "UNVERIFIED"
                    if not self._drive_gate_warned:
                        self._drive_gate_warned = True
                        print(
                            f"[PatrolRuntime] WARNING: 주행 그래프 차단 확인 실패 ({self.drive_gate.last_error}) — "
                            "cmd_vel 이 계속 들어오면 정지가 유지되지 않을 수 있습니다",
                            flush=True,
                        )
            self._halt_wheels_in_stage()
        elif self.drive_gate is not None:
            self.drive_gate_state = "RELEASED" if self.drive_gate.release() else "UNVERIFIED"

    def _halt_wheels_in_stage(self) -> None:
        if self.stage is None:
            return
        from pxr import Usd, UsdPhysics

        root = self.stage.GetPrimAtPath(self.carter_prim_path)
        if not root or not root.IsValid():
            return
        for prim in Usd.PrimRange(root):
            name = prim.GetName()
            if name in ("joint_wheel_left", "joint_wheel_right", "left_wheel_joint", "right_wheel_joint"):
                for axis in ("angular", "rotX", "rotY", "rotZ"):
                    drv = UsdPhysics.DriveAPI.Get(prim, axis)
                    if drv and drv.GetTargetVelocityAttr().IsValid():
                        drv.GetTargetVelocityAttr().Set(0.0)

    def submit_gate_command(self, payload: Dict[str, Any] | str) -> Dict[str, Any]:
        import json

        raw = payload if isinstance(payload, str) else json.dumps(payload, ensure_ascii=False)
        res = self.door_ctrl.handle_json_command(raw)
        ev = {
            "approved": bool(res.approved),
            "gate_id": res.gate_id,
            "action": res.action,
            "reason": res.reason,
            "decon_dwell_sec": round(float(res.decon_dwell_sec), 3),
        }
        self._gate_events.append(ev)
        return ev

    def submit_capture_request(self, req: Dict[str, Any]) -> None:
        if not isinstance(req, dict):
            return
        self._pending_capture_reqs.append(dict(req))

    def _orient_mast_camera(self, req: Dict[str, Any]) -> Tuple[float, float]:
        pan_deg = float(req.get("camera_pan_deg") or 0.0)
        if req.get("camera_pitch_deg") is not None:
            pitch_deg = float(req["camera_pitch_deg"])
        else:
            raw_tier = req.get("tier")
            tier_val = int(raw_tier) if raw_tier is not None else 1
            pitch_deg = pitch_deg_for_tier(tier_val)
        self.last_pan_deg = round(pan_deg, 2)
        self.last_pitch_deg = round(pitch_deg, 2)
        if self.stage is not None:
            set_mast_camera_pan_deg(self.stage, self.last_pan_deg, self.carter_prim_path)
            set_mast_camera_pitch_deg(self.stage, self.last_pitch_deg, self.carter_prim_path)
        return self.last_pan_deg, self.last_pitch_deg

    def _ensure_capture_backend(self) -> Any:
        if self._capture is not None:
            return self._capture
        if self.stage is None or not self.carter_cam_path:
            return None
        from nova_carter.inspection_camera_usd import RESOLUTION
        from facility.workcell_vision import TriggeredFrame

        self._capture = TriggeredFrame(self.carter_cam_path, "rgb", RESOLUTION)
        return self._capture

    def prepare_capture(self) -> None:
        """돛대 카메라 촬영을 재생 전에 준비합니다: 첫 촬영 때 렌더 제품을 만들며 한 번 크게 멈추지 않게 (toggle 은 만들어 꺼 둠,
        INTAKE_CAPTURE_VIEWS=shared 는 함께 쓰는 렌더 제품을 이때 만듦)."""
        capture = self._ensure_capture_backend()
        prepare = getattr(capture, "prepare", None)
        if prepare is not None:
            prepare()

    def pop_completed_captures(self) -> List[Dict[str, Any]]:
        out = list(self._completed_captures)
        self._completed_captures.clear()
        return out

    def pop_gate_events(self) -> List[Dict[str, Any]]:
        out = list(self._gate_events)
        self._gate_events.clear()
        return out

    def get_gates_state(self, gate_ids: Sequence[str] = ("patrol_airlock_north", "patrol_airlock_south")) -> Dict[str, Any]:
        full = self.door_ctrl.get_status_dict()
        doors = full.get("doors", {})
        filtered = {gid: doors[gid] for gid in gate_ids if gid in doors} if gate_ids else doors
        return {
            "estop_active": bool(full.get("estop_active", False)),
            "airlock_invariant_ok": bool(self.door_ctrl.check_airlock_invariant()),
            "doors": filtered or doors,
        }

    # ------------------------------------------------------------------
    # Per-Step Physics Update
    # ------------------------------------------------------------------
    def step(self, dt: float, now: float) -> Dict[str, Any]:
        xy = self.query_xy()
        self._apply_drive_hold()

        # 1. 에어록 문 감지 센서 + 개폐 물리 스텝
        self.door_ctrl.set_occupant("nova_carter", xy)
        if self.owns_doors:
            self.door_ctrl.step(float(dt))
            if self.stage is not None and self.door_ops:
                from facility.facility_builder import apply_door_open_fractions

                fractions = self.door_ctrl.get_open_fractions()
                # 열린 정도가 그대로면 USD 에 다시 쓰지 않음 (문짝은 충돌체라 쓸 때마다 PhysX · Fabric 이 바뀐 것으로 받음)
                if fractions != getattr(self, "_door_applied", None):
                    apply_door_open_fractions(self.door_ops, fractions)
                    self._door_applied = dict(fractions)

        # 2. 진행 중인 카메라 캡처 진행 (메인 물리 루프 블로킹 없음)
        if self._active_capture_req is not None:
            cap = self._ensure_capture_backend()
            self._capture_frames += 1
            if cap is None:
                done, data = True, None
            else:
                done, data = cap.acquire(self._capture_frames // 3)
            if done:
                req = self._active_capture_req
                self._active_capture_req = None
                out_png = ""
                if data is not None:
                    from PIL import Image as PilImage

                    self.snap_dir.mkdir(parents=True, exist_ok=True)
                    ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
                    slug = str(req.get("viewpoint") or req.get("reason") or "patrol").replace(" ", "_")
                    out_png = str(self.snap_dir / f"patrol_{slug}_{ts}.png")
                    PilImage.fromarray(data[:, :, :3]).save(out_png, compress_level=1)
                elif req.get("_mock_path"):
                    out_png = str(req["_mock_path"])
                dose_now = self.sample_dose(xy)
                record = {
                    "request_id": str(req.get("request_id") or ""),
                    "path": out_png,
                    "reason": str(req.get("reason") or "PATROL_INSPECTION"),
                    "zone_id": str(req.get("zone_id") or ""),
                    "viewpoint": str(req.get("viewpoint") or ""),
                    "tier": int(req["tier"]) if req.get("tier") is not None else 1,
                    "camera_pan_deg": self.last_pan_deg,
                    "camera_pitch_deg": self.last_pitch_deg,
                    "sim_time": round(float(now), 3),
                }
                if dose_now is not None:
                    record["ambient_dose_msvh"] = dose_now["dose_msvh"]
                    record["upper_dose_msvh"] = dose_now["upper_dose_msvh"]
                    record["xy"] = dose_now["xy"]
                self._completed_captures.append(record)

        # 3. 대기 중인 다음 카메라 요청 시작
        if self._active_capture_req is None and self._pending_capture_reqs:
            next_req = self._pending_capture_reqs.pop(0)
            self._orient_mast_camera(next_req)
            cap = self._ensure_capture_backend()
            if cap is not None and hasattr(cap, "cancel"):
                cap.cancel()
            self._active_capture_req = next_req
            self._capture_frames = 0

        return {
            "xy": list(xy) if xy is not None else None,
            "yaw_deg": self.carter_yaw_deg(),
            "estop": self.estop_active,
            "watchdog_hold": self.watchdog_hold,
            "drive_gate": self.drive_gate_state,
            "pan_deg": self.last_pan_deg,
            "pitch_deg": self.last_pitch_deg,
        }

    def carter_yaw_deg(self) -> float:
        """현재 섀시 프림의 world yaw(deg)를 반환합니다."""
        if self.stage is None:
            return 0.0
        try:
            from pxr import UsdGeom

            prim = self.stage.GetPrimAtPath(f"{self.carter_prim_path}/chassis_link")
            if not (prim and prim.IsValid()):
                prim = self.stage.GetPrimAtPath(self.carter_prim_path)
            if not (prim and prim.IsValid()):
                return 0.0
            mat = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
            r0 = mat.GetRow(0)
            return round(math.degrees(math.atan2(float(r0[1]), float(r0[0]))), 2)
        except Exception:
            return 0.0


def load_patrol_checkpoint(
    path: Path | str,
    bounds_m: Optional[Dict[str, Any]] = None,
    *,
    airlock_center_xy: Optional[Sequence[float]] = None,
    safe_fallback_xy: Optional[Sequence[float]] = None,
) -> Optional[Dict[str, Any]]:
    """저장된 체크포인트 JSON에서 유효한 스폰 좌표(`xy`, `yaw_deg`, `sim_time`)를 읽습니다.

    에어록 내부(`airlock_center_xy` ±2.0m x ±3.2m)에 갇힌 좌표는 `safe_fallback_xy` 로 안전 스냅합니다.
    """
    p = Path(path)
    if not p.is_file():
        return None
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
        xy = data.get("xy")
        if not isinstance(xy, (list, tuple)) or len(xy) < 2:
            return None
        x, y = float(xy[0]), float(xy[1])
        if bounds_m:
            if not (
                float(bounds_m.get("x_min", 0.0)) + 0.5 <= x <= float(bounds_m.get("x_max", 100.0)) - 0.5
                and float(bounds_m.get("y_min", 0.0)) + 0.5 <= y <= float(bounds_m.get("y_max", 100.0)) - 0.5
            ):
                return None
        snapped = False
        if airlock_center_xy is not None and safe_fallback_xy is not None and len(safe_fallback_xy) >= 2:
            ax, ay = float(airlock_center_xy[0]), float(airlock_center_xy[1])
            if abs(x - ax) <= 2.0 and abs(y - ay) <= 3.2:
                x, y = float(safe_fallback_xy[0]), float(safe_fallback_xy[1])
                snapped = True
        return {
            "xy": [round(x, 3), round(y, 3)],
            "yaw_deg": round(float(data.get("yaw_deg", 0.0)), 2),
            "sim_time": float(data.get("sim_time", 0.0)),
            "snapped_safe": snapped,
        }
    except Exception:
        return None


def save_patrol_checkpoint(
    path: Path | str,
    *,
    xy: Sequence[float],
    yaw_deg: float = 0.0,
    sim_time: float = 0.0,
) -> Path:
    """로봇의 현재 `(x, y, yaw_deg)` 와 누적 시뮬레이션 시간을 체크포인트 JSON에 원자적으로 저장합니다."""
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "xy": [round(float(xy[0]), 3), round(float(xy[1]), 3)],
        "yaw_deg": round(float(yaw_deg), 2),
        "sim_time": round(float(sim_time), 2),
    }
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp.replace(p)
    return p
