"""반입 라인 (scene/conveyor_diverter/intake_line.sh) 에 순찰 Nova Carter 를 함께 띄웁니다.

USD 를 만들 때 (build_intake_line.py --patrol): attach_patrol 이 NVIDIA Nova_Carter_ROS.usd 를 /World/Robots/NovaCarter 에
참조해 facility_zones.yaml 의 robots.patrol_carter.home_safe_xy 에 세우고, 쓰지 않는 센서를 끄고 (prune_unused_carter_sensors),
마스트 카메라 (configure_on_demand_snapshot_camera) 와 청정 보관 드럼의 일련번호 라벨 (add_serial_labels) 을 붙입니다.
ROS 2 토픽 이름 앞부분은 /nova_carter 입니다 (Nav2 · patrol 노드 규약). /clock 은 반입 라인 (ros_bridge.py) 이 냅니다.

재생 중 (line_runtime.py 가 프레임마다 update): PatrolRuntime (선량 프로브 · 에어록 문 · 비상정지) 과
  local (기본)  StandalonePatrolRig: 내장 순찰 (청정 저장 구역 -> 순찰 에어록 -> 격리 저장 구역 -> 제염 뒤 복귀), ROS 2 없이 돎
  ros           PatrolSimControlLink (/patrol/sim/*): Nav2 + /patrol/{manager, navigator, inspector} 노드가 몰음
                (다른 셸에서 ros2 launch nuclear_fleet_nav patrol.launch.py, ROS_DOMAIN_ID 를 같게)
을 돌립니다. 이 쪽이 움직이는 문은 순찰 에어록 두 개 (patrol_airlock_north / south) 뿐이고, 청정 자동문은 지게차 셀
(conveyor_diverter/forklift_cell.py) 이 맡습니다. Carter 는 지게차가 2.6 m 안에 오면 서고, 지게차가 임무 중이면 가장 가까운
에어락 안으로 비켜 섭니다 (StandalonePatrolPlanner, forklift_busy).
지게차는 Carter 가 길 앞을 막으면 서서 다시 계획합니다 (forklift_cell.set_other_robots).

INTAKE_PATROL (intake_line.sh --patrol) = on (= local) | ros | off.  patrol_mode, lidar_mode, door_specs 는 Isaac Sim 없이 씁니다.
INTAKE_PATROL_LIDAR = rtx (기본) | physx: physx 면 재생 전에 (open_intake_line.py 의 prepare_lidar) 앞 2D 라이다를 PhysX 광선
라이다로 바꿉니다 (carter_usd_setup.use_physx_front_lidar, 세션 레이어). 렌더 제품을 빼려던 것이지만 이 Carter 는 라이다 자리가
충돌체 안이라 광선이 모두 최소 거리 (0.05 m) 에서 맞아 순찰이 안 됩니다 (2026-12-16 확인). 재생 3 초 뒤 첫 스캔을 한 번 보고 알립니다.
"""
from __future__ import annotations

import os
from pathlib import Path
import sys
from typing import Callable, Dict, Optional, Sequence, Tuple

FEATURE_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FEATURE_DIR.parent
SCENE_DIR = ISAACSIM_DIR / "scene"
for _p in (ISAACSIM_DIR, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.append(str(_p))

CARTER_PATH = "/World/Robots/NovaCarter"
CARTER_USD_REL = "/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
ROS_NAMESPACE = "/nova_carter"
PATROL_GATES: Tuple[str, ...] = ("patrol_airlock_north", "patrol_airlock_south")
LABEL_ROOT = "/World/Facility/PalletInspection"
MAST_CAMERA_ATTR = "intake:mastCamera"
ARTIFACTS = FEATURE_DIR / "artifacts"
MODE_ENV = "INTAKE_PATROL"
LIDAR_ENV = "INTAKE_PATROL_LIDAR"
LIDAR_CHECK_AFTER_S = 3.0                    # 재생 뒤 이만큼 (시뮬레이션 초) 지나 PhysX 라이다의 첫 스캔을 봄


def patrol_mode(text: Optional[str] = None, control: Optional[str] = None) -> str:
    """INTAKE_PATROL 값 -> local | ros | off. 비어 있으면 라인 제어 (INTAKE_CONTROL) 를 따라감: ros · all · on 이면 ros, 아니면 local."""
    raw = (os.environ.get(MODE_ENV, "") if text is None else str(text)).strip().lower()
    if raw == "":
        ctrl = (os.environ.get("INTAKE_CONTROL", "") if control is None else str(control)).strip().lower()
        return "ros" if ctrl in ("ros", "all", "on") else "local"
    if raw in ("1", "on", "true", "yes", "local"):
        return "local"
    if raw in ("ros", "nav2", "all"):
        return "ros"
    if raw in ("0", "off", "false", "no", "none"):
        return "off"
    raise ValueError(f"{MODE_ENV} 는 on(local), ros, off 중 하나입니다: {text!r}")


def lidar_mode(text: Optional[str] = None) -> str:
    """INTAKE_PATROL_LIDAR 값 -> rtx (기본) | physx."""
    raw = (os.environ.get(LIDAR_ENV, "") if text is None else str(text)).strip().lower()
    if raw in ("", "rtx"):
        return "rtx"
    if raw == "physx":
        return "physx"
    raise ValueError(f"{LIDAR_ENV} 는 physx 또는 rtx 입니다: {raw!r}")


def prepare_lidar(stage, notify: Callable[[str], None] = print) -> Optional[str]:
    """재생을 누르기 전에 (open_intake_line.py): 순찰 Carter 가 있고 INTAKE_PATROL 이 off 가 아니면 앞 2D 라이다를 PhysX 로
    바꿉니다 (INTAKE_PATROL_LIDAR=rtx 면 그대로). 바꾸지 못하면 경고만 하고 RTX 를 씁니다. 만든 라이다 prim 경로."""
    try:
        if lidar_mode() == "rtx" or patrol_mode() == "off" or not present(stage):
            return None
        from nova_carter.carter_usd_setup import use_physx_front_lidar

        path = use_physx_front_lidar(stage, CARTER_PATH, ROS_NAMESPACE, layer=stage.GetSessionLayer())
        notify(f"[intake] 순찰 Nova Carter 앞 2D 라이다: RTX 대신 PhysX 광선 라이다 ({LIDAR_ENV}=physx: 렌더 스레드에서 "
               f"렌더 제품 하나를 뺌, 충돌체만 봄). 되돌리기: {LIDAR_ENV}=rtx")
        return path
    except Exception as exc:
        notify(f"[intake] 경고: 순찰 라이다를 PhysX 로 바꾸지 못해 RTX 를 그대로 씁니다 ({exc!r})")
        return None


def load_zones(zones_file: str = "facility_zones.yaml") -> Dict:
    from facility.layout_spec import load_facility_config

    return load_facility_config(SCENE_DIR / "facility" / "config" / zones_file)


def door_specs(cfg: Dict, gate_ids: Sequence[str] = PATROL_GATES) -> Dict[str, Dict]:
    """facility_builder 가 문을 만든 방식 (축에 따라 bipart_y · slide_x · rise_z) 과 문짝 prim (재생 중에 움직일 것)."""
    out = {}
    for gate_id in gate_ids:
        g = (cfg.get("gates") or {}).get(gate_id)
        if not g:
            continue
        path, axis = str(g["prim_path"]), str(g["axis"])
        gx, gy = float(g["center_xy"][0]), float(g["center_xy"][1])
        w, h = float(g["width_m"]), float(g["height_m"])
        if axis == "y":
            out[gate_id] = dict(mode="bipart_y", center=(gx, gy, h / 2.0), half_w=w / 2.0,
                                leaves={"op_pos": f"{path}/LeafNorth", "op_neg": f"{path}/LeafSouth"})
        elif axis == "x":
            out[gate_id] = dict(mode="slide_x", center=(gx, gy, h / 2.0), width=w, leaves={"op": f"{path}/Leaf"})
        else:
            z0 = float(g.get("z_base_m", 0.65))
            out[gate_id] = dict(mode="rise_z", center=(gx, gy, z0 + h / 2.0), height=h, leaves={"op": f"{path}/ShutterLeaf"})
    return out


def door_ops_from_stage(stage, cfg: Dict, gate_ids: Sequence[str] = PATROL_GATES) -> Dict[str, Dict]:
    """열어 둔 USD 에서 문짝의 translate op 를 찾아 facility_builder.apply_door_open_fractions 가 받는 door_ops 로."""
    from pxr import UsdGeom

    out = {}
    for gate_id, spec in door_specs(cfg, gate_ids).items():
        ops = {}
        for key, path in spec["leaves"].items():
            prim = stage.GetPrimAtPath(path)
            if not prim or not prim.IsValid():
                break
            op = next((o for o in UsdGeom.Xformable(prim).GetOrderedXformOps()
                       if o.GetOpType() == UsdGeom.XformOp.TypeTranslate), None)
            if op is None:
                break
            ops[key] = op
        else:
            entry = {k: v for k, v in spec.items() if k != "leaves"}
            entry.update(ops, spec=cfg["gates"][gate_id])
            out[gate_id] = entry
    return out


def attach_patrol(stage, out_usd: Path, *, zones_file: str = "facility_zones.yaml") -> Dict:
    """build_intake_line.py --patrol: Nova Carter 를 참조해 대기 자리에 세우고 센서 · 카메라 · 라벨을 준비합니다."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

    from isaacsim.storage.native import get_assets_root_path
    from nova_carter.carter_usd_setup import (
        configure_carter_ros2_namespace, configure_on_demand_snapshot_camera, prune_unused_carter_sensors,
    )
    from nova_carter.inspection_camera_usd import add_serial_labels

    cfg = load_zones(zones_file)
    root = get_assets_root_path()
    if not root:
        raise FileNotFoundError("NVIDIA 에셋 서버 주소를 얻지 못해 Nova Carter 를 넣지 못합니다 (인터넷 연결 · --patrol off)")
    UsdGeom.Xform.Define(stage, "/World/Robots")
    carter = stage.DefinePrim(CARTER_PATH, "Xform")
    carter.GetReferences().AddReference(f"{root}{CARTER_USD_REL}")
    pc = cfg["robots"]["patrol_carter"]
    x, y = (float(v) for v in pc["home_safe_xy"])
    z = float(pc.get("spawn_xyz", [x, y, 0.0])[2])
    xf = UsdGeom.Xformable(carter)                          # patrol_runtime.PatrolRuntime.spawn_in_stage 와 같음
    xf.ClearXformOpOrder()
    xf.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
    xf.AddRotateZOp().Set(0.0)
    prune_unused_carter_sensors(stage, CARTER_PATH, keep_front_left_camera=False)
    configure_carter_ros2_namespace(stage, CARTER_PATH, ROS_NAMESPACE)
    cam = configure_on_demand_snapshot_camera(stage, CARTER_PATH)
    if cam:
        carter.CreateAttribute(MAST_CAMERA_ATTR, Sdf.ValueTypeNames.String, custom=True).Set(str(cam))
    labels = ARTIFACTS / "intake_labels"
    add_serial_labels(stage, cfg, labels, LABEL_ROOT)
    out_dir = Path(out_usd).resolve().parent
    n_tex = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(LABEL_ROOT)):    # 라벨 텍스처를 만드는 USD 기준 상대 경로로
        shader = UsdShade.Shader(prim)
        tex = shader.GetInput("file") if shader else None
        if tex and tex.Get() is not None and os.path.isabs(tex.Get().path):
            tex.Set(Sdf.AssetPath(os.path.relpath(tex.Get().path, out_dir)))
            n_tex += 1
    return dict(carter=CARTER_PATH, home=[x, y], mast_camera=cam, ros_namespace=ROS_NAMESPACE, labels=n_tex)


def present(stage) -> bool:
    prim = stage.GetPrimAtPath(CARTER_PATH)
    return bool(prim and prim.IsValid())


class _NoWorld:
    """StandalonePatrolRig 는 world.scene.add 로 관절을 등록합니다. 반입 라인에는 World 가 없어 그대로 돌려줌."""

    class _Scene:
        @staticmethod
        def add(obj):
            return obj

    scene = _Scene()


class IntakePatrol:
    """재생 중의 순찰 Nova Carter (반입 라인 런타임이 프레임마다 update)."""

    def __init__(self, stage, *, mode: str = "local", ros: bool = False, notify: Callable[[str], None] = print,
                 zones_file: str = "facility_zones.yaml"):
        self.stage, self.mode, self.ros, self.notify = stage, mode, bool(ros), notify
        self.zones_file = zones_file
        self.cfg = load_zones(zones_file)
        self.runtime = self.link = self.rig = None
        self.door_ctrl = None
        self.failed: Optional[str] = None
        self.errors = []
        self.xy: Optional[Tuple[float, float]] = None
        self.state = "init"
        self._tries = 0
        self._last_t: Optional[float] = None
        self._dose = 0.02
        self._door_ops: Dict = {}
        self._lidar_checked = False

    def _initialize(self) -> None:
        from facility.auto_door_controller import AutoDoorController
        from nova_carter.patrol_runtime import PatrolRuntime
        from nova_carter.ros_control import PatrolSimControlLink
        from nova_carter.standalone_patrol_driver import StandalonePatrolRig

        if self.mode == "ros" and not self.ros:
            raise RuntimeError("INTAKE_PATROL=ros 는 ROS 2 발행과 함께 씁니다 (intake_line.sh 의 --no-ros 를 빼세요)")
        prim = self.stage.GetPrimAtPath(CARTER_PATH)
        attr = prim.GetAttribute(MAST_CAMERA_ATTR)
        cam = attr.Get() if attr and attr.HasValue() else None
        self.door_ctrl = AutoDoorController(self.cfg)
        self._door_ops = door_ops_from_stage(self.stage, self.cfg, PATROL_GATES)
        self.runtime = PatrolRuntime(self.cfg, stage=self.stage, carter_prim_path=CARTER_PATH, carter_cam_path=cam,
                                     door_ctrl=self.door_ctrl, door_ops=self._door_ops, owns_doors=True,
                                     snap_dir=ARTIFACTS / "intake_snapshots")
        try:
            self.runtime.prepare_capture()                  # 돛대 카메라 렌더 제품을 재생 중 첫 촬영이 아니라 지금 만듦
        except Exception as exc:
            self.notify(f"[intake] 순찰 돛대 카메라를 미리 준비하지 못함, 첫 촬영 때 만듭니다 ({exc!r})")
        self.link = PatrolSimControlLink(control="ros" if self.mode == "ros" else "local", zones_file=self.zones_file,
                                         start_ros=self.ros, on_error=self.notify)
        if self.mode == "local":
            self.rig = StandalonePatrolRig(_NoWorld(), self.stage, self.cfg, carter_prim_path=CARTER_PATH)
            if self.rig.art is None:
                raise RuntimeError(f"Nova Carter 관절을 찾지 못했습니다 ({CARTER_PATH})")
            self.rig.initialize_after_reset()
        self.notify(f"[intake] 순찰 Nova Carter 준비 ({'내장 순찰' if self.mode == 'local' else 'ROS 2 Nav2 순찰 노드'}), "
                    f"에어록 문 {sorted(self._door_ops) or '없음'}")

    def update(self, time: float, *, forklift_xy: Optional[Tuple[float, float]] = None, forklift_busy: bool = False,
               estop: bool = False) -> None:
        if self.failed is not None:
            return
        if self.runtime is None:
            if time < 0.1:                                    # 물리가 돈 뒤에 관절을 잡음
                return
            try:
                self._initialize()
            except Exception as exc:
                self._tries += 1
                if self._tries >= 30:
                    self.failed = f"Nova Carter 를 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: 순찰 Nova Carter 를 쓰지 못합니다 ({exc!r})")
                return
        dt = 0.0 if self._last_t is None else max(0.0, min(0.1, time - self._last_t))
        self._last_t = time
        if dt <= 0.0:
            return
        if not self._lidar_checked and time >= LIDAR_CHECK_AFTER_S:
            self._check_lidar()
        try:
            out = self.link.step(self.runtime, dt, time)
            if out.get("xy") is not None:
                self.xy = (float(out["xy"][0]), float(out["xy"][1]))
            dose = out.get("dose") or {}
            self._dose = float(dose.get("dose_msvh", self._dose))
            if self.rig is not None:
                status = self.rig.step(dt, door_ctrl=self.door_ctrl, forklift_xy=forklift_xy, forklift_busy=forklift_busy,
                                       ambient_dose_msvh=self._dose,
                                       hold=bool(estop or self.runtime.estop_active or self.runtime.watchdog_hold))
                self.state = str(status.get("state", self.state)) if isinstance(status, dict) else self.state
                xy, _ = self.rig.get_world_xy_and_yaw()
                self.xy = (float(xy[0]), float(xy[1]))
        except Exception as exc:
            self.errors.append(f"순찰: {exc!r}")
            if len(self.errors) >= 20:
                self.failed = f"순찰 오류가 계속됨: {exc!r}"
                self.notify(f"[intake] 경고: 순찰 Nova Carter 를 멈춥니다 ({exc!r})")

    def _check_lidar(self) -> None:
        """PhysX 라이다 (prepare_lidar) 의 첫 스캔을 한 번 봅니다: 광선이 거의 다 최소 거리 안이면 라이다가 Carter 충돌체
        안에 있어 위치 추정 (AMCL) 이 안 되므로 RTX 로 되돌리라고 알립니다. RTX 를 쓰면 아무것도 하지 않습니다."""
        self._lidar_checked = True
        try:
            from nova_carter.carter_usd_setup import PHYSX_LIDAR_REL, lidar_scan_stats

            path = f"{CARTER_PATH}/{PHYSX_LIDAR_REL}"
            if not self.stage.GetPrimAtPath(path):
                return
            stats = lidar_scan_stats(path)
            if not stats or not stats.get("rays"):
                self.notify(f"[intake] 경고: PhysX 라이다 스캔이 비어 있습니다 ({path}). 안 되면 {LIDAR_ENV}=rtx")
                return
            text = (f"광선 {stats['rays']} 개, 최소 거리 안 {stats['near']:.0%}, 맞지 않음 {stats['miss']:.0%}, "
                    f"중앙 {stats['median_m']:.2f} m")
            if stats["near"] >= 0.9:
                self.notify(f"[intake] 경고: PhysX 라이다가 Carter 몸체 안에서 쏘는 것 같습니다 ({text}). "
                            f"위치 추정이 안 되니 {LIDAR_ENV}=rtx 로 다시 띄우세요")
            elif stats["miss"] >= 0.98:
                self.notify(f"[intake] 경고: PhysX 라이다 광선이 거의 맞지 않습니다 ({text}). 안 되면 {LIDAR_ENV}=rtx")
            else:
                self.notify(f"[intake] 순찰 PhysX 라이다 첫 스캔: {text}")
        except Exception as exc:
            self.errors.append(f"라이다 확인: {exc!r}")

    def close(self) -> None:
        try:
            if self.link is not None:
                self.link.close()
            if self._door_ops:
                from facility.facility_builder import apply_door_open_fractions

                apply_door_open_fractions(self._door_ops, {g: 0.0 for g in self._door_ops})
        except Exception as exc:
            self.errors.append(f"순찰 닫기: {exc!r}")

    def summary(self) -> Dict:
        return dict(enabled=True, mode=self.mode, ready=self.runtime is not None, failed=self.failed, state=self.state,
                    xy=None if self.xy is None else [round(v, 3) for v in self.xy], errors=self.errors[-5:])
