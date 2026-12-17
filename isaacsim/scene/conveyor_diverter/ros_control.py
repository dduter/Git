"""반입 라인의 ROS 2 제어 연결 (Isaac Sim 쪽): 센서 값을 내보내고, ROS 2 노드(ros2_ws/src/nuclear_intake)의 명령을 받아 구동기에 씁니다.

INTAKE_CONTROL (intake_line.sh --control) 로 어느 부분을 ROS 2 노드가 제어할지 고릅니다.
  local (기본)   지금처럼 Isaac Sim 안의 제어기 (diverter.py 의 LineController · OutfeedController 등)
  ros            ROS 2 가 제어할 수 있는 부분 모두 (line, cams, arm1, repack)
  line,...       쉼표로 고른 부분 (line 은 늘 함께 고릅니다: 나머지는 conveyor 노드 아래에 있음)
    line    본선: 투입 · 광전 센서 -> 본선 · 끝 구간 벨트 · 분기 암 · 게이트 경로 결정을 conveyor 노드가 합니다.
    cams    검사 카메라: Isaac Sim 은 찍은 영상을 토픽 (sensor_msgs/Image, ros_bridge.py 의 /intake/<카메라>/rgb · depth) 으로,
            찍은 일 (드럼 · 장면 · image_stamp) 과 반입 목록을 JSON 으로 보내기만 합니다. 판정은 카메라 노드 (cam1 · entrance)
            가 모델을 직접 돌려서 합니다 (검사 서버 없음, 파일 경로를 주고받지 않음). 픽업 지점 위 깊이 카메라 Cam2 는 요청을
            받을 때만 찍어 cam2/depth (sensor_msgs/Image 32FC1) 로 보냅니다 (픽업 확인).
    arm1    ARM #1 팔레타이저: 어느 드럼을 어느 팔레트 · 자리에 놓을지, 다시 시도 · 대역 · 팔레트 교체는 arm1 노드가 정하고
            Isaac Sim 은 받은 작업을 계획기(facility_arm_controller)로 계획해 움직이고 결과를 알립니다.
    repack  우회 터널 벨트 · 셔터 · 받침 정지, 오버팩 레인 벨트 · 이송대 · 출구 문은 conveyor 노드가, ARM #2 의 위치 측정 ·
            넣기 · 다시 시도 · 위에서 놓기 · 대역은 arm2 노드가 정합니다.

Isaac Sim 은 센서 값(빔, 드럼 일)을 보내고 받은 명령을 그대로 씁니다. 판단은 하지 않습니다. 명령이 끊기면 벨트를 세웁니다.
검사 모니터에도 직접 붙지 않고 모니터 이벤트를 monitor 토픽으로 냅니다 (monitoring/sim_publisher.TopicPublisher ->
ros2_ws/src/nuclear_intake_monitor_bridge 가 모니터로 넘김).
토픽은 config/ros_control.yaml 에 적었습니다. Isaac Sim 의 rclpy (jazzy, 파이썬 3.11)는 nuclear_interfaces 를 쓰지 못하므로
경계에서는 std_msgs/String (JSON) 과 std_srvs/Trigger 만 씁니다.

control_parts, load_config, layout, beams_payload, parse_line_cmd, parse_route, LatencyMeter 는 Isaac Sim 없이 씁니다.
SimControlLink 는 Isaac Sim 파이썬에서, 재생 중에만 만듭니다 (ros_bridge.py 처럼 Isaac Sim 의 ROS 2 브리지가 올린 rclpy).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import queue
import threading
import time
from typing import Callable, Deque, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "ros_control.yaml"

CONTROL_ENV = "INTAKE_CONTROL"
# ROS 2 노드가 맡을 수 있는 부분 (bolts: ARM #3 볼트 체결, forklift: Forklift C 주행 계산 forklift_node.py)
PARTS = ("line", "cams", "arm1", "repack", "bolts", "forklift")
NODE_NAME = "intake_sim_link"
LAYOUT_VERSION = 1
TOPICS = ("layout", "beams", "drums", "actuators", "line_cmd", "routes")
SERVICES = ("feed",)
DRUM_EVENTS = ("fed", "gate", "at_pickup", "exit", "at_stand", "packed", "tunnel_left", "decon_entered", "decon_rejoined")
# 부분별로 더 쓰는 토픽 (namespace 아래). out = Isaac Sim -> ROS, in = ROS -> Isaac Sim (JSON 객체, 큐에 쌓아 프레임에서 꺼냄)
# seal (체결 정지 지점의 오버팩)은 repack (레인이 정지 지점을 풂) 과 bolts 가 함께 씁니다 (토픽은 하나만 만듦)
# plan/request · plan/result: ARM #1 · ARM #2 의 궤적 계획을 경로 계획 노드 (plan_node.py, 다른 PC 도 됨) 에 맡기고 받습니다
# forklift/*: Forklift C 의 주행 계산을 주행 노드 (forklift_node.py) 에 맡기고 받습니다 (forklift_drive.py). 임무는 nuclear_manager 가
# 정합니다 (request 로 청하고 mission 을 받음. mission 은 노드가 다시 떴을 때 · abort 로 Isaac Sim 도 보냄). 이름이 layout 으로
# 끝나는 토픽과 manifest (반입 목록) 는 latched (늦게 뜬 노드도 받음), state 로 끝나는 토픽은 마지막 몇 개만 둡니다
EXTRA_OUT = dict(cams=("captures", "manifest"), arm1=("arm1/events", "arm1/state", "plan/request"),
                 repack=("units", "arm2/events", "arm2/state", "seal", "plan/request"), bolts=("seal", "arm3/events", "arm3/state"),
                 forklift=("forklift/layout", "forklift/state", "forklift/mission", "forklift/request", "forklift/storage"))
# 부분별 영상 토픽 (sensor_msgs/Image). cam2/depth: Cam2 가 요청을 받아 찍은 깊이 영상 (32FC1, m)
EXTRA_IMAGES = dict(cams=("cam2/depth",))
LATCHED_OUT = ("manifest", "forklift/storage")
EXTRA_IN = dict(cams=("cam2/request",), arm1=("arm1/job", "plan/result"), repack=("arm2/job", "plan/result"), bolts=("arm3/job",),
                forklift=("forklift/cmd", "forklift/events", "forklift/mission"))
TUNNEL_BELTS = ("Branch", "Corner", "East", "Stand")         # bypass_tunnel.py 의 BRANCH_BELT, CORNER_BELT, ...
LANE_BELTS = ("LaneIn", "Transfer", "LaneExit")              # overpack_cell.py 의 LANE_BELTS
LANE_MODES = ("in", "hold", "out")


# ---------------------------------------------------------------------- 설정 (Isaac Sim 없이)
def control_parts(text: Optional[str] = None) -> Tuple[str, ...]:
    """INTAKE_CONTROL 의 값 -> ROS 2 노드가 맡을 부분들. () = 모두 Isaac Sim 안에서 (local)."""
    text = (os.environ.get(CONTROL_ENV, "") if text is None else text).strip().lower()
    if text in ("", "local", "off", "none"):
        return ()
    if text in ("ros", "all", "on"):
        return PARTS
    parts = tuple(dict.fromkeys(p.strip() for p in text.split(",") if p.strip()))
    unknown = [p for p in parts if p not in PARTS]
    if not parts or unknown:
        raise ValueError(f"{CONTROL_ENV} 는 local, ros 또는 쉼표로 고른 {PARTS} 입니다: {text!r}")
    if "line" not in parts:
        raise ValueError(f"{CONTROL_ENV}: 카메라 · ARM 노드는 conveyor 노드 아래에 있고 지게차도 같은 연결을 써서 line 을 함께 "
                         f"골라야 합니다: {text!r}")
    return tuple(p for p in PARTS if p in parts)


@dataclass(frozen=True)
class PickupCameraConfig:
    """Cam2 (픽업 확인): 픽업 지점 위에 아래를 보는 깊이 카메라 (시설 sim_runner 의 Cam2_PickupDepth 와 같은 배치)."""
    prim_path: str
    height_above_top: float                 # 드럼 윗면 위 카메라 높이 (m)
    focal_mm: float
    aperture_mm: float
    resolution: Tuple[int, int]
    radius: float                           # 드럼 윗면 테두리 반지름 (m)
    max_offset: float                       # 픽업 확인 허용: 중심 오차 (m)
    max_height_error: float                 # 윗면 높이 오차 (m)
    max_tilt_deg: float

    @property
    def focal_ratio(self) -> float:
        return self.focal_mm / self.aperture_mm


@dataclass(frozen=True)
class ControlConfig:
    namespace: str
    command_timeout: float
    actuator_hz: float
    beams_depth: int
    feed_timeout: float
    pickup_camera: Optional[PickupCameraConfig] = None
    plan_timeout: float = 10.0          # 경로 계획 노드의 답을 기다리는 시간 (넘으면 Isaac Sim 쪽 계산 프로세스가 다시 계산)
    forklift_cmd_timeout: float = 0.5   # 주행 노드의 forklift/cmd 가 이 시간(시뮬레이션 초) 넘게 없으면 지게차를 세움

    def topic(self, name: str) -> str:
        return f"{self.namespace}/{name}"


def load_config(config_path: Optional[Path] = None) -> ControlConfig:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    namespace = str(cfg["namespace"]).rstrip("/")
    parts = namespace.split("/")
    if not namespace.startswith("/") or any(not p or not (p[0].isalpha() or p[0] == "_") or not p.replace("_", "").isalnum()
                                            for p in parts[1:]):
        raise ValueError(f"namespace 는 /로 시작하는 ROS 2 이름입니다 (영문 · 숫자 · _): {cfg['namespace']!r}")
    cam = cfg.get("pickup_camera")
    pickup = None
    if cam:
        resolution = tuple(int(v) for v in cam["resolution"])
        pickup = PickupCameraConfig(
            prim_path=str(cam["prim_path"]), height_above_top=float(cam["height_above_top_m"]), focal_mm=float(cam["focal_mm"]),
            aperture_mm=float(cam["aperture_mm"]), resolution=resolution, radius=float(cam["drum_top_radius_m"]),
            max_offset=float(cam["max_offset_m"]), max_height_error=float(cam["max_height_error_m"]),
            max_tilt_deg=float(cam["max_tilt_deg"]))
        if (not pickup.prim_path.startswith("/") or len(resolution) != 2 or min(resolution) < 64
                or min(pickup.height_above_top, pickup.focal_mm, pickup.aperture_mm, pickup.radius, pickup.max_offset,
                       pickup.max_height_error, pickup.max_tilt_deg) <= 0.0):
            raise ValueError("pickup_camera: prim_path 는 /로 시작, resolution 은 64 이상 둘, 나머지는 0 보다 큽니다")
    out = ControlConfig(namespace=namespace, command_timeout=float(cfg["command_timeout_s"]),
                        actuator_hz=float(cfg["actuator_hz"]), beams_depth=int(cfg["beams_depth"]),
                        feed_timeout=float(cfg["feed_timeout_s"]), pickup_camera=pickup,
                        plan_timeout=float(cfg.get("plan_timeout_s", 10.0)),
                        forklift_cmd_timeout=float(cfg.get("forklift_cmd_timeout_s", 0.5)))
    if not (out.command_timeout > 0.0 and out.actuator_hz > 0.0 and out.beams_depth >= 1 and out.feed_timeout > 0.0
            and out.plan_timeout > 0.0 and out.forklift_cmd_timeout > 0.0):
        raise ValueError("command_timeout_s, actuator_hz, feed_timeout_s, plan_timeout_s, forklift_cmd_timeout_s 는 0 보다 크고 "
                         "beams_depth 는 1 이상입니다")
    return out


def layout(specs: Sequence, *, belt_names: Sequence[str], end_beam: str, feed: Dict, routing: Dict,
           parts: Sequence[str] = ("line",), sections: Optional[Dict] = None) -> Dict:
    """ROS 2 노드가 제어에 쓰는 라인 배치 (diverter.py 의 DiverterSpec 들에서). 제어 노드는 형상 설정을 따로 두지 않습니다.

    specs: 분기점들 (상류부터). feed: interval_s, count, first_delay_s. routing: dose_limit_msvh, on_no_result, label_divert_on.
    parts: ROS 2 가 맡은 부분. sections: 부분별 배치 (cameras_section, arm1_section, repack_section 이 만든 것).
    """
    first = specs[0]
    end = first.end_stop
    junctions = [dict(name=s.name, route=s.route, beams=[name for name, _, _ in s.beam_gates],
                      arm_open_deg=float(s.arm_open_deg), arm_swing_time_s=float(s.arm_swing_time)) for s in specs]
    return dict(
        version=LAYOUT_VERSION,
        line_path=first.line_prim_path,
        belt_speed_mps=float(first.belt_speed),
        beam_debounce_s=float(first.beam_debounce),
        belts=list(belt_names),
        junctions=junctions,
        routes=["straight"] + [s.route for s in specs],
        end_stop=None if end is None else dict(
            junction=first.name, end_beam=end_beam, entry_junction=end.entry_junction, entry_beam=end.entry_beam,
            stop_time_s=float(end.stop_time), start_time_s=float(end.start_time), restart_delay_s=float(end.restart_delay),
            entry_guard_m=float(end.entry_guard)),
        feed=dict(interval_s=float(feed["interval_s"]), count=int(feed["count"]), first_delay_s=float(feed["first_delay_s"])),
        routing=dict(dose_limit_msvh=float(routing["dose_limit_msvh"]), on_no_result=str(routing["on_no_result"]),
                     label_divert_on=[str(v) for v in routing["label_divert_on"]]),
        parts=list(parts),
        **(sections or {}),
    )


def cameras_section(plan, *, inspection: Dict, images: Dict[str, Dict[str, str]], manifest_topic: str,
                    pickup: Optional[PickupCameraConfig] = None, pickup_expected_z: float = 0.0, pickup_depth_topic: str = "") -> Dict:
    """cams: 카메라 노드가 쓰는 검사 설정 (intake_inspection 의 Plan 에서). 장면 · 투표 규칙 · 형상 채널, 판정기 설정
    (inspection = intake_inspection.inspection.model_spec), 구독할 영상 토픽 (images = ros_bridge.image_topics), 반입 목록 토픽."""
    shots = [dict(name=s.name, kind=s.kind, camera=s.camera, upstream=round(float(s.upstream), 4)) for s in plan.shots]
    cameras = sorted({s["camera"] for s in shots})
    missing = [c for c in cameras if not (images.get(c) or {}).get("rgb")]
    if missing:
        raise ValueError(f"검사 카메라 {missing} 의 영상 토픽이 없습니다 (config/ros_bridge.yaml 의 cameras · streams)")
    out = dict(
        gate_wait_s=float(plan.gate_wait), vote=str(plan.vote), shape_enabled=bool(plan.shape_enabled),
        shots=shots, cameras=cameras, images={c: dict(images[c]) for c in cameras}, manifest_topic=str(manifest_topic),
        inspection=inspection, pickup=None)
    if pickup is not None:
        out["pickup"] = dict(camera="cam2", depth_topic=str(pickup_depth_topic), radius_m=pickup.radius, max_offset_m=pickup.max_offset,
                             max_height_error_m=pickup.max_height_error, max_tilt_deg=pickup.max_tilt_deg,
                             focal_ratio=round(pickup.focal_ratio, 6), expected_z=round(float(pickup_expected_z), 4),
                             camera_z=round(float(pickup_expected_z) + pickup.height_above_top, 4))
    return dict(cameras=out)


def arm1_section(spec, order: Dict[str, Sequence[int]], *, grade_of_label: Dict[str, str], slots: int) -> Dict:
    """arm1: 팔레타이저 노드가 쓰는 값 (palletizer.py 의 PalletizerSpec, 계획기의 자리 순서)."""
    return dict(arm1=dict(grades=sorted(order), order={g: [int(i) for i in order[g]] for g in sorted(order)}, slots=int(slots),
                          settle_s=float(spec.settle), max_attempts=int(spec.max_attempts),
                          exchange_after_s=float(spec.exchange_after), grade_of_label=dict(grade_of_label)))


def arm3_section(spec) -> Dict:
    """bolts: 볼트 체결 노드 (ros2_ws/src/doosan_p3020/nuclear_bolt_fastening) 가 쓰는 값 (lid_seal.SealSpec, config/seal.yaml)."""
    return dict(arm3=dict(robot_path=str(spec.robot_path), bolt_count=int(spec.bolt_count), order=[int(k) for k in spec.order],
                          thread=str(spec.thread), pitch_m=float(spec.pitch), rpm=float(spec.rpm), torque_nm=float(spec.torque),
                          bolt_timeout_s=float(spec.bolt_timeout), seated_within_m=float(spec.seated_within),
                          stop_settle_s=float(spec.stop_settle), give_up_s=float(spec.give_up)))


def tunnel_section(sp) -> Dict:
    """repack: 터널 벨트 · 셔터 · 받침 정지 제어 (bypass_tunnel.TunnelController) 에 쓰는 값. 드럼 위치는 터널 좌표 (u, v)."""
    return dict(belt_z=sp.belt_z, half_width=sp.half_width, seam_u=sp.seam_u, end_u=sp.end_u, stand_u=sp.stand_u,
                stop_lead=sp.stop_lead, hold_u=sp.hold_u, occupied_radius=sp.occupied_radius, drum_rim_radius=sp.drum_rim_radius,
                shutter_u=sp.shutter_u, shutter_open_before=sp.shutter_open_before, shutter_close_after=sp.shutter_close_after,
                shutter_speed=sp.shutter_speed, shutter_height=sp.shutter_height, stop_time_s=sp.stop_time,
                start_time_s=sp.start_time, restart_delay_s=sp.restart_delay, beam_debounce_s=sp.beam_debounce,
                stand_beam=sp.stand_beam() is not None, takeaway_after_s=sp.takeaway_after)


def lane_section(cell, seal=None) -> Dict:
    """repack: 오버팩 레인 제어 (overpack_cell.PalletLaneController) 와 ARM #2 노드가 쓰는 값. 팔레트 위치는 레인 좌표 (a, b).
    seal (lid_seal.SealSpec): 출구 벨트의 체결 정지 지점 seal_b 와 벗어난 것으로 보는 거리 seal_clear."""
    out = dict(lane_half=cell.lane_half, pallet_half=cell.pallet_half, lead=cell.lead, hold_gap=cell.hold_gap,
               exit_b=cell.exit_b, dock_restart_delay_s=cell.dock_restart_delay, door_b=cell.door_b,
               door_open_before=cell.door_open_before, door_close_after=cell.door_close_after, door_speed=cell.door_speed,
               door_width=cell.door_width, stop_time_s=cell.stop_time, start_time_s=cell.start_time,
               seal_stand_in_s=cell.seal_stand_in, dock_dwell_s=cell.dock_dwell, settle_s=cell.settle,
               max_attempts=int(cell.max_attempts), drop_release=str(cell.drop_release), drop_height_m=cell.drop_height)
    if seal is not None:
        out.update(seal_b=float(seal.stop_b), seal_clear=float(seal.stop_clear))
    return out


def lid_section(seal) -> Dict:
    """repack: ARM #2 가 덮개를 덮는 일 (lid_seal_runtime). arm2 노드가 다시 덮기 · 대역 · 넣은 드럼 바로 세우기 ·
    덮개 단계 그만두기를 정할 때 씁니다. drum_block = lid_seal.SealSpec.drum_block_limits (드럼이 덮개에 걸리는지의 수치)."""
    out = dict(max_attempts=int(seal.lid_max_attempts), regrasp_tilt_deg=float(seal.lid_regrasp_tilt_deg),
               settle_s=float(seal.lid_settle), give_up_s=float(seal.give_up))
    limits = getattr(seal, "drum_block_limits", None)
    if callable(limits):
        out["drum_block"] = {k: round(float(v), 5) for k, v in limits().items()}
    return out


def repack_section(tunnel, cell, *, locator: Optional[Dict] = None, seal=None, camera: bool = False) -> Dict:
    """repack: 터널 · 오버팩 레인 · ARM #2. locator = {"stand": {...}, "overpack": {...}} (max_attempts, retry_s, 명목 자리).
    seal: 체결 정지 지점 (lane.seal_b) 과 덮개 (lid). camera: 재포장 상단 카메라로 먼저 재는지."""
    def clean(d):
        return {k: (round(float(v), 6) if isinstance(v, float) else v) for k, v in d.items()}

    out = dict(tunnel=clean(tunnel_section(tunnel)), lane=clean(lane_section(cell, seal)), locator=locator or {}, camera=bool(camera))
    if seal is not None:
        out["lid"] = clean(lid_section(seal))
    return dict(repack=out)


def beams_payload(seq: int, t: float, beams: Dict[str, Dict[str, bool]], extra: Optional[Dict] = None) -> str:
    """extra: repack 을 ROS 2 가 맡을 때 터널 · 레인의 센서 값 {"tunnel": {...}, "lane": {...}} (repack_runtime.sense)."""
    data = dict(seq=int(seq), t=round(float(t), 6), beams={j: {b: bool(v) for b, v in states.items()} for j, states in beams.items()})
    if extra:
        data.update(extra)
    return json.dumps(data, separators=(",", ":"))


@dataclass(frozen=True)
class LineCommand:
    seq: int
    belts: Dict[str, float]
    diverters: Dict[str, float]
    estop: bool = False                     # 비상 정지: 벨트는 conveyor 노드가 세우고, 로봇 팔은 Isaac Sim 이 그 자리에 멈춤
    tunnel: Optional[Dict] = None           # repack: {"belts": {Branch, Corner, East, Stand: 0~1}, "shutter": 0~1}
    lane: Optional[Dict] = None             # repack: {"belts": {LaneIn, Transfer, LaneExit: 0~1}, "mode": in|hold|out, "door": 0~1,
    #                                         "seal_hold": 체결 정지 지점에 팔레트를 잡아 둠}


def _ratio(name: str, value) -> float:
    value = float(value)
    if not (math.isfinite(value) and -1e-6 <= value <= 1.0 + 1e-6):
        raise ValueError(f"{name} 는 0 ~ 1 입니다: {value!r}")
    return min(1.0, max(0.0, value))


def _parse_section(data, belts: Sequence[str], extra: str, what: str) -> Dict:
    if not isinstance(data, dict):
        raise ValueError(f"line_cmd.{what} 는 JSON 객체입니다")
    out_belts = {}
    for name, value in (data.get("belts") or {}).items():
        if name not in belts:
            raise ValueError(f"line_cmd.{what}: 모르는 벨트 {name!r} ({list(belts)})")
        out_belts[name] = _ratio(f"{what} 벨트 {name}", value)
    out = dict(belts=out_belts)
    if extra in data:
        out[extra] = _ratio(f"{what}.{extra}", data[extra])
    return out


def parse_line_cmd(text: str, belts: Iterable[str], diverters: Dict[str, float]) -> LineCommand:
    """line_cmd JSON -> LineCommand. belts: 받는 벨트 이름들, diverters: {분기점: 여는 각도}. 틀리면 ValueError."""
    data = json.loads(text)
    if not isinstance(data, dict):
        raise ValueError("line_cmd 는 JSON 객체입니다")
    seq = data.get("seq")
    if isinstance(seq, bool) or not isinstance(seq, int) or seq < 0:
        raise ValueError(f"line_cmd.seq 는 0 이상의 정수입니다: {seq!r}")
    out_belts, out_arms = {}, {}
    names = set(belts)
    for name, value in (data.get("belts") or {}).items():
        if name not in names:
            raise ValueError(f"모르는 벨트 {name!r} ({sorted(names)})")
        value = float(value)
        if not (math.isfinite(value) and -1e-6 <= value <= 1.0 + 1e-6):
            raise ValueError(f"벨트 {name} 속도 비율은 0 ~ 1 입니다: {value!r}")
        out_belts[name] = min(1.0, max(0.0, value))
    for name, value in (data.get("diverters") or {}).items():
        if name not in diverters:
            raise ValueError(f"모르는 분기점 {name!r} ({sorted(diverters)})")
        value = float(value)
        if not (math.isfinite(value) and -1.0 <= value <= diverters[name] + 1.0):
            raise ValueError(f"분기점 {name} 암 각도는 0 ~ {diverters[name]:g} 도입니다: {value!r}")
        out_arms[name] = min(diverters[name], max(0.0, value))
    estop = data.get("estop", False)
    if not isinstance(estop, bool):
        raise ValueError(f"line_cmd.estop 은 true / false 입니다: {estop!r}")
    tunnel = lane = None
    if data.get("tunnel") is not None:
        tunnel = _parse_section(data["tunnel"], TUNNEL_BELTS, "shutter", "tunnel")
    if data.get("lane") is not None:
        lane = _parse_section(data["lane"], LANE_BELTS, "door", "lane")
        mode = data["lane"].get("mode")
        if mode not in LANE_MODES:
            raise ValueError(f"line_cmd.lane.mode 는 {LANE_MODES} 중 하나입니다: {mode!r}")
        lane["mode"] = mode
        if "seal_hold" in data["lane"]:                 # 체결 정지 지점이 있을 때만 보냄
            hold = data["lane"]["seal_hold"]
            if not isinstance(hold, bool):
                raise ValueError(f"line_cmd.lane.seal_hold 는 true / false 입니다: {hold!r}")
            lane["seal_hold"] = hold
    return LineCommand(seq=seq, belts=out_belts, diverters=out_arms, estop=estop, tunnel=tunnel, lane=lane)


# 부분별 토픽 JSON 객체에 꼭 있어야 하는 칸 (그 밖은 op). 지게차 주행 노드의 답은 재생 id (run)
OBJECT_KEY = {"plan/result": "id", "forklift/cmd": "run", "forklift/events": "run", "forklift/mission": "run"}


def parse_object(text: str, what: str) -> Dict:
    """부분별 토픽의 JSON 객체 (작업 · 요청). op (plan/result 는 id) 가 있어야 합니다."""
    data = json.loads(text)
    key = OBJECT_KEY.get(what, "op")
    if not isinstance(data, dict) or not isinstance(data.get(key), str):
        raise ValueError(f"{what} 는 {key} 가 있는 JSON 객체입니다: {text[:120]!r}")
    return data


def parse_route(text: str, routes: Iterable[str]) -> Tuple[int, str, List[str]]:
    data = json.loads(text)
    index, route = data.get("index"), data.get("route")
    if isinstance(index, bool) or not isinstance(index, int) or route not in set(routes):
        raise ValueError(f"routes 는 {{index: 정수, route: {sorted(routes)}}} 입니다: {text[:120]!r}")
    reasons = data.get("reasons") or []
    return index, str(route), [str(r) for r in reasons]


class LatencyMeter:
    """beams 를 보낸 시각과 그 순번으로 계산한 명령을 적용한 시각의 차 (시뮬레이션 초)."""

    def __init__(self, keep: int = 2048):
        self._sent: Dict[int, float] = {}
        self._order: Deque[int] = deque()
        self._keep = int(keep)
        self.samples = 0
        self.total = 0.0
        self.min: Optional[float] = None
        self.max: Optional[float] = None
        self.last: Optional[float] = None

    def sent(self, seq: int, t: float) -> None:
        self._sent[seq] = float(t)
        self._order.append(seq)
        while len(self._order) > self._keep:
            self._sent.pop(self._order.popleft(), None)

    def applied(self, seq: int, t: float) -> Optional[float]:
        start = self._sent.get(seq)
        if start is None:
            return None
        lag = max(0.0, float(t) - start)
        self.samples += 1
        self.total += lag
        self.min = lag if self.min is None else min(self.min, lag)
        self.max = lag if self.max is None else max(self.max, lag)
        self.last = lag
        return lag

    def summary(self) -> Dict:
        if not self.samples:
            return dict(samples=0)
        return dict(samples=self.samples, mean_s=round(self.total / self.samples, 4), min_s=round(self.min, 4),
                    max_s=round(self.max, 4), last_s=round(self.last, 4))


# ---------------------------------------------------------------------- Isaac Sim 쪽 연결
class FeedRequest:
    """feed 서비스 요청 하나. 실행부가 프레임에서 answer() 하면 서비스가 답합니다."""

    def __init__(self):
        self._event = threading.Event()
        self.success = False
        self.message = ""

    def answer(self, success: bool, message: str) -> None:
        self.success, self.message = bool(success), str(message)
        self._event.set()

    def wait(self, timeout: float) -> bool:
        return self._event.wait(timeout)


class SimControlLink:
    """재생 중의 ROS 2 제어 연결. 보내기는 부른 스레드(물리 스텝 · 프레임)에서, 받기는 따로 도는 executor 스레드에서 합니다.

    받은 명령은 마지막 것만 두고 (latest_line_cmd), 경로 판정 · 투입 요청은 큐에 쌓아 실행부가 프레임마다 꺼냅니다.
    받기는 단일 스레드 executor 두 개입니다: 토픽 (intake_sim_link) 과 투입 서비스 (intake_sim_link_feed, 답을 프레임까지
    기다림). 메시지 · 요청이 올 때만 깹니다. 예전의 MultiThreadedExecutor + spin_once(0.05) 순환은 실행 중인 콜백 그룹의
    메시지를 계속 준비됨으로 보고 헛돌아, Isaac Sim 메인 스레드와 GIL 을 다투며 한 코어의 35 % 를 썼습니다.
    """

    def __init__(self, config: ControlConfig, *, belts: Sequence[str], diverters: Dict[str, float], routes: Sequence[str],
                 parts: Sequence[str] = ("line",), on_error: Optional[Callable[[str], None]] = None):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.task import Future
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.config = config
        self._rclpy, self._String, self._Image = rclpy, String, Image
        self._belts, self._diverters, self._routes = tuple(belts), dict(diverters), tuple(routes)
        self._on_error = on_error or (lambda text: print(text, flush=True))
        self._lock = threading.Lock()
        self._cmd: Optional[LineCommand] = None
        self._cmd_count = 0
        self._bad_messages = 0
        self._route_queue: "queue.Queue[Tuple[int, str, List[str]]]" = queue.Queue()
        self._feed_queue: "queue.Queue[FeedRequest]" = queue.Queue()
        self.parts = tuple(parts)
        self._out = list(dict.fromkeys(name for part in self.parts for name in EXTRA_OUT.get(part, ())))
        self._in = list(dict.fromkeys(name for part in self.parts for name in EXTRA_IN.get(part, ())))
        self._images = list(dict.fromkeys(name for part in self.parts for name in EXTRA_IMAGES.get(part, ())))
        self._inbox: Dict[str, "queue.Queue[Dict]"] = {name: queue.Queue() for name in self._in}
        self.received = {name: 0 for name in self._in}
        self.published = {name: 0 for name in ("layout", "beams", "drums", "actuators", "monitor", *self._out, *self._images)}
        self.feed_calls = 0
        self._closed = False
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node(NODE_NAME, context=self._context)
            latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            reliable = lambda depth: QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,  # noqa: E731
                                                reliability=ReliabilityPolicy.RELIABLE)
            self._pub = dict(
                layout=self._node.create_publisher(String, config.topic("layout"), latched),
                beams=self._node.create_publisher(String, config.topic("beams"), reliable(config.beams_depth)),
                drums=self._node.create_publisher(String, config.topic("drums"), reliable(100)),
                actuators=self._node.create_publisher(String, config.topic("actuators"), reliable(5)),
                # 검사 모니터 이벤트 (영상은 base64 JPEG 를 함께). 받는 쪽은 검사 모니터 브리지
                monitor=self._node.create_publisher(String, config.topic("monitor"), reliable(100)),
            )
            for name in self._out:                              # 부분별 일 · 상태 (state 는 마지막 것만 있으면 됨)
                qos = (latched if name.endswith("layout") or name in LATCHED_OUT else reliable(5) if name.endswith("state")
                       else reliable(100))
                self._pub[name] = self._node.create_publisher(String, config.topic(name), qos)
            for name in self._images:                           # 영상 (Cam2 깊이): 요청마다 한 장
                self._pub[name] = self._node.create_publisher(Image, config.topic(name), reliable(5))
            self._node.create_subscription(String, config.topic("line_cmd"), self._on_line_cmd, reliable(10))
            self._node.create_subscription(String, config.topic("routes"), self._on_route, reliable(50))
            for name in self._in:
                self._node.create_subscription(String, config.topic(name), lambda msg, name=name: self._on_inbox(name, msg),
                                               reliable(50))
            # 투입은 실행부가 프레임에서 하므로 답을 기다립니다. 명령 받기를 막지 않게 노드 · executor · 스레드를 따로 둡니다.
            self._feed_node = rclpy.create_node(NODE_NAME + "_feed", context=self._context)
            self._feed_node.create_service(Trigger, config.topic("feed"), self._on_feed)
            self._executors = []
            for node in (self._node, self._feed_node):
                executor = SingleThreadedExecutor(context=self._context)
                executor.add_node(node)
                self._executors.append(executor)
        except BaseException:
            rclpy.shutdown(context=self._context)
            raise
        self._stop = Future()                                   # close 가 끝내면 받기 스레드가 깨어 돌아옵니다
        self._threads = [threading.Thread(target=self._spin, args=(executor, what), name=name, daemon=True)
                         for executor, what, name in ((self._executors[0], "받기", "intake-ros2-control"),
                                                      (self._executors[1], "투입 서비스", "intake-ros2-feed"))]
        for thread in self._threads:
            thread.start()

    # ------------------------------------------------------------------ 받기 (executor 스레드)
    def _spin(self, executor, what: str) -> None:
        """메시지 · 요청이 올 때만 깨어 콜백을 부릅니다. close 가 self._stop 을 끝내면 돌아옵니다."""
        from rclpy.executors import ExternalShutdownException, ShutdownException

        while not self._closed:
            try:
                executor.spin_until_future_complete(self._stop)
            except (ExternalShutdownException, ShutdownException):
                return
            except Exception as exc:
                if self._closed:
                    return
                self._on_error(f"ROS 2 제어 {what}: {exc!r}")

    def _bad(self, what: str, exc: Exception) -> None:
        self._bad_messages += 1
        if self._bad_messages <= 5:
            self._on_error(f"ROS 2 제어: {what} 를 버림 ({exc})")

    def _on_line_cmd(self, msg) -> None:
        try:
            cmd = parse_line_cmd(msg.data, self._belts, self._diverters)
        except Exception as exc:
            self._bad("line_cmd", exc)
            return
        with self._lock:
            self._cmd = cmd
            self._cmd_count += 1

    def _on_route(self, msg) -> None:
        try:
            self._route_queue.put(parse_route(msg.data, self._routes))
        except Exception as exc:
            self._bad("routes", exc)

    def _on_inbox(self, name: str, msg) -> None:
        try:
            self._inbox[name].put(parse_object(msg.data, name))
            self.received[name] += 1
        except Exception as exc:
            self._bad(name, exc)

    def _on_feed(self, request, response):
        self.feed_calls += 1
        if self._closed:
            response.success, response.message = False, "재생이 끝났습니다"
            return response
        item = FeedRequest()
        self._feed_queue.put(item)
        deadline = time.monotonic() + self.config.feed_timeout
        while not item.wait(0.1):                               # 기다리는 동안 닫히면 바로 답함
            if self._closed or time.monotonic() >= deadline:
                break
        if item.wait(0.0):
            response.success, response.message = item.success, item.message
        elif self._closed:
            response.success, response.message = False, "재생이 끝났습니다"
        else:
            response.success, response.message = False, f"{self.config.feed_timeout:g} s 안에 답이 없음 (재생이 멈춰 있음)"
        return response

    # ------------------------------------------------------------------ 실행부 쪽
    def latest_line_cmd(self) -> Optional[LineCommand]:
        with self._lock:
            return self._cmd

    def take_routes(self) -> List[Tuple[int, str, List[str]]]:
        out = []
        while True:
            try:
                out.append(self._route_queue.get_nowait())
            except queue.Empty:
                return out

    def take_feed_requests(self) -> List[FeedRequest]:
        out = []
        while True:
            try:
                out.append(self._feed_queue.get_nowait())
            except queue.Empty:
                return out

    def take(self, name: str) -> List[Dict]:
        """부분별 받은 일 (arm1/job, arm2/job, cam2/request). 고르지 않은 부분이면 빈 목록."""
        box = self._inbox.get(name)
        out = []
        while box is not None:
            try:
                out.append(box.get_nowait())
            except queue.Empty:
                break
        return out

    def has(self, name: str) -> bool:
        return name in self._pub

    def listeners(self, name: str) -> int:
        """부분별 토픽을 받는 쪽 수 (plan/request 면 떠 있는 경로 계획 노드 수)."""
        if self._closed or name not in self._pub:
            return 0
        return int(self._pub[name].get_subscription_count())

    def publish(self, name: str, data: Dict) -> None:
        """부분별 토픽으로 보냅니다 (captures, units, seal, arm1/events · state, arm2/events · state, arm3/events · state,
        plan/request, forklift/layout · state · mission · request)."""
        if name not in self._out:
            raise ValueError(f"고르지 않은 부분의 토픽 {name!r} ({self._out})")
        self._send(name, json.dumps(data, ensure_ascii=False))

    def publish_image(self, name: str, stamp: float, image, encoding: str = "32FC1", frame_id: str = "") -> Tuple[int, int]:
        """부분별 영상 토픽 (cam2/depth) 으로 sensor_msgs/Image 한 장. 돌려주는 (sec, nanosec) 가 header.stamp 입니다
        (찍은 일의 image_stamp 로 보내 받는 쪽이 영상을 찾게)."""
        from .ros_bridge import image_fields, stamp_parts

        if name not in self._images:
            raise ValueError(f"고르지 않은 부분의 영상 토픽 {name!r} ({self._images})")
        sec, nanosec = stamp_parts(stamp)
        if self._closed:
            return sec, nanosec
        msg = self._Image()
        msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
        msg.header.frame_id = str(frame_id)
        for key, value in image_fields(image, encoding).items():
            setattr(msg, key, value)
        self._pub[name].publish(msg)
        self.published[name] += 1
        return sec, nanosec

    def _send(self, name: str, text: str) -> None:
        if self._closed:
            return
        msg = self._String()
        msg.data = text
        self._pub[name].publish(msg)
        self.published[name] += 1

    def publish_layout(self, data: Dict) -> None:
        self._send("layout", json.dumps(data, ensure_ascii=False))

    def publish_beams(self, seq: int, t: float, beams: Dict[str, Dict[str, bool]], extra: Optional[Dict] = None) -> None:
        self._send("beams", beams_payload(seq, t, beams, extra))

    def publish_drum(self, event: str, index: int, t: float, **fields) -> None:
        if event not in DRUM_EVENTS:
            raise ValueError(f"모르는 드럼 일 {event!r}")
        self._send("drums", json.dumps(dict(event=event, index=int(index), t=round(float(t), 4), **fields), ensure_ascii=False))

    def publish_actuators(self, data: Dict) -> None:
        self._send("actuators", json.dumps(data, ensure_ascii=False))

    def publish_monitor(self, text: str) -> None:
        """검사 모니터 이벤트 하나 (JSON 한 줄). monitoring/sim_publisher.TopicPublisher 의 보내는 스레드에서 부릅니다."""
        self._send("monitor", text)

    def monitor_listeners(self) -> int:
        """monitor 토픽을 받는 쪽 수 (검사 모니터 브리지가 떠 있는지)."""
        if self._closed:
            return 0
        return int(self._pub["monitor"].get_subscription_count())

    def summary(self) -> Dict:
        with self._lock:
            commands = self._cmd_count
        return dict(namespace=self.config.namespace, parts=list(self.parts), published=dict(self.published), commands=commands,
                    received=dict(self.received), feed_calls=self.feed_calls, bad_messages=self._bad_messages)

    def close(self, timeout: float = 2.0) -> None:
        if self._closed:
            return
        self._closed = True
        for item in self.take_feed_requests():                  # 기다리는 투입 요청에 답하고 닫습니다
            item.answer(False, "재생이 끝났습니다")
        self._stop.set_result(True)                             # 받기 스레드를 깨움 (executor 가 wake)
        for thread in self._threads:
            thread.join(timeout)
        try:
            for executor in self._executors:
                executor.shutdown(timeout_sec=timeout)
            self._feed_node.destroy_node()
            self._node.destroy_node()
        finally:
            self._rclpy.shutdown(context=self._context)
