"""Isaac Sim 이 보내는 라인 배치 (/intake/sim/layout, JSON) 읽기.

isaacsim/scene/conveyor_diverter/ros_control.py 의 layout() 이 만드는 값입니다. 제어 노드는 형상 · 시간 설정을 따로 두지 않고
이것만 씁니다 (설정이 두 벌이 되지 않게).
"""
from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Dict, Optional, Tuple, Union

from .feeding import FeedPlan
from .lane import LaneSpec
from .line import EndStopSpec, JunctionSpec
from .routing import RoutingRules
from .tunnel import TunnelSpec

LAYOUT_VERSION = 1


@dataclass(frozen=True)
class Shot:
    name: str
    kind: str                               # damage | label
    camera: str
    upstream: float


@dataclass(frozen=True)
class CamerasLayout:
    """cams: 검사 카메라 (intake_inspection 의 검사 설정에서). 영상은 토픽으로 받고 판정은 카메라 노드가 모델로 합니다."""
    gate_wait: float                        # 게이트에서 판정을 기다리는 최대 시간 (시뮬레이션 초)
    vote: str
    shape_enabled: bool
    shots: Tuple[Shot, ...]
    cameras: Tuple[str, ...]                # 게이트 앞에서 찍는 카메라 (cam1, entrance)
    images: Dict[str, Dict[str, str]]       # 카메라 -> {rgb: 토픽, depth: 토픽} (sensor_msgs/Image, Isaac Sim 의 ros_bridge)
    manifest_topic: str                     # 반입 목록 (std_msgs/String JSON {window, rows}, latched)
    inspection: Dict                        # 판정기 설정 (drum_vision.inspector.Spec.from_dict 에 넣음)
    pickup: Optional[Dict]                  # Cam2 픽업 확인 (없으면 None). depth_topic 이 깊이 영상 토픽

    def views(self, camera: Optional[str] = None) -> Tuple[str, ...]:
        """외형 장면 (camera 를 주면 그 카메라의 것만)."""
        return tuple(s.name for s in self.shots if s.kind == "damage" and (camera is None or s.camera == camera))

    def camera_shots(self, camera: str) -> Tuple[Shot, ...]:
        return tuple(s for s in self.shots if s.camera == camera)


@dataclass(frozen=True)
class Arm1Layout:
    grades: Tuple[str, ...]
    order: Dict[str, Tuple[int, ...]]
    slots: int
    settle: float
    max_attempts: int
    exchange_after: float
    grade_of_label: Dict[str, str]


@dataclass(frozen=True)
class RepackLayout:
    tunnel: TunnelSpec
    lane: LaneSpec
    settle: float                           # 받침 · 적재 지점에 선 뒤 재기까지
    max_attempts: int                       # ARM #2 가 한 드럼을 집어 보는 횟수
    drop_release: str                       # auto | always | never
    drop_height: float
    seal_stand_in: float
    locator: Dict[str, Dict]                # stand / overpack: max_attempts, retry_s, nominal_xy, max_offset_m
    lid: Optional[Dict] = None              # ARM #2 의 덮개 (max_attempts, regrasp_tilt_deg, settle_s, give_up_s)
    camera: bool = False                    # 재포장 상단 카메라로 먼저 잼


@dataclass(frozen=True)
class LineLayout:
    line_path: str
    belt_speed: float
    belts: Tuple[str, ...]
    junctions: Tuple[JunctionSpec, ...]
    routes: Tuple[str, ...]
    end_stop: Optional[EndStopSpec]
    feed: FeedPlan
    routing: RoutingRules
    parts: Tuple[str, ...] = ("line",)
    cameras: Optional[CamerasLayout] = None
    arm1: Optional[Arm1Layout] = None
    repack: Optional[RepackLayout] = None

    @property
    def diverter_open_deg(self) -> Dict[str, float]:
        return {j.name: j.arm_open_deg for j in self.junctions}

    @property
    def stop_time(self) -> float:
        """벨트를 세우는 시간 (비상 정지에도 씀). 끝 구간 정지가 없으면 0.3 s."""
        return self.end_stop.stop_time if self.end_stop is not None else 0.3

    @property
    def start_time(self) -> float:
        return self.end_stop.start_time if self.end_stop is not None else 0.3


def parse_layout(data: Union[str, Dict]) -> LineLayout:
    if isinstance(data, str):
        data = json.loads(data)
    if data.get("version") != LAYOUT_VERSION:
        raise ValueError(f"라인 배치 version {data.get('version')!r} 를 읽지 못합니다 ({LAYOUT_VERSION} 만): "
                         "Isaac Sim 쪽(ros_control.py)과 이 패키지를 같은 커밋으로 맞추세요")
    debounce = float(data["beam_debounce_s"])
    belt_speed = float(data["belt_speed_mps"])
    junctions = tuple(JunctionSpec(name=str(j["name"]), route=str(j["route"]), beams=tuple(str(b) for b in j["beams"]),
                                   arm_open_deg=float(j["arm_open_deg"]), arm_swing_time=float(j["arm_swing_time_s"]),
                                   beam_debounce=debounce) for j in data["junctions"])
    names = [j.name for j in junctions]
    if not junctions or len(set(names)) != len(names):
        raise ValueError(f"분기점 이름이 비었거나 겹칩니다: {names}")
    end = data.get("end_stop")
    end_stop = None
    if end is not None:
        end_stop = EndStopSpec(junction=str(end["junction"]), end_beam=str(end["end_beam"]),
                               entry_junction=str(end["entry_junction"]), entry_beam=str(end["entry_beam"]),
                               stop_time=float(end["stop_time_s"]), start_time=float(end["start_time_s"]),
                               restart_delay=float(end["restart_delay_s"]), entry_guard=float(end["entry_guard_m"]),
                               belt_speed=belt_speed, beam_debounce=debounce)
        if end_stop.junction not in names or end_stop.entry_junction not in names:
            raise ValueError(f"end_stop 의 분기점 {end_stop.junction} / {end_stop.entry_junction} 이 junctions 에 없습니다")
    feed, routing = data["feed"], data["routing"]
    belts = tuple(str(b) for b in data["belts"])
    if "Main" not in belts or (end_stop is not None and "Outfeed" not in belts):
        raise ValueError(f"벨트 {belts}: Main (끝 구간 정지가 있으면 Outfeed 도) 이 있어야 합니다")
    parts = tuple(str(p) for p in data.get("parts") or ("line",))
    return LineLayout(
        parts=parts,
        cameras=_cameras(data["cameras"]) if "cams" in parts and data.get("cameras") else None,
        arm1=_arm1(data["arm1"]) if "arm1" in parts and data.get("arm1") else None,
        repack=_repack(data["repack"]) if "repack" in parts and data.get("repack") else None,
        line_path=str(data.get("line_path", "")),
        belt_speed=belt_speed,
        belts=belts,
        junctions=junctions,
        routes=tuple(str(r) for r in data["routes"]),
        end_stop=end_stop,
        feed=FeedPlan(interval_s=float(feed["interval_s"]), count=int(feed["count"]), first_delay_s=float(feed["first_delay_s"])),
        routing=RoutingRules(dose_limit_msvh=float(routing["dose_limit_msvh"]), on_no_result=str(routing["on_no_result"]),
                             label_divert_on=tuple(str(v) for v in routing["label_divert_on"])),
    )


def _cameras(d: Dict) -> CamerasLayout:
    shots = tuple(Shot(str(s["name"]), str(s["kind"]), str(s["camera"]), float(s["upstream"])) for s in d["shots"])
    if any(s.kind not in ("damage", "label") for s in shots):
        raise ValueError(f"cameras.shots 의 kind 는 damage 또는 label 입니다: {[s.kind for s in shots]}")
    images = {str(c): {str(k): str(t) for k, t in (v or {}).items()} for c, v in (d.get("images") or {}).items()}
    cameras = tuple(str(c) for c in d["cameras"])
    missing = [c for c in cameras if not images.get(c, {}).get("rgb")]
    if missing:
        raise ValueError(f"cameras.images 에 카메라 {missing} 의 rgb 토픽이 없습니다 (Isaac Sim 이 영상을 토픽으로 보내지 않는 판)")
    if not isinstance(d.get("inspection"), dict):
        raise ValueError("cameras.inspection (판정기 설정) 이 없습니다 (Isaac Sim 쪽 ros_control.cameras_section 을 확인하세요)")
    return CamerasLayout(gate_wait=float(d["gate_wait_s"]), vote=str(d["vote"]), shape_enabled=bool(d["shape_enabled"]),
                         shots=shots, cameras=cameras, images=images, manifest_topic=str(d["manifest_topic"]),
                         inspection=dict(d["inspection"]), pickup=d.get("pickup"))


def _arm1(d: Dict) -> Arm1Layout:
    order = {str(g): tuple(int(i) for i in seq) for g, seq in d["order"].items()}
    out = Arm1Layout(grades=tuple(str(g) for g in d["grades"]), order=order, slots=int(d["slots"]), settle=float(d["settle_s"]),
                     max_attempts=int(d["max_attempts"]), exchange_after=float(d["exchange_after_s"]),
                     grade_of_label={str(k): str(v) for k, v in (d.get("grade_of_label") or {}).items()})
    if set(out.grades) != set(order) or out.max_attempts < 1:
        raise ValueError(f"arm1: grades {out.grades} 와 order {sorted(order)} 가 다르거나 max_attempts < 1")
    return out


def _repack(d: Dict) -> RepackLayout:
    lane = d["lane"]
    out = RepackLayout(tunnel=TunnelSpec.from_layout(d["tunnel"]), lane=LaneSpec.from_layout(lane), settle=float(lane["settle_s"]),
                       max_attempts=int(lane["max_attempts"]), drop_release=str(lane["drop_release"]),
                       drop_height=float(lane["drop_height_m"]), seal_stand_in=float(lane["seal_stand_in_s"]),
                       locator={str(k): dict(v) for k, v in (d.get("locator") or {}).items()},
                       lid=dict(d["lid"]) if d.get("lid") else None, camera=bool(d.get("camera", False)))
    if out.drop_release not in ("auto", "always", "never") or out.max_attempts < 1:
        raise ValueError(f"repack.lane: drop_release {out.drop_release!r} 는 auto | always | never, max_attempts >= 1")
    return out
