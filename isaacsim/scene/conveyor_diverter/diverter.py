"""반입 컨베이어의 물리 벨트와 분기 장치: 설정 읽기, 형상 계산, 빔 통과 판정, 암 제어.

pxr · Isaac Sim 없이 import 할 수 있습니다 (numpy, PyYAML 만 사용). 스테이지에 만드는 쪽은 diverter_usd.py.

  load_specs()            설정 + 시설 설정을 읽어 월드 좌표로 푼 분기점들 (상류부터: 우회 터널, 제염). load_spec() 은 첫째
  BeamGate                빔이 가려졌다 풀리는 것으로 "드럼이 지났다"를 판정 (짧은 깜빡임은 무시)
  DiverterController      분기점 하나: 입구 빔이 가려지면 그 드럼의 경로대로 암을 맞추고, 출구 빔으로 지나간 쪽을 확인
  LineController          분기점들을 이은 라인: 드럼의 경로(STRAIGHT | BYPASS | DECON)를 받아 각 분기점에 차례로 넘김
  OutfeedController       끝 구간 정지: 끝 빔이 가려지면 끝 구간 벨트를 세우고, 필요하면 본선 벨트도 함께 세움
  line_exit(), line_contains()   드럼이 라인의 어느 끝에 닿았는지, 벨트 위에 있는지

분기점 좌표계: s = 본선 진행 방향, t = 분기 벨트가 나가는 방향 (config/diverter.yaml 머리말 참고).
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "diverter.yaml"
FACILITY_CONFIG = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"

STRAIGHT, DIVERT = "straight", "divert"
ROUTES = (STRAIGHT, DIVERT)                 # 분기점 하나에서의 경로
# 라인 전체의 경로: 본선 끝까지 | 첫 분기(우회 터널) | 둘째 분기(제염). intake_inspection/drum_mix.py 의 값과 같습니다.
BYPASS, DECON = DIVERT, "decon"
EXIT_BEAM = {STRAIGHT: "main_exit", DIVERT: "branch_exit"}
MAIN_BELT, OUTFEED_BELT = "Main", "Outfeed"     # 본선 벨트, 끝 구간 벨트 (첫 분기점의 Belts/ 아래)
END_BEAM = "end"                                # 끝 구간 끝의 광전 센서 (첫 분기점의 Beams/ 아래)


@dataclass(frozen=True)
class Box:
    """축에 나란한 상자 하나 (월드, m). yaw_deg 는 z 축 회전."""
    name: str
    center: Tuple[float, float, float]
    size: Tuple[float, float, float]
    yaw_deg: float = 0.0


@dataclass(frozen=True)
class Beam:
    name: str
    along: str                              # "main" | "branch"
    emitter: Tuple[float, float, float]     # 투광기 (월드)
    receiver: Tuple[float, float, float]    # 수광기 (월드)

    @property
    def length(self) -> float:
        return float(np.linalg.norm(np.subtract(self.receiver, self.emitter)))

    @property
    def direction(self) -> Tuple[float, float, float]:
        d = np.subtract(self.receiver, self.emitter) / self.length
        return (float(d[0]), float(d[1]), float(d[2]))


@dataclass(frozen=True)
class EndStop:
    """끝 구간 정지 장치 (거리는 첫 분기점의 s)."""
    seam: float                 # 본선 벨트가 끝나고 끝 구간 벨트가 시작하는 곳 = 마지막 분기점의 본선 출구 빔
    entry_junction: str         # 그 빔을 가진 분기점 이름
    entry_beam: str             # 그 빔 이름
    beam_s: float               # 끝 빔 위치
    beam_height: float          # 벨트 위 높이
    stop_center: float          # 드럼 중심이 멈추는 곳 (픽업 지점 + stop_offset)
    stop_time: float
    start_time: float
    restart_delay: float
    entry_guard: float
    takeaway_after: float       # 로봇 대역이 드럼을 치우는 시간 (0 = 치우지 않음)


@dataclass(frozen=True)
class DiverterSpec:
    prim_path: str
    junction_xy: Tuple[float, float]
    main_dir: Tuple[float, float]           # 본선 진행 방향 (단위 벡터)
    branch_dir: Tuple[float, float]         # 분기 벨트 방향 (단위 벡터, main_dir 과 수직)
    belt_z: float
    belt_width: float
    belt_speed: float
    upstream: float                         # 분기점에서 본선 시작(투입 위치)까지
    downstream: float                       # 분기점에서 본선 끝(픽업 지점)까지
    branch_length: float                    # 본선 가장자리에서 분기 벨트 끝(굽이 모듈 입구)까지
    start_overrun: float                    # 본선 벨트가 시작점보다 상류로 더 나간 길이
    end_overrun: float                      # 본선 벨트가 끝점을 지나 더 나간 길이
    rail_stop: float                        # 본선 레일이 끝점보다 앞에서 끝나는 길이
    scanner_s: float                        # 스캐너 게이트의 s (음수 = 분기점보다 상류)
    belt_thickness: float
    rail_inset: float
    rail_thickness: float
    rail_height: float
    friction_belt_static: float
    friction_belt_dynamic: float
    friction_guide: float
    arm_length: float
    arm_thickness: float
    arm_height: float
    arm_bottom: float                       # 벨트 위 높이
    arm_open_deg: float
    arm_swing_time: float
    arm_color: Tuple[float, float, float]
    beam_height: float                      # 벨트 위 높이
    beam_post_offset: float
    beam_debounce: float
    beam_gates: Tuple[Tuple[str, str, float], ...]      # (이름, along, at_m)
    drum_body_radius: float
    drum_rim_radius: float
    drum_height: float
    name: str = "Bypass"                    # 분기점 이름 (둘째부터는 prim 이 <라인>/<이름> 아래에 놓입니다)
    route: str = DIVERT                     # 이 분기로 빠지는 드럼의 라인 경로 이름
    owns_main: bool = True                  # 본선 벨트와 본선 레일을 이 분기점이 만드는지 (라인의 첫 분기점만)
    near_rail_gaps: Tuple[Tuple[float, float], ...] = ()    # 분기 쪽 본선 레일에서 비울 구간 (하류의 다른 분기 입구, 이 분기점의 s)
    line_path: str = ""                     # 라인 루트 prim (비어 있으면 prim_path)
    end_stop: Optional[EndStop] = None      # 끝 구간 정지 (라인의 첫 분기점에만. None 이면 본선이 한 벨트)
    branch_overrun: Optional[float] = None  # 분기 벨트를 끝 너머로 더 까는 길이 (None = 벨트 폭의 절반. 굽이 모듈을 붙이면 0)
    # 벨트 충돌체에서 비울 구간 ((벨트 이름, s0, s1), ...): 그 자리에 다른 모듈(제염 루프의 본선 합류 모듈)이 놓임.
    # 강체는 하나 그대로라 속도는 한 번에 바뀝니다 (decon_loop.with_merges)
    belt_gaps: Tuple[Tuple[str, float, float], ...] = ()

    @property
    def line_prim_path(self) -> str:
        return self.line_path or self.prim_path

    # ------------------------------------------------------------------ 좌표
    @property
    def half_width(self) -> float:
        return self.belt_width / 2.0

    @property
    def rail_center(self) -> float:
        """벨트 축에서 레일 중심까지."""
        return self.half_width - self.rail_inset

    @property
    def rail_inner(self) -> float:
        """벨트 축에서 레일 안쪽 면까지 (드럼이 지나는 통로의 절반 폭)."""
        return self.rail_center - self.rail_thickness / 2.0

    def world_xy(self, s: float, t: float) -> Tuple[float, float]:
        j, m, b = self.junction_xy, self.main_dir, self.branch_dir
        return (j[0] + s * m[0] + t * b[0], j[1] + s * m[1] + t * b[1])

    def junction_st(self, xy) -> Tuple[float, float]:
        dx, dy = xy[0] - self.junction_xy[0], xy[1] - self.junction_xy[1]
        return (dx * self.main_dir[0] + dy * self.main_dir[1], dx * self.branch_dir[0] + dy * self.branch_dir[1])

    def heading_deg(self, ds: float, dt: float) -> float:
        """분기점 좌표의 방향 (ds, dt) 이 월드에서 향하는 방위 (도)."""
        x, y = ds * self.main_dir[0] + dt * self.branch_dir[0], ds * self.main_dir[1] + dt * self.branch_dir[1]
        return math.degrees(math.atan2(y, x))

    def _box(self, name: str, s0: float, s1: float, t0: float, t1: float, z0: float, z1: float) -> Box:
        cx, cy = self.world_xy((s0 + s1) / 2.0, (t0 + t1) / 2.0)
        # 본선이 월드 축과 나란하지 않아도 되도록 본선 방향으로 돌려 놓습니다.
        return Box(name, (cx, cy, (z0 + z1) / 2.0), (abs(s1 - s0), abs(t1 - t0), z1 - z0), self.heading_deg(1.0, 0.0))

    # ------------------------------------------------------------------ 벨트 · 레일
    def belts(self) -> Dict[str, Tuple[Box, Tuple[float, float]]]:
        """{이름: (충돌체 상자, 표면 속도 xy)}. 윗면이 벨트 높이입니다."""
        z0, z1, w = self.belt_z - self.belt_thickness, self.belt_z, self.half_width
        v = self.belt_speed
        out = {}
        if self.owns_main:
            start, end = -self.upstream - self.start_overrun, self.downstream + self.end_overrun
            velocity = (v * self.main_dir[0], v * self.main_dir[1])
            if self.end_stop is None:
                out[MAIN_BELT] = (self._box(MAIN_BELT, start, end, -w, w, z0, z1), velocity)
            else:                                               # 끝 구간은 따로 도는 벨트
                out[MAIN_BELT] = (self._box(MAIN_BELT, start, self.end_stop.seam, -w, w, z0, z1), velocity)
                out[OUTFEED_BELT] = (self._box(OUTFEED_BELT, self.end_stop.seam, end, -w, w, z0, z1), velocity)
        # 분기 벨트는 끝(굽이 모듈 · 셔터 앞)을 지나 벨트 폭의 절반만큼 더 깝니다 (끝에서 드럼이 걸치지 않게).
        # 굽이 모듈을 물리로 붙이면(bypass_tunnel.py) 끝에서 자릅니다 (branch_overrun = 0).
        over = w if self.branch_overrun is None else self.branch_overrun
        out["Branch"] = (self._box("Branch", -w, w, w, w + self.branch_length + over, z0, z1),
                         (v * self.branch_dir[0], v * self.branch_dir[1]))
        return out

    def belt_pieces(self, name: str) -> List[Tuple[float, float]]:
        """벨트 하나의 충돌 상자를 belt_gaps 로 나눈 조각들: 벨트 상자 중심에서 본선 방향으로 잰 [(앞, 뒤), ...]."""
        box, _ = self.belts()[name]
        half = box.size[0] / 2.0
        center_s, _ = self.junction_st(box.center[:2])
        cuts = sorted((s0 - center_s, s1 - center_s) for belt, s0, s1 in self.belt_gaps if belt == name)
        pieces, start = [], -half
        for a, b in cuts:
            if a > start + 1e-6:
                pieces.append((start, min(a, half)))
            start = max(start, b)
        if half > start + 1e-6:
            pieces.append((start, half))
        return pieces

    def pickup_guides(self) -> List[Box]:
        """ARM #1 픽업 지점의 깔때기 · 평행 레일 · 멈춤판 (본선 끝 정지가 있는 첫 분기점만). pickup_guide.py"""
        if not self.owns_main or self.end_stop is None:
            return []
        from .pickup_guide import guide_boxes

        return guide_boxes("Pickup", self.world_xy, self.heading_deg(1.0, 0.0), self.downstream,
                           rim_radius=self.drum_rim_radius, outer_t=self.rail_center - self.rail_thickness / 2.0,
                           half_width=self.half_width, belt_z=self.belt_z)

    def rails(self) -> List[Box]:
        c, h, w = self.rail_center, self.rail_thickness / 2.0, self.half_width
        z0, z1 = self.belt_z + 0.01, self.belt_z + 0.01 + self.rail_height
        s0, s1 = -self.upstream - self.start_overrun, self.downstream - self.rail_stop
        out = []
        if self.owns_main:
            out += [self._box("MainFar", s0, s1, -c - h, -c + h, z0, z1), self._box("MainNearUp", s0, -w, c - h, c + h, z0, z1)]
            # 분기 입구 하류의 본선 레일: 하류에 있는 다른 분기의 입구는 비워 둡니다.
            start = w
            for k, (g0, g1) in enumerate(sorted(self.near_rail_gaps)):
                out.append(self._box("MainNearDown" if k == 0 else f"MainNearDown_{k}", start, g0, c - h, c + h, z0, z1))
                start = g1
            k = len(self.near_rail_gaps)
            out.append(self._box("MainNearDown" if k == 0 else f"MainNearDown_{k}", start, s1, c - h, c + h, z0, z1))
        out += [self._box("BranchUp", -c - h, -c + h, w, w + self.branch_length, z0, z1),
                self._box("BranchDown", c - h, c + h, w, w + self.branch_length, z0, z1)]
        return out

    # ------------------------------------------------------------------ 암
    @property
    def arm_pivot_st(self) -> Tuple[float, float]:
        """분기 입구의 하류 쪽 모서리 (레일 중심선이 만나는 곳)."""
        return (self.rail_center, self.rail_center)

    @property
    def arm_pivot(self) -> Tuple[float, float, float]:
        x, y = self.world_xy(*self.arm_pivot_st)
        return (x, y, self.belt_z + self.arm_bottom + self.arm_height / 2.0)

    def arm_direction_st(self, angle_deg: float) -> Tuple[float, float]:
        """회전축에서 암 끝을 향하는 방향. 0 도 = 닫힘(레일을 따라 상류로), 열리면 본선 반대편으로 돕니다."""
        a = math.radians(angle_deg)
        return (-math.cos(a), -math.sin(a))

    def arm_yaw_deg(self, angle_deg: float) -> float:
        """암 길이 방향(로컬 +x)의 월드 방위."""
        return self.heading_deg(*self.arm_direction_st(angle_deg))

    def arm_tip_st(self, angle_deg: float) -> Tuple[float, float]:
        (ps, pt), (ds, dt) = self.arm_pivot_st, self.arm_direction_st(angle_deg)
        return (ps + self.arm_length * ds, pt + self.arm_length * dt)

    def arm_clearance(self, angle_deg: float, drum_st, radius: Optional[float] = None) -> float:
        """드럼 옆면과 암 사이의 틈 (m, 음수면 겹침)."""
        (ps, pt), (ts, tt) = self.arm_pivot_st, self.arm_tip_st(angle_deg)
        p, a, b = np.array(drum_st, float), np.array([ps, pt]), np.array([ts, tt])
        u = float(np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0.0, 1.0))
        distance = float(np.linalg.norm(p - (a + u * (b - a))))
        return distance - self.arm_thickness / 2.0 - (self.drum_body_radius if radius is None else radius)

    def arm_throat(self, angle_deg: Optional[float] = None) -> float:
        """열린 암과 분기 입구의 상류 쪽 레일 끝 사이의 틈 (m). 드럼이 이 사이로 분기 벨트에 들어갑니다."""
        angle = self.arm_open_deg if angle_deg is None else angle_deg
        return self.arm_clearance(angle, (-self.half_width, self.rail_inner), radius=0.0)

    @property
    def throat_needed(self) -> float:
        """그 틈을 지나는 데 필요한 폭: 레일에는 바닥 이음부가, 암에는 몸체가 닿습니다."""
        return self.drum_rim_radius + self.drum_body_radius

    # ------------------------------------------------------------------ 빔
    def beams(self) -> Dict[str, Beam]:
        out = {}
        z = self.belt_z + self.beam_height
        reach = self.rail_center + self.rail_thickness / 2.0 + self.beam_post_offset
        for name, along, at in self.beam_gates:
            if along == "main":
                a, b = self.world_xy(at, -reach), self.world_xy(at, reach)
            else:
                a, b = self.world_xy(-reach, self.half_width + at), self.world_xy(reach, self.half_width + at)
            out[name] = Beam(name, along, (a[0], a[1], z), (b[0], b[1], z))
        if self.end_stop is not None:
            at, z = self.end_stop.beam_s, self.belt_z + self.end_stop.beam_height
            a, b = self.world_xy(at, -reach), self.world_xy(at, reach)
            out[END_BEAM] = Beam(END_BEAM, "main", (a[0], a[1], z), (b[0], b[1], z))
        return out

    def beam_blocked_by(self, beam: Beam, drum_xy, radius: Optional[float] = None) -> bool:
        """기하로 본 답: 그 위치에 선 드럼이 빔을 가리는지 (센서 값과 맞춰 볼 때 씁니다)."""
        a, b, p = np.array(beam.emitter[:2]), np.array(beam.receiver[:2]), np.array(drum_xy, float)
        u = float(np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0.0, 1.0))
        return float(np.linalg.norm(p - (a + u * (b - a)))) < (self.drum_body_radius if radius is None else radius)

    # ------------------------------------------------------------------ 구간 끝
    @property
    def spawn_xy(self) -> Tuple[float, float]:
        """본선 시작: 드럼을 올리는 위치."""
        return self.world_xy(-self.upstream, 0.0)

    @property
    def scanner_xy(self) -> Tuple[float, float]:
        return self.world_xy(self.scanner_s, 0.0)

    def exit_route(self, drum_xy, margin: float = 0.0) -> Optional[str]:
        """드럼이 벨트 끝(본선은 픽업 지점, 분기는 굽이 모듈 입구)에 닿았으면 그쪽 경로 이름, 아니면 None."""
        s, t = self.junction_st(drum_xy)
        # 그 벨트의 폭 안에 있을 때만 (이웃 분기 벨트 위의 드럼을 이 분기의 끝으로 보지 않게)
        if t >= self.half_width + self.branch_length - margin and abs(s) <= self.half_width:
            return DIVERT
        if s >= self.downstream - margin and abs(t) <= self.half_width:
            return STRAIGHT
        return None

    def past_junction(self, drum_xy, clearance: float = 0.55) -> Optional[str]:
        """드럼이 분기점을 완전히 벗어났으면(출구 빔에서 clearance 만큼 더 감) 그쪽 경로 이름, 아니면 None."""
        gates = {name: at for name, _, at in self.beam_gates}
        s, t = self.junction_st(drum_xy)
        if t > self.half_width + gates[EXIT_BEAM[DIVERT]] + self.drum_body_radius + clearance:
            return DIVERT
        if s > gates[EXIT_BEAM[STRAIGHT]] + self.drum_body_radius + clearance:
            return STRAIGHT
        return None

    def on_line(self, drum_xy, slack: float = 0.25) -> bool:
        """드럼 중심이 본선이나 분기 벨트의 통로 안에 있는지 (벨트 밖으로 밀려난 드럼을 찾을 때)."""
        s, t = self.junction_st(drum_xy)
        lane = self.rail_inner - self.drum_rim_radius + slack
        on_main = -self.upstream - self.start_overrun <= s <= self.downstream + self.end_overrun and abs(t) <= lane
        on_branch = abs(s) <= lane and 0.0 <= t <= self.half_width + self.branch_length + self.half_width
        near_mouth = abs(s) <= self.half_width + slack and -lane <= t <= self.half_width + slack     # 분기 입구에서 꺾는 중
        return bool(on_main or on_branch or near_mouth)


def _merged(base: Dict, override: Dict) -> Dict:
    """base 에 override 를 덮어쓴 설정 (dict 는 안쪽까지 합칩니다)."""
    out = dict(base)
    for key, value in override.items():
        out[key] = _merged(out[key], value) if isinstance(value, dict) and isinstance(out.get(key), dict) else value
    return out


def _load_one(d: Dict, drum: Dict, fac: Dict, first: bool) -> DiverterSpec:
    conveyors = fac["conveyors"]
    mainline = conveyors["intake_mainline"]
    junction = np.array(mainline[d["junction_key"]], float)
    main = junction - np.array(mainline[d["upstream_key"]], float)
    main /= np.linalg.norm(main)
    waypoints = conveyors[d["branch_key"]]["waypoints_xy"]
    if np.linalg.norm(np.array(waypoints[0], float) - junction) > 1e-6:
        raise ValueError(f"{d['branch_key']} 의 첫 waypoint 가 분기점 {junction.tolist()} 이 아닙니다")
    branch = np.array(waypoints[1], float) - junction
    branch /= np.linalg.norm(branch)
    if abs(float(main @ branch)) > 1e-6:
        raise ValueError("분기 벨트가 본선과 수직이 아닙니다: 이 장치는 직각 분기만 다룹니다")
    line, rail, friction, arm, beams = d["line"], d["rail"], d["friction"], d["arm"], d["beams"]
    belt_width = float(conveyors["belt_width_m"])
    start = np.array(mainline[line["main_start_key"]], float)
    end = np.array(mainline[line["main_end_key"]], float)
    upstream, downstream = float((junction - start) @ main), float((end - junction) @ main)
    for name, point in ((line["main_start_key"], start), (line["main_end_key"], end)):
        offset = point - junction
        if abs(float(offset @ main)) < 1e-6 or np.linalg.norm(offset - (offset @ main) * main) > 1e-6:
            raise ValueError(f"{name} 가 분기점을 지나는 본선 위에 있지 않습니다")
    if upstream <= 0.0 or downstream <= 0.0:
        raise ValueError("본선 시작은 분기점보다 상류, 끝은 하류여야 합니다")
    # 분기 벨트는 waypoints 의 둘째 점보다 앞에서 끝납니다. 기본값은 벨트 폭: 그 점에 놓인 벨트 폭짜리 굽이 모듈의 입구.
    before = float(d.get("branch_end_before_waypoint_m", belt_width))
    branch_length = float(np.linalg.norm(np.array(waypoints[1], float) - junction)) - before
    if branch_length <= 1.0:
        raise ValueError("분기 벨트가 너무 짧습니다")
    scanner_s = float((np.array(mainline[d["upstream_key"]], float) - junction) @ main)
    gates = tuple((str(name), str(g["along"]), float(g["at_m"])) for name, g in beams["gates"].items())
    for name, along, _ in gates:
        if along not in ("main", "branch"):
            raise ValueError(f"빔 {name}: along 은 main 또는 branch 여야 합니다")
    missing = {"entry", *EXIT_BEAM.values()} - {name for name, _, _ in gates}
    if missing:
        raise ValueError(f"빔 설정에 {sorted(missing)} 이 없습니다")
    name = str(d.get("name", "Bypass"))
    route = str(d.get("route", DIVERT))
    if route == STRAIGHT or not name.isidentifier():
        raise ValueError(f"분기점 {name!r}: name 은 prim 이름으로 쓸 수 있어야 하고 route 는 {STRAIGHT!r} 일 수 없습니다")
    spec = DiverterSpec(
        prim_path=str(d["prim_path"]) if first else f"{d['prim_path']}/{name}",
        junction_xy=(float(junction[0]), float(junction[1])),
        main_dir=(float(main[0]), float(main[1])),
        branch_dir=(float(branch[0]), float(branch[1])),
        belt_z=float(conveyors["surface_z_m"]),
        belt_width=belt_width,
        belt_speed=float(conveyors["speed_mps"]),
        upstream=upstream,
        downstream=downstream,
        branch_length=branch_length,
        start_overrun=float(line["start_overrun_m"]),
        end_overrun=float(line["end_overrun_m"]),
        rail_stop=float(line["rail_end_before_main_end_m"]),
        scanner_s=scanner_s,
        belt_thickness=float(line["belt_thickness_m"]),
        rail_inset=float(rail["inset_m"]),
        rail_thickness=float(rail["thickness_m"]),
        rail_height=float(rail["height_m"]),
        friction_belt_static=float(friction["belt_static"]),
        friction_belt_dynamic=float(friction["belt_dynamic"]),
        friction_guide=float(friction["guide"]),
        arm_length=float(arm["length_m"]),
        arm_thickness=float(arm["thickness_m"]),
        arm_height=float(arm["height_m"]),
        arm_bottom=float(arm["bottom_above_belt_m"]),
        arm_open_deg=float(arm["open_angle_deg"]),
        arm_swing_time=float(arm["swing_time_s"]),
        arm_color=tuple(float(v) for v in arm["color_rgb"]),
        beam_height=float(beams["height_above_belt_m"]),
        beam_post_offset=float(beams["post_offset_m"]),
        beam_debounce=float(beams["debounce_s"]),
        beam_gates=gates,
        drum_body_radius=float(drum["body_radius_m"]),
        drum_rim_radius=float(drum["rim_radius_m"]),
        drum_height=float(drum["height_m"]),
        name=name,
        route=route,
        owns_main=first,
        line_path=str(d["prim_path"]),
    )
    if spec.arm_throat() < spec.throat_needed + 0.05:
        raise ValueError(
            f"{name}: 암을 {spec.arm_open_deg:g} 도로 열면 분기 입구 틈이 {spec.arm_throat():.3f} m 라 드럼"
            f"({spec.throat_needed:.3f} m)이 낍니다. open_angle_deg 를 키우세요."
        )
    tip_s, tip_t = spec.arm_tip_st(spec.arm_open_deg)
    if tip_t > -spec.rail_inner + 0.06:
        raise ValueError(f"{name}: 열린 암이 본선 반대편 레일에 닿지 않습니다: 드럼이 암 끝을 돌아 지나갑니다. length_m 을 키우세요.")
    return spec


def load_specs(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None) -> Tuple[DiverterSpec, ...]:
    """라인의 분기점들 (상류부터). 첫째는 설정의 diverter (우회 터널), 그 뒤는 decon_diverter (제염) 입니다.

    첫 분기점이 본선 벨트와 본선 레일을 만들고, 그 레일에서 하류 분기 입구 자리를 비웁니다.
    뒤의 분기점은 자기 분기 벨트 · 레일 · 암 · 광전 센서만 가집니다 (prim 은 <라인>/<name> 아래).
    """
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    first = _load_one(cfg["diverter"], cfg["drum"], fac, True)
    specs, gaps = [first], []
    for key in ("decon_diverter",):
        if not cfg.get(key):
            continue
        spec = _load_one(_merged(cfg["diverter"], cfg[key]), cfg["drum"], fac, False)
        s, t = first.junction_st(spec.junction_xy)
        previous = specs[-1].junction_st(spec.junction_xy)[0]
        if abs(t) > 1e-6 or float(np.dot(spec.branch_dir, first.branch_dir)) < 0.999:
            raise ValueError(f"{spec.name}: 분기점이 본선 위에 있고 첫 분기와 같은 쪽으로 갈라져야 합니다")
        if spec.name in {x.name for x in specs} or spec.route in {x.route for x in specs}:
            raise ValueError(f"{spec.name}: name 과 route 는 분기점마다 달라야 합니다")
        gates = {name: at for name, _, at in spec.beam_gates}
        last = {name: at for name, _, at in specs[-1].beam_gates}
        # 앞 분기점의 본선 출구 빔이 가려질 때 이 분기점의 경로를 넘겨받으므로, 그 빔이 이 분기점의 입구 빔보다 상류여야 합니다.
        if previous + gates["entry"] < last[EXIT_BEAM[STRAIGHT]] + 0.10:
            raise ValueError(f"{spec.name}: 입구 빔이 앞 분기점의 본선 출구 빔보다 0.10 m 이상 하류에 있어야 합니다")
        if previous + spec.arm_pivot_st[0] - spec.arm_length < spec.half_width + 0.10:      # 닫힌 암의 끝이 앞 분기 입구보다 하류
            raise ValueError(f"{spec.name}: 앞 분기점과 너무 가까워 닫힌 암이 앞 분기 입구에 걸칩니다")
        gaps.append((s - spec.half_width, s + spec.half_width))
        specs.append(spec)
    if gaps:
        specs[0] = replace(first, near_rail_gaps=tuple(gaps))
    end = cfg["diverter"].get("end_stop") or {}
    if end.get("enabled", False):
        specs[0] = replace(specs[0], end_stop=_end_stop(end, specs))
    return tuple(specs)


def load_facility_overrides(config_path: Optional[Path] = None) -> Tuple[str, ...]:
    """시설 USD 의 prim 중 이 라인의 USD 에서 끄는 경로들 (설정의 facility_overrides.deactivate)."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    paths = tuple(str(p) for p in (cfg.get("facility_overrides") or {}).get("deactivate") or ())
    for path in paths:
        if not path.startswith("/") or path.rstrip("/") != path or "//" in path:
            raise ValueError(f"facility_overrides.deactivate: prim 경로가 아닙니다: {path!r}")
    return paths


def stop_distance_m(spec: DiverterSpec, stop_time: float) -> float:
    """끝 빔에 드럼 앞쪽이 닿은 뒤 멈출 때까지 가는 거리: 빔 값이 확정될 때까지(debounce) + 벨트가 서는 동안."""
    return spec.belt_speed * (spec.beam_debounce + stop_time / 2.0)


def _end_stop(d: Dict, specs: Sequence[DiverterSpec]) -> EndStop:
    first, last = specs[0], specs[-1]
    gates = {name: at for name, _, at in last.beam_gates}
    seam = first.junction_st(last.junction_xy)[0] + gates[EXIT_BEAM[STRAIGHT]]
    stop_time, start_time = float(d["stop_time_s"]), float(d["start_time_s"])
    if stop_time <= 0.0 or start_time <= 0.0 or float(d["restart_delay_s"]) < 0.0 or float(d["takeaway_after_s"]) < 0.0:
        raise ValueError("end_stop: stop_time_s, start_time_s 는 0 보다 크고 restart_delay_s, takeaway_after_s 는 0 이상이어야 합니다")
    if first.belt_speed / stop_time > 0.5 * first.friction_belt_dynamic * 9.81:
        raise ValueError("end_stop: stop_time_s 가 너무 짧아 드럼이 벨트 위에서 미끄러집니다")
    stop_center = first.downstream + float(d.get("stop_offset_m", 0.0))
    # 드럼 앞쪽(몸통 반지름)이 빔에 닿고 stop_distance 만큼 더 가서 멈춥니다.
    beam_s = stop_center + first.drum_body_radius - stop_distance_m(first, stop_time)
    if stop_center + first.drum_rim_radius > first.downstream + first.end_overrun:
        raise ValueError("end_stop: 멈춘 드럼이 벨트 끝 밖으로 나갑니다. stop_offset_m 을 줄이세요")
    guard = float(d["entry_guard_m"])
    if guard < stop_distance_m(first, stop_time) + 0.05:
        raise ValueError("end_stop: entry_guard_m 은 본선 벨트가 서는 거리보다 0.05 m 이상 커야 합니다")
    if beam_s - seam < 2.0 * first.drum_body_radius + guard + 0.5:
        raise ValueError("end_stop: 끝 구간 벨트가 너무 짧습니다")
    return EndStop(seam=float(seam), entry_junction=last.name, entry_beam=EXIT_BEAM[STRAIGHT], beam_s=float(beam_s),
                   beam_height=float(d["height_above_belt_m"]), stop_center=float(stop_center), stop_time=stop_time,
                   start_time=start_time, restart_delay=float(d["restart_delay_s"]), entry_guard=guard,
                   takeaway_after=float(d["takeaway_after_s"]))


def load_spec(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None) -> DiverterSpec:
    """라인의 첫 분기점 (우회 터널). 본선 벨트와 본선 레일, 투입 위치, 스캐너 위치는 이 분기점 기준입니다."""
    return load_specs(config_path, facility_config_path)[0]


def line_exit(specs: Sequence[DiverterSpec], drum_xy, margin: float = 0.0) -> Optional[str]:
    """드럼이 라인의 어느 끝에 닿았는지: 분기 벨트 끝이면 그 분기의 route, 본선 끝이면 STRAIGHT, 아니면 None."""
    for spec in specs:
        local = spec.exit_route(drum_xy, margin)
        if local == DIVERT:
            return spec.route
        if local == STRAIGHT:
            return STRAIGHT
    return None


def line_contains(specs: Sequence[DiverterSpec], drum_xy, slack: float = 0.25) -> bool:
    """드럼 중심이 본선이나 어느 분기 벨트의 통로 안에 있는지."""
    return any(spec.on_line(drum_xy, slack) for spec in specs)


# ---------------------------------------------------------------------------------------- 통과 판정
class BeamGate:
    """광전 센서 하나. 빔이 가려졌다가 다시 들어오면 드럼 하나가 지나간 것입니다.

    update(t, blocked) 에 매 스텝 센서 값을 넣으면 그 스텝에 일어난 일을 돌려줍니다:
      "blocked"  드럼 앞쪽이 빔에 닿음        "cleared"  드럼 뒤쪽이 빔을 벗어남 (= 통과 완료)      None  변화 없음
    debounce 초보다 짧게 바뀌었다 돌아온 값은 무시합니다. 그래서 알림은 실제 변화보다 debounce 만큼 늦습니다.
    """

    def __init__(self, name: str, debounce: float = 0.0):
        self.name = name
        self.debounce = float(debounce)
        self.occupied = False               # 지금 드럼이 빔을 가리고 있는지 (debounce 를 거친 값)
        self.passed = 0                     # 지나간 드럼 수
        self.blocked_at: Optional[float] = None
        self.passes: List[Tuple[float, float]] = []     # (가려진 시각, 풀린 시각)
        self._candidate: Optional[bool] = None
        self._since = 0.0

    def update(self, t: float, blocked: bool) -> Optional[str]:
        blocked = bool(blocked)
        if blocked == self.occupied:
            self._candidate = None
            return None
        if self._candidate != blocked:
            self._candidate, self._since = blocked, float(t)
        if t - self._since < self.debounce - 1e-9:
            return None
        self._candidate = None
        self.occupied = blocked
        if blocked:
            self.blocked_at = self._since
            return "blocked"
        self.passed += 1
        self.passes.append((float(self.blocked_at if self.blocked_at is not None else self._since), self._since))
        return "cleared"


# ---------------------------------------------------------------------------------------- 암 제어
@dataclass
class DrumPass:
    """분기점을 지나는 드럼 하나의 기록."""
    index: int
    route: str                              # 요청된 경로
    routed: bool                            # False = 경로 요청 없이 들어와서 기본값(straight)을 씀
    entered_at: float
    exited_at: Optional[float] = None
    exited_via: Optional[str] = None        # 실제로 지나간 쪽
    arm_ready: Optional[bool] = None        # 드럼이 암 자리에 닿기 전에 암이 제자리에 갔는지 (입구 빔이 풀릴 때 확인)

    @property
    def ok(self) -> bool:
        return self.exited_via == self.route


@dataclass
class DiverterController:
    """빔 세 개와 경로 요청으로 스윙 암의 목표 각도를 정합니다.

      request(route)                 다음에 들어올 드럼의 경로를 줄 세웁니다 (검사 결과가 나올 때마다 호출)
      update(t, dt, blocked)         매 스텝: {빔 이름: 가려짐} -> 암 각도 (도)

    규칙
      입구 빔이 가려짐   -> 줄의 맨 앞 경로를 꺼내 암 목표를 맞춥니다 (요청이 없으면 straight)
      출구 빔이 풀림     -> 그 드럼은 지나갔습니다. 분기점이 비면 암을 닫습니다.
    앞 드럼이 아직 분기점에 있는데 다음 드럼이 입구 빔에 닿으면 spacing_violations 에 적습니다. 이때 두 드럼의
    경로가 다르면 암을 바꾸지 않습니다 (앞 드럼을 치지 않도록). 드럼 간격을 벌려야 합니다.
    """
    spec: DiverterSpec
    angle: float = 0.0
    target: float = 0.0
    queue: List[str] = field(default_factory=list)
    in_junction: List[DrumPass] = field(default_factory=list)
    done: List[DrumPass] = field(default_factory=list)
    spacing_violations: int = 0
    events: List[Tuple[float, str, str]] = field(default_factory=list)      # (시각, 빔, 일어난 일)

    def __post_init__(self):
        self.gates = {name: BeamGate(name, self.spec.beam_debounce) for name, _, _ in self.spec.beam_gates}
        self._count = 0

    def request(self, route: str) -> None:
        if route not in ROUTES:
            raise ValueError(f"모르는 경로 {route!r}; {ROUTES} 중에서 고르세요")
        self.queue.append(route)

    @property
    def arm_rate(self) -> float:
        return self.spec.arm_open_deg / self.spec.arm_swing_time

    def _angle_for(self, route: str) -> float:
        return self.spec.arm_open_deg if route == DIVERT else 0.0

    def update(self, t: float, dt: float, blocked: Dict[str, bool]) -> float:
        for name, gate in self.gates.items():
            event = gate.update(t, blocked.get(name, False))
            if event is None:
                continue
            self.events.append((float(t), name, event))
            if name == "entry" and event == "blocked":
                routed = bool(self.queue)
                route = self.queue.pop(0) if routed else STRAIGHT
                self._count += 1
                record = DrumPass(self._count, route, routed, float(t))
                if self.in_junction:
                    self.spacing_violations += 1
                if not self.in_junction or self.in_junction[-1].route == route:
                    self.target = self._angle_for(route)
                self.in_junction.append(record)
            elif name == "entry" and event == "cleared":
                waiting = [d for d in self.in_junction if d.arm_ready is None]
                if waiting:
                    waiting[0].arm_ready = abs(self.angle - self._angle_for(waiting[0].route)) < 0.5
            elif event == "cleared" and name in EXIT_BEAM.values() and self.in_junction:
                record = self.in_junction.pop(0)
                record.exited_at, record.exited_via = float(t), next(r for r, b in EXIT_BEAM.items() if b == name)
                self.done.append(record)
                self.target = self._angle_for(self.in_junction[0].route) if self.in_junction else 0.0
        step = self.arm_rate * max(0.0, float(dt))
        self.angle += float(np.clip(self.target - self.angle, -step, step))
        return self.angle

    def summary(self) -> Dict:
        return dict(
            entered=self.gates["entry"].passed + int(self.gates["entry"].occupied),
            passed={name: gate.passed for name, gate in self.gates.items()},
            drums=[dict(index=d.index, route=d.route, routed=d.routed, exited_via=d.exited_via, ok=d.ok,
                        arm_ready=d.arm_ready, entered_at=round(d.entered_at, 3),
                        exited_at=None if d.exited_at is None else round(d.exited_at, 3)) for d in self.done],
            still_in_junction=[d.index for d in self.in_junction],
            spacing_violations=self.spacing_violations,
        )


# ---------------------------------------------------------------------------------------- 라인 제어
@dataclass
class LinePass:
    """라인을 지나는 드럼 하나의 기록 (분기점들을 거치며 채워집니다)."""
    index: int
    route: str                              # 요청된 라인 경로 (STRAIGHT | 어느 분기점의 route)
    routed: bool                            # False = 경로 요청 없이 들어옴 (STRAIGHT 로 보냄)
    exited_via: Optional[str] = None        # 실제로 나간 쪽 (출구 빔으로 확인)
    arm_ready: Optional[bool] = None        # 거친 분기점마다 드럼이 닿기 전에 암이 제자리에 있었는지
    exited_at: Optional[float] = None
    junctions: List[Tuple[str, DrumPass]] = field(default_factory=list)     # (분기점 이름, 그 분기점의 기록)

    @property
    def ok(self) -> bool:
        return self.exited_via == self.route


class LineController:
    """분기점을 상류부터 이어 놓은 라인의 제어기. 분기점마다 DiverterController 가 하나씩 있습니다.

      index = request(route)         게이트 판정이 나올 때마다: 다음에 들어올 드럼의 라인 경로를 줄 세웁니다
      angles = update(t, dt, blocked)  매 스텝: {분기점 이름: {빔 이름: 가려짐}} -> {분기점 이름: 암 각도}

    드럼의 경로는 광전 센서를 따라 넘어갑니다: 첫 분기점은 request 한 순서대로 받고, 다음 분기점은 앞 분기점의
    본선 출구 빔이 가려질 때 (= 그 드럼이 앞 분기에서 빠지지 않고 본선으로 계속 올 때) 그 드럼의 경로를 받습니다.
    그래서 앞 분기에서 빠진 드럼은 뒤 분기점의 줄에 서지 않습니다.
    """

    def __init__(self, specs: Sequence[DiverterSpec]):
        self.specs = tuple(specs)
        if not self.specs:
            raise ValueError("분기점이 하나는 있어야 합니다")
        self.controllers = [DiverterController(spec) for spec in self.specs]
        self.routes = (STRAIGHT,) + tuple(spec.route for spec in self.specs)
        self.done: List[LinePass] = []
        self._count = 0
        self._arriving: List[List[LinePass]] = [[] for _ in self.specs]     # 분기점마다: 올 순서대로
        self._inside: List[Dict[int, LinePass]] = [{} for _ in self.specs]  # 분기점마다: {그 분기점의 기록 번호: 드럼}
        self._forwarded: List[set] = [set() for _ in self.specs]

    def _local(self, k: int, route: str) -> str:
        return DIVERT if route == self.specs[k].route else STRAIGHT

    def request(self, route: str) -> int:
        if route not in self.routes:
            raise ValueError(f"모르는 경로 {route!r}; {self.routes} 중에서 고르세요")
        self._count += 1
        record = LinePass(self._count, route, True)
        self._arriving[0].append(record)
        self.controllers[0].request(self._local(0, route))
        return record.index

    def _finish(self, record: LinePass, via: str, t: float) -> None:
        record.exited_via, record.exited_at = via, float(t)
        record.arm_ready = all(junction.arm_ready is True for _, junction in record.junctions)
        self.done.append(record)

    def update(self, t: float, dt: float, blocked: Dict[str, Dict[str, bool]]) -> Dict[str, float]:
        angles = {}
        last = len(self.specs) - 1
        for k, (spec, controller) in enumerate(zip(self.specs, self.controllers)):
            entered, events, finished = controller._count, len(controller.events), len(controller.done)
            angles[spec.name] = controller.update(t, dt, blocked.get(spec.name, {}))
            for junction in controller.in_junction[len(controller.in_junction) - (controller._count - entered):]:
                # 이 분기점의 입구 빔에 새로 닿은 드럼
                if junction.routed and self._arriving[k]:
                    record = self._arriving[k].pop(0)
                else:                                           # 경로를 받지 못하고 들어옴
                    self._count += 1
                    record = LinePass(self._count, STRAIGHT, False)
                record.junctions.append((spec.name, junction))
                self._inside[k][junction.index] = record
            for _, name, event in controller.events[events:]:
                if k < last and name == EXIT_BEAM[STRAIGHT] and event == "blocked":
                    # 본선으로 계속 가는 드럼: 다음 분기점에 경로를 넘깁니다 (다음 분기점의 입구 빔보다 먼저 가려집니다).
                    waiting = [j for j in controller.in_junction if j.index not in self._forwarded[k]]
                    junction = next((j for j in waiting if j.route == STRAIGHT), waiting[0] if waiting else None)
                    if junction is None:
                        continue
                    self._forwarded[k].add(junction.index)
                    record = self._inside[k].get(junction.index)
                    if record is not None:
                        self._arriving[k + 1].append(record)
                        self.controllers[k + 1].request(self._local(k + 1, record.route))
            for junction in controller.done[finished:]:
                record = self._inside[k].pop(junction.index, None)
                self._forwarded[k].discard(junction.index)
                if record is None:
                    continue
                if junction.exited_via == DIVERT:
                    self._finish(record, spec.route, t)
                elif k == last:
                    self._finish(record, STRAIGHT, t)
        return angles

    @property
    def spacing_violations(self) -> int:
        return sum(controller.spacing_violations for controller in self.controllers)

    def summary(self) -> Dict:
        return dict(
            junctions={spec.name: controller.summary() for spec, controller in zip(self.specs, self.controllers)},
            passed={spec.name: {name: gate.passed for name, gate in controller.gates.items()}
                    for spec, controller in zip(self.specs, self.controllers)},
            drums=[dict(index=d.index, route=d.route, routed=d.routed, exited_via=d.exited_via, ok=d.ok, arm_ready=d.arm_ready,
                        exited_at=None if d.exited_at is None else round(d.exited_at, 3)) for d in self.done],
            spacing_violations=self.spacing_violations,
            arm_angle_deg={spec.name: round(controller.angle, 2) for spec, controller in zip(self.specs, self.controllers)},
        )


class OutfeedController:
    """끝 구간 정지 제어. 매 스텝 update() 에 두 빔의 값을 넣으면 (끝 구간 벨트, 본선 벨트)의 속도 비율(0 ~ 1)을 돌려줍니다.

      끝 빔이 가려짐            끝 구간 벨트를 stop_time 동안 줄여 세웁니다 (드럼 중심이 픽업 지점에 멈춤)
      끝 빔이 풀림              restart_delay 뒤에 start_time 동안 올려 다시 돌립니다
      끝 구간을 세우는 동안     입구 빔(마지막 분기점의 본선 출구 빔)이 가려져 있거나, 막 올라온 드럼이 입구에서
                                entry_guard 만큼 가지 못했으면 본선 벨트도 함께 세웁니다. 그래서 선 벨트 위로 드럼이
                                밀려 올라가지 않고, 뒤 드럼이 앞 드럼에 닿지 않습니다 (본선 위의 드럼들은 간격 그대로 섬).
    """

    def __init__(self, spec: DiverterSpec):
        if spec.end_stop is None:
            raise ValueError("끝 구간 정지가 꺼져 있습니다 (diverter.yaml 의 end_stop.enabled)")
        self.spec, self.config = spec, spec.end_stop
        self.end = BeamGate(END_BEAM, spec.beam_debounce)
        self.entry = BeamGate("outfeed_entry", spec.beam_debounce)
        self.outfeed = 1.0                      # 끝 구간 벨트 속도 비율
        self.main = 1.0                         # 본선 벨트 속도 비율
        self.stops = 0                          # 끝 빔에 걸려 세운 횟수
        self.main_holds = 0                     # 본선 벨트까지 세운 횟수
        self.main_held_s = 0.0                  # 본선 벨트를 세우려 한 시간의 합
        self.holding_since: Optional[float] = None      # 끝 구간 벨트가 완전히 선 시각 (돌고 있으면 None)
        self.log: List[Tuple[float, Optional[float]]] = []     # (선 시각, 다시 돌리기 시작한 시각)
        self._release_at: Optional[float] = None
        self._since_entry = float("inf")        # 마지막 드럼이 입구 빔을 벗어난 뒤 끝 구간 벨트가 간 거리
        self._main_wanted = True

    @property
    def stop_wanted(self) -> bool:
        return self.end.occupied or self._release_at is not None

    def update(self, t: float, dt: float, end_blocked: bool, entry_blocked: bool) -> Tuple[float, float]:
        dt = max(0.0, float(dt))
        event = self.end.update(t, end_blocked)
        if event == "blocked":
            self.stops += 1
            self._release_at = None
        elif event == "cleared":
            self._release_at = float(t) + self.config.restart_delay
        if self._release_at is not None and (self.end.occupied or t >= self._release_at - 1e-9):
            self._release_at = None
        if self.entry.update(t, entry_blocked) == "cleared":
            self._since_entry = 0.0
        stop = self.stop_wanted
        hold_main = stop and (self.entry.occupied or self._since_entry < self.config.entry_guard)
        if hold_main and self._main_wanted:
            self.main_holds += 1
        if hold_main:
            self.main_held_s += dt
        self._main_wanted = not hold_main
        down, up = dt / self.config.stop_time, dt / self.config.start_time
        was_stopped = self.outfeed <= 0.0
        self.outfeed = max(0.0, self.outfeed - down) if stop else min(1.0, self.outfeed + up)
        self.main = max(0.0, self.main - down) if hold_main else min(1.0, self.main + up)
        self._since_entry += self.spec.belt_speed * self.outfeed * dt
        if self.outfeed <= 0.0 and not was_stopped:
            self.holding_since = float(t)
            self.log.append((float(t), None))
        elif self.outfeed > 0.0 and was_stopped and self.holding_since is not None:
            self.log[-1] = (self.log[-1][0], float(t))
            self.holding_since = None
        return self.outfeed, self.main

    def summary(self) -> Dict:
        waits = [b - a for a, b in self.log if b is not None]
        return dict(stops=self.stops, taken=self.end.passed, main_holds=self.main_holds, main_held_s=round(self.main_held_s, 2),
                    stopped_s=round(sum(waits), 2), outfeed_speed=round(self.outfeed, 3), main_speed=round(self.main, 3))


def min_spacing_m(spec: DiverterSpec) -> float:
    """드럼 중심 사이에 필요한 최소 간격: 앞 드럼이 가장 먼 출구 빔을 벗어나고 암이 돌아올 때까지 뒤 드럼이 입구 빔에 닿지 않아야 합니다."""
    gates = {name: (along, at) for name, along, at in spec.beam_gates}
    entry = gates["entry"][1]
    # 입구 빔에서 각 출구 빔까지 드럼 중심이 가는 거리 (분기 쪽은 본선 축에서 꺾어 들어감)
    to_main = gates["main_exit"][1] - entry
    to_branch = -entry + spec.half_width + gates["branch_exit"][1]
    return max(to_main, to_branch) + 2.0 * spec.drum_body_radius + spec.belt_speed * spec.arm_swing_time
