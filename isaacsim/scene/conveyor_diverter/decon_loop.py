"""제염 루프: 둘째 분기(제염)로 빠진 드럼을 제염 부스 세척대로 보내 씻고 선량을 다시 재서, 한도 이상이면
우회 터널(재포장 -> ARM #2)로, 아래면 본선(ARM #1 팔레트)으로 돌려보냅니다.

pxr · Isaac Sim 없이 import 할 수 있습니다 (numpy, PyYAML 만 사용). 스테이지에 만드는 쪽은 decon_loop_usd.py,
재생 중에 드럼을 받아 벨트를 돌리는 쪽은 decon_runtime.py.

  load_decon(specs, tunnel)        설정(config/decon.yaml) + 시설 설정 -> DeconSpec (월드 좌표의 벨트 · 모듈 · 셔터)
  with_merges(specs, tunnel, spec) 본선 · 터널에 합류 모듈 자리를 비운 spec 들 (USD 를 만들 때: 레일 틈, 벨트 충돌체 틈)
  DeconController                  드럼 위치 -> 벨트 · 모듈의 방향과 속도 비율, 셔터 열림, 드럼 단계
  remeasure(...)                   세척 뒤 다시 잰 선량과 합격 여부

벨트(Lane)는 곧은 벨트, 모듈(Module)은 벨트 폭짜리 정사각 벨트입니다. 모듈은 드럼이 들어오면 가운데에 세우고 (드럼 위치로
감속을 시작), 선 뒤에 표면 속도의 방향을 바꿔 내보냅니다. 합류 모듈(MainMerge, TunnelMerge)은 평소에는 놓인 벨트
(본선 끝 구간, 터널 동쪽 벨트)와 같은 방향 · 속도로 돌고, 합류할 때만 들어오는 방향으로 돕니다.
"""
from __future__ import annotations

from dataclasses import dataclass, field, replace
import math
from pathlib import Path
import random
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from .diverter import DECON, FACILITY_CONFIG, OUTFEED_BELT, DiverterSpec

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "decon.yaml"

INTAKE, EAST, RETURN, FAIL_CHUTE = "Intake", "East", "Return", "FailChute"
WASH, TURN, MAIN_MERGE, TUNNEL_MERGE = "Wash", "Turn", "MainMerge", "TunnelMerge"
LANES = (INTAKE, EAST, RETURN, FAIL_CHUTE)
MODULES = (WASH, TURN, MAIN_MERGE, TUNNEL_MERGE)
PASS, FAIL = "pass", "fail"
WINDOW_SIDE_M = 0.6         # 합류 자리 앞뒤를 볼 때 벨트 폭 밖으로 더 보는 폭 (굽이 · 분기 입구에서 꺾는 드럼까지)


def _unit(v) -> Tuple[float, float]:
    v = np.asarray(v, float)
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        raise ValueError("길이가 0 인 방향입니다")
    return (float(v[0] / n), float(v[1] / n))


def _heading(d) -> float:
    return math.degrees(math.atan2(float(d[1]), float(d[0])))


@dataclass(frozen=True)
class Lane:
    """곧은 벨트 하나: start 에서 end 로 실어 나릅니다."""
    name: str
    start: Tuple[float, float]
    end: Tuple[float, float]

    @property
    def direction(self) -> Tuple[float, float]:
        return _unit(np.subtract(self.end, self.start))

    @property
    def left(self) -> Tuple[float, float]:
        d = self.direction
        return (-d[1], d[0])

    @property
    def length(self) -> float:
        return float(np.linalg.norm(np.subtract(self.end, self.start)))

    @property
    def heading_deg(self) -> float:
        return _heading(self.direction)

    def along(self, xy) -> float:
        return float(np.dot(np.subtract(xy[:2], self.start), self.direction))

    def lateral(self, xy) -> float:
        return float(np.dot(np.subtract(xy[:2], self.start), self.left))

    def point(self, p: float, q: float = 0.0) -> Tuple[float, float]:
        d, l = self.direction, self.left
        return (self.start[0] + p * d[0] + q * l[0], self.start[1] + p * d[1] + q * l[1])


@dataclass(frozen=True)
class Module:
    """벨트 폭짜리 정사각 모듈. in_dir 로 들어온 드럼을 가운데에 세우고 exits 의 한 방향으로 내보냅니다.
    host 가 있으면 (본선 · 터널 위의 합류 모듈) 평소에는 host_dir 로 host 벨트와 같이 돕니다."""
    name: str
    center: Tuple[float, float]
    in_dir: Tuple[float, float]
    exits: Tuple[Tuple[str, Tuple[float, float]], ...]
    host: Optional[str] = None              # "main" | "tunnel"
    host_dir: Optional[Tuple[float, float]] = None

    def exit_dir(self, name: str) -> Tuple[float, float]:
        return dict(self.exits)[name]

    @property
    def idle_dir(self) -> Tuple[float, float]:
        return self.host_dir if self.host_dir is not None else self.in_dir

    def progress(self, xy, direction=None) -> float:
        """가운데에서 direction(기본 in_dir) 쪽으로 잰 드럼 중심의 거리 (음수 = 아직 가운데 전)."""
        d = self.in_dir if direction is None else direction
        return float(np.dot(np.subtract(xy[:2], self.center), d))

    def offset(self, xy, direction) -> float:
        d = direction
        return float(np.dot(np.subtract(xy[:2], self.center), (-d[1], d[0])))


@dataclass(frozen=True)
class Shutter:
    name: str
    prim_path: str                          # 시설 USD 의 셔터 (그 아래 ShutterLeaf 를 올림)
    lane: str                               # 셔터가 걸친 벨트
    center: Tuple[float, float]
    height: float
    speed: float
    outcome: Optional[str] = None           # 있으면 이 결과(pass | fail)가 난 드럼에만 엶 (불합격 벨트 셔터: 씻는 동안은 닫힘)
    z_base: float = 0.65                    # 셔터 판 아래 끝 (닫힌 자리)
    thickness: float = 0.10
    width: float = 1.05


@dataclass(frozen=True)
class FailPassage:
    """불합격 벨트가 부스 남쪽 벽 · 우회 터널 북쪽 차폐벽을 지나는 자리 (시설 그림을 이 USD 에서 끄고 구멍 낸 그림으로 바꿈)."""
    booth_wall: str                         # 부스 남쪽 벽 prim (끄고 개구부 + 인방으로 다시 그림)
    half_width: float                       # 벽 개구부 반폭
    lintel_z: float                         # 벽 개구부 위 인방 아래 끝
    cuts: Tuple[Tuple[str, float], ...]     # (prim, 반폭): 터널 북쪽 차폐벽 · 레일을 불합격 벨트 자리만큼 자름
    plug_beside: Optional[str] = None       # 시설의 불합격 직행 개구부 인방 (그 아래 빈 자리를 벽으로 막음)
    plug_top_z: float = 0.65


@dataclass(frozen=True)
class DeconSpec:
    prim_path: str                          # <반입 라인>/DeconLoop
    branch_prim_path: str                   # 제염 분기점 prim (그 아래 Belts/Branch 를 함께 세움)
    belt_z: float
    belt_width: float
    belt_speed: float
    belt_thickness: float
    rail_inset: float
    rail_thickness: float
    rail_height: float
    friction_belt_static: float
    friction_belt_dynamic: float
    friction_guide: float
    drum_body_radius: float
    drum_rim_radius: float
    lanes: Tuple[Lane, ...]
    modules: Tuple[Module, ...]
    shutters: Tuple[Shutter, ...]
    stop_time: float
    start_time: float
    hold_gap: float
    window_up: float
    window_down: float
    shutter_open_before: float
    shutter_close_after: float
    wash_s: float
    measure_s: float
    residual_ratio: float
    force_fail: Tuple[int, ...] = ()
    deactivate: Tuple[str, ...] = ()
    draw_fail_chute: bool = True
    booth_south_y: Optional[float] = None   # 부스 남쪽 벽 (불합격 벨트 셔터 자리)
    booth_north_y: Optional[float] = None   # 부스 북쪽 벽 (시설 벨트 그림이 여기서 끝남: 안쪽 벨트는 이 루프가 그림)
    draw_booth: bool = True                 # 부스 안 벨트 · 세척대 · 통과 모듈과 불합격 벨트를 보이게 그릴지
    fail_passage: Optional[FailPassage] = None

    # ------------------------------------------------------------------ 치수
    @property
    def half_width(self) -> float:
        return self.belt_width / 2.0

    @property
    def rail_center(self) -> float:
        return self.half_width - self.rail_inset

    @property
    def rail_inner(self) -> float:
        return self.rail_center - self.rail_thickness / 2.0

    @property
    def stop_lead(self) -> float:
        """벨트가 stop_time 동안 고르게 줄어 설 때 드럼이 더 가는 거리."""
        return self.belt_speed * self.stop_time / 2.0

    def lane(self, name: str) -> Lane:
        return next(lane for lane in self.lanes if lane.name == name)

    def module(self, name: str) -> Module:
        return next(m for m in self.modules if m.name == name)

    def hold_point(self, lane: str) -> float:
        """붙잡힐 드럼이 감속을 시작하는 드럼 중심의 위치 (그 벨트 시작부터 잰 거리): 앞면이 다음 모듈 hold_gap 앞에 섬."""
        return self.lane(lane).length - self.drum_rim_radius - self.hold_gap - self.stop_lead

    # ------------------------------------------------------------------ 형상
    def lane_box(self, lane: Lane) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], float]:
        """벨트 충돌 상자 (중심, 크기, yaw). 윗면이 벨트 높이."""
        cx, cy = lane.point(lane.length / 2.0)
        return ((cx, cy, self.belt_z - self.belt_thickness / 2.0), (lane.length, self.belt_width, self.belt_thickness),
                lane.heading_deg)

    def module_box(self, module: Module) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], float]:
        cx, cy = module.center
        return ((cx, cy, self.belt_z - self.belt_thickness / 2.0), (self.belt_width, self.belt_width, self.belt_thickness), 0.0)

    def rails(self) -> List[Tuple[str, Tuple[float, float, float], Tuple[float, float, float], float]]:
        """레일 충돌체 [(이름, 중심, 크기, yaw)]: 벨트 양쪽, 모듈의 막힌 면 (들어오는 면과 나가는 면은 엶)."""
        c, h, w = self.rail_center, self.rail_thickness / 2.0, self.half_width
        z0, z1 = self.belt_z + 0.01, self.belt_z + 0.01 + self.rail_height
        zc, zh = (z0 + z1) / 2.0, z1 - z0
        out = []
        for lane in self.lanes:
            if lane.length <= 1e-6:
                continue
            for side, q in (("L", c), ("R", -c)):
                x, y = lane.point(lane.length / 2.0, q)
                out.append((f"{lane.name}{side}", (x, y, zc), (lane.length, 2.0 * h, zh), lane.heading_deg))
        for module in self.modules:
            if module.host is not None:                  # 본선 · 터널 위: 그쪽 레일 (합류하는 면만 비움)
                continue
            open_dirs = [tuple(-v for v in module.in_dir)] + [d for _, d in module.exits]
            for k, side in enumerate(((1.0, 0.0), (0.0, 1.0), (-1.0, 0.0), (0.0, -1.0))):
                if any(abs(side[0] - d[0]) < 1e-6 and abs(side[1] - d[1]) < 1e-6 for d in open_dirs):
                    continue
                x, y = module.center[0] + c * side[0], module.center[1] + c * side[1]
                out.append((f"{module.name}Side{k}", (x, y, zc), (2.0 * w, 2.0 * h, zh), _heading((-side[1], side[0]))))
        return out

    # ------------------------------------------------------------------ 드럼 위치
    def lane_of(self, xy, slack: float = 0.05) -> Optional[str]:
        for lane in self.lanes:
            p, q = lane.along(xy), lane.lateral(xy)
            if -slack <= p <= lane.length + slack and abs(q) <= self.half_width + slack:
                return lane.name
        return None

    def in_module(self, name: str, xy, slack: float = 0.0) -> bool:
        m = self.module(name)
        return abs(xy[0] - m.center[0]) <= self.half_width + slack and abs(xy[1] - m.center[1]) <= self.half_width + slack

    def contains(self, xy, slack: float = 0.25) -> bool:
        """드럼 중심이 루프의 벨트나 모듈 위에 있는지 (벨트 밖으로 밀려난 드럼을 찾을 때)."""
        lane_ok = any(-slack <= lane.along(xy) <= lane.length + slack
                      and abs(lane.lateral(xy)) <= self.rail_inner - self.drum_rim_radius + slack for lane in self.lanes)
        return lane_ok or any(self.in_module(m.name, xy, slack) for m in self.modules)


# ---------------------------------------------------------------------------------------- 설정 읽기
def decon_prim_path(line_prim_path: str, config_path: Optional[Path] = None) -> str:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["decon"]
    return f"{line_prim_path}/{cfg['prim_name']}"


def load_decon(specs: Sequence[DiverterSpec], tunnel, config_path: Optional[Path] = None,
               facility_config_path: Optional[Path] = None) -> DeconSpec:
    """라인의 분기점들(첫째 = 우회 터널, 제염 분기 포함)과 우회 터널 형상으로 루프의 월드 형상을 만듭니다."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["decon"]
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    first = specs[0]
    decon = next((s for s in specs if s.route == DECON), None)
    if decon is None:
        raise ValueError("제염 분기(decon_diverter)가 diverter.yaml 에 없습니다")
    if tunnel is None:
        raise ValueError("제염 루프의 불합격 드럼은 우회 터널로 갑니다: 재포장 라인(--repack)이 있어야 합니다")
    w = decon.half_width
    booth = fac["enclosures"]["decon_booth"]
    wash_c = tuple(float(v) for v in booth["turntable_xy"])
    turn_c = tuple(float(v) for v in booth["popup_diverter_xy"])
    merge_c = tuple(float(v) for v in fac["conveyors"]["intake_mainline"]["return_merge_xy"])
    branch_end = tuple(float(v) for v in np.add(decon.junction_xy, (w + decon.branch_length) * np.array(decon.branch_dir)))
    down = decon.branch_dir                                         # 제염 분기 벨트 방향 (부스 쪽)
    east = _unit(np.subtract(turn_c, wash_c))
    up = (-down[0], -down[1])
    # 세척대는 분기 벨트의 축 위에, 통과 모듈은 그 옆에, 합류 자리는 통과 모듈에서 본선 쪽으로 곧게
    if abs(float(np.dot(np.subtract(wash_c, decon.junction_xy), (-down[1], down[0])))) > 1e-6:
        raise ValueError("세척대(turntable_xy)가 제염 분기 벨트의 축 위에 있지 않습니다")
    if abs(float(np.dot(east, down))) > 1e-6:
        raise ValueError("통과 모듈(popup_diverter_xy)은 세척대 옆(분기 벨트와 직각)에 있어야 합니다")
    if abs(float(np.dot(np.subtract(merge_c, turn_c), east))) > 1e-6:
        raise ValueError("본선 합류 자리(return_merge_xy)가 통과 모듈에서 본선 쪽으로 곧게 있지 않습니다")
    s_merge, t_merge = first.junction_st(merge_c)
    if abs(t_merge) > 1e-6:
        raise ValueError("본선 합류 자리(return_merge_xy)가 본선 위에 있지 않습니다")
    tunnel_u, _ = tunnel.uv(wash_c)
    fail_c = tunnel.world_xy(tunnel_u, 0.0)                       # 세척대에서 분기 벨트 방향으로 곧게 내려간 터널 위의 점
    gap = np.subtract(fail_c, wash_c)
    if abs(float(np.dot(gap, (-down[1], down[0])))) > 1e-6 or float(np.dot(gap, down)) < 2.0 * w + 2.0 * decon.drum_rim_radius:
        raise ValueError("우회 터널 동쪽 벨트가 세척대에서 분기 벨트 방향으로 (불합격 벨트를 깔 만큼 떨어져) 지나지 않습니다")
    wash_out = (wash_c[0] + w * down[0], wash_c[1] + w * down[1])
    lanes = (
        Lane(INTAKE, branch_end, (wash_c[0] + w * up[0], wash_c[1] + w * up[1])),
        Lane(EAST, (wash_c[0] + w * east[0], wash_c[1] + w * east[1]), (turn_c[0] - w * east[0], turn_c[1] - w * east[1])),
        Lane(RETURN, (turn_c[0] + w * up[0], turn_c[1] + w * up[1]), (merge_c[0] - w * up[0], merge_c[1] - w * up[1])),
        Lane(FAIL_CHUTE, wash_out, (fail_c[0] - w * down[0], fail_c[1] - w * down[1])),
    )
    for lane in lanes:
        if lane.name != EAST and lane.length < 2.0 * decon.drum_rim_radius + 0.2:
            raise ValueError(f"{lane.name} 벨트가 드럼 하나를 받기에 짧습니다 ({lane.length:.2f} m)")
        if lane.length > 1e-6 and float(np.dot(lane.direction, {INTAKE: down, EAST: east, RETURN: up, FAIL_CHUTE: down}[lane.name])) < 0.999:
            raise ValueError(f"{lane.name} 벨트의 방향이 맞지 않습니다 (시설 자리 순서 확인)")
    modules = (
        Module(WASH, wash_c, down, ((PASS, east), (FAIL, down))),
        Module(TURN, turn_c, east, ((PASS, up),)),
        Module(MAIN_MERGE, merge_c, up, ((PASS, first.main_dir),), host="main", host_dir=first.main_dir),
        Module(TUNNEL_MERGE, fail_c, down, ((FAIL, tunnel.out_dir),), host="tunnel", host_dir=tunnel.out_dir),
    )
    gates = fac["gates"]
    shutters = []
    for key, lane in (("decon_intake_shutter", INTAKE), ("decon_pass_shutter", RETURN)):
        g = gates.get(key)
        if not g:
            continue
        center = tuple(float(v) for v in g["center_xy"])
        ln = next(x for x in lanes if x.name == lane)
        if abs(ln.lateral(center)) > 1e-6 or not (0.0 <= ln.along(center) <= ln.length):
            raise ValueError(f"{key} 셔터가 {lane} 벨트 위에 있지 않습니다")
        shutters.append(Shutter(key, str(g["prim_path"]), lane, center, float(g["height_m"]), float(g.get("slide_speed_mps", 0.8)),
                                z_base=float(g.get("z_base_m", 0.65)), thickness=float(g.get("thickness_m", 0.10)),
                                width=float(g.get("width_m", 1.05))))
    shutter_cfg = cfg.get("shutter") or {}
    prim_path = decon_prim_path(first.line_prim_path, config_path)
    passage = None
    fp = cfg.get("fail_passage")
    if fp:
        chute = next(x for x in lanes if x.name == FAIL_CHUTE)
        wall_xy = (chute.start[0], float(booth["rect_xy"][1]))
        if abs(chute.lateral(wall_xy)) > 1e-6 or not (0.0 < chute.along(wall_xy) < chute.length):
            raise ValueError("부스 남쪽 벽(decon_booth.rect_xy)이 불합격 벨트를 가로지르지 않습니다")
        sh = fp.get("shutter") or {}
        if sh:
            shutters.append(Shutter("decon_fail_chute_shutter", f"{prim_path}/FailChuteShutter", FAIL_CHUTE, wall_xy,
                                    float(sh["height_m"]), float(sh.get("slide_speed_mps", 0.8)), outcome=FAIL,
                                    z_base=float(sh.get("z_base_m", 0.65)), thickness=float(sh.get("thickness_m", 0.10)),
                                    width=2.0 * float(fp["half_width_m"])))
        plug = fp.get("plug") or {}
        passage = FailPassage(booth_wall=str(fp["booth_wall"]), half_width=float(fp["half_width_m"]),
                              lintel_z=float(fp["lintel_z_m"]),
                              cuts=tuple((str(c["path"]), float(c["half_width_m"])) for c in fp.get("cuts") or ()),
                              plug_beside=str(plug["beside"]) if plug.get("beside") else None,
                              plug_top_z=float(plug.get("top_z_m", 0.65)))
    spec = DeconSpec(
        prim_path=prim_path,
        branch_prim_path=decon.prim_path,
        belt_z=decon.belt_z, belt_width=decon.belt_width, belt_speed=decon.belt_speed, belt_thickness=decon.belt_thickness,
        rail_inset=decon.rail_inset, rail_thickness=decon.rail_thickness, rail_height=decon.rail_height,
        friction_belt_static=decon.friction_belt_static, friction_belt_dynamic=decon.friction_belt_dynamic,
        friction_guide=decon.friction_guide, drum_body_radius=decon.drum_body_radius, drum_rim_radius=decon.drum_rim_radius,
        lanes=lanes, modules=modules, shutters=tuple(shutters),
        stop_time=float(cfg["stop_time_s"]), start_time=float(cfg["start_time_s"]), hold_gap=float(cfg["hold_gap_m"]),
        window_up=float(cfg["merge_window_up_m"]), window_down=float(cfg["merge_window_down_m"]),
        shutter_open_before=float(shutter_cfg.get("open_before_m", 1.6)),
        shutter_close_after=float(shutter_cfg.get("close_after_m", 0.6)),
        wash_s=float(cfg["wash_s"]), measure_s=float(cfg["measure_s"]), residual_ratio=float(cfg["residual_ratio"]),
        force_fail=tuple(int(v) for v in cfg.get("force_fail_drums") or ()),
        deactivate=tuple(str(p) for p in cfg.get("deactivate") or ()),
        draw_fail_chute=bool(cfg.get("draw_fail_chute", True)),
        booth_south_y=float(booth["rect_xy"][1]),
        booth_north_y=float(booth["rect_xy"][3]),
        draw_booth=bool(cfg.get("draw_booth", True)),
        fail_passage=passage,
    )
    if min(spec.stop_time, spec.start_time) <= 0.0 or spec.wash_s < 0.0 or spec.measure_s < 0.0:
        raise ValueError("decon: stop_time_s, start_time_s > 0, wash_s, measure_s >= 0")
    if spec.belt_speed / spec.stop_time > 0.5 * spec.friction_belt_dynamic * 9.81:
        raise ValueError("decon.stop_time_s 가 너무 짧아 드럼이 벨트 위에서 미끄러집니다")
    if spec.residual_ratio < 0.0 or spec.hold_gap < 0.0 or spec.window_up < 0.0 or spec.window_down < 0.0:
        raise ValueError("decon: residual_ratio, hold_gap_m, merge_window_*_m 은 0 이상")
    # 합류 동안 상류 드럼이 합류 모듈에 닿지 않을 만큼 앞을 봐야 합니다 (붙잡힌 자리 -> 가운데 + 가속 · 감속)
    travel = spec.drum_rim_radius + spec.hold_gap + spec.stop_lead + spec.half_width
    need = spec.belt_speed * (travel / spec.belt_speed + spec.start_time + spec.stop_time) + spec.drum_rim_radius
    if spec.window_up < need:
        raise ValueError(f"decon.merge_window_up_m ({spec.window_up:g}) 이 합류하는 동안 상류 드럼이 오는 거리 {need:.2f} m 보다 짧습니다")
    if spec.window_down < spec.drum_rim_radius:
        raise ValueError("decon.merge_window_down_m 이 드럼 반지름보다 짧습니다")
    # 합류 모듈이 놓이는 자리: 본선 끝 구간 벨트 안, 터널 동쪽 벨트 안 (셔터 · 붙잡는 자리보다 앞)
    end = first.end_stop
    if end is None:
        raise ValueError("제염 루프는 본선 끝 구간 정지(diverter.end_stop)가 있어야 합니다 (합류 모듈이 끝 구간 벨트와 같이 돎)")
    if s_merge - w < end.seam - 1e-6 or s_merge + w > first.downstream - first.rail_stop:
        raise ValueError("본선 합류 자리가 끝 구간 벨트(마지막 분기점의 본선 출구 빔 ~ 레일 끝) 안에 있지 않습니다")
    if tunnel_u - w < 0.0 or tunnel_u + w + decon.drum_rim_radius > min(tunnel.shutter_u, tunnel.hold_u):
        raise ValueError("터널 합류 자리가 굽이 뒤 동쪽 벨트(굽이 출구 ~ 셔터 · 붙잡는 자리) 안에 있지 않습니다")
    return spec


def merge_gaps(specs: Sequence[DiverterSpec], tunnel, spec: DeconSpec):
    """((본선 s0, s1), (터널 u0, u1)): 합류 모듈이 차지하는 본선 · 터널 동쪽 벨트 구간."""
    w = spec.half_width
    s, _ = specs[0].junction_st(spec.module(MAIN_MERGE).center)
    u, _ = tunnel.uv(spec.module(TUNNEL_MERGE).center)
    return (s - w, s + w), (u - w, u + w)


def with_merges(specs: Sequence[DiverterSpec], tunnel, spec: DeconSpec):
    """USD 를 만들 때 쓸 (분기점들, 터널): 제염 분기 벨트는 루프 입구에서 자르고 (branch_overrun 0), 본선 끝 구간 벨트와
    분기 쪽 본선 레일, 터널 동쪽 벨트와 북쪽 레일에서 합류 모듈 자리를 비웁니다."""
    from .bypass_tunnel import EAST_BELT

    (s0, s1), (u0, u1) = merge_gaps(specs, tunnel, spec)
    out = []
    for k, s in enumerate(specs):
        if k == 0:
            s = replace(s, near_rail_gaps=tuple(sorted(s.near_rail_gaps + ((s0, s1),))),
                        belt_gaps=s.belt_gaps + ((OUTFEED_BELT, s0, s1),))
        if s.route == DECON:
            s = replace(s, branch_overrun=0.0)
        out.append(s)
    side = "left" if tunnel.uv(spec.lane(FAIL_CHUTE).start)[1] > 0.0 else "right"
    tunnel = replace(tunnel, belt_gaps=tunnel.belt_gaps + ((EAST_BELT, u0, u1),),
                     rail_gaps=tunnel.rail_gaps + ((side, u0, u1),))
    return tuple(out), tunnel


# ---------------------------------------------------------------------------------------- 다시 재기
def remeasure(index: int, dose_msvh: float, *, seed: int, noise_sigma_ratio: float, limit_msvh: float,
              residual_ratio: float, force_fail: Sequence[int] = ()) -> Dict:
    """세척 뒤 다시 잰 선량. 드럼 번호와 seed 로 잡음을 뽑아 같은 실행이면 같은 값이 나옵니다.
    한도 이상(>=)이면 불합격 (재포장 분기), 미만이면 합격 (본선 복귀)."""
    rng = random.Random(f"intake-decon:{seed}:{index}")
    true_after = max(0.0, float(dose_msvh) * float(residual_ratio))
    measured = round(max(0.0, true_after * (1.0 + rng.gauss(0.0, float(noise_sigma_ratio)))), 3)
    forced = int(index) in {int(v) for v in force_fail}
    outcome = FAIL if forced or measured >= float(limit_msvh) else PASS
    return dict(dose_after_msvh=round(true_after, 3), dose_measured_msvh=measured, limit_msvh=float(limit_msvh),
                outcome=outcome, forced=forced)


# ---------------------------------------------------------------------------------------- 제어기
@dataclass
class _ModuleState:
    direction: Tuple[float, float]
    factor: float = 1.0
    owner: Optional[int] = None             # 이 모듈을 쓰는 드럼 번호
    mode: str = "idle"                      # idle | in | hold | out | merged (합류 모듈: 가운데에 선 뒤 host 속도로 올리는 중)


@dataclass
class _Drum:
    index: int
    stage: str = "intake"
    since: float = 0.0
    outcome: Optional[str] = None
    asked: bool = False
    history: List[Tuple[str, float]] = field(default_factory=list)


class DeconController:
    """매 물리 스텝 update() 에 루프 위 드럼들의 위치를 넣으면 벨트 · 모듈의 방향과 속도 비율, 셔터 열림을 정합니다.

    드럼 단계 (stage):
      intake     Intake 위. 세척대가 비면 받음 (비지 않았으면 Intake 끝에서 붙잡고 제염 분기 벨트도 세움)
      wash_in    세척대로 들어가 가운데에 섬
      washing    wash_s 동안 씻음 -> 이벤트 washed (오염을 지움)
      measuring  measure_s 동안 잼 -> 이벤트 measure. set_outcome(index, pass | fail) 을 받을 때까지 기다림
      wait_exit  나갈 길이 비기를 기다림 (통과: Turn · East 가 빔, 불합격: FailChute 가 빔)
      to_turn    세척대 -> East -> Turn 가운데에 섬           fail_out   세척대 -> FailChute
      turn_out   Turn -> Return                              chute      FailChute 위 (합류를 기다림)
      return     Return 위 (끝에서 합류를 기다림)             tunnel_in  TunnelMerge 가운데에 섬 -> 이벤트 to_tunnel
      merge_in   MainMerge 가운데에 섬 -> 이벤트 rejoin
    합류는 붙잡힌 드럼이 있고, 합류 모듈 앞뒤(window)에 본선 · 터널 드럼이 없을 때만 시작합니다.
    """

    def __init__(self, spec: DeconSpec):
        self.spec = spec
        self.lane_factor: Dict[str, float] = {name: 1.0 for name in LANES}
        self.branch_factor = 1.0
        self.modules: Dict[str, _ModuleState] = {m.name: _ModuleState(m.idle_dir) for m in spec.modules}
        self.shutter: Dict[str, float] = {s.name: 0.0 for s in spec.shutters}
        self.drums: Dict[int, _Drum] = {}
        self.events: List[Tuple[str, int]] = []
        self.merges = {MAIN_MERGE: 0, TUNNEL_MERGE: 0}
        self.merge_waits = {MAIN_MERGE: 0.0, TUNNEL_MERGE: 0.0}     # 붙잡힌 드럼이 합류를 기다린 시간의 합
        self.intake_holds = 0
        self._holding_intake = False

    # ------------------------------------------------------------------ 드럼
    def receive(self, index: int, t: float) -> None:
        self.drums[int(index)] = _Drum(int(index), "intake", float(t), history=[("intake", round(float(t), 3))])

    def set_outcome(self, index: int, outcome: str) -> None:
        if outcome not in (PASS, FAIL):
            raise ValueError(f"outcome 은 {PASS!r} 또는 {FAIL!r}: {outcome!r}")
        drum = self.drums.get(int(index))
        if drum is not None:
            drum.outcome = outcome

    def drop(self, index: int) -> None:
        """루프에서 빼냄 (넘어지거나 벨트를 벗어난 드럼). 쓰던 모듈을 풀어 줍니다."""
        self.drums.pop(int(index), None)
        for state in self.modules.values():
            if state.owner == int(index):
                state.owner, state.mode = None, "idle"

    def _stage(self, drum: _Drum, stage: str, t: float) -> None:
        drum.stage, drum.since = stage, float(t)
        drum.history.append((stage, round(float(t), 3)))

    @property
    def busy(self) -> bool:
        return bool(self.drums) or any(m.owner is not None for m in self.modules.values())

    # ------------------------------------------------------------------ 한 스텝
    def _ramp(self, value: float, target: float, dt: float) -> float:
        if value < target:
            return min(target, value + dt / self.spec.start_time)
        return max(target, value - dt / self.spec.stop_time)

    def _window_clear(self, module: Module, others: Sequence) -> bool:
        w = self.spec.half_width
        for xy in others:
            if xy is None:
                continue
            p, q = module.progress(xy, module.host_dir), module.offset(xy, module.host_dir)
            if abs(q) <= w + WINDOW_SIDE_M and -w - self.spec.window_up <= p <= w + self.spec.window_down:
                return False
        return True

    def update(self, t: float, dt: float, positions: Dict[int, Tuple[float, float]], *, approaching: Sequence = (),
               main: Sequence = (), tunnel: Sequence = (), host: Optional[Dict[str, float]] = None,
               mouth_busy: bool = False) -> None:
        """positions: {드럼 번호: (x, y)} (루프 위 드럼), approaching: 제염 분기 벨트 위 드럼 (셔터), main · tunnel: 본선 ·
        터널 위 드럼 위치 (합류 자리 확인), host: {"main": 끝 구간 벨트 속도 비율, "tunnel": 터널 동쪽 벨트 속도 비율},
        mouth_busy: 제염 분기 입구를 지나는 중인 드럼이 있음 (그동안 분기 벨트는 세우지 않음)."""
        sp, dt = self.spec, max(0.0, float(dt))
        host = host or {}
        mods = {m.name: m for m in sp.modules}
        st = self.modules
        lead: Dict[str, Tuple[float, _Drum]] = {}
        for drum in self.drums.values():
            xy = positions.get(drum.index)
            if xy is None:
                continue
            lane = {"intake": INTAKE, "return": RETURN, "chute": FAIL_CHUTE}.get(drum.stage)
            if lane is not None:
                p = sp.lane(lane).along(xy)
                if lane not in lead or p > lead[lane][0]:
                    lead[lane] = (p, drum)

        # ---- 단계 넘기기
        for drum in list(self.drums.values()):
            xy = positions.get(drum.index)
            if xy is None:
                continue
            s = drum.stage
            if s == "intake":
                wash = st[WASH]
                if wash.mode == "idle" and lead.get(INTAKE, (0.0, None))[1] is drum:
                    wash.owner, wash.mode, wash.direction = drum.index, "in", mods[WASH].in_dir
                    self._stage(drum, "wash_in", t)
            elif s == "wash_in":
                if st[WASH].mode == "hold" and st[WASH].factor <= 0.0:
                    self._stage(drum, "washing", t)
            elif s == "washing":
                if t - drum.since >= sp.wash_s - 1e-9:
                    self.events.append(("washed", drum.index))
                    self._stage(drum, "measuring", t)
            elif s == "measuring":
                if t - drum.since >= sp.measure_s - 1e-9:
                    if not drum.asked:
                        drum.asked = True
                        self.events.append(("measure", drum.index))
                    if drum.outcome is not None:
                        self._stage(drum, "wait_exit", t)
            elif s == "wait_exit":
                if drum.outcome == PASS:
                    if st[TURN].mode == "idle" and not any(d.stage == "to_turn" for d in self.drums.values()):
                        st[TURN].owner, st[TURN].mode, st[TURN].direction = drum.index, "in", mods[TURN].in_dir
                        st[WASH].mode, st[WASH].direction = "out", mods[WASH].exit_dir(PASS)
                        self._stage(drum, "to_turn", t)
                elif not any(d.stage in ("fail_out", "chute") for d in self.drums.values()) and self._gate_open(FAIL):
                    st[WASH].mode, st[WASH].direction = "out", mods[WASH].exit_dir(FAIL)
                    self._stage(drum, "fail_out", t)
            elif s == "to_turn":
                if st[TURN].mode == "hold" and st[TURN].factor <= 0.0:
                    st[TURN].mode, st[TURN].direction = "out", mods[TURN].exit_dir(PASS)
                    self._stage(drum, "turn_out", t)
            elif s == "turn_out":
                if mods[TURN].progress(xy, mods[TURN].exit_dir(PASS)) > sp.half_width + sp.drum_rim_radius:
                    self._stage(drum, "return", t)
            elif s == "fail_out":
                if mods[WASH].progress(xy, mods[WASH].exit_dir(FAIL)) > sp.half_width + sp.drum_rim_radius:
                    self._stage(drum, "chute", t)
            elif s in ("return", "chute"):
                lane, name, others = (RETURN, MAIN_MERGE, main) if s == "return" else (FAIL_CHUTE, TUNNEL_MERGE, tunnel)
                p, first = lead.get(lane, (None, None))
                if first is drum and p >= sp.hold_point(lane) - 0.02:
                    merge = st[name]
                    if merge.mode == "idle" and self._window_clear(mods[name], others):
                        # 합류 모듈은 비어 있음 (앞뒤에 드럼이 없음): 바로 들어오는 방향으로 돌림
                        merge.owner, merge.mode, merge.direction, merge.factor = drum.index, "in", mods[name].in_dir, 1.0
                        self._stage(drum, "merge_in" if s == "return" else "tunnel_in", t)
                    else:
                        self.merge_waits[name] += dt
            elif s in ("merge_in", "tunnel_in"):
                name = MAIN_MERGE if s == "merge_in" else TUNNEL_MERGE
                merge = st[name]
                if merge.mode == "hold" and merge.factor <= 0.0:
                    merge.mode, merge.direction, merge.owner = "merged", mods[name].host_dir, None
                    self.merges[name] += 1
                    self.events.append(("rejoin" if name == MAIN_MERGE else "to_tunnel", drum.index))
                    del self.drums[drum.index]

        # ---- 모듈: 들어오는 드럼을 가운데에 세우고, 내보낸 드럼이 벗어나면 풂
        for name, state in st.items():
            m = mods[name]
            drum = self.drums.get(state.owner) if state.owner is not None else None
            xy = positions.get(drum.index) if drum is not None else None
            if state.mode == "in":
                if xy is not None and m.progress(xy) >= -sp.stop_lead:
                    state.mode = "hold"                      # 가운데 stop_lead 앞: 줄여 세우면 가운데에 섬
                state.factor = self._ramp(state.factor, 1.0 if state.mode == "in" else 0.0, dt)
            elif state.mode == "hold":
                state.factor = self._ramp(state.factor, 0.0, dt)
            elif state.mode == "out":
                state.factor = self._ramp(state.factor, 1.0, dt)
                leaving = {WASH: ("to_turn", "fail_out"), TURN: ("turn_out",)}.get(name, ())
                if not any(d.stage in leaving and positions.get(d.index) is not None
                           and sp.in_module(name, positions[d.index], sp.drum_rim_radius - 0.02) for d in self.drums.values()):
                    state.mode = "idle"                      # 내보낸 드럼이 모듈을 벗어남
            elif state.mode == "merged":                     # 가운데에 선 합류 드럼을 host 벨트 속도까지 올림
                target = float(host.get(m.host, 1.0))
                state.factor = min(target, state.factor + dt / sp.start_time)
                if state.factor >= target - 1e-9:
                    state.mode = "idle"
            if state.mode == "idle":
                state.owner = None
                if m.host is not None:
                    state.direction, state.factor = m.host_dir, float(host.get(m.host, 1.0))
                else:
                    state.direction, state.factor = m.in_dir, 1.0

        # ---- 벨트: 붙잡을 드럼(아직 다음 모듈에 받히지 않은 맨 앞 드럼)이 붙잡는 자리에 오면 그 벨트를 세움
        holds = {}
        for lane, waiting in ((INTAKE, "intake"), (RETURN, "return"), (FAIL_CHUTE, "chute")):
            p, drum = lead.get(lane, (None, None))
            holds[lane] = drum is not None and drum.stage == waiting and p >= sp.hold_point(lane)
        for lane in LANES:
            self.lane_factor[lane] = self._ramp(self.lane_factor[lane], 0.0 if holds.get(lane) else 1.0, dt)
        hold_intake = holds[INTAKE]
        if hold_intake and not self._holding_intake:
            self.intake_holds += 1
        self._holding_intake = hold_intake
        # 세척대가 차서 Intake 를 세우면 제염 분기 벨트도 세움 (분기 입구를 지나는 드럼이 있으면 그 드럼이 벗어날 때까지 돎)
        self.branch_factor = self._ramp(self.branch_factor, 0.0 if hold_intake and not mouth_busy else 1.0, dt)

        # ---- 셔터
        everything = list(positions.values()) + [xy for xy in approaching if xy is not None]
        for shutter in sp.shutters:
            lane = sp.lane(shutter.lane)
            ps = lane.along(shutter.center)
            needed = False
            candidates = everything
            if shutter.outcome is not None:                 # 그 결과가 난 드럼만 (세척대에서 씻는 동안은 닫혀 있음)
                candidates = [xy for i, xy in positions.items()
                              if self.drums.get(i) is not None and self.drums[i].outcome == shutter.outcome]
            for xy in candidates:
                p, q = lane.along(xy), lane.lateral(xy)
                if abs(q) <= sp.half_width and p + sp.drum_rim_radius >= ps - sp.shutter_open_before \
                        and p - sp.drum_rim_radius <= ps + sp.shutter_close_after:
                    needed = True
                    break
            rate = shutter.speed / shutter.height * dt
            self.shutter[shutter.name] = min(1.0, self.shutter[shutter.name] + rate) if needed \
                else max(0.0, self.shutter[shutter.name] - rate)

    def _gate_open(self, outcome: str) -> bool:
        """그 결과의 드럼이 지날 셔터가 다 열렸는지 (셔터가 없으면 True)."""
        return all(self.shutter[s.name] >= 0.999 for s in self.spec.shutters if s.outcome == outcome)

    def take_events(self) -> List[Tuple[str, int]]:
        out, self.events = self.events, []
        return out

    def velocities(self) -> Dict[str, Tuple[float, float]]:
        """모듈 표면 속도 (월드 xy, m/s)."""
        v = self.spec.belt_speed
        return {name: (s.direction[0] * v * s.factor, s.direction[1] * v * s.factor) for name, s in self.modules.items()}

    def summary(self) -> Dict:
        return dict(on_loop={i: d.stage for i, d in self.drums.items()}, merges=dict(self.merges),
                    merge_wait_s={k: round(v, 2) for k, v in self.merge_waits.items()}, intake_holds=self.intake_holds,
                    lanes={k: round(v, 3) for k, v in self.lane_factor.items()}, branch=round(self.branch_factor, 3),
                    modules={k: dict(mode=s.mode, factor=round(s.factor, 3), owner=s.owner) for k, s in self.modules.items()},
                    shutters={k: round(v, 3) for k, v in self.shutter.items()})
