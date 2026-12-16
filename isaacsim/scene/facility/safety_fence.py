"""ARM #1 안전 펜스의 기하와 뮤팅 라이트 커튼 판정 (순수 파이썬, Isaac Sim 없이 씀).

설정: facility_zones.yaml 의 cells.kuka_1_sorter.safety_fence
  rect_xy, wall_sides          펜스 사각형과 벽이 대신하는 변
  openings                     kind = light_curtain (뮤팅 라이트 커튼) | conveyor | door (닫힌 점검용 문)
  muting                       뮤팅 센서 · 시간 조건 (아래 MutingSpec)

뮤팅 라이트 커튼 (IEC 62046 의 물류 통과용 뮤팅, 4 센서 순차 방식)
  - 커튼 선(펜스 선) 바깥에 센서 S1 · S2, 안쪽에 S3 · S4 가 커튼과 나란히 있습니다 (바깥부터 S1, S2, 커튼, S3, S4).
  - 이웃한 두 센서(S1 · S2 또는 S4 · S3)가 정해진 시간 차 [t_seq_min, t_seq_max] 안에 차례로 가려지면 뮤팅이 시작됩니다.
    커튼이 먼저 가려져 있었다면 뮤팅을 시작하지 않습니다.
  - 뮤팅 중에는 커튼이 가려져도 정지하지 않습니다. 이웃한 두 센서 중 한 쌍이라도 가려져 있으면 뮤팅이 이어지고,
    모든 센서가 풀리면 끝납니다. max_mute_s 를 넘기면 뮤팅을 끊습니다.
  - 뮤팅이 아닌데 커튼이 가려지면 보호정지(tripped)입니다. 보호정지는 커튼이 비고 리셋해야 풀립니다.
    사람이 걸어 들어오면 센서 두 개가 시간 조건 안에 차례로 가려지지 않으므로 뮤팅이 성립하지 않습니다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

Point = Tuple[float, float]
Polygon = Sequence[Point]

SIDES = ("south", "north", "west", "east")


def _sides(fence: Dict) -> Dict[str, Tuple[str, float, float, float]]:
    x0, y0, x1, y1 = (float(v) for v in fence["rect_xy"])
    return {"south": ("y", y0, x0, x1), "north": ("y", y1, x0, x1), "west": ("x", x0, y0, y1), "east": ("x", x1, y0, y1)}


def solid_spans(fence: Dict, *, door_closed: bool = True) -> Dict[str, List[Tuple[float, float]]]:
    """변마다 막힌 구간 (벽이 대신하는 변은 비움). door_closed 면 점검용 문 자리도 막힌 것으로 봅니다."""
    walls = {str(v) for v in fence.get("wall_sides") or ()}
    out: Dict[str, List[Tuple[float, float]]] = {}
    for side, (_, _, lo, hi) in _sides(fence).items():
        if side in walls:
            out[side] = []
            continue
        cuts = sorted((float(o["from"]), float(o["to"])) for o in fence.get("openings") or ()
                      if str(o["side"]) == side and not (door_closed and str(o.get("kind", "open")) == "door"))
        spans, start = [], lo
        for a, b in cuts:
            if a > start:
                spans.append((start, a))
            start = max(start, b)
        if start < hi:
            spans.append((start, hi))
        out[side] = spans
    return out


def panel_rects(fence: Dict, thickness: float = 0.10) -> List[Tuple[float, float, float, float]]:
    """막힌 구간의 바닥 사각형 (x0, x1, y0, y1): 지게차 여유거리 · 지도용."""
    half = thickness / 2.0
    rects = []
    for side, spans in solid_spans(fence).items():
        axis, fixed, _, _ = _sides(fence)[side]
        for a, b in spans:
            rects.append((a - half, b + half, fixed - half, fixed + half) if axis == "y"
                         else (fixed - half, fixed + half, a - half, b + half))
    return rects


# ---------------------------------------------------------------------------------------------- 뮤팅
@dataclass(frozen=True)
class MutingSpec:
    sensor_offsets_m: Tuple[float, float] = (0.30, 0.60)   # 커튼 선에서 센서까지 (가까운 것, 먼 것). 바깥 · 안쪽 대칭
    t_seq_min_s: float = 0.05        # 이웃 센서가 가려지는 시간 차 하한 (동시에 가려지면 = 큰 판 · 사람 무리)
    t_seq_max_s: float = 4.0         # 상한 (지게차 0.15 m/s 이상)
    max_mute_s: float = 180.0        # 뮤팅 최대 시간 (지게차가 적재 자리에서 팔레트를 드는 시간 포함)
    reset_after_clear_s: float = 3.0  # 시뮬레이션 대역: 커튼이 빈 뒤 이만큼 지나면 리셋 (실제는 펜스 밖 수동 리셋)

    @staticmethod
    def from_cfg(cfg: Optional[Dict]) -> "MutingSpec":
        cfg = cfg or {}
        spec = MutingSpec(
            sensor_offsets_m=tuple(float(v) for v in cfg.get("sensor_offsets_m", (0.30, 0.60))),
            t_seq_min_s=float(cfg.get("t_seq_min_s", 0.05)), t_seq_max_s=float(cfg.get("t_seq_max_s", 4.0)),
            max_mute_s=float(cfg.get("max_mute_s", 180.0)), reset_after_clear_s=float(cfg.get("reset_after_clear_s", 3.0)))
        near, far = spec.sensor_offsets_m
        if not 0.0 < near < far or not 0.0 <= spec.t_seq_min_s < spec.t_seq_max_s or spec.max_mute_s <= 0.0:
            raise ValueError(f"muting 설정이 잘못됨: {cfg}")
        return spec


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segments_cross(p1: Point, p2: Point, q1: Point, q2: Point) -> bool:
    d1, d2 = _cross(q1, q2, p1), _cross(q1, q2, p2)
    d3, d4 = _cross(p1, p2, q1), _cross(p1, p2, q2)
    return (d1 * d2 <= 0.0) and (d3 * d4 <= 0.0) and not (d1 == d2 == 0.0)


def _inside(poly: Polygon, p: Point) -> bool:
    signs = [_cross(poly[i], poly[(i + 1) % len(poly)], p) for i in range(len(poly))]
    return all(s >= 0.0 for s in signs) or all(s <= 0.0 for s in signs)


def segment_hits_polygon(a: Point, b: Point, poly: Polygon) -> bool:
    """선분 ab 가 볼록 다각형 poly 와 닿는가 (빛줄기가 가려지는가)."""
    if _inside(poly, a) or _inside(poly, b):
        return True
    return any(_segments_cross(a, b, poly[i], poly[(i + 1) % len(poly)]) for i in range(len(poly)))


def rect_footprint(xy: Point, heading: float, front: float, rear: float, half_width: float) -> List[Point]:
    """차체 바닥 사각형 (반시계): 원점에서 앞으로 front, 뒤로 rear, 옆으로 half_width."""
    c, s = math.cos(heading), math.sin(heading)
    pts = []
    for along, across in ((front, -half_width), (front, half_width), (-rear, half_width), (-rear, -half_width)):
        pts.append((xy[0] + along * c - across * s, xy[1] + along * s + across * c))
    return pts


@dataclass
class MutingLightCurtain:
    """출입구 하나의 뮤팅 라이트 커튼. update 로 가린 물체(바닥 다각형)를 넘기면 상태를 돌려줍니다."""
    name: str
    axis: str                        # "y" = 커튼이 x 방향으로 뻗음 (남 · 북 변), "x" = y 방향 (동 · 서 변)
    line: float                      # 커튼 선의 고정 좌표
    span: Tuple[float, float]        # 커튼이 덮는 구간
    outward: float                   # 바깥쪽 부호 (남 · 서 = -1, 북 · 동 = +1)
    spec: MutingSpec = field(default_factory=MutingSpec)
    state: str = "clear"             # clear | muted | tripped
    muted_since: Optional[float] = None
    trip_reason: Optional[str] = None
    _blocked_since: Dict[str, Optional[float]] = field(default_factory=dict)
    _clear_since: Optional[float] = None
    events: List[Dict] = field(default_factory=list)

    @staticmethod
    def from_opening(fence: Dict, opening: Dict, spec: MutingSpec) -> "MutingLightCurtain":
        side = str(opening["side"])
        axis, fixed, _, _ = _sides(fence)[side]
        name = str(opening.get("name") or f"{side}_{float(opening['from']):.2f}")
        return MutingLightCurtain(name=name, axis=axis, line=fixed, span=(float(opening["from"]), float(opening["to"])),
                                  outward=-1.0 if side in ("south", "west") else 1.0, spec=spec)

    def beam(self, offset: float) -> Tuple[Point, Point]:
        """커튼 선에서 offset (바깥 +) 만큼 떨어진 빛줄기 선분."""
        v = self.line + self.outward * offset
        a, b = self.span
        return ((a, v), (b, v)) if self.axis == "y" else ((v, a), (v, b))

    def beams(self) -> Dict[str, Tuple[Point, Point]]:
        near, far = self.spec.sensor_offsets_m
        return {"S1": self.beam(far), "S2": self.beam(near), "curtain": self.beam(0.0), "S3": self.beam(-near), "S4": self.beam(-far)}

    def blocked(self, shapes: Iterable[Polygon]) -> Dict[str, bool]:
        shapes = list(shapes)
        return {k: any(segment_hits_polygon(a, b, poly) for poly in shapes) for k, (a, b) in self.beams().items()}

    def _log(self, time: float, event: str, **extra) -> None:
        self.events.append(dict(t=round(float(time), 3), curtain=self.name, event=event, **extra))

    def update(self, time: float, shapes: Iterable[Polygon]) -> str:
        sp = self.spec
        hit = self.blocked(shapes)
        before = dict(self._blocked_since)
        for k, v in hit.items():                                # 가려지기 시작한 시각
            if v and self._blocked_since.get(k) is None:
                self._blocked_since[k] = time
            elif not v:
                self._blocked_since[k] = None
        any_sensor = any(hit[k] for k in ("S1", "S2", "S3", "S4"))
        pair_held = (hit["S1"] and hit["S2"]) or (hit["S2"] and hit["S3"]) or (hit["S3"] and hit["S4"])

        if self.state == "tripped":
            if hit["curtain"] or any_sensor:
                self._clear_since = None
            elif self._clear_since is None:
                self._clear_since = time
            elif time - self._clear_since >= sp.reset_after_clear_s:
                self.state, self.trip_reason, self._clear_since = "clear", None, None
                self._log(time, "reset")
            return self.state

        if self.state == "muted":
            if not any_sensor and not hit["curtain"]:
                self.state, self.muted_since = "clear", None
                self._log(time, "mute_end")
            elif time - float(self.muted_since) > sp.max_mute_s:
                self._trip(time, f"뮤팅 최대 시간 {sp.max_mute_s:.0f} s 초과")
            elif hit["curtain"] and not pair_held and not any_sensor:
                self._trip(time, "센서가 풀린 뒤에도 커튼이 가려짐")
            return self.state

        # clear: 이웃한 두 센서가 차례로 가려지면 뮤팅 (커튼이 먼저 가려져 있었으면 안 됨)
        curtain_was_blocked = before.get("curtain") is not None
        for first, second in (("S1", "S2"), ("S4", "S3")):
            t1, t2 = self._blocked_since.get(first), self._blocked_since.get(second)
            if t1 is not None and t2 is not None and not curtain_was_blocked:
                dt = t2 - t1
                if sp.t_seq_min_s <= dt <= sp.t_seq_max_s:
                    self.state, self.muted_since = "muted", time
                    self._log(time, "mute_start", sequence=f"{first}->{second}", dt=round(dt, 3))
                    return self.state
        if hit["curtain"]:
            self._trip(time, "뮤팅 조건 없이 커튼이 가려짐 (사람 · 허용되지 않은 물체)")
        return self.state

    def _trip(self, time: float, reason: str) -> None:
        self.state, self.trip_reason, self.muted_since, self._clear_since = "tripped", reason, None, None
        self._log(time, "trip", reason=reason)


def build_muting_curtains(fence: Optional[Dict]) -> List[MutingLightCurtain]:
    """펜스 설정의 light_curtain 출입구마다 뮤팅 라이트 커튼."""
    if not fence:
        return []
    spec = MutingSpec.from_cfg(fence.get("muting"))
    return [MutingLightCurtain.from_opening(fence, o, spec) for o in fence.get("openings") or ()
            if str(o.get("kind", "open")) == "light_curtain"]

