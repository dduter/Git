"""ARM #1 셀 지게차 출입 연동: 출입 요청 -> ARM #1 안전 자세 -> 진입 허가 -> 통과 끝 (순수 파이썬, Isaac Sim 없이 씀).

셀 수준 연동입니다 (실제 현장의 셀 안전 PLC 와 AGV 사이 직접 신호에 해당). 관제 (nuclear_manager) 를 거치지 않고,
관제에는 상태만 알립니다 (arm1/state 의 entry, 요약의 forklift.entry_gate).

구역 (펜스 설정 cells.kuka_1_sorter.safety_fence 의 라이트 커튼 출입구에서 계산, 설정은 forklift.yaml 의 entry_gate)
  hold    커튼 선 바깥 hold_depth_m 부터 펜스 안까지: 허가 없이는 지게차가 여기에 들어가지 못함 (그 자리에서 멈춤)
  notice  커튼 선 바깥 notice_depth_m 부터: 지게차가 여기에 들어오면 출입을 요청함 (ARM #1 이 하던 일을 마치고 대기 자세로)
  두 구역 모두 출입구 양 끝에서 margin_m 만큼 넓게, 펜스 반대쪽 변까지.

상태
  closed     요청 없음. ARM #1 정상 작업
  requested  지게차가 notice 에 있음: ARM #1 은 새 작업을 시작하지 않고 하던 것을 마침. 지게차는 hold 앞에서 기다림
  granted    ARM #1 이 대기 자세 (작업 없음): 지게차가 들어가고 나옴. ARM #1 은 계속 새 작업을 시작하지 않음
  허가 뒤 지게차가 hold 를 clear_s 동안 벗어나 있으면 closed 로 (ARM #1 재개, 커튼 바로 바깥에서 풀림). 그 지게차가 notice 를
  다 벗어날 때까지는 다시 요청하지 않습니다 (나가는 길). 단 그 사이 hold 에 다시 들어오면 새로 요청합니다 (돌아 들어오는 길).
  요청 중에 지게차가 떠나도 closed.
뮤팅 라이트 커튼은 그대로 둡니다 (허가 없이 들어오는 것 · 사람을 막는 두 번째 방호).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

Point = Tuple[float, float]
Rect = Tuple[float, float, float, float]        # x0, y0, x1, y1

CLOSED, REQUESTED, GRANTED = "closed", "requested", "granted"
OUTWARD = {"south": (0.0, -1.0), "north": (0.0, 1.0), "west": (-1.0, 0.0), "east": (1.0, 0.0)}


@dataclass(frozen=True)
class GateSpec:
    enabled: bool = True
    hold_depth_m: float = 1.5
    notice_depth_m: float = 6.0
    margin_m: float = 0.5
    clear_s: float = 0.5

    @staticmethod
    def from_cfg(cfg: Optional[Dict]) -> "GateSpec":
        cfg = cfg or {}
        spec = GateSpec(enabled=bool(cfg.get("enabled", True)), hold_depth_m=float(cfg.get("hold_depth_m", 1.5)),
                        notice_depth_m=float(cfg.get("notice_depth_m", 6.0)), margin_m=float(cfg.get("margin_m", 0.5)),
                        clear_s=float(cfg.get("clear_s", 0.5)))
        if not 0.0 < spec.hold_depth_m <= spec.notice_depth_m or spec.margin_m < 0.0 or spec.clear_s < 0.0:
            raise ValueError("forklift.entry_gate: 0 < hold_depth_m <= notice_depth_m, margin_m >= 0, clear_s >= 0")
        return spec


def zones(fence: Optional[Dict], spec: GateSpec) -> Dict[str, List[Rect]]:
    """라이트 커튼 출입구가 있는 변마다 hold · notice 사각형 (출입구 묶음 양 끝 + margin, 커튼 선 바깥 depth ~ 펜스 반대쪽 변)."""
    out: Dict[str, List[Rect]] = {"hold": [], "notice": []}
    if not fence:
        return out
    x0, y0, x1, y1 = (float(v) for v in fence["rect_xy"])
    by_side: Dict[str, List[Tuple[float, float]]] = {}
    for o in fence.get("openings") or []:
        if str(o.get("kind")) == "light_curtain":
            by_side.setdefault(str(o["side"]), []).append(tuple(sorted((float(o["from"]), float(o["to"])))))
    for side, spans in by_side.items():
        lo, hi = min(a for a, _ in spans) - spec.margin_m, max(b for _, b in spans) + spec.margin_m
        for key, depth in (("hold", spec.hold_depth_m), ("notice", spec.notice_depth_m)):
            if side == "south":
                rect = (lo, y0 - depth, hi, y1)
            elif side == "north":
                rect = (lo, y0, hi, y1 + depth)
            elif side == "west":
                rect = (x0 - depth, lo, x1, hi)
            else:
                rect = (x0, lo, x1 + depth, hi)
            out[key].append(rect)
    return out


def _inside(rect: Rect, p: Point) -> bool:
    return rect[0] <= p[0] <= rect[2] and rect[1] <= p[1] <= rect[3]


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _segments_cross(p1: Point, p2: Point, q1: Point, q2: Point) -> bool:
    d1, d2 = _cross(q1, q2, p1), _cross(q1, q2, p2)
    d3, d4 = _cross(p1, p2, q1), _cross(p1, p2, q2)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def _in_poly(poly: Sequence[Point], p: Point) -> bool:
    n, inside = len(poly), False
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        if (ay > p[1]) != (by > p[1]) and p[0] < (bx - ax) * (p[1] - ay) / (by - ay) + ax:
            inside = not inside
    return inside


def touches(rect: Rect, poly: Sequence[Point]) -> bool:
    """볼록 다각형 (지게차 차체 바닥) 이 사각형에 닿는가."""
    if any(_inside(rect, p) for p in poly):
        return True
    corners = [(rect[0], rect[1]), (rect[2], rect[1]), (rect[2], rect[3]), (rect[0], rect[3])]
    if any(_in_poly(poly, c) for c in corners):
        return True
    return any(_segments_cross(poly[i], poly[(i + 1) % len(poly)], corners[j], corners[(j + 1) % 4])
               for i in range(len(poly)) for j in range(4))


class EntryGate:
    """update() 를 프레임마다 부르고 hold_forklift (지게차 멈춤) · arm_hold (ARM #1 새 작업 금지) 를 읽습니다."""

    def __init__(self, fence: Optional[Dict], spec: GateSpec):
        self.spec = spec
        self.zones = zones(fence, spec) if spec.enabled else {"hold": [], "notice": []}
        self.state = CLOSED
        self.in_notice = self.in_hold = False
        self.requested_at: Optional[float] = None
        self.granted_at: Optional[float] = None
        self._clear_since: Optional[float] = None
        self._entered_hold = False            # 허가 뒤 실제로 hold 구역에 들어온 적이 있는지 (들어오기 전 clear_s 조기 해제 방지)
        self._leaving = False                 # 허가받고 나가는 지게차: notice 를 다 벗어날 때까지 다시 요청하지 않음
        self.events: List[Dict] = []          # 상태가 바뀐 기록 (요약 · 알림)
        self.requests = 0
        self.waits: List[float] = []          # 요청 -> 허가까지 (s)

    @property
    def active(self) -> bool:
        return bool(self.zones["hold"])

    @property
    def hold_forklift(self) -> bool:
        return self.active and self.state != GRANTED and self.in_hold

    @property
    def arm_hold(self) -> bool:
        return self.state in (REQUESTED, GRANTED)

    def _to(self, state: str, t: float, **extra) -> None:
        self.events.append(dict(t=round(t, 3), state=state, **extra))
        self.state = state

    def update(self, t: float, footprint: Optional[Sequence[Point]], arm_ready: bool) -> Optional[Dict]:
        """footprint: 지게차 차체 (+ 실은 팔레트) 바닥 다각형 (없으면 지게차가 없는 것). 상태가 바뀌면 그 기록을 돌려줍니다."""
        if not self.active:
            return None
        poly = list(footprint or [])
        self.in_notice = bool(poly) and any(touches(r, poly) for r in self.zones["notice"])
        self.in_hold = bool(poly) and any(touches(r, poly) for r in self.zones["hold"])
        before = len(self.events)
        if self._leaving and not self.in_notice:
            self._leaving = False
        if self._leaving and self.in_hold:
            # 나가던 지게차가 다시 멈춤 구역으로 들어옴 (호 · K 턴으로 적재 자리에 붙는 Forklift B 는 정렬 중에 멈춤 구역을 잠깐
            # 벗어남): 다시 요청한다. 전에는 notice 를 다 벗어나기 전까지 요청하지 않아 허가 없이 멈춤 구역에서 영영 섰다 (2026-12-17)
            self._leaving = False
        if self.state == CLOSED and self.in_notice and not self._leaving:
            self.requests += 1
            self.requested_at, self.granted_at, self._clear_since, self._entered_hold = t, None, None, False
            self._to(REQUESTED, t)
        if self.state == REQUESTED:
            if not self.in_notice:
                self._to(CLOSED, t, reason="left")
            elif arm_ready:
                self.granted_at = t
                self._entered_hold = self.in_hold
                wait = t - (self.requested_at if self.requested_at is not None else t)
                self.waits.append(wait)
                self._to(GRANTED, t, wait_s=round(wait, 2))
        elif self.state == GRANTED:
            if self.in_hold:
                self._entered_hold = True
                self._clear_since = None
            elif self._entered_hold:
                if self._clear_since is None:
                    self._clear_since = t
                if t - self._clear_since >= self.spec.clear_s:
                    self._leaving = self.in_notice
                    self._entered_hold = False
                    self._to(CLOSED, t, reason="cleared")
            elif not self.in_notice:
                self._clear_since = None
                self._to(CLOSED, t, reason="left")
        return self.events[-1] if len(self.events) > before else None

    def summary(self) -> Dict:
        return dict(state=self.state, requests=self.requests, grants=len(self.waits),
                    max_wait_s=round(max(self.waits), 2) if self.waits else 0.0,
                    mean_wait_s=round(sum(self.waits) / len(self.waits), 2) if self.waits else 0.0)
