"""우회 터널 벨트 · 셔터 · 받침 정지 (rclpy 없이). isaacsim/scene/conveyor_diverter/bypass_tunnel.py 의 TunnelController 를
옮긴 것입니다. Isaac Sim 은 터널 위 드럼을 터널 좌표로 보냅니다: [u (진행 방향), v (왼쪽), z, 받침 중심까지 거리].
규칙을 바꾸면 두 곳을 함께 고칩니다.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Sequence

from .line import BeamGate

BRANCH_BELT, CORNER_BELT, EAST_BELT, STAND_BELT = "Branch", "Corner", "East", "Stand"
TUNNEL_BELTS = (BRANCH_BELT, CORNER_BELT, EAST_BELT, STAND_BELT)


@dataclass(frozen=True)
class TunnelSpec:
    belt_z: float
    half_width: float
    seam_u: float
    end_u: float
    stand_u: float
    stop_lead: float
    hold_u: float
    occupied_radius: float
    drum_rim_radius: float
    shutter_u: float
    shutter_open_before: float
    shutter_close_after: float
    shutter_speed: float
    shutter_height: float
    stop_time: float
    start_time: float
    restart_delay: float
    beam_debounce: float
    stand_beam: bool

    @classmethod
    def from_layout(cls, d: Dict) -> "TunnelSpec":
        spec = cls(**{k: float(d[k]) for k in ("belt_z", "half_width", "seam_u", "end_u", "stand_u", "stop_lead", "hold_u",
                                               "occupied_radius", "drum_rim_radius", "shutter_u", "shutter_open_before",
                                               "shutter_close_after", "shutter_speed", "shutter_height")},
                   stop_time=float(d["stop_time_s"]), start_time=float(d["start_time_s"]),
                   restart_delay=float(d["restart_delay_s"]), beam_debounce=float(d["beam_debounce_s"]),
                   stand_beam=bool(d.get("stand_beam", False)))
        if min(spec.stop_time, spec.start_time, spec.shutter_speed, spec.shutter_height) <= 0.0:
            raise ValueError("repack.tunnel: stop_time_s, start_time_s, shutter_speed, shutter_height 는 0 보다 큽니다")
        return spec


class TunnelLogic:
    """update(t, dt, drums, mouth_busy, stand_blocked) -> 벨트 비율 {Branch, Corner, East, Stand}. shutter = 열림 (0 ~ 1).

    drums: [[u, v, z, 받침까지 거리], ...]. stand_blocked 가 None 이면 (빔이 없는 라인) 드럼 위치로 받침 벨트를 세웁니다.
    """

    def __init__(self, spec: TunnelSpec):
        self.spec = spec
        self.factor: Dict[str, float] = {name: 1.0 for name in TUNNEL_BELTS}
        self.stand_stop = False
        self.hold = False
        self.shutter = 0.0
        self.shutter_wanted = False
        self.holding_since: Optional[float] = None
        self.stops = 0
        self.holds = 0
        self.held_s = 0.0
        self.branch_kept = 0
        self._release_at: Optional[float] = None
        self._branch_kept = False
        self.beam = BeamGate("stand", spec.beam_debounce)

    def _ramp(self, name: str, run: bool, dt: float) -> None:
        f = self.factor[name]
        self.factor[name] = min(1.0, f + dt / self.spec.start_time) if run else max(0.0, f - dt / self.spec.stop_time)

    def update(self, t: float, dt: float, drums: Sequence[Sequence[float]], mouth_busy: bool = False,
               stand_blocked: Optional[bool] = None) -> Dict[str, float]:
        sp = self.spec
        dt = max(0.0, float(dt))
        occupied = arrived = waiting_behind = False
        for u, v, z, d in drums:
            near = d <= sp.occupied_radius
            occupied = occupied or near
            on_lane = abs(v) <= sp.half_width
            if on_lane and z < sp.belt_z + 0.08 and sp.seam_u <= u <= sp.end_u and u >= sp.stand_u - sp.stop_lead:
                arrived = True
            if on_lane and not near and sp.hold_u <= u < sp.stand_u - sp.occupied_radius:
                waiting_behind = True
        self.shutter_wanted = any(abs(v) <= sp.half_width and u >= -sp.drum_rim_radius
                                  and u + sp.drum_rim_radius >= sp.shutter_u - sp.shutter_open_before
                                  and u - sp.drum_rim_radius <= sp.shutter_u + sp.shutter_close_after for u, v, _, _ in drums)
        if stand_blocked is not None:
            event = self.beam.update(t, bool(stand_blocked))
            if event == "blocked" and not self.stand_stop:
                self.stand_stop, self._release_at = True, None
                self.stops += 1
            busy = self.beam.occupied
        else:
            if arrived and not self.stand_stop:
                self.stand_stop, self._release_at = True, None
                self.stops += 1
            busy = occupied
        if self.stand_stop:
            if busy:
                self._release_at = None
            elif self._release_at is None:
                self._release_at = float(t) + sp.restart_delay
            elif t >= self._release_at - 1e-9:
                self.stand_stop, self._release_at = False, None
        hold = self.stand_stop and (waiting_behind or self.hold)
        if hold and not self.hold:
            self.holds += 1
        self.hold = hold
        if hold:
            self.held_s += dt
        keep_branch = hold and mouth_busy
        if keep_branch and not self._branch_kept:
            self.branch_kept += 1
        self._branch_kept = keep_branch
        was_stopped = self.factor[STAND_BELT] <= 0.0
        self._ramp(STAND_BELT, not self.stand_stop, dt)
        for name in (EAST_BELT, CORNER_BELT):
            self._ramp(name, not hold, dt)
        self._ramp(BRANCH_BELT, not hold or mouth_busy, dt)
        if self.factor[STAND_BELT] <= 0.0 and not was_stopped:
            self.holding_since = float(t)
        elif self.factor[STAND_BELT] > 0.0:
            self.holding_since = None
        rate = sp.shutter_speed / sp.shutter_height * dt
        self.shutter = min(1.0, self.shutter + rate) if self.shutter_wanted else max(0.0, self.shutter - rate)
        return dict(self.factor)

    def summary(self) -> Dict:
        return dict(stand_stops=self.stops, stand_beam_passes=self.beam.passed, holds=self.holds, held_s=round(self.held_s, 2),
                    branch_kept=self.branch_kept, speeds={k: round(v, 3) for k, v in self.factor.items()},
                    shutter=round(self.shutter, 3))
