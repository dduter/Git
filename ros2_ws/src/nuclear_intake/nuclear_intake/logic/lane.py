"""오버팩 팔레트 레인 벨트 · 이송대 · 출구 문 (rclpy 없이). isaacsim/scene/conveyor_diverter/overpack_cell.py 의
PalletLaneController 를 옮긴 것입니다. Isaac Sim 은 오버팩 팔레트를 레인 좌표로 보냅니다: [a (들어오는 방향), b (나가는 방향)],
적재 지점이 원점. 규칙을 바꾸면 두 곳을 함께 고칩니다.

체결 정지 지점 (layout 의 lane.seal_b): 출구 벨트가 팔레트를 적재 지점에서 seal_b 간 곳에 세우고 (Isaac Sim 에는
seal_hold 로 알림) seal_release() 를 기다립니다. 그 팔레트로는 문을 열지 않다가 풀린 뒤 보냅니다: 정지 지점이 문 앞
(door_open_before 안)이면 문이 다 열린 뒤, 멀면 바로 벨트를 돌립니다 (문은 다가갈 때 열림).
정지 지점까지의 벨트가 비어야 다음 오버팩을 내보냅니다 (can_ship).
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Sequence

LANE_IN, TRANSFER, LANE_EXIT = "LaneIn", "Transfer", "LaneExit"
LANE_BELTS = (LANE_IN, TRANSFER, LANE_EXIT)
IN, HOLD, OUT = "in", "hold", "out"


@dataclass(frozen=True)
class LaneSpec:
    lane_half: float
    pallet_half: float
    lead: float
    hold_gap: float
    exit_b: float
    dock_restart_delay: float
    door_b: float
    door_open_before: float
    door_close_after: float
    door_speed: float
    door_width: float
    stop_time: float
    start_time: float
    seal_stand_in: float
    seal_b: Optional[float] = None          # 체결 정지 지점 (적재 지점에서 나가는 방향으로, m). None 이면 없음 (덮개 없는 라인)
    seal_clear: float = 0.15                # 정지 지점을 이만큼 지나면 벗어난 것

    @classmethod
    def from_layout(cls, d: Dict) -> "LaneSpec":
        spec = cls(**{k: float(d[k]) for k in ("lane_half", "pallet_half", "lead", "hold_gap", "exit_b", "door_b",
                                               "door_open_before", "door_close_after", "door_speed", "door_width")},
                   dock_restart_delay=float(d["dock_restart_delay_s"]), stop_time=float(d["stop_time_s"]),
                   start_time=float(d["start_time_s"]), seal_stand_in=float(d["seal_stand_in_s"]),
                   seal_b=None if d.get("seal_b") is None else float(d["seal_b"]), seal_clear=float(d.get("seal_clear", 0.15)))
        if min(spec.stop_time, spec.start_time, spec.door_speed, spec.door_width) <= 0.0:
            raise ValueError("repack.lane: stop_time_s, start_time_s, door_speed, door_width 는 0 보다 큽니다")
        return spec


class LaneLogic:
    """update(t, dt, pallets) -> 벨트 비율 {LaneIn, Transfer, LaneExit}. mode (in | hold | out), door (0 ~ 1).

    처음 오버팩은 적재 지점에 놓고 시작하므로 hold 로 시작합니다 (Isaac Sim 의 start_holding). ship() 으로 내보냅니다.
    """

    def __init__(self, spec: LaneSpec, *, start_holding_at: Optional[float] = 0.0):
        self.spec = spec
        self.factor: Dict[str, float] = {LANE_IN: 1.0, TRANSFER: 1.0, LANE_EXIT: 1.0}
        self.mode = IN
        self.holding_since: Optional[float] = None
        self.dock_stop = False
        self.dock_since: Optional[float] = None
        self.door = 0.0
        self.ships = 0
        self.arrivals = 0
        self._dock_release_at: Optional[float] = None
        self._ship = False
        self.seal_stop = False                  # 체결 정지 지점의 팔레트 때문에 출구 벨트를 세움
        self.seal_since: Optional[float] = None
        self.seal_stops = 0
        self._seal_released = False
        self._seal_busy = False                 # 이송대를 나서 정지 지점을 벗어나지 않은 팔레트가 있음
        if start_holding_at is not None:
            self.mode, self.holding_since = HOLD, float(start_holding_at)
            self.factor[TRANSFER] = 0.0
            self.arrivals += 1

    @property
    def can_ship(self) -> bool:
        return self.mode == HOLD and not self.dock_stop and not self._seal_busy

    @property
    def seal_hold(self) -> bool:
        """Isaac Sim 에 알릴 값: 정지 지점에 팔레트를 잡아 두는 중 (풀기 전)."""
        return bool(self.seal_stop and not self._seal_released)

    def seal_release(self) -> None:
        """정지 지점에 선 팔레트를 보냅니다 (Isaac Sim 의 seal 토픽 released: 볼트 체결이 끝나 잡은 것을 풂)."""
        self._seal_released = True

    def ship(self) -> bool:
        if not self.can_ship:
            return False
        self._ship = True
        return True

    def _ramp(self, name: str, run: bool, dt: float) -> None:
        f = self.factor[name]
        self.factor[name] = min(1.0, f + dt / self.spec.start_time) if run else max(0.0, f - dt / self.spec.stop_time)

    def update(self, t: float, dt: float, pallets: Sequence[Sequence[float]]) -> Dict[str, float]:
        sp = self.spec
        dt = max(0.0, float(dt))
        h, p = sp.lane_half, sp.pallet_half
        ab = [(float(a), float(b)) for a, b in pallets]
        on_transfer = [abs(a) <= h + 1e-9 and abs(b) <= h + 1e-9 for a, b in ab]
        if self.mode == IN:
            arrived = any(on and a >= -sp.lead for (a, _), on in zip(ab, on_transfer))
            self._ramp(TRANSFER, not arrived, dt)
            if arrived and self.factor[TRANSFER] <= 0.0:
                self.mode, self.holding_since = HOLD, float(t)
                self.arrivals += 1
        elif self.mode == HOLD:
            self.factor[TRANSFER] = 0.0
            if self._ship:
                self.mode, self._ship, self.holding_since = OUT, False, None
                self.ships += 1
        else:
            self._ramp(TRANSFER, True, dt)
            leaving = [b for (a, b) in ab if abs(a) <= h and b > -h]
            if all(b - p > h + 0.05 for b in leaving):
                self.mode = IN
                self.factor[TRANSFER] = 0.0
        waiting = any(a < -h and a + p >= -h - sp.hold_gap - sp.lead and abs(b) <= h for a, b in ab)
        accept = self.mode == IN and not any(on_transfer)
        self._ramp(LANE_IN, not waiting or accept, dt)
        on_exit = [(a, b) for a, b in ab if abs(a) <= h and b > h - p]
        docked = any(b >= sp.exit_b - sp.lead for _, b in on_exit)
        near_dock = any(abs(b - sp.exit_b) <= p for _, b in on_exit)
        if docked and not self.dock_stop:
            self.dock_stop, self._dock_release_at = True, None
        if self.dock_stop:
            if near_dock:
                self._dock_release_at = None
            elif self._dock_release_at is None:
                self._dock_release_at = float(t) + sp.dock_restart_delay
            elif t >= self._dock_release_at - 1e-9:
                self.dock_stop, self._dock_release_at = False, None
        held = []                               # 정지 지점에 잡아 둔 팔레트 (문을 열지 않음)
        if sp.seal_b is not None:
            before = [b for _, b in on_exit if b <= sp.seal_b + sp.seal_clear]
            zone = [b for b in before if b >= sp.seal_b - sp.lead]
            self._seal_busy = bool(before)
            if not zone:
                self.seal_stop, self._seal_released = False, False
                held = before                   # 정지 지점으로 가는 중
            elif not self._seal_released:
                if not self.seal_stop:
                    self.seal_stops += 1
                self.seal_stop = True
                held = before
            else:
                # 보냄: 정지 지점이 문 앞 (door_open_before 안) 이면 문이 다 열릴 때까지 세워 두고, 멀면 바로 돌립니다
                # (가는 동안 다른 팔레트처럼 문이 열림). 멀 때도 기다리면 문은 팔레트가 오기를, 벨트는 문을 기다려 멈춥니다.
                near_door = sp.seal_b + p >= sp.door_b - sp.door_open_before
                self.seal_stop = near_door and self.door < 1.0 - 1e-6
        was = self.factor[LANE_EXIT]
        self._ramp(LANE_EXIT, not self.dock_stop and not self.seal_stop, dt)
        if self.factor[LANE_EXIT] <= 0.0 < was:
            self.dock_since = float(t)
        elif self.factor[LANE_EXIT] > 0.0:
            self.dock_since = None
        if self.seal_stop and not self._seal_released and self.factor[LANE_EXIT] <= 0.0:
            self.seal_since = float(t) if self.seal_since is None else self.seal_since
        else:
            self.seal_since = None
        want = any(b + p >= sp.door_b - sp.door_open_before and b - p <= sp.door_b + sp.door_close_after
                   for _, b in on_exit if b not in held)
        rate = sp.door_speed / (sp.door_width / 2.0) * dt
        self.door = min(1.0, self.door + rate) if want else max(0.0, self.door - rate)
        return dict(self.factor)

    def summary(self) -> Dict:
        return dict(mode=self.mode, arrivals=self.arrivals, ships=self.ships, dock_stop=self.dock_stop,
                    seal_stops=self.seal_stops, seal_hold=self.seal_hold,
                    speeds={k: round(v, 3) for k, v in self.factor.items()}, door=round(self.door, 3))
