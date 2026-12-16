"""본선 제어 로직: 광전 센서 통과 판정, 분기 암, 끝 구간 정지.

isaacsim/scene/conveyor_diverter/diverter.py 의 BeamGate · DiverterController · LineController · OutfeedController 를
옮긴 것입니다 (규칙 그대로). Isaac Sim 의 local 제어(intake_line.sh --control local)는 그쪽을 쓰므로 규칙을 바꾸면 두 곳을 함께 고칩니다.
형상은 쓰지 않고, Isaac Sim 이 보내는 라인 배치(/intake/sim/layout)의 이름 · 시간 값만 씁니다. rclpy 없이 import 합니다.

  BeamGate            빔이 가려졌다 풀리는 것으로 "드럼이 지났다"를 판정 (debounce 보다 짧은 깜빡임은 무시)
  DiverterController  분기점 하나: 입구 빔이 가려지면 줄의 맨 앞 경로대로 암을 맞추고, 출구 빔으로 지나간 쪽을 확인
  LineController      분기점들을 이은 라인: 라인 경로(straight | divert | decon)를 받아 각 분기점에 차례로 넘김
  OutfeedController   끝 구간 정지: 끝 빔이 가려지면 끝 구간 벨트를 세우고, 필요하면 본선 벨트도 함께 세움
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

STRAIGHT, DIVERT = "straight", "divert"
ROUTES = (STRAIGHT, DIVERT)                 # 분기점 하나에서의 경로
ENTRY_BEAM = "entry"
EXIT_BEAM = {STRAIGHT: "main_exit", DIVERT: "branch_exit"}


@dataclass(frozen=True)
class JunctionSpec:
    """분기점 하나 (라인 배치의 junctions 한 줄)."""
    name: str
    route: str                              # 이 분기로 빠지는 드럼의 라인 경로 이름 (divert | decon)
    beams: Tuple[str, ...]
    arm_open_deg: float
    arm_swing_time: float
    beam_debounce: float

    def __post_init__(self):
        missing = {ENTRY_BEAM, *EXIT_BEAM.values()} - set(self.beams)
        if missing:
            raise ValueError(f"분기점 {self.name}: 빔 {sorted(missing)} 이 없습니다")
        if self.route == STRAIGHT:
            raise ValueError(f"분기점 {self.name}: route 는 {STRAIGHT!r} 일 수 없습니다")
        if not (self.arm_open_deg > 0.0 and self.arm_swing_time > 0.0 and self.beam_debounce >= 0.0):
            raise ValueError(f"분기점 {self.name}: arm_open_deg, arm_swing_time_s 는 0 보다 크고 debounce 는 0 이상입니다")


@dataclass(frozen=True)
class EndStopSpec:
    """끝 구간 정지 (라인 배치의 end_stop)."""
    junction: str                           # 끝 빔을 가진 분기점 (첫 분기점)
    end_beam: str
    entry_junction: str                     # 끝 구간 입구 빔(마지막 분기점의 본선 출구 빔)을 가진 분기점
    entry_beam: str
    stop_time: float
    start_time: float
    restart_delay: float
    entry_guard: float
    belt_speed: float
    beam_debounce: float

    def __post_init__(self):
        if not (self.stop_time > 0.0 and self.start_time > 0.0 and self.restart_delay >= 0.0 and self.belt_speed > 0.0):
            raise ValueError("end_stop: stop_time_s, start_time_s, 벨트 속도는 0 보다 크고 restart_delay_s 는 0 이상입니다")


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
        self.occupied = False
        self.passed = 0
        self.blocked_at: Optional[float] = None
        self.passes: List[Tuple[float, float]] = []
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
    route: str
    routed: bool
    entered_at: float
    exited_at: Optional[float] = None
    exited_via: Optional[str] = None
    arm_ready: Optional[bool] = None

    @property
    def ok(self) -> bool:
        return self.exited_via == self.route


@dataclass
class DiverterController:
    """빔 세 개와 경로 요청으로 스윙 암의 목표 각도를 정합니다.

      request(route)                 다음에 들어올 드럼의 경로를 줄 세웁니다
      update(t, dt, blocked)         매 스텝: {빔 이름: 가려짐} -> 암 각도 (도)

    입구 빔이 가려지면 줄의 맨 앞 경로를 꺼내 암 목표를 맞추고 (요청이 없으면 straight), 출구 빔이 풀리면 그 드럼은 지나간
    것입니다. 분기점이 비면 암을 닫습니다. 앞 드럼이 아직 분기점에 있는데 다음 드럼이 입구 빔에 닿으면 spacing_violations 에
    적고, 두 드럼의 경로가 다르면 암을 바꾸지 않습니다.
    """
    spec: JunctionSpec
    angle: float = 0.0
    target: float = 0.0
    queue: List[str] = field(default_factory=list)
    in_junction: List[DrumPass] = field(default_factory=list)
    done: List[DrumPass] = field(default_factory=list)
    spacing_violations: int = 0
    events: List[Tuple[float, str, str]] = field(default_factory=list)

    def __post_init__(self):
        self.gates = {name: BeamGate(name, self.spec.beam_debounce) for name in self.spec.beams}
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
            if name == ENTRY_BEAM and event == "blocked":
                routed = bool(self.queue)
                route = self.queue.pop(0) if routed else STRAIGHT
                self._count += 1
                record = DrumPass(self._count, route, routed, float(t))
                if self.in_junction:
                    self.spacing_violations += 1
                if not self.in_junction or self.in_junction[-1].route == route:
                    self.target = self._angle_for(route)
                self.in_junction.append(record)
            elif name == ENTRY_BEAM and event == "cleared":
                waiting = [d for d in self.in_junction if d.arm_ready is None]
                if waiting:
                    waiting[0].arm_ready = abs(self.angle - self._angle_for(waiting[0].route)) < 0.5
            elif event == "cleared" and name in EXIT_BEAM.values() and self.in_junction:
                record = self.in_junction.pop(0)
                record.exited_at, record.exited_via = float(t), next(r for r, b in EXIT_BEAM.items() if b == name)
                self.done.append(record)
                self.target = self._angle_for(self.in_junction[0].route) if self.in_junction else 0.0
        step = self.arm_rate * max(0.0, float(dt))
        self.angle += max(-step, min(step, self.target - self.angle))
        return self.angle


# ---------------------------------------------------------------------------------------- 라인 제어
@dataclass
class LinePass:
    """라인을 지나는 드럼 하나의 기록 (분기점들을 거치며 채워집니다)."""
    index: int
    route: str
    routed: bool
    exited_via: Optional[str] = None
    arm_ready: Optional[bool] = None
    exited_at: Optional[float] = None
    junctions: List[Tuple[str, DrumPass]] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return self.exited_via == self.route


class LineController:
    """분기점을 상류부터 이어 놓은 라인의 제어기. 분기점마다 DiverterController 가 하나씩 있습니다.

      index = request(route)           게이트 판정이 나올 때마다: 다음에 들어올 드럼의 라인 경로를 줄 세웁니다
      angles = update(t, dt, blocked)  매 스텝: {분기점 이름: {빔 이름: 가려짐}} -> {분기점 이름: 암 각도}

    첫 분기점은 request 한 순서대로 경로를 받고, 다음 분기점은 앞 분기점의 본선 출구 빔이 가려질 때 그 드럼의 경로를 받습니다.
    """

    def __init__(self, specs: Sequence[JunctionSpec]):
        self.specs = tuple(specs)
        if not self.specs:
            raise ValueError("분기점이 하나는 있어야 합니다")
        self.controllers = [DiverterController(spec) for spec in self.specs]
        self.routes = (STRAIGHT,) + tuple(spec.route for spec in self.specs)
        if len(set(self.routes)) != len(self.routes):
            raise ValueError(f"분기점마다 route 가 달라야 합니다: {self.routes}")
        self.done: List[LinePass] = []
        self._count = 0
        self._arriving: List[List[LinePass]] = [[] for _ in self.specs]
        self._inside: List[Dict[int, LinePass]] = [{} for _ in self.specs]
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
                if junction.routed and self._arriving[k]:
                    record = self._arriving[k].pop(0)
                else:
                    self._count += 1
                    record = LinePass(self._count, STRAIGHT, False)
                record.junctions.append((spec.name, junction))
                self._inside[k][junction.index] = record
            for _, name, event in controller.events[events:]:
                if k < last and name == EXIT_BEAM[STRAIGHT] and event == "blocked":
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
            passed={spec.name: {name: gate.passed for name, gate in controller.gates.items()}
                    for spec, controller in zip(self.specs, self.controllers)},
            spacing_violations=self.spacing_violations,
            arm_angle_deg={spec.name: round(controller.angle, 2) for spec, controller in zip(self.specs, self.controllers)},
            in_line=sum(len(c.in_junction) for c in self.controllers),
        )


class OutfeedController:
    """끝 구간 정지 제어. 매 스텝 update() 에 두 빔의 값을 넣으면 (끝 구간 벨트, 본선 벨트)의 속도 비율(0 ~ 1)을 돌려줍니다.

      끝 빔이 가려짐            끝 구간 벨트를 stop_time 동안 줄여 세웁니다 (드럼 중심이 픽업 지점에 멈춤)
      끝 빔이 풀림              restart_delay 뒤에 start_time 동안 올려 다시 돌립니다
      끝 구간을 세우는 동안     입구 빔이 가려져 있거나, 막 올라온 드럼이 입구에서 entry_guard 만큼 가지 못했으면 본선 벨트도
                                함께 세웁니다.
    """

    def __init__(self, spec: EndStopSpec):
        self.config = spec
        self.end = BeamGate(spec.end_beam, spec.beam_debounce)
        self.entry = BeamGate("outfeed_entry", spec.beam_debounce)
        self.outfeed = 1.0
        self.main = 1.0
        self.stops = 0
        self.main_holds = 0
        self.main_held_s = 0.0
        self.holding_since: Optional[float] = None
        self.log: List[Tuple[float, Optional[float]]] = []
        self._release_at: Optional[float] = None
        self._since_entry = float("inf")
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
        self._since_entry += self.config.belt_speed * self.outfeed * dt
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
