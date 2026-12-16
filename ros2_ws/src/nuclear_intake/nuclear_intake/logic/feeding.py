"""투입 일정. 투입 간격은 본선 벨트가 돈 시간(정격 속도로 환산)으로 셉니다: 본선 벨트가 선 동안에는 투입도 미뤄집니다
(isaacsim/scene/conveyor_diverter/line_runtime.py 의 local 투입과 같음).

  feeder.advance(dt, main_ratio)   매 스텝: 본선 벨트가 돈 시간을 더함
  feeder.due(t, running)           지금 투입을 요청할지 (요청 중이 아니고, 개수가 남았고, 간격이 됐고, 다시 시도할 때가 됨)
  feeder.started() / finished(ok, t)   요청을 보냄 / 답을 받음 (실패면 retry_s 뒤 다시)
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class FeedPlan:
    interval_s: float
    count: int                              # 0 = 계속
    first_delay_s: float

    def __post_init__(self):
        if not self.interval_s > 0.0 or self.count < 0 or self.first_delay_s < 0.0:
            raise ValueError("투입: interval_s > 0, count >= 0, first_delay_s >= 0 입니다")


class Feeder:
    def __init__(self, plan: FeedPlan, retry_s: float = 0.5):
        if not retry_s > 0.0:
            raise ValueError("retry_s 는 0 보다 커야 합니다")
        self.plan = plan
        self.retry_s = float(retry_s)
        self.fed = 0
        self.refused = 0                    # 투입 자리가 비지 않는 등으로 거절된 횟수
        self.belt_time = 0.0
        self.next_at = plan.first_delay_s
        self.pending = False
        self._retry_at = 0.0
        self.last_message = ""

    def set_plan(self, interval_s: Optional[float] = None, count: Optional[int] = None) -> None:
        """manager 가 바꾼 간격 · 개수 (None 이면 그대로). 다음 투입 시각은 바꾸지 않습니다."""
        self.plan = FeedPlan(self.plan.interval_s if interval_s is None else float(interval_s),
                             self.plan.count if count is None else int(count), self.plan.first_delay_s)

    @property
    def done(self) -> bool:
        return self.plan.count > 0 and self.fed >= self.plan.count

    def advance(self, dt: float, main_ratio: float) -> None:
        self.belt_time += max(0.0, float(dt)) * max(0.0, min(1.0, float(main_ratio)))

    def due(self, t: float, running: bool) -> bool:
        return bool(running and not self.pending and not self.done and self.belt_time >= self.next_at
                    and t >= self._retry_at)

    def started(self) -> None:
        self.pending = True

    def finished(self, success: bool, t: float, message: str = "") -> None:
        self.pending = False
        self.last_message = str(message)
        if success:
            self.fed += 1
            self.next_at += self.plan.interval_s
        else:
            self.refused += 1
            self._retry_at = float(t) + self.retry_s
