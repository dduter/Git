"""지게차 승차감 지표: 차체 기울기(도)와 충격(g) 를 프레임마다 재서 `/forklift_b/state` 로 내보냅니다.

Isaac Sim 없이 import 됩니다 (math · collections 만). 값은 순찰 KG 수집기(`telemetry_collector.ingest_forklift_state`)가
`tilt_deg` · `impact_g` 키로 읽어 공정 이력과 원인 추론에 씁니다 (기준 8 도 · 2 g 는 `lifecycle.METRIC_THRESHOLDS`).

- 기울기: 차체 위쪽 축이 수직에서 벌어진 각. 자세 쿼터니언 (w, x, y, z) 에서 구합니다.
- 충격: 짧은 창(`window_s`) 동안의 속도 변화 / 시간 = 평균 가속도의 크기를 g 로. 프레임 한 번의 접촉 잡음은 창 평균으로 눌러
  주행 가감속(보통 0.3 g 아래) 과 부딪힘(수 g) 을 가릅니다.
- 시뮬레이션 배속(`speed_scale`, 순찰 KG 의 FORKLIFT_SPEED_SCALE 과 같은 값): 시간이 배속만큼 빨리 흐르므로 가속도는 배속의 제곱으로 나눠
  실제 시간 기준으로 환산합니다. 이 환산은 가정이라, 실제 충돌 시험 값이 생기면 보정하세요.
- 상태는 `hold_s` 동안 최대값을 붙들어 둡니다. 상태 토픽은 0.5 초 간격이라 한 프레임짜리 값은 놓치기 때문입니다.
"""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Dict, Optional, Sequence, Tuple

GRAVITY_MPS2 = 9.80665


def tilt_deg_from_quat(quat_wxyz: Sequence[float]) -> float:
    """쿼터니언 (w, x, y, z) 의 차체 위쪽 축이 월드 수직에서 벌어진 각 (도). 정규화하지 않은 입력도 받습니다."""
    w, x, y, z = (float(v) for v in quat_wxyz)
    norm = w * w + x * x + y * y + z * z
    if norm <= 0.0:
        return 0.0
    cos_tilt = 1.0 - 2.0 * (x * x + y * y) / norm          # 회전된 z 축의 수직 성분
    return math.degrees(math.acos(max(-1.0, min(1.0, cos_tilt))))


class RideMetrics:
    """프레임마다 `update` 를 부르면 `{tilt_deg, impact_g}` (최근 `hold_s` 동안의 최대값) 를 돌려줍니다."""

    def __init__(self, *, window_s: float = 0.1, hold_s: float = 1.0, speed_scale: float = 1.0) -> None:
        self.window_s = max(1e-3, float(window_s))
        self.hold_s = max(self.window_s, float(hold_s))
        self.accel_divisor = max(0.25, float(speed_scale)) ** 2
        self._t = 0.0
        self._vel: Deque[Tuple[float, Tuple[float, float, float]]] = deque()
        self._peaks: Deque[Tuple[float, float, float]] = deque()   # (시각, 기울기, 충격)

    def reset(self) -> None:
        self._t = 0.0
        self._vel.clear()
        self._peaks.clear()

    def update(self, dt: float, quat_wxyz: Optional[Sequence[float]], vel_xyz: Optional[Sequence[float]]) -> Dict[str, float]:
        self._t += max(0.0, float(dt))
        tilt = tilt_deg_from_quat(quat_wxyz) if quat_wxyz is not None else 0.0

        impact = 0.0
        if vel_xyz is not None:
            v = (float(vel_xyz[0]), float(vel_xyz[1]), float(vel_xyz[2]))
            self._vel.append((self._t, v))
            while len(self._vel) > 2 and self._t - self._vel[1][0] >= self.window_s:
                self._vel.popleft()                              # 창보다 오래된 표본 (바로 다음 표본이 창 안이면 버림)
            t0, v0 = self._vel[0]
            span = self._t - t0
            if span >= self.window_s * 0.5:                      # 표본이 너무 가까우면 잡음이라 건너뜀
                dv = math.sqrt(sum((a - b) ** 2 for a, b in zip(v, v0)))
                impact = dv / span / GRAVITY_MPS2 / self.accel_divisor

        self._peaks.append((self._t, tilt, impact))
        while self._peaks and self._t - self._peaks[0][0] > self.hold_s:
            self._peaks.popleft()
        return {
            "tilt_deg": round(max(p[1] for p in self._peaks), 2),
            "impact_g": round(max(p[2] for p in self._peaks), 3),
        }
