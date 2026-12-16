"""종방향 속도 PID: 조향 제어기 (Stanley · LQI) 가 조향을 맡고, 이 PID 가 바퀴 속도 명령으로 기준 속도를 맞춥니다.

  바퀴 선속도 명령 = 앞먹임 v_ref / cos(조향) + kp e + ki ∫e + kd de/dt      (e = v_ref - 잰 속도, m/s)
- 적분은 i_limit 로 자르고 (anti-windup), 출력 보정은 out_limit 로 자름. 미분은 잰 속도에 걸고 1 차 필터 (d_filter_s).
- v_ref 가 0 이면 (정지 · 방향 전환 · 조향 맞춤) 적분을 비우고 0 을 냄 (구동 관절 감쇠가 브레이크 역할).
- 방향이 바뀌면 (전진 <-> 후진) 적분을 비움.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class SpeedPID:
    kp: float = 0.6
    ki: float = 0.4
    kd: float = 0.02
    i_limit: float = 0.3          # 적분항 크기 한계 (m/s)
    out_limit: float = 0.5        # 보정 (kp + ki + kd) 크기 한계 (m/s)
    d_filter_s: float = 0.05

    def __post_init__(self):
        self.reset()

    def reset(self) -> None:
        self.i_term = 0.0
        self.d_state = 0.0
        self.prev_meas = None
        self.prev_sign = 0
        self.last = {"ff": 0.0, "p": 0.0, "i": 0.0, "d": 0.0}

    def update(self, v_ref: float, v_meas: float, steer: float, dt: float) -> float:
        """바퀴 접점 선속도 명령 (m/s, 포크 쪽 +)."""
        sign = 0 if abs(v_ref) < 1e-6 else (1 if v_ref > 0 else -1)
        if sign == 0:
            self.reset()
            return 0.0
        if sign != self.prev_sign:
            self.i_term = 0.0
            self.prev_meas = None
            self.d_state = 0.0
        self.prev_sign = sign
        e = v_ref - v_meas
        self.i_term = max(-self.i_limit, min(self.i_limit, self.i_term + self.ki * e * dt))
        if self.prev_meas is None:
            d_raw = 0.0
        else:
            d_raw = -(v_meas - self.prev_meas) / max(dt, 1e-6)
        self.prev_meas = v_meas
        a = dt / (self.d_filter_s + dt)
        self.d_state += a * (d_raw - self.d_state)
        corr = self.kp * e + self.i_term + self.kd * self.d_state
        corr = max(-self.out_limit, min(self.out_limit, corr))
        ff = v_ref / max(0.3, math.cos(steer))
        self.last = {"ff": ff, "p": self.kp * e, "i": self.i_term, "d": self.kd * self.d_state}
        return ff + corr


def pid_from_config(cfg: dict) -> SpeedPID:
    c = cfg.get("speed_pid") or {}
    base = SpeedPID()
    return SpeedPID(**{k: float(c.get(k, getattr(base, k))) for k in ("kp", "ki", "kd", "i_limit", "out_limit", "d_filter_s")})
