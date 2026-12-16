"""외란을 넣은 CPU 기구학 모델 (벤치마크용). KinematicForklift 자리에 그대로 씀 (state() · step()).

참값과 잰 값을 나눕니다. state() 는 잰 값 (잡음 · 조향 각도계 치우침 포함), step() 은 참값으로 적분합니다.
  - 조향 지연: 참 1 차 지연 steer_tau_s (제어기 모델은 0.08 s 라고 생각함)
  - 조향 치우침 steer_bias_rad: 바퀴 실제 각 = 조향 관절 + 치우침 (각도계는 관절을 읽어서 모름)
  - 곡률 치우침 curv_bias: 방향 변화율에 v * curv_bias 가 더해짐 (짐 쏠림 · 바퀴 지름 차)
  - 옆 미끄럼 lat_slip: 차체 왼쪽으로 |v| * lat_slip 의 옆 속도 (기운 바닥)
  - 바퀴 미끄럼 wheel_slip: 속도 명령의 일부를 잃음
  - 측정 잡음: 위치 · 방향 · 조향 · 속도 (가우시안, seed 고정)
"""
from __future__ import annotations

import math
from typing import Dict, Optional

import numpy as np

from forklift_b.path_tracking.vehicle_model import ForkliftGeometry, VehicleState, wrap_pi

DEFAULT_DISTURBANCE = {
    "steer_tau_s": 0.15, "speed_tau_s": 0.25, "steer_bias_rad": 0.03, "curv_bias": 0.02, "lat_slip": 0.02,
    "wheel_slip": 0.10, "noise_xy_m": 0.005, "noise_heading_rad": 0.003, "noise_steer_rad": 0.003, "noise_v_mps": 0.01,
}


class DisturbedForklift:
    def __init__(self, geom: ForkliftGeometry, state: VehicleState, *, seed: int = 0, steer_tau_s: float = 0.15,
                 speed_tau_s: float = 0.25, steer_bias_rad: float = 0.03, curv_bias: float = 0.02, lat_slip: float = 0.02,
                 wheel_slip: float = 0.10, noise_xy_m: float = 0.005, noise_heading_rad: float = 0.003,
                 noise_steer_rad: float = 0.003, noise_v_mps: float = 0.01):
        self.geom = geom
        self.s = VehicleState(**state.__dict__)
        self.steer_tau = max(1e-3, float(steer_tau_s))
        self.speed_tau = max(1e-3, float(speed_tau_s))
        self.bias = float(steer_bias_rad)
        self.curv_bias = float(curv_bias)
        self.lat_slip = float(lat_slip)
        self.wheel_slip = float(wheel_slip)
        self.noise = (float(noise_xy_m), float(noise_heading_rad), float(noise_steer_rad), float(noise_v_mps))
        self.rng = np.random.default_rng(int(seed))

    def true_state(self) -> VehicleState:
        return VehicleState(**self.s.__dict__)

    def state(self) -> VehicleState:
        s = self.s
        nxy, nh, nst, nv = self.noise
        r = self.rng.normal(size=5)
        return VehicleState(s.x + nxy * r[0], s.y + nxy * r[1], wrap_pi(s.heading + nh * r[2]), s.v + nv * r[4],
                            s.steer + nst * r[3])

    def step(self, v_cmd: float, steer_cmd: float, dt: float) -> VehicleState:
        g, s = self.geom, self.s
        target = max(-g.steer_limit_rad, min(g.steer_limit_rad, float(steer_cmd)))
        d_steer = (target - s.steer) * min(1.0, dt / self.steer_tau)
        lim = g.steer_rate_rad_s * dt * 1.5
        s.steer += max(-lim, min(lim, d_steer))
        s.v += (float(v_cmd) * (1.0 - self.wheel_slip) - s.v) * min(1.0, dt / self.speed_tau)
        wheel = s.steer + self.bias
        dth = (s.v * math.tan(wheel) / g.wheelbase_m + s.v * self.curv_bias) * dt
        mid = s.heading + 0.5 * dth
        lat = abs(s.v) * self.lat_slip
        s.x += (s.v * math.cos(mid) - lat * math.sin(mid)) * dt
        s.y += (s.v * math.sin(mid) + lat * math.cos(mid)) * dt
        s.heading = wrap_pi(s.heading + dth)
        return self.state()


def disturbance_settings(cfg: Optional[Dict] = None, **override) -> Dict:
    out = dict(DEFAULT_DISTURBANCE)
    out.update({k: float(v) for k, v in ((cfg or {}).get("disturbance") or {}).items()})
    out.update(override)
    return out
