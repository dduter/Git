"""Forklift B (ABB Flexley F702, Isaac Sim forklift_b.usd) 의 기하와 CPU 기구학 모델.

forklift_b.usd 에서 잰 몸체 좌표 (포크가 향하는 쪽 = 몸체 -X, forklift_safety.fork_heading_to_usd_yaw_deg 와 같음):
  back_wheel_swivel 축 (조향 + 구동 바퀴 하나, 뒤)   x = +0.5775
  앞 롤러 두 쌍 (수동, 고정 축)                     x = -0.910, -0.718  -> 가운데 -0.814
  포크 가운데 (forklift_safety.FORK_CENTER_FROM_ORIGIN_M) x = -1.44
  뒷바퀴 반지름 0.158 m, 조향 한계 ±60 도 (USD)

기준점 P 는 고정 축 가운데입니다. P 의 속도는 늘 지게차 방향(포크 쪽)과 나란하므로 자전거 모델이 그대로 맞습니다.
  x' = v cos(th),  y' = v sin(th),  th' = v tan(delta) / L      (L = 조향 축 - 고정 축 = 1.39 m)
v 는 포크 쪽으로 가면 +, delta 는 back_wheel_swivel 관절 위치 그대로입니다 (전진에서 + 조향이면 반시계로 돎,
forklift_safety 의 "Forward drive: +steer rotates chassis CCW" 와 같음).

뒷바퀴로 조향하므로 포크 쪽으로 갈 때는 조향 바퀴가 뒤에서 끌려갑니다 (앞바퀴 조향 차가 후진하는 것과 같은 꼴).
그래서 Stanley 는 조향 바퀴 대신 P 에서 L 만큼 앞의 가상 앞축(포크 끝 근처)을 기준으로 씁니다 (trackers.py).
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from pathlib import Path
from typing import Dict, Optional, Tuple

FEATURE_DIR = Path(__file__).resolve().parent
DEFAULT_CONFIG = FEATURE_DIR / "config" / "tracking.yaml"


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def load_config(path: Optional[Path] = None) -> Dict:
    import yaml

    with open(path or DEFAULT_CONFIG, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@dataclass(frozen=True)
class ForkliftGeometry:
    steer_axis_x_m: float = 0.5775
    fixed_axle_x_m: float = -0.814
    fork_center_x_m: float = -1.44
    wheel_radius_m: float = 0.158
    steer_limit_rad: float = 0.82
    steer_rate_rad_s: float = 1.2
    forward_wheel_sign: float = -1.0

    @property
    def wheelbase_m(self) -> float:
        return self.steer_axis_x_m - self.fixed_axle_x_m

    @property
    def kappa_max(self) -> float:
        """최대 조향에서 P 가 그리는 원의 곡률 (1/m)."""
        return math.tan(self.steer_limit_rad) / self.wheelbase_m

    @property
    def fork_ahead_of_ref_m(self) -> float:
        """포크 가운데가 P 보다 포크 쪽으로 이만큼 앞 (m)."""
        return self.fixed_axle_x_m - self.fork_center_x_m

    def body_point(self, origin_xy: Tuple[float, float], heading: float, x_local: float) -> Tuple[float, float]:
        """몸체 x 좌표 x_local 인 점의 월드 위치 (몸체 +X = 포크 반대쪽)."""
        return (origin_xy[0] - x_local * math.cos(heading), origin_xy[1] - x_local * math.sin(heading))

    def origin_to_ref(self, origin_xy: Tuple[float, float], heading: float) -> Tuple[float, float]:
        return self.body_point(origin_xy, heading, self.fixed_axle_x_m)

    def ref_to_origin(self, ref_xy: Tuple[float, float], heading: float) -> Tuple[float, float]:
        return (ref_xy[0] + self.fixed_axle_x_m * math.cos(heading), ref_xy[1] + self.fixed_axle_x_m * math.sin(heading))

    def fork_center(self, ref_xy: Tuple[float, float], heading: float) -> Tuple[float, float]:
        d = self.fork_ahead_of_ref_m
        return (ref_xy[0] + d * math.cos(heading), ref_xy[1] + d * math.sin(heading))


def geometry_from_config(cfg: Dict) -> ForkliftGeometry:
    v = cfg.get("vehicle", {})
    base = ForkliftGeometry()
    return replace(
        base,
        **{k: float(v[k]) for k in (
            "steer_axis_x_m", "fixed_axle_x_m", "fork_center_x_m", "wheel_radius_m",
            "steer_limit_rad", "steer_rate_rad_s", "forward_wheel_sign") if k in v},
    )


@dataclass
class VehicleState:
    x: float          # 고정 축 가운데 P (m)
    y: float
    heading: float    # 지게차 방향 = 포크가 향하는 월드 방향 (rad)
    v: float          # 포크 쪽 속도 (m/s, 후진이면 -)
    steer: float      # back_wheel_swivel 관절 위치 (rad)


class KinematicForklift:
    """CPU 기구학 모델: 자전거 모델 + 조향 · 속도 1 차 지연, 조향 속도 · 각도 한계."""

    def __init__(self, geom: ForkliftGeometry, state: VehicleState, *,
                 steer_tau_s: float = 0.08, speed_tau_s: float = 0.25):
        self.geom = geom
        self.s = VehicleState(**state.__dict__)
        self.steer_tau = max(1e-3, float(steer_tau_s))
        self.speed_tau = max(1e-3, float(speed_tau_s))

    def state(self) -> VehicleState:
        return VehicleState(**self.s.__dict__)

    def step(self, v_cmd: float, steer_cmd: float, dt: float) -> VehicleState:
        g, s = self.geom, self.s
        target = max(-g.steer_limit_rad, min(g.steer_limit_rad, float(steer_cmd)))
        d_steer = (target - s.steer) * min(1.0, dt / self.steer_tau)
        lim = g.steer_rate_rad_s * dt * 1.5
        s.steer += max(-lim, min(lim, d_steer))
        s.v += (float(v_cmd) - s.v) * min(1.0, dt / self.speed_tau)
        # 중점 적분
        dth = s.v * math.tan(s.steer) / g.wheelbase_m * dt
        mid = s.heading + 0.5 * dth
        s.x += s.v * math.cos(mid) * dt
        s.y += s.v * math.sin(mid) * dt
        s.heading = wrap_pi(s.heading + dth)
        return self.state()
