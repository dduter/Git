"""Forklift C (NVIDIA Isaac Sim 공식 에셋 ``Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd``) 의 기하 · 애커먼 조향 · 바퀴 속도.

forklift_c.usd (Isaac Sim 5.1 에셋, 루트 scale 0.01 이라 몸체 좌표는 cm, 아래는 m 로 바꾼 값) 에서 읽은 몸체 좌표.
포크가 향하는 쪽 = 몸체 +X, 왼쪽 = +Y:
  앞바퀴 두 개 (고정 축)            left/right_front_wheel_joint   x +0.2688, y ±0.5974, 반지름 0.323 m
  뒷바퀴 조향 축 (킹핀) 두 개       left/right_rotator_joint       x -1.3859, y ±0.4061, 한계 ±45 도
  뒷바퀴 (조향 0 일 때 가운데)      left/right_back_wheel_joint    x -1.3833, y ±0.6223, 반지름 0.2565 m
  리프트                            lift_joint (직선, 몸체 +Z)
  외곽                              x -1.867 ~ +1.867 (포크 끝), y ±0.682, 높이 2.174 m
Forklift B (forklift_b.usd: 길이 3.03 m, 폭 1.13 m) 보다 길이 0.70 m, 폭 0.23 m 큽니다.

기준점 P = 앞바퀴 축 가운데 (몸체 x +0.2688). 축간거리 L = 앞바퀴 축 - 킹핀 축 = 1.6547 m.
자전거 모델의 조향 delta 는 forklift_b/path_tracking 과 같은 뜻입니다: th' = v tan(delta) / L (v 는 포크 쪽 +).
뒷바퀴로 조향하므로 왼쪽으로 돌 때 (delta > 0) 뒷바퀴는 오른쪽 (시계 방향) 으로 꺾입니다.

애커먼: 회전 중심이 앞바퀴 축 연장선 위에 오도록 두 뒷바퀴를 따로 꺾습니다 (킹핀 y_i, 왼쪽 +).
  뒷바퀴 i 의 실제 각 (몸체 기준, 반시계 +)  phi_i = -atan( tan(delta) / (1 - tan(delta) y_i / L) )
킹핀에서 바퀴 가운데까지 옆으로 0.216 m 떨어져 있지만, 킹핀이 이 조건을 만족하면 바퀴 접점 속도의 옆 성분이
그 오프셋과 상관없이 0 이 됩니다 (접점 속도 식에서 오프셋 항이 지워짐).
안쪽 바퀴가 관절 한계 45 도에 닿는 delta 는 0.677 rad (최소 회전 반지름 2.06 m).

관절 부호 (USD 에서 읽음, Isaac Sim 실행으로는 아직 확인하지 않음):
  rotator 관절: body0 = body, 축 = 몸체 +Z  -> 관절 + = 위에서 보아 반시계 (steer_joint_sign +1)
  바퀴 관절:     body0 = body 또는 rotator, 축 = 몸체 +Y -> 관절 + 로 돌면 포크 쪽으로 굴러감 (drive_joint_sign +1)
둘 중 하나가 반대면 config 의 forklift_c.geometry 에서 부호만 바꿉니다.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
import math
from typing import Dict, Optional, Tuple

JOINTS = {
    "front_left": "left_front_wheel_joint",
    "front_right": "right_front_wheel_joint",
    "rear_left": "left_back_wheel_joint",
    "rear_right": "right_back_wheel_joint",
    "steer_left": "left_rotator_joint",
    "steer_right": "right_rotator_joint",
    "lift": "lift_joint",
}
FRONT_WHEELS = ("front_left", "front_right")
REAR_WHEELS = ("rear_left", "rear_right")


@dataclass(frozen=True)
class ForkliftCSpec:
    """forklift_c.usd 몸체 좌표 (m). 원점 = USD 루트, 포크 쪽 +X, 왼쪽 +Y."""
    front_axle_x_m: float = 0.2688
    front_track_half_m: float = 0.5974
    front_wheel_radius_m: float = 0.323
    kingpin_x_m: float = -1.3859
    kingpin_half_m: float = 0.4061
    rear_wheel_x_m: float = -1.3833
    rear_wheel_half_m: float = 0.6223
    rear_wheel_radius_m: float = 0.2565
    steer_joint_limit_rad: float = math.radians(45.0)
    steer_joint_sign: float = 1.0
    drive_joint_sign: float = 1.0
    body_front_x_m: float = 1.867          # 포크 끝
    body_rear_x_m: float = -1.867          # 차체 뒤 (평형추)
    body_half_width_m: float = 0.682       # 뒷바퀴 바깥
    fork_center_x_m: float = 1.32          # 포크 가운데 (리프트 x 0.54 ~ 1.867 중 포크 부분 가운데, 어림값)

    @property
    def wheelbase_m(self) -> float:
        return self.front_axle_x_m - self.kingpin_x_m

    @property
    def ref_ahead_of_origin_m(self) -> float:
        """기준점 P 가 USD 원점보다 포크 쪽으로 이만큼 앞 (m)."""
        return self.front_axle_x_m


def spec_from_config(cfg: Dict) -> ForkliftCSpec:
    g = ((cfg.get("forklift_c") or {}).get("geometry")) or {}
    base = ForkliftCSpec()
    kw = {}
    for f in fields(base):
        if f.name in g:
            kw[f.name] = float(g[f.name])
    if "steer_joint_limit_deg" in g:
        kw["steer_joint_limit_rad"] = math.radians(float(g["steer_joint_limit_deg"]))
    return ForkliftCSpec(**{**{f.name: getattr(base, f.name) for f in fields(base)}, **kw})


def max_bicycle_steer(spec: ForkliftCSpec) -> float:
    """안쪽 뒷바퀴가 관절 한계에 닿는 자전거 조향각 (rad)."""
    tl = math.tan(spec.steer_joint_limit_rad)
    return math.atan(tl / (1.0 + tl * spec.kingpin_half_m / spec.wheelbase_m))


def vehicle_section(spec: ForkliftCSpec, vehicle: Optional[Dict] = None) -> Dict:
    """forklift_b/path_tracking 의 ForkliftGeometry 규약 (포크 쪽이 -x 인 몸체 좌표) 으로 바꾼 config 의 vehicle 부분.

    path_tracking (Forklift B 기준) 은 몸체 -X 가 포크 쪽이라, Forklift C 의 x 를 뒤집어 넣습니다.
    조향 축 = 킹핀 축, 고정 축 = 앞바퀴 축, 바퀴 반지름 = 앞바퀴 (구동)."""
    out = dict(vehicle or {})
    out.update({
        "steer_axis_x_m": -spec.kingpin_x_m,
        "fixed_axle_x_m": -spec.front_axle_x_m,
        "fork_center_x_m": -spec.fork_center_x_m,
        "wheel_radius_m": spec.front_wheel_radius_m,
        "forward_wheel_sign": spec.drive_joint_sign,
    })
    lim = max_bicycle_steer(spec)
    out["steer_limit_rad"] = min(float(out.get("steer_limit_rad", lim)), lim)
    return out


def footprint_section(spec: ForkliftCSpec, footprint: Optional[Dict] = None) -> Dict:
    """차체 외곽 (기준점 P 기준). config 에 값이 있으면 그 값을 씀."""
    out = {
        "front_m": spec.body_front_x_m - spec.front_axle_x_m,
        "rear_m": spec.front_axle_x_m - spec.body_rear_x_m,
        "half_width_m": spec.body_half_width_m,
    }
    out.update(footprint or {})
    return out


def ackermann_angles(spec: ForkliftCSpec, delta: float) -> Tuple[float, float]:
    """자전거 조향 delta -> (왼쪽, 오른쪽) 뒷바퀴의 실제 각 (몸체 기준, 반시계 +, rad)."""
    t = math.tan(float(delta))
    L = spec.wheelbase_m
    out = []
    for y in (spec.kingpin_half_m, -spec.kingpin_half_m):
        den = 1.0 - t * y / L
        if den < 1e-3:
            den = 1e-3
        out.append(-math.atan(t / den))
    return out[0], out[1]


def steer_joint_targets(spec: ForkliftCSpec, delta: float) -> Tuple[float, float]:
    """자전거 조향 delta -> (left_rotator_joint, right_rotator_joint) 위치 목표 (rad, 한계로 자름)."""
    lim = spec.steer_joint_limit_rad
    a, b = ackermann_angles(spec, delta)
    s = spec.steer_joint_sign
    return (max(-lim, min(lim, s * a)), max(-lim, min(lim, s * b)))


def bicycle_steer_from_joints(spec: ForkliftCSpec, q_left: float, q_right: float) -> float:
    """두 rotator 관절 위치 -> 자전거 조향 delta (두 바퀴에서 거꾸로 푼 값의 평균)."""
    L = spec.wheelbase_m
    est = []
    for q, y in ((q_left, spec.kingpin_half_m), (q_right, -spec.kingpin_half_m)):
        u = -math.tan(float(q) / spec.steer_joint_sign)          # = tan(delta) / (1 - tan(delta) y / L)
        den = 1.0 + u * y / L
        if abs(den) < 1e-3:
            den = math.copysign(1e-3, den)
        est.append(math.atan(u / den))
    return 0.5 * (est[0] + est[1])


def wheel_rates(spec: ForkliftCSpec, v: float, delta: float, q_left: Optional[float] = None,
                q_right: Optional[float] = None) -> Dict[str, float]:
    """기준점 P 의 속도 v (m/s, 포크 쪽 +) 와 자전거 조향 delta -> 바퀴 관절 속도 목표 (rad/s).

    몸체가 (v, 각속도 w = v tan(delta) / L) 로 미끄럼 없이 움직일 때 바퀴 가운데 속도를 바퀴 진행 방향으로 잰 값 / 반지름.
    뒷바퀴 각은 잰 rotator 관절 값 (q_left, q_right) 을 씀 (없으면 애커먼 값). 앞바퀴는 고정 축이라 v - w y."""
    L = spec.wheelbase_m
    w = float(v) * math.tan(float(delta)) / L
    s = spec.drive_joint_sign
    out = {}
    for name, y in (("front_left", spec.front_track_half_m), ("front_right", -spec.front_track_half_m)):
        out[name] = s * (float(v) - w * y) / spec.front_wheel_radius_m
    if q_left is None or q_right is None:
        phis = ackermann_angles(spec, delta)
    else:
        phis = (float(q_left) / spec.steer_joint_sign, float(q_right) / spec.steer_joint_sign)
    ox = spec.rear_wheel_x_m - spec.kingpin_x_m
    for name, y_p, y_w, phi in (("rear_left", spec.kingpin_half_m, spec.rear_wheel_half_m, phis[0]),
                                ("rear_right", -spec.kingpin_half_m, -spec.rear_wheel_half_m, phis[1])):
        oy = y_w - y_p
        c, sn = math.cos(phi), math.sin(phi)
        cx = (spec.kingpin_x_m - spec.front_axle_x_m) + ox * c - oy * sn       # P 기준 바퀴 가운데
        cy = y_p + ox * sn + oy * c
        u = (float(v) - w * cy) * c + w * cx * sn
        out[name] = s * u / spec.rear_wheel_radius_m
    return out


def origin_from_ref(spec: ForkliftCSpec, x: float, y: float, heading: float) -> Tuple[float, float]:
    """기준점 P (x, y) 와 지게차 방향 -> USD 루트 원점 (x, y). 방향 = 루트 yaw (포크 쪽 +X)."""
    d = spec.ref_ahead_of_origin_m
    return x - d * math.cos(heading), y - d * math.sin(heading)


def ref_from_origin(spec: ForkliftCSpec, ox: float, oy: float, heading: float) -> Tuple[float, float]:
    d = spec.ref_ahead_of_origin_m
    return ox + d * math.cos(heading), oy + d * math.sin(heading)
