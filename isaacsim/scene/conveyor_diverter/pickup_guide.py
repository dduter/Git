"""픽업 위치 가이드: 벨트 끝에서 드럼이 늘 같은 자리에 서게 하는 깔때기 레일 · 평행 레일 · 멈춤판.

ARM #1 (본선 끝 픽업 지점)과 ARM #2 (핫셀 받침) 두 곳에 같은 모양으로 둡니다.

    흐름 ->   ／‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|
    레일 ───┘  평행 레일 (드럼 바닥 테 + 틈)  | 멈춤판 (드럼 앞면이 닿는 자리 = 픽업 중심 + 바닥 테 반지름)
    레일 ───┐                                 |
            ＼__________________|

- 높이: 벨트 위 0.01 ~ 0.08 m (레일과 같음, 드럼 바닥 테에만 닿음). 멈춤판은 0.15 m (빔 0.20 m 보다 낮게).
  v2 갈고리 그리퍼는 드럼 윗면 테(벨트 위 0.82 m 이상)만 잡으므로 가이드와 닿지 않습니다.
- 좌표: s = 흐름 방향 (픽업 중심 = stop_s), t = 왼쪽(+) 가로. to_world(s, t) -> (x, y), heading_deg = s 축 방위.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, List, Tuple

from .diverter import Box

GUIDE_RGB = (0.95, 0.74, 0.10)       # 안전 노랑


@dataclass(frozen=True)
class GuideDims:
    clearance: float = 0.008          # 드럼 바닥 테와 평행 레일 사이 틈 (한쪽)
    channel_len: float = 0.45         # 평행 레일이 픽업 중심 앞으로 뻗은 길이
    funnel_len: float = 0.30          # 깔때기 길이 (기존 레일 안쪽 면 -> 평행 레일)
    thickness: float = 0.030          # 레일 · 멈춤판 두께
    rail_bottom: float = 0.01         # 벨트 위 높이
    rail_top: float = 0.08
    plate_top: float = 0.15


def guide_boxes(prefix: str, to_world: Callable[[float, float], Tuple[float, float]], heading_deg: float, stop_s: float,
                *, rim_radius: float, outer_t: float, half_width: float, belt_z: float,
                dims: GuideDims = GuideDims()) -> List[Box]:
    """가이드 상자 목록 (월드). outer_t = 기존 레일 안쪽 면 (깔때기가 시작하는 가로 위치)."""
    d = dims
    inner = rim_radius + d.clearance
    if not inner < outer_t:
        raise ValueError(f"가이드: 평행 레일({inner:.3f} m)이 기존 레일 안쪽 면({outer_t:.3f} m)보다 넓습니다")
    z0, z1 = belt_z + d.rail_bottom, belt_z + d.rail_top
    zc, hz = (z0 + z1) / 2.0, z1 - z0
    out: List[Box] = []
    ch0, ch1 = stop_s - d.channel_len, stop_s + rim_radius          # 평행 레일: 멈춤판까지
    f0 = ch0 - d.funnel_len
    for side, sign in (("Left", 1.0), ("Right", -1.0)):
        # 평행 레일 (안쪽 면 = inner)
        t_c = sign * (inner + d.thickness / 2.0)
        x, y = to_world((ch0 + ch1) / 2.0, t_c)
        out.append(Box(f"{prefix}Channel{side}", (x, y, zc), (ch1 - ch0, d.thickness, hz), heading_deg))
        # 깔때기 (안쪽 면이 (f0, outer_t) -> (ch0, inner) 를 잇는 선)
        ds, dt = ch0 - f0, sign * (inner - outer_t)
        length = math.hypot(ds, dt)
        nx, ny = -dt / length, ds / length                            # 선의 왼쪽 법선 (s, t)
        if nx * 0.0 + ny * sign < 0.0:                                # 바깥쪽(레일 쪽)을 향하게
            nx, ny = -nx, -ny
        ms, mt = (f0 + ch0) / 2.0 + nx * d.thickness / 2.0, sign * (outer_t + inner) / 2.0 + ny * d.thickness / 2.0
        x, y = to_world(ms, mt)
        (ax, ay), (bx, by) = to_world(f0, sign * outer_t), to_world(ch0, sign * inner)
        out.append(Box(f"{prefix}Funnel{side}", (x, y, zc), (length + d.thickness, d.thickness, hz),
                       math.degrees(math.atan2(by - ay, bx - ax))))     # 월드 방위 (t 축이 왼쪽 · 오른쪽 어느 쪽이든)
    # 멈춤판 (드럼 앞면이 닿는 면 = stop_s + rim_radius)
    p0, p1 = stop_s + rim_radius, stop_s + rim_radius + d.thickness
    x, y = to_world((p0 + p1) / 2.0, 0.0)
    pz0, pz1 = belt_z + d.rail_bottom, belt_z + d.plate_top
    out.append(Box(f"{prefix}StopPlate", (x, y, (pz0 + pz1) / 2.0), (d.thickness, 2.0 * half_width, pz1 - pz0), heading_deg))
    return out
