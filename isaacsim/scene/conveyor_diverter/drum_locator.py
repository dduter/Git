"""ARM #2 가 집고 넣을 자리를 레이저 거리 커튼으로 재는 쪽. pxr · Isaac Sim 없이 import 합니다.

ARM #1 은 끝 빔으로 드럼을 픽업 지점에 세우고 그 자리에서 집습니다. ARM #2 도 같은 방식으로 받침 정지 빔
(bypass_tunnel.STAND_BEAM)이 드럼을 받침에 세우고, 그다음 위치는 이 모듈의 커튼으로 잽니다 (PhysX 의 정답 자세는
계획에 쓰지 않고 추정 오차를 기록하는 데만 씁니다).

  커튼    ARM #1 의 끝 빔과 같은 광선 하나짜리 Lightbeam Sensor 를 같은 간격으로 나란히 세운 것 (광선마다 투광기 자리를
          알아야 맞은 점을 정확히 풀 수 있어 numRays 커튼 대신 광선 하나씩 둡니다). 수평으로 쏜 광선이 원통 옆면에 맞은
          거리(linear depth)로 맞은 점 = 투광기 + 거리 x 방향 을 얻습니다. PhysX raycast 라 충돌체에만 맞습니다.
  받침    받침 벨트 왼쪽 · 오른쪽 · 끝(막음판 너머)에서 하나씩, 몸통 높이(보강 링 사이)  -> 드럼 중심 (몸통 충돌체 원)
  적재    오버팩 이송대의 들어오는 방향 끝 쪽 · 나가는 방향 반대쪽에서 하나씩 (팔레트가 지나는 두 쪽은 비움), 벽 높이
          -> 오버팩 중심 (벽 충돌체 바깥 원)

  locate(spec, hits)   커튼마다 맞은 점 [(x, y), ...] -> LocateResult (중심, 맞춘 오차, 검증 결과)
  원 맞춤              대수 원 맞춤(Kasa)에서 시작해 반지름도 푼 기하 맞춤(Gauss-Newton)을 하고, 그 원에서 outlier_m 넘게
                       벗어난 점을 빼고 다시 맞춘 뒤, 반지름을 아는 원으로 중심을 구합니다 (Gauss-Newton).
  검증 (모두 만족해야 ok)  커튼마다 맞은 점 >= min_hits, 자유 반지름 오차 <= radius_tolerance_m, 잔차 RMS <= max_rms_m,
                       중심이 명목 자리에서 max_offset_m 안. 못 지나도 맞춘 중심(xy)은 돌려줍니다 (점이 3 개 이상이면).
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from .overpack_kind import selected as _overpack_kind

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "repack.yaml"

# 충돌체는 둘 다 32 각기둥이라 원에서 조금 벗어납니다 (잔차 RMS 에 들어감). 반지름은 면 위의 평균 거리입니다.
DRUM_BODY_RADIUS_M = 0.2832         # 200L 드럼 몸통 충돌체: 꼭짓점 반지름 0.2835 (make_drum_assets.py 의 Collision/Body)
# 320L 오버팩 벽 상자 32 장의 바깥면 (overpack_kind.py): 밴드형 0.3494 (면 중심 0.3488 = OP_R_IN 0.3388 + OP_WALL_COL_T 0.010),
# 플랜지 볼트 체결형 (--seal) 0.3596 (면 중심 0.359, overpack_kind.select() 가 바꿈)
OVERPACK_OUTER_RADIUS_M = _overpack_kind().locator_radius


@dataclass(frozen=True)
class CurtainSpec:
    """수평 커튼 하나: 원점(가운데 빔의 투광기)에서 forward 방향으로 빔을 쏘고, 빔들은 spread 방향으로 나란히 퍼짐."""
    name: str
    origin: Tuple[float, float, float]
    forward: Tuple[float, float]        # 빔 방향 (xy 단위 벡터)
    spread: Tuple[float, float]         # 빔이 늘어선 방향 (xy 단위 벡터, forward 와 수직)
    rays: int
    length: float                       # 커튼 폭 (첫 빔 ~ 끝 빔)
    max_range: float

    @property
    def yaw_deg(self) -> float:
        return math.degrees(math.atan2(self.forward[1], self.forward[0]))

    def ray_origins(self) -> List[Tuple[float, float]]:
        """빔마다 투광기 xy (커튼 가운데가 원점, 같은 간격)."""
        if self.rays == 1:
            return [self.origin[:2]]
        out = []
        for k in range(self.rays):
            s = -self.length / 2.0 + self.length * k / (self.rays - 1)
            out.append((self.origin[0] + s * self.spread[0], self.origin[1] + s * self.spread[1]))
        return out


@dataclass(frozen=True)
class LocatorSpec:
    name: str                           # "stand" | "overpack"
    radius: float                       # 재는 원통의 반지름
    nominal_xy: Tuple[float, float]     # 명목 자리 (받침 중심 / 적재 지점)
    curtains: Tuple[CurtainSpec, ...]
    min_hits: int
    max_rms: float
    radius_tolerance: float
    max_offset: float
    outlier: float
    noise: float                        # 빔 거리 잡음 σ (m, 0 = 없음)
    retry_s: float
    max_attempts: int


@dataclass
class LocateResult:
    ok: bool
    xy: Optional[Tuple[float, float]]
    rms: Optional[float] = None
    radius_free: Optional[float] = None
    hits: Dict[str, int] = field(default_factory=dict)
    used: int = 0
    reason: str = ""

    def record(self) -> Dict:
        return dict(ok=self.ok, xy=None if self.xy is None else [round(self.xy[0], 4), round(self.xy[1], 4)],
                    rms_mm=None if self.rms is None else round(self.rms * 1000.0, 3),
                    radius_free_m=None if self.radius_free is None else round(self.radius_free, 4),
                    hits=dict(self.hits), used=self.used, reason=self.reason)


# ---------------------------------------------------------------------- 원 맞춤
def fit_circle_free(points: np.ndarray) -> Tuple[float, float, float]:
    """대수 원 맞춤 (Kasa): (cx, cy, r)."""
    x, y = points[:, 0], points[:, 1]
    a = np.column_stack([x, y, np.ones_like(x)])
    b = x * x + y * y
    sol, *_ = np.linalg.lstsq(a, b, rcond=None)
    cx, cy = sol[0] / 2.0, sol[1] / 2.0
    r = math.sqrt(max(0.0, sol[2] + cx * cx + cy * cy))
    return float(cx), float(cy), float(r)


def fit_circle_geometric(points: np.ndarray, start: Tuple[float, float, float], iterations: int = 30) -> Tuple[float, float, float]:
    """기하 원 맞춤 (Gauss-Newton, 잔차 = |p - c| - r, 반지름도 풂): (cx, cy, r). 대수 맞춤은 짧은 호에서 반지름이 작게 나옵니다."""
    x = np.array(start, float)
    for _ in range(iterations):
        d = points - x[:2]
        n = np.linalg.norm(d, axis=1)
        n = np.where(n < 1e-9, 1e-9, n)
        res = n - x[2]
        jac = np.column_stack([-d / n[:, None], -np.ones(len(points))])
        step, *_ = np.linalg.lstsq(jac, -res, rcond=None)
        x = x + step
        if float(np.linalg.norm(step)) < 1e-10:
            break
    return float(x[0]), float(x[1]), float(x[2])


def fit_circle_fixed(points: np.ndarray, radius: float, start: Tuple[float, float], iterations: int = 30) -> Tuple[float, float]:
    """반지름을 아는 원의 중심 (Gauss-Newton, 잔차 = |p - c| - r)."""
    c = np.array(start, float)
    for _ in range(iterations):
        d = points - c
        n = np.linalg.norm(d, axis=1)
        n = np.where(n < 1e-9, 1e-9, n)
        res = n - radius
        jac = -d / n[:, None]
        step, *_ = np.linalg.lstsq(jac, -res, rcond=None)
        c = c + step
        if float(np.linalg.norm(step)) < 1e-10:
            break
    return float(c[0]), float(c[1])


def _free(points: np.ndarray) -> Tuple[float, float, float]:
    """반지름도 푼 원 (대수 맞춤으로 시작해 기하 맞춤)."""
    algebraic = fit_circle_free(points)
    free = fit_circle_geometric(points, algebraic)
    return free if all(math.isfinite(v) for v in free) else algebraic


def _residuals(points: np.ndarray, center, radius: float) -> np.ndarray:
    return np.linalg.norm(points - np.asarray(center, float), axis=1) - radius


def _rough(points: np.ndarray, spec: LocatorSpec) -> Optional[Tuple[float, float]]:
    """검증을 못 지난 측정에서도 쓸 수 있게: 모든 점에 반지름을 아는 원을 맞춘 중심 (명목 자리에서 시작). 점이 3 개 미만이면 None.
    찌그러진 드럼처럼 원이 아닌 단면이면 오차가 큽니다 (LocateResult.ok 는 False)."""
    if len(points) < 3:
        return None
    xy = fit_circle_fixed(points, spec.radius, spec.nominal_xy)
    return xy if all(math.isfinite(v) for v in xy) else None


def locate(spec: LocatorSpec, hits: Dict[str, Sequence[Tuple[float, float]]]) -> LocateResult:
    """커튼마다 맞은 점들로 원통 중심을 구합니다. 광선은 명목 중심을 지나는 선까지만 가므로(max_range) 맞은 점은 그 안쪽뿐이고,
    다른 물체에 맞은 점은 원 맞춤의 벗어난 점으로 뺍니다."""
    nominal = np.array(spec.nominal_xy, float)
    groups: Dict[str, np.ndarray] = {curtain.name: np.array([p[:2] for p in hits.get(curtain.name, [])], float).reshape(-1, 2)
                                     for curtain in spec.curtains}
    counts = {name: int(len(p)) for name, p in groups.items()}
    points = np.concatenate(list(groups.values()))
    short = [name for name, n in counts.items() if n < spec.min_hits]
    if short:
        return LocateResult(False, _rough(points, spec), hits=counts, used=int(len(points)),
                            reason=f"맞은 빔이 모자람 {short} (커튼마다 {spec.min_hits} 줄 이상)")
    # 벗어난 점은 반지름도 푼 원에서 잽니다 (반지름이 다른 원통이면 모든 점이 고르게 맞아 반지름 검증에서 걸림)
    free = _free(points)
    keep = np.abs(_residuals(points, free[:2], free[2])) <= spec.outlier
    if keep.sum() < len(points):                        # 다른 물체에 맞은 점을 빼고 다시
        names = np.concatenate([[name] * len(p) for name, p in groups.items()])
        kept = {name: int(np.sum(keep & (names == name))) for name in groups}
        short = [name for name, n in kept.items() if n < spec.min_hits]
        if short:
            return LocateResult(False, _rough(points, spec), hits=counts, used=int(len(points)),
                                reason=f"원에서 벗어난 점을 빼니 모자람 {short}")
        points = points[keep]
        free = _free(points)
    r_free = free[2]
    center = fit_circle_fixed(points, spec.radius, free[:2])
    rms = float(np.sqrt(np.mean(_residuals(points, center, spec.radius) ** 2)))
    result = LocateResult(True, center, rms=rms, radius_free=r_free, hits=counts, used=int(len(points)))
    offset = float(np.linalg.norm(np.array(center) - nominal))
    if abs(r_free - spec.radius) > spec.radius_tolerance:
        result.ok, result.reason = False, f"맞춘 반지름 {r_free * 1000:.1f} mm 가 {spec.radius * 1000:.1f} mm 와 다름"
    elif rms > spec.max_rms:
        result.ok, result.reason = False, f"잔차 RMS {rms * 1000:.2f} mm > {spec.max_rms * 1000:.2f} mm"
    elif offset > spec.max_offset:
        result.ok, result.reason = False, f"명목 자리에서 {offset * 1000:.0f} mm (> {spec.max_offset * 1000:.0f} mm)"
    return result


# ---------------------------------------------------------------------- 합성 측정 (테스트 · 잡음)
def ray_hits(curtain: CurtainSpec, center, radius: float) -> List[Tuple[float, float]]:
    """원(중심, 반지름)에 커튼 빔들이 맞는 점 (첫 교점, max_range 안). 테스트에서 쓰는 이상적인 측정입니다."""
    f = np.array(curtain.forward, float)
    c = np.array(center, float)[:2]
    out = []
    for o in curtain.ray_origins():
        o = np.array(o, float)
        m = o - c
        b = float(m @ f)
        disc = b * b - (float(m @ m) - radius * radius)
        if disc < 0.0:
            continue
        t = -b - math.sqrt(disc)
        if 0.0 <= t <= curtain.max_range:
            p = o + t * f
            out.append((float(p[0]), float(p[1])))
    return out


def add_noise(points: Sequence[Tuple[float, float]], curtain: CurtainSpec, sigma: float, rng) -> List[Tuple[float, float]]:
    """빔 방향으로 거리 잡음 (σ)."""
    if sigma <= 0.0:
        return list(points)
    f = np.array(curtain.forward, float)
    return [tuple(np.array(p, float) + f * float(rng.normal(0.0, sigma))) for p in points]


# ---------------------------------------------------------------------- 설정
def _curtain(name: str, center, toward, spread, offset: float, z: float, rays: int, length: float) -> CurtainSpec:
    """center 에서 -toward 쪽으로 offset 떨어진 곳에서 toward 방향(center 쪽)으로 쏘는 커튼. 빔은 spread 방향으로 늘어섬.
    max_range = offset 이라 광선은 원통 중심을 지나는 선까지만 갑니다 (맞은편 물체에 맞지 않게)."""
    f, sp = np.array(toward, float), np.array(spread, float)
    o = np.array(center, float)[:2] - offset * f
    return CurtainSpec(name, (float(o[0]), float(o[1]), float(z)), (float(f[0]), float(f[1])), (float(sp[0]), float(sp[1])),
                       int(rays), float(length), float(offset))


def _common(cfg: Dict, name: str, radius: float, nominal, curtains) -> LocatorSpec:
    spec = LocatorSpec(name=name, radius=float(radius), nominal_xy=(float(nominal[0]), float(nominal[1])), curtains=tuple(curtains),
                       min_hits=int(cfg["min_hits"]), max_rms=float(cfg["max_rms_m"]),
                       radius_tolerance=float(cfg["radius_tolerance_m"]), max_offset=float(cfg["max_offset_m"]),
                       outlier=float(cfg["outlier_m"]), noise=float(cfg.get("noise_m", 0.0)), retry_s=float(cfg["retry_s"]),
                       max_attempts=int(cfg["max_attempts"]))
    if spec.min_hits < 3 or spec.max_attempts < 1 or min(spec.max_rms, spec.radius_tolerance, spec.max_offset, spec.outlier) <= 0.0:
        raise ValueError("locator: min_hits >= 3, max_attempts >= 1, 허용치는 양수")
    if spec.noise < 0.0 or spec.retry_s <= 0.0:
        raise ValueError("locator: noise_m >= 0, retry_s > 0")
    for c in spec.curtains:
        if c.rays < spec.min_hits or c.length <= 0.0 or c.max_range <= radius + spec.max_offset:
            raise ValueError(f"locator {name}.{c.name}: 빔 수 >= min_hits, 폭 > 0, 거리 > 반지름 + max_offset_m")
    return spec


def load_locators(tunnel, cell, config_path: Optional[Path] = None) -> Tuple[Optional[LocatorSpec], Optional[LocatorSpec]]:
    """(받침 드럼, 적재 지점 오버팩) 측정 설정. locator.enabled 가 false 면 (None, None).

    tunnel = bypass_tunnel.TunnelSpec, cell = overpack_cell.CellSpec (None 이면 오버팩 쪽은 None)."""
    cfg = (yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8")) or {}).get("locator") or {}
    if not cfg.get("enabled", False):
        return None, None
    st, op = cfg["stand"], cfg["overpack"]
    o = np.array(tunnel.out_dir, float)
    left = np.array((-o[1], o[0]))
    z = tunnel.belt_z + float(st["height_above_belt_m"])
    side, end = float(st["side_offset_m"]), float(st["end_offset_m"])
    if side <= tunnel.half_width:
        raise ValueError("locator.stand.side_offset_m 은 벨트 폭의 절반보다 커야 합니다 (레일 바깥)")
    if end <= tunnel.end_overrun + tunnel.rail_thickness:
        raise ValueError("locator.stand.end_offset_m 은 받침 끝 막음판보다 멀어야 합니다 (tunnel.end_overrun_m + 막음판 두께)")
    if float(st["height_above_belt_m"]) <= max(tunnel.end_bar_height, tunnel.rail_height + 0.01):
        raise ValueError("locator.stand.height_above_belt_m 은 막음판 · 레일보다 높아야 합니다")
    rays, length = int(st["rays"]), float(st["curtain_length_m"])
    stand = _common(cfg, "stand", DRUM_BODY_RADIUS_M, tunnel.stand_xy, (
        _curtain("StandLeft", tunnel.stand_xy, -left, o, side, z, rays, length),
        _curtain("StandRight", tunnel.stand_xy, left, o, side, z, rays, length),
        _curtain("StandEnd", tunnel.stand_xy, -o, left, end, z, rays, length)))
    if cell is None:
        return stand, None
    a, b = np.array(cell.in_dir, float), np.array(cell.out_dir, float)
    offset = float(op["side_offset_m"])
    if offset <= cell.guide_offset + cell.guide_thickness:
        raise ValueError("locator.overpack.side_offset_m 은 이송대 안내 레일보다 멀어야 합니다")
    z = cell.overpack_base_z + float(op["height_above_bottom_m"])
    rays, length = int(op["rays"]), float(op["curtain_length_m"])
    overpack = _common(cfg, "overpack", OVERPACK_OUTER_RADIUS_M, cell.load_xy, (
        _curtain("LoadFar", cell.load_xy, -a, b, offset, z, rays, length),        # 들어오는 방향 끝 쪽에서
        _curtain("LoadBack", cell.load_xy, b, a, offset, z, rays, length)))       # 나가는 방향 반대쪽에서
    return stand, overpack
