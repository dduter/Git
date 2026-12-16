"""목적지: 이름 -> 마지막 자세 (기준점 P, 지게차 방향) 와 A* 목표 (곧은 진입 시작).

config/goal_nav.yaml 의 destinations 를 facility_zones.yaml 의 자리 (팔레트 · 스택 · 저장 칸 · 대기 자리) 로 풉니다.
  pickup  팔레트 가운데 at 을 향해 포크를 fork 방향으로. 포크 끝이 팔레트 앞면에서 dock.standoff_m 떨어진 자리에 섬
  drop    포크 가운데가 at 위에 오게 섬 (팔레트를 내려놓을 자리)
  park    기준점 P 가 at, 방향 fork (명령으로 준 자세도 이것)
pickup · drop 은 마지막 자세에서 dock.run_in_m 뒤가 A* 목표이고, 거기서 마지막 자세까지는 곧게 들어갑니다 (forklift_nav 의
pre_dock 진입과 같음). park 는 A* 가 마지막 자세로 바로 갑니다.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Sequence, Tuple, Union

FORK_DIRS = {"+x": 0.0, "-x": math.pi, "+y": 0.5 * math.pi, "-y": -0.5 * math.pi}
KINDS = ("pickup", "drop", "park")

Pose = Tuple[float, float, float]


@dataclass(frozen=True)
class Destination:
    name: str
    kind: str                                   # pickup · drop · park
    final: Pose                                 # 마지막 자세 (P x, y, 방향 rad)
    approach: Optional[Pose]                    # A* 목표 (곧은 진입 시작). park 면 None
    target_xy: Optional[Tuple[float, float]]    # 팔레트 · 칸 가운데 (park 면 None)
    label: str = ""

    def public(self) -> Dict:
        out = {"name": self.name, "kind": self.kind, "label": self.label,
               "final": [round(self.final[0], 3), round(self.final[1], 3), round(math.degrees(self.final[2]), 1)]}
        if self.approach is not None:
            out["approach"] = [round(self.approach[0], 3), round(self.approach[1], 3), round(math.degrees(self.approach[2]), 1)]
        if self.target_xy is not None:
            out["target_xy"] = [round(self.target_xy[0], 3), round(self.target_xy[1], 3)]
        return out


def lookup(zones: Dict, dotted: str):
    """'pallet_zones.load_a.center_xy' · 'storage_zones.A.floor_slot_markers_xy.2' 처럼 점으로 이은 경로의 값."""
    cur = zones
    for part in str(dotted).split("."):
        if isinstance(cur, (list, tuple)):
            cur = cur[int(part)]
        elif isinstance(cur, dict) and part in cur:
            cur = cur[part]
        else:
            raise KeyError(f"facility_zones 에 없는 경로: {dotted!r} ({part!r})")
    return cur


def resolve_xy(zones: Dict, value) -> Tuple[float, float]:
    v = lookup(zones, value) if isinstance(value, str) else value
    if not isinstance(v, (list, tuple)) or len(v) < 2:
        raise ValueError(f"자리는 [x, y] 입니다: {value!r} -> {v!r}")
    return float(v[0]), float(v[1])


def resolve_heading(zones: Dict, value: Union[str, float, int]) -> float:
    """'+x' · '-y' · 도 (숫자) · 점 경로 (그 값이 다시 방향 글자나 도) -> rad."""
    if isinstance(value, bool):
        raise ValueError(f"방향: {value!r}")
    if isinstance(value, (int, float)):
        return math.radians(float(value))
    s = str(value).strip()
    if s in FORK_DIRS:
        return FORK_DIRS[s]
    try:
        return math.radians(float(s))
    except ValueError:
        pass
    return resolve_heading(zones, lookup(zones, s))


def _back(p: Sequence[float], th: float, d: float) -> Pose:
    return (float(p[0]) - d * math.cos(th), float(p[1]) - d * math.sin(th), float(th))


def build_destination(name: str, spec: Dict, zones: Dict, cfg: Dict, *, fork_ahead_m: float, front_m: float) -> Destination:
    """fork_ahead_m: 포크 가운데가 P 보다 앞인 거리, front_m: 포크 끝이 P 보다 앞인 거리 (차체 외곽 front)."""
    kind = str(spec.get("kind", "park"))
    if kind not in KINDS:
        raise ValueError(f"목적지 {name}: kind 는 {KINDS} 중 하나입니다 ({kind!r})")
    xy = resolve_xy(zones, spec["at"])
    th = resolve_heading(zones, spec.get("fork", 0.0))
    dk = cfg.get("dock") or {}
    run_in = float(spec.get("run_in_m", dk.get("run_in_m", 2.5)))
    label = str(spec.get("label", ""))
    if kind == "park":
        return Destination(name, kind, (xy[0], xy[1], th), None, None, label)
    if kind == "pickup":
        half = 0.5 * float(((zones.get("pallet_zones") or {}).get("pallet_size_m") or [1.36])[0])
        back = half + float(spec.get("standoff_m", dk.get("standoff_m", 0.30))) + float(front_m)
    else:
        back = float(fork_ahead_m)
    final = _back(xy, th, back)
    return Destination(name, kind, final, _back(final, th, run_in), xy, label)


def load_destinations(cfg: Dict, zones: Dict, *, fork_ahead_m: float, front_m: float) -> Dict[str, Destination]:
    out = {}
    for name, spec in (cfg.get("destinations") or {}).items():
        out[str(name)] = build_destination(str(name), spec or {}, zones, cfg, fork_ahead_m=fork_ahead_m, front_m=front_m)
    return out


def pose_destination(pose: Sequence[float], name: str = "") -> Destination:
    """명령으로 준 자세 (x, y, 도) -> park 목적지."""
    if len(pose) != 3:
        raise ValueError(f"자세는 x, y, 도 세 값입니다: {pose!r}")
    x, y, deg = (float(v) for v in pose)
    return Destination(name or f"pose({x:.2f},{y:.2f},{deg:.0f})", "park", (x, y, math.radians(deg)), None, None, "명령 자세")
