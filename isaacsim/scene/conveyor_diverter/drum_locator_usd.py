"""ARM #2 위치 측정 커튼을 USD 스테이지에 만들고, 재생 중에 읽어 원통 중심을 구합니다 (Isaac Sim 파이썬에서만 import).

  attach_curtains(stage, root, spec)     <root>/<커튼>/Ray_NN 에 광선 하나짜리 Lightbeam Sensor 를 늘어세우고,
                                         커튼마다 투광기 막대와 기둥을 그립니다 (보이기만 함, 충돌체 없음)
  CurtainReader(stage, root, spec)       read() -> {커튼: [맞은 점 xy]},  measure() -> drum_locator.LocateResult
                                         gate() 를 부르면 잴 때만 광선을 켭니다 (ready(t) 가 True 일 때 재고, tick(t) 가 쉬면 끔)

받침 커튼은 <터널>/Locator, 적재 지점 커튼은 <오버팩 셀>/Locator 아래에 둡니다 (locator_root).
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import numpy as np
from pxr import UsdGeom

from .diverter_usd import _cube, _light_beam_schema, define_light_beam
from .drum_locator import LocateResult, LocatorSpec, locate

COLOR = {"stand": (0.10, 0.55, 0.85), "overpack": (0.55, 0.20, 0.80)}


def locator_root(parent: str) -> str:
    return f"{parent}/Locator"


def ray_paths(root: str, spec: LocatorSpec) -> Dict[str, List[Tuple[str, Tuple[float, float], Tuple[float, float]]]]:
    """{커튼: [(광선 prim 경로, 투광기 xy, 방향 xy)]}."""
    return {c.name: [(f"{root}/{c.name}/Ray_{k:02d}", xy, c.forward) for k, xy in enumerate(c.ray_origins())]
            for c in spec.curtains}


def attach_curtains(stage, root: str, spec: LocatorSpec) -> str:
    LightBeam = _light_beam_schema()
    UsdGeom.Xform.Define(stage, root)
    color = COLOR.get(spec.name, (0.2, 0.6, 0.2))
    for curtain in spec.curtains:
        base = f"{root}/{curtain.name}"
        UsdGeom.Xform.Define(stage, base)
        z = curtain.origin[2]
        for path, (x, y), _ in ray_paths(root, spec)[curtain.name]:
            define_light_beam(stage, path, (x, y, z), curtain.yaw_deg, curtain.max_range, LightBeam)
        # 투광기 막대 (광선이 나오는 면, 빔 방향의 뒤로 3 cm) 와 양 끝 기둥
        f = np.array(curtain.forward)
        cx, cy = np.array(curtain.origin[:2]) - 0.03 * f
        _cube(stage, f"{base}/Emitter", (cx, cy, z), (0.05, curtain.length + 0.04, 0.05), curtain.yaw_deg, color=color)
        for tag, sign in (("PostA", -1.0), ("PostB", 1.0)):
            px = cx + sign * (curtain.length / 2.0 + 0.02) * curtain.spread[0]
            py = cy + sign * (curtain.length / 2.0 + 0.02) * curtain.spread[1]
            _cube(stage, f"{base}/{tag}", (px, py, z / 2.0), (0.04, 0.04, z), curtain.yaw_deg, color=(0.30, 0.31, 0.33))
    return root


class CurtainReader:
    """커튼의 광선들을 읽습니다. 시뮬레이션이 재생 중이고 물리 스텝이 한 번 이상 지난 뒤에 값이 나옵니다."""

    def __init__(self, stage, root: str, spec: LocatorSpec, seed: int = 0):
        from isaacsim.sensors.physx import _range_sensor

        self.spec = spec
        self.paths = ray_paths(root, spec)
        self.missing = [p for rays in self.paths.values() for p, _, _ in rays if not stage.GetPrimAtPath(p)]
        # 광선 센서는 켜져 있으면 물리 스텝마다 돕니다 (광선 90 개가 프레임마다 5 ms 남짓). gate() 뒤에는 잴 때만 켭니다
        self._stage = stage
        self.gated = False
        self.enabled = True                     # USD 에는 켠 채로 만들어져 있습니다
        self._enabled_at = self._used_at = 0.0
        self.switches = 0
        self._interface = _range_sensor.acquire_lightbeam_sensor_interface()
        self._rng = np.random.default_rng(seed)

    @property
    def available(self) -> bool:
        return not self.missing

    # ------------------------------------------------------------------ 잴 때만 켜기
    WARM_S = 0.10                               # 켠 뒤 값이 나올 때까지 (물리 스텝 몇 번)
    IDLE_S = 3.0                                # 마지막으로 쓴 뒤 이만큼 지나면 끔

    def _set_enabled(self, on: bool) -> None:
        from pxr import Sdf, Usd

        with Usd.EditContext(self._stage, self._stage.GetRootLayer()):
            with Sdf.ChangeBlock():
                for rays in self.paths.values():
                    for path, _, _ in rays:
                        attr = self._stage.GetPrimAtPath(path).GetAttribute("enabled")
                        if attr:
                            attr.Set(bool(on))
        self.enabled = bool(on)
        self.switches += 1

    def gate(self, on: bool = True) -> None:
        """on: 잴 때만 켜는 방식으로 (지금은 끔). off: 늘 켜 둠."""
        self.gated = bool(on)
        if self.enabled == self.gated:
            self._set_enabled(not self.gated)

    def ready(self, time: float) -> bool:
        """재려고 할 때마다 부릅니다. 꺼져 있으면 켜고, 값이 나올 때가 되면 True."""
        if not self.gated:
            return True
        self._used_at = float(time)
        if not self.enabled:
            self._set_enabled(True)
            self._enabled_at = float(time)
        return time - self._enabled_at >= self.WARM_S

    def tick(self, time: float) -> None:
        """프레임마다: 한동안 안 썼으면 끕니다."""
        if self.gated and self.enabled and (time - self._used_at > self.IDLE_S or time < self._used_at):
            self._set_enabled(False)

    def read(self) -> Dict[str, List[Tuple[float, float]]]:
        """{커튼: [맞은 점 xy]}: 투광기 + (거리 + 잡음) x 방향. 광선이 안 맞았으면 넣지 않습니다."""
        out: Dict[str, List[Tuple[float, float]]] = {}
        for name, rays in self.paths.items():
            pts = []
            for path, (x, y), (fx, fy) in rays:
                hit = self._interface.get_beam_hit_data(path)
                depth = self._interface.get_linear_depth_data(path)
                if not (len(hit) and bool(hit[0]) and len(depth)):
                    continue
                d = float(depth[0])
                if self.spec.noise > 0.0:
                    d += float(self._rng.normal(0.0, self.spec.noise))
                pts.append((x + d * fx, y + d * fy))
            out[name] = pts
        return out

    def measure(self) -> LocateResult:
        return locate(self.spec, self.read())
