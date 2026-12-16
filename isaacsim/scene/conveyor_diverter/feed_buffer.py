"""투입 버퍼: 본선 벨트를 뒤로 (투입 위치 앞쪽으로) 간이로 늘리고, 드럼을 한꺼번에 만들어 그 위에 줄 세워 둡니다.

드럼 prim 을 만드는 일 (에셋 참조, 라벨 · 파손 형상 · 오염 얼룩, 물리 객체 생성)은 한 번에 수십 ms ~ 수백 ms 가 걸려
재생 중에 투입할 때마다 프레임이 튑니다. 그래서 재생을 시작할 때 prebuild 개 (70) 를 한꺼번에 만들어 바닥 아래에 kinematic 으로
세워 두고 (line_runtime._prebuild, 시작할 때 한 번 멈칫), 줄에는 batch 개씩 옮겨 와 세웁니다 (만들지 않고 옮기기만 함).
prebuild 개를 다 쓰면 그 뒤로는 batch 개씩 만듭니다. 드럼은 drum_mix 의 seed 순서 그대로입니다 (n 번째 드럼은 언제 만들어도 같음).

  줄 선 드럼   kinematic 강체: 물리 계산에 들지 않습니다. 투입 위치에서 pitch 간격으로 뒤로 섭니다.
  한 칸 전진   다음 투입 시각의 (pitch / 벨트 속도) 전부터 줄 전체가 벨트 속도로 한 칸 갑니다. 본선 벨트가 돈 시간(feed_time)으로
               세므로 본선이 서면 같이 섭니다. 맨 앞 드럼이 투입 위치에 닿으면 동적 강체로 바꿔 본선 벨트에 넘깁니다.
  늘린 벨트    그림만 (충돌체 없음): 줄 선 드럼은 kinematic 이라 받칠 것이 필요 없습니다.

  FeedQueue        순서 · 한 칸 전진 (pxr 없음)
  load_config      config/feed_buffer.yaml
  build_extension  늘린 벨트 그림 (pxr)
  move             줄 선 드럼의 자리를 적음 (pxr)
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import yaml

CONFIG = Path(__file__).resolve().parent / "config" / "feed_buffer.yaml"


@dataclass(frozen=True)
class FeedConfig:
    enabled: bool = True
    batch: int = 20                 # 한꺼번에 줄 세우는 드럼 수
    pitch: float = 0.75             # 줄 선 드럼 사이 간격 (m). 드럼 지름 0.61 m 보다 커야 함
    prebuild: int = 70              # 재생을 시작할 때 미리 만들어 바닥 아래에 세워 두는 드럼 수 (0 = 쓸 때 만듦)


def load_config(path: Optional[Path] = None) -> FeedConfig:
    path = Path(path) if path is not None else CONFIG
    if not path.is_file():
        return FeedConfig(enabled=False)
    cfg = (yaml.safe_load(path.read_text(encoding="utf-8")) or {}).get("feed_buffer", {})
    out = FeedConfig(enabled=bool(cfg.get("enabled", True)), batch=int(cfg.get("batch", 20)), pitch=float(cfg.get("pitch_m", 0.75)),
                     prebuild=int(cfg.get("prebuild", 70)))
    if out.batch < 1 or out.pitch < 0.65 or out.prebuild < 0:
        raise ValueError("feed_buffer: batch 는 1 이상, pitch_m 은 0.65 이상 (드럼끼리 겹침), prebuild 는 0 이상이어야 합니다")
    return out


class FeedQueue:
    """줄 선 드럼 (앞에서부터). 자리 k (0 = 맨 앞)의 드럼은 투입 위치에서 뒤로 (k + 1) * pitch - progress 에 있습니다."""

    def __init__(self, pitch: float, belt_speed: float):
        self.pitch, self.speed = float(pitch), float(belt_speed)
        self.items: List[Dict] = []
        self.progress = 0.0                     # 이번 칸에서 간 거리
        self._from: Optional[float] = None      # 이번 칸을 가기 시작한 feed_time
        self.batches = 0
        self.released = 0

    @property
    def lead(self) -> float:
        """한 칸 가는 데 걸리는 시간 (본선 벨트가 도는 시간)."""
        return self.pitch / self.speed

    def fill(self, items: Sequence[Dict]) -> None:
        self.items.extend(items)
        self.batches += 1

    def back(self, k: int) -> float:
        """자리 k 의 드럼이 투입 위치에서 뒤로 떨어진 거리."""
        return (k + 1) * self.pitch - self.progress

    def advance(self, feed_time: float, next_spawn: float, clear: Callable[[], bool]) -> Tuple[bool, Optional[Dict]]:
        """프레임마다. (자리가 바뀌었는지, 투입 위치에 닿아 넘길 드럼 또는 None)."""
        if not self.items:
            return False, None
        if self._from is None:
            if feed_time < next_spawn - self.lead or not clear():
                return False, None
            self._from = feed_time
        progress = min(self.pitch, max(0.0, (feed_time - self._from) * self.speed))
        moved = progress != self.progress
        self.progress = progress
        if progress < self.pitch:
            return moved, None
        front = self.items.pop(0)               # 남은 드럼은 한 칸씩 앞 자리가 됨: 세계 좌표는 그대로
        self.progress, self._from = 0.0, None
        self.released += 1
        return True, front

    def summary(self) -> Dict:
        return dict(enabled=True, batches=self.batches, released=self.released, waiting=len(self.items),
                    pitch_m=self.pitch, lead_s=round(self.lead, 2))


def slot_xy(spawn_xy, main_dir, back: float) -> Tuple[float, float]:
    return (float(spawn_xy[0]) - back * float(main_dir[0]), float(spawn_xy[1]) - back * float(main_dir[1]))


def build_extension(stage, path: str, spec, length: float) -> str:
    """늘린 벨트 (그림만): 투입 위치에서 뒤로 length. 본선 벨트와 같은 폭 · 높이의 판과 양쪽 난간."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, path)
    mid = slot_xy(spec.spawn_xy, spec.main_dir, length / 2.0 + 0.35)     # 본선 벨트 시작 부분과 겹치지 않게 조금 뒤에서
    root.AddTranslateOp().Set(Gf.Vec3d(mid[0], mid[1], 0.0))
    root.AddRotateZOp().Set(math.degrees(math.atan2(spec.main_dir[1], spec.main_dir[0])))
    half = float(spec.belt_width) / 2.0
    parts = (("Belt", (0.0, spec.belt_z - spec.belt_thickness / 2.0 - 0.001), (length, spec.belt_width, spec.belt_thickness), (0.07, 0.07, 0.08)),
             ("Frame", (0.0, (spec.belt_z - spec.belt_thickness) / 2.0), (length, spec.belt_width * 0.8, spec.belt_z - spec.belt_thickness), (0.30, 0.32, 0.35)),
             ("RailL", (half + 0.03, spec.belt_z + 0.06), (length, 0.03, 0.12), (0.75, 0.62, 0.10)),
             ("RailR", (-half - 0.03, spec.belt_z + 0.06), (length, 0.03, 0.12), (0.75, 0.62, 0.10)))
    for name, (y, z), size, color in parts:
        cube = UsdGeom.Cube.Define(stage, f"{path}/{name}")
        cube.CreateSizeAttr(1.0)
        cube.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdGeom.Xformable(cube).AddTranslateOp().Set(Gf.Vec3d(0.0, float(y), float(z)))
        UsdGeom.Xformable(cube).AddScaleOp().Set(Gf.Vec3f(float(size[0]), float(size[1]), max(0.01, float(size[2]))))
    return path


def move(stage, queue: FeedQueue, spec) -> None:
    """줄 선 드럼의 자리를 적습니다 (kinematic 강체: PhysX 가 그 자리로 옮김)."""
    from pxr import Gf, Sdf, Usd

    with Usd.EditContext(stage, stage.GetRootLayer()), Sdf.ChangeBlock():
        for k, item in enumerate(queue.items):
            prim = stage.GetPrimAtPath(item["path"])
            if prim:
                x, y = slot_xy(spec.spawn_xy, spec.main_dir, queue.back(k))
                prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y, spec.belt_z + 0.002))
