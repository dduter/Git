"""goal_nav 의 경로 · 설정 읽기.

설정은 config/goal_nav.yaml 하나이고, 조향 제어기 · 궤적 · 계획기가 읽는 vehicle · footprint 의 기하 값은
forklift_c.geometry (forklift_c.usd 에서 잰 값) 에서 채웁니다 (forklift_c_model.vehicle_section · footprint_section).
"""
from __future__ import annotations

from pathlib import Path
import sys
from typing import Dict, Optional

FEATURE_DIR = Path(__file__).resolve().parent            # isaacsim/forklift_c/goal_nav
ROBOT_DIR = FEATURE_DIR.parent                           # isaacsim/forklift_c
ISAACSIM_DIR = ROBOT_DIR.parent
SCENE_DIR = ISAACSIM_DIR / "scene"
REPO_DIR = ISAACSIM_DIR.parent
CONFIG = FEATURE_DIR / "config" / "goal_nav.yaml"
ARTIFACTS = ROBOT_DIR / "artifacts" / "goal_nav"
for _p in (ISAACSIM_DIR, SCENE_DIR):                     # forklift_c.* · forklift_b.path_tracking.* · forklift_nav.*
    if str(_p) not in sys.path:
        sys.path.append(str(_p))

from forklift_c.goal_nav.forklift_c_model import footprint_section, spec_from_config, vehicle_section  # noqa: E402


def load_config(path: Optional[Path] = None) -> Dict:
    import yaml

    with open(path or CONFIG, "r", encoding="utf-8") as fh:
        cfg = yaml.safe_load(fh)
    spec = spec_from_config(cfg)
    cfg["vehicle"] = vehicle_section(spec, cfg.get("vehicle"))
    cfg["footprint"] = footprint_section(spec, cfg.get("footprint"))
    return cfg


def closed_doors(cfg: Dict, zones: Dict) -> list:
    """scene.open_doors 에 없는 자동문 (gates 중 이름이 _auto_door 로 끝나는 것)."""
    opened = set((cfg.get("scene") or {}).get("open_doors") or [])
    return [g for g in (zones.get("gates") or {}) if g.endswith("_auto_door") and g not in opened]


def with_doors(cfg: Dict, zones: Dict) -> Dict:
    """extra_obstacles.closed_doors 를 scene.open_doors 에 맞춰 채운 설정."""
    extra = dict(cfg.get("extra_obstacles") or {})
    extra["closed_doors"] = closed_doors(cfg, zones)
    return dict(cfg, extra_obstacles=extra)
