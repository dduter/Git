"""rigid_park 의 Isaac Sim 없이 도는 부분: 미리 만든 드럼의 강체를 꺼 둘지 (INTAKE_POOL_STATIC)."""
from __future__ import annotations

from pathlib import Path
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.append(str(SCENE_DIR))

from conveyor_diverter import rigid_park as park  # noqa: E402


@pytest.mark.parametrize("text, expected", [(None, False), ("", False), ("off", False), ("on", True), ("1", True), ("YES", True)])
def test_pool_static_from_environment(monkeypatch, text, expected):
    if text is None:
        monkeypatch.delenv(park.POOL_STATIC_ENV, raising=False)
    else:
        monkeypatch.setenv(park.POOL_STATIC_ENV, text)
    assert park.pool_static() is expected


def test_pool_static_rejects_unknown_value(monkeypatch):
    monkeypatch.setenv(park.POOL_STATIC_ENV, "maybe")
    with pytest.raises(ValueError):
        park.pool_static()
