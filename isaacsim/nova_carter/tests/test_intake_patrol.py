"""반입 라인에 붙는 순찰 Nova Carter (intake_patrol.py) 의 Isaac Sim 없이 도는 부분: 실행 방식 · 에어록 문 규격."""
from pathlib import Path
import sys

import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[2]
for p in (ISAACSIM_DIR, ISAACSIM_DIR / "scene"):
    if str(p) not in sys.path:
        sys.path.append(str(p))

from nova_carter import intake_patrol as ip  # noqa: E402


@pytest.mark.parametrize("text, want", [("", "local"), ("on", "local"), ("local", "local"), ("ros", "ros"), ("off", "off"),
                                        ("0", "off")])
def test_patrol_mode(text, want):
    assert ip.patrol_mode(text, control="local") == want


@pytest.mark.parametrize("control, want", [("", "local"), ("local", "local"), ("ros", "ros"), ("all", "ros"),
                                           ("line,forklift", "local")])
def test_patrol_mode_follows_line_control_when_unset(control, want):
    assert ip.patrol_mode("", control=control) == want
    assert ip.patrol_mode("off", control=control) == "off"          # 직접 고른 값이 먼저


def test_patrol_mode_rejects_unknown():
    with pytest.raises(ValueError):
        ip.patrol_mode("fast")


def test_patrol_moves_only_the_airlock_doors():
    cfg = ip.load_zones()
    specs = ip.door_specs(cfg)
    assert set(specs) == {"patrol_airlock_north", "patrol_airlock_south"}       # 청정 자동문은 지게차 셀이 맡음
    for gate_id, spec in specs.items():
        g = cfg["gates"][gate_id]
        assert spec["mode"] == "rise_z" and spec["leaves"] == {"op": f"{g['prim_path']}/ShutterLeaf"}
        assert spec["center"][2] == pytest.approx(float(g.get("z_base_m", 0.65)) + float(g["height_m"]) / 2.0)
    y_door = ip.door_specs(cfg, ("clean_auto_door",))["clean_auto_door"]       # facility_builder 와 같은 문짝 이름
    assert y_door["mode"] == "bipart_y" and set(y_door["leaves"]) == {"op_pos", "op_neg"}


def test_carter_home_is_clear_of_the_forklift_home():
    cfg = ip.load_zones()
    cx, cy = cfg["robots"]["patrol_carter"]["home_safe_xy"]
    fx, fy = cfg["robots"]["forklift_b"]["home_xy"]
    assert ((cx - fx) ** 2 + (cy - fy) ** 2) ** 0.5 > 5.0


def test_lidar_mode_defaults_to_rtx(monkeypatch):
    monkeypatch.delenv(ip.LIDAR_ENV, raising=False)
    assert ip.lidar_mode() == "rtx"
    assert ip.lidar_mode("RTX") == "rtx"
    assert ip.lidar_mode("physx") == "physx"
    with pytest.raises(ValueError):
        ip.lidar_mode("lidar")
