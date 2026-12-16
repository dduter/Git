"""라이브러리 규칙: ROS 2 · Isaac Sim 을 import 하지 않음, 가벼운 모듈은 numpy 만으로 import, 기존 import 경로는 같은 객체."""
import ast
import sys
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[2]                   # 저장소 루트 (ros2_ws/src/drum_vision 의 위)
LIB = PACKAGE / "drum_vision"
sys.path.insert(0, str(PACKAGE))

FORBIDDEN = {"rclpy", "isaacsim", "omni", "pxr", "carb"}
LIGHT = ("__init__.py", "verdicts.py", "round_surface.py", "top_camera.py", "depth_shape.py",
         "inspector.py")                                     # numpy 만으로 import (inspector 는 모델을 만들 때 불러옴)
STDLIB_OK = {"__future__", "dataclasses", "math", "os", "pathlib", "typing", "csv", "collections", "functools", "itertools",
             "json", "threading", "time"}


def _top_imports(path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    names = set()
    for node in tree.body:                                       # 모듈 맨 위의 import 만 (함수 안은 쓸 때 import)
        if isinstance(node, ast.Import):
            names |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            names.add(node.module.split(".")[0])
    return names


def test_no_ros_or_isaac_imports():
    for path in sorted(LIB.rglob("*.py")):
        tree = ast.parse(path.read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                tops = {alias.name.split(".")[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom) and node.level == 0:
                tops = {node.module.split(".")[0]}
            else:
                continue
            assert not tops & FORBIDDEN and not any(t.startswith("nuclear_") for t in tops), (path, tops)
        assert "/home/" not in path.read_text(encoding="utf-8"), path


@pytest.mark.parametrize("name", LIGHT)
def test_light_modules_need_only_numpy(name):
    extra = _top_imports(LIB / name) - STDLIB_OK - {"numpy", "drum_vision"}
    assert not extra, (name, extra)


def test_weights_dir_is_not_in_the_library():
    assert not (LIB / "anomaly" / "weights").exists()
    text = (LIB / "anomaly" / "backbone.py").read_text(encoding="utf-8")
    assert "Path(__file__)" not in text and "DRUM_VISION_WEIGHTS" in text


def test_top_camera_reads_the_line_config():
    from drum_vision import top_camera

    cfg = top_camera.load_config(REPO / "isaacsim" / "scene" / "conveyor_diverter" / "config" / "repack_camera.yaml")
    assert isinstance(cfg, top_camera.CameraConfig)


def test_old_import_paths_give_the_same_objects():
    pytest.importorskip("yaml")
    scene = REPO / "isaacsim" / "scene"
    sys.path.insert(0, str(scene))
    from conveyor_diverter import repack_camera as rc

    from drum_vision import round_surface, top_camera, verdicts

    assert rc.estimate_drum is top_camera.estimate_drum and rc.load_config().__class__ is top_camera.CameraConfig
    from facility.workcell_vision import measure_round_surface

    assert measure_round_surface is round_surface.measure_round_surface
    sys.path.insert(0, str(PACKAGE.parent / "nuclear_intake"))
    from nuclear_intake.logic import pickup, verdicts as intake_verdicts

    assert pickup.check_pickup is round_surface.check_pickup
    assert intake_verdicts.combine is verdicts.combine_cameras and intake_verdicts.best_label is verdicts.best_status
