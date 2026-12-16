"""재포장 공간 상단 RGB-D 카메라: 깊이 영상으로 받침의 드럼 · 적재 지점의 오버팩을 추정합니다.

추정 코드는 저장소의 ros2_ws/src/drum_vision (drum_vision.top_camera) 로 옮겼습니다. 이 파일은 그것을 같은 이름으로 다시 내보내고
(from conveyor_diverter import repack_camera as rc 그대로), 설정 파일 위치(config/repack_camera.yaml)만 정합니다.

  estimate_drum      윗 테두리의 원, 테두리 높이 · 기울기, 상한 테두리 구간, 발자국
  lean_from_mid      측정 커튼이 잰 아래 몸통의 중심을 더해 윗부분이 기운 양과 발자국을 다시 구함
  estimate_overpack  플랜지 윗면 고리의 안쪽 가장자리 원
  choose_tool_yaw    갈고리 4 개가 성한 테두리에 걸리는 공구 회전각
  place_plan         넣는 자리 옮김 · 안벽과의 틈
  ring_features · estimate_lid · locate_bolts   덮개 볼트 · 플랜지 구멍 (허프 원)

밝기 · 색은 쓰지 않습니다. 카메라 prim 과 촬영은 repack_camera_usd.py.
"""
from __future__ import annotations

from pathlib import Path
import sys
from typing import Optional

_DRUM_VISION = Path(__file__).resolve().parents[3] / "ros2_ws" / "src" / "drum_vision"      # 저장소 안의 상대 위치
if _DRUM_VISION.is_dir() and str(_DRUM_VISION) not in sys.path:
    sys.path.insert(0, str(_DRUM_VISION))

from drum_vision import top_camera as _camera  # noqa: E402
from drum_vision.top_camera import *  # noqa: E402,F401,F403

globals().update({k: v for k, v in vars(_camera).items() if not k.startswith("__")})     # 밑줄 이름 (_hough_circles 등) 도 그대로

CONFIG = Path(__file__).resolve().parent / "config" / "repack_camera.yaml"


def load_config(path: Optional[Path] = None) -> "CameraConfig":  # noqa: F405
    return _camera.load_config(path or CONFIG)
