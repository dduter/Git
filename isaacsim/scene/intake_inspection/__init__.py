"""반입 게이트 드럼 손상 검사: 게이트 D455 카메라(gate_camera*.py)와 이상 탐지 모델(models/). README.md 참고.

검출 코드 (이상 탐지 모델 · 판정 합치기 · 형상 채널 깊이 그림 · 라벨 판독) 는 저장소의 ros2_ws/src/drum_vision 라이브러리에 있습니다.
이 패키지를 import 하면 그 폴더를 sys.path 에 넣어 설치하지 않고도 drum_vision 을 쓰게 합니다 (이 파일 기준 상대 위치).
"""
import sys as _sys
from pathlib import Path as _Path

_DRUM_VISION = _Path(__file__).resolve().parents[3] / "ros2_ws" / "src" / "drum_vision"
if _DRUM_VISION.is_dir() and str(_DRUM_VISION) not in _sys.path:
    _sys.path.insert(0, str(_DRUM_VISION))
