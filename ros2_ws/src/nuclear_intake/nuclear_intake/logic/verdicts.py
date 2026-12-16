"""검사 카메라 판정 합치기 (rclpy 없이): 카메라 노드가 낸 장면별 판정 -> 드럼 하나의 외형 · 오염 · 라벨 판정.

규칙은 ros2_ws/src/drum_vision 의 drum_vision.verdicts 한곳에 있습니다 (Isaac Sim 쪽 반입 검사와 같은 코드).
'못 본 장면이 있으면 정상이라고 하지 않음' 도 그쪽 combine_cameras 에 있습니다.
"""
from __future__ import annotations

try:
    from drum_vision import verdicts as _verdicts
except ImportError:                                  # colcon 으로 설치하지 않고 저장소에서 바로 돌릴 때 (테스트)
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "drum_vision"))
    from drum_vision import verdicts as _verdicts

LABEL_RANK = _verdicts.LABEL_RANK
vote = _verdicts.vote
best_label = _verdicts.best_status          # {status, kind, serial, ...} 중 DB 와 맞은 것 > 어긋난 것 > 다시 찍기
combine = _verdicts.combine_cameras         # (verdicts, expected_views, shape_enabled) -> 드럼 하나의 판정
