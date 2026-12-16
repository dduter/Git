"""Cam2 픽업 확인 (rclpy 없이): 픽업 지점 위에서 아래를 본 깊이 영상에서 드럼 윗면 원을 맞춥니다.

코드는 ros2_ws/src/drum_vision 의 drum_vision.round_surface 에 있습니다 (시설 sim_runner 의 Cam2 픽업 확인과 같은 코드 · 같은 허용치).
오염 · 손상 판정이 아니라 드럼 자리 · 높이 · 기울기를 재는 기하 측정입니다.
"""
from __future__ import annotations

try:
    from drum_vision.round_surface import check_pickup, measure_round_surface
except ImportError:                                  # colcon 으로 설치하지 않고 저장소에서 바로 돌릴 때 (테스트)
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "drum_vision"))
    from drum_vision.round_surface import check_pickup, measure_round_surface

__all__ = ["check_pickup", "measure_round_surface"]
