"""Anomaly detectors for drum damage: fit on normal drums only, then score new views. See README.md.

코드는 ros2_ws/src/drum_vision 의 drum_vision.anomaly 로 옮겼습니다. 여기서는 가중치 폴더(이 폴더의 weights/, Git 제외)를 알려 주고
같은 이름으로 다시 내보냅니다 (intake_inspection.models.AnomalyDINO 등 기존 import 그대로).
"""
from pathlib import Path

from drum_vision.anomaly import BACKBONES, CFM, AnomalyDINO, Backbone, Result, SubspaceAD, set_weights_dir

WEIGHTS = Path(__file__).resolve().parent / "weights"
set_weights_dir(WEIGHTS)

__all__ = ["AnomalyDINO", "SubspaceAD", "CFM", "Backbone", "BACKBONES", "Result", "WEIGHTS"]
