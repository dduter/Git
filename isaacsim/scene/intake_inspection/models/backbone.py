"""drum_vision.anomaly.backbone 을 다시 내보냅니다 (코드는 ros2_ws/src/drum_vision). WEIGHTS 는 이 폴더의 weights/."""
from pathlib import Path

from drum_vision.anomaly.backbone import (BACKBONES, MEAN, STD, Backbone, Result, as_backbone, grid_mask,  # noqa: F401
                                          set_weights_dir, weights_dir)

WEIGHTS = Path(__file__).resolve().parent / "weights"
