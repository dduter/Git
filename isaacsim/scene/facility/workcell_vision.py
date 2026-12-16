"""Triggered image acquisition and fixed overhead depth inspection.

measure_round_surface (Cam2 픽업 확인의 윗면 원 맞춤) 는 저장소의 ros2_ws/src/drum_vision (drum_vision.round_surface) 로 옮겼고,
여기서 같은 이름으로 다시 내보냅니다 (반입 라인 ROS 2 의 cam2 노드와 같은 코드).
"""
import sys
from pathlib import Path

import numpy as np

_DRUM_VISION = Path(__file__).resolve().parents[3] / "ros2_ws" / "src" / "drum_vision"      # 저장소 안의 상대 위치
if _DRUM_VISION.is_dir() and str(_DRUM_VISION) not in sys.path:
    sys.path.insert(0, str(_DRUM_VISION))

from drum_vision.round_surface import measure_round_surface  # noqa: E402,F401


class TriggeredFrame:
    """Expose a frame on normal render ticks, leaving the render product idle between requests."""

    def __init__(self, camera_path, annotator_name, resolution):
        self.camera_path = camera_path
        self.annotator_name = annotator_name
        self.resolution = resolution
        self.product = None
        self.annotator = None
        self.frame_started = None

    def acquire(self, frame_number):
        """Return (done, image). A completed request can return no image."""
        try:
            if self.frame_started is None:
                import omni.replicator.core as rep

                if self.product is None:
                    self.product = rep.create.render_product(self.camera_path, self.resolution)
                    self.annotator = rep.AnnotatorRegistry.get_annotator(self.annotator_name)
                    self.annotator.attach([self.product.path])
                self.product.hydra_texture.set_updates_enabled(True)
                self.frame_started = frame_number
                return False, None
            elapsed = frame_number - self.frame_started
            if elapsed < 4:
                return False, None
            data = self.annotator.get_data()
            if data is not None and np.size(data):
                image = np.array(data, copy=True)
                self.cancel()
                return True, image
            if elapsed < 16:
                return False, None
        except Exception as exc:
            print(f"[vision] {self.camera_path}: {exc}", flush=True)
        self.cancel()
        return True, None

    def cancel(self):
        if self.frame_started is not None:
            self.product.hydra_texture.set_updates_enabled(False)
            self.frame_started = None

    def close(self):
        self.cancel()
        if self.product is not None:
            self.annotator.detach([self.product.path])
            self.product.destroy()
            self.product = None
