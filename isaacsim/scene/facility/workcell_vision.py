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
    """Expose a frame on normal render ticks, leaving the render product idle between requests.

    INTAKE_CAPTURE_VIEWS=shared 면 (facility/capture_views.py) 자기 렌더 제품을 켜고 끄지 않고, 해상도가 같은 카메라끼리 함께 쓰는
    켜 둔 렌더 제품의 카메라를 찍을 때만 이 카메라로 바꿉니다 (켜고 끌 때마다 뷰포트를 다시 만들어 생기는 프레임 튐 · 깜빡임을 없앰).
    다른 카메라가 쓰는 중이면 기다리고, WAIT_LIMIT 번 넘게 기다리면 이번 요청은 영상 없이 끝냅니다.
    """

    WARMUP = 4                  # 켠 (카메라를 바꾼) 뒤 이만큼 (acquire 의 frame_number 로) 지난 영상을 읽음
    GIVE_UP = 16                # 켠 뒤 이만큼 지나도 영상이 없으면 실패
    WAIT_LIMIT = 300            # shared: 다른 카메라를 기다리는 한도

    def __init__(self, camera_path, annotator_name, resolution):
        from facility import capture_views

        self.camera_path = camera_path
        self.annotator_name = annotator_name
        self.resolution = resolution
        self.product = None
        self.annotator = None
        self.frame_started = None
        self.view = capture_views.view(resolution, (annotator_name,)) if capture_views.shared() else None
        self._generation = None
        self._wait_from = None

    def prepare(self) -> None:
        """렌더 제품을 미리 만들어 꺼 둡니다 (재생 중 첫 촬영 때 만들며 한 번 크게 멈추지 않게). shared 는 만들 때 이미 됨.
        실패하면 처음처럼 찍을 때 만듭니다."""
        if self.view is not None or self.product is not None:
            return
        try:
            import omni.replicator.core as rep

            self.product = rep.create.render_product(self.camera_path, self.resolution)
            self.annotator = rep.AnnotatorRegistry.get_annotator(self.annotator_name)
            self.annotator.attach([self.product.path])
            self.product.hydra_texture.set_updates_enabled(False)
        except Exception as exc:
            print(f"[vision] {self.camera_path}: 렌더 제품을 미리 만들지 못함, 찍을 때 만듭니다 ({exc!r})", flush=True)
            product, self.product, self.annotator = self.product, None, None
            if product is not None:
                try:
                    product.destroy()
                except Exception:
                    pass

    def acquire(self, frame_number):
        """Return (done, image). A completed request can return no image."""
        try:
            if self.view is not None:
                return self._acquire_shared(frame_number)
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
            if elapsed < self.WARMUP:
                return False, None
            data = self.annotator.get_data()
            if data is not None and np.size(data):
                image = np.array(data, copy=True)
                self.cancel()
                return True, image
            if elapsed < self.GIVE_UP:
                return False, None
        except Exception as exc:
            print(f"[vision] {self.camera_path}: {exc}", flush=True)
        self.cancel()
        return True, None

    def _acquire_shared(self, frame_number):
        generation = self.view.claim(self, self.camera_path)
        if generation is None:                      # 같은 해상도의 다른 카메라가 찍는 중
            self.frame_started = None
            if self._wait_from is None:
                self._wait_from = frame_number
            if frame_number - self._wait_from <= self.WAIT_LIMIT:
                return False, None
            print(f"[vision] {self.camera_path}: 같은 해상도의 다른 카메라가 오래 써서 이번 촬영을 건너뜀", flush=True)
            self._wait_from = None
            return True, None
        self._wait_from = None
        if self.frame_started is None or generation != self._generation:
            self._generation, self.frame_started = generation, frame_number   # 카메라를 막 바꿈: 처음부터 셈
            return False, None
        elapsed = frame_number - self.frame_started
        if elapsed < self.WARMUP:
            return False, None
        data = self.view.read(self, self.annotator_name)
        if data is not None and np.size(data):
            image = np.array(data, copy=True)
            self.cancel()
            return True, image
        if elapsed < self.GIVE_UP:
            return False, None
        self.cancel()
        return True, None

    def cancel(self):
        if self.view is not None:
            self.view.release(self)
            self.frame_started, self._wait_from = None, None
            return
        if self.frame_started is not None:
            self.product.hydra_texture.set_updates_enabled(False)
            self.frame_started = None

    def close(self):
        self.cancel()
        if self.product is not None:
            self.annotator.detach([self.product.path])
            self.product.destroy()
            self.product = None
