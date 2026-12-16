"""찍은 영상을 받는 함수 (add_capture_listener): 장면마다 한 번, 모델에 보낸 영상 · 그려진 시각으로 (Isaac Sim 없이)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import live_inspection as li  # noqa: E402


class FakeClient:
    def __init__(self):
        self.sent = []

    def submit(self, request):
        self.sent.append(request)
        return len(self.sent)


def _inspection(tmp_path, timing="render"):
    """저장 스레드 대신 그 자리에서 일을 하는 검사 연동 (서버 · 카메라 없이 _capture 만 봅니다)."""
    inspection = object.__new__(li.LiveInspection)
    inspection.cameras = SimpleNamespace(timing=timing, grab=lambda name: None)
    inspection.render_lags, inspection.errors, inspection._kept = [], [], []
    inspection.out_dir, inspection.mode, inspection.captured = tmp_path, "live", 0
    inspection.plan = SimpleNamespace(view=lambda name: None)
    inspection.noise = SimpleNamespace(enabled=False)
    inspection.monitor, inspection.client = None, FakeClient()
    inspection._lock = li.threading.Lock()
    inspection._saver = SimpleNamespace(put=lambda key, work: work())
    inspection._capture_listeners = []
    return inspection


def _drum(index=7):
    return dict(info=SimpleNamespace(index=index), damage={}, label={})


def test_listener_gets_each_shot_once_with_render_time(tmp_path):
    inspection = _inspection(tmp_path)
    heard = []
    inspection.add_capture_listener(lambda **kw: heard.append(kw))
    rgb = np.full((4, 6, 3), 90, np.uint8)
    depth = np.full((4, 6), 1.5, np.float32)
    shot = SimpleNamespace(name="label_085", kind="label", camera="cam1", upstream=0.85)
    inspection._capture(_drum(), shot, 0.851, (0.0, 15.8), 12.5, frame=dict(rgb=rgb, depth=depth), render_lag=0.05)
    assert len(heard) == 1
    got = heard[0]
    assert (got["drum"], got["shot"], got["camera"], got["upstream"]) == (7, "label_085", "cam1", 0.85)
    assert abs(got["stamp"] - 12.45) < 1e-9                     # 찍은 프레임의 시각 - 렌더 지연 = 영상이 그려진 시각
    assert got["rgb"] is rgb                                    # 잡음을 껐으면 렌더한 영상 그대로
    assert got["depth"] is depth                                # 라벨 장면은 깊이를 저장하지 않지만 넘김
    assert (tmp_path / "drum_0007" / "label_085.png").exists()
    assert inspection.client.sent[0]["op"] == "label"           # 검사 요청은 그대로


def test_listener_failure_does_not_stop_inspection(tmp_path):
    inspection = _inspection(tmp_path, timing="frame")
    heard = []

    def broken(**kw):
        raise RuntimeError("ros down")

    inspection.add_capture_listener(broken)
    inspection.add_capture_listener(lambda **kw: heard.append(kw["stamp"]))
    shot = SimpleNamespace(name="label_065", kind="label", camera="cam1", upstream=0.65)
    inspection._capture(_drum(), shot, 0.65, (0.0, 15.8), 3.0, frame=dict(rgb=np.zeros((2, 2, 3), np.uint8), depth=None))
    assert heard == [3.0]                                       # 렌더 지연이 없으면 찍은 프레임의 시각
    assert len(inspection.client.sent) == 1
    assert inspection.errors and "ros down" in inspection.errors[0]
