"""capture_views (켜 둔 렌더 제품을 카메라끼리 함께 쓰기) 와 TriggeredFrame 의 shared 경로. Isaac Sim 없이 가짜 렌더 제품으로."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from facility import capture_views as cv  # noqa: E402
from facility import workcell_vision  # noqa: E402


class FakeAnnotator:
    def __init__(self, name):
        self.name, self.data = name, np.zeros((0,), np.uint8)

    def get_data(self, device=None):
        assert device == "cpu"
        return self.data


class Clock:
    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now


def make_view(clock=None):
    aimed = []
    view = cv.SharedView((1280, 800), product=object(), attach=FakeAnnotator, aim=aimed.append, clock=clock or Clock())
    return view, aimed


def test_mode_and_device_from_environment(monkeypatch):
    monkeypatch.delenv(cv.MODE_ENV, raising=False)
    monkeypatch.delenv(cv.DEVICE_ENV, raising=False)
    assert cv.mode() == "toggle" and not cv.shared() and cv.device() == "cuda"
    monkeypatch.setenv(cv.MODE_ENV, "shared")
    monkeypatch.setenv(cv.DEVICE_ENV, "cpu")
    assert cv.shared() and cv.device() == "cpu"
    monkeypatch.setenv(cv.MODE_ENV, "always")
    with pytest.raises(ValueError):
        cv.mode()
    monkeypatch.setenv(cv.DEVICE_ENV, "gpu")
    with pytest.raises(ValueError):
        cv.device()


def test_one_camera_at_a_time_and_park_after_release():
    view, aimed = make_view()
    view.want(["rgb", "distance_to_image_plane"])
    view.want(["rgb"])                                          # 이미 붙인 것은 그대로
    assert sorted(view.annotators) == ["distance_to_image_plane", "rgb"]
    first = view.claim("a", "/Cam/A")
    assert first == 1 and view.camera == "/Cam/A" and aimed == ["/Cam/A"]
    assert view.claim("a", "/Cam/A") == first                   # 같은 주인이 다시 불러도 그대로 (warmup 이어 셈)
    assert view.claim("b", "/Cam/B") is None and view.waits == 1
    view.release("b")                                           # 주인이 아니면 아무 일 없음
    assert view.owner == "a"
    view.release("a")
    assert view.owner is None and view.camera == cv.PARK_CAMERA and aimed[-1] == cv.PARK_CAMERA
    second = view.claim("b", "/Cam/B")
    assert second == first + 1 and view.camera == "/Cam/B"


def test_same_owner_new_camera_restarts_warmup():
    view, _ = make_view()
    first = view.claim("a", "/Cam/A")
    assert view.claim("a", "/Cam/A2") == first + 1


def test_read_only_for_owner_and_only_when_data():
    view, _ = make_view()
    view.want(["rgb"])
    view.claim("a", "/Cam/A")
    assert view.read("a", "rgb") is None                        # 아직 비어 있음
    view.annotators["rgb"].data = np.ones((2, 3, 4), np.uint8)
    assert view.read("b", "rgb") is None
    assert view.read("a", "distance_to_image_plane") is None    # 붙이지 않은 annotator
    assert view.read("a", "rgb").shape == (2, 3, 4)


def test_stale_owner_is_evicted():
    clock = Clock()
    view, _ = make_view(clock)
    view.claim("a", "/Cam/A")
    clock.now = cv.STALE_FRAMES
    assert view.claim("b", "/Cam/B") is None                    # 아직 한도 안
    clock.now = cv.STALE_FRAMES + 1
    assert view.claim("b", "/Cam/B") is not None and view.evictions == 1 and view.owner == "b"


def test_host_converts_annotator_values():
    assert cv.host(None).size == 0
    assert cv.host([1, 2]).tolist() == [1, 2]

    class Warp:
        size = 2

        def numpy(self):
            return np.array([3, 4])

    assert cv.host(Warp()).tolist() == [3, 4]


def test_triggered_frame_shared_waits_warms_up_and_releases(monkeypatch):
    view, aimed = make_view()
    monkeypatch.setenv(cv.MODE_ENV, "shared")
    monkeypatch.setattr(cv, "view", lambda resolution, annotators: (view.want(annotators), view)[1])
    a = workcell_vision.TriggeredFrame("/Cam/A", "rgb", (1280, 800))
    b = workcell_vision.TriggeredFrame("/Cam/B", "rgb", (1280, 800))
    a.prepare()                                                 # shared 는 할 일 없음 (렌더 제품을 따로 만들지 않음)
    assert a.product is None and a.view is view
    assert a.acquire(0) == (False, None) and view.camera == "/Cam/A"
    assert b.acquire(0) == (False, None) and view.owner is a    # B 는 A 가 끝날 때까지 기다림
    view.annotators["rgb"].data = np.full((4, 4, 3), 7, np.uint8)
    assert a.acquire(a.WARMUP - 1) == (False, None)             # 카메라를 바꾼 뒤 warmup 전에는 읽지 않음
    done, image = a.acquire(a.WARMUP)
    assert done and image.shape == (4, 4, 3) and view.owner is None and view.camera == cv.PARK_CAMERA
    assert b.acquire(10) == (False, None) and view.camera == "/Cam/B"   # 이제 B 차례: warmup 을 처음부터
    assert b.acquire(10 + b.WARMUP)[0]
    assert aimed == ["/Cam/A", cv.PARK_CAMERA, "/Cam/B", cv.PARK_CAMERA]


def test_triggered_frame_shared_gives_up_after_waiting(monkeypatch):
    view, _ = make_view()
    monkeypatch.setenv(cv.MODE_ENV, "shared")
    monkeypatch.setattr(cv, "view", lambda resolution, annotators: (view.want(annotators), view)[1])
    frame = workcell_vision.TriggeredFrame("/Cam/A", "rgb", (1280, 800))
    view.claim("someone", "/Cam/X")
    assert frame.acquire(0) == (False, None)
    assert frame.acquire(frame.WAIT_LIMIT) == (False, None)
    assert frame.acquire(frame.WAIT_LIMIT + 1) == (True, None)  # 오래 기다리면 이번 요청은 영상 없이 끝냄


def test_triggered_frame_shared_times_out_without_image(monkeypatch):
    view, _ = make_view()
    monkeypatch.setenv(cv.MODE_ENV, "shared")
    monkeypatch.setattr(cv, "view", lambda resolution, annotators: (view.want(annotators), view)[1])
    frame = workcell_vision.TriggeredFrame("/Cam/A", "rgb", (1280, 800))
    frame.acquire(0)
    assert frame.acquire(frame.GIVE_UP - 1) == (False, None)
    assert frame.acquire(frame.GIVE_UP) == (True, None) and view.owner is None
