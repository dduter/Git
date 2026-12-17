"""intake_line.sh 가 쓰는 환경 변수: 카메라 해상도 · 렌더 주기 · 찍을 때만 렌더, 센서 잡음 끄기 (Isaac Sim 없이)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import gate_camera as gc  # noqa: E402
from intake_inspection import live_inspection as li  # noqa: E402
from intake_inspection import sensor_noise  # noqa: E402


def test_resolution_override(monkeypatch):
    default = gc.load_spec("cam1")
    monkeypatch.setenv(gc.RESOLUTION_ENV, "cam1=1280x800")
    cam1 = gc.load_spec("cam1")
    assert cam1.resolution == (1280, 800)
    assert cam1.horizontal_aperture_mm == default.horizontal_aperture_mm      # 가로 화각은 그대로
    fx, fy = gc.intrinsics(cam1)[:2]
    assert fx == pytest.approx(fy)                                            # 정사각 픽셀
    assert fx == pytest.approx(gc.intrinsics(default)[0] * 1280 / default.resolution[0])
    assert gc.load_spec("entrance").resolution == (800, 500)                  # 적지 않은 카메라는 설정대로 (gate_camera.yaml)


def test_resolution_override_rejects_bad_values(monkeypatch):
    monkeypatch.setenv(gc.RESOLUTION_ENV, "cam1=1280by800")
    with pytest.raises(ValueError):
        gc.load_spec("cam1")
    monkeypatch.setenv(gc.RESOLUTION_ENV, "entrance=1280x720")              # D455 는 16:10 이어야 함
    with pytest.raises(ValueError):
        gc.load_spec("entrance")


def test_render_override_keeps_the_judging_resolution(monkeypatch):
    monkeypatch.setenv(gc.RESOLUTION_ENV, "cam1=800x500")
    monkeypatch.delenv(gc.RENDER_ENV, raising=False)
    assert gc.load_spec("cam1").render_size == (800, 500)                    # 적지 않으면 판정 해상도로 렌더
    monkeypatch.setenv(gc.RENDER_ENV, "cam1=1280x800")
    cam1 = gc.load_spec("cam1")
    assert cam1.resolution == (800, 500) and cam1.render_size == (1280, 800)   # 자르기 상자 · 내부 파라미터는 800 x 500 그대로
    assert gc.load_spec("entrance").render_size == (800, 500)
    monkeypatch.setenv(gc.RENDER_ENV, "cam1=1280x720")                       # 가로세로 비가 다르면 거절
    with pytest.raises(ValueError):
        gc.load_spec("cam1")
    monkeypatch.setenv(gc.RENDER_ENV, "cam1=640x400")                        # 판정 해상도보다 작으면 거절
    with pytest.raises(ValueError):
        gc.load_spec("cam1")


def test_sensor_noise_off(monkeypatch):
    assert sensor_noise.load().enabled                                       # 설정의 기본값은 켬
    monkeypatch.setenv(sensor_noise.NOISE_ENV, "off")
    assert sensor_noise.load().describe() == dict(enabled=False)


class FakeTexture:
    def __init__(self):
        self.calls = []

    def set_updates_enabled(self, on):
        self.calls.append(bool(on))


class FakeProduct:
    def __init__(self):
        self.hydra_texture = FakeTexture()


def _cameras(hz, gating=False, warmup_frames=0, names=("cam1",)):
    cams = object.__new__(li.LiveCameras)                                     # 렌더 제품 없이 tick 만 봅니다
    cams.names = tuple(names)
    cams._products = {name: FakeProduct() for name in names}
    cams.hz, cams.period = hz, (1.0 / hz if hz > 0 else 0.0)
    cams.gating, cams.warmup_frames = gating, warmup_frames
    cams._due, cams._rendering = {}, {name: True for name in names}
    cams._frame, cams._on_since, cams.switches = 0, {name: 0 for name in names}, 0
    return cams


def test_camera_tick_renders_every_fourth_frame_at_15hz():
    cams = _cameras(15.0)
    rendered = []
    for frame in range(24):                                                  # 60 프레임/초
        cams.tick(frame / 60.0)
        rendered.append(cams._rendering["cam1"])
    assert [i for i, on in enumerate(rendered) if on] == [0, 4, 8, 12, 16, 20]
    cams.tick(0.0)                                                           # 다시 재생하면 시각이 0 부터
    assert cams._rendering["cam1"]


def test_camera_tick_off_by_default(monkeypatch):
    monkeypatch.delenv(li.CAMERA_HZ_ENV, raising=False)
    assert li.camera_hz() == 0.0
    cams = _cameras(0.0)
    for frame in range(8):
        cams.tick(frame / 60.0)
    assert cams._products["cam1"].hydra_texture.calls == []                   # 매 프레임 렌더 (건드리지 않음)
    monkeypatch.setenv(li.CAMERA_HZ_ENV, "-1")
    with pytest.raises(ValueError):
        li.camera_hz()


class FakeWarpArray:
    """GPU 에 둔 annotator 가 돌려주는 Warp 배열 흉내: numpy() 를 불러야 CPU 배열이 됩니다."""

    def __init__(self, array):
        self._array = array
        self.size = array.size

    def numpy(self):
        return self._array.copy()


class FakeAnnotator:
    def __init__(self, array, on_gpu):
        self.array, self.on_gpu, self.devices = array, on_gpu, []

    def get_data(self, device=None):
        self.devices.append(device)
        if self.on_gpu and device != "cpu":
            return FakeWarpArray(self.array)                    # numpy 로 바꾸지 않으면 쓸 수 없는 값
        return FakeWarpArray(self.array).numpy() if self.on_gpu else self.array


def _grab_cameras(on_gpu, rgb, depth):
    cams = object.__new__(li.LiveCameras)
    cams.gating = False
    cams._rgb = {"cam1": FakeAnnotator(rgb, on_gpu)}
    cams._depth = {"cam1": FakeAnnotator(depth, on_gpu)}
    return cams


@pytest.mark.parametrize("on_gpu", [False, True])
def test_grab_reads_host_arrays(on_gpu):
    rgb = np.random.default_rng(0).integers(0, 255, (8, 10, 4), dtype=np.uint8)
    depth = np.linspace(0.5, 2.0, 80, dtype=np.float32).reshape(8, 10)
    cams = _grab_cameras(on_gpu, rgb, depth)
    frame = cams.grab("cam1")
    assert np.array_equal(frame["rgb"], rgb[:, :, :3]) and np.array_equal(frame["depth"], depth)
    assert np.array_equal(cams.grab_rgb("cam1"), rgb[:, :, :3])
    assert set(cams._rgb["cam1"].devices) == {"cpu"}                       # 찍을 때만 CPU 로 달라고 합니다


def test_grab_before_first_frame_returns_none():
    cams = _grab_cameras(True, np.zeros((0,), np.uint8), np.zeros((0,), np.float32))
    assert cams.grab("cam1") is None and cams.grab_rgb("cam1") is None


def test_camera_device_env(monkeypatch):
    monkeypatch.delenv(li.CAMERA_DEVICE_ENV, raising=False)
    assert li.camera_device() == "cpu"                                     # 환경 변수가 없으면 cpu
    monkeypatch.setenv(li.CAMERA_DEVICE_ENV, "CUDA")
    assert li.camera_device() == "cuda"
    monkeypatch.setenv(li.CAMERA_DEVICE_ENV, "gpu")
    with pytest.raises(ValueError):
        li.camera_device()


def test_gating_env(monkeypatch):
    for name in (li.CAMERA_GATING_ENV, li.CAMERA_LEAD_ENV, li.CAMERA_WARMUP_ENV):
        monkeypatch.delenv(name, raising=False)
    assert li.camera_gating() is False                                     # 환경 변수가 없으면 매 프레임 렌더
    assert li.camera_lead_m() == pytest.approx(li.DEFAULT_LEAD_M)
    assert li.camera_warmup_frames() == li.DEFAULT_WARMUP_FRAMES
    monkeypatch.setenv(li.CAMERA_GATING_ENV, "ON")
    monkeypatch.setenv(li.CAMERA_LEAD_ENV, "0.2")
    monkeypatch.setenv(li.CAMERA_WARMUP_ENV, "8")
    assert li.camera_gating() is True and li.camera_lead_m() == pytest.approx(0.2) and li.camera_warmup_frames() == 8
    for name, bad in ((li.CAMERA_GATING_ENV, "maybe"), (li.CAMERA_LEAD_ENV, "-0.1"), (li.CAMERA_WARMUP_ENV, "-1")):
        monkeypatch.setenv(name, bad)
        with pytest.raises(ValueError):
            (li.camera_gating if name == li.CAMERA_GATING_ENV else
             li.camera_lead_m if name == li.CAMERA_LEAD_ENV else li.camera_warmup_frames)()


def test_gating_rejects_hz_and_cuda():
    li.check_camera_options(True, 0.0, "cpu")
    li.check_camera_options(False, 15.0, "cuda")
    with pytest.raises(ValueError):
        li.check_camera_options(True, 15.0, "cpu")                          # 둘 다 렌더 제품을 켜고 끔
    with pytest.raises(ValueError):
        li.check_camera_options(True, 0.0, "cuda")                          # 다시 켠 직후 GPU 영상을 읽으면 죽음


def test_gating_turns_cameras_on_only_when_wanted_and_waits_after_on():
    rgb = np.full((4, 6, 4), 7, np.uint8)
    cams = _cameras(0.0, gating=True, warmup_frames=3)
    cams._rgb = {"cam1": FakeAnnotator(rgb, False)}
    cams._depth = {"cam1": FakeAnnotator(np.ones((4, 6), np.float32), False)}
    cams.tick(0.0, set())                                                    # 아무 드럼도 가까이 없음 -> 끔
    assert cams._products["cam1"].hydra_texture.calls == [False]
    assert cams.grab("cam1") is None and cams.grab_rgb("cam1") is None       # 꺼 둔 카메라의 지난 영상은 읽지 않음
    assert cams._rgb["cam1"].devices == []
    ready = []
    for frame in range(1, 6):
        cams.tick(frame / 60.0, {"cam1"})
        ready.append(cams.grab("cam1") is not None)
    assert ready == [False, False, False, True, True]                        # 켠 프레임부터 3 프레임은 지난 영상
    assert cams._products["cam1"].hydra_texture.calls == [False, True]       # 켜 둔 동안은 건드리지 않음
    cams.tick(6 / 60.0, None)
    assert cams._products["cam1"].hydra_texture.calls == [False, True, False] and cams.switches == 3


def _inspection(shots, background=()):
    inspection = object.__new__(li.LiveInspection)                          # 서버 · 카메라 없이 켤 카메라 고르기만 봅니다
    inspection.camera_lead_m = 0.10
    inspection.cameras = SimpleNamespace(timing="frame")
    inspection._background = set(background)
    inspection._near = {}
    inspection._drums = {1: dict(pending=list(shots))}
    return inspection


def _shot(camera, upstream):
    return SimpleNamespace(name=f"{camera}_{upstream}", camera=camera, upstream=upstream)


def test_wanted_cameras_follow_drum_position():
    shots = [_shot("cam1", 0.85), _shot("cam1", 0.75), _shot("cam1", 0.65), _shot("entrance", 0.45)]
    inspection = _inspection(shots)
    inspection.observe(1, 1.2, (0.0, 0.0), 0.0)                             # 아직 멀리 (찍지 않음)
    assert inspection._near == {1: 1.2}
    assert inspection.wanted_cameras() == set() and inspection._near == {}
    inspection._near[1] = 0.94                                               # 0.85 + 0.10 안
    assert inspection.wanted_cameras() == {"cam1"}
    assert inspection.wanted_cameras() == set()                              # 이번 프레임에 안 본 드럼(게이트를 지남 등)
    inspection._drums[1]["pending"] = shots[3:]                              # Cam1 장면을 다 찍음
    inspection._near[1] = 0.60
    assert inspection.wanted_cameras() == set()                              # 입구는 0.45 + 0.10 = 0.55 부터
    inspection._near[1] = 0.55
    assert inspection.wanted_cameras() == {"entrance"}
    inspection._drums[1]["pending"] = []
    inspection._near[1] = 0.40
    assert inspection.wanted_cameras() == set()


def test_wanted_cameras_keep_background_cameras_on():
    inspection = _inspection([], background=("cam1", "entrance"))            # 빈 벨트 영상을 아직 못 찍음 (collect)
    assert inspection.wanted_cameras() == {"cam1", "entrance"}


# ---------------------------------------------------------------- 영상이 그려진 시각으로 찍기 (INTAKE_CAPTURE_TIMING=render)
def test_capture_timing_env(monkeypatch):
    monkeypatch.delenv(li.CAPTURE_TIMING_ENV, raising=False)
    assert li.capture_timing() == "frame"
    monkeypatch.setenv(li.CAPTURE_TIMING_ENV, "Render")
    assert li.capture_timing() == "render"
    monkeypatch.setenv(li.CAPTURE_TIMING_ENV, "late")
    with pytest.raises(ValueError):
        li.capture_timing()
    with pytest.raises(ValueError):
        li.check_camera_options(False, 15.0, "cpu", "render")               # 15 Hz 렌더와 함께 못 씀
    li.check_camera_options(True, 0.0, "cpu", "render")


def test_position_at_interpolates():
    history = [(0.0, 1.00, 0.0, 15.85), (1 / 60, 0.99, 0.01, 15.85), (2 / 60, 0.98, 0.02, 15.85)]
    assert li.position_at(history, 1.5 / 60) == pytest.approx((0.985, 0.015, 15.85))
    assert li.position_at(history, -0.01) is None                            # 기록보다 앞
    assert li.position_at(history, 1.0) == pytest.approx((0.98, 0.02, 15.85))


def test_calibration_timing_file(tmp_path):
    assert li.calibration_timing(tmp_path) == "frame"                        # 파일이 없으면 예전 방식
    (tmp_path / li.TIMING_FILE).write_text('{"timing": "render"}', encoding="utf-8")
    assert li.calibration_timing(tmp_path) == "render"


class FakeRenderCameras:
    """영상이 lag 초 늦게 나오는 카메라. grab() 은 그 영상이 그려진 시각을 돌려줍니다."""

    timing = "render"

    def __init__(self, lag):
        self.lag, self.now = lag, 0.0

    def render_lag(self):
        return self.lag

    def grab(self, name):
        return {"rendered_at": round(self.now - self.lag, 6)}


def _render_inspection(lag, shots):
    inspection = object.__new__(li.LiveInspection)
    inspection.cameras = FakeRenderCameras(lag)
    inspection._near = {}
    inspection._drums = {1: dict(pending=list(shots), info=SimpleNamespace(index=1))}
    inspection.render_time_missing = 0
    inspection.errors = []
    taken = []
    inspection._capture = lambda drum, shot, upstream, xy, sim_time, **kw: taken.append(
        dict(shot=shot.name, upstream=upstream, frame=kw["frame"], lag=kw["render_lag"], trigger=kw["trigger_upstream"],
             now=sim_time))
    return inspection, taken


@pytest.mark.parametrize("lag_frames", [2, 3])
def test_render_timing_captures_same_drum_position(lag_frames):
    """렌더 지연이 달라도 (창 없음 2 프레임, 창 3 프레임) 영상 속 드럼 위치가 찍을 위치에 가장 가까운 영상을 씁니다."""
    dt, speed, phase = 1 / 60, 0.32, 0.0021
    shots = [_shot("cam1", 0.75), _shot("entrance", 0.45)]
    inspection, taken = _render_inspection(lag_frames * dt, shots)
    for k in range(200):
        t = k * dt
        upstream = 1.0 + phase - speed * t
        inspection.cameras.now = t
        inspection.observe(1, upstream, (0.0, 15.85), t)
    assert [r["shot"] for r in taken] == ["cam1_0.75", "entrance_0.45"]
    for r, shot in zip(taken, shots):
        assert abs(r["upstream"] - shot.upstream) <= speed * dt / 2 + 1e-9  # 영상 속 드럼은 반 프레임 거리 안
        rendered_at = r["frame"]["rendered_at"] if r["frame"] is not None else round(r["now"] - r["lag"], 6)
        seen = 1.0 + phase - speed * rendered_at                             # 그 영상이 그려진 때의 실제 위치
        assert seen == pytest.approx(r["upstream"], abs=1e-6)
        assert r["trigger"] < r["upstream"]                                  # 지금 위치는 영상보다 앞서 있음


def test_render_timing_falls_back_without_reference_time():
    shots = [_shot("cam1", 0.75)]
    inspection, taken = _render_inspection(None, shots)
    for k in range(120):
        inspection.cameras.now = k / 60
        inspection.observe(1, 1.0 - 0.32 * k / 60, (0.0, 15.85), k / 60)
    assert len(taken) == 1 and taken[0]["lag"] is None and inspection.render_time_missing == 1
    assert taken[0]["upstream"] <= 0.75
