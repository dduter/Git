"""게이트 검사 카메라 노드의 판정 일 (rclpy · torch 없이, 가짜 판정기): sensor_msgs/Image 필드 -> numpy, 영상과 찍은 일을
image_stamp 로 맞추기, 반입 목록 기다리기, 시간 초과 · 판정기 실패의 오류 답, inspection_reply JSON."""
from pathlib import Path
import base64
import json
import queue
import sys

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
for path in (PKG_ROOT, PKG_ROOT.parent / "drum_vision"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from drum_vision.inspector import Spec  # noqa: E402
from nuclear_intake.logic.gate_inspection import (GateInspection, StampedImages, image_array,  # noqa: E402
                                                  reply_record, stamp_key)

SPEC = dict(views=[dict(name="cam1_075", camera="cam1", box=[2, 1, 6, 4], upstream=0.75)], models=["anomalydino"],
            model_options={}, vote="any", shape=dict(enabled=False, options={}), intrinsics={}, sensor_noise={})


class FakeInspector:
    def __init__(self, spec):
        self.spec = Spec.from_dict(spec)

    def info(self):
        return dict(ok=True, models=list(self.spec.models), shape_channel=False, label_reader=True)

    def damage(self, view, rgb, depth, *, draw=True):
        return dict(ok=True, view=view, rgb_shape=list(rgb.shape), depth_shape=None if depth is None else list(depth.shape)), None

    def label(self, bgr, db, *, shot=None, draw=True):
        return dict(ok=True, found=True, shot=shot, first_pixel=bgr[0, 0].tolist(), db=db), None


def _gate(factory=None, weights=Path("."), timeout=5.0):
    results = queue.Queue()
    calls = []

    def make(spec, weights_dir, textures):
        calls.append(spec)
        return (factory or FakeInspector)(spec)

    gate = GateInspection(weights_dir=weights, label_textures=None, log=lambda _: None, match_timeout_s=timeout,
                          on_result=lambda record, reply, jpeg: results.put((record, reply, jpeg)), inspector_factory=make)
    return gate, results, calls


def _ready(gate):
    gate.load(SPEC)
    if gate._loader is not None:
        gate._loader.join(5.0)
    return gate


def _rgb(h=6, w=8):
    image = np.zeros((h, w, 3), np.uint8)
    image[..., 0] = 200                                           # R
    return image


def test_image_array_reads_every_encoding_and_row_padding():
    rgb = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    padded = np.zeros((2, 12), np.uint8)
    padded[:, :9] = rgb.reshape(2, 9)                             # step 12 (3 바이트 여백)
    assert np.array_equal(image_array(2, 3, "rgb8", 12, padded.tobytes()), rgb)
    assert np.array_equal(image_array(2, 3, "bgr8", 9, rgb.tobytes()), rgb[..., ::-1])
    depth = np.array([[1.5, 2.0], [np.nan, 0.25]], np.float32)
    out = image_array(2, 2, "32FC1", 8, depth.tobytes())
    assert out.dtype == np.float32 and np.array_equal(out, depth, equal_nan=True)
    big = image_array(2, 2, "32FC1", 8, depth.astype(">f4").tobytes(), is_bigendian=True)
    assert np.array_equal(big, depth, equal_nan=True)
    mm = np.array([[1500, 0]], np.uint16)
    assert image_array(1, 2, "16UC1", 4, mm.tobytes()).tolist() == [[1.5, 0.0]]
    assert image_array(2, 3, "rgb8", 9, list(rgb.tobytes())).shape == (2, 3, 3)      # data 가 list 로 와도
    with pytest.raises(ValueError):
        image_array(2, 3, "rgb8", 9, rgb.tobytes()[:-1])
    with pytest.raises(ValueError):
        image_array(2, 3, "yuv422", 6, b"\0" * 12)


def test_stamp_key_and_stamped_images_keep_the_newest():
    class Stamp:
        sec, nanosec = 3, 500
    assert stamp_key(Stamp()) == (3, 500) and stamp_key([3, 500]) == (3, 500)
    images = StampedImages(keep=2)
    for t in range(3):
        images.put("rgb", (t, 0), np.full((1, 1), t))
    assert len(images) == 2 and images.get((0, 0)) == {} and images.get((2, 0))["rgb"][0, 0] == 2


def test_damage_waits_for_rgb_and_depth_in_any_order():
    gate, results, calls = _gate()
    _ready(gate)
    assert gate.ready and len(calls) == 1
    record = dict(drum=4, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[12, 5])
    gate.add_capture(7, record)                                   # 찍은 일이 영상보다 먼저
    assert gate.poll() == 0 and gate.pending == 1
    gate.add_image("rgb", (12, 5), _rgb())
    assert gate.poll() == 0                                       # 외형은 depth 도 기다림
    gate.add_image("depth", (12, 5), np.ones((6, 8), np.float32))
    assert gate.poll() == 1 and gate.pending == 0
    got, reply, jpeg = results.get(timeout=5.0)
    assert got["session"] == 7 and got["drum"] == 4 and jpeg is None
    assert reply["view"] == "cam1_075" and reply["rgb_shape"] == [3, 4, 3] and reply["depth_shape"] == [3, 4]
    gate.close()


def test_damage_shrinks_a_larger_render_to_the_view_size():
    """INTAKE_CAMERA_RENDER: 판정 해상도 (2 cx x 2 cy = 8 x 6) 보다 큰 영상은 줄인 뒤 같은 상자로 자름 (라벨은 그대로)."""
    class Seen(FakeInspector):
        def damage(self, view, rgb, depth, *, draw=True):
            return dict(ok=True, rgb_shape=list(rgb.shape), first_column=int(rgb[0, 0, 0])), None

    gate, results, _ = _gate(factory=Seen)
    gate.load(dict(SPEC, intrinsics=dict(cam1=[10.0, 10.0, 4.0, 3.0])))
    if gate._loader is not None:
        gate._loader.join(5.0)
    big = np.zeros((12, 16, 3), np.uint8)
    big[..., 0] = np.arange(16, dtype=np.uint8) * 10              # 열 번호 x 10
    gate.add_capture(1, dict(drum=1, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[3, 0]))
    gate.add_image("rgb", (3, 0), big)
    gate.add_image("depth", (3, 0), np.ones((12, 16), np.float32))
    assert gate.poll() == 1
    _, reply, _ = results.get(timeout=5.0)
    # 상자 x0 = 2: 줄이지 않았으면 원본 열 2 (20), 줄였으면 원본 열 4 · 5 의 평균 (45)
    assert reply["rgb_shape"] == [3, 4, 3] and reply["first_column"] == 45
    gate.close()


def test_label_waits_for_its_manifest_window():
    pytest.importorskip("cv2")                                    # 판독 DB (drum_vision.label_reader) 가 OpenCV 를 씀
    gate, results, _ = _gate()
    _ready(gate)
    gate.add_image("rgb", (1, 0), _rgb())
    gate.add_capture(1, dict(drum=2, shot="label_075", kind="label", camera="cam1", image_stamp=[1, 0], manifest_window=1))
    gate.set_manifest(0, [("2026001001", "MLW")])
    assert gate.poll() == 0                                       # 다른 창의 목록
    gate.set_manifest(1, [("2026001011", "LLW")])
    assert gate.poll() == 1
    _, reply, _ = results.get(timeout=5.0)
    assert reply["db"] == {"2026001011": "LLW"} and reply["shot"] == "label_075"
    assert reply["first_pixel"] == [0, 0, 200]                    # 판독기에는 BGR 로
    gate.close()


def test_unmatched_capture_expires_with_an_error_reply():
    gate, results, _ = _gate(timeout=0.5)
    _ready(gate)
    gate.add_capture(1, dict(drum=3, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[9, 0]))
    gate.add_image("rgb", (9, 0), _rgb())
    assert gate.poll() == 0
    assert gate.poll(now=gate._pending[0][0] + 1.0) == 0
    record, reply, _ = results.get(timeout=1.0)
    assert record["drum"] == 3 and not reply["ok"] and "depth" in reply["error"]
    assert gate.counts["expired"] == 1 and gate.pending == 0
    gate.close()


def test_failed_inspector_answers_every_capture_with_an_error():
    def broken(spec):
        raise RuntimeError("기준 없음")
    gate, results, _ = _gate(factory=broken)
    _ready(gate)
    assert gate.state == "failed" and "기준 없음" in gate.error and not gate.info()["ok"]
    gate.add_capture(1, dict(drum=1, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[1, 0]))
    gate.poll()
    _, reply, _ = results.get(timeout=1.0)
    assert not reply["ok"] and "기준 없음" in reply["error"]
    gate.close()

    gate, _, calls = _gate(weights=None)
    gate.load(SPEC)
    assert gate.state == "failed" and "weights_dir" in gate.error and not calls
    gate.close()


def test_same_spec_keeps_the_loaded_inspector_and_clear_drops_old_work():
    gate, _, calls = _gate()
    _ready(gate)
    _ready(gate)
    assert len(calls) == 1
    gate.load(dict(SPEC, models=["anomalydino", "subspacead"]))
    gate._loader.join(5.0)
    assert len(calls) == 2 and gate.ready
    gate.add_capture(1, dict(drum=1, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[1, 0]))
    gate.add_image("rgb", (1, 0), _rgb())
    gate.clear()
    assert gate.pending == 0 and len(gate.images) == 0
    gate.close()


def test_reply_record_carries_the_overlay_as_base64_jpeg():
    record = dict(session=2, drum=3, shot="cam1_075", kind="damage", camera="cam1", image_stamp=[4, 9])
    out = reply_record(record, dict(ok=True, scores={"anomalydino": 0.4}), b"\xff\xd8jpeg", camera="cam1")
    assert out["session"] == 2 and out["drum"] == 3 and out["kind"] == "damage" and out["stamp"] == [4, 9]
    assert base64.b64decode(out["jpeg"]) == b"\xff\xd8jpeg" and out["reply"]["scores"] == {"anomalydino": 0.4}
    assert "map" not in out and "rgb" not in out                  # 파일 경로 없음
    json.dumps(out)
    label = reply_record(dict(record, kind="label", shot="label_075"), dict(ok=True), None, camera="cam1")
    assert "jpeg" not in label and label["shot"] == "label_075"
    assert reply_record(dict(record, kind="pickup"), dict(ok=True), None, camera="cam1") is None
