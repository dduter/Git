"""판정기 설정 (drum_vision.inspector, numpy 만): Spec 주고받기, 자르기 · 깊이 점 맵, 기준과 설정 맞추기, 반입 목록 -> 판독 DB."""
import sys
from pathlib import Path

import numpy as np
import pytest

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE))

from drum_vision.inspector import SHAPE_LEGACY, Spec, check_calibration, crop, crop_points  # noqa: E402

SPEC = dict(views=[dict(name="cam1_075", camera="cam1", box=[10, 20, 40, 60], upstream=0.75),
                   dict(name="entrance_045", camera="entrance", box=[0, 0, 32, 32], upstream=0.45)],
            models=["anomalydino"], model_options={"anomalydino": {"k": 1}}, vote="any",
            shape=dict(enabled=True, options=dict(SHAPE_LEGACY, model="anomalydino")),
            intrinsics=dict(cam1=[100.0, 100.0, 25.0, 40.0], entrance=[80.0, 80.0, 16.0, 16.0]),
            sensor_noise=dict(enabled=False))


def _calibration(spec):
    views = {v.name: dict(box=list(v.box)) for v in spec.views}
    names = [v.name for v in spec.views]
    return dict(views=views, sensor_noise=dict(enabled=False),
                shape={"anomalydino": dict(views=names, options=dict(spec.shape_options))},
                models={"anomalydino": dict(views=names)})


def test_spec_round_trips_through_json_dict():
    spec = Spec.from_dict(SPEC)
    again = Spec.from_dict(spec.to_dict())
    assert again == spec
    assert spec.view("cam1_075").box == (10, 20, 40, 60) and spec.shape_name == "shape_anomalydino"
    with pytest.raises(KeyError):
        spec.view("nope")


def test_spec_rejects_empty_views_and_bad_boxes():
    with pytest.raises(ValueError):
        Spec.from_dict(dict(SPEC, views=[]))
    with pytest.raises(ValueError):
        Spec.from_dict(dict(SPEC, views=[dict(name="a", camera="cam1", box=[5, 5, 5, 9])]))
    with pytest.raises(ValueError):
        Spec.from_dict(dict(SPEC, intrinsics=dict(cam1=[1.0, 2.0])))


def test_crop_and_points_use_the_full_image_pixel_grid():
    spec = Spec.from_dict(SPEC)
    view = spec.view("cam1_075")
    image = np.arange(100 * 80).reshape(80, 100)
    part = crop(view, image)
    assert part.shape == (40, 30) and part[0, 0] == image[20, 10]
    depth = np.full((40, 30), 2.0, np.float32)
    depth[0, 0] = np.nan
    xyz = crop_points(spec.intrinsics["cam1"], view, depth)
    assert xyz.shape == (40, 30, 3) and np.all(xyz[0, 0] == 0.0)
    # 상자 안 (14, 15) = 전체 영상의 (u, v) = (25.5, 55.5): 주점 (25, 40) 에서 오른쪽 0.5 px, 아래 15.5 px
    assert xyz[35, 15, 0] == pytest.approx(0.5 / 100.0 * 2.0) and xyz[35, 15, 1] == pytest.approx(15.5 / 100.0 * 2.0)
    assert xyz[35, 15, 2] == pytest.approx(2.0)


def test_check_calibration_names_what_changed():
    spec = Spec.from_dict(SPEC)
    calibration = _calibration(spec)
    check_calibration(spec, calibration)
    moved = dict(calibration, views=dict(calibration["views"], cam1_075=dict(box=[0, 0, 30, 40])))
    with pytest.raises(RuntimeError, match="cam1_075"):
        check_calibration(spec, moved)
    with pytest.raises(RuntimeError, match="센서 잡음"):
        check_calibration(spec, dict(calibration, sensor_noise=dict(enabled=True)))
    with pytest.raises(RuntimeError, match="형상 채널"):
        check_calibration(spec, dict(calibration, shape={}))
    legacy = {k: v for k, v in spec.shape_options.items() if k not in SHAPE_LEGACY}     # 예전 기준: 나중 항목이 없음
    check_calibration(spec, dict(calibration, shape={"anomalydino": dict(views=list(calibration["views"]), options=legacy)}))
    changed = dict(spec.shape_options, normal_step_px=5)
    with pytest.raises(RuntimeError, match="shape_model"):
        check_calibration(spec, dict(calibration, shape={"anomalydino": dict(views=list(calibration["views"]), options=changed)}))
    with pytest.raises(RuntimeError, match="subspacead"):
        check_calibration(Spec.from_dict(dict(SPEC, models=["anomalydino", "subspacead"])), calibration)


def test_manifest_rows_become_the_reader_database():
    pytest.importorskip("cv2")
    from drum_vision.label_reader import SERIAL_DIGITS, db_from_rows

    db = db_from_rows([("2026001001", "MLW"), (" 42 ", "LLW ")])
    assert db["2026001001"] == "MLW" and db["42".zfill(SERIAL_DIGITS)] == "LLW"


@pytest.mark.parametrize('scale', [0.9, float('nan'), float('inf')])
def test_appearance_margin_rejects_invalid_values(scale):
    with pytest.raises(ValueError):
        Spec.from_dict(dict(SPEC, appearance_threshold_scale=scale))


def test_appearance_margin_changes_rgb_flags_without_changing_shape(tmp_path, monkeypatch):
    import json
    import threading
    from types import SimpleNamespace
    from drum_vision.inspector import Inspector

    spec = Spec.from_dict(dict(SPEC, appearance_threshold_scale=2.5))
    assert Spec.from_dict(spec.to_dict()) == spec
    calibration = _calibration(spec)
    calibration['models']['anomalydino']['views'] = {v.name: {'threshold': 10.} for v in spec.views}
    calibration['shape']['anomalydino']['views'] = {v.name: {'threshold': 5., 'depth_range': [0., 1.]} for v in spec.views}
    (tmp_path/'calibration.json').write_text(json.dumps(calibration))

    class Bank:
        def __init__(self, *args, **kwargs): self.depth_ranges = {}
        def load(self, *args): pass
        def score(self, *args): return SimpleNamespace(score=20., map=None)
        def score_shape(self, *args): return SimpleNamespace(score=6., map=None)
    monkeypatch.setitem(sys.modules, 'drum_vision.anomaly.bank', SimpleNamespace(ModelBank=Bank, load_masks=lambda p: {}))
    inspector = Inspector(spec, tmp_path, warm_up=False)
    reply, _ = inspector.damage('cam1_075', np.zeros((40,30,3), np.uint8), np.ones((40,30)), draw=False)
    assert reply['thresholds']['anomalydino'] == 25.
    assert not reply['flags']['anomalydino']
    assert reply['shape']['threshold'] == 5. and reply['shape']['flag']
    no_depth, _ = inspector.damage('cam1_075', np.zeros((40,30,3), np.uint8), None, draw=False)
    assert no_depth['thresholds']['anomalydino'] == 10. and no_depth['flags']['anomalydino']
    # 형상 채널 없이 RGB만으로 파손을 검사하는 모드는 예전 기준을 유지합니다.
    no_shape = Spec.from_dict(dict(spec.to_dict(), shape={'enabled': False}))
    assert Inspector(no_shape, tmp_path, warm_up=False).thresholds[('anomalydino','cam1_075')] == 10.


def test_to_view_size_shrinks_only_larger_renders():
    from drum_vision.inspector import to_view_size

    intrinsics = (100.0, 100.0, 4.0, 2.5)                       # 판정 해상도 8 x 5
    big = np.full((10, 16, 3), 7, np.uint8)
    assert to_view_size(intrinsics, big).shape == (5, 8, 3)
    depth = np.arange(160, dtype=np.float32).reshape(10, 16)
    small = to_view_size(intrinsics, depth, depth=True)
    assert small.shape == (5, 8) and set(small.ravel()) <= set(depth.ravel())    # 깊이는 섞지 않음 (경계에 떠 있는 점 없음)
    same = np.zeros((5, 8, 3), np.uint8)
    assert to_view_size(intrinsics, same) is same
    assert to_view_size({}, big) is big and to_view_size(intrinsics, None) is None
