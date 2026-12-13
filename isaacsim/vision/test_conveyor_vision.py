"""CPU tests for the pluggable Conveyor Vision Pipeline (`fake` | `yolo` | `ros2`)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import sys
import types

import numpy as np
import pytest

ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
SCENE_DIR = ISAACSIM_ROOT / "scene"
for _p in (ISAACSIM_ROOT, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from vision.conveyor_vision import (
    DEFAULT_YOLO_MODEL_PATH,
    ConveyorVisionPipeline,
    map_yolo_class_to_grade_and_defect,
)
from facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter


def test_class_mapping_teammate_and_defect_labels():
    assert map_yolo_class_to_grade_and_defect("drum_intermediate") == ("A", "drum_normal", False)
    assert map_yolo_class_to_grade_and_defect("drum_low") == ("B", "drum_normal", False)
    assert map_yolo_class_to_grade_and_defect("drum_dented_corroded") == (None, "drum_dented_corroded", True)
    assert map_yolo_class_to_grade_and_defect("drum_leaking") == (None, "drum_leaking", True)
    assert map_yolo_class_to_grade_and_defect("unknown_obj") == (None, None, False)


def test_fake_backend_drives_conveyor_router_and_matches_drum_inspection_schema():
    router = FacilityConveyorRouter(decon_enabled=False, signal_driven=True, scanner_auto_verdict=False)
    pipe = ConveyorVisionPipeline(backend="fake")
    assert not pipe.requires_camera_frame

    specs = [
        DrumSpecInput("VISION_ILW_01", legal_grade="A", dose_msvh=0.85, surface_bq_cm2=0.2, damaged=False),
        DrumSpecInput("VISION_LLW_02", legal_grade="B", dose_msvh=0.18, surface_bq_cm2=0.1, damaged=False),
        DrumSpecInput("VISION_DMG_03", legal_grade="A", dose_msvh=3.20, surface_bq_cm2=0.5, damaged=True),
    ]
    for sp in specs:
        router.inject_drum(sp)

    verdicts = []
    for _ in range(500):
        router.step(0.1)
        sid = router.scanner_active_drum_id
        if sid:
            ad = router.active_drums[sid]
            v = pipe.inspect_drum(ad.spec)
            assert v is not None
            res = router.submit_scanner_signal(**v.to_scanner_signal_dict())
            assert res["ok"] is True
            assert res["source"] == "VISION_FAKE_SIGNAL"
            verdicts.append(v)

    assert len(verdicts) == 3
    assert [v.yolo_class for v in verdicts] == ["drum_intermediate", "drum_low", "drum_intermediate"]
    assert [v.defect_class for v in verdicts] == ["drum_normal", "drum_normal", "drum_dented_corroded"]
    assert router.route_counts["CLEAN_DIRECT"] == 2
    assert router.route_counts["HIGH_DOSE_BYPASS"] == 1

    # Verify DrumInspection.msg field parity
    msg = verdicts[2].to_drum_inspection_dict(pose_xy=(2.20, 15.85), mass_kg=260.0)
    for k in (
        "drum_id",
        "defect_class",
        "defect_confidence",
        "label_grade",
        "apriltag_id",
        "measured_weight_kg",
        "measured_dose_msvh",
        "dose_grade",
        "pose_world",
        "yaw_rad",
    ):
        assert k in msg
    assert msg["dose_grade"] == "OUT_OF_RANGE"
    assert msg["label_grade"] == "A"


def test_yolo_backend_with_mock_model_and_fallback():
    @dataclass
    class _FakeBoxes:
        conf: np.ndarray
        cls: np.ndarray
        xyxy: np.ndarray

        def __len__(self) -> int:
            return len(self.conf)

    class _FakeYOLO:
        names = {0: "drum_intermediate", 1: "drum_low"}

        def __init__(self, dets):
            self._dets = dets

        def predict(self, img, imgsz=640, conf=0.25, verbose=False):
            assert img.shape == (480, 640, 3)
            return [types.SimpleNamespace(boxes=self._dets, names=self.names)]

    img = np.zeros((480, 640, 3), dtype=np.uint8)
    # 1) Model predicts class 1 (`drum_low` -> Grade B), overriding spec's default "A"
    boxes_low = _FakeBoxes(
        conf=np.array([0.89]),
        cls=np.array([1]),
        xyxy=np.array([[100.0, 80.0, 320.0, 410.0]]),
    )
    pipe = ConveyorVisionPipeline(backend="yolo", model_loader=lambda _p: _FakeYOLO(boxes_low))
    assert pipe.requires_camera_frame
    sp = DrumSpecInput("YOLO_TEST_01", legal_grade="A", dose_msvh=0.25, surface_bq_cm2=0.1, damaged=False)
    v = pipe.inspect_drum(sp, rgb_image=img)
    assert v is not None
    assert v.source == "VISION_YOLO_BEST_PT"
    assert v.yolo_class == "drum_low"
    assert v.legal_grade == "B"
    assert v.yolo_confidence == pytest.approx(0.89, abs=1e-4)
    assert v.bbox_xyxy == (100.0, 80.0, 320.0, 410.0)

    # 2) Empty detection falls back cleanly without deadlocking conveyor
    empty_boxes = _FakeBoxes(conf=np.array([]), cls=np.array([]), xyxy=np.zeros((0, 4)))
    pipe_empty = ConveyorVisionPipeline(backend="yolo", model_loader=lambda _p: _FakeYOLO(empty_boxes))
    v2 = pipe_empty.inspect_drum(sp, rgb_image=img)
    assert v2.yolo_class == "no_detection_fallback"
    assert v2.legal_grade == "A"


def test_ros2_backend_passive_and_external_payload_normalization():
    pipe = ConveyorVisionPipeline(backend="ros2")
    sp = DrumSpecInput("EXT_01", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=0.1)
    assert pipe.inspect_drum(sp) is None

    norm = ConveyorVisionPipeline.parse_external_verdict(
        {
            "drum_id": "EXT_01",
            "label_grade": "b",
            "defect_class": "drum_dented_corroded",
            "measured_dose_msvh": 2.4,
            "surface_bq_cm2": 0.9,
        }
    )
    assert norm == {
        "drum_id": "EXT_01",
        "legal_grade": "B",
        "dose_msvh": 2.4,
        "surface_bq_cm2": 0.9,
        "damaged": True,
        "source": "VISION_ROS2_EXTERNAL",
    }
    assert DEFAULT_YOLO_MODEL_PATH.name == "best.pt"
    assert "opencv" in ConveyorVisionPipeline(backend="opencv").backend


def test_opencv_label_reader_backend_detects_blank_and_synthetic_label():
    import cv2
    import numpy as np
    from pathlib import Path
    from vision.conveyor_vision import ConveyorVisionPipeline, VISION_DIR

    pipe = ConveyorVisionPipeline(backend="opencv")
    assert pipe.requires_camera_frame is True

    spec = DrumSpecInput(drum_id="DRUM_OCV_01", legal_grade="A", dose_msvh=0.8, surface_bq_cm2=0.2)
    blank_rgb = np.zeros((480, 640, 3), dtype=np.uint8)
    v_blank = pipe.inspect_drum(spec, rgb_image=blank_rgb)
    assert v_blank is not None
    assert v_blank.source == "VISION_OPENCV_LABEL_READER"
    assert v_blank.label_status == "RETAKE"

    # Place a real intermediate label texture onto a dark background -> must classify kind="intermediate" ("A")
    lbl_bgr = cv2.imread(str(VISION_DIR / "textures" / "label_base_intermediate.png"))
    assert lbl_bgr is not None
    canvas = np.full((600, 800, 3), 40, dtype=np.uint8)
    lbl_resized = cv2.resize(lbl_bgr, (360, 240))
    canvas[180:420, 220:580] = lbl_resized
    canvas_rgb = canvas[:, :, ::-1].copy()

    v_lbl = pipe.inspect_drum(spec, rgb_image=canvas_rgb, label_db={"2026000115": "intermediate"})
    assert v_lbl is not None
    assert v_lbl.label_kind == "intermediate"
    assert v_lbl.legal_grade == "A"
    assert v_lbl.yolo_class == "drum_intermediate"
