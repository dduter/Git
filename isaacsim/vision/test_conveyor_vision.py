"""CPU tests for the pluggable Conveyor Vision Pipeline (`fake` | `ros2`)."""

from __future__ import annotations

from pathlib import Path
import sys


ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
SCENE_DIR = ISAACSIM_ROOT / "scene"
for _p in (ISAACSIM_ROOT, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from vision.conveyor_vision import ConveyorVisionPipeline
from facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter


def test_fake_backend_drives_conveyor_router_and_matches_drum_inspection_schema():
    router = FacilityConveyorRouter(decon_enabled=False, signal_driven=True, scanner_auto_verdict=False)
    pipe = ConveyorVisionPipeline(backend="fake")
    assert not pipe.requires_camera_frame

    specs = [
        DrumSpecInput("VISION_ILW_01", legal_grade="B", dose_msvh=0.85, surface_bq_cm2=0.2, damaged=False),
        DrumSpecInput("VISION_LLW_02", legal_grade="A", dose_msvh=0.18, surface_bq_cm2=0.1, damaged=False),
        DrumSpecInput("VISION_DMG_03", legal_grade="B", dose_msvh=3.20, surface_bq_cm2=0.5, damaged=True),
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
    assert [v.kind_class for v in verdicts] == ["drum_intermediate", "drum_low", "drum_intermediate"]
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
    assert msg["label_grade"] == "B"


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
