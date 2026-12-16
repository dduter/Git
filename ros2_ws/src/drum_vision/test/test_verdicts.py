import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drum_vision import verdicts as vd  # noqa: E402


def test_vote_rules():
    assert vd.vote("any", [False, True]) and not vd.vote("any", [])
    assert not vd.vote("all", [True, False]) and vd.vote("all", [True, True])
    assert vd.vote("majority", [True, True, False]) and not vd.vote("majority", [True, False])


def test_combine_views_any_view_is_damage():
    assert vd.combine_views("any", {}) == (None, [])
    damaged, hits = vd.combine_views("majority", {"a": {"m1": True, "m2": True}, "b": {"m1": True, "m2": False}})
    assert damaged and hits == ["a"]


def test_judge_views_shape_splits_damage_from_stain():
    flags = {"a": {"anomalydino": True}, "b": {"anomalydino": False}}
    stain = vd.judge_views("any", True, flags, {"a": False, "b": False})
    assert stain == dict(damaged=False, contaminated=True, hits=[], stain_hits=["a"])
    dent = vd.judge_views("any", True, flags, {"a": True, "b": False})
    assert dent["damaged"] is True and dent["contaminated"] is False and dent["hits"] == ["a"]
    assert vd.judge_views("any", False, flags, None) == dict(damaged=True, contaminated=None, hits=["a"], stain_hits=[])
    assert vd.judge_views("any", True, flags, {})["damaged"] is None


def _verdict(camera, views, flags, shape=None, label=None, ok=True, missing=()):
    return dict(camera=camera, server_ok=ok, views=list(views), appearance_flags=list(flags),
                shape_flags=list(shape or [False] * len(views)), shape_used=shape is not None, missing=list(missing),
                label_status=label, label_kind="MLW" if label else "", label_serial="")


def test_combine_cameras_missing_view_is_never_normal():
    judged = vd.combine_cameras([_verdict("cam1", ["a"], [False])], ["a", "b"], False)
    assert judged["damaged"] is None and judged["missing"] == ["b"] and judged["source"] == "cameras"


def test_combine_cameras_shape_and_label():
    judged = vd.combine_cameras([_verdict("cam1", ["a"], [True], shape=[False], label="RETAKE"),
                                 _verdict("entrance", ["b"], [False], shape=[False], label="PASS")], ["a", "b"], True)
    assert judged["damaged"] is False and judged["contaminated"] is True and judged["label"]["status"] == "PASS"


def test_best_label_forms():
    readings = [dict(ok=True, found=True, status="RETAKE"), dict(ok=True, found=True, status="MISMATCH"),
                dict(ok=False, found=True, status="PASS"), None]
    assert vd.best_label(readings)["status"] == "MISMATCH"
    assert vd.best_label([dict(ok=True, found=False, status="PASS")]) is None
    assert vd.best_status([dict(status="RECHECK"), dict(status="PASS"), dict(status=None)])["status"] == "PASS"


def test_threshold_from_normal_scores():
    assert vd.threshold([1.0, 1.0, 1.0], 3.0, 1.1) == pytest.approx(1.1)
    assert vd.threshold([1.0, 2.0, 3.0], 1.0, 0.0) == pytest.approx(2.0 + (2.0 / 3.0) ** 0.5)
    with pytest.raises(ValueError):
        vd.threshold([1.0, 2.0], 3.0, 1.1)
