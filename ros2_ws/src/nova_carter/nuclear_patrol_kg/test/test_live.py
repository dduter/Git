import json

import pytest

from nuclear_patrol_kg.engine import connect
from nuclear_patrol_kg.live import LiveJudge

IDLE = {"mode": "IDLE", "run": False, "active_mission_id": "P1"}


def event(read):
    snapshot = {"version": 1, "source": "yaml", "views": {
        "A2_FRONT": {"zone": "A", "side": "FRONT", "pallet": "A2", "drums": {"001": 1, "002": 1}}}}
    return json.dumps({"viewpoint": "A2_FRONT", "manifest_snapshot": snapshot,
                       "results": [{"status": "PASS", "serial": s} for s in read],
                       "missing": sorted({"001", "002"} - set(read))}) + "\n"


@pytest.fixture
def finished(tmp_path):
    """002 를 못 읽은 채 SUCCEEDED 로 끝난 순찰."""
    path = tmp_path / "inspections.jsonl"
    path.write_text(event(["001", "002"]))  # 노드가 뜨기 전 기록: 무시돼야 함
    now = [0.0]
    judge = LiveJudge(path, connect(":memory:"), "t", clock=lambda: now[0])
    judge.on_navigator("P1", "RUNNING")
    assert judge.poll() == []
    with path.open("a") as f:
        f.write(event(["001"]))
    assert {r["serial"]: r["status"] for r in judge.poll()} == {"001": "NORMAL", "002": "RECHECK_NEEDED"}
    judge.on_navigator("P1", "SUCCEEDED")
    return judge, path, now


def test_requests_once_after_manager_is_idle(finished):
    judge, _, _ = finished
    assert judge.on_manager({**IDLE, "mode": "RUN", "run": True}) is None
    assert judge.on_manager(IDLE) == ["A2_FRONT"]
    assert judge.on_manager(IDLE) is None


def test_recheck_mission_clears_queue_and_never_requests_again(finished):
    judge, path, _ = finished
    assert judge.on_manager(IDLE) == ["A2_FRONT"]
    run = judge.run
    judge.on_navigator("P2", "RUNNING")
    assert judge.run == run
    with path.open("a") as f:
        f.write(event(["001", "002"]))
    judge.on_navigator("P2", "SUCCEEDED")
    assert judge.pending() == {}
    assert judge.on_manager({**IDLE, "active_mission_id": "P2"}) is None


def test_still_unread_after_recheck_does_not_loop(finished):
    judge, path, _ = finished
    assert judge.on_manager(IDLE)
    judge.on_navigator("P2", "RUNNING")
    with path.open("a") as f:
        f.write(event(["001"]))
    judge.on_navigator("P2", "SUCCEEDED")
    assert judge.pending() == {"A2_FRONT": ["002"]}
    assert judge.on_manager({**IDLE, "active_mission_id": "P2"}) is None


@pytest.mark.parametrize("change", [
    {"estop_latched": True}, {"facility_estop_active": True}, {"mode": "STOP"}, {"mode": "ESTOP"},
    {"mode": "RETURN_HOME"}, {"pending_mission": {"kind": "RUN"}}, {"active_mission_id": "P9"},
])
def test_operator_or_safety_intervention_cancels_the_request(finished, change):
    judge, _, _ = finished
    assert judge.on_manager({**IDLE, **change}) is None
    assert judge.on_manager(IDLE) is None


def test_stale_request_is_dropped(finished):
    judge, _, now = finished
    now[0] = 31.0
    assert judge.on_manager(IDLE) is None


@pytest.mark.parametrize("state", ["FAILED", "CANCELED"])
def test_unsuccessful_mission_never_requests(tmp_path, state):
    path = tmp_path / "inspections.jsonl"
    judge = LiveJudge(path, connect(":memory:"), "t")
    judge.on_navigator("P1", "RUNNING")
    path.write_text(event(["001"]))
    judge.on_navigator("P1", state)
    assert judge.pending() == {"A2_FRONT": ["002"]}
    assert judge.on_manager(IDLE) is None


def inspection(status, photos=("p.png",), **extra):
    return {"viewpoint": "A2_FRONT", "status": status, "photos": list(photos), **extra}


@pytest.mark.parametrize("history, expected", [
    ([inspection("ALARM", missing=["002"]), inspection("OK")], "RESOLVED"),
    ([inspection("ALARM", missing=["002"]), inspection("ALARM", missing=["002"])], "OPEN"),
    ([inspection("ALARM", missing=["002"]), inspection("OK", photos=())], "OPEN"),
    ([inspection("ALARM", missing=[], problems=["GRADE_MISMATCH"]), inspection("OK")], "OPEN"),
    ([inspection("ALARM", missing=["002"], problems=["CODE_CONFLICT 002"]), inspection("OK")], "OPEN"),
    ([inspection("ALARM", problems=["MISMATCH 003"]), inspection("ALARM", missing=["002"]), inspection("OK")], "OPEN"),
    ([inspection("ALARM", missing=[], photos=(), problems=["NO_PHOTO"]), inspection("OK")], "OPEN"),
])
def test_only_unread_alarms_are_cleared_by_a_clean_reinspection(tmp_path, history, expected):
    judge = LiveJudge(tmp_path / "x.jsonl", connect(":memory:"), "t")
    for event in history:
        judge._track_alarm(event)
    assert judge.alarms["A2_FRONT"]["state"] == expected


def test_ok_without_a_previous_alarm_records_nothing(tmp_path):
    judge = LiveJudge(tmp_path / "x.jsonl", connect(":memory:"), "t")
    judge._track_alarm(inspection("OK"))
    assert judge.alarms == {}


def test_catalog_fallback_synthesizes_manifest_snapshot_for_graph(tmp_path):
    from nuclear_patrol_kg import graph

    catalog = {
        "views": {
            "A2_FRONT": {"zone": "A", "side": "FRONT", "pallet": "A2", "drums": {"001": 1, "002": 1}},
        }
    }
    path = tmp_path / "inspections.jsonl"
    db = connect(":memory:")
    judge = LiveJudge(path, db, "t", catalog=catalog)
    judge.on_navigator("P1", "RUNNING")
    raw = json.dumps(
        {
            "viewpoint": "A2_FRONT",
            "status": "OK",
            "expected": 2,
            "confirmed": 2,
            "missing": [],
            "problems": [],
            "photos": ["p.png"],
            "docking": {"ok": True},
            "results": [{"status": "PASS", "serial": "001"}, {"status": "PASS", "serial": "002"}],
        }
    ) + "\n"
    path.write_text(raw, encoding="utf-8")
    verdicts = judge.poll()
    assert {v["serial"]: v["status"] for v in verdicts} == {"001": "NORMAL", "002": "NORMAL"}
    judge.on_navigator("P1", "SUCCEEDED")
    graph.sync(db)
    assert graph.check(db, judge.run) == []
    report = graph.drum_report(db, "001")
    assert len(report) == 1 and report[0]["state"] == "CONFIRMED"
    assert report[0]["evidence"][0]["manifest_source"] == "yaml_fallback"
