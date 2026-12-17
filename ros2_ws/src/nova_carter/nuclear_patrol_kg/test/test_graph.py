"""온톨로지 · 지식그래프 · 안전 검사."""
import json
from pathlib import Path
import re
import sqlite3

import pytest

from nuclear_patrol_kg import graph
from nuclear_patrol_kg.engine import connect, start_run
from nuclear_patrol_kg.history import compare
from nuclear_patrol_kg.live import CATALOG
from nuclear_patrol_kg.replay import replay

O = graph.ONTOLOGY
VIEWS = {"A1_FRONT": {"zone": "A", "pallet": "A1", "drums": {"d1": 1, "d2": 2}},
         "A2_FRONT": {"zone": "A", "pallet": "A2", "drums": {"d3": 1}}}


def ev(view="A1_FRONT", read=("d1", "d2"), views=VIEWS, **over):
    drums = views[view]["drums"]
    missing = sorted(set(drums) - set(read))
    event = {"viewpoint": view, "status": "OK", "expected": len(drums), "confirmed": len(drums) - len(missing),
             "missing": missing, "problems": [], "photos": [f"{view}.png"], "docking": {"ok": True},
             "manifest_snapshot": {"version": 1, "source": "yaml", "views": views},
             "results": [{"serial": s, "status": "PASS"} for s in read]}
    event.update(over)
    return event


def make(*events, run="r1", db=None):
    db = db or connect(":memory:")
    start_run(db, run, CATALOG, (), 3600)
    start = db.execute("SELECT COUNT(*) FROM events").fetchone()[0]
    for i, e in enumerate(events):
        with db:
            db.execute("INSERT INTO events(run,id,payload) VALUES (?,?,?)", (run, str(start + i), json.dumps(e)))
    graph.sync(db)
    return db


def checks(*events):
    return {c["check"] for c in graph.check(make(*events), "r1")}


# --- 온톨로지 자체
def test_every_relation_connects_declared_classes():
    for name, spec in O["relations"].items():
        assert spec["domain"] in O["classes"] and spec["range"] in O["classes"], name


def test_every_problem_the_patrol_can_emit_is_in_the_ontology():
    src = Path(__file__).resolve().parents[3] / "nuclear_fleet_nav" / "nuclear_fleet_nav"
    runner = (src / "pallet_inspect_runner.py").read_text(encoding="utf-8")
    logic = (src / "pallet_inspection.py").read_text(encoding="utf-8")
    codes = set(re.findall(r'"ok": False, "reason": "([A-Z_]+)"', runner))
    codes |= set(re.findall(r'state\["fail"\] = "([A-Z_]+)"', runner))
    codes |= set(re.findall(r'alert_type = "([A-Z_]+)"', logic))
    codes |= set(re.findall(r'f"([A-Z_]+) \{', logic)) | {"MISMATCH", "UNREGISTERED", "NO_PHOTO"}
    assert len(codes) >= 14
    assert codes - set(O["findings"]) == set()


# --- 그래프 생성
def test_builds_the_expected_relations():
    db = make(ev())
    rels = {r for (r,) in db.execute("SELECT DISTINCT rel FROM edges")}
    assert rels == {"locatedIn", "faceOf", "registeredAt", "observedAt", "partOf", "inspects", "read", "evidencedBy"}


def test_every_edge_points_to_its_source_inspection():
    db = make(ev(), ev("A2_FRONT", ["d3"]))
    assert db.execute("SELECT COUNT(*) FROM edges WHERE seq NOT IN (SELECT seq FROM events)").fetchone()[0] == 0


def test_sync_is_idempotent_and_rebuild_is_identical():
    db = make(ev(), ev("A2_FRONT", ["d3"]))
    dump = lambda: (db.execute("SELECT * FROM nodes ORDER BY id").fetchall(),
                    db.execute("SELECT * FROM edges ORDER BY seq, src, rel, dst, props").fetchall())
    before = [[tuple(r) for r in t] for t in dump()]
    assert graph.sync(db) == 0
    graph.rebuild(db)
    assert [[tuple(r) for r in t] for t in dump()] == before


def test_background_read_is_not_a_location():
    db = make(ev(read=("d1", "d2", "d3")))
    assert db.execute("SELECT COUNT(*) FROM edges WHERE rel='read' AND dst='Drum:d3'").fetchone()[0] == 1
    assert db.execute("SELECT COUNT(*) FROM edges WHERE rel='observedAt' AND src='Drum:d3'").fetchone()[0] == 0


def test_no_location_without_a_photo():
    db = make(ev(photos=[]))
    assert db.execute("SELECT COUNT(*) FROM edges WHERE rel='observedAt'").fetchone()[0] == 0


def test_dose_suspect_is_kept_separate_from_a_confirmed_finding():
    dose = {"ok": False, "ambient_dose_msvh": 0.15, "estimated_surface_dose_msvh": 0.75, "zone_limit_msvh": 0.5,
            "localized_drum": {"serial": "d2", "confidence": 0.9}}
    db = make(ev(status="ALARM", dose=dose, problems=["GRADE_MISMATCH 0.75mSv/h->RELOCATE_TO_BAY_A"]))
    assert db.execute("SELECT rel FROM edges WHERE dst='Drum:d2' AND rel IN ('concerns','suspects')").fetchall()[0][0] == "suspects"


# --- 온톨로지에 맞지 않는 입력
def test_wrong_domain_or_range_is_refused():
    w = graph.Writer(connect(":memory:"), "r1", 1)
    with pytest.raises(ValueError, match="만 허용"):
        w.edge("Drum:d1", "locatedIn", "Zone:A")


def test_unknown_class_relation_and_property_are_refused():
    db = connect(":memory:")
    db.executescript(graph.SCHEMA)
    w = graph.Writer(db, "r1", 1)
    for call in (lambda: w.node("Robot", "x"), lambda: w.edge("Drum:d1", "likes", "Drum:d2"),
                 lambda: w.node("Drum", "d1", serial="d1", color="red"), lambda: w.node("Drum", "d1", serial=5)):
        with pytest.raises(ValueError):
            call()


def test_bad_event_leaves_nothing_behind_and_is_reported():
    db = make(ev(expected="two"))
    assert db.execute("SELECT COUNT(*) FROM nodes").fetchone()[0] == 0
    assert db.execute("SELECT COUNT(*) FROM edges").fetchone()[0] == 0
    assert [c["check"] for c in graph.check(db, "r1")] == ["INGEST_REJECTED"]


def test_one_bad_event_does_not_block_the_others():
    db = make(ev(expected="two"), ev("A2_FRONT", ["d3"]))
    assert dict(db.execute("SELECT status, COUNT(*) FROM kg_ingested GROUP BY status")) == {"REJECTED": 1, "OK": 1}


def test_old_log_without_manifest_is_skipped():
    e = ev()
    del e["manifest_snapshot"]
    db = make(e)
    assert db.execute("SELECT status FROM kg_ingested").fetchone()[0] == "SKIPPED"


# --- 안전 검사
def test_clean_patrol_has_no_findings():
    assert checks(ev(), ev("A2_FRONT", ["d3"])) == set()


def test_same_drum_on_two_pallets():
    swapped = ev("A2_FRONT", ["d3", "d1"], status="ALARM", problems=["WRONG_PLACE d1"])
    assert checks(ev(), swapped) == {"DUPLICATE_SIGHTING", "DRUM_MISPLACED"}


def test_misplaced_drum_is_flagged_even_when_seen_only_once():
    swapped = ev("A2_FRONT", ["d3", "d1"], status="ALARM", problems=["WRONG_PLACE d1"])
    assert "DRUM_MISPLACED" in checks(swapped)


def test_high_finding_stays_open_after_a_later_ok():
    bad = ev(status="ALARM", problems=["UNREGISTERED 999"])
    assert checks(bad, ev()) == {"OPEN_FINDING"}


def test_medium_observation_failure_is_not_an_open_finding():
    assert "OPEN_FINDING" not in checks(ev(status="ALARM", problems=["DOCK_BLOCKED"]))


def test_photos_of_a_misplaced_drum_come_from_where_it_was_seen():
    db = make(ev(read=["d2"], status="ALARM"), ev("A2_FRONT", ["d3", "d1"], status="ALARM", problems=["WRONG_PLACE d1"]))
    assert graph.drum_report(db, "d1")[0]["photos"] == ["A2_FRONT.png"]


def test_same_drum_registered_twice():
    views = {"A1_FRONT": {"zone": "A", "pallet": "A1", "drums": {"d1": 1}},
             "A2_FRONT": {"zone": "A", "pallet": "A2", "drums": {"d1": 1}}}
    assert "DUPLICATE_REGISTRATION" in checks(ev(read=["d1"], views=views))


@pytest.mark.parametrize("over,expected", [
    ({"photos": []}, "OK_WITHOUT_PHOTO"),
    ({"missing": ["d2"], "confirmed": 1}, "OK_WITH_UNREAD"),
    ({"problems": ["WRONG_PLACE d9"]}, "OK_WITH_FINDING"),
    ({"docking": {"ok": False}}, "OK_WITH_DOCK_FAILURE"),
    ({"dose": {"ok": False, "ambient_dose_msvh": 1.0, "estimated_surface_dose_msvh": 3.0, "zone_limit_msvh": 2.0}}, "OK_WITH_DOSE_OVER"),
    ({"confirmed": 1}, "COUNT_MISMATCH"),
    ({"status": "ALARM", "problems": ["SOMETHING_NEW"]}, "UNKNOWN_FINDING"),
    ({"status": "ALARM"}, "ALARM_WITHOUT_REASON"),
])
def test_contradictions_are_caught(over, expected):
    assert expected in checks(ev(**over))


def test_unread_drum_is_unverified():
    assert checks(ev(read=["d1"], status="ALARM")) == {"UNVERIFIED_DRUM"}


def test_recheck_that_reads_the_drum_clears_unverified():
    assert checks(ev(read=["d1"], status="ALARM"), ev()) == set()


def test_uninspected_view_is_not_called_unverified():
    assert checks(ev()) == set()


def test_every_declared_check_is_implemented():
    source = Path(graph.__file__).read_text(encoding="utf-8")
    for name in O["checks"]:
        assert f'flag("{name}"' in source, name


# --- 드럼 이력
def test_drum_history_across_patrols():
    db = make(ev())
    make(ev(read=["d2"], status="ALARM"), run="r2", db=db)
    make(ev("A2_FRONT", ["d3", "d1"], status="ALARM", problems=["WRONG_PLACE d1"]), run="r3", db=db)
    history = graph.drum_report(db, "d1")
    assert [(h["run"], h["state"], h["observed"]) for h in history] == [
        ("r1", "CONFIRMED", ["A1"]), ("r2", "UNVERIFIED", []), ("r3", "ALERT", ["A2"])]
    assert history[2]["findings"] == ["WRONG_PLACE d1"]


def test_patrol_that_skipped_the_drums_face_says_not_inspected():
    assert [h["state"] for h in graph.drum_report(make(ev()), "d3")] == ["NOT_INSPECTED"]


def test_unknown_drum_has_no_history():
    assert graph.drum_report(make(ev()), "nope") == []


def test_replayed_inspection_evidence_distinguishes_incomplete_and_conflicting_records(tmp_path, capsys):
    duplicate_views = {**VIEWS, "A2_FRONT": {**VIEWS["A2_FRONT"], "drums": {"d1": 1, "d3": 1}}}
    records = {
        "baseline": ev(),
        "blocked": ev(read=[], status="ALARM", photos=[], docking={"ok": False}, problems=["DOCK_BLOCKED"]),
        "unread": ev(read=["d2"], status="ALARM"),
        "duplicate": ev("A2_FRONT", ["d3", "d1"], views=duplicate_views),
        "moved": ev("A2_FRONT", ["d3", "d1"], status="ALARM", problems=["WRONG_PLACE d1"]),
    }
    db = connect(tmp_path / "patrol_kg.sqlite")
    for run, event in records.items():
        path = tmp_path / f"{run}.jsonl"
        path.write_text(json.dumps(dict(event, event_id=f"inspection-{run}")) + "\n")
        list(replay(path, db, run, CATALOG))
    graph.sync(db)

    history = {h["run"]: h for h in graph.drum_report(db, "d1")}
    assert history["blocked"]["state"] == "NOT_INSPECTED"
    assert history["blocked"]["evidence"][0]["reason"] == "DOCK_FAILED"
    assert "UNVERIFIED_DRUM" not in {c["check"] for c in graph.check(db, "blocked")}
    assert history["unread"]["state"] == "UNVERIFIED"
    assert history["unread"]["evidence"][0]["reason"] == "UNREAD"
    assert compare(db, "blocked")["changes"] == []
    assert [c["kind"] for c in compare(db, "unread")["changes"]] == ["NOT_SEEN"]
    assert history["duplicate"]["state"] == "ALERT"
    assert history["duplicate"]["evidence"][0]["reason"] == "DUPLICATE_REGISTRATION"
    assert not [c for c in compare(db, "duplicate")["changes"] if c["serial"] == "d1"]

    evidence, = history["moved"]["evidence"]
    assert evidence["registration"] == [{"pallet": "A1", "viewpoint": "A1_FRONT", "tier": 1}]
    assert evidence["observed"] == "A2" and evidence["viewpoint"] == "A2_FRONT"
    assert evidence["photos"] == ["A2_FRONT.png"] and evidence["event_id"] == "inspection-moved"
    assert evidence["verdict"]["status"] == "LOCATION_MISMATCH"
    assert compare(db, "moved")["changes"] == [
        {"kind": "MOVED", "serial": "d1", "from": "A1", "to": "A2", "viewpoint": "A2_FRONT"}
    ]
    graph.main([str(tmp_path), "drum", "d1", "--json"])
    assert json.loads(capsys.readouterr().out)[-1]["evidence"] == [evidence]
