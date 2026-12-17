"""순찰 회차 간 비교."""
import json

from nuclear_patrol_kg.ask import build_prompt
from nuclear_patrol_kg.engine import connect, start_run
from nuclear_patrol_kg.history import compare, latest
from nuclear_patrol_kg.live import CATALOG

VIEWS = {"A1_FRONT": {"pallet": "A1", "drums": {"d1": 1, "d2": 1}},
         "A2_FRONT": {"pallet": "A2", "drums": {"d3": 1, "d4": 1}}}


def ev(view, read, problems=(), photos=("p.png",)):
    return {"viewpoint": view, "manifest_snapshot": {"views": VIEWS}, "photos": list(photos),
            "problems": list(problems), "results": [{"serial": s, "status": "PASS"} for s in read]}


def db_with(*runs):
    db = connect(":memory:")
    for run, events in runs:
        start_run(db, run, CATALOG, (), 3600)
        for i, e in enumerate(events):
            with db:
                db.execute("INSERT INTO events(run,id,payload) VALUES (?,?,?)", (run, str(i), json.dumps(e)))
    return db


BASE = ("r1", [ev("A1_FRONT", ["d1", "d2"]), ev("A2_FRONT", ["d3", "d4"])])


def test_first_patrol_has_nothing_to_compare():
    assert compare(db_with(BASE), "r1") == {"compared": False, "changes": []}


def test_same_reads_are_no_change():
    assert compare(db_with(BASE, ("r2", BASE[1])), "r2") == {"compared": True, "changes": []}


def test_swapped_drums_are_moved():
    run = ("r2", [ev("A1_FRONT", ["d3", "d2"], ["WRONG_PLACE d3"]), ev("A2_FRONT", ["d1", "d4"], ["WRONG_PLACE d1"])])
    moved = {c["serial"]: (c["kind"], c["from"], c["to"]) for c in compare(db_with(BASE, run), "r2")["changes"]}
    assert moved == {"d1": ("MOVED", "A1", "A2"), "d3": ("MOVED", "A2", "A1")}


def test_neighbour_seen_in_background_is_not_moved():
    run = ("r2", [ev("A1_FRONT", ["d1", "d2", "d3"]), ev("A2_FRONT", ["d3", "d4"])])
    assert compare(db_with(BASE, run), "r2")["changes"] == []


def test_unread_drum_is_not_seen():
    run = ("r2", [ev("A1_FRONT", ["d1"]), ev("A2_FRONT", ["d3", "d4"])])
    changes = compare(db_with(BASE, run), "r2")["changes"]
    assert [(c["kind"], c["serial"], c["from"]) for c in changes] == [("NOT_SEEN", "d2", "A1")]


def test_view_not_visited_this_time_reports_nothing():
    run = ("r2", [ev("A1_FRONT", ["d1", "d2"])])
    assert compare(db_with(BASE, run), "r2")["changes"] == []


def test_recheck_in_same_run_clears_not_seen():
    run = ("r2", [ev("A1_FRONT", ["d1"]), ev("A1_FRONT", ["d1", "d2"])])
    assert compare(db_with(BASE, run), "r2")["changes"] == []


def test_older_run_is_used_when_the_last_one_missed_the_drum():
    miss = ("r2", [ev("A1_FRONT", ["d1"])])
    back = ("r3", [ev("A1_FRONT", ["d1", "d2"])])
    assert compare(db_with(BASE, miss, back), "r3")["changes"] == []


def test_new_drum_needs_the_view_to_have_been_seen_before():
    first = ("r1", [ev("A1_FRONT", ["d1"])])
    run = ("r2", [ev("A1_FRONT", ["d1", "d2"]), ev("A2_FRONT", ["d3"])])
    changes = compare(db_with(first, run), "r2")["changes"]
    assert [(c["kind"], c["serial"]) for c in changes] == [("NEW", "d2")]


def test_latest_reads_last_comparison(tmp_path):
    log = tmp_path / "d.jsonl"
    assert latest(log) is None
    rows = [{"event": "HISTORY", "compared": True, "changes": []},
            {"event": "HISTORY", "compared": True,
             "changes": [{"kind": "MOVED", "serial": "d1", "from": "A1", "to": "A2", "viewpoint": "A2_FRONT"}]},
            {"event": "VERDICT"}]
    log.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    assert latest(log) == ["d1: 지난 순찰에는 A1, 이번에는 A2 (A2_FRONT)"]


def test_prompt_includes_history_only_when_available():
    assert "지난 순찰 대비" not in build_prompt("q", [], [])
    assert "변화 없음" in build_prompt("q", [], [], [])
