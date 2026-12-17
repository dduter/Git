import json
from pathlib import Path

import pytest

from nuclear_patrol_kg.catalog import load_catalog
from nuclear_patrol_kg.engine import connect
from nuclear_patrol_kg.replay import replay


def test_local_model(tmp_path):
    config = Path(__file__).resolve().parents[3] / "nuclear_fleet_nav/config"
    catalog = load_catalog(config / "facility_zones.yaml", config / "drum_specs.yaml")
    assert catalog["views"]["A1_FRONT"]["pallet"] == "A1"
    assert catalog["radiation_policy"] and catalog["airlock_gates"]
    serial = next(iter(catalog["views"]["A1_FRONT"]["drums"]))
    other = next(k for k, v in catalog["views"].items()
                 if k != "A1_FRONT" and v["pallet"] == "A1")
    path = tmp_path / "visibility.json"
    path.write_text(json.dumps({other: [serial]}))
    updated = load_catalog(config / "facility_zones.yaml", config / "drum_specs.yaml", path)
    assert serial in updated["views"][other]["also_visible"]
    assert serial not in updated["views"][other]["drums"]


def test_ordered_replay(tmp_path):
    views = {"A": {"pallet": "A1", "drums": {"001": 1}},
             "B": {"pallet": "A1", "drums": {}, "also_visible": ["001"]},
             "C": {"pallet": "B1", "drums": {"002": 1}}}
    for vid, view in views.items():
        view.update(zone=view["pallet"][0], side=vid)
    catalog = {"views": views}
    log = tmp_path / "inspections.jsonl"
    db = connect(tmp_path / "test.db")
    first = {"viewpoint": "A", "results": [], "missing": ["001"]}
    second = {"viewpoint": "B", "results": [{"status": "PASS", "serial": "001"}]}
    def run():
        return list(replay(log, db, "lap1", catalog, ["A", "B", "C"]))
    log.write_text(json.dumps(first) + "\n")
    assert run()[0]["next_view"] == "B"
    assert db.execute("SELECT COUNT(*) FROM recheck_queue").fetchone()[0] == 1
    with log.open("a") as stream:
        stream.write(json.dumps(second) + "\n")
    assert run()[0]["status"] == "NORMAL"
    assert not run()
    assert db.execute("SELECT COUNT(*) FROM recheck_queue").fetchone()[0] == 0
    with log.open("a") as stream:
        stream.write(json.dumps(dict(second, viewpoint="C", timestamp=10)) + "\n")
        stream.write(json.dumps(dict(type="move", event_id="m1", timestamp=11,
                                     serial="001", pallet="B1")) + "\n")
        stream.write(json.dumps(dict(second, viewpoint="C", timestamp=12)) + "\n")
        stream.write(json.dumps(dict(second, viewpoint="C", timestamp=9999)) + "\n")
    records = [r for r in run() if r["serial"] == "001"]
    assert [r["status"] for r in records] == ["LOCATION_MISMATCH", "NORMAL", "HOLD"]
    assert records[1]["evidence_ids"] == ["line/5", "m1"]
    log.write_text(json.dumps(second))
    with pytest.raises(ValueError, match=":1:"):
        run()


def test_unmatched_manifest_and_failed_input(tmp_path):
    log = tmp_path / "inspections.jsonl"
    db = connect(":memory:")
    log.write_text('{"viewpoint":"old","expected":2,"missing":["001"],"results":[]}\n{')
    it = replay(log, db, "old", {"views": {}})
    assert next(it)["status"] == "HOLD"
    with pytest.raises(ValueError, match=":2:"):
        next(it)
    assert db.execute("SELECT COUNT(*) FROM events").fetchone()[0] == 1


def test_code_conflict_is_cleared_by_retake_or_queued_for_recheck(tmp_path):
    views = {"A": {"pallet": "A1", "drums": {"001": 1, "002": 1}},
             "B": {"pallet": "A1", "drums": {"001": 1}}}
    for vid, view in views.items():
        view.update(zone="A", side=vid)
    conflict = {"status": "CODE_CONFLICT", "serial": "001"}
    events = [
        {"viewpoint": "A", "results": [conflict, {"status": "PASS", "serial": "001"},
                                       {"status": "PASS", "serial": "002"}], "missing": []},
        {"viewpoint": "A", "results": [conflict, {"status": "PASS", "serial": "002"}], "missing": ["001"]},
    ]
    log = tmp_path / "inspections.jsonl"
    log.write_text("".join(json.dumps(e) + "\n" for e in events))
    db = connect(":memory:")
    output = list(replay(log, db, "lap", {"views": views}, ["A", "B"]))
    cleared = {r["serial"]: r["status"] for r in output[:2]}
    unresolved = {r["serial"]: r for r in output[2:]}
    assert cleared == {"001": "NORMAL", "002": "NORMAL"}
    assert unresolved["001"]["status"] == "RECHECK_NEEDED" and unresolved["001"]["next_view"] == "B"
    assert unresolved["002"]["status"] == "NORMAL"
    queued = db.execute("SELECT serial, next_view FROM recheck_queue").fetchall()
    assert [tuple(r) for r in queued] == [("001", "B")]


def test_session_keeps_registered_layout_across_manager_update(tmp_path):
    """리비전이 다른 manifest_snapshot 이 연속 기록돼도 각 점검은 자신의 스냅샷 기준으로 판정합니다."""
    fallback = "2026100001"
    snap_v1 = {
        "version": 1,
        "source": "manager",
        "revision": 1,
        "views": {
            "A1_FRONT": {
                "zone": "A",
                "pallet": "A1",
                "side": "FRONT",
                "drums": {"001": 1, fallback: 1},
                "inferred_serials": [fallback],
            },
            "B1_FRONT": {
                "zone": "B",
                "pallet": "B1",
                "side": "FRONT",
                "drums": {"002": 1},
            },
        },
    }
    snap_v2 = {
        "version": 1,
        "source": "manager",
        "revision": 2,
        "views": {
            "B1_FRONT": {
                "zone": "B",
                "pallet": "B1",
                "side": "FRONT",
                "drums": {"002": 1},
            },
        },
    }
    events = [
        {
            "viewpoint": "A1_FRONT",
            "photos": ["first.png"],
            "results": [{"status": "PASS", "serial": "001"}, {"status": "PASS", "serial": "002"}],
            "missing": [fallback],
            "manifest_snapshot": snap_v1,
        },
        {
            "viewpoint": "B1_FRONT",
            "photos": [],
            "results": [],
            "missing": ["002"],
            "manifest_snapshot": snap_v2,
        },
    ]
    log = tmp_path / "inspections.jsonl"
    log.write_text("".join(json.dumps(e) + "\n" for e in events), encoding="utf-8")
    first, second = [json.loads(s)["manifest_snapshot"] for s in log.read_text().splitlines()]
    assert first["source"] == "manager" and first["revision"] < second["revision"]
    assert "A1_FRONT" in first["views"] and "A1_FRONT" not in second["views"]
    output = list(replay(log, connect(":memory:"), "lap", {"views": {}, "snapshot_only": True}))
    statuses = {r["serial"]: r["status"] for r in output if r["viewpoint"] == "A1_FRONT"}
    assert statuses == {"001": "NORMAL", "002": "LOCATION_MISMATCH", fallback: "HOLD"}


def test_manifest_snapshot_reconciles_forklift_move_scenarios(tmp_path):
    """스냅샷 기반 순찰에서도 지게차 이동 이력(정상 이동·미기록·지연·충돌)을 대조합니다."""
    snapshot = {
        "version": 1,
        "source": "manager",
        "views": {
            "A1_FRONT": {"zone": "A", "pallet": "A1", "side": "FRONT", "drums": {"2026100000": 1}},
            "A2_FRONT": {"zone": "A", "pallet": "A2", "side": "FRONT", "drums": {"2026101000": 1}},
        },
    }
    insp_a2 = {
        "viewpoint": "A2_FRONT",
        "timestamp": 100.0,
        "status": "ALARM",
        "expected": 1,
        "confirmed": 1,
        "missing": [],
        "problems": ["WRONG_PLACE 2026100000"],
        "results": [{"status": "PASS", "serial": "2026100000"}, {"status": "PASS", "serial": "2026101000"}],
        "manifest_snapshot": snapshot,
    }
    log = tmp_path / "inspections.jsonl"
    log.write_text(json.dumps(insp_a2) + "\n", encoding="utf-8")
    catalog = {"views": {}, "snapshot_only": True}

    # 1) 이동 기록 없음 -> A1 등록 드럼이 A2에서 읽혔으므로 LOCATION_MISMATCH
    res_no_move = [r for r in replay(log, connect(":memory:"), "no_move", catalog) if r["serial"] == "2026100000"]
    assert len(res_no_move) == 1
    assert res_no_move[0]["status"] == "LOCATION_MISMATCH"

    # 2) A2 이동 완료 기록이 있고 A2에서 판독됨 -> NORMAL (이동 결과 확인)
    moves_ok = tmp_path / "moves_ok.jsonl"
    moves_ok.write_text(
        json.dumps({"type": "move", "event_id": "m_ok", "timestamp": 90.0, "serial": "2026100000", "pallet": "A2"}) + "\n",
        encoding="utf-8",
    )
    res_ok = [r for r in replay(log, connect(":memory:"), "ok", catalog, moves_path=moves_ok) if r["serial"] == "2026100000"]
    assert res_ok[0]["status"] == "NORMAL"
    assert "m_ok" in res_ok[0]["evidence_ids"]

    # 3a) 이동 기록이 촬영 이후 늦게 반영됨(recorded_at > timestamp) -> HOLD
    moves_late = tmp_path / "moves_late.jsonl"
    moves_late.write_text(
        json.dumps({
            "type": "move", "event_id": "m_late", "timestamp": 90.0, "recorded_at": 110.0,
            "serial": "2026100000", "pallet": "A2",
        }) + "\n",
        encoding="utf-8",
    )
    res_late = [r for r in replay(log, connect(":memory:"), "late", catalog, moves_path=moves_late) if r["serial"] == "2026100000"]
    assert res_late[0]["status"] == "HOLD"

    # 3b) 이동이 아직 완료되지 않음(PENDING) -> HOLD
    moves_pending = tmp_path / "moves_pending.jsonl"
    moves_pending.write_text(
        json.dumps({
            "type": "move", "event_id": "m_pend", "timestamp": 90.0, "status": "PENDING",
            "serial": "2026100000", "pallet": "A2",
        }) + "\n",
        encoding="utf-8",
    )
    res_pend = [r for r in replay(log, connect(":memory:"), "pend", catalog, moves_path=moves_pending) if r["serial"] == "2026100000"]
    assert res_pend[0]["status"] == "HOLD"

    # 3c) 같은 시각의 이동 이력이 서로 충돌함(A2 vs B1) -> HOLD
    moves_conflict = tmp_path / "moves_conflict.jsonl"
    moves_conflict.write_text(
        json.dumps({"type": "move", "event_id": "m_c1", "timestamp": 90.0, "serial": "2026100000", "pallet": "A2"}) + "\n"
        + json.dumps({"type": "move", "event_id": "m_c2", "timestamp": 90.0, "serial": "2026100000", "pallet": "B1"}) + "\n",
        encoding="utf-8",
    )
    res_conf = [r for r in replay(log, connect(":memory:"), "conf", catalog, moves_path=moves_conflict) if r["serial"] == "2026100000"]
    assert res_conf[0]["status"] == "HOLD"
    assert set(["m_c1", "m_c2"]).issubset(res_conf[0]["evidence_ids"])

    # 3d) 촬영 시각이 없는 기존 로그에 이동 기록이 있는 경우 -> 시간 선후 불명으로 HOLD
    no_ts_log = tmp_path / "inspections_no_ts.jsonl"
    no_ts_log.write_text(json.dumps({k: v for k, v in insp_a2.items() if k != "timestamp"}) + "\n", encoding="utf-8")
    res_no_ts = [r for r in replay(no_ts_log, connect(":memory:"), "no_ts", catalog, moves_path=moves_ok) if r["serial"] == "2026100000"]
    assert res_no_ts[0]["status"] == "HOLD"
