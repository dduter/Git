"""`nuclear_dashboard.patrol_bridge` 단위 및 `nuclear_patrol_kg` 연동 테스트."""

from datetime import datetime
import json
from pathlib import Path
import sqlite3
import sys

from nuclear_dashboard.db_node import DrumDbStore, default_storage_csv
from nuclear_dashboard.patrol_bridge import (
    PatrolBridge,
    db_location_to_kg_pallet,
    extract_db_moves,
    main as export_moves_main,
)
from test_db_node import init_test_db


def _ensure_kg():
    kg_root = Path(__file__).resolve().parents[2] / "nova_carter" / "nuclear_patrol_kg"
    if str(kg_root) not in sys.path:
        sys.path.insert(0, str(kg_root))


def _make_sample_kg_log(log_dir: Path) -> tuple[Path, Path]:
    _ensure_kg()
    from nuclear_patrol_kg import graph
    from nuclear_patrol_kg.engine import connect, record, start_run

    photo_before = log_dir / "snapshots" / "pallet_inspection" / "A2_FRONT_before.png"
    photo_after = log_dir / "snapshots" / "pallet_inspection" / "A2_FRONT_after.png"
    photo_before.parent.mkdir(parents=True, exist_ok=True)
    photo_before.write_bytes(b"\x89PNG\r\n\x1a\nBEFORE")
    photo_after.write_bytes(b"\x89PNG\r\n\x1a\nAFTER")

    snapshot = {
        "version": 1,
        "source": "yaml",
        "revision": 1,
        "views": {
            "A1_FRONT": {"zone": "A", "pallet": "A1", "side": "FRONT", "drums": {"2026100000": 1}},
            "A2_FRONT": {"zone": "A", "pallet": "A2", "side": "FRONT", "drums": {"2026101000": 1}},
        },
    }
    event = {
        "viewpoint": "A2_FRONT",
        "expected": 1,
        "confirmed": 0,
        "missing": ["2026101000"],
        "results": [{"serial": "2026100000", "status": "PASS"}],
        "problems": ["WRONG_PLACE 2026100000"],
        "status": "ALERT",
        "docking": {"ok": True},
        "photos": [str(photo_before)],
        "manifest_snapshot": snapshot,
    }
    db = connect(log_dir / "patrol_kg.sqlite")
    start_run(db, "run-01", {"snapshot_only": True, "views": {}}, [], 3600.0)
    record(db, "run-01", "line/1", event, {"snapshot_only": True, "views": {}}, [], 3600.0)
    graph.sync(db)
    db.close()

    decisions = log_dir / "patrol_kg_decisions.jsonl"
    entries = [
        {
            "event": "ALARM_OPEN",
            "run": "run-01",
            "viewpoint": "A2_FRONT",
            "state": "OPEN",
            "missing": ["2026101000"],
            "problems": ["WRONG_PLACE 2026100000"],
            "photo": str(photo_before),
        },
        {
            "event": "GRAPH_CHECK",
            "run": "run-01",
            "ok": True,
            "findings": [{"severity": "WARN", "check": "WRONG_PLACE", "detail": "2026100000", "seq": 1}],
        },
        {
            "event": "HISTORY",
            "run": "run-01",
            "previous_run": "run-00",
            "compared": True,
            "changes": [{"kind": "MOVED", "serial": "2026100000", "before": ["A1"], "after": ["A2"]}],
        },
    ]
    decisions.write_text("\n".join(json.dumps(e, ensure_ascii=False) for e in entries) + "\n", encoding="utf-8")
    return photo_before, photo_after


def test_location_normalization():
    assert db_location_to_kg_pallet("A-1") == "A1"
    assert db_location_to_kg_pallet("B-2") == "B2"
    assert db_location_to_kg_pallet("Q1-1") == "Q1_1"
    assert db_location_to_kg_pallet("Q2-2") == "Q2_2"
    assert db_location_to_kg_pallet("A2") == "A2"
    assert db_location_to_kg_pallet(None) is None


def test_extract_db_moves_replays_into_patrol_kg(tmp_path):
    _ensure_kg()
    from nuclear_patrol_kg.engine import connect
    from nuclear_patrol_kg.replay import replay

    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(
        db_path=db_path,
        storage_csv=default_storage_csv(),
        clear_on_start=True,
        now_fn=lambda: datetime(2026, 12, 16, 10, 0, 0),
    )
    # 2026100000이 A-2 2층(A-2-2, 위치 A-2 → KG A2)으로 이동 완료되었다고 DB 갱신
    store.con.execute(
        "INSERT INTO pallets (pallet, level, location, time) VALUES ('A-2-2', 'low', 'A-2', '2026-12-16 10:00:00')"
    )
    store.con.execute("UPDATE drums SET pallet = 'A-2-2' WHERE serial = '2026100000'")
    # 미배치 라인 팔레트(location NULL)에 담긴 드럼도 1개 추가
    store.con.execute("INSERT INTO pallets (pallet, level, time) VALUES ('A-IN-1', 'low', '2026-12-16 10:05:00')")
    store.con.execute(
        "INSERT INTO drums (serial, level, date, radrate, pallet) VALUES ('2026190001', 'low', '2026-12-16', 0.25, 'A-IN-1')"
    )
    store.con.commit()
    store.close()

    moves_out = tmp_path / "moves.jsonl"
    assert export_moves_main([str(db_path), "--out", str(moves_out)]) == 0

    moves = extract_db_moves(db_path)
    by_serial = {m["serial"]: m for m in moves}
    assert by_serial["2026100000"]["pallet"] == "A2"
    assert by_serial["2026100000"]["status"] == "COMPLETED"
    assert by_serial["2026190001"]["status"] == "IN_PROGRESS"

    # 스냅샷에는 A1 등록으로 되어 있어도, drums.db 이동 완료 기록(A2)과 대조하면 NORMAL로 판정되는지 확인
    insp_ts = by_serial["2026100000"]["timestamp"] + 120.0
    insp = {
        "viewpoint": "A2_FRONT",
        "timestamp": insp_ts,
        "expected": 1,
        "missing": ["2026101000"],
        "results": [{"serial": "2026100000", "status": "PASS"}],
        "manifest_snapshot": {
            "version": 1,
            "source": "yaml",
            "revision": 1,
            "views": {
                "A1_FRONT": {"zone": "A", "pallet": "A1", "side": "FRONT", "drums": {"2026100000": 1}},
                "A2_FRONT": {"zone": "A", "pallet": "A2", "side": "FRONT", "drums": {"2026101000": 1}},
            },
        },
    }
    insp_path = tmp_path / "inspections.jsonl"
    insp_path.write_text(json.dumps(insp, ensure_ascii=False) + "\n", encoding="utf-8")

    kg_db = connect(tmp_path / "kg.sqlite")
    try:
        reports = list(
            replay(
                insp_path,
                kg_db,
                "db-move-check",
                {"snapshot_only": True, "views": {}},
                moves_path=moves_out,
            )
        )
    finally:
        kg_db.close()

    by_id = {r["serial"]: r for r in reports}
    assert by_id["2026100000"]["status"] == "NORMAL"
    assert "db:pallet:A-2-2:2026100000" in by_id["2026100000"]["evidence_ids"]


def test_bridge_summary_drum_detail_photo_security_and_ask(tmp_path):
    log_dir = tmp_path / "logs"
    photo_before, photo_after = _make_sample_kg_log(log_dir)

    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(db_path=db_path, storage_csv=default_storage_csv(), clear_on_start=True)
    store.close()

    bridge = PatrolBridge(
        log_dir=log_dir,
        db_path=db_path,
        ask_fn=lambda _dir, q: {"ok": True, "answer": f"답변: {q}", "unknown": [], "evidence": []},
        busy_check=lambda: False,
    )

    # 1) 오프라인 decisions 로그 기반 요약
    summary = bridge.summary()
    assert summary["kg_db_ready"] is True
    assert summary["alarm_source"] == "decisions_log"
    assert summary["alarms"]["A2_FRONT"]["state"] == "OPEN"
    photo_url = summary["alarms"]["A2_FRONT"]["photo_url"]
    assert photo_url and photo_url.startswith("/api/patrol/photo/")
    assert summary["history"] and "2026100000" in summary["history"][0]
    assert summary["graph_check"]["ok"] is True

    # 등록된 토큰만 PNG 반환, 임의 토큰은 차단
    token = photo_url.rsplit("/", 1)[-1]
    assert bridge.resolve_photo(token) == photo_before.read_bytes()
    assert bridge.resolve_photo("../../etc/passwd") is None

    # 2) 실시간 ROS 경보가 들어오면 decisions 로그보다 우선
    bridge.update_alarms(
        json.dumps(
            {
                "A2_FRONT": {
                    "state": "RESOLVED",
                    "missing": ["2026101000"],
                    "problems": [],
                    "photo": str(photo_before),
                    "resolved_photo": str(photo_after),
                }
            }
        )
    )
    live_summary = bridge.summary()
    assert live_summary["alarm_source"] == "ros"
    assert live_summary["alarms"]["A2_FRONT"]["state"] == "RESOLVED"
    after_token = live_summary["alarms"]["A2_FRONT"]["resolved_photo_url"].rsplit("/", 1)[-1]
    assert bridge.resolve_photo(after_token) == photo_after.read_bytes()

    # 3) 드럼 상세 근거 + DB 상태 + 이동 이력
    detail = bridge.drum_detail("2026100000")
    assert detail["db_state"]["위치"] == "A-1"
    assert detail["db_moves"][0]["pallet"] == "A1"
    assert detail["kg_history"][0]["state"] == "ALERT"
    assert detail["kg_history"][0]["evidence"][0]["reason"] == "WRONG_PLACE"
    assert detail["kg_history"][0]["evidence"][0]["photo_refs"][0]["url"].startswith("/api/patrol/photo/")

    # 4) Q&A 정상 및 Isaac Sim 실행 중 차단
    code, payload = bridge.ask("확인할 곳은?")
    assert code == 200 and payload["ok"] is True

    busy_bridge = PatrolBridge(log_dir=log_dir, busy_check=lambda: True)
    code_busy, payload_busy = busy_bridge.ask("확인할 곳은?")
    assert code_busy == 409 and payload_busy["ok"] is False


def test_external_llm_ask_allowed_while_isaac_running(tmp_path, monkeypatch):
    monkeypatch.setenv("LLM_BASE_URL", "https://generativelanguage.googleapis.com/v1beta/openai")
    monkeypatch.setenv("LLM_MODEL", "gemini-2.5-flash")
    bridge = PatrolBridge(
        log_dir=tmp_path,
        ask_fn=lambda _dir, q: {"ok": True, "answer": f"외부API:{q}", "unknown": [], "evidence": []},
        busy_check=lambda: True,
    )
    code, payload = bridge.ask("A1 상태는?")
    assert code == 200 and payload["ok"] is True
    assert payload["answer"] == "외부API:A1 상태는?"
