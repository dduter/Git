"""`nuclear_dashboard.web_server` Flask API 통합 테스트."""

from pathlib import Path

import pytest

pytest.importorskip("flask", reason="웹 서버는 Flask 가 필요합니다 (sudo apt install python3-flask)")

from nuclear_dashboard.db_node import DrumDbStore, default_storage_csv
from nuclear_dashboard.patrol_bridge import PatrolBridge
from nuclear_dashboard.web_server import create_app
from test_db_node import init_test_db
from test_patrol_bridge import _make_sample_kg_log


def test_web_server_works_even_before_schema_sql_applied(tmp_path):
    """drums.db가 아직 없어도(schema.sql 대기 중) 순찰 KG API는 정상 동작하고 DB API는 503으로 안내."""
    log_dir = tmp_path / "logs"
    _make_sample_kg_log(log_dir)

    app = create_app(db_path=tmp_path / "missing_drums.db", patrol_log_dir=log_dir)
    client = app.test_client()

    assert client.get("/").status_code == 200

    res_drums = client.get("/api/drums")
    assert res_drums.status_code == 503
    assert res_drums.get_json()["error"] == "DB_NOT_INITIALIZED"

    res_insp = client.get("/api/inspections")
    assert res_insp.status_code == 503

    res_kg = client.get("/api/patrol/summary")
    assert res_kg.status_code == 200
    assert res_kg.get_json()["kg_db_ready"] is True

    res_detail = client.get("/api/patrol/drum/2026100000")
    assert res_detail.status_code == 200
    body = res_detail.get_json()
    assert body["db_state"] is None
    assert body["kg_history"][0]["state"] == "ALERT"


def test_web_server_full_integrated_endpoints(tmp_path):
    log_dir = tmp_path / "logs"
    photo_before, _ = _make_sample_kg_log(log_dir)

    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(db_path=db_path, storage_csv=default_storage_csv(), clear_on_start=True)
    store.close()

    bridge = PatrolBridge(
        log_dir=log_dir,
        db_path=db_path,
        ask_fn=lambda _dir, q: {"ok": True, "answer": f"OK:{q}", "unknown": [], "evidence": []},
        busy_check=lambda: False,
    )
    app = create_app(db_path=db_path, patrol_log_dir=log_dir, bridge=bridge)
    client = app.test_client()

    drums = client.get("/api/drums").get_json()
    assert len(drums) == 22
    assert any(d["serial"] == "2026100000" and d["위치"] == "A-1" for d in drums)

    assert client.get("/api/inspections").get_json() == []

    summary = client.get("/api/patrol/summary").get_json()
    photo_url = summary["alarms"]["A2_FRONT"]["photo_url"]
    img_res = client.get(photo_url)
    assert img_res.status_code == 200
    assert img_res.mimetype == "image/png"
    assert img_res.data == photo_before.read_bytes()
    assert client.get("/api/patrol/photo/not-allowed").status_code == 404

    moves = client.get("/api/patrol/moves?serial=2026100000").get_json()
    assert moves["db_ready"] is True
    assert len(moves["moves"]) == 1
    assert moves["moves"][0]["serial"] == "2026100000"
    assert moves["moves"][0]["pallet"] == "A1"

    ask_res = client.post("/api/patrol/ask", json={"question": "이상 드럼은?"})
    assert ask_res.status_code == 200
    assert ask_res.get_json()["answer"] == "OK:이상 드럼은?"
