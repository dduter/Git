"""`wiki_routes.py` Flask API (이력 · 생애주기 그래프 · LLM Wiki 컴파일/열람) 통합 테스트."""

from __future__ import annotations

import json
from pathlib import Path
import shutil

from nuclear_dashboard.db_node import DrumDbStore
from nuclear_dashboard.web_server import create_app


def _make_fixture(tmp_path: Path):
    db_path = tmp_path / "drums.db"
    store = DrumDbStore(db_path=db_path, clear_on_start=True)
    store.close()

    log_dir = tmp_path / "patrol_logs"
    insp_dir = log_dir / "snapshots" / "pallet_inspection"
    insp_dir.mkdir(parents=True)
    photo_path = log_dir / "a1.png"
    photo_path.write_bytes(b"\x89PNG\r\n\x1a\nfake")

    event = {
        "run": "PATROL_0001",
        "viewpoint": "A1_FRONT",
        "zone": "A",
        "status": "ALARM",
        "expected": 2,
        "confirmed": 2,
        "missing": [],
        "problems": ["GRADE_MISMATCH 0.83mSv/h->RELOCATE_TO_BAY_B"],
        "photos": [str(photo_path)],
        "docking": {"ok": True},
        "dose": {
            "ok": False,
            "estimated_surface_dose_msvh": 0.83,
            "zone_limit_msvh": 0.50,
            "alert_type": "GRADE_MISMATCH",
            "localized_drum": {"serial": "2026100011", "tier": 2, "estimated_surface_dose_msvh": 1.25},
        },
        "results": [
            {"status": "PASS", "serial": "2026100011", "label_px": 140.0},
            {"status": "PASS", "serial": "2026100001", "label_px": 152.0},
        ],
    }
    (insp_dir / "inspections.jsonl").write_text(json.dumps(event) + "\n", encoding="utf-8")
    return db_path, log_dir


def test_wiki_and_lifecycle_endpoints(tmp_path):
    db_path, log_dir = _make_fixture(tmp_path)
    app = create_app(db_path=db_path, patrol_log_dir=log_dir)
    client = app.test_client()

    # 1) 이력 조회 API
    r_hist = client.get("/api/patrol/history?serial=2026100011")
    assert r_hist.status_code == 200
    d_hist = r_hist.get_json()
    assert d_hist["ok"] is True and d_hist["count"] >= 1

    # 2) 생애주기 모순 + Cytoscape 그래프 API
    r_lc = client.get("/api/patrol/lifecycle?refresh=1")
    assert r_lc.status_code == 200
    d_lc = r_lc.get_json()
    assert d_lc["ok"] is True
    assert d_lc["graph_elements"]["nodes"]
    assert any(c["serial"] == "2026100011" for c in d_lc["contradictions"])

    # 3) 위키 인덱스 + 개별 드럼/구역 위키 API
    r_idx = client.get("/api/patrol/wiki")
    assert r_idx.status_code == 200
    assert "방사성폐기물" in r_idx.get_json()["index_markdown"]

    r_drum = client.get("/api/patrol/wiki/drum/2026100011")
    assert r_drum.status_code == 200
    d_drum = r_drum.get_json()
    assert d_drum["ok"] is True
    assert "1.250 mSv/h" in d_drum["markdown"]
    assert len(d_drum["photo_refs"]) == 1

    r_zone = client.get("/api/patrol/wiki/zone/A1_FRONT")
    assert r_zone.status_code == 200
    assert "A1_FRONT" in r_zone.get_json()["markdown"]

    # 4) 디스크 컴파일 API
    r_cmp = client.post("/api/patrol/wiki/compile", json={"use_llm": False, "write_disk": True})
    assert r_cmp.status_code == 200
    assert (log_dir / "wiki" / "index.md").is_file()
    assert (log_dir / "wiki" / "drums" / "2026100011.md").is_file()

    # 5) 정적 JS 에셋 서빙 확인
    r_js = client.get("/static/patrol_wiki.js")
    assert r_js.status_code == 200
    assert b"cytoscape" in r_js.data


def test_wiki_routes_on_real_captured_samples(tmp_path):
    repo = Path(__file__).resolve().parents[4]
    sample_db = repo / "isaacsim/nova_carter/artifacts/intake_sample_20261218/drums.db"
    patrol_dir = repo / "isaacsim/nova_carter/artifacts/patrol_verified_full_20261218"
    if not (sample_db.is_file() and patrol_dir.is_dir()):
        return

    # 원본 sample_db 를 건드리지 않도록 임시 복사본 사용
    db_copy = tmp_path / "drums.db"
    shutil.copy2(sample_db, db_copy)
    app = create_app(db_path=db_copy, patrol_log_dir=patrol_dir)
    client = app.test_client()

    r_lc = client.get("/api/patrol/lifecycle?refresh=1")
    assert r_lc.status_code == 200
    data = r_lc.get_json()
    assert data["metrics"]["total_drums"] >= 34
    assert data["metrics"]["patrolled_drums"] == 20
    assert any(c["serial"] == "2026100011" for c in data["contradictions"])

    r_q1 = client.get("/api/patrol/wiki/drum/2026001001")
    assert r_q1.status_code == 200
    assert "Q1-1" in r_q1.get_json()["markdown"]

    # 6) FTS5 전문 검색 엔드포인트
    r_search = client.get("/api/patrol/wiki/search?q=2026100011")
    assert r_search.status_code == 200
    sdata = r_search.get_json()
    assert sdata["ok"] is True
    assert sdata["count"] >= 1
    assert any(item["key"] == "2026100011" for item in sdata["results"])
