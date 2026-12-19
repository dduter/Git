"""`wiki_compiler.py` 환각 방지 고정 원장 + LLM 가드레일 + 오프라인 폴백 단위 테스트."""

from __future__ import annotations

import json
from pathlib import Path
import sqlite3

from nuclear_patrol_kg.wiki_compiler import (
    AsyncWikiCompiler,
    call_openai_compatible_llm,
    check_hallucinated_serials,
    compile_wiki,
)


def _seed_sample(tmp_path: Path):
    db_path = tmp_path / "drums.db"
    con = sqlite3.connect(db_path)
    con.executescript(
        """
        CREATE TABLE pallets (pallet TEXT PRIMARY KEY, level TEXT, location TEXT, time TEXT);
        CREATE TABLE overpacks (overpack INTEGER PRIMARY KEY AUTOINCREMENT, reason TEXT, time TEXT, location TEXT);
        CREATE TABLE drums (serial TEXT PRIMARY KEY, level TEXT, date TEXT, radrate REAL, pallet TEXT, overpack INTEGER);
        CREATE TABLE inspections (id INTEGER PRIMARY KEY AUTOINCREMENT, time TEXT, serial TEXT, level TEXT, result TEXT, defect TEXT, route TEXT);
        INSERT INTO pallets VALUES ('PLT-1', 'low', 'A-1', '2026-12-18 08:00:00');
        INSERT INTO drums VALUES ('2026100011', 'low', '2026-12-18', 0.25, 'PLT-1', NULL);
        INSERT INTO drums VALUES ('2026100001', 'low', '2026-12-18', 0.24, 'PLT-1', NULL);
        INSERT INTO inspections (time, serial, level, result, defect, route)
        VALUES ('2026-12-18 08:00:00', '2026100011', 'low', 'PASS', 'none', 'straight');
        """
    )
    con.commit()
    con.close()

    log_dir = tmp_path / "patrol"
    insp_dir = log_dir / "snapshots" / "pallet_inspection"
    insp_dir.mkdir(parents=True)
    event = {
        "run": "RUN_1",
        "viewpoint": "A1_FRONT",
        "zone": "A",
        "status": "ALARM",
        "expected": 2,
        "confirmed": 2,
        "missing": [],
        "problems": ["GRADE_MISMATCH 0.83mSv/h->RELOCATE_TO_BAY_B"],
        "photos": ["/tmp/a1_front.png"],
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


def test_offline_compile_writes_deterministic_ledger_and_wikilinks(tmp_path):
    db_path, log_dir = _seed_sample(tmp_path)
    out_dir = tmp_path / "wiki_out"
    res = compile_wiki(db_path=db_path, patrol_log_dir=log_dir, output_dir=out_dir, use_llm=False)

    assert res["ok"] is True
    assert res["llm_used"] == 0
    assert (out_dir / "index.md").is_file()
    assert (out_dir / "manifest.json").is_file()
    assert (out_dir / "drums" / "2026100011.md").is_file()
    assert (out_dir / "zones" / "A1_FRONT.md").is_file()

    md = (out_dir / "drums" / "2026100011.md").read_text(encoding="utf-8")
    assert "0.250 mSv/h" in md and "1.250 mSv/h" in md
    assert "DOSE_DRIFT" in md
    assert "[[A1_FRONT]]" in md


def test_llm_structured_narrative_and_hallucination_guardrail(tmp_path):
    db_path, log_dir = _seed_sample(tmp_path)

    # 1) 정상 LLM 응답 (허용된 드럼 번호만 참조) -> 채택
    def ok_llm(_prompt: str):
        return (
            {
                "summary": "드럼 [[2026100011]] 의 선량이 급증해 즉시 격리가 필요합니다.",
                "cause_analysis": "반입 시점 대비 순찰 시점 선량이 크게 상승했습니다.",
                "recommended_actions": ["중준위 B 구역 재배치", "표면 밀봉 점검"],
                "related_links": ["[[A1_FRONT]]"],
            },
            "llm:mock-gpt",
        )

    res_ok = compile_wiki(db_path=db_path, patrol_log_dir=log_dir, use_llm=True, llm_call=ok_llm)
    assert res_ok["llm_used"] >= 1
    assert res_ok["guardrail_blocks"] == 0
    assert res_ok["drums"]["2026100011"]["mode"] == "llm:mock-gpt"
    # 고정 원장 숫자는 그대로 유지
    assert "0.250 mSv/h" in res_ok["drums"]["2026100011"]["markdown"]
    assert "1.250 mSv/h" in res_ok["drums"]["2026100011"]["markdown"]

    # 2) 원장에 없는 10자리 드럼 번호(2026999999)를 지어낸 환각 응답 -> 가드레일 차단 및 폴백
    def hallucinating_llm(_prompt: str):
        return (
            {
                "summary": "드럼 2026999999 에서 이상이 발생했습니다.",
                "cause_analysis": "가짜 드럼 번호 환각",
                "recommended_actions": ["확인"],
                "related_links": [],
            },
            "llm:bad-mock",
        )

    res_bad = compile_wiki(db_path=db_path, patrol_log_dir=log_dir, use_llm=True, llm_call=hallucinating_llm)
    assert res_bad["guardrail_blocks"] >= 1
    assert res_bad["drums"]["2026100011"]["mode"].startswith("fallback_guardrail")
    assert "2026999999" not in res_bad["drums"]["2026100011"]["markdown"]


def test_local_ollama_blocked_while_isaac_running():
    out, reason = call_openai_compatible_llm(
        "test",
        base_url="http://127.0.0.1:11434/v1",
        model="qwen3.5:9b",
        isaac_running_fn=lambda: True,
    )
    assert out is None and reason == "blocked_isaac_running"
    assert check_hallucinated_serials({"summary": "2026100011 ok", "cause_analysis": "2026888888"}, {"2026100011"}) == [
        "2026888888"
    ]


def test_async_wiki_compiler_coalesces_and_writes_disk(tmp_path):
    db_path, log_dir = _seed_sample(tmp_path)
    done_results = []
    compiler = AsyncWikiCompiler(
        patrol_log_dir=log_dir,
        db_path=db_path,
        use_llm=False,
        on_done=done_results.append,
    )
    compiler.trigger("PATROL_0001")
    compiler.trigger("PATROL_0001_coalesce")
    assert compiler.wait(timeout=5.0) is True
    assert len(done_results) >= 1
    assert (log_dir / "wiki" / "index.md").is_file()
    assert (log_dir / "wiki" / "drums" / "2026100011.md").is_file()


def test_openai_compatible_strips_fences_and_retries_429():
    import io
    from urllib.error import HTTPError

    class _Resp:
        def __init__(self, payload: dict):
            self._data = json.dumps(payload).encode("utf-8")

        def read(self):
            return self._data

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

    calls = {"n": 0}

    def fake_urlopen(_req, timeout=20.0):
        calls["n"] += 1
        if calls["n"] == 1:
            raise HTTPError("https://api.example/v1/chat/completions", 429, "Too Many Requests", {}, io.BytesIO())
        return _Resp(
            {
                "choices": [
                    {
                        "message": {
                            "content": '```json\n{"summary": "요약", "cause_analysis": "원인", "recommended_actions": ["조치"], "related_links": []}\n```'
                        }
                    }
                ]
            }
        )

    out, mode = call_openai_compatible_llm(
        "test",
        base_url="https://generativelanguage.googleapis.com/v1beta/openai",
        api_key="dummy",
        model="gemini-2.5-flash",
        retry_delay_s=0.0,
        isaac_running_fn=lambda: True,
        urlopen_fn=fake_urlopen,
    )
    assert calls["n"] == 2
    assert mode == "llm:gemini-2.5-flash"
    assert out is not None and out["summary"] == "요약"

    def always_429(_req, timeout=20.0):
        raise HTTPError("https://api.example/v1/chat/completions", 429, "Too Many Requests", {}, io.BytesIO())

    out2, mode2 = call_openai_compatible_llm(
        "test",
        base_url="https://generativelanguage.googleapis.com/v1beta/openai",
        api_key="dummy",
        model="gemini-2.5-flash",
        retry_delay_s=0.0,
        urlopen_fn=always_429,
    )
    assert out2 is None and mode2 == "llm_rate_limited"


def test_wiki_fts_index_and_multi_run_search(tmp_path):
    """compile_wiki 가 생성하는 wiki_fts.sqlite 에서 FTS5 검색·특수문자·run_id 분리가 동작해야 함."""
    from nuclear_patrol_kg.wiki_compiler import build_wiki_fts_index, search_wiki_fts

    fts_db = tmp_path / "wiki_fts.sqlite"
    compiled_run1 = {
        "index_markdown": "# 인덱스\n전체 요약",
        "drums": {
            "2026100011": {
                "status": "ALARM",
                "narrative": {"summary": "A1_FRONT 선량 초과 GRADE_MISMATCH"},
                "markdown": "# 드럼 2026100011\nA1_FRONT 에서 GRADE_MISMATCH 1.25 mSv/h 검출",
            }
        },
        "zones": {
            "A1_FRONT": {
                "status": "WARN",
                "narrative": {"summary": "A1_FRONT 구역 점검"},
                "markdown": "# 구역 A1_FRONT\n저준위 한도 초과",
            }
        },
    }
    compiled_run2 = {
        "index_markdown": "# 인덱스 2차",
        "drums": {
            "2026100011": {
                "status": "CONFIRMED",
                "narrative": {"summary": "B1 재배치 후 정상 확인"},
                "markdown": "# 드럼 2026100011\nB1_FRONT 에서 정상 확인됨",
            }
        },
        "zones": {},
    }
    build_wiki_fts_index(compiled_run1, fts_db, run_id="run_20261218_1")
    build_wiki_fts_index(compiled_run2, fts_db, run_id="run_20261218_2")

    # 특수문자(_) 포함 FTS5 검색
    hits_grade = search_wiki_fts(fts_db, "GRADE_MISMATCH")
    assert any(h["key"] == "2026100011" and h["run_id"] == "run_20261218_1" for h in hits_grade)

    # run_id 필터로 동일 일련번호의 회차별 결과 분리
    hits_r2 = search_wiki_fts(fts_db, "2026100011", run_id="run_20261218_2")
    assert len(hits_r2) == 1
    assert hits_r2[0]["status"] == "CONFIRMED"

    # 부분 문자열 LIKE 폴백
    hits_sub = search_wiki_fts(fts_db, "0011")
    assert any(h["key"] == "2026100011" for h in hits_sub)


def test_async_wiki_compiler_writes_archive_metadata(tmp_path):
    """AsyncWikiCompiler 가 run_id·lap·timestamp_utc 및 공용 archive_fts_db 에 누적 색인해야 함."""
    from nuclear_patrol_kg.wiki_compiler import AsyncWikiCompiler, search_wiki_fts

    log_dir = tmp_path / "run_alpha"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    (snap / "inspections.jsonl").write_text(
        json.dumps(
            {
                "viewpoint": "A1_FRONT",
                "zone": "A",
                "status": "OK",
                "expected": 1,
                "confirmed": 1,
                "missing": [],
                "problems": [],
                "docking": {"ok": True},
                "photos": ["/tmp/p.png"],
                "results": [{"status": "PASS", "serial": "2026100000", "kind": "low"}],
            }
        )
        + "\n",
        encoding="utf-8",
    )
    archive_db = tmp_path / "wiki_archive_fts.sqlite"
    done_results = []
    compiler = AsyncWikiCompiler(
        patrol_log_dir=log_dir,
        run_id="20261218T205000",
        archive_fts_db=archive_db,
        on_done=done_results.append,
    )
    compiler.trigger("PATROL_0001", lap=2)
    assert compiler.wait(timeout=5.0)
    assert len(done_results) == 1
    res = done_results[0]
    assert res["run_id"] == "20261218T205000"
    assert res["lap"] == 2
    assert res["timestamp_utc"]
    manifest = json.loads((log_dir / "wiki" / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["run_id"] == "20261218T205000"
    assert manifest["lap"] == 2
    assert search_wiki_fts(archive_db, "2026100000", run_id="20261218T205000")


def test_wiki_llm_budget_cap_and_causal_payload(tmp_path):
    """LLM 호출 시 causal_chain/dose_trend가 전달되고 max_llm_calls 상한을 넘기지 않아야 함."""
    db_path, log_dir = _seed_sample(tmp_path)
    seen_prompts = []

    def fake_llm(prompt: str):
        seen_prompts.append(json.loads(prompt))
        return (
            {
                "summary": "요약",
                "cause_analysis": "선행 로그 근거 원인 분석",
                "recommended_actions": ["격리"],
                "related_links": [],
            },
            "llm_test",
        )

    res = compile_wiki(
        db_path=db_path,
        patrol_log_dir=log_dir,
        use_llm=True,
        max_llm_calls=1,
        llm_call=fake_llm,
    )
    assert len(seen_prompts) == 1
    assert res["llm_used"] == 1
    drum_prompts = [p for p in seen_prompts if p.get("kind") == "drum"]
    assert drum_prompts and "causal_chain" in drum_prompts[0]
    assert "dose_trend" in drum_prompts[0]
    assert "ground_truth_cause" in drum_prompts[0]["causal_chain"]
    # 상한을 넘긴 나머지 모순 페이지(구역 등)는 llm_budget_cap 폴백
    assert any(
        z["mode"] == "template_offline(llm_budget_cap)"
        for z in res["zones"].values()
    )
