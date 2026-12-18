"""생애주기 이력(`drum_history`) · 모순 분석 · LLM Wiki · Cytoscape.js 그래프용 Flask 라우트.

`web_server.py` 의 변경을 2줄(import + register)로 최소화해 `main` 병합 충돌을 줄입니다.
"""

from __future__ import annotations

from pathlib import Path
import threading
from typing import Any, Dict, Optional

from flask import Flask, jsonify, request, send_from_directory

from .history_store import query_history
from .patrol_bridge import PatrolBridge, _ensure_kg_importable

STATIC_DIR = Path(__file__).resolve().parent / "static"


def register_wiki_routes(
    app: Flask,
    resolved_db: Path,
    patrol_bridge: PatrolBridge,
) -> None:
    """`nuclear_dashboard` Flask 앱에 생애주기·위키·그래프 API 를 등록합니다."""
    cache_lock = threading.Lock()
    state: Dict[str, Any] = {"compiled": None, "analysis": None}

    def _compute(use_llm: bool = False, write_disk: bool = False) -> tuple[Dict[str, Any], Dict[str, Any]]:
        _ensure_kg_importable()
        from nuclear_patrol_kg.lifecycle import analyze_lifecycle
        from nuclear_patrol_kg.wiki_compiler import compile_wiki

        analysis = analyze_lifecycle(
            db_path=resolved_db,
            patrol_log_dir=patrol_bridge.log_dir,
        )
        compiled = compile_wiki(
            db_path=resolved_db,
            patrol_log_dir=patrol_bridge.log_dir,
            output_dir=(patrol_bridge.log_dir / "wiki") if write_disk else None,
            use_llm=use_llm,
            analysis=analysis,
        )
        with cache_lock:
            state["analysis"] = analysis
            state["compiled"] = compiled
        return analysis, compiled

    def _get_or_compute() -> tuple[Dict[str, Any], Dict[str, Any]]:
        with cache_lock:
            if state["analysis"] is not None and state["compiled"] is not None:
                return state["analysis"], state["compiled"]
        return _compute(use_llm=False, write_disk=False)

    @app.route("/static/<path:filename>")
    def serve_static_asset(filename: str):
        return send_from_directory(str(STATIC_DIR), filename)

    @app.route("/api/patrol/history")
    def api_patrol_history():
        serial = request.args.get("serial") or None
        location = request.args.get("location") or None
        stage = request.args.get("stage") or None
        try:
            limit = int(request.args.get("limit", "200"))
        except ValueError:
            limit = 200
        rows = query_history(
            resolved_db,
            serial=serial,
            location=location,
            stage=stage,
            limit=limit,
        )
        return jsonify({"ok": True, "count": len(rows), "history": rows})

    @app.route("/api/patrol/lifecycle")
    def api_patrol_lifecycle():
        refresh = request.args.get("refresh", "").lower() in ("1", "true", "yes")
        if refresh:
            analysis, _ = _compute(use_llm=False, write_disk=False)
        else:
            analysis, _ = _get_or_compute()
        return jsonify(
            {
                "ok": True,
                "db_available": analysis["db_available"],
                "patrol_available": analysis["patrol_available"],
                "metrics": analysis["metrics"],
                "contradictions": analysis["contradictions"],
                "graph_elements": analysis["graph_elements"],
                "drum_count": len(analysis["drums"]),
                "zone_count": len(analysis["zones"]),
            }
        )

    @app.route("/api/patrol/wiki")
    def api_patrol_wiki_index():
        analysis, compiled = _get_or_compute()
        return jsonify(
            {
                "ok": True,
                "compiled_at": compiled["compiled_at"],
                "mode": compiled["mode"],
                "metrics": analysis["metrics"],
                "index_markdown": compiled["index_markdown"],
                "drums": [
                    {
                        "key": k,
                        "status": v["status"],
                        "contradiction_count": v["contradiction_count"],
                        "mode": v["mode"],
                    }
                    for k, v in compiled["drums"].items()
                ],
                "zones": [
                    {
                        "key": k,
                        "status": v["status"],
                        "contradiction_count": v["contradiction_count"],
                        "mode": v["mode"],
                    }
                    for k, v in compiled["zones"].items()
                ],
            }
        )

    @app.route("/api/patrol/wiki/search")
    def api_patrol_wiki_search():
        query = (request.args.get("q") or "").strip()
        run_id = (request.args.get("run_id") or "").strip() or None
        try:
            limit = int(request.args.get("limit", "20"))
        except ValueError:
            limit = 20
        if not query:
            return jsonify({"ok": True, "query": "", "count": 0, "results": []})

        _ensure_kg_importable()
        from nuclear_patrol_kg.wiki_compiler import build_wiki_fts_index, search_wiki_fts

        _, compiled = _get_or_compute()
        fts_path = Path(compiled["fts_db_path"]) if compiled.get("fts_db_path") else (
            patrol_bridge.log_dir / "wiki" / "wiki_fts.sqlite"
        )
        if not fts_path.exists():
            fts_path = build_wiki_fts_index(
                compiled,
                fts_path,
                run_id=patrol_bridge.log_dir.name or "default",
            )
        results = search_wiki_fts(fts_path, query, limit=limit, run_id=run_id)
        return jsonify({"ok": True, "query": query, "count": len(results), "results": results})

    @app.route("/api/patrol/wiki/<kind>/<path:key>")
    def api_patrol_wiki_page(kind: str, key: str):
        _, compiled = _get_or_compute()
        kind_l = kind.strip().lower()
        key_s = key.strip()
        if kind_l == "index":
            return jsonify(
                {
                    "ok": True,
                    "kind": "index",
                    "key": "index",
                    "mode": compiled["mode"],
                    "compiled_at": compiled["compiled_at"],
                    "markdown": compiled["index_markdown"],
                    "photo_refs": [],
                }
            )
        bucket = compiled["drums"] if kind_l == "drum" else (compiled["zones"] if kind_l == "zone" else None)
        if bucket is None:
            return jsonify({"ok": False, "message": f"지원하지 않는 위키 종류: {kind}"}), 400
        page = bucket.get(key_s)
        if page is None:
            # 대소문자 보정 재조회
            for k, v in bucket.items():
                if k.upper() == key_s.upper():
                    page = v
                    break
        if page is None:
            return jsonify({"ok": False, "message": f"위키 문서를 찾을 수 없습니다: {kind}/{key_s}"}), 404
        photo_refs = []
        for p in page.get("photos") or ():
            ref = patrol_bridge._register_photo(p)
            if ref is not None:
                photo_refs.append(ref)
        return jsonify(
            {
                "ok": True,
                "kind": page["kind"],
                "key": page["key"],
                "status": page["status"],
                "mode": page["mode"],
                "compiled_at": compiled["compiled_at"],
                "markdown": page["markdown"],
                "narrative": page["narrative"],
                "photo_refs": photo_refs,
            }
        )

    @app.route("/api/patrol/wiki/compile", methods=["POST"])
    def api_patrol_wiki_compile():
        body: Optional[Dict[str, Any]] = request.get_json(silent=True) or {}
        use_llm = bool(body.get("use_llm", False))
        write_disk = bool(body.get("write_disk", True))
        analysis, compiled = _compute(use_llm=use_llm, write_disk=write_disk)
        return jsonify(
            {
                "ok": True,
                "compiled_at": compiled["compiled_at"],
                "mode": compiled["mode"],
                "llm_used": compiled["llm_used"],
                "guardrail_blocks": compiled["guardrail_blocks"],
                "output_dir": compiled["output_dir"],
                "metrics": analysis["metrics"],
                "drum_count": len(compiled["drums"]),
                "zone_count": len(compiled["zones"]),
            }
        )
