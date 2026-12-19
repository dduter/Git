"""순찰 지식그래프(`nuclear_patrol_kg`)와 `drums.db` · 웹 대시보드를 연결하는 브리지.

- `/patrol/reasoner/alarms` 실시간 경보 또는 `patrol_kg_decisions.jsonl` 기록을 읽어 요약
- `patrol_kg.sqlite`의 드럼별 판정 근거(`graph.drum_report`)와 안전 토큰 기반 PNG 사진 제공
- `drums.db`의 팔레트·오버팩 배치를 `nuclear_patrol_kg` 이동 이력(`type="move"`) 형식으로 변환
- 로컬 Ollama 기반 관제 Q&A (Isaac Sim 실행 중에는 자동 차단)
"""

from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import sqlite3
import subprocess
import sys
import threading
from typing import Any, Callable, Dict, List, Optional, Tuple

from .db_node import check_schema_ready

_SLOT_RE = re.compile(r"^([A-Z]\d?)-(\d+)$")


def _ensure_kg_importable() -> None:
    try:
        import nuclear_patrol_kg  # noqa: F401
        return
    except ImportError:
        pass
    candidate = Path(__file__).resolve().parents[2] / "nova_carter" / "nuclear_patrol_kg"
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))


def isaac_running() -> bool:
    try:
        return (
            subprocess.run(
                ["pgrep", "-f", str(Path.home() / "isaacsim") + "/"],
                capture_output=True,
                timeout=3,
            ).returncode
            == 0
        )
    except (OSError, subprocess.SubprocessError):
        return False


def db_location_to_kg_pallet(location: Optional[str]) -> Optional[str]:
    """`drums.db` 위치 표기(`A-1`, `B-2`, `Q2-1`)를 `nuclear_patrol_kg` 팔레트 ID(`A1`, `B2`, `Q2_1`)로 변환."""
    if not location:
        return None
    text = str(location).strip().upper()
    if not text:
        return None
    m = _SLOT_RE.match(text)
    if not m:
        return text
    zone, slot = m.group(1), m.group(2)
    if zone.startswith("Q"):
        return f"{zone}_{slot}"
    return f"{zone}{slot}"


def parse_db_timestamp(value: Optional[str]) -> Optional[float]:
    """`YYYY-MM-DD` 또는 `YYYY-MM-DD HH:MM:SS` 문자열을 유한 epoch 초로 변환합니다."""
    if not value:
        return None
    text = str(value).strip()
    if not text:
        return None
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%dT%H:%M:%S", "%Y-%m-%d"):
        try:
            return datetime.strptime(text, fmt).timestamp()
        except ValueError:
            continue
    try:
        return datetime.fromisoformat(text).timestamp()
    except ValueError:
        return None


def extract_db_moves(db_path: Path | str, serial: Optional[str] = None) -> List[Dict[str, Any]]:
    """`drums.db`의 팔레트·오버팩 배치를 `nuclear_patrol_kg` `type="move"` 이벤트 목록으로 변환합니다.

    - `pallets.location` 또는 `overpacks.location`이 있으면 `status="COMPLETED"`,
      `pallet`은 `A1`·`B1`·`Q2_1` 형식으로 정규화합니다.
    - `location`이 비어 있는 라인 적재 팔레트(`A-IN-1` 등)는 `status="IN_PROGRESS"`로 표시해
      판단기가 미완료 이동을 `HOLD`로 안전하게 보류할 수 있게 합니다.
    """
    db_path = Path(db_path)
    ready, _ = check_schema_ready(db_path)
    if not ready:
        return []

    con = sqlite3.connect(db_path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        sql = """
            SELECT d.serial, d.level, d.date, d.pallet, d.overpack,
                   p.location AS pallet_location, p.time AS pallet_time,
                   o.location AS overpack_location, o.time AS overpack_time, o.reason AS overpack_reason
            FROM drums d
            LEFT JOIN pallets p ON d.pallet = p.pallet
            LEFT JOIN overpacks o ON d.overpack = o.overpack
            WHERE (d.pallet IS NOT NULL OR d.overpack IS NOT NULL)
        """
        params: Tuple[Any, ...] = ()
        if serial:
            sql += " AND d.serial = ?"
            params = (serial,)
        sql += " ORDER BY d.serial"
        rows = con.execute(sql, params).fetchall()
    finally:
        con.close()

    events: List[Dict[str, Any]] = []
    for row in rows:
        if row["pallet"] is not None:
            raw_loc = row["pallet_location"]
            pallet_id = db_location_to_kg_pallet(raw_loc) or str(row["pallet"])
            status = "COMPLETED" if raw_loc else "IN_PROGRESS"
            time_text = row["pallet_time"] or row["date"]
            event_id = f"db:pallet:{row['pallet']}:{row['serial']}"
            container = f"팔레트 {row['pallet']}"
        else:
            raw_loc = row["overpack_location"]
            pallet_id = db_location_to_kg_pallet(raw_loc) or f"OVERPACK_{row['overpack']}"
            status = "COMPLETED" if raw_loc else "IN_PROGRESS"
            time_text = row["overpack_time"] or row["date"]
            event_id = f"db:overpack:{row['overpack']}:{row['serial']}"
            container = f"오버팩 {row['overpack']}"

        ts = parse_db_timestamp(time_text)
        event: Dict[str, Any] = {
            "type": "move",
            "event_id": event_id,
            "serial": str(row["serial"]),
            "pallet": pallet_id,
            "db_location": raw_loc,
            "container": container,
            "status": status,
            "time_text": time_text,
            "timestamp": ts if ts is not None else 0.0,
        }
        events.append(event)
    return events


def _using_external_llm() -> bool:
    url = os.environ.get("LLM_BASE_URL", "").strip().lower()
    model = os.environ.get("LLM_MODEL", "").strip()
    if not url or not model:
        return False
    return not any(host in url for host in ("127.0.0.1", "localhost", "0.0.0.0", "[::1]"))


_ASK_SYSTEM_PROMPT = (
    "너는 방사성폐기물 전 공정(반입·로봇암·지게차·순찰) 생애주기 관제 도우미다. "
    "아래 점검 기록([E번호]), 생애주기 인과 분석([생애주기 인과 분석 · 전 공정 텔레메트리]), "
    "연관 위키를 근거로 한국어로 답한다.\n"
    "답변은 반드시 다음 3단계 흐름으로 논리적이고 구체적으로 작성한다:\n"
    "1) 알람 발생 이유 (사실): 핵심 수치(선량 mSv/h, 한도, 위치)와 근거 번호([E번호]) 명시\n"
    "2) 생애주기 기반 원인 분석 (공정 인과 추적): 반입 → 로봇암 → 지게차 이송 → 순찰 타임라인에서 "
    "어느 시점·어느 로봇의 어떤 로그/센서 값이 기준을 벗어났는지 짚고, "
    "그 값 때문에 어떤 물리적 문제(예: 지게차 과속·기울어짐으로 인한 하부 충격·찌그러짐, "
    "볼트 토크 미달로 인한 밀봉 불량, 초기 등급 오배치 등)가 발생해 현재 알람으로 이어졌는지 설명\n"
    "3) 최종 조치 결정: 지식그래프의 조치 등급(action_tier)과 권고 조치를 근거로 "
    "단순 재배치(Bay B) / 격리·오버팩 재포장(Q1·Q2) / 즉각 폐기·재처리 검토 / 재순찰(RECHECK) 중 "
    "무엇을 왜 실행해야 하는지 순서대로 제시\n"
    "기록에 없는 드럼 번호나 수치는 절대 지어내지 말고, 기록된 선행 이상치를 바탕으로만 인과를 설명한다."
)


def _load_lifecycle_causal_context(
    log_dir: Path,
    question: str,
    db_path: Optional[Path] = None,
) -> str:
    from nuclear_patrol_kg.lifecycle import analyze_lifecycle

    archive_cand = log_dir / "lifecycle_archive.sqlite"
    analysis = analyze_lifecycle(
        db_path=db_path if (db_path and db_path.is_file()) else None,
        patrol_log_dir=log_dir,
        archive_db_path=archive_cand if archive_cand.is_file() else None,
    )
    drums = analysis.get("drums") or {}
    if not drums:
        return ""

    mentioned = re.findall(r"\b20\d{8}\b", question)
    targets = [s for s in dict.fromkeys(mentioned) if s in drums]
    if not targets:
        targets = [
            s for s, d in drums.items()
            if d.get("contradictions") or (d.get("causal_chain") or {}).get("precursors")
        ][:3]
    if not targets:
        return ""

    lines = ["", "[생애주기 인과 분석 · 전 공정 텔레메트리]"]
    for ser in targets[:3]:
        d = drums[ser]
        cc = d.get("causal_chain") or {}
        tr = d.get("dose_trend") or {}
        lines.append(
            f"- 드럼 {ser} | 상태={d.get('status')} | 반입선량={d.get('intake_dose_msvh')} mSv/h | "
            f"최신순찰={d.get('patrol_dose_msvh')} mSv/h | 추세={tr.get('direction')} (Δ={tr.get('delta_msvh')}, {tr.get('sample_count')}회)"
        )
        lines.append(
            f"  인과판정: root_cause={cc.get('root_cause')} | "
            f"ground_truth={cc.get('ground_truth_cause')} ({cc.get('ground_truth_status')}) | "
            f"action_tier={cc.get('action_tier')} | "
            f"가설={cc.get('hypothesis')}"
        )
        if cc.get("unalarmed_suspect"):
            lines.append(
                f"  의심후보(알람 없음, 참고용): {cc.get('suspect_cause')} {float(cc.get('suspect_probability') or 0):.0%}"
                f" ({'장비 경향' if cc.get('suspect_basis') == 'EQUIPMENT_CONTEXT' else '자체 기록'})"
            )
        if cc.get("candidates"):
            lines.append(
                "  원인후보: " + ", ".join(f"{c['cause']} {float(c['probability']):.0%}" for c in cc["candidates"][:3])
                + f" | WAC={(cc.get('wac') or {}).get('status')}"
                + (f" | 순서결함={[f['code'] for f in cc['sequence_findings']]}" if cc.get("sequence_findings") else "")
            )
        if cc.get("precursors"):
            for p in cc["precursors"]:
                lines.append(
                    f"  선행이상: [{p.get('occurred_at')}] stage={p.get('stage')} robot={p.get('robot_id')} "
                    f"{p.get('metric_name')}={p.get('metric_value')}{p.get('unit')} "
                    f"(기준 min={p.get('threshold_min')}, max={p.get('threshold_max')})"
                )
        if cc.get("recommended_actions"):
            lines.append("  권고조치: " + " / ".join(cc["recommended_actions"]))
        tl = d.get("timeline") or []
        if tl:
            tl_brief = " -> ".join(
                f"{t.get('stage')}({t.get('location') or t.get('container') or '-'}, dose={t.get('dose_msvh')})"
                for t in tl[-6:]
            )
            lines.append(f"  타임라인: {tl_brief}")
    return "\n".join(lines)


def _load_wiki_context(log_dir: Path, question: str, limit: int = 4) -> str:
    from nuclear_patrol_kg.wiki_compiler import search_wiki_fts

    fts_path = log_dir / "wiki" / "wiki_fts.sqlite"
    if not fts_path.is_file():
        return ""
    hits = search_wiki_fts(fts_path, question, limit=limit)
    if not hits:
        return ""
    lines = ["", "[연관 위키 · 생애주기 모순 · 권고 조치]"]
    for h in hits:
        lines.append(
            f"- [{h['kind']}:{h['key']}] status={h['status']} | 요약={h.get('contradictions') or '-'}\n"
            f"  발췌: {h.get('snippet') or ''}"
        )
    return "\n".join(lines)


def _default_ask(log_dir: Path, question: str, db_path: Optional[Path] = None) -> Dict[str, Any]:
    _ensure_kg_importable()
    from nuclear_patrol_kg import ask
    from nuclear_patrol_kg.wiki_compiler import call_openai_compatible_text

    path = log_dir / "snapshots" / "pallet_inspection" / "inspections.jsonl"
    if not path.is_file():
        return {"ok": False, "message": f"점검 기록이 없습니다: {path}"}
    evidence, alarms = ask.load_evidence(path)
    history = ask.latest(log_dir / "patrol_kg_decisions.jsonl")
    prompt = ask.build_prompt(question, evidence, alarms, history)
    causal_ctx = _load_lifecycle_causal_context(log_dir, question, db_path=db_path)
    if causal_ctx:
        prompt = prompt + "\n" + causal_ctx
    wiki_ctx = _load_wiki_context(log_dir, question)
    if wiki_ctx:
        prompt = prompt + "\n" + wiki_ctx

    if _using_external_llm():
        answer, mode = call_openai_compatible_text(prompt, system_prompt=_ASK_SYSTEM_PROMPT)
        if answer is None:
            return {"ok": False, "message": f"외부 LLM API 호출 실패 ({mode})"}
    else:
        model = os.environ.get("PATROL_ASK_MODEL", "qwen3.5:9b")
        url = os.environ.get("PATROL_ASK_OLLAMA_URL", "http://127.0.0.1:11434")
        answer = ask.ollama(prompt, model, url)
        mode = f"ollama:{model}"

    cited, unknown = ask.citations(answer, evidence)
    return {
        "ok": True,
        "mode": mode,
        "answer": answer,
        "unknown": unknown,
        "evidence": [{"id": e["id"], "text": e["text"]} for e in cited],
    }


class PatrolBridge:
    """대시보드용 순찰 KG 읽기/질의 + `drums.db` 대조 도우미."""

    def __init__(
        self,
        log_dir: Path | str,
        db_path: Optional[Path | str] = None,
        ask_fn: Callable[[Path, str], Dict[str, Any]] = _default_ask,
        busy_check: Callable[[], bool] = isaac_running,
    ):
        self.log_dir = Path(log_dir)
        self.db_path = Path(db_path) if db_path is not None else None
        self._ask = ask_fn
        self._sim_running = busy_check
        self._live_alarms: Optional[Dict[str, Dict[str, Any]]] = None
        self._lock = threading.Lock()
        self._asking = threading.Lock()
        self._photo_tokens: Dict[str, Path] = {}

    def _register_photo(self, raw_path: Optional[str]) -> Optional[Dict[str, str]]:
        if not raw_path:
            return None
        path = Path(str(raw_path))
        if path.suffix.lower() != ".png":
            return None
        resolved = path.resolve()
        token = hashlib.sha256(str(resolved).encode("utf-8")).hexdigest()[:16]
        with self._lock:
            self._photo_tokens[token] = resolved
        return {"token": token, "name": path.name, "url": f"/api/patrol/photo/{token}"}

    def resolve_photo(self, token: str) -> Optional[bytes]:
        """허용 목록에 등록된 PNG 사진만 읽습니다 (임의 경로 입력 차단)."""
        with self._lock:
            path = self._photo_tokens.get(str(token))
        if path is None or path.suffix.lower() != ".png":
            return None
        try:
            return path.read_bytes()
        except OSError:
            return None

    def update_alarms(self, raw: str) -> None:
        try:
            data = json.loads(raw)
        except ValueError:
            return
        if isinstance(data, dict):
            cleaned = {str(k): v for k, v in data.items() if isinstance(v, dict)}
            with self._lock:
                self._live_alarms = cleaned

    def _read_decisions(self) -> List[Dict[str, Any]]:
        path = self.log_dir / "patrol_kg_decisions.jsonl"
        if not path.is_file():
            return []
        entries: List[Dict[str, Any]] = []
        try:
            with path.open(encoding="utf-8") as f:
                for line in f:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        entries.append(json.loads(line))
                    except ValueError:
                        continue
        except OSError:
            return []
        return entries

    def _raw_alarms(self, entries: List[Dict[str, Any]]) -> Tuple[Dict[str, Dict[str, Any]], str]:
        with self._lock:
            if self._live_alarms is not None:
                return dict(self._live_alarms), "ros"
        reconstructed: Dict[str, Dict[str, Any]] = {}
        for item in entries:
            ev = item.get("event", "")
            view = item.get("viewpoint")
            if ev in ("ALARM_OPEN", "ALARM_RESOLVED") and view:
                reconstructed[str(view)] = {
                    "state": item.get("state") or ev.replace("ALARM_", ""),
                    "auto_clearable": item.get("auto_clearable"),
                    "missing": item.get("missing") or [],
                    "problems": item.get("problems") or [],
                    "photo": item.get("photo"),
                    "resolved_photo": item.get("resolved_photo"),
                }
        return reconstructed, ("decisions_log" if reconstructed else "none")

    def summary(self) -> Dict[str, Any]:
        """순찰 KG 경보, 지난 순찰 대비 변화, 최신 그래프 안전 검사, 알려진 드럼 목록을 반환합니다."""
        entries = self._read_decisions()
        raw_alarms, alarm_source = self._raw_alarms(entries)

        alarms_out: Dict[str, Dict[str, Any]] = {}
        for view, a in raw_alarms.items():
            before_ref = self._register_photo(a.get("photo"))
            after_ref = self._register_photo(a.get("resolved_photo"))
            alarms_out[view] = {
                "state": a.get("state"),
                "missing": a.get("missing") or [],
                "problems": a.get("problems") or [],
                "photo_url": before_ref["url"] if before_ref else None,
                "resolved_photo_url": after_ref["url"] if after_ref else None,
            }

        history_lines: Optional[List[str]] = None
        history_raw: Optional[Dict[str, Any]] = None
        latest_graph_check: Optional[Dict[str, Any]] = None
        latest_mission: Optional[Dict[str, Any]] = None
        for item in entries:
            ev = item.get("event")
            if ev == "HISTORY":
                history_raw = {
                    "run": item.get("run"),
                    "previous_run": item.get("previous_run"),
                    "compared": bool(item.get("compared")),
                    "changes": item.get("changes") or [],
                    "timestamp_utc": item.get("timestamp_utc"),
                }
            elif ev == "GRAPH_CHECK":
                latest_graph_check = {
                    "run": item.get("run"),
                    "ok": bool(item.get("ok")),
                    "findings": item.get("findings") or [],
                    "error": item.get("error"),
                    "timestamp_utc": item.get("timestamp_utc"),
                }
            elif ev == "MISSION_END":
                latest_mission = {
                    "run": item.get("run"),
                    "mission": item.get("mission"),
                    "state": item.get("state"),
                    "recheck_needed": item.get("recheck_needed") or [],
                    "timestamp_utc": item.get("timestamp_utc"),
                }

        if history_raw is not None:
            _ensure_kg_importable()
            try:
                from nuclear_patrol_kg.history import describe

                history_lines = [describe(c) for c in history_raw["changes"]]
            except Exception:
                history_lines = [str(c) for c in history_raw["changes"]]

        kg_db_path = self.log_dir / "patrol_kg.sqlite"
        kg_drums = self.list_kg_drums()

        return {
            "log_dir": str(self.log_dir),
            "kg_db_ready": kg_db_path.is_file(),
            "alarm_source": alarm_source,
            "alarms": alarms_out,
            "history": history_lines,
            "history_detail": history_raw,
            "graph_check": latest_graph_check,
            "latest_mission": latest_mission,
            "kg_drums": kg_drums,
        }

    def list_kg_drums(self) -> List[Dict[str, Any]]:
        """`patrol_kg.sqlite`에 기록된 드럼별 최신 상태를 요약해 반환합니다."""
        kg_db_path = self.log_dir / "patrol_kg.sqlite"
        if not kg_db_path.is_file():
            return []
        _ensure_kg_importable()
        try:
            from nuclear_patrol_kg import graph
            from nuclear_patrol_kg.engine import connect
        except ImportError:
            return []

        db = connect(kg_db_path)
        try:
            graph.sync(db)
            serials = [
                row[0].split(":", 1)[1]
                for row in db.execute(
                    "SELECT id FROM nodes WHERE class='Drum' ORDER BY id"
                ).fetchall()
            ]
            items = []
            for serial in serials:
                hist = graph.drum_report(db, serial)
                if not hist:
                    continue
                latest = hist[-1]
                items.append(
                    {
                        "serial": serial,
                        "state": latest["state"],
                        "run": latest["run"],
                        "registered": latest["registered"],
                        "observed": latest["observed"],
                        "findings": latest["findings"],
                    }
                )
            return items
        except Exception:
            return []
        finally:
            db.close()

    def drum_detail(self, serial: str) -> Dict[str, Any]:
        """드럼 1개의 순찰 KG 판정 근거 + `drums.db` 현재 상태 + 이동 이력을 통합 반환합니다."""
        serial = str(serial).strip()
        kg_history: List[Dict[str, Any]] = []
        kg_error: Optional[str] = None
        kg_db_path = self.log_dir / "patrol_kg.sqlite"

        if kg_db_path.is_file():
            _ensure_kg_importable()
            try:
                from nuclear_patrol_kg import graph
                from nuclear_patrol_kg.engine import connect

                db = connect(kg_db_path)
                try:
                    graph.sync(db)
                    raw_hist = graph.drum_report(db, serial)
                finally:
                    db.close()
                for run_item in raw_hist:
                    run_photos = [
                        ref
                        for p in (run_item.get("photos") or [])
                        if (ref := self._register_photo(p)) is not None
                    ]
                    evidence_out = []
                    for ev in run_item.get("evidence") or []:
                        ev_copy = dict(ev)
                        ev_copy["photo_refs"] = [
                            ref
                            for p in (ev.get("photos") or [])
                            if (ref := self._register_photo(p)) is not None
                        ]
                        ev_copy.pop("photos", None)
                        evidence_out.append(ev_copy)
                    kg_history.append(
                        {
                            "run": run_item["run"],
                            "state": run_item["state"],
                            "registered": run_item["registered"],
                            "observed": run_item["observed"],
                            "findings": run_item["findings"],
                            "photo_refs": run_photos,
                            "evidence": evidence_out,
                        }
                    )
            except Exception as exc:
                kg_error = f"{type(exc).__name__}: {exc}"

        db_state = self._read_db_drum(serial)
        db_moves = extract_db_moves(self.db_path, serial=serial) if self.db_path else []

        return {
            "serial": serial,
            "kg_db_ready": kg_db_path.is_file(),
            "kg_error": kg_error,
            "kg_history": kg_history,
            "db_state": db_state,
            "db_moves": db_moves,
        }

    def _read_db_drum(self, serial: str) -> Optional[Dict[str, Any]]:
        if self.db_path is None:
            return None
        ready, _ = check_schema_ready(self.db_path)
        if not ready:
            return None
        con = sqlite3.connect(self.db_path, timeout=5)
        con.row_factory = sqlite3.Row
        try:
            row = con.execute(
                "SELECT * FROM drum_location WHERE serial = ?", (serial,)
            ).fetchone()
            return dict(row) if row is not None else None
        finally:
            con.close()

    def ask(self, question: str) -> Tuple[int, Dict[str, Any]]:
        question = str(question or "").strip()
        if not question or len(question) > 500:
            return 400, {"ok": False, "message": "질문을 500자 이내로 입력하세요"}
        if not _using_external_llm() and self._sim_running():
            return 409, {
                "ok": False,
                "message": "로컬 LLM(Ollama)은 Isaac Sim 실행 중 사용할 수 없습니다. 외부 API(LLM_BASE_URL)를 쓰거나 시뮬레이션을 끈 뒤 질문하세요",
            }
        if not self._asking.acquire(blocking=False):
            return 409, {"ok": False, "message": "이전 질문에 답하는 중입니다"}
        try:
            if self._ask is _default_ask:
                result = _default_ask(self.log_dir, question, db_path=self.db_path)
            else:
                result = self._ask(self.log_dir, question)
            return (200 if result.get("ok") else 404), result
        except ImportError:
            return 503, {"ok": False, "message": "nuclear_patrol_kg 패키지를 찾을 수 없습니다"}
        except OSError as exc:
            return 503, {"ok": False, "message": f"로컬 LLM(Ollama)에 연결할 수 없습니다: {exc}"}
        finally:
            self._asking.release()


def main(argv: Optional[List[str]] = None) -> int:
    """`drums.db`의 배치 기록을 `nuclear_patrol_kg.replay --moves`용 JSONL로 내보냅니다."""
    parser = argparse.ArgumentParser(description="drums.db 배치를 순찰 KG 이동 이력(JSONL)으로 내보냅니다")
    parser.add_argument("db_path", type=Path, help="drums.db 경로")
    parser.add_argument("--serial", default=None, help="특정 드럼 일련번호만 필터링")
    parser.add_argument("--out", type=Path, default=None, help="출력 JSONL 경로 (생략 시 stdout)")
    args = parser.parse_args(argv)

    ready, missing = check_schema_ready(args.db_path)
    if not ready:
        parser.exit(
            2,
            f"drums.db가 초기화되지 않았습니다 ({args.db_path}, 누락: {', '.join(missing)})\n",
        )
    events = extract_db_moves(args.db_path, serial=args.serial)
    lines = [json.dumps(ev, ensure_ascii=False) for ev in events]
    text = ("\n".join(lines) + "\n") if lines else ""
    if args.out is not None:
        args.out.write_text(text, encoding="utf-8")
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
