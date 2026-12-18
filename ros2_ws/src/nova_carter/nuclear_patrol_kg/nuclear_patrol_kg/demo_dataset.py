"""실측 샘플(`drums.db` + 순찰 로그)을 보존 복제해 50드럼·4회차 생애주기 검증/시연 데이터셋을 생성합니다.

- 원본 `drums.db` 와 `patrol_verified_full_*` 는 절대 수정하지 않습니다.
- 실측 34드럼 + 추가 16드럼 = 총 50드럼, 4회차 누적 순찰, 4대 공정 간 모순 + `RECHECK → RESOLVED`
  시나리오를 실제 촬영 PNG 경로와 함께 재현해 대시보드·모순 엔진·위키를 정량 검증합니다.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timedelta
import json
from pathlib import Path
import shutil
import sqlite3
import sys
from typing import Any, Dict, List, Optional

from .lifecycle import analyze_lifecycle
from .wiki_compiler import compile_wiki


def _ensure_dashboard_importable() -> None:
    try:
        import nuclear_dashboard  # noqa: F401
        return
    except ImportError:
        pass
    candidate = Path(__file__).resolve().parents[3] / "nuclear_dashboard"
    if candidate.is_dir() and str(candidate) not in sys.path:
        sys.path.insert(0, str(candidate))


def _read_jsonl(path: Path) -> List[Dict[str, Any]]:
    if not path.is_file():
        return []
    out: List[Dict[str, Any]] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
            if isinstance(obj, dict):
                out.append(obj)
        except json.JSONDecodeError:
            continue
    return out


def _init_minimal_db(db_path: Path) -> None:
    con = sqlite3.connect(db_path)
    con.executescript(
        """
        CREATE TABLE IF NOT EXISTS pallets (pallet TEXT PRIMARY KEY, level TEXT, location TEXT, time TEXT);
        CREATE TABLE IF NOT EXISTS overpacks (overpack INTEGER PRIMARY KEY AUTOINCREMENT, reason TEXT, time TEXT, location TEXT);
        CREATE TABLE IF NOT EXISTS drums (
            serial TEXT PRIMARY KEY, level TEXT, date TEXT, radrate REAL,
            pallet TEXT, overpack INTEGER
        );
        CREATE TABLE IF NOT EXISTS inspections (
            id INTEGER PRIMARY KEY AUTOINCREMENT, time TEXT, serial TEXT,
            level TEXT, result TEXT, defect TEXT, route TEXT
        );
        CREATE VIEW IF NOT EXISTS drum_location AS
        SELECT d.serial, d.level, d.radrate,
               CASE WHEN d.pallet IS NOT NULL THEN '팔레트 ' || d.pallet
                    WHEN d.overpack IS NOT NULL THEN '오버팩 ' || d.overpack
                    ELSE '미처리' END AS 담긴곳,
               COALESCE(p.location, o.location) AS 위치
        FROM drums d
        LEFT JOIN pallets p ON d.pallet = p.pallet
        LEFT JOIN overpacks o ON d.overpack = o.overpack;
        """
    )
    con.commit()
    con.close()


def build_demo_lifecycle_dataset(
    out_dir: Path | str,
    *,
    base_db_path: Optional[Path | str] = None,
    base_patrol_dir: Optional[Path | str] = None,
    target_drums: int = 50,
    use_llm: bool = False,
) -> Dict[str, Any]:
    """50드럼·4회차 생애주기 시연/검증용 `drums.db` + 순찰 로그 + 위키 세트를 생성합니다."""
    _ensure_dashboard_importable()
    from nuclear_dashboard.history_store import (
        backfill_from_existing_db,
        ensure_history_schema,
        record_history,
    )

    out = Path(out_dir)
    patrol_out = out / "patrol"
    insp_dir = patrol_out / "snapshots" / "pallet_inspection"
    insp_dir.mkdir(parents=True, exist_ok=True)
    db_out = out / "drums.db"

    # 1) drums.db 준비 (실측 복사 또는 기본 생성)
    if base_db_path is not None and Path(base_db_path).is_file():
        shutil.copy2(Path(base_db_path), db_out)
    else:
        if db_out.exists():
            db_out.unlink()
        _init_minimal_db(db_out)

    backfill_from_existing_db(db_out)

    con = sqlite3.connect(db_out, timeout=5)
    try:
        ensure_history_schema(con)
        # 시연용 DOSE_DRIFT 기준선 명확화: 2026100011 반입 당시에는 저준위 정상(0.26 mSv/h)이었으나 보관 중 1.25 mSv/h 로 급증
        cur_11 = con.execute("UPDATE drums SET radrate = 0.26 WHERE serial = '2026100011'")
        if cur_11.rowcount == 0:
            con.execute(
                "INSERT OR IGNORE INTO pallets (pallet, level, location, time) VALUES ('PLT-2026002', 'low', 'A-1', '2026-12-18')"
            )
            con.execute(
                "INSERT INTO drums (serial, level, date, radrate, pallet) VALUES ('2026100011', 'low', '2026-12-18', 0.26, 'PLT-2026002')"
            )
        # 2026101000 / 2026101001 에 반입 PASS 검사 기록 추가 (라벨 훼손 분리 규칙 검증용)
        for ser, t_str, dose in (
            ("2026100011", "2026-12-18 07:30:00", 0.26),
            ("2026101000", "2026-12-18 07:35:00", 0.24),
            ("2026101001", "2026-12-18 07:36:00", 0.28),
            ("2026200001", "2026-12-18 07:40:00", 1.05),
        ):
            has_insp = con.execute("SELECT 1 FROM inspections WHERE serial = ? LIMIT 1", (ser,)).fetchone()
            if not has_insp:
                lvl = "intermediate" if ser.startswith("20262") else "low"
                con.execute(
                    "INSERT INTO inspections (time, serial, level, result, defect, route) VALUES (?, ?, ?, 'PASS', 'none', 'straight')",
                    (t_str, ser, lvl),
                )
            record_history(
                con,
                serial=ser,
                stage="INTAKE_GATED",
                source="intake_demo_seed",
                occurred_at=t_str,
                level="intermediate" if ser.startswith("20262") else "low",
                dose_msvh=dose,
                label_status="PASS",
                defect="none",
                route="straight",
                event_key=f"demo:intake:{ser}",
            )

        # 추가 확장 드럼으로 target_drums(기본 50개)까지 채움 (A-3, A-4, B-1, B-3)
        existing_cnt = con.execute("SELECT COUNT(*) FROM drums").fetchone()[0]
        extra_slots = [
            ("PLT-2026011", "low", "A-3", "20261020", 0.21),
            ("PLT-2026012", "low", "A-4", "20261030", 0.25),
            ("PLT-2026013", "intermediate", "B-1", "20262010", 1.02),
            ("PLT-2026014", "intermediate", "B-3", "20262020", 1.18),
        ]
        base_t = datetime(2026, 12, 18, 8, 0, 0)
        seq_idx = 0
        for pid, lvl, loc, prefix, base_dose in extra_slots:
            if existing_cnt >= target_drums:
                break
            con.execute(
                "INSERT OR IGNORE INTO pallets (pallet, level, location, time) VALUES (?, ?, ?, ?)",
                (pid, lvl, loc, (base_t + timedelta(minutes=seq_idx * 4)).strftime("%Y-%m-%d %H:%M:%S")),
            )
            for k in range(4):
                if existing_cnt >= target_drums:
                    break
                ser = f"{prefix}{k:02d}"
                dose = round(base_dose + 0.03 * k, 3)
                t_gate = (base_t + timedelta(minutes=seq_idx * 4 + k)).strftime("%Y-%m-%d %H:%M:%S")
                t_pal = (base_t + timedelta(minutes=seq_idx * 4 + k, seconds=25)).strftime("%Y-%m-%d %H:%M:%S")
                t_store = (base_t + timedelta(minutes=seq_idx * 4 + 5)).strftime("%Y-%m-%d %H:%M:%S")
                cur = con.execute(
                    "INSERT OR IGNORE INTO drums (serial, level, date, radrate, pallet) VALUES (?, ?, ?, ?, ?)",
                    (ser, lvl, "2026-12-18", dose, pid),
                )
                if cur.rowcount:
                    existing_cnt += 1
                    con.execute(
                        "INSERT INTO inspections (time, serial, level, result, defect, route) VALUES (?, ?, ?, 'PASS', 'none', 'straight')",
                        (t_gate, ser, lvl),
                    )
                    for st, src, ts, loc_v, cont_v in (
                        ("INTAKE_GATED", "intake_gate", t_gate, None, None),
                        ("PALLETIZED", "arm1_palletizer", t_pal, None, f"pallet:{pid}"),
                        ("STORAGE_STORED", "forklift_storage", t_store, loc, f"pallet:{pid}"),
                    ):
                        record_history(
                            con,
                            serial=ser,
                            stage=st,
                            source=src,
                            occurred_at=ts,
                            level=lvl,
                            location=loc_v,
                            container=cont_v,
                            dose_msvh=dose,
                            label_status="PASS" if st == "INTAKE_GATED" else None,
                            defect="none" if st == "INTAKE_GATED" else None,
                            route="straight" if st == "INTAKE_GATED" else None,
                            event_key=f"demo:{st}:{ser}",
                        )
            seq_idx += 1

        # 이송 대기 중 드럼(location=NULL) 보장: 2026001002
        has_transit = con.execute(
            "SELECT 1 FROM drums d JOIN pallets p ON d.pallet = p.pallet WHERE d.serial = '2026001002' AND p.location IS NULL"
        ).fetchone()
        if not has_transit:
            con.execute("INSERT OR IGNORE INTO pallets (pallet, level, location, time) VALUES ('PLT-2026099', 'low', NULL, '2026-12-18 09:05:00')")
            con.execute("INSERT OR IGNORE INTO drums (serial, level, date, radrate, pallet) VALUES ('2026001002', 'low', '2026-12-18', 0.125, 'PLT-2026099')")

        # 다회차 순찰 이력을 drum_history 에도 시계열로 기록 (회차별 추세 풍부화)
        all_stored = [
            (str(r[0]), str(r[1]), float(r[2] or 0.2), r[3])
            for r in con.execute(
                """
                SELECT d.serial, d.level, d.radrate, COALESCE(p.location, o.location)
                FROM drums d
                LEFT JOIN pallets p ON d.pallet = p.pallet
                LEFT JOIN overpacks o ON d.overpack = o.overpack
                WHERE COALESCE(p.location, o.location) IS NOT NULL
                ORDER BY d.serial
                """
            )
        ]
        for rnd in (1, 2, 3):
            ts_r = (datetime(2026, 12, 18, 9, 15, 0) + timedelta(minutes=20 * (rnd - 1))).strftime("%Y-%m-%d %H:%M:%S")
            for ser, lvl, base_d, loc in all_stored:
                d_val = base_d
                if ser == "2026100011":
                    d_val = {1: 0.42, 2: 0.78, 3: 1.25}[rnd]
                record_history(
                    con,
                    serial=ser,
                    stage="PATROL_CONFIRMED",
                    source=f"patrol_round_{rnd}",
                    occurred_at=ts_r,
                    level=lvl,
                    location=loc,
                    dose_msvh=round(d_val, 3),
                    label_status="PASS",
                    event_key=f"demo:patrol_r{rnd}:{ser}",
                )
        con.commit()
        history_count = con.execute("SELECT COUNT(*) FROM drum_history").fetchone()[0]
    finally:
        con.close()

    # 2) 순찰 inspections.jsonl (실측 1회차 보존 + 2·3·4회차 시계열/모순 시나리오 추가)
    base_insp: List[Dict[str, Any]] = []
    base_decisions: List[Dict[str, Any]] = []
    sample_photos: Dict[str, List[str]] = {}
    if base_patrol_dir is not None and Path(base_patrol_dir).is_dir():
        bdir = Path(base_patrol_dir)
        base_insp = _read_jsonl(bdir / "snapshots" / "pallet_inspection" / "inspections.jsonl")
        base_decisions = _read_jsonl(bdir / "patrol_kg_decisions.jsonl")
        for ev in base_insp:
            vid = str(ev.get("viewpoint") or "")
            if vid and ev.get("photos"):
                sample_photos[vid] = list(ev["photos"])

    insp_events: List[Dict[str, Any]] = []
    # Round 1: 실측 1회차 (A1_FRONT 는 초기 경미 상승 0.42 mSv/h 로 조정해 1→2→3회차 점진 급증 추세 표현)
    for ev in base_insp:
        copied = json.loads(json.dumps(ev))
        copied["run"] = "PATROL_0001"
        copied["timestamp_utc"] = "2026-12-18T09:15:00+09:00"
        if copied.get("viewpoint") == "A1_FRONT" and isinstance(copied.get("dose"), dict):
            copied["dose"]["estimated_surface_dose_msvh"] = 0.42
            copied["dose"]["ok"] = True
            copied["dose"]["alert_type"] = ""
            if isinstance(copied["dose"].get("localized_drum"), dict):
                copied["dose"]["localized_drum"]["estimated_surface_dose_msvh"] = 0.42
            copied["status"] = "OK"
            copied["problems"] = []
        insp_events.append(copied)

    a1_photos = sample_photos.get("A1_FRONT", [])
    a2_photos = sample_photos.get("A2_FRONT", [])
    b1_photos = sample_photos.get("B1_FRONT", [])

    # Round 2 (09:35):
    # - A1_FRONT: 2026100011 선량 0.78 mSv/h 로 상승 시작
    # - A2_FRONT: 2026101000·2026101001 미판독 + 재촬영 3회 (자동 RECHECK 트리거)
    # - A2_FRONT: B1 소속 2026200001 이 이동 기록 없이 관측 (LOCATION_MISMATCH)
    insp_events.extend(
        [
            {
                "run": "PATROL_0002",
                "timestamp_utc": "2026-12-18T09:35:00+09:00",
                "viewpoint": "A1_FRONT",
                "zone": "A",
                "status": "ALARM",
                "expected": 4,
                "confirmed": 4,
                "missing": [],
                "problems": ["GRADE_MISMATCH 0.62mSv/h->RELOCATE_TO_BAY_B"],
                "photos": a1_photos[:2],
                "docking": {"ok": True},
                "dose": {
                    "ok": False,
                    "ambient_dose_msvh": 0.118,
                    "estimated_surface_dose_msvh": 0.62,
                    "zone_limit_msvh": 0.50,
                    "alert_type": "GRADE_MISMATCH",
                    "localized_drum": {"serial": "2026100011", "tier": 2, "estimated_surface_dose_msvh": 0.78},
                },
                "results": [
                    {"status": "PASS", "serial": "2026100000", "kind": "low", "label_px": 141.0},
                    {"status": "PASS", "serial": "2026100001", "kind": "low", "label_px": 152.0},
                    {"status": "PASS", "serial": "2026100010", "kind": "low", "label_px": 138.0},
                    {"status": "PASS", "serial": "2026100011", "kind": "low", "label_px": 144.0},
                ],
            },
            {
                "run": "PATROL_0002",
                "timestamp_utc": "2026-12-18T09:37:00+09:00",
                "viewpoint": "A2_FRONT",
                "zone": "A",
                "status": "ALARM",
                "expected": 2,
                "confirmed": 0,
                "missing": ["2026101000", "2026101001"],
                "problems": ["WRONG_PLACE 2026200001"],
                "photos": a2_photos[:1],
                "docking": {"ok": True},
                "dose": {"ok": True, "ambient_dose_msvh": 0.115, "estimated_surface_dose_msvh": 0.34, "zone_limit_msvh": 0.50},
                "results": [
                    {"status": "RETAKE", "serial": None, "kind": "low", "label_px": 96.0},
                    {"status": "RETAKE", "serial": None, "kind": "low", "label_px": 99.0},
                    {"status": "RETAKE", "serial": None, "kind": "low", "label_px": 102.0},
                    {"status": "PASS", "serial": "2026200001", "kind": "intermediate", "label_px": 156.0},
                ],
            },
            # Round 3 (09:55 — 자동 RECHECK 포함):
            # - A1_FRONT: 2026100011 선량 1.25 mSv/h 확정 (실측 1.25 mSv/h)
            # - A2_FRONT: RECHECK 결과 2026101001 은 판독 성공(RESOLVED!), 2026101000 은 계속 미판독(LABEL_DEGRADATION + SLOT_RECURRING_DEFECT)
            {
                "run": "PATROL_0003",
                "timestamp_utc": "2026-12-18T09:55:00+09:00",
                "viewpoint": "A1_FRONT",
                "zone": "A",
                "status": "ALARM",
                "expected": 4,
                "confirmed": 4,
                "missing": [],
                "problems": ["GRADE_MISMATCH 0.79mSv/h->RELOCATE_TO_BAY_B"],
                "photos": a1_photos[:2],
                "docking": {"ok": True},
                "dose": {
                    "ok": False,
                    "ambient_dose_msvh": 0.127,
                    "estimated_surface_dose_msvh": 0.79,
                    "zone_limit_msvh": 0.50,
                    "alert_type": "GRADE_MISMATCH",
                    "localized_drum": {"serial": "2026100011", "tier": 2, "estimated_surface_dose_msvh": 1.25},
                },
                "results": [
                    {"status": "PASS", "serial": "2026100000", "kind": "low", "label_px": 144.0},
                    {"status": "PASS", "serial": "2026100001", "kind": "low", "label_px": 151.0},
                    {"status": "PASS", "serial": "2026100010", "kind": "low", "label_px": 144.4},
                    {"status": "PASS", "serial": "2026100011", "kind": "low", "label_px": 140.2},
                ],
            },
            {
                "run": "PATROL_0003",
                "timestamp_utc": "2026-12-18T09:58:00+09:00",
                "viewpoint": "A2_FRONT",
                "zone": "A",
                "status": "ALARM",
                "expected": 2,
                "confirmed": 1,
                "missing": ["2026101000"],
                "problems": [],
                "photos": a2_photos[:1],
                "docking": {"ok": True},
                "revisited": True,
                "dose": {"ok": True, "ambient_dose_msvh": 0.117, "estimated_surface_dose_msvh": 0.35, "zone_limit_msvh": 0.50},
                "results": [
                    {"status": "RETAKE", "serial": None, "kind": "low", "label_px": 101.0},
                    {"status": "RETAKE", "serial": None, "kind": "low", "label_px": 103.0},
                    {"status": "PASS", "serial": "2026101001", "kind": "low", "label_px": 168.0},
                ],
            },
            {
                "run": "PATROL_0003",
                "timestamp_utc": "2026-12-18T10:02:00+09:00",
                "viewpoint": "B1_FRONT",
                "zone": "B",
                "status": "OK",
                "expected": 4,
                "confirmed": 4,
                "missing": [],
                "problems": [],
                "photos": b1_photos[:2],
                "docking": {"ok": True},
                "dose": {"ok": True, "ambient_dose_msvh": 0.319, "estimated_surface_dose_msvh": 1.11, "zone_limit_msvh": 2.00},
                "results": [
                    {"status": "PASS", "serial": "2026200000", "kind": "intermediate", "label_px": 165.0},
                    {"status": "PASS", "serial": "2026200001", "kind": "intermediate", "label_px": 160.0},
                    {"status": "PASS", "serial": "2026200010", "kind": "intermediate", "label_px": 154.0},
                    {"status": "PASS", "serial": "2026200011", "kind": "intermediate", "label_px": 158.0},
                ],
            },
        ]
    )

    (insp_dir / "inspections.jsonl").write_text(
        "\n".join(json.dumps(e, ensure_ascii=False) for e in insp_events) + "\n",
        encoding="utf-8",
    )

    decisions = list(base_decisions) + [
        {"event": "VERDICT", "run": "PATROL_0002", "serial": "2026101001", "viewpoint": "A2_FRONT", "status": "RECHECK_NEEDED", "reason": "예상 드럼 ID 미확인 -> 자동 재출동"},
        {"event": "VERDICT", "run": "PATROL_0003", "serial": "2026101001", "viewpoint": "A2_FRONT", "status": "NORMAL", "reason": "재출동 촬영으로 ID 확인 해소"},
        {"event": "VERDICT", "run": "PATROL_0002", "serial": "2026101000", "viewpoint": "A2_FRONT", "status": "RECHECK_NEEDED", "reason": "예상 드럼 ID 미확인"},
        {"event": "VERDICT", "run": "PATROL_0003", "serial": "2026101000", "viewpoint": "A2_FRONT", "status": "RECHECK_NEEDED", "reason": "재출동 후에도 미확인 (훼손/가림 의심)"},
        {"event": "VERDICT", "run": "PATROL_0002", "serial": "2026200001", "viewpoint": "A2_FRONT", "status": "LOCATION_MISMATCH", "reason": "이동 기록 없이 A2 에서 관측"},
        {"event": "VERDICT", "run": "PATROL_0003", "serial": "2026001002", "viewpoint": "A1_FRONT", "status": "LOCATION_MISMATCH", "reason": "이송 완료 전 신규 팔레트 관측"},
    ]
    (patrol_out / "patrol_kg_decisions.jsonl").write_text(
        "\n".join(json.dumps(d, ensure_ascii=False) for d in decisions) + "\n",
        encoding="utf-8",
    )

    analysis = analyze_lifecycle(db_path=db_out, patrol_log_dir=patrol_out)
    compiled = compile_wiki(
        db_path=db_out,
        patrol_log_dir=patrol_out,
        output_dir=patrol_out / "wiki",
        use_llm=use_llm,
        analysis=analysis,
    )
    return {
        "ok": True,
        "db_path": str(db_out),
        "patrol_log_dir": str(patrol_out),
        "wiki_dir": compiled["output_dir"],
        "history_rows": history_count,
        "metrics": analysis["metrics"],
        "contradictions": [
            {"code": c["code"], "severity": c["severity"], "serial": c.get("serial"), "viewpoint": c.get("viewpoint")}
            for c in analysis["contradictions"]
        ],
    }


def main(argv: Optional[List[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="50드럼·4회차 생애주기 시연/검증 데이터셋 생성기")
    parser.add_argument("--out", type=Path, required=True, help="출력 디렉토리 (원본 미수정)")
    parser.add_argument("--base-db", type=Path, default=None, help="실측 drums.db 경로")
    parser.add_argument("--base-patrol", type=Path, default=None, help="실측 순찰 log_dir 경로")
    parser.add_argument("--drums", type=int, default=50, help="목표 드럼 수 (기본 50)")
    parser.add_argument("--llm", action="store_true", help="LLM API 활성화")
    args = parser.parse_args(argv)
    report = build_demo_lifecycle_dataset(
        args.out,
        base_db_path=args.base_db,
        base_patrol_dir=args.base_patrol,
        target_drums=args.drums,
        use_llm=args.llm,
    )
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
