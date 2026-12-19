"""드럼 생애주기 이력(`drum_history`) SQLite WAL 저장소 및 공정 이벤트 어댑터.

`main` 의 `config/schema.sql` 을 직접 수정하지 않고 독립 모듈로 확장해 병합 충돌을 최소화합니다.
- `PRAGMA journal_mode=WAL` 로 `db_node` 와 대시보드 웹 서버 동시 접근 시 락을 방지합니다.
- 상태 덮어쓰기 테이블(`drums`)과 별도로 시간순 전이 이력(`drum_history`)을 누적 기록합니다.
- 기존 `drums.db`(사전 수집본 포함)도 `backfill_from_existing_db` 로 이력 테이블을 idempotent 하게 복원할 수 있습니다.
"""

from __future__ import annotations

from datetime import datetime
import json
from pathlib import Path
import sqlite3
from typing import Any, Iterable, Optional, Sequence

HISTORY_SCHEMA_SQL = """
CREATE TABLE IF NOT EXISTS drum_history (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    occurred_at TEXT NOT NULL,
    serial TEXT NOT NULL,
    stage TEXT NOT NULL,
    source TEXT NOT NULL,
    level TEXT,
    location TEXT,
    container TEXT,
    dose_msvh REAL,
    label_status TEXT,
    defect TEXT,
    route TEXT,
    detail_json TEXT NOT NULL DEFAULT '{}',
    event_key TEXT UNIQUE
);
CREATE INDEX IF NOT EXISTS idx_drum_history_serial_time ON drum_history(serial, occurred_at, id);
CREATE INDEX IF NOT EXISTS idx_drum_history_location_time ON drum_history(location, occurred_at, id);
CREATE INDEX IF NOT EXISTS idx_drum_history_stage ON drum_history(stage);
"""

TELEMETRY_SCHEMA_SQL = """
CREATE TABLE IF NOT EXISTS process_telemetry (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id TEXT NOT NULL DEFAULT 'default',
    occurred_at TEXT NOT NULL,
    serial TEXT NOT NULL,
    stage TEXT NOT NULL,
    robot_id TEXT NOT NULL,
    metric_name TEXT NOT NULL,
    metric_value REAL NOT NULL,
    unit TEXT NOT NULL DEFAULT '',
    threshold_min REAL,
    threshold_max REAL,
    anomaly_flag INTEGER NOT NULL DEFAULT 0,
    ground_truth_cause TEXT,
    detail_json TEXT NOT NULL DEFAULT '{}'
);
CREATE INDEX IF NOT EXISTS idx_telemetry_serial_time ON process_telemetry(serial, occurred_at, id);
CREATE INDEX IF NOT EXISTS idx_telemetry_run_serial ON process_telemetry(run_id, serial);
CREATE INDEX IF NOT EXISTS idx_telemetry_anomaly ON process_telemetry(anomaly_flag, serial);
"""


def _ensure_column(con: sqlite3.Connection, table: str, col: str, col_def: str) -> None:
    cols = {r[1] for r in con.execute(f"PRAGMA table_info({table})").fetchall()}
    if col not in cols:
        con.execute(f"ALTER TABLE {table} ADD COLUMN {col} {col_def}")


def enable_wal(con: sqlite3.Connection) -> None:
    """SQLite WAL 모드와 busy_timeout 을 활성화합니다 (메모리 DB 는 안전하게 무시)."""
    con.execute("PRAGMA busy_timeout = 5000")
    try:
        con.execute("PRAGMA journal_mode = WAL")
    except sqlite3.OperationalError:
        pass


def ensure_history_schema(con: sqlite3.Connection) -> None:
    """`drum_history` + `process_telemetry` 테이블과 인덱스를 생성하고 WAL 모드를 켭니다."""
    enable_wal(con)
    con.executescript(HISTORY_SCHEMA_SQL)
    con.executescript(TELEMETRY_SCHEMA_SQL)
    _ensure_column(con, "drum_history", "run_id", "TEXT NOT NULL DEFAULT 'default'")
    _ensure_column(con, "drum_history", "robot_id", "TEXT")
    _ensure_column(con, "process_telemetry", "ground_truth_cause", "TEXT")
    con.execute("CREATE INDEX IF NOT EXISTS idx_telemetry_ground_truth ON process_telemetry(ground_truth_cause, serial)")
    con.commit()


def ensure_archive_schema(db_path: Path | str) -> Path:
    """팀원 원본 `drums.db` 와 분리된 독립 아카이브 SQLite(`lifecycle_archive.sqlite`)를 초기화합니다."""
    path = Path(db_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    con = sqlite3.connect(path, timeout=5)
    try:
        ensure_history_schema(con)
    finally:
        con.close()
    return path


def clear_history(con: sqlite3.Connection) -> None:
    """`drum_history` 테이블을 비웁니다 (존재할 때만)."""
    has_table = con.execute(
        "SELECT 1 FROM sqlite_master WHERE type='table' AND name='drum_history'"
    ).fetchone()
    if has_table:
        con.execute("DELETE FROM drum_history")


def infer_defect(
    appearance_flags: Optional[Sequence[Any]] = None,
    reasons: Optional[Sequence[Any]] = None,
    route: Optional[str] = None,
) -> str:
    """카메라 `appearance_flags` 와 컨베이어 `reasons`/`route` 를 종합해 결함 원인을 정규화합니다.

    실측 반입 로그에서 `cam1` 의 `appearance_flags` 가 비어 있더라도 `entrance` 판정 결과로
    `reasons` 에 `"외형 이상"`·`"오염"`·`"선량"` 이 기록되는 경우를 놓치지 않도록 보완합니다.
    """
    if appearance_flags and any(bool(flag) for flag in appearance_flags):
        return "damaged"
    text = " ".join(str(r) for r in (reasons or ()) if r)
    if any(tok in text for tok in ("외형 이상", "파손", "damage", "dent", "crush", "squash")):
        return "damaged"
    if any(tok in text for tok in ("오염", "contam", "stain", "decon")):
        return "contaminated"
    if any(tok in text for tok in ("선량", "dose", "high_dose")):
        return "high_dose"
    if str(route or "").lower() == "decon":
        return "contaminated"
    return "none"


def record_history(
    con: sqlite3.Connection,
    *,
    serial: str,
    stage: str,
    source: str,
    occurred_at: Optional[str] = None,
    level: Optional[str] = None,
    location: Optional[str] = None,
    container: Optional[str] = None,
    dose_msvh: Optional[float] = None,
    label_status: Optional[str] = None,
    defect: Optional[str] = None,
    route: Optional[str] = None,
    detail: Optional[dict[str, Any]] = None,
    event_key: Optional[str] = None,
    commit: bool = False,
) -> bool:
    """`drum_history` 에 생애주기 이벤트 1건을 기록합니다. 중복 `event_key` 는 무시합니다."""
    ser = str(serial or "").strip()
    if not ser:
        return False
    ts = str(occurred_at or datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    payload = json.dumps(detail or {}, ensure_ascii=False, sort_keys=True)
    dose_val = round(float(dose_msvh), 4) if dose_msvh is not None else None
    cur = con.execute(
        """
        INSERT OR IGNORE INTO drum_history (
            occurred_at, serial, stage, source, level, location, container,
            dose_msvh, label_status, defect, route, detail_json, event_key
        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """,
        (
            ts,
            ser,
            str(stage),
            str(source),
            level or None,
            location or None,
            container or None,
            dose_val,
            label_status or None,
            defect or None,
            route or None,
            payload,
            event_key,
        ),
    )
    if commit:
        con.commit()
    return cur.rowcount > 0


def backfill_from_existing_db(db_path: Path | str) -> int:
    """기존 `drums.db` 의 `drums`·`inspections`·`pallets`·`overpacks` 에서 `drum_history` 를 보충합니다."""
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return 0
    con = sqlite3.connect(path, timeout=5)
    con.row_factory = sqlite3.Row
    inserted = 0
    try:
        ensure_history_schema(con)
        tables = {
            row[0]
            for row in con.execute("SELECT name FROM sqlite_master WHERE type='table'")
        }
        if not {"drums", "pallets", "overpacks", "inspections"}.issubset(tables):
            return 0

        # 1) 반입 검사 기록 -> INTAKE_GATED
        insp_serials: set[str] = set()
        drum_rows = {
            str(r["serial"]): dict(r)
            for r in con.execute("SELECT serial, level, date, radrate, pallet, overpack FROM drums")
        }
        for row in con.execute(
            "SELECT id, time, serial, level, result, defect, route FROM inspections ORDER BY id"
        ):
            ser = str(row["serial"] or "").strip()
            if not ser:
                continue
            insp_serials.add(ser)
            drow = drum_rows.get(ser, {})
            defect = row["defect"] or "none"
            if defect == "none" and str(row["route"] or "") == "divert":
                dose_v = drow.get("radrate")
                if dose_v is not None and float(dose_v) > 2.0:
                    defect = "high_dose"
                else:
                    defect = "damaged"
            if record_history(
                con,
                serial=ser,
                stage="INTAKE_GATED",
                source="intake_backfill",
                occurred_at=str(row["time"] or drow.get("date") or ""),
                level=row["level"] or drow.get("level"),
                dose_msvh=drow.get("radrate"),
                label_status=row["result"],
                defect=defect,
                route=row["route"],
                detail={"inspection_id": row["id"], "backfilled": True},
                event_key=f"backfill:insp:{row['id']}",
            ):
                inserted += 1

        # 2) 초기 보관소·팔레트·오버팩 현재 배치 -> STORAGE_SEED / PALLETIZED / OVERPACKED / STORAGE_STORED
        pallets = {
            str(r["pallet"]): dict(r)
            for r in con.execute("SELECT pallet, level, location, time FROM pallets")
        }
        overpacks = {
            int(r["overpack"]): dict(r)
            for r in con.execute("SELECT overpack, reason, location, time FROM overpacks")
        }
        for ser, drow in sorted(drum_rows.items()):
            pal_id = drow.get("pallet")
            ovp_id = drow.get("overpack")
            if pal_id is not None and str(pal_id) in pallets:
                p = pallets[str(pal_id)]
                loc = p.get("location")
                stage = "STORAGE_SEED" if ser not in insp_serials and loc else "PALLETIZED"
                if record_history(
                    con,
                    serial=ser,
                    stage=stage,
                    source="storage_backfill",
                    occurred_at=str(p.get("time") or drow.get("date") or ""),
                    level=drow.get("level"),
                    location=loc,
                    container=f"pallet:{pal_id}",
                    dose_msvh=drow.get("radrate"),
                    detail={"pallet": pal_id, "backfilled": True},
                    event_key=f"backfill:pallet:{pal_id}:{ser}",
                ):
                    inserted += 1
                if ser in insp_serials and loc:
                    if record_history(
                        con,
                        serial=ser,
                        stage="STORAGE_STORED",
                        source="forklift_backfill",
                        occurred_at=str(p.get("time") or drow.get("date") or ""),
                        level=drow.get("level"),
                        location=loc,
                        container=f"pallet:{pal_id}",
                        dose_msvh=drow.get("radrate"),
                        detail={"pallet": pal_id, "backfilled": True},
                        event_key=f"backfill:stored:pallet:{pal_id}:{ser}",
                    ):
                        inserted += 1
            elif ovp_id is not None and int(ovp_id) in overpacks:
                o = overpacks[int(ovp_id)]
                loc = o.get("location")
                stage = "STORAGE_SEED" if ser not in insp_serials and loc else "OVERPACKED"
                if record_history(
                    con,
                    serial=ser,
                    stage=stage,
                    source="overpack_backfill",
                    occurred_at=str(o.get("time") or drow.get("date") or ""),
                    level=drow.get("level"),
                    location=loc if stage == "STORAGE_SEED" else None,
                    container=f"overpack:{ovp_id}",
                    dose_msvh=drow.get("radrate"),
                    defect=o.get("reason"),
                    detail={"overpack": ovp_id, "backfilled": True},
                    event_key=f"backfill:overpack:{ovp_id}:{ser}",
                ):
                    inserted += 1
                if ser in insp_serials and loc:
                    if record_history(
                        con,
                        serial=ser,
                        stage="STORAGE_STORED",
                        source="forklift_backfill",
                        occurred_at=str(o.get("time") or drow.get("date") or ""),
                        level=drow.get("level"),
                        location=loc,
                        container=f"overpack:{ovp_id}",
                        dose_msvh=drow.get("radrate"),
                        defect=o.get("reason"),
                        detail={"overpack": ovp_id, "backfilled": True},
                        event_key=f"backfill:stored:overpack:{ovp_id}:{ser}",
                    ):
                        inserted += 1
        if inserted:
            con.commit()
    finally:
        con.close()
    return inserted


def query_history(
    db_path: Path | str,
    *,
    serial: Optional[str] = None,
    location: Optional[str] = None,
    stage: Optional[str] = None,
    limit: int = 200,
    auto_backfill: bool = True,
) -> list[dict[str, Any]]:
    """`drum_history` 이력을 시간순(또는 역순 제한)으로 조회합니다."""
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return []
    con = sqlite3.connect(path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        has_table = con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='drum_history'"
        ).fetchone()
        if not has_table:
            if not auto_backfill:
                return []
            con.close()
            backfill_from_existing_db(path)
            con = sqlite3.connect(path, timeout=5)
            con.row_factory = sqlite3.Row
            has_table = con.execute(
                "SELECT 1 FROM sqlite_master WHERE type='table' AND name='drum_history'"
            ).fetchone()
            if not has_table:
                return []
        elif auto_backfill:
            cnt = con.execute("SELECT COUNT(*) FROM drum_history").fetchone()[0]
            if cnt == 0:
                con.close()
                backfill_from_existing_db(path)
                con = sqlite3.connect(path, timeout=5)
                con.row_factory = sqlite3.Row

        clauses: list[str] = []
        params: list[Any] = []
        if serial:
            clauses.append("serial = ?")
            params.append(str(serial).strip())
        if location:
            clauses.append("UPPER(location) = UPPER(?)")
            params.append(str(location).strip())
        if stage:
            clauses.append("UPPER(stage) = UPPER(?)")
            params.append(str(stage).strip())
        where = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        sql = f"""
            SELECT id, occurred_at, serial, stage, source, level, location,
                   container, dose_msvh, label_status, defect, route, detail_json
            FROM drum_history
            {where}
            ORDER BY occurred_at ASC, id ASC
            LIMIT ?
        """
        params.append(max(1, min(int(limit), 2000)))
        out: list[dict[str, Any]] = []
        for row in con.execute(sql, params):
            item = dict(row)
            try:
                item["detail"] = json.loads(item.pop("detail_json") or "{}")
            except Exception:
                item["detail"] = {}
            out.append(item)
        return out
    finally:
        con.close()


def record_disposal(
    con: sqlite3.Connection,
    *,
    serial: str,
    reason: str = "RETENTION_CLEARANCE",
    location: Optional[str] = None,
    container: Optional[str] = None,
    run_id: str = "default",
    occurred_at: Optional[str] = None,
    detail: Optional[dict[str, Any]] = None,
) -> int:
    """보관 기간 경과 및 폐기 조건 충족 드럼을 `drum_history` 에 `DISPOSED` 로 기록합니다."""
    ts = occurred_at or datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    ser = str(serial).strip()
    event_key = f"DISPOSED|{run_id}|{ser}|{ts}"
    cur = con.execute(
        """
        INSERT OR IGNORE INTO drum_history(
            occurred_at, serial, stage, source, location, container,
            defect, detail_json, event_key, run_id, robot_id
        ) VALUES (?, ?, 'DISPOSED', 'storage_retention', ?, ?, ?, ?, ?, ?, 'storage_retention')
        """,
        (
            ts,
            ser,
            location,
            container,
            str(reason),
            json.dumps(detail or {}, ensure_ascii=False),
            event_key,
            str(run_id or "default"),
        ),
    )
    return int(cur.lastrowid or 0)


def query_disposed_serials(db_path: Path | str) -> set[str]:
    """`drum_history` 에서 `DISPOSED` 처리된 드럼 시리얼 집합을 조회합니다."""
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return set()
    con = sqlite3.connect(path, timeout=5)
    try:
        has_table = con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='drum_history'"
        ).fetchone()
        if not has_table:
            return set()
        rows = con.execute(
            "SELECT DISTINCT serial FROM drum_history WHERE UPPER(stage) = 'DISPOSED'"
        ).fetchall()
        return {str(r[0]).strip() for r in rows if r and r[0]}
    finally:
        con.close()


def record_telemetry(
    con: sqlite3.Connection,
    *,
    serial: str,
    stage: str,
    robot_id: str,
    metric_name: str,
    metric_value: float,
    unit: str = "",
    threshold_min: Optional[float] = None,
    threshold_max: Optional[float] = None,
    anomaly_flag: Optional[bool] = None,
    run_id: str = "default",
    occurred_at: Optional[str] = None,
    ground_truth_cause: Optional[str] = None,
    detail: Optional[dict[str, Any]] = None,
) -> int:
    """전 공정(반입·ARM·지게차·순찰) 센서/작업 텔레메트리를 `process_telemetry` 에 기록합니다."""
    val = float(metric_value)
    if anomaly_flag is None:
        is_anom = False
        if threshold_min is not None and val < float(threshold_min):
            is_anom = True
        if threshold_max is not None and val > float(threshold_max):
            is_anom = True
    else:
        is_anom = bool(anomaly_flag)

    ts = occurred_at or datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    gt = str(ground_truth_cause).strip() if ground_truth_cause else None
    cur = con.execute(
        """
        INSERT INTO process_telemetry(
            run_id, occurred_at, serial, stage, robot_id,
            metric_name, metric_value, unit, threshold_min, threshold_max,
            anomaly_flag, ground_truth_cause, detail_json
        ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """,
        (
            str(run_id or "default"),
            ts,
            str(serial).strip(),
            str(stage).strip().upper(),
            str(robot_id).strip(),
            str(metric_name).strip(),
            val,
            str(unit or ""),
            threshold_min,
            threshold_max,
            1 if is_anom else 0,
            gt,
            json.dumps(detail or {}, ensure_ascii=False),
        ),
    )
    return int(cur.lastrowid or 0)


def query_telemetry(
    db_path: Path | str,
    *,
    serial: Optional[str] = None,
    run_id: Optional[str] = None,
    stage: Optional[str] = None,
    robot_id: Optional[str] = None,
    anomalies_only: bool = False,
    limit: int = 500,
) -> list[dict[str, Any]]:
    """`process_telemetry` 전 공정 센서/작업 로그를 시간순으로 조회합니다."""
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return []
    con = sqlite3.connect(path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        has_table = con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='process_telemetry'"
        ).fetchone()
        if not has_table:
            return []
        clauses: list[str] = []
        params: list[Any] = []
        if serial:
            clauses.append("serial = ?")
            params.append(str(serial).strip())
        if run_id:
            clauses.append("run_id = ?")
            params.append(str(run_id).strip())
        if stage:
            clauses.append("UPPER(stage) = UPPER(?)")
            params.append(str(stage).strip())
        if robot_id:
            clauses.append("robot_id = ?")
            params.append(str(robot_id).strip())
        if anomalies_only:
            clauses.append("anomaly_flag = 1")
        where = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        sql = f"""
            SELECT id, run_id, occurred_at, serial, stage, robot_id,
                   metric_name, metric_value, unit, threshold_min, threshold_max,
                   anomaly_flag, ground_truth_cause, detail_json
            FROM process_telemetry
            {where}
            ORDER BY occurred_at ASC, id ASC
            LIMIT ?
        """
        params.append(max(1, min(int(limit), 2000)))
        out: list[dict[str, Any]] = []
        for row in con.execute(sql, params):
            item = dict(row)
            item["anomaly"] = bool(item.pop("anomaly_flag"))
            try:
                item["detail"] = json.loads(item.pop("detail_json") or "{}")
            except Exception:
                item["detail"] = {}
            out.append(item)
        return out
    finally:
        con.close()


def record_disposal(
    con: sqlite3.Connection,
    *,
    serial: str,
    reason: str = "RETENTION_CLEARANCE",
    location: Optional[str] = None,
    container: Optional[str] = None,
    run_id: str = "default",
    occurred_at: Optional[str] = None,
    detail: Optional[dict[str, Any]] = None,
) -> int:
    """보관 기간 경과 및 폐기 조건 충족 드럼을 `drum_history` 에 `DISPOSED` 로 기록합니다."""
    ts = occurred_at or datetime.now().strftime("%Y-%m-%d %H:%M:%S")
    ser = str(serial).strip()
    event_key = f"DISPOSED|{run_id}|{ser}|{ts}"
    cur = con.execute(
        """
        INSERT OR IGNORE INTO drum_history(
            occurred_at, serial, stage, source, location, container,
            defect, detail_json, event_key, run_id, robot_id
        ) VALUES (?, ?, 'DISPOSED', 'storage_retention', ?, ?, ?, ?, ?, ?, 'storage_retention')
        """,
        (
            ts,
            ser,
            location,
            container,
            str(reason),
            json.dumps(detail or {}, ensure_ascii=False),
            event_key,
            str(run_id or "default"),
        ),
    )
    return int(cur.lastrowid or 0)


def query_disposed_serials(db_path: Path | str) -> set[str]:
    """`drum_history` 에서 `DISPOSED` 처리된 드럼 시리얼 집합을 조회합니다."""
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return set()
    con = sqlite3.connect(path, timeout=5)
    try:
        has_table = con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='drum_history'"
        ).fetchone()
        if not has_table:
            return set()
        rows = con.execute(
            "SELECT DISTINCT serial FROM drum_history WHERE UPPER(stage) = 'DISPOSED'"
        ).fetchall()
        return {str(r[0]).strip() for r in rows if r and r[0]}
    finally:
        con.close()
