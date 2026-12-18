"""반입 라인 ROS 2 토픽을 구독해 SQLite DB(`drums.db`)에 기록하는 노드.

`origin/namhj`의 `db_node3.py`(커밋 df689d4) 로직을 기반으로, ROS 2 패키지 표준 구조와
순수 Python 단위 테스트가 가능하도록 저장소 계층(`DrumDbStore`)과 ROS 노드(`DbNode`)를 분리했습니다.
`schema.sql` 원본을 수령해 `sqlite3 <db_path> < schema.sql`로 초기화한 DB를 사용합니다.
"""

from __future__ import annotations

import csv
from datetime import datetime
import logging
import os
from pathlib import Path
import re
import sqlite3
from typing import Callable, Optional

from .history_store import clear_history, ensure_history_schema, infer_defect, record_history

LEVELS = ("intermediate", "low")
RESULTS = ("PASS", "MISMATCH", "UNREGISTERED", "CODE_CONFLICT", "RETAKE")
REQUIRED_TABLES = ("pallets", "overpacks", "drums", "inspections")
REQUIRED_VIEWS = ("drum_location",)
CLEAR_ON_START = True

# CSV 의 오버팩에는 안에 든 드럼 정보가 없어서 namhj 구현에서 정한 기본값 (CSV serial 칸 = 자리 이름)
DEMO_OVERPACKS = {
    "Q2_1": {"serial": "2026900001", "level": "intermediate", "reason": "damaged"},
    "Q2_2": {"serial": "2026900002", "level": "low", "reason": "high_dose"},
}


def default_config_dir() -> Path:
    """소스 트리 또는 colcon share 디렉토리에서 config 경로를 찾습니다."""
    source_cfg = Path(__file__).resolve().parents[1] / "config"
    if source_cfg.is_dir():
        return source_cfg
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("nuclear_dashboard")) / "config"
        if share_cfg.is_dir():
            return share_cfg
    except Exception:
        pass
    return source_cfg


def default_storage_csv() -> Path:
    return default_config_dir() / "patrol_demo_storage_drums.csv"


def default_schema_sql() -> Path:
    return default_config_dir() / "schema.sql"


def init_db(db_path: Path | str, schema_sql: Optional[Path | str] = None) -> Path:
    """`schema.sql`을 적용해 `drums.db` 테이블·트리거·뷰를 생성합니다."""
    db_path = Path(db_path)
    schema_path = Path(schema_sql) if schema_sql is not None else default_schema_sql()
    if not schema_path.is_file():
        raise FileNotFoundError(f"schema.sql을 찾을 수 없습니다: {schema_path}")
    db_path.parent.mkdir(parents=True, exist_ok=True)
    sql = schema_path.read_text(encoding="utf-8")
    # namhj 원본(6fd2022)은 실제 DB 의 .schema 덤프라 SQLite 내부 표 sqlite_sequence 생성문이 들어 있음 (직접 만들 수 없어 건너뜀)
    sql = re.sub(r"CREATE TABLE sqlite_sequence\s*\([^)]*\);", "", sql)
    con = sqlite3.connect(db_path, timeout=5)
    try:
        con.executescript(sql)
        con.commit()
    finally:
        con.close()
    return db_path


def default_db_path() -> Path:
    env = os.environ.get("NUCLEAR_DRUMS_DB", "").strip()
    if env:
        return Path(env).expanduser()
    return Path.cwd() / "drums.db"


def check_schema_ready(db_path: Path) -> tuple[bool, list[str]]:
    """`drums.db`가 팀원 원본 `schema.sql`로 초기화되었는지 검사합니다."""
    db_path = Path(db_path)
    if not db_path.is_file() or db_path.stat().st_size == 0:
        return False, [*REQUIRED_TABLES, *REQUIRED_VIEWS]
    con = sqlite3.connect(db_path, timeout=5)
    try:
        tables = {
            row[0]
            for row in con.execute("SELECT name FROM sqlite_master WHERE type='table'")
        }
        views = {
            row[0]
            for row in con.execute("SELECT name FROM sqlite_master WHERE type='view'")
        }
    finally:
        con.close()
    missing = [t for t in REQUIRED_TABLES if t not in tables]
    missing.extend(v for v in REQUIRED_VIEWS if v not in views)
    return not missing, missing


class DrumDbStore:
    """`drums.db` 쓰기 로직 (순수 sqlite3/csv, `rclpy` 비의존)."""

    def __init__(
        self,
        db_path: Path | str,
        storage_csv: Optional[Path | str] = None,
        clear_on_start: bool = CLEAR_ON_START,
        auto_init: bool = True,
        schema_sql: Optional[Path | str] = None,
        log_info: Optional[Callable[[str], None]] = None,
        log_warn: Optional[Callable[[str], None]] = None,
        now_fn: Callable[[], datetime] = datetime.now,
    ):
        self.db_path = Path(db_path)
        self.storage_csv = Path(storage_csv) if storage_csv is not None else default_storage_csv()
        self._info = log_info or logging.getLogger(__name__).info
        self._warn = log_warn or logging.getLogger(__name__).warning
        self._now = now_fn

        ready, missing = check_schema_ready(self.db_path)
        if not ready and auto_init:
            schema_path = Path(schema_sql) if schema_sql is not None else default_schema_sql()
            if schema_path.is_file():
                init_db(self.db_path, schema_path)
                self._info(f"[스키마 초기화] {schema_path} → {self.db_path}")
                ready, missing = check_schema_ready(self.db_path)
        if not ready:
            raise RuntimeError(
                f"drums.db가 schema.sql로 초기화되지 않았습니다 ({self.db_path}, 누락: {', '.join(missing)}). "
                f"`sqlite3 {self.db_path} < {default_schema_sql()}`로 먼저 생성하세요."
            )

        self.con = sqlite3.connect(self.db_path, timeout=5)
        self.con.execute("PRAGMA foreign_keys = ON")
        ensure_history_schema(self.con)
        self.labels: dict[tuple[int, int], object] = {}
        # 반입 목록 (/intake/sim/manifest: 일련번호 -> 라벨 종류). 라벨을 못 읽은 드럼도 drums 표에 올려
        # 뒤의 팔레트 · 오버팩 · 보관 위치 기록이 끊기지 않게 합니다 (검사 기록의 판정은 RETAKE 그대로)
        self.manifest: dict[str, str] = {}
        self.session: Optional[int] = None
        if clear_on_start:
            self.clear_tables("노드 시작")

    def close(self) -> None:
        self.con.close()

    def check_session(self, session: int) -> None:
        if self.session is not None and session != self.session:
            self.clear_tables(f"재생 번호 {self.session} → {session}")
        self.session = session

    def clear_tables(self, why: str) -> None:
        for table in ("inspections", "drums", "pallets", "overpacks"):
            self.con.execute(f"DELETE FROM {table}")
        clear_history(self.con)
        has_seq = self.con.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='sqlite_sequence'"
        ).fetchone()
        if has_seq:
            self.con.execute("DELETE FROM sqlite_sequence")
        self.con.commit()
        self.labels.clear()
        self._info(f"[DB 비움] {why}")
        self.seed_storage()

    def _next_pallet_serial(self) -> str:
        rows = self.con.execute("SELECT pallet FROM pallets WHERE pallet LIKE 'PLT-2026%'").fetchall()
        max_seq = 0
        for (pid,) in rows:
            try:
                num = int(str(pid).split("PLT-2026", 1)[1])
                if num > max_seq:
                    max_seq = num
            except (IndexError, ValueError):
                continue
        return f"PLT-2026{max_seq + 1:03d}"

    def seed_storage(self) -> None:
        if not self.storage_csv.is_file():
            self._warn(f"보관소 CSV 가 없어서 건너뜀: {self.storage_csv}")
            return
        today = self._now().strftime("%Y-%m-%d")
        pallets: dict[tuple[str, int, str], str] = {}
        n_drums = n_overpacks = 0
        with self.storage_csv.open(encoding="utf-8-sig") as f:
            for r in csv.DictReader(f):
                slot = int(r["slot_index"]) + 1  # 0,1,2,3 → 1,2,3,4
                location = f"{r['zone']}-{slot}"  # 예: A-1

                if r["container_type"] == "200L_DRUM":
                    key = (r["zone"], slot, str(r["tier"]))
                    pallet = pallets.get(key)
                    if pallet is None:
                        pallet = self._next_pallet_serial()
                        self.con.execute(
                            "INSERT INTO pallets (pallet, level, location, time) VALUES (?, ?, ?, ?)",
                            (pallet, r["label_level"], location, today),
                        )
                        pallets[key] = pallet
                    self.con.execute(
                        "INSERT INTO drums (serial, level, date, radrate, pallet) VALUES (?, ?, ?, ?, ?)",
                        (r["serial"], r["label_level"], today, float(r["surface_dose_msvh"]), pallet),
                    )
                    record_history(
                        self.con,
                        serial=r["serial"],
                        stage="STORAGE_SEED",
                        source="storage_csv",
                        occurred_at=today,
                        level=r["label_level"],
                        location=location,
                        container=f"pallet:{pallet}",
                        dose_msvh=float(r["surface_dose_msvh"]),
                        detail={"tier": int(r["tier"])},
                    )
                    n_drums += 1

                elif r["container_type"] == "320L_OVERPACK":
                    info = DEMO_OVERPACKS.get(r["serial"])
                    if info is None:
                        self._warn(f"정해 둔 값이 없는 오버팩 건너뜀: {r['serial']}")
                        continue
                    cur = self.con.execute(
                        "INSERT INTO overpacks (reason, time, location) VALUES (?, ?, ?)",
                        (info["reason"], today, location),
                    )
                    self.con.execute(
                        "INSERT INTO drums (serial, level, date, radrate, overpack) VALUES (?, ?, ?, ?, ?)",
                        (info["serial"], info["level"], today, float(r["surface_dose_msvh"]), cur.lastrowid),
                    )
                    record_history(
                        self.con,
                        serial=info["serial"],
                        stage="STORAGE_SEED",
                        source="storage_csv",
                        occurred_at=today,
                        level=info["level"],
                        location=location,
                        container=f"overpack:{cur.lastrowid}",
                        dose_msvh=float(r["surface_dose_msvh"]),
                        defect=info["reason"],
                    )
                    n_overpacks += 1
        self.con.commit()
        self._info(f"[보관소 채움] 드럼 {n_drums}개 (팔레트 {len(pallets)}개), 오버팩 {n_overpacks}개")

    def on_manifest(self, msg) -> None:
        import json
        try:
            rows = json.loads(getattr(msg, "data", "") or "{}").get("rows") or []
            table = {str(serial): str(label) for serial, label in rows}
        except Exception as exc:
            self._warn(f"[반입 목록] 읽지 못함: {exc}")
            return
        self.manifest.update(table)
        self._info(f"[반입 목록] {len(table)}개")

    def on_verdict(self, msg) -> None:
        self.check_session(msg.session)
        if msg.stage != "gate":
            return
        self.labels[(msg.session, msg.drum_index)] = msg
        self._info(
            f"[판정 기억] 드럼 {msg.drum_index}: {msg.label_status} {msg.label_kind} {msg.label_serial}"
        )

    def on_status(self, msg) -> None:
        self.check_session(msg.session)
        if msg.stage == "gated":
            self.record_gated(msg)
        elif msg.stage == "packed":
            self.record_packed(msg)
        elif msg.stage == "palletized":
            self.record_palletized(msg)
        elif msg.stage in ("decon", "decon_done", "sealed"):
            record_history(
                self.con,
                serial=str(getattr(msg, "serial", "") or ""),
                stage=str(msg.stage).upper(),
                source="conveyor_status",
                occurred_at=self._now().strftime("%Y-%m-%d %H:%M:%S"),
                dose_msvh=getattr(msg, "dose_measured_msvh", None),
                route=getattr(msg, "route", None),
                detail={"reasons": list(getattr(msg, "reasons", ()) or ())},
                commit=True,
            )

    def record_gated(self, msg) -> None:
        now = self._now().strftime("%Y-%m-%d %H:%M:%S")
        v = self.labels.pop((msg.session, msg.drum_index), None)

        if v is not None:
            result = v.label_status if v.label_status in RESULTS else "RETAKE"
            kind = v.label_kind
            read_serial = v.label_serial or None
            defect = "damaged" if any(v.appearance_flags) else "none"
        else:
            result, kind, read_serial, defect = "RETAKE", "", None, None
            self._warn(f"드럼 {msg.drum_index}: cam1 판정을 못 받음")

        level = kind if kind in LEVELS else self.manifest.get(msg.serial)
        if level in LEVELS and kind not in LEVELS:
            self._warn(f"드럼 {msg.serial}: 라벨을 읽지 못해 반입 목록의 준위 {level} 로 등록")
        if level in LEVELS:
            try:
                self.con.execute(
                    "INSERT INTO drums (serial, level, date, radrate) VALUES (?, ?, ?, ?)",
                    (msg.serial, level, now[:10], round(float(msg.dose_measured_msvh), 3)),
                )
            except sqlite3.IntegrityError as e:
                self._warn(f"드럼 {msg.serial} 등록 안 됨: {e}")

        self.con.execute(
            "INSERT INTO inspections (time, serial, level, result, defect, route) VALUES (?, ?, ?, ?, ?, ?)",
            (now, read_serial or msg.serial or None, kind or None, result, defect, msg.route or None),
        )
        inferred_defect = infer_defect(
            getattr(v, "appearance_flags", None) if v is not None else None,
            getattr(msg, "reasons", None),
            msg.route,
        )
        record_history(
            self.con,
            serial=str(read_serial or msg.serial or ""),
            stage="INTAKE_GATED",
            source="intake_gate",
            occurred_at=now,
            level=level or kind or None,
            dose_msvh=float(msg.dose_measured_msvh),
            label_status=result,
            defect=inferred_defect,
            route=msg.route or None,
            detail={
                "drum_index": getattr(msg, "drum_index", None),
                "reasons": list(getattr(msg, "reasons", ()) or ()),
                "raw_defect": defect,
            },
        )
        self.con.commit()
        self._info(
            f"[기록] {msg.serial}: 판정 {result}, 경로 {msg.route}, 선량 {msg.dose_measured_msvh:.2f}"
        )

    def record_packed(self, msg) -> None:
        existing = self.con.execute(
            "SELECT overpack FROM drums WHERE serial = ?", (msg.serial,)
        ).fetchone()
        if existing is not None and existing[0] is not None:
            return
        text = " ".join(msg.reasons)
        if "외형 이상" in text:
            reason = "damaged"
        elif "오염" in text:
            reason = "contaminated"
        elif "선량" in text:
            reason = "high_dose"
        else:
            reason = "damaged"

        cur = self.con.execute("INSERT INTO overpacks (reason) VALUES (?)", (reason,))
        num = cur.lastrowid

        cur = self.con.execute("UPDATE drums SET overpack = ? WHERE serial = ?", (num, msg.serial))
        record_history(
            self.con,
            serial=str(msg.serial),
            stage="OVERPACKED",
            source="arm2_repack",
            occurred_at=self._now().strftime("%Y-%m-%d %H:%M:%S"),
            container=f"overpack:{num}",
            defect=reason,
            detail={"reasons": list(getattr(msg, "reasons", ()) or ())},
        )
        self.con.commit()

        if cur.rowcount == 0:
            self._warn(f"[오버팩 {num}] {msg.serial}: drums 표에 없는 드럼이라 연결 못 함")
        else:
            self._info(f"[오버팩 {num}] {msg.serial} 담음 (이유 {reason})")

    def record_palletized(self, msg) -> None:
        row = self.con.execute("SELECT level FROM drums WHERE serial = ?", (msg.serial,)).fetchone()
        if row is None:
            self._warn(f"[팔레트] {msg.serial}: drums 표에 없는 드럼이라 팔레트에 못 담음")
            return
        level = row[0]

        row = self.con.execute(
            "SELECT pallet FROM pallets WHERE level = ? AND location IS NULL ORDER BY rowid DESC LIMIT 1",
            (level,),
        ).fetchone()

        count = 4
        if row is not None:
            pallet = row[0]
            count = self.con.execute("SELECT COUNT(*) FROM drums WHERE pallet = ?", (pallet,)).fetchone()[0]

        if count >= 4:
            pallet = self._next_pallet_serial()
            now = self._now().strftime("%Y-%m-%d %H:%M:%S")
            self.con.execute(
                "INSERT INTO pallets (pallet, level, time) VALUES (?, ?, ?)", (pallet, level, now)
            )
            self._info(f"[새 팔레트] {pallet} ({level})")

        self.con.execute("UPDATE drums SET pallet = ? WHERE serial = ?", (pallet, msg.serial))
        record_history(
            self.con,
            serial=str(msg.serial),
            stage="PALLETIZED",
            source="arm1_palletizer",
            occurred_at=self._now().strftime("%Y-%m-%d %H:%M:%S"),
            level=level,
            container=f"pallet:{pallet}",
        )
        self.con.commit()
        self._info(f"[팔레트] {msg.serial} → {pallet}")

    def on_forklift_storage(self, msg) -> None:
        import json
        try:
            payload = json.loads(getattr(msg, "data", "") or "{}")
        except Exception as exc:
            self._warn(f"[보관소 연동] JSON 파싱 실패: {exc}")
            return
        if isinstance(payload, dict):
            self.apply_forklift_storage(payload)

    DISPOSED_LOCATION = "폐기 완료"

    def apply_forklift_storage(self, payload: dict) -> int:
        """/intake/sim/forklift/storage 장부를 받아 pallets/overpacks.location 을 갱신한다 (만재 반출분은 '폐기 완료')."""
        pallets_in = payload.get("pallets") or []
        cleared_in = payload.get("cleared") or []
        if (not isinstance(pallets_in, list) or not pallets_in) and (not isinstance(cleared_in, list) or not cleared_in):
            return 0
        now = self._now().strftime("%Y-%m-%d %H:%M:%S")
        updated = 0
        for p in (pallets_in if isinstance(pallets_in, list) else ()):
            if not isinstance(p, dict):
                continue
            zone = str(p.get("zone") or "").upper()
            if not zone:
                continue
            loc_raw = str(p.get("location") or "").strip()
            if loc_raw:
                location = loc_raw
            else:
                slot_raw = p.get("slot") if p.get("slot") is not None else p.get("slot_index", 0)
                slot = int(slot_raw) + 1
                location = f"{zone}-{slot}"
            kind = str(p.get("kind") or "").lower()
            if kind != "overpack" and not zone.startswith("Q") and location.count("-") == 1:
                level_idx = int(p.get("level") or 0) + 1
                location = f"{location}-{level_idx}"
            drum_serials = [
                str(d["serial"]) for d in (p.get("drums") or [])
                if isinstance(d, dict) and d.get("serial")
            ]
            if not drum_serials and p.get("serial"):
                drum_serials = [str(p["serial"])]

            if kind == "overpack" or zone.startswith("Q"):
                for ser in drum_serials:
                    row = self.con.execute("SELECT overpack FROM drums WHERE serial = ?", (ser,)).fetchone()
                    if row and row[0] is not None:
                        cur = self.con.execute(
                            "UPDATE overpacks SET location = ?, time = COALESCE(time, ?) WHERE overpack = ? AND (location IS NULL OR location != ?)",
                            (location, now, row[0], location),
                        )
                        if cur.rowcount:
                            updated += cur.rowcount
                            record_history(
                                self.con,
                                serial=ser,
                                stage="STORAGE_STORED",
                                source="forklift_storage",
                                occurred_at=now,
                                location=location,
                                container=f"overpack:{row[0]}",
                            )
                            self._info(f"[보관소 연결] 오버팩 {row[0]} ({ser}) → {location}")
                continue

            if not drum_serials:
                continue
            linked_pallet = None
            for ser in drum_serials:
                row = self.con.execute("SELECT pallet FROM drums WHERE serial = ?", (ser,)).fetchone()
                if row and row[0]:
                    linked_pallet = str(row[0])
                    break
            if linked_pallet is not None:
                cur = self.con.execute(
                    "UPDATE pallets SET location = ?, time = ? WHERE pallet = ? AND (location IS NULL OR location != ?)",
                    (location, now, linked_pallet, location),
                )
                if cur.rowcount:
                    updated += cur.rowcount
                    for ser in drum_serials:
                        record_history(
                            self.con,
                            serial=ser,
                            stage="STORAGE_STORED",
                            source="forklift_storage",
                            occurred_at=now,
                            location=location,
                            container=f"pallet:{linked_pallet}",
                        )
                    self._info(f"[보관소 연결] 팔레트 {linked_pallet} ({len(drum_serials)}드럼) → {location}")
            else:
                # 아직 pallet 이 안 묶인 드럼들이라면 독립 팔레트 일련번호를 만들어 연결
                first_row = self.con.execute("SELECT level FROM drums WHERE serial = ?", (drum_serials[0],)).fetchone()
                if not first_row:
                    continue
                pallet_id = self._next_pallet_serial()
                self.con.execute(
                    "INSERT INTO pallets (pallet, level, location, time) VALUES (?, ?, ?, ?)",
                    (pallet_id, first_row[0], location, now),
                )
                for ser in drum_serials:
                    self.con.execute("UPDATE drums SET pallet = ? WHERE serial = ?", (pallet_id, ser))
                    record_history(
                        self.con,
                        serial=ser,
                        stage="STORAGE_STORED",
                        source="forklift_storage",
                        occurred_at=now,
                        level=first_row[0],
                        location=location,
                        container=f"pallet:{pallet_id}",
                    )
                updated += 1
                self._info(f"[보관소 연결] 팔레트 {pallet_id} ({len(drum_serials)}드럼) → {location}")
        for c in (cleared_in if isinstance(cleared_in, list) else ()):
            if not isinstance(c, dict):
                continue
            disposed = str(c.get("status") or self.DISPOSED_LOCATION).strip() or self.DISPOSED_LOCATION
            zone = str(c.get("zone") or "").upper()
            kind = str(c.get("kind") or "").lower()
            drum_serials = [
                str(d["serial"]) for d in (c.get("drums") or [])
                if isinstance(d, dict) and d.get("serial")
            ]
            if not drum_serials and c.get("serial"):
                drum_serials = [str(c["serial"])]
            if not drum_serials:
                continue
            if kind == "overpack" or zone.startswith("Q"):
                for ser in drum_serials:
                    row = self.con.execute("SELECT overpack FROM drums WHERE serial = ?", (ser,)).fetchone()
                    if row and row[0] is not None:
                        cur = self.con.execute(
                            "UPDATE overpacks SET location = ?, time = ? WHERE overpack = ? AND (location IS NULL OR location != ?)",
                            (disposed, now, row[0], disposed),
                        )
                        if cur.rowcount:
                            updated += cur.rowcount
                            record_history(
                                self.con,
                                serial=ser,
                                stage="DISPOSED",
                                source="forklift_cleared",
                                occurred_at=now,
                                location=disposed,
                                container=f"overpack:{row[0]}",
                            )
                            self._info(f"[폐기 완료] 오버팩 {row[0]} ({ser}) → {disposed}")
                continue
            linked_pallet = None
            for ser in drum_serials:
                row = self.con.execute("SELECT pallet FROM drums WHERE serial = ?", (ser,)).fetchone()
                if row and row[0]:
                    linked_pallet = str(row[0])
                    break
            if linked_pallet is not None:
                cur = self.con.execute(
                    "UPDATE pallets SET location = ?, time = ? WHERE pallet = ? AND (location IS NULL OR location != ?)",
                    (disposed, now, linked_pallet, disposed),
                )
                if cur.rowcount:
                    updated += cur.rowcount
                    for ser in drum_serials:
                        record_history(
                            self.con,
                            serial=ser,
                            stage="DISPOSED",
                            source="forklift_cleared",
                            occurred_at=now,
                            location=disposed,
                            container=f"pallet:{linked_pallet}",
                        )
                    self._info(f"[폐기 완료] 팔레트 {linked_pallet} ({len(drum_serials)}드럼) → {disposed}")
        if updated:
            self.con.commit()
        return updated


def main(args=None) -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from nuclear_interfaces.msg import DrumVerdict, IntakeDrumStatus
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    class DbNode(Node):
        def __init__(self):
            super().__init__("db_node")
            self.declare_parameter("db_path", str(default_db_path()))
            self.declare_parameter("storage_csv", str(default_storage_csv()))
            self.declare_parameter("schema_sql", str(default_schema_sql()))
            self.declare_parameter("clear_on_start", CLEAR_ON_START)
            self.declare_parameter("auto_init", True)

            db_path = Path(str(self.get_parameter("db_path").value)).expanduser()
            storage_csv = Path(str(self.get_parameter("storage_csv").value)).expanduser()
            schema_sql = Path(str(self.get_parameter("schema_sql").value)).expanduser()
            clear_on_start = bool(self.get_parameter("clear_on_start").value)
            auto_init = bool(self.get_parameter("auto_init").value)

            self.store = DrumDbStore(
                db_path=db_path,
                storage_csv=storage_csv,
                clear_on_start=clear_on_start,
                auto_init=auto_init,
                schema_sql=schema_sql,
                log_info=self.get_logger().info,
                log_warn=self.get_logger().warning,
            )
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(DrumVerdict, "/intake/cam1/verdict", self.store.on_verdict, 50)
            self.create_subscription(IntakeDrumStatus, "/intake/conveyor/drum_status", self.store.on_status, 100)
            self.create_subscription(String, "/intake/sim/forklift/storage", self.store.on_forklift_storage, latched_qos)
            self.create_subscription(String, "/intake/sim/manifest", self.store.on_manifest, latched_qos)
            self.get_logger().info(f"DB 노드 시작: {db_path} 에 기록")

        def close(self) -> None:
            self.store.close()

    rclpy.init(args=args)
    node = DbNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
