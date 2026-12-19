"""적재공간 드럼 보관 수명(Retention) 관리 및 DB `DISPOSED` 기록 · 씬 프림 제거 모듈.

- `AGENTS.md` 규칙에 따라 `nuclear_*` 패키지를 import 하지 않고 독립적으로 동작합니다.
- 일정 보관 시간(`retention_sec`)이 경과하고 폐기 가능 조건(`dispose_approved` 또는 저준위 기준 이내)을
  충족한 드럼은 `lifecycle_archive.sqlite` 의 `drum_history` 에 `DISPOSED` 로 기록한 뒤
  USD Stage 에서 드럼 프림을 비활성화(제거)하며, 팔레트 내 드럼이 모두 사라지면 팔레트 프림도 함께 제거합니다.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
import sqlite3
from typing import Any, Dict, List, Optional


@dataclass
class StorageSlotItem:
    serial: str
    drum_prim_path: str
    pallet_prim_path: str = ""
    location: str = ""
    stored_at_sec: float = 0.0
    dose_msvh: float = 0.25
    level: str = "LOW"
    pre_action_tier: str = "NORMAL"
    remediated: bool = False
    dispose_approved: bool = False
    disposed: bool = False


def _deactivate_prim(stage: Any, prim_path: str) -> bool:
    """USD Stage 에서 프림을 안전하게 비활성화(화면을 비롯한 물리에서 제거)합니다."""
    if stage is None or not prim_path:
        return False
    try:
        prim = stage.GetPrimAtPath(prim_path)
        if prim is None or (hasattr(prim, "IsValid") and not prim.IsValid()):
            return False
        if hasattr(prim, "SetActive"):
            prim.SetActive(False)
            return True
    except Exception:
        return False
    return False


def _record_history_sqlite(
    db_path: Path | str,
    *,
    serial: str,
    stage: str,
    reason: str,
    location: str,
    container: str,
    run_id: str,
) -> bool:
    """`lifecycle_archive.sqlite` 의 `drum_history` 에 `REMEDIATED` / `DISPOSED` 이벤트를 기록합니다."""
    path = Path(db_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    ts = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
    stage_u = str(stage).strip().upper()
    event_key = f"{stage_u}|{run_id}|{serial}|{ts}"
    con = sqlite3.connect(path, timeout=5)
    try:
        con.execute("PRAGMA busy_timeout = 5000")
        con.execute(
            """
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
                event_key TEXT UNIQUE,
                run_id TEXT NOT NULL DEFAULT 'default',
                robot_id TEXT
            )
            """
        )
        con.execute(
            """
            INSERT OR IGNORE INTO drum_history(
                occurred_at, serial, stage, source, location, container,
                defect, detail_json, event_key, run_id, robot_id
            ) VALUES (?, ?, ?, 'storage_retention', ?, ?, ?, ?, ?, ?, 'storage_retention')
            """,
            (
                ts,
                serial,
                stage_u,
                location,
                container,
                reason,
                json.dumps({"reason": reason}, ensure_ascii=False),
                event_key,
                run_id,
            ),
        )
        con.commit()
        return True
    finally:
        con.close()


class StorageRetentionManager:
    """적재공간 드럼·팔레트의 사전 처리 전환(`REMEDIATED`)과 보관 수명 경과 폐기(`DISPOSED`)를 관리합니다."""

    def __init__(
        self,
        *,
        retention_sec: float = 180.0,
        remediate_sec: Optional[float] = None,
        allow_clean_clearance: bool = True,
    ) -> None:
        self.retention_sec = max(1.0, float(retention_sec))
        self.remediate_sec = (
            max(0.5, float(remediate_sec))
            if remediate_sec is not None
            else max(1.0, self.retention_sec * 0.5)
        )
        self.allow_clean_clearance = bool(allow_clean_clearance)
        self.items: Dict[str, StorageSlotItem] = {}
        self.disposed_pallets: set[str] = set()

    def register_stored_drum(
        self,
        *,
        serial: str,
        drum_prim_path: str,
        pallet_prim_path: str = "",
        location: str = "",
        stored_at_sec: float = 0.0,
        dose_msvh: float = 0.25,
        level: str = "LOW",
        pre_action_tier: str = "NORMAL",
        dispose_approved: bool = False,
    ) -> None:
        ser = str(serial).strip()
        if not ser:
            return
        self.items[ser] = StorageSlotItem(
            serial=ser,
            drum_prim_path=str(drum_prim_path or ""),
            pallet_prim_path=str(pallet_prim_path or ""),
            location=str(location or ""),
            stored_at_sec=float(stored_at_sec),
            dose_msvh=float(dose_msvh),
            level=str(level or "LOW").upper(),
            pre_action_tier=str(pre_action_tier or "NORMAL").upper(),
            dispose_approved=bool(dispose_approved),
        )

    def mark_disposable(self, serial: str, *, approved: bool = True, dose_msvh: Optional[float] = None) -> None:
        item = self.items.get(str(serial).strip())
        if item is None:
            return
        item.dispose_approved = bool(approved)
        if dose_msvh is not None:
            item.dose_msvh = float(dose_msvh)

    def step_retention(
        self,
        now_sec: float,
        *,
        stage: Any = None,
        archive_db_path: Optional[Path | str] = None,
        run_id: str = "sim",
    ) -> Dict[str, List[str]]:
        """사전 처리가 필요한 드럼은 처리 완료 가정 재적재(`REMEDIATED`) 후, 수명 경과 시 폐기(`DISPOSED`)합니다."""
        remediated_drums: List[str] = []
        disposed_drums: List[str] = []
        disposed_pallets: List[str] = []

        for ser, item in sorted(self.items.items()):
            if item.disposed:
                continue
            elapsed = float(now_sec) - item.stored_at_sec

            # 1) 폐기 전 중간 처리(재포장·재점검·재배치)가 필요한 드럼은 유예 시간 후 처리 완료·재적재 전환
            if (
                not item.remediated
                and not item.dispose_approved
                and item.pre_action_tier in ("OVERPACK_ISOLATE", "RECHECK", "RELOCATE")
                and elapsed >= self.remediate_sec
            ):
                if archive_db_path is not None:
                    _record_history_sqlite(
                        archive_db_path,
                        serial=ser,
                        stage="REMEDIATED",
                        reason=f"PRE_DISPOSAL_{item.pre_action_tier}_COMPLETED",
                        location=item.location,
                        container=item.pallet_prim_path,
                        run_id=run_id,
                    )
                item.remediated = True
                item.pre_action_tier = "NORMAL"
                item.level = "LOW"
                item.dose_msvh = min(item.dose_msvh, 0.30)
                item.stored_at_sec = float(now_sec)
                remediated_drums.append(ser)
                continue

            if elapsed < self.retention_sec:
                continue

            reason: Optional[str] = None
            if item.dispose_approved:
                reason = "DISPOSE_REVIEW_CONFIRMED"
            elif self.allow_clean_clearance and item.level == "LOW" and item.dose_msvh <= 0.50:
                reason = "RETENTION_CLEARANCE"

            if not reason:
                continue

            if archive_db_path is not None:
                _record_history_sqlite(
                    archive_db_path,
                    serial=ser,
                    stage="DISPOSED",
                    reason=reason,
                    location=item.location,
                    container=item.pallet_prim_path,
                    run_id=run_id,
                )
            _deactivate_prim(stage, item.drum_prim_path)
            item.disposed = True
            disposed_drums.append(ser)

        # 팔레트 단위로 소속 드럼이 모두 폐기되었으면 팔레트 프림도 함께 비활성화
        by_pallet: Dict[str, List[StorageSlotItem]] = {}
        for item in self.items.values():
            if item.pallet_prim_path:
                by_pallet.setdefault(item.pallet_prim_path, []).append(item)

        for ppath, members in sorted(by_pallet.items()):
            if ppath in self.disposed_pallets:
                continue
            if members and all(m.disposed for m in members):
                _deactivate_prim(stage, ppath)
                self.disposed_pallets.add(ppath)
                disposed_pallets.append(ppath)

        return {
            "remediated_drums": remediated_drums,
            "disposed_drums": disposed_drums,
            "disposed_pallets": disposed_pallets,
        }
