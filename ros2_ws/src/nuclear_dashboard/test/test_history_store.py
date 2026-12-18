"""`history_store` (WAL + `drum_history` 이력 누적·백필·결함 추론) 단위 테스트."""

from __future__ import annotations

from datetime import datetime
from pathlib import Path
import shutil
import sqlite3
from types import SimpleNamespace

from nuclear_dashboard.db_node import DrumDbStore
from nuclear_dashboard.history_store import backfill_from_existing_db, infer_defect, query_history


def test_wal_and_full_lifecycle_history(tmp_path):
    db_path = tmp_path / "drums.db"
    now = datetime(2026, 12, 18, 9, 0, 0)
    store = DrumDbStore(db_path=db_path, clear_on_start=True, now_fn=lambda: now)
    try:
        mode = store.con.execute("PRAGMA journal_mode").fetchone()[0]
        assert str(mode).lower() == "wal"

        # 초기 보관소 22건이 STORAGE_SEED 로 누적되어야 함
        seed_hist = query_history(db_path, stage="STORAGE_SEED", auto_backfill=False)
        assert len(seed_hist) == 22

        # 신규 반입 -> 팔레트 적재 -> 지게차 보관소 이송
        store.on_verdict(
            SimpleNamespace(
                session=1,
                stage="gate",
                drum_index=1,
                label_status="PASS",
                label_kind="low",
                label_serial="2026001002",
                appearance_flags=[False],
            )
        )
        store.on_status(
            SimpleNamespace(
                session=1,
                stage="gated",
                drum_index=1,
                serial="2026001002",
                dose_measured_msvh=0.125,
                route="straight",
                reasons=[],
            )
        )
        store.on_status(
            SimpleNamespace(session=1, stage="palletized", drum_index=1, serial="2026001002")
        )
        store.apply_forklift_storage(
            {
                "pallets": [
                    {
                        "zone": "A",
                        "slot": 2,
                        "level": 0,
                        "kind": "pallet",
                        "drums": [{"serial": "2026001002"}],
                    }
                ]
            }
        )

        # 파손 드럼: cam1 appearance_flags 가 비어 있어도 reasons 기반 'damaged' 추론 + 오버팩 + Q1-1
        store.on_verdict(
            SimpleNamespace(
                session=1,
                stage="gate",
                drum_index=2,
                label_status="PASS",
                label_kind="low",
                label_serial="2026001006",
                appearance_flags=[],
            )
        )
        store.on_status(
            SimpleNamespace(
                session=1,
                stage="gated",
                drum_index=2,
                serial="2026001006",
                dose_measured_msvh=0.206,
                route="divert",
                reasons=["외형 이상 검출 (cam1_075, entrance_045)"],
            )
        )
        store.on_status(
            SimpleNamespace(
                session=1,
                stage="packed",
                drum_index=2,
                serial="2026001006",
                reasons=["외형 이상 검출"],
            )
        )
        store.apply_forklift_storage(
            {
                "pallets": [
                    {
                        "zone": "Q1",
                        "slot": 0,
                        "location": "Q1-1",
                        "kind": "overpack",
                        "drums": [{"serial": "2026001006"}],
                    }
                ]
            }
        )
    finally:
        store.close()

    h_ok = query_history(db_path, serial="2026001002", auto_backfill=False)
    assert [e["stage"] for e in h_ok] == ["INTAKE_GATED", "PALLETIZED", "STORAGE_STORED"]
    assert h_ok[0]["dose_msvh"] == 0.125
    assert h_ok[2]["location"] == "A-3-1"

    h_dmg = query_history(db_path, serial="2026001006", auto_backfill=False)
    assert [e["stage"] for e in h_dmg] == ["INTAKE_GATED", "OVERPACKED", "STORAGE_STORED"]
    assert h_dmg[0]["defect"] == "damaged"
    assert h_dmg[2]["location"] == "Q1-1"


def test_infer_defect_cases():
    assert infer_defect([True], [], "divert") == "damaged"
    assert infer_defect([], ["외형 이상 검출 (entrance_045)"], "divert") == "damaged"
    assert infer_defect([], ["표면 오염"], "decon") == "contaminated"
    assert infer_defect([], ["선량 4.87 > 2 mSv/h"], "divert") == "high_dose"
    assert infer_defect([], [], "straight") == "none"


def test_backfill_on_real_intake_sample_if_present(tmp_path):
    sample = (
        Path(__file__).resolve().parents[4]
        / "isaacsim/nova_carter/artifacts/intake_sample_20261218/drums.db"
    )
    if not sample.is_file():
        return
    copy_db = tmp_path / "sample_drums.db"
    shutil.copy2(sample, copy_db)
    added = backfill_from_existing_db(copy_db)
    assert added >= 30
    # idempotent
    assert backfill_from_existing_db(copy_db) == 0

    h_q1 = query_history(copy_db, serial="2026001001")
    stages = [e["stage"] for e in h_q1]
    assert "INTAKE_GATED" in stages and "OVERPACKED" in stages and "STORAGE_STORED" in stages
    assert any(e["location"] == "Q1-1" for e in h_q1)

    con = sqlite3.connect(copy_db)
    try:
        assert str(con.execute("PRAGMA journal_mode").fetchone()[0]).lower() == "wal"
    finally:
        con.close()
