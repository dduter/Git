"""`nuclear_dashboard.db_node` (`DrumDbStore`) 및 `config/schema.sql` 단위 테스트."""

from datetime import datetime
from pathlib import Path
import sqlite3
from types import SimpleNamespace

import pytest

from nuclear_dashboard.db_node import (
    DrumDbStore,
    check_schema_ready,
    default_schema_sql,
    default_storage_csv,
    init_db,
)


def init_test_db(path: Path) -> Path:
    return init_db(path, default_schema_sql())


def test_uninitialized_db_rejected_when_auto_init_disabled(tmp_path):
    missing_db = tmp_path / "drums.db"
    ready, missing = check_schema_ready(missing_db)
    assert not ready
    assert "drums" in missing and "drum_location" in missing
    with pytest.raises(RuntimeError, match="schema.sql"):
        DrumDbStore(missing_db, auto_init=False)


def test_auto_init_applies_schema_sql_and_seeds(tmp_path):
    db_path = tmp_path / "auto_drums.db"
    store = DrumDbStore(
        db_path=db_path,
        storage_csv=default_storage_csv(),
        clear_on_start=True,
        auto_init=True,
    )
    try:
        ready, missing = check_schema_ready(db_path)
        assert ready and not missing
        assert store.con.execute("SELECT COUNT(*) FROM drum_location").fetchone()[0] == 22
    finally:
        store.close()


def test_schema_triggers_enforce_capacity_and_level(tmp_path):
    db_path = init_test_db(tmp_path / "triggers.db")
    store = DrumDbStore(db_path=db_path, storage_csv=default_storage_csv(), clear_on_start=True)
    try:
        # 1) 이미 4개가 찬 A-2 팔레트(저준위)에 5번째 드럼 추가 거부
        full_pallet = store.con.execute("SELECT pallet FROM pallets WHERE location='A-2' LIMIT 1").fetchone()[0]
        with pytest.raises(sqlite3.IntegrityError, match="최대 4개"):
            store.con.execute(
                "INSERT INTO drums (serial, level, date, radrate, pallet) "
                "VALUES ('2026199991', 'low', '2026-12-16', 0.25, ?)",
                (full_pallet,),
            )

        # 2) 준위 불일치(저준위 드럼을 중준위 팔레트에 적재) 거부
        store.con.execute(
            "INSERT INTO pallets (pallet, level, location, time) VALUES ('A-3-1', 'intermediate', 'A-3', '2026-12-16')"
        )
        with pytest.raises(sqlite3.IntegrityError, match="준위"):
            store.con.execute(
                "INSERT INTO drums (serial, level, date, radrate, pallet) "
                "VALUES ('2026299992', 'low', '2026-12-16', 0.2, 'A-3-1')"
            )

        # 3) 팔레트와 오버팩에 동시에 담긴 드럼 거부 (namhj 원본 schema.sql 의 CHECK.
        #    원본에는 "오버팩 1개당 드럼 1개" 트리거가 없어 그 검사는 하지 않음)
        op_id = store.con.execute("SELECT overpack FROM overpacks LIMIT 1").fetchone()[0]
        with pytest.raises(sqlite3.IntegrityError, match="CHECK"):
            store.con.execute(
                "INSERT INTO drums (serial, level, date, radrate, pallet, overpack) "
                "VALUES ('2026199993', 'intermediate', '2026-12-16', 1.5, 'A-3-1', ?)",
                (op_id,),
            )
    finally:
        store.close()


def test_seed_storage_and_intake_flow(tmp_path):
    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(
        db_path=db_path,
        storage_csv=default_storage_csv(),
        clear_on_start=True,
        now_fn=lambda: datetime(2026, 12, 16, 18, 0, 0),
    )
    try:
        # 1) 보관소 CSV 시딩 검증 (200L 20개 + 320L 오버팩 2개 = 22개)
        rows = store.con.execute("SELECT * FROM drum_location").fetchall()
        assert len(rows) == 22

        # 2) 반입 cam1 판정 + gated + palletized (4개 채우고 5번째에 새 독립 팔레트 일련번호 PLT-2026007 생성)
        for idx in range(1, 6):
            serial = f"202619000{idx}"
            store.on_verdict(
                SimpleNamespace(
                    session=1,
                    drum_index=idx,
                    stage="gate",
                    label_status="PASS",
                    label_kind="intermediate",
                    label_serial=serial,
                    appearance_flags=[False],
                )
            )
            store.on_status(
                SimpleNamespace(
                    session=1,
                    drum_index=idx,
                    serial=serial,
                    stage="gated",
                    route="straight",
                    reasons=[],
                    dose_measured_msvh=0.85,
                )
            )
            store.on_status(
                SimpleNamespace(
                    session=1,
                    drum_index=idx,
                    serial=serial,
                    stage="palletized",
                    route="straight",
                    reasons=[],
                    dose_measured_msvh=0.85,
                )
            )

        pallets = dict(
            store.con.execute(
                "SELECT serial, pallet FROM drums WHERE serial LIKE '202619000%'"
            ).fetchall()
        )
        assert pallets["2026190001"] == "PLT-2026006"
        assert pallets["2026190004"] == "PLT-2026006"
        assert pallets["2026190005"] == "PLT-2026007"

        # 3) 오버팩 packed
        store.on_verdict(
            SimpleNamespace(
                session=1,
                drum_index=6,
                stage="gate",
                label_status="PASS",
                label_kind="low",
                label_serial="2026290001",
                appearance_flags=[True],
            )
        )
        store.on_status(
            SimpleNamespace(
                session=1,
                drum_index=6,
                serial="2026290001",
                stage="gated",
                route="divert",
                reasons=["외형 이상"],
                dose_measured_msvh=0.4,
            )
        )
        store.on_status(
            SimpleNamespace(
                session=1,
                drum_index=6,
                serial="2026290001",
                stage="packed",
                route="divert",
                reasons=["외형 이상"],
                dose_measured_msvh=0.4,
            )
        )
        # 중복 packed 이벤트(units.filled + arm2.placed)가 와도 overpacks 에 중복 행을 만들지 않음
        store.on_status(
            SimpleNamespace(
                session=1,
                drum_index=6,
                serial="2026290001",
                stage="packed",
                route="divert",
                reasons=["외형 이상"],
                dose_measured_msvh=0.4,
            )
        )
        overpack_row = store.con.execute(
            "SELECT o.reason FROM drums d JOIN overpacks o ON d.overpack = o.overpack WHERE d.serial='2026290001'"
        ).fetchone()
        assert overpack_row == ("damaged",)
        assert store.con.execute("SELECT COUNT(*) FROM overpacks").fetchone()[0] == 3  # 시드 2 + 신규 1

        # 3-b) /intake/sim/forklift/storage 수신 시 팔레트·오버팩 저장공간 위치(location) 연결
        import json as _json
        store.on_forklift_storage(
            SimpleNamespace(
                data=_json.dumps({
                    "pallets": [
                        {
                            "zone": "A",
                            "slot": 2,
                            "level": 0,
                            "kind": "pallet",
                            "drums": [{"serial": "2026190001"}],
                        },
                        {
                            "zone": "Q1",
                            "slot": 0,
                            "level": 0,
                            "kind": "overpack",
                            "drums": [{"serial": "2026290001"}],
                        },
                    ]
                })
            )
        )
        assert store.con.execute("SELECT location FROM pallets WHERE pallet='PLT-2026006'").fetchone()[0] == "A-3-1"
        assert store.con.execute(
            "SELECT o.location FROM drums d JOIN overpacks o ON d.overpack = o.overpack WHERE d.serial='2026290001'"
        ).fetchone()[0] == "Q1-1"

        # 4) 세션 변경 시 DB 비우고 보관소 22개만 재시딩
        store.on_verdict(
            SimpleNamespace(
                session=2,
                drum_index=1,
                stage="gate",
                label_status="PASS",
                label_kind="low",
                label_serial="2026290099",
                appearance_flags=[False],
            )
        )
        assert store.con.execute("SELECT COUNT(*) FROM drums").fetchone()[0] == 22
        assert store.con.execute("SELECT COUNT(*) FROM inspections").fetchone()[0] == 0
    finally:
        store.close()


def test_unread_label_registers_drum_from_manifest(tmp_path):
    """라벨을 못 읽은 드럼 (RETAKE, 판정 없음) 도 반입 목록 준위로 drums 에 올라가 팔레트 연결이 끊기지 않음."""
    import json

    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(db_path=db_path, storage_csv=default_storage_csv(), clear_on_start=True,
                        now_fn=lambda: datetime(2026, 12, 17, 18, 0, 0))
    try:
        store.on_manifest(SimpleNamespace(data=json.dumps({"window": 0, "rows": [["2026000001", "low"],
                                                                                 ["2026000002", "intermediate"]]})))
        store.on_verdict(SimpleNamespace(session=1, drum_index=1, stage="gate", label_status="RETAKE", label_kind="",
                                         label_serial="", appearance_flags=[False]))
        for idx, serial in ((1, "2026000001"), (2, "2026000002")):      # 2 는 cam1 판정 자체가 없음
            for stage in ("gated", "palletized"):
                store.on_status(SimpleNamespace(session=1, drum_index=idx, serial=serial, stage=stage,
                                                route="straight", reasons=[], dose_measured_msvh=0.3))
        rows = dict(store.con.execute(
            "SELECT d.serial, d.level || ':' || COALESCE(d.pallet, '') FROM drums d WHERE serial LIKE '20260000%'"))
        assert rows["2026000001"].startswith("low:PLT-") and rows["2026000002"].startswith("intermediate:PLT-")
        results = [r[0] for r in store.con.execute("SELECT result FROM inspections ORDER BY id")]
        assert results == ["RETAKE", "RETAKE"]                         # 검사 기록은 못 읽은 그대로
    finally:
        store.close()


def test_apply_forklift_storage_uses_explicit_location(tmp_path):
    db_path = init_test_db(tmp_path / "drums.db")
    store = DrumDbStore(db_path=db_path, storage_csv=default_storage_csv(), clear_on_start=True,
                        now_fn=lambda: datetime(2026, 12, 17, 18, 0, 0))
    try:
        store.on_verdict(SimpleNamespace(session=1, drum_index=1, stage="gate", label_status="PASS", label_kind="low",
                                         label_serial="2026000010", appearance_flags=[False]))
        for st in ("gated", "palletized"):
            store.on_status(SimpleNamespace(session=1, drum_index=1, serial="2026000010", stage=st,
                                            route="straight", reasons=[], dose_measured_msvh=0.2))
        n = store.apply_forklift_storage({
            "pallets": [{
                "zone": "A", "slot": 0, "location": "A-3", "level": 0, "kind": "pallet",
                "drums": [{"serial": "2026000010", "dx": 0.0, "dy": 0.0}],
            }],
        })
        assert n == 1
        loc = store.con.execute(
            "SELECT p.location FROM pallets p JOIN drums d ON d.pallet = p.pallet WHERE d.serial = '2026000010'"
        ).fetchone()[0]
        assert loc == "A-3-1"
        n_tier2 = store.apply_forklift_storage({
            "pallets": [{
                "zone": "A", "slot": 0, "location": "A-3", "level": 1, "kind": "pallet",
                "drums": [{"serial": "2026000010", "dx": 0.0, "dy": 0.0}],
            }],
        })
        assert n_tier2 == 1
        loc2 = store.con.execute(
            "SELECT p.location FROM pallets p JOIN drums d ON d.pallet = p.pallet WHERE d.serial = '2026000010'"
        ).fetchone()[0]
        assert loc2 == "A-3-2"
        # 만재 교체(FIFO)로 치워진 팔레트·오버팩은 DB에서 '폐기 완료' 로 갱신
        store.on_verdict(SimpleNamespace(session=1, drum_index=2, stage="gate", label_status="PASS", label_kind="low",
                                         label_serial="2026000011", appearance_flags=[True]))
        for st in ("gated", "packed"):
            store.on_status(SimpleNamespace(session=1, drum_index=2, serial="2026000011", stage=st,
                                            route="divert", reasons=["damaged"], dose_measured_msvh=0.4))
        store.apply_forklift_storage({
            "pallets": [{
                "zone": "Q1", "slot": 0, "location": "Q1-1", "level": 0, "kind": "overpack",
                "drums": [{"serial": "2026000011", "dx": 0.0, "dy": 0.0}],
            }],
        })
        n_clear = store.apply_forklift_storage({
            "pallets": [],
            "cleared": [
                {"zone": "A", "location": "A-3", "kind": "pallet", "status": "폐기 완료",
                 "drums": [{"serial": "2026000010", "dx": 0.0, "dy": 0.0}]},
                {"zone": "Q1", "location": "Q1-1", "kind": "overpack", "status": "폐기 완료",
                 "drums": [{"serial": "2026000011", "dx": 0.0, "dy": 0.0}]},
            ],
        })
        assert n_clear == 2
        p_loc = store.con.execute(
            "SELECT p.location FROM pallets p JOIN drums d ON d.pallet = p.pallet WHERE d.serial = '2026000010'"
        ).fetchone()[0]
        o_loc = store.con.execute(
            "SELECT o.location FROM overpacks o JOIN drums d ON d.overpack = o.overpack WHERE d.serial = '2026000011'"
        ).fetchone()[0]
        assert p_loc == "폐기 완료" and o_loc == "폐기 완료"
    finally:
        store.close()
