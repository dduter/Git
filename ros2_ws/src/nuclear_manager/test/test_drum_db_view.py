"""관제 화면 '드럼 DB 현황' = yaml 사전 적재분 + drums.db (drum_db_view.merge_drum_db)."""
import sqlite3

from nuclear_manager.drum_db_view import merge_drum_db

GRADE_META = {
    "A": ("저준위 (A)", "low_level", 0.50, 0.0),
    "B": ("중준위 (B)", "intermediate_level", 2.0, 0.50),
    "Q2": ("격리 2구역 (320L)", "quarantine_backup", 2.0, 0.0),
}
SCHEMA = """
CREATE TABLE pallets (pallet TEXT PRIMARY KEY, level TEXT, location TEXT, time TEXT);
CREATE TABLE overpacks (overpack INTEGER PRIMARY KEY AUTOINCREMENT, reason TEXT, time TEXT, location TEXT);
CREATE TABLE drums (serial TEXT PRIMARY KEY, level TEXT, date TEXT, radrate REAL, pallet TEXT, overpack INTEGER);
"""


def _base():
    return [
        {"serial": "2026100000", "pallet_serial": "PLT-2026001", "zone": "A", "slot_id": "A-1", "pallet_slot_index": 0,
         "tier": 1, "container_type": "200L_DRUM", "grade": "A", "grade_label": "저준위 (A)", "nominal_dose_msvh": 0.2,
         "dose_limit_msvh": 0.5, "dose_min_msvh": 0.0, "xy": [1.0, 2.0]},
        {"serial": "Q2_1", "pallet_serial": "PLT-2026005", "zone": "Q2", "slot_id": "Q2-1", "pallet_slot_index": 0,
         "tier": 1, "container_type": "320L_OVERPACK", "grade": "Q2", "grade_label": "격리", "nominal_dose_msvh": 0.46,
         "dose_limit_msvh": 2.0, "dose_min_msvh": 0.0, "xy": [3.0, 4.0]},
    ]


def _db(path):
    con = sqlite3.connect(path)
    con.executescript(SCHEMA)
    con.execute("INSERT INTO pallets VALUES ('PLT-2026001', 'low', 'A-1', 'x')")
    con.execute("INSERT INTO drums VALUES ('2026100000', 'low', 'd', 1.25, 'PLT-2026001', NULL)")     # 사전 적재 (시연 고선량)
    con.execute("INSERT INTO overpacks (reason, location) VALUES ('damaged', 'Q2-1')")
    con.execute("INSERT INTO drums VALUES ('2026900001', 'intermediate', 'd', 0.46, NULL, 1)")        # 사전 적재 오버팩
    con.execute("INSERT INTO pallets VALUES ('PLT-2026009', 'intermediate', 'B-2', 'x')")
    con.execute("INSERT INTO drums VALUES ('2026000004', 'intermediate', 'd', 0.91, 'PLT-2026009', NULL)")  # 반입 -> 보관
    con.execute("INSERT INTO pallets VALUES ('PLT-2026010', 'low', NULL, 'x')")
    con.execute("INSERT INTO drums VALUES ('2026000005', 'low', 'd', 0.3, NULL, NULL)")                # 반입 -> 벨트 이송 중
    con.execute("INSERT INTO drums VALUES ('2026000010', 'low', 'd', 0.28, 'PLT-2026010', NULL)")      # 반입 -> 팔레트 적재 대기
    con.execute("INSERT INTO overpacks (reason, location) VALUES ('high_dose', NULL)")
    con.execute("INSERT INTO drums VALUES ('2026000006', 'low', 'd', 2.6, NULL, 2)")                    # 반입 -> 오버팩
    con.commit()
    con.close()


def test_missing_db_keeps_yaml_list(tmp_path):
    base = _base()
    assert merge_drum_db(base, tmp_path / "none.db", GRADE_META) is base
    assert merge_drum_db(base, None, GRADE_META) is base


def test_db_overrides_preloaded_and_adds_live_intake(tmp_path):
    path = tmp_path / "drums.db"
    _db(path)
    rows = {r["serial"]: r for r in merge_drum_db(_base(), path, GRADE_META)}
    assert set(rows) == {"2026100000", "2026900001", "2026000004", "2026000005", "2026000006", "2026000010"}
    pre = rows["2026100000"]
    assert pre["source"] == "db" and pre["nominal_dose_msvh"] == 1.25 and pre["slot_id"] == "A-1"
    q = rows["2026900001"]                                  # yaml 의 Q2_1 자리를 DB 일련번호로
    assert q["source"] == "db" and q["slot_id"] == "Q2-1" and q["xy"] == [3.0, 4.0] and q["pallet_serial"] == "OVP-2026001"
    stored = rows["2026000004"]
    assert stored["source"] == "db_live" and stored["zone"] == "B" and stored["slot_id"] == "B-2"
    assert stored["pallet_serial"] == "PLT-2026009" and stored["dose_min_msvh"] == 0.5
    on_belt = rows["2026000005"]
    assert on_belt["zone"] == "A" and on_belt["slot_id"] == "벨트 이송 중" and on_belt["pallet_slot_index"] < 0
    waiting = rows["2026000010"]
    assert waiting["zone"] == "A" and waiting["slot_id"] == "적재 대기" and waiting["pallet_serial"] == "PLT-2026010"
    packed = rows["2026000006"]
    assert packed["container_type"] == "320L_OVERPACK" and packed["slot_id"] == "오버팩 대기" and packed["pallet_serial"] == "OVP-2026002"


def test_bypassed_high_dose_or_divert_drum_shows_overpack_waiting_before_packing(tmp_path):
    path = tmp_path / "drums_bypass.db"
    con = sqlite3.connect(path)
    con.executescript(SCHEMA + """
CREATE TABLE inspections (id INTEGER PRIMARY KEY AUTOINCREMENT, time TEXT, serial TEXT, level TEXT, result TEXT, defect TEXT, route TEXT);
""")
    # 선량 초과(4.87 mSv/h) 우회: ARM #2 포장 전이라 overpack IS NULL
    con.execute("INSERT INTO drums VALUES ('2026000007', 'low', 'd', 4.87, NULL, NULL)")
    con.execute("INSERT INTO inspections (serial, level, result, defect, route) VALUES ('2026000007', 'low', 'PASS', 'none', 'divert')")
    # 외형 파손(선량 정상 0.4 mSv/h) 우회: route='divert' 로 오버팩 대기
    con.execute("INSERT INTO drums VALUES ('2026000008', 'low', 'd', 0.40, NULL, NULL)")
    con.execute("INSERT INTO inspections (serial, level, result, defect, route) VALUES ('2026000008', 'low', 'PASS', 'damaged', 'divert')")
    # 선량 초과지만 라벨 미판독으로 inspections.serial IS NULL 인 경우: radrate > 2.0 로도 오버팩 대기
    con.execute("INSERT INTO drums VALUES ('2026000009', 'low', 'd', 3.10, NULL, NULL)")
    con.commit()
    con.close()

    rows = {r["serial"]: r for r in merge_drum_db(_base(), path, GRADE_META)}
    for serial in ("2026000007", "2026000008", "2026000009"):
        r = rows[serial]
        assert r["zone"] == "Q" and r["slot_id"] == "오버팩 대기" and r["container_type"] == "320L_OVERPACK"


def test_disposed_pallets_and_overpacks_show_disposed_status(tmp_path):
    path = tmp_path / "drums.db"
    con = sqlite3.connect(path)
    con.executescript(SCHEMA)
    con.execute("INSERT INTO pallets VALUES ('PLT-2026010', 'low', '폐기 완료', '2026-12-17')")
    con.execute("INSERT INTO drums VALUES ('2026000020', 'low', '2026-12-17', 0.25, 'PLT-2026010', NULL)")
    con.execute("INSERT INTO overpacks VALUES (5, 'damaged', '2026-12-17', '폐기 완료')")
    con.execute("INSERT INTO drums VALUES ('2026000021', 'intermediate', '2026-12-17', 3.40, NULL, 5)")
    con.commit()
    con.close()

    rows = {r["serial"]: r for r in merge_drum_db(_base(), path, GRADE_META)}
    r_p = rows["2026000020"]
    assert r_p["zone"] == "A" and r_p["slot_id"] == "폐기 완료" and r_p["pallet_serial"] == "PLT-2026010" and r_p["intake_date"] == "2026-12-17"
    r_o = rows["2026000021"]
    assert r_o["zone"] == "Q" and r_o["slot_id"] == "폐기 완료" and r_o["pallet_serial"] == "OVP-2026005" and r_o["intake_date"] == "2026-12-17"
