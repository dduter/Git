"""적재공간 보관 수명 경과 폐기(DB DISPOSED 기록 + 드럼/빈 팔레트 프림 제거) 단위 테스트."""

import sqlite3
import sys
from pathlib import Path

FACILITY_DIR = Path(__file__).resolve().parents[1]
SCENE_DIR = FACILITY_DIR.parent
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from facility.storage_disposal import StorageRetentionManager  # noqa: E402


class _FakePrim:
    def __init__(self) -> None:
        self.active = True

    def IsValid(self) -> bool:
        return True

    def SetActive(self, val: bool) -> None:
        self.active = bool(val)


class _FakeStage:
    def __init__(self, paths) -> None:
        self.prims = {p: _FakePrim() for p in paths}

    def GetPrimAtPath(self, path: str):
        return self.prims.get(path)


def test_storage_retention_disposes_drums_and_empty_pallet(tmp_path):
    """보관 시간이 경과하고 폐기 조건을 충족한 드럼은 DB에 DISPOSED 기록되고 팔레트도 함께 사라져야 함."""
    db_path = tmp_path / "lifecycle_archive.sqlite"
    pallet = "/World/Storage/Pallet_A1"
    d1 = f"{pallet}/Drum_0"
    d2 = f"{pallet}/Drum_1"
    stage = _FakeStage([pallet, d1, d2])

    mgr = StorageRetentionManager(retention_sec=60.0)
    mgr.register_stored_drum(
        serial="2026100001",
        drum_prim_path=d1,
        pallet_prim_path=pallet,
        location="A-01-01",
        stored_at_sec=10.0,
        dose_msvh=0.22,
        level="LOW",
    )
    mgr.register_stored_drum(
        serial="2026100002",
        drum_prim_path=d2,
        pallet_prim_path=pallet,
        location="A-01-02",
        stored_at_sec=30.0,
        dose_msvh=2.40,
        level="MID",
        dispose_approved=False,
    )

    # 75초 시점: Drum_0만 60초 경과(LOW 반출 가능) -> Drum_0 제거, 팔레트는 Drum_1 남아있어 유지
    res1 = mgr.step_retention(75.0, stage=stage, archive_db_path=db_path, run_id="test_run")
    assert res1["disposed_drums"] == ["2026100001"]
    assert res1["disposed_pallets"] == []
    assert stage.prims[d1].active is False
    assert stage.prims[d2].active is True
    assert stage.prims[pallet].active is True

    # 100초 시점: Drum_1 은 MID 고선량이므로 approve 전까지는 유지
    res2 = mgr.step_retention(100.0, stage=stage, archive_db_path=db_path, run_id="test_run")
    assert res2["disposed_drums"] == []

    # 폐기 승인 후 스텝: Drum_1 제거 + 팔레트 내 드럼이 모두 사라졌으므로 팔레트도 함께 제거
    mgr.mark_disposable("2026100002", approved=True)
    res3 = mgr.step_retention(101.0, stage=stage, archive_db_path=db_path, run_id="test_run")
    assert res3["disposed_drums"] == ["2026100002"]
    assert res3["disposed_pallets"] == [pallet]
    assert stage.prims[d2].active is False
    assert stage.prims[pallet].active is False

    con = sqlite3.connect(db_path)
    rows = con.execute("SELECT serial, stage, source FROM drum_history ORDER BY id").fetchall()
    con.close()
    assert rows == [
        ("2026100001", "DISPOSED", "storage_retention"),
        ("2026100002", "DISPOSED", "storage_retention"),
    ]


def test_pre_disposal_remediation_then_disposal(tmp_path):
    """폐기 전 중간 처리(OVERPACK_ISOLATE 등)가 필요한 드럼은 처리 완료 가정 재적재 후 최종 폐기되어야 함."""
    db_path = tmp_path / "lifecycle_archive.sqlite"
    pallet = "/World/Storage/Pallet_B2"
    d_iso = f"{pallet}/Drum_0"
    stage = _FakeStage([pallet, d_iso])

    mgr = StorageRetentionManager(retention_sec=60.0, remediate_sec=30.0)
    mgr.register_stored_drum(
        serial="2026100055",
        drum_prim_path=d_iso,
        pallet_prim_path=pallet,
        location="A-02-01",
        stored_at_sec=0.0,
        dose_msvh=0.95,
        level="MID",
        pre_action_tier="OVERPACK_ISOLATE",
    )

    # 35초 시점: 중간 처리 완료 가정 -> REMEDIATED 기록 + LOW/정상 선량으로 재적재
    r1 = mgr.step_retention(35.0, stage=stage, archive_db_path=db_path, run_id="rem_run")
    assert r1["remediated_drums"] == ["2026100055"]
    assert r1["disposed_drums"] == []
    assert stage.prims[d_iso].active is True

    # 재적재 시점(35초)으로부터 60초 경과(96초) -> 최종 DISPOSED + 빈 팔레트 제거
    r2 = mgr.step_retention(96.0, stage=stage, archive_db_path=db_path, run_id="rem_run")
    assert r2["disposed_drums"] == ["2026100055"]
    assert r2["disposed_pallets"] == [pallet]
    assert stage.prims[d_iso].active is False
    assert stage.prims[pallet].active is False

    con = sqlite3.connect(db_path)
    stages = [r[0] for r in con.execute("SELECT stage FROM drum_history ORDER BY id").fetchall()]
    con.close()
    assert stages == ["REMEDIATED", "DISPOSED"]
