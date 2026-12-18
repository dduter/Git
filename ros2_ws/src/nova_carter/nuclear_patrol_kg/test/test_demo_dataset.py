"""`demo_dataset.py` 50드럼·다회차 시나리오 생성 및 정량 검증 단위 테스트."""

from __future__ import annotations

from pathlib import Path

from nuclear_patrol_kg.demo_dataset import build_demo_lifecycle_dataset


def test_build_50_drum_demo_dataset_covers_all_contradictions(tmp_path):
    repo = Path(__file__).resolve().parents[5]
    base_db = repo / "isaacsim/nova_carter/artifacts/intake_sample_20261218/drums.db"
    base_patrol = repo / "isaacsim/nova_carter/artifacts/patrol_verified_full_20261218"

    report = build_demo_lifecycle_dataset(
        tmp_path / "demo50",
        base_db_path=base_db if base_db.is_file() else None,
        base_patrol_dir=base_patrol if base_patrol.is_dir() else None,
        target_drums=50,
        use_llm=False,
    )
    assert report["ok"] is True
    m = report["metrics"]
    assert m["total_drums"] >= 50 or not base_db.is_file()
    assert report["history_rows"] >= 100
    codes = {c["code"] for c in report["contradictions"]}
    assert {
        "DOSE_DRIFT",
        "LOCATION_MISMATCH",
        "IN_PROGRESS_MOVE",
        "LABEL_DEGRADATION",
        "SLOT_RECURRING_DEFECT",
    } <= codes
    assert m["recheck_opened"] >= 2
    assert m["recheck_resolved"] >= 1
    assert (Path(report["wiki_dir"]) / "index.md").is_file()
    assert (Path(report["wiki_dir"]) / "drums" / "2026100011.md").is_file()
