"""전 공정 텔레메트리 수집기(`TelemetryArchiveCollector`) 단위 테스트."""

from pathlib import Path

from nuclear_patrol_kg.lifecycle import analyze_lifecycle
from nuclear_patrol_kg.telemetry_collector import (
    TelemetryArchiveCollector,
    _extract_serials_from_zones,
)


def test_expanded_zones_serials_and_hybrid_seeding(tmp_path):
    """확장된 facility_zones.yaml 에서 64개 드럼을 추출하고 hybrid 프리셋+노이즈로 아카이브를 생성해야 함."""
    repo = Path(__file__).resolve().parents[5]
    zones = repo / "isaacsim" / "scene" / "facility" / "config" / "facility_zones.yaml"
    serials = _extract_serials_from_zones(zones)
    assert len(serials) == 64

    log_dir = tmp_path / "run_hybrid"
    col = TelemetryArchiveCollector(
        log_dir / "lifecycle_archive.sqlite",
        run_id="hybrid_test_1",
        injection_mode="hybrid",
        seed=42,
    )
    n = col.seed_facility_baseline(serials)
    assert n >= 180

    # drums.db 없이 독립 lifecycle_archive.sqlite 만으로 인과 사슬 분석
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    assert len(res["drums"]) == 64
    assert res["drums"]["2026100002"]["causal_chain"]["root_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert res["drums"]["2026101001"]["causal_chain"]["root_cause"] == "SEAL_FASTENING_DEFECT"
    assert res["drums"]["2026200003"]["causal_chain"]["root_cause"] == "ARM_HANDLING_DAMAGE"
    assert res["drums"]["2026201000"]["causal_chain"]["root_cause"] == "CONTAINMENT_DEGRADATION"


def test_random_injection_mode(tmp_path):
    """random 모드에서는 무작위 비율로 다양한 공정 이상이 주입되어야 함."""
    serials = [f"202610{i:04d}" for i in range(40)]
    log_dir = tmp_path / "run_random"
    col = TelemetryArchiveCollector(
        log_dir / "lifecycle_archive.sqlite",
        run_id="random_test_1",
        injection_mode="random",
        anomaly_rate=0.25,
        seed=7,
    )
    col.seed_facility_baseline(serials)
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    abnormal = [
        d["causal_chain"]["root_cause"]
        for d in res["drums"].values()
        if d["causal_chain"]["root_cause"] != "NORMAL"
    ]
    assert len(abnormal) >= 3
