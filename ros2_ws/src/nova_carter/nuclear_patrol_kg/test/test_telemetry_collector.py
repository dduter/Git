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

    # 1) 순찰 감지 전에는 작업 텔레메트리가 쌓여 있어도 사전 알람을 띄우지 않아야 함
    res_pre = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    assert len(res_pre["drums"]) == 64
    assert res_pre["drums"]["2026100002"]["causal_chain"]["root_cause"] == "NORMAL"
    assert res_pre["drums"]["2026100002"]["causal_chain"]["triggered_by_patrol"] is False
    assert len(res_pre["drums"]["2026100002"]["causal_chain"]["precursors"]) == 3

    # 2) 순찰 로봇이 이상을 감지한 뒤에만 역추적 원인을 도출해야 함
    import json
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    patrol_records = [
        ("A1_REAR", "A", "2026100002", 0.78, 0.50),
        ("A2_FRONT", "A", "2026101001", 0.65, 0.50),
        ("B1_REAR", "B", "2026200003", 2.15, 2.00),
        ("B2_FRONT", "B", "2026201000", 2.20, 2.00),
    ]
    (snap / "inspections.jsonl").write_text(
        "\n".join(
            json.dumps(
                {
                    "viewpoint": vp,
                    "zone": z,
                    "status": "ALARM",
                    "expected": 1,
                    "confirmed": 1,
                    "missing": [],
                    "problems": ["GRADE_MISMATCH"],
                    "dose": {
                        "estimated_surface_dose_msvh": dose,
                        "zone_limit_msvh": lim,
                        "alert_type": "GRADE_MISMATCH",
                        "localized_drum": {"serial": ser, "estimated_surface_dose_msvh": dose},
                    },
                    "docking": {"ok": True},
                    "photos": [f"/tmp/{ser}.png"],
                    "results": [{"status": "PASS", "serial": ser, "kind": "low"}],
                }
            )
            for vp, z, ser, dose, lim in patrol_records
        )
        + "\n",
        encoding="utf-8",
    )
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    assert res["drums"]["2026100002"]["causal_chain"]["root_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert res["drums"]["2026101001"]["causal_chain"]["root_cause"] == "SEAL_FASTENING_DEFECT"
    assert res["drums"]["2026200003"]["causal_chain"]["root_cause"] == "ARM_HANDLING_DAMAGE"
    assert res["drums"]["2026201000"]["causal_chain"]["root_cause"] == "CONTAINMENT_DEGRADATION"


def test_random_injection_mode(tmp_path):
    """random 모드에서는 무작위 비율로 전 공정 텔레메트리 이상 로그가 DB에 축적되어야 함."""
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
    # 순찰 전이므로 사전 알람은 0건이지만, 전 공정 선행 이상 로그(precursors)는 DB에 기록되어 있어야 함
    assert all(d["causal_chain"]["root_cause"] == "NORMAL" for d in res["drums"].values())
    with_precursors = [
        ser for ser, d in res["drums"].items()
        if d["causal_chain"]["precursors"]
    ]
    assert len(with_precursors) >= 3
