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
    assert all(
        res["drums"][ser]["causal_chain"]["ground_truth_cause"]
        for ser in with_precursors
    )


def test_ground_truth_cause_column_and_match(tmp_path):
    """process_telemetry.ground_truth_cause 기록 및 역추적 추측 원인 대조(ground_truth_match) 검증."""
    from nuclear_patrol_kg.lifecycle import build_causal_chain, load_archive_snapshot

    db_path = tmp_path / "lifecycle_archive.sqlite"
    col = TelemetryArchiveCollector(db_path, run_id="gt_test", injection_mode="hybrid")
    col.seed_facility_baseline(["2026100002", "2026100013"])
    # 실측 이상 기록 시 ground_truth_cause 자동 추론 확인
    col.record(
        serial="2026100099",
        stage="SEALED",
        robot_id="arm3_doosan",
        metric_name="bolt_torque_nm",
        metric_value=22.0,
        unit="Nm",
        threshold_min=35.0,
        threshold_max=55.0,
    )

    snap = load_archive_snapshot(db_path)
    chain_preset = build_causal_chain(
        serial="2026100002",
        intake_dose=0.24,
        grade_limit=0.50,
        telemetry_list=snap["telemetry"]["2026100002"],
        dose_trend={"latest_msvh": 0.92, "rising": True},
        contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
    )
    assert chain_preset["root_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert chain_preset["ground_truth_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert chain_preset["ground_truth_match"] is True
    assert chain_preset["ground_truth_status"] == "MATCHED"

    chain_live = build_causal_chain(
        serial="2026100099",
        intake_dose=0.25,
        grade_limit=0.50,
        telemetry_list=snap["telemetry"]["2026100099"],
        dose_trend={"latest_msvh": 0.85, "rising": True},
        contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
    )
    assert chain_live["root_cause"] == "SEAL_FASTENING_DEFECT"
    assert chain_live["ground_truth_cause"] == "SEAL_FASTENING_DEFECT"
    assert chain_live["ground_truth_match"] is True
    assert chain_live["ground_truth_status"] == "MATCHED"

    # 선행 이상 기록(정답)이 없을 때는 NO_RECORDED_PRECURSOR / NO_GROUND_TRUTH 로 구분 표시
    chain_unlabeled = build_causal_chain(
        serial="2026100013",
        intake_dose=0.23,
        grade_limit=0.50,
        telemetry_list=snap["telemetry"]["2026100013"],
        dose_trend={"latest_msvh": 0.78, "rising": True},
        contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
    )
    assert chain_unlabeled["root_cause"] == "UNEXPLAINED_DOSE_RISE"
    assert chain_unlabeled["ground_truth_cause"] == "NO_RECORDED_PRECURSOR"
    assert chain_unlabeled["ground_truth_match"] is None
    assert chain_unlabeled["ground_truth_status"] == "NO_GROUND_TRUTH"


def test_ros2_live_ingest_helpers_and_thresholds(tmp_path):
    """실측 ROS 2 토픽 페이로드 파서(forklift/arm/arm3/cam)와 METRIC_THRESHOLDS 연동 검증."""
    from nuclear_patrol_kg.lifecycle import METRIC_THRESHOLDS, build_causal_chain, load_archive_snapshot

    db_path = tmp_path / "lifecycle_archive.sqlite"
    col = TelemetryArchiveCollector(db_path, run_id="ros_live_1", injection_mode="off")

    # 1) /forklift_b/state 에서 대상 시리얼 자동 추출 + 배속 정규화 과속·충격 기록
    active = col.ingest_forklift_state(
        {"target": "drum_2026100044", "speed_mps": 4.25, "impact_g": 2.6, "zone_id": "A"},
        active_serial="2026100002",
        speed_scale=2.5,
    )
    assert active == "2026100044"

    # 2) /arm_1/state 중단 사유 기록
    reason = col.ingest_arm_state(
        "arm_1",
        {"target": "2026200005", "aborted_reason": "GRIP_SLIP", "phase": "PLACE"},
        active_serial=active,
    )
    assert reason == "GRIP_SLIP"

    # 3) /intake/arm3/status 및 /intake/cam1/verdict 실측 기록
    assert col.ingest_arm3_status({"serial": "2026101009", "bolt_torque_nm": 28.0, "lid_gap_mm": 1.6}) is True
    assert col.ingest_cam_verdict("cam1", {"serial": "2026100088", "dose_msvh": 1.15, "dent_score": 0.8}) is True

    snap = load_archive_snapshot(db_path)
    c_fork = build_causal_chain(
        serial="2026100044",
        intake_dose=0.25,
        grade_limit=METRIC_THRESHOLDS["intake_dose_msvh_low"]["max"],
        telemetry_list=snap["telemetry"]["2026100044"],
        dose_trend={"latest_msvh": 0.85, "rising": True},
        contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
    )
    assert c_fork["root_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert c_fork["ground_truth_match"] is True

    c_arm = build_causal_chain(
        serial="2026200005",
        intake_dose=1.10,
        grade_limit=METRIC_THRESHOLDS["intake_dose_msvh_mid"]["max"],
        telemetry_list=snap["telemetry"]["2026200005"],
        dose_trend={"latest_msvh": 1.70, "rising": True},
        contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
    )
    assert c_arm["root_cause"] == "ARM_HANDLING_DAMAGE"
    assert c_arm["ground_truth_match"] is True
