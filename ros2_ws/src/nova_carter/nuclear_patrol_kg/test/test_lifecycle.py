"""`lifecycle.py` 다중 공정 생애주기 모순 검출(4대 규칙 + 실측 로그 통합) 단위 테스트."""

from __future__ import annotations

import json
from pathlib import Path
import sqlite3

from nuclear_patrol_kg.lifecycle import analyze_lifecycle, normalize_location_id


def _make_drums_db(db_path: Path) -> None:
    con = sqlite3.connect(db_path)
    con.executescript(
        """
        CREATE TABLE pallets (pallet TEXT PRIMARY KEY, level TEXT, location TEXT, time TEXT);
        CREATE TABLE overpacks (overpack INTEGER PRIMARY KEY AUTOINCREMENT, reason TEXT, time TEXT, location TEXT);
        CREATE TABLE drums (
            serial TEXT PRIMARY KEY, level TEXT, date TEXT, radrate REAL,
            pallet TEXT, overpack INTEGER
        );
        CREATE TABLE inspections (
            id INTEGER PRIMARY KEY AUTOINCREMENT, time TEXT, serial TEXT,
            level TEXT, result TEXT, defect TEXT, route TEXT
        );
        INSERT INTO pallets VALUES ('PLT-1', 'low', 'A-1', '2026-12-18 08:00:00');
        INSERT INTO pallets VALUES ('PLT-2', 'low', 'A-2', '2026-12-18 08:05:00');
        INSERT INTO pallets VALUES ('PLT-3', 'low', NULL, '2026-12-18 08:10:00');

        -- 2026100011: 반입 선량 0.25 -> 순찰 1.25 (DOSE_DRIFT)
        INSERT INTO drums VALUES ('2026100011', 'low', '2026-12-18', 0.25, 'PLT-1', NULL);
        INSERT INTO inspections (time, serial, level, result, defect, route)
        VALUES ('2026-12-18 08:00:00', '2026100011', 'low', 'PASS', 'none', 'straight');

        -- 2026101000: 반입 PASS -> 순찰 미판독 (LABEL_DEGRADATION)
        INSERT INTO drums VALUES ('2026101000', 'low', '2026-12-18', 0.22, 'PLT-2', NULL);
        INSERT INTO inspections (time, serial, level, result, defect, route)
        VALUES ('2026-12-18 08:05:00', '2026101000', 'low', 'PASS', 'none', 'straight');

        -- 2026101001: 반입 정상 + 위치 불일치
        INSERT INTO drums VALUES ('2026101001', 'low', '2026-12-18', 0.24, 'PLT-2', NULL);
        INSERT INTO inspections (time, serial, level, result, defect, route)
        VALUES ('2026-12-18 08:06:00', '2026101001', 'low', 'PASS', 'none', 'straight');

        -- 2026001099: 이송 진행 중(location=NULL) -> LOCATION_MISMATCH 대신 IN_PROGRESS_MOVE
        INSERT INTO drums VALUES ('2026001099', 'low', '2026-12-18', 0.20, 'PLT-3', NULL);
        """
    )
    con.commit()
    con.close()


def test_normalize_location_id():
    assert normalize_location_id("A-1") == "A1"
    assert normalize_location_id("A-3-1") == "A3"
    assert normalize_location_id("Q1-1") == "Q1_1"
    assert normalize_location_id("B1") == "B1"
    assert normalize_location_id(None) is None


def test_all_four_lifecycle_contradiction_rules(tmp_path):
    db_path = tmp_path / "drums.db"
    _make_drums_db(db_path)

    log_dir = tmp_path / "patrol"
    insp_dir = log_dir / "snapshots" / "pallet_inspection"
    insp_dir.mkdir(parents=True)

    # 1) A1_FRONT: 2026100011 선량 급증(0.25 -> 1.25 mSv/h) + 정상 판독
    # 2) A2_FRONT 1회차·2회차: 2026101000·2026101002 반복 미판독 + 재촬영 누적 -> LABEL_DEGRADATION + SLOT_RECURRING_DEFECT
    insp_events = [
        {
            "run": "RUN_1",
            "viewpoint": "A1_FRONT",
            "zone": "A",
            "status": "ALARM",
            "expected": 1,
            "confirmed": 1,
            "missing": [],
            "problems": ["GRADE_MISMATCH 0.85mSv/h->RELOCATE_TO_BAY_B"],
            "photos": ["/tmp/a1.png"],
            "docking": {"ok": True},
            "dose": {
                "ok": False,
                "estimated_surface_dose_msvh": 0.85,
                "zone_limit_msvh": 0.50,
                "alert_type": "GRADE_MISMATCH",
                "localized_drum": {"serial": "2026100011", "tier": 2, "estimated_surface_dose_msvh": 1.25},
            },
            "results": [{"status": "PASS", "serial": "2026100011", "label_px": 148.0}],
        },
        {
            "run": "RUN_1",
            "viewpoint": "A2_FRONT",
            "zone": "A",
            "status": "ALARM",
            "expected": 2,
            "confirmed": 0,
            "missing": ["2026101000", "2026101002"],
            "problems": [],
            "photos": ["/tmp/a2_1.png"],
            "docking": {"ok": True},
            "dose": {"ok": True, "estimated_surface_dose_msvh": 0.30, "zone_limit_msvh": 0.50},
            "results": [
                {"status": "RETAKE", "serial": None, "label_px": 95.0},
                {"status": "RETAKE", "serial": None, "label_px": 96.0},
            ],
        },
        {
            "run": "RUN_2",
            "viewpoint": "A2_FRONT",
            "zone": "A",
            "status": "ALARM",
            "expected": 2,
            "confirmed": 1,
            "missing": ["2026101000"],
            "problems": [],
            "photos": ["/tmp/a2_2.png"],
            "docking": {"ok": True},
            "dose": {"ok": True, "estimated_surface_dose_msvh": 0.31, "zone_limit_msvh": 0.50},
            "results": [
                {"status": "RETAKE", "serial": None, "label_px": 98.0},
                {"status": "PASS", "serial": "2026101002", "label_px": 152.0},
            ],
        },
    ]
    (insp_dir / "inspections.jsonl").write_text(
        "\n".join(json.dumps(e, ensure_ascii=False) for e in insp_events) + "\n",
        encoding="utf-8",
    )

    decisions = [
        {"event": "VERDICT", "run": "RUN_1", "serial": "2026101002", "viewpoint": "A2_FRONT", "status": "RECHECK_NEEDED"},
        {"event": "VERDICT", "run": "RUN_2", "serial": "2026101002", "viewpoint": "A2_FRONT", "status": "NORMAL"},
        {
            "event": "VERDICT",
            "run": "RUN_1",
            "serial": "2026101001",
            "viewpoint": "B1_FRONT",
            "status": "LOCATION_MISMATCH",
            "reason": "이동 기록 없이 다른 팔레트에서 관측",
        },
        {
            "event": "VERDICT",
            "run": "RUN_1",
            "serial": "2026001099",
            "viewpoint": "A1_FRONT",
            "status": "LOCATION_MISMATCH",
            "reason": "미등록 위치 관측",
        },
    ]
    (log_dir / "patrol_kg_decisions.jsonl").write_text(
        "\n".join(json.dumps(d, ensure_ascii=False) for d in decisions) + "\n",
        encoding="utf-8",
    )

    result = analyze_lifecycle(db_path=db_path, patrol_log_dir=log_dir)
    assert result["ok"] is True
    codes = {c["code"] for c in result["contradictions"]}
    assert {"DOSE_DRIFT", "LOCATION_MISMATCH", "IN_PROGRESS_MOVE", "LABEL_DEGRADATION", "SLOT_RECURRING_DEFECT"} <= codes

    # 2026100011 선량 급증 확인
    c_dose = [c for c in result["drums"]["2026100011"]["contradictions"] if c["code"] == "DOSE_DRIFT"]
    assert len(c_dose) == 1 and c_dose[0]["severity"] == "HIGH"
    assert c_dose[0]["intake_dose_msvh"] == 0.25 and c_dose[0]["patrol_dose_msvh"] == 1.25

    # 2026101002 는 RUN_2 에서 해소되어 LABEL_DEGRADATION 이 없어야 하고 recheck_resolved == 1 이어야 함
    assert not any(c["code"] == "LABEL_DEGRADATION" for c in result["drums"]["2026101002"]["contradictions"])
    assert result["metrics"]["recheck_opened"] == 1
    assert result["metrics"]["recheck_resolved"] == 1
    assert result["metrics"]["recheck_resolution_rate"] == 1.0
    assert result["metrics"]["in_progress_holds"] == 1

    # Cytoscape 그래프 요소 확인
    assert result["graph_elements"]["nodes"]
    assert result["graph_elements"]["edges"]


def test_real_captured_samples_integration():
    repo = Path(__file__).resolve().parents[5]
    db_path = repo / "isaacsim/nova_carter/artifacts/intake_sample_20261218/drums.db"
    patrol_dir = repo / "isaacsim/nova_carter/artifacts/patrol_verified_full_20261218"
    if not (db_path.is_file() and patrol_dir.is_dir()):
        return

    res = analyze_lifecycle(db_path=db_path, patrol_log_dir=patrol_dir)
    assert res["db_available"] is True and res["patrol_available"] is True
    assert res["metrics"]["total_drums"] >= 34
    assert res["metrics"]["patrolled_drums"] == 20
    # 2026100011 의도된 GRADE_MISMATCH 가 정확히 1건 잡히고, Bay B 정상 드럼에 허위 LOCATION_MISMATCH 가 없어야 함
    assert any(
        c["code"] in ("GRADE_MISMATCH", "DOSE_DRIFT") and c["serial"] == "2026100011"
        for c in res["contradictions"]
    )
    assert not any(c["code"] == "LOCATION_MISMATCH" for c in res["contradictions"])
    # 단 1회 순찰만 있는 실측 로그에서는 SLOT_RECURRING_DEFECT 가 오탐되지 않아야 함
    assert not any(c["code"] == "SLOT_RECURRING_DEFECT" for c in res["contradictions"])


def test_single_visit_retakes_do_not_trigger_slot_recurring_defect(tmp_path):
    """1회 순찰에서 재촬영(RETAKE)이 여러 번 발생해도 반복 결함으로 오탐하지 않습니다."""
    log_dir = tmp_path / "patrol"
    insp_dir = log_dir / "snapshots" / "pallet_inspection"
    insp_dir.mkdir(parents=True)
    event = {
        "run": "RUN_1",
        "viewpoint": "A1_FRONT",
        "zone": "A",
        "status": "ALARM",
        "expected": 4,
        "confirmed": 3,
        "missing": ["2026100010"],
        "problems": [],
        "photos": ["/tmp/a1.png"],
        "docking": {"ok": True},
        "dose": {"ok": True, "estimated_surface_dose_msvh": 0.30, "zone_limit_msvh": 0.50},
        "results": [
            {"status": "RETAKE", "serial": None, "label_px": 100.0},
            {"status": "RETAKE", "serial": None, "label_px": 102.0},
            {"status": "RETAKE", "serial": None, "label_px": 105.0},
            {"status": "RETAKE", "serial": None, "label_px": 108.0},
            {"status": "PASS", "serial": "2026100000", "label_px": 150.0},
        ],
    }
    (insp_dir / "inspections.jsonl").write_text(json.dumps(event) + "\n", encoding="utf-8")
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    assert not any(c["code"] == "SLOT_RECURRING_DEFECT" for c in res["contradictions"])


def test_no_photo_approach_failure_does_not_trigger_label_degradation(tmp_path):
    """이전 순찰에서 PASS한 드럼이 이후 접근 실패(photos=[]) 기록 때문에 LABEL_DEGRADATION 오탐이 나지 않아야 함."""
    log_dir = tmp_path / "patrol_no_photo"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    records = [
        {
            "viewpoint": "A1_FRONT",
            "zone": "A",
            "status": "ALARM",
            "expected": 4,
            "confirmed": 3,
            "missing": ["2026100010"],
            "problems": ["GRADE_MISMATCH"],
            "docking": {"ok": True},
            "photos": ["/tmp/p1.png"],
            "results": [
                {"status": "PASS", "serial": "2026100000", "kind": "low"},
                {"status": "PASS", "serial": "2026100001", "kind": "low"},
                {"status": "PASS", "serial": "2026100011", "kind": "low"},
            ],
        },
        {
            "viewpoint": "A1_FRONT",
            "zone": "A",
            "status": "ALARM",
            "expected": 4,
            "confirmed": 0,
            "missing": ["2026100000", "2026100001", "2026100010", "2026100011"],
            "problems": ["LANE_BLOCKED"],
            "docking": {},
            "photos": [],
            "results": [],
        },
    ]
    (snap / "inspections.jsonl").write_text(
        "\n".join(json.dumps(r, ensure_ascii=False) for r in records) + "\n",
        encoding="utf-8",
    )
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    label_serials = {
        c["serial"] for c in res["contradictions"] if c["code"] == "LABEL_DEGRADATION"
    }
    assert label_serials == {"2026100010"}


def test_dose_trend_and_rising_warning(tmp_path):
    """다회 순찰에서 선량이 지속 상승하면 dose_trend=RISING 및 DOSE_RISING_TREND 경보를 생성해야 함."""
    log_dir = tmp_path / "patrol_rising"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    records = [
        {
            "viewpoint": "A2_FRONT",
            "zone": "A",
            "status": "OK",
            "expected": 1,
            "confirmed": 1,
            "missing": [],
            "problems": [],
            "dose": {
                "estimated_surface_dose_msvh": 0.14,
                "zone_limit_msvh": 0.50,
                "localized_drum": {"serial": "2026101000", "estimated_surface_dose_msvh": 0.14},
            },
            "docking": {"ok": True},
            "photos": ["/tmp/r1.png"],
            "results": [{"status": "PASS", "serial": "2026101000", "kind": "low"}],
        },
        {
            "viewpoint": "A2_FRONT",
            "zone": "A",
            "status": "OK",
            "expected": 1,
            "confirmed": 1,
            "missing": [],
            "problems": [],
            "dose": {
                "estimated_surface_dose_msvh": 0.21,
                "zone_limit_msvh": 0.50,
                "localized_drum": {"serial": "2026101000", "estimated_surface_dose_msvh": 0.21},
            },
            "docking": {"ok": True},
            "photos": ["/tmp/r2.png"],
            "results": [{"status": "PASS", "serial": "2026101000", "kind": "low"}],
        },
        {
            "viewpoint": "A2_FRONT",
            "zone": "A",
            "status": "OK",
            "expected": 1,
            "confirmed": 1,
            "missing": [],
            "problems": [],
            "dose": {
                "estimated_surface_dose_msvh": 0.29,
                "zone_limit_msvh": 0.50,
                "localized_drum": {"serial": "2026101000", "estimated_surface_dose_msvh": 0.29},
            },
            "docking": {"ok": True},
            "photos": ["/tmp/r3.png"],
            "results": [{"status": "PASS", "serial": "2026101000", "kind": "low"}],
        },
    ]
    (snap / "inspections.jsonl").write_text(
        "\n".join(json.dumps(r, ensure_ascii=False) for r in records) + "\n",
        encoding="utf-8",
    )
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    trend = res["drums"]["2026101000"]["dose_trend"]
    assert trend["direction"] == "RISING"
    assert trend["sample_count"] == 3
    assert trend["monotonic_rising"] is True
    assert trend["delta_msvh"] == 0.15
    assert res["metrics"]["rising_dose_drums"] == 1
    assert any(
        c["code"] == "DOSE_RISING_TREND" and c["serial"] == "2026101000"
        for c in res["contradictions"]
    )


def test_causal_chain_transit_impact_from_independent_archive(tmp_path):
    """drums.db 없이 lifecycle_archive.sqlite 만으로 지게차 과속·기울어짐 -> 선량 급증 인과 사슬을 도출해야 함."""
    import sqlite3
    from nuclear_dashboard.history_store import ensure_archive_schema, record_telemetry

    log_dir = tmp_path / "patrol_causal"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    arch = ensure_archive_schema(log_dir / "lifecycle_archive.sqlite")
    con = sqlite3.connect(arch)
    try:
        record_telemetry(
            con,
            run_id="run_causal_1",
            serial="2026100099",
            stage="INTAKE_GATED",
            robot_id="intake_gate",
            metric_name="intake_dose_msvh",
            metric_value=0.24,
            unit="mSv/h",
            threshold_max=0.50,
            occurred_at="2026-12-19 09:00:00",
        )
        record_telemetry(
            con,
            run_id="run_causal_1",
            serial="2026100099",
            stage="STORAGE_TRANSIT",
            robot_id="forklift_b",
            metric_name="travel_speed_mps",
            metric_value=1.85,
            unit="m/s",
            threshold_max=1.20,
            occurred_at="2026-12-19 09:05:00",
        )
        record_telemetry(
            con,
            run_id="run_causal_1",
            serial="2026100099",
            stage="STORAGE_TRANSIT",
            robot_id="forklift_b",
            metric_name="max_tilt_deg",
            metric_value=12.4,
            unit="deg",
            threshold_max=8.0,
            occurred_at="2026-12-19 09:05:02",
        )
        record_telemetry(
            con,
            run_id="run_causal_1",
            serial="2026100099",
            stage="STORAGE_TRANSIT",
            robot_id="forklift_b",
            metric_name="impact_g",
            metric_value=2.9,
            unit="g",
            threshold_max=2.0,
            occurred_at="2026-12-19 09:05:03",
        )
        con.commit()
    finally:
        con.close()

    (snap / "inspections.jsonl").write_text(
        json.dumps(
            {
                "viewpoint": "A1_FRONT",
                "zone": "A",
                "status": "ALARM",
                "expected": 1,
                "confirmed": 1,
                "missing": [],
                "problems": ["GRADE_MISMATCH 0.78mSv/h->RELOCATE_TO_BAY_B"],
                "dose": {
                    "estimated_surface_dose_msvh": 0.78,
                    "zone_limit_msvh": 0.50,
                    "alert_type": "GRADE_MISMATCH",
                    "localized_drum": {
                        "serial": "2026100099",
                        "estimated_surface_dose_msvh": 0.78,
                    },
                },
                "docking": {"ok": True},
                "photos": ["/tmp/c1.png"],
                "results": [{"status": "PASS", "serial": "2026100099", "kind": "low"}],
            },
            ensure_ascii=False,
        )
        + "\n",
        encoding="utf-8",
    )

    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    cc = res["drums"]["2026100099"]["causal_chain"]
    assert cc["root_cause"] == "TRANSIT_IMPACT_DAMAGE"
    assert cc["action_tier"] == "OVERPACK_ISOLATE"
    assert len(cc["precursors"]) == 3


def test_causal_chain_generalizes_to_arm_and_unknown_future_sensors(tmp_path):
    """규칙표의 다른 공정(ARM1 파지 과압)과 규칙표에 없는 신규 공정/센서 모두 자동 인과 사슬을 생성해야 함."""
    import sqlite3
    from nuclear_dashboard.history_store import ensure_archive_schema, record_telemetry

    log_dir = tmp_path / "patrol_generic"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    arch = ensure_archive_schema(log_dir / "lifecycle_archive.sqlite")
    con = sqlite3.connect(arch)
    try:
        # 1) ARM #1 파지 과압 (규칙표 매칭)
        record_telemetry(
            con,
            run_id="run_g1",
            serial="2026100081",
            stage="PALLETIZED",
            robot_id="arm1_fanuc",
            metric_name="grip_force_n",
            metric_value=950.0,
            unit="N",
            threshold_max=600.0,
        )
        # 2) 규칙표에 전혀 등록되지 않은 미래의 신규 공정/센서 (범용 폴백)
        record_telemetry(
            con,
            run_id="run_g1",
            serial="2026100082",
            stage="CRANE_HOIST",
            robot_id="overhead_crane_2",
            metric_name="cable_swing_deg",
            metric_value=18.5,
            unit="deg",
            threshold_max=10.0,
        )
        con.commit()
    finally:
        con.close()

    # 1) 순찰 로봇이 아직 이상을 감지하기 전에는 사전 알람을 띄우지 않아야 함
    (snap / "inspections.jsonl").write_text("", encoding="utf-8")
    res_before = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    assert res_before["drums"]["2026100081"]["causal_chain"]["root_cause"] == "NORMAL"
    assert res_before["drums"]["2026100081"]["causal_chain"]["triggered_by_patrol"] is False
    assert res_before["drums"]["2026100082"]["causal_chain"]["root_cause"] == "NORMAL"

    # 2) 순찰 로봇이 두 드럼의 이상(선량 초과 / 라벨 미확인)을 감지한 뒤에만 역추적 원인을 도출
    (snap / "inspections.jsonl").write_text(
        "\n".join(
            [
                json.dumps(
                    {
                        "viewpoint": "A1_FRONT",
                        "zone": "A",
                        "status": "ALARM",
                        "expected": 1,
                        "confirmed": 1,
                        "missing": [],
                        "problems": ["GRADE_MISMATCH"],
                        "dose": {
                            "estimated_surface_dose_msvh": 0.72,
                            "zone_limit_msvh": 0.50,
                            "alert_type": "GRADE_MISMATCH",
                            "localized_drum": {"serial": "2026100081", "estimated_surface_dose_msvh": 0.72},
                        },
                        "docking": {"ok": True},
                        "photos": ["/tmp/g1.png"],
                        "results": [{"status": "PASS", "serial": "2026100081", "kind": "low"}],
                    }
                ),
                json.dumps(
                    {
                        "viewpoint": "A2_FRONT",
                        "zone": "A",
                        "status": "ALARM",
                        "expected": 1,
                        "confirmed": 0,
                        "missing": ["2026100082"],
                        "problems": ["MISSING_LABEL"],
                        "docking": {"ok": True},
                        "photos": ["/tmp/g2.png"],
                        "results": [],
                    }
                ),
            ]
        )
        + "\n",
        encoding="utf-8",
    )
    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)

    cc_arm = res["drums"]["2026100081"]["causal_chain"]
    assert cc_arm["triggered_by_patrol"] is True
    assert cc_arm["root_cause"] == "ARM_HANDLING_DAMAGE"
    assert cc_arm["action_tier"] == "OVERPACK_ISOLATE"

    cc_new = res["drums"]["2026100082"]["causal_chain"]
    assert cc_new["triggered_by_patrol"] is True
    assert cc_new["root_cause"] == "PROCESS_ANOMALY:CRANE_HOIST"
    assert cc_new["action_tier"] == "RECHECK"
    assert cc_new["precursors"][0]["metric_name"] == "cable_swing_deg"


def test_equipment_health_generalizes_camera_and_robot_degradation(tmp_path):
    """도킹 성공 후 연속 사진 0장(카메라 고장) 및 동일 장비의 다중 드럼 반복 이상을 equipment_findings 로 추적해야 함."""
    import sqlite3
    from nuclear_dashboard.history_store import ensure_archive_schema, record_telemetry

    log_dir = tmp_path / "patrol_eq"
    snap = log_dir / "snapshots" / "pallet_inspection"
    snap.mkdir(parents=True)
    arch = ensure_archive_schema(log_dir / "lifecycle_archive.sqlite")
    con = sqlite3.connect(arch)
    try:
        for ser in ("2026100001", "2026100002"):
            record_telemetry(
                con,
                serial=ser,
                stage="SEALED",
                robot_id="arm3_doosan",
                metric_name="bolt_torque_nm",
                metric_value=22.0,
                unit="Nm",
                threshold_min=35.0,
                threshold_max=55.0,
            )
        con.commit()
    finally:
        con.close()

    (snap / "inspections.jsonl").write_text(
        "\n".join(
            [
                json.dumps(
                    {
                        "viewpoint": "A1_FRONT",
                        "zone": "A",
                        "status": "ALARM",
                        "expected": 2,
                        "confirmed": 0,
                        "missing": ["2026100000", "2026100001"],
                        "problems": [],
                        "docking": {"ok": True},
                        "photos": [],
                        "results": [],
                    }
                ),
                json.dumps(
                    {
                        "viewpoint": "B1_FRONT",
                        "zone": "B",
                        "status": "ALARM",
                        "expected": 2,
                        "confirmed": 0,
                        "missing": ["2026200000", "2026200001"],
                        "problems": [],
                        "docking": {"ok": True},
                        "photos": [],
                        "results": [],
                    }
                ),
            ]
        )
        + "\n",
        encoding="utf-8",
    )

    res = analyze_lifecycle(db_path=None, patrol_log_dir=log_dir)
    codes = {f["code"]: f for f in res["equipment_findings"]}
    assert "CAMERA_MALFUNCTION" in codes
    assert "EQUIPMENT_DEGRADATION" in codes
    assert codes["EQUIPMENT_DEGRADATION"]["target_id"] == "arm3_doosan"


def test_evaluate_disposal_candidates():
    """보관 경과 시간과 폐기 조건 충족 드럼·빈 팔레트를 정확히 선별해야 함."""
    from nuclear_patrol_kg.lifecycle import evaluate_disposal_candidates

    ledgers = {
        "2026100001": {
            "level": "LOW",
            "intake_dose_msvh": 0.22,
            "patrol_dose_msvh": 0.24,
            "contradictions": [],
            "causal_chain": {"action_tier": "NORMAL"},
            "db_location": "A-01-01",
            "db_container": "Pallet_A1",
        },
        "2026100002": {
            "level": "LOW",
            "intake_dose_msvh": 0.25,
            "patrol_dose_msvh": 2.30,
            "contradictions": [{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
            "causal_chain": {"action_tier": "DISPOSE_REVIEW"},
            "db_location": "A-01-02",
            "db_container": "Pallet_A1",
        },
        "2026200001": {
            "level": "MID",
            "intake_dose_msvh": 1.10,
            "patrol_dose_msvh": 1.12,
            "contradictions": [],
            "causal_chain": {"action_tier": "NORMAL"},
            "db_location": "B-01-01",
            "db_container": "Pallet_B1",
        },
    }
    res = evaluate_disposal_candidates(
        ledgers,
        elapsed_by_serial={"2026100001": 350.0, "2026100002": 320.0, "2026200001": 400.0},
        retention_sec=300.0,
        pallet_drums_map={"Pallet_A1": ["2026100001", "2026100002"], "Pallet_B1": ["2026200001"]},
    )
    by_ser = {d["serial"]: d["reason"] for d in res["disposable_drums"]}
    assert by_ser == {
        "2026100001": "RETENTION_CLEARANCE",
        "2026100002": "DISPOSE_REVIEW_CONFIRMED",
    }
    assert res["disposable_pallets"] == ["Pallet_A1"]
