"""확률 기반 다중 원인 추론 · 공정 순서 검증 · 인수 기준(WAC) · 정확도 검증 하네스."""

from datetime import datetime
import random

from nuclear_patrol_kg.causal_bayes import CAUSES, DEFAULT_MODEL, evidence_from_telemetry, fit_model, rank_causes
from nuclear_patrol_kg.causal_eval import run_eval
from nuclear_patrol_kg.fault_injection import generate_drum
from nuclear_patrol_kg.lifecycle import build_causal_chain
from nuclear_patrol_kg.process_sequence import check_sequence
from nuclear_patrol_kg.telemetry_collector import TelemetryArchiveCollector
from nuclear_patrol_kg.waste_acceptance import evaluate_wac


def _row(stage, metric, value, anomaly, robot="x"):
    return {"stage": stage, "robot_id": robot, "metric_name": metric, "metric_value": value, "unit": "",
            "anomaly": anomaly, "occurred_at": "2026-12-19 09:00:00", "ground_truth_cause": None}


def test_posterior_is_a_distribution_and_single_symptom_picks_its_cause():
    r = rank_causes({"bolt_torque_nm": 1, "travel_speed_mps": 0, "impact_g": 0, "dose_rise": 1})
    assert r["candidates"][0]["cause"] == "SEAL_FASTENING_DEFECT"
    assert all(0.0 <= p <= 1.0 for p in r["all_probabilities"].values())
    assert 0.0 <= r["p_no_fault"] <= 1.0


def test_normal_measurements_lower_a_cause_that_the_rule_table_would_pick():
    # dent_score 하나만 이상: 규칙표는 INTAKE 로 가지만, 이송 지표가 전부 정상 측정이면 이송 손상 확률이 내려간다.
    only_dent = rank_causes({"dent_score": 1})["all_probabilities"]
    with_normal_transit = rank_causes(
        {"dent_score": 1, "travel_speed_mps": 0, "max_tilt_deg": 0, "impact_g": 0}
    )["all_probabilities"]
    assert with_normal_transit["TRANSIT_IMPACT_DAMAGE"] < only_dent["TRANSIT_IMPACT_DAMAGE"]


def test_two_simultaneous_causes_both_rank_in_top2():
    r = rank_causes({"grip_force_n": 1, "bolt_torque_nm": 1, "lid_gap_mm": 1, "impact_g": 0})
    assert {c["cause"] for c in r["candidates"][:2]} == {"ARM_HANDLING_DAMAGE", "SEAL_FASTENING_DEFECT"}
    assert set(r["map_set"]) == {"ARM_HANDLING_DAMAGE", "SEAL_FASTENING_DEFECT"}


def test_unknown_metric_is_reported_not_used():
    r = rank_causes({"bolt_torque_nm": 1, "not_a_metric": 1})
    assert r["unmapped"] == ["not_a_metric"]


def test_fit_model_moves_toward_data_and_keeps_probabilities_valid():
    rng = random.Random(3)
    labeled = []
    for _ in range(300):  # 이 세계에서는 ARM 고장이 dent_score 를 거의 항상 이상으로 만든다
        labeled.append(({"grip_force_n": 1, "dent_score": int(rng.random() < 0.95)}, ["ARM_HANDLING_DAMAGE"]))
    m = fit_model(labeled)
    assert m.p_of("ARM_HANDLING_DAMAGE", "dent_score") > DEFAULT_MODEL.p_of("ARM_HANDLING_DAMAGE", "dent_score")
    assert all(0.0 <= m.p_of(c, k) <= 1.0 for c in CAUSES for k in m.metrics)
    assert fit_model([]) is DEFAULT_MODEL


def test_chain_keeps_rule_result_and_adds_candidates():
    t = [_row("SEALED", "bolt_torque_nm", 22.0, True, "arm3_doosan"), _row("SEALED", "lid_gap_mm", 2.0, True, "arm3_doosan")]
    c = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=t,
                           dose_trend={"latest_msvh": 0.9}, contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}])
    assert c["root_cause"] == c["rule_root_cause"] == "SEAL_FASTENING_DEFECT"
    assert c["candidates"][0]["cause"] == "SEAL_FASTENING_DEFECT" and c["confidence"] > 0.8
    legacy = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=t,
                                dose_trend={"latest_msvh": 0.9}, contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}],
                                use_bayes=False)
    assert legacy["candidates"] == [] and legacy["root_cause"] == "SEAL_FASTENING_DEFECT"


# ---- 공정 순서 ----

def _ev(stage, ts):
    return {"stage": stage, "occurred_at": f"2026-12-19 09:{ts // 60:02d}:{ts % 60:02d}"}


def test_sequence_ok_skip_order_and_dwell():
    ok = [_ev("INTAKE_GATED", 0), _ev("PALLETIZED", 60), _ev("SEALED", 120), _ev("STORAGE_TRANSIT", 180)]
    assert check_sequence(ok)["codes"] == []
    skipped = [_ev("INTAKE_GATED", 0), _ev("PALLETIZED", 60), _ev("STORAGE_TRANSIT", 180)]
    assert check_sequence(skipped)["codes"] == ["seq_skip_SEALED"]
    swapped = [_ev("INTAKE_GATED", 0), _ev("SEALED", 60), _ev("PALLETIZED", 120), _ev("STORAGE_TRANSIT", 180)]
    assert "seq_order" in check_sequence(swapped)["codes"]
    slow = [_ev("INTAKE_GATED", 0), _ev("PALLETIZED", 60), _ev("SEALED", 120), _ev("STORAGE_TRANSIT", 120 + 2000)]
    assert "seq_dwell" in check_sequence(slow)["codes"]


def test_sequence_never_flags_seed_drums_or_uninstrumented_stages():
    seed_only = [_ev("STORAGE_SEED", 0), _ev("PATROL_CONFIRMED", 100)]
    assert check_sequence(seed_only)["applicable"] is False
    # 밀봉 단계가 전체 이력 어디에도 안 남는 설비면 누락이 아니라 "계측 없음"
    no_seal_logged = [_ev("INTAKE_GATED", 0), _ev("PALLETIZED", 60), _ev("STORAGE_TRANSIT", 180)]
    assert check_sequence(no_seal_logged, instrumented={"INTAKE_GATED", "PACKED", "STORAGE_TRANSIT"})["codes"] == []
    # 같은 시각 일괄 기록은 순서 위반이 아니다
    same = [_ev("INTAKE_GATED", 0), _ev("PALLETIZED", 0), _ev("SEALED", 0), _ev("STORAGE_TRANSIT", 0)]
    assert check_sequence(same)["codes"] == []


def test_skipped_seal_raises_seal_cause_even_with_all_metrics_normal():
    rows = [_row("INTAKE_GATED", "dent_score", 0.1, False), _row("STORAGE_TRANSIT", "impact_g", 0.8, False)]
    for r, ts in zip(rows, ("2026-12-19 09:00:00", "2026-12-19 09:03:00")):
        r["occurred_at"] = ts
    rows.insert(1, dict(_row("PALLETIZED", "grip_force_n", 400.0, False), occurred_at="2026-12-19 09:01:00"))
    c = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=rows,
                           dose_trend={"latest_msvh": 0.9}, contradictions=[{"code": "DOSE_RISING_TREND", "severity": "HIGH"}])
    assert [f["code"] for f in c["sequence_findings"]] == ["seq_skip_SEALED"]
    assert c["root_cause"] == "SEAL_FASTENING_DEFECT"


# ---- WAC ----

def test_wac_fail_unknown_and_accept():
    full = [_row("SEALED", "bolt_torque_nm", 45.0, False), _row("SEALED", "lid_gap_mm", 0.3, False),
            _row("DECON_DONE", "residual_bq_cm2", 1.0, False), _row("INTAKE_GATED", "dent_score", 0.1, False)]
    ok = evaluate_wac(dose_msvh=0.3, telemetry=full)
    assert ok["status"] == "ACCEPT" and ok["iaea_class_hint"] == "LLW(추정)"
    bad = evaluate_wac(dose_msvh=2.4, telemetry=full + [_row("SEALED", "bolt_torque_nm", 20.0, True)])
    assert bad["status"] == "REJECT" and {"WAC_DOSE", "WAC_SEAL"} <= set(bad["failed"])
    unknown = evaluate_wac(dose_msvh=0.3)
    assert unknown["status"] == "NEEDS_CHECK" and "WAC_SEAL" in unknown["unknown"]
    assert "규제 판정 아님" in ok["basis"]


# ---- 생성기 · 수집기 · 정확도 ----

def test_generator_is_reproducible_and_labels_only_real_causes():
    t0 = datetime(2026, 12, 19, 9, 0, 0)
    a = generate_drum(random.Random(5), "A", t0, fault_prob=1.0)
    b = generate_drum(random.Random(5), "A", t0, fault_prob=1.0)
    assert a == b and a["causes"]
    for r in a["rows"]:
        if r["ground_truth_cause"]:
            assert r["anomaly"] and r["ground_truth_cause"] in a["causes"]  # 오탐 이상치에는 정답 라벨이 없다
    assert not generate_drum(random.Random(1), "N", t0, fault_prob=0.0)["causes"]


def test_random_mode_high_fault_rate_and_complete_sequence(tmp_path):
    col = TelemetryArchiveCollector(tmp_path / "a.sqlite", injection_mode="random", anomaly_rate=1.0, seed=11)
    assert col.anomaly_rate == 1.0
    serials = [f"2026100{i:03d}" for i in range(40)]
    assert col.seed_facility_baseline(serials) > 40 * 10
    from nuclear_patrol_kg.lifecycle import load_archive_snapshot
    snap = load_archive_snapshot(tmp_path / "a.sqlite")
    with_gt = [s for s, rows in snap["telemetry"].items() if any(r["ground_truth_cause"] for r in rows)]
    assert len(with_gt) >= 25  # 고장 100% 로 주입하면 대부분 정답 라벨이 붙는다
    stages = {r["stage"] for rows in snap["telemetry"].values() for r in rows}
    assert {"INTAKE_GATED", "PALLETIZED", "SEALED", "STORAGE_TRANSIT", "PATROL_CONFIRMED"} <= stages


def test_hybrid_baseline_has_no_false_sequence_findings(tmp_path):
    col = TelemetryArchiveCollector(tmp_path / "h.sqlite", injection_mode="hybrid", seed=1)
    serials = ["2026100002", "2026101001", "2026200003", "2026201000", "2026100011", "2026100050"]
    col.seed_facility_baseline(serials)
    from nuclear_patrol_kg.lifecycle import load_archive_snapshot
    snap = load_archive_snapshot(tmp_path / "h.sqlite")
    for ser in serials:
        seq = check_sequence([{"stage": r["stage"], "occurred_at": r["occurred_at"]} for r in snap["telemetry"][ser]])
        assert seq["codes"] == [], (ser, seq)


def test_probabilistic_model_beats_rule_table_on_high_fault_random_set():
    rep = run_eval(n_drums=500, fault_prob=1.0, seed=7)
    rule, fitted = rep["rule_only"], rep["bayes_fitted_cpt"]
    assert fitted["top1"] >= 0.85
    assert fitted["top1"] > rule["top1"] + 0.10
    assert fitted["top2"] >= 0.95
    assert fitted["multi_fault_both_in_top2"] >= 0.75


def test_single_ambiguous_anomaly_uses_probability_top1_and_marks_low_confidence():
    """실주행 사례: 공유 증상(surface_bq_cm2) 하나만 이상이고 나머지는 정상 측정 -> 규칙표의 '먼저 걸린 규칙(INTAKE)'이 아니라
    확률 모델 1순위를 쓰고, 확신 낮음으로 표시한다."""
    t = [
        _row("INTAKE_GATED", "intake_dose_msvh", 0.27, False, "intake_gate"),
        _row("INTAKE_GATED", "dent_score", 0.1, False, "intake_cam"),
        _row("DECON_DONE", "residual_bq_cm2", 1.0, False, "decon_booth"),
        _row("PALLETIZED", "grip_force_n", 450.0, False, "arm1_fanuc"),
        _row("SEALED", "bolt_torque_nm", 45.0, False, "arm3_doosan"),
        _row("STORAGE_TRANSIT", "impact_g", 0.8, False, "forklift_b"),
        _row("PATROL_CONFIRMED", "temp_c", 30.0, False, "nova_carter"),
        _row("PATROL_CONFIRMED", "voc_ppm", 3.0, False, "nova_carter"),
        _row("PATROL_CONFIRMED", "surface_bq_cm2", 7.0, True, "nova_carter"),
        _row("FIXED_SENSOR_ALARM", "alarm", 1.0, True, "wall_sensor"),
    ]
    c = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=t,
                           dose_trend={"latest_msvh": None}, contradictions=[])
    assert c["rule_root_cause"] == "INTAKE_DEFECT_PASS_THROUGH"  # 규칙표는 순서상 먼저 걸린 규칙
    assert c["root_cause"] == c["candidates"][0]["cause"] != "INTAKE_DEFECT_PASS_THROUGH"
    assert c["confidence_level"] == "LOW" and "확신 낮음" in c["hypothesis"]


def test_wac_contamination_uses_worst_of_residual_and_surface():
    bad = evaluate_wac(dose_msvh=0.3, telemetry=[_row("DECON_DONE", "residual_bq_cm2", 1.0, False),
                                                 _row("PATROL_CONFIRMED", "surface_bq_cm2", 7.0, True)])
    assert "WAC_CONTAM" in bad["failed"] and bad["status"] == "REJECT"


def test_wiki_summary_does_not_say_normal_when_chain_found_a_cause():
    from nuclear_patrol_kg.wiki_compiler import _fallback_drum_narrative
    ledger = {"serial": "S1", "zone": "A", "contradictions": [], "patrol_observations": [{"viewpoint": "A1_FRONT"}],
              "causal_chain": {"root_cause": "DECON_INSUFFICIENT", "confidence_level": "LOW", "hypothesis": "h",
                               "recommended_actions": ["재제염"]}}
    n = _fallback_drum_narrative(ledger)
    assert "정상 확인" not in n["summary"] and "DECON_INSUFFICIENT" in n["summary"]
    assert n["recommended_actions"] == ["재제염"]


def _strong_fault_rows():
    return [
        _row("INTAKE_GATED", "intake_dose_msvh", 0.9, True, "intake_gate"),
        _row("INTAKE_GATED", "dent_score", 0.9, True, "intake_cam"),
        _row("INTAKE_GATED", "corrosion_score", 0.8, True, "intake_cam"),
        _row("DECON_DONE", "residual_bq_cm2", 1.0, False, "decon_booth"),
        _row("STORAGE_TRANSIT", "impact_g", 0.8, False, "forklift_b"),
    ]


def test_unalarmed_suspect_is_reference_only_and_never_changes_alarm_fields():
    c = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=_strong_fault_rows(),
                           dose_trend={"latest_msvh": None}, contradictions=[])
    assert c["unalarmed_suspect"] is True and c["suspect_cause"] == "INTAKE_DEFECT_PASS_THROUGH"
    # 알람이 없으므로 경고·조치 등급·가설은 그대로 (참고용 표시일 뿐)
    assert c["root_cause"] == "NORMAL" and c["action_tier"] == "MONITOR" and c["detection_triggers"] == []


def test_no_suspect_when_alarmed_or_when_everything_is_normal():
    alarmed = _strong_fault_rows() + [_row("FIXED_SENSOR_ALARM", "alarm", 1.0, True, "wall_sensor")]
    c = build_causal_chain(serial="s", intake_dose=0.3, grade_limit=0.5, telemetry_list=alarmed,
                           dose_trend={"latest_msvh": None}, contradictions=[])
    assert c["unalarmed_suspect"] is False and c["root_cause"] != "NORMAL"
    normal = [_row("INTAKE_GATED", "intake_dose_msvh", 0.2, False), _row("STORAGE_TRANSIT", "impact_g", 0.5, False)]
    c2 = build_causal_chain(serial="s", intake_dose=0.2, grade_limit=0.5, telemetry_list=normal,
                            dose_trend={"latest_msvh": None}, contradictions=[])
    assert c2["unalarmed_suspect"] is False


def test_suspect_threshold_keeps_false_suspects_on_normal_drums_rare():
    rep = run_eval(n_drums=600, fault_prob=0.7, seed=4)["unalarmed_suspects"]
    assert rep["false_suspect_rate"] <= 0.03          # 정상 드럼에 거의 안 붙는다
    assert rep["precision_of_cause"] >= 0.9            # 붙었다면 원인이 거의 맞다


# ── 장비 상태 전파 ──

def _eq_rows(serial, minute, equipment, anomaly):
    ts = f"2026-12-19 09:{minute // 60:02d}:{minute % 60:02d}"
    return {"serial_no": serial, "stage": "STORAGE_TRANSIT", "robot_id": equipment, "metric": "impact_g",
            "value": 2.0 if anomaly else 0.4, "anomaly": 1 if anomaly else 0, "occurred_at": ts}


def test_equipment_priors_rise_after_neighbor_anomaly_streak_and_exclude_self():
    from nuclear_patrol_kg.equipment_context import equipment_priors
    tel = {f"D{i:02d}": [_eq_rows(f"D{i:02d}", i, "forklift_b", i in (10, 11, 12, 13, 14, 15))] for i in range(30)}
    pri = equipment_priors(tel)
    near = pri["D12"]["prior"]["TRANSIT_IMPACT_DAMAGE"]        # 이상이 이어지는 구간 안 (자기 자신은 이웃에서 제외)
    far = pri["D28"]["prior"]["TRANSIT_IMPACT_DAMAGE"]         # 정상 구간
    assert near > 0.4 > far and far < 0.2


def test_equipment_priors_ignore_self_anomaly_and_sparse_neighbors():
    from nuclear_patrol_kg.equipment_context import equipment_priors
    only_self = {f"D{i:02d}": [_eq_rows(f"D{i:02d}", i, "forklift_b", i == 5)] for i in range(20)}
    assert equipment_priors(only_self)["D05"]["prior"]["TRANSIT_IMPACT_DAMAGE"] < 0.2
    assert equipment_priors({"D00": [_eq_rows("D00", 0, "forklift_b", True)]}) == {}
    assert equipment_priors({f"D{i}": [_eq_rows(f"D{i}", i, "nova_carter", True)] for i in range(20)}) == {}


def test_all_equipment_anomalous_everywhere_is_not_read_as_degradation():
    # 고장이 흔한 환경: 모든 드럼이 이상이면 평소 비율이 높다고 보고 열화로 단정하지 않는다
    from nuclear_patrol_kg.equipment_context import equipment_priors
    tel = {f"D{i:02d}": [_eq_rows(f"D{i:02d}", i, "forklift_b", i % 2 == 0)] for i in range(40)}
    pri = equipment_priors(tel)
    assert max(v["prior"]["TRANSIT_IMPACT_DAMAGE"] for v in pri.values()) < 0.4


def test_equipment_context_helps_recall_without_raising_false_suspects_much():
    from nuclear_patrol_kg.causal_eval import run_line_eval
    r = run_line_eval(n_drums=1200, seed=2, episode_prob=0.01)
    a, b = r["no_context"], r["with_context"]
    assert b["missed_recall"] > a["missed_recall"]
    assert b["false_suspect_rate"] <= a["false_suspect_rate"] + 0.02
    assert b["alarmed_top1"] >= a["alarmed_top1"] - 0.005


def test_equipment_context_does_not_change_alarm_fields_when_no_evidence_for_cause():
    rows = [_row("INTAKE_GATED", "intake_dose_msvh", 0.2, False), _row("STORAGE_TRANSIT", "impact_g", 0.5, False)]
    ctx = {"prior": {"TRANSIT_IMPACT_DAMAGE": 0.5}, "degraded": {"forklift_b": 0.9}}
    c = build_causal_chain(serial="s", intake_dose=0.2, grade_limit=0.5, telemetry_list=rows,
                           dose_trend={"latest_msvh": None}, contradictions=[], equipment_context=ctx)
    assert c["root_cause"] == "NORMAL" and c["action_tier"] == "MONITOR" and c["unalarmed_suspect"] is False


def test_collector_orders_drums_in_time_in_every_mode_and_never_in_the_future(tmp_path):
    import sqlite3
    from datetime import timezone
    serials = [f"2026{z}{i:05d}" for z in (1, 2) for i in range(30)]
    for mode, kw in (("hybrid", {}), ("random", {}), ("random", {"episode_prob": 0.05, "miss_prob": 0.2, "alarm_prob": 0.5})):
        path = tmp_path / f"{mode}_{len(kw)}.sqlite"
        col = TelemetryArchiveCollector(path, injection_mode=mode, anomaly_rate=0.1, seed=3, **kw)
        assert col.seed_facility_baseline(serials) > 0
        con = sqlite3.connect(path)
        first = dict(con.execute("select serial, min(occurred_at) from process_telemetry group by serial").fetchall())
        ordered = [first[s] for s in sorted(first)]
        assert ordered == sorted(ordered) and len(set(ordered)) == len(ordered)      # 드럼마다 시각이 다르고 시리얼 순서가 처리 순서
        last = con.execute("select max(occurred_at) from process_telemetry").fetchone()[0]
        now = datetime.now(timezone.utc).replace(tzinfo=None).strftime("%Y-%m-%d %H:%M:%S")
        assert last <= now                                                           # 미래 시각을 넣지 않는다


# ── 실제 시뮬 이벤트 수집 (arm1 palletize · arm3 bolt_done) ──

def _history_db(tmp_path):
    import sqlite3
    path = tmp_path / "drums.db"
    con = sqlite3.connect(path)
    con.execute("CREATE TABLE drum_history(id INTEGER PRIMARY KEY, serial TEXT, stage TEXT, container TEXT, detail_json TEXT)")
    con.executemany("INSERT INTO drum_history(serial, stage, container, detail_json) VALUES (?,?,?,?)", [
        ("2026001001", "INTAKE_GATED", None, '{"drum_index": 1}'),
        ("2026001002", "INTAKE_GATED", None, '{"drum_index": 2}'),
        ("2026900001", "STORAGE_SEED", "overpack:3", "{}"),   # 매니저의 오버팩 번호는 시뮬 번호와 달라 쓰지 않는다
        ("2026001009", "INTAKE_GATED", None, '{"drum_index": 2}'),   # 다음 실행에서 같은 번호가 다시 쓰이면 최신이 이긴다
    ])
    con.commit(); con.close()
    return path


def _collector(tmp_path):
    return TelemetryArchiveCollector(tmp_path / "a.sqlite", injection_mode="off", drums_db_path=_history_db(tmp_path))


def _rows(tmp_path):
    import sqlite3
    con = sqlite3.connect(tmp_path / "a.sqlite")
    return con.execute("select serial, stage, metric_name, metric_value, anomaly_flag, ground_truth_cause from process_telemetry order by id").fetchall()


def test_real_arm1_event_maps_drum_number_to_latest_serial_and_flags_drops(tmp_path):
    c = _collector(tmp_path)
    assert c.ingest_arm1_event({"op": "palletize", "index": 2, "outcome": "dropped", "record": {"place_tilt_deg": 5.5}})
    assert c.ingest_arm1_event({"op": "palletize", "index": 1, "outcome": "placed", "record": {"place_tilt_deg": 1.2}})
    rows = _rows(tmp_path)
    assert ("2026001009", "PALLETIZED", "palletize_dropped", 1.0, 1, None) in rows
    assert ("2026001009", "PALLETIZED", "place_tilt_deg", 5.5, 1, None) in rows
    assert ("2026001001", "PALLETIZED", "palletize_dropped", 0.0, 0, None) in rows
    assert ("2026001001", "PALLETIZED", "place_tilt_deg", 1.2, 0, None) in rows      # 실측 이벤트에는 정답 라벨을 지어내지 않는다


def test_real_arm3_bolt_event_uses_overpack_lookup_and_sim_seat_band(tmp_path):
    c = _collector(tmp_path)
    c.note_arm2_event({"op": "pack", "unit": 3, "index": 1, "outcome": "started"})       # 시뮬 오버팩 #3 = 드럼 #1
    ok = {"outcome": "bolt_done", "unit": 3, "bolt": 0, "seated": True, "record": {"head_error_mm": -0.74, "stopped_by": "depth"}}
    bad = {"outcome": "bolt_done", "unit": 3, "bolt": 1, "seated": False, "record": {"head_error_mm": 3.4, "stopped_by": "timeout"}}
    assert c.ingest_arm3_event(ok) and c.ingest_arm3_event(bad)
    rows = _rows(tmp_path)
    assert ("2026001001", "SEALED", "bolt_head_error_mm", -0.74, 0, None) in rows
    assert ("2026001001", "SEALED", "bolt_head_error_mm", 3.4, 1, None) in rows


def test_real_events_are_skipped_when_serial_or_fields_are_missing(tmp_path):
    c = _collector(tmp_path)
    assert not c.ingest_arm1_event({"op": "palletize", "index": 99, "outcome": "placed"})            # 이력에 없는 번호
    assert not c.ingest_arm1_event({"op": "palletize", "index": 1, "outcome": "started"})            # 결과가 아닌 이벤트
    assert not c.ingest_arm3_event({"outcome": "bolt_done", "unit": 8, "record": {"head_error_mm": 0.0}})   # 포장 이벤트를 못 본 오버팩
    c.note_arm2_event({"op": "pack", "unit": 3, "index": 1})
    assert not c.ingest_arm3_event({"outcome": "bolt_done", "unit": 3, "record": {}})                 # 높이 오차 없음
    c.note_arm2_event({"op": "lid", "unit": 5, "index": 2})                                          # 포장(pack)이 아닌 이벤트는 익히지 않는다
    assert c.serial_for_overpack(5) is None
    no_db = TelemetryArchiveCollector(tmp_path / "b.sqlite", injection_mode="off")
    assert not no_db.ingest_arm1_event({"op": "palletize", "index": 1, "outcome": "dropped"})
    assert _rows(tmp_path) == []


def test_real_event_evidence_points_to_the_right_cause():
    ev = evidence_from_telemetry([{"metric_name": "bolt_head_error_mm", "anomaly": 1}, {"metric_name": "place_tilt_deg", "anomaly": 0}])
    out = rank_causes(ev, DEFAULT_MODEL)
    assert out["candidates"][0]["cause"] == "SEAL_FASTENING_DEFECT"
    ev2 = evidence_from_telemetry([{"metric_name": "palletize_dropped", "anomaly": 1}])
    assert rank_causes(ev2, DEFAULT_MODEL)["candidates"][0]["cause"] == "ARM_HANDLING_DAMAGE"
