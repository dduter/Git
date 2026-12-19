"""랜덤 고장 시나리오 생성기 (순수 파이썬). 수집기 `random` 모드와 정확도 검증(`causal_eval`)이 함께 씁니다.

목적은 "추측이 정답을 맞히는가"를 의미 있게 재는 것입니다. 원인마다 고정된 지표 묶음을 그대로 찍어 내면
역추적이 같은 묶음을 그대로 읽기만 해도 100% 가 나와 검증이 되지 않습니다. 그래서 아래 어려움을 넣습니다.

- 부분 관측 : 원인이 켜져도 증상 지표가 확률적으로만 이상으로 나옵니다 (`CAUSE_WORLD` 의 p).
- 공유 증상 : `dent_score`, `surface_bq_cm2`, `corrosion_score`, `dose_rise` 는 여러 원인에서 나옵니다.
- 오탐     : 원인과 무관한 지표가 `decoy_prob` 로 이상으로 나옵니다 (정답 라벨 없음).
- 복합 고장 : `multi_prob` 로 두 원인이 동시에 켜집니다.
- 공정 순서 : 원인에 따라 단계 누락 · 역순 · 대기 초과가 섞입니다 (`seq_fault_prob`).

`CAUSE_WORLD` 는 이 시뮬레이션이 만드는 "세계"이고, 추론 모델의 기본 CPT(`causal_bayes._DEFAULT_P`)와 일부러 다른 값입니다.
추론 쪽은 이 값을 보지 못하고, 정답 라벨 일부로 `fit_model` 해서 따라갑니다.
"""

from __future__ import annotations

from datetime import datetime, timedelta
import random
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

# 지표 → (단계, 장비, 단위, 하한, 상한, 정상 범위). 임계값은 METRIC_THRESHOLDS 와 같은 값입니다.
METRIC_SPECS: Dict[str, Tuple[str, str, str, Optional[float], Optional[float], Tuple[float, float]]] = {
    "intake_dose_msvh": ("INTAKE_GATED", "intake_gate", "mSv/h", None, 0.50, (0.15, 0.40)),
    "dent_score": ("INTAKE_GATED", "intake_cam", "", None, 0.5, (0.02, 0.32)),
    "corrosion_score": ("INTAKE_GATED", "intake_cam", "", None, 0.5, (0.02, 0.32)),
    "residual_bq_cm2": ("DECON_DONE", "decon_booth", "Bq/cm2", None, 4.0, (0.4, 2.8)),
    "grip_force_n": ("PALLETIZED", "arm1_fanuc", "N", None, 600.0, (380.0, 560.0)),
    "bolt_torque_nm": ("SEALED", "arm3_doosan", "Nm", 35.0, 55.0, (39.0, 51.0)),
    "lid_gap_mm": ("SEALED", "arm3_doosan", "mm", None, 0.8, (0.1, 0.6)),
    "travel_speed_mps": ("STORAGE_TRANSIT", "forklift_b", "m/s", None, 1.20, (0.65, 1.05)),
    "max_tilt_deg": ("STORAGE_TRANSIT", "forklift_b", "deg", None, 8.0, (1.0, 6.0)),
    "impact_g": ("STORAGE_TRANSIT", "forklift_b", "g", None, 2.0, (0.3, 1.6)),
    "temp_c": ("PATROL_CONFIRMED", "nova_carter", "C", None, 45.0, (20.0, 38.0)),
    "voc_ppm": ("PATROL_CONFIRMED", "nova_carter", "ppm", None, 10.0, (1.0, 7.5)),
    "moisture_pct": ("PATROL_CONFIRMED", "nova_carter", "%", None, 60.0, (20.0, 48.0)),
    "surface_bq_cm2": ("PATROL_CONFIRMED", "nova_carter", "Bq/cm2", None, 4.0, (0.3, 3.0)),
}
STAGE_SEQUENCE: Sequence[str] = (
    "INTAKE_GATED", "DECON_DONE", "PALLETIZED", "SEALED", "STORAGE_TRANSIT", "PATROL_CONFIRMED",
)
STEP_SEC = 60.0
# 연속한 두 드럼이 같은 단계를 지나는 시각 간격 (반입 라인 처리 간격). 같은 시각으로 두면 '앞뒤 이웃' 순서가 사라집니다.
DRUM_GAP_SEC = 300.0

# 원인 → {지표: 이상으로 나올 확률}, 그리고 선량 상승 확률 `dose_rise`
CAUSE_WORLD: Dict[str, Dict[str, float]] = {
    "TRANSIT_IMPACT_DAMAGE": {"travel_speed_mps": 0.65, "max_tilt_deg": 0.75, "impact_g": 0.70,
                              "dent_score": 0.55, "dose_rise": 0.35},
    "ARM_HANDLING_DAMAGE": {"grip_force_n": 0.75, "dent_score": 0.40, "dose_rise": 0.20},
    "SEAL_FASTENING_DEFECT": {"bolt_torque_nm": 0.80, "lid_gap_mm": 0.70, "voc_ppm": 0.30, "dose_rise": 0.55},
    "DECON_INSUFFICIENT": {"residual_bq_cm2": 0.85, "surface_bq_cm2": 0.70, "dose_rise": 0.25},
    "INTAKE_DEFECT_PASS_THROUGH": {"intake_dose_msvh": 0.85, "dent_score": 0.65, "corrosion_score": 0.55,
                                   "surface_bq_cm2": 0.35, "dose_rise": 0.15},
    "CONTAINMENT_DEGRADATION": {"temp_c": 0.70, "voc_ppm": 0.75, "moisture_pct": 0.50,
                                "surface_bq_cm2": 0.45, "corrosion_score": 0.50, "dose_rise": 0.75},
}
# 원인 → 순서 결함 종류 (그 원인이 켜졌을 때 seq_fault_prob 로 발생)
CAUSE_SEQ_FAULT: Dict[str, str] = {
    "SEAL_FASTENING_DEFECT": "skip_SEALED",
    "ARM_HANDLING_DAMAGE": "order",
    "TRANSIT_IMPACT_DAMAGE": "dwell",
    "CONTAINMENT_DEGRADATION": "dwell",
}


def _fmt(t: datetime) -> str:
    return t.strftime("%Y-%m-%d %H:%M:%S")


def _normal_value(rng: random.Random, metric: str) -> float:
    lo, hi = METRIC_SPECS[metric][5]
    return round(rng.uniform(lo, hi), 3)


def _anomalous_value(rng: random.Random, tmin: Optional[float], tmax: Optional[float]) -> float:
    # 임계값을 살짝 넘긴 경계 사례가 섞이도록 1.05 ~ 1.9 배
    if tmax is not None and (tmin is None or rng.random() < 0.7):
        return round(tmax * rng.uniform(1.05, 1.9), 3)
    return round(tmin * rng.uniform(0.45, 0.93), 3)  # type: ignore[operator]


def _is_anom(value: float, tmin: Optional[float], tmax: Optional[float]) -> bool:
    return (tmin is not None and value < tmin) or (tmax is not None and value > tmax)


def baseline_rows(
    rng: random.Random, t0: datetime, *, intake_range: Optional[Tuple[float, float]] = None,
    intake_max: Optional[float] = None, skip_stage: Optional[str] = None,
) -> List[Dict[str, Any]]:
    """정상 드럼 한 개의 전 공정 텔레메트리 (단계별 시각 포함). 반입 선량 한도는 등급별(`intake_max`)로 바꿉니다."""
    rows: List[Dict[str, Any]] = []
    for i, stage in enumerate(STAGE_SEQUENCE):
        if stage == skip_stage:
            continue
        for metric, (st, robot, unit, tmin, tmax, _) in METRIC_SPECS.items():
            if st != stage:
                continue
            value = _normal_value(rng, metric)
            if metric == "intake_dose_msvh" and intake_range:
                value = round(rng.uniform(*intake_range), 3)
            if metric == "intake_dose_msvh" and intake_max is not None:
                tmax = intake_max
            rows.append({
                "occurred_at": _fmt(t0 + timedelta(seconds=STEP_SEC * i)), "stage": stage, "robot_id": robot,
                "metric_name": metric, "metric_value": value, "unit": unit,
                "threshold_min": tmin, "threshold_max": tmax, "anomaly": False, "ground_truth_cause": None,
            })
    return rows


def generate_drum(
    rng: random.Random,
    serial: str,
    t0: datetime,
    *,
    intake_range: Optional[Tuple[float, float]] = None,
    intake_max: Optional[float] = None,
    fault_prob: float = 0.8,
    multi_prob: float = 0.25,
    decoy_prob: float = 0.04,
    seq_fault_prob: float = 0.30,
    alarm_prob: float = 0.85,
    force_causes: Optional[Sequence[str]] = None,
    miss_prob: float = 0.0,
    world: Optional[Dict[str, Dict[str, float]]] = None,
) -> Dict[str, Any]:
    """드럼 1개의 시나리오. `causes`=실제로 켜진 원인(정답), `rows`=텔레메트리, `dose_rise`=선량 상승 여부, `silent`=증상 없음."""
    w = world or CAUSE_WORLD
    active: List[str] = []
    if force_causes is not None:  # 장비 열화 구간처럼 호출한 쪽이 원인을 정함
        active = [c for c in force_causes if c in w]
    elif rng.random() < fault_prob:
        active.append(rng.choice(list(w)))
        if rng.random() < multi_prob:
            active.append(rng.choice([c for c in w if c != active[0]]))

    seq_fault: Optional[str] = None
    for c in active:
        kind = CAUSE_SEQ_FAULT.get(c)
        if kind and rng.random() < seq_fault_prob:
            seq_fault = kind
            break

    rows = baseline_rows(
        rng, t0, intake_range=intake_range, intake_max=intake_max,
        skip_stage="SEALED" if seq_fault == "skip_SEALED" else None,
    )
    index = {(r["stage"], r["metric_name"]): r for r in rows}

    dose_rise = False
    emitters: Dict[str, str] = {}
    for c in active:
        for metric, p in w[c].items():
            if rng.random() >= p:
                continue
            if metric == "dose_rise":
                dose_rise = True
                continue
            emitters.setdefault(metric, c)
    for metric, c in emitters.items():
        row = index.get((METRIC_SPECS[metric][0], metric))
        if row is None:  # 건너뛴 단계의 지표
            continue
        row["metric_value"] = _anomalous_value(rng, row["threshold_min"], row["threshold_max"])
        row["anomaly"] = _is_anom(row["metric_value"], row["threshold_min"], row["threshold_max"])
        row["ground_truth_cause"] = c if row["anomaly"] else None

    for metric in METRIC_SPECS:  # 오탐: 원인과 무관한 이상 (라벨 없음)
        if metric in emitters:
            continue
        row = index.get((METRIC_SPECS[metric][0], metric))
        if row is not None and rng.random() < decoy_prob:
            row["metric_value"] = _anomalous_value(rng, row["threshold_min"], row["threshold_max"])
            row["anomaly"] = _is_anom(row["metric_value"], row["threshold_min"], row["threshold_max"])

    if seq_fault == "order":  # PALLETIZED 시각을 SEALED 뒤로 보냄
        late = _fmt(t0 + timedelta(seconds=STEP_SEC * 3 + 30))
        for r in rows:
            if r["stage"] == "PALLETIZED":
                r["occurred_at"] = late
    elif seq_fault == "dwell":  # 밀봉 후 이송까지 허용 시간(900s)을 넘겨 방치
        shift = timedelta(seconds=1500)
        for r in rows:
            if r["stage"] in ("STORAGE_TRANSIT", "PATROL_CONFIRMED"):
                r["occurred_at"] = _fmt(datetime.strptime(r["occurred_at"], "%Y-%m-%d %H:%M:%S") + shift)

    # 측정 누락: 센서·통신 문제로 기록이 비는 경우 (정답 라벨이 붙은 이상 행이 빠지면 그 증상은 안 보임)
    if miss_prob > 0:
        # 단계가 지나갔다는 기록(단계당 한 줄)은 남기고 나머지 지표만 빠뜨립니다 (단계 전체가 사라지면 순서 검사가 "건너뜀"으로 오해)
        keep_one = {}
        for r in rows:
            keep_one.setdefault(r["stage"], []).append(r)
        kept_marker = {st: rng.choice(rs) for st, rs in keep_one.items()}
        rows = [r for r in rows if r is kept_marker[r["stage"]] or rng.random() >= miss_prob]

    # 고정 센서가 고장 드럼을 감지해 역추적을 시작시키는 알람 (놓치는 경우도 있어 alarm_prob). 알람 행에는 정답 라벨이 없다.
    alarmed = bool(active) and rng.random() < alarm_prob
    if alarmed:
        rows.append({
            "occurred_at": rows[-1]["occurred_at"], "stage": "FIXED_SENSOR_ALARM", "robot_id": "wall_sensor",
            "metric_name": "alarm", "metric_value": 1.0, "unit": "", "threshold_min": None, "threshold_max": 0.5,
            "anomaly": True, "ground_truth_cause": None,
        })

    truth: Set[str] = set(active)
    explained = {r["ground_truth_cause"] for r in rows if r["ground_truth_cause"]}
    return {
        "serial": serial,
        "causes": sorted(truth),
        "rows": rows,
        "dose_rise": dose_rise,
        "seq_fault": seq_fault,
        # 증상이 하나도 안 보이는 고장 (선량·순서 증거도 없음) = 어떤 추론으로도 못 맞힘
        "alarmed": alarmed,
        "silent": bool(truth) and not explained and not dose_rise and seq_fault is None,
    }


# 장비 → 그 장비가 열화하면 켜지는 원인 (equipment_context.EQUIPMENT_CAUSE 와 같은 대응이지만 생성기가 독립적으로 가짐)
WORLD_EQUIPMENT_CAUSE: Dict[str, str] = {
    "forklift_b": "TRANSIT_IMPACT_DAMAGE",
    "arm1_fanuc": "ARM_HANDLING_DAMAGE",
    "arm3_doosan": "SEAL_FASTENING_DEFECT",
    "decon_booth": "DECON_INSUFFICIENT",
    "intake_cam": "INTAKE_DEFECT_PASS_THROUGH",
}


def generate_line(
    rng: random.Random,
    n_drums: int,
    t0: datetime,
    *,
    base_fault_prob: float = 0.08,
    episode_prob: float = 0.04,
    episode_len: Tuple[int, int] = (6, 14),
    p_cause_in_episode: float = 0.65,
    miss_prob: float = 0.30,
    gap_sec: float = DRUM_GAP_SEC,
    decoy_prob: float = 0.04,
    seq_fault_prob: float = 0.30,
    alarm_prob: float = 0.85,
    serials: Optional[Sequence[str]] = None,
    drum_kwargs: Optional[Callable[[str], Dict[str, Any]]] = None,
) -> List[Dict[str, Any]]:
    """반입 순서대로 드럼 n 개. 장비가 열화하는 구간(에피소드)에서는 그 장비를 거친 드럼이 연달아 영향을 받습니다.

    - 평소에는 `base_fault_prob` 로 드럼마다 독립 고장.
    - 장비마다 `episode_prob` 로 열화 구간이 시작되고 `episode_len` 개 드럼 동안 이어지며, 구간 중 드럼은 `p_cause_in_episode` 로
      그 장비의 원인이 켜집니다 (지표는 `CAUSE_WORLD` 확률로 보이므로 증상이 비어 보일 수 있습니다).
    - `miss_prob` 로 측정 기록이 누락됩니다 (센서·통신 문제).
    - 드럼별 `episode_equipment` 에 구간 중이던 장비를 남겨 둡니다 (정답 분석용, 추론 쪽에는 주지 않습니다).
    - `serials` 를 주면 그 순서대로 시리얼을 쓰고(`n_drums` 무시), `drum_kwargs(serial)` 로 드럼별 `generate_drum` 인자(예: 선량 범위)를 더합니다.
    """
    names = list(serials) if serials is not None else [f"L{i:05d}" for i in range(n_drums)]
    n_drums = len(names)
    until: Dict[str, int] = {eq: -1 for eq in WORLD_EQUIPMENT_CAUSE}
    out: List[Dict[str, Any]] = []
    for i in range(n_drums):
        for eq in WORLD_EQUIPMENT_CAUSE:
            if until[eq] < i and rng.random() < episode_prob:
                until[eq] = i + rng.randint(*episode_len) - 1
        forced: List[str] = []
        in_ep: List[str] = []
        for eq, cause in WORLD_EQUIPMENT_CAUSE.items():
            if i <= until[eq]:
                in_ep.append(eq)
                if rng.random() < p_cause_in_episode and cause not in forced:
                    forced.append(cause)
        if not forced and rng.random() < base_fault_prob:
            forced.append(rng.choice(list(CAUSE_WORLD)))
        sc = generate_drum(
            rng, names[i], t0 + timedelta(seconds=gap_sec * i), force_causes=forced, miss_prob=miss_prob,
            decoy_prob=decoy_prob, seq_fault_prob=seq_fault_prob, alarm_prob=alarm_prob,
            **(drum_kwargs(names[i]) if drum_kwargs else {}),
        )
        sc["episode_equipment"] = in_ep
        out.append(sc)
    return out
