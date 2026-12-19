"""다중 원인 확률 추론 (leaky noisy-OR 베이지안 네트워크, 순수 파이썬).

규칙표(`PROCESS_CAUSAL_RULES`)는 "이상 지표가 가장 많이 걸린 규칙 1개"만 고릅니다. 그래서 여러 원인에 걸치는
공유 증상(`dent_score` 등), 원인과 무관한 오탐 이상치, 두 원인이 동시에 생긴 복합 고장에서 틀립니다.
여기서는 원인마다 켜짐/꺼짐 변수 C_i 를 두고, 지표 M_j 가 이상일 확률을 noisy-OR 로 계산합니다.

    P(M_j = 이상 | 켜진 원인 집합 S) = 1 - (1 - leak_j) * Π_{i∈S} (1 - p_ij)

- p_ij : 원인 i 가 켜졌을 때 지표 j 가 이상으로 나올 확률 (CPT)
- leak_j: 어떤 원인도 없을 때의 오탐 확률
- 관측은 "이상인 지표"뿐 아니라 "정상으로 측정된 지표"도 증거로 씁니다 (측정했는데 정상이면 그 증상의 원인은 덜 의심).
- 원인 6개는 부분집합 64개를 모두 세어 정확히 계산합니다 (근사 없음). 복합 고장도 이 안에서 나옵니다.

방법의 출처 (모델 구조만 가져왔고 수치는 이 프로젝트 시뮬레이션 기준입니다):
- Heckerman, "A Tractable Inference Algorithm for Diagnosing Multiple Diseases" (UAI 1989): 원인(질병)을 서로 독립인
  이진 변수로 두고 noisy-OR 로 증상을 만드는 다중 원인 진단 구조. 원문은 근사 없는 빠른 계산(quickscore)을 쓰고, 여기서는
  원인이 6개뿐이라 64개 조합을 그대로 셉니다. (확인함)
- Pearl, *Probabilistic Reasoning in Intelligent Systems* (1988): noisy-OR 모델. (원문 미확인)
"""

from __future__ import annotations

from collections import defaultdict
from itertools import product
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

CAUSES: Tuple[str, ...] = (
    "TRANSIT_IMPACT_DAMAGE",
    "ARM_HANDLING_DAMAGE",
    "SEAL_FASTENING_DEFECT",
    "DECON_INSUFFICIENT",
    "INTAKE_DEFECT_PASS_THROUGH",
    "CONTAINMENT_DEGRADATION",
)

# 전문가 초기값. 정답 라벨이 쌓이면 `fit_cpt` 로 덮어씁니다 (CPT 는 코드가 아니라 데이터로 보정하는 값).
_DEFAULT_P: Dict[str, Dict[str, float]] = {
    "TRANSIT_IMPACT_DAMAGE": {
        "travel_speed_mps": 0.80, "max_tilt_deg": 0.70, "impact_g": 0.80, "fork_shock_g": 0.70,
        "dent_score": 0.50, "dose_rise": 0.30, "seq_skip_STORAGE_TRANSIT": 0.30, "seq_dwell": 0.20,
    },
    "ARM_HANDLING_DAMAGE": {
        "grip_force_n": 0.85, "arm_impact_g": 0.60, "dent_score": 0.45, "dose_rise": 0.25,
        "palletize_dropped": 0.90, "place_tilt_deg": 0.60,  # 실제 시뮬 이벤트에서 오는 지표 (초기값, 실측 라벨이 쌓이면 보정)
        "seq_skip_PACKED": 0.40, "seq_order": 0.25,
    },
    "SEAL_FASTENING_DEFECT": {
        "bolt_torque_nm": 0.85, "lid_gap_mm": 0.85, "voc_ppm": 0.25, "dose_rise": 0.60,
        "bolt_head_error_mm": 0.85,  # 실제 시뮬 이벤트에서 오는 지표 (초기값)
        "seq_skip_SEALED": 0.90, "seq_order": 0.25,
    },
    "DECON_INSUFFICIENT": {
        "residual_bq_cm2": 0.90, "surface_bq_cm2": 0.60, "dose_rise": 0.30,
        "seq_skip_DECON_DONE": 0.80,
    },
    "INTAKE_DEFECT_PASS_THROUGH": {
        "intake_dose_msvh": 0.90, "dent_score": 0.60, "corrosion_score": 0.60, "surface_bq_cm2": 0.40,
        "seq_skip_INTAKE_GATED": 0.90,
    },
    "CONTAINMENT_DEGRADATION": {
        "temp_c": 0.80, "voc_ppm": 0.80, "moisture_pct": 0.60, "surface_bq_cm2": 0.50,
        "corrosion_score": 0.45, "dose_rise": 0.70, "seq_dwell": 0.35,
    },
}
DEFAULT_LEAK = 0.03
DEFAULT_PRIOR = 0.15  # 감지 트리거가 걸린 드럼에서 각 원인이 켜져 있을 사전 확률
MIN_P = 0.01
MAX_P = 0.98


class CausalModel:
    """원인×지표 CPT, 지표별 leak, 원인별 사전 확률."""

    def __init__(
        self,
        p: Optional[Mapping[str, Mapping[str, float]]] = None,
        leak: Optional[Mapping[str, float]] = None,
        prior: Optional[Mapping[str, float]] = None,
        default_leak: float = DEFAULT_LEAK,
    ) -> None:
        src = p if p is not None else _DEFAULT_P
        self.p: Dict[str, Dict[str, float]] = {c: dict(src.get(c, {})) for c in CAUSES}
        self.leak: Dict[str, float] = dict(leak or {})
        self.default_leak = float(default_leak)
        self.prior: Dict[str, float] = {c: float((prior or {}).get(c, DEFAULT_PRIOR)) for c in CAUSES}

    @property
    def metrics(self) -> List[str]:
        names = {m for row in self.p.values() for m in row}
        names |= set(self.leak)
        return sorted(names)

    def leak_of(self, metric: str) -> float:
        return self.leak.get(metric, self.default_leak)

    def p_of(self, cause: str, metric: str) -> float:
        return self.p.get(cause, {}).get(metric, 0.0)


DEFAULT_MODEL = CausalModel()


def _subset_loglik(model: CausalModel, active: Sequence[str], evidence: Mapping[str, int]) -> float:
    ll = 0.0
    for metric, obs in evidence.items():
        q = 1.0 - model.leak_of(metric)  # 이상이 안 나올 확률 = Π(1-p)
        for c in active:
            q *= 1.0 - model.p_of(c, metric)
        q = min(max(q, 1e-9), 1.0 - 1e-9)
        ll += math.log(1.0 - q) if obs else math.log(q)
    return ll


def rank_causes(
    evidence: Mapping[str, int],
    model: Optional[CausalModel] = None,
    *,
    prior: Optional[Any] = None,
    top_k: int = 3,
) -> Dict[str, Any]:
    """증거(`{지표: 1(이상)|0(정상)}`)로 각 원인이 켜져 있을 사후 확률을 계산합니다.

    반환: `candidates`(확률 내림차순, 지표별 근거 포함), `p_no_fault`, `map_set`(가장 그럴듯한 원인 조합),
    `unmapped`(모델이 모르는 지표 — 판단에 쓰지 않음).
    """
    m = model or DEFAULT_MODEL
    known = set(m.metrics)
    ev = {k: int(bool(v)) for k, v in evidence.items() if k in known}
    unmapped = sorted(k for k in evidence if k not in known)

    if isinstance(prior, Mapping):  # 원인별 사전확률 (장비 상태 전파 등). 빠진 원인은 모델 기본값
        priors = {c: min(0.99, max(0.001, float(prior.get(c, m.prior[c])))) for c in CAUSES}
    else:
        priors = {c: (float(prior) if prior is not None else m.prior[c]) for c in CAUSES}
    log_post: Dict[Tuple[int, ...], float] = {}
    for bits in product((0, 1), repeat=len(CAUSES)):
        active = [c for c, b in zip(CAUSES, bits) if b]
        lp = sum(math.log(priors[c]) if b else math.log(1.0 - priors[c]) for c, b in zip(CAUSES, bits))
        log_post[bits] = lp + _subset_loglik(m, active, ev)
    top = max(log_post.values())
    weights = {k: math.exp(v - top) for k, v in log_post.items()}
    z = sum(weights.values())

    marg = {c: 0.0 for c in CAUSES}
    for bits, w in weights.items():
        for c, b in zip(CAUSES, bits):
            if b:
                marg[c] += w / z
    map_bits = max(weights, key=weights.get)
    anomalous = sorted(k for k, v in ev.items() if v)

    candidates: List[Dict[str, Any]] = []
    for c in sorted(CAUSES, key=lambda x: marg[x], reverse=True):
        support = [k for k in anomalous if m.p_of(c, k) >= 0.2]
        candidates.append({"cause": c, "probability": round(marg[c], 4), "evidence_for": support})
    return {
        "candidates": candidates[: max(1, int(top_k))],
        "all_probabilities": {c: round(marg[c], 4) for c in CAUSES},
        "p_no_fault": round(weights[(0,) * len(CAUSES)] / z, 4),
        "map_set": [c for c, b in zip(CAUSES, map_bits) if b],
        "unmapped": unmapped,
    }


def evidence_from_telemetry(
    telemetry: Iterable[Mapping[str, Any]],
    *,
    dose_rise: Optional[bool] = None,
    sequence_codes: Iterable[str] = (),
    seq_observed: Optional[Iterable[str]] = None,
) -> Dict[str, int]:
    """텔레메트리 행에서 지표별 증거를 만듭니다. 같은 지표가 여러 번 나오면 한 번이라도 이상이면 이상으로 봅니다."""
    ev: Dict[str, int] = {}
    for t in telemetry:
        name = str(t.get("metric_name") or "").strip()
        if not name:
            continue
        ev[name] = max(ev.get(name, 0), 1 if t.get("anomaly") else 0)
    if dose_rise is not None:
        ev["dose_rise"] = 1 if dose_rise else 0
    for code in seq_observed or ():
        ev.setdefault(code, 0)
    for code in sequence_codes:
        ev[code] = 1
    return ev


def fit_model(
    labeled: Sequence[Tuple[Mapping[str, int], Iterable[str]]],
    *,
    base: Optional[CausalModel] = None,
    pseudo: float = 4.0,
) -> CausalModel:
    """정답 라벨이 붙은 드럼들로 CPT·leak·사전 확률을 보정합니다.

    `labeled` = [(증거 dict, 그 드럼에서 실제로 켜져 있던 원인들)]. 기본 CPT 를 사전분포로 쓰고
    (유사 관측 수 `pseudo`), 관측이 쌓일수록 데이터 쪽으로 이동합니다 (베타 사전분포의 사후 평균).
    기본 CPT 에 없던 (원인, 지표) 쌍도 데이터가 있으면 배웁니다.
    """
    b = base or DEFAULT_MODEL
    n = len(labeled)
    if n == 0:
        return b
    metrics = set(b.metrics)
    for ev, _ in labeled:
        metrics |= set(ev)

    # 원인별 (켜짐 횟수, 지표별 [이상 횟수, 관측 횟수])
    on = {c: 0 for c in CAUSES}
    pair = {c: defaultdict(lambda: [0, 0]) for c in CAUSES}
    off_cnt: Dict[str, List[int]] = defaultdict(lambda: [0, 0])  # 아무 원인도 켜지지 않은 드럼의 지표별 [이상, 관측]
    for ev, causes in labeled:
        cs = {c for c in causes if c in on}
        for c in cs:
            on[c] += 1
        for metric, v in ev.items():
            if not cs:
                off_cnt[metric][0] += int(v)
                off_cnt[metric][1] += 1
            # 원인이 하나일 때만 그 원인의 p 로 귀속 (복합 고장 행은 noisy-OR 가정상 단일 원인 추정에서 제외)
            elif len(cs) == 1:
                (c,) = tuple(cs)
                pair[c][metric][0] += int(v)
                pair[c][metric][1] += 1

    new_p: Dict[str, Dict[str, float]] = {c: {} for c in CAUSES}
    for c in CAUSES:
        for metric in metrics:
            prior_p = b.p_of(c, metric)
            hit, seen = pair[c][metric] if metric in pair[c] else (0, 0)
            # leak 만큼은 원인과 무관하게 이상이 나오므로, 단일 원인 관측의 이상률에서 leak 을 걷어냅니다.
            if seen > 0:
                lk = b.leak_of(metric)
                observed_rate = (hit + pseudo * (prior_p + lk - prior_p * lk)) / (seen + pseudo)
                p = (observed_rate - lk) / max(1.0 - lk, 1e-6)
            else:
                p = prior_p
            if p > MIN_P or prior_p > 0:
                new_p[c][metric] = min(MAX_P, max(0.0 if prior_p == 0 and seen == 0 else MIN_P, p))
    new_leak: Dict[str, float] = dict(b.leak)
    for metric in metrics:
        hit, seen = off_cnt[metric] if metric in off_cnt else (0, 0)
        if seen:
            new_leak[metric] = min(0.5, max(MIN_P / 2, (hit + pseudo * b.leak_of(metric)) / (seen + pseudo)))
    new_prior = {
        c: min(0.9, max(0.01, (on[c] + pseudo * b.prior[c]) / (n + pseudo))) for c in CAUSES
    }
    return CausalModel(new_p, new_leak, new_prior, default_leak=b.default_leak)
