"""원인 추측 정확도 검증 (`patrol_causal_eval`). 고장 비율을 높게 주입해 추측이 정답을 맞히는지 잽니다.

흐름: 시나리오 생성(`fault_injection`) → 학습/시험 분할 → 학습분의 정답 라벨로 확률 모델 보정(`causal_bayes.fit_model`) →
시험분을 (a) 규칙표만, (b) 기본 CPT(보정 전), (c) 보정한 확률 모델로 각각 역추적해 정답과 대조.

정답 판정:
- top-1 : 1순위 추측이 실제로 켜진 원인 중 하나
- top-2 : 상위 2개 안에 실제 원인이 하나라도 있음
- 복합 전부 : 원인이 둘인 드럼에서 상위 2개가 두 원인을 모두 포함
- 증상 없는 고장(silent)은 어떤 방법으로도 맞힐 수 없으므로 분모에서 빼고 개수만 따로 보고합니다.
- 보정 신뢰도: 1순위 확률 구간별 실제 적중률 (확률이 믿을 만한 값인지).
"""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from datetime import datetime
import json
import random
from typing import Any, Dict, List, Optional, Sequence

from .causal_bayes import CAUSES, CausalModel, DEFAULT_MODEL, evidence_from_telemetry, fit_model
from .fault_injection import generate_drum
from .lifecycle import build_causal_chain
from .process_sequence import check_sequence


def _chain_for(scen: Dict[str, Any], *, use_bayes: bool, model: Optional[CausalModel]) -> Dict[str, Any]:
    rows = [dict(r) for r in scen["rows"]]
    # 감지 트리거(고정 센서 알람)가 걸린 뒤의 역추적을 가정합니다. 알람이 이미 들어 있으면(생성기가 넣음) 그대로 씁니다.
    if not scen.get("alarmed"):
        rows.append({"occurred_at": rows[-1]["occurred_at"], "stage": "FIXED_SENSOR_ALARM", "robot_id": "wall_sensor",
                 "metric_name": "alarm", "metric_value": 1.0, "unit": "", "threshold_min": None,
                     "threshold_max": None, "anomaly": True, "ground_truth_cause": None})
    codes = [{"code": "DOSE_RISING_TREND", "severity": "HIGH"}] if scen["dose_rise"] else []
    return build_causal_chain(
        serial=scen["serial"], intake_dose=0.3, grade_limit=0.5, telemetry_list=rows,
        dose_trend={"latest_msvh": 0.9 if scen["dose_rise"] else 0.3, "rising": scen["dose_rise"]},
        contradictions=codes, use_bayes=use_bayes, causal_model=model,
    )


def _labeled(scen: Dict[str, Any]) -> tuple:
    seq = check_sequence([{"stage": r["stage"], "occurred_at": r["occurred_at"]} for r in scen["rows"]])
    ev = evidence_from_telemetry(
        scen["rows"], dose_rise=scen["dose_rise"], sequence_codes=seq["codes"], seq_observed=seq["observed"]
    )
    ev.pop("alarm", None)
    return ev, scen["causes"]


def _score(scens: Sequence[Dict[str, Any]], *, use_bayes: bool, model: Optional[CausalModel]) -> Dict[str, Any]:
    n = top1 = top2 = multi_n = multi_ok = 0
    conf: List[tuple] = []
    confusion: Dict[str, Counter] = defaultdict(Counter)
    for sc in scens:
        chain = _chain_for(sc, use_bayes=use_bayes, model=model)
        truth = set(sc["causes"])
        pred = chain["root_cause"]
        ranked = [c["cause"] for c in chain.get("candidates") or []] if use_bayes else [pred]
        if use_bayes and not ranked:
            ranked = [pred]
        n += 1
        hit1 = pred in truth
        top1 += hit1
        top2 += bool(truth & set(ranked[:2])) if use_bayes else hit1
        if len(truth) == 2:
            multi_n += 1
            multi_ok += truth <= set(ranked[:2]) if use_bayes else 0
        if use_bayes and chain.get("confidence") is not None:
            conf.append((float(chain["confidence"]), hit1))
        confusion[sorted(truth)[0]][pred] += 1
    bins: Dict[str, Dict[str, Any]] = {}
    for lo, hi in ((0.0, 0.5), (0.5, 0.8), (0.8, 0.95), (0.95, 1.01)):
        sel = [h for c, h in conf if lo <= c < hi]
        if sel:
            bins[f"{lo:.2f}-{min(hi, 1.0):.2f}"] = {"n": len(sel), "hit_rate": round(sum(sel) / len(sel), 3),
                                                  "mean_conf": round(sum(c for c, _ in conf if lo <= c < hi) / len(sel), 3)}
    return {
        "n": n,
        "top1": round(top1 / n, 4) if n else None,
        "top2": round(top2 / n, 4) if n else None,
        "multi_fault_both_in_top2": round(multi_ok / multi_n, 4) if multi_n else None,
        "multi_fault_n": multi_n,
        "calibration": bins,
        "confusion": {k: dict(v) for k, v in sorted(confusion.items())},
    }


def run_eval(
    *, n_drums: int = 600, fault_prob: float = 0.85, seed: int = 7, train_frac: float = 0.5,
    multi_prob: float = 0.25, decoy_prob: float = 0.04, seq_fault_prob: float = 0.30,
) -> Dict[str, Any]:
    rng = random.Random(seed)
    t0 = datetime(2026, 12, 19, 9, 0, 0)
    scens = [
        generate_drum(rng, f"S{i:05d}", t0, fault_prob=fault_prob, multi_prob=multi_prob,
                      decoy_prob=decoy_prob, seq_fault_prob=seq_fault_prob)
        for i in range(n_drums)
    ]
    faulty = [s for s in scens if s["causes"]]
    silent = [s for s in faulty if s["silent"]]
    detectable = [s for s in faulty if not s["silent"]]
    cut = int(len(detectable) * train_frac)
    train, test = detectable[:cut], detectable[cut:]
    model = fit_model([_labeled(s) for s in train], base=DEFAULT_MODEL)
    return {
        "setup": {"n_drums": n_drums, "fault_prob": fault_prob, "seed": seed, "train": len(train), "test": len(test),
                  "silent_excluded": len(silent), "normal_drums": len(scens) - len(faulty),
                  "multi_fault_prob": multi_prob, "decoy_prob": decoy_prob, "seq_fault_prob": seq_fault_prob},
        "rule_only": _score(test, use_bayes=False, model=None),
        "bayes_default_cpt": _score(test, use_bayes=True, model=DEFAULT_MODEL),
        "bayes_fitted_cpt": _score(test, use_bayes=True, model=model),
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="원인 추측 정확도 검증 (랜덤 고장 주입)")
    ap.add_argument("--drums", type=int, default=600)
    ap.add_argument("--fault-prob", type=float, default=0.85, help="고장 드럼 비율 (정상 드럼이 많으면 의미 없으므로 높게)")
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--multi-prob", type=float, default=0.25)
    ap.add_argument("--decoy-prob", type=float, default=0.04)
    ap.add_argument("--seq-fault-prob", type=float, default=0.30)
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args(argv)
    rep = run_eval(n_drums=a.drums, fault_prob=a.fault_prob, seed=a.seed, multi_prob=a.multi_prob,
                   decoy_prob=a.decoy_prob, seq_fault_prob=a.seq_fault_prob)
    if a.json:
        print(json.dumps(rep, ensure_ascii=False, indent=2))
        return 0
    s = rep["setup"]
    print(f"드럼 {s['n_drums']}개 / 고장 비율 {s['fault_prob']} / 학습 {s['train']} · 시험 {s['test']} "
          f"(증상 없는 고장 {s['silent_excluded']}건 제외, 정상 {s['normal_drums']}개)")
    for key, label in (("rule_only", "규칙표만"), ("bayes_default_cpt", "확률 모델(기본 CPT)"),
                       ("bayes_fitted_cpt", "확률 모델(라벨로 보정)")):
        r = rep[key]
        print(f"[{label}] top-1 {r['top1']:.1%}  top-2 {r['top2']:.1%}  복합고장 둘 다 top-2 "
              f"{'-' if r['multi_fault_both_in_top2'] is None else format(r['multi_fault_both_in_top2'], '.1%')} (n={r['multi_fault_n']})")
    print("보정 신뢰도(보정한 모델):", json.dumps(rep["bayes_fitted_cpt"]["calibration"], ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
