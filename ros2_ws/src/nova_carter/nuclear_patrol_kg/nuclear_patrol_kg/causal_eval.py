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
from .equipment_context import EquipmentContextParams, equipment_priors
from .fault_injection import generate_drum, generate_line
from .lifecycle import build_causal_chain
from .process_sequence import check_sequence


def _chain_for(
    scen: Dict[str, Any], *, use_bayes: bool, model: Optional[CausalModel], as_recorded: bool = False,
    equipment_context: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    rows = [dict(r) for r in scen["rows"]]
    # 감지 트리거(고정 센서 알람)가 걸린 뒤의 역추적을 가정합니다. 알람이 이미 들어 있으면(생성기가 넣음) 그대로 씁니다.
    if not scen.get("alarmed") and not as_recorded:
        rows.append({"occurred_at": rows[-1]["occurred_at"], "stage": "FIXED_SENSOR_ALARM", "robot_id": "wall_sensor",
                 "metric_name": "alarm", "metric_value": 1.0, "unit": "", "threshold_min": None,
                     "threshold_max": None, "anomaly": True, "ground_truth_cause": None})
    codes = [{"code": "DOSE_RISING_TREND", "severity": "HIGH"}] if scen["dose_rise"] else []
    return build_causal_chain(
        serial=scen["serial"], intake_dose=0.3, grade_limit=0.5, telemetry_list=rows,
        dose_trend={"latest_msvh": 0.9 if scen["dose_rise"] else 0.3, "rising": scen["dose_rise"]},
        contradictions=codes, use_bayes=use_bayes, causal_model=model, equipment_context=equipment_context,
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


def _suspect_score(scens: Sequence[Dict[str, Any]], model: Optional[CausalModel]) -> Dict[str, Any]:
    """알람이 없는 드럼(고장인데 센서가 놓친 것 + 정상)에 "의심 후보"가 얼마나 정확히 붙는지."""
    missed = [s for s in scens if s["causes"] and not s["alarmed"] and not s["silent"]]
    normal = [s for s in scens if not s["causes"]]
    hit_missed = right_cause = 0
    for sc in missed:
        c = _chain_for(sc, use_bayes=True, model=model, as_recorded=True)
        if c.get("unalarmed_suspect"):
            hit_missed += 1
            right_cause += c["suspect_cause"] in set(sc["causes"])
    false_normal = sum(
        bool(_chain_for(sc, use_bayes=True, model=model, as_recorded=True).get("unalarmed_suspect")) for sc in normal
    )
    return {
        "missed_faults": len(missed), "flagged_missed": hit_missed,
        "recall": round(hit_missed / len(missed), 3) if missed else None,
        "flagged_with_right_cause": right_cause,
        "precision_of_cause": round(right_cause / hit_missed, 3) if hit_missed else None,
        "normal_drums": len(normal), "false_suspects_on_normal": false_normal,
        "false_suspect_rate": round(false_normal / len(normal), 4) if normal else None,
    }


def run_line_eval(
    *, n_drums: int = 1500, seed: int = 5, miss_prob: float = 0.30, alarm_prob: float = 0.85,
    base_fault_prob: float = 0.08, episode_prob: float = 0.04, params: Optional[EquipmentContextParams] = None,
) -> Dict[str, Any]:
    """반입 순서대로 드럼이 지나가고 장비가 열화하는 구간이 있는 세계에서 장비 상태 전파의 효과를 잽니다.

    같은 드럼 집합을 (a) 전파 없이 (b) 전파로 각각 분석해 비교합니다.
    - 알람이 난 고장 드럼: 원인 top-1 / top-2 (전파가 확률 판단을 해치지 않는지)
    - 알람을 놓친 고장 드럼: 의심 후보 재현율과 원인 정확도, 정상 드럼 오표시
    """
    rng = random.Random(seed)
    line = generate_line(rng, n_drums, datetime(2026, 12, 19, 9, 0, 0), miss_prob=miss_prob, alarm_prob=alarm_prob,
                         base_fault_prob=base_fault_prob, episode_prob=episode_prob)
    recorded = {sc["serial"]: [r for r in sc["rows"] if r["stage"] != "FIXED_SENSOR_ALARM"] for sc in line}
    ctx = equipment_priors(recorded, params)

    def chain(sc, use_ctx):
        return _chain_for(sc, use_bayes=True, model=None, as_recorded=True, equipment_context=ctx.get(sc["serial"]) if use_ctx else None)

    out: Dict[str, Any] = {"setup": {"n_drums": n_drums, "seed": seed, "miss_prob": miss_prob, "alarm_prob": alarm_prob,
                                      "episode_prob": episode_prob, "base_fault_prob": base_fault_prob}}
    alarmed = [s for s in line if s["causes"] and s["alarmed"] and not s["silent"]]
    missed = [s for s in line if s["causes"] and not s["alarmed"] and not s["silent"]]
    normal = [s for s in line if not s["causes"]]
    out["counts"] = {"alarmed_faults": len(alarmed), "missed_faults": len(missed), "normal": len(normal),
                     "silent_excluded": sum(1 for s in line if s["silent"]),
                     "in_episode_missed": sum(1 for s in missed if s["episode_equipment"])}
    for name, use_ctx in (("no_context", False), ("with_context", True)):
        t1 = t2 = 0
        for sc in alarmed:
            c = chain(sc, use_ctx) if sc["alarmed"] else None
            rows_alarm = _chain_for(sc, use_bayes=True, model=None, equipment_context=ctx.get(sc["serial"]) if use_ctx else None)
            truth = set(sc["causes"]); ranked = [x["cause"] for x in rows_alarm["candidates"]]
            t1 += rows_alarm["root_cause"] in truth
            t2 += bool(truth & set(ranked[:2]))
        flagged = right = ev = cx = 0
        for sc in missed:
            c = chain(sc, use_ctx)
            if c["unalarmed_suspect"]:
                flagged += 1; right += c["suspect_cause"] in set(sc["causes"])
                ev += c["suspect_basis"] == "EVIDENCE"; cx += c["suspect_basis"] == "EQUIPMENT_CONTEXT"
        false_n = sum(bool(chain(sc, use_ctx)["unalarmed_suspect"]) for sc in normal)
        out[name] = {
            "alarmed_top1": round(t1 / len(alarmed), 4), "alarmed_top2": round(t2 / len(alarmed), 4),
            "missed_flagged": flagged, "missed_recall": round(flagged / len(missed), 3),
            "flagged_right_cause": right, "cause_precision": round(right / flagged, 3) if flagged else None,
            "by_evidence": ev, "by_equipment_context": cx,
            "false_suspects_on_normal": false_n, "false_suspect_rate": round(false_n / len(normal), 4),
        }
    return out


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
        "unalarmed_suspects": _suspect_score(test + [s for s in scens if not s["causes"]], model),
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
    ap.add_argument("--line", action="store_true", help="반입 순서대로 장비가 열화하는 구간이 있는 라인으로 장비 상태 전파 효과를 잼")
    ap.add_argument("--episode-prob", type=float, default=0.01, help="--line: 장비별 열화 구간 시작 확률(드럼당)")
    a = ap.parse_args(argv)
    if a.line:
        rep = run_line_eval(n_drums=a.drums, seed=a.seed, episode_prob=a.episode_prob)
        if a.json:
            print(json.dumps(rep, ensure_ascii=False, indent=2))
            return 0
        print("설정:", json.dumps(rep["setup"], ensure_ascii=False), "\n구성:", json.dumps(rep["counts"], ensure_ascii=False))
        for key, label in (("no_context", "전파 없음"), ("with_context", "장비 상태 전파")):
            r = rep[key]
            print(f"[{label}] 알람 고장 top-1 {r['alarmed_top1']:.1%} top-2 {r['alarmed_top2']:.1%} | 알람 놓친 고장 재현율 {r['missed_recall']:.1%} "
                  f"(자체기록 {r['by_evidence']}, 장비경향 {r['by_equipment_context']}) 원인 맞음 {r['cause_precision']} | 정상 드럼 오표시 {r['false_suspect_rate']:.1%}")
        return 0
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
    u = rep["unalarmed_suspects"]
    print(f"[의심 후보] 알람 놓친 고장 {u['missed_faults']}건 중 {u['flagged_missed']}건 표시(재현율 {u['recall']}), "
          f"그 중 원인 맞음 {u['flagged_with_right_cause']}건, 정상 드럼 {u['normal_drums']}개 중 오표시 {u['false_suspects_on_normal']}건")
    print("보정 신뢰도(보정한 모델):", json.dumps(rep["bayes_fitted_cpt"]["calibration"], ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
