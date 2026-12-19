"""폐기물 인수 기준(WAC, Waste Acceptance Criteria) 점검과 IAEA 분류 대응 (순수 파이썬).

`REMEDIATED → DISPOSED` 전환을 "내부 임계값을 넘었나"가 아니라 "처분장 인수 기준 항목을 어느 것이 못 맞췄나"로 설명하기 위한
표입니다. 항목마다 PASS / FAIL / UNKNOWN(측정 안 됨)을 따로 내고, FAIL 이 있으면 인수 불가, UNKNOWN 만 있으면 확인 필요입니다.

주의 — 이 표는 **시연용 매핑이며 규제 판정이 아닙니다.**
- 수치 한도는 이 프로젝트 설정(`drum_specs.yaml` 의 표면선량 2.0 mSv/h, 제염 표면 오염 4.0 Bq/cm²)을 그대로 씁니다.
- IAEA 분류 열(`iaea_class_hint`)은 *GSG-1 Classification of Radioactive Waste* (2009) 의 분류명(VLLW/LLW/ILW …)에 대응시킨 참고값입니다.
  GSG-1 은 선량률 숫자로 구분하지 않고 반감기·활성도·열 발생으로 구분하므로, 여기서는 핵종 정보가 없어 "추정"으로만 표기합니다.
- 아래 한도(표면선량 2.0 mSv/h, 제염 잔류 4.0 Bq/cm² 등)는 모두 이 프로젝트의 설정값입니다. 실제 처분장(KORAD 등)의 인수 기준 수치는
  웹 검색으로 확인하지 못했습니다. 확인된 문서(인수 기준 고시)로 `WAC_LIMITS` 한 곳을 바꿔 넣어야 합니다.
"""

from __future__ import annotations

from typing import Any, Dict, Iterable, List, Mapping, Optional

from .lifecycle import METRIC_THRESHOLDS

WAC_LIMITS: Dict[str, Any] = {
    "surface_dose_msvh": 2.0,     # 처분 용기 표면선량률 상한 (프로젝트 설정)
    "low_dose_msvh": 0.5,         # 저준위/중준위 경계 (프로젝트 설정)
    "residual_bq_cm2": METRIC_THRESHOLDS["residual_bq_cm2"]["max"],
    "bolt_torque_nm": (METRIC_THRESHOLDS["bolt_torque_nm"]["min"], METRIC_THRESHOLDS["bolt_torque_nm"]["max"]),
    "lid_gap_mm": METRIC_THRESHOLDS["lid_gap_mm"]["max"],
    "dent_score": METRIC_THRESHOLDS["dent_score"]["max"],
    "corrosion_score": METRIC_THRESHOLDS["corrosion_score"]["max"],
}

_LABEL_BLOCKING = {"LABEL_DEGRADATION", "WRONG_PLACE", "CODE_CONFLICT"}


def _latest(telemetry: Iterable[Mapping[str, Any]], name: str) -> Optional[float]:
    val: Optional[float] = None
    for t in telemetry:
        if str(t.get("metric_name") or "") == name:
            val = float(t["metric_value"])
    return val


def _check(cid: str, label: str, value: Optional[float], ok: Optional[bool], limit: Any) -> Dict[str, Any]:
    status = "UNKNOWN" if ok is None else ("PASS" if ok else "FAIL")
    return {"id": cid, "label": label, "status": status, "value": value, "limit": limit}


def evaluate_wac(
    *,
    dose_msvh: Optional[float],
    telemetry: Iterable[Mapping[str, Any]] = (),
    contradiction_codes: Iterable[str] = (),
) -> Dict[str, Any]:
    """드럼 한 개의 인수 기준 점검표를 만듭니다."""
    tl = list(telemetry)
    codes = {str(c) for c in contradiction_codes}
    lim = WAC_LIMITS
    torque = _latest(tl, "bolt_torque_nm")
    gap = _latest(tl, "lid_gap_mm")
    # 표면 오염: 제염 잔류와 순찰·반입에서 잰 표면 오염 중 가장 나쁜 값 (둘 다 같은 한도)
    contam_vals = [v for v in (_latest(tl, "residual_bq_cm2"), _latest(tl, "surface_bq_cm2")) if v is not None]
    residual = max(contam_vals) if contam_vals else None
    dent = _latest(tl, "dent_score")
    corr = _latest(tl, "corrosion_score")
    tmin, tmax = lim["bolt_torque_nm"]

    seal_vals = [v for v in (torque, gap) if v is not None]
    seal_ok: Optional[bool] = None
    if seal_vals:
        seal_ok = (torque is None or tmin <= torque <= tmax) and (gap is None or gap <= lim["lid_gap_mm"])
    integrity_vals = [v for v in (dent, corr) if v is not None]
    integrity_ok: Optional[bool] = None
    if integrity_vals:
        integrity_ok = all(v <= lim["dent_score"] for v in integrity_vals)

    checks: List[Dict[str, Any]] = [
        _check("WAC_DOSE", "표면선량률", dose_msvh,
               None if dose_msvh is None else dose_msvh <= lim["surface_dose_msvh"], lim["surface_dose_msvh"]),
        _check("WAC_CONTAM", "표면 오염(제염 잔류)", residual,
               None if residual is None else residual <= lim["residual_bq_cm2"], lim["residual_bq_cm2"]),
        _check("WAC_SEAL", "볼트 체결·뚜껑 밀봉", torque if torque is not None else gap, seal_ok,
               {"torque_nm": [tmin, tmax], "lid_gap_mm": lim["lid_gap_mm"]}),
        _check("WAC_INTEGRITY", "용기 건전성(찌그러짐·부식)", dent if dent is not None else corr, integrity_ok,
               lim["dent_score"]),
        _check("WAC_LABEL", "라벨·위치 식별", None, not (codes & _LABEL_BLOCKING), "no label/place conflict"),
    ]
    fails = [c["id"] for c in checks if c["status"] == "FAIL"]
    unknown = [c["id"] for c in checks if c["status"] == "UNKNOWN"]
    if dose_msvh is None:
        hint = "UNKNOWN"
    elif dose_msvh <= lim["low_dose_msvh"]:
        hint = "LLW(추정)"
    elif dose_msvh <= lim["surface_dose_msvh"]:
        hint = "ILW(추정)"
    else:
        hint = "한도 초과(분류 보류)"
    return {
        "checks": checks,
        "failed": fails,
        "unknown": unknown,
        "acceptable": not fails and not unknown,
        "status": "REJECT" if fails else ("NEEDS_CHECK" if unknown else "ACCEPT"),
        "iaea_class_hint": hint,
        "basis": "시연용 매핑, 규제 판정 아님 (IAEA GSG-1 분류명 대응, 한도는 프로젝트 설정)",
    }
