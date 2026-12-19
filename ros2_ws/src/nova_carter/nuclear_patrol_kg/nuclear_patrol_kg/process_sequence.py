"""공정 순서·대기 시간 검증 (플레이스/전이 모델의 최소형, 순수 파이썬).

지표가 모두 정상이어도 "밀봉을 건너뛰고 이송으로 넘어갔다", "팔레트 적재 전에 밀봉했다", "밀봉 후 너무 오래 방치됐다" 같은
순서·시간 결함은 임계값 검사로는 잡히지 않습니다. 드럼마다 공정 이벤트(단계 + 시각)를 모아 아래 순서와 대조합니다.

    INTAKE_GATED → [DECON_DONE] → PALLETIZED|OVERPACKED → SEALED → STORAGE_TRANSIT → STORAGE_STORED|PATROL_CONFIRMED

판정 코드 (원인 확률 모델의 증거 이름과 같습니다):
- `seq_skip_<단계>` : 뒤 단계가 기록됐는데 필수 단계가 없음 (PALLETIZED|OVERPACKED 는 `seq_skip_PACKED`)
- `seq_order`       : 단계 시각이 순서와 반대
- `seq_dwell`       : 인접 단계 사이가 허용 시간보다 김

오탐 방지: **기록이 실제로 남는(계측되는) 단계만** 누락으로 판정합니다. 드럼 이력에 그 단계가 한 번도 안 남는 설비는
누락이 아니라 "계측 없음"입니다. 반입 라인을 거치지 않은 시드 드럼(INTAKE_GATED 없음)도 검사하지 않습니다.
"""

from __future__ import annotations

from datetime import datetime
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Set

# (이름, 필수 여부) — PACKED 는 PALLETIZED 또는 OVERPACKED 중 하나
CANONICAL_ORDER: Sequence[str] = (
    "INTAKE_GATED", "DECON_DONE", "PACKED", "SEALED", "STORAGE_TRANSIT", "STORED",
)
REQUIRED: Set[str] = {"INTAKE_GATED", "PACKED", "SEALED", "STORAGE_TRANSIT"}
_ALIAS = {
    "PALLETIZED": "PACKED", "OVERPACKED": "PACKED",
    "STORAGE_STORED": "STORED", "PATROL_CONFIRMED": "STORED",
}
# 인접 단계 사이 허용 시간(초). 시뮬레이션 시간 기준 기본값이며 현장 값으로 조정합니다.
MAX_DWELL_SEC: Dict[tuple, float] = {
    ("INTAKE_GATED", "PACKED"): 1800.0,
    ("PACKED", "SEALED"): 900.0,
    ("SEALED", "STORAGE_TRANSIT"): 900.0,
    ("STORAGE_TRANSIT", "STORED"): 900.0,
}


def canonical_stage(stage: Any) -> Optional[str]:
    s = str(stage or "").strip().upper()
    s = _ALIAS.get(s, s)
    return s if s in CANONICAL_ORDER else None


def _parse(ts: Any) -> Optional[datetime]:
    s = str(ts or "").strip().replace("T", " ").replace("Z", "")
    for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
        try:
            return datetime.strptime(s[:26] if "." in s else s[:19], fmt)
        except ValueError:
            continue
    return None


def instrumented_stages(events_by_serial: Mapping[str, Iterable[Mapping[str, Any]]]) -> Set[str]:
    """전체 이력에서 한 번이라도 기록된 단계 = 계측되는 단계."""
    seen: Set[str] = set()
    for events in events_by_serial.values():
        for e in events:
            c = canonical_stage(e.get("stage"))
            if c:
                seen.add(c)
    return seen


def check_sequence(
    events: Iterable[Mapping[str, Any]],
    *,
    instrumented: Optional[Set[str]] = None,
    max_dwell: Optional[Mapping[tuple, float]] = None,
) -> Dict[str, Any]:
    """한 드럼의 공정 이벤트를 순서·누락·대기 시간으로 검사합니다.

    반환: `findings`(사람이 읽는 목록), `codes`(확률 모델 증거 이름), `observed`(검사가 가능했던 증거 이름 — 정상 증거로 쓰임),
    `applicable`(검사를 했는지).
    """
    first: Dict[str, Optional[datetime]] = {}
    for e in events:
        c = canonical_stage(e.get("stage"))
        if c is None or c in first:
            continue
        first[c] = _parse(e.get("occurred_at"))
    inst = set(instrumented) if instrumented is not None else set(CANONICAL_ORDER)
    out: Dict[str, Any] = {"findings": [], "codes": [], "observed": [], "applicable": False}
    if "INTAKE_GATED" not in first:
        return out  # 반입 라인을 거치지 않은 드럼
    out["applicable"] = True

    idx = {s: i for i, s in enumerate(CANONICAL_ORDER)}
    latest = max(idx[s] for s in first)
    for stage in CANONICAL_ORDER:
        if stage not in REQUIRED or stage == "INTAKE_GATED":
            continue
        if idx[stage] >= latest or stage not in inst:
            continue
        code = f"seq_skip_{stage}"
        if stage in first:
            out["observed"].append(code)
        else:
            out["codes"].append(code)
            out["findings"].append({"code": code, "stage": stage, "message": f"{stage} 기록 없이 뒤 단계가 진행됨"})

    present = [s for s in CANONICAL_ORDER if s in first and first[s] is not None]
    order_bad = False
    for a, b in zip(present, present[1:]):
        if first[b] < first[a]:  # 같은 시각은 순서 위반이 아님 (일괄 기록)
            order_bad = True
            out["findings"].append(
                {"code": "seq_order", "stage": f"{a}->{b}", "message": f"{b} 가 {a} 보다 먼저 기록됨"}
            )
    (out["codes"] if order_bad else out["observed"]).append("seq_order")

    limits = dict(MAX_DWELL_SEC)
    limits.update(max_dwell or {})
    dwell_bad = False
    for a, b in zip(present, present[1:]):
        lim = limits.get((a, b))
        if lim is None or first[b] < first[a]:
            continue
        gap = (first[b] - first[a]).total_seconds()
        if gap > lim:
            dwell_bad = True
            out["findings"].append(
                {"code": "seq_dwell", "stage": f"{a}->{b}", "seconds": round(gap, 1),
                 "message": f"{a}→{b} 대기 {gap:.0f}s (허용 {lim:.0f}s)"}
            )
    if len(present) >= 2:
        (out["codes"] if dwell_bad else out["observed"]).append("seq_dwell")
    out["codes"] = list(dict.fromkeys(out["codes"]))
    out["observed"] = [c for c in dict.fromkeys(out["observed"]) if c not in out["codes"]]
    return out
