"""장비 상태 전파 (순수 파이썬): 같은 장비를 거친 이웃 드럼의 이상으로 이 드럼의 원인 사전확률을 조정합니다.

드럼 하나의 기록만 보면 측정이 비었거나 증상이 한두 개뿐인 드럼은 원인을 못 가립니다. 그런데 장비가 열화하면 그 장비를 거친
드럼이 연달아 영향을 받습니다. 지게차가 최근 드럼 여럿에서 충격 이상을 냈다면, 같은 지게차를 거친 이 드럼은 자기 기록이 비었어도
"이송 충격" 가능성이 높습니다.

모델 (장비마다 숨은 상태 D ∈ {정상, 열화}):
- 이웃 드럼 n 개 중 그 장비의 지표가 이상인 드럼 k 개 → 이항 가능도로 P(D = 열화 | k, n) 을 계산합니다.
- 장비가 열화이면 그 원인이 켜져 있을 확률은 `p_cause_given_degraded`, 정상이면 기본 사전확률입니다.
- 사전확률 = P(열화) · p_cause_given_degraded + (1 - P(열화)) · 기본값

이웃 = 그 장비의 단계 기록 시각이 가장 가까운 다른 드럼 `window` 개 (자기 자신은 제외해서 순환 논리를 막습니다).
이 값은 사전확률일 뿐이라 증거(자기 기록)가 있으면 증거가 우선하고, 증거가 약할 때만 판단을 움직입니다.
기본 매개변수는 가정값이며 실측 로그가 쌓이면 `EquipmentContextParams` 를 보정해야 합니다.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

# 장비(robot_id) → 그 장비의 고장이 일으키는 원인. nova_carter(순찰 센서)는 열화 시 오탐이 늘 뿐 원인이 아니라 제외합니다.
EQUIPMENT_CAUSE: Dict[str, str] = {
    "forklift_b": "TRANSIT_IMPACT_DAMAGE",
    "arm1_fanuc": "ARM_HANDLING_DAMAGE",
    "arm3_doosan": "SEAL_FASTENING_DEFECT",
    "decon_booth": "DECON_INSUFFICIENT",
    "intake_gate": "INTAKE_DEFECT_PASS_THROUGH",
    "intake_cam": "INTAKE_DEFECT_PASS_THROUGH",
}
_TRIGGER_STAGES = {"FIXED_SENSOR_ALARM", "FIXED_CAMERA_ALARM", "ROBOT_COLLISION", "ROBOT_STALL", "ROBOT_ALARM", "DETECTION_ALARM"}


@dataclass
class EquipmentContextParams:
    window: int = 8                      # 비교할 이웃 드럼 수
    min_neighbors: int = 3               # 이보다 적으면 전파하지 않음
    p_anom_healthy: float = 0.12         # 정상 장비를 거친 드럼의 이상 비율
    p_anom_degraded: float = 0.60        # 열화 장비를 거친 드럼의 이상 비율
    prior_degraded: float = 0.10         # 장비가 열화 상태일 사전확률
    p_cause_given_degraded: float = 0.60  # 열화 장비를 거치면 그 원인이 켜져 있을 확률
    base_prior: float = 0.15             # 정상일 때 원인 사전확률


def _ts(v: Any) -> float:
    s = str(v or "").strip().replace("T", " ").replace("Z", "")
    for fmt in ("%Y-%m-%d %H:%M:%S.%f", "%Y-%m-%d %H:%M:%S"):
        try:
            return datetime.strptime(s[:26] if "." in s else s[:19], fmt).timestamp()
        except ValueError:
            continue
    return 0.0


def _equipment_table(telemetry_by_serial: Mapping[str, Iterable[Mapping[str, Any]]]) -> Dict[str, List[Tuple[float, str, bool]]]:
    """장비 → [(처리 시각, 드럼, 이상 여부)] (드럼당 한 줄, 시각순)."""
    tmp: Dict[Tuple[str, str], List[Any]] = {}
    for ser, rows in telemetry_by_serial.items():
        for r in rows:
            eq = str(r.get("robot_id") or "")
            if eq not in EQUIPMENT_CAUSE or str(r.get("stage") or "").upper() in _TRIGGER_STAGES:
                continue
            cell = tmp.setdefault((eq, ser), [None, False])
            t = _ts(r.get("occurred_at"))
            cell[0] = t if cell[0] is None else min(cell[0], t)
            cell[1] = cell[1] or bool(r.get("anomaly"))
    table: Dict[str, List[Tuple[float, str, bool]]] = {}
    for (eq, ser), (t, anom) in tmp.items():
        table.setdefault(eq, []).append((float(t or 0.0), ser, bool(anom)))
    for rows in table.values():
        rows.sort()
    return table


def p_degraded(k: int, n: int, p: EquipmentContextParams) -> float:
    """이웃 n 개 중 k 개가 이상일 때 장비가 열화 상태일 사후확률 (이항 가능도)."""
    if n <= 0:
        return p.prior_degraded
    ll_deg = k * math.log(p.p_anom_degraded) + (n - k) * math.log(1 - p.p_anom_degraded)
    ll_ok = k * math.log(p.p_anom_healthy) + (n - k) * math.log(1 - p.p_anom_healthy)
    a = math.log(p.prior_degraded) + ll_deg
    b = math.log(1 - p.prior_degraded) + ll_ok
    m = max(a, b)
    return math.exp(a - m) / (math.exp(a - m) + math.exp(b - m))


def equipment_priors(
    telemetry_by_serial: Mapping[str, Iterable[Mapping[str, Any]]],
    params: Optional[EquipmentContextParams] = None,
) -> Dict[str, Dict[str, Any]]:
    """드럼별 원인 사전확률. 반환: `{serial: {"prior": {원인: 확률}, "degraded": {장비: P(열화)}}}`.

    전파할 근거(이웃 `min_neighbors` 이상)가 없는 드럼은 결과에 넣지 않습니다 (기본 사전확률 그대로).
    """
    base = params or EquipmentContextParams()
    table = _equipment_table(telemetry_by_serial)
    out: Dict[str, Dict[str, Any]] = {}
    for eq, rows in table.items():
        cause = EQUIPMENT_CAUSE[eq]
        # 이 장비의 평소 이상 비율을 데이터로 추정합니다 (창 단위 비율의 중앙값 — 열화 구간은 소수라 중앙값이 영향을 덜 받음).
        # 고장이 흔한 환경(랜덤 고장 90% 등)에서 모든 장비가 열화로 보이는 것을 막습니다.
        flags = [1 if a else 0 for _, _, a in rows]
        w = base.window
        rates = sorted(sum(flags[i:i + w]) / len(flags[i:i + w]) for i in range(0, max(1, len(flags) - w + 1)))
        typical = rates[len(rates) // 2] if rates else 0.0
        p = EquipmentContextParams(**{**base.__dict__})
        p.p_anom_healthy = min(0.6, max(base.p_anom_healthy, typical))
        p.p_anom_degraded = min(0.97, max(base.p_anom_degraded, p.p_anom_healthy + 0.30))
        for i, (t, ser, _) in enumerate(rows):
            others = [(abs(t2 - t), anom2) for j, (t2, s2, anom2) in enumerate(rows) if j != i]
            others.sort(key=lambda x: x[0])
            near = others[: p.window]
            if len(near) < p.min_neighbors:
                continue
            k = sum(1 for _, a in near if a)
            pd = p_degraded(k, len(near), p)
            prior = pd * p.p_cause_given_degraded + (1 - pd) * p.base_prior
            rec = out.setdefault(ser, {"prior": {}, "degraded": {}})
            rec["degraded"][eq] = round(pd, 4)
            rec["prior"][cause] = max(rec["prior"].get(cause, 0.0), round(prior, 4))
    return out
