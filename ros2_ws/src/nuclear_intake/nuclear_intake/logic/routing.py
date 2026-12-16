"""게이트 경로 판정. isaacsim/scene/intake_inspection/inspection.py 의 decide() 를 옮긴 것입니다 (규칙을 바꾸면 함께 고침).

  파손 (또는 외형 판정 없음 + on_no_result = divert)  -> divert (첫 분기, 우회 터널)
  파손은 아니고 겉면 오염                              -> decon  (둘째 분기)
  둘 다 아니고 선량 한도 초과 · 라벨 불일치            -> divert
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

STRAIGHT, BYPASS, DECON = "straight", "divert", "decon"


@dataclass(frozen=True)
class RoutingRules:
    dose_limit_msvh: float
    on_no_result: str                       # 외형 판정이 오지 않았을 때: divert | straight
    label_divert_on: Tuple[str, ...]        # 이 라벨 판독 상태면 우회 터널로

    def __post_init__(self):
        if self.on_no_result not in ("divert", "straight"):
            raise ValueError(f"on_no_result 는 divert 또는 straight 입니다: {self.on_no_result!r}")
        if not self.dose_limit_msvh > 0.0:
            raise ValueError("dose_limit_msvh 는 0 보다 커야 합니다")


def decide(rules: RoutingRules, dose_measured: float, damaged: Optional[bool], label_status: Optional[str] = None,
           hits: Sequence[str] = (), contaminated: Optional[bool] = None) -> Tuple[str, List[str]]:
    """(경로, 사유 목록). damaged / contaminated 가 None 이면 그 판정이 오지 않은 것입니다."""
    reasons, route = [], STRAIGHT
    if damaged:
        reasons.append("외형 이상 검출" + (f" ({', '.join(hits)})" if hits else ""))
        route = BYPASS
    elif damaged is None and rules.on_no_result == "divert":
        reasons.append("외형 판정 없음")
        route = BYPASS
    if contaminated:
        reasons.append("겉면 오염 검출")
        if route == STRAIGHT:
            route = DECON
    if dose_measured > rules.dose_limit_msvh:
        reasons.append(f"선량 {dose_measured:.2f} > {rules.dose_limit_msvh:g} mSv/h")
        if route == STRAIGHT:
            route = BYPASS
    if label_status in rules.label_divert_on:
        reasons.append(f"라벨 {label_status}")
        if route == STRAIGHT:
            route = BYPASS
    return route, reasons


def available(route: str, routes: Sequence[str]) -> Tuple[str, Optional[str]]:
    """라인에 그 분기가 없으면 우회 터널로 (Isaac Sim 실행부와 같음). (경로, 덧붙일 사유)."""
    if route in routes:
        return route, None
    return BYPASS, f"{route} 분기 없음"
