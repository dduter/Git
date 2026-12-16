"""외형 · 오염 · 라벨 판정 합치기 (numpy 도 쓰지 않음): 장면별 모델 판정 -> 드럼 하나의 판정.

반입 검사 서버 · Isaac Sim 쪽 (isaacsim/scene/intake_inspection/inspection.py) 과 ROS 2 카메라 노드
(ros2_ws/src/nuclear_intake 의 logic/verdicts.py) 가 함께 씁니다.

  vote(rule, flags)                     장면 하나에서 모델 여럿의 이상 여부 합치기 (any | majority | all)
  combine_views(rule, flags)            {장면: {모델: bool}} -> (파손 여부, 이상이라고 한 장면)
  judge_views(rule, shape_enabled, flags, shape)   색 영상 모델 + 형상 채널 -> 파손 · 겉면 오염
  combine_cameras(verdicts, expected_views, shape_enabled)   카메라 노드가 낸 장면별 판정 -> 드럼 하나 (못 본 장면이 있으면
                                        정상이라고 하지 않음)
  best_label(readings)                  라벨 판독기 결과 중 하나 (DB 와 맞은 것 > 번호는 읽었지만 어긋난 것 > 다시 찍기)
  best_status(readings)                 {status, kind, serial} 꼴로 받은 판정 중 하나 (같은 차례)
  threshold(normal_scores, sigma, max_ratio)   기준에 넣지 않은 정상 영상 점수로 정한 임계값

판정은 모델 점수와 그 기준으로만 합니다 (밝기 · 색 규칙 없음).
"""
from __future__ import annotations

from typing import Dict, Iterable, List, Optional, Sequence, Tuple

LABEL_RANK = {"PASS": 0, "MISMATCH": 1, "UNREGISTERED": 1, "CODE_CONFLICT": 1, "RECHECK": 2, "RETAKE": 3}
VOTES = ("any", "majority", "all")


def vote(rule: str, flags: Sequence[bool]) -> bool:
    flags = [bool(f) for f in flags]
    if not flags:
        return False
    if rule == "any":
        return any(flags)
    if rule == "all":
        return all(flags)
    return sum(flags) * 2 > len(flags)


def combine_views(rule: str, flags: Dict[str, Dict[str, bool]]) -> Tuple[Optional[bool], List[str]]:
    """장면별 · 모델별 이상 여부 {장면: {모델: bool}} -> (파손 여부, 이상이라고 한 장면 목록).

    장면 하나에서는 vote 규칙으로 모델들을 합치고, 장면들 사이에서는 하나라도 이상이면 파손입니다
    (카메라마다 보이는 면이 달라서). 결과가 하나도 없으면 (None, []) 입니다.
    """
    if not flags:
        return None, []
    hits = [name for name, by_model in flags.items() if vote(rule, list(by_model.values()))]
    return bool(hits), hits


def judge_views(rule: str, shape_enabled: bool, flags: Dict[str, Dict[str, bool]],
                shape: Optional[Dict[str, bool]] = None) -> Dict:
    """장면별 판정을 드럼 하나의 판정으로 합칩니다.

    flags: {장면: {색 영상 모델: 이상 여부}},  shape: {장면: 형상 채널이 이상인지} (형상 채널을 쓰지 않으면 None)
    돌려주는 값: damaged, contaminated (True | False | None = 판정 없음), hits (파손이라고 한 장면), stain_hits (오염을 본 장면)

    형상 채널을 쓰면: 형상 이상 -> 파손. 형상은 정상인데 색 영상 모델이 이상 -> 겉면 오염.
    쓰지 않으면: 색 영상 모델의 이상을 모두 파손으로 봅니다 (오염 판정 없음).
    """
    appearance, seen = combine_views(rule, flags)
    if not shape_enabled or shape is None:
        return dict(damaged=appearance, contaminated=None, hits=seen, stain_hits=[])
    if not shape:
        return dict(damaged=None, contaminated=None, hits=[], stain_hits=[])
    hits = [name for name, flagged in shape.items() if flagged]
    damaged = bool(hits)
    contaminated = None if appearance is None else bool(appearance and not damaged)
    return dict(damaged=damaged, contaminated=contaminated, hits=hits, stain_hits=seen if appearance else [])


def best_label(readings: Iterable[Optional[Dict]]) -> Optional[Dict]:
    """라벨 판독기(검사 서버의 label 답)로 여러 번 읽은 결과 중 하나: DB 와 맞은 것 > 번호는 읽었지만 어긋난 것 > 다시 찍기."""
    found = [r for r in readings if r and r.get("ok") and r.get("found")]
    if not found:
        return None
    return min(found, key=lambda r: LABEL_RANK.get(r.get("status"), 9))


def best_status(readings: Iterable[Optional[Dict]]) -> Optional[Dict]:
    """best_label 과 같은 차례로, {status, kind, serial, ...} 꼴의 판정 (카메라 노드의 DrumVerdict) 중 하나."""
    found = [r for r in readings if r and r.get("status")]
    if not found:
        return None
    return min(found, key=lambda r: LABEL_RANK.get(r.get("status"), 9))


def combine_cameras(verdicts: Iterable[Dict], expected_views: Iterable[str], shape_enabled: bool) -> Dict:
    """카메라 판정들 -> {damaged, contaminated (True | False | None), hits, stain_hits, missing, label, source}.

    verdict = {camera, server_ok, views, appearance_flags, shape_flags, shape_used, missing, label_status, label_kind, label_serial}.
    expected_views: 찍기로 한 외형 장면 전부 (카메라 판정이 안 온 장면도 missing 으로 칩니다).
    """
    verdicts = list(verdicts)
    flags: Dict[str, bool] = {}
    shape: Dict[str, bool] = {}
    use_shape = shape_enabled and any(v.get("shape_used") for v in verdicts)
    missing: List[str] = []
    for v in verdicts:
        if not v.get("server_ok"):
            continue
        for i, view in enumerate(v.get("views") or []):
            flags[view] = bool(v["appearance_flags"][i])
            if v.get("shape_used") and i < len(v.get("shape_flags") or []):
                shape[view] = bool(v["shape_flags"][i])
        missing += list(v.get("missing") or [])
    missing += [view for view in expected_views if view not in flags and view not in missing]
    appearance = None if not flags else any(flags.values())
    seen = [name for name, flagged in flags.items() if flagged]
    if not use_shape:
        damaged, contaminated, hits, stain_hits = appearance, None, seen, []
    elif not shape:
        damaged, contaminated, hits, stain_hits = None, None, [], []
    else:
        hits = [name for name, flagged in shape.items() if flagged]
        damaged = bool(hits)
        contaminated = None if appearance is None else bool(appearance and not damaged)
        stain_hits = seen if appearance else []
    if missing and not damaged:                     # 못 본 장면이 있으면 정상이라고 하지 않습니다
        damaged = None
        contaminated = contaminated or None
    label = best_status(dict(status=v.get("label_status"), kind=v.get("label_kind"), serial=v.get("label_serial"),
                             camera=v.get("camera")) for v in verdicts if v.get("server_ok"))
    return dict(damaged=damaged, contaminated=contaminated, hits=hits, stain_hits=stain_hits, missing=sorted(set(missing)),
                label=label, source="cameras")


def threshold(normal_scores: Sequence[float], sigma: float, max_ratio: float) -> float:
    """기준에 넣지 않은 정상 영상의 점수로 임계값을 정합니다: max(평균 + sigma x 표준편차, 최댓값 x max_ratio)."""
    scores = [float(s) for s in normal_scores]
    if len(scores) < 3:
        raise ValueError("임계값을 정하려면 정상 영상 점수가 3 개 이상 필요합니다")
    mean = sum(scores) / len(scores)
    std = (sum((s - mean) ** 2 for s in scores) / len(scores)) ** 0.5
    return float(max(mean + sigma * std, max(scores) * max_ratio))
