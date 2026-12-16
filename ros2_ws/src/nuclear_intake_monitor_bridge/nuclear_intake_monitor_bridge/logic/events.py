"""ROS 2 토픽 값 -> 검사 모니터 이벤트 (rclpy 없이).

모니터(isaacsim/scene/monitoring/drum_board.py)가 Isaac Sim 의 sim_publisher.py 에서 받던 것과 같은 필드로 만듭니다.
필드를 바꾸면 sim_publisher.py (damage · label · verdict · step) 와 함께 고칩니다.

  /intake/sim/monitor                       (Isaac Sim, JSON)          -> 그대로 (run · spawn · capture · verdict · exit · live ·
                                                                          step · photo, "jpeg" 칸의 base64 영상은 이미지로)
  /intake/<cam1|entrance>/inspection_reply  (카메라 노드, JSON)        -> damage (이상 맵) | label (판독 표시 그림): 그림은 "jpeg"
                                                                          칸의 base64 JPEG 를 이미지로 (reply_image)
  /intake/conveyor/gate_verdict             (conveyor 노드, JSON)      -> verdict (카메라 노드가 판정한 드럼만)
  /intake/cam2/verdict                      (DrumVerdict, pickup)      -> step (적재 탭의 cam2_pickup 단계)
"""
from __future__ import annotations

import base64
import binascii
from typing import Dict, List, Optional, Tuple

from .wire import TYPES

# sim_publisher._LABEL_KEYS 와 같게 (검사 서버 inspection_server.py 의 label 답)
LABEL_KEYS = ("found", "status", "kind", "serial", "barcode", "digits", "label_px", "note", "quad", "box", "ms", "error")
# drum_board._on_verdict 가 읽는 것 (게이트 판정 카드 · 요약 숫자)
VERDICT_KEYS = ("route", "reasons", "damaged", "contaminated", "hits", "stain_hits", "dose_measured_msvh", "dose_limit_msvh",
                "label_status", "source")
PICKUP_STEP = "cam2_pickup"                                  # 적재(pallet) 탭에 붙는 단계 이름


SIM_IMAGE_KEY = "jpeg"                                       # Isaac Sim 의 monitoring/sim_publisher.TopicPublisher 와 같게
REPLY_IMAGE_KEY = "jpeg"                                     # 카메라 노드의 logic/gate_inspection.reply_record 와 같게


def sim_event(data) -> Optional[Tuple[Dict, Optional[bytes]]]:
    """Isaac Sim 의 monitor 토픽 메시지 하나 (JSON 을 푼 dict) -> (모니터 이벤트, JPEG 바이트 | None). 못 쓰면 None.

    Isaac Sim 은 모니터에 직접 붙을 때와 같은 이벤트를 내고, 영상은 JPEG 를 base64 로 "jpeg" 칸에 넣습니다.
    """
    if not isinstance(data, dict) or data.get("type") not in TYPES:
        return None
    event = dict(data)
    event.pop("blob", None)
    text = event.pop(SIM_IMAGE_KEY, None)
    if not text:
        return event, None
    try:
        blob = base64.b64decode(str(text), validate=True)
    except (binascii.Error, ValueError):
        return None
    return event, (blob or None)


def _drum(value) -> Optional[int]:
    try:
        index = int(value)
    except (TypeError, ValueError):
        return None
    return index if index > 0 else None


def _path(value) -> Optional[str]:
    return str(value) if value else None


def reply_image(record: Dict) -> Optional[bytes]:
    """카메라 노드의 inspection_reply 에 실린 그림 (이상 맵 · 판독 표시, base64 JPEG). 없거나 못 읽으면 None."""
    text = record.get(REPLY_IMAGE_KEY) if isinstance(record, dict) else None
    if not text:
        return None
    try:
        return base64.b64decode(str(text), validate=True) or None
    except (binascii.Error, ValueError):
        return None


def reply_event(record: Dict) -> Optional[Dict]:
    """카메라 노드의 inspection_reply 하나 -> damage | label 이벤트 (sim_publisher.damage · label 과 같은 필드). 못 쓰면 None.

    record = {session, camera, drum, kind (damage | label), shot, reply (판정기의 답 그대로), jpeg (그림, reply_image 로 꺼냄)}.
    그림은 이벤트와 함께 이미지로 보냅니다 (모니터가 파일을 읽지 않음). map · read (파일 경로) 가 있으면 그대로 넘깁니다.
    """
    drum = _drum(record.get("drum"))
    shot = str(record.get("shot") or "")
    reply = record.get("reply") if isinstance(record.get("reply"), dict) else {}
    if drum is None:
        return None
    if record.get("kind") == "damage":
        if not shot:
            return None
        return dict(type="damage", drum=drum, view=shot, ok=bool(reply.get("ok")),
                    scores=reply.get("scores") or {}, thresholds=reply.get("thresholds") or {},
                    flags=reply.get("flags") or {}, shape=reply.get("shape"), ms=reply.get("ms"),
                    error=reply.get("error"), map=_path(record.get("map")))
    if record.get("kind") == "label":
        return dict(type="label", drum=drum, shot=shot or "label", ok=bool(reply.get("ok")), read=_path(record.get("read")),
                    **{k: reply.get(k) for k in LABEL_KEYS})
    return None


def verdict_event(gate: Dict) -> Optional[Dict]:
    """conveyor 노드의 gate_verdict 하나 -> verdict 이벤트. 카메라 노드가 판정한 드럼 (gate_source cameras) 만 만듭니다.

    Isaac Sim 이 검사 서버에 직접 맡긴 드럼 (gate_source model) 이나 모델 없이 정해 둔 값 (preset) 은 Isaac Sim 이
    모니터에 같은 판정을 보내므로 겹치지 않게 None 입니다.
    """
    if gate.get("gate_source") != "cameras":
        return None
    drum = _drum(gate.get("index"))
    if drum is None:
        return None
    event = dict(type="verdict", drum=drum)
    event.update({k: gate[k] for k in VERDICT_KEYS if k in gate})
    event["reasons"] = [str(r) for r in gate.get("reasons") or []]
    return event


def _check(name: str, value, limit: Optional[str] = None, ok: Optional[bool] = None, note: Optional[str] = None) -> Dict:
    """판단 근거 한 줄 (conveyor_diverter/monitor_taps.py 의 _check 와 같은 모양)."""
    return dict(name=name, value=value, limit=limit, ok=None if ok is None else bool(ok), note=note)


def _limit(limits: Optional[Dict], key: str) -> Optional[float]:
    try:
        return float((limits or {})[key])
    except (KeyError, TypeError, ValueError):
        return None


def pickup_event(verdict: Dict, limits: Optional[Dict] = None, attempt: int = 1) -> Optional[Dict]:
    """Cam2 판정 (DrumVerdict, stage pickup, 필드 이름 그대로의 dict) -> 적재 탭의 step 이벤트. 못 쓰면 None.

    limits = Isaac Sim layout 의 cameras.pickup (max_offset_m, max_height_error_m, max_tilt_deg). 없으면 기준 칸을 비웁니다.
    stage_status 는 보내지 않습니다 (드럼의 적재 상태는 Isaac Sim 의 monitor_taps 가 정함).
    """
    if verdict.get("stage") != "pickup":
        return None
    drum = _drum(verdict.get("drum_index"))
    if drum is None:
        return None
    detail = str(verdict.get("detail") or "")
    tries = f" ({int(attempt)} 번째)" if attempt and int(attempt) > 1 else ""
    if not verdict.get("pickup_measured"):
        return dict(type="step", drum=drum, stage="pallet", step=PICKUP_STEP, ok=False,
                    title=f"Cam2 픽업 확인: 윗면을 맞추지 못함{tries}",
                    summary=(detail or "드럼 윗면 원을 맞추지 못함")
                    + " -> conveyor 노드가 다시 재고, 정한 횟수를 넘으면 Isaac Sim 의 드럼 자세로 집음",
                    checks=[_check("윗면 원 맞춤", "실패", ok=False, note="픽업 지점 위 깊이 카메라 (Cam2)")],
                    data=dict(measured=False, attempt=int(attempt)), t=None)
    offset = float(verdict.get("pickup_offset_m") or 0.0)
    height = float(verdict.get("pickup_height_error_m") or 0.0)
    tilt = float(verdict.get("pickup_tilt_deg") or 0.0)
    x, y = float(verdict.get("pickup_x") or 0.0), float(verdict.get("pickup_y") or 0.0)
    max_offset, max_height, max_tilt = (_limit(limits, k) for k in ("max_offset_m", "max_height_error_m", "max_tilt_deg"))
    ok = bool(verdict.get("pickup_ok"))
    checks: List[Dict] = [
        _check("윗면 중심 차", f"{offset * 1000.0:.0f} mm", None if max_offset is None else f"≤ {max_offset * 1000.0:.0f} mm",
               None if max_offset is None else offset <= max_offset, "카메라 축(명목 픽업 지점)에서 잰 드럼 윗면 중심까지"),
        _check("윗면 높이 차", f"{height * 1000.0:+.0f} mm", None if max_height is None else f"± {max_height * 1000.0:.0f} mm",
               None if max_height is None else abs(height) <= max_height),
        _check("윗면 기울기", f"{tilt:.1f} 도", None if max_tilt is None else f"≤ {max_tilt:.1f} 도",
               None if max_tilt is None else tilt <= max_tilt),
        _check("집을 자리 (월드)", f"({x:.3f}, {y:.3f}) m", note="ARM #1 이 이 자리를 집음 (허용치 밖이어도 잰 자리를 씀)"),
    ]
    return dict(type="step", drum=drum, stage="pallet", step=PICKUP_STEP, ok=ok,
                title=f"Cam2 픽업 확인: 중심 차 {offset * 1000.0:.0f} mm, 높이 차 {height * 1000.0:+.0f} mm, "
                      f"기울기 {tilt:.1f} 도{tries}",
                summary=detail or ("허용치 안" if ok else "허용치 밖"), checks=checks,
                data=dict(measured=True, x=x, y=y, offset_m=offset, height_error_m=height, tilt_deg=tilt, attempt=int(attempt)),
                t=None)
