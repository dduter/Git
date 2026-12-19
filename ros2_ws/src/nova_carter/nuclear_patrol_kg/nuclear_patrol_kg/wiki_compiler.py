"""환각 방지(원장 고정 + 구조화 JSON 해설) LLM Wiki 컴파일러.

- 드럼 ID·선량(mSv/h)·시각·위치·모순 판정·증거 사진 경로는 SQLite/JSONL 원장 값으로
  결정론적 템플릿이 고정 삽입합니다 (LLM 이 숫자를 생성하거나 수정하지 못함).
- LLM 은 OpenAI 호환 API(`LLM_BASE_URL`, `LLM_API_KEY`, `LLM_MODEL`)로 추상화되어
  외부 경량 API(GPT/Gemini 등)와 로컬 Ollama 를 코드 수정 없이 전환합니다.
- 로컬 Ollama URL 사용 중 Isaac Sim 이 실행 중이면 자동으로 로컬 AI 호출을 차단하고
  오프라인 규칙 해설로 폴백합니다.
- LLM 출력이 원장에 없는 10자리 드럼 일련번호를 지어내면 가드레일이 즉시 차단하고
  결정론적 오프라인 해설로 대체합니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import sqlite3
import subprocess
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple
from urllib import error as urlerror
from urllib import request as urlrequest

from .lifecycle import analyze_lifecycle

_SERIAL_RE = re.compile(r"\b20\d{8}\b")
_LEVEL_KO = {"low": "저준위(A)", "intermediate": "중준위(B)", "high": "고준위"}
_STAGE_KO = {
    "STORAGE_SEED": "초기 보관 등록",
    "INTAKE_GATED": "반입 게이트 검사",
    "PALLETIZED": "ARM #1 팔레트 적재",
    "OVERPACKED": "ARM #2 오버팩 밀봉",
    "STORAGE_STORED": "지게차 보관소 이송",
    "DISPOSED": "반출/폐기 완료",
    "PATROL_CONFIRMED": "순찰 라벨·선량 확인",
    "PATROL_MISSING": "순찰 라벨 미확인",
    "PATROL_CONFLICT": "순찰 라벨 충돌",
    "DECON": "제염 진입",
    "DECON_DONE": "제염 완료",
    "SEALED": "ARM #3 볼트 체결",
}


def _default_isaac_running() -> bool:
    try:
        return (
            subprocess.run(
                ["pgrep", "-f", str(Path.home() / "isaacsim") + "/"],
                capture_output=True,
                timeout=3,
            ).returncode
            == 0
        )
    except (OSError, subprocess.SubprocessError):
        return False


def _is_local_url(url: str) -> bool:
    lower = (url or "").lower()
    return any(host in lower for host in ("127.0.0.1", "localhost", "0.0.0.0", "[::1]"))


def _strip_json_fences(text: str) -> str:
    """Gemini 등 일부 OpenAI 호환 응답에 포함되는 ```json ... ``` 펜스를 제거합니다."""
    cleaned = (text or "").strip()
    if cleaned.startswith("```"):
        cleaned = re.sub(r"^```(?:json)?\s*", "", cleaned, flags=re.IGNORECASE)
        cleaned = re.sub(r"\s*```$", "", cleaned)
    return cleaned.strip()


def _fmt_dose(val: Optional[float]) -> str:
    return f"{float(val):.3f} mSv/h" if val is not None else "-"


def validate_narrative_schema(raw: Any) -> Optional[Dict[str, Any]]:
    """LLM 구조화 JSON 응답의 스키마를 검증합니다."""
    if not isinstance(raw, dict):
        return None
    summary = str(raw.get("summary") or "").strip()
    cause = str(raw.get("cause_analysis") or "").strip()
    actions_in = raw.get("recommended_actions")
    links_in = raw.get("related_links")
    if not summary or not cause:
        return None
    if not isinstance(actions_in, list) or not all(isinstance(x, str) and x.strip() for x in actions_in):
        return None
    if links_in is None:
        links_in = []
    if not isinstance(links_in, list) or not all(isinstance(x, str) for x in links_in):
        return None
    return {
        "summary": summary,
        "cause_analysis": cause,
        "recommended_actions": [x.strip() for x in actions_in[:5]],
        "related_links": [x.strip() for x in links_in if x.strip()][:8],
    }


def check_hallucinated_serials(narrative: Dict[str, Any], allowed_serials: Set[str]) -> List[str]:
    """해설 문장에 원장 허용 집합에 없는 10자리 드럼 번호가 섞였는지 검사합니다."""
    blob = " ".join(
        [
            narrative.get("summary", ""),
            narrative.get("cause_analysis", ""),
            *narrative.get("recommended_actions", ()),
            *narrative.get("related_links", ()),
        ]
    )
    found = set(_SERIAL_RE.findall(blob))
    return sorted(found - allowed_serials)


def call_openai_compatible_llm(
    prompt: str,
    *,
    base_url: Optional[str] = None,
    api_key: Optional[str] = None,
    model: Optional[str] = None,
    timeout_s: float = 20.0,
    retry_delay_s: float = 1.5,
    isaac_running_fn: Callable[[], bool] = _default_isaac_running,
    urlopen_fn: Callable[..., Any] = urlrequest.urlopen,
) -> Tuple[Optional[Dict[str, Any]], str]:
    """OpenAI 호환 `/chat/completions` JSON 구조화 출력을 호출합니다.

    - Gemini/OpenAI 등 외부 API 는 코드 변경 없이 `LLM_BASE_URL`/`LLM_API_KEY`/`LLM_MODEL` 로 전환.
    - 무료 티어 HTTP 429 응답 시 1회 짧게 대기 후 재시도하고, 실패 시 `llm_rate_limited` 로 폴백.
    반환: `(validated_narrative_or_None, mode_reason)`
    """
    resolved_url = (base_url if base_url is not None else os.environ.get("LLM_BASE_URL", "")).strip()
    resolved_model = (model if model is not None else os.environ.get("LLM_MODEL", "")).strip()
    resolved_key = (api_key if api_key is not None else os.environ.get("LLM_API_KEY", "")).strip()
    if not resolved_url or not resolved_model:
        return None, "llm_unconfigured"
    if _is_local_url(resolved_url) and isaac_running_fn():
        return None, "blocked_isaac_running"

    endpoint = resolved_url.rstrip("/")
    if not endpoint.endswith("/chat/completions"):
        endpoint = f"{endpoint}/chat/completions"

    body = {
        "model": resolved_model,
        "temperature": 0.1,
        "response_format": {"type": "json_object"},
        "messages": [
            {
                "role": "system",
                "content": (
                    "당신은 방사성폐기물 시설 관제 위키 작성기입니다. "
                    "제공된 JSON 원장 사실(특히 dose_trend, causal_chain.precursors, contradictions)만 근거로 한국어 JSON 객체 "
                    '{"summary": str, "cause_analysis": str, "recommended_actions": [str], "related_links": [str]} '
                    "만 출력하세요. "
                    "cause_analysis는 '감지 트리거 → 선행 공정 로그 수치 → 물리적 원인 추론' 순서로 서술하고, "
                    "recommended_actions는 causal_chain.action_tier(RECHECK/OVERPACK_ISOLATE/DISPOSE_REVIEW)에 맞춰 "
                    "실행 가능한 현장 조치를 우선순위로 제시하세요. 원장에 없는 드럼 번호·선량·위치를 절대 지어내지 마세요."
                ),
            },
            {"role": "user", "content": prompt},
        ],
    }
    headers = {"Content-Type": "application/json"}
    if resolved_key:
        headers["Authorization"] = f"Bearer {resolved_key}"

    req = urlrequest.Request(
        endpoint,
        data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
        headers=headers,
        method="POST",
    )
    raw_text = ""
    for attempt in range(2):
        try:
            with urlopen_fn(req, timeout=timeout_s) as resp:
                raw_text = resp.read().decode("utf-8")
            break
        except urlerror.HTTPError as exc:
            if exc.code == 429 and attempt == 0:
                if retry_delay_s > 0:
                    time.sleep(retry_delay_s)
                continue
            return None, "llm_rate_limited" if exc.code == 429 else f"llm_http_{exc.code}"
        except (urlerror.URLError, TimeoutError, OSError) as exc:
            return None, f"llm_error:{type(exc).__name__}"

    try:
        outer = json.loads(raw_text)
        content = outer["choices"][0]["message"]["content"]
        parsed = json.loads(_strip_json_fences(content))
    except (KeyError, IndexError, TypeError, json.JSONDecodeError) as exc:
        return None, f"llm_error:{type(exc).__name__}"

    validated = validate_narrative_schema(parsed)
    if validated is None:
        return None, "llm_invalid_schema"
    return validated, f"llm:{resolved_model}"


def call_openai_compatible_text(
    prompt: str,
    *,
    system_prompt: str = "",
    base_url: Optional[str] = None,
    api_key: Optional[str] = None,
    model: Optional[str] = None,
    timeout_s: float = 20.0,
    retry_delay_s: float = 1.5,
    urlopen_fn: Callable[..., Any] = urlrequest.urlopen,
) -> Tuple[Optional[str], str]:
    """OpenAI 호환 `/chat/completions` 텍스트 응답(Q&A 공용)을 호출합니다."""
    resolved_url = (base_url if base_url is not None else os.environ.get("LLM_BASE_URL", "")).strip()
    resolved_model = (model if model is not None else os.environ.get("LLM_MODEL", "")).strip()
    resolved_key = (api_key if api_key is not None else os.environ.get("LLM_API_KEY", "")).strip()
    if not resolved_url or not resolved_model:
        return None, "llm_unconfigured"

    endpoint = resolved_url.rstrip("/")
    if not endpoint.endswith("/chat/completions"):
        endpoint = f"{endpoint}/chat/completions"

    messages = []
    if system_prompt:
        messages.append({"role": "system", "content": system_prompt})
    messages.append({"role": "user", "content": prompt})

    body = {"model": resolved_model, "temperature": 0.1, "messages": messages}
    headers = {"Content-Type": "application/json"}
    if resolved_key:
        headers["Authorization"] = f"Bearer {resolved_key}"

    req = urlrequest.Request(
        endpoint,
        data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
        headers=headers,
        method="POST",
    )
    for attempt in range(2):
        try:
            with urlopen_fn(req, timeout=timeout_s) as resp:
                outer = json.loads(resp.read().decode("utf-8"))
            text = str(outer["choices"][0]["message"]["content"]).strip()
            return (text, f"llm:{resolved_model}") if text else (None, "llm_empty")
        except urlerror.HTTPError as exc:
            if exc.code == 429 and attempt == 0:
                if retry_delay_s > 0:
                    time.sleep(retry_delay_s)
                continue
            return None, "llm_rate_limited" if exc.code == 429 else f"llm_http_{exc.code}"
        except (urlerror.URLError, TimeoutError, KeyError, IndexError, TypeError, json.JSONDecodeError, OSError) as exc:
            return None, f"llm_error:{type(exc).__name__}"
    return None, "llm_rate_limited"


def _fallback_drum_narrative(ledger: Dict[str, Any]) -> Dict[str, Any]:
    ser = ledger["serial"]
    contras = ledger.get("contradictions") or []
    zone = ledger.get("zone") or "미배치"
    related = []
    if ledger.get("zone"):
        related.append(f"[[{ledger['zone']}]]")
    for o in ledger.get("patrol_observations") or ():
        if o.get("viewpoint"):
            link = f"[[{o['viewpoint']}]]"
            if link not in related:
                related.append(link)

    if contras:
        codes = ", ".join(sorted({c["code"] for c in contras}))
        summary = (
            f"드럼 [[{ser}]] 에서 공정 간 모순({codes}) {len(contras)}건이 검출되어 운영자 확인이 필요합니다."
        )
        cause = " / ".join(c["summary"] for c in contras)
        actions = []
        for c in contras:
            act = c.get("recommended_action")
            if act and act not in actions:
                actions.append(act)
    elif (ledger.get("causal_chain") or {}).get("root_cause") not in (None, "NORMAL"):
        # 순찰 관측은 일치해도 전 공정 역추적에서 원인이 도출된 드럼을 "정상 확인"이라고 쓰지 않습니다.
        chain = ledger["causal_chain"]
        level = chain.get("confidence_level")
        summary = (
            f"드럼 [[{ser}]] 은(는) 순찰 관측과 반입 원장은 일치하지만 전 공정 역추적에서 "
            f"`{chain.get('root_cause')}` 가 도출되어 확인이 필요합니다" + (f" (확신 {level})." if level else ".")
        )
        cause = str(chain.get("hypothesis") or "")
        actions = list(chain.get("recommended_actions") or []) or ["현장 점검 및 차기 순찰 재확인"]
    elif ledger.get("patrol_observations"):
        summary = (
            f"드럼 [[{ser}]] 은(는) 구역 {zone} 에서 순찰 관측과 반입 원장이 일치하며 정상 확인되었습니다."
        )
        cause = (
            f"반입 기준선량({_fmt_dose(ledger.get('intake_dose_msvh'))})과 "
            f"순찰 측정선량({_fmt_dose(ledger.get('patrol_dose_msvh'))}) 모두 정상 범위이며 위치 모순이 없습니다."
        )
        actions = ["정기 순찰 주기 유지"]
    else:
        summary = (
            f"드럼 [[{ser}]] 은(는) 반입 DB({ledger.get('db_container') or '미처리'}, 위치 {ledger.get('db_location') or '이송 대기'})에 "
            f"기록되어 있으며 아직 순찰 관측 전입니다."
        )
        cause = "반입·적재 또는 격리 이송 단계이며 차기 Nova Carter 순찰 시 교차 검증 대상입니다."
        actions = ["보관소 배치 완료 후 차기 순찰에서 라벨·선량 교차 확인"]

    return {
        "summary": summary,
        "cause_analysis": cause,
        "recommended_actions": actions or ["운영자 정기 모니터링 유지"],
        "related_links": related[:8],
    }


def _fallback_zone_narrative(z_ledger: Dict[str, Any]) -> Dict[str, Any]:
    key = z_ledger["key"]
    contras = z_ledger.get("contradictions") or []
    drums = z_ledger.get("drums") or []
    related = [f"[[{d}]]" for d in drums[:6]]
    if z_ledger.get("zone") and z_ledger["zone"] != key:
        related.insert(0, f"[[{z_ledger['zone']}]]")

    if contras:
        summary = (
            f"구역/면 [[{key}]] 에서 모순·결함 {len(contras)}건이 누적되어 현장 환경 또는 적재 상태 점검이 필요합니다."
        )
        cause = " / ".join(c["summary"] for c in contras[:3])
        actions = []
        for c in contras:
            act = c.get("recommended_action")
            if act and act not in actions:
                actions.append(act)
    else:
        summary = (
            f"구역/면 [[{key}]] 은(는) 점검 {z_ledger.get('inspection_count', 0)}회, "
            f"관련 드럼 {len(drums)}개 모두 특이 결함 없이 정상 유지 중입니다."
        )
        cause = f"누적 재촬영 {z_ledger.get('total_retakes', 0)}회, 반복 미판독·등급 이탈 없음."
        actions = ["현행 순찰 주기 유지"]

    return {
        "summary": summary,
        "cause_analysis": cause,
        "recommended_actions": actions or ["정기 점검 유지"],
        "related_links": related[:8],
    }


def render_drum_wiki_markdown(
    ledger: Dict[str, Any],
    narrative: Dict[str, Any],
    *,
    mode: str,
    compiled_at: str,
) -> str:
    """고정 원장 표 + 검증된 해설 블록으로 드럼 마크다운 위키를 렌더링합니다."""
    ser = ledger["serial"]
    lvl = _LEVEL_KO.get(str(ledger.get("level") or "").lower(), str(ledger.get("level") or "-"))
    lines = [
        f"# 드럼 `{ser}` 생애주기 위키",
        "",
        f"> 생성 시각: `{compiled_at}` · 작성 모드: `{mode}` · 상태: **`{ledger['status']}`**",
        "",
        "## 1. 고정 원장 (SQLite / 순찰 로그 사실 — LLM 미수정)",
        "",
        "| 항목 | 값 |",
        "| --- | --- |",
        f"| 일련번호 | `{ser}` |",
        f"| 방사선 등급 | {lvl} |",
        f"| DB 용기 / 위치 | {ledger.get('db_container') or '-'} / `{ledger.get('db_location') or '이송 대기'}` |",
        f"| 반입 기준 선량 | `{_fmt_dose(ledger.get('intake_dose_msvh'))}` |",
        f"| 순찰 최신 선량 | `{_fmt_dose(ledger.get('patrol_dose_msvh'))}` |",
        f"| 순찰 관측 횟수 | {len(ledger.get('patrol_observations') or ())}회 |",
        f"| 검출 모순 건수 | {len(ledger.get('contradictions') or ())}건 |",
    ]
    trend = ledger.get("dose_trend")
    if isinstance(trend, dict) and (trend.get("sample_count") or 0) >= 2:
        delta = trend.get("delta_msvh")
        delta_s = f"{delta:+.3f} mSv/h" if delta is not None else "-"
        lines.append(
            f"| 선량 시계열 추세 | `{trend.get('direction')}` "
            f"(`{_fmt_dose(trend.get('baseline_msvh'))}` → `{_fmt_dose(trend.get('latest_msvh'))}`, "
            f"{delta_s}, {trend.get('sample_count')}회) |"
        )
    lines.extend([
        "",
        "## 2. 요약 및 원인 해석",
        "",
        narrative["summary"],
        "",
        f"- **원인 분석**: {narrative['cause_analysis']}",
        "- **권고 조치**:",
    ])
    for act in narrative.get("recommended_actions") or ():
        lines.append(f"  - {act}")
    if narrative.get("related_links"):
        lines.append(f"- **연관 위키**: {' · '.join(narrative['related_links'])}")

    contras = ledger.get("contradictions") or []
    lines.extend(["", "## 3. 공정 간 모순 검출 내역", ""])
    if contras:
        lines.append("| 심각도 | 코드 | 위치 | 내용 | 권고 조치 |")
        lines.append("| --- | --- | --- | --- | --- |")
        for c in contras:
            loc = c.get("viewpoint") or c.get("zone") or "-"
            lines.append(
                f"| **{c['severity']}** | `{c['code']}` | [[{loc}]] | {c['summary']} | {c.get('recommended_action') or '-'} |"
            )
    else:
        lines.append("- 검출된 공정 간 모순 없음.")

    cc = ledger.get("causal_chain") or {}
    if cc.get("unalarmed_suspect"):
        lines.extend([
            "",
            "### 의심 후보 (알람 없음, 참고용)",
            "",
            f"- 감지 알람은 없지만 {'이 드럼의 공정 기록' if cc.get('suspect_basis') != 'EQUIPMENT_CONTEXT' else '같은 장비를 거친 앞뒤 드럼의 이상 경향'}상 `{cc.get('suspect_cause')}` 확률이 {float(cc.get('suspect_probability') or 0):.0%} 입니다.",
            "- 경고·조치 등급이 아닌 참고 정보입니다. 차기 순찰 때 이 드럼을 우선 확인하세요.",
        ])
        for c in (cc.get("candidates") or [])[:3]:
            lines.append(f"  - 후보 `{c['cause']}` {float(c['probability']):.0%}")
    if cc.get("root_cause") and cc.get("root_cause") != "NORMAL":
        lines.extend([
            "",
            "### 생애주기 인과 역추적 결과",
            "",
            f"- **근본 원인**: `{cc.get('root_cause')}` · **조치 등급**: `{cc.get('action_tier')}`",
            f"- **정답 대조**: `{cc.get('ground_truth_cause') or 'NO_RECORDED_PRECURSOR'}` (`{cc.get('ground_truth_status') or 'NO_GROUND_TRUTH'}`)",
            f"- **가설**: {cc.get('hypothesis')}",
        ])
        cands = cc.get("candidates") or []
        if cands:
            lines.append(
                "- **원인 후보(확률)**: "
                + " · ".join(f"`{c['cause']}` {float(c['probability']):.0%}" for c in cands[:3])
                + f" (확신 `{cc.get('confidence_level')}`, 원인 없음 {float(cc.get('p_no_fault') or 0):.0%}, 규칙표 단독 판정 `{cc.get('rule_root_cause')}`)"
            )
        for f in cc.get("sequence_findings") or ():
            lines.append(f"- **공정 순서 결함**: `{f.get('code')}` {f.get('message')}")
        wac = cc.get("wac") or {}
        if wac:
            bad = [c["id"] for c in wac.get("checks", ()) if c.get("status") != "PASS"]
            lines.append(
                f"- **인수 기준(WAC)**: `{wac.get('status')}` · 분류 참고 `{wac.get('iaea_class_hint')}`"
                + (f" · 미충족/미확인 {', '.join(bad)}" if bad else "")
                + " (시연용 매핑, 규제 판정 아님)"
            )
        for p in cc.get("precursors") or ():
            lines.append(
                f"  - 선행 로그: `{p.get('stage')}` / `{p.get('robot_id')}` "
                f"`{p.get('metric_name')}={p.get('metric_value')}{p.get('unit')}`"
            )
        for act in cc.get("recommended_actions") or ():
            lines.append(f"  - 조치: {act}")

    timeline = ledger.get("timeline") or []
    lines.extend(["", "## 4. 생애주기 타임라인", ""])
    if timeline:
        lines.append("| 시각 | 공정 | 단계 | 위치/용기 | 선량 | 라벨/결함 |")
        lines.append("| --- | --- | --- | --- | --- | --- |")
        for ev in timeline:
            st = _STAGE_KO.get(ev.get("stage", ""), ev.get("stage", "-"))
            loc_col = " / ".join(x for x in (ev.get("location"), ev.get("container")) if x) or "-"
            flag = " / ".join(x for x in (ev.get("label_status"), ev.get("defect")) if x and x != "none") or "-"
            lines.append(
                f"| `{ev.get('timestamp') or '-'}` | `{ev.get('phase')}` | {st} | {loc_col} | `{_fmt_dose(ev.get('dose_msvh'))}` | {flag} |"
            )
    else:
        lines.append("- 누적 이력 없음.")

    photos = ledger.get("photos") or []
    if photos:
        lines.extend(["", "## 5. 증거 사진", ""])
        for p in photos:
            lines.append(f"- `{Path(p).name}` (`{p}`)")

    return "\n".join(lines) + "\n"


def render_zone_wiki_markdown(
    z_ledger: Dict[str, Any],
    narrative: Dict[str, Any],
    *,
    mode: str,
    compiled_at: str,
) -> str:
    """구역/촬영면 단위 마크다운 위키를 렌더링합니다."""
    key = z_ledger["key"]
    drums = z_ledger.get("drums") or []
    contras = z_ledger.get("contradictions") or []
    lines = [
        f"# 구역 · 촬영면 `{key}` 위키",
        "",
        f"> 생성 시각: `{compiled_at}` · 작성 모드: `{mode}` · 소속 구역: `구역 {z_ledger['zone']}`",
        "",
        "## 1. 고정 집계 (SQLite / 순찰 로그 사실)",
        "",
        "| 항목 | 값 |",
        "| --- | --- |",
        f"| 식별자 | `{key}` |",
        f"| 소속 구역 / 팔레트 | `구역 {z_ledger['zone']}` / `{z_ledger.get('pallet') or '-'}` |",
        f"| 누적 점검 횟수 | {z_ledger.get('inspection_count', 0)}회 |",
        f"| 누적 재촬영 횟수 | {z_ledger.get('total_retakes', 0)}회 |",
        f"| 관련 드럼 수 | {len(drums)}개 |",
        f"| 누적 결함·모순 | {len(contras)}건 |",
        "",
        "## 2. 요약 및 권고 조치",
        "",
        narrative["summary"],
        "",
        f"- **분석**: {narrative['cause_analysis']}",
        "- **권고 조치**:",
    ]
    for act in narrative.get("recommended_actions") or ():
        lines.append(f"  - {act}")
    if drums:
        lines.extend(["", "## 3. 소속 드럼 위키", ""])
        lines.append(" · ".join(f"[[{d}]]" for d in drums))

    lines.extend(["", "## 4. 구역 모순·반복 결함", ""])
    if contras:
        for c in contras:
            lines.append(f"- **[{c['severity']}] `{c['code']}`**: {c['summary']}")
    else:
        lines.append("- 특이 반복 결함 없음.")

    return "\n".join(lines) + "\n"


def render_index_wiki_markdown(
    analysis: Dict[str, Any],
    *,
    mode_summary: str,
    compiled_at: str,
) -> str:
    """전체 시설 순찰·반입 통합 인덱스 위키(`index.md`)를 렌더링합니다."""
    m = analysis["metrics"]
    contras = analysis["contradictions"]
    lines = [
        "# 방사성폐기물 반입 · 순찰 통합 위키 인덱스",
        "",
        f"> 마지막 컴파일: `{compiled_at}` · 모드: `{mode_summary}`",
        "",
        "## 1. 정량 지표",
        "",
        "| 지표 | 값 |",
        "| --- | --- |",
        f"| 전체 관리 드럼 | {m['total_drums']}개 (순찰 교차확인 {m['patrolled_drums']}개) |",
        f"| 검출된 공정 간 모순 | {m['total_contradictions']}건 (HIGH {m['high_severity_count']}건) |",
        f"| 재점검(RECHECK) 자동 해소 | {m['recheck_resolved']} / {m['recheck_opened']}건 |",
        f"| 이송 중 지연 보류(HOLD) | {m['in_progress_holds']}건 |",
        "",
        "## 2. 주요 공정 간 모순 (우선 조치 대상)",
        "",
    ]
    if contras:
        lines.append("| 심각도 | 코드 | 대상 | 요약 |")
        lines.append("| --- | --- | --- | --- |")
        for c in contras:
            target = f"[[{c['serial']}]]" if c.get("serial") else f"[[{c.get('viewpoint') or c.get('zone')}]]"
            lines.append(f"| **{c['severity']}** | `{c['code']}` | {target} | {c['summary']} |")
    else:
        lines.append("- 현재 검출된 공정 간 모순 없음.")

    lines.extend(["", "## 3. 구역 · 촬영면 위키", ""])
    lines.append(" · ".join(f"[[{k}]]" for k in sorted(analysis["zones"].keys())) or "- 없음")

    lines.extend(["", "## 4. 드럼 위키 목록", ""])
    alarm_drums = [s for s, d in analysis["drums"].items() if d["status"] in ("ALARM", "WARN")]
    normal_drums = [s for s, d in analysis["drums"].items() if d["status"] not in ("ALARM", "WARN")]
    if alarm_drums:
        lines.append("- **경보/주의 드럼**: " + " · ".join(f"[[{s}]]" for s in alarm_drums))
    if normal_drums:
        lines.append("- **정상/보관 드럼**: " + " · ".join(f"[[{s}]]" for s in normal_drums))

    eq_findings = analysis.get("equipment_findings") or []
    lines.extend(["", "## 5. 로봇 · 센서 · 인프라 이상 추적", ""])
    if eq_findings:
        for ef in eq_findings:
            lines.append(
                f"- **[{ef['severity']}] `{ef['code']}` ({ef['target_id']})**: {ef['summary']} -> {ef.get('recommended_action') or '-'}"
            )
    else:
        lines.append("- 특이 장비·인프라 고장 징후 없음.")

    return "\n".join(lines) + "\n"


def compile_wiki(
    *,
    db_path: Optional[Path | str] = None,
    patrol_log_dir: Optional[Path | str] = None,
    output_dir: Optional[Path | str] = None,
    use_llm: bool = False,
    max_llm_calls: Optional[int] = None,
    llm_call: Optional[Callable[[str], Tuple[Optional[Dict[str, Any]], str]]] = None,
    analysis: Optional[Dict[str, Any]] = None,
    run_id: Optional[str] = None,
    lap: Optional[int] = None,
    archive_fts_db: Optional[Path | str] = None,
) -> Dict[str, Any]:
    """생애주기 분석 결과를 `wiki/` 마크다운 문서 세트로 컴파일합니다.

    - `use_llm=False` (기본): 오프라인 규칙 기반 결정론적 위키를 즉시 생성합니다.
    - `use_llm=True`: 모순이 있는 드럼/구역만 LLM 구조화 해설을 호출하고(최대 `max_llm_calls`건 상한),
      가드레일 검증 실패 또는 장애 시 즉시 오프라인 해설로 폴백합니다.
    """
    result = analysis if analysis is not None else analyze_lifecycle(db_path=db_path, patrol_log_dir=patrol_log_dir)
    compiled_at = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")
    allowed_serials = set(result["drums"].keys())
    caller = llm_call or (lambda prompt: call_openai_compatible_llm(prompt))
    if max_llm_calls is None:
        try:
            call_budget = max(0, int(os.environ.get("WIKI_MAX_LLM_CALLS", "8")))
        except ValueError:
            call_budget = 8
    else:
        call_budget = max(0, int(max_llm_calls))

    drum_pages: Dict[str, Dict[str, Any]] = {}
    zone_pages: Dict[str, Dict[str, Any]] = {}
    llm_used = 0
    llm_calls_made = 0
    guardrail_blocks = 0

    for ser, ledger in sorted(result["drums"].items()):
        mode = "template_offline"
        narrative = _fallback_drum_narrative(ledger)
        if use_llm and ledger.get("contradictions"):
            if llm_calls_made >= call_budget:
                mode = "template_offline(llm_budget_cap)"
            else:
                cc = ledger.get("causal_chain") or {}
                prompt = json.dumps(
                    {
                        "kind": "drum",
                        "serial": ser,
                        "level": ledger.get("level"),
                        "db_location": ledger.get("db_location"),
                        "intake_dose_msvh": ledger.get("intake_dose_msvh"),
                        "patrol_dose_msvh": ledger.get("patrol_dose_msvh"),
                        "dose_trend": ledger.get("dose_trend"),
                        "causal_chain": {
                            "root_cause": cc.get("root_cause"),
                            "ground_truth_cause": cc.get("ground_truth_cause"),
                            "ground_truth_status": cc.get("ground_truth_status"),
                            "candidates": cc.get("candidates"),
                            "sequence_findings": cc.get("sequence_findings"),
                            "wac_status": (cc.get("wac") or {}).get("status"),
                            "action_tier": cc.get("action_tier"),
                            "detection_triggers": cc.get("detection_triggers"),
                            "hypothesis": cc.get("hypothesis"),
                            "precursors": cc.get("precursors"),
                            "recommended_actions": cc.get("recommended_actions"),
                        },
                        "contradictions": ledger.get("contradictions"),
                        "timeline_tail": (ledger.get("timeline") or [])[-6:],
                    },
                    ensure_ascii=False,
                )
                llm_calls_made += 1
                llm_out, llm_mode = caller(prompt)
                if llm_out is not None:
                    hallucinated = check_hallucinated_serials(llm_out, allowed_serials)
                    if hallucinated:
                        guardrail_blocks += 1
                        mode = f"fallback_guardrail(blocked={len(hallucinated)})"
                    else:
                        narrative = llm_out
                        mode = llm_mode
                        llm_used += 1
                else:
                    mode = f"template_offline({llm_mode})"

        md = render_drum_wiki_markdown(ledger, narrative, mode=mode, compiled_at=compiled_at)
        drum_pages[ser] = {
            "kind": "drum",
            "key": ser,
            "status": ledger["status"],
            "mode": mode,
            "contradiction_count": len(ledger.get("contradictions") or ()),
            "markdown": md,
            "narrative": narrative,
            "photos": ledger.get("photos") or [],
        }

    for zkey, z_ledger in sorted(result["zones"].items()):
        mode = "template_offline"
        narrative = _fallback_zone_narrative(z_ledger)
        if use_llm and z_ledger.get("contradictions"):
            if llm_calls_made >= call_budget:
                mode = "template_offline(llm_budget_cap)"
            else:
                prompt = json.dumps(
                    {
                        "kind": "zone",
                        "key": zkey,
                        "zone": z_ledger.get("zone"),
                        "inspection_count": z_ledger.get("inspection_count"),
                        "total_retakes": z_ledger.get("total_retakes"),
                        "drums": z_ledger.get("drums"),
                        "contradictions": z_ledger.get("contradictions"),
                    },
                    ensure_ascii=False,
                )
                llm_calls_made += 1
                llm_out, llm_mode = caller(prompt)
                if llm_out is not None:
                    hallucinated = check_hallucinated_serials(llm_out, allowed_serials)
                    if hallucinated:
                        guardrail_blocks += 1
                        mode = f"fallback_guardrail(blocked={len(hallucinated)})"
                    else:
                        narrative = llm_out
                        mode = llm_mode
                        llm_used += 1
                else:
                    mode = f"template_offline({llm_mode})"

        md = render_zone_wiki_markdown(z_ledger, narrative, mode=mode, compiled_at=compiled_at)
        zone_pages[zkey] = {
            "kind": "zone",
            "key": zkey,
            "status": "WARN" if z_ledger.get("contradictions") else "OK",
            "mode": mode,
            "contradiction_count": len(z_ledger.get("contradictions") or ()),
            "markdown": md,
            "narrative": narrative,
            "photos": [],
        }

    mode_summary = f"hybrid_llm(used={llm_used}, guardrail_blocks={guardrail_blocks})" if use_llm else "template_offline"
    index_md = render_index_wiki_markdown(result, mode_summary=mode_summary, compiled_at=compiled_at)

    written_dir: Optional[str] = None
    target_dir = Path(output_dir) if output_dir is not None else (
        Path(patrol_log_dir) / "wiki" if patrol_log_dir is not None else None
    )
    if target_dir is not None:
        (target_dir / "drums").mkdir(parents=True, exist_ok=True)
        (target_dir / "zones").mkdir(parents=True, exist_ok=True)
        (target_dir / "index.md").write_text(index_md, encoding="utf-8")
        for ser, page in drum_pages.items():
            (target_dir / "drums" / f"{ser}.md").write_text(page["markdown"], encoding="utf-8")
        for zkey, page in zone_pages.items():
            safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", zkey)
            (target_dir / "zones" / f"{safe_name}.md").write_text(page["markdown"], encoding="utf-8")
        manifest = {
            "compiled_at": compiled_at,
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "run_id": run_id or target_dir.parent.name or "default",
            "lap": lap,
            "mode": mode_summary,
            "metrics": result["metrics"],
            "drums": [
                {"key": k, "status": v["status"], "contradiction_count": v["contradiction_count"], "mode": v["mode"]}
                for k, v in drum_pages.items()
            ],
            "zones": [
                {"key": k, "status": v["status"], "contradiction_count": v["contradiction_count"], "mode": v["mode"]}
                for k, v in zone_pages.items()
            ],
        }
        (target_dir / "manifest.json").write_text(
            json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        written_dir = str(target_dir)
        resolved_run_id = run_id or target_dir.parent.name or "default"
        fts_payload = {
            "index_markdown": index_md,
            "drums": drum_pages,
            "zones": zone_pages,
        }
        fts_path = build_wiki_fts_index(
            fts_payload,
            target_dir / "wiki_fts.sqlite",
            run_id=resolved_run_id,
        )
        if archive_fts_db is not None:
            build_wiki_fts_index(
                fts_payload,
                archive_fts_db,
                run_id=resolved_run_id,
            )
    else:
        fts_path = None
        resolved_run_id = run_id or "default"

    causal_findings = [
        {
            "serial": ser,
            "root_cause": (ledger.get("causal_chain") or {}).get("root_cause"),
            "ground_truth_cause": (ledger.get("causal_chain") or {}).get("ground_truth_cause"),
            "ground_truth_match": (ledger.get("causal_chain") or {}).get("ground_truth_match"),
            "ground_truth_status": (ledger.get("causal_chain") or {}).get("ground_truth_status"),
            "action_tier": (ledger.get("causal_chain") or {}).get("action_tier"),
            "detection_triggers": (ledger.get("causal_chain") or {}).get("detection_triggers") or [],
            "candidates": [
                {"cause": c.get("cause"), "probability": c.get("probability")}
                for c in ((ledger.get("causal_chain") or {}).get("candidates") or [])[:3]
            ],
            "confidence_level": (ledger.get("causal_chain") or {}).get("confidence_level"),
            "rule_root_cause": (ledger.get("causal_chain") or {}).get("rule_root_cause"),
            "sequence_findings": [f.get("code") for f in ((ledger.get("causal_chain") or {}).get("sequence_findings") or [])],
            "wac_status": ((ledger.get("causal_chain") or {}).get("wac") or {}).get("status"),
        }
        for ser, ledger in sorted(result["drums"].items())
        if (ledger.get("causal_chain") or {}).get("root_cause") not in (None, "", "NORMAL")
    ]

    suspect_findings = [
        {
            "serial": ser,
            "suspect_cause": (ledger.get("causal_chain") or {}).get("suspect_cause"),
            "suspect_probability": (ledger.get("causal_chain") or {}).get("suspect_probability"),
            "suspect_basis": (ledger.get("causal_chain") or {}).get("suspect_basis"),
            "equipment_degraded": (ledger.get("causal_chain") or {}).get("equipment_degraded"),
            "candidates": [
                {"cause": c.get("cause"), "probability": c.get("probability")}
                for c in ((ledger.get("causal_chain") or {}).get("candidates") or [])[:3]
            ],
        }
        for ser, ledger in sorted(result["drums"].items())
        if (ledger.get("causal_chain") or {}).get("unalarmed_suspect")
    ]

    return {
        "ok": True,
        "compiled_at": compiled_at,
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "run_id": resolved_run_id,
        "lap": lap,
        "mode": mode_summary,
        "llm_used": llm_used,
        "guardrail_blocks": guardrail_blocks,
        "output_dir": written_dir,
        "fts_db_path": str(fts_path) if fts_path is not None else None,
        "archive_fts_db": str(archive_fts_db) if archive_fts_db is not None else None,
        "causal_findings": causal_findings,
        "suspect_findings": suspect_findings,
        "equipment_findings": result.get("equipment_findings") or [],
        "index_markdown": index_md,
        "drums": drum_pages,
        "zones": zone_pages,
        "metrics": result["metrics"],
    }


def _sanitize_fts_query(query: str) -> str:
    """FTS5 syntax error 를 유발하는 특수문자를 정리해 안전한 MATCH 질의를 생성합니다."""
    tokens = [t.strip().replace('"', "") for t in re.split(r"\s+", query.strip()) if t.strip()]
    tokens = [t for t in tokens if t]
    if not tokens:
        return ""
    return " AND ".join(f'"{t}"' for t in tokens)


def build_wiki_fts_index(
    compiled: Dict[str, Any],
    fts_db_path: Path | str,
    *,
    run_id: str = "default",
) -> Path:
    """컴파일된 위키 문서를 SQLite FTS5 가상 테이블(`wiki_fts`)에 색인합니다."""
    path = Path(fts_db_path)
    path.parent.mkdir(parents=True, exist_ok=True)
    con = sqlite3.connect(path, timeout=5)
    try:
        try:
            con.execute("PRAGMA journal_mode=WAL")
        except sqlite3.OperationalError:
            pass
        con.execute(
            """
            CREATE VIRTUAL TABLE IF NOT EXISTS wiki_fts USING fts5(
                run_id UNINDEXED,
                kind UNINDEXED,
                key,
                title,
                status,
                contradictions,
                body,
                tokenize='unicode61'
            )
            """
        )
        con.execute("DELETE FROM wiki_fts WHERE run_id = ?", (run_id,))
        rows: List[Tuple[str, str, str, str, str, str, str]] = [
            (
                run_id,
                "index",
                "index",
                "방사성폐기물 반입 · 순찰 통합 위키 인덱스",
                "INDEX",
                "",
                str(compiled.get("index_markdown") or ""),
            )
        ]
        for ser, page in (compiled.get("drums") or {}).items():
            narrative = page.get("narrative") or {}
            rows.append(
                (
                    run_id,
                    "drum",
                    str(ser),
                    f"드럼 {ser}",
                    str(page.get("status") or ""),
                    str(narrative.get("summary") or ""),
                    str(page.get("markdown") or ""),
                )
            )
        for zkey, page in (compiled.get("zones") or {}).items():
            narrative = page.get("narrative") or {}
            rows.append(
                (
                    run_id,
                    "zone",
                    str(zkey),
                    f"구역/촬영면 {zkey}",
                    str(page.get("status") or ""),
                    str(narrative.get("summary") or ""),
                    str(page.get("markdown") or ""),
                )
            )
        con.executemany(
            "INSERT INTO wiki_fts(run_id, kind, key, title, status, contradictions, body) "
            "VALUES (?, ?, ?, ?, ?, ?, ?)",
            rows,
        )
        con.commit()
    finally:
        con.close()
    return path


def search_wiki_fts(
    fts_db_path: Path | str,
    query: str,
    *,
    limit: int = 20,
    run_id: Optional[str] = None,
) -> List[Dict[str, Any]]:
    """SQLite FTS5 인덱스에서 위키 문서를 전문 검색합니다 (부분 문자열 LIKE 폴백 포함)."""
    path = Path(fts_db_path)
    q_raw = (query or "").strip()
    if not path.exists() or not q_raw:
        return []
    safe_limit = max(1, min(int(limit), 100))
    fts_q = _sanitize_fts_query(q_raw)

    con = sqlite3.connect(path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        rows: List[sqlite3.Row] = []
        if fts_q:
            sql = (
                "SELECT run_id, kind, key, title, status, contradictions, "
                "snippet(wiki_fts, 6, '[', ']', '...', 24) AS snippet, "
                "bm25(wiki_fts) AS score "
                "FROM wiki_fts WHERE wiki_fts MATCH ?"
            )
            params: List[Any] = [fts_q]
            if run_id:
                sql += " AND run_id = ?"
                params.append(run_id)
            sql += " ORDER BY score ASC LIMIT ?"
            params.append(safe_limit)
            try:
                rows = con.execute(sql, params).fetchall()
            except sqlite3.OperationalError:
                rows = []

        if not rows:
            like = f"%{q_raw}%"
            sql_like = (
                "SELECT run_id, kind, key, title, status, contradictions, "
                "substr(body, 1, 220) AS snippet, 0.0 AS score "
                "FROM wiki_fts WHERE (key LIKE ? OR title LIKE ? OR contradictions LIKE ? OR body LIKE ?)"
            )
            params_like: List[Any] = [like, like, like, like]
            if run_id:
                sql_like += " AND run_id = ?"
                params_like.append(run_id)
            sql_like += " LIMIT ?"
            params_like.append(safe_limit)
            rows = con.execute(sql_like, params_like).fetchall()

        return [
            {
                "run_id": r["run_id"],
                "kind": r["kind"],
                "key": r["key"],
                "title": r["title"],
                "status": r["status"],
                "contradictions": r["contradictions"],
                "snippet": r["snippet"],
                "score": round(float(r["score"]), 4) if r["score"] is not None else 0.0,
            }
            for r in rows
        ]
    finally:
        con.close()


class AsyncWikiCompiler:
    """순찰·ROS 콜백을 블로킹하지 않고 백그라운드 스레드 1개로 위키를 비동기 갱신합니다.

    컴파일 도중 새 요청이 들어오면 `_pending` 플래그만 올려 현재 작업 종료 직후 1회만 재컴파일합니다.
    """

    def __init__(
        self,
        *,
        patrol_log_dir: Path | str,
        db_path: Optional[Path | str] = None,
        output_dir: Optional[Path | str] = None,
        use_llm: bool = False,
        run_id: Optional[str] = None,
        archive_fts_db: Optional[Path | str] = None,
        on_done: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_error: Optional[Callable[[Exception], None]] = None,
    ) -> None:
        self.patrol_log_dir = Path(patrol_log_dir)
        self.db_path = Path(db_path) if db_path else None
        self.output_dir = Path(output_dir) if output_dir else (self.patrol_log_dir / "wiki")
        self.use_llm = bool(use_llm)
        self.run_id = run_id
        self.archive_fts_db = Path(archive_fts_db) if archive_fts_db else None
        self._on_done = on_done
        self._on_error = on_error
        self._lock = threading.Lock()
        self._running = False
        self._pending = False
        self._pending_lap: Optional[int] = None
        self._idle = threading.Event()
        self._idle.set()

    def trigger(self, reason: str = "", *, lap: Optional[int] = None) -> bool:
        """비동기 위키 컴파일을 예약합니다. 새 스레드를 시작했으면 True, 병합 예약됐으면 False."""
        with self._lock:
            if self._running:
                self._pending = True
                self._pending_lap = lap
                return False
            self._running = True
            self._pending = False
            self._pending_lap = None
            self._idle.clear()
        thread = threading.Thread(
            target=self._run_loop,
            args=(reason, lap),
            name="patrol-wiki-compiler",
            daemon=True,
        )
        thread.start()
        return True

    def _run_loop(self, initial_reason: str, initial_lap: Optional[int]) -> None:
        reason = initial_reason
        lap = initial_lap
        try:
            while True:
                try:
                    db_arg = self.db_path if (self.db_path and self.db_path.is_file()) else None
                    res = compile_wiki(
                        db_path=db_arg,
                        patrol_log_dir=self.patrol_log_dir,
                        output_dir=self.output_dir,
                        use_llm=self.use_llm,
                        run_id=self.run_id,
                        lap=lap,
                        archive_fts_db=self.archive_fts_db,
                    )
                    res["trigger_reason"] = reason
                    if self._on_done is not None:
                        self._on_done(res)
                except Exception as exc:
                    if self._on_error is not None:
                        self._on_error(exc)

                with self._lock:
                    if self._pending:
                        self._pending = False
                        reason = "coalesced"
                        lap = self._pending_lap
                        self._pending_lap = None
                        continue
                    self._running = False
                    self._idle.set()
                    return
        except BaseException:
            with self._lock:
                self._running = False
                self._idle.set()
            raise

    def wait(self, timeout: Optional[float] = 5.0) -> bool:
        """진행 중인 컴파일이 끝날 때까지 대기합니다."""
        return self._idle.wait(timeout=timeout)
