"""순찰 점검 기록을 근거로 답하는 관제 Q&A (로컬 Ollama, 읽기 전용).

점검 기록을 E1, E2 … 근거로 만들어 LLM 에 주고, 답변이 인용한 근거 번호를 검사해 사진 경로와 함께 출력합니다.
경보 상태(열림 · 해제)는 LLM 이 추론하지 않고 `live.LiveJudge` 와 같은 규칙으로 계산해 넘깁니다.
로봇에 명령을 보내지 않습니다. Isaac Sim 과 동시에 실행하지 않습니다.
"""
import argparse
import json
from pathlib import Path
import re
import sys
import urllib.request

from .engine import connect
from .history import latest
from .live import LiveJudge

SYSTEM = """너는 방사성 폐기물 저장 시설 순찰로봇의 관제 도우미다. 아래 점검 기록만 근거로 한국어로 답한다.
- 3~6문장으로 짧게. 사실마다 근거 번호를 [E3] 형식으로 붙인다.
- 기록에 없는 내용은 추측하지 말고 "기록에 없습니다"라고 답한다.
- 경보가 열려 있는지 해제됐는지는 '현재 경보 상태'를 그대로 따른다."""


def load_evidence(path):
    """(근거 목록, 현재 경보 상태 문장 목록)"""
    events = [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines() if line.strip()]
    judge = LiveJudge(path, connect(":memory:"), "ask")
    evidence = []
    for number, event in enumerate(events, 1):
        judge.mission = f"E{number}"
        judge._track_alarm(event)
        parts = [f"{event['viewpoint']} 점검", f"결과 {event.get('status')}",
                 f"드럼 {event.get('confirmed', '?')}/{event.get('expected', '?')}개 확인",
                 f"사진 {len(event.get('photos') or [])}장"]
        if event.get("missing"):
            parts.append("못 읽은 드럼 " + ", ".join(event["missing"]))
        if event.get("problems"):
            parts.append("문제 " + "; ".join(event["problems"]))
        dose = event.get("dose") or {}
        if dose.get("summary"):
            parts.append(dose["summary"])
        photos = event.get("photos") or []
        evidence.append({"id": f"E{number}", "text": " | ".join(parts), "photo": photos[-1] if photos else ""})
    alarms = []
    for view, alarm in judge.alarms.items():
        if alarm["state"] == "RESOLVED":
            alarms.append(f"{view}: 해제됨 ({alarm['opened_by']} 에서 못 읽음 → {alarm['resolved_by']} 재점검 정상)")
        else:
            why = "; ".join(alarm["problems"]) or "못 읽은 드럼 " + ", ".join(alarm["missing"])
            alarms.append(f"{view}: 열림 ({alarm['opened_by']}, {why})")
    return evidence, alarms


def build_prompt(question, evidence, alarms, history=None):
    lines = ["[점검 기록 — 번호가 클수록 나중]"] + [f"{e['id']}: {e['text']}" for e in evidence]
    lines += ["", "[현재 경보 상태]"] + (alarms or ["경보 없음"])
    if history is not None:
        lines += ["", "[지난 순찰 대비 변화]"] + (history or ["변화 없음"])
    lines += ["", "[질문]", question]
    return "\n".join(lines)


def citations(answer, evidence):
    """(실재하는 인용 근거, 기록에 없는 인용 번호)"""
    known = {e["id"]: e for e in evidence}
    cited = dict.fromkeys("E" + n for n in re.findall(r"\bE(\d+)\b", answer))
    return [known[i] for i in cited if i in known], [i for i in cited if i not in known]


def ollama(prompt, model, url, timeout=180):
    body = json.dumps({"model": model, "stream": False, "think": False, "keep_alive": "1m",
                       "options": {"temperature": 0, "num_ctx": 8192},
                       "messages": [{"role": "system", "content": SYSTEM},
                                    {"role": "user", "content": prompt}]}).encode()
    request = urllib.request.Request(url.rstrip("/") + "/api/chat", body, {"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return json.load(response)["message"]["content"].strip()


def main(argv=None, generate=ollama):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("log_dir", type=Path, help="순찰 log_dir (snapshots/pallet_inspection/inspections.jsonl 을 읽음)")
    parser.add_argument("question")
    parser.add_argument("--model", default="qwen3.5:9b")
    parser.add_argument("--url", default="http://127.0.0.1:11434")
    args = parser.parse_args(argv)
    path = args.log_dir / "snapshots" / "pallet_inspection" / "inspections.jsonl"
    if not path.is_file():
        parser.exit(2, f"점검 기록이 없습니다: {path}\n")
    evidence, alarms = load_evidence(path)
    try:
        answer = generate(build_prompt(args.question, evidence, alarms, latest(args.log_dir / "patrol_kg_decisions.jsonl")), args.model, args.url)
    except OSError as exc:
        parser.exit(3, f"LLM 에 연결할 수 없습니다 ({exc}). `ollama serve` 가 떠 있는지 확인하세요.\n")
    print(answer)
    cited, unknown = citations(answer, evidence)
    if cited:
        print("\n근거")
        for e in cited:
            print(f"  {e['id']}  {e['text']}" + (f"\n      사진: {e['photo']}" if e["photo"] else ""))
    if unknown:
        print(f"\n[주의] 기록에 없는 근거를 인용했습니다: {', '.join(unknown)} — 이 답변은 믿지 마세요.")
    elif not cited:
        print("\n[주의] 답변에 근거 번호가 없습니다. 기록을 직접 확인하세요.")


if __name__ == "__main__":
    sys.exit(main())
