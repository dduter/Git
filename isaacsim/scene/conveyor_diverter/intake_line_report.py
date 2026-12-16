#!/usr/bin/env python3
"""intake_line.sh --drums N 이 남긴 결과(intake_line_run.json)를 요약해 보여 줍니다. 표준 라이브러리만 씁니다.

    python3 isaacsim/scene/conveyor_diverter/intake_line_report.py [결과 json]

끝날 때의 값: 0 = 모든 드럼이 판정한 쪽으로 나감, 2 = 그렇지 않음 (또는 결과 파일이 없음)
"""
import json
from pathlib import Path
import sys

DEFAULT = Path(__file__).resolve().parents[1] / "artifacts" / "conveyor_diverter" / "intake_line_run.json"
KO = {"intermediate": "중준위", "low": "저준위"}
ROUTE = {"straight": "직진", "divert": "우회 분기", "decon": "제염 분기"}
SEEN = {True: "있음", False: "없음", None: "판정 없음"}


def main() -> int:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT
    if not path.is_file():
        print(f"결과 파일이 없습니다: {path}")
        return 2
    result = json.loads(path.read_text(encoding="utf-8"))
    if "summary" not in result:
        print("반입 라인이 끝까지 돌지 못했습니다:\n" + str(result.get("exception", "")))
        return 2
    s = result["summary"]
    ins = s.get("inspection", {})
    print(f"\n== 반입 라인 결과: 드럼 {s['finished']} 개 통과 (우회 분기 {s['diverted']}, 제염 분기 {s.get('decon', 0)}, 직진 {s['straight']}), "
          f"시뮬레이션 {s['sim_time_s']:.0f} 초 / 실제 {result.get('wall_s', 0):.0f} 초, 검사 연동 {ins.get('mode', 'off')}")
    live = ins.get("mode") == "live"
    for d in s["drums"]:
        truth = (d["damage"] or "정상") + (" + 오염" if d.get("contaminated") else "")
        line = f"  #{d['index']:<3} {KO.get(d['label'], d['label'])} 실제 외형 {truth:<17} 선량 {d['dose_measured_msvh']:.2f}"
        if live and "model_damaged" in d:
            shape = {True: "이상", False: "정상", None: "판정 없음"}[d["model_damaged"]]
            worst = max((max(v.values()) for v in d["model_score_ratio"].values()), default=0.0)
            read = f"{KO.get(d['label_kind'], d['label_kind'])} {d['label_serial']} {d['label_status']}" if d["label_status"] else "못 읽음"
            line += f" | 모델 외형 {shape} (임계값의 {worst:.2f} 배) 오염 {SEEN[d.get('model_contaminated')]} 라벨 {read}"
        line += f" -> {ROUTE.get(d['route'], d['route'])}" + ("" if d["ok"] else "  [이상: 판정과 다른 쪽으로 나감]")
        print(line)
    ok = not s["wrong"] and not s["lost"] and not s["errors"]
    if live and ins.get("judged"):
        damaged = ins["damaged_caught"] + len(ins["damaged_missed"])
        normal = ins["normal_passed"] + len(ins["normal_flagged"])
        print(f"  외형 모델: 파손 드럼 {ins['damaged_caught']}/{damaged} 검출 (놓침 {ins['damaged_missed'] or '없음'}), "
              f"정상 드럼 {ins['normal_passed']}/{normal} 통과 (잘못 걸림 {ins['normal_flagged'] or '없음'}), "
              f"판정 없음 {ins['no_result'] or '없음'}")
        if "contaminated_caught" in ins:
            stained = ins["contaminated_caught"] + len(ins["contaminated_missed"])
            print(f"  오염 판정: 파손 없는 오염 드럼 {ins['contaminated_caught']}/{stained} 검출 (놓침 {ins['contaminated_missed'] or '없음'}), "
                  f"오염 없는 드럼을 오염으로 본 것 {ins['clean_flagged_contaminated'] or '없음'}")
        print(f"  라벨 판독: {ins['label_ok']}/{ins['judged']} 맞음 (못 읽거나 틀림 {ins['label_not_ok'] or '없음'}), "
              f"게이트에서 기다린 최대 시간 {ins['max_wait_ms']:.0f} ms")
    arm = s.get("palletizer") or {}
    if arm.get("enabled"):                                  # 본선 끝 팔레타이저 (ARM #1)
        ok = ok and not arm["failed"] and arm["grasp_failures"] == 0 and arm["dropped"] == 0
        on = ", ".join(f"Load {g} {len(v)}/4" for g, v in sorted(arm["on_pallet"].items()))
        print(f"  팔레타이저: 집기 {arm['picked']} 번 (못 잡음 {arm['grasp_failures']}), 제자리에 놓음 {arm['placed']} "
              f"(놓친 것 {arm['dropped']}), 자리 오차 최대 {arm['max_place_error_m'] * 1000.0:.0f} mm, "
              f"운반 중 기울기 최대 {arm['max_carry_tilt_deg']:.1f} 도, 팔레트 교체 {sum(arm['exchanges'].values())} 번, 지금 {on}")
        for error in ([arm["failed"]] if arm["failed"] else []) + list(arm["errors"]):
            print(f"  팔레타이저 오류: {error}")
    for error in list(s["errors"]) + list(ins.get("errors", [])):
        print(f"  오류: {error}")
    print(f"  경로: 판정과 다르게 나간 드럼 {s['wrong'] or '없음'}, 벨트에서 벗어난 드럼 {s['lost'] or '없음'}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
