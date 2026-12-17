import json

from nuclear_patrol_kg.ask import citations, load_evidence, main


def write(tmp_path):
    events = [
        {"viewpoint": "A2_FRONT", "status": "ALARM", "confirmed": 1, "expected": 2,
         "missing": ["001"], "problems": [], "photos": ["a.png"]},
        {"viewpoint": "B1_FRONT", "status": "ALARM", "confirmed": 4, "expected": 4,
         "problems": ["GRADE_MISMATCH"], "photos": ["b.png"]},
        {"viewpoint": "A2_FRONT", "status": "OK", "confirmed": 2, "expected": 2, "photos": ["c.png"]},
    ]
    path = tmp_path / "snapshots" / "pallet_inspection" / "inspections.jsonl"
    path.parent.mkdir(parents=True)
    path.write_text("".join(json.dumps(e) + "\n" for e in events))
    return path


def test_alarm_state_is_computed_not_left_to_the_model(tmp_path):
    evidence, alarms = load_evidence(write(tmp_path))
    assert [e["id"] for e in evidence] == ["E1", "E2", "E3"]
    assert alarms == ["A2_FRONT: 해제됨 (E1 에서 못 읽음 → E3 재점검 정상)",
                      "B1_FRONT: 열림 (E2, GRADE_MISMATCH)"]


def test_citations_separate_real_and_invented_ids(tmp_path):
    evidence, _ = load_evidence(write(tmp_path))
    cited, unknown = citations("못 읽음 [E1], 이후 정상 [E3, E99]", evidence)
    assert [e["id"] for e in cited] == ["E1", "E3"] and unknown == ["E99"]


def test_cli_flags_an_invented_citation(tmp_path, capsys):
    write(tmp_path)
    main([str(tmp_path), "질문"], generate=lambda *a: "괜찮습니다 [E42]")
    assert "기록에 없는 근거를 인용했습니다: E42" in capsys.readouterr().out
