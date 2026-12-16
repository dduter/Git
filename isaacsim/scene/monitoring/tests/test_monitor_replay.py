"""지난 실행 기록 다시보기 (Isaac Sim 없이 실행)."""
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from monitoring import live_replay  # noqa: E402
from monitoring.drum_board import DrumBoard  # noqa: E402
from monitoring.label_render import LabelRenderer  # noqa: E402

VIEWS = [dict(name="gate_115", camera="gate", upstream=1.15)]
SHOTS = [dict(name="label_060", camera="gate", upstream=0.6), dict(name="label_050", camera="gate", upstream=0.5)]


def _record(live: Path) -> None:
    """반입 라인 + 검사 서버가 남기는 것과 같은 모양의 기록 (드럼 2 개)."""
    rows = [
        dict(drum=1, damaged=True, hits=["gate_115"], score_ratio={"gate_115": {"anomalydino": 1.6}}, missing=[],
             label={"shot": "label_050", "status": "PASS", "kind": "low", "serial": "2026001001", "note": "저준위 확인"},
             truth_damage="dents", truth_label="low", truth_serial="2026001001", route="divert", exit="divert"),
        dict(drum=2, damaged=False, hits=[], score_ratio={"gate_115": {"anomalydino": 0.7}}, missing=[], label=None,
             truth_damage=None, truth_label="intermediate", truth_serial="2026001002", route="straight", exit="straight"),
    ]
    for row in rows:
        folder = live / f"drum_{row['drum']:04d}"
        folder.mkdir(parents=True)
        Image.fromarray(np.full((80, 128, 3), 100, np.uint8)).save(folder / "gate_115.png")
        Image.new("RGB", (60, 40), (200, 0, 0)).save(folder / "gate_115_map.jpg")
        for shot in ("label_060", "label_050"):
            Image.fromarray(np.full((80, 128, 3), 140, np.uint8)).save(folder / f"{shot}.png")
        Image.new("RGB", (128, 80), (0, 200, 0)).save(folder / "label_050_read.jpg")
    (live / "results.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")


def test_replay_into_board(tmp_path):
    live = tmp_path / "live"
    _record(live)
    board = DrumBoard(keep_drums=10, renderer=LabelRenderer((180, 120)), allowed_roots=(tmp_path,))
    count = live_replay.replay(live_replay.BoardSink(board), live, step_sec=0.0, drum_sec=0.0, views=VIEWS, shots=SHOTS)
    assert count == 2
    state = board.state()
    assert state["run"]["source"] == "replay" and [v["name"] for v in state["run"]["views"]] == ["gate_115"]
    one, two = sorted(state["drums"], key=lambda d: d["drum"])
    assert one["lane"] == "low" and one["label"]["status"] == "PASS" and one["label"]["recon"] and one["label"]["read"]
    assert one["label"]["crop"] is None                               # 기록에 라벨 위치가 없어 펴지 못함
    assert one["views"][0]["ratio"] == 1.6 and one["views"][0]["flag"] is True and one["views"][0]["map"]
    assert one["verdict"]["route"] == "divert" and one["state"] == "done" and one["truth"]["damage"] == "dents"
    assert two["lane"] == "unknown" and two["label"]["found"] is False and two["verdict"]["route"] == "straight"
    assert state["summary"]["routes"] == dict(straight=1, decon=0, divert=1)


def test_old_record_after_shot_positions_changed(tmp_path):
    """찍는 위치 설정이 바뀐 뒤(label_125 ...)에도 옛 기록의 샷(label_060, label_050)을 그대로 다시 봅니다."""
    live = tmp_path / "live"
    _record(live)
    board = DrumBoard(keep_drums=10, renderer=LabelRenderer((180, 120)), allowed_roots=(tmp_path,))
    new_shots = [dict(name="label_125", camera="gate", upstream=1.25)]
    live_replay.replay(live_replay.BoardSink(board), live, step_sec=0.0, drum_sec=0.0, views=VIEWS, shots=new_shots)
    state = board.state()
    assert [s["name"] for s in state["run"]["label_shots"]] == ["label_060", "label_050"]
    assert state["run"]["label_shots"][0]["camera"] == "gate"
    one = next(d for d in state["drums"] if d["drum"] == 1)
    assert one["label"]["status"] == "PASS" and one["label"]["recon"]


def test_plan_items_and_guess(tmp_path):
    views, shots = live_replay.load_plan_items()
    assert views and shots and all(v["camera"] in ("cam1", "entrance") for v in views)
    assert views == sorted(views, key=lambda v: -v["upstream"])
    live = tmp_path / "live"
    _record(live)
    views, shots = live_replay._guess_items([f for _, f in live_replay.drum_folders(live)])
    assert [v["name"] for v in views] == ["gate_115"] and [s["name"] for s in shots] == ["label_060", "label_050"]
    assert views[0]["camera"] == "gate" and views[0]["upstream"] == 1.15
