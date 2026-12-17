"""모니터 상태: 이벤트 -> 드럼별 상태, 라벨 종류 레인, 요약, 구독 (Isaac Sim 없이 실행)."""
import io
from pathlib import Path
import queue
import sys

import numpy as np
from PIL import Image
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from monitoring import feed  # noqa: E402
from monitoring.drum_board import DrumBoard  # noqa: E402
from monitoring.label_render import LabelRenderer  # noqa: E402

VIEWS = [dict(name="gate_115", camera="gate", upstream=1.15), dict(name="entrance_090", camera="entrance", upstream=0.9)]
SHOTS = [dict(name="label_060", camera="gate", upstream=0.6), dict(name="label_050", camera="gate", upstream=0.5)]
QUAD = [[500.0, 300.0], [740.0, 320.0], [735.0, 470.0], [498.0, 460.0]]


@pytest.fixture(scope="module")
def renderer():
    return LabelRenderer((360, 240))


@pytest.fixture
def board(tmp_path, renderer):
    return DrumBoard(keep_drums=3, renderer=renderer, allowed_roots=(tmp_path,))


def _jpeg(width=1280, height=800, color=(90, 90, 90)) -> bytes:
    frame = np.zeros((height, width, 3), np.uint8)
    frame[:] = color
    return feed.encode_jpeg(frame)


def _apply(board, event, image=None):
    event, blob = (event, image) if image is None or isinstance(image, bytes) else feed.pack_image(event, image)
    if isinstance(image, bytes):
        event = dict(event, src_w=1280, src_h=800)
    board.apply(event, blob)


def _map_file(tmp_path, name="gate_115_map.jpg") -> Path:
    path = tmp_path / "drum_0001" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(_jpeg(320, 240, (200, 40, 40)))
    return path


def _drum(board, index):
    return next(d for d in board.state()["drums"] if d["drum"] == index)


def test_full_drum_flow(board, tmp_path):
    _apply(board, dict(type="run", run_id="r1", seed=7, views=VIEWS, label_shots=SHOTS))
    _apply(board, dict(type="spawn", drum=1, truth=dict(label="low", serial="2026001001", damage="dents")))
    d = _drum(board, 1)
    assert d["state"] == "on_belt" and d["lane"] == "unknown" and not d["has_data"]
    assert [v["name"] for v in d["views"]] == ["gate_115", "entrance_090"]        # 결과가 오기 전에도 계획 순서대로

    _apply(board, dict(type="capture", drum=1, shot="gate_115", kind="damage", camera="gate"), _jpeg())
    _apply(board, dict(type="damage", drum=1, view="gate_115", ok=True, scores={"anomalydino": 2.4},
                       thresholds={"anomalydino": 2.0}, flags={"anomalydino": True},
                       shape=dict(score=0.5, threshold=1.0, flag=False), ms=80.0, map=str(_map_file(tmp_path))))
    d = _drum(board, 1)
    gate = d["views"][0]
    assert gate["ratio"] == 1.2 and gate["flag"] is True and gate["shape_ratio"] == 0.5 and gate["shape_flag"] is False
    assert gate["capture"].startswith("/img/1/cap_gate_115.jpg?v=") and gate["map"].startswith("/img/1/map_gate_115.jpg?v=")
    assert d["state"] == "inspecting" and d["flagged"] is True and d["max_ratio"] == 1.2
    data, mime = board.image(1, "map_gate_115.jpg")
    assert mime == "image/jpeg" and Image.open(io.BytesIO(data)).size == (320, 240)

    # 라벨: 첫 장은 다시 찍기, 둘째 장은 PASS -> 게이트 판정과 같은 규칙으로 PASS 를 고름
    _apply(board, dict(type="capture", drum=1, shot="label_060", kind="label", camera="gate"), _jpeg())
    _apply(board, dict(type="label", drum=1, shot="label_060", ok=True, found=True, status="RETAKE", kind="low",
                       serial=None, note="번호를 읽지 못함", quad=QUAD))
    assert _drum(board, 1)["label"]["status"] == "RETAKE" and _drum(board, 1)["lane"] == "low"
    assert _drum(board, 1)["label"]["recon"] is None                                # 번호가 없으면 다시 만들 수 없음
    _apply(board, dict(type="capture", drum=1, shot="label_050", kind="label", camera="gate"), _jpeg())
    _apply(board, dict(type="label", drum=1, shot="label_050", ok=True, found=True, status="PASS", kind="low",
                       serial="2026001001", note="저준위 확인", quad=QUAD, label_px=240.0))
    label = _drum(board, 1)["label"]
    assert label["status"] == "PASS" and label["shot"] == "label_050" and label["serial_text"] == "2026-001001"
    assert label["recon"].startswith("/img/1/label_recon.png") and label["crop"].startswith("/img/1/label_crop.jpg")
    assert Image.open(io.BytesIO(board.image(1, "label_recon.png")[0])).size == (360, 240)
    assert Image.open(io.BytesIO(board.image(1, "label_crop.jpg")[0])).size == (360, 240)
    assert [r["status"] for r in _drum(board, 1)["readings"]] == ["RETAKE", "PASS"]

    _apply(board, dict(type="verdict", drum=1, route="divert", reasons=["외형 이상 gate_115"], damaged=True,
                       contaminated=False, dose_measured_msvh=0.3, dose_limit_msvh=2.0))
    assert _drum(board, 1)["state"] == "judged"
    _apply(board, dict(type="exit", drum=1, exit_route="divert", lost=None, ok=True))
    d = _drum(board, 1)
    assert d["state"] == "done" and d["exit"]["route"] == "divert" and d["truth"]["damage"] == "dents"
    s = board.state()["summary"]
    assert s["drums"] == 1 and s["lanes"] == dict(intermediate=0, low=1, unknown=0)
    assert s["routes"]["divert"] == 1 and s["damaged"] == 1 and s["label_pass"] == 1 and s["done"] == 1


def test_label_not_found_stays_in_unknown_lane(board):
    _apply(board, dict(type="label", drum=4, shot="label_060", ok=True, found=False))
    _apply(board, dict(type="label", drum=4, shot="label_050", ok=False, error="서버 오류"))
    d = _drum(board, 4)
    assert d["lane"] == "unknown" and d["label"]["found"] is False and d["label"]["tries"] == 2
    assert board.state()["summary"]["label_other"] == 1


def test_artifacts_outside_allowed_roots_are_not_read(board, tmp_path):
    outside = tmp_path.parent / f"{tmp_path.name}_outside.jpg"
    outside.write_bytes(_jpeg(64, 64))
    try:
        _apply(board, dict(type="damage", drum=2, view="gate_115", ok=True, scores={"m": 1.0}, thresholds={"m": 2.0},
                           flags={"m": False}, map=str(outside)))
        _apply(board, dict(type="damage", drum=2, view="entrance_090", ok=True, scores={"m": 1.0}, thresholds={"m": 2.0},
                           flags={"m": False}, map=str(tmp_path / ".." / outside.name)))       # .. 로 돌아 나가는 경로
        assert all(v["map"] is None for v in _drum(board, 2)["views"])
    finally:
        outside.unlink()


def test_run_change_resets_and_same_run_does_not(board):
    _apply(board, dict(type="run", run_id="a", views=VIEWS))
    _apply(board, dict(type="spawn", drum=1, truth={}))
    _apply(board, dict(type="run", run_id="a", views=VIEWS))                         # 다시 연결해서 같은 실행 정보
    assert len(board.state()["drums"]) == 1
    _apply(board, dict(type="run", run_id="b", views=VIEWS))
    state = board.state()
    assert state["drums"] == [] and state["summary"]["drums"] == 0 and state["run"]["run_id"] == "b"


def test_keep_limit_and_late_events(board):
    for i in range(1, 5):
        _apply(board, dict(type="capture", drum=i, shot="gate_115", kind="damage", camera="gate"), _jpeg(64, 40))
    assert [d["drum"] for d in board.state()["drums"]] == [4, 3, 2]                  # keep_drums=3
    assert board.image(1, "cap_gate_115.jpg") is None
    _apply(board, dict(type="verdict", drum=1, route="straight", damaged=False))     # 화면에서 내린 드럼의 늦은 판정
    state = board.state()
    assert [d["drum"] for d in state["drums"]] == [4, 3, 2]
    assert state["summary"]["drums"] == 4 and state["summary"]["routes"]["straight"] == 1


def test_stage_steps_photos_and_yard(board):
    q, _ = board.subscribe()
    _apply(board, dict(type="verdict", drum=5, route="straight", damaged=False))
    _apply(board, dict(type="step", drum=5, stage="pallet", step="grade", ok=True, title="Load A 자리 2 로 정함", t=12.0,
                       checks=[dict(name="라벨 판독 종류", value="중준위", limit="중준위 -> B", ok=True)], stage_status="picking",
                       data=dict(grade="A", slot=2)))
    _apply(board, dict(type="step", drum=5, stage="pallet", step="palletize", ok=True, stage_status="placed",
                       data=dict(grade="A", slot=2), yard=dict(occupancy={"A": {"2": 5}, "B": {}}, exchanges={"A": 0}, slots=4)))
    _apply(board, dict(type="photo", drum=5, stage="pallet", name="pallet_after", step="palletize", caption="Load A 위"),
           _jpeg(64, 48))
    _apply(board, dict(type="step", drum=5, stage="nowhere", step="x"))                # 모르는 공정은 버림
    d = _drum(board, 5)
    st = d["stages"]["pallet"]
    assert set(d["stages"]) == {"pallet"} and st["status"] == "placed" and st["grade"] == "A"
    assert [s["name"] for s in st["steps"]] == ["grade", "palletize"] and st["steps"][0]["checks"][0]["ok"] is True
    assert st["steps"][1]["photos"][0]["url"].startswith("/img/5/pallet_pallet_after.jpg?v=")
    assert board.image(5, "pallet_pallet_after.jpg") is not None
    state = board.state()
    assert state["yard"]["occupancy"]["A"] == {"2": 5}
    assert state["summary"]["pallet"]["on"] == 1 and state["summary"]["pallet"]["grades"]["A"] == 1
    names = [q.get_nowait()[0] for _ in range(q.qsize())]
    assert "yard" in names
    board.unsubscribe(q)


def test_drums_still_in_a_stage_stay_on_screen(board):                                 # keep_drums=3
    for i in range(1, 4):
        _apply(board, dict(type="spawn", drum=i, truth={}))
    _apply(board, dict(type="step", drum=1, stage="repack", step="stand", ok=True, stage_status="measuring"))
    _apply(board, dict(type="spawn", drum=4, truth={}))
    assert sorted(d["drum"] for d in board.state()["drums"]) == [1, 3, 4]              # 소식이 가장 오래된 2 를 내림
    _apply(board, dict(type="step", drum=2, stage="repack", step="bolts", ok=True, stage_status="sealed"))   # 내린 드럼: 요약만
    state = board.state()
    assert sorted(d["drum"] for d in state["drums"]) == [1, 3, 4] and state["summary"]["repack"]["sealed"] == 1


def test_image_urls_change_between_versions(board):
    _apply(board, dict(type="capture", drum=1, shot="gate_115", kind="damage", camera="gate"), _jpeg(64, 40))
    first = _drum(board, 1)["views"][0]["capture"]
    _apply(board, dict(type="run", run_id="new"))
    _apply(board, dict(type="capture", drum=1, shot="gate_115", kind="damage", camera="gate"), _jpeg(64, 40))
    assert _drum(board, 1)["views"][0]["capture"] != first                            # 브라우저가 옛 그림을 쓰지 않게


def test_subscribe_and_slow_subscriber(board):
    q, state = board.subscribe()
    assert state["drums"] == []
    _apply(board, dict(type="spawn", drum=9, truth={}))
    names = [q.get_nowait()[0] for _ in range(q.qsize())]
    assert names == ["drum", "summary"]
    _apply(board, dict(type="live", camera="gate", sim_time=1.0), _jpeg(64, 40))
    name, payload = q.get_nowait()
    assert name == "live" and payload["url"].startswith("/live/gate.jpg?v=") and board.live_frame("gate")
    for i in range(400):                                                              # 따라오지 못하는 구독자는 끊김
        _apply(board, dict(type="spawn", drum=100 + i, truth={}))
    items = []
    while True:
        try:
            items.append(q.get_nowait())
        except queue.Empty:
            break
    assert items[-1] == (None, None)
    board.unsubscribe(q)


def test_live_frame_falls_back_to_view_map_in_docker_mode(board):
    _apply(board, dict(type="spawn", drum=1, truth={}))
    raw = _jpeg(64, 40)
    _apply(board, dict(type="damage", drum=1, view="cam1_075", ok=True, scores={"a": 0.1}, thresholds={"a": 0.5}, flags={"a": False}), raw)
    assert board.live_frame("cam1") == raw
    assert board.live_frame("entrance") is None
