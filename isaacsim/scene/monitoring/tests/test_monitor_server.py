"""시뮬레이터 쪽 송신(sim_publisher) -> 모니터 서버(TCP feed) -> 브라우저(HTTP, SSE) 를 한 번에 (Isaac Sim 없이 실행)."""
import http.client
import io
import json
from pathlib import Path
import socket
import sys
import time

import numpy as np
from PIL import Image
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from monitoring.drum_board import DrumBoard  # noqa: E402
from monitoring.label_render import LabelRenderer  # noqa: E402
from monitoring.monitor_server import MonitorServer  # noqa: E402
from monitoring.sim_publisher import MonitorPublisher, TopicPublisher  # noqa: E402


def _wait(check, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = check()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("시간 안에 조건이 맞지 않았습니다")


def _get(port, path):
    conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    conn.request("GET", path)
    response = conn.getresponse()
    body = response.read()
    conn.close()
    return response.status, response.getheader("Content-Type"), body


@pytest.fixture
def server(tmp_path):
    board = DrumBoard(keep_drums=10, renderer=LabelRenderer((360, 240)), allowed_roots=(tmp_path,))
    srv = MonitorServer(board, http_host="127.0.0.1", http_port=0, feed_host="127.0.0.1", feed_port=0,
                        log=lambda text: None).start()
    yield srv
    srv.stop()


def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_publisher_to_browser(server, tmp_path):
    http_port = server.http_address[1]
    status, ctype, body = _get(http_port, "/")
    assert status == 200 and "text/html" in ctype and "반입 라인 모니터".encode() in body
    assert _get(http_port, "/app.js")[0] == 200 and _get(http_port, "/style.css")[0] == 200
    assert _get(http_port, "/../feed.py")[0] == 404

    # 브라우저처럼 SSE 를 먼저 열어 둡니다
    sse = http.client.HTTPConnection("127.0.0.1", http_port, timeout=5)
    sse.request("GET", "/events")
    stream = sse.getresponse()
    assert stream.status == 200 and "text/event-stream" in stream.getheader("Content-Type")
    assert stream.readline().strip() == b"event: state"
    assert json.loads(stream.readline().decode()[len("data: "):])["drums"] == []

    map_path = tmp_path / "gate_115_map.jpg"
    Image.new("RGB", (200, 150), (220, 30, 30)).save(map_path)
    pub = MonitorPublisher(*server.feed_address, reconnect_sec=0.05, live_hz=100.0, live_width=320, notify=lambda t: None)
    try:
        _wait(lambda: pub.connected)
        frame = np.full((800, 1280, 3), 120, np.uint8)
        pub.run_started(run_id="test", seed=1, views=[dict(name="gate_115", camera="gate", upstream=1.15)])
        pub.spawn(5, label="intermediate", serial="2026000005")
        pub.capture(5, "gate_115", frame, kind="damage", camera="gate")
        pub.damage(5, "gate_115", dict(ok=True, scores={"anomalydino": 1.0}, thresholds={"anomalydino": 2.0},
                                       flags={"anomalydino": False}, ms=50.0), map_path=map_path)
        pub.capture(5, "label_050", frame, kind="label", camera="gate")
        pub.label(5, "label_050", dict(ok=True, found=True, status="PASS", kind="intermediate", serial="2026000005",
                                       note="중준위 확인", quad=[[500, 300], [740, 320], [735, 470], [498, 460]]))
        pub.verdict(5, route="straight", reasons=[], damaged=False, contaminated=False)
        assert pub.want_live("gate", 0.0)
        pub.live("gate", frame, 0.0)
        assert not pub.want_live("gate", 0.001)                       # 100 Hz: 0.01 초 뒤에 다음 프레임
        assert pub.want_live("gate", 0.02)

        def drum():
            state = json.loads(_get(http_port, "/api/state")[2])
            drums = [d for d in state["drums"] if d["drum"] == 5]
            return drums[0] if drums and drums[0]["verdict"] and state["live"] else None

        d = _wait(drum)
        assert d["lane"] == "intermediate" and d["label"]["serial_text"] == "2026-000005"
        assert d["views"][0]["ratio"] == 0.5 and d["views"][0]["map"] and d["views"][0]["capture"]
        status, ctype, body = _get(http_port, d["label"]["recon"])
        assert status == 200 and ctype == "image/png" and Image.open(io.BytesIO(body)).size == (360, 240)
        status, ctype, body = _get(http_port, d["label"]["crop"])
        assert status == 200 and ctype == "image/jpeg"
        status, ctype, body = _get(http_port, "/live/gate.jpg")
        assert status == 200 and Image.open(io.BytesIO(body)).size == (320, 200)    # live.width 로 줄여서 보냄
        assert _get(http_port, "/img/5/nothing.jpg")[0] == 404

        names = []                                                    # SSE 로도 같은 변화가 옵니다
        while "live" not in names or "drum" not in names:
            line = stream.readline().strip()
            if line.startswith(b"event: "):
                names.append(line[len("event: "):].decode())
        assert {"feed", "state", "drum", "summary", "live"} <= set(names)
    finally:
        pub.close()
        sse.close()
    assert pub.dropped == 0 and pub.sent >= 8 and not pub.errors


def test_publisher_without_monitor_never_blocks():
    pub = MonitorPublisher("127.0.0.1", _free_port(), reconnect_sec=0.05, queue_size=4, notify=lambda t: None)
    try:
        start = time.monotonic()
        for i in range(20):
            pub.spawn(i, label="low")
            pub.capture(i, "gate_115", np.zeros((8, 8, 3), np.uint8), kind="damage", camera="gate")
        assert time.monotonic() - start < 0.5                         # 넣기만 하고 바로 돌아옴
        assert not pub.connected and not pub.want_live("gate", 0.0)    # 모니터가 없으면 실시간 영상도 찍지 않음
        _wait(lambda: pub.dropped >= 36)                              # 연결이 없으니 버림 (큐가 넘친 것 포함)
    finally:
        pub.close()


def test_topic_publisher_sends_json_lines_with_base64_image():
    """ROS 2 제어: 모니터에 붙지 않고 JSON 한 줄씩 (영상은 "jpeg" 칸의 base64) 냄. 받는 쪽이 생기면 run 을 다시 냄."""
    import base64

    sent, listeners = [], [0]
    pub = TopicPublisher(sent.append, lambda: listeners[0], topic="/intake/sim/monitor", notify=lambda t: None)
    try:
        pub.run_started(run_id="run-ros", seed=1)
        pub.spawn(1, label="low")
        pub.capture(1, "gate_115", np.zeros((8, 8, 3), np.uint8), kind="damage", camera="gate")
        _wait(lambda: len(sent) >= 3)
        assert not pub.connected and not pub.want_live("gate", 0.0)    # 받는 쪽이 없으면 실시간 영상은 찍지 않음
        listeners[0] = 1
        _wait(lambda: pub.connected and len(sent) >= 4)                # 받는 쪽이 생기면 run 을 다시 냄
        assert pub.want_live("gate", 0.0)
    finally:
        pub.close()
    events = [json.loads(text) for text in sent]
    assert [e["type"] for e in events[:4]] == ["run", "spawn", "capture", "run"]
    capture = events[2]
    assert capture["src_w"] == 8 and base64.b64decode(capture["jpeg"])[:2] == b"\xff\xd8"
    assert pub.dropped == 0 and not pub.errors
