"""반입 라인에 붙인 송신 지점: LiveInspection 의 촬영 영상 + 검사 서버의 답 -> 모니터 화면 (Isaac Sim 없이 실행).

검사 서버는 가짜(TCP, 이상 맵 · 판독 표시 그림을 영상 옆에 저장하고 답함), D455 는 가짜 영상입니다.
LiveInspection · InspectionClient · MonitorPublisher · MonitorServer · DrumBoard 는 실제 코드를 씁니다.
"""
import json
from pathlib import Path
import socketserver
import sys
import threading
import time

import numpy as np
from PIL import Image
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import drum_mix  # noqa: E402
from intake_inspection import live_inspection as li  # noqa: E402
from intake_inspection.inspection_client import InspectionClient  # noqa: E402
from monitoring.drum_board import DrumBoard  # noqa: E402
from monitoring.label_render import LabelRenderer  # noqa: E402
from monitoring.monitor_server import MonitorServer  # noqa: E402
from monitoring.sim_publisher import MonitorPublisher  # noqa: E402

QUAD = [[300.0, 200.0], [660.0, 200.0], [660.0, 440.0], [300.0, 440.0]]


def _wait(check, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = check()
        if value:
            return value
        time.sleep(0.02)
    raise AssertionError("시간 안에 조건이 맞지 않았습니다")


class FakeInspectionServer:
    """inspection_server.py 처럼 답하고, 판정한 영상 옆에 <장면>_map.jpg · <샷>_read.jpg 를 저장합니다."""

    def __init__(self, truth):
        outer = self
        self.truth = truth                                   # 드럼 번호 -> (라벨 종류, 일련번호)
        self.requests = []

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                for raw in self.rfile:
                    request = json.loads(raw)
                    outer.requests.append(request)
                    reply = outer.answer(request)
                    reply["id"] = request.get("id")
                    self.wfile.write((json.dumps(reply) + "\n").encode())
                    self.wfile.flush()

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True

        self.server = Server(("127.0.0.1", 0), Handler)
        self.port = self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def answer(self, request):
        op = request.get("op")
        if op == "hello":
            return dict(ok=True, models=["fake"], views=[], label_reader=True, shape_channel=False)
        rgb = Path(request["rgb"])
        if op == "damage":
            score = 2.0 if request["drum"] == 1 else 0.5
            Image.new("RGB", (160, 120), (200, 40, 40)).save(rgb.with_name(f"{request['view']}_map.jpg"))
            return dict(ok=True, view=request["view"], scores={"fake": score}, thresholds={"fake": 1.0},
                        flags={"fake": score > 1.0}, shape=None, ms=1.0)
        if op == "label":
            kind, serial = self.truth[request["drum"]]
            Image.new("RGB", (160, 120), (40, 200, 40)).save(rgb.with_name(f"{request['shot']}_read.jpg"))
            return dict(ok=True, shot=request["shot"], found=True, status="PASS", kind=kind, serial=serial,
                        label_px=360.0, note="", quad=QUAD, box=[300, 200, 360, 240], ms=1.0)
        return dict(ok=False, error=f"모르는 요청 {op}")

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class FakeCameras:
    """LiveCameras 대신: 카메라 해상도의 회색 영상 (가운데에 흰 사각형)."""

    def __init__(self, specs, names):
        self.names = tuple(names)
        self.size = {name: specs[name].resolution for name in names}
        self.grabs = 0

    def grab(self, name):
        w, h = self.size[name]
        rgb = np.full((h, w, 3), 90, np.uint8)
        rgb[200:440, 300:660] = 245
        self.grabs += 1
        return {"rgb": rgb, "depth": np.full((h, w), 1.5, np.float32)}

    def grab_rgb(self, name):
        return self.grab(name)["rgb"]

    def close(self):
        pass


@pytest.fixture
def monitor(tmp_path):
    board = DrumBoard(keep_drums=10, renderer=LabelRenderer((360, 240)), allowed_roots=(tmp_path,))
    srv = MonitorServer(board, http_host="127.0.0.1", http_port=0, feed_host="127.0.0.1", feed_port=0,
                        log=lambda text: None).start()
    pub = MonitorPublisher(*srv.feed_address, reconnect_sec=0.05, notify=lambda text: None)
    _wait(lambda: pub.connected)
    yield board, pub
    pub.close()
    srv.stop()


def test_live_inspection_reaches_monitor(monitor, tmp_path, monkeypatch):
    board, pub = monitor
    mix = drum_mix.load_mix(seed=7, count=2)
    drums = [mix.drum(1), mix.drum(2)]
    fake = FakeInspectionServer({d.index: (d.label, d.serial) for d in drums})
    monkeypatch.setattr(li, "LiveCameras", FakeCameras)
    client = InspectionClient("127.0.0.1", fake.port)
    inspection = li.LiveInspection(mix, mode="live", out_dir=tmp_path / "live", client=client, notify=lambda t: None)
    try:
        plan = inspection.plan
        items = lambda seq: [dict(name=i.name, camera=i.camera, upstream=round(float(i.upstream), 3)) for i in seq]  # noqa: E731
        pub.run_started(run_id="hooks", source="isaac_sim", views=items(plan.views), label_shots=items(plan.label_shots))
        inspection.attach_monitor(pub)
        assert client.on_reply == pub.inspection_reply

        for info in drums:
            inspection.track(info)
            pub.spawn(info.index, label=info.label, serial=info.serial, damage=info.damage)
            inspection.observe(info.index, -10.0, (0.0, 0.0), 1.0)       # 모든 촬영 위치를 지남
        verdicts = [inspection.verdict(info.index) for info in drums]
        assert verdicts[0]["damaged"] is True and verdicts[1]["damaged"] is False
        assert all(v["label"]["status"] == "PASS" for v in verdicts)  # 원래 판정 흐름은 그대로

        def ready():
            state = {d["drum"]: d for d in board.state()["drums"]}
            if len(state) < 2:
                return None
            done = all(v["map"] and v["capture"] for d in state.values() for v in d["views"])
            labelled = all(d["label"] and d["label"]["crop"] and d["label"]["recon"] for d in state.values())
            return state if done and labelled else None

        state = _wait(ready)
        for info in drums:
            d = state[info.index]
            assert {v["name"] for v in d["views"]} == {v.name for v in plan.views}
            assert d["label"]["kind"] == info.label and d["label"]["serial"] == info.serial
            assert d["lane"] == info.label
        assert state[1]["flagged"] is True and state[2]["flagged"] is False
        # 모든 촬영(외형 장면 + 라벨 샷)이 모니터에 갔고, 요청마다 답이 한 번씩 모니터로 갔습니다
        assert pub.dropped == 0
        assert len(client._sent) == 0
        # 라벨을 정면으로 편 그림: 가짜 영상의 흰 사각형 -> 거의 흰 그림
        crop = board.image(1, "label_crop.jpg")
        assert crop is not None
        from io import BytesIO
        assert np.asarray(Image.open(BytesIO(crop[0])).convert("L")).mean() > 200
    finally:
        inspection.close()
        fake.close()


def test_client_reply_callback_is_safe(tmp_path):
    fake = FakeInspectionServer({1: ("low", "2026000001")})
    client = InspectionClient("127.0.0.1", fake.port)
    try:
        # on_reply 가 없으면 요청을 따로 적어 두지 않습니다
        assert client.call({"op": "hello"})["ok"] and client._sent == {}

        seen = []

        def boom(request, reply):
            seen.append((request["op"], reply["ok"]))
            raise RuntimeError("알리는 쪽 오류")

        client.on_reply = boom
        rgb = tmp_path / "label_090.png"
        Image.new("RGB", (8, 8)).save(rgb)
        first = client.call({"op": "label", "drum": 1, "shot": "label_090", "rgb": str(rgb)})
        assert first["found"] and seen == [("label", True)]
        assert "알리는 쪽 오류" in client.reply_error
        # 콜백이 오류를 내도 답 받기는 계속됩니다
        assert client.call({"op": "hello"})["ok"] and len(seen) == 2
        # 답이 오지 않은 요청은 forget 으로 지워집니다
        client._sent[999] = {"op": "damage"}
        client.forget([999])
        assert 999 not in client._sent
    finally:
        client.close()
        fake.close()


def test_inspection_reply_paths(tmp_path):
    events = []
    pub = MonitorPublisher("127.0.0.1", 1, notify=lambda text: None)
    pub.send = lambda event, image=None: events.append(event)
    try:
        rgb = tmp_path / "drum_0003" / "gate_115.png"
        pub.inspection_reply(dict(op="damage", drum=3, view="gate_115", rgb=str(rgb)),
                             dict(ok=True, scores={"m": 1.0}, thresholds={"m": 2.0}, flags={"m": False}))
        pub.inspection_reply(dict(op="label", drum=3, shot="label_090", rgb=str(rgb.with_name("label_090.png"))),
                             dict(ok=True, found=True, status="PASS", kind="low", serial="2026000003", quad=QUAD))
        pub.inspection_reply(dict(op="hello"), dict(ok=True))                    # 드럼 요청이 아니면 보내지 않음
        assert [e["type"] for e in events] == ["damage", "label"]
        assert events[0]["map"] == str(rgb.with_name("gate_115_map.jpg"))
        assert events[1]["read"] == str(rgb.with_name("label_090_read.jpg")) and events[1]["quad"] == QUAD
    finally:
        pub.close(timeout=0.5)
