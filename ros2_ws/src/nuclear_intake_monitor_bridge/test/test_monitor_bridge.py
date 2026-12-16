"""검사 모니터 브리지 (rclpy 없이): 토픽 값 -> 모니터 이벤트, 모니터 feed 형식, 보내는 스레드 (큐 · 다시 연결 · 막히지 않음)."""
from io import BytesIO
from pathlib import Path
import json
import socket
import sys
import threading
import time

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_intake_monitor_bridge.logic import events, wire  # noqa: E402
from nuclear_intake_monitor_bridge.logic.sender import FeedSender  # noqa: E402

DRUM_DIR = "/repo/isaacsim/scene/artifacts/intake_inspection/live/drum_0012"


def _damage_record(**over):
    reply = dict(ok=True, view="gate_115", scores=dict(anomalydino=0.42), thresholds=dict(anomalydino=0.30),
                 flags=dict(anomalydino=True), shape=dict(score=0.8, threshold=1.0, flag=False), ms=41.5, id=7)
    record = dict(session=2, camera="cam1", drum=12, kind="damage", shot="gate_115", rgb=f"{DRUM_DIR}/gate_115.png",
                  depth=f"{DRUM_DIR}/gate_115_depth.npy", db=None, map=f"{DRUM_DIR}/gate_115_map.jpg", read=None, reply=reply)
    record.update(over)
    return record


def _label_record(**over):
    reply = dict(ok=True, shot="label_050", found=True, status="PASS", kind="low", serial="2026001012", barcode="2026001012",
                 digits="2026001012", label_px=5400, note="", quad=[[1, 2], [3, 2], [3, 4], [1, 4]], box=[1, 2, 2, 2], ms=80.0)
    record = dict(session=2, camera="cam1", drum=12, kind="label", shot="label_050", rgb=f"{DRUM_DIR}/label_050.png",
                  depth=None, db="manifest.csv", map=None, read=f"{DRUM_DIR}/label_050_read.jpg", reply=reply)
    record.update(over)
    return record


# ---------------------------------------------------------------------- 토픽 값 -> 모니터 이벤트
def test_sim_event_passes_isaac_events_and_decodes_the_image():
    import base64

    jpeg = b"\xff\xd8fake-jpeg\xff\xd9"
    event, blob = events.sim_event(dict(type="capture", drum=12, shot="gate_115", kind="damage", camera="gate",
                                        src_w=1280, src_h=720, jpeg=base64.b64encode(jpeg).decode("ascii")))
    assert blob == jpeg and "jpeg" not in event and event["shot"] == "gate_115" and event["src_w"] == 1280
    event, blob = events.sim_event(dict(type="spawn", drum=3, truth=dict(label="low")))
    assert blob is None and event == dict(type="spawn", drum=3, truth=dict(label="low"))
    assert events.sim_event(dict(type="nope")) is None       # 모르는 종류
    assert events.sim_event(dict(type="live", camera="gate", jpeg="!!not base64!!")) is None
    assert events.sim_event(None) is None


def test_damage_reply_has_the_fields_sim_publisher_sends():
    event = events.reply_event(_damage_record())
    assert event == dict(type="damage", drum=12, view="gate_115", ok=True, scores=dict(anomalydino=0.42),
                         thresholds=dict(anomalydino=0.30), flags=dict(anomalydino=True),
                         shape=dict(score=0.8, threshold=1.0, flag=False), ms=41.5, error=None,
                         map=f"{DRUM_DIR}/gate_115_map.jpg")


def test_failed_damage_reply_keeps_error_and_empty_scores():
    event = events.reply_event(_damage_record(reply=dict(ok=False, error="FileNotFoundError('x')")))
    assert event["ok"] is False and event["error"] == "FileNotFoundError('x')"
    assert event["scores"] == {} and event["thresholds"] == {} and event["flags"] == {} and event["shape"] is None


def test_label_reply_has_the_fields_sim_publisher_sends():
    event = events.reply_event(_label_record())
    assert event["type"] == "label" and event["drum"] == 12 and event["shot"] == "label_050" and event["ok"] is True
    assert event["read"] == f"{DRUM_DIR}/label_050_read.jpg"
    assert set(event) == {"type", "drum", "shot", "ok", "read", *events.LABEL_KEYS}
    assert event["status"] == "PASS" and event["kind"] == "low" and event["quad"] == [[1, 2], [3, 2], [3, 4], [1, 4]]


def test_reply_from_topic_images_carries_the_jpeg_not_a_path():
    import base64

    record = dict(session=1, camera="cam1", drum=12, kind="damage", shot="gate_115", stamp=[3, 0],
                  reply=dict(ok=True, scores={"anomalydino": 0.4}), jpeg=base64.b64encode(b"\xff\xd8x").decode())
    event = events.reply_event(record)
    assert event["type"] == "damage" and event["map"] is None and event["scores"] == {"anomalydino": 0.4}
    assert events.reply_image(record) == b"\xff\xd8x"
    assert events.reply_image(dict(record, jpeg="!!not base64!!")) is None
    assert events.reply_image(dict(record, jpeg=None)) is None and events.reply_image("x") is None


def test_unusable_replies_are_skipped():
    assert events.reply_event(_damage_record(drum=None)) is None
    assert events.reply_event(_damage_record(drum=0)) is None
    assert events.reply_event(_damage_record(shot="")) is None
    assert events.reply_event(_damage_record(kind="hello")) is None


def test_gate_verdict_only_for_drums_the_camera_nodes_judged():
    gate = dict(session=1, index=5, t=12.5, route="divert", reasons=["외형 이상 gate_115"], dose_measured_msvh=0.8,
                dose_limit_msvh=2.0, label_kind="low", detail="", gate_source="cameras", source="cameras", damaged=True,
                contaminated=False, hits=["gate_115"], stain_hits=[], label_status="PASS", missing=[])
    event = events.verdict_event(gate)
    assert event == dict(type="verdict", drum=5, route="divert", reasons=["외형 이상 gate_115"], damaged=True,
                         contaminated=False, hits=["gate_115"], stain_hits=[], dose_measured_msvh=0.8, dose_limit_msvh=2.0,
                         label_status="PASS", source="cameras")
    # Isaac Sim 이 스스로 판정한 드럼은 Isaac Sim 이 같은 판정을 모니터에 보내므로 겹치지 않게
    assert events.verdict_event(dict(gate, gate_source="model")) is None
    assert events.verdict_event(dict(gate, gate_source="preset")) is None
    assert events.verdict_event(dict(gate, index=None)) is None


def test_cam2_pickup_becomes_a_pallet_step_with_limits():
    verdict = dict(drum_index=4, camera="cam2", stage="pickup", pickup_measured=True, pickup_ok=False, pickup_x=1.234,
                   pickup_y=-0.5, pickup_offset_m=0.025, pickup_height_error_m=-0.004, pickup_tilt_deg=1.2,
                   detail="허용치 밖: 중심 25 mm")
    limits = dict(max_offset_m=0.02, max_height_error_m=0.035, max_tilt_deg=3.0)
    event = events.pickup_event(verdict, limits, attempt=2)
    assert event["type"] == "step" and event["stage"] == "pallet" and event["step"] == events.PICKUP_STEP
    assert event["drum"] == 4 and event["ok"] is False and "stage_status" not in event
    assert [c["ok"] for c in event["checks"]] == [False, True, True, None]
    assert event["checks"][0]["value"] == "25 mm" and event["checks"][0]["limit"] == "≤ 20 mm"
    assert "2 번째" in event["title"] and event["data"]["offset_m"] == pytest.approx(0.025)
    no_limits = events.pickup_event(verdict)
    assert [c["ok"] for c in no_limits["checks"]] == [None, None, None, None]


def test_cam2_without_fit_and_gate_stage_verdicts():
    failed = events.pickup_event(dict(drum_index=4, stage="pickup", pickup_measured=False, detail="드럼 윗면 원을 맞추지 못함"))
    assert failed["ok"] is False and failed["data"]["measured"] is False
    assert events.pickup_event(dict(drum_index=4, stage="gate")) is None
    assert events.pickup_event(dict(drum_index=0, stage="pickup")) is None


# ---------------------------------------------------------------------- feed 형식
def test_encode_matches_monitor_feed_format():
    data = wire.encode(dict(type="damage", drum=12, view="gate_115", map=Path("/a/b_map.jpg")))
    line, rest = data.split(b"\n", 1)
    assert rest == b""
    header = json.loads(line.decode("utf-8"))
    assert header == dict(type="damage", drum=12, view="gate_115", map="/a/b_map.jpg", blob=0)
    assert b" " not in line                                  # separators=(",", ":") 로 빈칸 없이 (모니터 쪽 encode 와 같음)


def test_encode_rejects_unknown_type_and_reads_back_with_blob():
    with pytest.raises(ValueError):
        wire.encode(dict(type="hello"))
    data = wire.encode(dict(type="label", drum=3, shot="label_050", note="한글"), b"\xff\xd8abc")
    stream = BytesIO(data + wire.encode(dict(type="verdict", drum=3, route="straight")))
    event, blob = wire.read(stream)
    assert event == dict(type="label", drum=3, shot="label_050", note="한글") and blob == b"\xff\xd8abc"
    event, blob = wire.read(stream)
    assert event["type"] == "verdict" and blob is None
    assert wire.read(stream) is None


# ---------------------------------------------------------------------- 보내는 스레드
def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def test_send_never_blocks_and_drops_oldest_without_monitor():
    port = _free_port()                                      # 아무도 받지 않는 포트
    sender = FeedSender("127.0.0.1", port, queue_size=3, reconnect_s=0.05, max_backoff_s=0.2, log=lambda text: None)
    try:
        start = time.monotonic()
        for i in range(10):
            assert sender.send(dict(type="verdict", drum=i + 1, route="straight"))
        assert time.monotonic() - start < 0.5
        assert sender.queued == 3 and sender.dropped == 7 and not sender.connected
        assert sender.send(dict(type="nope")) is False       # 형식이 틀린 이벤트는 큐에 넣지 않음
    finally:
        sender.close(timeout=1.0)


def test_preamble_goes_first_on_every_connect():
    port = _free_port()
    sender = FeedSender("127.0.0.1", port, reconnect_s=0.05, max_backoff_s=0.1, log=lambda text: None)
    received = []
    try:
        sender.set_preamble(dict(type="run", run_id="run-1"))
        sender.send(dict(type="spawn", drum=1, truth={}))
        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", port))
        server.listen(1)
        server.settimeout(5.0)

        def accept():
            conn, _ = server.accept()
            with conn, conn.makefile("rb") as stream:
                while len(received) < 2:
                    message = wire.read(stream)
                    if message is None:
                        break
                    received.append(message[0])

        thread = threading.Thread(target=accept, daemon=True)
        thread.start()
        thread.join(5.0)
        server.close()
    finally:
        sender.close(timeout=1.0)
    assert [e["type"] for e in received] == ["run", "spawn"]


def test_sender_delivers_in_order_after_monitor_comes_up():
    port = _free_port()
    sender = FeedSender("127.0.0.1", port, reconnect_s=0.05, max_backoff_s=0.1, log=lambda text: None)
    received = []
    try:
        for i in range(3):                                   # 모니터가 뜨기 전에 보낸 것도 큐에 남아 있다가 감
            sender.send(dict(type="damage", drum=7, view=f"v{i}"))
        server = socket.socket()
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", port))
        server.listen(1)
        server.settimeout(5.0)

        def accept():
            conn, _ = server.accept()
            with conn, conn.makefile("rb") as stream:
                while len(received) < 4:
                    message = wire.read(stream)
                    if message is None:
                        break
                    received.append(message[0])

        thread = threading.Thread(target=accept, daemon=True)
        thread.start()
        time.sleep(0.3)
        sender.send(dict(type="verdict", drum=7, route="divert"))
        thread.join(5.0)
        server.close()
    finally:
        sender.close(timeout=1.0)
    assert [e.get("view") or e.get("route") for e in received] == ["v0", "v1", "v2", "divert"]
    assert sender.sent == 4 and sender.dropped == 0


def test_bridge_reads_everything_through_the_manager_unless_told_otherwise():
    from nuclear_intake_monitor_bridge.logic.topics import source_topics

    via = source_topics("/manager/monitor", "/intake/sim", ["cam1", "entrance"], "/intake/conveyor/gate_verdict",
                        "/intake/cam2/verdict")
    assert via == dict(sim="/manager/monitor/sim", layout="/manager/monitor/layout", gate="/manager/monitor/gate_verdict",
                       pickup="/manager/monitor/cam2/verdict",
                       replies={"cam1": "/manager/monitor/cam1/inspection_reply",
                                "entrance": "/manager/monitor/entrance/inspection_reply"})
    direct = source_topics("", "/intake/sim", ["cam1"], "/intake/conveyor/gate_verdict", "/intake/cam2/verdict")
    assert direct == dict(sim="/intake/sim/monitor", layout="/intake/sim/layout", gate="/intake/conveyor/gate_verdict",
                          pickup="/intake/cam2/verdict", replies={"cam1": "/intake/cam1/inspection_reply"})
