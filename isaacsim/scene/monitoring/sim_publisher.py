"""Isaac Sim 쪽: 반입 라인이 찍은 D455 영상과 검사 결과를 모니터 서버(monitor_server.py)로 보냅니다.

Isaac Sim 파이썬에서 쓰지만 omni 는 import 하지 않습니다 (테스트와 다시보기에서도 그대로 씁니다).
시뮬레이션 루프는 이벤트와 프레임을 넣어 두기만 하고, JPEG 압축 · 전송 · 다시 연결은 별도 스레드가 합니다.
모니터가 떠 있지 않으면 조용히 버리므로 라인 동작에는 영향이 없습니다.

    from monitoring import sim_publisher

    pub = sim_publisher.open_publisher()                     # 설정이나 INTAKE_MONITOR=off 로 끈 경우 None
    pub.run_started(seed=..., views=[...], label_shots=[...])
    pub.spawn(12, label="low", serial="2026001012", damage=None, contaminated=False)
    pub.capture(12, "gate_115", rgb, kind="damage", camera="gate")        # 모델에 보낸 그 영상 (잡음 포함)
    pub.damage(12, "gate_115", reply, map_path=".../drum_0012/gate_115_map.jpg")
    pub.label(12, "label_050", reply, read_path=".../drum_0012/label_050_read.jpg")
    pub.inspection_reply(request, reply)                     # 위 두 줄을 검사 서버 요청 · 답에서 바로 (inspection_client 의 on_reply)
    pub.verdict(12, route="divert", reasons=["외형 이상 gate_115"], damaged=True)
    pub.exit(12, exit_route="divert")
    pub.step(12, "repack", "stand", ok=True, title="...", checks=[dict(name="윗면 기울기", value="4.1 도", ok=None)])
    pub.photo(12, "repack", "stand", rgb, step="stand", caption="받침 위 상단 카메라")   # 적재 · 재포장 단계의 사진
    if pub.want_live("gate", sim_time):                      # 모니터가 연결돼 있고 찍을 때가 됐을 때만 True
        pub.live("gate", rgb, sim_time)
    pub.close()

ROS 2 제어 (intake_line.sh --control ros) 에서는 모니터에 직접 붙지 않습니다. TopicPublisher 가 같은 이벤트를
ROS 2 토픽(<sim namespace>/monitor, std_msgs/String JSON, 영상은 JPEG 를 base64 로 "jpeg" 칸에)으로 내고,
ros2_ws/src/nuclear_intake_monitor_bridge 의 브리지 노드가 받아 모니터로 넘깁니다. 모니터는 따로 띄웁니다.
"""
from __future__ import annotations

import base64
from collections import deque
import json
from pathlib import Path
import socket
import threading
import time
from typing import Callable, Dict, Optional, Tuple

from . import feed

_LABEL_KEYS = ("found", "status", "kind", "serial", "barcode", "digits", "label_px", "note", "quad", "box", "ms", "error")


class MonitorPublisher:
    def __init__(self, host: str, port: int, *, jpeg_quality: int = 85, live_enabled: bool = True, live_hz: float = 4.0,
                 live_width: int = 640, queue_size: int = 64, reconnect_sec: float = 2.0, connect_timeout: float = 0.5,
                 send_timeout: float = 5.0, notify: Optional[Callable[[str], None]] = None):
        self.host, self.port = host, int(port)
        self.jpeg_quality = int(jpeg_quality)
        self.live_enabled = bool(live_enabled)
        self.live_period = 1.0 / max(float(live_hz), 1e-6)
        self.live_width = int(live_width)
        self.queue_size = max(1, int(queue_size))
        self.reconnect_sec = float(reconnect_sec)
        self.connect_timeout = float(connect_timeout)
        self.send_timeout = float(send_timeout)
        self.notify = notify or (lambda text: print(text, flush=True))
        self.connected = False
        self.sent = 0
        self.dropped = 0                                     # 연결이 없거나 큐가 넘쳐 버린 이벤트 (실시간 영상 제외)
        self.errors = []
        self._cond = threading.Condition()
        self._events: deque = deque()
        self._live: Dict[str, Tuple] = {}                    # 카메라 -> (영상, 시뮬레이션 시각) 가장 최근 것 하나
        self._live_next: Dict[str, float] = {}
        self._run: Optional[Dict] = None                     # 다시 연결하면 먼저 보내는 실행 정보
        self._sock: Optional[socket.socket] = None
        self._last_try = float("-inf")
        self._closed = False
        self._told_down = False
        self._thread = threading.Thread(target=self._loop, name="monitor-publisher", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 시뮬레이터가 부르는 쪽 (막히지 않음)
    def send(self, event: Dict, image=None) -> None:
        """이벤트 하나(와 numpy RGB 영상)를 보낼 큐에 넣습니다."""
        with self._cond:
            if self._closed:
                return
            if len(self._events) >= self.queue_size:
                self._events.popleft()
                self.dropped += 1
            self._events.append((event, image))
            self._cond.notify()

    def run_started(self, run_id: Optional[str] = None, **info) -> None:
        """재생이 시작될 때 한 번: 모니터는 run_id 가 바뀌면 화면을 비웁니다."""
        event = dict(type="run", run_id=run_id or f"run-{time.time():.3f}", started=time.time(), **info)
        with self._cond:
            self._run = event
            self._live_next.clear()
        self.send(event)

    def spawn(self, drum: int, **truth) -> None:
        self.send(dict(type="spawn", drum=int(drum), truth=truth))

    def capture(self, drum: int, shot: str, rgb, *, kind: str, camera: str, **fields) -> None:
        self.send(dict(type="capture", drum=int(drum), shot=shot, kind=kind, camera=camera, **fields), rgb)

    def damage(self, drum: int, view: str, reply: Optional[Dict], map_path=None) -> None:
        """검사 서버의 외형 판정 답 그대로. map_path 는 서버가 그 영상 옆에 저장한 이상 맵 (<장면>_map.jpg)."""
        reply = reply or {}
        self.send(dict(type="damage", drum=int(drum), view=view, ok=bool(reply.get("ok")),
                       scores=reply.get("scores") or {}, thresholds=reply.get("thresholds") or {},
                       flags=reply.get("flags") or {}, shape=reply.get("shape"), ms=reply.get("ms"),
                       error=reply.get("error"), map=None if map_path is None else str(map_path)))

    def label(self, drum: int, shot: str, reply: Optional[Dict], read_path=None) -> None:
        """검사 서버의 라벨 판독 답 그대로. read_path 는 서버가 저장한 판독 표시 그림 (<샷>_read.jpg)."""
        reply = reply or {}
        self.send(dict(type="label", drum=int(drum), shot=shot, ok=bool(reply.get("ok")),
                       read=None if read_path is None else str(read_path), **{k: reply.get(k) for k in _LABEL_KEYS}))

    def inspection_reply(self, request: Dict, reply: Optional[Dict]) -> None:
        """검사 서버(intake_inspection/inspection_server.py)에 보낸 요청과 그 답 -> damage / label 이벤트.

        서버는 판정한 영상 옆에 이상 맵(<장면>_map.jpg)과 판독 표시 그림(<샷>_read.jpg)을 저장하므로 그 경로를 함께 보냅니다.
        inspection_client 의 받는 스레드에서 부릅니다.
        """
        op, drum, rgb = request.get("op"), request.get("drum"), request.get("rgb")
        if drum is None or not rgb:
            return
        rgb = Path(rgb)
        if op == "damage":
            view = str(request.get("view") or "")
            self.damage(drum, view, reply, map_path=rgb.with_name(f"{view}_map.jpg"))
        elif op == "label":
            shot = str(request.get("shot") or "label")
            self.label(drum, shot, reply, read_path=rgb.with_name(f"{shot}_read.jpg"))

    def verdict(self, drum: int, **fields) -> None:
        """게이트 판정: route, reasons, damaged, contaminated, dose_measured_msvh, dose_limit_msvh ..."""
        self.send(dict(type="verdict", drum=int(drum), **fields))

    def exit(self, drum: int, **fields) -> None:
        """드럼이 라인을 나감: exit_route, lost, ok ..."""
        self.send(dict(type="exit", drum=int(drum), **fields))

    def step(self, drum: int, stage: str, step: str, **fields) -> None:
        """적재(pallet) · 재포장(repack) 단계의 결과 하나와 그 판단 근거 (conveyor_diverter/monitor_taps.py 가 만듦).

        fields: ok (True / False / None = 진행 중 · 참고), title, summary, checks [{name, value, limit, ok, note}],
        data (단계마다 다른 값), t (시뮬레이션 시각), stage_status (이 단계로 정해진 드럼의 상태), yard (팔레트 자리)."""
        self.send(dict(type="step", drum=int(drum), stage=stage, step=step, **fields))

    def photo(self, drum: int, stage: str, name: str, rgb, **fields) -> None:
        """적재 · 재포장 단계의 사진 (H x W x 3 RGB). fields: step (붙일 단계), caption, camera, t."""
        self.send(dict(type="photo", drum=int(drum), stage=stage, name=name, **fields), rgb)

    def want_live(self, camera: str, sim_time: float) -> bool:
        """이 카메라의 실시간 영상을 지금 찍어 보낼지. 모니터가 없으면 찍지도 않게 False."""
        if not (self.live_enabled and self.connected):
            return False
        due = self._live_next.get(camera)
        # 재생을 멈췄다 다시 하면 시뮬레이션 시각이 0 부터 다시 갑니다
        return due is None or sim_time >= due or sim_time < due - 2.0 * self.live_period

    def live(self, camera: str, rgb, sim_time: float) -> None:
        with self._cond:
            if self._closed:
                return
            self._live_next[camera] = float(sim_time) + self.live_period
            self._live[camera] = (rgb, float(sim_time))       # 아직 못 보낸 이전 프레임은 덮어씀
            self._cond.notify()

    def close(self, timeout: float = 2.0) -> None:
        """남은 이벤트를 timeout 초까지 보내 보고 연결을 닫습니다."""
        with self._cond:
            self._closed = True
            self._live.clear()
            self._cond.notify_all()
        self._thread.join(timeout)
        self._disconnect()

    # ------------------------------------------------------------------ 보내는 스레드
    def _next_item(self):
        if self._events:
            return self._events.popleft()
        if self._live:
            camera = next(iter(self._live))
            rgb, sim_time = self._live.pop(camera)
            return dict(type="live", camera=camera, sim_time=round(sim_time, 3)), rgb
        return None

    def _loop(self) -> None:
        while True:
            with self._cond:
                if self._closed and not self._events:
                    break
                if not self._events and not self._live:
                    self._cond.wait(self.reconnect_sec)
                item = self._next_item()
            if self._sock is None:
                self._connect()
            if item is None:
                continue
            if self._sock is None:
                if item[0]["type"] != "live":
                    self.dropped += 1
                continue
            self._deliver(item)
        self._disconnect()

    def _connect(self) -> None:
        now = time.monotonic()
        if now - self._last_try < self.reconnect_sec:
            return
        self._last_try = now
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout)
            sock.settimeout(self.send_timeout)               # 모니터가 멈춰도 이 스레드가 영영 막히지 않게
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            return
        self._sock = sock
        self.connected = True
        self._told_down = False
        self.notify(f"[monitor] 모니터 서버에 연결했습니다 ({self.host}:{self.port})")
        with self._cond:
            run = self._run
        if run is not None:
            self._deliver((run, None))

    def _disconnect(self) -> None:
        sock, self._sock = self._sock, None
        was = self.connected
        self.connected = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if was and not self._closed and not self._told_down:
            self._told_down = True
            self.notify("[monitor] 모니터 서버 연결이 끊겼습니다. 다시 연결해 봅니다")

    def _deliver(self, item) -> None:
        event, image = item
        try:
            width = self.live_width if event["type"] == "live" else None
            event, blob = feed.pack_image(event, image, self.jpeg_quality, width)
            data = feed.encode(event, blob)
        except Exception as exc:                             # 보낼 수 없는 이벤트 하나 때문에 스레드가 죽지 않게
            self.dropped += 1
            if len(self.errors) < 20:
                self.errors.append(f"{event.get('type')}: {exc!r}")
            return
        sock = self._sock
        if sock is None:
            return
        try:
            sock.sendall(data)
            self.sent += 1
        except OSError:
            if event["type"] != "live":
                self.dropped += 1
            self._disconnect()


class TopicPublisher(MonitorPublisher):
    """MonitorPublisher 와 같은 부르는 쪽, 보내기만 ROS 2 토픽으로 (rclpy 는 부르는 쪽이 넘긴 함수 안에만 있음).

    publish(text): 이벤트 하나를 JSON 한 줄로 냅니다 (conveyor_diverter/ros_control.SimControlLink.publish_monitor).
    listeners(): 그 토픽을 받는 쪽 수. 받는 쪽(브리지)이 있으면 '연결됨'으로 보고 실행 정보(run)를 다시 내며,
    실시간 영상은 받는 쪽이 있을 때만 찍습니다 (want_live). 그 밖의 이벤트는 받는 쪽이 없어도 냅니다.
    """

    LISTEN_CHECK_SEC = 0.5                                   # 받는 쪽 수를 이 간격으로 봅니다

    def __init__(self, publish: Callable[[str], None], listeners: Callable[[], int], *, topic: str = "", **kwargs):
        self._publish_text, self._listeners = publish, listeners
        self._next_check = 0.0
        kwargs.pop("reconnect_sec", None)
        super().__init__(topic or "ros2", 0, reconnect_sec=self.LISTEN_CHECK_SEC, **kwargs)   # host: 알림에 쓰는 토픽 이름

    def _loop(self) -> None:
        while True:
            with self._cond:
                if self._closed and not self._events:
                    break
                if not self._events and not self._live:
                    self._cond.wait(self.LISTEN_CHECK_SEC)
                item = self._next_item()
            self._watch_listeners()
            if item is not None:
                self._deliver(item)
        self.connected = False

    def _watch_listeners(self) -> None:
        now = time.monotonic()
        if now < self._next_check:
            return
        self._next_check = now + self.LISTEN_CHECK_SEC
        try:
            count = int(self._listeners())
        except Exception:
            count = 0
        if count > 0 and not self.connected:
            self.connected = True
            self.notify(f"[monitor] 모니터 토픽 {self.host} 를 받는 쪽이 생겼습니다 (검사 모니터 브리지)")
            with self._cond:
                run = self._run
            if run is not None:                              # 늦게 뜬 브리지도 화면을 이 실행으로 맞추게
                self._deliver((run, None))
        elif count <= 0 and self.connected:
            self.connected = False
            self.notify(f"[monitor] 모니터 토픽 {self.host} 를 받는 쪽이 없어졌습니다. 실시간 영상은 멈춥니다")

    def _connect(self) -> None:                              # 소켓을 쓰지 않음
        return

    def _disconnect(self) -> None:
        self.connected = False

    def _deliver(self, item) -> None:
        event, image = item
        try:
            width = self.live_width if event["type"] == "live" else None
            event, blob = feed.pack_image(event, image, self.jpeg_quality, width)
            if event.get("type") not in feed.TYPES:
                raise ValueError(f"모르는 메시지 종류 {event.get('type')!r}")
            if blob:
                event = dict(event, jpeg=base64.b64encode(blob).decode("ascii"))
            text = json.dumps(event, ensure_ascii=False, separators=(",", ":"), default=feed._plain)
        except Exception as exc:
            self.dropped += 1
            if len(self.errors) < 20:
                self.errors.append(f"{event.get('type')}: {exc!r}")
            return
        try:
            self._publish_text(text)
            self.sent += 1
        except Exception as exc:                             # 재생을 닫는 중 등: 라인은 그대로 돌게
            self.dropped += 1
            if len(self.errors) < 20:
                self.errors.append(f"보내기 {event.get('type')}: {exc!r}")


def open_topic_publisher(publish: Callable[[str], None], listeners: Callable[[], int], *, topic: str = "", path=None,
                         notify: Optional[Callable[[str], None]] = None) -> Optional[TopicPublisher]:
    """ROS 2 제어용: 설정(config/monitoring.yaml)의 영상 · 큐 값으로 TopicPublisher 를 만듭니다. 꺼 두었으면 None."""
    if feed.disabled_by_env():
        return None
    s = feed.load_settings(path)
    if not s.feed_enabled:
        return None
    return TopicPublisher(publish, listeners, topic=topic, jpeg_quality=s.jpeg_quality, live_enabled=s.live_enabled,
                          live_hz=s.live_hz, live_width=s.live_width, queue_size=s.queue, notify=notify)


def open_publisher(path=None, notify: Optional[Callable[[str], None]] = None) -> Optional[MonitorPublisher]:
    """설정(config/monitoring.yaml)대로 보내는 쪽을 만듭니다. 꺼 두었으면 None."""
    if feed.disabled_by_env():
        return None
    s = feed.load_settings(path)
    if not s.feed_enabled:
        return None
    return MonitorPublisher(s.feed_host, s.feed_port, jpeg_quality=s.jpeg_quality, live_enabled=s.live_enabled,
                            live_hz=s.live_hz, live_width=s.live_width, queue_size=s.queue,
                            reconnect_sec=s.reconnect_sec, notify=notify)
