"""검사 모니터 feed (TCP) 로 이벤트를 보내는 쪽 (rclpy 없이, 표준 라이브러리만).

isaacsim/scene/monitoring/sim_publisher.py 의 MonitorPublisher 와 같은 방식입니다 (src/ 는 isaacsim/ 를 import 하지 않음).

- send() 는 메시지를 바이트로 바꿔 큐에 넣기만 하고 바로 돌아옵니다 (ROS 2 콜백을 막지 않음). 큐가 차면 오래된 것부터 버립니다.
- 연결 · 보내기 · 다시 연결은 별도 스레드가 합니다. 모니터가 없으면 reconnect_s 부터 두 배씩 max_backoff_s 까지 늘려 가며
  다시 붙어 봅니다. 연결이 없는 동안 이벤트는 큐에 남아 있다가 연결되면 차례로 갑니다.
- 소켓에는 보내기 시간 제한(send_timeout)을 걸어 모니터가 멈춰도 이 스레드가 영영 막히지 않게 합니다.
- 어떤 오류도 부르는 쪽으로 올리지 않습니다 (errors 에 최근 것만 남김).
- set_preamble() 로 둔 메시지(실행 정보 run)는 연결할 때마다 맨 먼저 보냅니다 (모니터를 다시 띄워도 화면이 이 실행으로 맞게.
  모니터는 같은 run_id 를 또 받으면 무시합니다).
"""
from __future__ import annotations

from collections import deque
import select
import socket
import threading
import time
from typing import Callable, Deque, Dict, List, Optional

from . import wire

MAX_TRIES = 3                                                # 같은 메시지를 보내다 연결이 이만큼 끊기면 그 메시지는 버림


class FeedSender:
    def __init__(self, host: str, port: int, *, queue_size: int = 256, reconnect_s: float = 2.0, max_backoff_s: float = 10.0,
                 connect_timeout: float = 0.5, send_timeout: float = 5.0, log: Optional[Callable[[str], None]] = None):
        self.host, self.port = str(host), int(port)
        self.queue_size = max(1, int(queue_size))
        self.reconnect_s = max(0.05, float(reconnect_s))
        self.max_backoff_s = max(self.reconnect_s, float(max_backoff_s))
        self.connect_timeout = float(connect_timeout)
        self.send_timeout = float(send_timeout)
        self.log = log or (lambda text: print(text, flush=True))
        self.connected = False
        self.sent = 0
        self.dropped = 0                                     # 큐가 넘치거나 보낼 수 없어 버린 메시지
        self.connects = 0
        self.errors: List[str] = []
        self._cond = threading.Condition()
        self._queue: Deque[bytes] = deque()
        self._sock: Optional[socket.socket] = None
        self._closed = False
        self._backoff = self.reconnect_s
        self._next_try = 0.0                                 # time.monotonic() 기준 다음에 연결해 볼 시각
        self._told_down = False
        self._head_tries = 0
        self._preamble: Optional[bytes] = None
        self._thread = threading.Thread(target=self._loop, name="monitor-feed-sender", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 부르는 쪽 (막히지 않음)
    def send(self, event: Dict, blob: Optional[bytes] = None) -> bool:
        """이벤트 하나를 보낼 큐에 넣습니다. 형식이 틀렸거나 닫았으면 False."""
        try:
            data = wire.encode(event, blob)
        except (TypeError, ValueError) as exc:
            self._error(f"{event.get('type')}: {exc!r}")
            self.dropped += 1
            return False
        with self._cond:
            if self._closed:
                return False
            if len(self._queue) >= self.queue_size:
                self._queue.popleft()
                self.dropped += 1
                if self._head_tries:
                    self._head_tries = 0
            self._queue.append(data)
            self._cond.notify()
        return True

    def set_preamble(self, event: Optional[Dict]) -> None:
        """연결할 때마다 맨 먼저 보낼 메시지 (None = 없음). 형식이 틀리면 바꾸지 않습니다."""
        try:
            data = None if event is None else wire.encode(event)
        except (TypeError, ValueError) as exc:
            self._error(f"preamble: {exc!r}")
            return
        with self._cond:
            self._preamble = data

    @property
    def queued(self) -> int:
        with self._cond:
            return len(self._queue)

    def stats(self) -> Dict:
        return dict(host=self.host, port=self.port, connected=self.connected, sent=self.sent, dropped=self.dropped,
                    queued=self.queued, connects=self.connects, errors=list(self.errors[-5:]))

    def close(self, timeout: float = 1.0) -> None:
        """연결돼 있으면 남은 메시지를 timeout 초까지 보내 보고 닫습니다."""
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        self._thread.join(timeout)
        self._disconnect(quiet=True)

    # ------------------------------------------------------------------ 보내는 스레드
    def _loop(self) -> None:
        while True:
            if self._sock is None:
                self._try_connect()
            with self._cond:
                if self._closed and (self._sock is None or not self._queue):
                    break
                if self._sock is None:                       # 다음 연결 시도까지 (send · close 가 깨우면 그때 다시 봄)
                    self._cond.wait(max(0.05, self._next_try - time.monotonic()))
                    continue
                if not self._queue:
                    self._cond.wait(self.reconnect_s)
                    continue
                data = self._queue[0]
            done = self._deliver(data)
            if done:
                with self._cond:
                    if self._queue and self._queue[0] is data:
                        self._queue.popleft()
                    self._head_tries = 0
            elif done is False:                              # 보내다 끊김 (None: 보내기 전에 끊긴 것을 알아챔)
                self._head_tries += 1
                if self._head_tries >= MAX_TRIES:            # 이 메시지 때문에 모니터가 연결을 끊는 경우: 버리고 다음으로
                    with self._cond:
                        if self._queue and self._queue[0] is data:
                            self._queue.popleft()
                            self.dropped += 1
                    self._head_tries = 0
        self._disconnect(quiet=True)

    def _try_connect(self) -> bool:
        now = time.monotonic()
        if now < self._next_try:
            return False
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.connect_timeout)
            sock.settimeout(self.send_timeout)
            try:
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                pass
        except OSError as exc:
            self._next_try = now + self._backoff
            if not self._told_down:
                self._told_down = True
                self.log(f"검사 모니터({self.host}:{self.port})에 연결하지 못했습니다 ({exc.__class__.__name__}). "
                         f"{self.reconnect_s:g} ~ {self.max_backoff_s:g} 초 간격으로 다시 붙어 봅니다 (그동안 큐에 쌓아 둠)")
            self._backoff = min(self._backoff * 2.0, self.max_backoff_s)
            return False
        self._sock = sock
        self.connected = True
        self.connects += 1
        with self._cond:
            if self._preamble is not None and not (self._queue and self._queue[0] is self._preamble):
                self._queue.appendleft(self._preamble)
                self._head_tries = 0
        self._backoff = self.reconnect_s
        self._told_down = False
        self.log(f"검사 모니터에 연결했습니다 ({self.host}:{self.port})")
        return True

    @staticmethod
    def _peer_closed(sock: socket.socket) -> bool:
        """모니터는 feed 연결에 아무것도 보내지 않으므로, 읽을 것이 생겼다면 상대가 연결을 닫은 것입니다."""
        try:
            readable, _, _ = select.select([sock], [], [], 0)
            if not readable:
                return False
            return sock.recv(1, socket.MSG_PEEK) == b""
        except (OSError, ValueError):
            return True

    def _deliver(self, data: bytes) -> Optional[bool]:
        """True: 보냄. False: 보내다 연결이 끊김. None: 보내기 전에 연결이 끊긴 것을 알아챔 (메시지 탓이 아님)."""
        sock = self._sock
        if sock is None:
            return None
        if self._peer_closed(sock):                          # 모니터를 다시 띄운 경우: 첫 메시지를 잃지 않게 먼저 다시 연결
            self._disconnect()
            return None
        try:
            sock.sendall(data)
        except OSError as exc:
            self._error(f"보내기: {exc!r}")
            self._disconnect()
            return False
        self.sent += 1
        return True

    def _disconnect(self, quiet: bool = False) -> None:
        sock, self._sock = self._sock, None
        was = self.connected
        self.connected = False
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        if was:
            self._backoff = self.reconnect_s
            self._next_try = time.monotonic() + self.reconnect_s
            if not quiet and not self._closed:
                self._told_down = True
                self.log("검사 모니터 연결이 끊겼습니다. 다시 붙어 봅니다")

    def _error(self, text: str) -> None:
        self.errors.append(text)
        if len(self.errors) > 20:
            del self.errors[:-20]
