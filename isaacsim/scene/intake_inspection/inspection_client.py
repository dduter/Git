"""검사 서버(inspection_server.py)에 요청을 보내고 답을 받는 쪽. 파이썬 표준 라이브러리만 씁니다.

서버와는 이 PC 안의 TCP 로 한 줄에 JSON 하나씩 주고받습니다.
  요청  {"id": 3, "op": "damage", "view": "gate_115", "rgb": "<png 경로>", "depth": "<npy 경로>"}
  답    {"id": 3, "ok": true, "scores": {...}, "flags": {...}, ...}

답은 받는 스레드가 모아 두므로 시뮬레이션 루프는 막히지 않습니다. 필요한 때에만 wait() 로 기다립니다.

on_reply 를 주면 답이 올 때마다 받는 스레드에서 on_reply(요청, 답) 을 부릅니다 (검사 모니터로 보낼 때, monitoring/).
"""
from __future__ import annotations

import json
import socket
import threading
import time
from typing import Callable, Dict, Iterable, Optional


class InspectionClient:
    def __init__(self, host: str, port: int, connect_timeout: float = 0.5):
        self.host, self.port = host, int(port)
        self._sock = socket.create_connection((host, self.port), timeout=connect_timeout)
        self._sock.settimeout(None)
        self._file = self._sock.makefile("r", encoding="utf-8", newline="\n")
        self._lock = threading.Lock()
        self._arrived = threading.Condition()
        self._replies: Dict[int, Dict] = {}
        self._next_id = 0
        self.closed = False
        self.error: Optional[str] = None
        self.on_reply: Optional[Callable[[Dict, Dict], None]] = None
        self.reply_error: Optional[str] = None                  # on_reply 에서 난 마지막 오류
        self._sent: Dict[int, Dict] = {}                         # on_reply 에 넘길 요청 (답이 오면 지움)
        self._sent_lock = threading.Lock()
        self._thread = threading.Thread(target=self._receive, name="inspection-client", daemon=True)
        self._thread.start()

    def _receive(self) -> None:
        try:
            for line in self._file:
                line = line.strip()
                if not line:
                    continue
                reply = json.loads(line)
                request_id = int(reply.get("id", -1))
                with self._arrived:
                    self._replies[request_id] = reply
                    self._arrived.notify_all()
                self._tell(request_id, reply)
        except (OSError, ValueError) as exc:
            if not self.closed:
                self.error = repr(exc)
        finally:
            with self._arrived:
                if not self.closed and self.error is None:
                    self.error = "서버가 연결을 닫았습니다"
                self.closed = True
                self._arrived.notify_all()

    def _tell(self, request_id: int, reply: Dict) -> None:
        with self._sent_lock:
            request = self._sent.pop(request_id, None)
        callback = self.on_reply
        if request is None or callback is None:
            return
        try:
            callback(request, reply)
        except Exception as exc:                                 # 알리는 쪽 오류로 답 받기가 멈추지 않게
            self.reply_error = repr(exc)

    def submit(self, request: Dict) -> Optional[int]:
        """요청을 보내고 번호를 돌려줍니다. 연결이 끊겼으면 None."""
        with self._lock:
            if self.closed:
                return None
            self._next_id += 1
            payload = dict(request, id=self._next_id)
            if self.on_reply is not None:                        # 답이 보내기보다 먼저 올 수 없게 보내기 전에 적어 둡니다
                with self._sent_lock:
                    self._sent[self._next_id] = payload
            try:
                self._sock.sendall((json.dumps(payload, ensure_ascii=False) + "\n").encode("utf-8"))
            except OSError as exc:
                self.error = repr(exc)
                self.closed = True
                with self._sent_lock:
                    self._sent.pop(self._next_id, None)
                return None
            return self._next_id

    def result(self, request_id: Optional[int]) -> Optional[Dict]:
        """이미 온 답 (없으면 None). 기다리지 않습니다."""
        if request_id is None:
            return None
        with self._arrived:
            return self._replies.get(request_id)

    def wait(self, request_ids: Iterable[Optional[int]], timeout: float) -> bool:
        """적힌 요청의 답이 모두 올 때까지 최대 timeout 초(실제 시간) 기다립니다. 모두 왔으면 True."""
        ids = [i for i in request_ids if i is not None]
        deadline = time.monotonic() + max(0.0, timeout)
        with self._arrived:
            while True:
                if all(i in self._replies for i in ids):
                    return True
                remaining = deadline - time.monotonic()
                if remaining <= 0.0 or self.closed:
                    return all(i in self._replies for i in ids)
                self._arrived.wait(remaining)

    def call(self, request: Dict, timeout: float = 5.0) -> Optional[Dict]:
        """요청 하나를 보내고 답을 기다립니다."""
        request_id = self.submit(request)
        self.wait([request_id], timeout)
        return self.result(request_id)

    def forget(self, request_ids: Iterable[Optional[int]]) -> None:
        request_ids = list(request_ids)
        with self._arrived:
            for i in request_ids:
                self._replies.pop(i, None)
        with self._sent_lock:                                    # 답이 끝내 오지 않은 요청
            for i in request_ids:
                self._sent.pop(i, None)

    def close(self) -> None:
        self.closed = True
        try:
            self._sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass


def connect(host: str, port: int, connect_timeout: float = 0.5) -> Optional[InspectionClient]:
    """서버가 떠 있으면 연결을, 없으면 None 을 돌려줍니다."""
    try:
        return InspectionClient(host, port, connect_timeout)
    except OSError:
        return None
