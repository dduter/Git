"""명령 받는 곳: 이 컴퓨터의 TCP 포트에서 한 줄에 명령 하나 (JSON 또는 단어).

  {"cmd": "goto", "goal": "load_a", "id": "job-1"}     바로 감 (가던 목표는 멈추고 바꿈, 줄은 그대로)
  {"cmd": "queue", "goal": "storage_a1"}               줄 끝에 세움
  {"cmd": "goto", "pose": [20.0, 6.0, 90.0]}           자세로 (기준점 P x, y, 포크 방향 도)
  {"cmd": "cancel", "id": "job-1"}                     그 목표만 취소 (가던 목표면 섬, 줄에 있으면 뺌)
  {"cmd": "stop"}   지금 목표와 줄을 모두 지우고 섬       {"cmd": "clear"}  줄만 지움
  {"cmd": "list"}   목적지 목록                          {"cmd": "status"} 지금 상태
단어로도 됩니다: "load_a", "goto load_a", "queue storage_a1", "pose 20 6 90", "cancel job-1", "stop", "list", "status".

답과 진행 상황 (accepted · planning · planned · driving · arrived · failed · preempted · cancelled) 은 JSON 한 줄씩 돌려보냅니다.
진행 상황은 붙어 있는 모든 연결에 보냅니다 (명령의 id 로 골라 봄). 표준 라이브러리만 씁니다 (Isaac Sim · ROS 2 없이).
"""
from __future__ import annotations

import json
import socket
from typing import Dict, List, Tuple

DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 47820
SIMPLE = ("stop", "cancel", "clear", "list", "status", "help")


def _numbers(parts) -> List[float]:
    return [float(p) for p in parts]


def parse_command(text: str) -> Dict:
    """명령 한 줄 -> dict (cmd, goal | pose, id ...). 빈 줄은 {}. 모르는 꼴이면 ValueError."""
    s = (text or "").strip()
    if not s or s.startswith("#"):
        return {}
    if s.startswith("{"):
        d = json.loads(s)
        if not isinstance(d, dict):
            raise ValueError("JSON 명령은 객체여야 합니다")
        if "cmd" not in d:
            d["cmd"] = "goto" if ("goal" in d or "pose" in d) else "status"
        d["cmd"] = str(d["cmd"]).lower()
        return d
    parts = s.replace(",", " ").split()
    head = parts[0].lower()
    if head in SIMPLE:
        if head == "cancel" and len(parts) == 2:
            return {"cmd": "cancel", "id": parts[1]}
        return {"cmd": "stop" if head == "cancel" else head}
    cmd = "goto"
    rest = parts
    if head in ("goto", "go", "queue", "pose"):
        cmd = "queue" if head == "queue" else "goto"
        rest = parts[1:]
        if rest and rest[0].lower() == "pose":
            rest = rest[1:]
    if len(rest) == 3:
        try:
            return {"cmd": cmd, "pose": _numbers(rest)}
        except ValueError:
            pass
    if len(rest) == 1 and head != "pose":
        return {"cmd": cmd, "goal": rest[0]}
    raise ValueError(f"모르는 명령: {s!r} (예: load_a · queue storage_a1 · pose 20 6 90 · stop · list · status)")


class CommandServer:
    """막지 않는 TCP 서버. 시뮬레이션 한 걸음마다 poll() 로 들어온 명령을 꺼냄."""

    def __init__(self, host: str = DEFAULT_HOST, port: int = DEFAULT_PORT, log=print):
        self.log = log
        self.addr = (host, int(port))
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(self.addr)
        self.sock.listen(8)
        self.sock.setblocking(False)
        self.clients: Dict[socket.socket, bytearray] = {}

    def poll(self) -> List[Tuple[socket.socket, Dict]]:
        out: List[Tuple[socket.socket, Dict]] = []
        while True:
            try:
                conn, _ = self.sock.accept()
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                break
            conn.setblocking(False)
            self.clients[conn] = bytearray()
        for conn in list(self.clients):
            try:
                data = conn.recv(65536)
            except (BlockingIOError, InterruptedError):
                continue
            except OSError:
                self._drop(conn)
                continue
            if not data:
                self._drop(conn)
                continue
            buf = self.clients[conn]
            buf.extend(data)
            while b"\n" in buf:
                i = buf.index(b"\n")
                line = bytes(buf[:i]).decode("utf-8", "replace")
                del buf[:i + 1]
                try:
                    cmd = parse_command(line)
                except ValueError as e:      # json.JSONDecodeError 도 ValueError
                    self.send(conn, {"ok": False, "error": str(e)})
                    continue
                if cmd:
                    out.append((conn, cmd))
            if len(buf) > 65536:
                self.send(conn, {"ok": False, "error": "줄이 너무 깁니다"})
                self._drop(conn)
        return out

    def send(self, conn, msg: Dict) -> bool:
        if conn is None or conn not in self.clients:
            return False
        try:
            conn.sendall((json.dumps(msg, ensure_ascii=False, default=str) + "\n").encode("utf-8"))
            return True
        except OSError:
            self._drop(conn)
            return False

    def broadcast(self, msg: Dict) -> None:
        for conn in list(self.clients):
            self.send(conn, msg)

    def _drop(self, conn) -> None:
        self.clients.pop(conn, None)
        try:
            conn.close()
        except OSError:
            pass

    def close(self) -> None:
        for conn in list(self.clients):
            self._drop(conn)
        try:
            self.sock.close()
        except OSError:
            pass
