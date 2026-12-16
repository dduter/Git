"""반입 검사 모니터 서버: 시뮬레이터(Isaac Sim)가 보낸 D455 영상 · 검사 결과를 받아 브라우저로 보여 줍니다.

    python3 isaacsim/scene/monitoring/monitor_server.py              # 시뮬레이터 연결을 기다림
    python3 isaacsim/scene/monitoring/monitor_server.py --replay     # 지난 실행 기록(artifacts/intake_inspection/live/) 다시보기
    -> 브라우저에서 http://127.0.0.1:47615

시스템 python3 로 돕니다 (numpy, PIL, PyYAML). Isaac Sim · 모델용 venv · ROS 2 는 필요 없습니다.

  feed (TCP, 127.0.0.1:47614)   시뮬레이터의 sim_publisher.py 가 연결해 이벤트 · 영상을 보냅니다 (feed.py 형식)
  HTTP (127.0.0.1:47615)
    /                 화면 (web/index.html, app.js, style.css)
    /events           SSE: 연결하면 전체 상태(state), 그 뒤로 바뀐 드럼(drum) · 요약(summary) · 실시간 영상(live) ...
    /api/state        전체 상태 (JSON)
    /img/<드럼>/<이름> 드럼의 그림 (찍은 영상, 이상 맵, 판독 표시, 다시 만든 라벨, 펴서 잘라 낸 라벨)
    /live/<카메라>.jpg 그 카메라의 가장 최근 실시간 영상
"""
from __future__ import annotations

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import re
import signal
import socketserver
import sys
import threading
from typing import Optional

if __package__ in (None, ""):                                # 스크립트로 실행: scene 폴더를 import 경로에 넣습니다
    _SCENE = Path(__file__).resolve().parents[1]
    if str(_SCENE) not in sys.path:
        sys.path.insert(0, str(_SCENE))

from monitoring import feed  # noqa: E402
from monitoring.drum_board import DrumBoard  # noqa: E402
from monitoring.label_render import LabelRenderer  # noqa: E402

STATIC = {"/": ("index.html", "text/html; charset=utf-8"), "/index.html": ("index.html", "text/html; charset=utf-8"),
          "/app.js": ("app.js", "text/javascript; charset=utf-8"), "/style.css": ("style.css", "text/css; charset=utf-8")}
IMAGE_PATH = re.compile(r"^/img/(\d+)/([A-Za-z0-9_.-]+)$")
LIVE_PATH = re.compile(r"^/live/([A-Za-z0-9_-]+)\.jpg$")
PING_SEC = 15.0


def _log(text: str) -> None:
    print(text, flush=True)


class _FeedServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


class _HttpServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class MonitorServer:
    """feed 를 받는 TCP 서버 + 화면을 내주는 HTTP 서버. port 0 이면 빈 포트를 고릅니다 (테스트)."""

    def __init__(self, board: DrumBoard, *, http_host: str, http_port: int, feed_host: Optional[str], feed_port: int,
                 verbose: bool = False, log=_log):
        self.board = board
        self.verbose = verbose
        self.log = log
        self.stopping = threading.Event()
        self._threads = []
        self.feed_server = None
        if feed_host is not None:
            self.feed_server = _FeedServer((feed_host, feed_port), self._feed_handler())
        self.http_server = _HttpServer((http_host, http_port), self._http_handler())

    @property
    def http_address(self):
        return self.http_server.server_address[:2]

    @property
    def feed_address(self):
        return None if self.feed_server is None else self.feed_server.server_address[:2]

    def start(self) -> "MonitorServer":
        for server, name in ((self.feed_server, "monitor-feed"), (self.http_server, "monitor-http")):
            if server is None:
                continue
            thread = threading.Thread(target=server.serve_forever, kwargs=dict(poll_interval=0.2), name=name, daemon=True)
            thread.start()
            self._threads.append(thread)
        return self

    def stop(self) -> None:
        self.stopping.set()
        self.board.close_subscribers()
        for server in (self.feed_server, self.http_server):
            if server is not None:
                server.shutdown()
                server.server_close()

    # ------------------------------------------------------------------ 시뮬레이터 연결
    def _feed_handler(self):
        board, log, verbose = self.board, self.log, self.verbose

        class FeedHandler(socketserver.StreamRequestHandler):
            def handle(self):
                peer = f"{self.client_address[0]}:{self.client_address[1]}"
                log(f"[모니터] 시뮬레이터 연결 {peer}")
                board.set_source("isaac_sim")
                board.feed_connected()
                count = 0
                try:
                    while True:
                        message = feed.read(self.rfile)
                        if message is None:
                            break
                        event, blob = message
                        board.apply(event, blob)
                        count += 1
                        if verbose:
                            log(f"[모니터] {event.get('type')} 드럼 {event.get('drum')} {event.get('shot') or event.get('view') or ''}")
                except (ValueError, OSError) as exc:
                    log(f"[모니터] 시뮬레이터 메시지를 읽지 못했습니다 ({peer}): {exc!r}")
                finally:
                    board.feed_disconnected()
                    log(f"[모니터] 시뮬레이터 연결 끊김 {peer} (메시지 {count} 개)")

        return FeedHandler

    # ------------------------------------------------------------------ 브라우저
    def _http_handler(self):
        board, stopping, verbose, log = self.board, self.stopping, self.verbose, self.log

        class Handler(BaseHTTPRequestHandler):
            server_version = "IntakeMonitor/1"

            def log_message(self, fmt, *args):
                if verbose:
                    log("[모니터] " + fmt % args)

            def _send(self, code: int, body: bytes, content_type: str, cache: str = "no-store") -> None:
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", cache)
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                if self.command != "HEAD":
                    self.wfile.write(body)

            def _not_found(self) -> None:
                self._send(404, "없음".encode("utf-8"), "text/plain; charset=utf-8")

            def do_HEAD(self):
                self.do_GET()

            def do_GET(self):
                path = self.path.split("?", 1)[0]
                try:
                    if path in STATIC:
                        name, content_type = STATIC[path]
                        file = feed.WEB_DIR / name
                        if not file.is_file():
                            return self._not_found()
                        return self._send(200, file.read_bytes(), content_type, "no-cache")
                    if path == "/events":
                        return self._events()
                    if path == "/api/state":
                        body = json.dumps(board.state(), ensure_ascii=False).encode("utf-8")
                        return self._send(200, body, "application/json; charset=utf-8")
                    if path == "/healthz":
                        return self._send(200, b"ok", "text/plain")
                    m = IMAGE_PATH.match(path)
                    if m:
                        found = board.image(int(m.group(1)), m.group(2))
                        if found is None:
                            return self._not_found()
                        # 주소에 그림 번호(?v=)가 붙어 있어 같은 주소의 내용은 바뀌지 않습니다
                        return self._send(200, found[0], found[1], "private, max-age=86400, immutable")
                    m = LIVE_PATH.match(path)
                    if m:
                        data = board.live_frame(m.group(1))
                        return self._not_found() if data is None else self._send(200, data, "image/jpeg")
                    return self._not_found()
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _events(self) -> None:
                q, state = board.subscribe()
                try:
                    self.send_response(200)
                    self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("X-Accel-Buffering", "no")
                    self.end_headers()
                    self._event("state", state)
                    while not stopping.is_set():
                        try:
                            name, payload = q.get(timeout=PING_SEC)
                        except queue.Empty:
                            self.wfile.write(b": ping\n\n")
                            self.wfile.flush()
                            continue
                        if name is None:
                            break
                        self._event(name, payload)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    board.unsubscribe(q)

            def _event(self, name: str, payload) -> None:
                data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
                self.wfile.write(f"event: {name}\ndata: {data}\n\n".encode("utf-8"))
                self.wfile.flush()

        return Handler


def main(argv=None) -> int:
    settings = feed.load_settings()
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default=settings.http_host, help=f"화면을 내줄 주소 (기본 {settings.http_host}, 다른 PC 에서 보려면 0.0.0.0)")
    ap.add_argument("--port", type=int, default=settings.http_port, help=f"화면 포트 (기본 {settings.http_port})")
    ap.add_argument("--feed-port", type=int, default=settings.feed_port, help=f"시뮬레이터가 연결할 포트 (기본 {settings.feed_port})")
    ap.add_argument("--replay", nargs="?", const=feed.LIVE_DIR, type=Path, default=None, metavar="DIR",
                    help="시뮬레이터 대신 지난 실행 기록을 다시보기 (기본 폴더: scene/artifacts/intake_inspection/live)")
    ap.add_argument("--loop", action="store_true", help="다시보기가 끝나면 처음부터 다시")
    ap.add_argument("--drum-sec", type=float, default=2.0, help="다시보기에서 드럼 사이 간격 (초)")
    ap.add_argument("--open", action="store_true", help="브라우저를 엽니다")
    ap.add_argument("--verbose", action="store_true", help="받은 메시지와 HTTP 요청을 모두 찍습니다")
    args = ap.parse_args(argv)

    board = DrumBoard(settings.keep_drums, LabelRenderer(settings.label_size), show_truth=settings.show_truth)
    try:
        server = MonitorServer(board, http_host=args.host, http_port=args.port,
                               feed_host=None if args.replay else settings.feed_host, feed_port=args.feed_port,
                               verbose=args.verbose).start()
    except OSError as exc:
        print(f"포트를 열지 못했습니다 (이미 떠 있는 모니터가 있는지 확인하세요): {exc}", file=sys.stderr)
        return 1
    host, port = server.http_address
    url = f"http://{'127.0.0.1' if host in ('0.0.0.0', '') else host}:{port}"
    feed_text = "off (다시보기)" if server.feed_address is None else "%s:%d" % server.feed_address
    print(f"INTAKE_MONITOR_READY {url} feed={feed_text}", flush=True)
    if args.host not in ("127.0.0.1", "localhost"):
        print("주의: 이 PC 밖에서도 화면을 볼 수 있습니다 (드럼 영상 포함). 믿을 수 있는 망에서만 쓰세요.", flush=True)

    stop = threading.Event()
    replayer = None
    if args.replay is not None:
        from monitoring.live_replay import BoardSink, replay

        board.set_source("replay")

        def run_replay():
            try:
                count = replay(BoardSink(board, settings.jpeg_quality, settings.live_width), args.replay,
                               drum_sec=args.drum_sec, loop=args.loop, stop=stop)
                print(f"[모니터] 다시보기 끝: 드럼 {count} 개", flush=True)
            except Exception as exc:
                print(f"[모니터] 다시보기 실패: {exc}", flush=True)

        replayer = threading.Thread(target=run_replay, name="monitor-replay", daemon=True)
        replayer.start()
    if args.open:
        import webbrowser

        webbrowser.open(url)
    def terminate(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)                 # kill 로 끝내도 연결을 정리합니다
    try:
        while True:
            stop.wait(3600.0)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.stop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
