"""검사 서버: 반입 라인이 보낸 D455 영상을 이상 탐지 모델과 라벨 판독기로 판정합니다 (모델용 venv 에서 실행).

    isaacsim/scene/intake_inspection/models.sh -m intake_inspection.inspection_server [--models anomalydino] [--port N]

Isaac Sim 안에서 검사하는 실행 (--control local) 에서만 씁니다. intake_line.sh 가 Isaac Sim 을 띄우기 전에 이 서버를 먼저
띄웁니다. 이 PC 안(127.0.0.1)에서만 받습니다. 요청의 영상 · DB 는 파일 경로로 오므로 서버가 같은 경로를 읽을 수 있어야 합니다.
ROS 2 제어 (--control ros) 에서는 이 서버를 띄우지 않습니다: ROS 2 카메라 노드가 영상을 토픽으로 받아 같은 판정기를 직접 돌립니다.
판정 코드는 ros2_ws/src/drum_vision 의 drum_vision.inspector 에 있습니다 (이 파일은 파일을 읽고 TCP 로 주고받기만 함).
한 줄에 JSON 하나씩 주고받습니다 (inspection_client.py).

  {"op": "hello"}                                         -> 쓰는 모델, 장면, 라벨 판독기 유무
  {"op": "damage", "view": "gate_115", "rgb": png, "depth": npy}
      -> {"scores": {모델: 점수}, "thresholds": {모델: 임계값}, "flags": {모델: 이상 여부}}
  {"op": "label", "rgb": png, "db": 반입 목록 csv}
      -> {"found": bool, "status": "PASS" | ..., "kind": "intermediate" | "low" | ..., "serial": "...",
          "quad": 라벨 네 모서리 [[x, y] x4] (왼위 · 오른위 · 오른아래 · 왼아래, 영상 좌표), "box": [x, y, w, h]}

기준(models/weights/inspection/)은 inspection_fit.py 가 만듭니다. 판정한 영상 옆에 이상 맵(<장면>_map.jpg)과 라벨을
표시한 그림(<장면>_read.jpg)을 저장합니다.
"""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import socketserver
import threading

import numpy as np

from . import inspection as ins


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--models", "--model", dest="models", default="", help="쉼표로 나눈 외형 모델 (기본: config/inspection.yaml 의 damage.models)")
    ap.add_argument("--port", type=int, default=0, help="받을 포트 (기본: 설정값 또는 INTAKE_INSPECTION_PORT)")
    ap.add_argument("--host", default="", help="받을 주소 (기본: config/inspection.yaml 의 server.host)")
    ap.add_argument("--weights", type=Path, default=ins.WEIGHTS_DIR, help="기준 폴더")
    ap.add_argument("--no-label", action="store_true", help="라벨 판독기를 쓰지 않습니다")
    ap.add_argument("--no-maps", action="store_true", help="이상 맵 · 라벨 표시 그림을 저장하지 않습니다")
    return ap.parse_args()


class Inspector:
    """요청의 파일을 읽어 판정기 (ros2_ws/src/drum_vision 의 drum_vision.inspector, ROS 2 카메라 노드와 같은 코드) 에 넘깁니다."""

    def __init__(self, args):
        import cv2

        from drum_vision import inspector as core

        from . import models  # noqa: F401  (백본 캐시 폴더 models/weights 를 drum_vision.anomaly 에 알려 줌)

        self.cv2 = cv2
        self.core_module = core
        names = [m.strip() for m in args.models.split(",") if m.strip()] or None
        self.plan = ins.load_plan(models=names)
        self.save_maps = not args.no_maps
        self.core = core.Inspector(core.Spec.from_dict(ins.model_spec(self.plan)), args.weights,
                                   label_textures=None if args.no_label else ins.LABEL_TEXTURES)
        self.reader = self.core.reader                 # 라벨 판독기 (ros2_ws/src/drum_vision, 기준 그림은 드럼 에셋 폴더)
        if self.reader is not None and not self.core.barcode:
            print("경고: zxing-cpp 가 없어 바코드는 읽지 않고 숫자만 읽습니다 (models.sh --setup 으로 설치)", flush=True)
        self._db = {}
        self.count = self.core.count

    def hello(self) -> dict:
        return self.core.info()

    def damage(self, request: dict) -> dict:
        from .inspection_models import read_rgb

        view = self.plan.view(request["view"])
        rgb = ins.crop(view, read_rgb(request["rgb"]))
        depth = np.load(request["depth"]) if request.get("depth") else None      # 저장할 때 이미 잘라 둔 깊이
        reply, overlay = self.core.damage(view.name, rgb, depth, draw=self.save_maps)
        if overlay is not None:
            self.cv2.imwrite(str(Path(request["rgb"]).with_name(f"{view.name}_map.jpg")), overlay, [self.cv2.IMWRITE_JPEG_QUALITY, 85])
        return reply

    def _database(self, path: str) -> dict:
        stamp = Path(path).stat().st_mtime_ns
        if self._db.get("key") != (path, stamp):
            self._db = dict(key=(path, stamp), db=self.reader.load_db(path))
        return self._db["db"]

    def label(self, request: dict) -> dict:
        if self.reader is None:
            return dict(ok=False, error="라벨 판독기를 쓰지 않는 서버입니다")
        bgr = self.cv2.imread(request["rgb"], self.cv2.IMREAD_COLOR)
        if bgr is None:
            raise FileNotFoundError(f"영상을 읽지 못했습니다: {request['rgb']}")
        reply, overlay = self.core.label(bgr, self._database(request["db"]), shot=request.get("shot"), draw=self.save_maps)
        if overlay is not None:
            self.cv2.imwrite(str(Path(request["rgb"]).with_name(f"{request.get('shot', 'label')}_read.jpg")), overlay,
                             [self.cv2.IMWRITE_JPEG_QUALITY, 85])
        return reply

    def handle(self, request: dict) -> dict:
        try:
            op = request.get("op")
            if op == "hello":
                return self.hello()
            if op == "damage":
                return self.damage(request)
            if op == "label":
                return self.label(request)
            return dict(ok=False, error=f"모르는 요청 {op!r}")
        except Exception as exc:
            return dict(ok=False, error=repr(exc))


def serve(inspector: Inspector, host: str, port: int) -> None:
    pool = ThreadPoolExecutor(max_workers=3, thread_name_prefix="inspect")

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            write_lock = threading.Lock()
            peer = self.client_address
            print(f"[검사 서버] 연결 {peer[0]}:{peer[1]}", flush=True)

            def work(request):
                reply = inspector.handle(request)
                reply["id"] = request.get("id")
                data = (json.dumps(reply, ensure_ascii=False) + "\n").encode("utf-8")
                try:
                    with write_lock:
                        self.wfile.write(data)
                        self.wfile.flush()
                except OSError:
                    pass
                if request.get("op") == "damage" and reply.get("ok"):
                    marks = " ".join(f"{m}={reply['scores'][m] / reply['thresholds'][m]:.2f}x{'!' if reply['flags'][m] else ''}"
                                     for m in reply["scores"])
                    print(f"[검사 서버] 드럼 {request.get('drum')} {reply['view']}: {marks} ({reply['ms']:.0f} ms)", flush=True)
                elif request.get("op") == "label" and reply.get("ok"):
                    seen = f"{reply.get('kind')} {reply.get('serial')} {reply.get('status')}" if reply.get("found") else "라벨 못 찾음"
                    print(f"[검사 서버] 드럼 {request.get('drum')} {request.get('shot')}: {seen} ({reply['ms']:.0f} ms)", flush=True)
                elif not reply.get("ok"):
                    print(f"[검사 서버] 오류 {request.get('op')}: {reply.get('error')}", flush=True)

            for raw in self.rfile:
                line = raw.decode("utf-8", "replace").strip()
                if not line:
                    continue
                try:
                    request = json.loads(line)
                except ValueError:
                    continue
                pool.submit(work, request)
            print(f"[검사 서버] 연결 끊김 {peer[0]}:{peer[1]}", flush=True)

    class Server(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    with Server((host, port), Handler) as server:
        print(f"INSPECTION_SERVER_READY {host}:{port} models={','.join(inspector.plan.models)} "
              f"label_reader={'yes' if inspector.reader else 'no'}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


def main():
    args = parse_args()
    inspector = Inspector(args)
    port = args.port or inspector.plan.port
    serve(inspector, args.host or inspector.plan.host, port)


if __name__ == "__main__":
    main()
