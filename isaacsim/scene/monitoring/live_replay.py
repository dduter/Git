"""지난 실행의 기록(scene/artifacts/intake_inspection/live/)을 시뮬레이터가 보내듯 다시 흘려 보냅니다.

Isaac Sim 없이 모니터 화면을 확인할 때 씁니다. 반입 라인이 저장한 영상(<장면>.png), 검사 서버가 그린 그림
(<장면>_map.jpg, <샷>_read.jpg)과 드럼별 결과(results.jsonl)로 시뮬레이터가 보냈을 이벤트를 다시 만듭니다.

    python3 isaacsim/scene/monitoring/monitor_server.py --replay      # 모니터 안에서 다시보기
    python3 isaacsim/scene/monitoring/live_replay.py --via-feed       # 시뮬레이터처럼 feed 포트로 보내기 (떠 있는 모니터에)

기록에 없어서 다시 만들지 못하는 것:
  - 모델 점수의 원래 값: 임계값 대비 배율만 남아 있어 임계값을 1 로 둡니다.
  - 라벨을 찾은 위치(quad): 그래서 "펴서 맞춘 검출 라벨" 대신 판독 표시 그림(<샷>_read.jpg)을 보여 줍니다.
  - 가장 잘 읽힌 샷이 아닌 다른 라벨 샷의 판독 결과, 선량, 경로를 정한 이유.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import sys
import threading
import time
from typing import Callable, Dict, Iterator, List, Optional, Tuple

if __package__ in (None, ""):                                # 스크립트로 실행: scene 폴더를 import 경로에 넣습니다
    _SCENE = Path(__file__).resolve().parents[1]
    if str(_SCENE) not in sys.path:
        sys.path.insert(0, str(_SCENE))

import numpy as np
from PIL import Image

from monitoring import feed

DRUM_DIR = re.compile(r"^drum_(\d{4,})$")
Send = Callable[[Dict, Optional[np.ndarray]], None]


def load_plan_items() -> Tuple[List[Dict], List[Dict]]:
    """검사 계획(intake_inspection/config/inspection.yaml)의 외형 장면 · 라벨 샷 (이름, 카메라, 위치)."""
    try:
        from intake_inspection import inspection as ins

        plan = ins.load_plan()
    except Exception:
        return [], []
    views = [dict(name=v.name, camera=v.camera, upstream=round(v.upstream, 3)) for v in plan.views]
    shots = [dict(name=s.name, camera=s.camera, upstream=round(s.upstream, 3)) for s in plan.label_shots]
    return views, shots


def _guess_items(folders: List[Path]) -> Tuple[List[Dict], List[Dict]]:
    """계획을 읽지 못하면 파일 이름에서 장면을 짐작합니다 (gate_115.png -> gate, 1.15 m)."""
    views, shots = {}, {}
    for folder in folders:
        for png in folder.glob("*.png"):
            m = re.match(r"^([a-z]+)_(m?)(\d{3})$", png.stem)
            if not m:
                continue
            upstream = (-1 if m.group(2) else 1) * int(m.group(3)) / 100.0
            item = dict(name=png.stem, camera=None if m.group(1) == "label" else m.group(1), upstream=upstream)
            (shots if m.group(1) == "label" else views)[png.stem] = item
    order = lambda items: sorted(items.values(), key=lambda i: -i["upstream"])  # noqa: E731
    return order(views), order(shots)


def _merge(found: List[Dict], planned: List[Dict]) -> List[Dict]:
    """기록에 있는 장면만, 지금 계획에 같은 이름이 있으면 그 정보(카메라 · 위치)로. 찍는 위치 설정이 바뀐 뒤의 옛 기록도 그대로 봅니다."""
    by_name = {p["name"]: p for p in planned}
    default_camera = next((p["camera"] for p in planned if p.get("camera")), None)
    return [dict(by_name.get(f["name"]) or dict(f, camera=f["camera"] or default_camera)) for f in found]


def _results(live_dir: Path) -> Dict[int, Dict]:
    rows = {}
    path = live_dir / "results.jsonl"
    if path.is_file():
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                row = json.loads(line)
                rows[int(row["drum"])] = row
            except (ValueError, KeyError, TypeError):
                continue
    return rows


def _rgb(path: Path) -> Optional[np.ndarray]:
    try:
        with Image.open(path) as image:
            return np.asarray(image.convert("RGB"))
    except OSError:
        return None


def drum_folders(live_dir: Path) -> List[Tuple[int, Path]]:
    found = []
    for child in live_dir.iterdir() if live_dir.is_dir() else []:
        m = DRUM_DIR.match(child.name)
        if child.is_dir() and m:
            found.append((int(m.group(1)), child))
    return sorted(found)


def run_event(live_dir: Path, views: List[Dict], shots: List[Dict]) -> Dict:
    stamp = (live_dir / "results.jsonl").stat().st_mtime if (live_dir / "results.jsonl").is_file() else time.time()
    return dict(type="run", run_id=f"replay-{live_dir}-{stamp:.0f}", source="replay", started=stamp,
                views=views, label_shots=shots, note=f"다시보기: {live_dir}")


def drum_events(index: int, folder: Path, row: Optional[Dict], views: List[Dict],
                shots: List[Dict]) -> Iterator[Tuple[Dict, Optional[np.ndarray]]]:
    """드럼 하나의 이벤트를 시뮬레이터가 보내는 순서(멀리서 찍은 장면부터)대로."""
    row = row or {}
    truth = {k[len("truth_"):]: v for k, v in row.items() if k.startswith("truth_")}
    yield dict(type="spawn", drum=index, truth=truth), None
    view_names = {v["name"] for v in views}
    label = row.get("label") or None
    for item in sorted(views + shots, key=lambda i: -(i["upstream"] or 0.0)):
        name = item["name"]
        png = folder / f"{name}.png"
        rgb = _rgb(png) if png.is_file() else None
        if rgb is None:
            continue
        kind = "damage" if name in view_names else "label"
        camera = item["camera"] or "gate"
        yield dict(type="capture", drum=index, shot=name, kind=kind, camera=camera, upstream=item["upstream"]), rgb
        if kind == "damage":
            ratios = (row.get("score_ratio") or {}).get(name)
            if ratios is None:
                continue
            shape_ratio = (row.get("shape_ratio") or {}).get(name)
            shape = None if shape_ratio is None else dict(score=shape_ratio, threshold=1.0, flag=shape_ratio > 1.0)
            map_path = folder / f"{name}_map.jpg"
            yield dict(type="damage", drum=index, view=name, ok=True, scores=dict(ratios),
                       thresholds={m: 1.0 for m in ratios}, flags={m: r > 1.0 for m, r in ratios.items()}, shape=shape,
                       map=str(map_path) if map_path.is_file() else None), None
        else:
            read_path = folder / f"{name}_read.jpg"
            read = str(read_path) if read_path.is_file() else None
            if label and label.get("shot") == name:
                yield dict(type="label", drum=index, shot=name, ok=True, found=True, status=label.get("status"),
                           kind=label.get("kind"), serial=label.get("serial"), note=label.get("note"), quad=None,
                           read=read), None
            elif not label and row:
                yield dict(type="label", drum=index, shot=name, ok=True, found=False, read=read), None
    if row.get("route"):
        yield dict(type="verdict", drum=index, route=row["route"], damaged=row.get("damaged"),
                   contaminated=row.get("contaminated"), hits=row.get("hits") or [],
                   label_status=(label or {}).get("status"), source="replay"), None
    if "exit" in row:
        yield dict(type="exit", drum=index, exit_route=row.get("exit"), lost=row.get("lost"),
                   ok=row.get("exit") == row.get("route")), None


def replay(send: Send, live_dir: Path = feed.LIVE_DIR, *, step_sec: float = 0.25, drum_sec: float = 1.5,
           loop: bool = False, stop: Optional[threading.Event] = None, views=None, shots=None) -> int:
    """기록을 send(event, rgb) 로 흘려 보냅니다. 보낸 드럼 수를 돌려줍니다."""
    stop = stop or threading.Event()
    live_dir = Path(live_dir)
    folders = drum_folders(live_dir)
    if not folders:
        raise FileNotFoundError(f"다시 볼 기록이 없습니다: {live_dir} (반입 라인을 모델과 함께 돌리면 생깁니다)")
    if views is None or shots is None:
        views, shots = load_plan_items()
    found_views, found_shots = _guess_items([f for _, f in folders])
    views, shots = _merge(found_views, views), _merge(found_shots, shots)
    rows = _results(live_dir)
    sent = 0
    while not stop.is_set():
        send(run_event(live_dir, views, shots), None)
        for index, folder in folders:
            for event, rgb in drum_events(index, folder, rows.get(index), views, shots):
                if stop.wait(step_sec if event["type"] != "spawn" else 0.0):
                    return sent
                send(event, rgb)
            sent += 1
            if stop.wait(drum_sec):
                return sent
        if not loop:
            break
    return sent


class BoardSink:
    """다시보기 -> 같은 프로세스의 DrumBoard (시뮬레이터가 보낼 때와 같게 JPEG 로 줄여서)."""

    def __init__(self, board, quality: int = 85, live_width: int = 640):
        self.board, self.quality, self.live_width = board, quality, live_width

    def __call__(self, event: Dict, rgb: Optional[np.ndarray]) -> None:
        width = self.live_width if event["type"] == "live" else None
        event, blob = feed.pack_image(event, rgb, self.quality, width)
        self.board.apply(event, blob)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dir", type=Path, default=feed.LIVE_DIR, help="기록 폴더 (기본: scene/artifacts/intake_inspection/live)")
    ap.add_argument("--via-feed", action="store_true", help="떠 있는 모니터의 feed 포트로 보냅니다 (시뮬레이터 흉내)")
    ap.add_argument("--step-sec", type=float, default=0.25, help="이벤트 사이 간격 (초)")
    ap.add_argument("--drum-sec", type=float, default=1.5, help="드럼 사이 간격 (초)")
    ap.add_argument("--loop", action="store_true", help="끝나면 처음부터 다시")
    args = ap.parse_args(argv)
    if not args.via_feed:
        ap.error("모니터 안에서 다시 보려면 monitor_server.py --replay 를 쓰세요. 여기서는 --via-feed 로 보냅니다.")
    from monitoring.sim_publisher import open_publisher

    pub = open_publisher()
    if pub is None:
        print("monitoring.yaml 의 feed.enabled 또는 INTAKE_MONITOR 로 꺼져 있습니다", file=sys.stderr)
        return 2
    deadline = time.monotonic() + 3.0
    while not pub.connected and time.monotonic() < deadline:
        time.sleep(0.1)
    if not pub.connected:
        print(f"모니터 서버에 연결하지 못했습니다 ({pub.host}:{pub.port}). monitor_server.py 를 먼저 띄우세요.", file=sys.stderr)
        pub.close()
        return 1
    try:
        count = replay(pub.send, args.dir, step_sec=args.step_sec, drum_sec=args.drum_sec, loop=args.loop)
    except KeyboardInterrupt:
        count = -1
    pub.close(timeout=5.0)
    print(f"MONITOR_REPLAY_DONE drums={count} sent={pub.sent} dropped={pub.dropped}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
