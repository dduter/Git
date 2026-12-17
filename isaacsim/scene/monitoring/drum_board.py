"""모니터의 상태: 시뮬레이터가 보낸 이벤트를 드럼별로 모으고, 브라우저에 보낼 형태로 만듭니다.

여러 스레드(시뮬레이터 연결, 다시보기, HTTP)가 함께 부르므로 상태는 모두 lock 안에서 바꿉니다.

- 레인은 라벨 판독 결과의 종류로 나눕니다: 중준위(intermediate) / 저준위(low) / 판독 실패 · 대기(unknown).
- 라벨을 여러 장 읽었으면 게이트 판정과 같은 규칙(intake_inspection.inspection.best_label)으로 하나를 고릅니다.
- 그림(찍은 영상, 이상 맵, 판독 표시, 다시 만든 라벨, 펴서 잘라 낸 라벨)은 최근 keep_drums 개 드럼 것만 메모리에 둡니다.
  검사 서버가 저장한 그림은 scene/artifacts/ 아래의 것만 읽습니다.
- 적재(pallet) · 재포장(repack) 단계는 step (판단 근거) · photo (사진) 이벤트로 드럼의 stages 에 모읍니다
  (conveyor_diverter/monitor_taps.py 가 보냄). 화면에서 내리는 드럼은 가장 오래 소식이 없던 드럼부터라, 아직 재포장 중인
  드럼은 남습니다. 팔레트 자리(yard)는 실행 하나에 하나입니다.
"""
from __future__ import annotations

import itertools
from pathlib import Path
import queue
import re
import threading
import time
from typing import Dict, List, Optional, Sequence, Tuple

from intake_inspection.inspection import best_label

from . import feed
from .label_render import KINDS, LabelRenderer, format_serial

LANES = ("intermediate", "low", "unknown")
ROUTES = ("straight", "decon", "divert")                     # intake_inspection.drum_mix 의 STRAIGHT, DECON, BYPASS
STAGES = ("pallet", "repack")                                # 적재 (ARM #1 · Forklift C), 재포장 (ARM #2 · ARM #3)
STEP_KEYS = ("ok", "title", "summary", "checks", "data", "t")
# 단계가 정한 드럼 상태 (monitor_taps 의 stage_status) -> 요약에서 세는 묶음
PALLET_ON = ("placed", "picked_up", "stored")                # 팔레트에 올라감 (교체 중 · 저장 구역 포함)
PALLET_FAILED = ("not_grasped", "dropped", "stand_in")
REPACK_PACKED = ("packed", "stand_in_packed", "lid_on", "sealed", "problem")
IMAGE_TYPES = {".jpg": "image/jpeg", ".jpeg": "image/jpeg", ".png": "image/png"}
SUBSCRIBER_QUEUE = 512
_UNSAFE = re.compile(r"[^A-Za-z0-9_-]+")


def safe_name(text) -> str:
    return _UNSAFE.sub("_", str(text or ""))[:64]


def _ratio(score, threshold) -> Optional[float]:
    try:
        return round(float(score) / max(float(threshold), 1e-12), 3)
    except (TypeError, ValueError):
        return None


class DrumBoard:
    def __init__(self, keep_drums: int = 40, renderer: Optional[LabelRenderer] = None, show_truth: bool = True,
                 allowed_roots: Sequence[Path] = (feed.ARTIFACTS,)):
        self.keep = max(1, int(keep_drums))
        self.renderer = renderer or LabelRenderer()
        self.show_truth = bool(show_truth)
        self.allowed_roots = tuple(Path(p).resolve() for p in allowed_roots)
        self._lock = threading.RLock()
        self._version = itertools.count(1)                   # 그림 주소에 붙는 번호. 실행이 바뀌어도 겹치지 않게 계속 늘어남
        self._touch_seq = itertools.count(1)                 # 드럼에 소식이 온 순서 (화면에서 내릴 드럼을 고름)
        self._subs: List[queue.Queue] = []
        self._feed = dict(source=None, connected=False, peers=0, since=None, last_event=None)
        self._live: Dict[str, Dict] = {}
        self.events = 0
        self._reset(None)

    def _reset(self, run: Optional[Dict]) -> None:
        self._run = run
        self._drums: Dict[int, Dict] = {}
        self._ledger: Dict[int, Dict] = {}                   # 실행 전체의 드럼별 요약 (그림 없이, 지우지 않음)
        self._evicted: set = set()                           # 화면에서 내린 드럼
        self._yard: Dict = dict(occupancy={}, exchanges={}, storage=[], forklift=None, updated=None)   # 팔레트 자리

    # ------------------------------------------------------------------ 이벤트 받기
    def apply(self, event: Dict, blob: Optional[bytes] = None) -> None:
        kind = event.get("type")
        with self._lock:
            self.events += 1
            self._feed["last_event"] = time.time()
            if kind == "run":
                self._on_run(event)
                return
            if kind == "live":
                self._on_live(event, blob)
                return
            handler = {"spawn": self._on_spawn, "capture": self._on_capture, "damage": self._on_damage,
                       "label": self._on_label, "verdict": self._on_verdict, "exit": self._on_exit,
                       "step": self._on_step, "photo": self._on_photo}.get(kind)
            try:
                index = int(event.get("drum"))
            except (TypeError, ValueError):
                return
            if handler is None:
                return
            if kind == "step" and isinstance(event.get("yard"), dict):
                self._on_yard(event["yard"])                     # 팔레트 자리는 드럼을 내렸어도 고침
            if index in self._evicted or (index not in self._drums and len(self._drums) >= self.keep
                                          and index < min(self._drums)):
                self._late(index, kind, event)               # 이미 화면에서 내린 드럼: 요약만 고침
                return
            drum = self._drums.get(index)
            if drum is None:
                drum = self._drums[index] = dict(index=index, created=time.time(), updated=time.time(), state="on_belt",
                                                 truth=None, captures={}, views={}, readings={}, label=None,
                                                 verdict=None, exit=None, images={}, crop_key=None, stages={})
            handler(drum, event, blob)
            drum["updated"] = time.time()
            drum["touch"] = next(self._touch_seq)
            self._ledger[index] = self._ledger_row(drum)
            dropped = self._evict()
            if index in self._drums:
                self._broadcast("drum", self._drum_json(drum))
            if dropped:
                self._broadcast("drop", dict(drums=dropped))
            self._broadcast("summary", self._summary())

    def _on_run(self, event: Dict) -> None:
        run_id = str(event.get("run_id") or "")
        if self._run is not None and run_id == str(self._run.get("run_id") or ""):
            return                                           # 다시 연결해서 같은 실행 정보를 또 받은 경우
        self._reset(dict(event))
        self._broadcast("state", self._state())

    def _on_live(self, event: Dict, blob: Optional[bytes]) -> None:
        camera = safe_name(event.get("camera"))
        if not camera or not blob:
            return
        version = next(self._version)
        self._live[camera] = dict(data=blob, version=version, sim_time=event.get("sim_time"),
                                  src_w=event.get("src_w"), src_h=event.get("src_h"))
        self._broadcast("live", self._live_json(camera))

    def _on_spawn(self, drum: Dict, event: Dict, blob) -> None:
        drum["truth"] = dict(event.get("truth") or {})

    def _on_capture(self, drum: Dict, event: Dict, blob: Optional[bytes]) -> None:
        shot = str(event.get("shot") or "")
        if not shot or not blob:
            return
        name = f"cap_{safe_name(shot)}.jpg"
        self._put_image(drum, name, blob, "image/jpeg")
        drum["captures"][shot] = dict(camera=event.get("camera"), kind=event.get("kind"), image=name,
                                      src_size=(event.get("src_w"), event.get("src_h")),
                                      sim_time=event.get("sim_time"), upstream=event.get("upstream"))
        if event.get("kind") == "damage":
            view = drum["views"].setdefault(shot, {})
            view["camera"] = view.get("camera") or event.get("camera")
            view["capture"] = name
        elif shot in drum["readings"]:
            self._refresh_label(drum)                        # 판독 답이 영상보다 먼저 온 경우
        self._touch(drum)

    def _on_damage(self, drum: Dict, event: Dict, blob) -> None:
        name = str(event.get("view") or "")
        if not name:
            return
        view = drum["views"].setdefault(name, {})
        scores, limits, flags = event.get("scores") or {}, event.get("thresholds") or {}, event.get("flags") or {}
        ratios = {m: r for m in scores if (r := _ratio(scores[m], limits.get(m))) is not None}
        view.update(done=True, models=ratios, ratio=max(ratios.values()) if ratios else None,
                    flag=any(bool(v) for v in flags.values()) if flags else None, ms=event.get("ms"),
                    error=None if event.get("ok") else (event.get("error") or "판정하지 못함"))
        shape = event.get("shape")
        if isinstance(shape, dict):
            view.update(shape_ratio=_ratio(shape.get("score"), shape.get("threshold")), shape_flag=bool(shape.get("flag")))
        # 이상 맵: ROS 2 카메라 노드는 그림을 메시지에 실어 보내고 (blob, JPEG), 검사 서버는 영상 옆에 저장한 파일 경로를 줌
        found = (blob, "image/jpeg", ".jpg") if blob else self._read_artifact(event.get("map"))
        if found is not None:
            data, mime, ext = found
            view["map"] = self._put_image(drum, f"map_{safe_name(name)}{ext}", data, mime)
        self._touch(drum)

    def _on_label(self, drum: Dict, event: Dict, blob) -> None:
        shot = str(event.get("shot") or "")
        if not shot:
            return
        reading = {k: event.get(k) for k in ("ok", "found", "status", "kind", "serial", "note", "quad", "label_px", "error")}
        reading["shot"] = shot
        found = (blob, "image/jpeg", ".jpg") if blob else self._read_artifact(event.get("read"))   # 판독 표시 그림 (위와 같음)
        if found is not None:
            data, mime, ext = found
            reading["read"] = self._put_image(drum, f"read_{safe_name(shot)}{ext}", data, mime)
        drum["readings"][shot] = reading
        self._refresh_label(drum)
        self._touch(drum)

    def _on_verdict(self, drum: Dict, event: Dict, blob) -> None:
        keys = ("route", "reasons", "damaged", "contaminated", "hits", "stain_hits", "dose_measured_msvh",
                "dose_limit_msvh", "label_status", "source")
        drum["verdict"] = {k: event.get(k) for k in keys if k in event}
        if drum["state"] != "done":
            drum["state"] = "judged"

    def _on_exit(self, drum: Dict, event: Dict, blob) -> None:
        drum["exit"] = dict(route=event.get("exit_route"), lost=event.get("lost"), ok=event.get("ok"))
        drum["state"] = "done"

    # ------------------------------------------------------------------ 적재 · 재포장 단계 (monitor_taps.py)
    @staticmethod
    def _stage(drum: Dict, stage: str) -> Dict:
        return drum["stages"].setdefault(stage, dict(steps={}, photos={}, status=None, grade=None, updated=None))

    def _on_step(self, drum: Dict, event: Dict, blob) -> None:
        stage, name = str(event.get("stage") or ""), str(event.get("step") or "")
        if stage not in STAGES or not name:
            return
        st = self._stage(drum, stage)
        st["steps"][name] = {k: event.get(k) for k in STEP_KEYS}        # 같은 단계를 다시 받으면 (다시 찍음 · 다시 시도) 바꿈
        st["updated"] = time.time()
        if event.get("stage_status"):
            st["status"] = str(event["stage_status"])
        data = event.get("data")
        if stage == "pallet" and isinstance(data, dict) and data.get("grade"):
            st["grade"] = str(data["grade"])

    def _on_photo(self, drum: Dict, event: Dict, blob: Optional[bytes]) -> None:
        stage, name = str(event.get("stage") or ""), str(event.get("name") or "")
        if stage not in STAGES or not name or not blob:
            return
        st = self._stage(drum, stage)
        image = self._put_image(drum, f"{stage}_{safe_name(name)}.jpg", blob, "image/jpeg")
        st["photos"][name] = dict(image=image, step=event.get("step"), caption=event.get("caption"),
                                  camera=event.get("camera"), t=event.get("t"))
        st["updated"] = time.time()

    def _on_yard(self, yard: Dict) -> None:
        keep = ("occupancy", "exchanges", "storage", "forklift", "slots")
        self._yard.update({k: yard[k] for k in keep if k in yard}, updated=time.time())
        self._broadcast("yard", dict(self._yard))

    def _late(self, index: int, kind: str, event: Dict) -> None:
        row = self._ledger.get(index)
        if row is None:
            return
        if kind == "verdict":
            row.update(route=event.get("route"), damaged=event.get("damaged"), contaminated=event.get("contaminated"))
        elif kind == "exit":
            row["exit"] = event.get("exit_route")
        elif kind == "step" and event.get("stage") in STAGES and event.get("stage_status"):
            row[event["stage"]] = str(event["stage_status"])
            if event["stage"] == "pallet" and isinstance(event.get("data"), dict) and event["data"].get("grade"):
                row["pallet_grade"] = event["data"]["grade"]
        else:
            return
        self._broadcast("summary", self._summary())

    @staticmethod
    def _touch(drum: Dict) -> None:
        if drum["state"] == "on_belt":
            drum["state"] = "inspecting"

    # ------------------------------------------------------------------ 라벨
    def _refresh_label(self, drum: Dict) -> None:
        readings = list(drum["readings"].values())
        best = best_label(readings)
        if best is None:
            drum["label"] = dict(found=False, tries=len(readings), status=None, kind=None, serial=None, serial_text=None,
                                 note=next((r.get("note") or r.get("error") for r in readings if r.get("note") or r.get("error")), None),
                                 shot=None, read=next((r.get("read") for r in readings if r.get("read")), None),
                                 recon=None, crop=None)
            self._drop_image(drum, "label_recon.png")
            self._drop_image(drum, "label_crop.jpg")
            drum["crop_key"] = None
            return
        previous = drum["label"] or {}
        label = dict(found=True, tries=len(readings), shot=best["shot"], kind=best.get("kind"), serial=best.get("serial"),
                     serial_text=format_serial(best.get("serial")), status=best.get("status"), note=best.get("note"),
                     label_px=best.get("label_px"), read=best.get("read"), recon=previous.get("recon"),
                     crop=previous.get("crop"))
        if (label["kind"], label["serial"]) != (previous.get("kind"), previous.get("serial")) or not previous.get("recon"):
            png = self.renderer.reconstruct(label["kind"], label["serial"])
            label["recon"] = None if png is None else self._put_image(drum, "label_recon.png", png, "image/png")
            if png is None:
                self._drop_image(drum, "label_recon.png")
        quad, capture = best.get("quad"), drum["captures"].get(best["shot"])
        key = None if not quad or capture is None else (best["shot"], str(quad), capture["image"])
        if key != drum["crop_key"]:
            drum["crop_key"] = key
            label["crop"] = None
            self._drop_image(drum, "label_crop.jpg")
            if key is not None:
                data = drum["images"][capture["image"]][0]
                flat = self.renderer.rectify(data, quad, capture["src_size"])
                if flat is not None:
                    label["crop"] = self._put_image(drum, "label_crop.jpg", flat, "image/jpeg")
        drum["label"] = label

    # ------------------------------------------------------------------ 그림
    def _put_image(self, drum: Dict, name: str, data: bytes, mime: str) -> str:
        drum["images"][name] = (data, mime, next(self._version))
        return name

    @staticmethod
    def _drop_image(drum: Dict, name: str) -> None:
        drum["images"].pop(name, None)

    def _read_artifact(self, path) -> Optional[Tuple[bytes, str, str]]:
        """검사 서버가 저장한 그림을 읽습니다. scene/artifacts/ 밖의 파일이나 그림이 아닌 파일은 읽지 않습니다."""
        if not path:
            return None
        try:
            p = Path(path).resolve()
        except (OSError, ValueError):
            return None
        ext = p.suffix.lower()
        if ext not in IMAGE_TYPES or not any(p.is_relative_to(root) for root in self.allowed_roots):
            return None
        try:
            if p.stat().st_size > feed.MAX_BLOB:
                return None
            return p.read_bytes(), IMAGE_TYPES[ext], ext
        except OSError:
            return None

    def image(self, index: int, name: str) -> Optional[Tuple[bytes, str]]:
        with self._lock:
            drum = self._drums.get(index)
            entry = None if drum is None else drum["images"].get(name)
            return None if entry is None else (entry[0], entry[1])

    def live_frame(self, camera: str) -> Optional[bytes]:
        with self._lock:
            frame = self._live.get(camera)
            if frame is not None:
                return frame["data"]
            # 실시간 스트림이 비어 있으면 해당 카메라의 가장 최근 검사 촬영(또는 히트맵) 사진으로 대체
            for drum in reversed(list(self._drums.values())):
                best_img = None
                for shot, cap in drum["captures"].items():
                    cap_cam = str(cap.get("camera") or "")
                    if cap_cam == camera or shot.startswith(f"{camera}_"):
                        if cap.get("image"):
                            best_img = cap.get("image")
                if best_img is None:
                    for shot, view in drum["views"].items():
                        view_cam = str(view.get("camera") or "")
                        if view_cam == camera or shot.startswith(f"{camera}_"):
                            img_name = view.get("capture") or view.get("map")
                            if img_name:
                                best_img = img_name
                if best_img is None:
                    for shot, reading in drum["readings"].items():
                        if shot.startswith(f"{camera}_") and reading.get("read"):
                            best_img = reading["read"]
                if best_img is not None:
                    entry = drum["images"].get(best_img)
                    if entry is not None:
                        return entry[0]
            return None

    def _url(self, drum: Dict, name: Optional[str]) -> Optional[str]:
        entry = drum["images"].get(name) if name else None
        return None if entry is None else f"/img/{drum['index']}/{name}?v={entry[2]}"

    def _live_json(self, camera: str) -> Dict:
        frame = self._live[camera]
        return dict(camera=camera, url=f"/live/{camera}.jpg?v={frame['version']}", sim_time=frame["sim_time"],
                    src_w=frame["src_w"], src_h=frame["src_h"])

    # ------------------------------------------------------------------ 화면에 보낼 형태
    def _plan(self, key: str) -> List[Dict]:
        items = []
        for item in (self._run or {}).get(key) or []:
            if isinstance(item, dict) and item.get("name"):
                items.append(dict(name=str(item["name"]), camera=item.get("camera"), upstream=item.get("upstream")))
            elif isinstance(item, str):
                items.append(dict(name=item, camera=None, upstream=None))
        return items

    @staticmethod
    def _lane(drum: Dict) -> str:
        label = drum["label"] or {}
        return label["kind"] if label.get("found") and label.get("kind") in KINDS else "unknown"

    @staticmethod
    def _flags(drum: Dict) -> List[bool]:
        out = []
        for view in drum["views"].values():
            for key in ("flag", "shape_flag"):
                if view.get(key) is not None:
                    out.append(bool(view[key]))
        return out

    def _ledger_row(self, drum: Dict) -> Dict:
        label, verdict, flags = drum["label"], drum["verdict"] or {}, self._flags(drum)
        status = None if label is None else (label["status"] if label["found"] else "NOT_FOUND")
        stages = drum.get("stages") or {}
        return dict(lane=self._lane(drum), label_status=status, flagged=any(flags) if flags else None,
                    route=verdict.get("route"), damaged=verdict.get("damaged"), contaminated=verdict.get("contaminated"),
                    exit=(drum["exit"] or {}).get("route"), pallet=(stages.get("pallet") or {}).get("status"),
                    pallet_grade=(stages.get("pallet") or {}).get("grade"), repack=(stages.get("repack") or {}).get("status"))

    def _summary(self) -> Dict:
        rows = list(self._ledger.values())

        def damaged(r):
            return r["damaged"] is True or (r["damaged"] is None and r["flagged"] is True)

        return dict(drums=len(rows), lanes={lane: sum(r["lane"] == lane for r in rows) for lane in LANES},
                    routes={route: sum(r["route"] == route for r in rows) for route in ROUTES},
                    damaged=sum(damaged(r) for r in rows), contaminated=sum(r["contaminated"] is True for r in rows),
                    label_pass=sum(r["label_status"] == "PASS" for r in rows),
                    label_other=sum(r["label_status"] not in (None, "PASS") for r in rows),
                    judged=sum(r["route"] is not None for r in rows), done=sum(r["exit"] is not None for r in rows),
                    pallet=dict(on=sum(r.get("pallet") in PALLET_ON for r in rows),
                                stored=sum(r.get("pallet") == "stored" for r in rows),
                                failed=sum(r.get("pallet") in PALLET_FAILED for r in rows),
                                working=sum(r.get("pallet") == "picking" for r in rows),
                                grades={g: sum(r.get("pallet") in PALLET_ON and r.get("pallet_grade") == g for r in rows)
                                        for g in ("A", "B")}),
                    repack=dict(arrived=sum(r.get("repack") is not None for r in rows),
                                packed=sum(r.get("repack") in REPACK_PACKED for r in rows),
                                stand_in=sum(r.get("repack") == "stand_in_packed" for r in rows),
                                sealed=sum(r.get("repack") == "sealed" for r in rows),
                                problem=sum(r.get("repack") == "problem" for r in rows)))

    def _drum_json(self, drum: Dict) -> Dict:
        planned = {v["name"]: v for v in self._plan("views")}
        names = list(planned) + [n for n in drum["views"] if n not in planned]
        views = []
        for name in names:
            v, plan = drum["views"].get(name, {}), planned.get(name, {})
            capture = drum["captures"].get(name, {})
            views.append(dict(name=name, camera=v.get("camera") or plan.get("camera") or capture.get("camera"),
                              upstream=plan.get("upstream") if plan.get("upstream") is not None else capture.get("upstream"),
                              capture=self._url(drum, v.get("capture")), map=self._url(drum, v.get("map")),
                              done=bool(v.get("done")), ratio=v.get("ratio"), models=v.get("models") or {},
                              flag=v.get("flag"), shape_ratio=v.get("shape_ratio"), shape_flag=v.get("shape_flag"),
                              ms=v.get("ms"), error=v.get("error")))
        label = drum["label"]
        if label is not None:
            label = dict(label, read=self._url(drum, label.get("read")), recon=self._url(drum, label.get("recon")),
                         crop=self._url(drum, label.get("crop")))
        flags = self._flags(drum)
        ratios = [v["ratio"] for v in views if v["ratio"] is not None]
        shape_ratios = [v["shape_ratio"] for v in views if v["shape_ratio"] is not None]    # 형상 채널 (파손을 정함)
        readings = [dict(shot=r["shot"], found=bool(r.get("found")), status=r.get("status"), kind=r.get("kind"))
                    for r in drum["readings"].values()]
        return dict(drum=drum["index"], state=drum["state"], lane=self._lane(drum), created=drum["created"],
                    updated=drum["updated"], truth=drum["truth"] if self.show_truth else None, views=views, label=label,
                    readings=readings, verdict=drum["verdict"], exit=drum["exit"],
                    flagged=any(flags) if flags else None, max_ratio=max(ratios) if ratios else None,
                    max_shape_ratio=max(shape_ratios) if shape_ratios else None,
                    has_data=bool(drum["captures"] or drum["views"] or drum["readings"]),
                    stages=self._stages_json(drum))

    def _stages_json(self, drum: Dict) -> Dict:
        out = {}
        for stage, st in (drum.get("stages") or {}).items():
            photos = [dict(name=name, url=self._url(drum, p["image"]), step=p.get("step"), caption=p.get("caption"),
                           camera=p.get("camera"), t=p.get("t")) for name, p in st["photos"].items()]
            photos = [p for p in photos if p["url"]]
            steps = [dict(entry, name=name, photos=[p for p in photos if p["step"] == name]) for name, entry in st["steps"].items()]
            loose = [p for p in photos if p["step"] not in st["steps"]]          # 단계보다 먼저 온 사진
            out[stage] = dict(status=st["status"], grade=st.get("grade"), updated=st["updated"], steps=steps, photos=loose)
        return out

    def _run_json(self) -> Optional[Dict]:
        if self._run is None:
            return None
        keep = ("run_id", "source", "seed", "interval_sec", "models", "started", "note")
        return dict({k: self._run.get(k) for k in keep if k in self._run}, views=self._plan("views"),
                    label_shots=self._plan("label_shots"))

    def _state(self) -> Dict:
        return dict(run=self._run_json(), feed=dict(self._feed), summary=self._summary(), lanes=list(LANES), yard=dict(self._yard),
                    drums=[self._drum_json(d) for _, d in sorted(self._drums.items(), reverse=True)],
                    live=[self._live_json(c) for c in sorted(self._live)], renderer_error=self.renderer.error)

    def state(self) -> Dict:
        with self._lock:
            return self._state()

    def _evict(self) -> List[int]:
        """가장 오래 소식이 없던 드럼부터 내립니다 (아직 적재 · 재포장 중인 드럼은 소식이 와서 남음)."""
        extra = len(self._drums) - self.keep
        if extra <= 0:
            return []
        dropped = sorted(self._drums, key=lambda i: (self._drums[i].get("touch", 0), i))[:extra]
        for index in dropped:
            del self._drums[index]
            self._evicted.add(index)
        return sorted(dropped)

    # ------------------------------------------------------------------ 연결 상태
    def set_source(self, source: str) -> None:
        with self._lock:
            self._feed["source"] = source
            self._broadcast("feed", dict(self._feed))

    def feed_connected(self) -> None:
        with self._lock:
            self._feed.update(peers=self._feed["peers"] + 1, connected=True, since=time.time())
            self._broadcast("feed", dict(self._feed))

    def feed_disconnected(self) -> None:
        with self._lock:
            peers = max(0, self._feed["peers"] - 1)
            self._feed.update(peers=peers, connected=peers > 0)
            self._broadcast("feed", dict(self._feed))

    # ------------------------------------------------------------------ 브라우저 구독 (SSE)
    def subscribe(self) -> Tuple[queue.Queue, Dict]:
        """구독 큐와 그 순간의 전체 상태. 이후 바뀌는 것은 큐로 옵니다: (이름, 내용), 끊으라는 뜻이면 (None, None)."""
        q: queue.Queue = queue.Queue(SUBSCRIBER_QUEUE)
        with self._lock:
            self._subs.append(q)
            return q, self._state()

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)

    @staticmethod
    def _hang_up(q: queue.Queue) -> None:
        while True:
            try:
                q.get_nowait()
            except queue.Empty:
                break
        try:
            q.put_nowait((None, None))
        except queue.Full:
            pass

    def _broadcast(self, name: str, payload: Dict) -> None:
        for q in list(self._subs):
            try:
                q.put_nowait((name, payload))
            except queue.Full:                               # 따라오지 못하는 브라우저: 끊으면 다시 연결해 전체 상태를 받습니다
                self._subs.remove(q)
                self._hang_up(q)

    def close_subscribers(self) -> None:
        with self._lock:
            subs, self._subs = self._subs, []
        for q in subs:
            self._hang_up(q)
