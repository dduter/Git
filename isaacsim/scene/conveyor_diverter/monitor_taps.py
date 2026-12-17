"""검사 모니터의 적재 · 재포장 탭: ARM #1 · Forklift C · ARM #2 · ARM #3 의 결과를 드럼별 판단 근거와 사진으로 보냅니다.

Isaac Sim 파이썬에서 씁니다 (line_runtime 이 모니터가 켜져 있고 팔레타이저나 재포장 셀이 있으면 만듦). 실행부의 기록
(records)과 상단 카메라 기록을 프레임마다 읽기만 하고 제어에는 끼어들지 않습니다. 이 파일은 omni · pxr 를 import 하지
않습니다 (팔레트 위 카메라만 pallet_camera.py 에서).

    taps = StageTaps(monitor, palletizer=..., repack=..., stage=stage)
    taps.update(time, active)       # 화면 프레임마다 (active: line_runtime 의 라인 위 드럼)
    taps.close()

보내는 단계 (monitoring/sim_publisher.py 의 step · photo, 모니터 README 의 "적재 · 재포장 단계"):

  적재 (pallet)    grade      라벨 판독 종류 -> 등급 -> Load A / B 와 자리 (ARM #1 이 집기 시작할 때)
                   palletize  시험 들기, 놓은 자리 · 높이 오차, 기울기 (palletizer.records) + 팔레트 위 카메라 사진
                   exchange   Forklift C 가 팔레트째 들고 저장 구역 칸에 내려놓음 (forklift_cell.records), 또는 대역 반출
  재포장 (repack)  stand      받침 위 상단 카메라: 윗 테두리 원 맞춤, 기울기, 상한 테두리 -> 공구 회전, 발자국 -> 안벽과 틈
                   overpack   적재 지점 위 상단 카메라: 오버팩 입구 중심, 암나사 구멍 방위 (허프 원 검출)
                   pack       ARM #2 가 오버팩에 넣은 결과 (OverpackCell.records) 또는 대역이 넣음
                   lid_view   덮개 받침 위 카메라: 맨 위 덮개의 볼트 머리 방위
                   lid_turn   구멍 방위 · 볼트 방위로 덮개를 돌릴 각
                   lid        덮개를 덮은 결과 (LidSealer.records)
                   bolt_view  ARM #3 손목 카메라: 볼트 머리 허프 원 검출 -> 조일 좌표
                   bolts      볼트별 토크 감지 정지 · 체결 판정 (LidSealer.records)

오버팩 쪽 사진 · 단계(overpack, lid_view, bolt_view)는 오버팩 번호로 생기므로, 드럼을 넣어 번호가 이어지면 그 드럼에 붙입니다.
"""
from __future__ import annotations

from collections import deque
import sys
from typing import Callable, Deque, Dict, List, Optional, Tuple

KIND = {"intermediate": "중준위", "low": "저준위"}
GRADE_OF_LABEL = {"low": "A", "intermediate": "B"}         # palletizer.GRADE_OF_LABEL 과 같음
GRADES = ("A", "B")
SLOTS = 4
PLACE_TILT_DEG = 3.0                                       # palletizer._watch 의 놓은 기울기 한도
PLACE_HEIGHT_M = 0.03                                      # palletizer._watch 의 놓은 높이 한도
STAND, LOAD, LID, BOLTS = "stand", "overpack", "lid", "bolts"   # RepackCamera._log 의 kind (bolts = lid_seal_runtime.BOLT_VIEW)
MAX_WAIT = 64


def _num(value, digits: int = 0, unit: str = "", sign: bool = False) -> str:
    if value is None:
        return "–"
    try:
        v = float(value)
    except (TypeError, ValueError):
        return str(value)
    text = f"{v:+.{digits}f}" if sign else f"{v:.{digits}f}"
    return f"{text} {unit}".rstrip()


def _mm(meters, digits: int = 0, sign: bool = False) -> str:
    return "–" if meters is None else _num(float(meters) * 1000.0, digits, "mm", sign)


def _check(name: str, value, limit: Optional[str] = None, ok: Optional[bool] = None, note: Optional[str] = None) -> Dict:
    """판단 근거 한 줄: 무엇을 (name) 얼마로 재서 (value) 어떤 기준에 (limit) 맞았는지 (ok: True / False / None = 참고)."""
    return dict(name=name, value=value, limit=limit, ok=None if ok is None else bool(ok), note=note)


class StageTaps:
    def __init__(self, monitor, *, palletizer=None, repack=None, stage=None, notify: Optional[Callable[[str], None]] = None):
        self.monitor = monitor
        self.pz = palletizer
        self.cell = None if repack is None else getattr(repack, "cell", None)      # OverpackCell (ARM #2)
        self.sealer = None if self.cell is None else getattr(self.cell, "sealer", None)  # LidSealer (덮개 · ARM #3)
        self.eye = None if self.cell is None else getattr(self.cell, "eye", None)        # RepackCamera (상단 · 손목 카메라)
        self.notify = notify or (lambda text: None)
        self.errors: List[str] = []
        self.sent = 0
        self._seen = dict(pallet=0, fork=0, pack=0, seal=0)
        self._drums: Dict[int, Dict] = {}                 # 드럼 -> 판독 종류 · 투입 정보의 등급
        self._job: Optional[int] = None                   # 시작을 알린 ARM #1 작업의 드럼
        self._occupancy: Dict[str, Dict[int, int]] = {g: {} for g in GRADES}     # 등급 -> {자리: 드럼}
        self._book_exchanges = dict(getattr(getattr(palletizer, "book", None), "exchanges", None) or {})
        self._lifted: Dict[str, List[int]] = {}          # Forklift C 가 들고 가는 팔레트의 드럼
        self._storage: List[Dict] = []
        self._unit_drum: Dict[int, int] = {}
        self._unit_wait: Dict[int, List[Tuple]] = {}      # 드럼이 아직 없는 오버팩의 단계 · 사진
        self._stand_in: set = set()
        self._turns: Dict[int, int] = {}
        self._shots: Deque[Tuple[Dict, object]] = deque()
        self.camera = None
        if self.eye is not None and hasattr(self.eye, "on_shot"):
            self.eye.on_shot = self._on_shot
        if self.pz is not None and stage is not None:
            self._open_camera(stage)

    # ------------------------------------------------------------------ 준비
    def _open_camera(self, stage) -> None:
        try:
            cell = getattr(self.pz, "cell", None)
            centers = dict(cell.dock_xy) if cell is not None else None
            if centers is None:
                from .forklift_cell import load_facility

                zones = load_facility()["pallet_zones"]
                centers = {g: tuple(float(v) for v in zones[f"load_{g.lower()}"]["center_xy"]) for g in GRADES}
            from .pallet_camera import PalletCamera

            self.camera = PalletCamera(stage, centers, float(self.pz.spec.deck_top_z))
        except Exception as exc:                                # 사진 없이 판단 근거만 보냄
            self._error(f"팔레트 위 카메라 생략: {exc!r}")

    def _error(self, text: str) -> None:
        if len(self.errors) < 20:
            self.errors.append(text)

    def _on_shot(self, entry: Dict, rgb) -> None:
        """RepackCamera._log 에서 부릅니다 (찍을 때마다). 처리는 update 에서."""
        self._shots.append((dict(entry), rgb))

    # ------------------------------------------------------------------ 보내기
    def _step(self, drum: int, stage: str, step: str, time: float, **fields) -> None:
        try:
            self.monitor.step(int(drum), stage, step, t=round(float(time), 2), **fields)
            self.sent += 1
        except Exception as exc:
            self._error(f"step {stage}/{step}: {exc!r}")

    def _photo(self, drum: int, stage: str, name: str, rgb, time: float, **fields) -> None:
        if rgb is None:
            return
        try:
            self.monitor.photo(int(drum), stage, name, rgb, t=round(float(time), 2), **fields)
            self.sent += 1
        except Exception as exc:
            self._error(f"photo {stage}/{name}: {exc!r}")

    def _yard(self) -> Dict:
        fork = getattr(self.pz, "cell", None)
        return dict(occupancy={g: {str(s): i for s, i in sorted(self._occupancy[g].items())} for g in GRADES},
                    exchanges=dict(fork.exchanges) if fork is not None else dict(self._book_exchanges),
                    storage=self._storage[-12:], forklift=fork is not None, slots=SLOTS)

    # ------------------------------------------------------------------ 프레임마다
    def update(self, time: float, active=()) -> None:
        try:
            for drum in active:
                self._note_drum(drum)
            if self.pz is not None:
                self._pallet(time)
            if self.cell is not None:
                self._repack(time)
        except Exception as exc:                                # 모니터 때문에 라인이 서지 않게
            self._error(f"update: {exc!r}")

    def _note_drum(self, drum: Dict) -> None:
        index = int(drum["index"])
        row = self._drums.setdefault(index, dict(kind=None, grade=getattr(drum.get("info"), "grade", None)))
        verdict = drum.get("verdict")
        if verdict:
            row["kind"] = ((verdict.get("label") or {}).get("kind")) or row["kind"]

    # ------------------------------------------------------------------ 적재 (ARM #1 · Forklift C)
    def _pallet(self, time: float) -> None:
        pz = self.pz
        job = getattr(pz, "job", None)
        if job is None:
            self._job = None
        elif job.get("index") != self._job:
            self._job = job.get("index")
            self._grade(job, time)
        records = getattr(pz, "records", [])
        for record in records[self._seen["pallet"]:]:
            self._palletize(record, time)
        self._seen["pallet"] = len(records)
        fork = getattr(pz, "cell", None)
        if fork is not None:
            for record in fork.records[self._seen["fork"]:]:
                self._fork(record, time)
            self._seen["fork"] = len(fork.records)
        else:                                                    # 대역 교체: 자리 장부의 교체 수가 늘면
            book = getattr(pz, "book", None)
            for grade, count in dict(getattr(book, "exchanges", None) or {}).items():
                if count > self._book_exchanges.get(grade, 0):
                    self._book_exchanges[grade] = count
                    gone = sorted(self._occupancy[grade].values())
                    self._occupancy[grade] = {}
                    for index in gone:
                        self._step(index, "pallet", "exchange", time, ok=True, stage_status="stored",
                                   title=f"Load {grade} 팔레트째 반출 (대역)",
                                   summary=f"팔레트 {SLOTS} 자리가 차서 드럼 {len(gone)} 개를 함께 내보냄",
                                   checks=[_check("함께 나간 드럼", ", ".join(f"#{i}" for i in gone)),
                                           _check("교체 횟수", f"{count} 번째")],
                                   data=dict(grade=grade, drums=gone, by="stand_in"), yard=self._yard())
        if self.camera is not None:
            done = self.camera.update()
            if done is not None:
                grade, tag, rgb = done
                self._photo(tag["drum"], "pallet", "pallet_after", rgb, time, step="palletize", camera=f"pallet_{grade}",
                            caption=f"Load {grade} 위 카메라: 드럼 #{tag['drum']} 을 자리 {tag['slot']} 에 놓은 뒤 "
                                    f"(위쪽이 ARM #1 쪽)")

    def _grade(self, job: Dict, time: float) -> None:
        index, grade, slot = int(job["index"]), str(job["grade"]), int(job["slot"])
        row = self._drums.get(index, {})
        kind = row.get("kind")
        if kind in GRADE_OF_LABEL and GRADE_OF_LABEL[kind] == grade:
            why, ok = f"라벨을 {KIND[kind]} 으로 읽음 -> 등급 {grade} -> Load {grade} 팔레트", True
        elif kind is None:
            why, ok = f"라벨 판독 결과가 없어 투입 정보의 등급 {grade} -> Load {grade} 팔레트", None
        else:
            why, ok = f"라벨 판독 {KIND.get(kind, kind)} · 등급 {grade} (arm1 노드가 정함)", None
        attempt = (getattr(self.pz, "attempts", None) or {}).get(index, 1)
        filled = len(self._occupancy[grade])
        pick = job.get("pick_source")
        checks = [_check("라벨 판독 종류", KIND.get(kind, "판독 결과 없음"), "저준위 -> A, 중준위 -> B", ok),
                  _check("올릴 팔레트", f"Load {grade}"),
                  _check("자리", f"{slot} 번 (이미 {filled}/{SLOTS} 참)", note="ARM #1 의 J1 회전이 큰 자리부터 채움"),
                  _check("집는 자리", "Cam2 깊이 영상으로 잰 드럼 윗면 중심" if pick == "cam2" else "드럼이 멈춘 자리 (시뮬레이터 자세)"),
                  _check("드럼 무게", _num(job.get("mass_kg"), 0, "kg")),
                  _check("시도", f"{attempt} 번째")]
        self._step(index, "pallet", "grade", time, ok=ok, stage_status="picking", title=f"Load {grade} 자리 {slot} 로 정함",
                   summary=why, checks=checks, data=dict(grade=grade, slot=slot, kind=kind, attempt=attempt))

    def _palletize(self, record: Dict, time: float) -> None:
        spec = self.pz.spec
        index, grade, slot = int(record["index"]), str(record["grade"]), int(record["slot"])
        grasped, placed = bool(record.get("grasped")), bool(record.get("placed"))
        checks = [_check("시험 들기", _mm(record.get("lift_m")), f"≥ {spec.min_lift * 1000.0:.0f} mm", grasped,
                         "조금 들어 드럼이 갈고리를 따라 올라오는지 봄")]
        if grasped:
            checks.append(_check("나르는 동안 최대 기울기", _num(record.get("max_carry_tilt_deg"), 1, "도")))
        error, height, tilt = record.get("place_error_m"), record.get("place_height_error_m"), record.get("place_tilt_deg")
        if error is not None:
            precise = getattr(spec, "place_precise_tolerance", None)
            checks += [_check("놓은 자리 오차", _mm(error), f"≤ {spec.place_tolerance * 1000.0:.0f} mm",
                              error <= spec.place_tolerance),
                       _check("정밀 놓기", _mm(error), "-" if precise is None else f"≤ {precise * 1000.0:.0f} mm",
                              None if precise is None else error <= precise, "넘어도 팔레트에 그대로 둠 (기록만)"),
                       _check("놓은 높이 오차", _mm(height, sign=True), f"± {PLACE_HEIGHT_M * 1000.0:.0f} mm",
                              None if height is None else abs(height) < PLACE_HEIGHT_M),
                       _check("놓은 기울기", _num(tilt, 1, "도"), f"< {PLACE_TILT_DEG:.0f} 도",
                              None if tilt is None else tilt < PLACE_TILT_DEG)]
        attempt = record.get("attempt")
        if placed:
            self._occupancy[grade][slot] = index
            status, ok = "placed", True
            title = f"Load {grade} 자리 {slot} 에 내려놓음 ({len(self._occupancy[grade])}/{SLOTS})"
            summary = "시험 들기 · 놓은 자리 · 높이 · 기울기가 모두 기준 안"
            if len(self._occupancy[grade]) >= SLOTS:
                summary += f". 팔레트가 차서 Load {grade} 교체를 기다림"
            if self.camera is not None:
                self.camera.request(grade, dict(drum=index, slot=slot))
        elif not grasped:
            status, ok = "not_grasped", False
            title = f"잡지 못함 (시도 {attempt})"
            summary = "시험 들기에서 드럼이 올라오지 않음 -> 빈 손으로 돌아와 다시 시도 (횟수를 넘으면 대역이 치움)"
        else:
            status, ok = "dropped", False
            title = "제자리에 놓지 못함 -> 치움"
            summary = "놓은 자리 · 높이 · 기울기 중 기준을 넘은 것이 있음"
        if record.get("aborted"):
            checks.append(_check("멈춘 이유", str(record["aborted"]), ok=False))
        self._step(index, "pallet", "palletize", time, ok=ok, stage_status=status, title=title, summary=summary,
                   checks=checks, data=dict(grade=grade, slot=slot, attempt=attempt, pick_source=record.get("pick_source"),
                                            seconds=None if record.get("finished_at") is None else
                                            round(float(record["finished_at"]) - float(record["started_at"]), 1)),
                   yard=self._yard())

    def _fork(self, record: Dict, time: float) -> None:
        event, grade = record.get("event"), str(record.get("grade"))
        if event == "picked":
            gone = [int(i) for i in (record.get("indices") or sorted(self._occupancy.get(grade, {}).values()))]
            self._lifted[grade] = gone
            self._occupancy[grade] = {}
            for index in gone:
                self._step(index, "pallet", "exchange", time, ok=None, stage_status="picked_up",
                           title=f"Forklift C 가 Load {grade} 팔레트를 들었음",
                           summary=f"팔레트 {SLOTS} 자리가 차서 드럼 {len(gone)} 개를 팔레트째 저장 구역으로 옮기는 중",
                           checks=[_check("함께 옮기는 드럼", ", ".join(f"#{i}" for i in gone))],
                           data=dict(grade=grade, drums=gone, by="forklift_c"), yard=self._yard())
        elif event == "stored":
            gone = [int(i) for i in (record.get("indices") or self._lifted.get(grade, []))]
            self._lifted.pop(grade, None)
            place = dict(grade=grade, zone=record.get("zone"), slot=record.get("slot"), drums=gone, t=record.get("t"))
            self._storage.append(place)
            for index in gone:
                self._step(index, "pallet", "exchange", time, ok=True, stage_status="stored",
                           title=f"저장 구역 {place['zone']} 칸 {place['slot']} 에 보관",
                           summary="Forklift C 가 청정 자동문을 지나 등급별 저장 칸에 팔레트째 내려놓음",
                           checks=[_check("저장 칸", f"{place['zone']} 구역 {place['slot']} 번", note="등급별 저장 구역"),
                                   _check("함께 보관한 드럼", ", ".join(f"#{i}" for i in gone))],
                           data=dict(place, by="forklift_c"), yard=self._yard())

    # ------------------------------------------------------------------ 재포장 (ARM #2 · ARM #3)
    def _repack(self, time: float) -> None:
        cell = self.cell
        for unit in list(getattr(cell, "units", [])):
            index = unit.get("drum_index")
            if index is not None:
                self._unit_drum[int(unit["index"])] = int(index)
                if unit.get("packed_by") == "stand_in" and unit["index"] not in self._stand_in:
                    self._stand_in.add(unit["index"])
                    self._step(index, "repack", "pack", time, ok=None, stage_status="stand_in_packed",
                               title=f"대역이 오버팩 #{unit['index']} 에 넣음",
                               summary="ARM #2 가 넣지 못해 (잡지 못함 · 오버팩 밖) 대역이 넣고 다음 과정으로",
                               checks=[_check("넣은 쪽", "대역", ok=None)], data=dict(unit=unit["index"], by="stand_in"))
            turn = (unit.get("seal") or {}).get("turn")
            if turn and self._turns.get(unit["index"]) != id(turn):
                self._turns[unit["index"]] = id(turn)
                self._unit(int(unit["index"]), ("step", "lid_turn", self._turn_fields(turn)), time)
        records = getattr(cell, "records", [])
        for record in records[self._seen["pack"]:]:
            if record.get("unit") is not None and record.get("index") is not None:
                self._unit_drum.setdefault(int(record["unit"]), int(record["index"]))
            self._pack(record, time)
        self._seen["pack"] = len(records)
        while self._shots:
            entry, rgb = self._shots.popleft()
            self._shot(entry, rgb, time)
        for unit in [u for u in self._unit_wait if u in self._unit_drum]:
            for item in self._unit_wait.pop(unit):
                self._deliver(self._unit_drum[unit], item, time)
        if self.sealer is not None:
            for record in self.sealer.records[self._seen["seal"]:]:
                self._seal(record, time)
            self._seen["seal"] = len(self.sealer.records)

    def _unit(self, unit: int, item: Tuple, time: float) -> None:
        """오버팩 번호로 생긴 단계 · 사진: 드럼이 정해졌으면 바로, 아니면 넣을 때까지 둡니다."""
        if unit in self._unit_drum:
            self._deliver(self._unit_drum[unit], item, time)
            return
        waiting = self._unit_wait.setdefault(unit, [])
        if len(waiting) < MAX_WAIT:
            waiting.append(item)

    def _deliver(self, drum: int, item: Tuple, time: float) -> None:
        what, name, payload = item
        if what == "step":
            self._step(drum, "repack", name, payload.pop("t", time), **payload)
        else:
            rgb, fields = payload
            self._photo(drum, "repack", name, rgb, fields.pop("t", time), **fields)

    def _shot(self, entry: Dict, rgb, time: float) -> None:
        kind, index, t = entry.get("kind"), entry.get("index"), entry.get("t", time)
        if index is None:
            return
        build = {STAND: self._stand, LOAD: self._overpack, LID: self._lid_view, BOLTS: self._bolt_view}.get(kind)
        if build is None:
            return
        name, fields, caption, camera = build(entry)
        fields["t"] = t
        photo = (rgb, dict(step=name, caption=caption, camera=camera, t=t))
        if kind == STAND:                                       # 받침의 드럼: 드럼 번호로 찍힘
            self._step(int(index), "repack", name, fields.pop("t"), **fields)
            self._photo(int(index), "repack", name, rgb, t, step=name, caption=caption, camera=camera)
        else:
            self._unit(int(index), ("step", name, fields), time)
            self._unit(int(index), ("photo", name, photo), time)

    def _stand(self, e: Dict):
        cfg = getattr(self.eye, "cfg", None)
        caption = "받침 위 상단 RGB-D 카메라 (위에서 아래로)"
        if not e.get("ok"):
            return STAND, dict(ok=False, title=f"받침 위 상단 카메라: 드럼을 추정하지 못함 ({e.get('reason')})",
                               summary="다시 찍거나, 못 쓰면 위치 측정 커튼으로 잼",
                               checks=[_check("윗 테두리 높이의 점", e.get("points")),
                                       _check("둘레가 보인 비율", _num((e.get("coverage") or 0) * 100.0, 0, "%"))],
                               stage_status="measuring"), caption, STAND
        bad = e.get("bad_sectors_deg") or []
        leaning, shifted = bool(e.get("leaning")), bool(e.get("shifted"))
        lower = float(e.get("lower_m") or 0.0)
        min_margin = getattr(cfg, "min_margin", None)
        checks = [
            _check("윗 테두리 둘레가 보인 비율", _num((e.get("coverage") or 0) * 100.0, 0, "%"), note="깊이 영상의 테두리 높이 점들"),
            _check("원 맞춤 반지름 · 잔차", f"{_num(e.get('radius_mm'), 0, 'mm')} · {_num(e.get('rms_mm'), 1, 'mm')}"),
            _check("윗면 기울기", _num(e.get("tilt_deg"), 1, "도"),
                   note=None if e.get("tilt_dir_deg") is None else f"기운 쪽 {float(e['tilt_dir_deg']):.0f} 도"),
            _check("상한 테두리", f"{len(bad)} 구간 ({', '.join(f'{a:.0f}°' for a in bad[:6])})" if bad else "없음",
                   ok=None if bad else True),
            _check("공구 회전", _num(e.get("tool_yaw_deg"), 0, "도", sign=True),
                   note="갈고리가 상한 테두리 · 기운 쪽에 걸리지 않게 돌림"),
            _check("키 줄어듦", _num(e.get("short_mm"), 0, "mm", sign=True),
                   note=f"{lower * 1000.0:.0f} mm 낮춰 잡음" if lower > 0.0 else None),
            _check("발자국 반지름", _num(e.get("footprint_radius_mm"), 0, "mm"), note=e.get("footprint_source")),
            _check("오버팩 안벽과 틈", _num(e.get("margin_mm"), 0, "mm"),
                   None if min_margin is None else f"≥ {float(min_margin) * 1000.0:.0f} mm", not e.get("tight"),
                   "좁으면 위에서 놓음"),
            _check("넣는 자리 옮김", _num(e.get("shift_mm"), 0, "mm"), note="발자국 중심이 오버팩 중심에 오도록"),
            _check("놓는 방법", "위에서 놓기" if leaning or shifted else "오버팩 안까지 내려 놓기",
                   note="기울었거나 자리를 옮기면 갈고리가 안벽에 닿지 않게 위에서 놓음" if leaning or shifted else None),
            _check("추정 오차 (확인용, 시뮬레이터 자세와 견줌)", _num(e.get("error_mm"), 1, "mm"))]
        why = []
        if bad:
            why.append(f"상한 테두리 {len(bad)} 구간 -> 공구 {float(e.get('tool_yaw_deg') or 0):+.0f} 도")
        if leaning:
            why.append(f"윗면 {float(e.get('tilt_deg') or 0):.1f} 도 기울어 위에서 놓음")
        if lower > 0.0:
            why.append(f"키가 줄어 {lower * 1000.0:.0f} mm 낮춰 잡음")
        return STAND, dict(ok=True, title="받침 위 상단 카메라: 집을 자리 · 넣는 법을 정함",
                           summary=", ".join(why) or "테두리 · 기울기 · 발자국 모두 보통: 가운데에 그대로 넣음",
                           checks=checks, stage_status="measuring",
                           data={k: e.get(k) for k in ("xy", "tilt_deg", "tool_yaw_deg", "margin_mm", "shift_mm")}), caption, STAND

    def _overpack(self, e: Dict):
        caption = "적재 지점 위 상단 RGB-D 카메라: 빈 오버팩"
        holes = e.get("holes") or {}
        checks = [_check("입구 둘레가 보인 비율", _num((e.get("coverage") or 0) * 100.0, 0, "%")),
                  _check("입구 반지름 · 잔차", f"{_num(e.get('radius_mm'), 0, 'mm')} · {_num(e.get('rms_mm'), 1, 'mm')}")]
        if holes:
            method = "허프 원 검출" if holes.get("method") == "hough" else "화소 방위"
            checks += [_check("암나사 구멍", f"{holes.get('found', 0)} 개 ({method})", ok=holes.get("ok")),
                       _check("구멍 방위", _num(holes.get("phase_deg"), 1, "도"), note=f"모임 {_num(holes.get('strength'), 2)}"
                              + ("" if holes.get("ok") else f" · {holes.get('reason')}"))]
        checks.append(_check("추정 오차 (확인용)", _num(e.get("error_mm"), 1, "mm")))
        ok = bool(e.get("ok"))
        return LOAD, dict(ok=ok, title="오버팩 입구 중심 · 암나사 구멍 방위" if ok else f"오버팩을 추정하지 못함 ({e.get('reason')})",
                          summary="ARM #2 가 넣을 자리, 덮개를 돌릴 구멍 방위" if ok else "다시 찍거나 위치 측정 커튼으로",
                          checks=checks, data=dict(unit=e.get("index"))), caption, "load"

    def _lid_view(self, e: Dict):
        ok = bool(e.get("ok"))
        method = "허프 원 검출" if e.get("method") == "hough" else "화소 방위"
        checks = [_check("볼트 머리", f"{e.get('found', 0)} 개 ({method})", ok=ok),
                  _check("볼트 방위", _num(e.get("phase_deg"), 1, "도"), note=f"모임 {_num(e.get('strength'), 2)}"),
                  _check("추정 오차 (확인용)", _num(e.get("error_mm"), 1, "mm"))]
        return "lid_view", dict(ok=ok, title="덮개 받침 위 카메라: 맨 위 덮개의 볼트 방위" if ok else
                                f"덮개를 추정하지 못함 ({e.get('reason')})", checks=checks,
                                summary="구멍 방위와 맞춰 ARM #2 가 덮개를 돌릴 각을 구함" if ok else "시뮬레이터 자세로 진행",
                                data=dict(unit=e.get("index"))), "덮개 받침 위 상단 카메라", LID

    def _turn_fields(self, turn: Dict) -> Dict:
        source = turn.get("source") or {}
        name = {"camera": "카메라", "physx": "시뮬레이터 자세"}
        error = turn.get("camera_error_deg") or {}
        checks = [_check("암나사 구멍 방위", _num(turn.get("hole_deg"), 1, "도"), note=f"{name.get(source.get('hole'), '-')}"
                         + (f", 카메라 오차 {error.get('hole')} 도" if error.get("hole") is not None else "")),
                  _check("볼트 방위", _num(turn.get("bolt_deg"), 1, "도"), note=f"{name.get(source.get('bolt'), '-')}"
                         + (f", 카메라 오차 {error.get('bolt')} 도" if error.get("bolt") is not None else "")),
                  _check("ARM #2 가 옮기며 도는 각", _num(turn.get("swing"), 0, "도", sign=True)),
                  _check("손목을 돌릴 각", _num(turn.get("wrist"), 1, "도", sign=True), note="볼트마다 가장 가까운 구멍"),
                  _check("짝지은 볼트 · 남는 차이", f"{turn.get('pairs')} 개 · {_num(turn.get('residual_deg'), 2, '도')}")]
        return dict(ok=True, title="덮개를 돌릴 각", summary="구멍 · 볼트 방위를 맞춰 덮은 뒤 볼트가 구멍 위에 오게 함",
                    checks=checks, data=dict(turn))

    def _bolt_view(self, e: Dict):
        ok = bool(e.get("ok"))
        spec = getattr(self.sealer, "spec", None)
        count = getattr(spec, "bolt_count", 8)
        need = getattr(spec, "look_min_found", None)
        checks = [_check("찾은 볼트 머리", f"{e.get('found', 0)}/{count} 개 (허프 원 검출)",
                         None if need is None else f"≥ {need} 개", ok),
                  _check("맞춘 자리와 찾은 머리 차이", _num(e.get("rms_mm"), 1, "mm")),
                  _check("덮개가 돌아 있는 각", _num(e.get("yaw_deg"), 2, "도", sign=True)),
                  _check("볼트 자리 최대 차이 (확인용, 시뮬레이터와 견줌)", _num(e.get("bolt_error_mm"), 1, "mm")),
                  _check("높이 차이 (확인용)", _num(e.get("body_z_error_mm"), 1, "mm", sign=True))]
        fields = dict(ok=ok, title=f"ARM #3 손목 카메라: 볼트 {count} 개 좌표 저장" if ok else
                      f"볼트 자리를 구하지 못함 ({e.get('reason')})",
                      summary="찾은 머리에 볼트 원을 맞춰 조일 좌표를 구함" if ok else "다시 찍거나 시뮬레이터 자세로 조임",
                      checks=checks, data=dict(unit=e.get("index"), center=e.get("center")))
        return "bolt_view", fields, "ARM #3 손목 카메라 (덮인 덮개 위)", "wrist"

    def _pack(self, r: Dict, time: float) -> None:
        cell = self.cell
        spec = getattr(cell, "cell", None)
        inner = getattr(getattr(cell, "oc", None), "OVERPACK_INNER_RADIUS_M", None)
        tol = getattr(spec, "place_tolerance", None)
        htol = getattr(spec, "place_height_tolerance", None)
        min_lift = getattr(spec, "min_lift", None)
        source = {"camera": "상단 카메라", "curtain": "위치 측정 커튼", "physx": "시뮬레이터 자세"}
        grasped, placed = bool(r.get("grasped")), bool(r.get("placed"))
        checks = [_check("집은 자리", source.get(r.get("pick_source"), r.get("pick_source") or "–"),
                         note=f"추정 오차 {_num(r.get('pick_est_error_mm'), 1, 'mm')}"),
                  _check("오버팩 자리", source.get(r.get("overpack_source"), r.get("overpack_source") or "–"),
                         note=f"추정 오차 {_num(r.get('overpack_est_error_mm'), 1, 'mm')}"),
                  _check("시험 들기", _mm(r.get("lift_m")), None if min_lift is None else f"≥ {min_lift * 1000.0:.0f} mm", grasped)]
        if r.get("tool_yaw_deg") is not None:
            checks.append(_check("공구 회전 · 넣는 자리 옮김",
                                 f"{_num(r.get('tool_yaw_deg'), 0, '도', sign=True)} · {_num(r.get('place_shift_mm'), 0, 'mm')}"))
        if r.get("drop_release"):
            checks.append(_check("놓는 방법", f"위에서 {float(r.get('release_height_m') or 0):.2f} m 놓음"))
        error = r.get("place_error_m")
        if error is not None:
            checks += [_check("넣은 중심 오차", _mm(error), None if inner is None else f"≤ {inner * 1000.0:.0f} mm (오버팩 안)",
                              placed, None if tol is None else f"정밀 허용치 {tol * 1000.0:.0f} mm "
                              + ("안" if r.get("place_precise") else "밖 (오버팩 안이라 그대로 둠)")),
                       _check("바닥 높이 오차", _mm(r.get("place_height_error_m"), sign=True),
                              None if htol is None else f"± {htol * 1000.0:.0f} mm"),
                       _check("기울기", _num(r.get("place_tilt_deg"), 1, "도"))]
        if placed:
            status, ok = "packed", True
            title = f"ARM #2 가 오버팩 #{r.get('unit')} 에 넣음"
            summary = "드럼 중심이 오버팩 안쪽 반지름 안, 밑면이 테두리 아래" + ("" if r.get("place_precise") else " (정밀 허용치 밖)")
        elif not grasped:
            status, ok = "measuring", False
            title = f"잡지 못함 (시도 {r.get('attempt')})"
            summary = "시험 들기에서 드럼이 올라오지 않음 -> 다시 시도 (횟수를 넘으면 대역이 넣음)"
        else:
            status, ok = "measuring", False
            title = "오버팩에 넣지 못함"
            summary = "넣은 자리가 오버팩 안이 아님 -> 대역이 넣거나 arm2 노드가 정함"
        self._step(int(r["index"]), "repack", "pack", time, ok=ok, stage_status=status, title=title, summary=summary,
                   checks=checks, data=dict(unit=r.get("unit"), attempt=r.get("attempt")))

    def _seal(self, r: Dict, time: float) -> None:
        unit = r.get("unit")
        drum = r.get("drum")
        if drum is None:
            drum = self._unit_drum.get(int(unit)) if unit is not None else None
        if drum is None:
            return
        spec = getattr(self.sealer, "spec", None)
        module = sys.modules.get(type(self.sealer).__module__)          # 볼트 허용치 상수 (lid_seal_runtime)
        tol = getattr(spec, "lid_seat_tolerance", None)
        bxy, bz = getattr(module, "BOLT_XY_TOLERANCE_M", None), getattr(module, "BOLT_Z_TOLERANCE_M", None)
        e = r.get("lid_errors_mm") or {}
        by_arm = r.get("lid_by") == "arm_2"

        def within(value, limit):
            return None if value is None or limit is None else abs(float(value)) <= limit * 1000.0

        checks = [_check("덮은 쪽", "ARM #2" if by_arm else f"대역 ({r.get('lid_why') or '-'})", ok=True if by_arm else None),
                  _check("덮은 횟수", r.get("lid_attempts"))]
        if e:
            checks += [_check("덮개 중심 오차", _num(e.get("lid_xy"), 1, "mm"), None if tol is None else f"≤ {tol * 1000.0:.0f} mm",
                              within(e.get("lid_xy"), tol)),
                       _check("덮개 높이 오차", _num(e.get("lid_z"), 1, "mm", sign=True),
                              None if tol is None else f"± {tol * 1000.0:.0f} mm", within(e.get("lid_z"), tol)),
                       _check("볼트 중심 최대 오차", _num(e.get("bolt_xy"), 1, "mm"),
                              None if bxy is None else f"≤ {bxy * 1000.0:.0f} mm", within(e.get("bolt_xy"), bxy)),
                       _check("볼트 높이 오차", _num(e.get("bolt_z"), 1, "mm", sign=True),
                              None if bz is None else f"± {bz * 1000.0:.0f} mm", within(e.get("bolt_z"), bz))]
            if e.get("hole") is not None:
                checks.append(_check("구멍과 볼트 방위 차이", _num(e.get("hole"), 2, "도")))
        if r.get("drum_straightened"):
            checks.append(_check("넣은 드럼", "덮개에 걸려 대역이 바로 세움", ok=None))
        lid_ok = None if not by_arm else not r.get("lid_out_of_tolerance")
        self._step(drum, "repack", "lid", time, ok=lid_ok, stage_status="lid_on",
                   title="ARM #2 가 덮개를 덮음" if by_arm else "대역이 덮개 · 볼트를 놓음",
                   summary=("허용치 밖이지만 고치지 않고 진행 (seal.yaml 의 lid_correct)" if r.get("lid_out_of_tolerance")
                            else "덮개 · 볼트가 본체 제자리에 놓임") if by_arm else (r.get("lid_why") or ""),
                   checks=checks, data=dict(unit=unit, lid_by=r.get("lid_by")))
        bolts = list(r.get("bolts") or [])
        count = getattr(spec, "bolt_count", len(bolts) or 8)
        seated = int(r.get("bolts_seated") or 0)
        within_mm = None if getattr(spec, "seated_within", None) is None else spec.seated_within * 1000.0
        below_mm = None if getattr(spec, "seated_below", None) is None else spec.seated_below * 1000.0
        band = None if within_mm is None else (f"다 조인 높이 ± {within_mm:.1f} mm" if below_mm is None
                                               else f"다 조인 높이 위 {within_mm:.1f} mm ~ 아래 {below_mm:.1f} mm")
        view = r.get("bolt_view") or {}
        checks = [_check("체결된 볼트", f"{seated}/{count}", f"{count}/{count}", bool(r.get("sealed"))),
                  _check("조인 좌표", "ARM #3 손목 카메라 (허프 원 검출)" if view.get("source") == "camera" else "시뮬레이터 자세"),
                  _check("체결 판정", "토크 감지 · 깊이 · 회전 수로 멈춘 뒤 머리 높이", band)]
        if r.get("problem"):
            checks.append(_check("문제", str(r["problem"]), ok=False))
        rows = [dict(bolt=b.get("bolt"), seated=b.get("seated"), stopped_by=b.get("stopped_by"), torque_nm=b.get("torque_nm"),
                     seconds=b.get("seconds"), head_error_mm=b.get("head_error_mm"), clamp_n=b.get("clamp_n"),
                     turns=b.get("turns"), spindle_turns=b.get("spindle_turns"), jams=b.get("jams"),
                     attempt=b.get("attempt", 1)) for b in bolts]
        sealed = bool(r.get("sealed"))
        self._step(drum, "repack", "bolts", time, ok=sealed, stage_status="sealed" if sealed else "problem",
                   title=f"ARM #3 가 볼트 {count} 개를 모두 조임" if sealed else f"볼트 {seated}/{count} 개만 조임",
                   summary="볼트마다 빠르게 돌리다 1 mm 앞에서 느리게, 토크가 오르거나 깊이 · 회전 수에 닿으면 멈춤" if sealed
                   else (r.get("problem") or "기준에 못 미친 볼트가 있음"),
                   checks=checks, data=dict(unit=unit, bolts=rows, seated_within_mm=within_mm, seated_below_mm=below_mm))

    # ------------------------------------------------------------------ 닫기 · 요약
    def close(self) -> None:
        if self.eye is not None and getattr(self.eye, "on_shot", None) == self._on_shot:
            self.eye.on_shot = None
        if self.camera is not None:
            try:
                self.camera.close()
            except Exception as exc:
                self._error(f"팔레트 위 카메라 닫기: {exc!r}")
            self.camera = None

    def summary(self) -> Dict:
        return dict(sent=self.sent, errors=list(self.errors), waiting_units=sorted(self._unit_wait),
                    camera=None if self.camera is None else self.camera.summary())
