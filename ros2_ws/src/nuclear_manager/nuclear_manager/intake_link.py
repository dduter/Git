"""nuclear_manager 의 반입 라인 연결: 컨베이어 · 웹 브리지 · 지게차 (intake_line.sh --control ros 로 도는 반입 라인).

AMR (순찰 Nova Carter) 은 manager_node 가 원래 하던 대로 /patrol/manager/* 로 잇습니다. 이 파일은 나머지 셋을 잇습니다.
예전에는 반입 라인 패키지(nuclear_intake)의 manager 노드가 컨베이어를 맡았고, 웹 브리지와 지게차는 manager 를 거치지 않았습니다.

  컨베이어 (예전 nuclear_intake manager 노드의 일. 토픽 · 서비스 이름은 그대로라 conveyor 노드는 바뀌지 않음)
    보냄   /intake/manager/line_mode (std_msgs/String JSON, transient local): {"run", "estop", "interval_s", "count"}
           /intake/manager/status (JSON, status_hz): 운전 모드, 재생 번호, 드럼 집계, 지게차 임무, 웹 브리지로 넘긴 수
    받음   /intake/conveyor/status (JSON), /intake/conveyor/drum_status (nuclear_interfaces/IntakeDrumStatus)
    서비스 /intake/manager/start · stop · estop · reset (std_srvs/Trigger). 시설 비상정지 (/manager/emergency_stop,
           대시보드) 가 걸리면 라인도 비상 정지하고, 시설 리셋이 되면 라인 비상 정지도 풂 (운전은 멈춘 채: start 로 다시)
  웹 브리지 (검사 모니터 브리지 nuclear_intake_monitor_bridge 가 받는 것을 모두 manager 를 거쳐 넘김)
    <sim>/monitor · <sim>/layout · /intake/<cam1|entrance>/inspection_reply · /intake/conveyor/gate_verdict · /intake/cam2/verdict
    -> <monitor_prefix>/sim · layout · <cam>/inspection_reply · gate_verdict · cam2/verdict (기본 /manager/monitor, 메시지 그대로)
  지게차 (Forklift C. 주행 계산은 주행 노드 forklift_node.py, 관절 · 팔레트는 Isaac Sim)
    받음   <sim>/forklift/request (Isaac Sim: 교체 · 보충 요청), <sim>/forklift/events (주행 노드: 임무 이벤트),
           <sim>/forklift/layout (새 재생)
    보냄   <sim>/forklift/mission (주행 노드와 Isaac Sim 이 함께 받음)
    임무를 정하는 것: 교체 요청에는 적재 자리 xy 와 저장 칸 목록 · 지금 찬 칸이 실려 옴. manager 가 칸을 골라 (빈 칸을 차례로,
    다 찼으면 차례대로: Isaac Sim 이 그 칸의 이전 팔레트를 치움) 교체 임무를 보냄. 보충은 지게차가 맡은 임무가 없을 때 보냄.
    비상 정지 (라인 · 시설) 중에는 새 임무를 내지 않고 쌓아 둠.

LineControl · ForkliftDispatch 는 rclpy 없이 씁니다 (test/test_intake_link.py). IntakeLink 가 manager_node 위에 토픽을 엽니다.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

DONE_STAGES = ("exited", "lost", "palletized", "packed")
GRADES = ("A", "B")
PATROL_LANE_HOLD_MAX_S = 75.0


def patrol_occupied_storage_lanes(
    facility_zones: Dict,
    patrol_xy: Optional[Sequence[float]],
    *,
    patrol_fsm: str = "PATROLLING",
) -> Set[str]:
    """순찰 로봇(Nova Carter)이 현재 점유 중이어서 지게차 신규 진입을 잠시 보류해야 하는 보관 구역 레인(`CLEAN` | `QUARANTINE`).

    - 에어록 내부, 청정 구역 북쪽 뒤통로·대기점(`y >= 25.0` 또는 `HOME_SAFE`), 격리 안전 포켓(`Q_SAFE` 대기 중)은
      지게차 주행 동선과 완전히 분리되어 있으므로 잠그지 않습니다.
    """
    if patrol_xy is None or len(patrol_xy) < 2:
        return set()
    px, py = float(patrol_xy[0]), float(patrol_xy[1])
    fac = (facility_zones or {}).get("facility") or {}
    central_wall_x = float(fac.get("central_wall_x_m", 27.60))
    if px < central_wall_x - 0.50:
        return set()

    divider_y = float(fac.get("storage_divider_y_m", 11.52))
    pcfg = ((facility_zones or {}).get("robots") or {}).get("patrol_carter") or {}
    home_safe = tuple(map(float, pcfg.get("home_safe_xy") or pcfg.get("spawn_xyz", (29.00, 26.45))[:2]))
    q_safe = tuple(map(float, pcfg.get("q_safe_xy", (29.20, 6.20))))
    airlock_in = tuple(map(float, pcfg.get("airlock_inside_xy", (29.20, divider_y))))
    east_inner_x = float((fac.get("bounds_m") or {}).get("x_max", 43.20)) - float(fac.get("shielding_wall_thickness_m", 0.80))
    q_safe_east = (min(east_inner_x - 1.0, 41.40), q_safe[1])

    # 에어록 통로 내부는 양쪽 지게차 동선과 물리적으로 격리됨
    if abs(px - airlock_in[0]) <= 1.05 and abs(py - airlock_in[1]) <= 2.35:
        return set()

    fsm_up = str(patrol_fsm or "").upper()
    if py < divider_y:
        # 격리 안전 대피 포켓(Q_SAFE 서쪽/동쪽)에 정차 대기 중이면 지게차 통과 허용
        at_q_pocket = (
            math.hypot(px - q_safe[0], py - q_safe[1]) <= 0.95
            or math.hypot(px - q_safe_east[0], py - q_safe_east[1]) <= 0.95
        )
        if at_q_pocket and fsm_up in ("IDLE", "STOPPED", "READY"):
            return set()
        return {"QUARANTINE"}

    # 청정 구역: 팔레트 북쪽 뒤통로(y >= 25.0) 및 HOME_SAFE 는 지게차 동선과 겹치지 않음
    if py >= 25.0 or math.hypot(px - home_safe[0], py - home_safe[1]) <= 1.20:
        return set()
    return {"CLEAN"}


# ---------------------------------------------------------------------- 컨베이어 (rclpy 없이)
class LineControl:
    """반입 라인 운전 모드와 드럼 집계 (예전 nuclear_intake manager 노드의 규칙 그대로)."""

    def __init__(self, run: bool = True, interval_s: Optional[float] = None, count: Optional[int] = None,
                 estop: bool = False):
        self.run = bool(run)
        self.interval_s = interval_s if interval_s and interval_s > 0.0 else None
        self.count = count if count is not None and count >= 0 else None
        self.estop = bool(estop)
        self.estop_reason = "FACILITY_ESTOP" if estop else ""
        self.session = 0
        self.conveyor: Dict = {}
        self.drums: Dict[int, Dict] = {}

    def mode(self) -> Dict:
        return dict(run=self.run and not self.estop, estop=self.estop, interval_s=self.interval_s, count=self.count)

    def start(self, facility_latched: bool = False) -> Tuple[bool, str]:
        if facility_latched:
            return False, "시설 비상정지 중입니다: 시설 리셋 (/manager/reset_all) 뒤에 start 하세요"
        if self.estop:
            return False, "비상 정지 중입니다: reset 뒤에 start 하세요"
        self.run = True
        return True, "운전 시작"

    def stop(self) -> Tuple[bool, str]:
        self.run = False
        return True, "운전 멈춤"

    def trip(self, reason: str = "LINE_ESTOP") -> Tuple[bool, str]:
        self.estop, self.run, self.estop_reason = True, False, str(reason)
        return True, "비상 정지: 모든 벨트를 세움"

    def reset(self, facility_latched: bool = False) -> Tuple[bool, str]:
        if facility_latched:
            return False, "시설 비상정지 중입니다: 시설 리셋 (/manager/reset_all) 으로 함께 풉니다"
        if not self.estop:
            return True, "비상 정지 중이 아닙니다"
        self.estop, self.estop_reason = False, ""
        return True, "비상 정지 풀림"

    def on_conveyor_status(self, status: Dict) -> Optional[str]:
        """알릴 말 (새 재생이면) 또는 None."""
        note = None
        session = int(status.get("session", 0))
        if session != self.session and status.get("ready"):
            if self.drums:
                note = f"새 재생 {session}: 지난 재생 {self.session} 의 드럼 기록 {len(self.drums)} 개를 비웁니다"
            self.session = session
            self.drums.clear()
        self.conveyor = status
        return note

    def on_drum(self, drum: Dict) -> Optional[Tuple[str, str]]:
        """(수준 info | warn, 알릴 말) 또는 None. drum 은 IntakeDrumStatus 의 칸들."""
        session = int(drum.get("session", 0))
        if session != self.session:
            self.session = session
            self.drums.clear()
        index, stage = int(drum["drum_index"]), str(drum.get("stage", ""))
        self.drums[index] = dict(stage=stage, route=drum.get("route", ""), exit_route=drum.get("exit_route", ""),
                                 ok=bool(drum.get("ok", False)), taken_by=drum.get("taken_by", ""),
                                 detail=drum.get("detail", ""), serial=drum.get("serial", ""))
        if stage == "lost":
            return "warn", f"드럼 #{index} 잃음: {drum.get('detail', '')}"
        if stage in ("palletized", "packed"):
            return "info", (f"드럼 #{index} {'팔레트에 올림' if stage == 'palletized' else '오버팩에 넣음'} "
                            f"({drum.get('detail', '')})")
        return None

    def status(self) -> Dict:
        done = [d for d in self.drums.values() if d["stage"] in DONE_STAGES]
        return dict(
            run=self.run and not self.estop, estop=self.estop, estop_reason=self.estop_reason, interval_s=self.interval_s,
            count=self.count, session=self.session, conveyor_ready=bool(self.conveyor.get("ready")),
            sim_stale=(self.conveyor.get("sim") or {}).get("stale"),
            fed=len(self.drums), finished=len(done),
            on_line=sorted(i for i, d in self.drums.items() if d["stage"] not in DONE_STAGES),
            palletized=sorted(i for i, d in self.drums.items() if d["stage"] == "palletized"),
            packed=sorted(i for i, d in self.drums.items() if d["stage"] == "packed"),
            parts=self.conveyor.get("parts"), gate=self.conveyor.get("gate"), tunnel=self.conveyor.get("tunnel"),
            lane=self.conveyor.get("lane"), seal=self.conveyor.get("seal"), arm_goals=self.conveyor.get("arm_goals"),
            exits={route: sum(d["exit_route"] == route for d in done) for route in ("straight", "divert", "decon")},
            lost=sorted(i for i, d in self.drums.items() if d["stage"] == "lost"),
            wrong=sorted(i for i, d in self.drums.items() if d["stage"] in ("exited", "lost") and not d["ok"]),
        )


# ---------------------------------------------------------------------- 지게차 (rclpy 없이)
def choose_slot(slots: Sequence, occupied: Sequence[int], cursor: int, fifo: Sequence[int] = ()) -> int:
    """빈 칸을 먼저 고르고, 다 찼으면 초기 적재 제외 가장 오래된 적재 칸(fifo) 또는 cursor 칸을 고릅니다."""
    n = len(slots)
    if n <= 0:
        raise ValueError("저장 칸 목록이 비었습니다")
    taken = {int(i) for i in occupied}
    start = 0 if fifo else int(cursor)
    for k in range(n):
        slot = (start + k) % n
        if slot not in taken:
            return slot
    for s in (fifo or ()):
        idx = int(s)
        if 0 <= idx < n:
            return idx
    return cursor % n


def choose_position(n_slots: int, levels: int, occupied: Sequence, cursor: int,
                    fixed: Sequence = (), fifo: Sequence = ()) -> Tuple[int, int]:
    """저장 순서 (칸 0 바닥 -> 칸 0 2 층 -> 칸 1 바닥 ...) 에서 빈 (칸, 층). 다 찼으면 fixed 제외 가장 오래된 적재(fifo) 또는 cursor 자리.

    occupied: (칸, 층) 들. 2 층은 그 칸 바닥이 찼거나 바로 앞 차례 (cursor 자리) 일 때만 고릅니다.
    Isaac Sim 쪽 conveyor_diverter/forklift_cell.choose_position 과 같은 규칙입니다."""
    levels = max(1, int(levels))
    total = max(1, int(n_slots)) * levels
    fixed_set = {(int(s), int(lv)) for s, lv in (fixed or ())}
    taken = {(int(s), int(lv)) for s, lv in (occupied or ())} | fixed_set
    use_canonical = bool(fixed_set or fifo)
    start = 0 if use_canonical else int(cursor)
    for k in range(total):
        p = (start + k) % total
        slot, level = divmod(p, levels)
        if (slot, level) in taken:
            continue
        if level > 0 and (slot, level - 1) not in taken and (use_canonical or k > 0):
            continue
        return slot, level
    for item in (fifo or ()):
        pos = (int(item[0]), int(item[1]))
        if 0 <= pos[0] < int(n_slots) and 0 <= pos[1] < levels and pos not in fixed_set:
            return pos
    for k in range(total):
        pos = divmod((int(cursor) + k) % total, levels)
        if pos not in fixed_set:
            return pos
    return divmod(int(cursor) % total, levels)


class ForkliftDispatch:
    """Forklift C 임무를 정합니다: Isaac Sim 의 요청 (forklift/request) -> 임무 (forklift/mission).

    poll() 이 지금 보낼 임무를 돌려줍니다. 재생 id (run) 가 바뀌면 처음부터 (저장 칸 차례 · 임무 번호 · 기다리는 요청)."""

    def __init__(self, log: Callable[[str], None] = lambda text: None):
        self.log = log
        self.run: Optional[str] = None
        self.cursor: Dict[str, int] = {}
        self.seen: List[str] = []                       # 받은 요청 id (Isaac Sim 은 답이 올 때까지 다시 보냄)
        self.queue: List[Dict] = []                     # 아직 임무로 바꾸지 않은 요청
        self.outstanding: Dict[str, Dict] = {}          # 보냈지만 끝나지 않은 임무: id -> 임무
        self.answered: Dict[str, Dict] = {}             # 요청 id -> 보낸 임무 (다시 온 요청에 같은 임무를 다시 보냄)
        self.held = False
        self.failed: Optional[str] = None
        self.seq = 0
        self.sent = self.done = 0
        self.history: List[Dict] = []

    def _new_run(self, run: str) -> None:
        if self.run is not None and run != self.run:
            self.log(f"[intake] 지게차: 새 재생 {run} (지난 재생 {self.run}: 임무 {self.sent} 개 보냄, {self.done} 개 끝)")
        self.run = run
        self.cursor, self.seen, self.queue, self.outstanding, self.answered = {}, [], [], {}, {}
        self.failed, self.seq, self.sent, self.done, self.history = None, 0, 0, 0, []

    def on_layout(self, data: Dict) -> None:
        run = str(data.get("run") or "")
        if run and run != self.run:
            self._new_run(run)

    def on_request(self, data: Dict) -> List[Dict]:
        """요청을 받아 둡니다. 이미 답한 요청이면 그 임무를 다시 보내도록 돌려줍니다 (Isaac Sim 이 못 받은 경우)."""
        run, rid, kind = str(data.get("run") or ""), str(data.get("id") or ""), data.get("kind")
        if not run or not rid or kind not in ("exchange", "restock", "overpack"):
            raise ValueError(f"forklift/request 에는 run · id · kind (exchange | restock | overpack) 가 있어야 합니다: {data}")
        if run != self.run:
            self._new_run(run)
        if rid in self.answered:
            return [self.answered[rid]]
        if rid in self.seen:
            return []
        self.seen = (self.seen + [rid])[-500:]
        if kind == "exchange":
            grade = str(data.get("grade", "")).upper()
            if grade not in GRADES or not data.get("slots") or data.get("dock_xy") is None:
                raise ValueError(f"교체 요청에는 grade (A | B) · dock_xy · slots 가 있어야 합니다: {data}")
        if kind == "overpack" and (not data.get("slots") or data.get("dock_xy") is None):
            raise ValueError(f"오버팩 요청에는 dock_xy · slots 가 있어야 합니다: {data}")
        self.queue.append(dict(data))
        what = {"exchange": f"Load {str(data.get('grade')).upper()} 교체", "restock": "보충",
                "overpack": f"오버팩 #{data.get('unit')} -> 격리 저장"}[kind]
        self.log(f"[intake] 지게차 요청 {rid}: {what}")
        return []

    def on_event(self, data: Dict) -> None:
        if str(data.get("run") or "") != self.run:
            return
        name = data.get("event")
        if name not in ("MISSION_DONE", "MISSION_FAILED"):
            return
        mission = self.outstanding.pop(str(data.get("id") or ""), None)
        self.done += 1
        self.history = (self.history + [dict(id=data.get("id"), mission=data.get("mission"), event=name)])[-20:]
        if name == "MISSION_FAILED":                    # Isaac Sim 은 그 뒤 교체를 대역이 함: 남은 일을 내지 않음
            self.failed = f"{data.get('mission')} 실패 ({data.get('step')}): {data.get('reason')}"
            self.queue.clear()
            self.outstanding.clear()
            self.log(f"[intake] 지게차 임무 실패: {self.failed} -> 이 재생에서는 임무를 더 내지 않습니다")
        elif mission is not None:
            self.log(f"[intake] 지게차 임무 {data.get('id')} 끝")

    def set_hold(self, held: bool) -> None:
        self.held = bool(held)

    @property
    def busy(self) -> bool:
        return bool(self.outstanding)

    def active_lanes(self) -> List[str]:
        """현재 지게차가 수행 중인 임무가 점유하는 보관 구역 레인 목록(`CLEAN`, `QUARANTINE`)."""
        lanes: Set[str] = set()
        for m in self.outstanding.values():
            kind = str(m.get("kind") or "")
            if kind == "exchange":
                lanes.add("CLEAN")
            elif kind == "overpack":
                lanes.add("QUARANTINE")
        return sorted(lanes)

    def poll(self, blocked_lanes: Sequence[str] = ()) -> List[Dict]:
        """지금 보낼 임무: 교체·오버팩은 해당 보관 레인이 순찰 로봇으로 잠기지 않았을 때, 보충은 빈 상태일 때."""
        if self.held or self.failed is not None or self.run is None:
            return []
        blocked = {str(x).upper() for x in (blocked_lanes or ())}
        out, keep = [], []
        for req in self.queue:
            if req["kind"] == "exchange":
                if "CLEAN" in blocked:
                    keep.append(req)
                else:
                    out.append(self._exchange(req))
            elif req["kind"] == "overpack":
                if "QUARANTINE" in blocked:
                    keep.append(req)
                else:
                    out.append(self._overpack(req))
            elif not self.outstanding and not out:
                out.append(self._restock(req))
            else:
                keep.append(req)
        self.queue = keep
        return out

    def _send(self, req: Dict, mission: Dict) -> Dict:
        self.seq += 1
        mission = dict(mission, id=f"{mission['id']}-{self.seq}", run=self.run, request=req["id"], by="nuclear_manager")
        self.outstanding[mission["id"]] = mission
        self.answered[req["id"]] = mission
        self.sent += 1
        return mission

    def _exchange(self, req: Dict) -> Dict:
        grade = str(req["grade"]).upper()
        slots = [list(map(float, s)) for s in req["slots"]]
        levels = max(1, int(req.get("levels") or 1))
        cursor = self.cursor.get(grade, 0)
        fixed = req.get("fixed") or ()
        fifo = req.get("fifo") or ()
        if levels > 1:                                  # 2 층 적재: 칸 바닥 -> 같은 칸 2 층 -> 다음 칸
            occupied = req.get("occupied_levels")
            if occupied is None:
                occupied = [(s, 0) for s in req.get("occupied") or []]
            slot, level = choose_position(len(slots), levels, occupied, cursor, fixed=fixed, fifo=fifo)
            self.cursor[grade] = slot * levels + level + 1
        else:
            slot, level = choose_slot(slots, req.get("occupied") or [], cursor, fifo=fifo), 0
            self.cursor[grade] = slot + 1
        mission = self._send(req, dict(kind="exchange", grade=grade, slot=slot, level=level, slot_xy=slots[slot],
                                       dock_xy=[float(v) for v in req["dock_xy"]], id=f"EXCHANGE_{grade}"))
        self.log(f"[intake] 지게차 임무 {mission['id']}: Load {grade} -> 저장 구역 {grade} 칸 {slot}{' 2 층' if level else ''}")
        return mission

    def _overpack(self, req: Dict) -> Dict:
        zone = str(req.get("zone") or "Q1").upper()
        slots = [list(map(float, s)) for s in req["slots"]]
        cursor = self.cursor.get(zone, 0)
        slot = choose_slot(slots, req.get("occupied") or [], cursor, fifo=req.get("fifo") or ())
        self.cursor[zone] = slot + 1
        mission = self._send(req, dict(kind="overpack", zone=zone, slot=slot, slot_xy=slots[slot],
                                       dock_xy=[float(v) for v in req["dock_xy"]], unit=req.get("unit"), id=f"OVERPACK_{zone}"))
        self.log(f"[intake] 지게차 임무 {mission['id']}: 오버팩 #{req.get('unit')} -> 격리 저장 {zone} 칸 {slot}")
        return mission

    def _restock(self, req: Dict) -> Dict:
        mission = self._send(req, dict(kind="restock", id="RESTOCK"))
        self.log(f"[intake] 지게차 임무 {mission['id']}: 보충 스택 채우기")
        return mission

    def status(self) -> Dict:
        return dict(run=self.run, held=self.held, failed=self.failed, waiting=[r["id"] for r in self.queue],
                    outstanding=sorted(self.outstanding), active_lanes=self.active_lanes(),
                    sent=self.sent, done=self.done,
                    next_slot={g: c for g, c in self.cursor.items()}, recent=list(self.history[-5:]))


# ---------------------------------------------------------------------- 순찰 점검 목록 (rclpy 없이)
def _row_split_y(slots: Sequence) -> float:
    """nuclear_fleet_nav.pallet_inspection.row_split_y 와 같음: 앞줄 · 뒷줄을 가르는 y (한 줄이면 모두 앞줄)."""
    low, high = min(float(s[1]) for s in slots), max(float(s[1]) for s in slots)
    return high + 1.0 if high - low < 0.5 else (low + high) / 2.0


def _candidate_slots(zcfg: Dict) -> List[Tuple[float, float]]:
    """구역의 물리 칸 번호: slots_xy (시설 모형 팔레트) 다음 바닥 구획선 (같은 자리는 한 번). 순찰 쪽 _zone_candidate_slots_xy 와 같음."""
    out: List[Tuple[float, float]] = []
    for raw in (*(zcfg.get("slots_xy") or ()), *(zcfg.get("floor_slot_markers_xy") or ())):
        xy = (float(raw[0]), float(raw[1]))
        if not any(abs(xy[0] - x) ** 2 + abs(xy[1] - y) ** 2 < 0.35 ** 2 for x, y in out):
            out.append(xy)
    return out


def patrol_slot_manifest(facility_zones: Dict, storage: Optional[Dict]) -> Dict:
    """순찰 로봇의 점검 목록 (/patrol/manager/slot_manifest, {"slots": [...]}) = 시설 모형 팔레트 + 지게차가 놓은 것.

    storage 는 Isaac Sim 의 forklift/storage ({"pallets": [{zone, slot, level, xy, kind, drums: [{serial, dx, dy}]}]}).
    칸 번호 (slot_index) 는 구역의 slots_xy 다음 바닥 구획선 순서이고, 같은 칸의 층 수가 tiers 입니다.
    expected_serials 는 순찰의 촬영 순서 (층마다 바깥 면 왼쪽 · 오른쪽, 안쪽 면 왼쪽 · 오른쪽) 로 채웁니다."""
    zones = facility_zones.get("storage_zones") or {}
    records: Dict[Tuple[str, int], Dict] = {}
    for zone, zcfg in zones.items():
        tiers = list(zcfg.get("slot_tiers") or ())
        for i, xy in enumerate(zcfg.get("slots_xy") or ()):
            n = max(1, int(tiers[i])) if zone in ("A", "B") and i < len(tiers) else 1
            records[(zone, i)] = dict(zone=zone, slot_index=i, xy=[float(xy[0]), float(xy[1])], tiers=n, occupied=True,
                                      source="facility")
    grouped: Dict[Tuple[str, int], Dict] = {}
    for p in (storage or {}).get("pallets") or []:
        zone = str(p.get("zone", "")).upper()
        if zone not in zones or p.get("xy") is None:
            continue
        x, y = float(p["xy"][0]), float(p["xy"][1])
        cands = _candidate_slots(zones[zone])
        near = [i for i, (cx, cy) in enumerate(cands) if (cx - x) ** 2 + (cy - y) ** 2 < 0.5 ** 2]
        idx = near[0] if near else len(cands) + int(p.get("slot", 0))
        g = grouped.setdefault((zone, idx), dict(xy=[round(x, 3), round(y, 3)], levels={}))
        g["levels"][int(p.get("level", 0))] = p
    for (zone, idx), g in grouped.items():
        zcfg = zones[zone]
        prev = records.get((zone, idx))
        tiers = max(int(prev["tiers"]) if prev else 0, max(g["levels"]) + 1)
        src = "facility+forklift" if (prev and prev.get("source") == "facility") else "forklift"
        rec = dict(zone=zone, slot_index=idx, xy=g["xy"], tiers=tiers, occupied=True, source=src)
        layout = zcfg.get("slots_xy") or []
        if zone in ("A", "B"):
            outer_sign = -1.0 if not layout or g["xy"][1] < _row_split_y(layout) else 1.0
            serials = [""] * (4 * tiers)
            for level, p in g["levels"].items():
                drums = [d for d in p.get("drums") or [] if d.get("serial")]
                outer = sorted((d for d in drums if float(d.get("dy", 0.0)) * outer_sign > 0.0), key=lambda d: float(d.get("dx", 0.0)))
                inner = sorted((d for d in drums if float(d.get("dy", 0.0)) * outer_sign <= 0.0), key=lambda d: float(d.get("dx", 0.0)))
                for k, d in enumerate(outer[:2]):
                    serials[4 * level + k] = str(d["serial"])
                for k, d in enumerate(inner[:2]):
                    serials[4 * level + 2 + k] = str(d["serial"])
            if any(serials):
                rec["expected_serials"] = serials
        records[(zone, idx)] = rec
    return dict(slots=[records[k] for k in sorted(records)], source="nuclear_manager")


# ---------------------------------------------------------------------- 웹 브리지 (rclpy 없이)
def relay_topics(prefix: str, sim: str, cameras: Sequence[str], gate_topic: str, pickup_topic: str) -> Dict[str, Tuple[str, str]]:
    """웹 브리지로 넘길 것: 이름 -> (받는 토픽, 내보낼 토픽). 웹 브리지의 logic/topics.py (source_topics) 와 같은 이름."""
    out = dict(sim=(f"{sim}/monitor", f"{prefix}/sim"), layout=(f"{sim}/layout", f"{prefix}/layout"),
               gate=(gate_topic, f"{prefix}/gate_verdict"), pickup=(pickup_topic, f"{prefix}/cam2/verdict"))
    out.update({f"reply:{c}": (f"/intake/{c}/inspection_reply", f"{prefix}/{c}/inspection_reply") for c in cameras})
    return out


# ---------------------------------------------------------------------- ROS 2 (manager_node 위)
class IntakeLink:
    """manager_node 에 반입 라인 토픽 · 서비스를 엽니다. 파라미터는 intake_* (manager.launch.py 참고)."""

    PARAMS = dict(intake_auto_start=True, intake_interval_s=0.0, intake_count=-1, intake_status_hz=1.0,
                  intake_sim_namespace="/intake/sim", intake_manager_namespace="/intake/manager",
                  intake_conveyor_status_topic="/intake/conveyor/status",
                  intake_conveyor_drum_topic="/intake/conveyor/drum_status",
                  intake_monitor_prefix="/manager/monitor", intake_monitor_cameras=["cam1", "entrance"],
                  intake_gate_verdict_topic="/intake/conveyor/gate_verdict", intake_pickup_topic="/intake/cam2/verdict",
                  intake_patrol_manifest_topic="/patrol/manager/slot_manifest", intake_patrol_manifest_period_s=5.0)

    def __init__(self, node, *, facility_latched: Callable[[], bool] = lambda: False):
        from rcl_interfaces.msg import ParameterDescriptor
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        from nuclear_interfaces.msg import DrumVerdict, IntakeDrumStatus

        self.node, self._String = node, String
        self.facility_latched = facility_latched
        self.log = node.get_logger()
        self._lock = threading.RLock()
        group = MutuallyExclusiveCallbackGroup()
        dynamic = ParameterDescriptor(dynamic_typing=True)      # interval_s:=4 처럼 정수로 줘도 받도록
        p = {name: node.declare_parameter(name, default, dynamic).value for name, default in self.PARAMS.items()}
        interval, count = float(p["intake_interval_s"]), int(p["intake_count"])
        sim = str(p["intake_sim_namespace"]).rstrip("/")
        ns = str(p["intake_manager_namespace"]).rstrip("/")
        prefix = str(p["intake_monitor_prefix"]).rstrip("/")
        self.line = LineControl(run=bool(p["intake_auto_start"]), interval_s=interval, count=count,
                                estop=bool(facility_latched()))
        self.forklift = ForkliftDispatch(log=self.log.info)
        self.forklift.set_hold(self.line.estop)
        self._lane_hold_since: Dict[str, float] = {}
        self._lane_hold_logged: Set[str] = set()
        self.relayed: Dict[str, int] = {}

        def qos(depth: int, latched: bool = False) -> QoSProfile:
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)

        # 컨베이어
        self.mode_pub = node.create_publisher(String, f"{ns}/line_mode", qos(1, latched=True))
        self.status_pub = node.create_publisher(String, f"{ns}/status", qos(5))
        node.create_subscription(String, str(p["intake_conveyor_status_topic"]), self._on_conveyor_status, qos(5),
                                 callback_group=group)
        node.create_subscription(IntakeDrumStatus, str(p["intake_conveyor_drum_topic"]), self._on_drum, qos(100),
                                 callback_group=group)
        for name, handler in (("start", self._srv_start), ("stop", self._srv_stop), ("estop", self._srv_estop),
                              ("reset", self._srv_reset)):
            node.create_service(Trigger, f"{ns}/{name}", handler, callback_group=group)
        # 지게차
        self.mission_pub = node.create_publisher(String, f"{sim}/forklift/mission", qos(100))
        node.create_subscription(String, f"{sim}/forklift/request", self._on_forklift_request, qos(100), callback_group=group)
        node.create_subscription(String, f"{sim}/forklift/events", self._on_forklift_event, qos(100), callback_group=group)
        node.create_subscription(String, f"{sim}/forklift/layout", self._on_forklift_layout, qos(1, latched=True),
                                 callback_group=group)
        # 저장 칸 장부 (Isaac Sim) -> 순찰 로봇 점검 목록. 받은 적이 없으면 보내지 않음 (순찰은 facility_zones.yaml 을 씀)
        self.facility_zones = dict(getattr(node, "facility_zones", None) or {})
        self.patrol_manifest: Optional[Dict] = None
        pub = getattr(node, "patrol_manifest_pub", None)
        topic = str(p["intake_patrol_manifest_topic"])
        self.patrol_manifest_pub = pub if pub is not None and pub.topic_name == topic else node.create_publisher(String, topic, 10)
        node.create_subscription(String, f"{sim}/forklift/storage", self._on_forklift_storage, qos(1, latched=True),
                                 callback_group=group)
        node.create_timer(max(0.5, float(p["intake_patrol_manifest_period_s"])), self._publish_patrol_manifest, callback_group=group)
        # 웹 브리지: 받은 메시지를 그대로 <prefix>/... 로
        topics = relay_topics(prefix, sim, [str(c) for c in p["intake_monitor_cameras"]], str(p["intake_gate_verdict_topic"]),
                              str(p["intake_pickup_topic"]))
        for name, (source, target) in topics.items():
            msg_type = DrumVerdict if name == "pickup" else String
            profile = qos(1, latched=True) if name == "layout" else qos(50 if name in ("gate", "pickup") else 100)
            self._relay(msg_type, source, target, profile, group)
        node.create_timer(1.0 / max(0.1, float(p["intake_status_hz"])), self._publish_status, callback_group=group)
        node.create_timer(0.5, self._dispatch, callback_group=group)
        self._publish_mode()
        self.log.info(f"[intake] 반입 라인 연결: 컨베이어 {ns}/*, 지게차 {sim}/forklift/request -> mission, "
                      f"웹 브리지 {prefix}/* ({'운전' if self.line.run else '멈춤'}으로 시작, 투입 간격 "
                      f"{self.line.interval_s or 'Isaac Sim 설정'}, 개수 "
                      f"{self.line.count if self.line.count is not None else 'Isaac Sim 설정'})")

    # ------------------------------------------------------------------ 시설 비상정지 (manager_node 가 부름)
    def facility_estop(self, reason: str) -> None:
        with self._lock:
            self.line.trip(f"FACILITY:{reason}")
            self.forklift.set_hold(True)
            self._publish_mode()
        self.log.warn(f"[intake] 시설 비상정지 ({reason}) -> 반입 라인 비상 정지, 지게차 새 임무 멈춤")

    def facility_reset(self) -> None:
        with self._lock:
            if not self.line.estop:
                return
            self.line.reset()
            self.forklift.set_hold(False)
            self._publish_mode()
        self.log.info("[intake] 시설 리셋 -> 반입 라인 비상 정지 풀림 (운전은 멈춘 채, /intake/manager/start 로 다시)")

    def snapshot(self) -> Dict:
        with self._lock:
            line = self.line.status()
            return dict(run=line["run"], estop=line["estop"], estop_reason=line["estop_reason"], session=line["session"],
                        conveyor_ready=line["conveyor_ready"], fed=line["fed"], finished=line["finished"],
                        on_line=len(line["on_line"]), palletized=len(line["palletized"]), packed=len(line["packed"]),
                        lost=len(line["lost"]), forklift=self.forklift.status(), monitor_relayed=dict(self.relayed))

    # ------------------------------------------------------------------ 컨베이어
    def _publish_mode(self) -> None:
        self.mode_pub.publish(self._String(data=json.dumps(self.line.mode())))

    def _answer(self, response, result: Tuple[bool, str]):
        response.success, response.message = result
        return response

    def set_running(self, running: bool) -> Tuple[bool, str]:
        """웹과 ROS 서비스가 같은 운전 규칙·비상정지 확인을 사용합니다."""
        with self._lock:
            result = self.line.start(facility_latched=bool(self.facility_latched())) if running else self.line.stop()
            self._publish_mode()
        self.log.info(f"[intake] {'start' if running else 'stop'}: {result[1]}")
        return result

    def _srv_start(self, request, response):
        return self._answer(response, self.set_running(True))

    def _srv_stop(self, request, response):
        return self._answer(response, self.set_running(False))

    def _srv_estop(self, request, response):
        with self._lock:
            result = self.line.trip("LINE_ESTOP")
            self.forklift.set_hold(True)
            self._publish_mode()
        self.log.warn("[intake] 반입 라인 비상 정지")
        return self._answer(response, result)

    def _srv_reset(self, request, response):
        with self._lock:
            result = self.line.reset(facility_latched=bool(self.facility_latched()))
            if result[0]:
                self.forklift.set_hold(False)
            self._publish_mode()
        self.log.info(f"[intake] reset: {result[1]}")
        return self._answer(response, result)

    @staticmethod
    def _json(msg) -> Optional[Dict]:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return None
        return data if isinstance(data, dict) else None

    def _on_conveyor_status(self, msg) -> None:
        status = self._json(msg)
        if status is None:
            return
        with self._lock:
            note = self.line.on_conveyor_status(status)
        if note:
            self.log.info(f"[intake] {note}")

    def _on_drum(self, msg) -> None:
        fields = ("session", "drum_index", "stage", "route", "exit_route", "ok", "taken_by", "detail", "serial")
        with self._lock:
            said = self.line.on_drum({name: getattr(msg, name) for name in fields})
        if said:
            # rclpy 는 한 줄에서 로그 등급을 바꿔 부르면 ValueError 를 냅니다: 등급마다 부르는 줄을 따로 둡니다.
            if said[0] == "warn":
                self.log.warn(f"[intake] {said[1]}")
            else:
                self.log.info(f"[intake] {said[1]}")

    def _publish_status(self) -> None:
        with self._lock:
            status = dict(self.line.status(), forklift=self.forklift.status(), monitor_relayed=dict(self.relayed))
        self.status_pub.publish(self._String(data=json.dumps(status, ensure_ascii=False)))

    # ------------------------------------------------------------------ 지게차
    def _send_missions(self, missions: List[Dict]) -> None:
        for mission in missions:
            self.mission_pub.publish(self._String(data=json.dumps(mission, ensure_ascii=False)))

    def _on_forklift_request(self, msg) -> None:
        data = self._json(msg)
        if data is None:
            return
        try:
            with self._lock:
                again = self.forklift.on_request(data)
        except ValueError as exc:
            self.log.warn(f"[intake] 지게차 요청을 버립니다: {exc}")
            return
        self._send_missions(again)
        self._dispatch()

    def _on_forklift_event(self, msg) -> None:
        data = self._json(msg)
        if data is None:
            return
        with self._lock:
            self.forklift.on_event(data)
        self._dispatch()

    def _on_forklift_layout(self, msg) -> None:
        data = self._json(msg)
        if data is not None:
            with self._lock:
                self.forklift.on_layout(data)

    def _on_forklift_storage(self, msg) -> None:
        data = self._json(msg)
        if data is None or not self.facility_zones:
            return
        manifest = patrol_slot_manifest(self.facility_zones, data)
        with self._lock:
            changed = manifest != self.patrol_manifest
            self.patrol_manifest = manifest
        if changed:
            added = sum(1 for s in manifest["slots"] if s.get("source") == "forklift")
            self.log.info(f"[intake] 순찰 점검 목록: 저장 칸 {len(manifest['slots'])} 곳 (지게차가 놓은 칸 {added})")
            self._publish_patrol_manifest()

    def _publish_patrol_manifest(self) -> None:
        with self._lock:
            manifest = self.patrol_manifest
        if manifest is not None:
            self.patrol_manifest_pub.publish(self._String(data=json.dumps(manifest, ensure_ascii=False)))

    def _blocked_storage_lanes_for_forklift(self) -> Set[str]:
        """순찰 로봇이 공유 보관 레인 내부를 점검 중이면 퇴출할 때까지(최대 PATROL_LANE_HOLD_MAX_S) 지게차 배차를 보류합니다."""
        safety = getattr(self.node, "safety_engine", None)
        if safety is None or not self.facility_zones:
            return set()
        now = time.monotonic()
        hb = getattr(safety, "_last_patrol_heartbeat_t", None)
        pstat = getattr(safety, "patrol_status", None) or {}
        fsm = str(pstat.get("fsm_state") or "OFFLINE").upper()
        if fsm in ("OFFLINE", "ESTOP", "FAULT") or not bool(pstat.get("amcl_ok", True)):
            self._lane_hold_since.clear()
            self._lane_hold_logged.clear()
            return set()
        if hb is not None and (now - float(hb)) > 10.0:
            self._lane_hold_since.clear()
            self._lane_hold_logged.clear()
            return set()
        xy = (getattr(safety, "robot_positions_xy", None) or {}).get("nova_carter") or pstat.get("position_xy")
        raw_occupied = patrol_occupied_storage_lanes(self.facility_zones, xy, patrol_fsm=fsm)
        needed: Set[str] = set()
        for req in self.forklift.queue:
            if req.get("kind") == "exchange":
                needed.add("CLEAN")
            elif req.get("kind") == "overpack":
                needed.add("QUARANTINE")
        effective: Set[str] = set()
        for lane in ("CLEAN", "QUARANTINE"):
            if lane in raw_occupied and lane in needed:
                t0 = self._lane_hold_since.setdefault(lane, now)
                if (now - t0) <= PATROL_LANE_HOLD_MAX_S:
                    effective.add(lane)
                    if lane not in self._lane_hold_logged:
                        self._lane_hold_logged.add(lane)
                        self.log.info(f"[intake] 순찰 로봇이 {lane} 구역 내 주행/점검 중 -> 퇴출 확인 후 지게차 진입하도록 배차 대기")
            else:
                self._lane_hold_since.pop(lane, None)
                self._lane_hold_logged.discard(lane)
        return effective

    def _dispatch(self) -> None:
        # 지게차는 순찰 로봇을 기다리지 않고 항상 우선 즉시 배차합니다.
        # active_lanes 는 /intake/manager/status 로 계속 발행해 순찰 로봇이 비켜 서도록 합니다.
        with self._lock:
            missions = self.forklift.poll()
        self._send_missions(missions)

    # ------------------------------------------------------------------ 웹 브리지
    def _relay(self, msg_type, source: str, target: str, profile, group) -> None:
        pub = self.node.create_publisher(msg_type, target, profile)
        self.relayed[target] = 0

        def forward(msg) -> None:
            pub.publish(msg)
            self.relayed[target] += 1

        self.node.create_subscription(msg_type, source, forward, profile, callback_group=group)
