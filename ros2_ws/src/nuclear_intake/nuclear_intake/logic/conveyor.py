"""conveyor 노드의 판단 (rclpy 없이): Isaac Sim 의 센서 값 -> 벨트 · 분기 암 · 터널 · 레인 명령, 드럼 일 -> 경로 판정 · 작업.

  logic = ConveyorLogic(layout)
  cmd = logic.tick(seq, t, beams, tunnel=, lane=)   물리 스텝마다 (/intake/sim/beams): {"seq", "belts", "diverters", "estop",
                                                     "tunnel", "lane"}
  logic.want_feed(t) / feed_started() / feed_finished(ok, t, message)       투입
  logic.gate(event)          드럼이 스캐너 게이트를 지남. 카메라 판정을 기다리면 None (tick 이 판정되는 대로 take_decided 에 둠)
  logic.verdict(v)           카메라 노드의 판정 (DrumVerdict 를 dict 로)
  logic.take_decided()       정해진 경로 [(경로, 사유, 드럼)] (게이트에 들어온 순서대로)
  logic.at_pickup(event), take_cam2_requests(), take_arm1_goals()            ARM #1 (arm1)
  logic.at_stand(event), take_arm2_goals(), unit_event(event), packed(event), tunnel_left(event)      재포장 (repack)
  logic.seal_event(event)    체결 정지 지점의 오버팩 (seal 토픽): released 면 레인이 정지 지점을 풂
  logic.arm_result(task, index, result)                                      IntakeArmTask 결과
  logic.fed(event), logic.exited(event), logic.set_mode(run=, estop=, interval_s=, count=)

게이트 (cams): 카메라 판정이 다 올 때까지 (또는 gate_wait 초) 기다립니다. 기다리는 동안 본선 벨트를 세웁니다 (경로 요청 순서가
드럼 순서와 같아야 분기 암이 맞는 드럼에 열림). 검사 서버가 없다고 한 카메라뿐이면 드럼에 정해 둔 값(preset)을 씁니다
(Isaac Sim 안의 제어기가 서버 없이 돌 때와 같음).
비상 정지(estop): 모든 벨트 (터널 · 레인 포함)를 stop_time 동안 줄여 세우고 투입을 멈추고, Isaac Sim 은 로봇 팔을 그 자리에
멈춥니다. 분기 암 · 셔터 · 출구 문은 계속 제어합니다 (그 자리의 드럼이 엉뚱한 쪽으로 가거나 문이 드럼 위로 닫히지 않게).
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

from .feeding import Feeder
from .lane import LaneLogic
from .layout import LineLayout
from .line import LineController, OutfeedController
from .routing import available, decide
from .tunnel import TunnelLogic
from .verdicts import combine

STAGES = ("fed", "gating", "gated", "at_pickup", "exited", "lost", "palletized", "at_stand", "packed", "decon", "rejoined")


def _drum(index: int) -> Dict:
    return dict(index=int(index), serial="", stage="", route="", reasons=[], dose_measured_msvh=0.0, verdict_source="",
                exit_route="", sensor_exit="", taken_by="", ok=False, detail="", t=0.0, grade="", mass_kg=0.0,
                label_kind="", label_status="")


class ConveyorLogic:
    def __init__(self, layout: LineLayout, *, feed_retry_s: float = 0.5, pickup_checks: int = 3,
                 pickup_retry_s: float = 2.0, cam2_timeout_s: float = 3.0):
        self.layout = layout
        self.line = LineController(layout.junctions)
        self.outfeed = OutfeedController(layout.end_stop) if layout.end_stop is not None else None
        self.feeder = Feeder(layout.feed, retry_s=feed_retry_s)
        self.pickup_checks, self.pickup_retry_s, self.cam2_timeout_s = int(pickup_checks), float(pickup_retry_s), float(cam2_timeout_s)
        self.run = False
        self.estop = False
        self.last_t: Optional[float] = None
        self.last_seq: Optional[int] = None
        self.ticks = 0
        self.seq_gaps = 0
        self.belts: Dict[str, float] = {belt: 1.0 for belt in layout.belts}
        self.diverters: Dict[str, float] = {j.name: 0.0 for j in layout.junctions}
        self._override = {belt: 1.0 for belt in layout.belts}
        self._gate_hold = 1.0                   # 게이트 판정을 기다리는 동안 본선 (0 = 섬)
        self.records: Dict[int, Dict] = {}      # 모든 드럼 (번호 -> 기록)
        self.drums: Dict[int, Dict] = {}        # 본선 위 (아직 나가지 않은) 드럼
        self.finished: List[Dict] = []
        self._pass_to_drum: Dict[int, int] = {}
        self._line_done = 0
        # 게이트 (cams)
        self.verdicts: Dict[int, Dict[str, Dict]] = {}       # 드럼 -> {카메라: 판정}
        self._pending_gates: List[int] = []                  # 카메라 판정을 기다리는 드럼 (게이트에 들어온 순서)
        self._decided: List[Tuple[str, List[str], Dict]] = []
        self.gate_waits: List[float] = []                    # 게이트에서 기다린 시간 (시뮬레이션 초)
        self.gate_timeouts = 0
        # ARM #1 (arm1)
        self._pickups: Dict[int, Dict] = {}
        self._cam2_requests: List[Dict] = []
        self._arm1_goals: List[Dict] = []
        self._cam2_seq = 0
        # 재포장 (repack)
        rp = layout.repack
        self.tunnel = TunnelLogic(rp.tunnel) if rp is not None else None
        self.lane = LaneLogic(rp.lane, start_holding_at=0.0) if rp is not None else None
        self._repack_override = 1.0
        self._ship_due: Dict[int, float] = {}
        self.units: Dict[int, Dict] = {}
        self._arm2_goals: List[Dict] = []
        self.tunnel_drums: Dict[int, Dict] = {}
        # 볼트 체결 (bolts): 체결 정지 지점의 오버팩 (번호 -> 기록)
        self.seals: Dict[int, Dict] = {}

    @property
    def parts(self) -> Tuple[str, ...]:
        return self.layout.parts

    # ------------------------------------------------------------------ 모드
    def set_mode(self, *, run: Optional[bool] = None, estop: Optional[bool] = None, interval_s: Optional[float] = None,
                 count: Optional[int] = None) -> None:
        if run is not None:
            self.run = bool(run)
        if estop is not None:
            self.estop = bool(estop)
        self.feeder.set_plan(interval_s=interval_s if interval_s else None, count=count if count is not None and count >= 0 else None)

    # ------------------------------------------------------------------ 물리 스텝
    def tick(self, seq: int, t: float, beams: Dict[str, Dict[str, bool]], tunnel: Optional[Dict] = None,
             lane: Optional[Dict] = None) -> Dict:
        t = float(t)
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        if self.last_seq is not None and seq > self.last_seq + 1:
            self.seq_gaps += seq - self.last_seq - 1
        self.last_t, self.last_seq = t, int(seq)
        self.ticks += 1
        self._process_gates(t)
        self._process_pickups(t)
        self.diverters = self.line.update(t, dt, beams)
        belts = {belt: 1.0 for belt in self.layout.belts}
        end = self.layout.end_stop
        if self.outfeed is not None:
            belts["Outfeed"], belts["Main"] = self.outfeed.update(
                t, dt, beams.get(end.junction, {}).get(end.end_beam, False),
                beams.get(end.entry_junction, {}).get(end.entry_beam, False))
        down, up = dt / self.layout.stop_time, dt / self.layout.start_time
        for belt in belts:
            ramp = self._override[belt]
            self._override[belt] = max(0.0, ramp - down) if self.estop else min(1.0, ramp + up)
            belts[belt] = min(belts[belt], self._override[belt])
        hold = bool(self._pending_gates)
        self._gate_hold = max(0.0, self._gate_hold - down) if hold else min(1.0, self._gate_hold + up)
        belts["Main"] = min(belts["Main"], self._gate_hold)
        self.belts = belts
        self.feeder.advance(dt, belts["Main"])
        for record in self.line.done[self._line_done:]:      # 광전 센서로 확인한 나간 쪽
            index = self._pass_to_drum.pop(record.index, None)
            if index is not None and index in self.records:
                self.records[index]["sensor_exit"] = record.exited_via or ""
        self._line_done = len(self.line.done)
        cmd = dict(seq=int(seq), t=round(t, 6), belts={k: round(v, 6) for k, v in belts.items()},
                   diverters={k: round(v, 4) for k, v in self.diverters.items()}, estop=self.estop)
        if self.tunnel is not None and tunnel is not None:
            cmd.update(self._repack_tick(t, dt, tunnel, lane or {}))
        return cmd

    def _repack_tick(self, t: float, dt: float, tunnel: Dict, lane: Dict) -> Dict:
        rp = self.layout.repack
        ramp = self._repack_override
        self._repack_override = (max(0.0, ramp - dt / rp.tunnel.stop_time) if self.estop
                                 else min(1.0, ramp + dt / rp.tunnel.start_time))
        blocked = tunnel.get("stand_beam")
        factors = self.tunnel.update(t, dt, tunnel.get("drums") or [], bool(tunnel.get("mouth_busy")),
                                     None if blocked is None else bool(blocked))
        out = dict(tunnel=dict(belts={k: round(min(v, self._repack_override), 6) for k, v in factors.items()},
                               shutter=round(self.tunnel.shutter, 4)))
        for unit, due in sorted(self._ship_due.items(), key=lambda kv: kv[1]):
            if t >= due and not self.estop and self.lane.can_ship:
                self.lane.ship()
                del self._ship_due[unit]
                if unit in self.units:
                    self.units[unit]["ship_at"] = round(t, 3)
                break
        lane_factors = self.lane.update(t, dt, lane.get("pallets") or [])
        out["lane"] = dict(belts={k: round(min(v, self._repack_override), 6) for k, v in lane_factors.items()},
                           mode=self.lane.mode, door=round(self.lane.door, 4))
        if self.lane.spec.seal_b is not None:               # 체결 정지 지점에 팔레트를 잡아 둠 (Isaac Sim 의 lid_seal_runtime 이 읽음)
            out["lane"]["seal_hold"] = self.lane.seal_hold
        return out

    # ------------------------------------------------------------------ 투입
    def want_feed(self, t: float) -> bool:
        return self.feeder.due(t, self.run and not self.estop)

    def feed_started(self) -> None:
        self.feeder.started()

    def feed_finished(self, success: bool, t: float, message: str = "") -> None:
        self.feeder.finished(success, t, message)

    # ------------------------------------------------------------------ 드럼 일
    def _get(self, index: int) -> Dict:
        index = int(index)
        drum = self.records.get(index)
        if drum is None:
            drum = self.records[index] = _drum(index)
        if drum["stage"] in ("", "fed", "gating", "gated", "at_pickup"):
            self.drums[index] = drum
        return drum

    def fed(self, event: Dict) -> Dict:
        drum = self._get(event["index"])
        drum.update(stage="fed", serial=str(event.get("serial", "")), t=float(event.get("t", 0.0)),
                    grade=str(event.get("grade") or ""), mass_kg=float(event.get("mass_kg") or 0.0))
        return drum

    # ---- 게이트
    def gate(self, event: Dict) -> Optional[Tuple[str, List[str], Dict]]:
        """게이트 계측 + 외형 판정 입력 -> 경로. 카메라 판정을 기다리면 None."""
        drum = self._get(event["index"])
        drum.update(dose_measured_msvh=float(event["dose_measured_msvh"]), t=float(event.get("t", 0.0)))
        drum["_gate"] = dict(event)
        if self.layout.cameras is None or event.get("source") != "cameras":
            return self._decide(drum, event)
        drum.update(stage="gating", detail="카메라 판정 기다림")
        drum["_gate_deadline"] = float(event.get("t", 0.0)) + self.layout.cameras.gate_wait
        self._pending_gates.append(drum["index"])
        before = len(self._decided)
        self._process_gates(float(event.get("t", 0.0)))
        for route, reasons, decided in self._decided[before:]:
            if decided is drum:
                self._decided.remove((route, reasons, decided))
                return route, reasons, drum
        return None

    def verdict(self, v: Dict) -> None:
        """카메라 노드의 판정. stage gate 는 게이트 판정에, pickup (Cam2) 은 ARM #1 이 집을지에 씁니다."""
        index = int(v["drum_index"])
        if v.get("stage") == "pickup":
            self._pickup_verdict(index, v)
            return
        self.verdicts.setdefault(index, {})[str(v.get("camera"))] = dict(v)
        drum = self.records.get(index)
        if drum is not None and v.get("label_status") and not drum["label_status"]:
            drum.update(label_status=str(v["label_status"]), label_kind=str(v.get("label_kind") or ""))

    def _gate_complete(self, index: int) -> bool:
        got = self.verdicts.get(index, {})
        return all(camera in got for camera in self.layout.cameras.cameras)

    def _process_gates(self, t: float) -> None:
        while self._pending_gates:                           # 게이트에 들어온 순서대로만 정합니다
            index = self._pending_gates[0]
            drum = self.records.get(index)
            if drum is None:
                self._pending_gates.pop(0)
                continue
            timed_out = t >= drum["_gate_deadline"] - 1e-9
            if not (self._gate_complete(index) or timed_out):
                return
            self._pending_gates.pop(0)
            if timed_out and not self._gate_complete(index):
                self.gate_timeouts += 1
            self.gate_waits.append(max(0.0, t - drum["_gate"].get("t", t)))
            self._decided.append(self._decide_cameras(drum, t))

    def _decide_cameras(self, drum: Dict, t: float) -> Tuple[str, List[str], Dict]:
        cams = self.layout.cameras
        got = list(self.verdicts.get(drum["index"], {}).values())
        event = dict(drum["_gate"])
        if not any(v.get("server_ok") for v in got):         # 검사 서버 없이: 드럼에 정해 둔 값 (Isaac Sim 과 같음)
            preset = event.get("preset") or {}
            event.update(source="preset", damaged=preset.get("damaged"), contaminated=preset.get("contaminated"),
                         label_status=None, hits=[])
            why = "카메라 판정이 오지 않음" if not got else "검사 서버 없음"
            route, reasons, drum = self._decide(drum, event)
            drum["detail"] = f"{why} -> 드럼에 정해 둔 값"
            return route, reasons, drum
        judged = combine(got, cams.views(), cams.shape_enabled)
        label = judged["label"] or {}
        event.update(source="cameras", damaged=judged["damaged"], contaminated=judged["contaminated"],
                     label_status=label.get("status"), hits=judged["hits"], stain_hits=judged["stain_hits"],
                     missing=judged["missing"])
        if label.get("kind"):
            drum["label_kind"] = str(label["kind"])
        route, reasons, drum = self._decide(drum, event)
        if judged["missing"]:
            drum["detail"] = f"못 본 장면 {', '.join(judged['missing'])}"
        return route, reasons, drum

    def _decide(self, drum: Dict, event: Dict) -> Tuple[str, List[str], Dict]:
        dose = float(event["dose_measured_msvh"])
        route, reasons = decide(self.layout.routing, dose, event.get("damaged"), event.get("label_status"),
                                event.get("hits") or (), contaminated=event.get("contaminated"))
        route, note = available(route, self.line.routes)
        if note:
            reasons = reasons + [note]
        self._pass_to_drum[self.line.request(route)] = drum["index"]
        drum.update(stage="gated", route=route, reasons=list(reasons), dose_measured_msvh=dose,
                    verdict_source=str(event.get("source", "")), detail="")
        if event.get("label_status"):
            drum["label_status"] = str(event["label_status"])
        # 경로를 정한 외형 · 오염 · 라벨 판정 (gate_record 로 검사 모니터 브리지에 감). gate_source: Isaac Sim 이 게이트에서 알린
        # 판정 입력의 출처 (cameras = 카메라 노드가 판정, model = Isaac Sim 이 검사 서버에 직접, preset = 모델 없음)
        drum["judged"] = dict(gate_source=str((drum.get("_gate") or {}).get("source") or ""),
                              source=str(event.get("source", "")), damaged=event.get("damaged"),
                              contaminated=event.get("contaminated"), hits=[str(h) for h in event.get("hits") or ()],
                              stain_hits=[str(h) for h in event.get("stain_hits") or ()],
                              label_status=event.get("label_status") or None, missing=list(event.get("missing") or ()))
        return route, reasons, drum

    def gate_record(self, route: str, reasons, drum: Dict) -> Dict:
        """게이트 판정 하나 -> conveyor 노드의 ~/gate_verdict JSON (검사 모니터 브리지 ros2_ws/src/nuclear_intake_monitor_bridge 가 받음).
        경로 · 사유 · 선량 · 선량 한도와 경로를 정한 외형 · 오염 · 라벨 판정 (_decide 의 judged)."""
        return dict(index=int(drum["index"]), t=round(float(drum.get("t", 0.0)), 3), route=str(route),
                    reasons=[str(r) for r in reasons], dose_measured_msvh=float(drum["dose_measured_msvh"]),
                    dose_limit_msvh=float(self.layout.routing.dose_limit_msvh), label_kind=drum.get("label_kind") or None,
                    detail=str(drum.get("detail") or ""), **(drum.get("judged") or {}))

    def take_decided(self) -> List[Tuple[str, List[str], Dict]]:
        out, self._decided = self._decided, []
        return out

    # ---- 픽업 지점 (ARM #1)
    def decon_event(self, event: Dict) -> Dict:
        """설비 내부에서 세척하는 동안 드럼 장부를 유지하고 합류 뒤 픽업까지 이어갑니다."""
        drum = self._get(event["index"])
        rejoined = event["event"] == "decon_rejoined"
        drum.update(stage="rejoined" if rejoined else "decon", t=float(event.get("t", 0.0)),
                    detail="제염 후 본선 합류" if rejoined else "제염 세척·재측정 중")
        if event.get("decon"):
            drum["decon"] = dict(event["decon"])
        return drum

    def at_pickup(self, event: Dict) -> Dict:
        drum = self._get(event["index"])
        t = float(event.get("t", 0.0))
        drum.update(stage="at_pickup", t=t, detail=f"픽업 지점 정지 (오차 {float(event.get('error_m', 0.0)) * 1000.0:.0f} mm)")
        if self.layout.arm1 is not None:
            self._pickups[drum["index"]] = dict(state="settling", next_at=t + self.layout.arm1.settle, checks=0, request=None,
                                                pick_xy=None, note="")
        return drum

    def _grade(self, drum: Dict) -> str:
        """올릴 팔레트 등급: 라벨 판독 결과가 있으면 그것, 없으면 드럼을 뽑을 때 정한 등급 (palletizer.grade_of 와 같음)."""
        mapped = self.layout.arm1.grade_of_label.get(drum["label_kind"]) if drum["label_kind"] else None
        return mapped or drum["grade"] or self.layout.arm1.grades[0]

    def _process_pickups(self, t: float) -> None:
        pickup_cam = self.layout.cameras is not None and self.layout.cameras.pickup is not None
        for index, p in list(self._pickups.items()):
            drum = self.records.get(index)
            if drum is None:
                self._pickups.pop(index)
                continue
            if p["state"] == "settling" and t >= p["next_at"]:
                p["state"] = "checking" if pickup_cam else "ready"
                p["next_at"] = t
            if p["state"] == "checking" and p["request"] is None and t >= p["next_at"]:
                self._cam2_seq += 1
                p["request"], p["deadline"] = self._cam2_seq, t + self.cam2_timeout_s
                self._cam2_requests.append(dict(drum=index, request=self._cam2_seq))
            elif p["state"] == "checking" and p["request"] is not None and t >= p["deadline"]:
                self._pickup_failed(p, t, "Cam2 판정이 오지 않음")
            if p["state"] == "ready":
                p["state"] = "assigned"
                goal = dict(drum_index=index, serial=drum["serial"], grade=self._grade(drum), mass_kg=drum["mass_kg"],
                            pick_xy=p["pick_xy"])
                self._arm1_goals.append(goal)
                drum["detail"] = f"ARM #1 작업: Load {goal['grade']}" + (f" ({p['note']})" if p["note"] else "")

    def _pickup_failed(self, p: Dict, t: float, why: str) -> None:
        p["checks"] += 1
        p["request"] = None
        if p["checks"] >= self.pickup_checks:
            p.update(state="ready", note=f"Cam2 {p['checks']} 번 실패 ({why}) -> 드럼 자세로 집음")
        else:
            p["next_at"] = t + self.pickup_retry_s
            p["note"] = why

    def _pickup_verdict(self, index: int, v: Dict) -> None:
        p = self._pickups.get(index)
        if p is None or p["state"] != "checking" or p["request"] is None:
            return
        if v.get("pickup_measured"):
            p.update(state="ready", request=None, pick_xy=[float(v["pickup_x"]), float(v["pickup_y"])],
                     note="Cam2 로 잰 자리" + ("" if v.get("pickup_ok") else f", {v.get('detail', '허용치 밖')}"))
        else:
            self._pickup_failed(p, self.last_t or 0.0, str(v.get("detail") or "윗면을 맞추지 못함"))

    def take_cam2_requests(self) -> List[Dict]:
        out, self._cam2_requests = self._cam2_requests, []
        return out

    def take_arm1_goals(self) -> List[Dict]:
        out, self._arm1_goals = self._arm1_goals, []
        return out

    # ---- 재포장 (repack)
    def at_stand(self, event: Dict) -> Dict:
        drum = self.records.get(int(event["index"])) or self._get(event["index"])
        drum.update(stage="at_stand", t=float(event.get("t", 0.0)),
                    detail=f"핫셀 받침 정지 (오차 {float(event.get('error_m') or 0.0) * 1000.0:.0f} mm)")
        if event.get("mass_kg"):
            drum["mass_kg"] = float(event["mass_kg"])
        self.tunnel_drums[drum["index"]] = drum
        if self.layout.repack is not None:
            self._arm2_goals.append(dict(drum_index=drum["index"], serial=drum["serial"], mass_kg=drum["mass_kg"]))
        return drum

    def take_arm2_goals(self) -> List[Dict]:
        out, self._arm2_goals = self._arm2_goals, []
        return out

    def unit_event(self, event: Dict) -> None:
        unit, kind = int(event["unit"]), str(event.get("event"))
        u = self.units.setdefault(unit, dict(unit=unit, state="infeed", drum=None))
        u["state"] = kind
        if event.get("drum") is not None:
            u["drum"] = event["drum"]
        if kind == "filled" and self.layout.repack is not None and self.layout.repack.lid is None:
            self._ship_due[unit] = float(event.get("t", 0.0)) + self.layout.repack.seal_stand_in
        if kind == "lid_on" and self.layout.repack is not None:     # 덮개를 덮은 (또는 그만둔) 오버팩은 바로 내보냄
            u.update(lid_by=event.get("lid_by"), problem=event.get("problem"))
            self._ship_due[unit] = float(event.get("t", 0.0))
        if kind in ("shipped", "dropped"):
            self.units.pop(unit, None)
            self._ship_due.pop(unit, None)

    def packed(self, event: Dict) -> Dict:
        drum = self.records.get(int(event["index"])) or self._get(event["index"])
        drum.update(stage="packed", t=float(event.get("t", 0.0)), taken_by=str(event.get("by") or "arm2"),
                    detail="대역이 오버팩에 넣음" if event.get("by") == "stand_in_pack" else "ARM #2 가 오버팩에 넣음")
        self.tunnel_drums.pop(drum["index"], None)
        return drum

    def tunnel_left(self, event: Dict) -> Dict:
        drum = self.records.get(int(event["index"])) or self._get(event["index"])
        lost = event.get("lost")
        drum.update(stage="lost" if lost else "exited", t=float(event.get("t", 0.0)), ok=not lost,
                    taken_by=str(event.get("taken_by") or ""), detail=f"터널: {lost or '대역이 치움'}")
        self.tunnel_drums.pop(drum["index"], None)
        return drum

    # ---- 볼트 체결 (bolts)
    def seal_event(self, event: Dict) -> Dict:
        unit, kind = int(event["unit"]), str(event.get("event"))
        seal = self.seals.setdefault(unit, dict(unit=unit, drum=event.get("drum"), state="", detail="", sealed=None,
                                                bolts_seated=None, problem=None, result=None))
        seal["state"] = kind
        if kind == "finished":
            seal.update(sealed=bool(event.get("sealed")), bolts_seated=event.get("bolts_seated"), problem=event.get("problem"))
        elif kind == "released" and self.lane is not None and self.lane.spec.seal_b is not None:
            self.lane.seal_release()                        # 볼트 체결이 끝나 Isaac Sim 이 잡은 것을 풂 -> 문을 열고 출구로
        return seal

    def seal_feedback(self, unit: int, detail: str) -> None:
        if unit in self.seals and detail:
            self.seals[unit]["detail"] = str(detail)

    def seal_result(self, unit: int, result: Dict) -> None:
        seal = self.seals.setdefault(int(unit), dict(unit=int(unit), drum=None, state="", detail="", sealed=None,
                                                     bolts_seated=None, problem=None, result=None))
        seal["result"] = str(result.get("outcome", ""))
        seal["detail"] = str(result.get("detail", ""))

    # ---- 작업 결과
    def arm_result(self, task: str, index: int, result: Dict) -> Optional[Dict]:
        drum = self.records.get(int(index))
        if drum is None:
            return None
        outcome = str(result.get("outcome", ""))
        if task == "palletize":
            self._pickups.pop(drum["index"], None)
            if outcome == "placed":
                drum.update(stage="palletized", detail=f"Load {result.get('grade')} 자리 {result.get('slot')}")
            else:
                drum["detail"] = f"ARM #1: {outcome} {result.get('detail', '')}".strip()
        else:
            drum["detail"] = f"ARM #2: {outcome} {result.get('detail', '')}".strip()
        return drum

    def exited(self, event: Dict) -> Dict:
        drum = self._get(event["index"])
        lost = event.get("lost")
        exit_route = event.get("exit") or ""
        sensor = drum["sensor_exit"]
        ok = bool(not lost and exit_route == drum["route"] and (not sensor or sensor == drum["route"]))
        drum.update(stage="lost" if lost else "exited", exit_route=exit_route, taken_by=str(event.get("taken_by") or ""),
                    ok=ok, t=float(event.get("t", 0.0)), detail=str(lost or ""))
        self.drums.pop(drum["index"], None)
        if drum["index"] in self._pending_gates:              # 게이트 판정 전에 잃은 드럼
            self._pending_gates.remove(drum["index"])
        if lost or event.get("taken_by") != "external":
            self._pickups.pop(drum["index"], None)
        self.verdicts.pop(drum["index"], None)
        self.finished.append(drum)
        return drum

    # ------------------------------------------------------------------ 상태
    def status(self) -> Dict:
        done = self.finished
        out = dict(
            t=None if self.last_t is None else round(self.last_t, 3), seq=self.last_seq, ticks=self.ticks, seq_gaps=self.seq_gaps,
            run=self.run, estop=self.estop, parts=list(self.parts),
            feed=dict(fed=self.feeder.fed, count=self.feeder.plan.count, interval_s=self.feeder.plan.interval_s,
                      refused=self.feeder.refused, pending=self.feeder.pending, last_message=self.feeder.last_message),
            belts={k: round(v, 3) for k, v in self.belts.items()},
            diverters={k: round(v, 2) for k, v in self.diverters.items()},
            on_line=sorted(self.drums), finished=len(done),
            exits={route: sum(d["exit_route"] == route for d in done) for route in self.line.routes},
            lost=[d["index"] for d in done if d["stage"] == "lost"],
            wrong=[d["index"] for d in done if not d["ok"] and d["stage"] in ("exited", "lost")],
            spacing_violations=self.line.spacing_violations,
            end_stop=None if self.outfeed is None else self.outfeed.summary(),
        )
        if self.layout.cameras is not None:
            out["gate"] = dict(waiting=list(self._pending_gates), timeouts=self.gate_timeouts,
                               max_wait_s=round(max(self.gate_waits), 3) if self.gate_waits else None)
        if self.layout.arm1 is not None:
            out["pickup"] = {str(i): dict(state=p["state"], checks=p["checks"]) for i, p in self._pickups.items()}
        if self.seals:
            done = [s for s in self.seals.values() if s["sealed"] is not None]
            out["seal"] = dict(sealed=sum(bool(s["sealed"]) for s in done), partial=sum(not s["sealed"] for s in done),
                               at_stop=sorted(u for u, s in self.seals.items() if s["state"] == "at_seal_stop"),
                               last=[dict(unit=s["unit"], state=s["state"], result=s["result"], detail=s["detail"])
                                     for s in list(self.seals.values())[-5:]])
        if self.tunnel is not None:
            out["tunnel"] = dict(self.tunnel.summary(), drums=sorted(self.tunnel_drums))
            out["lane"] = dict(self.lane.summary(), units=sorted(self.units), ship_due={str(u): round(t, 2) for u, t in self._ship_due.items()})
        return out
