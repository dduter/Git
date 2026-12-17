"""반입 라인 팔레트 교체의 Forklift B 구동 (forklift_cell.ForkliftCell 이 vehicle: forklift_b 면 씀).

ForkliftCell 은 문 · 라이트 커튼 · 저장 칸 장부 · ARM #1 보충 · 오버팩 묶음 · 팔레트 옮기기를 그대로 하고, 지게차를 움직이는
부분만 이 파일의 _ForkliftB 가 맡습니다. 차체는 같은 NVIDIA Forklift C USD 이고 (재생용 USD 를 만들 때 놓음), 그 위의 제어가
forklift_b 의 것입니다:
  ForkliftAutonomousPlanner (forklift_b/forklift_safety.py)  임무별 호 · 직선 경로, 도킹 정렬 · 재진입, 2 층 적재, 여유거리 검사,
                                                             Load A/B 우선 · A 와 B 를 한 번씩 옮긴 뒤 오버팩 한 번
  ForkliftSafetySupervisor                                    하중 · 삽입 확인 · 정지 상태 들기 · 속도 제한 · 비상 정지
  ForkliftRig (attach_existing)                               애커먼 조향 · 바퀴 속도 · 리프트 관절 구동
저장 칸 (칸 · 층) 은 ForkliftCell 이 고르고 (choose_position), 그 칸 자리를 계획기에 넘깁니다 (slot_xy).

ForkliftCell 이 쓰는 모양 (forklift_cell._ForkliftC 와 같음):
  plant   state() · origin (USD 원점 x, y, 방향 rad) · lift_q (리프트 관절) · apply()
  driver  add() · step() · busy · mission_names() · set_obstacles() · set_others() · abort() · summary() · close()
  missions  인터록 · 커튼 판정의 차체 · 포크 기하 (forklift_cell.Missions, 같은 차체라 Forklift C 값 그대로)
계획기 이벤트를 ForkliftCell 이벤트로 바꿉니다:
  포크를 넣기 시작 (Load)        -> STAGE_DOCK_PALLET (팔레트 · 드럼을 그 자리에 굳힘: 캐리지가 고정된 윗판에 걸리지 않게)
  PICK_DOCK_PALLET               -> PICK_DOCK_PALLET
  2 층에 올릴 높이로 든 뒤       -> STACK_OVER (rest_z: 아래 드럼 위)
  DROP_AT_STORAGE                -> DROP_AT_STORAGE (zone, slot_index, level, drop_xy)
  포크를 넣기 시작 (출구 도크)   -> OVERPACK_READY
  PICK_EXIT_OVERPACK             -> PICK_OVERPACK
  DROP_AT_QUARANTINE             -> DROP_OVERPACK
  임무 끝 · 도킹 실패            -> MISSION_DONE · MISSION_FAILED
Isaac Sim 파이썬에서만 import 합니다 (ForkliftRig 가 isaacsim 을 씀).
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional, Tuple

from .forklift_drive import DriveOut

VEHICLE_NAME = "Forklift B"


def _sys_path() -> None:
    from .forklift_cell import _sys_path as sp

    sp()


class _BPlant:
    """관절은 driver.step 안의 ForkliftRig.step 이 씀. 여기서는 자세 · 리프트만 읽어 ForkliftCell 에 줌."""

    def __init__(self, rig):
        self.rig = rig
        self.origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.lift_q = 0.0

    def state(self):
        (x, y), heading = self.rig.get_world_xy_and_heading()   # Forklift C: 포크 방향 = USD +X = 원점 방향
        self.origin = (float(x), float(y), float(heading))
        self.lift_q = float(self.rig.forklift.get_joint_positions()[self.rig.lift_idx])
        return self.origin

    def apply(self, v_ref: float, steer_cmd: float, lift_target: float, dt: float) -> None:
        pass                                                     # ForkliftRig.step 이 이미 씀


class _BDriver:
    def __init__(self, rig, cell, log: Callable[[str], None]):
        self.rig, self.cell, self.log = rig, cell, log
        self.planner = rig.auto_planner
        self.n_boxes, self.added = 0, {"planner": "forklift_b"}
        self._specs: Dict[str, Dict] = {}                        # 계획기 임무 이름 -> ForkliftCell 임무
        self._ids: List[str] = []
        self._done_seen = 0
        self._staged: set = set()                                # 이번 임무에서 굳힌 것 (load 등급 · overpack)
        self._stack_told: set = set()
        self._fault_told = ""
        self.failed: List[str] = []
        self._frame = 0
        self._static_pallets_added = False

    # ---------------------------------------------------------------- 임무
    def add(self, mission: Dict) -> str:
        kind = str(mission.get("kind"))
        if kind == "exchange":
            g = str(mission["grade"]).upper()
            cmd = {"action": "DIRECT_TO_STORAGE", "dock": f"LOAD_{g}", "target_zone": g, "target_slot": int(mission["slot"]),
                   "slot_xy": list(mission["slot_xy"]), "stack": int(mission.get("level", 0)) > 0}
        elif kind == "overpack":
            cmd = {"action": "DELIVER_SEALED_OVERPACK", "target_zone": str(mission.get("zone", "Q1")).upper(),
                   "target_slot": int(mission["slot"]), "slot_xy": list(mission["slot_xy"])}
        else:
            raise ValueError(f"Forklift B 반입 라인은 {kind!r} 임무를 하지 않습니다 (forklift.restock 은 false 로 둠)")
        cmd["cell_id"] = str(mission.get("id") or kind)
        cmd["cell_level"] = int(mission.get("level", 0))
        res = self.planner.enqueue_mission_dict(cmd)
        if not res.get("ok"):
            raise RuntimeError(f"Forklift B 계획기가 임무를 받지 않음: {res}")
        self._ids.append(cmd["cell_id"])
        self.log(f"[intake] Forklift B 임무 {cmd['cell_id']}: {res.get('status')} ({res.get('mission', res.get('active_mission'))}, "
                 f"대기 {res.get('queued')})")
        return cmd["cell_id"]

    def abort(self, t: float, reason: str) -> None:
        self.planner.cancel()
        self.log(f"[intake] t={t:6.1f}s Forklift B 임무 취소: {reason}")

    @property
    def busy(self) -> bool:
        return self.planner.is_busy

    def mission_names(self) -> List[str]:
        if not self.planner.is_busy:
            return []
        active = [self.planner.active_mission_name] if self.planner.active_mission_name != "IDLE" else []
        return active + [str(m.get("cell_id") or m.get("action")) for m in self.planner.pending_missions]

    def set_obstacles(self, version: int, rects) -> None:     # 계획기는 자기 여유거리 지도를 씀 (_sync_clearance)
        pass

    def set_others(self, others) -> None:                      # 순찰 로봇이 지게차를 비킴 (ignore_amr)
        pass

    # ---------------------------------------------------------------- 여유거리 지도를 ForkliftCell 장부에 맞춤
    def _sync_clearance(self) -> None:
        cmap, cell = self.planner.clearance, self.cell
        size = float(cell.spec.pallet.size)
        if not self._static_pallets_added:                    # 시설 모형 팔레트 (순찰 점검용으로 저장 구역에 서 있음)
            hidden = bool((cell.spec.nav.get("forklift_b") or {}).get("hide_storage_mockups"))
            for zone, spec in (cell.cfg.get("storage_zones") or {}).items():
                if hidden and zone in ("A", "B", "Q2"):        # 이 USD 에서 끈 청정 · Q2 오버팩 모형 (그 자리에 지게차가 놓음)
                    continue
                for i, xy in enumerate(spec.get("slots_xy") or []):
                    cmap.set_pallet(("mock", str(zone), i), xy, size, f"Mock_{zone}{i}")
            self._static_pallets_added = True
        for g in ("A", "B"):
            dock = cell.docks.get(g)
            if dock is not None and dock is not cell.carried:
                cmap.set_pallet(("load", g), dock["xy"], size, f"Load{g}_Pallet")
            else:
                cmap.remove_pallet(("load", g))
        for key in [k for k in cmap.pallets if k and k[0] == "slot"]:
            cmap.remove_pallet(key)
        for (zone, slot, level), bundle in cell.storage.items():
            if level == 0:
                cmap.set_pallet(("slot", str(zone), int(slot)), bundle["xy"], 1.14 if bundle.get("rigid") else size,
                                "Stored_Overpack" if bundle.get("rigid") else "Stored_Pallet")

    # ---------------------------------------------------------------- 이벤트 바꾸기
    def _pre_events(self) -> List[Dict]:
        """포크를 넣기 시작할 때 (계획기 이벤트보다 먼저 와야 하는 것) · 2 층 높이로 든 뒤."""
        out: List[Dict] = []
        q = self.planner.queue
        # 한 번만 내는 이벤트는 임무마다 하나인 셀 임무 번호 (cell_id) 로 기억한다. 계획기 임무 이름 (DELIVER_OVERPACK_TO_Q1_SLOT_0 등)
        # 은 같은 칸을 다시 쓰면 되풀이되어, 세 번째 오버팩 (Q1 칸 0 재사용) 에서 OVERPACK_READY 를 내지 않아 지게차가 도크 앞에서
        # 영영 섰다 (2026-12-17)
        name = str((self.planner.active_mission_spec or {}).get("cell_id") or self.planner.active_mission_name)
        if len(q) > 1 and q[0].dock_heading_deg is not None and q[0].line_origin_xy is not None:
            nxt = q[1]
            if nxt.on_arrive_event == "PICK_DOCK_PALLET":
                g = str(nxt.event_meta.get("grade", "A")).upper()
                if (name, g) not in self._staged:
                    self._staged.add((name, g))
                    out.append(dict(event="STAGE_DOCK_PALLET", grade=g))
            elif nxt.on_arrive_event == "PICK_EXIT_OVERPACK" and (name, "Q") not in self._staged:
                self._staged.add((name, "Q"))
                meta = nxt.event_meta
                out.append(dict(event="OVERPACK_READY", grade="Q", zone=meta.get("zone", "Q1"), slot_index=meta.get("slot_index", 0)))
        # 출고 도크: 포크를 다 넣고 들기 시작하는 순간 오버팩을 포크에 붙인다. 계획기의 PICK_EXIT_OVERPACK 는 다 든 뒤에 나와,
        # 그동안 제자리에 굳힌 (kinematic) 팔레트를 포크가 뚫고 위로 나왔다 (2026-12-17). 닿는 높이 = 팔레트 윗판 아랫면 - 포크 윗면 (리프트 0)
        if (q and q[0].stationary and q[0].on_arrive_event == "PICK_EXIT_OVERPACK"
                and (name, "Q") in self._staged and (name, "QP") not in self._staged):
            from forklift_b.forklift_safety import OVERPACK_POCKET_TOP_M

            self._staged.add((name, "QP"))
            meta = q[0].event_meta
            pocket_top = float(self.planner.cfg["pallet_lanes"]["pallet_surface_z_m"]) + OVERPACK_POCKET_TOP_M
            out.append(dict(event="PICK_OVERPACK", grade="Q", zone=str(meta.get("zone", "Q1")), slot_index=int(meta.get("slot_index", 0)),
                            contact_lift=pocket_top - float(self.planner.fork_top_at_zero_m)))
        spec = self.planner.active_mission_spec or {}
        if spec.get("stack") and name not in self._stack_told and self.cell.carried is not None:
            from forklift_b.forklift_safety import STACK_CARRY_H_M

            if q and q[0].stationary and abs(float(q[0].fork_height_m) - STACK_CARRY_H_M) < 1e-6:
                from .forklift_cell import upper_heights

                self._stack_told.add(name)
                rest = upper_heights(self.cell.spec, self.cell.rig.missions.handling)["rest_z"]
                out.append(dict(event="STACK_OVER", grade=str(spec.get("target_zone", "A")), rest_z=float(rest)))
        return out

    def _convert(self, ev: Dict) -> List[Dict]:
        name = ev["event"]
        if name == "PICK_DOCK_PALLET":
            return [dict(event="PICK_DOCK_PALLET", grade=str(ev.get("grade", "A")).upper())]
        if name == "DROP_AT_STORAGE":
            spec = self.planner.active_mission_spec or {}
            level = 1 if ev.get("stack") else 0
            return [dict(event="DROP_AT_STORAGE", grade=str(ev.get("grade", "A")).upper(), zone=str(ev.get("zone")),
                         slot_index=int(ev.get("slot_index", 0)), level=int(spec.get("cell_level", level)),
                         drop_xy=[float(v) for v in ev.get("drop_xy", ev.get("pallet_xy"))])]
        if name == "PICK_EXIT_OVERPACK":
            cell_name = str((self.planner.active_mission_spec or {}).get("cell_id") or self.planner.active_mission_name)
            if (cell_name, "QP") in self._staged:                 # 들기 시작할 때 이미 붙였음 (_pre_events)
                return []
            return [dict(event="PICK_OVERPACK", grade="Q", zone=str(ev.get("zone", "Q1")), slot_index=int(ev.get("slot_index", 0)))]
        if name == "DROP_AT_QUARANTINE":
            return [dict(event="DROP_OVERPACK", grade="Q", zone=str(ev.get("zone", "Q1")), slot_index=int(ev.get("slot_index", 0)),
                         drop_xy=[float(v) for v in ev.get("drop_xy", ev.get("pallet_xy"))])]
        return []

    # ---------------------------------------------------------------- 제어 한 번
    def step(self, st, origin, lift_q: float, carried: bool, t: float, dt: float, hold: bool, **_) -> DriveOut:
        self._sync_clearance()
        self._frame += 1
        # 계획기가 이번 스텝에 낼 이벤트 앞에 와야 하는 것 (포크를 넣기 시작함) 을 먼저 본다
        events = self._pre_events()
        _, status = self.rig.step(dt, door_ctrl=None, patrol_carter_xy=None, frame_idx=self._frame, hold=hold)
        for ev in self.planner.pop_events():
            events += self._convert(ev)
        events += self._pre_events()
        notes: List[str] = []
        done = self.planner.completed_missions
        while self._done_seen < len(done):
            events.append(dict(event="MISSION_DONE", mission=done[self._done_seen]))
            self._done_seen += 1
        fault = self.planner.dock_fault
        if fault and fault != self._fault_told:
            self._fault_told = fault
            mission = self.planner.active_mission_name
            self.failed.append(mission)
            events.append(dict(event="MISSION_FAILED", mission=mission, step=len(self.planner.queue), reason=fault))
        status = dict(status or {}, missions=self.mission_names())
        return DriveOut(0.0, 0.0, float(lift_q), str(self.planner.active_mission_name), events, notes, status)

    def summary(self) -> Dict:
        return dict(mission=self.planner.active_mission_name, completed_missions=list(self.planner.completed_missions),
                    failed_missions=list(self.failed))

    def close(self) -> None:
        self.rig.close()


class _ForkliftB:
    """forklift_cell._ForkliftC 자리: plant · driver · missions."""

    remote = False

    def __init__(self, stage, spec, zones: Dict, cell, log: Callable[[str], None]):
        _sys_path()
        from forklift_b.forklift_rig import ForkliftRig

        from .forklift_cell import Missions

        self.missions = Missions(spec, zones)                   # 인터록 · 커튼 판정의 차체 기하 (같은 Forklift C 차체)
        b = (spec.nav.get("forklift_b") or {})
        self.rig = ForkliftRig(None, stage, zones, prim_path=spec.forklift_path, attach_existing=True,
                               speed_scale=float(b.get("speed_scale", 6.0)), ignore_amr=True, enable_sensors=False,
                               max_wheel_velocity_radps=float(b.get("max_wheel_velocity_radps", 5.0)))
        self.rig.initialize_after_reset()
        planner = self.rig.auto_planner                         # 짐을 든 호 · K 턴 속도 (forklift.yaml nav.forklift_b)
        planner.loaded_corner_speed_mps = float(b.get("loaded_corner_mps", planner.loaded_corner_speed_mps))
        planner.kturn_boost_max = float(b.get("kturn_boost_max", planner.kturn_boost_max))
        planner.turn_slow_deg = float(b.get("turn_slow_deg", planner.turn_slow_deg))
        self.plant = _BPlant(self.rig)
        self.driver = _BDriver(self.rig, cell, log)
        self.n_boxes, self.added = 0, {"planner": "forklift_b 호 · 직선 경로"}

    def close(self) -> None:
        self.driver.close()
