"""덮개 · 볼트 체결의 재생 중 동작 (Isaac Sim 안에서만 import). repack_runtime.OverpackCell 이 만들고 부릅니다.

오버팩마다:

  적재 지점 (ARM #2)
  0. stage     빈 오버팩이 적재 지점에 서면 그 오버팩의 Seal (덮개 + 볼트 8 개)을 켜서 덮개 받침에 올려 둡니다 (드럼을
               넣기 전부터 받침에 덮개가 놓여 있음). 덮개 회전각은 본체에 맞춥니다
               (ARM #2 는 공구 방향을 바꾸지 않고 옮기므로 받침에서 맞춘 각이 그대로 갑니다. 각도는 PhysX 자세에서 읽음)
  1. drum      드럼을 넣으면 (상태 filled) 드럼이 덮개에 걸리지 않는지 봅니다 (lid_seal.SealSpec.drum_blocks_lid). ARM #2 가
               위에서 놓았거나 (repack.yaml 의 cell.drop_release) 벽에 기대 선 드럼이 걸리면 대역이 오버팩 가운데에 바로 세웁니다
  2. lid       ARM #2 가 칼라를 잡아 본체에 덮습니다 (facility_arm_controller.plan_arm2_lid_place). 볼트는 덮개 구멍에 꽂힌 채
               같이 가서 암나사 입구의 멈춤 충돌체에 얹힙니다
  3. check     덮개 · 볼트가 제자리인지 PhysX 자세로 확인합니다. 어긋났으면 ARM #2 가 덮개를 다시 집어 덮습니다
               (seal.lid_max_attempts 번까지). 그래도 안 되거나 ARM #2 를 못 쓰면 대역이 제자리에 놓고 요약에 남깁니다
  4. lid_on    OverpackCell 이 오버팩을 출구 벨트로 보냅니다. 적재 지점은 다음 오버팩을 받습니다

  체결 정지 지점 (ARM #3: 출구 벨트 위, 적재 지점에서 seal.stop_b_m. overpack_cell.PalletLaneController 가 세움)
  5. bolts     팔레트 · 본체를 kinematic 으로 잡고 나사 관절을 켭니다 (flange_closure/screw_joint.py). ARM #3 (P3020 + 볼트
               러너)이 대각 순서로 조입니다: 소켓을 머리 위에 -> 느리게 돌리며 씌움 -> 빠르게 조이다 토크 감지로 정지
               (lid_seal.TorqueStop) -> 올라옴. doosan_p3020/sim/screw_bolt_check.py 에서 확인한 순서와 같습니다
  6. sealed    ARM #3 이 쉬는 자세로 돌아가면, 다 닫은 오버팩을 가볍게 만들고 (seal.simplify_sealed: 안의 드럼을 끄고 무게를
               본체에 더함, 덮개를 본체에 고정, 덮개 · 볼트 충돌체를 끔) 출구로 보냅니다

적재 지점의 단계는 seal.give_up_s, 정지 지점의 단계도 seal.give_up_s 를 넘기면 그만두고 내보냅니다 (요약의 problem).
라인이 멈추지 않게 하려는 것입니다.

ROS 2 제어 (INTAKE_CONTROL 에 bolts, set_remote): 5 의 볼트 순서 · 다시 조이기 · 그만두기 · 체결 판정을 ARM #3 노드
(ros2_ws/src/doosan_p3020/nuclear_bolt_fastening)가 정합니다. 오버팩을 잡고 나사 관절을 켜면 seal 토픽으로 at_seal_stop 을 알리고,
노드의 작업 (arm3/job) 을 기다립니다.
  fasten {job, unit, bolt}    볼트 하나: (쉬는 자세면 그 볼트 위로 돎) 머리 위 -> 씌움 -> 토크 감지 정지 -> 올라옴.
                              arm3/events 의 bolt_done 에 결과 (seated, 머리 높이 차, 토크, 정지 이유)
  finish {job, unit, problem} 쉬는 자세로 돌아간 뒤 6 (problem 이 있으면 그 이유를 남기고 그대로 내보냄). seal 토픽의 finished
토크 감지 정지(lid_seal.TorqueStop)는 볼트 러너 제어기 안의 일이라 Isaac Sim 에 남깁니다 (물리 스텝마다 스핀들을 봄).
비상 정지 · 명령 끊김 (estop) 이면 팔과 스핀들을 그 자리에 세우고, 풀리면 이어 갑니다. seal.give_up_s 는 그대로 지킵니다.

ROS 2 제어 (INTAKE_CONTROL 에 repack, OverpackCell.set_remote): 2 · 3 의 덮개를 언제 덮을지 · 다시 덮을지 · 대역을 쓸지를 arm2 노드가
정합니다. 덮을 때가 되면 (드럼이 가라앉고 걸리지 않음을 본 뒤) units 의 lid_ready 를 알리고 arm2/job 을 기다립니다.
  lid {job, unit}             ARM #2 가 덮개를 집어 덮음 (손이 비면 시작: arm2/events 의 started). 덮은 뒤 PhysX 자세로 확인해
                              lid_checked {ok, attempts, tilt_deg, errors_mm}. 어긋났으면 seal.lid_settle 뒤 다시 lid_ready
  lid_stand_in {job, unit, why}   대역이 덮개 · 볼트를 제자리에 놓음
  straighten {job, unit, why}     넣은 드럼이 덮개에 걸리면 대역이 오버팩 가운데 바닥에 바로 세움 (lid_ready 의 drum_view 로 arm2 노드가
                                  판단: layout 의 repack.lid.drum_block). 세운 뒤 cell.settle 이 지나면 다시 lid_ready
  lid_give_up {job, unit, why}    덮개 단계를 그만두고 내보냄 (arm2 노드가 lid.give_up_s 전에 보냄. ARM #2 가 덮개를 옮기는 중이면 거절)
lid_ready {unit, attempts, drum, drum_view: {top_below_seat_m, offset_m, tilt_deg, rise_mm}, straightened}: drum 은 드럼 번호
(units 의 다른 일과 같음), drum_view 는 넣은 드럼의 PhysX 자세.
seal.give_up_s 는 노드가 없을 때의 안전망으로 Isaac Sim 이 그대로 지킵니다.
다 덮으면 OverpackCell 이 units 의 lid_on 을 알리고, conveyor 노드가 출구로 내보내 체결 정지 지점에 세웁니다 (seal_hold).
4 의 정지 지점에서 풀 때는 seal 토픽으로 released 를 알리고 conveyor 노드가 출구 벨트를 다시 돌립니다.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

from . import lid_seal as ls
from .background import Background
from .physx_output import set_changed
from . import rigid_park as park
from .lid_seal_usd import (bolt_body_path, keeper_path, lid_path, lid_rest_path, screw_path, seal_prim_path, stack_slot_path,
                           thread_stop_path, weld_path)

BOLT_XY_TOLERANCE_M = 0.003         # 덮은 뒤 볼트가 암나사 중심에서 벗어나도 되는 폭 (구멍 틈 안. 나사 관절을 켜면 축에 맞춰짐)
BOLT_Z_TOLERANCE_M = 0.003
# False 면 PhysX 가 강체 속도를 프레임마다 USD 에 되쓰지 않습니다 (움직이는 강체 50 여 개의 속성 쓰기를 줄임).
# 켜 둡니다 (Isaac Sim 기본): 끄면 USD 의 속도 값이 늘 0 이라, 옮겨 놓으며 속도를 0 으로 적는 것(_teleport, 라인의 드럼 정지)이
# 값이 안 바뀐 쓰기가 되어 PhysX 에 전해지지 않고, 날아가던 강체가 속도를 가진 채 옮겨집니다.
VELOCITIES_TO_USD = True


BOLT_VIEW = "bolts"                 # ARM #3 손목 카메라의 이름 (repack_camera 의 기록 · 사진 이름에도 씀)


def detect_bolts(depth, noise, fx: float, pose, nominal, seat: float, dims: Dict, count: int, first_deg: float, pixel_m: float,
                 min_found: int):
    """손목 카메라 한 장 -> repack_camera.BoltView (스레드에서). noise = (표준편차, 시드) 면 깊이에 잡음을 더합니다
    (repack_camera_usd 가 다른 카메라에 더하는 것과 같은 크기). 덮개 근처의 화소만 점으로 바꿉니다 (bolt_window)."""
    import numpy as np

    from . import repack_camera as rc

    if noise is not None:
        std, seed = noise
        depth = depth + np.random.default_rng(seed).normal(0.0, std, depth.shape).astype(np.float32)
    window = rc.bolt_window(depth.shape, fx, pose, nominal, seat, float(dims["flange_radius"]))
    points = rc.posed_points(depth, fx, pose, window=window)
    return rc.locate_bolts(points, nominal, seat, float(dims["flange_radius"]), float(dims["bolt_circle_radius"]), count, first_deg,
                           pixel_m=pixel_m, head_radius=float(dims["bolt"]["across_flats"]) / 2.0, min_found=min_found)


def _smooth(s: float) -> float:
    return s * s * (3.0 - 2.0 * s)


class LidSealer:
    def __init__(self, stage, cell, spec: ls.SealSpec, owner, *, notify: Callable[[str], None], pose: Callable):
        self.stage, self.cell, self.spec, self.owner, self.notify, self.pose = stage, cell, spec, owner, notify, pose
        self.records: List[Dict] = []               # 오버팩 하나마다
        self.errors: List[str] = []
        self._swing_routes: Dict[str, int] = {}             # 관절 보간 대신 접어서 돈 횟수 (벽 여유, lid_seal.plan_swing)
        self.robot_failed: Optional[str] = None
        self.arm_busy = False                       # ARM #2 가 덮개를 옮기는 중
        self._lid_plan: Optional[Dict] = None       # 계산 프로세스가 계산 중인 덮개 궤적 (plan_worker): 오면 _poll_lid_plan
        self._handle: Optional[Dict] = None         # ARM #3
        self._init_tries = 0
        self._run = None                            # ARM #3 동작 (물리 스텝마다 한 칸씩 가는 generator)
        self._run_unit: Optional[Dict] = None
        self._step = 0
        self._hz = 120.0
        self._perf = None                           # 프레임 속도 계측 (perf_probe.PerfProbe)
        self._aborting = False                      # 실패한 뒤 쉬는 자세로 가는 중
        self.revived = 0                            # articulation 뷰를 다시 잡은 횟수
        # 받침에 쌓아 둔 덮개 (그림): 맨 위 것부터 한 장씩 씁니다. USD 에 없으면 (옛 USD) 받침 위 한 장으로 돕니다
        self._stack = bool(stage.GetPrimAtPath(stack_slot_path(spec, 0)))
        self.stack_left = spec.lid_stack_count if self._stack else 0
        self.stack_refills = 0
        self._screw: Optional[Dict] = None          # 조이는 중인 오버팩의 나사 관절 (물리 스텝마다 돌린 각도 -> 내려갈 높이)
        self.link = None                            # set_remote(): ROS 2 제어 (bolts)
        self.estop = False                          # ROS 2 제어: 비상 정지 · 명령 끊김
        self._paused_motor = None                   # estop 으로 세운 스핀들 명령 (풀리면 되돌림)
        self._job: Optional[Dict] = None            # 하고 있는 arm3 노드의 작업
        self._look: Optional[Dict] = None           # ARM #3 손목 카메라로 볼트 자리를 찍는 중 (update() 가 프레임마다 봄)
        self.looks = dict(camera=0, physx=0)        # 볼트 자리를 어디서 얻었는지 (오버팩 수)
        self._now = 0.0
        self._next_state = 0.0
        owner.lane.seal_b, owner.lane.seal_clear = spec.stop_b, spec.stop_clear     # 출구 벨트의 체결 정지 지점
        if not stage.GetPrimAtPath(spec.robot_path):
            self.robot_failed = f"스테이지에 ARM #3 ({spec.robot_path}) 이 없음"
            self.errors.append(self.robot_failed)
            notify(f"[intake] 경고: {self.robot_failed} (intake_line.sh --rebuild). 볼트를 조이지 않고 내보냅니다")

    # ------------------------------------------------------------------ ROS 2 제어 (bolts)
    def set_remote(self, link) -> None:
        """ARM #3 의 볼트 순서 · 다시 조이기 · 그만두기를 arm3 노드에 맡깁니다."""
        self.link = link

    @property
    def remote_lid(self) -> bool:
        """ROS 2 제어 (repack): 덮개는 arm2 노드가, 체결 정지 지점의 레인은 conveyor 노드가 정합니다."""
        return self.owner.link is not None

    def _seal_event(self, event: str, unit: Dict, time: float, **fields) -> None:
        link = self.link or self.owner.link                       # bolts 또는 repack 을 ROS 2 에 넘겼을 때
        if link is not None:
            link.publish("seal", dict(event=event, unit=unit["index"], drum=unit.get("drum_index"), t=round(time, 3), **fields))

    # ------------------------------------------------------------------ ROS 2 제어 (repack): arm2 노드의 덮개 작업
    def lid_job(self, time: float, job: Dict) -> Optional[str]:
        """lid: 다음 프레임부터 ARM #2 의 손이 비면 덮개를 집어 덮음. lid_stand_in: 대역이 바로 제자리에 놓음. 받지 못하면 그 이유."""
        owner, op = self.owner, job.get("op")
        unit = owner._unit(job.get("unit"))
        seal = None if unit is None else unit.get("seal")
        if seal is None or unit["state"] != "filled":
            return "덮개를 덮을 오버팩이 아님"
        if op == "lid":
            if seal["state"] != "lid_wait":
                return f"덮개를 덮을 때가 아님 (단계 {seal['state']})"
            if seal.get("lid_job") is not None:
                return "이미 덮개 작업을 받음"
            if owner.failed is not None:
                return f"ARM #2 를 쓰지 못함: {owner.failed}"
            if owner._handle is None:
                return "ARM #2 준비 중"
            seal.update(lid_job=dict(job), lid_job_at=float(time))
            return None
        if seal["state"] not in ("lid_settle", "lid_wait"):
            return f"대역이 덮을 때가 아님 (단계 {seal['state']})"
        seal.pop("lid_job", None)
        self._seat_by_stand_in(time, unit, str(job.get("why") or "arm2 노드"))
        owner._event(dict(job=job.get("job"), op="lid_stand_in", unit=unit["index"], t=round(time, 3), outcome="stand_in"))
        return None

    def remote_job(self, time: float, job: Dict) -> Optional[str]:
        """ROS 2 제어 (repack): straighten · lid_give_up. 받지 못하면 그 이유."""
        owner, op = self.owner, job.get("op")
        unit = owner._unit(job.get("unit"))
        seal = None if unit is None else unit.get("seal")
        if seal is None or unit["state"] != "filled" or seal["state"] in ("stage", "staged", "lid_on", "sealed"):
            return "덮개 단계의 오버팩이 아님"
        why = str(job.get("why") or "arm2 노드")
        reply = dict(job=job.get("job"), op=op, unit=unit["index"], t=round(time, 3))
        if op == "straighten":
            if seal["state"] not in ("lid_settle", "lid_wait") or seal.get("lid_job") is not None:
                return f"드럼을 세울 때가 아님 (단계 {seal['state']})"
            if not self._straighten(time, unit, why):
                return "본체 · 드럼 자세를 읽지 못함"
            owner._event(dict(reply, outcome="straightened", detail=why))
            return None
        if seal["state"] == "lid_move":
            return "ARM #2 가 덮개를 옮기는 중"
        seal["gave_up"] = True
        self._finish(time, unit, why)
        owner._event(dict(reply, outcome="gave_up", detail=why))
        return None

    def _drum_view(self, unit: Dict) -> Optional[Dict]:
        """넣은 드럼의 PhysX 자세 (arm2 노드가 덮개에 걸리는지 판단): 윗 테두리가 자리 면 아래로 얼마, 본체 중심에서, 기울기."""
        owner, body = self.owner, self._body(unit)
        drum = self.pose(unit["drum"]) if unit.get("drum") else None
        if body is None or drum is None:
            return None
        center, body_z, _ = body
        tilt = owner._tilt(drum)
        top = self.spec.drum_top(float(drum[0][2]), owner.oc.DRUM_HEIGHT_M, tilt)
        return dict(top_below_seat_m=round(self.spec.seat_z(body_z) - top, 5),
                    offset_m=round(math.hypot(drum[0][0] - center[0], drum[0][1] - center[1]), 5), tilt_deg=round(float(tilt), 2),
                    rise_mm=round((float(drum[0][2]) - body_z - owner.oc.OVERPACK_FLOOR_M) * 1000.0, 1))

    def _straighten(self, time: float, unit: Dict, why: str) -> bool:
        """대역이 드럼을 오버팩 가운데 바닥에 바로 세웁니다 (드럼은 동적 그대로). 가라앉은 뒤 다시 덮을 때를 봅니다."""
        owner, seal = self.owner, unit["seal"]
        body, drum = self._body(unit), self.pose(unit["drum"]) if unit.get("drum") else None
        if body is None or drum is None:
            return False
        center, body_z, _ = body
        self._teleport(unit["drum"], (center[0], center[1], body_z + owner.oc.OVERPACK_FLOOR_M + 0.005),
                       self._upright(ls.yaw_of(drum[1])))
        seal.update(drum_straightened=why, state="lid_settle", until=max(seal.get("until", time), time + self.cell.settle))
        how = "위에서 놓은 " if seal.get("drop_released") else ""
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 의 {how}드럼 #{unit['drum_index']}: {why} "
                    f"-> 대역이 가운데에 바로 세움")
        return True

    def _lid_failed(self, time: float, unit: Dict, why: str) -> None:
        """ARM #2 가 덮개를 집지 못함: Isaac Sim 안의 제어기면 대역이 덮고, ROS 2 제어면 arm2 노드에 알려 정하게 합니다."""
        job = unit["seal"].pop("lid_job", None)
        if not self.remote_lid:
            self._seat_by_stand_in(time, unit, why)
            return
        self.owner._event(dict(job=None if job is None else job.get("job"), op="lid", unit=unit["index"], t=round(time, 3),
                               outcome="failed", detail=why))
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']}: {why} -> arm2 노드에 알림")

    def _lid_checked(self, time: float, unit: Dict, ok: bool, tilt, where: str) -> None:
        seal = unit["seal"]
        self.owner._event(dict(job=seal.get("lid_job_id"), op="lid", unit=unit["index"], t=round(time, 3), outcome="lid_checked",
                               ok=bool(ok), attempts=int(seal.get("lid_attempts", 1)),
                               tilt_deg=None if tilt is None else round(float(tilt), 2), errors_mm=seal.get("lid_errors_mm"),
                               detail=where))

    def _arm3_event(self, data: Dict) -> None:
        if self.link is not None:
            self.link.publish("arm3/events", dict(data, t=round(self._now, 3)))

    def _parked(self) -> bool:
        h = self._handle
        return bool(h is not None and h["xyz"] is not None
                    and float(h["np"].linalg.norm(h["xyz"] - h["np"].array(self.spec.park_xyz(), dtype=float))) < 0.01)

    def _remote_jobs(self, time: float) -> None:
        for job in self.link.take("arm3/job"):
            op = job.get("op")
            reply = dict(job=job.get("job"), op=op, unit=job.get("unit"), bolt=job.get("bolt"))
            try:
                unit = next((u for u in self.owner.units if u["index"] == int(job.get("unit", -1))), None)
                seal = None if unit is None else unit.get("seal")
                if op not in ("fasten", "finish"):
                    why = f"모르는 작업 {op!r}"
                elif seal is None or seal["state"] != "bolts":
                    why = "체결 정지 지점에서 조이는 오버팩이 아님"
                elif self._run is not None:
                    why = "ARM #3 동작 중"
                elif op == "fasten" and (self._handle is None or self.robot_failed is not None):
                    why = f"ARM #3 을 쓰지 못함 ({self.robot_failed or '준비 중'})"
                elif op == "fasten" and not 0 <= int(job.get("bolt", -1)) < self.spec.bolt_count:
                    why = f"없는 볼트 {job.get('bolt')!r}"
                else:
                    why = None
                if why is not None:
                    self._arm3_event(dict(reply, outcome="rejected", detail=why))
                    continue
                self._job = dict(job)
                if op == "fasten":
                    self._run, self._run_unit = self._remote_bolt(unit, int(job["bolt"])), unit
                else:
                    self._run, self._run_unit = self._remote_finish(unit, job.get("problem")), unit
                self._arm3_event(dict(reply, outcome="started"))
            except Exception as exc:
                self.errors.append(f"arm3 작업 {job}: {exc!r}")
                self._arm3_event(dict(reply, outcome="rejected", detail=repr(exc)))

    def _remote_bolt(self, unit: Dict, k: int):
        """arm3 노드의 fasten: 볼트 하나. 이 오버팩의 첫 작업이면 먼저 손목 카메라로 한 장 찍어 볼트 자리를 구하고
        (local 의 _bolt_sequence 와 같음, 못 구하면 PhysX 자세), 그 뒤 작업은 저장한 자리 (seal["bolt_view"]) 를 씁니다."""
        spec, h, job, seal = self.spec, self._handle, self._job, unit["seal"]
        looked = False
        if "bolt_view" not in seal:
            view = yield from self._look_sequence(unit)
            body = self._bolt_frame(unit, view)
            looked = h.get("cam") is not None                         # 카메라를 덮개 위에 세웠으면 첫 볼트까지 관절 공간으로 돎
        else:
            body = self._saved_frame(unit)
        if body is None:
            self._arm3_event(dict(job=job.get("job"), op="fasten", unit=unit["index"], bolt=k, outcome="failed",
                                  detail="본체 자세를 읽지 못함"))
            self._job = None
            return
        center, body_z, yaw = body
        x, y = ls.bolt_world_xy(spec, center, yaw)[k]
        transit = spec.transit_z(body_z)
        if self._parked() or looked:
            yield from self._swing(h["kin"].ik_down(h["np"].array((x, y, transit)) - h["base"]), (x, y, transit), spec.swing)
        record = yield from self._one_bolt(unit, k, body)
        self._arm3_event(dict(job=job.get("job"), op="fasten", unit=unit["index"], bolt=k, outcome="bolt_done",
                              seated=record["seated"], record=record))
        self._job = None

    def _remote_finish(self, unit: Dict, problem):
        """arm3 노드의 finish: 쉬는 자세로 돌아간 뒤 내보냄 (_at_stop 의 bolts_done)."""
        job = self._job
        self._motor(0.0, 0.0)
        if not self._parked():
            yield from self._swing(self._handle["park_q"], self.spec.park_xyz(), self.spec.swing)
        unit["seal"].update(state="bolts_done", problem=str(problem) if problem else None)
        self._arm3_event(dict(job=job.get("job"), op="finish", unit=unit["index"], outcome="parked"))
        self._job = None

    def _publish_state(self, time: float) -> None:
        if self.link is None or time < self._next_state:
            return
        self._next_state = time + 0.2
        unit = self._run_unit
        self.link.publish("arm3/state", dict(
            t=round(time, 3), ready=self._handle is not None, failed=self.robot_failed, busy=self._run is not None,
            job=None if self._job is None else self._job.get("job"), unit=None if unit is None else unit["index"],
            parked=self._parked(), estop=self.estop, paused=self._paused_motor is not None))

    # ------------------------------------------------------------------ USD 로 강체 옮기기
    def _teleport(self, path: str, xyz, quat_wxyz) -> None:
        """강체 prim 을 세계 좌표 자세로 옮기고 속도를 0 으로 둡니다 (부모 변환을 빼서 자기 xformOp 에 적음)."""
        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            return
        world = Gf.Matrix4d(Gf.Rotation(Gf.Quatd(*(float(v) for v in quat_wxyz))), Gf.Vec3d(*(float(v) for v in xyz)))
        parent = UsdGeom.Xformable(prim.GetParent()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        local = world * parent.GetInverse()
        t, q = local.ExtractTranslation(), local.ExtractRotationQuat()
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            translate = prim.GetAttribute("xformOp:translate") or prim.CreateAttribute("xformOp:translate", Sdf.ValueTypeNames.Double3)
            orient = prim.GetAttribute("xformOp:orient") or prim.CreateAttribute("xformOp:orient", Sdf.ValueTypeNames.Quatd)
            # 같은 값이면 PhysX 가 모르므로 (USD 되쓰기를 끈 경우 USD 값은 처음 값 그대로) 변경 알림이 꼭 나가게
            set_changed(translate, Gf.Vec3f(t) if translate.GetTypeName() == Sdf.ValueTypeNames.Float3 else Gf.Vec3d(t))
            orient.Set(Gf.Quatf(q) if orient.GetTypeName() == Sdf.ValueTypeNames.Quatf else Gf.Quatd(q))
            order = ["xformOp:translate", "xformOp:orient"]
            scale = prim.GetAttribute("xformOp:scale")
            if scale and scale.HasAuthoredValue():
                order.append("xformOp:scale")
            UsdGeom.Xformable(prim).GetXformOpOrderAttr().Set(order)
            body = UsdPhysics.RigidBodyAPI(prim)
            set_changed(body.CreateVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))
            set_changed(body.CreateAngularVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))

    @staticmethod
    def _upright(yaw: float):
        return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))

    @staticmethod
    def _flipped(yaw: float):
        """z 축으로 yaw 돌린 뒤 뒤집은 자세 (볼트 에셋은 머리가 원점이라 뒤집어 씁니다): Rz(yaw) * Rx(180)."""
        return (0.0, math.cos(yaw / 2.0), math.sin(yaw / 2.0), 0.0)

    def _place_kit(self, unit: Dict, center_xy, lid_z: float, bolt_z: float, yaw: float) -> None:
        """덮개 자리 면을 lid_z 에, 볼트 머리 윗면을 bolt_z 에 놓습니다 (중심 center_xy, 회전각 yaw)."""
        self._teleport(lid_path(unit["path"]), (center_xy[0], center_xy[1], lid_z), self._upright(yaw))
        for k, (x, y) in enumerate(ls.bolt_world_xy(self.spec, center_xy, yaw)):
            self._teleport(bolt_body_path(unit["path"], k), (x, y, bolt_z), self._flipped(yaw))

    # ------------------------------------------------------------------ 단계
    def _body(self, unit: Dict):
        """본체 중심 xy, 밑면 높이, 회전각 (PhysX 자세)."""
        pose = self.pose(unit["body"])
        if pose is None:
            return None
        return (float(pose[0][0]), float(pose[0][1])), float(pose[0][2]), ls.yaw_of(pose[1])

    def _check_drum(self, time: float, unit: Dict) -> None:
        """넣은 드럼이 덮개에 걸리면 대역이 오버팩 가운데 바닥에 바로 세웁니다 (드럼은 동적 그대로)."""
        spec, owner, seal = self.spec, self.owner, unit["seal"]
        record = next((r for r in reversed(owner.records) if r["index"] == unit["drum_index"] and r.get("placed")), None)
        seal["drop_released"] = bool(record and record.get("drop_release"))
        seal.update(state="lid_settle", until=max(time, seal["staged_at"] + spec.lid_settle))
        if self.remote_lid:                                       # ROS 2 제어: lid_ready 의 drum 으로 arm2 노드가 판단 (straighten)
            return
        body, drum = self._body(unit), self.pose(unit["drum"]) if unit["drum"] else None
        if body is None or drum is None:
            return                                                # 자세를 못 읽으면 그대로 덮습니다 (덮은 뒤 확인이 받음)
        center, body_z, _ = body
        why = spec.drum_blocks_lid(body_z, owner.oc.OVERPACK_FLOOR_M, owner.oc.DRUM_HEIGHT_M, float(drum[0][2]),
                                   math.hypot(drum[0][0] - center[0], drum[0][1] - center[1]), owner._tilt(drum))
        if why is not None:
            self._straighten(time, unit, why)

    def _stage_lid(self, time: float, unit: Dict) -> None:
        spec, body = self.spec, self._body(unit)
        if body is None:
            return
        _, body_z, yaw = body
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            seal_prim = self.stage.GetPrimAtPath(seal_prim_path(unit["path"]))
            if not seal_prim:
                self._finish(time, unit, "USD 에 덮개 · 볼트 원형이 없음 (intake_line.sh --rebuild)")
                return
            seal_prim.SetActive(True)                         # 물리는 다음 스텝에 아래에서 적는 자세로 만들어집니다
        # 덮개는 받침에 쌓인 그대로의 방향으로 놓입니다 (본체에 맞춰 두지 않음): 볼트를 어느 구멍에 맞출지는 덮을 때 카메라로 정함
        slot, stage_yaw = self._take_slot(time), math.radians(spec.lid_stage_yaw_deg)
        lid_z = spec.stack_lid_z(slot)
        self._place_kit(unit, spec.lid_stand_xy, lid_z + 0.002, lid_z + spec.kept_head_local_z + 0.002, stage_yaw)
        unit["seal"].update(state="staged", staged_at=time, yaw=stage_yaw, body_z=body_z, stack_slot=slot)
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 의 덮개 · 볼트 {spec.bolt_count} 개 = 받침에 쌓인 맨 위 것 "
                    f"({slot + 1} 번째 칸, 자리 면 {lid_z:.3f} m, 남은 {self.stack_left} 장)")

    def _take_slot(self, time: float) -> int:
        """쌓인 덮개의 맨 위 칸을 씁니다: 그 칸의 그림을 숨기고 받침 충돌체를 그 높이로 옮깁니다. 다 썼으면 다시 채웁니다 (대역)."""
        spec = self.spec
        if not self._stack:
            return 0
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            if self.stack_left <= 0:
                for slot in range(spec.lid_stack_count):
                    UsdGeom.Imageable(self.stage.GetPrimAtPath(stack_slot_path(spec, slot))).MakeVisible()
                self.stack_left = spec.lid_stack_count
                self.stack_refills += 1
                self.notify(f"[intake] t={time:6.1f}s 덮개: 받침의 덮개를 다 써서 {spec.lid_stack_count} 장을 다시 쌓음 (대역)")
            self.stack_left -= 1
            slot = self.stack_left
            UsdGeom.Imageable(self.stage.GetPrimAtPath(stack_slot_path(spec, slot))).MakeInvisible()
            rest = self.stage.GetPrimAtPath(lid_rest_path(spec))
            height = rest.GetAttribute("height").Get() if rest else None
            if height:                                            # 받침 충돌체의 윗면 = 그 덮개의 판 밑면
                rest.GetAttribute("xformOp:translate").Set(Gf.Vec3d(
                    spec.lid_stand_xy[0], spec.lid_stand_xy[1],
                    spec.stack_lid_z(slot) - ls.LID_PAN_BELOW_SEAT_M - float(height) / 2.0))
        return slot

    def _lid_turn(self, time: float, unit: Dict, lid) -> Optional[Dict]:
        """덮개를 옮기며 돌릴 각 (lid_seal.lid_turn). 볼트 방위는 받침 위 카메라, 암나사 구멍 방위는 적재 지점 카메라가 빈
        오버팩을 찍을 때 잰 값입니다. 카메라가 못 본 쪽은 PhysX 자세로 채웁니다 (source 에 남김). 찍는 중이면 None."""
        spec, owner, seal = self.spec, self.owner, unit["seal"]
        if seal.get("turn") is not None:
            return seal["turn"]
        body = self._body(unit)
        if body is None:
            return dict(wrist=0.0, world=0.0, source="none")
        true_hole, true_bolt = spec.bolt_phase_deg(body[2]), spec.bolt_phase_deg(ls.yaw_of(lid[1]))
        eye = getattr(owner, "eye", None)
        seen = None if eye is None else eye.holes.get(unit["index"])
        hole, hole_angles = (None, None) if seen is None else (seen["phase_deg"], seen["angles_deg"])
        bolt = bolt_angles = None
        on_stand = math.hypot(lid[0][0] - spec.lid_stand_xy[0], lid[0][1] - spec.lid_stand_xy[1]) < 0.10
        if eye is not None and on_stand and not seal.get("lid_eye_failed"):
            look = eye.lid(time, unit["index"], float(lid[0][2]), (float(lid[0][0]), float(lid[0][1])))
            if look is None:
                return None
            if look is False:
                seal["lid_eye_failed"] = True
            else:
                bolt, bolt_angles = look["phase_deg"], look["angles_deg"]
        step = spec.bolt_step_deg
        fold = lambda a: (a + step / 2.0) % step - step / 2.0
        source = dict(hole="camera" if hole is not None else "physx", bolt="camera" if bolt is not None else "physx")
        errors = dict(hole=None if hole is None else round(fold(hole - true_hole), 2),
                      bolt=None if bolt is None else round(fold(bolt - true_bolt), 2))
        hole, bolt = true_hole if hole is None else hole, true_bolt if bolt is None else bolt
        base, place = owner.planner.arm2_base_xyz, unit["op_est"] or unit["op_xy"]
        swing = math.degrees(math.atan2(place[1] - base[1], place[0] - base[0]) - math.atan2(lid[0][1] - base[1], lid[0][0] - base[0]))
        swing = (swing + 180.0) % 360.0 - 180.0
        # 두 원의 중심을 겹쳐 놓고 볼트마다 가장 가까운 구멍을 짝지음 (카메라가 못 본 쪽은 방위 하나로 8 개 자리를 만듦)
        every = [k * step for k in range(spec.bolt_count)]
        match = ls.match_turn(hole_angles or [hole + a for a in every], bolt_angles or [bolt + a for a in every], swing, step)
        wrist, world = match["wrist"], match["world"]
        seal["turn"] = dict(wrist=round(wrist, 2), world=round(world, 2), swing=round(swing, 2), hole_deg=round(hole, 2),
                            bolt_deg=round(bolt, 2), source=source, camera_error_deg=errors,
                            holes_found=None if hole_angles is None else len(hole_angles),
                            bolts_found=None if bolt_angles is None else len(bolt_angles),
                            pairs=match["pairs"], residual_deg=round(match["residual_deg"], 2))
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 볼트 방위 {bolt:.1f} 도 ({source['bolt']}), "
                    f"암나사 구멍 방위 {hole:.1f} 도 ({source['hole']}) -> ARM #2 가 {swing:+.0f} 도 돌며 옮기는 동안 손목은 "
                    f"{wrist:+.1f} 도만 돌림 (가장 가까운 구멍: 볼트 {match['pairs']} 개를 짝지음, 남는 차이 {match['residual_deg']:.2f} 도. "
                    f"카메라 오차 볼트 {errors['bolt']} · 구멍 {errors['hole']} 도)")
        return seal["turn"]

    def chain(self, plan, drop_return: bool = False):
        """ARM #2 계획을 지금 자세에서 이어 가게 고칩니다 (lid_seal.chain_plan). drop_return: 대기 자세로 돌아가지 않고 끝냄."""
        owner = self.owner
        wrist = owner.planner.chain["joints"][ls.WRIST_INDEX]
        return ls.chain_plan(owner.fac, plan, owner.executor.current_q_deg,
                             (float(wrist["lower_deg"]), float(wrist["upper_deg"])), drop_return)

    @property
    def arm_reserved(self) -> bool:
        """ARM #2 가 덮개를 옮기는 중이거나 그 궤적을 계산하는 중 (OverpackCell 이 드럼 일을 시작하지 않음)."""
        return self.arm_busy or self._lid_plan is not None

    def _start_lid(self, time: float, unit: Dict) -> None:
        spec, owner, seal = self.spec, self.owner, unit["seal"]
        if owner.failed is not None:
            self._lid_failed(time, unit, "ARM #2 를 쓰지 못함")
            return
        if self._lid_plan is not None:
            return                                                # 덮개 궤적을 계산하는 중 (_poll_lid_plan)
        if owner._handle is None or owner.job is not None or owner._planning is not None or owner.executor.is_busy:
            return                                                # ARM #2 가 준비되거나 손이 빌 때까지
        lid = self.pose(lid_path(unit["path"]))
        if lid is None:
            if time > seal.get("lid_job_at", seal["until"]) + 5.0:
                self._lid_failed(time, unit, "받침의 덮개 자세를 읽지 못함")
            return
        collar = float(lid[0][2]) + spec.collar_top
        turn = self._lid_turn(time, unit, lid)
        if turn is None:
            return                                                # 받침 위 카메라가 찍는 중
        try:
            owner.planner.lid_station_xy = (float(lid[0][0]), float(lid[0][1]))
            owner.planner.overpack_load_xy = tuple(float(v) for v in (unit["op_est"] or unit["op_xy"]))
            kwargs = dict(stand_collar_top_z_m=collar, seated_collar_top_z_m=spec.seat_z(seal["body_z"]) + spec.collar_top,
                          lid_mass_kg=spec.lid_mass, transfer_sec=spec.lid_transfer, place_turn_deg=float(turn["world"]))
        except Exception as exc:
            self.errors.append(f"오버팩 #{unit['index']} 덮개 궤적 계획 실패: {exc!r}")
            self._lid_failed(time, unit, f"덮개 궤적을 만들지 못함 ({exc})")
            return
        # 계획기 사본에 위의 두 자리를 실어 계산 프로세스에 맡깁니다 (plan_worker). 오면 _poll_lid_plan 이 이어서 시작합니다
        ticket = owner.plans.submit(owner.planner.plan_arm2_lid_place, (), kwargs, label=f"ARM #2 덮개 오버팩 #{unit['index']}")
        self._lid_plan = dict(ticket=ticket, unit=unit, lid=lid)
        self._poll_lid_plan(time)                                 # 메인 스레드에서 계산했으면 (계산 프로세스를 못 쓸 때) 바로 시작

    def _poll_lid_plan(self, time: float) -> None:
        """계산 프로세스의 덮개 궤적이 왔으면 ARM #2 를 출발시킵니다."""
        pending = self._lid_plan
        if pending is None or not pending["ticket"].done():
            return
        self._lid_plan = None
        spec, owner, unit, lid = self.spec, self.owner, pending["unit"], pending["lid"]
        seal = unit.get("seal") or {}
        if unit not in owner.units or seal.get("state") not in ("lid_settle", "lid_wait") or seal.get("gave_up"):
            return                                                # 계산하는 사이에 그 오버팩의 덮개 단계가 끝남
        try:
            plan = self.chain(pending["ticket"].result())         # 드럼을 넣은 자리 위에서 바로 덮개 받침으로
        except Exception as exc:
            self.errors.append(f"오버팩 #{unit['index']} 덮개 궤적 계획 실패: {exc!r}")
            self._lid_failed(time, unit, f"덮개 궤적을 만들지 못함 ({exc})")
            return
        owner.executor.start_plan(plan)
        self.arm_busy = True
        seal.setdefault("kit_at_pick", []).append(self._kit_where(unit))
        seal.update(state="lid_move", lid_started=round(time, 3), stand_lid_z=round(float(lid[0][2]), 4),
                    lid_attempts=seal.get("lid_attempts", 0) + 1)
        job = seal.pop("lid_job", None)
        if job is not None:                                       # ROS 2 제어: arm2 노드의 lid 작업이 시작됨
            seal["lid_job_id"] = job.get("job")
            owner._event(dict(job=job.get("job"), op="lid", unit=unit["index"], t=round(time, 3), outcome="started",
                              attempt=int(seal["lid_attempts"]), duration_s=round(plan.total_duration_sec, 2)))
        self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #2 가 오버팩 #{unit['index']} 의 덮개 ({spec.lid_mass:.1f} kg) 를 집기 시작 "
                    f"(시도 {seal['lid_attempts']}/{spec.lid_max_attempts}, 한 번에 {plan.total_duration_sec:.0f} s)")

    def _kit_errors(self, unit: Dict) -> Optional[Dict]:
        """덮개 · 볼트가 본체의 제자리에서 벗어난 정도 (m). 자세를 못 읽으면 None."""
        spec, body = self.spec, self._body(unit)
        lid = self.pose(lid_path(unit["path"]))
        if body is None or lid is None:
            return None
        center, body_z, yaw = body
        out = dict(lid_xy=math.hypot(lid[0][0] - center[0], lid[0][1] - center[1]), lid_z=float(lid[0][2]) - spec.seat_z(body_z),
                   bolt_xy=0.0, bolt_z=0.0)
        holes = ls.bolt_world_xy(spec, center, yaw)
        for k in range(spec.bolt_count):
            bolt = self.pose(bolt_body_path(unit["path"], k))
            if bolt is None:
                return None
            # 덮개는 볼트마다 가장 가까운 구멍에 오게 가장 작게 돌려 덮으므로 (_lid_turn, 한 칸 안) 볼트 k 가 구멍 k 에 오지 않을 수
            # 있습니다 (볼트는 서로 같음). 그래서 가장 가까운 구멍과 견줍니다 (전에는 구멍 k 와 견줘 두 칸 옆이면 535 mm 로 나옴).
            out["bolt_xy"] = max(out["bolt_xy"], min(math.hypot(bolt[0][0] - x, bolt[0][1] - y) for x, y in holes))
            dz = float(bolt[0][2]) - spec.kept_head_z(body_z)       # 덮개에 붙들린 높이 (나사 관절을 켜기 전)
            out["bolt_z"] = dz if abs(dz) > abs(out["bolt_z"]) else out["bolt_z"]
        return out

    def _kit_where(self, unit: Dict) -> str:
        """덮개 · 볼트가 지금 있는 자리 (세계 좌표 m). 볼트가 크게 벗어났을 때 기록에 남깁니다."""
        def at(path):
            pose = self.pose(path)
            return "?" if pose is None else "(" + ", ".join(f"{float(v):.3f}" for v in pose[0]) + ")"
        return f"덮개 {at(lid_path(unit['path']))}, 볼트 " + " ".join(at(bolt_body_path(unit["path"], k))
                                                                 for k in range(self.spec.bolt_count))

    def _kit_ok(self, errors: Optional[Dict]) -> bool:
        tol = self.spec.lid_seat_tolerance
        return bool(errors is not None and errors["lid_xy"] <= tol and abs(errors["lid_z"]) <= tol
                    and errors["bolt_xy"] <= BOLT_XY_TOLERANCE_M and abs(errors["bolt_z"]) <= BOLT_Z_TOLERANCE_M)

    def _seat_by_stand_in(self, time: float, unit: Dict, why: str) -> None:
        """대역이 덮개와 볼트를 본체의 제자리에 놓습니다 (볼트는 덮개에 붙들린 높이)."""
        spec, seal, body = self.spec, unit["seal"], self._body(unit)
        if body is None:
            self._finish(time, unit, f"{why}, 본체 자세도 읽지 못함")
            return
        center, body_z, yaw = body
        self._place_kit(unit, center, spec.seat_z(body_z) + 0.0005, spec.kept_head_z(body_z) + 0.0005, yaw)
        seal.update(state="lid_check", until=time + 0.5, lid_by="stand_in", lid_why=why, body_z=body_z)
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']}: {why} -> 대역이 덮개 · 볼트를 제자리에 놓음")

    def _check_lid(self, time: float, unit: Dict) -> None:
        seal, errors = unit["seal"], self._kit_errors(unit)
        if seal.get("lid_by") != "stand_in":
            seal["lid_by"] = "arm_2"
            seal["lid_errors_mm"] = None if errors is None else {k: round(v * 1000.0, 2) for k, v in errors.items()}
            if not self._kit_ok(errors) and not self.spec.lid_correct:
                # 한 번 덮은 것은 고치지 않고 다음 과정으로 (seal.yaml 의 lid_correct). 오차는 기록 · 알림에만 남깁니다
                seal["lid_out_of_tolerance"] = True
                self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #2 가 오버팩 #{unit['index']} 에 덮은 자리가 허용치 밖 "
                            f"({'자세를 읽지 못함' if errors is None else seal['lid_errors_mm']} mm) -> 고치지 않고 진행")
            elif not self._kit_ok(errors):
                where = "자세를 읽지 못함" if errors is None else (
                    f"덮개 중심 {errors['lid_xy'] * 1000.0:.1f} mm · 높이 {errors['lid_z'] * 1000.0:+.1f} mm, "
                    f"볼트 중심 {errors['bolt_xy'] * 1000.0:.1f} mm · 높이 {errors['bolt_z'] * 1000.0:+.1f} mm")
                if errors is not None and errors["bolt_xy"] > 0.05:      # 볼트가 덮개를 따라오지 않음: 어디 있는지 남깁니다
                    seal.setdefault("bolts_lost", []).append(self._kit_where(unit))
                    self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 볼트가 덮개와 떨어져 있음: {seal['bolts_lost'][-1]}")
                lid = self.pose(lid_path(unit["path"]))
                tilt = None if lid is None else self.owner._tilt(lid)
                if self.remote_lid:                                   # arm2 노드가 다시 덮을지 · 대역을 쓸지 정함
                    seal.update(state="lid_settle", until=time + self.spec.lid_settle, turn=None)
                    self._lid_checked(time, unit, False, tilt, where)
                    self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']}: ARM #2 가 덮은 자리가 허용치 밖 ({where}) "
                                f"-> arm2 노드에 알림")
                    return
                if (seal.get("lid_attempts", 1) < self.spec.lid_max_attempts and self.owner.failed is None
                        and tilt is not None and tilt <= self.spec.lid_regrasp_tilt_deg):
                    # 덮개가 놓인 자리에서 ARM #2 가 다시 집어 덮습니다
                    seal.update(state="lid_settle", until=time + self.spec.lid_settle, turn=None)   # 돌릴 각은 다시 구함
                    self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']}: ARM #2 가 덮은 자리가 허용치 밖 ({where}) "
                                f"-> 다시 집어 덮음")
                    return
                self._seat_by_stand_in(time, unit, f"ARM #2 가 {seal.get('lid_attempts', 1)} 번 덮은 자리가 허용치 밖 ({where})")
                return
            else:
                self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #2 가 오버팩 #{unit['index']} 에 덮음 "
                            f"(덮개 중심 {errors['lid_xy'] * 1000.0:.1f} mm, 높이 {errors['lid_z'] * 1000.0:+.1f} mm, "
                            f"볼트 중심 최대 {errors['bolt_xy'] * 1000.0:.1f} mm)")
            if self.remote_lid:
                self._lid_checked(time, unit, True, None, "")
        seal["lid_at"] = round(time, 3)
        if self.spec.weld_lid_on:
            seal["lid_welded"] = self._weld_lid(unit)
        seal["state"] = "lid_on"                                  # OverpackCell 이 체결 정지 지점으로 보냅니다

    def _finish(self, time: float, unit: Dict, problem: Optional[str] = None) -> None:
        seal = unit["seal"]
        job = seal.pop("lid_job", None)
        if job is not None:                                       # ROS 2 제어: 받아 둔 덮개 작업을 하지 않고 끝냄
            self.owner._event(dict(job=job.get("job"), op="lid", unit=unit["index"], t=round(time, 3), outcome="rejected",
                                   detail=f"덮개 단계를 그만둠 ({problem})"))
        bolts = seal.get("bolts", [])
        seated = sum(1 for b in bolts if b["seated"])
        sealed = problem is None and seated == self.spec.bolt_count
        record = dict(unit=unit["index"], drum=unit["drum_index"], started_at=seal["started"], finished_at=round(time, 3),
                      drop_released=seal.get("drop_released"), drum_straightened=seal.get("drum_straightened"),
                      lid_by=seal.get("lid_by"), lid_why=seal.get("lid_why"), lid_errors_mm=seal.get("lid_errors_mm"),
                      lid_attempts=seal.get("lid_attempts", 0), lid_at=seal.get("lid_at"), stopped_at=seal.get("stopped_at"),
                      stop_offset_mm=seal.get("stop_offset_mm"), bolts_seated=seated, sealed=sealed, problem=problem, bolts=bolts,
                      simplified=None, lid_out_of_tolerance=bool(seal.get("lid_out_of_tolerance")),
                      bolt_view=seal.get("bolt_view"))
        if self._screw is not None and self._screw["unit"] is unit:
            self._screw = None
        for b in seal.pop("frozen", []):                          # 굳힌 볼트를 다시 동적으로: 나사 관절이 본체에 붙들고 함께 나감
            park.thaw(self.stage, bolt_body_path(unit["path"], b))
        if self.spec.simplify_sealed and seal.get("lid_at") is not None:
            try:
                record["simplified"] = self._simplify(unit)
            except Exception as exc:
                self.errors.append(f"오버팩 #{unit['index']}: 다 닫은 오버팩을 가볍게 만들지 못함 ({exc!r})")
        self.records.append(record)
        if problem is not None:
            self.errors.append(f"오버팩 #{unit['index']}: {problem}")
        seal["state"] = "sealed"
        self._seal_event("finished", unit, time, sealed=sealed, bolts_seated=seated, bolt_count=self.spec.bolt_count,
                         problem=problem, lid_by=seal.get("lid_by"))
        self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} " + (
            f"볼트 {seated}/{self.spec.bolt_count} 개 체결 -> 내보냄" if problem is None
            else f"체결을 마치지 못함 ({problem}, 볼트 {seated}/{self.spec.bolt_count}) -> 그대로 내보냄"))

    def done(self, unit: Dict) -> bool:
        """오버팩이 적재 지점을 떠나도 되는지: 덮개를 덮었고 (또는 그만두었고) ARM #2 의 손이 비었음."""
        seal = unit.get("seal")
        return bool(seal is not None and seal["state"] in ("lid_on", "sealed") and not self.arm_busy)

    def _weld_lid(self, unit: Dict) -> int:
        """덮은 덮개를 본체에 고정하고 덮개의 충돌체를 끕니다 (볼트 것은 둠: 암나사 입구에 얹히고 소켓이 머리를 돌림).
        끈 충돌체 수를 돌려줍니다."""
        stage, off = self.stage, 0
        with Usd.EditContext(stage, stage.GetRootLayer()):
            weld = stage.GetPrimAtPath(weld_path(unit["path"]))
            lid = stage.GetPrimAtPath(lid_path(unit["path"]))
            if not (weld and lid):
                return 0
            UsdPhysics.Joint(weld).CreateJointEnabledAttr(True)
            for prim in Usd.PrimRange(lid, Usd.TraverseInstanceProxies()):
                if prim.HasAPI(UsdPhysics.CollisionAPI) and not prim.IsInstanceProxy():
                    UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                    off += 1
        return off

    def _simplify(self, unit: Dict) -> Dict:
        """다 닫은 오버팩: 안의 드럼을 바닥 아래로 치우고 (무게는 본체에 더함) 덮개를 본체에 고정, 덮개 · 볼트의 충돌체를 끕니다."""
        stage, out = self.stage, dict(drum_kg=None, colliders_off=0, welded=False)
        with Usd.EditContext(stage, stage.GetRootLayer()):
            body = stage.GetPrimAtPath(unit["body"])
            drum = stage.GetPrimAtPath(unit["drum"]) if unit.get("drum") else None
            if drum and body:
                record = next((r for r in reversed(self.owner.records) if r["index"] == unit["drum_index"]), None)
                mass = UsdPhysics.MassAPI(drum).GetMassAttr().Get() or (record or {}).get("mass_kg")
                attr = UsdPhysics.MassAPI(body).GetMassAttr()
                if mass and attr and attr.Get():
                    attr.Set(float(attr.Get()) + float(mass))
                    out["drum_kg"] = round(float(mass), 1)
                park.stow(stage, unit["drum"])                    # 끄지 않고 (SetActive(False) 는 지우기와 같아 로봇들의 물리 뷰가 버려짐) 바닥 아래로
            weld = stage.GetPrimAtPath(weld_path(unit["path"]))
            kit = stage.GetPrimAtPath(seal_prim_path(unit["path"]))
            if weld and kit:
                for prim in Usd.PrimRange(kit, Usd.TraverseInstanceProxies()):
                    if prim.HasAPI(UsdPhysics.CollisionAPI) and not prim.IsInstanceProxy():
                        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                        out["colliders_off"] += 1
                UsdPhysics.Joint(weld).CreateJointEnabledAttr(True)
                out["welded"] = True
        return out

    # ------------------------------------------------------------------ 체결 정지 지점
    def _hold(self, unit: Dict, on: bool) -> None:
        """정지 지점에 선 팔레트 · 본체를 kinematic 으로 잡거나 (조이는 동안) 풉니다 (본체 -> 팔레트 순으로 풂)."""
        for path in ((unit["pallet"], unit["body"]) if on else (unit["body"], unit["pallet"])):
            self.owner._kinematic(path, on)

    def _engage(self, unit: Dict) -> Optional[str]:
        """나사 관절을 켭니다 (멈춤 충돌체는 끔). 못 하면 이유."""
        from flange_closure import screw_joint

        spec, n = self.spec, self.spec.bolt_count
        poses = [self.pose(bolt_body_path(unit["path"], k)) for k in range(n)]
        if any(p is None for p in poses):
            return "볼트 자세를 읽지 못함"
        joints = [screw_path(unit["path"], k) for k in range(n)]
        stops = [thread_stop_path(unit["path"], k) for k in range(n)]
        if not all(self.stage.GetPrimAtPath(j) for j in joints):
            return "USD 에 나사 관절이 없음 (intake_line.sh --rebuild)"
        coupling = screw_joint.ScrewCoupling(n, spec.pitch, travel=float(spec.dims["bolt"]["travel"]))
        coupling.reset([ls.yaw_of(p[1]) for p in poses])
        hole_of = self._hole_of(unit, poses)                      # 볼트 k 가 앉은 구멍 (덮개를 한 칸 안에서 돌려 덮어 k 와 다를 수 있음)
        unit["seal"]["bolt_at"] = [hole_of.index(h) for h in range(n)]          # 구멍 h 에 앉은 볼트
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for k, h in enumerate(hole_of):                       # 나사 관절 k (본체 <-> 볼트 k) 의 본체 쪽 자리를 볼트 k 가 앉은 구멍으로
                if h != k:
                    attr = self.stage.GetPrimAtPath(joints[k]).GetAttribute("physics:localPos0")
                    x, y = spec.dims["bolt_xy"][h]
                    old = attr.Get()
                    attr.Set(Gf.Vec3f(float(x), float(y), float(old[2]) if old is not None else float(spec.dims["bolt"]["loose_origin_z"])))
            for joint in joints:
                screw_joint.set_target(self.stage, joint, 0.0)
                screw_joint.set_brake(self.stage, joint, screw_joint.RUN_TORQUE_NM)
            for k in range(n):                                    # 볼트를 덮개에 붙들던 관절은 끕니다: 이제 나사 관절이 잡음
                keeper = self.stage.GetPrimAtPath(keeper_path(unit["path"], k))
                if keeper:
                    UsdPhysics.Joint(keeper).CreateJointEnabledAttr(False)
            screw_joint.engage(self.stage, joints, stops)
        self._screw = dict(unit=unit, coupling=coupling, joints=joints, written=[0.0] * n,
                           braked=[screw_joint.RUN_TORQUE_NM] * n, lib=screw_joint)
        return None

    def _hole_of(self, unit: Dict, poses) -> List[int]:
        """볼트마다 가장 가까운 본체 구멍 번호. 짝이 하나씩 맞지 않으면 (구멍 하나에 볼트 둘 등) 번호 그대로 (k -> k).

        나사 관절 k 는 USD 에서 본체의 구멍 k 와 볼트 k 를 잇습니다. 덮개를 ARM #2 가 가장 작게 돌려 덮으면 볼트 k 는 구멍 k+m 에
        앉으므로, 관절을 그대로 켜면 볼트가 덮개 위를 가로질러 구멍 k 로 끌려갑니다. 그래서 관절의 본체 쪽 자리를 바꿔 씁니다."""
        spec, n = self.spec, self.spec.bolt_count
        body = self._body(unit)
        if body is None:
            return list(range(n))
        holes = ls.bolt_world_xy(spec, body[0], body[2])
        near = [min(range(n), key=lambda h: math.hypot(p[0][0] - holes[h][0], p[0][1] - holes[h][1])) for p in poses]
        if sorted(near) != list(range(n)):
            self.notify(f"[intake] 덮개: 경고: 오버팩 #{unit['index']} 볼트와 구멍을 하나씩 짝짓지 못함 ({near}) -> 번호 그대로 조임")
            return list(range(n))
        return near

    def _screw_step(self) -> None:
        """물리 스텝마다: 볼트가 돈 각도 -> 다음 스텝의 높이 목표, 체결력 -> 돌리는 데 드는 토크."""
        s, spec = self._screw, self.spec
        unit = s["unit"]
        body = self.pose(unit["body"])
        if body is None:
            return
        loose = spec.loose_head_z(float(body[0][2]))
        yaws, xs = [], []
        for k in range(spec.bolt_count):
            bolt = self.pose(bolt_body_path(unit["path"], k))
            if bolt is None:
                return
            yaws.append(ls.yaw_of(bolt[1]))
            xs.append(float(bolt[0][2]) - loose)
        targets = s["coupling"].update(yaws, xs)
        lib = s["lib"]
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for k, target in enumerate(targets):
                if abs(target - s["written"][k]) > 1e-7:
                    lib.set_target(self.stage, s["joints"][k], target)
                    s["written"][k] = target
                brake = s["coupling"].torque[k]
                if abs(brake - s["braked"][k]) > 0.01:
                    lib.set_brake(self.stage, s["joints"][k], brake)
                    s["braked"][k] = brake

    def _at_stop(self, time: float, unit: Dict) -> None:
        """적재 지점을 떠난 오버팩: 체결 정지 지점에 서면 조이고, 끝나면 보냅니다."""
        spec, lane, seal = self.spec, self.owner.lane, unit["seal"]
        state = seal["state"]
        if state == "released" or unit["xy"] is None:
            return
        _, b = self.cell.ab(unit["xy"])
        if state in ("lid_on", "sealed") and b > spec.stop_b + spec.stop_clear:
            if state == "lid_on":                                     # 서지 않고 지나감 (레인이 세우지 못함)
                self._finish(time, unit, "체결 정지 지점에 서지 않고 지나감")
            seal["state"] = "released"
            return
        if state == "lid_on":                                         # 서는 과정 기록 (요약의 stop_trace)
            trace = seal.setdefault("stop_trace", {})
            if lane.seal_stop and "trigger" not in trace:
                trace["trigger"] = [round(time, 3), round(b, 4)]
            if lane.seal_since is not None and "belt_stopped" not in trace:
                trace["belt_stopped"] = [round(time, 3), round(b, 4)]
        standing = lane.seal_since is not None and b >= spec.stop_b - self.cell.lead - 0.05
        if not standing:
            return
        if state == "sealed":
            if self._run is None:                                     # ARM #3 이 쉬는 자세로 돌아간 뒤
                if seal.get("held"):
                    self._hold(unit, False)
                lane.seal_release()
                seal["state"] = "released"
                self._seal_event("released", unit, time)
                self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 체결 정지 지점에서 출구로")
            return
        if state == "lid_on":
            if self.robot_failed is not None:
                self._finish(time, unit, f"ARM #3 을 쓰지 못함 ({self.robot_failed})")
            elif time - lane.seal_since >= spec.stop_settle and self._handle is not None and self._run is None:
                self._hold(unit, True)
                seal.update(held=True, stopped_at=round(lane.seal_since, 3), stop_offset_mm=round((b - spec.stop_b) * 1000.0, 1))
                seal["stop_trace"]["held"] = [round(time, 3), round(b, 4)]
                self.notify(f"[intake] t={time:6.1f}s 덮개: 정지 과정 {seal['stop_trace']}")
                problem = self._engage(unit)
                if problem is not None:
                    self._finish(time, unit, problem)
                    return
                seal.update(state="bolts", bolts=[], bolts_started=round(time, 3))
                if self.link is not None:                             # ROS 2 제어: arm3 노드의 작업을 기다림
                    self._seal_event("at_seal_stop", unit, time, stop_offset_mm=seal["stop_offset_mm"],
                                     bolt_count=spec.bolt_count, lid_by=seal.get("lid_by"))
                    self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 체결 정지 지점에 섬 (지점에서 "
                                f"{seal['stop_offset_mm']:+.0f} mm) -> arm3 노드의 작업을 기다림")
                    return
                self._run, self._run_unit = self._bolt_sequence(unit), unit
                self.notify(f"[intake] t={time:6.1f}s 덮개: 오버팩 #{unit['index']} 체결 정지 지점에 섬 (지점에서 "
                            f"{seal['stop_offset_mm']:+.0f} mm) -> ARM #3 이 볼트 {len(spec.order)} 개를 조이기 시작")
            elif time - lane.seal_since > spec.give_up:
                self._finish(time, unit, f"체결 정지 지점에서 {spec.give_up:.0f} s 안에 조이기 시작하지 못함")
        elif state == "bolts":
            if time - seal["bolts_started"] > spec.give_up and not seal.get("gave_up"):
                seal["gave_up"] = True                                # 모터를 끄고 쉬는 자세로
                if self._run_unit is unit and self._run is not None:
                    self._run = self._abort_sequence()
                seal.update(state="bolts_done", problem=f"{spec.give_up:.0f} s 안에 조이지 못함")
        elif state == "bolts_done" and self._run is None:
            self._finish(time, unit, seal.get("problem"))

    # ------------------------------------------------------------------ 프레임
    def _measure_fps(self) -> None:
        """화면 프레임 속도를 하는 일별로 셉니다 (perf_probe.py, 요약의 seal.fps). 10 초마다 한 줄 알립니다."""
        if self._perf is None:
            from .perf_probe import PerfProbe

            self._perf = PerfProbe(self.notify)
            if not VELOCITIES_TO_USD:
                try:
                    import carb

                    carb.settings.get_settings().set_bool("/physics/updateVelocitiesToUsd", False)
                except Exception as exc:                # 설정이 없는 판이면 그대로 둠
                    self.notify(f"[intake] 성능: 속도 USD 쓰기를 끄지 못함 ({exc!r})")
        owner = self.owner
        if any((u.get("seal") or {}).get("state") == "bolts" for u in owner.units):
            self._perf.phase = "bolts"
        elif self.arm_busy:
            self._perf.phase = "lid"
        elif owner.job is not None:
            self._perf.phase = "pack"
        else:
            self._perf.phase = "line"

    def update(self, time: float, steps: int) -> None:
        spec, owner = self.spec, self.owner
        self._measure_fps()
        if self._look is not None and self._look["result"] is None:
            try:
                self._serve_look(time)
            except Exception as exc:                                  # 카메라 쪽 오류로 체결이 멈추지 않게: PhysX 자세로
                self._look["result"] = False
                self.errors.append(f"ARM #3 손목 카메라: {exc!r}")
                self.notify(f"[intake] t={time:6.1f}s 덮개: 경고: ARM #3 손목 카메라 오류 ({exc!r}) -> PhysX 자세로 조임")
        if self._handle is None and self.robot_failed is None and steps >= 5:
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.robot_failed = f"ARM #3 articulation 을 잡지 못함: {exc!r}"
                    self.errors.append(self.robot_failed)
                    self.notify(f"[intake] 경고: ARM #3 을 쓰지 못합니다 ({exc!r}). 볼트를 조이지 않고 내보냅니다")
        if self.arm_busy and owner.executor.active_plan is None:
            self.arm_busy = False
        self._poll_lid_plan(time)                                 # 계산 프로세스의 덮개 궤적이 왔으면 출발
        for unit in owner.units:
            seal = unit.get("seal")
            if unit["state"] == "outbound" and seal is not None:
                self._at_stop(time, unit)
                continue
            if unit["state"] not in ("at_load", "filled"):
                continue
            if seal is None or seal["state"] == "stage":                   # 적재 지점에 서면 덮개를 받침에 올려 둡니다
                if steps >= 5:
                    seal = unit.setdefault("seal", dict(state="stage", started=None))
                    self._stage_lid(time, unit)
                continue
            if unit["state"] != "filled":
                continue
            state = seal["state"]
            if state in ("sealed", "lid_on"):
                continue
            if state == "staged":
                if time - unit["filled_at"] >= self.cell.settle:           # 넣은 드럼이 가라앉은 뒤
                    seal["started"] = round(time, 3)
                    self._check_drum(time, unit)
                continue
            if time - seal["started"] > spec.give_up and not seal.get("gave_up") and state != "lid_move":
                # 그만둠: ARM #3 은 모터를 끄고 쉬는 자세로 (ARM #2 가 덮개를 옮기는 중이면 그 한 바퀴가 끝난 뒤)
                seal["gave_up"] = True
                self._finish(time, unit, f"덮개를 {spec.give_up:.0f} s 안에 덮지 못함 (단계 {state})")
                continue
            if state == "lid_settle" and time >= seal["until"]:
                if self.remote_lid:                                        # ROS 2 제어: arm2 노드의 lid · lid_stand_in 을 기다림
                    seal["state"] = "lid_wait"
                    owner._unit_event("lid_ready", unit, time, attempts=int(seal.get("lid_attempts", 0)),
                                      drum_view=self._drum_view(unit), straightened=seal.get("drum_straightened"))
                else:
                    self._start_lid(time, unit)
            elif state == "lid_wait" and seal.get("lid_job") is not None:
                self._start_lid(time, unit)
            elif state == "lid_move" and not self.arm_busy:
                seal.update(state="lid_check", until=time + 0.5, lid_done=round(time, 3))
            elif state == "lid_check" and time >= seal["until"]:
                self._check_lid(time, unit)
        if self.link is not None:
            self._remote_jobs(time)
            self._publish_state(time)

    # ------------------------------------------------------------------ ARM #3
    def _initialize(self) -> None:
        import numpy as np
        from isaacsim.core.prims import Articulation

        from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020     # isaacsim/ 은 planner() 가 import 경로에 넣음

        spec = self.spec
        robot = Articulation(prim_paths_expr=spec.robot_path, name="intake_arm3")
        robot.initialize()
        tool = p3020.tool_info()
        arm = [robot.get_dof_index(name) for name in p3020.ARM]
        kps, kds = robot.get_gains()
        handle = dict(robot=robot, p3020=p3020, kin=p3020.Kinematics(), tool=tool, arm=arm, np=np,
                      slide=robot.get_dof_index(tool["joints"]["slide"]), spin=robot.get_dof_index(tool["joints"]["spindle"]),
                      kps=np.array(kps, dtype=float), kds=np.array(kds, dtype=float), base=np.array(spec.robot_base, dtype=float),
                      q=None, xyz=None)
        # 쉬는 자세로 놓고 시작합니다
        q = handle["kin"].ik_down(np.array(spec.park_xyz(), dtype=float) - handle["base"])
        start = np.zeros((1, robot.num_dof))
        for name, i in zip(p3020.ARM, arm):
            start[0, i] = q[name]
        start[0, handle["slide"]] = tool["slide"]["stroke"]
        robot.set_joint_positions(start)
        robot.set_joint_velocities(np.zeros((1, robot.num_dof)))
        handle["park_q"] = dict(q)
        handle["cam"] = self._wrist_camera(p3020, tool)
        self._handle = handle
        self._targets(q, spec.park_xyz())
        self._motor(0.0, 0.0)
        self._wall_report()
        self.notify(f"[intake] 덮개 준비: ARM #3 P3020 + 볼트 러너 (관절 {robot.num_dof} 개, 나사 관절 리드 {spec.pitch * 1000.0:.0f} mm, CPU PhysX)")

    def _wall_report(self) -> None:
        """시작할 때: 쉬는 자세에서 정지 지점 (카메라 자세 · 첫 볼트)까지 도는 길의 벽 여유를 알립니다."""
        h, spec, np = self._handle, self.spec, self._handle["np"]
        try:
            cell = self.cell
            stop = spec.stop_xy(cell.load_xy, cell.out_dir)
            body_z = cell.overpack_base_z
            x0, y0 = ls.bolt_world_xy(spec, stop, 0.0)[spec.order[0]]
            goals = {"첫 볼트": h["kin"].ik_down(np.array((x0, y0, spec.transit_z(body_z))) - h["base"])}
            if h.get("cam") is not None:
                goals["카메라"] = h["cam"]["kin"].ik_down(np.array((stop[0], stop[1], spec.seat_z(body_z) + spec.look_height)) - h["base"])
            parts = []
            for name, q in goals.items():
                _, gap, how = self._swing_route(h["park_q"], q)
                parts.append(f"{name} {gap:.2f} m ({how})")
            x0w, y0w, x1w, y1w = spec.wall_inner
            self.notify(f"[intake] ARM #3 쉬는 자세 -> {', '.join(parts)} 벽 여유 (핫셀 벽 안쪽 x {x0w:.2f} ~ {x1w:.2f}, "
                        f"y {y0w:.2f} ~ {y1w:.2f}, 지킬 여유 {spec.wall_margin:.2f} m)")
        except Exception as exc:
            self.errors.append(f"ARM #3 벽 여유 계산: {exc!r}")

    def _targets(self, q: Dict, xyz) -> None:
        h = self._handle
        h["q"], h["xyz"] = dict(q), h["np"].array(xyz, dtype=float)
        h["robot"].set_joint_position_targets(h["np"].array([[q[name] for name in h["p3020"].ARM]]), joint_indices=h["arm"])

    def _command(self, xyz) -> None:
        """소켓 입구를 세계 좌표 xyz 에, 공구는 아래로."""
        h = self._handle
        self._targets(h["kin"].ik_down(h["np"].array(xyz, dtype=float) - h["base"], seed=h["q"]), xyz)

    def _motor(self, rpm: float, torque: float) -> None:
        """모터 곡선: 멈췄을 때 정지 토크, 무부하 속도에서 0. rpm > 0 이 조이는 방향."""
        h = self._handle
        h["motor"] = (float(rpm), float(torque))
        w = rpm * math.pi / 30.0
        h["kds"][0, h["spin"]] = torque / abs(w) if w else 0.5      # 멈춤: 브레이크
        h["kps"][0, h["spin"]] = 0.0
        h["robot"].set_gains(kps=h["kps"], kds=h["kds"])
        # 정지 토크를 넘지 않게: 속도 구동만으로는 스핀들이 튕겨 뒤로 돌 때 더 세게 밉니다
        h["robot"].set_max_efforts(h["np"].array([[torque if w else self.spec.torque]]), joint_indices=[h["spin"]])
        h["robot"].set_joint_velocity_targets(h["np"].array([[w]]), joint_indices=[h["spin"]])

    def _wait(self, seconds: float):
        for _ in range(max(1, int(seconds * self._hz))):
            yield

    def _line(self, target, seconds: float):
        h = self._handle
        start, np = h["xyz"].copy(), h["np"]
        steps = max(1, int(seconds * self._hz))
        for i in range(1, steps + 1):
            self._command(start + (np.array(target, dtype=float) - start) * _smooth(i / steps))
            yield

    def _swing_route(self, q0: Dict, q_goal: Dict):
        """크게 도는 길 (lid_seal.plan_swing): 경유 관절각들, 벽 여유, 고른 방법."""
        h, spec = self._handle, self.spec
        return ls.plan_swing(h["kin"], h["base"], q0, q_goal, spec.wall_inner, spec.wall_margin, spec.tuck_radius, spec.park_tcp_z)

    def _swing(self, q_goal: Dict, xyz, seconds: float):
        """크게 돕니다 (쉬는 자세 <-> 오버팩 위). 관절 보간이 핫셀 벽에 wall_margin 보다 가까워지면 팔을 접고 J1 을 돌린 뒤
        펼칩니다 (lid_seal.plan_swing). 구간마다 시간은 관절이 도는 양에 비례 (관절 보간 그대로일 때 seconds)."""
        h = self._handle
        q0 = dict(h["q"])
        q_goal = {name: float(q_goal[name]) for name in q0}
        try:
            route, gap, how = self._swing_route(q0, q_goal)
        except Exception as exc:                                        # 계산이 안 되면 관절 보간 그대로
            route, gap, how = [q_goal], float("nan"), f"direct ({exc!r})"
        if not gap >= self.spec.wall_margin:
            self.errors.append(f"ARM #3 이 도는 길의 벽 여유 {gap:.2f} m < {self.spec.wall_margin:.2f} m ({how})")
            self.notify(f"[intake] t={self._now:6.1f}s 경고: ARM #3 이 도는 길이 핫셀 벽에 가깝습니다 (여유 {gap:.2f} m, {how})")
        elif how != "direct":
            self._swing_routes[how] = self._swing_routes.get(how, 0) + 1
        span = max(max(abs(q_goal[n] - q0[n]) for n in q0), 1.0e-6)
        start = q0
        for k, q_next in enumerate(route):
            delta = max(abs(q_next[n] - start[n]) for n in start)
            steps = max(1, int(max(0.6, seconds * delta / span) * self._hz))
            here = xyz if k == len(route) - 1 else h["kin"].fk(q_next)[:3, 3] + h["base"]
            for i in range(1, steps + 1):
                s = _smooth(i / steps)
                self._targets({name: start[name] + (q_next[name] - start[name]) * s for name in start}, here)
                yield
            start = q_next

    def _abort_sequence(self):
        """모터를 끄고 쉬는 자세로."""
        h = self._handle
        self._look = None                                             # 찍던 중이었으면 그만둠
        self._motor(0.0, 0.0)
        try:
            x, y, z = (float(v) for v in h["xyz"])
            yield from self._line((x, y, max(z, self.spec.park_tcp_z)), 1.0)
        except Exception:
            pass
        yield from self._swing(h["park_q"], self.spec.park_xyz(), self.spec.swing)

    def _bolt_sequence(self, unit: Dict):
        spec, h, seal = self.spec, self._handle, unit["seal"]
        np = h["np"]
        view = yield from self._look_sequence(unit)                   # 손목 카메라로 한 장: 볼트 좌표 (못 구하면 None)
        body = self._bolt_frame(unit, view)
        if body is None:
            seal.update(state="bolts_done", problem="본체 자세를 읽지 못함")
            return
        center, body_z, yaw = body
        holes = ls.bolt_world_xy(spec, center, yaw)
        transit = spec.transit_z(body_z)
        x0, y0 = holes[spec.order[0]]
        yield from self._swing(h["kin"].ik_down(np.array((x0, y0, transit)) - h["base"]), (x0, y0, transit), spec.swing)
        for k in spec.order:
            if unit not in self.owner.units:                          # 오버팩이 치워짐
                break
            yield from self._one_bolt(unit, k, body)
        yield from self._swing(h["park_q"], spec.park_xyz(), spec.swing)
        seal["state"] = "bolts_done"

    # ------------------------------------------------------------------ ARM #3 손목 카메라: 볼트 자리
    def _wrist_camera(self, p3020, tool) -> Optional[Dict]:
        """볼트 러너의 D455 컬러 카메라 prim 과 초점 거리. 없으면 None (PhysX 자세로 조임)."""
        spec, eye = self.spec, getattr(self.owner, "eye", None)
        if not spec.look or eye is None:
            return None
        try:
            name = str(tool["camera"]["frames"]["camera_color_optical_frame"]["prim"]).split("/")[-1]
            prim = next((p for p in Usd.PrimRange(self.stage.GetPrimAtPath(spec.robot_path)) if p.IsA(UsdGeom.Camera) and p.GetName() == name), None)
            if prim is None:
                raise RuntimeError(f"{spec.robot_path} 아래에 카메라 {name} 이 없음")
            camera = UsdGeom.Camera(prim)
            fx = float(camera.GetFocalLengthAttr().Get()) / float(camera.GetHorizontalApertureAttr().Get()) * spec.look_resolution[0]
            if not eye.add_view(BOLT_VIEW, str(prim.GetPath()), spec.look_resolution):
                raise RuntimeError("상단 카메라(repack_camera)를 쓰지 못함")
            return dict(path=str(prim.GetPath()), fx=fx, kin=p3020.Kinematics(tip="camera_color_optical_frame"))
        except Exception as exc:
            self.errors.append(f"ARM #3 손목 카메라를 쓰지 못함: {exc!r}")
            self.notify(f"[intake] 경고: ARM #3 손목 카메라를 쓰지 못합니다 ({exc!r}). 볼트 자리는 PhysX 자세로 구합니다")
            return None

    def _look_sequence(self, unit: Dict):
        """오버팩이 앞에 서면: 카메라를 덮개 위 look_height 에 아래를 보게 세우고 한 장 찍어 볼트 자리를 구합니다.
        돌려주는 것: repack_camera.BoltView 의 기록 (dict) 또는 None (카메라를 못 씀 · 못 구함)."""
        spec, h = self.spec, self._handle
        cam, np = h.get("cam"), h["np"]
        if cam is None:
            return None
        cell = self.cell
        stop = spec.stop_xy(cell.load_xy, cell.out_dir)               # 레인이 세우는 자리 (도면값)
        seat = spec.seat_z(cell.overpack_base_z)
        try:
            q = cam["kin"].ik_down(np.array((stop[0], stop[1], seat + spec.look_height)) - h["base"])
        except Exception as exc:
            self.notify(f"[intake] t={self._now:6.1f}s 덮개: ARM #3 이 카메라를 덮개 위에 세우지 못함 ({exc}) -> PhysX 자세로 조임")
            return None
        yield from self._swing(q, h["kin"].fk(q)[:3, 3] + h["base"], spec.swing)
        yield from self._wait(spec.look_settle)
        self._look = dict(unit=unit, nominal=stop, seat=seat, result=None)
        while self._look["result"] is None:                           # update() 가 프레임마다 찍고 추정합니다
            yield
        result, self._look = self._look["result"], None
        return result or None

    def _camera_pose(self):
        """손목 카메라의 광학 좌표 -> 세계 좌표 (4x4): 지금 관절각의 정기구학 + 로봇 받침 자리."""
        h = self._handle
        np, robot = h["np"], h["robot"]
        joints = robot.get_joint_positions()[0]
        q = {name: float(joints[i]) for name, i in zip(h["p3020"].ARM, h["arm"])}
        pose = np.array(h["cam"]["kin"].fk(q), dtype=float)
        pose[:3, 3] += h["base"]
        return pose

    def _serve_look(self, time: float) -> None:
        """프레임마다: 한 장을 받으면 볼트 검출을 스레드에 맡기고 (detect_bolts), 끝나면 결과를 씁니다."""
        look, spec, h, eye = self._look, self.spec, self._handle, self.owner.eye
        unit = look["unit"]
        job = look.get("job")
        if job is None:
            shot = eye.view_shot(BOLT_VIEW, time, unit["index"], noise=False)
            if shot is None:
                return
            if shot is False:
                look["result"] = False
                self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #3 손목 카메라 영상이 나오지 않음 -> PhysX 자세로 조임")
                return
            fx = h["cam"]["fx"]
            look["rgb"] = shot["rgb"]
            look["job"] = Background(detect_bolts, shot["depth"], shot.get("noise"), fx, self._camera_pose(), look["nominal"],
                                     look["seat"], spec.dims, spec.bolt_count, spec.first_bolt_deg, spec.look_height / fx,
                                     spec.look_min_found, name="intake-bolt-view")
            return
        if not job.done():
            return
        look["job"] = None
        dims = spec.dims
        view = job.result()
        record = view.record()
        record["detect_ms"] = round(job.seconds * 1000.0, 1)
        truth = None
        if view.ok:                                                   # 확인용: PhysX 의 볼트 자리와 견줌 (제어에는 쓰지 않음)
            record["body_z"] = round(view.plane_z - float(dims["lid"]["flange_thickness"]) - float(dims["seat_z"]), 4)
            worst, body = 0.0, self._body(unit)
            heads = [self.pose(bolt_body_path(unit["path"], k)) for k in range(spec.bolt_count)]
            heads = [(float(h[0][0]), float(h[0][1])) for h in heads if h is not None]
            for b in view.bolts:                                      # 찾은 머리마다 가장 가까운 볼트 (볼트 k 가 구멍 k 에 있지 않을 수 있음)
                if heads:
                    worst = max(worst, min(math.hypot(b["xy"][0] - x, b["xy"][1] - y) for x, y in heads))
            record["bolt_error_mm"] = round(worst * 1000.0, 2)
            if body is not None:
                truth = body[0]
                record["body_z_error_mm"] = round((record["body_z"] - body[1]) * 1000.0, 2)
        if view.center is not None:
            record["xy"] = [round(v, 4) for v in view.center]         # 기록의 error_mm = 본체 중심과의 차이
        _, again = eye.view_log(BOLT_VIEW, unit["index"], time, record, truth, look.pop("rgb", None), view.ok)
        if view.ok:
            look["result"] = record
            self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #3 손목 카메라: 오버팩 #{unit['index']} 볼트 머리 {view.found}/{spec.bolt_count} 개 "
                        f"(허프 원 검출) -> 좌표 {spec.bolt_count} 개 저장, 중심 ({view.center[0]:.3f}, {view.center[1]:.3f}), "
                        f"돌아 있는 각 {view.yaw_deg:+.2f} 도, 찾은 머리와 맞춘 자리 차이 {view.rms_mm:.1f} mm "
                        f"(PhysX 와 견줌: 볼트 자리 최대 {record['bolt_error_mm']:.1f} mm, 높이 {record.get('body_z_error_mm')} mm), "
                        f"검출 {record['detect_ms']:.0f} ms (프레임 밖 스레드)")
        elif again:
            self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #3 손목 카메라: 볼트 자리를 구하지 못함 ({view.reason}) -> 다시 찍음")
        else:
            look["result"] = False
            self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #3 손목 카메라: 볼트 자리를 구하지 못함 ({view.reason}) -> PhysX 자세로 조임")

    def _saved_frame(self, unit: Dict):
        """첫 작업에서 정한 볼트 자리 (_bolt_frame 이 seal["bolt_view"] 에 저장): 카메라 값이면 그것, 아니면 지금 PhysX 자세."""
        view = unit["seal"].get("bolt_view") or {}
        if view.get("source") == "camera":
            return (float(view["center"][0]), float(view["center"][1])), float(view["body_z"]), math.radians(float(view["yaw_deg"]))
        return self._body(unit)

    def _bolt_frame(self, unit: Dict, view: Optional[Dict]):
        """조일 때 쓰는 본체 중심 · 밑면 높이 · 회전각: 손목 카메라가 구했으면 그것 (좌표를 seal["bolt_view"] 에 저장), 아니면 PhysX."""
        seal = unit["seal"]
        if view:
            seal["bolt_view"] = dict(view, source="camera")
            self.looks["camera"] += 1
            return (float(view["center"][0]), float(view["center"][1])), float(view["body_z"]), math.radians(float(view["yaw_deg"]))
        body = self._body(unit)
        if body is not None:
            seal["bolt_view"] = dict(source="physx")
            self.looks["physx"] += 1
        return body

    def _one_bolt(self, unit: Dict, k: int, body):
        """볼트 하나: 머리 위 -> 느리게 씌움 -> 토크 감지 정지 -> 올라옴. 기록을 seal["bolts"] 에 남기고 돌려줍니다
        (같은 볼트를 다시 조이면 (arm3 노드) 앞 기록을 바꿈)."""
        spec, h, seal = self.spec, self._handle, unit["seal"]
        robot = h["robot"]
        center, body_z, yaw = body
        x, y = ls.bolt_world_xy(spec, center, yaw)[k]
        approach, transit = spec.approach_z(body_z), spec.transit_z(body_z)
        work = spec.work_z(body_z, h["tool"]["socket"]["pocket_depth"])
        seat_slide = h["tool"]["slide"]["stroke"] - spec.preload      # 다 조인 머리에 소켓이 얹혔을 때 슬라이드 위치
        stop = ls.TorqueStop(spec, self._hz, seat_slide, self._motor)
        if math.hypot(x - float(h["xyz"][0]), y - float(h["xyz"][1])) > 0.002:
            yield from self._line((x, y, transit), 1.5)           # 덮개 칼라 위로 건너감
        yield from self._line((x, y, approach), 0.5)
        yield from self._wait(0.25)                                   # 팔이 가라앉음
        self._motor(spec.slow_rpm, spec.engage_torque)                # 느리게: 소켓이 육각 머리에 씌워짐
        yield from self._line((x, y, work), 1.0)
        yield from self._wait(spec.engage)
        t0 = self._step
        stop.start(self._step)
        spin = float(robot.get_joint_positions()[0, h["spin"]])
        while self._step - t0 < spec.bolt_timeout * self._hz:
            yield
            joints = robot.get_joint_positions()[0]
            # 스핀들 속도는 엔코더 값의 차이로 봅니다 (솔버의 관절 속도는 접촉 중에 실제 회전과 다르게 튐)
            speed, spin = (float(joints[h["spin"]]) - spin) * self._hz, float(joints[h["spin"]])
            if stop.update(self._step, speed, float(joints[h["slide"]])):
                break
        self._motor(0.0, 0.0)
        b = (seal.get("bolt_at") or list(range(spec.bolt_count)))[k]    # 구멍 k 에 앉은 볼트 (_engage)
        head = self.pose(bolt_body_path(unit["path"], b))             # 확인용 (제어에는 쓰지 않음)
        error = None if head is None else float(head[0][2]) - spec.seated_head_z(body_z)
        seated = ls.bolt_seated(spec, error)                          # 체결 높이 위 2 mm ~ 아래 6 mm (seal.yaml)
        record = dict(bolt=k, seated=seated, head_error_mm=None if error is None else round(error * 1000.0, 3),
                      seconds=round((self._step - t0) / self._hz, 3), stopped_by=stop.by or "timeout",
                      torque_nm=round(stop.torque, 2), jams=stop.jams, spindle_turns=round(stop.turned, 2),
                      clamp_n=None if self._screw is None else round(self._screw["coupling"].force[b], 1),
                      turns=None if self._screw is None else round(self._screw["coupling"].turns[b], 3))
        if b != k:
            record["bolt_body"] = b
        if seated and b not in seal.setdefault("frozen", []):
            # 다 조인 볼트는 그 자세 그대로 kinematic 으로 굳힙니다 (본체도 정지 지점에서 kinematic): 나사 관절 · 결합 계산이
            # 더 돌지 않고, 이어서 조이는 동안 소켓이 들려도 볼트가 따라 움직이지 않습니다. 내보낼 때 (_finish) 다시 동적으로.
            if park.freeze(self.stage, bolt_body_path(unit["path"], b), head):
                seal["frozen"].append(b)
        before = [b for b in seal["bolts"] if b["bolt"] == k]
        if before:
            record["attempt"] = before[-1].get("attempt", 1) + 1
            seal["bolts"] = [b for b in seal["bolts"] if b["bolt"] != k]
        seal["bolts"].append(record)
        yield from self._line((x, y, transit), 0.8)
        return record

    # ------------------------------------------------------------------ 물리 스텝
    def physics_step(self, time: float, dt: float) -> None:
        try:
            self._physics_step(time, dt)
        except Exception as exc:                                      # 여기서 난 오류로 레인 제어(OverpackCell)가 건너뛰지 않게
            if len(self.errors) < 20:
                self.errors.append(f"ARM #3 물리 스텝: {exc!r}")
                self.notify(f"[intake] t={time:6.1f}s 덮개: 경고: ARM #3 물리 스텝 오류 ({exc!r})")

    def _physics_step(self, time: float, dt: float) -> None:
        h = self._handle
        if h is None:
            return
        self._now = float(time)
        self._step += 1
        if dt > 1e-6:
            self._hz = 1.0 / float(dt)
        # Isaac Sim 5.1 의 Articulation 은 스테이지에서 prim 이 지워지면 (어느 prim 이든) 물리 뷰를 버립니다
        # (articulation.py 의 _on_prim_deletion). 로봇은 그대로이므로 뷰만 다시 잡습니다.
        if getattr(h["robot"], "_physics_view", None) is None:
            try:
                try:
                    h["robot"]._physics_view = None                   # 지워진 속성을 되돌려야 initialize() 가 돕니다
                    h["robot"].initialize()
                except Exception:                                     # 안 되면 뷰 객체를 새로 만듭니다
                    from isaacsim.core.prims import Articulation

                    fresh = Articulation(prim_paths_expr=self.spec.robot_path, name=f"intake_arm3_{self.revived + 1}")
                    fresh.initialize()
                    h["robot"] = fresh
            except Exception as exc:
                if self.robot_failed is None:
                    self.robot_failed = f"ARM #3 articulation 뷰를 다시 잡지 못함: {exc!r}"
                    self.errors.append(self.robot_failed)
                    self.notify(f"[intake] t={time:6.1f}s 덮개: 경고: {self.robot_failed}")
                return
            self.revived += 1
            if self.revived <= 3:
                self.notify(f"[intake] t={time:6.1f}s 덮개: ARM #3 articulation 뷰를 다시 잡음 (스테이지에서 prim 이 지워짐)")
        if self._step % max(1, int(round(self._hz / 60.0))) == 0:     # 초당 60 번: 팔 무게를 받치는 토크
            h["p3020"].gravity_feedforward(h["robot"], h["arm"])
        if self._screw is not None:
            self._screw_step()
        if self._run is None:
            return
        if self.estop:                                                # ROS 2 제어: 비상 정지 · 명령 끊김 -> 그 자리에 섬
            if self._paused_motor is None:
                self._paused_motor = h.get("motor", (0.0, 0.0))
                self._motor(0.0, 0.0)
            return
        if self._paused_motor is not None:                            # 풀림: 스핀들 명령을 되돌리고 이어 감
            self._motor(*self._paused_motor)
            self._paused_motor = None
        try:
            next(self._run)
        except StopIteration:
            self._run, self._run_unit, self._aborting, self._job = None, None, False, None
        except Exception as exc:                                      # 닿지 않는 자리 등: 모터를 끄고 쉬는 자세로
            unit, self._run_unit = self._run_unit, None
            aborting, self._aborting = self._aborting, False
            self.errors.append(f"ARM #3 동작 실패: {exc!r}")
            if self.link is not None and self._job is not None:           # ROS 2 제어: 노드가 다시 조일지 · 그만둘지 정함
                self._arm3_event(dict(job=self._job.get("job"), op=self._job.get("op"), unit=self._job.get("unit"),
                                      bolt=self._job.get("bolt"), outcome="failed", detail=repr(exc)))
                self._job = None
            elif unit is not None and unit.get("seal") and unit["seal"]["state"] == "bolts":
                unit["seal"].update(state="bolts_done", problem=f"ARM #3 동작 실패 ({exc})")
            if aborting:                                              # 쉬는 자세로 가다가 또 실패: 되풀이하지 않고 세워 둡니다
                self._run = None
                self.notify(f"[intake] t={time:6.1f}s 덮개: 경고: ARM #3 이 쉬는 자세로 가지 못함 ({exc!r}) -> 그 자리에 세워 둠")
                return
            self.notify(f"[intake] t={time:6.1f}s 덮개: 경고: ARM #3 동작 실패 ({exc!r}) -> 쉬는 자세로")
            try:
                self._run, self._aborting = self._abort_sequence(), True
            except Exception:
                self._run = None

    # ------------------------------------------------------------------ 끝
    def close(self) -> None:
        self._run, self._run_unit = None, None
        if self._perf is not None:
            self._perf.close()
        if self._handle is not None:
            try:
                self._motor(0.0, 0.0)
            except Exception:
                pass

    def summary(self) -> Dict:
        bolts = [b for r in self.records for b in r["bolts"]]
        errors = [abs(b["head_error_mm"]) for b in bolts if b["head_error_mm"] is not None]
        return dict(enabled=True, ready=self._handle is not None, robot_failed=self.robot_failed, thread=self.spec.thread,
                    pitch_m=self.spec.pitch, units=len(self.records), sealed=sum(r["sealed"] for r in self.records),
                    drop_released=sum(bool(r["drop_released"]) for r in self.records),
                    drums_straightened=sum(r["drum_straightened"] is not None for r in self.records),
                    lid_by_arm2=sum(r["lid_by"] == "arm_2" for r in self.records),
                    lid_by_stand_in=sum(r["lid_by"] == "stand_in" for r in self.records),
                    lid_retries=sum(max(0, r["lid_attempts"] - 1) for r in self.records),
                    simplified=sum(bool(r["simplified"] and r["simplified"]["welded"]) for r in self.records),
                    bolt_views=dict(self.looks), arm3_swing_routes=dict(self._swing_routes),
                    lid_stack=dict(count=self.spec.lid_stack_count if self._stack else 0, left=self.stack_left, refills=self.stack_refills),
                    stop_b_m=self.spec.stop_b, bolt_drive="screw_joint", control="ros" if self.link is not None else "local",
                    bolts=len(bolts), bolts_seated=sum(b["seated"] for b in bolts),
                    max_head_error_mm=max(errors, default=None), fps={} if self._perf is None else self._perf.summary(), records=self.records, errors=self.errors)
