"""본선 끝 팔레타이저: 픽업 지점에 멈춘 드럼을 ARM #1 이 집어 등급별 팔레트(2x2)에 쌓습니다.

로봇 · 그리퍼 · 궤적은 fanuc_m900ib700e 의 것을 그대로 씁니다 (FANUC M-900iB/700E + 방사형 갈고리 그리퍼,
facility_arm_controller.DualFanucSafetyPlanner / ArmTaskExecutor). 여기서는 그것을 반입 라인에 잇기만 합니다.

  드럼은 끝까지 동적 강체입니다 (컨베이어 위와 같은 설정). 갈고리 4 개가 드럼 밴드 아래로 닫혀 접촉으로 들어 올립니다.
  드럼을 그리퍼에 붙이거나 자세를 덮어쓰지 않습니다.

  픽업 지점에 드럼이 멈춤 -> 등급의 팔레트에서 빈 자리(로봇에서 먼 자리부터) -> 접근 · 하강 · 갈고리 닫기 ->
  100 mm 시험 들기 (여기서 드럼이 따라 올라왔는지 봄) -> 넘기기 -> 내려놓기 -> 갈고리 열기 -> 복귀.
  팔레트 4 자리가 차면 exchange_after_s 뒤에 그 드럼들을 치웁니다 (지게차가 팔레트를 바꿔 간 것으로 침).
  팔레트 교체 셀이 있는 USD (forklift_cell.py)면 대역 대신 Forklift C 가 꽉 찬 팔레트를 저장 구역으로 옮기고,
  ARM #1 이 보충 스택의 빈 팔레트를 그 적재 자리에 놓은 뒤 다시 채웁니다. 지게차가 적재 자리나 ARM #1 작업 범위 안에
  있으면 팔은 그 자리에서 멈춥니다. 채우는 순서는 J1 회전이 큰 자리부터 (ordered_pallet_slots_by_j1_rotation).

PalletBook, load_spec, grade_of 는 Isaac Sim 없이 씁니다. Palletizer 는 Isaac Sim 파이썬에서, 재생 중에만 만듭니다.

ROS 2 제어 (INTAKE_CONTROL 에 arm1, ros_control.py): set_remote() 를 부르면 스스로 집기 시작하지 않고 arm1 노드
(ros2_ws/src/nuclear_intake)의 작업만 합니다. update_remote() 가 받은 작업을 하고 결과를 arm1/events 로 알립니다.
  palletize {job, index, grade, slot, pick_xy?}   그 드럼을 그 자리에 놓음 (pick_xy = Cam2 로 잰 드럼 중심, 없으면 PhysX 자세)
  stand_in  {job, index}                          대역이 치움 (line_runtime 이 드럼을 지움)
  exchange  {job, grade, indices}                 팔레트 교체 (대역): 그 드럼들을 지움. 팔레트 교체 셀이 있으면 Forklift C 가 옮기고
                                                  ARM #1 이 빈 팔레트를 놓은 뒤 exchanged 를 알림 (시작할 때 started)
자리 장부 · 다시 시도 · 팔레트 교체 시각은 arm1 노드가 정합니다. 비상 정지(line_cmd 의 estop)면 팔이 그 자리에 멈춥니다.
"""
from __future__ import annotations

from dataclasses import dataclass, replace
import math
from pathlib import Path
import sys
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import yaml

from . import rigid_park as park

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "diverter.yaml"
FACILITY_CONFIG = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"

GRADES = ("A", "B")                         # A = 저준위 (Load A), B = 중준위 (Load B)
GRADE_OF_LABEL = {"low": "A", "intermediate": "B"}
SLOTS = 4                                   # 팔레트 한 장에 2x2
CARRY_PHASES = ("TEST_LIFT_ASCENT", "TEST_LIFT_VERIFY", "ASCEND_PICK_CLEAR", "SWING_TRANSFER", "SWING_TRANSFER_ARC_1",
                "SWING_TRANSFER_ARC_2", "DESCEND_PLACE_ZERO_DROP")


@dataclass(frozen=True)
class PalletizerSpec:
    enabled: bool
    robot_path: str
    gripper_path: str
    pallets: Dict[str, str]                 # 등급 -> 시설의 팔레트 prim (그 위의 모형 드럼을 끄고, 윗면에 충돌체를 둡니다)
    deck_top_z: float                       # 팔레트 윗면 높이 (m)
    deck_size: Tuple[float, float, float]   # 팔레트 충돌체 크기 (m)
    settle: float                           # 드럼이 멈춘 뒤 집기 시작까지 (s)
    transfer: float                         # 선회 시간 하한 (s). 실제 시간은 J1 회전각 / J1_LOADED_PEAK_DEG_S
    min_lift: float                         # 시험 들기에서 드럼이 이만큼 올라와야 잡은 것 (m)
    max_attempts: int                       # 한 드럼을 집어 보는 횟수. 넘으면 대역이 치웁니다
    place_tolerance: float                  # 내려놓은 자리 오차 허용 (m). 넘으면 놓친 것으로 보고 치움
    exchange_after: float                   # 팔레트가 찬 뒤 비우기까지 (s)
    place_precise_tolerance: float = 0.015  # 정밀 놓기 기준 (m). 넘어도 place_tolerance 안이면 두고 place_precise=False


def load_spec(config_path: Optional[Path] = None, enabled: Optional[bool] = None) -> PalletizerSpec:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8")).get("palletizer") or {}
    pallets = {str(k): str(v) for k, v in (cfg.get("pallets") or {}).items()}
    if set(pallets) != set(GRADES):
        raise ValueError(f"palletizer.pallets 에는 등급 {GRADES} 의 팔레트 prim 을 적습니다: {sorted(pallets)}")
    for path in (cfg["robot_path"], cfg["gripper_path"], *pallets.values()):
        if not str(path).startswith("/") or "//" in str(path):
            raise ValueError(f"palletizer: prim 경로가 아닙니다: {path!r}")
    size = tuple(float(v) for v in cfg["deck_size_m"])
    spec = PalletizerSpec(
        enabled=bool(cfg.get("enabled", False)) if enabled is None else bool(enabled),
        robot_path=str(cfg["robot_path"]), gripper_path=str(cfg["gripper_path"]), pallets=pallets,
        deck_top_z=float(cfg["deck_top_z_m"]), deck_size=size, settle=float(cfg["settle_s"]),
        transfer=float(cfg["transfer_s"]), min_lift=float(cfg["min_lift_m"]), max_attempts=int(cfg["max_attempts"]),
        place_tolerance=float(cfg["place_tolerance_m"]), exchange_after=float(cfg["exchange_after_s"]),
        place_precise_tolerance=float(cfg.get("place_precise_tolerance_m", 0.015)))
    if len(size) != 3 or min(size) <= 0.0 or spec.deck_top_z < size[2]:
        raise ValueError("palletizer.deck_size_m 은 양수 셋이고 deck_top_z_m 은 그 두께보다 커야 합니다")
    if spec.max_attempts < 1 or spec.min_lift <= 0.0 or spec.settle < 0.0 or spec.exchange_after < 0.0:
        raise ValueError("palletizer: max_attempts >= 1, min_lift_m > 0, settle_s >= 0, exchange_after_s >= 0")
    if not 0.0 < spec.place_precise_tolerance <= spec.place_tolerance:
        raise ValueError("palletizer.place_precise_tolerance_m 은 0 보다 크고 place_tolerance_m 이하여야 합니다")
    return spec


def drum_label_face_deg(stage, path: str) -> float:
    """드럼 로컬 좌표에서 라벨 중심이 보는 방위 (도). 에셋 customData drum.label_face_deg (make_drum_assets.py), 없으면 0 (+X)."""
    prim = stage.GetPrimAtPath(path) if stage is not None else None
    data = prim.GetCustomDataByKey("drum") if prim else None
    try:
        return float((data or {}).get("label_face_deg", 0.0))
    except (TypeError, ValueError):
        return 0.0


def label_world_deg(quat_xyzw, label_face_deg: float = 0.0) -> float:
    """PhysX 자세 쿼터니언 (qx, qy, qz, qw) 의 드럼에서 라벨이 보는 월드 방위 (도, 수평 투영)."""
    qx, qy, qz, qw = (float(v) for v in quat_xyzw)
    a = math.radians(label_face_deg)
    lx, ly = math.cos(a), math.sin(a)                       # 로컬 라벨 방향 (수평)
    # 회전 행렬의 위 두 행으로 (lx, ly, 0) 을 돌림
    wx = (1 - 2 * (qy * qy + qz * qz)) * lx + 2 * (qx * qy - qz * qw) * ly
    wy = 2 * (qx * qy + qz * qw) * lx + (1 - 2 * (qx * qx + qz * qz)) * ly
    return math.degrees(math.atan2(wy, wx))


def grade_of(info, verdict: Optional[Dict]) -> str:
    """드럼을 올릴 팔레트의 등급: 라벨 판독 결과가 있으면 그것, 없으면 드럼을 뽑을 때 정한 등급."""
    kind = ((verdict or {}).get("label") or {}).get("kind")
    return GRADE_OF_LABEL.get(kind, info.grade)


class PalletBook:
    """팔레트별 자리 장부. order[등급] = 채우는 순서 (로봇에서 먼 자리부터)."""

    def __init__(self, order: Dict[str, Sequence[int]]):
        for grade in GRADES:
            if sorted(order[grade]) != list(range(SLOTS)):
                raise ValueError(f"{grade} 팔레트의 자리 순서가 0..{SLOTS - 1} 이 아닙니다: {order[grade]}")
        self.order = {grade: tuple(order[grade]) for grade in GRADES}
        self.placed: Dict[str, Dict[int, int]] = {grade: {} for grade in GRADES}       # 등급 -> {자리: 드럼 번호}
        self.exchanges = {grade: 0 for grade in GRADES}

    def next_slot(self, grade: str) -> Optional[int]:
        return next((slot for slot in self.order[grade] if slot not in self.placed[grade]), None)

    def place(self, grade: str, slot: int, index: int) -> None:
        if slot in self.placed[grade]:
            raise ValueError(f"{grade} 팔레트의 자리 {slot} 에는 이미 드럼 #{self.placed[grade][slot]} 이 있습니다")
        self.placed[grade][slot] = index

    def full(self, grade: str) -> bool:
        return len(self.placed[grade]) >= SLOTS

    def clear(self, grade: str) -> List[int]:
        gone = sorted(self.placed[grade].values())
        self.placed[grade] = {}
        self.exchanges[grade] += 1
        return gone


class Palletizer:
    """재생 중의 ARM #1. physics_step 은 물리 스텝마다, update 는 화면 프레임마다 부릅니다."""

    def __init__(self, stage, line_spec, *, notify: Callable[[str], None], pose: Callable, spec: Optional[PalletizerSpec] = None):
        from pxr import Usd, UsdPhysics

        if str(ISAACSIM_DIR) not in sys.path:
            sys.path.append(str(ISAACSIM_DIR))
        from fanuc_m900ib700e import facility_arm_controller as fac

        self.stage, self.line_spec, self.notify, self.pose = stage, line_spec, notify, pose
        self.spec = spec or load_spec()
        self.fac = fac
        roots = [p.GetPath().pathString for p in Usd.PrimRange(stage.GetPrimAtPath(self.spec.robot_path))
                 if p.HasAPI(UsdPhysics.ArticulationRootAPI)] if stage.GetPrimAtPath(self.spec.robot_path) else []
        if not roots:
            raise RuntimeError(f"스테이지에 로봇 {self.spec.robot_path} 이 없습니다: USD 를 다시 만드세요 (intake_line.sh --rebuild)")
        self.root = roots[0]
        self.planner = fac.DualFanucSafetyPlanner(yaml.safe_load(FACILITY_CONFIG.read_text(encoding="utf-8")))
        self.executor = fac.ArmTaskExecutor("arm_1")
        self.executor.current_q_deg = self.planner.arm1_standby_joints()
        self.book = PalletBook({g: self.planner.ordered_pallet_slots_by_j1_rotation(g) for g in GRADES})
        # 팔레트 교체 셀: Forklift C 와 4 방향 팔레트가 있는 USD 면 지게차 교체 · ARM #1 빈 팔레트 보충
        from . import forklift_cell as fc

        self.cell = None
        if fc.present(stage):
            self.cell = fc.ForkliftCell(stage, notify=notify, pose=pose)
            self.spec = replace(self.spec, deck_top_z=self.cell.deck_top_z)        # 팔레트 윗면 (4 방향 팔레트)
        self.refill: Optional[Dict] = None  # ARM #1 이 옮기는 빈 팔레트 (forklift_cell.next_refill)
        self._fork_lock = False             # 지게차가 가까이 있어 팔을 멈춤 (ISO 10218-2)
        self._handle = None                 # articulation (물리가 돌기 시작한 뒤에 잡습니다)
        self._init_tries = 0
        self.failed: Optional[str] = None   # 로봇을 못 쓰게 된 이유 (이때는 대역이 치웁니다)
        self.job: Optional[Dict] = None
        self.attempts: Dict[int, int] = {}
        self._exchange_at: Dict[str, float] = {}
        self._paths: Dict[int, str] = {}    # 팔레트에 놓인 드럼 번호 -> prim
        self.records: List[Dict] = []
        self.errors: List[str] = []
        self.grasp_failures = 0
        self.dropped = 0
        self.remote: Optional[Callable[[str, Dict], None]] = None      # set_remote(): arm1 노드의 작업만 함
        self.estop = False
        self._next_state = 0.0
        from . import plan_worker

        self.plans = plan_worker.shared(notify)     # 궤적 계획은 계산 전용 프로세스에서 (plan_worker.py)
        self._planning: Optional[Dict] = None       # 계산 중인 계획: 끝나면 _poll_plan 이 이어서 시작함

    def set_remote(self, publish: Callable[[str, Dict], None]) -> None:
        """ROS 2 제어 (arm1): publish(토픽, dict) 로 arm1/events · arm1/state 를 보냅니다."""
        self.remote = publish

    # ------------------------------------------------------------------ articulation
    def _initialize(self) -> None:
        import numpy as np
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction

        import gripper_rig as grig          # fanuc_m900ib700e/sim (facility_arm_controller 가 경로에 넣어 둡니다)

        art = SingleArticulation(prim_path=self.root, name="intake_arm1")
        art.initialize()
        names = list(art.dof_names)
        index = {name: i for i, name in enumerate(names)}
        controller = art.get_articulation_controller()
        kp, kd = [np.array(x, float).reshape(-1) for x in controller.get_gains()]
        for joint in self.fac.ARM_JOINT_NAMES:
            kp[index[joint]], kd[index[joint]] = 1.0e8, 1.0e7
        controller.set_gains(kp, kd)
        model = grig.fanuc_asset.select([])[0]
        hooks = [index[h] for h in self.fac.HOOK_JOINT_NAMES if h in index]
        full = np.array(
            model.full_positions(
                names,
                {n: math.radians(float(v)) for n, v in zip(self.fac.ARM_JOINT_NAMES, self.executor.current_q_deg)},
            ),
            dtype=float,
        )
        for i in hooks:
            full[i] = float(self.executor.current_hook_m)
        art.set_joint_positions(full)
        controller.apply_action(ArticulationAction(joint_positions=full, joint_velocities=np.zeros_like(full)))
        self._handle = dict(art=art, controller=controller, names=names, model=model,
                            hooks=hooks, previous=full.copy())
        self.notify(f"[intake] 팔레타이저 준비: ARM #1 (관절 {len(names)} 개, 갈고리 {len(self._handle['hooks'])} 개)")

    def physics_step(self, dt: float) -> None:
        handle = self._handle
        if handle is None:
            return
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        q_deg, hook, moving = self.executor.step(dt, estop_active=self.estop, forklift_in_dock_roi=self._fork_lock)
        full = np.array(handle["model"].full_positions(
            handle["names"], {n: math.radians(float(v)) for n, v in zip(self.fac.ARM_JOINT_NAMES, q_deg)}), dtype=float)
        for i in handle["hooks"]:
            full[i] = float(hook)
        velocity = np.zeros_like(full)
        if moving and handle["previous"] is not None and dt > 1e-5:
            velocity = (full - handle["previous"]) / float(dt)
            for i in handle["hooks"]:
                velocity[i] = 0.0
        handle["previous"] = full.copy()
        handle["controller"].apply_action(ArticulationAction(joint_positions=full, joint_velocities=velocity))

    @property
    def phase(self) -> str:
        return self.executor.current_phase

    # ------------------------------------------------------------------ 프레임
    def update(self, time: float, steps: int, waiting: Optional[Dict]) -> List[int]:
        """waiting: 픽업 지점에 멈춘 드럼 (line_runtime 의 드럼 dict) 또는 None. 대역이 치워야 할 드럼 번호들을 돌려줍니다."""
        if self.failed is not None:
            return [waiting["index"]] if waiting is not None else []
        if self._handle is None:
            if steps < 5:                                       # 물리가 몇 스텝 돈 뒤에 잡습니다
                return []
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.failed = f"로봇 articulation 을 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: 팔레타이저를 쓰지 못합니다 ({exc!r}). 픽업 지점의 드럼은 대역이 치웁니다")
                return []
        give_up: List[int] = []
        self._cell_frame(time, steps)
        for grade, due in list(self._exchange_at.items()):
            if time >= due and grade != self._busy_grade():
                self._exchange(grade, time)
        if self._planning is not None:                         # 궤적을 계산하는 중 (계산 프로세스)
            self._poll_plan(time, give_up)
        elif self.refill is not None:
            self._watch_refill(time)
        elif self.job is not None:
            self._watch(time, give_up)
        elif self.cell is not None and (self.cell.curtain_stop or self.cell.entry_hold):
            pass                                                # 라이트 커튼이 무언가를 감지하거나 지게차 출입 연동 중이면 새 작업을 시작하지 않음
        elif self._start_refill(time):                          # 빈 팔레트를 기다리는 적재 자리가 먼저
            pass
        elif waiting is not None and time - waiting["stopped_at"] >= self.spec.settle:
            self._begin(time, waiting, give_up)
        return give_up

    # ------------------------------------------------------------------ 팔레트 교체
    def _cell_frame(self, time: float, steps: int) -> None:
        """지게차를 한 프레임 돌리고, 지금 하는 일의 적재 자리에 지게차가 있으면 팔을 멈추게 합니다."""
        if self.cell is None:
            return
        self.cell.estop = self.estop
        self.cell.arm_phase = self.phase if self.job is not None else ""     # 시험 침입 (INTAKE_CURTAIN_TEST) 시점
        # 출입 연동 (entry_gate.py): 작업 · 계획 · 궤적이 없으면 팔이 대기 자세에 서 있음 (못 쓰는 팔도 움직이지 않음)
        self.cell.arm_ready = self.failed is not None or self._handle is None or (
            self.job is None and self.refill is None and self._planning is None and not self.executor.is_busy)
        self.cell.update(time, steps)
        grade = self.refill["grade"] if self.refill is not None else (self.job["grade"] if self.job is not None else None)
        busy = self.refill is not None or self.job is not None
        # 라이트 커튼 A · B 중 하나라도 무언가를 감지하면(뮤팅 · 보호정지) 무엇을 하든 멈춤. 커튼이 없으면 예전 규칙
        self._fork_lock = self.cell.curtain_stop if self.cell.curtains else (busy and self.cell.arm_lock(grade))

    def _refill_failed(self, reason: str) -> None:
        """실패를 보충 완료로 위장하거나 팔레트를 순간이동시키지 않는다."""
        self.executor.active_plan = None
        self.executor.aborted_reason = reason
        self.failed = reason
        self.errors.append(reason)
        self.notify(f"[intake] 빈 팔레트 물리 보충 중지: {reason}")

    def _label_outward(self, path: str, pose, slot: int) -> Tuple[float, float]:
        """드럼 라벨이 팔레트 바깥(북쪽 두 자리 = 북, 남쪽 두 자리 = 남)을 보게 하는 (공구 yaw, 이송 중 돌릴 각)."""
        return self.planner.label_outward_turn(slot, label_world_deg(pose[1], drum_label_face_deg(self.stage, path)))

    def _start_refill(self, time: float) -> bool:
        """팔레트가 떠난 적재 자리에 공급 컨베이어 끝의 빈 팔레트를 물리로 옮기기 시작합니다 (궤적 계산을 맡겼으면 True)."""
        if self.cell is None or self._planning is not None or self.executor.is_busy or self._handle is None or self.failed is not None:
            return False
        if self.cell.entry_hold:                                # 지게차 출입 연동 중에는 보충을 시작하지 않음
            return False
        request = self.cell.next_refill(time)
        if request is None:
            return False
        grade = request["grade"]
        ticket = self.plans.submit(
            self.planner.plan_arm1_pallet_refill, (grade, request["stack_xy"]),
            dict(stack_top_z_m=request["stack_top_z"], dock_floor_z_m=request["dock_floor"],
                 pallet_height_m=request["pallet_height"], pallet_top_tcp_m=request["pallet_top_tcp"],
                 pallet_mass_kg=request["mass_kg"], transfer_sec=request["transfer_s"],
                 line_speed_scale=float(request.get("line_speed_scale", 1.0))),
            label=f"ARM #1 빈 팔레트 Load {grade}")
        self._planning = dict(kind="refill", ticket=ticket, request=request)
        self._poll_plan(time, [])                               # 메인 스레드에서 계산했으면 (계산 프로세스를 못 쓸 때) 바로 시작
        return True

    def _refill_planned(self, time: float, pending: Dict, plan, error: Optional[BaseException], give_up: List[int]) -> None:
        """빈 팔레트 궤적이 왔으면 맨 위 팔레트를 동적 강체로 바꾸고 v2 갈고리 접촉으로 집기 시작합니다.
        못 하면 보충한 것처럼 꾸미거나 팔레트를 순간이동시키지 않고 팔레타이저를 멈춥니다 (_refill_failed)."""
        request = pending["request"]
        grade = request["grade"]
        try:
            if error is not None:
                raise error
            if len(self._handle["hooks"]) != 4 or self.fac.GRIPPER_VERSION != "v2":
                raise RuntimeError("물리 보충에는 v2 갈고리 관절 4개가 필요합니다")
            self.cell.take_pallet(request)
            self.executor.start_plan(plan)
        except Exception as exc:
            self._refill_failed(f"Load {grade} 보충 시작 실패: {exc!r}")
            return
        self.refill = dict(request, started_at=time, duration=plan.total_duration_sec, lift_checked=False)
        self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 공급 컨베이어의 빈 팔레트를 v2 갈고리로 집어 Load {grade} 에 놓기 시작 "
                    f"(한 번에 {plan.total_duration_sec:.0f} s)")

    def _watch_refill(self, time: float) -> None:
        job = self.refill
        pose = self.pose(job["pallet"])
        if pose is None:
            self._refill_failed("보충 팔레트 물리 자세를 읽지 못함")
            return
        if not job["lift_checked"] and self.phase in ("TEST_LIFT_VERIFY", "ASCEND_PICK_CLEAR", "SWING_TRANSFER", "SWING_TRANSFER_ARC_1"):
            # 100 mm 시험 들기의 끝에서 실제 상승을 측정한다.
            if self.phase != "TEST_LIFT_VERIFY" or self.executor.seg_elapsed >= 0.20:
                rise = float(pose[0][2]) - (job["stack_top_z"] - job["pallet_height"])
                if rise < 0.06 or self._tilt(pose) > 3.0:
                    self._refill_failed(f"시험 들기 실패: 상승 {rise:.3f} m, 기울기 {self._tilt(pose):.1f}도")
                    return
                job["lift_checked"] = True
                self.notify(f"[intake] 빈 팔레트 시험 들기 통과: {rise:.3f} m")
        if self.executor.active_plan is not None:
            return
        if self.executor.aborted_reason or not job["lift_checked"]:
            self._refill_failed(f"보충 중단: {self.executor.aborted_reason or '시험 들기 미검증'}")
            return
        xyz = pose[0]
        target = self.cell.dock_xy[job["grade"]]
        error = math.hypot(float(xyz[0])-target[0], float(xyz[1])-target[1])
        height = abs(float(xyz[2])-job["dock_floor"])
        if error > 0.05 or height > 0.03 or self._tilt(pose) > 3.0:
            self._refill_failed(f"내려놓기 실패: 위치 오차 {error:.3f} m, 높이 오차 {height:.3f} m")
            return
        try:
            done = self.cell.refilled(job["grade"], job["pallet"], time)
        except Exception as exc:
            self._refill_failed(f"보충 등록 실패: {exc!r}")
            return
        self.refill = None
        self._refill_done(job["grade"], done, time)

    def _refill_done(self, grade: str, job: Dict, time: float) -> None:
        """빈 팔레트가 섰습니다: 자리 장부를 비우고 (ROS 2 제어면 arm1 노드에 exchanged) 다시 채웁니다."""
        gone = [int(i) for i in job.get("indices") or []]
        if self.remote is not None:
            self.book.exchanges[grade] = self.book.exchanges.get(grade, 0) + 1
            self._event(dict(job=job.get("job"), op="exchange", index=None, t=round(time, 3), outcome="exchanged", grade=grade,
                             indices=gone))
        else:
            gone = self.book.clear(grade)
        self.notify(f"[intake] t={time:6.1f}s 팔레타이저: Load {grade} 에 빈 팔레트가 섰습니다 -> 다시 채웁니다 "
                    f"(드럼 {gone} 은 저장 구역으로, {self.book.exchanges[grade]} 번째 교체)")

    def close(self) -> None:
        """멈춤 버튼: 팔레트 · 문을 처음 자리로 (팔레트 교체 셀)."""
        if self.cell is not None:
            self.cell.close()

    # ------------------------------------------------------------------ ROS 2 제어 (arm1)
    def _event(self, data: Dict) -> None:
        if self.remote is not None:
            self.remote("arm1/events", data)

    def update_remote(self, time: float, steps: int, drums: Dict[int, Dict], jobs: List[Dict]) -> List[int]:
        """arm1 노드의 작업을 합니다. drums: 라인 위 드럼 {번호: 드럼 dict}. 대역이 치울 드럼 번호들을 돌려줍니다."""
        give_up: List[int] = []
        if self._handle is None and self.failed is None and steps >= 5:
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.failed = f"로봇 articulation 을 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: 팔레타이저를 쓰지 못합니다 ({exc!r}). arm1 노드에 알립니다")
        for job in jobs:
            op, job_id = job.get("op"), job.get("job")
            reply = dict(job=job_id, op=op, index=job.get("index"), t=round(time, 3))
            try:
                if op == "palletize":
                    why = self._begin_remote(time, job, drums)
                    if why is not None:
                        self._event(dict(reply, outcome="rejected", detail=why))
                elif op == "stand_in":
                    index = int(job["index"])
                    if index in drums:
                        give_up.append(index)
                    self._event(dict(reply, outcome="stand_in", detail="" if index in drums else "라인에 없는 드럼"))
                elif op == "exchange" and self.cell is not None:        # Forklift C 교체 + ARM #1 빈 팔레트 (끝나면 exchanged)
                    grade = str(job["grade"])
                    gone = [int(i) for i in job.get("indices") or []]
                    where = self.cell.request_exchange(grade, [self._paths.pop(i) for i in gone if i in self._paths], gone,
                                                       job=job_id)
                    goes = (f"저장 구역 {where['zone']} 칸 {where['slot']}" if where.get("slot") is not None
                            else f"저장 구역 {where['zone']} 이 다 차서 기다림" if where.get("by") == "full"
                            else "저장 칸은 nuclear_manager 가 정함")
                    self._event(dict(reply, outcome="started", grade=grade, indices=gone, detail=f"{getattr(self.cell, 'vehicle_name', 'Forklift C')} -> {goes}"))
                elif op == "exchange":
                    grade = str(job["grade"])
                    gone = [int(i) for i in job.get("indices") or []]
                    self._remove([self._paths.pop(i) for i in gone if i in self._paths])
                    self.book.exchanges[grade] = self.book.exchanges.get(grade, 0) + 1
                    self.notify(f"[intake] t={time:6.1f}s 팔레타이저: Load {grade} 팔레트 교체 (대역, arm1 노드): 드럼 {gone} 반출")
                    self._event(dict(reply, outcome="exchanged", grade=grade, indices=gone))
                else:
                    self._event(dict(reply, outcome="rejected", detail=f"모르는 작업 {op!r}"))
            except Exception as exc:
                self.errors.append(f"arm1 작업 {job}: {exc!r}")
                self._event(dict(reply, outcome="rejected", detail=repr(exc)))
        self._cell_frame(time, steps)
        if self._planning is not None:                          # 궤적을 계산하는 중 (계산 프로세스)
            self._poll_plan(time, give_up)
        if self.refill is not None:
            self._watch_refill(time)
        elif self.job is None and self._planning is None:
            self._start_refill(time)
        if self.job is not None:
            self._watch(time, give_up)
        if time >= self._next_state:
            self._next_state = time + 0.2
            if self.remote is not None:
                self.remote("arm1/state", dict(t=round(time, 3), ready=self._handle is not None, failed=self.failed,
                                               busy=self.job is not None or self._planning is not None or self.executor.is_busy,
                                               phase=self.phase,
                                               job=None if self.job is None else self.job.get("job"),
                                               index=None if self.job is None else self.job["index"], estop=self.estop,
                                               paused=self.executor.paused_reason or None,
                                               entry=None if self.cell is None else self.cell.gate.state,
                                               refill=None if self.refill is None else self.refill["grade"]))
        return give_up

    def _begin_remote(self, time: float, order: Dict, drums: Dict[int, Dict]) -> Optional[str]:
        """palletize 작업을 시작합니다. 못 하면 그 이유."""
        if self.failed is not None:
            return f"팔레타이저를 쓰지 못함: {self.failed}"
        if self._handle is None:
            return "로봇 준비 중"
        if self.job is not None or self._planning is not None or self.executor.is_busy:
            return "다른 작업 중"
        if self.cell is not None and self.cell.entry_hold:     # arm1 노드가 retry_s 뒤 다시 보냄
            return "지게차 출입 연동 중 (ARM #1 대기 자세)"
        index, grade, slot = int(order["index"]), str(order["grade"]), int(order["slot"])
        drum = drums.get(index)
        if drum is None or drum["stopped_at"] is None:
            return "픽업 지점에 선 드럼이 아님"
        if grade not in self.spec.pallets or not 0 <= slot < SLOTS:
            return f"없는 팔레트 자리 {grade}/{slot}"
        info = drum["info"]
        pose = self.pose(drum["path"])
        if pose is None:
            return "드럼 자세를 읽지 못함"
        pick = order.get("pick_xy")
        pick_xy = (float(pick[0]), float(pick[1])) if pick else (float(pose[0][0]), float(pose[0][1]))
        self._planning = dict(kind="remote", ticket=self._submit_palletize(pick_xy, grade, slot, info, drum["path"], pose), order=order,
                              drum=drum, info=info, grade=grade, slot=slot, pose=pose, pick=pick, pick_xy=pick_xy)
        return None

    def _remote_planned(self, time: float, pending: Dict, plan, error: Optional[BaseException], give_up: List[int]) -> None:
        order, drum, info, grade, slot = pending["order"], pending["drum"], pending["info"], pending["grade"], pending["slot"]
        pose, pick, pick_xy, index = pending["pose"], pending["pick"], pending["pick_xy"], int(order["index"])
        if error is not None:
            self.errors.append(f"드럼 #{index} 궤적 계획 실패: {error!r}")
            self._event(dict(job=order.get("job"), op="palletize", index=index, t=round(time, 3), outcome="plan_failed",
                             detail=str(error)))
            return
        self.attempts[index] = self.attempts.get(index, 0) + 1
        self.executor.start_plan(plan)
        self.job = dict(index=index, path=drum["path"], grade=grade, slot=slot, mass_kg=float(info.mass_kg),
                        started_at=time, z0=float(pose[0][2]), pick_xy=pick_xy, place_xy=tuple(plan.place_xy), lift=None,
                        lift_tilt=None, grasped=None, max_tilt=0.0, duration=plan.total_duration_sec, job=order.get("job"),
                        pick_source="cam2" if pick else "physx")
        self.notify(f"[intake] t={time:6.1f}s 팔레타이저 (arm1 노드): 드럼 #{index} ({info.mass_kg:.0f} kg) 집기 시작 -> "
                    f"Load {grade} 자리 {slot} ({'Cam2 로 잰 자리' if pick else 'PhysX 자세'}, 한 번에 {plan.total_duration_sec:.0f} s)")
        self._event(dict(job=order.get("job"), op="palletize", index=index, t=round(time, 3), outcome="started",
                         duration_s=round(plan.total_duration_sec, 2)))

    def _begin(self, time: float, drum: Dict, give_up: List[int]) -> None:
        info = drum["info"]
        grade = grade_of(info, drum.get("verdict"))
        slot = self.book.next_slot(grade)
        if slot is None:                                        # 팔레트가 차 있음: 비울 때까지 기다립니다
            return
        pose = self.pose(drum["path"])
        if pose is None:
            return
        pick_xy = (float(pose[0][0]), float(pose[0][1]))                       # 드럼이 실제로 멈춘 자리에서 집습니다
        self._planning = dict(kind="palletize", ticket=self._submit_palletize(pick_xy, grade, slot, info, drum["path"], pose), drum=drum,
                              info=info, grade=grade, slot=slot, pose=pose)
        self._poll_plan(time, give_up)                          # 메인 스레드에서 계산했으면 (계산 프로세스를 못 쓸 때) 바로 시작

    def _submit_palletize(self, pick_xy, grade: str, slot: int, info, path: str, pose):
        """ARM #1 적재 궤적을 계산 프로세스에 맡깁니다 (plan_worker). 계획기 사본에 집는 자리를 실어 보냅니다.
        드럼 라벨이 팔레트 바깥을 보게 집을 때 공구를 틀고 이송 중에 돌립니다 (_label_outward)."""
        self.planner.clean_pickup_xy = pick_xy
        tool_yaw, turn = self._label_outward(path, pose, slot)
        return self.plans.submit(self.planner.plan_arm1_palletize, (grade, slot),
                                 dict(drum_mass_kg=float(info.mass_kg), pallet_surface_z_m=self.spec.deck_top_z,
                                      pickup_surface_z_m=self.line_spec.belt_z, transfer_sec=self.spec.transfer,
                                      tool_yaw_deg=tool_yaw, place_turn_deg=turn),
                                 label=f"ARM #1 드럼 #{info.index}")

    def _busy_grade(self) -> Optional[str]:
        """지금 일 (또는 계산 중인 계획) 의 적재 자리 등급."""
        if self.job is not None:
            return self.job["grade"]
        if self._planning is not None and self._planning["kind"] != "refill":
            return self._planning["grade"]
        return None

    def _poll_plan(self, time: float, give_up: List[int]) -> None:
        """계산 프로세스의 계획이 왔으면 그 일을 시작합니다 (못 만들었으면 예전처럼 대역 · plan_failed)."""
        pending = self._planning
        if pending is None or not pending["ticket"].done():
            return
        self._planning = None
        try:
            plan, error = pending["ticket"].result(), None
        except Exception as exc:
            plan, error = None, exc
        finish = {"palletize": self._palletize_planned, "remote": self._remote_planned, "refill": self._refill_planned}
        finish[pending["kind"]](time, pending, plan, error, give_up)

    def _palletize_planned(self, time: float, pending: Dict, plan, error: Optional[BaseException], give_up: List[int]) -> None:
        drum, info, grade, slot, pose = pending["drum"], pending["info"], pending["grade"], pending["slot"], pending["pose"]
        if error is not None:
            self.errors.append(f"드럼 #{info.index} 궤적 계획 실패: {error!r}")
            self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{info.index} 궤적을 만들지 못함 ({error}) -> 대역이 치움")
            give_up.append(info.index)
            return
        self.attempts[info.index] = self.attempts.get(info.index, 0) + 1
        self.executor.start_plan(plan)
        self.job = dict(index=info.index, path=drum["path"], grade=grade, slot=slot, mass_kg=float(info.mass_kg),
                        started_at=time, z0=float(pose[0][2]), pick_xy=(float(pose[0][0]), float(pose[0][1])),
                        place_xy=tuple(plan.place_xy), lift=None, lift_tilt=None, grasped=None, max_tilt=0.0,
                        duration=plan.total_duration_sec)
        self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{info.index} ({info.mass_kg:.0f} kg) 집기 시작 -> "
                    f"Load {grade} 자리 {slot} (시도 {self.attempts[info.index]}, 한 번에 {plan.total_duration_sec:.0f} s)")

    def _tilt(self, pose) -> float:
        qx, qy = pose[1][0], pose[1][1]
        return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))

    def _settle(self, path: str) -> None:
        """팔레트에 내려놓은 드럼: 그 자세 그대로 kinematic 으로 굳힙니다 (rigid_park.freeze). 지게차가 들 때도 kinematic 으로
        바꾸므로 (forklift_cell._take_load) 그 전에 굳혀도 같고, 굳힌 드럼은 접촉 · 물리 계산에 들지 않아 팔레트에 쌓여도
        물리 시간이 늘지 않습니다. 자세를 못 읽으면 전처럼 잠들게만 둡니다."""
        try:
            if park.freeze(self.stage, path, self.pose(path)):
                return
        except Exception as exc:
            self.errors.append(f"팔레트 위 드럼 {path} 을 굳히지 못함: {exc!r}")
        self._let_sleep(path)

    def _let_sleep(self, path: str) -> None:
        """팔레트에 내려놓은 드럼은 가만히 있으면 잠들게 둡니다 (벨트 위에서는 다시 도는 벨트에 깨지 않아 0 으로 두었던 값).
        쌓인 드럼이 깨어 있으면 그 수만큼 물리 · 렌더 갱신이 늘어 프레임이 떨어집니다."""
        from pxr import PhysxSchema, Usd

        prim = self.stage.GetPrimAtPath(path)
        if prim:
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.005)      # PhysX 기본값

    def _watch(self, time: float, give_up: List[int]) -> None:
        job = self.job
        pose = self.pose(job["path"])
        phase = self.phase
        if pose is not None and phase in CARRY_PHASES:
            job["max_tilt"] = max(job["max_tilt"], self._tilt(pose))
        if job["grasped"] is None and phase in ("ASCEND_PICK_CLEAR", "SWING_TRANSFER", "SWING_TRANSFER_ARC_1") and pose is not None:
            job["lift"], job["lift_tilt"] = float(pose[0][2]) - job["z0"], self._tilt(pose)       # 시험 들기가 끝난 시점
            job["lift_offset"] = (float(pose[0][0]) - job["pick_xy"][0], float(pose[0][1]) - job["pick_xy"][1])   # 집은 자리에서 밀린 x, y
            job["grasped"] = job["lift"] >= self.spec.min_lift
            if job["grasped"]:
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} 시험 들기 통과 "
                            f"(들림 {job['lift'] * 1000.0:.0f} mm, 기울기 {job['lift_tilt']:.1f} 도, 집은 자리에서 "
                            f"x {job['lift_offset'][0] * 1000.0:+.0f} · y {job['lift_offset'][1] * 1000.0:+.0f} mm)")
            else:
                self.grasp_failures += 1
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} 을 잡지 못함 "
                            f"(들림 {job['lift'] * 1000.0:.0f} mm) -> 빈 손으로 한 바퀴 돌고 다시 시도")
        if self.executor.active_plan is not None:
            return
        # 한 바퀴 끝
        self.job = None
        record = dict(index=job["index"], grade=job["grade"], slot=job["slot"], mass_kg=job["mass_kg"],
                      started_at=round(job["started_at"], 3), finished_at=round(time, 3), attempt=self.attempts[job["index"]],
                      lift_m=None if job["lift"] is None else round(job["lift"], 4), grasped=bool(job["grasped"]),
                      max_carry_tilt_deg=round(job["max_tilt"], 2), placed=False, place_error_m=None, place_tilt_deg=None,
                      lift_offset_m=None if job.get("lift_offset") is None else [round(v, 4) for v in job["lift_offset"]],
                      aborted=self.executor.aborted_reason or None)
        if self.remote is not None:                             # ROS 2 제어: 결과만 알리고 다음 일은 arm1 노드가 정함
            self._remote_done(job, record, pose, time)
            return
        if not job["grasped"]:
            if self.attempts[job["index"]] >= self.spec.max_attempts:
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} 을 {self.spec.max_attempts} 번 못 잡음 -> 대역이 치움")
                give_up.append(job["index"])
            self.records.append(record)
            return
        if pose is not None:
            (x, y, z), _ = pose
            record["place_error_m"] = round(math.hypot(x - job["place_xy"][0], y - job["place_xy"][1]), 4)
            record["place_offset_m"] = [round(x - job["place_xy"][0], 4), round(y - job["place_xy"][1], 4)]   # 세계 x, y 방향 오차
            record["place_height_error_m"] = round(z - self.spec.deck_top_z, 4)
            record["place_tilt_deg"] = round(self._tilt(pose), 2)
            record["placed"] = bool(record["place_error_m"] <= self.spec.place_tolerance and record["place_tilt_deg"] < 3.0
                                    and abs(record["place_height_error_m"]) < 0.03)
            record["place_precise"] = bool(record["placed"] and record["place_error_m"] <= self.spec.place_precise_tolerance)
        self.records.append(record)
        if record["placed"]:
            self.book.place(job["grade"], job["slot"], job["index"])
            self._paths[job["index"]] = job["path"]
            self._settle(job["path"])
            count = len(self.book.placed[job["grade"]])
            self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} Load {job['grade']} 자리 {job['slot']} 에 내려놓음 "
                        f"(오차 {record['place_error_m'] * 1000.0:.0f} mm, x {record['place_offset_m'][0] * 1000.0:+.0f} · "
                        f"y {record['place_offset_m'][1] * 1000.0:+.0f} mm{self._precise_note(record)}, 기울기 {record['place_tilt_deg']:.1f} 도, "
                        f"{count}/{SLOTS})")
            if self.book.full(job["grade"]):
                self._exchange_at[job["grade"]] = time + self.spec.exchange_after
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: Load {job['grade']} 가 찼습니다 -> "
                            f"{self.spec.exchange_after:g} s 뒤 팔레트 교체 ({getattr(self.cell, 'vehicle_name', 'Forklift C') if self.cell is not None else '대역'})")
        else:
            self.dropped += 1
            where = "자세를 읽지 못함" if pose is None else (f"자리에서 {record['place_error_m']:.2f} m, 높이 오차 "
                                                         f"{record['place_height_error_m']:+.2f} m, 기울기 {record['place_tilt_deg']:.0f} 도")
            self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} 을 제자리에 놓지 못함 ({where}) -> 치움")
            self._remove([job["path"]])

    def _precise_note(self, record: Dict) -> str:
        return "" if record.get("place_precise") else f", 정밀 기준 ±{self.spec.place_precise_tolerance * 1000.0:.0f} mm 밖"

    def _remote_done(self, job: Dict, record: Dict, pose, time: float) -> None:
        record.update(job=job.get("job"), pick_source=job.get("pick_source"))
        outcome = "not_grasped"
        if job["grasped"]:
            if pose is not None:
                (x, y, z), _ = pose
                record["place_error_m"] = round(math.hypot(x - job["place_xy"][0], y - job["place_xy"][1]), 4)
                record["place_offset_m"] = [round(x - job["place_xy"][0], 4), round(y - job["place_xy"][1], 4)]
                record["place_height_error_m"] = round(z - self.spec.deck_top_z, 4)
                record["place_tilt_deg"] = round(self._tilt(pose), 2)
                record["placed"] = bool(record["place_error_m"] <= self.spec.place_tolerance and record["place_tilt_deg"] < 3.0
                                        and abs(record["place_height_error_m"]) < 0.03)
                record["place_precise"] = bool(record["placed"] and record["place_error_m"] <= self.spec.place_precise_tolerance)
            if record["placed"]:
                outcome = "placed"
                self._paths[job["index"]] = job["path"]
                self._settle(job["path"])
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} Load {job['grade']} 자리 {job['slot']} 에 "
                            f"내려놓음 (오차 {record['place_error_m'] * 1000.0:.0f} mm{self._precise_note(record)}, "
                            f"기울기 {record['place_tilt_deg']:.1f} 도)")
            else:
                outcome = "dropped"
                self.dropped += 1
                self.notify(f"[intake] t={time:6.1f}s 팔레타이저: 드럼 #{job['index']} 을 제자리에 놓지 못함 -> 치움")
                self._remove([job["path"]])
        self.records.append(record)
        self._event(dict(job=job.get("job"), op="palletize", index=job["index"], t=round(time, 3), outcome=outcome,
                         grade=job["grade"], slot=job["slot"], record=record))

    def _remove(self, paths: Sequence[str]) -> None:
        """치운 드럼: 지우지 않고 바닥 아래로 (rigid_park.stow, 재생 중에 prim 을 지우면 로봇들의 물리 뷰가 버려짐). 닫을 때 라인이 지움."""
        for path in paths:
            park.stow(self.stage, path)

    def _exchange(self, grade: str, time: float) -> None:
        del self._exchange_at[grade]
        if self.cell is not None:                               # Forklift C: 자리 장부는 빈 팔레트가 선 뒤에 비움
            indices = sorted(self.book.placed[grade].values())
            self.cell.request_exchange(grade, [self._paths.pop(i) for i in indices if i in self._paths], indices)
            return
        gone = self.book.clear(grade)
        self._remove([self._paths.pop(index) for index in gone if index in self._paths])
        self.notify(f"[intake] t={time:6.1f}s 팔레타이저: Load {grade} 팔레트 교체 (대역): 드럼 {gone} 반출, "
                    f"{self.book.exchanges[grade]} 번째")

    def summary(self) -> Dict:
        done = [r for r in self.records if r["grasped"]]
        placed = [r for r in done if r["placed"]]
        return dict(
            enabled=True, remote=self.remote is not None, ready=self._handle is not None, failed=self.failed, phase=self.phase,
            cycles=len(self.records), grasp_failures=self.grasp_failures, picked=len(done), placed=len(placed),
            dropped=self.dropped, on_pallet={g: dict(sorted(self.book.placed[g].items())) for g in GRADES},
            exchanges=dict(self.book.exchanges),
            max_place_error_m=max((r["place_error_m"] for r in placed), default=0.0),
            imprecise=sum(1 for r in placed if not r.get("place_precise")),    # 정밀 기준 (place_precise_tolerance) 밖에 놓은 수
            max_place_tilt_deg=max((r["place_tilt_deg"] for r in placed), default=0.0),
            max_carry_tilt_deg=max((r["max_carry_tilt_deg"] for r in done), default=0.0),
            min_lift_m=min((r["lift_m"] for r in done), default=None),
            in_progress=None if self.job is None else self.job["index"], records=self.records, errors=self.errors,
            refill=None if self.refill is None else self.refill["grade"],
            forklift=dict(enabled=False) if self.cell is None else self.cell.summary())
