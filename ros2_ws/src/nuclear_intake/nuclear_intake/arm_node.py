"""arm1 · arm2 노드: 반입 라인 로봇 팔 (conveyor 노드 아래). 작업 목표를 받아 Isaac Sim 에 작업 명령을 보내고 결과로 다음 일을 정합니다.

arm1 (ARM #1 팔레타이저, entry point arm1)
  액션   /intake/arm1/task (nuclear_interfaces/IntakeArmTask, task palletize): 픽업 지점의 드럼 -> 등급 팔레트
  보냄   <sim>/arm1/job: palletize {index, grade, slot, pick_xy} | stand_in {index} | exchange {grade, indices}
  받음   <sim>/arm1/events (started · rejected · plan_failed · placed · not_grasped · dropped · stand_in · exchanged),
         <sim>/arm1/state (5 Hz: ready, failed, busy, phase, estop, refill)
  exchange 는 팔레트 교체 셀이 있으면 Forklift C 가 꽉 찬 팔레트를 저장 구역으로 옮기고 ARM #1 이 보충 스택의 빈 팔레트를 놓은 뒤
  exchanged 가 옵니다 (그동안 그 등급 팔레트는 찬 것으로 둠, ARM #1 이 빈 팔레트를 옮기는 동안 state 의 busy).
  팔레트 교체 셀이 없으면 대역이 바로 치웁니다.
arm2 (ARM #2 오버팩, entry point arm2)
  액션   /intake/arm2/task (IntakeArmTask, task overpack): 핫셀 받침의 드럼 -> 적재 지점의 빈 오버팩
  보냄   <sim>/arm2/job: locate_drum {index} | locate_overpack {unit} | pack {index, unit, drum_xy, overpack_xy, drop, camera} |
         stand_in_pack {index, unit, why} | lid {unit} | lid_stand_in {unit, why} | straighten {unit, why} |
         lid_give_up {unit, why} (뒤의 넷은 덮개)
  받음   <sim>/arm2/events, <sim>/arm2/state, <sim>/units (오버팩 팔레트: at_load · filled · lid_ready · lid_on · outbound ·
         shipped ...)
판단은 logic/arms.py 가 합니다. Isaac Sim 은 받은 작업을 기존 계획기로 계획 · 실행합니다 (로봇 관절은 ROS 2 로 보내지 않음).
비상 정지는 conveyor 가 line_cmd 로 Isaac Sim 에 알리고 Isaac Sim 이 팔을 그 자리에 멈춥니다. 이 노드는 state 의 estop 을 보고
새 작업을 보내지 않습니다.
"""
from __future__ import annotations

import json
import sys
import threading
import time
import traceback
from typing import Dict, Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from nuclear_interfaces.action import IntakeArmTask

from .logic.arms import Arm1Logic, Arm2Logic
from .logic.layout import parse_layout

ARMS = dict(arm1=dict(task="palletize", name="ARM #1"), arm2=dict(task="overpack", name="ARM #2"))


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


class ArmNode(Node):
    def __init__(self, arm: str):
        super().__init__(arm)
        self.arm, self.task, self.label = arm, ARMS[arm]["task"], ARMS[arm]["name"]
        sim = str(self.declare_parameter("sim_namespace", "/intake/sim").value).rstrip("/")
        self.retry_s = float(self.declare_parameter("retry_s", 1.0).value)
        self.step_hz = float(self.declare_parameter("step_hz", 20.0).value)
        self.lock = threading.RLock()
        self.closing = threading.Event()   # main 이 끝낼 때 세움: 목표 대기 루프 (_execute) 를 끝냄
        self.logic = None
        self.session = 0
        self._layout_text = ""
        self._handles: Dict[bytes, tuple] = {}                  # 목표 id -> (logic, gid)
        group = ReentrantCallbackGroup()

        self.job_pub = self.create_publisher(String, f"{sim}/{arm}/job", _qos(50))
        self.create_subscription(String, f"{sim}/layout", self._on_layout, _qos(1, latched=True), callback_group=group)
        self.create_subscription(String, f"{sim}/{arm}/events", self._on_event, _qos(100), callback_group=group)
        self.create_subscription(String, f"{sim}/{arm}/state", self._on_state, _qos(5), callback_group=group)
        if arm == "arm2":
            self.create_subscription(String, f"{sim}/units", self._on_unit, _qos(100), callback_group=group)
        self.server = ActionServer(self, IntakeArmTask, f"/intake/{arm}/task", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=self._on_cancel, callback_group=group)
        self.create_timer(1.0 / max(1.0, self.step_hz), self._step, callback_group=group)
        self.get_logger().info(f"{arm}: {self.label} 작업 목표를 /intake/{arm}/task 에서 받습니다. Isaac Sim 라인 배치를 기다립니다")

    # ------------------------------------------------------------------ Isaac Sim
    def _on_layout(self, msg: String) -> None:
        if msg.data == self._layout_text:
            return
        try:
            layout = parse_layout(msg.data)
        except Exception as exc:
            self.get_logger().error(f"라인 배치를 읽지 못했습니다: {exc}")
            return
        part = layout.arm1 if self.arm == "arm1" else layout.repack
        with self.lock:
            self._layout_text = msg.data
            self.session += 1
            if part is None:
                self.logic = None
                self.get_logger().info(f"재생 {self.session}: Isaac Sim 이 {self.label} 을 ROS 2 로 넘기지 않았습니다 "
                                       f"(parts {', '.join(layout.parts)})")
                return
            self.logic = (Arm1Logic if self.arm == "arm1" else Arm2Logic)(part, retry_s=self.retry_s)
        if self.arm == "arm1":
            self.get_logger().info(f"재생 {self.session}: 팔레트 {', '.join(part.grades)} (자리 {part.slots}), 한 드럼 {part.max_attempts} 번까지, "
                                   f"가라앉기 {part.settle:g} s, 4 자리가 차면 {part.exchange_after:g} s 뒤 교체")
        else:
            self.get_logger().info(f"재생 {self.session}: 한 드럼 {part.max_attempts} 번까지, 가라앉기 {part.settle:g} s, "
                                   f"위에서 놓기 {part.drop_release}, 위치 측정 {sorted(part.locator)}"
                                   + (", 상단 카메라 먼저" if part.camera else "")
                                   + (f", 덮개 {part.lid.get('max_attempts')} 번까지 (기울기 {part.lid.get('regrasp_tilt_deg')} 도 넘으면 대역)"
                                      if part.lid else ""))

    def _parse(self, msg: String, what: str) -> Optional[Dict]:
        try:
            return json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"{what} 를 읽지 못했습니다: {exc}")
            return None

    def _on_event(self, msg: String) -> None:
        event = self._parse(msg, "작업 결과")
        if event is None:
            return
        with self.lock:
            if self.logic is None:
                return
            before = len(self.logic.log)
            self.logic.on_event(event)
            lines = self.logic.log[before:]
        outcome = event.get("outcome")
        if event.get("op") in ("lid", "lid_stand_in", "straighten", "lid_give_up"):     # 덮개: 오버팩 번호로
            text = (f"{self.label} {event.get('op')} 오버팩 #{event.get('unit')}: {outcome}"
                    + (f" ok={event.get('ok')}" if outcome == "lid_checked" else "") + (f" {event['detail']}" if event.get("detail") else ""))
            # rclpy 는 한 줄에서 로그 등급을 바꿔 부르면 ValueError 를 냅니다: 등급마다 부르는 줄을 따로 둡니다.
            if outcome in ("rejected", "failed") or (outcome == "lid_checked" and not event.get("ok")):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        elif event.get("op") == "exchange":                     # 팔레트 교체 (Forklift C + ARM #1 빈 팔레트)
            self.get_logger().info(f"{self.label} 팔레트 교체 Load {event.get('grade')}: {outcome} 드럼 {event.get('indices')}"
                                   + (f" {event['detail']}" if event.get("detail") else ""))
        elif outcome in ("rejected", "plan_failed", "not_grasped", "not_placed", "dropped"):
            self.get_logger().warn(f"{self.label} {event.get('op')} 드럼 #{event.get('index')}: {outcome} {event.get('detail', '')}")
        elif outcome != "started":
            self.get_logger().info(f"{self.label} {event.get('op')} 드럼 #{event.get('index')}: {outcome}")
        for line in lines:
            self.get_logger().info(line)

    def _on_state(self, msg: String) -> None:
        state = self._parse(msg, "로봇 상태")
        if state is None:
            return
        with self.lock:
            if self.logic is None:
                return
            before = len(self.logic.log)
            self.logic.on_state(state)                  # ARM #2: 놓친 units 일을 상태의 오버팩 목록으로 메꿈
            lines = self.logic.log[before:]
        for line in lines:
            self.get_logger().warn(line)

    def _on_unit(self, msg: String) -> None:
        event = self._parse(msg, "오버팩 팔레트 일")
        if event is not None:
            with self.lock:
                if self.logic is not None:
                    self.logic.on_unit(event)

    def _step(self) -> None:
        with self.lock:
            if self.logic is None:
                return
            jobs = self.logic.step()
        for job in jobs:
            out = String()
            out.data = json.dumps(job, ensure_ascii=False)
            self.job_pub.publish(out)
            self.get_logger().info(f"{self.label} 작업 {job['job']}: {job['op']} "
                                   + ", ".join(f"{k}={v}" for k, v in job.items() if k not in ("job", "op") and v is not None))

    # ------------------------------------------------------------------ 액션
    def _on_goal(self, goal) -> GoalResponse:
        with self.lock:
            ok = self.logic is not None and goal.task == self.task
        if not ok:
            self.get_logger().warn(f"작업 목표 거절: 드럼 #{goal.drum_index} task {goal.task!r} "
                                   + ("(라인 배치 없음)" if self.logic is None else f"({self.task} 만 받음)"))
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        with self.lock:
            entry = self._handles.get(bytes(goal_handle.goal_id.uuid))
            ok = entry is not None and entry[0] is self.logic and self.logic.cancel(entry[1])
        return CancelResponse.ACCEPT if ok else CancelResponse.REJECT

    def _execute(self, goal_handle):
        goal = goal_handle.request
        data = dict(drum_index=int(goal.drum_index), serial=goal.serial, grade=goal.grade, mass_kg=float(goal.mass_kg),
                    pick_xy=[float(goal.pick_x), float(goal.pick_y)] if goal.has_pick_xy else None)
        key = bytes(goal_handle.goal_id.uuid)
        with self.lock:
            logic = self.logic
            gid = logic.submit(data) if logic is not None else None
            if gid is not None:
                self._handles[key] = (logic, gid)
        result = IntakeArmTask.Result()
        result.slot, result.unit = -1, -1
        if gid is None:
            result.outcome, result.detail = "aborted", "라인 배치 없음"
            goal_handle.abort()
            return result
        last = None
        while rclpy.ok() and not self.closing.is_set():
            with self.lock:
                done = logic.result(gid)
                fb = logic.feedback(gid)
                replaced = logic is not self.logic
            if done is not None:
                break
            if replaced:
                done = dict(outcome="aborted", attempts=fb["attempt"], detail="새 재생으로 바뀜")
                break
            if tuple(fb.values()) != last:
                last = tuple(fb.values())
                feedback = IntakeArmTask.Feedback()
                feedback.state, feedback.phase, feedback.attempt, feedback.detail = (fb["state"], fb["phase"], fb["attempt"],
                                                                                      fb["detail"])
                goal_handle.publish_feedback(feedback)
            time.sleep(0.1)
        with self.lock:
            self._handles.pop(key, None)
        if done is None:
            done = dict(outcome="aborted", attempts=0, detail="노드 종료")
        result.outcome, result.attempts, result.detail = str(done["outcome"]), int(done.get("attempts", 0)), str(done.get("detail", ""))
        result.grade = str(done.get("grade") or goal.grade)
        result.slot = int(done.get("slot", -1) if done.get("slot") is not None else -1)
        result.unit = int(done.get("unit", -1) if done.get("unit") is not None else -1)
        if result.outcome == "aborted" and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.outcome == "aborted":
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return result


def _main(arm: str, args=None):
    rclpy.init(args=args)
    node = ArmNode(arm)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    # 콜백에서 예외가 나면 spin 이 끝납니다. 목표 대기 루프 (_execute) 에 먼저 끝내라고 알려야 executor.shutdown 이
    # 그 스레드를 기다리다 멈추지 않습니다 (예외를 찍지 못한 채 프로세스만 살아 있던 일). 오류를 남기고 1 로 끝냅니다.
    failed = False
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        failed = True
        node.get_logger().error(f"콜백에서 예외가 나 {arm} 노드를 끝냅니다:\n" + traceback.format_exc())
    finally:
        node.closing.set()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        sys.exit(1)


def main_arm1(args=None):
    _main("arm1", args)


def main_arm2(args=None):
    _main("arm2", args)


if __name__ == "__main__":
    main_arm1()
