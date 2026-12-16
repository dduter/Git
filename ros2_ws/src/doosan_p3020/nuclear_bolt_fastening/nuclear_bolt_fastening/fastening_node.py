"""arm3 노드: ARM #3 (Doosan P3020 + 볼트 러너) 오버팩 볼트 체결 (반입 라인 conveyor 노드 아래).

  액션   /intake/arm3/task (nuclear_interfaces/IntakeArmTask, task fasten, unit = 오버팩 팔레트 번호)
         conveyor 노드가 Isaac Sim 의 seal 토픽 at_seal_stop (오버팩이 체결 정지 지점에 서서 잡힘) 을 받으면 보냅니다.
  보냄   <sim>/arm3/job: fasten {unit, bolt} | finish {unit, problem}
  받음   <sim>/layout (bolts 부분: 볼트 수 · 대각 순서 · 시간 값), <sim>/arm3/events (started · bolt_done · parked ·
         rejected · failed), <sim>/arm3/state (5 Hz), <sim>/seal (at_seal_stop · finished · released)
판단은 logic/fastening.py 가 합니다. Isaac Sim (isaacsim/scene/conveyor_diverter/lid_seal_runtime.py, INTAKE_CONTROL 에 bolts)은
받은 작업을 P3020 궤적 · 볼트 러너 토크 감지 정지로 실행합니다 (로봇 관절 · 스핀들은 ROS 2 로 보내지 않음).
standalone:=true 면 conveyor 노드 없이 at_seal_stop 을 받아 스스로 목표를 만듭니다 (이 노드만 따로 볼 때).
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

from .logic.fastening import FasteningLogic, parse_layout

TASK = "fasten"


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


class FasteningNode(Node):
    def __init__(self):
        super().__init__("arm3")
        sim = str(self.declare_parameter("sim_namespace", "/intake/sim").value).rstrip("/")
        self.bolt_max_attempts = int(self.declare_parameter("bolt_max_attempts", 2).value)
        self.retry_s = float(self.declare_parameter("retry_s", 1.0).value)
        self.give_up_s = float(self.declare_parameter("give_up_s", 0.0).value)
        self.standalone = bool(self.declare_parameter("standalone", False).value)
        step_hz = float(self.declare_parameter("step_hz", 20.0).value)
        self.lock = threading.RLock()
        self.closing = threading.Event()   # main 이 끝낼 때 세움: 목표 대기 루프 (_execute) 를 끝냄
        self.logic: Optional[FasteningLogic] = None
        self.session = 0
        self._layout_text = ""
        self._handles: Dict[bytes, tuple] = {}
        group = ReentrantCallbackGroup()

        self.job_pub = self.create_publisher(String, f"{sim}/arm3/job", _qos(50))
        self.create_subscription(String, f"{sim}/layout", self._on_layout, _qos(1, latched=True), callback_group=group)
        self.create_subscription(String, f"{sim}/arm3/events", self._on_event, _qos(100), callback_group=group)
        self.create_subscription(String, f"{sim}/arm3/state", self._on_state, _qos(5), callback_group=group)
        self.create_subscription(String, f"{sim}/seal", self._on_seal, _qos(100), callback_group=group)
        self.status_pub = self.create_publisher(String, "~/status", _qos(5))
        self.server = ActionServer(self, IntakeArmTask, "/intake/arm3/task", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=self._on_cancel, callback_group=group)
        self.create_timer(1.0 / max(1.0, step_hz), self._step, callback_group=group)
        self.create_timer(1.0, self._publish_status, callback_group=group)
        self.get_logger().info("arm3: ARM #3 볼트 체결 목표를 /intake/arm3/task 에서 받습니다. Isaac Sim 라인 배치를 기다립니다"
                               + (" (standalone: at_seal_stop 으로 스스로 시작)" if self.standalone else ""))

    # ------------------------------------------------------------------ Isaac Sim
    def _on_layout(self, msg: String) -> None:
        if msg.data == self._layout_text:
            return
        try:
            layout = parse_layout(msg.data)
        except Exception as exc:
            self.get_logger().error(f"라인 배치를 읽지 못했습니다: {exc}")
            return
        with self.lock:
            self._layout_text = msg.data
            self.session += 1
            if layout is None:
                self.logic = None
                self.get_logger().info(f"재생 {self.session}: Isaac Sim 이 ARM #3 볼트 체결을 ROS 2 로 넘기지 않았습니다 "
                                       "(intake_line.sh --control ros 또는 line,bolts)")
                return
            self.logic = FasteningLogic(layout, bolt_max_attempts=self.bolt_max_attempts, retry_s=self.retry_s,
                                        give_up_s=self.give_up_s or None)
            give_up = self.logic.give_up
        self.get_logger().info(f"재생 {self.session}: 볼트 {layout.bolt_count} 개, 순서 {list(layout.order)}, 나사 {layout.thread} "
                               f"(리드 {layout.pitch * 1000.0:.0f} mm), 정지 토크 {layout.torque:g} N·m, 볼트당 {self.bolt_max_attempts} 번까지, "
                               f"{give_up:.0f} s 넘으면 그만둠")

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
        if outcome == "bolt_done":
            rec = event.get("record") or {}
            how = (f"(정지 {rec.get('stopped_by')}, 토크 {rec.get('torque_nm')} N·m, 머리 {rec.get('head_error_mm')} mm, "
                   f"{rec.get('seconds')} s)")
            # rclpy 는 한 줄에서 로그 등급을 바꿔 부르면 ValueError (Logger severity cannot be changed between calls) 를 냅니다.
            # 등급마다 부르는 줄을 따로 둡니다 (볼트 실패 warn 뒤 첫 성공 info 에서 노드가 멈췄던 일).
            if event.get("seated"):
                self.get_logger().info(f"오버팩 #{event.get('unit')} 볼트 {event.get('bolt')}: 체결 {how}")
            else:
                self.get_logger().warn(f"오버팩 #{event.get('unit')} 볼트 {event.get('bolt')}: 체결 높이에 앉지 않음 {how}")
        elif outcome in ("rejected", "failed"):
            self.get_logger().warn(f"ARM #3 {event.get('op')} 오버팩 #{event.get('unit')}: {outcome} {event.get('detail', '')}")
        for line in lines:
            self.get_logger().info(line)

    def _on_state(self, msg: String) -> None:
        state = self._parse(msg, "로봇 상태")
        if state is not None:
            with self.lock:
                if self.logic is not None:
                    self.logic.on_state(state)

    def _on_seal(self, msg: String) -> None:
        event = self._parse(msg, "체결 정지 지점 일")
        if event is None:
            return
        with self.lock:
            if self.logic is None:
                return
            if event.get("event") == "at_seal_stop" and self.standalone:
                self.logic.submit(dict(unit=int(event["unit"]), drum_index=event.get("drum")))
                self.get_logger().info(f"오버팩 #{event['unit']} 체결 정지 지점 도착 -> 스스로 목표 (standalone)")
            before = len(self.logic.log)
            self.logic.on_seal(event)
            lines = self.logic.log[before:]
        for line in lines:
            self.get_logger().info(line)

    def _step(self) -> None:
        with self.lock:
            if self.logic is None:
                return
            jobs = self.logic.step()
        for job in jobs:
            out = String()
            out.data = json.dumps(job, ensure_ascii=False)
            self.job_pub.publish(out)
            what = f"볼트 {job['bolt']}" if job["op"] == "fasten" else f"마침 ({job.get('problem') or '다 조임'})"
            self.get_logger().info(f"ARM #3 작업 {job['job']}: 오버팩 #{job['unit']} {what}")

    def _publish_status(self) -> None:
        with self.lock:
            status = dict(session=self.session, ready=self.logic is not None)
            if self.logic is not None:
                status.update(self.logic.summary())
        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)

    # ------------------------------------------------------------------ 액션
    def _on_goal(self, goal) -> GoalResponse:
        with self.lock:
            ok = self.logic is not None and goal.task == TASK and goal.unit >= 0
        if not ok:
            self.get_logger().warn(f"작업 목표 거절: 오버팩 #{goal.unit} task {goal.task!r} "
                                   + ("(라인 배치 없음)" if self.logic is None else f"({TASK} 만 받음)"))
        return GoalResponse.ACCEPT if ok else GoalResponse.REJECT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        with self.lock:
            entry = self._handles.get(bytes(goal_handle.goal_id.uuid))
            ok = entry is not None and entry[0] is self.logic and self.logic.cancel(entry[1])
        return CancelResponse.ACCEPT if ok else CancelResponse.REJECT

    def _execute(self, goal_handle):
        goal = goal_handle.request
        key = bytes(goal_handle.goal_id.uuid)
        with self.lock:
            logic = self.logic
            gid = logic.submit(dict(unit=int(goal.unit), drum_index=int(goal.drum_index))) if logic is not None else None
            if gid is not None:
                self._handles[key] = (logic, gid)
        result = IntakeArmTask.Result()
        result.slot, result.unit, result.grade = -1, int(goal.unit), ""
        if gid is None:
            result.outcome, result.detail = "aborted", "라인 배치 없음"
            goal_handle.abort()
            return result
        last, done = None, None
        while rclpy.ok() and not self.closing.is_set():
            with self.lock:
                done = logic.result(gid)
                fb = logic.feedback(gid)
                replaced = logic is not self.logic
            if done is not None:
                break
            if replaced:
                done = dict(outcome="aborted", attempts=0, detail="새 재생으로 바뀜")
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
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.outcome == "aborted":
            goal_handle.abort()
        else:
            goal_handle.succeed()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = FasteningNode()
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
        node.get_logger().error("콜백에서 예외가 나 arm3 노드를 끝냅니다:\n" + traceback.format_exc())
    finally:
        node.closing.set()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
