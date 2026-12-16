"""Forklift C 목적지 주행 액션 노드 goal_nav (ROS 2 쪽).

    /forklift_c/navigate            nuclear_interfaces/action/ForkliftNavigate   액션 서버 (목적지 이름 또는 자세, 줄 세우기)
    /forklift_c/stop                std_srvs/Trigger   목표와 줄을 모두 지우고 섬
    /forklift_c/list_destinations   std_srvs/Trigger   목적지 목록 (message 에 JSON)
    /forklift_c/pose                geometry_msgs/PoseStamped   지금 자세 (기준점 P = 앞바퀴 축 가운데, frame_id map)
    /forklift_c/plan                nav_msgs/Path      계획한 궤적 (latched)

계획 · 추종은 Isaac Sim (isaacsim/forklift_c/goal_nav, goal_nav.sh --ros) 이 합니다. 이 노드는 Isaac Sim 과 std_msgs/String JSON
토픽으로만 이어집니다 (sim_namespace, 기본 /forklift_c/sim): command 를 보내고 reply · events · state · destinations 를 받습니다.
Isaac Sim 의 rclpy (jazzy, 파이썬 3.11) 는 nuclear_interfaces 를 쓰지 못해서, 액션은 이 노드가 받습니다.

액션 목표 하나 = Isaac Sim 목표 id 하나:
  - queue=false 면 가던 목표는 preempted 로 끝나고 이 목표로 바로 갑니다. queue=true 면 줄 끝에 섭니다.
  - 취소하면 cancel 명령을 보내고, Isaac Sim 이 cancelled 를 알리면 canceled 로 끝냅니다.
  - Isaac Sim 이 끊기면 (상태가 sim_timeout_s 동안 없음) 진행 중인 목표를 lost 로 끝냅니다 (판단은 logic/jobs.py).
"""
import json
import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from std_srvs.srv import Trigger

from nuclear_interfaces.action import ForkliftNavigate

from nuclear_forklift_goal_nav.logic.jobs import JobBook, check_goal, goal_command, parse_json, yaw_quaternion


def _reliable(depth: int) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE)


LATCHED = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class GoalNavNode(Node):
    def __init__(self):
        super().__init__("goal_nav")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.ns = str(p("namespace", "/forklift_c")).rstrip("/")
        self.sim_ns = str(p("sim_namespace", "/forklift_c/sim")).rstrip("/")
        self.frame_id = str(p("frame_id", "map"))
        self.feedback_period = 1.0 / max(0.1, float(p("feedback_hz", 5.0)))
        self.executor_threads = int(p("executor_threads", 16))
        self.book = JobBook(accept_timeout_s=float(p("accept_timeout_s", 10.0)), sim_timeout_s=float(p("sim_timeout_s", 10.0)),
                            unknown_grace_s=float(p("unknown_grace_s", 3.0)))
        self.lock = threading.Lock()
        self._sim_was_alive = False

        topics = MutuallyExclusiveCallbackGroup()
        group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(String, f"{self.sim_ns}/command", _reliable(50))
        self.pose_pub = self.create_publisher(PoseStamped, f"{self.ns}/pose", 10)
        self.plan_pub = self.create_publisher(Path, f"{self.ns}/plan", LATCHED)
        self.create_subscription(String, f"{self.sim_ns}/events", self._on_events, _reliable(200), callback_group=topics)
        self.create_subscription(String, f"{self.sim_ns}/state", self._on_state, _reliable(5), callback_group=topics)
        self.create_subscription(String, f"{self.sim_ns}/reply", self._on_reply, _reliable(50), callback_group=topics)
        self.create_subscription(String, f"{self.sim_ns}/destinations", self._on_destinations, LATCHED, callback_group=topics)
        self.server = ActionServer(self, ForkliftNavigate, f"{self.ns}/navigate", execute_callback=self._execute,
                                   goal_callback=self._on_goal, cancel_callback=self._on_cancel, callback_group=group)
        self.create_service(Trigger, f"{self.ns}/stop", self._on_stop, callback_group=group)
        self.create_service(Trigger, f"{self.ns}/list_destinations", self._on_list, callback_group=group)
        self.create_timer(0.5, self._on_timer, callback_group=topics)
        self.get_logger().info(f"액션 {self.ns}/navigate, Isaac Sim 토픽 {self.sim_ns}/* (goal_nav.sh --ros 를 기다림)")

    # ------------------------------------------------------------------ Isaac Sim 쪽
    def _send(self, cmd: dict) -> None:
        msg = String()
        msg.data = json.dumps(cmd, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def _on_events(self, msg: String) -> None:
        ev = parse_json(msg.data)
        if ev is None:
            return
        with self.lock:
            job = self.book.on_event(ev, time.monotonic())
        if ev.get("event") == "planned" and ev.get("path"):
            self._publish_plan(ev["path"])
        if job is not None:
            text = f"{job.id} ({job.label}): {ev['event']}"
            if job.detail or (job.done or {}).get("detail"):
                text += f" - {(job.done or {}).get('detail') or job.detail}"
            self.get_logger().info(text)

    def _on_state(self, msg: String) -> None:
        st = parse_json(msg.data)
        if st is None:
            return
        with self.lock:
            self.book.on_state(st, time.monotonic())
        pose = st.get("pose")
        if pose and len(pose) == 3:
            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = self.frame_id
            out.pose.position.x, out.pose.position.y = float(pose[0]), float(pose[1])
            q = yaw_quaternion(math.radians(float(pose[2])))
            out.pose.orientation.x, out.pose.orientation.y, out.pose.orientation.z, out.pose.orientation.w = q
            self.pose_pub.publish(out)

    def _on_reply(self, msg: String) -> None:
        reply = parse_json(msg.data)
        with self.lock:
            job = self.book.on_reply(reply, time.monotonic())
        if job is not None:
            self.get_logger().warn(f"{job.id} ({job.label}): {job.done['detail']}")
        elif reply and not reply.get("ok") and reply.get("cmd") != "cancel":
            self.get_logger().warn(f"Isaac Sim 이 명령을 거절: {reply.get('error')}")

    def _on_destinations(self, msg: String) -> None:
        with self.lock:
            self.book.on_destinations(parse_json(msg.data))
            names = self.book.known_names()
        self.get_logger().info(f"목적지 {len(names or [])} 개: {', '.join(names or [])}")

    def _on_timer(self) -> None:
        now = time.monotonic()
        with self.lock:
            lost = self.book.expire(now)
            alive = self.book.sim_alive(now)
        for job in lost:
            self.get_logger().warn(f"{job.id} ({job.label}): lost - {job.done['detail']}")
        if alive != self._sim_was_alive:
            self._sim_was_alive = alive
            if alive:
                self.get_logger().info("Isaac Sim 상태를 받음: 목표를 받을 수 있음")
            else:
                self.get_logger().warn("Isaac Sim 상태가 끊김: 새 목표를 거절함")

    def _publish_plan(self, path) -> None:
        out = Path()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.frame_id
        for pt in path:
            ps = PoseStamped()
            ps.header = out.header
            ps.pose.position.x, ps.pose.position.y = float(pt[0]), float(pt[1])
            q = yaw_quaternion(math.radians(float(pt[2])))
            ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
            out.poses.append(ps)
        self.plan_pub.publish(out)

    # ------------------------------------------------------------------ 액션
    def _on_goal(self, goal) -> GoalResponse:
        with self.lock:
            alive = self.book.sim_alive(time.monotonic())
            reason = check_goal(goal.destination, list(goal.pose), self.book.known_names())
        if reason is None and not alive:
            reason = "Isaac Sim (goal_nav.sh --ros) 의 상태가 오지 않음"
        if reason:
            self.get_logger().warn(f"목표 거절: {goal.destination or list(goal.pose)} - {reason}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT                    # cancel 명령은 _execute 가 보냄

    def _execute(self, goal_handle):
        goal = goal_handle.request
        label = goal.destination or "pose " + ", ".join(f"{v:g}" for v in goal.pose)
        now = time.monotonic()
        with self.lock:
            job = self.book.new_job(label, now)
            try:
                cmd = goal_command(goal.destination, list(goal.pose), bool(goal.queue), job.id)
            except ValueError as e:
                cmd = None
                self.book.finish(job, "failed", str(e))
        if cmd is not None:
            self._send(cmd)
            self.get_logger().info(f"{job.id} ({label}): {'줄 세움' if goal.queue else '바로 감'}")
        last_fb, next_fb = None, 0.0
        while rclpy.ok():
            with self.lock:
                done = job.done
                fb = self.book.feedback(job)
                cancel = goal_handle.is_cancel_requested and not job.cancel_sent
                if cancel:
                    job.cancel_sent = True
            if done is not None:
                break
            if cancel:
                self._send({"cmd": "cancel", "id": job.id})
                self.get_logger().info(f"{job.id} ({label}): 취소 요청")
            t = time.monotonic()
            key = (fb["state"], fb["detail"], tuple(round(v, 2) for v in fb["pose"]), round(fb["remaining_m"], 1), fb["queue_ahead"])
            if t >= next_fb and key != last_fb:
                last_fb, next_fb = key, t + self.feedback_period
                out = ForkliftNavigate.Feedback()
                out.state, out.detail, out.pose = fb["state"], fb["detail"], fb["pose"]
                out.speed_mps, out.remaining_m, out.path_length_m = fb["speed_mps"], fb["remaining_m"], fb["path_length_m"]
                out.queue_ahead = fb["queue_ahead"]
                goal_handle.publish_feedback(out)
            time.sleep(0.05)
        with self.lock:
            res = self.book.result(job)
            self.book.remove(job.id)
        result = ForkliftNavigate.Result()
        result.outcome, result.detail, result.final_pose = res["outcome"], res["detail"], res["final_pose"]
        result.lateral_err_m, result.along_err_m, result.heading_err_deg = (res["lateral_err_m"], res["along_err_m"],
                                                                             res["heading_err_deg"])
        result.path_length_m, result.drive_time_s, result.cte_rms_m = res["path_length_m"], res["drive_time_s"], res["cte_rms_m"]
        if res["outcome"] == "arrived":
            goal_handle.succeed()
        elif res["outcome"] == "cancelled" and goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return result

    # ------------------------------------------------------------------ 서비스
    def _on_stop(self, request, response):
        with self.lock:
            alive = self.book.sim_alive(time.monotonic())
        if not alive:
            response.success, response.message = False, "Isaac Sim 상태가 오지 않음"
            return response
        self._send({"cmd": "stop"})
        response.success, response.message = True, "stop 을 보냄 (목표와 줄을 모두 지움)"
        return response

    def _on_list(self, request, response):
        with self.lock:
            dests = self.book.destinations
        response.success = dests is not None
        response.message = json.dumps(dests or [], ensure_ascii=False)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GoalNavNode()
    executor = MultiThreadedExecutor(num_threads=max(4, node.executor_threads))   # 진행 중인 목표마다 스레드 하나
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
