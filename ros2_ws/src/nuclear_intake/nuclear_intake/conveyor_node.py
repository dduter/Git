"""conveyor 노드: 반입 라인 본선의 중간 관리자 (manager 아래, ARM #1 · ARM #2 · 카메라 노드 위).

Isaac Sim (INTAKE_CONTROL=ros, isaacsim/scene/conveyor_diverter/ros_control.py) 과 표준 메시지로 잇습니다.
  받음   <sim>/layout (라인 배치), <sim>/beams (물리 스텝마다 빔 값 + 터널 · 레인 센서 값), <sim>/drums (투입 · 게이트 ·
         픽업 정지 · 나감 · 받침 정지 · 오버팩에 넣음), <sim>/units (오버팩 팔레트), <sim>/actuators (적용한 값, 명령 지연),
         /intake/manager/line_mode (운전 · 비상 정지 · 투입 간격 · 개수), /intake/<카메라>/verdict (카메라 노드의 판정)
  보냄   <sim>/line_cmd (빔 값을 받을 때마다: 벨트 · 분기 암 · 터널 · 레인 · 비상 정지), <sim>/routes (게이트 판정),
         <sim>/feed (투입 서비스), /intake/cam2/request (픽업 확인 요청), /intake/arm1/task · /intake/arm2/task ·
         /intake/arm3/task (nuclear_interfaces/IntakeArmTask 액션 목표. arm3 은 ros2_ws/src/doosan_p3020/nuclear_bolt_fastening),
         ~/status (JSON), ~/drum_status (nuclear_interfaces/IntakeDrumStatus),
         ~/gate_verdict (JSON, 게이트 판정마다: 경로 · 사유 · 선량 + 외형 · 오염 · 라벨 판정. 검사 모니터 브리지가 받음)
  bolts  <sim>/seal 의 at_seal_stop (오버팩이 체결 정지 지점에 서서 잡힘) -> arm3 노드에 fasten 목표, finished 로 결과 기록
  repack 출구 벨트를 체결 정지 지점에 세워 잡아 둠 (line_cmd 의 lane.seal_hold), seal 의 released 로 풂.
         덮개를 덮은 오버팩 (units 의 lid_on) 을 내보냄
판단은 logic/conveyor.py 가 합니다 (Isaac Sim 의 diverter.py · bypass_tunnel.py · overpack_cell.py 규칙을 옮긴 것).
어느 부분을 맡는지는 Isaac Sim 이 layout 의 parts 로 알립니다 (INTAKE_CONTROL).
"""
from __future__ import annotations

import json
from typing import Dict, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from nuclear_interfaces.action import IntakeArmTask
from nuclear_interfaces.msg import DrumVerdict, IntakeDrumStatus

from .logic.conveyor import ConveyorLogic
from .logic.layout import parse_layout

_ROUTE_KO = {"straight": "본선 직진", "divert": "우회 터널", "decon": "제염"}


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


class ConveyorNode(Node):
    def __init__(self):
        super().__init__("conveyor")
        sim = str(self.declare_parameter("sim_namespace", "/intake/sim").value).rstrip("/")
        mode_topic = str(self.declare_parameter("manager_mode_topic", "/intake/manager/line_mode").value)
        status_hz = float(self.declare_parameter("status_hz", 2.0).value)
        self.feed_retry_s = float(self.declare_parameter("feed_retry_s", 0.5).value)
        beams_depth = int(self.declare_parameter("beams_depth", 20).value)
        cameras = list(self.declare_parameter("camera_nodes", ["cam1", "entrance", "cam2"]).value)
        self.pickup_checks = int(self.declare_parameter("pickup_checks", 3).value)
        self.pickup_retry_s = float(self.declare_parameter("pickup_retry_s", 2.0).value)

        self.logic: Optional[ConveyorLogic] = None
        self.session = 0
        self._layout_text = ""
        self._mode: Dict = dict(run=False, estop=False, interval_s=None, count=None)
        self._sim_state: Dict = {}
        self._warned_no_layout = False
        self._goals: Dict[str, Dict] = {}                       # 보낸 작업 목표 (작업:드럼 -> {goal, handle, session})
        self._waiting_goals: list = []                          # 액션 서버를 기다리는 목표 (작업, dict)

        self.cmd_pub = self.create_publisher(String, f"{sim}/line_cmd", _qos(10))
        self.route_pub = self.create_publisher(String, f"{sim}/routes", _qos(50))
        self.status_pub = self.create_publisher(String, "~/status", _qos(5))
        self.drum_pub = self.create_publisher(IntakeDrumStatus, "~/drum_status", _qos(100))
        self.gate_pub = self.create_publisher(String, "~/gate_verdict", _qos(50))
        self.feed_client = self.create_client(Trigger, f"{sim}/feed")
        self.cam2_pub = self.create_publisher(String, "/intake/cam2/request", _qos(20))
        self.arm_clients = dict(palletize=ActionClient(self, IntakeArmTask, "/intake/arm1/task"),
                                overpack=ActionClient(self, IntakeArmTask, "/intake/arm2/task"),
                                fasten=ActionClient(self, IntakeArmTask, "/intake/arm3/task"))
        self.create_subscription(String, f"{sim}/seal", self._on_seal, _qos(100))
        for camera in cameras:
            self.create_subscription(DrumVerdict, f"/intake/{camera}/verdict", self._on_verdict, _qos(50))
        self.create_subscription(String, f"{sim}/units", self._on_unit, _qos(100))
        self.create_subscription(String, f"{sim}/layout", self._on_layout, _qos(1, latched=True))
        self.create_subscription(String, f"{sim}/beams", self._on_beams, _qos(beams_depth))
        self.create_subscription(String, f"{sim}/drums", self._on_drum, _qos(100))
        self.create_subscription(String, f"{sim}/actuators", self._on_actuators, _qos(5))
        self.create_subscription(String, mode_topic, self._on_mode, _qos(1, latched=True))
        self.create_timer(1.0 / max(0.1, status_hz), self._publish_status)
        self.get_logger().info(f"conveyor: Isaac Sim 라인 배치를 기다립니다 ({sim}/layout). 운전 모드는 {mode_topic}")

    # ------------------------------------------------------------------ Isaac Sim
    def _on_layout(self, msg: String) -> None:
        if (self.logic is not None and msg.data == self._layout_text and self.logic.last_t is not None
                and self.logic.last_t < 1.0):
            return                                              # 빔 시각이 되돌아가 방금 다시 만든 같은 재생
        try:
            layout = parse_layout(msg.data)
        except Exception as exc:
            self.get_logger().error(f"라인 배치를 읽지 못했습니다: {exc}")
            return
        self._layout_text = msg.data
        self._start(layout)

    def _start(self, layout) -> None:
        self.logic = ConveyorLogic(layout, feed_retry_s=self.feed_retry_s, pickup_checks=self.pickup_checks,
                                   pickup_retry_s=self.pickup_retry_s)
        self.session += 1
        self._waiting_goals.clear()
        for key, entry in list(self._goals.items()):            # 지난 재생의 작업 목표는 거둡니다
            if entry.get("handle") is not None:
                entry["handle"].cancel_goal_async()
        self._goals.clear()
        self._apply_mode()
        names = ", ".join(f"{j.name}({_ROUTE_KO.get(j.route, j.route)})" for j in layout.junctions)
        self.get_logger().info(
            f"재생 {self.session}: 라인 {layout.line_path or '-'}, 분기점 {names}, 벨트 {', '.join(layout.belts)}, "
            f"끝 구간 정지 {'있음' if layout.end_stop else '없음'}, 투입 간격 {self.logic.feeder.plan.interval_s:g} s · "
            f"개수 {self.logic.feeder.plan.count or '계속'}, ROS 2 가 맡은 부분 {', '.join(layout.parts)}")

    def _on_beams(self, msg: String) -> None:
        if self.logic is None:
            if not self._warned_no_layout:
                self._warned_no_layout = True
                self.get_logger().warn("빔 값이 오지만 라인 배치를 아직 받지 못했습니다 (Isaac Sim 재생을 다시 시작해 보세요)")
            return
        try:
            data = json.loads(msg.data)
            seq, t, beams = int(data["seq"]), float(data["t"]), data["beams"]
        except Exception as exc:
            self.get_logger().error(f"빔 값을 읽지 못했습니다: {exc}")
            return
        if self.logic.last_t is not None and t < self.logic.last_t - 1e-6:
            self.get_logger().info(f"빔 시각이 되돌아감 ({self.logic.last_t:.2f} -> {t:.2f} s): 새 재생으로 다시 시작합니다")
            self._start(self.logic.layout)
        cmd = self.logic.tick(seq, t, beams, tunnel=data.get("tunnel"), lane=data.get("lane"))
        out = String()
        out.data = json.dumps({k: v for k, v in cmd.items() if k != "t"}, separators=(",", ":"))
        self.cmd_pub.publish(out)
        for route, reasons, drum in self.logic.take_decided():  # 카메라 판정을 기다리던 게이트
            self._publish_route(route, reasons, drum)
        for request in self.logic.take_cam2_requests():
            req = String()
            req.data = json.dumps(dict(request, session=self.session))
            self.cam2_pub.publish(req)
        for goal in self.logic.take_arm1_goals():
            self._send_goal("palletize", goal)
        for goal in self.logic.take_arm2_goals():
            self._send_goal("overpack", goal)
        if self.logic.want_feed(t):
            self._request_feed()

    def _publish_route(self, route: str, reasons, drum: Dict) -> None:
        out = String()
        out.data = json.dumps(dict(index=drum["index"], route=route, reasons=list(reasons)), ensure_ascii=False)
        self.route_pub.publish(out)
        gate = String()                                         # 검사 모니터 브리지 (ros2_ws/src/nuclear_intake_monitor_bridge) 가 받음
        gate.data = json.dumps(dict(self.logic.gate_record(route, reasons, drum), session=self.session), ensure_ascii=False)
        self.gate_pub.publish(gate)
        why = f" ({', '.join(reasons)})" if reasons else ""
        note = f" [{drum['detail']}]" if drum.get("detail") else ""
        self.get_logger().info(f"t={self.logic.last_t or 0.0:6.1f}s 게이트 #{drum['index']} 선량 {drum['dose_measured_msvh']:.2f} mSv/h, "
                               f"외형 판정 {drum['verdict_source']} -> {_ROUTE_KO.get(route, route)}{why}{note}")
        self._publish_drum(drum)

    def _request_feed(self) -> None:
        if not self.feed_client.service_is_ready():
            return
        self.logic.feed_started()
        logic = self.logic
        future = self.feed_client.call_async(Trigger.Request())
        future.add_done_callback(lambda f, logic=logic: self._on_fed(logic, f))

    def _on_fed(self, logic: ConveyorLogic, future) -> None:
        if logic is not self.logic:                             # 그새 재생이 바뀜
            return
        t = logic.last_t or 0.0
        try:
            result = future.result()
            success, message = bool(result.success), str(result.message)
        except Exception as exc:
            success, message = False, f"투입 서비스 오류: {exc!r}"
        logic.feed_finished(success, t, message)
        if not success and logic.feeder.refused in (1, 10, 100):
            self.get_logger().info(f"투입 미룸: {message}")

    def _on_drum(self, msg: String) -> None:
        if self.logic is None:
            return
        try:
            event = json.loads(msg.data)
            kind = event["event"]
            if kind == "fed":
                drum = self.logic.fed(event)
                self.get_logger().info(f"t={event['t']:6.1f}s 투입 #{drum['index']} ({drum['serial'] or '-'})")
            elif kind == "gate":
                decided = self.logic.gate(event)
                if decided is not None:
                    self._publish_route(*decided)
                    return
                drum = self.logic.records[int(event["index"])]
                for route, reasons, other in self.logic.take_decided():
                    self._publish_route(route, reasons, other)
            elif kind in ("decon_entered", "decon_rejoined"):
                drum = self.logic.decon_event(event)
            elif kind == "at_pickup":
                drum = self.logic.at_pickup(event)
            elif kind == "at_stand":
                drum = self.logic.at_stand(event)
                self.get_logger().info(f"t={event['t']:6.1f}s 드럼 #{drum['index']} 핫셀 받침 정지 -> ARM #2 작업")
            elif kind == "packed":
                drum = self.logic.packed(event)
            elif kind == "tunnel_left":
                drum = self.logic.tunnel_left(event)
                if event.get("lost"):
                    self.get_logger().warn(f"t={event['t']:6.1f}s 터널 드럼 #{drum['index']} 이상: {event['lost']}")
                self._cancel_goal("overpack", drum["index"])
            elif kind == "exit":
                drum = self.logic.exited(event)
                where = _ROUTE_KO.get(drum["exit_route"], drum["exit_route"] or "-")
                if drum["stage"] == "lost" or not drum["ok"]:
                    self.get_logger().warn(f"t={event['t']:6.1f}s 드럼 #{drum['index']} 이상: {drum['detail'] or '판정과 다른 쪽'} "
                                           f"(판정 {drum['route'] or '-'}, 나감 {drum['exit_route'] or '-'}, 센서 {drum['sensor_exit'] or '-'})")
                else:
                    self.get_logger().info(f"t={event['t']:6.1f}s 드럼 #{drum['index']} {where} 끝 도착"
                                           + (f" ({drum['taken_by']})" if drum["taken_by"] else ""))
            else:
                return
        except Exception as exc:
            self.get_logger().error(f"드럼 일을 처리하지 못했습니다: {exc!r} ({msg.data[:160]})")
            return
        self._publish_drum(drum)

    def _on_unit(self, msg: String) -> None:
        if self.logic is None:
            return
        try:
            event = json.loads(msg.data)
            self.logic.unit_event(event)
        except Exception as exc:
            self.get_logger().error(f"오버팩 팔레트 일을 처리하지 못했습니다: {exc!r}")
            return
        if event.get("event") == "lid_on":
            text = (f"t={float(event.get('t', 0.0)):6.1f}s 오버팩 #{event['unit']} 덮개 ({event.get('lid_by')})"
                    + (f": {event['problem']}" if event.get("problem") else "") + " -> 출구로 (체결 정지 지점)")
            # rclpy 는 한 줄에서 로그 등급을 바꿔 부르면 ValueError 를 냅니다: 등급마다 부르는 줄을 따로 둡니다.
            if event.get("problem"):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
        if event.get("event") in ("filled", "shipped", "dropped"):
            self.get_logger().info(f"t={float(event.get('t', 0.0)):6.1f}s 오버팩 #{event['unit']} {event['event']}"
                                   + (f" (드럼 #{event['drum']})" if event.get("drum") else ""))

    def _on_seal(self, msg: String) -> None:
        """bolts · repack: 체결 정지 지점의 오버팩 (Isaac Sim 의 lid_seal_runtime). fasten 목표는 bolts 를 넘겼을 때만."""
        if self.logic is None:
            return
        try:
            event = json.loads(msg.data)
            self.logic.seal_event(event)
        except Exception as exc:
            self.get_logger().error(f"체결 정지 지점 일을 처리하지 못했습니다: {exc!r}")
            return
        kind, unit, t = event.get("event"), int(event["unit"]), float(event.get("t", 0.0))
        if kind == "at_seal_stop" and "bolts" not in self.logic.layout.parts:
            self.get_logger().info(f"t={t:6.1f}s 오버팩 #{unit} 체결 정지 지점에 섬 (볼트 체결은 Isaac Sim 안에서)")
        elif kind == "at_seal_stop":
            self.get_logger().info(f"t={t:6.1f}s 오버팩 #{unit} 체결 정지 지점에 섬 -> ARM #3 볼트 체결 목표")
            self._send_goal("fasten", dict(drum_index=event.get("drum") if event.get("drum") is not None else -1, unit=unit))
        elif kind == "released":
            self.get_logger().info(f"t={t:6.1f}s 오버팩 #{unit} 체결 정지 지점에서 풂 -> 출구 문을 열고 내보냄")
        elif kind == "finished":
            text = (f"t={t:6.1f}s 오버팩 #{unit} 볼트 {event.get('bolts_seated')}/{event.get('bolt_count')} 체결"
                    + (f" ({event['problem']})" if event.get("problem") else "") + " -> 출구로")
            if event.get("sealed"):                             # 등급마다 줄을 따로 (위 덮개 기록과 같은 까닭)
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)

    # ------------------------------------------------------------------ 카메라 노드
    def _on_verdict(self, msg: DrumVerdict) -> None:
        if self.logic is None:                                  # 카메라 노드의 재생 번호는 따로 셉니다 (같은 layout 으로 다시 시작)
            return
        self.logic.verdict(dict(
            drum_index=msg.drum_index, camera=msg.camera, stage=msg.stage, server_ok=msg.server_ok, views=list(msg.views),
            appearance_flags=list(msg.appearance_flags), shape_flags=list(msg.shape_flags), shape_used=msg.shape_used,
            missing=list(msg.missing), label_status=msg.label_status, label_kind=msg.label_kind, label_serial=msg.label_serial,
            pickup_measured=msg.pickup_measured, pickup_ok=msg.pickup_ok, pickup_x=msg.pickup_x, pickup_y=msg.pickup_y,
            detail=msg.detail))

    # ------------------------------------------------------------------ ARM 노드 (IntakeArmTask)
    def _send_goal(self, task: str, goal: Dict) -> None:
        client = self.arm_clients[task]
        if not client.server_is_ready():
            self._waiting_goals.append((task, goal))
            return
        msg = IntakeArmTask.Goal()
        msg.session = self.session
        msg.drum_index = int(goal["drum_index"])
        msg.serial = str(goal.get("serial") or "")
        msg.task = task
        msg.grade = str(goal.get("grade") or "")
        msg.mass_kg = float(goal.get("mass_kg") or 0.0)
        if goal.get("pick_xy") is not None:
            msg.has_pick_xy, msg.pick_x, msg.pick_y = True, float(goal["pick_xy"][0]), float(goal["pick_xy"][1])
        msg.unit = int(goal.get("unit", -1))
        key = f"{task}:{msg.unit if task == 'fasten' else msg.drum_index}"
        entry = dict(goal=goal, handle=None, session=self.session)
        self._goals[key] = entry
        future = client.send_goal_async(msg, feedback_callback=lambda fb, key=key: self._on_feedback(key, fb))
        future.add_done_callback(lambda f, key=key, entry=entry: self._on_goal_sent(key, entry, f))
        if task == "fasten":
            self.get_logger().info(f"ARM #3 작업 목표: 오버팩 #{msg.unit} 볼트 체결 (드럼 #{msg.drum_index})")
            return
        who = "ARM #1" if task == "palletize" else "ARM #2"
        self.get_logger().info(f"{who} 작업 목표: 드럼 #{msg.drum_index}"
                               + (f" -> Load {msg.grade}" if task == "palletize" else " -> 오버팩")
                               + (" (Cam2 로 잰 자리)" if msg.has_pick_xy else ""))

    def _on_goal_sent(self, key: str, entry: Dict, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"작업 목표 {key} 를 보내지 못했습니다: {exc!r}")
            return
        if not handle.accepted:
            self.get_logger().warn(f"작업 목표 {key} 를 거절당했습니다")
            return
        entry["handle"] = handle
        handle.get_result_async().add_done_callback(lambda f, key=key, entry=entry: self._on_goal_result(key, entry, f))

    def _on_feedback(self, key: str, feedback) -> None:
        entry = self._goals.get(key)
        if entry is None or self.logic is None:
            return
        fb = feedback.feedback
        if key.startswith("fasten:"):
            self.logic.seal_feedback(int(key.split(":")[1]), fb.detail)
            return
        drum = self.logic.records.get(int(key.split(":")[1]))
        if drum is not None and fb.detail:
            drum["detail"] = f"{'ARM #1' if key.startswith('palletize') else 'ARM #2'}: {fb.detail}"

    def _on_goal_result(self, key: str, entry: Dict, future) -> None:
        if self._goals.get(key) is entry:
            self._goals.pop(key, None)
        if entry["session"] != self.session or self.logic is None:
            return
        try:
            result = future.result().result
        except Exception as exc:
            self.get_logger().error(f"작업 {key} 결과를 받지 못했습니다: {exc!r}")
            return
        task, index = key.split(":")
        data = dict(outcome=result.outcome, attempts=result.attempts, grade=result.grade, slot=result.slot, unit=result.unit,
                    detail=result.detail)
        if task == "fasten":
            self.logic.seal_result(int(index), data)
            text = f"ARM #3 오버팩 #{index}: {result.outcome} (작업 {result.attempts}, {result.detail})"
            if result.outcome == "sealed":                      # 등급마다 줄을 따로 (덮개 기록과 같은 까닭)
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
            return
        drum = self.logic.arm_result(task, int(index), data)
        text = (f"{'ARM #1' if task == 'palletize' else 'ARM #2'} 드럼 #{index}: {result.outcome} "
                f"(시도 {result.attempts}{', ' + result.detail if result.detail else ''})")
        if result.outcome == "placed":                          # 등급마다 줄을 따로 (덮개 기록과 같은 까닭)
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        if drum is not None:
            self._publish_drum(drum)

    def _cancel_goal(self, task: str, index: int) -> None:
        entry = self._goals.get(f"{task}:{index}")
        if entry is not None and entry.get("handle") is not None:
            entry["handle"].cancel_goal_async()

    def _retry_goals(self) -> None:
        waiting, self._waiting_goals = self._waiting_goals, []
        for task, goal in waiting:
            self._send_goal(task, goal)
        if self._waiting_goals and not getattr(self, "_warned_arms", False):
            self._warned_arms = True
            self.get_logger().warn(f"ARM 노드를 기다립니다 ({', '.join(sorted({t for t, _ in self._waiting_goals}))}). "
                                   "intake.launch.py 로 arm1 · arm2 노드 (fasten 이면 nuclear_bolt_fastening 의 arm3) 를 함께 띄우세요")

    def _on_actuators(self, msg: String) -> None:
        try:
            self._sim_state = json.loads(msg.data)
        except Exception:
            pass

    # ------------------------------------------------------------------ manager
    def _on_mode(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"운전 모드를 읽지 못했습니다: {exc}")
            return
        before = dict(self._mode)
        self._mode = dict(run=bool(data.get("run", False)), estop=bool(data.get("estop", False)),
                          interval_s=data.get("interval_s"), count=data.get("count"))
        if self._mode["estop"] and not before["estop"]:
            self.get_logger().warn("비상 정지: 모든 벨트를 세우고 투입을 멈춥니다")
        elif before["estop"] and not self._mode["estop"]:
            self.get_logger().info("비상 정지 풀림")
        if self._mode["run"] != before["run"]:
            self.get_logger().info("운전 시작: 투입합니다" if self._mode["run"] else "운전 멈춤: 투입을 멈춥니다 (라인 위 드럼은 계속 감)")
        self._apply_mode()

    def _apply_mode(self) -> None:
        if self.logic is None:
            return
        self.logic.set_mode(run=self._mode["run"], estop=self._mode["estop"],
                            interval_s=self._mode["interval_s"], count=self._mode["count"])

    # ------------------------------------------------------------------ 상태
    def _publish_drum(self, drum: Dict) -> None:
        msg = IntakeDrumStatus()
        t = float(drum.get("t", 0.0))
        msg.header.stamp.sec, msg.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000
        msg.session = self.session
        msg.drum_index = int(drum["index"])
        msg.serial = drum["serial"]
        msg.stage = drum["stage"]
        msg.route = drum["route"]
        msg.reasons = list(drum["reasons"])
        msg.dose_measured_msvh = float(drum["dose_measured_msvh"])
        msg.verdict_source = drum["verdict_source"]
        msg.exit_route = drum["exit_route"]
        msg.sensor_exit = drum["sensor_exit"]
        msg.taken_by = drum["taken_by"]
        msg.ok = bool(drum["ok"])
        msg.detail = drum["detail"]
        self.drum_pub.publish(msg)

    def _publish_status(self) -> None:
        self._retry_goals()
        status = dict(session=self.session, ready=self.logic is not None, mode=self._mode,
                      sim=dict(stale=self._sim_state.get("stale"), command_age_s=self._sim_state.get("command_age_s"),
                               latency=self._sim_state.get("latency")))
        if self.logic is not None:
            status.update(self.logic.status())
            status["feed_defaults"] = dict(interval_s=self.logic.layout.feed.interval_s, count=self.logic.layout.feed.count)
            status["arm_goals"] = sorted(self._goals)
            status["records"] = {str(i): dict(stage=d["stage"], route=d["route"], detail=d["detail"])
                                 for i, d in list(self.logic.records.items())[-20:]}
        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ConveyorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
