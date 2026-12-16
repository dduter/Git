"""반입 라인 Forklift C 주행 ROS 2 노드: 임무 단계 · 목적지 계획 (Hybrid A*) · 경로 추종 (MPC) · 다른 로봇 양보를 계산합니다.

ROS 2 제어 (intake_line.sh --control ros, 또는 INTAKE_CONTROL 에 forklift) 에서 Isaac Sim 은 지게차 관절을 구동하고 팔레트를
옮기기만 하고, 무엇을 어디로 몰지는 이 노드가 정합니다 (forklift_drive.DriveService). 같은 ROS_DOMAIN_ID 면 다른 PC 에서
돌려도 됩니다 (저장소는 같은 판으로: 계획 격자는 이 PC 의 AMR 지도 · facility_zones.yaml · forklift.yaml 로 만들고, 장면
충돌체 상자만 Isaac Sim 에서 받음).

  Isaac Sim -> <namespace>/forklift/layout   (latched) 장면 충돌체 · 제어 주기 · 재생 id
            -> <namespace>/forklift/state    제어 주기마다 자세 · 리프트 · hold · 팔레트 장애물 · 다른 로봇
            -> <namespace>/forklift/mission  중단 (abort), 이 노드가 다시 떴을 때 끝나지 않은 임무
  nuclear_manager -> <namespace>/forklift/mission  교체 · 보충 임무 (manager 가 Isaac Sim 의 forklift/request 를 받아 저장 칸을 정함)
  이 노드   -> <namespace>/forklift/cmd      state 마다 속도 · 조향 · 리프트 목표
            -> <namespace>/forklift/events   임무 이벤트 (팔레트 들기 · 내리기 · 끝) 와 알림

실행 (저장소 루트에서, ROS 2 를 source 한 셸)
  ROS_DOMAIN_ID=129 python3 isaacsim/scene/conveyor_diverter/forklift_node.py
  (ros2 launch nuclear_intake intake.launch.py 가 forklift:=true (기본) 로 함께 띄웁니다)

이 파일은 isaacsim · omni · pxr 를 import 하지 않습니다 (numpy · scipy · PyYAML 만).
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import socket
import sys
import time

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
NODE_NAME = "intake_forklift_node"
NODE_IN = ("forklift/layout", "forklift/state", "forklift/mission")   # 받음 (mission: nuclear_manager · Isaac Sim)
NODE_OUT = ("forklift/cmd", "forklift/events")                       # 보냄


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="반입 라인 Forklift C 주행 ROS 2 노드")
    parser.add_argument("--namespace", default="", help="토픽 namespace (기본: config/ros_control.yaml 의 namespace)")
    parser.add_argument("--controller", default="", help="경로 추종 제어기 (기본: goal_nav 설정, mpc)")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != FEATURE_DIR]
    for folder in (ISAACSIM_DIR, SCENE_DIR):
        if str(folder) not in sys.path:
            sys.path.append(str(folder))
    import yaml

    from conveyor_diverter.forklift_drive import DriveService, dumps

    namespace = (args.namespace or yaml.safe_load((FEATURE_DIR / "config" / "ros_control.yaml").read_text(
        encoding="utf-8"))["namespace"]).rstrip("/")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=None)
    node = rclpy.create_node(NODE_NAME)
    reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100, reliability=ReliabilityPolicy.RELIABLE)
    state_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5, reliability=ReliabilityPolicy.RELIABLE)
    latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = {name: node.create_publisher(String, f"{namespace}/{name}", state_qos if name.endswith("cmd") else reliable)
           for name in NODE_OUT}
    service = DriveService(log=lambda text: print(text, flush=True), controller=args.controller or None)
    stats = dict(bad=0, step_ms=0.0, steps=0, worst_ms=0.0)

    def send(name: str, data) -> None:
        msg = String()
        msg.data = dumps(data)
        pub[name].publish(msg)

    def parse(msg, what: str):
        try:
            return json.loads(msg.data)
        except Exception as exc:
            stats["bad"] += 1
            print(f"[forklift_node] 읽지 못한 {what}: {exc!r}", flush=True)
            return None

    def on_layout(msg) -> None:
        data = parse(msg, "layout")
        if data is not None:
            try:
                service.on_layout(data)
            except Exception as exc:
                print(f"[forklift_node] layout 을 쓰지 못했습니다: {exc!r}", flush=True)

    def on_mission(msg) -> None:
        data = parse(msg, "mission")
        if data is not None:
            try:
                service.on_mission(data)
            except Exception as exc:
                print(f"[forklift_node] 임무를 넣지 못했습니다: {exc!r}", flush=True)

    def on_state(msg) -> None:
        data = parse(msg, "state")
        if data is None:
            return
        start = time.perf_counter()
        try:
            cmd, events = service.on_state(data)
        except Exception as exc:
            stats["bad"] += 1
            print(f"[forklift_node] 계산 실패: {exc!r}", flush=True)
            return
        if cmd is None:
            return
        send("forklift/cmd", cmd)
        for ev in events:
            if ev.get("event") == "NOTE":
                print(f"[forklift_node] {ev.get('text')}", flush=True)
            send("forklift/events", ev)
        ms = (time.perf_counter() - start) * 1000.0
        stats["steps"] += 1
        stats["step_ms"] += ms
        stats["worst_ms"] = max(stats["worst_ms"], ms)

    node.create_subscription(String, f"{namespace}/forklift/layout", on_layout, latched)
    node.create_subscription(String, f"{namespace}/forklift/mission", on_mission, reliable)
    node.create_subscription(String, f"{namespace}/forklift/state", on_state, state_qos)
    print(f"[forklift_node] Forklift C 주행 노드 준비: {socket.gethostname()}, "
          f"{', '.join(f'{namespace}/{t}' for t in NODE_IN)} -> {', '.join(f'{namespace}/{t}' for t in NODE_OUT)}",
          flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n = stats["steps"]
        print(f"[forklift_node] 끝: 제어 {n} 번" + (f", 평균 {stats['step_ms'] / n:.1f} ms · 최대 {stats['worst_ms']:.1f} ms" if n else "")
              + (f", 읽지 못한 메시지 {stats['bad']}" if stats["bad"] else ""), flush=True)
        service.close()
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
