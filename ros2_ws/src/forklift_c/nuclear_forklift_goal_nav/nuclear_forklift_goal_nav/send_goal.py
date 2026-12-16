"""Forklift C 목적지 주행 액션을 보냄 (goal_nav 노드와 goal_nav.sh --ros 가 떠 있어야 함, 같은 ROS_DOMAIN_ID).

    ros2 run nuclear_forklift_goal_nav send_goal load_a                 바로 감, 끝날 때까지 피드백
    ros2 run nuclear_forklift_goal_nav send_goal --queue storage_a1     가던 목표 뒤에 줄 세움
    ros2 run nuclear_forklift_goal_nav send_goal --pose 30 15 0         자세로 (기준점 P x y, 포크 방향 도)
    ros2 run nuclear_forklift_goal_nav send_goal --no-wait home         받았는지만 보고 끝 (목표는 계속 감)
    ros2 run nuclear_forklift_goal_nav send_goal --list                 목적지 목록
    ros2 run nuclear_forklift_goal_nav send_goal --stop                 목표와 줄을 모두 지우고 섬
기다리는 중 Ctrl+C 를 누르면 그 목표를 취소합니다.

ros2 CLI 로도 됩니다:
    ros2 action send_goal --feedback /forklift_c/navigate nuclear_interfaces/action/ForkliftNavigate "{destination: load_a}"
"""
import argparse
import json
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from nuclear_interfaces.action import ForkliftNavigate


def _call(node: Node, name: str, timeout: float):
    cli = node.create_client(Trigger, name)
    if not cli.wait_for_service(timeout_sec=timeout):
        print(f"{name} 서비스가 없습니다 (goal_nav 노드가 떠 있는지, ROS_DOMAIN_ID 가 같은지 보세요)", file=sys.stderr)
        return None
    fut = cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
    return fut.result()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("destination", nargs="?", default="", help="목적지 이름")
    ap.add_argument("--pose", nargs=3, type=float, metavar=("X", "Y", "DEG"), help="목적지 대신 자세")
    ap.add_argument("--queue", action="store_true", help="바로 가지 않고 줄 끝에")
    ap.add_argument("--no-wait", action="store_true", help="받았는지만 보고 끝")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--stop", action="store_true")
    ap.add_argument("--namespace", default="/forklift_c")
    ap.add_argument("--timeout", type=float, default=5.0, help="노드를 기다리는 시간 s")
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv if argv is None else argv)[1:])
    ns = args.namespace.rstrip("/")
    # Ctrl+C 때 컨텍스트가 닫히지 않게 (그래야 취소를 보낼 수 있음) rclpy 의 시그널 처리기를 걸지 않습니다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("forklift_c_send_goal")
    try:
        if args.list or args.stop:
            res = _call(node, f"{ns}/list_destinations" if args.list else f"{ns}/stop", args.timeout)
            if res is None:
                return 2
            if args.stop:
                print(res.message)
                return 0 if res.success else 1
            for d in json.loads(res.message or "[]"):
                f = d.get("final") or [0, 0, 0]
                print(f"  {d.get('name', ''):<12s} {d.get('kind', ''):<6s} P ({f[0]:6.2f}, {f[1]:6.2f}) {f[2]:6.1f} 도  {d.get('label', '')}")
            return 0 if res.success else 1
        if not args.destination and args.pose is None:
            ap.print_help()
            return 2
        client = ActionClient(node, ForkliftNavigate, f"{ns}/navigate")
        if not client.wait_for_server(timeout_sec=args.timeout):
            print(f"{ns}/navigate 액션 서버가 없습니다 (ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py)", file=sys.stderr)
            return 2
        goal = ForkliftNavigate.Goal()
        goal.destination = args.destination
        goal.pose = list(args.pose) if args.pose is not None else []
        goal.queue = bool(args.queue)

        def on_feedback(msg):
            fb = msg.feedback
            pose = ", ".join(f"{v:.2f}" for v in fb.pose[:2]) + (f", {fb.pose[2]:.1f} 도" if len(fb.pose) == 3 else "")
            text = f"  {fb.state:<9s} ({pose}) {fb.speed_mps:+.2f} m/s"
            if fb.state == "driving":
                text += f", 남은 {fb.remaining_m:.1f} / {fb.path_length_m:.1f} m"
            if fb.state == "queued":
                text += f", 앞에 {fb.queue_ahead} 개"
            if fb.detail:
                text += f" - {fb.detail}"
            print(text, flush=True)

        fut = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=args.timeout)
        handle = fut.result()
        if handle is None or not handle.accepted:
            print("목표가 거절됐습니다 (goal_nav 노드 로그를 보세요: 모르는 목적지 · Isaac Sim 끊김)", file=sys.stderr)
            return 1
        print(f"받음: {args.destination or list(args.pose)}" + (" (줄 세움)" if args.queue else ""))
        if args.no_wait:
            return 0
        res_fut = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(node, res_fut)
        except KeyboardInterrupt:
            print("취소 요청", flush=True)
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=args.timeout)
            rclpy.spin_until_future_complete(node, res_fut, timeout_sec=30.0)
        wrapped = res_fut.result()
        if wrapped is None:
            print("결과를 받지 못했습니다", file=sys.stderr)
            return 1
        r = wrapped.result
        text = f"{r.outcome}"
        if r.detail:
            text += f" ({r.detail})"
        if r.final_pose:
            text += f" - 자세 ({r.final_pose[0]:.2f}, {r.final_pose[1]:.2f}, {r.final_pose[2]:.1f} 도)"
        if r.outcome == "arrived" and r.lateral_err_m == r.lateral_err_m:
            text += (f", 끝 오차 옆 {100 * r.lateral_err_m:+.1f} cm 앞뒤 {100 * r.along_err_m:+.1f} cm "
                     f"방향 {r.heading_err_deg:+.2f} 도, 경로 {r.path_length_m:.1f} m, 주행 {r.drive_time_s:.1f} s")
        print(text)
        return 0 if r.outcome == "arrived" else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
