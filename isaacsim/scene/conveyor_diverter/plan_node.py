"""반입 라인 경로 계획 ROS 2 노드: ARM #1 (적재 · 빈 팔레트 보충) · ARM #2 (드럼 넣기 · 덮개) 의 궤적을 계산해 돌려줍니다.

ROS 2 제어 (intake_line.sh --control ros) 에서 Isaac Sim 은 궤적 계획을 직접 하지 않고 이 노드에 맡깁니다
(plan_worker.PlanService). 같은 ROS_DOMAIN_ID 면 다른 PC 에서 돌려도 됩니다.

  Isaac Sim  -> <namespace>/plan/request  (std_msgs/String JSON, plan_codec.encode_call)
  이 노드    -> <namespace>/plan/result   (plan_codec.encode_result: ArmTrajectoryPlan 과 계산 시간)

계획기는 Isaac Sim 쪽과 같은 fanuc_m900ib700e/facility_arm_controller.DualFanucSafetyPlanner (시설 설정 facility_zones.yaml) 이고,
IK 는 Isaac Sim 의 Lula (lula_ik.py) 로 풉니다 (--ik numeric 이면 kinematics.py 의 DLS). 노드는 요청마다 새 계획기에 요청의
자리 값을 적어 계산합니다. namespace 는 config/ros_control.yaml 의 값입니다.

실행 (저장소 루트에서)
  bash isaacsim/scene/conveyor_diverter/plan_node.sh                    Isaac Sim 파이썬 + Lula, ROS_DOMAIN_ID 129
  bash isaacsim/scene/conveyor_diverter/plan_node.sh --ros-domain 30
  다른 PC 에 Isaac Sim 이 없으면: ROS 2 를 source 한 셸에서 python3 isaacsim/scene/conveyor_diverter/plan_node.py --ik numeric
  (ros2 launch nuclear_intake intake.launch.py 가 planner:=true 로 함께 띄웁니다)

이 파일은 isaacsim · omni · pxr 를 import 하지 않습니다 (Lula 는 lula 모듈만).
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
NODE_NAME = "intake_plan_node"


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="반입 라인 ARM #1 · ARM #2 경로 계획 ROS 2 노드")
    parser.add_argument("--ik", choices=("auto", "lula", "numeric"), default="auto",
                        help="IK: lula (Isaac Sim 의 Lula), numeric (kinematics.py 의 DLS), auto (Lula 가 있으면 Lula)")
    parser.add_argument("--namespace", default="", help="토픽 namespace (기본: config/ros_control.yaml 의 namespace)")
    return parser.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != FEATURE_DIR]
    for folder in (ISAACSIM_DIR, SCENE_DIR):
        if str(folder) not in sys.path:
            sys.path.append(str(folder))
    import yaml
    from fanuc_m900ib700e import facility_arm_controller as fac
    import kinematics as K                      # facility_arm_controller 가 fanuc_m900ib700e/motion 을 경로에 넣음

    from conveyor_diverter import lula_ik, plan_codec

    backend = "numeric"
    if args.ik in ("auto", "lula"):
        if lula_ik.install(K) is not None:
            backend = "lula"
        elif args.ik == "lula":
            print("[plan] Lula 를 불러오지 못했습니다 (Isaac Sim 의 파이썬으로 plan_node.sh 를 쓰세요). --ik numeric 으로 돌 수 있습니다",
                  flush=True)
            return 2
    cfg = yaml.safe_load(plan_codec.FACILITY_CONFIG.read_text(encoding="utf-8"))
    sha1 = plan_codec.config_sha1()

    def make_planner():
        return fac.DualFanucSafetyPlanner(cfg)

    make_planner()
    namespace = (args.namespace or yaml.safe_load((FEATURE_DIR / "config" / "ros_control.yaml").read_text(
        encoding="utf-8"))["namespace"]).rstrip("/")

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    rclpy.init(args=None)
    node = rclpy.create_node(NODE_NAME)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.RELIABLE)
    publisher = node.create_publisher(String, f"{namespace}/plan/result", qos)
    served = dict(ok=0, failed=0, bad=0, ms=0.0)
    warned = set()

    def on_request(msg) -> None:
        start = time.perf_counter()
        try:
            request = json.loads(msg.data)
            request_id = str(request["id"])
        except Exception as exc:
            served["bad"] += 1
            print(f"[plan] 읽지 못한 요청: {exc!r}", flush=True)
            return
        before = dict(lula_ik.STATS)
        try:
            plan, error = plan_codec.run_request(request, make_planner), None
        except Exception as exc:
            plan, error = None, exc
        seconds = time.perf_counter() - start
        ik = {k: lula_ik.STATS[k] - before[k] for k in lula_ik.STATS} if backend == "lula" else None
        mismatch = bool(request.get("config_sha1")) and request.get("config_sha1") != sha1
        if mismatch and "config" not in warned:
            warned.add("config")
            print("[plan] 경고: 요청한 쪽과 이 PC 의 시설 설정 (facility_zones.yaml) 이 다릅니다. 저장소를 같은 판으로 맞추세요",
                  flush=True)
        out = String()
        out.data = json.dumps(plan_codec.encode_result(request_id, plan, error, seconds, ik, mismatch), ensure_ascii=False)
        publisher.publish(out)
        served["failed" if error is not None else "ok"] += 1
        served["ms"] += seconds * 1000.0
        note = "" if ik is None else f", IK Lula {ik['lula'] + ik['refined']} 번 · DLS {ik['fallback']} 번"
        print(f"[plan] {request.get('label') or request.get('method')}: "
              f"{'완료' if error is None else f'실패 ({error})'} {seconds * 1000.0:.0f} ms{note}", flush=True)

    node.create_subscription(String, f"{namespace}/plan/request", on_request, qos)
    print(f"[plan] 경로 계획 노드 준비: {socket.gethostname()}, IK {backend}, {namespace}/plan/request -> "
          f"{namespace}/plan/result (시설 설정 {sha1[:8]})", flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl-C · launch 의 SIGINT
        pass
    finally:
        done = served["ok"] + served["failed"]
        print(f"[plan] 끝: 계획 {served['ok']} 개 완료 · {served['failed']} 개 실패"
              + (f", 평균 {served['ms'] / done:.0f} ms" if done else ""), flush=True)
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
