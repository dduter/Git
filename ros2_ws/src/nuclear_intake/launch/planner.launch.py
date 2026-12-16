"""반입 라인 경로 계획 노드 (ARM #1 적재 · 빈 팔레트 보충, ARM #2 드럼 넣기 · 덮개의 궤적 계획) 를 띄웁니다.

    ros2 launch nuclear_intake planner.launch.py                    Isaac Sim 의 파이썬 + Lula IK (plan_node.sh)
    ros2 launch nuclear_intake planner.launch.py planner_ik:=numeric  이 셸의 파이썬 + 수치 IK (Isaac Sim 이 없는 PC)

노드는 저장소의 isaacsim/scene/conveyor_diverter/plan_node.py 입니다 (계획기 · Lula 를 쓰므로 Isaac Sim 쪽 코드). 이 launch 는
그 스크립트를 프로세스로 띄우기만 하고 import 하지 않습니다. Isaac Sim 과 토픽 <namespace>/plan/request · plan/result 로만
이야기하므로 다른 PC 에서 띄워도 됩니다 (ROS_DOMAIN_ID 를 같게, 저장소는 같은 판으로). intake.launch.py · intake_all.launch.py 가
planner:=true (기본) 면 이 파일을 함께 띄웁니다. 계획 노드가 없으면 Isaac Sim 이 띄운 계산 프로세스가 계산합니다.
저장소는 이 파일에서 위로 올라가며 찾고, 못 찾으면 repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 줍니다.
"""
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

PLAN_DIR = Path("isaacsim") / "scene" / "conveyor_diverter"
IK_CHOICES = ("lula", "auto", "numeric")


def find_repo(given: str = ""):
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / PLAN_DIR / "plan_node.py").is_file():
            return Path(candidate).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / PLAN_DIR / "plan_node.py").is_file():
            return parent
    return None


def _planner(context):
    if LaunchConfiguration("planner").perform(context).lower() not in ("true", "1", "yes", "on"):
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    if repo is None:
        return [LogInfo(msg=f"{PLAN_DIR}/plan_node.py 를 찾지 못해 경로 계획 노드를 띄우지 않습니다 (repo:=<저장소 경로>). "
                            "Isaac Sim 쪽 계산 프로세스가 계산합니다")]
    ik = LaunchConfiguration("planner_ik").perform(context).strip() or "lula"
    if ik not in IK_CHOICES:
        raise RuntimeError(f"planner_ik 는 {' | '.join(IK_CHOICES)} 입니다: {ik!r}")
    folder = repo / PLAN_DIR
    if ik == "numeric":                     # 이 셸의 ROS 2 파이썬으로 (Isaac Sim 없이)
        cmd = [sys.executable, str(folder / "plan_node.py"), "--ik", "numeric"]
    else:                                   # Isaac Sim 의 파이썬 + Lula (plan_node.sh 가 Isaac Sim 의 jazzy rclpy 로 띄움)
        cmd = ["bash", str(folder / "plan_node.sh"), "--ik", ik]
    return [ExecuteProcess(cmd=cmd, cwd=str(repo), name="plan_node", output="screen", sigterm_timeout="5",
                           sigkill_timeout="5")]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("planner", default_value="true", description="경로 계획 노드를 띄움"),
        DeclareLaunchArgument("planner_ik", default_value="lula",
                              description="lula (Isaac Sim 의 Lula IK, Isaac Sim 파이썬) | auto | numeric (이 셸의 파이썬, 수치 IK)"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (비우면 이 파일 위치 · NUCLEAR_REPO 에서 찾음)"),
        OpaqueFunction(function=_planner),
    ])
