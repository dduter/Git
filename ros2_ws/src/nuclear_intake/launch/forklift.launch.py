"""반입 라인 Forklift C 주행 노드 (팔레트 교체 임무 · 목적지 계획 · 경로 추종 · 다른 로봇 양보) 를 띄웁니다.

    ros2 launch nuclear_intake forklift.launch.py
    ros2 launch nuclear_intake forklift.launch.py forklift_controller:=lqi

노드는 저장소의 isaacsim/scene/conveyor_diverter/forklift_node.py 입니다 (Hybrid A* · MPC 가 isaacsim/ 쪽 순수 파이썬 코드라
저장소에 둠). 이 launch 는 그 스크립트를 이 셸의 ROS 2 파이썬으로 띄우기만 하고 import 하지 않습니다 (numpy · scipy · PyYAML 필요).
Isaac Sim 과 토픽 <namespace>/forklift/* 로만 이야기하므로 다른 PC 에서 띄워도 됩니다 (ROS_DOMAIN_ID 를 같게, 저장소는 같은 판으로).
intake.launch.py · intake_all.launch.py 가 forklift:=true (기본) 면 이 파일을 함께 띄웁니다. Isaac Sim 이 --control 에 forklift 를
넣지 않았으면 (local 등) 노드는 아무것도 받지 않고 기다립니다.
저장소는 이 파일에서 위로 올라가며 찾고, 못 찾으면 repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 줍니다.
"""
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

NODE = Path("isaacsim") / "scene" / "conveyor_diverter" / "forklift_node.py"


def find_repo(given: str = ""):
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / NODE).is_file():
            return Path(candidate).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / NODE).is_file():
            return parent
    return None


def _forklift(context):
    if LaunchConfiguration("forklift").perform(context).lower() not in ("true", "1", "yes", "on"):
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    if repo is None:
        return [LogInfo(msg=f"{NODE} 를 찾지 못해 Forklift C 주행 노드를 띄우지 않습니다 (repo:=<저장소 경로>). "
                            "Isaac Sim 이 --control 에 forklift 를 넣었으면 지게차가 서 있습니다")]
    cmd = [sys.executable, str(repo / NODE)]
    controller = LaunchConfiguration("forklift_controller").perform(context).strip()
    if controller:
        cmd += ["--controller", controller]
    return [ExecuteProcess(cmd=cmd, cwd=str(repo), name="forklift_node", output="screen", sigterm_timeout="5",
                           sigkill_timeout="5", additional_env={"PYTHONUNBUFFERED": "1"})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("forklift", default_value="true", description="Forklift C 주행 노드를 띄움"),
        DeclareLaunchArgument("forklift_controller", default_value="",
                              description="경로 추종 제어기 (비우면 goal_nav 설정의 mpc. lqi · pure_pursuit 등)"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (비우면 이 파일 위치 · NUCLEAR_REPO 에서 찾음)"),
        OpaqueFunction(function=_forklift),
    ])
