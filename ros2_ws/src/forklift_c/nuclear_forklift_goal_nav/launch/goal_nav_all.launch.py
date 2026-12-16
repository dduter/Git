"""Forklift C 목적지 주행 한 번에: Isaac Sim (isaacsim/forklift_c/goal_nav/goal_nav.sh --ros) + 액션 노드 goal_nav.

    ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py
    ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py cpu:=true                 Isaac Sim 없이 기구학 모델로
    ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py sim_args:="--headless --controller lqi"
    ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py sim:=false                노드만 (Isaac Sim 은 다른 셸에서)
그다음 다른 셸에서 (같은 ROS_DOMAIN_ID):
    ros2 run nuclear_forklift_goal_nav send_goal load_a

ROS_DOMAIN_ID 는 domain 인자 (기본 129) 로 Isaac Sim 과 노드에 같게 넣습니다. Isaac Sim 쪽 스크립트는 저장소의
isaacsim/forklift_c/goal_nav/goal_nav.sh 입니다: 이 파일에서 위로 올라가며 찾고 (colcon build 를 저장소 안에서 한 경우),
못 찾으면 repo:=<저장소 경로> 또는 환경 변수 NUCLEAR_REPO 로 알려 줍니다.
goal_nav.sh 가 ROS 2 셸의 PYTHONPATH · AMENT_PREFIX_PATH 를 지우고 Isaac Sim 의 jazzy 라이브러리로 띄웁니다 (cpu:=true 면 이 셸의 python3).
Isaac Sim 창을 닫으면 전체가 멈춥니다.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIM_SCRIPT = Path("isaacsim") / "forklift_c" / "goal_nav" / "goal_nav.sh"


def find_repo(given: str = "") -> Path:
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / SIM_SCRIPT).is_file():
            return Path(candidate).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / SIM_SCRIPT).is_file():
            return parent
    raise RuntimeError(f"{SIM_SCRIPT} 를 찾지 못했습니다. repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 주세요")


def _on(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ("true", "1", "yes", "on")


def _sim(context):
    if not _on(context, "sim"):
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    domain = LaunchConfiguration("domain").perform(context)
    args = LaunchConfiguration("sim_args").perform(context).split()
    cmd = ["bash", str(repo / SIM_SCRIPT), "--ros", "--ros-domain", domain, *(["--cpu"] if _on(context, "cpu") else []), *args]
    sim = ExecuteProcess(cmd=cmd, cwd=str(repo), name="forklift_c_sim", output="screen", sigterm_timeout="20",
                         sigkill_timeout="10")
    return [sim, RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[
        EmitEvent(event=Shutdown(reason="Isaac Sim (goal_nav.sh) 이 끝났습니다"))]))]


def generate_launch_description():
    nodes = Path(get_package_share_directory("nuclear_forklift_goal_nav")) / "launch" / "goal_nav.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true", description="Isaac Sim (goal_nav.sh --ros) 을 함께 띄움"),
        DeclareLaunchArgument("cpu", default_value="false", description="Isaac Sim 대신 기구학 모델 (goal_nav.sh --cpu --ros)"),
        DeclareLaunchArgument("sim_args", default_value="",
                              description="goal_nav.sh 에 넘길 옵션 (예: \"--headless --goals load_a home\")"),
        DeclareLaunchArgument("domain", default_value="129", description="ROS_DOMAIN_ID (Isaac Sim 과 노드 모두)"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (비우면 이 파일 위치 · NUCLEAR_REPO 에서 찾음)"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain")),
        OpaqueFunction(function=_sim),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nodes))),
    ])
