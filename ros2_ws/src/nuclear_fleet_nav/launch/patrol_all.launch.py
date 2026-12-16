"""Isaac Sim 순찰 실행기(`patrol_sim.sh`) + ROS 2 3노드·Nav2 통합 실행 (`project` 브랜치 `intake_all.launch.py` 대응).

한 줄 실행 예시:
  ros2 launch nuclear_fleet_nav patrol_all.launch.py demo:=true auto_start:=true sim_args:="--cutaway-roof --no-decor"

Isaac Sim 창을 닫거나 `--duration-sec` 이 끝나면 모든 ROS 2 노드가 함께 종료됩니다.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIM_SCRIPT = Path("isaacsim") / "nova_carter" / "patrol_sim.sh"


def find_repo(given: str = "") -> Path:
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / SIM_SCRIPT).is_file():
            return Path(candidate).expanduser().resolve()
    for parent in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (parent / SIM_SCRIPT).is_file():
            return parent
    raise RuntimeError(f"{SIM_SCRIPT} 를 찾지 못했습니다. repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 주세요")


def _launch_sim(context):
    if LaunchConfiguration("sim").perform(context).strip().lower() not in ("true", "1", "yes", "on"):
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    script = repo / SIM_SCRIPT
    control = LaunchConfiguration("control").perform(context).strip() or "ros"
    domain = LaunchConfiguration("domain").perform(context).strip() or "129"
    demo_on = LaunchConfiguration("demo").perform(context).strip().lower() in ("true", "1", "yes", "on")
    zones_file = LaunchConfiguration("facility_zones_file").perform(context).strip()
    extra_args = LaunchConfiguration("sim_args").perform(context).split()

    cmd = ["bash", str(script), "--control", control, "--ros-domain", domain]
    if demo_on and zones_file == "facility_zones.yaml":
        cmd.append("--demo")
    elif zones_file:
        cmd.extend(["--zones-file", zones_file])
    cmd.extend(extra_args)

    sim_proc = ExecuteProcess(
        cmd=cmd,
        cwd=str(repo),
        name="patrol_isaac_sim",
        output="screen",
        sigterm_timeout="20",
        sigkill_timeout="10",
        additional_env={"PATROL_CONTROL": control},
    )
    return [
        sim_proc,
        RegisterEventHandler(
            OnProcessExit(
                target_action=sim_proc,
                on_exit=[EmitEvent(event=Shutdown(reason="Patrol Isaac Sim 이 종료되었습니다"))],
            )
        ),
    ]


def generate_launch_description() -> LaunchDescription:
    try:
        pkg_dir = Path(get_package_share_directory("nuclear_fleet_nav"))
    except Exception:
        pkg_dir = Path(__file__).resolve().parents[1]
    patrol_launch = pkg_dir / "launch" / "patrol.launch.py"
    forwarded = {
        name: LaunchConfiguration(name)
        for name in (
            "demo",
            "use_rviz",
            "auto_start",
            "require_facility_estop",
            "continuous_patrol",
            "default_laps",
            "facility_zones_file",
            "inspector",
        )
    }
    return LaunchDescription(
        [
            DeclareLaunchArgument("sim", default_value="true", description="Isaac Sim(patrol_sim.sh)을 함께 띄움"),
            DeclareLaunchArgument("demo", default_value="false", description="1열 순찰 시연 배치·지도 자동 선택"),
            DeclareLaunchArgument("sim_args", default_value="--cutaway-roof --no-decor", description="patrol_sim.sh 추가 옵션"),
            DeclareLaunchArgument("control", default_value="ros", description="PATROL_CONTROL: ros | local | drive,cam,dose,gates"),
            DeclareLaunchArgument("domain", default_value="129", description="ROS_DOMAIN_ID"),
            DeclareLaunchArgument("repo", default_value="", description="저장소 루트 경로"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("auto_start", default_value="false", description="뜨자마자 순찰 자동 시작"),
            DeclareLaunchArgument("require_facility_estop", default_value="false", description="중앙 매니저와 통합 운용 시 true"),
            DeclareLaunchArgument("continuous_patrol", default_value="false"),
            DeclareLaunchArgument("default_laps", default_value="1"),
            DeclareLaunchArgument("facility_zones_file", default_value="facility_zones.yaml"),
            DeclareLaunchArgument("inspector", default_value="true"),
            SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain")),
            OpaqueFunction(function=_launch_sim),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(patrol_launch)), launch_arguments=forwarded.items()),
        ]
    )
