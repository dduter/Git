"""반입 라인 전체를 nuclear_manager 쪽에서 한 번에 띄웁니다: manager 와 그 아래 넷 (컨베이어 · 웹 · AMR · 지게차).

    ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py                    ROS 2 노드 전부 (Isaac Sim 은 따로)
    ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false                 cam1 · entrance 는 도커 (docker/run.sh) 에서
    ros2 launch nuclear_manager bringup.launch.py sim:=true                           Isaac Sim (intake_line.sh --control ros) 도 함께
    ros2 launch nuclear_manager bringup.launch.py auto_start:=false                   투입은 /intake/manager/start 로
    ros2 launch nuclear_manager bringup.launch.py monitor_web_host:=0.0.0.0           검사 모니터 화면을 다른 PC 에서 보기
    ros2 launch nuclear_manager bringup.launch.py --show-args                         인자 전부

  nuclear_manager_node   중앙 관리 · 시설 비상정지 · SCADA 대시보드 http://127.0.0.1:8090 (manager_dashboard:=false 로 끔)
  ├ 컨베이어              conveyor · cam1 · entrance · cam2 · arm1 · arm2 · arm3, 경로 계획 plan_node
  ├ 웹                    웹 브리지 monitor_bridge + 검사 모니터 화면 http://127.0.0.1:47615 (monitor_web:=false 로 화면만 끔)
  ├ AMR                   순찰 Nova Carter: Nav2 + /patrol/{manager, navigator, inspector} (patrol:=false 로 끔)
  └ 지게차                Forklift C 주행 forklift_node (forklift:=false 로 끔)

노드 구성은 nuclear_intake 의 intake_all.launch.py (-> intake.launch.py) 한 곳에만 있고, 이 파일은 그것을 감싸기만 합니다.
그 인자는 모두 같은 이름으로 넘어갑니다. 다른 점은 sim 의 기본값 하나입니다 (false: Isaac Sim 은 다른 PC · 다른 셸에서).
domain (기본 129) 은 ROS_DOMAIN_ID 로 들어갑니다. nuclear_intake 를 빌드하지 않았으면 manager 만 띄우고 알립니다.
"""
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim = DeclareLaunchArgument("sim", default_value="false",
                                description="Isaac Sim (isaacsim/scene/conveyor_diverter/intake_line.sh --control ros) 도 함께 띄움")
    try:
        intake = Path(get_package_share_directory("nuclear_intake")) / "launch" / "intake_all.launch.py"
    except PackageNotFoundError:
        manager = Path(get_package_share_directory("nuclear_manager")) / "launch" / "manager.launch.py"
        return LaunchDescription([
            sim,
            LogInfo(msg="nuclear_intake 가 없어 nuclear_manager 만 띄웁니다. 컨베이어 · 웹 · AMR · 지게차를 함께 띄우려면 "
                        "colcon build 로 nuclear_intake (와 nuclear_intake_monitor_bridge · nuclear_fleet_nav) 를 빌드하세요"),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(manager))),
        ])
    return LaunchDescription([
        sim,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(intake)),
                                 launch_arguments={"sim": LaunchConfiguration("sim")}.items()),
    ])
