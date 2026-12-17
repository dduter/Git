"""반입 라인 ROS 2 제어 노드를 /intake 네임스페이스에 띄웁니다 (Isaac Sim 은 따로). 맨 위는 중앙 nuclear_manager 입니다.

  nuclear_manager_node     중앙 관리 (패키지 nuclear_manager 의 manager.launch.py). 반입 라인에 물린 것 넷:
  │                        컨베이어 (운전 · 멈춤 · 비상 정지 · 투입 정책, 서비스 /intake/manager/start · stop · estop · reset),
  │                        웹 브리지 (모니터로 갈 것을 모두 /manager/monitor/* 로 넘김), AMR (/patrol/manager/*),
  │                        지게차 (Isaac Sim 의 교체 · 보충 요청 -> 저장 칸을 골라 임무). 시설 비상정지는 넷 모두에 걸림
  ├ conveyor               빔 -> 벨트 · 분기 암 · 게이트 경로, 터널 · 오버팩 레인, 작업 배분
  │ ├ cam1 · entrance      게이트 앞 검사 카메라: 영상 토픽을 받아 외형 모델 · 라벨 판독기를 직접 돌림 (gate_cameras.launch.py.
  │ │                      torch · GPU 가 필요해 보통 도커에서 띄우고 여기서는 gate_cameras:=false)
  │ ├ cam2                 픽업 지점 위 깊이 카메라 (드럼 윗면 원 맞추기)
  │ ├ arm1                 ARM #1 팔레타이저 (IntakeArmTask 액션)
  │ ├ arm2                 ARM #2 오버팩 (IntakeArmTask 액션)
  │ └ arm3                 ARM #3 볼트 체결 (패키지 nuclear_bolt_fastening 이 있으면 그 launch 를 함께 띄움)
  ├ monitor_bridge         웹 브리지 (검사 모니터 브리지): manager 가 넘긴 /manager/monitor/* 를 검사 모니터(isaacsim/scene/monitoring)로
  │                        (패키지 nuclear_intake_monitor_bridge 가 있으면 그 launch 를 함께 띄움, monitor_bridge:=false 로 끔).
  │                        검사 모니터 웹 화면 (monitor_server.py, http://127.0.0.1:47615) 도 함께 (monitor_web:=false 로 끔)
  ├ patrol                 AMR 순찰 Nova Carter: Nav2 · 순찰 관리 · 판정 (nuclear_fleet_nav patrol.launch.py, /patrol 아래.
  │                        patrol:=false 로 끔. Isaac Sim 이 --patrol ros 일 때 씀)
  └ forklift_node          Forklift C 주행 노드: manager 가 정한 임무 실행 · Hybrid A* · MPC · 다른 로봇 양보 (forklift.launch.py.
                           forklift:=false 로 끔)
  drum_db_node · drum_dashboard_web   드럼 DB (nuclear_dashboard): 반입 판정 · 오버팩 · 팔레트를 drums.db 에 기록하고 웹 (:5000) 으로 보여 줌.
                           뜨면 씬에 미리 놓인 보관소 적재분을 채움 (drum_db:=false 로 끔)
  plan_node                경로 계획 노드 (manager 와 따로): ARM #1 · ARM #2 궤적 계획 (planner.launch.py, Isaac Sim 의 Lula IK.
                           planner:=false 로 끔, Isaac Sim 이 없는 PC 면 planner_ik:=numeric)

Isaac Sim 쪽은 intake_line.sh --control ros 로 따로 띄웁니다. 둘을 함께 띄우려면 intake_all.launch.py.
ROS_DOMAIN_ID 를 Isaac Sim 과 같게 (기본 129) 합니다.
    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py
    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py auto_start:=false count:=5
    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py manager:=false     nuclear_manager 를 따로 띄울 때
Isaac Sim 이 ROS 2 에 넘기지 않은 부분(--control line 등)의 노드는 layout 을 보고 아무것도 하지 않습니다.
"""
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _manager():
    """중앙 nuclear_manager (ros2_ws/src/nuclear_manager manager.launch.py). 반입 라인 연결 (intake_link) 을 켜서 띄웁니다.
    빌드하지 않았으면 알립니다: manager 가 없으면 conveyor 가 운전 모드를 받지 못해 투입이 시작되지 않습니다."""
    condition = IfCondition(LaunchConfiguration("manager"))
    try:
        share = Path(get_package_share_directory("nuclear_manager"))
    except PackageNotFoundError:
        return LogInfo(msg="nuclear_manager 가 없어 manager 를 띄우지 않습니다 (colcon build --packages-select nuclear_manager). "
                           "manager 가 없으면 반입 라인이 운전 모드를 받지 못해 투입하지 않고, 지게차 임무도 정해지지 않습니다",
                       condition=condition)
    args = {"intake_link": "true", "intake_auto_start": LaunchConfiguration("auto_start"),
            "intake_interval_s": LaunchConfiguration("interval_s"), "intake_count": LaunchConfiguration("count"),
            "enable_dashboard": LaunchConfiguration("manager_dashboard"),
            "dashboard_host": LaunchConfiguration("manager_dashboard_host"),
            "startup_estop_latch": LaunchConfiguration("manager_startup_latch")}
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "manager.launch.py")),
                                    launch_arguments=args.items(), condition=condition)


def _bolts():
    """ARM #3 볼트 체결 노드 (ros2_ws/src/doosan_p3020/nuclear_bolt_fastening). 빌드하지 않았으면 알리고 건너뜁니다."""
    condition = IfCondition(LaunchConfiguration("bolts"))
    try:
        share = Path(get_package_share_directory("nuclear_bolt_fastening"))
    except PackageNotFoundError:
        return LogInfo(msg="nuclear_bolt_fastening 이 없어 arm3 노드를 띄우지 않습니다 (colcon build --packages-select "
                           "nuclear_bolt_fastening)", condition=condition)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "bolt_fastening.launch.py")),
                                    condition=condition)


def _monitor_bridge():
    """검사 모니터 브리지 노드 (ros2_ws/src/nuclear_intake_monitor_bridge). 빌드하지 않았으면 알리고 건너뜁니다."""
    condition = IfCondition(LaunchConfiguration("monitor_bridge"))
    try:
        share = Path(get_package_share_directory("nuclear_intake_monitor_bridge"))
    except PackageNotFoundError:
        return LogInfo(msg="nuclear_intake_monitor_bridge 가 없어 검사 모니터 브리지를 띄우지 않습니다 (colcon build "
                           "--packages-select nuclear_intake_monitor_bridge). ROS 2 제어에서는 모니터에 검사 결과가 보이지 않습니다",
                       condition=condition)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "monitor_bridge.launch.py")),
                                    launch_arguments={name: LaunchConfiguration(name)
                                                      for name in ("monitor_web", "monitor_web_host", "repo")}.items(),
                                    condition=condition)


def _drum_db():
    """드럼 DB 노드 + 웹 대시보드 (ros2_ws/src/nuclear_dashboard dashboard.launch.py). 뜨면 drums.db 를 비우고 씬에 미리 놓인
    보관소 적재분 (A1 · A2 · B1 팔레트 드럼 20 개, Q2 오버팩 2 개) 을 채운 뒤 반입 라인 기록을 이어 씀. 빌드하지 않았으면 알리고 건너뜁니다."""
    condition = IfCondition(LaunchConfiguration("drum_db"))
    try:
        share = Path(get_package_share_directory("nuclear_dashboard"))
    except PackageNotFoundError:
        return LogInfo(msg="nuclear_dashboard 가 없어 드럼 DB 를 띄우지 않습니다 (colcon build --packages-select nuclear_dashboard "
                           "nuclear_patrol_kg)", condition=condition)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "dashboard.launch.py")),
                                    launch_arguments={"db_path": LaunchConfiguration("drum_db_path"),
                                                      "host": LaunchConfiguration("drum_db_host"),
                                                      "port": LaunchConfiguration("drum_db_port")}.items(),
                                    condition=condition)


def _patrol():
    """순찰 Nova Carter 노드 (nuclear_fleet_nav patrol.launch.py). 빌드하지 않았으면 알리고 건너뜁니다."""
    condition = IfCondition(LaunchConfiguration("patrol"))
    try:
        share = Path(get_package_share_directory("nuclear_fleet_nav"))
    except PackageNotFoundError:
        return LogInfo(msg="nuclear_fleet_nav 가 없어 순찰 노드를 띄우지 않습니다 (colcon build --packages-select nuclear_fleet_nav)",
                       condition=condition)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "patrol.launch.py")),
                                    launch_arguments={"auto_start": LaunchConfiguration("patrol_auto_start"),
                                                      "use_rviz": "false"}.items(),
                                    condition=condition)


def _both(a: str, b: str) -> IfCondition:
    """두 launch 인자가 모두 참일 때."""
    from launch.substitutions import PythonExpression

    truthy = "('true', '1', 'yes', 'on')"
    return IfCondition(PythonExpression(["'", LaunchConfiguration(a), f"'.lower() in {truthy} and '",
                                         LaunchConfiguration(b), f"'.lower() in {truthy}"]))


def generate_launch_description():
    share = Path(get_package_share_directory("nuclear_intake"))
    params = str(share / "config" / "intake.yaml")

    def node(executable, name, extra=(), condition=None):
        return Node(package="nuclear_intake", executable=executable, name=name, namespace="intake", output="screen",
                    parameters=[params, *extra], condition=condition)

    cameras = IfCondition(LaunchConfiguration("cameras"))
    arms = IfCondition(LaunchConfiguration("arms"))
    return LaunchDescription([
        DeclareLaunchArgument("auto_start", default_value="true", description="뜨자마자 투입 시작"),
        DeclareLaunchArgument("interval_s", default_value="0.0", description="투입 간격 (0 = Isaac Sim 설정)"),
        DeclareLaunchArgument("count", default_value="-1", description="투입 개수 (-1 = Isaac Sim 설정, 0 = 계속)"),
        DeclareLaunchArgument("manager", default_value="true",
                              description="중앙 nuclear_manager (컨베이어 · 웹 브리지 · AMR · 지게차 관리) 를 띄움. 따로 띄우면 false"),
        DeclareLaunchArgument("manager_startup_latch", default_value="false",
                              description="nuclear_manager 를 시설 비상정지로 시작 (운전원 리셋 /manager/reset_all 전까지 라인 · 순찰이 "
                                          "서 있음). 기본 false: 리셋하지 않은 정지가 남았을 때만"),
        DeclareLaunchArgument("manager_dashboard_host", default_value="0.0.0.0",
                              description="관제 HTTP 주소 (기본 LAN 접속, 로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("manager_dashboard", default_value="true",
                              description="nuclear_manager 의 SCADA 웹 대시보드 (http://127.0.0.1:8090)"),
        DeclareLaunchArgument("cameras", default_value="true", description="카메라 노드 (cam1 · entrance · cam2) 를 띄움"),
        DeclareLaunchArgument("gate_cameras", default_value="true",
                              description="게이트 카메라 노드 (cam1 · entrance, 모델 · GPU) 를 여기서 띄움. 도커에서 따로 띄우면 false"),
        DeclareLaunchArgument("weights_dir", default_value="", description="게이트 카메라의 기준 폴더 models/weights (비우면 저장소 안)"),
        DeclareLaunchArgument("label_textures", default_value="", description="라벨 기준 그림 폴더 (비우면 저장소 안)"),
        DeclareLaunchArgument("arms", default_value="true", description="ARM 노드 (arm1 · arm2) 를 띄움"),
        DeclareLaunchArgument("bolts", default_value="true", description="ARM #3 볼트 체결 노드 (arm3) 를 띄움"),
        DeclareLaunchArgument("monitor_bridge", default_value="true",
                              description="웹 브리지 (monitor_bridge) 를 띄움: manager 가 넘긴 판정 · 이벤트를 검사 모니터로"),
        DeclareLaunchArgument("monitor_web", default_value="true",
                              description="검사 모니터 웹 화면 (monitor_server.py, http://127.0.0.1:47615) 도 띄움. 이미 떠 있으면 그것을 씀"),
        DeclareLaunchArgument("monitor_web_host", default_value="0.0.0.0",
                              description="검사 모니터 HTTP 주소 (기본 0.0.0.0: LAN 접속, 로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("planner", default_value="true", description="경로 계획 노드 (plan_node) 를 띄움"),
        DeclareLaunchArgument("planner_ik", default_value="lula",
                              description="경로 계획 노드의 IK: lula (Isaac Sim 의 Lula) | auto | numeric (Isaac Sim 없이)"),
        DeclareLaunchArgument("forklift", default_value="true", description="Forklift C 주행 노드 (forklift_node) 를 띄움"),
        DeclareLaunchArgument("forklift_controller", default_value="", description="Forklift C 경로 추종 제어기 (비우면 mpc)"),
        DeclareLaunchArgument("patrol", default_value="true", description="순찰 Nova Carter 노드 (Nav2 · 순찰 관리) 를 띄움"),
        DeclareLaunchArgument("patrol_auto_start", default_value="true", description="순찰을 뜨자마자 시작"),
        DeclareLaunchArgument("drum_db", default_value="true",
                              description="드럼 DB 노드 + 웹 대시보드 (nuclear_dashboard, drums.db, http://127.0.0.1:5000. 웹은 Flask 필요)"),
        DeclareLaunchArgument("drum_db_path", default_value=str(Path.cwd() / "drums.db"), description="드럼 DB 파일 (기본: launch 한 폴더)"),
        DeclareLaunchArgument("drum_db_host", default_value="0.0.0.0", description="드럼 DB 웹 주소 (로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("drum_db_port", default_value="5000", description="드럼 DB 웹 포트"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (경로 계획 · 주행 노드를 찾을 때. 비우면 이 파일 위치에서)"),
        _manager(),
        node("conveyor", "conveyor"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "gate_cameras.launch.py")),
                                 launch_arguments={name: LaunchConfiguration(name)
                                                   for name in ("weights_dir", "label_textures")}.items(),
                                 condition=_both("cameras", "gate_cameras")),
        node("camera", "cam2", condition=cameras),
        node("arm1", "arm1", condition=arms),
        node("arm2", "arm2", condition=arms),
        _bolts(),
        _monitor_bridge(),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "planner.launch.py")),
                                 launch_arguments={name: LaunchConfiguration(name)
                                                   for name in ("planner", "planner_ik", "repo")}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / "launch" / "forklift.launch.py")),
                                 launch_arguments={name: LaunchConfiguration(name)
                                                   for name in ("forklift", "forklift_controller", "repo")}.items()),
        _patrol(),
        _drum_db(),
    ])
