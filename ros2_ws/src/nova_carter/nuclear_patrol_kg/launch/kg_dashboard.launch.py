"""1-B 통합 실행 런치 (`nuclear_fleet_nav` 를 수정하지 않고 reasoner + 대시보드 + 선택 순찰을 함께 실행).

사용 예:
  ros2 launch nuclear_patrol_kg kg_dashboard.launch.py
  ros2 launch nuclear_patrol_kg kg_dashboard.launch.py patrol:=true auto_start:=true start_db_node:=true
  ros2 launch nuclear_patrol_kg kg_dashboard.launch.py db_path:=/path/to/drums.db log_dir:=/path/to/logs
"""

from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _repo_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate
    return Path.cwd()


def generate_launch_description() -> LaunchDescription:
    repo = _repo_root()
    default_logs = str(repo / "logs")
    default_db = str(Path.cwd() / "drums.db")

    log_dir = LaunchConfiguration("log_dir")
    db_path = LaunchConfiguration("db_path")
    auto_wiki = LaunchConfiguration("auto_wiki")
    wiki_use_llm = LaunchConfiguration("wiki_use_llm")
    dashboard = LaunchConfiguration("dashboard")
    start_db_node = LaunchConfiguration("start_db_node")
    host = LaunchConfiguration("host")
    port = LaunchConfiguration("port")
    patrol = LaunchConfiguration("patrol")
    auto_start = LaunchConfiguration("auto_start")
    telemetry_mode = LaunchConfiguration("telemetry_mode")
    anomaly_rate = LaunchConfiguration("anomaly_rate")
    alarm_prob = LaunchConfiguration("alarm_prob")
    episode_prob = LaunchConfiguration("episode_prob")
    miss_prob = LaunchConfiguration("miss_prob")

    actions = [
        DeclareLaunchArgument("log_dir", default_value=default_logs, description="순찰 로그 폴더"),
        DeclareLaunchArgument("db_path", default_value=default_db, description="drums.db 경로"),
        DeclareLaunchArgument("auto_wiki", default_value="true", description="순찰 완료 시 위키 자동 갱신"),
        DeclareLaunchArgument("wiki_use_llm", default_value="false", description="자동 위키에 LLM 사용 여부"),
        DeclareLaunchArgument("dashboard", default_value="true", description="nuclear_dashboard 함께 실행"),
        DeclareLaunchArgument("start_db_node", default_value="false", description="drum_db_node 함께 실행 (반입과 동시면 false)"),
        DeclareLaunchArgument("host", default_value="0.0.0.0"),
        DeclareLaunchArgument("port", default_value="2000"),
        DeclareLaunchArgument("patrol", default_value="false", description="nuclear_fleet_nav patrol.launch.py 함께 실행"),
        DeclareLaunchArgument("auto_start", default_value="true", description="patrol:=true 일 때 자동 순찰 시작"),
        DeclareLaunchArgument("telemetry_mode", default_value="hybrid", description="전 공정 텔레메트리 주입 모드 (hybrid|random|off)"),
        DeclareLaunchArgument("anomaly_rate", default_value="0.10", description="random 모드 고장 드럼 비율 (0~1)"),
        DeclareLaunchArgument("episode_prob", default_value="0.0", description="random 모드: 장비 열화 구간 시작 확률(드럼당·장비당, 0 = 드럼마다 독립). 장비 상태 전파 시험용"),
        DeclareLaunchArgument("miss_prob", default_value="0.0", description="random 모드(episode_prob > 0): 측정 기록이 빠질 확률"),
        DeclareLaunchArgument("alarm_prob", default_value="0.0", description="random 모드 고장 드럼을 고정 센서가 감지해 역추적을 시작시킬 확률 (0 = 알람 없음)"),
        Node(
            package="nuclear_patrol_kg",
            executable="telemetry_collector",
            name="telemetry_collector",
            namespace="patrol",
            output="screen",
            parameters=[
                {
                    "log_dir": log_dir,
                    "injection_mode": ParameterValue(telemetry_mode, value_type=str),  # off 가 YAML 불리언(False)으로 읽히지 않게
                    "anomaly_rate": anomaly_rate,
                    "alarm_prob": alarm_prob,
                    "drums_db": ParameterValue(db_path, value_type=str),
                    "episode_prob": episode_prob,
                    "miss_prob": miss_prob,
                }
            ],
        ),
        Node(
            package="nuclear_patrol_kg",
            executable="reasoner",
            name="reasoner",
            namespace="patrol",
            output="screen",
            parameters=[
                {
                    "log_dir": log_dir,
                    "db_path": db_path,
                    "auto_wiki": auto_wiki,
                    "wiki_use_llm": wiki_use_llm,
                }
            ],
        ),
    ]

    try:
        dash_share = Path(get_package_share_directory("nuclear_dashboard"))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(dash_share / "launch" / "dashboard.launch.py")),
                launch_arguments={
                    "db_path": db_path,
                    "patrol_log_dir": log_dir,
                    "start_db_node": start_db_node,
                    "host": host,
                    "port": port,
                }.items(),
                condition=IfCondition(dashboard),
            )
        )
    except PackageNotFoundError:
        actions.append(
            LogInfo(
                msg="nuclear_dashboard 패키지가 없어 대시보드는 띄우지 않습니다",
                condition=IfCondition(dashboard),
            )
        )

    try:
        nav_share = Path(get_package_share_directory("nuclear_fleet_nav"))
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav_share / "launch" / "patrol.launch.py")),
                launch_arguments={
                    "auto_start": auto_start,
                    "log_dir": log_dir,
                }.items(),
                condition=IfCondition(patrol),
            )
        )
    except PackageNotFoundError:
        actions.append(
            LogInfo(
                msg="nuclear_fleet_nav 패키지가 없어 순찰 노드는 띄우지 않습니다",
                condition=IfCondition(patrol),
            )
        )

    return LaunchDescription(actions)
