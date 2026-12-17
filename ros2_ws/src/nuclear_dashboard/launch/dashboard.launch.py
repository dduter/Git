"""드럼 DB 노드(`db_node`)와 Flask 웹 대시보드(`web_server`) 통합 실행 런치."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _repo_logs() -> Path:
    """순찰 inspector 가 점검 기록을 쓰는 저장소 루트의 logs/ (inspector 의 log_dir 기본값과 같은 곳).
    --symlink-install 이면 이 파일이 소스 트리로 풀려 저장소 루트를 찾고, 못 찾으면 launch 한 폴더의 logs/."""
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate / "logs"
    return Path.cwd() / "logs"


def generate_launch_description() -> LaunchDescription:
    db_path = LaunchConfiguration("db_path")
    storage_csv = LaunchConfiguration("storage_csv")
    clear_on_start = LaunchConfiguration("clear_on_start")
    patrol_log_dir = LaunchConfiguration("patrol_log_dir")
    host = LaunchConfiguration("host")
    port = LaunchConfiguration("port")
    start_db_node = LaunchConfiguration("start_db_node")

    default_csv = str(Path(__file__).resolve().parents[1] / "config" / "patrol_demo_storage_drums.csv")

    return LaunchDescription(
        [
            DeclareLaunchArgument("db_path", default_value=str(Path.cwd() / "drums.db")),
            DeclareLaunchArgument("storage_csv", default_value=default_csv),
            DeclareLaunchArgument("clear_on_start", default_value="true"),
            DeclareLaunchArgument("patrol_log_dir", default_value=str(_repo_logs()),
                                  description="순찰 점검 기록 폴더 (snapshots/pallet_inspection/inspections.jsonl 이 있는 곳)"),
            DeclareLaunchArgument("host", default_value="0.0.0.0"),
            DeclareLaunchArgument("port", default_value="5000"),
            DeclareLaunchArgument(
                "start_db_node",
                default_value="true",
                description="drums.db가 schema.sql로 초기화된 경우 DB 노드도 함께 실행 (false면 웹 서버만 실행)",
            ),
            Node(
                package="nuclear_dashboard",
                executable="db_node",
                name="drum_db_node",
                output="screen",
                condition=IfCondition(start_db_node),
                parameters=[
                    {
                        "db_path": db_path,
                        "storage_csv": storage_csv,
                        "clear_on_start": clear_on_start,
                    }
                ],
            ),
            Node(
                package="nuclear_dashboard",
                executable="web_server",
                name="drum_dashboard_web",
                output="screen",
                arguments=[
                    "--db",
                    db_path,
                    "--patrol-log-dir",
                    patrol_log_dir,
                    "--host",
                    host,
                    "--port",
                    port,
                ],
            ),
        ]
    )
