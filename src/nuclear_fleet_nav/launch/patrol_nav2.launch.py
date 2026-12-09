"""Launch Nova Carter Patrol Action Server (standalone mock mode or full Nav2 stack)."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _find_repo_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "facility_zones.yaml").is_file():
            return candidate
    return Path.home() / "rokey_project_b1_pjt3"


def generate_launch_description() -> LaunchDescription:
    repo_root = _find_repo_root()
    default_config_dir = str(repo_root / "config")
    default_map_yaml = str(repo_root / "config" / "maps" / "facility_2lane.yaml")
    default_nav2_params = str(repo_root / "config" / "nav2_patrol.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_mock_nav = LaunchConfiguration("use_mock_nav")
    map_yaml = LaunchConfiguration("map")
    nav2_params = LaunchConfiguration("params_file")
    config_dir = LaunchConfiguration("config_dir")

    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(nav2_bringup_dir) / "launch" / "bringup_launch.py")
        ),
        condition=UnlessCondition(use_mock_nav),
        launch_arguments={
            "namespace": "nova_carter",
            "use_namespace": "true",
            "slam": "False",
            "map": map_yaml,
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
            "autostart": "True",
        }.items(),
    )

    patrol_node = Node(
        package="nuclear_fleet_nav",
        executable="patrol_node",
        name="nova_carter_patrol_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "config_dir": config_dir,
                "use_mock_nav": use_mock_nav,
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_mock_nav", default_value="false"),
            DeclareLaunchArgument("config_dir", default_value=default_config_dir),
            DeclareLaunchArgument("map", default_value=default_map_yaml),
            DeclareLaunchArgument("params_file", default_value=default_nav2_params),
            nav2_launch,
            patrol_node,
        ]
    )
