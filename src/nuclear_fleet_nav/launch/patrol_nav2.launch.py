"""Launch Nova Carter Patrol Action Server (standalone mock mode, full Nav2 stack, optional RViz2)."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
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
    default_log_dir = str(repo_root / "logs")
    default_map_yaml = str(repo_root / "config" / "maps" / "facility_2lane.yaml")
    default_nav2_params = str(repo_root / "config" / "nav2_patrol.yaml")
    default_rviz_cfg = str(repo_root / "config" / "patrol_rviz.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_mock_nav = LaunchConfiguration("use_mock_nav")
    use_rviz = LaunchConfiguration("use_rviz")
    enable_v2x_avoidance = LaunchConfiguration("enable_v2x_avoidance")
    continuous_patrol = LaunchConfiguration("continuous_patrol")
    bay_dwell_sec = LaunchConfiguration("bay_dwell_sec")
    nav_timeout_sec = LaunchConfiguration("nav_timeout_sec")
    map_yaml = LaunchConfiguration("map")
    nav2_params = LaunchConfiguration("params_file")
    config_dir = LaunchConfiguration("config_dir")
    log_dir = LaunchConfiguration("log_dir")
    rviz_config = LaunchConfiguration("rviz_config")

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
                "log_dir": log_dir,
                "use_mock_nav": use_mock_nav,
                "continuous_patrol": continuous_patrol,
                "bay_dwell_sec": bay_dwell_sec,
                "nav_timeout_sec": nav_timeout_sec,
            }
        ],
    )

    v2x_node = Node(
        package="nuclear_fleet_nav",
        executable="cooperative_avoidance_node",
        name="cooperative_avoidance_node",
        condition=IfCondition(enable_v2x_avoidance),
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "config_dir": config_dir,
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="patrol_rviz2",
        condition=IfCondition(use_rviz),
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[
            ("/tf", "/nova_carter/tf"),
            ("/tf_static", "/nova_carter/tf_static"),
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("use_mock_nav", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("enable_v2x_avoidance", default_value="true"),
            DeclareLaunchArgument("continuous_patrol", default_value="false"),
            DeclareLaunchArgument("bay_dwell_sec", default_value="1.5"),
            DeclareLaunchArgument("nav_timeout_sec", default_value="120.0"),
            DeclareLaunchArgument("config_dir", default_value=default_config_dir),
            DeclareLaunchArgument("log_dir", default_value=default_log_dir),
            DeclareLaunchArgument("map", default_value=default_map_yaml),
            DeclareLaunchArgument("params_file", default_value=default_nav2_params),
            DeclareLaunchArgument("rviz_config", default_value=default_rviz_cfg),
            nav2_launch,
            patrol_node,
            v2x_node,
            rviz_node,
        ]
    )
