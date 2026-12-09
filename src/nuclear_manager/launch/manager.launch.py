"""Launch file for NuclearManagerNode (Central Control, Industrial Safety & SCADA Web Dashboard)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_orchestrate = LaunchConfiguration("auto_orchestrate")
    enable_dashboard = LaunchConfiguration("enable_dashboard")
    dashboard_port = LaunchConfiguration("dashboard_port")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("auto_orchestrate", default_value="true"),
            DeclareLaunchArgument("enable_dashboard", default_value="true"),
            DeclareLaunchArgument("dashboard_port", default_value="8090"),
            Node(
                package="nuclear_manager",
                executable="manager_node",
                name="nuclear_manager_node",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "auto_orchestrate": auto_orchestrate,
                        "enable_dashboard": enable_dashboard,
                        "dashboard_port": dashboard_port,
                    }
                ],
            ),
        ]
    )
