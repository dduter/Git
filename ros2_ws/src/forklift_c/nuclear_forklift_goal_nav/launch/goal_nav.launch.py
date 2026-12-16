"""Forklift C 목적지 주행 액션 노드 (goal_nav) 만 띄웁니다. Isaac Sim 은 다른 셸에서 goal_nav.sh --ros (같은 ROS_DOMAIN_ID).

    ROS_DOMAIN_ID=129 ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py
    bash isaacsim/forklift_c/goal_nav/goal_nav.sh --ros                # Isaac Sim (기본 도메인 129)
    bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --ros          # Isaac Sim 없이 기구학 모델로

Isaac Sim 과 함께 한 번에 띄우려면 goal_nav_all.launch.py.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = str(Path(get_package_share_directory("nuclear_forklift_goal_nav")) / "config" / "goal_nav.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=default, description="노드 파라미터 파일"),
        Node(package="nuclear_forklift_goal_nav", executable="goal_nav", name="goal_nav", output="screen",
             parameters=[LaunchConfiguration("params")]),
    ])
