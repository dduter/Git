"""ARM #3 볼트 체결 노드 (arm3) 를 /intake 네임스페이스에 띄웁니다. Isaac Sim 은 intake_line.sh --control ros (또는 line,bolts).

    ROS_DOMAIN_ID=129 ros2 launch nuclear_bolt_fastening bolt_fastening.launch.py
    ROS_DOMAIN_ID=129 ros2 launch nuclear_bolt_fastening bolt_fastening.launch.py standalone:=true      conveyor 노드 없이

반입 라인 전체 (nuclear_intake 의 intake.launch.py · intake_all.launch.py) 는 이 패키지가 있으면 이 launch 를 함께 띄웁니다.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = str(Path(get_package_share_directory("nuclear_bolt_fastening")) / "config" / "bolt_fastening.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("standalone", default_value="false",
                              description="conveyor 노드 없이 at_seal_stop 으로 스스로 시작"),
        Node(package="nuclear_bolt_fastening", executable="arm3", name="arm3", namespace="intake", output="screen",
             parameters=[params, {"standalone": ParameterValue(LaunchConfiguration("standalone"), value_type=bool)}]),
    ])
