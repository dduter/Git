"""Launch file for NuclearManagerNode (Central Control, Industrial Safety & SCADA Web Dashboard).

반입 라인 (intake_line.sh --control ros) 의 컨베이어 · 웹 브리지 · Forklift C 임무도 이 노드가 맡습니다 (intake_link.py).
반입 라인 노드와 함께 띄울 때는 nuclear_intake 의 intake.launch.py 가 이 파일을 포함합니다.
    ros2 launch nuclear_manager manager.launch.py                                  시설 관리 + 반입 라인 연결
    ros2 launch nuclear_manager manager.launch.py intake_auto_start:=false intake_count:=5
    ros2 launch nuclear_manager manager.launch.py intake_link:=false               시설 실행기 (sim_runner.py) 만
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    auto_orchestrate = LaunchConfiguration("auto_orchestrate")
    restore_state = LaunchConfiguration("restore_state")
    enable_dashboard = LaunchConfiguration("enable_dashboard")
    dashboard_host = LaunchConfiguration("dashboard_host")
    dashboard_port = LaunchConfiguration("dashboard_port")
    camera_topic = LaunchConfiguration("camera_topic")
    drum_db_path = LaunchConfiguration("drum_db_path")
    intake = {name: LaunchConfiguration(name)
              for name in ("intake_link", "intake_auto_start", "intake_interval_s", "intake_count")}

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("auto_orchestrate", default_value="true"),
            DeclareLaunchArgument("restore_state", default_value="false"),
            DeclareLaunchArgument("enable_dashboard", default_value="true"),
            DeclareLaunchArgument("dashboard_host", default_value="0.0.0.0"),
            DeclareLaunchArgument("dashboard_port", default_value="8090"),
            DeclareLaunchArgument("camera_topic", default_value="/nova_carter/front_stereo_camera/left/image_raw"),
            DeclareLaunchArgument("drum_db_path", default_value="",
                                  description="드럼 DB (drums.db). 주면 '드럼 DB 현황' 에 사전 적재분 + 실시간 반입분을 표시"),
            DeclareLaunchArgument("intake_link", default_value="true",
                                  description="반입 라인 (컨베이어 /intake/manager/* · 웹 브리지 /manager/monitor/* · Forklift C 임무) 을 잇기"),
            DeclareLaunchArgument("intake_auto_start", default_value="true", description="반입 라인: 뜨자마자 투입 시작"),
            DeclareLaunchArgument("intake_interval_s", default_value="0.0", description="반입 라인 투입 간격 (0 = Isaac Sim 설정)"),
            DeclareLaunchArgument("intake_count", default_value="-1",
                                  description="반입 라인 투입 개수 (-1 = Isaac Sim 설정, 0 = 계속)"),
            Node(
                package="nuclear_manager",
                executable="manager_node",
                name="nuclear_manager_node",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "auto_orchestrate": auto_orchestrate,
                        "restore_state": restore_state,
                        "enable_dashboard": enable_dashboard,
                        "dashboard_host": dashboard_host,
                        "dashboard_port": dashboard_port,
                        "camera_topic": camera_topic,
                        "drum_db_path": drum_db_path,
                        **intake,
                    }
                ],
            ),
        ]
    )
