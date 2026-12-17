"""반입 라인 전체 실행: Isaac Sim (intake_line.sh --control ros) + ROS 2 노드 전부 (intake.launch.py).

    ros2 launch nuclear_intake intake_all.launch.py                        재포장 · 덮개 · ARM #3 볼트 체결 · Forklift C 팔레트 교체 라인
    ros2 launch nuclear_intake intake_all.launch.py sim_args:="--headless --drums 20"
    ros2 launch nuclear_intake intake_all.launch.py control:=line,arm1 count:=5
    ros2 launch nuclear_intake intake_all.launch.py sim:=false            노드만 (Isaac Sim 은 다른 셸에서)
    ros2 launch nuclear_intake intake_all.launch.py monitor_bridge:=false  웹 브리지 · 검사 모니터 화면 없이
    ros2 launch nuclear_intake intake_all.launch.py monitor_web:=false     웹 브리지만 (검사 모니터 화면은 따로 띄울 때)
    ros2 launch nuclear_intake intake_all.launch.py planner:=false         경로 계획 노드 없이 (다른 PC 에서 plan_node.sh 를 띄울 때)
    ros2 launch nuclear_intake intake_all.launch.py forklift:=false        Forklift C 주행 노드 없이 (다른 PC 에서 forklift_node.py 를 띄울 때)
    ros2 launch nuclear_intake intake_all.launch.py patrol:=false sim_args:="--patrol local"   순찰은 Isaac Sim 안에서

ROS_DOMAIN_ID 는 domain 인자(기본 129)로 Isaac Sim 과 노드에 같게 넣습니다. Isaac Sim 쪽 스크립트는 저장소의
isaacsim/scene/conveyor_diverter/intake_line.sh 입니다: 이 파일에서 위로 올라가며 찾고 (colcon build 를 저장소 안에서 한 경우),
못 찾으면 repo:=<저장소 경로> 또는 환경 변수 NUCLEAR_REPO 로 알려 줍니다.
intake_line.sh 가 ROS 2 셸의 PYTHONPATH · AMENT_PREFIX_PATH 를 지우고 Isaac Sim 의 jazzy 라이브러리로 띄웁니다.
Isaac Sim 창을 닫으면 (또는 --headless 재생이 끝나면) 전체가 멈춥니다.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SIM_DIR = Path("isaacsim") / "scene" / "conveyor_diverter"
SIM_SCRIPT = SIM_DIR / "intake_line.sh"


def find_repo(given: str = "") -> Path:
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / SIM_SCRIPT).is_file():
            return Path(candidate).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / SIM_SCRIPT).is_file():
            return parent
    raise RuntimeError(f"{SIM_SCRIPT} 를 찾지 못했습니다. repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 주세요")


def _sim(context):
    if LaunchConfiguration("sim").perform(context).lower() not in ("true", "1", "yes", "on"):
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    script = repo / SIM_SCRIPT
    control = LaunchConfiguration("control").perform(context).strip() or "ros"
    args = LaunchConfiguration("sim_args").perform(context).split()
    domain = LaunchConfiguration("domain").perform(context)
    sim = ExecuteProcess(
        cmd=["bash", str(script), "--control", control, "--ros-domain", domain, *args],
        cwd=str(repo), name="isaac_sim", output="screen", sigterm_timeout="20", sigkill_timeout="10",
        additional_env={"INTAKE_CONTROL": control})
    return [sim, RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[
        EmitEvent(event=Shutdown(reason="Isaac Sim 이 끝났습니다"))]))]


def generate_launch_description():
    nodes = Path(get_package_share_directory("nuclear_intake")) / "launch" / "intake.launch.py"
    passed = {name: LaunchConfiguration(name)
              for name in ("auto_start", "interval_s", "count", "manager", "manager_dashboard", "manager_dashboard_host", "manager_startup_latch", "cameras", "gate_cameras", "weights_dir", "label_textures",
                           "arms", "bolts", "monitor_bridge", "monitor_web", "monitor_web_host", "planner", "planner_ik", "forklift", "forklift_controller", "patrol",
                           "patrol_auto_start", "drum_db", "repo")}
    return LaunchDescription([
        DeclareLaunchArgument("sim", default_value="true", description="Isaac Sim (intake_line.sh) 을 함께 띄움"),
        DeclareLaunchArgument("sim_args", default_value="", description="intake_line.sh 에 넘길 옵션 (예: \"--headless --drums 20\")"),
        DeclareLaunchArgument("control", default_value="ros",
                              description="Isaac Sim 이 ROS 2 에 넘길 부분: ros (전부) | line,cams,arm1,repack,bolts,forklift 중 고른 것 "
                                          "(line 필수). ros 면 순찰도 ROS 2 (Nav2) 로 돕니다"),
        DeclareLaunchArgument("domain", default_value="129", description="ROS_DOMAIN_ID (Isaac Sim 과 노드 모두)"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (비우면 이 파일 위치 · NUCLEAR_REPO 에서 찾음)"),
        DeclareLaunchArgument("auto_start", default_value="true", description="뜨자마자 투입 시작"),
        DeclareLaunchArgument("interval_s", default_value="0.0", description="투입 간격 (0 = Isaac Sim 설정)"),
        DeclareLaunchArgument("count", default_value="-1", description="투입 개수 (-1 = Isaac Sim 설정, 0 = 계속)"),
        DeclareLaunchArgument("manager", default_value="true",
                              description="중앙 nuclear_manager (컨베이어 · 웹 브리지 · AMR · 지게차 관리) 를 띄움"),
        DeclareLaunchArgument("manager_startup_latch", default_value="false",
                              description="nuclear_manager 를 시설 비상정지로 시작 (운전원 리셋 전까지 라인 · 순찰이 서 있음)"),
        DeclareLaunchArgument("manager_dashboard_host", default_value="0.0.0.0",
                              description="관제 HTTP 주소 (기본 LAN 접속, 로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("manager_dashboard", default_value="true",
                              description="nuclear_manager 의 SCADA 웹 대시보드 (http://127.0.0.1:8090)"),
        DeclareLaunchArgument("cameras", default_value="true", description="카메라 노드를 띄움"),
        DeclareLaunchArgument("gate_cameras", default_value="true",
                              description="게이트 카메라 노드 (cam1 · entrance, 모델 · GPU) 를 여기서 띄움. 도커에서 따로 띄우면 false"),
        DeclareLaunchArgument("weights_dir", default_value="", description="게이트 카메라의 기준 폴더 models/weights (비우면 저장소 안)"),
        DeclareLaunchArgument("label_textures", default_value="", description="라벨 기준 그림 폴더 (비우면 저장소 안)"),
        DeclareLaunchArgument("arms", default_value="true", description="ARM 노드를 띄움"),
        DeclareLaunchArgument("bolts", default_value="true", description="ARM #3 볼트 체결 노드를 띄움 (nuclear_bolt_fastening)"),
        DeclareLaunchArgument("monitor_bridge", default_value="true",
                              description="웹 브리지 (검사 모니터 브리지 nuclear_intake_monitor_bridge) 를 띄움: manager 가 넘긴 것을 검사 모니터로"),
        DeclareLaunchArgument("monitor_web", default_value="true",
                              description="검사 모니터 웹 화면 (monitor_server.py, http://127.0.0.1:47615) 도 띄움. 이미 떠 있으면 그것을 씀"),
        DeclareLaunchArgument("monitor_web_host", default_value="0.0.0.0",
                              description="검사 모니터 HTTP 주소 (기본 0.0.0.0: LAN 접속, 로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("planner", default_value="true",
                              description="경로 계획 노드를 띄움 (planner.launch.py): ARM #1 · ARM #2 궤적 계획을 Isaac Sim 밖에서"),
        DeclareLaunchArgument("planner_ik", default_value="lula",
                              description="경로 계획 노드의 IK: lula (Isaac Sim 의 Lula) | auto | numeric"),
        DeclareLaunchArgument("forklift", default_value="true",
                              description="Forklift C 주행 노드를 띄움 (forklift.launch.py): 팔레트 교체 주행을 Isaac Sim 밖에서"),
        DeclareLaunchArgument("forklift_controller", default_value="", description="Forklift C 경로 추종 제어기 (비우면 mpc)"),
        DeclareLaunchArgument("patrol", default_value="true",
                              description="순찰 Nova Carter 노드를 띄움 (nuclear_fleet_nav patrol.launch.py: Nav2 · 순찰 관리 · 판정)"),
        DeclareLaunchArgument("patrol_auto_start", default_value="true", description="순찰을 뜨자마자 시작"),
        DeclareLaunchArgument("drum_db", default_value="true", description="드럼 DB 노드 + 웹 대시보드 (nuclear_dashboard, :5000)"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("domain")),
        OpaqueFunction(function=_sim),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nodes)), launch_arguments=passed.items()),
    ])
