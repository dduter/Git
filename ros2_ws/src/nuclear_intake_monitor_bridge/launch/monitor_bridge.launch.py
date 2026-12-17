"""웹 브리지: 검사 모니터 브리지 노드 (monitor_bridge) 를 /intake 네임스페이스에 띄우고, 검사 모니터 웹 화면도 함께 띄웁니다.

    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake_monitor_bridge monitor_bridge.launch.py
    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake_monitor_bridge monitor_bridge.launch.py monitor_web:=false      브리지만
    ROS_DOMAIN_ID=129 ros2 launch nuclear_intake_monitor_bridge monitor_bridge.launch.py monitor_web_host:=0.0.0.0  다른 PC 에서 보기

검사 모니터 (isaacsim/scene/monitoring/monitor_server.py, ROS 2 아님) 는 이 셸의 python3 (numpy · PIL · PyYAML) 로 띄웁니다.
이 launch 는 그 스크립트를 띄우기만 하고 import 하지 않습니다. 포트는 모니터 설정 (monitoring/config/monitoring.yaml,
환경 변수 INTAKE_MONITOR_HTTP_PORT · INTAKE_MONITOR_FEED_PORT) 을 따르고, 이미 떠 있는 모니터가 있으면 그것을 씁니다.
저장소는 이 파일에서 위로 올라가며 찾고, 못 찾으면 repo:=<저장소 경로> 또는 NUCLEAR_REPO 로 알려 줍니다.
반입 라인 전체 (nuclear_intake 의 intake.launch.py · intake_all.launch.py, nuclear_manager 의 bringup.launch.py) 는 이 패키지가
있으면 이 launch 를 함께 띄웁니다 (monitor_bridge:=false 로 끔).
"""
import os
from pathlib import Path
import socket
import sys
import urllib.request

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MONITOR = Path("isaacsim") / "scene" / "monitoring"
SERVER = MONITOR / "monitor_server.py"
TRUE = ("true", "1", "yes", "on")


def find_repo(given: str = ""):
    for candidate in (given, os.environ.get("NUCLEAR_REPO", "")):
        if candidate and (Path(candidate).expanduser() / SERVER).is_file():
            return Path(candidate).expanduser().resolve()
    for parent in Path(__file__).resolve().parents:
        if (parent / SERVER).is_file():
            return parent
    return None


def monitor_ports(repo: Path):
    """모니터 화면 · feed 포트 (monitoring/feed.py 의 load_settings 와 같은 규칙: 환경 변수가 있으면 그 값)."""
    http, feed = 47615, 47614
    try:
        import yaml
        cfg = yaml.safe_load((repo / MONITOR / "config" / "monitoring.yaml").read_text(encoding="utf-8")) or {}
        http = int((cfg.get("http") or {}).get("port", http))
        feed = int((cfg.get("feed") or {}).get("port", feed))
    except Exception:
        pass
    return int(os.environ.get("INTAKE_MONITOR_HTTP_PORT") or http), int(os.environ.get("INTAKE_MONITOR_FEED_PORT") or feed)


def port_busy(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.5)
        return s.connect_ex(("127.0.0.1", port)) == 0


def monitor_alive(port: int) -> bool:
    try:
        return urllib.request.urlopen(f"http://127.0.0.1:{port}/healthz", timeout=2).read() == b"ok"
    except Exception:
        return False


def _monitor_web(context):
    if LaunchConfiguration("monitor_web").perform(context).lower() not in TRUE:
        return []
    repo = find_repo(LaunchConfiguration("repo").perform(context))
    if repo is None:
        return [LogInfo(msg=f"{SERVER} 를 찾지 못해 검사 모니터 화면을 띄우지 않습니다 (repo:=<저장소 경로>)")]
    http, feed = monitor_ports(repo)
    if port_busy(http):
        if monitor_alive(http):
            return [LogInfo(msg=f"이미 떠 있는 검사 모니터를 씁니다: http://127.0.0.1:{http}")]
        return [LogInfo(msg=f"포트 {http} 를 다른 프로그램이 쓰고 있어 검사 모니터 화면을 띄우지 않습니다 "
                            "(INTAKE_MONITOR_HTTP_PORT 로 바꾸거나 monitor_web:=false)")]
    if port_busy(feed):
        return [LogInfo(msg=f"모니터 feed 포트 {feed} 를 이미 쓰고 있어 검사 모니터 화면을 띄우지 않습니다 "
                            "(INTAKE_MONITOR_FEED_PORT 로 바꾸거나 monitor_web:=false)")]
    cmd = [sys.executable, str(repo / SERVER), "--port", str(http), "--feed-port", str(feed)]
    host = LaunchConfiguration("monitor_web_host").perform(context).strip()
    if host:
        cmd += ["--host", host]
    shown = host if host and host != "0.0.0.0" else "127.0.0.1"
    return [LogInfo(msg=f"검사 모니터 화면: http://{shown}:{http}"),
            ExecuteProcess(cmd=cmd, cwd=str(repo), name="monitor_web", output="screen", sigterm_timeout="5",
                           sigkill_timeout="5", additional_env={"PYTHONUNBUFFERED": "1"})]


def generate_launch_description():
    params = str(Path(get_package_share_directory("nuclear_intake_monitor_bridge")) / "config" / "monitor_bridge.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("monitor_web", default_value="true",
                              description="검사 모니터 웹 화면 (isaacsim/scene/monitoring/monitor_server.py) 을 함께 띄움. 이미 떠 있으면 그것을 씀"),
        DeclareLaunchArgument("monitor_web_host", default_value="0.0.0.0",
                              description="검사 모니터 HTTP 주소 (기본 0.0.0.0: LAN 접속, 로컬 전용은 127.0.0.1)"),
        DeclareLaunchArgument("repo", default_value="", description="저장소 경로 (비우면 이 파일 위치 · NUCLEAR_REPO 에서 찾음)"),
        OpaqueFunction(function=_monitor_web),
        Node(package="nuclear_intake_monitor_bridge", executable="monitor_bridge", name="monitor_bridge", namespace="intake",
             output="screen", parameters=[params]),
    ])
