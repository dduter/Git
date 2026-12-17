#!/usr/bin/env bash
# ROS PC 통합 실행 스크립트:
#   1) 게이트 검사 카메라 Docker (DINOv2 AnomalyDINO + 형상 채널 + 라벨 판독) 백그라운드 실행
#   2) ROS 2 반입 라인 제어 · 매니저 · SCADA 대시보드(:8090) · 검사 모니터(:47615) · 순찰 Nav2 · 지게차 실행
#   3) Ctrl+C 종료 시 Docker 컨테이너도 함께 정리
#
# 사용법:
#   bash docker/run_ros_pc.sh
#   ROS_DOMAIN_ID=130 bash docker/run_ros_pc.sh
#   INTAKE_WEIGHTS_DIR=/path/to/weights bash docker/run_ros_pc.sh
#   bash docker/run_ros_pc.sh patrol:=false          # 추가 인자는 bringup.launch.py 에 그대로 전달
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
DOMAIN="${ROS_DOMAIN_ID:-129}"
ROS_DISTRO_NAME="${ROS_DISTRO:-jazzy}"
MONITOR_HOST="${MONITOR_WEB_HOST:-0.0.0.0}"
CONTAINER_NAME="nuclear-intake-cameras-$DOMAIN"

die() { echo "run_ros_pc.sh: $*" >&2; exit 1; }

ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
WS_SETUP="$REPO/ros2_ws/install/setup.bash"
[[ -f "$ROS_SETUP" ]] || die "ROS 2가 없습니다: $ROS_SETUP"
[[ -f "$WS_SETUP" ]] || die "워크스페이스가 빌드되지 않았습니다. 먼저 실행하세요: cd $REPO/ros2_ws && colcon build --symlink-install"

STARTED_CONTAINER=0
cleanup() {
    if [[ $STARTED_CONTAINER -eq 1 ]]; then
        echo ""
        echo "[run_ros_pc] 카메라 Docker 컨테이너를 종료합니다: $CONTAINER_NAME"
        docker stop "$CONTAINER_NAME" >/dev/null 2>&1 || true
    fi
}
trap cleanup EXIT INT TERM

echo "[run_ros_pc] 1/2 게이트 검사 카메라 Docker(DINO)를 시작합니다 (도메인 $DOMAIN)..."
ROS_DOMAIN_ID="$DOMAIN" bash "$HERE/run.sh" -d
STARTED_CONTAINER=1

echo "[run_ros_pc] 2/2 ROS 2 전체 노드를 시작합니다 (대시보드 :8090, 모니터 :47615)..."
set +u
# shellcheck source=/dev/null
source "$ROS_SETUP"
# shellcheck source=/dev/null
source "$WS_SETUP"
set -u

export ROS_DOMAIN_ID="$DOMAIN"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

ros2 launch nuclear_manager bringup.launch.py \
    gate_cameras:=false \
    monitor_web_host:="$MONITOR_HOST" \
    "$@"
