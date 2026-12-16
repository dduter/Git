#!/usr/bin/env bash
# 반입 라인 경로 계획 ROS 2 노드 (plan_node.py) 를 Isaac Sim 의 파이썬으로 띄웁니다 (IK 는 Isaac Sim 의 Lula).
#
#   bash isaacsim/scene/conveyor_diverter/plan_node.sh                  ROS_DOMAIN_ID 129 (intake_line.sh 기본값과 같음)
#   bash isaacsim/scene/conveyor_diverter/plan_node.sh --ros-domain 30
#   bash isaacsim/scene/conveyor_diverter/plan_node.sh --ik numeric     Lula 대신 kinematics.py 의 DLS
#
# 다른 PC 에서 돌려도 됩니다 (같은 ROS_DOMAIN_ID · RMW, 같은 판의 저장소). 그 PC 에 Isaac Sim 이 없으면 ROS 2 를 source 한 셸에서
#   python3 isaacsim/scene/conveyor_diverter/plan_node.py --ik numeric
# Isaac Sim 은 ISAAC_SIM_ROOT (기본 ~/isaacsim), RMW 는 RMW_IMPLEMENTATION (기본 rmw_fastrtps_cpp) 로 바꿉니다.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
DOMAIN="${ROS_DOMAIN_ID:-129}"
ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --ros-domain) DOMAIN="$2"; shift 2 ;;
    --ros-domain=*) DOMAIN="${1#*=}"; shift ;;
    -h|--help) sed -n '2,11p' "$0"; exec "$ISAAC_ROOT/python.sh" "$HERE/plan_node.py" --help ;;
    *) ARGS+=("$1"); shift ;;
  esac
done
if [[ ! -x "$ISAAC_ROOT/python.sh" ]]; then
  echo "Isaac Sim 을 찾지 못했습니다: $ISAAC_ROOT (ISAAC_SIM_ROOT 로 알려 주거나 plan_node.py --ik numeric 을 ROS 2 셸에서)" >&2
  exit 2
fi
ROS_DIR="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/jazzy"
# ROS 2 를 source 한 셸의 파이썬 경로 (3.12) 를 지우고 Isaac Sim 이 가진 jazzy rclpy (3.11) 를 씁니다
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
export PYTHONPATH="$ROS_DIR/rclpy"
# 시스템 ROS (/opt/ros) 의 라이브러리는 뺍니다 (파이썬 3.12 용이라 Isaac Sim 의 3.11 과 맞지 않음). intake_line.sh 와 같음
LD_KEEP=""
IFS=':' read -r -a LD_PARTS <<< "${LD_LIBRARY_PATH:-}"
for part in "${LD_PARTS[@]}"; do
  if [[ -n "$part" && "$part" != /opt/ros/* && "$part" != "$ROS_DIR/lib" ]]; then
    LD_KEEP="${LD_KEEP:+$LD_KEEP:}$part"
  fi
done
export LD_LIBRARY_PATH="$ROS_DIR/lib${LD_KEEP:+:$LD_KEEP}"
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="$DOMAIN"
export PYTHONNOUSERSITE=1 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
echo "[plan] ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION, Isaac Sim $ISAAC_ROOT"
exec "$ISAAC_ROOT/python.sh" "$HERE/plan_node.py" "${ARGS[@]}"
