#!/usr/bin/env bash
# 순찰로봇(Nova Carter) 단독 Isaac Sim 실행기 래퍼 (project 브랜치 intake_line.sh 와 같은 환경 정리 방식).
# ROS 2 셸에서 실행해도 PYTHONPATH · AMENT_PREFIX_PATH · COLCON_PREFIX_PATH 를 지우고
# Isaac Sim 내장 ROS 2 Jazzy 브리지 라이브러리로 깨끗하게 띄웁니다.
#
# 사용 예시:
#   bash isaacsim/nova_carter/patrol_sim.sh --demo --cutaway-roof --no-decor
#   bash isaacsim/nova_carter/patrol_sim.sh --control local --demo      # ROS 2 없이 내장 순찰
#   bash isaacsim/nova_carter/patrol_sim.sh --control ros --ros-domain 129 --headless
set -euo pipefail

FEATURE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_DIR="$(cd -- "$FEATURE_DIR/.." && pwd)"
REPO_DIR="$(cd -- "$ISAACSIM_DIR/.." && pwd)"

if [[ -f "$ISAACSIM_DIR/scene/config/isaac.env" ]]; then
    # shellcheck disable=SC1091
    source "$ISAACSIM_DIR/scene/config/isaac.env"
fi

ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
ISAAC_PYTHON="${ISAAC_SIM_PYTHON:-$ISAAC_ROOT/python.sh}"
CONTROL="${PATROL_CONTROL:-ros}"
DOMAIN="${ROS_DOMAIN_ID:-129}"
DECOR_FLAG=(--no-decor)
FORWARD_ARGS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        --control)
            CONTROL="$2"; shift 2 ;;
        --ros-domain)
            DOMAIN="$2"; shift 2 ;;
        --decor)
            DECOR_FLAG=(); shift ;;
        --no-decor)
            DECOR_FLAG=(--no-decor); shift ;;
        --demo)
            FORWARD_ARGS+=(--zones-file facility_zones_patrol_demo.yaml); shift ;;
        --checkpoint)
            FORWARD_ARGS+=(--checkpoint "$2"); shift 2 ;;
        --reset-checkpoint)
            FORWARD_ARGS+=(--reset-checkpoint); shift ;;
        --no-ros|--no-ros2)
            CONTROL="local"; FORWARD_ARGS+=(--no-ros2); shift ;;
        -h|--help)
            sed -n '2,10p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            echo ""
            "$ISAAC_PYTHON" "$FEATURE_DIR/run_patrol_sim.py" --help
            exit 0 ;;
        *)
            FORWARD_ARGS+=("$1"); shift ;;
    esac
done

export ROS_DOMAIN_ID="$DOMAIN"
export ROS_DISTRO="jazzy"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export PATROL_CONTROL="$CONTROL"
export ARM_SPEED_SCALE="${ARM_SPEED_SCALE:-2.5}"
export FORKLIFT_SPEED_SCALE="${FORKLIFT_SPEED_SCALE:-2.5}"
export LD_LIBRARY_PATH="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

RUNNER_CMD=("$ISAAC_PYTHON" "$FEATURE_DIR/run_patrol_sim.py" --control "$CONTROL" "${DECOR_FLAG[@]}" "${FORWARD_ARGS[@]}")
if command -v isaac-safe >/dev/null 2>&1; then
    RUNNER_CMD=(isaac-safe "${RUNNER_CMD[@]}")
fi

cd "$REPO_DIR"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH "${RUNNER_CMD[@]}"
