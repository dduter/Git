#!/usr/bin/env bash
# Forklift C 목적지 명령 주행: intake_line.sh 의 맵 (project 순찰 개편 맵) 에서 로봇팔 3 대와 Forklift B 를 빼고 NVIDIA 공식 Forklift C 를 둡니다.
# 목적지는 이름으로만 정해 두고 (config/goal_nav.yaml 의 destinations), 명령이 들어오면 지금 자세에서 그곳까지 AMR 지도 격자 위
# Hybrid A* (차체 크기를 지킴) 로 경로를 만들어 조향 제어기 (기본 MPC) + 속도 PID 로 따라갑니다. 위치는 정확히 안다고 가정합니다.
# project 의 지게차 코드 (forklift_rig · forklift_safety · forklift_cell) 와는 따로 돕니다.
#
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh                                  창을 띄우고 명령을 기다림
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --goals load_a storage_a1 home   처음에 줄 세울 목표 (그 뒤에도 명령을 받음)
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --headless --goals load_b home   창 없이, 다 가면 끝
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --controller lqi --smooth        조향 제어기 · G2 궤적
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --goals load_a home        Isaac Sim 없이 기구학 모델로 (run_cpu.py)
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --serve                    기구학 모델로 명령을 기다림
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --ros                            ROS 2 토픽으로도 명령을 받음 (/forklift_c/sim/*)
#   bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --ros --ros-domain 129     기구학 모델 + ROS 2 (jazzy 를 source 한 셸)
#
# ROS 2 (--ros, 도메인은 --ros-domain N, 기본 129): Isaac Sim 은 ros_link.py 로 std_msgs/String JSON 토픽만 냅니다.
# 액션 서버 노드는 ros2_ws/src/forklift_c/nuclear_forklift_goal_nav (다른 셸에서, 같은 ROS_DOMAIN_ID):
#   ROS_DOMAIN_ID=129 ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py
#   ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal load_a
# 한 번에 (Isaac Sim + 노드): ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py
#
# 명령 (다른 터미널):
#   python3 isaacsim/forklift_c/goal_nav/send_goal.py --list
#   python3 isaacsim/forklift_c/goal_nav/send_goal.py --wait load_a       바로 감, 도착까지 진행 상황
#   python3 isaacsim/forklift_c/goal_nav/send_goal.py --queue storage_b2  줄 끝에
#   python3 isaacsim/forklift_c/goal_nav/send_goal.py --pose 30,15,0      자세 (P x,y, 포크 방향 도)
#   python3 isaacsim/forklift_c/goal_nav/send_goal.py --stop
#
# Forklift C USD 는 NVIDIA 에셋 서버에서 바로 읽습니다 (처음엔 느림). 미리 받아 두려면
#   python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py              (약 500 MB, Git 제외)
# 재생용 USD 가 없으면 먼저 bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild 로 만듭니다.
# 결과는 isaacsim/forklift_c/artifacts/goal_nav/ 에 남습니다.
set -euo pipefail
FEATURE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ISAACSIM_DIR="$(cd -- "$FEATURE_DIR/../.." && pwd)"
if [[ -f "$ISAACSIM_DIR/scene/config/isaac.env" ]]; then
    source "$ISAACSIM_DIR/scene/config/isaac.env"
fi
ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
ISAAC_PYTHON="${ISAAC_SIM_PYTHON:-$ISAAC_ROOT/python.sh}"

# OpenCV 지도 창 (scene/forklift_nav/map_viewer.py) 은 시스템 python3 로 띄웁니다 (Isaac Sim 파이썬의 OpenCV 는 창을 못 띄움).
VIEWER_OK=0
if VIEWER_PY="$(command -v python3)" && "$VIEWER_PY" -c 'import cv2, numpy' 2>/dev/null; then
    export FORKLIFT_NAV_VIEWER_PYTHON="$VIEWER_PY"
    export FORKLIFT_NAV_VIEWER_LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"
    VIEWER_OK=1
fi

die() { echo "오류: $*" >&2; exit 2; }

CPU=0
ROS=0
ROS_DOMAIN="${GOAL_NAV_ROS_DOMAIN_ID:-129}"
ARGS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --cpu) CPU=1 ;;
        --ros) ROS=1 ;;
        --ros-domain) ROS_DOMAIN="${2:?--ros-domain 뒤에 숫자가 필요합니다}"; ROS=1; shift ;;
        -h|--help)
            awk 'NR > 1 && /^set -euo/ { exit } NR > 1' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0 ;;
        *) ARGS+=("$1") ;;
    esac
    shift
done
if [[ "$ROS" == 1 ]]; then
    [[ "$ROS_DOMAIN" =~ ^(0|[1-9][0-9]{0,2})$ ]] && (( ROS_DOMAIN <= 232 )) || die "--ros-domain 은 0 ~ 232 의 숫자입니다: $ROS_DOMAIN"
    ARGS+=(--ros)
fi
if [[ "$VIEWER_OK" == 0 ]]; then
    echo "알림: python3 에 OpenCV (cv2) 가 없어 지도 창을 띄우지 않습니다 (sudo apt install python3-opencv)" >&2
    ARGS+=(--no-viewer)
fi

if [[ "$CPU" == 1 ]]; then
    PY=python3
    python3 -c 'import numpy, scipy, yaml, matplotlib' 2>/dev/null || PY="$ISAAC_PYTHON"
    if [[ "$ROS" == 1 ]]; then
        # 기구학 모델 + ROS 2: ROS 2 jazzy 를 source 한 셸의 시스템 python3 (rclpy) 로 돌립니다
        [[ "$PY" == python3 ]] || die "--cpu --ros 는 시스템 python3 에 numpy · scipy · yaml · matplotlib 이 있어야 합니다"
        python3 -c 'import rclpy, std_msgs.msg' 2>/dev/null \
            || die "--cpu --ros 는 ROS 2 jazzy 를 source 한 셸에서 실행합니다 (source /opt/ros/jazzy/setup.bash)"
        export ROS_DOMAIN_ID="$ROS_DOMAIN"
        echo "ROS 2 (도메인 $ROS_DOMAIN): 다른 셸에서 -> ROS_DOMAIN_ID=$ROS_DOMAIN ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py" >&2
    fi
    exec "$PY" "$FEATURE_DIR/run_cpu.py" "${ARGS[@]}"
fi

[[ -x "$ISAAC_PYTHON" ]] || { echo "오류: Isaac Sim 을 찾을 수 없습니다: $ISAAC_ROOT (isaacsim/scene/config/isaac.env 또는 ISAAC_SIM_ROOT)" >&2; exit 2; }

# ROS 2 (--ros): Isaac Sim 에 든 jazzy 라이브러리로 isaacsim.ros2.bridge 를 띄웁니다 (이 실행에만, intake_line.sh 와 같은 방식).
# 시스템 ROS (/opt/ros) 라이브러리는 LD_LIBRARY_PATH 에서 뺍니다: 시스템 rclpy 는 파이썬 3.12 라 Isaac Sim (3.11) 과 맞지 않습니다.
ISAAC_ENV=()
if [[ "$ROS" == 1 ]]; then
    ROS_LIB="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/jazzy/lib"
    [[ -d "$ROS_LIB" ]] || die "Isaac Sim 의 ROS 2 jazzy 라이브러리가 없습니다: $ROS_LIB"
    LD_KEEP=""
    IFS=':' read -r -a LD_PARTS <<< "${LD_LIBRARY_PATH:-}"
    for part in "${LD_PARTS[@]}"; do
        if [[ -n "$part" && "$part" != /opt/ros/* && "$part" != "$ROS_LIB" ]]; then
            LD_KEEP="${LD_KEEP:+$LD_KEEP:}$part"
        fi
    done
    ISAAC_ENV=(LD_LIBRARY_PATH="$ROS_LIB${LD_KEEP:+:$LD_KEEP}" ROS_DISTRO=jazzy
               RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" ROS_DOMAIN_ID="$ROS_DOMAIN")
    echo "ROS 2 (도메인 $ROS_DOMAIN): 다른 셸에서 -> ROS_DOMAIN_ID=$ROS_DOMAIN ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py" >&2
fi
# ROS 2 를 source 한 셸이어도 Isaac Sim 의 파이썬이 시스템 ROS 패키지를 읽지 않게
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH ${ISAAC_ENV[@]+"${ISAAC_ENV[@]}"} \
    "$ISAAC_PYTHON" "$FEATURE_DIR/run_isaac.py" "${ARGS[@]}"
