#!/usr/bin/env bash
# 지게차 단독 주행: intake_line.sh 의 맵 (facility/facility_intake_line.usd) 에서 로봇팔 3 대를 빼고 Forklift B 만 둡니다.
# 무작위 자리에서 출발해 AMR 지도 (ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml) 로 차체 크기를 지키는 Hybrid A* 경로를 만들고,
# 조향 제어기 (기본 Stanley, --controllers 로 LQI 등) + 속도 PID (구동) 로 팔레트 앞까지 따라갑니다. 위치는 정확히 안다고 가정합니다 (위치 추정 없음).
#
#   bash isaacsim/scene/forklift_nav/forklift.sh                            창, 팔레트 A · B, 목표 A, 무작위 출발 1 번
#   bash isaacsim/scene/forklift_nav/forklift.sh --keep-open                다 간 뒤 창을 닫지 않음
#   bash isaacsim/scene/forklift_nav/forklift.sh --pallets b --target b     팔레트 B 만 두고 B 로
#   bash isaacsim/scene/forklift_nav/forklift.sh --pallets none --goal 20,6,0   팔레트 없이 목표 자세 (x,y,도)
#   bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1  창 없이 무작위 출발 5 번
#   bash isaacsim/scene/forklift_nav/forklift.sh --insert                   포크를 팔레트 가운데까지 끼움
#   bash isaacsim/scene/forklift_nav/forklift.sh --controllers lqi          조향을 LQI (LQR + 곡률 앞먹임 + 옆 오차 적분) 로
#   bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1 --controllers stanley lqi
#                                                                           같은 출발 자세에서 Stanley · LQI 를 차례로 (summary.md 에 제어기별 표)
#   bash isaacsim/scene/forklift_nav/forklift.sh --cpu --trials 10          Isaac Sim 없이 기구학 모델로 (run_cpu.py)
#   bash isaacsim/scene/forklift_nav/forklift.sh --no-viewer                OpenCV 지도 창 없이
#
# 실행하면 OpenCV 창 (map_viewer.py) 에 AMR 지도와 그 위의 지게차 자세 · 방향 (초록), 목표 (자홍), 계획 경로 (파랑 전진 ·
# 주황 후진), 지나온 자취를 실시간으로 그립니다. q 로 창을 닫고 (시뮬레이션은 계속), s 로 그림을 저장합니다.
#
# 설정은 forklift_nav/config/forklift_nav.yaml, 결과는 scene/artifacts/forklift_nav/ 에 남습니다.
# 재생용 USD 가 없으면 먼저 bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild 로 만듭니다.
set -euo pipefail
FEATURE_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SCENE_DIR="$(cd -- "$FEATURE_DIR/.." && pwd)"
if [[ -f "$SCENE_DIR/config/isaac.env" ]]; then
    source "$SCENE_DIR/config/isaac.env"
fi
ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
ISAAC_PYTHON="${ISAAC_SIM_PYTHON:-$ISAAC_ROOT/python.sh}"

# OpenCV 지도 창 (map_viewer.py) 은 시스템 python3 로 띄웁니다 (Isaac Sim 파이썬의 OpenCV 는 창을 못 띄움).
# Isaac Sim 의 python.sh 가 LD_LIBRARY_PATH 를 바꾸므로 지금 셸의 값을 넘겨 둡니다.
VIEWER_OK=0
if VIEWER_PY="$(command -v python3)" && "$VIEWER_PY" -c 'import cv2, numpy' 2>/dev/null; then
    export FORKLIFT_NAV_VIEWER_PYTHON="$VIEWER_PY"
    export FORKLIFT_NAV_VIEWER_LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}"
    VIEWER_OK=1
fi

CPU=0
ARGS=()
for arg in "$@"; do
    case "$arg" in
        --cpu) CPU=1 ;;
        -h|--help)
            awk 'NR > 1 && /^set -euo/ { exit } NR > 1' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
            exit 0 ;;
        *) ARGS+=("$arg") ;;
    esac
done
if [[ "$VIEWER_OK" == 0 ]]; then
    echo "알림: python3 에 OpenCV (cv2) 가 없어 지도 창을 띄우지 않습니다 (sudo apt install python3-opencv)" >&2
    ARGS+=(--no-viewer)
fi

if [[ "$CPU" == 1 ]]; then
    PY=python3
    python3 -c 'import numpy, scipy, yaml, matplotlib' 2>/dev/null || PY="$ISAAC_PYTHON"
    exec "$PY" "$FEATURE_DIR/run_cpu.py" "${ARGS[@]}"
fi

[[ -x "$ISAAC_PYTHON" ]] || { echo "오류: Isaac Sim 을 찾을 수 없습니다: $ISAAC_ROOT (isaacsim/scene/config/isaac.env 또는 ISAAC_SIM_ROOT)" >&2; exit 2; }
# ROS 2 를 source 한 셸이어도 Isaac Sim 의 파이썬이 시스템 ROS 패키지를 읽지 않게
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH "$ISAAC_PYTHON" "$FEATURE_DIR/run_isaac.py" "${ARGS[@]}"
