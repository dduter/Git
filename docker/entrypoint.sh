#!/usr/bin/env bash
# ROS 2 jazzy 와 이 이미지의 작업 공간을 불러오고, 모델 패키지 (/opt/venv) 를 노드의 파이썬이 보게 한 뒤 명령을 실행합니다.
set -e
source /opt/ros/jazzy/setup.bash
source /app/ros2_ws/install/setup.bash
export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/opt/venv/lib/python3.12/site-packages"
exec "$@"
