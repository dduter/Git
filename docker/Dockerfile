# syntax=docker/dockerfile:1
# 반입 게이트 검사 카메라 노드 이미지 (ROS 2 jazzy + 외형 이상 탐지 모델 AnomalyDINO 등 + OpenCV 라벨 판독, GPU).
#
# Isaac Sim 이 영상을 ROS 2 토픽으로 보내면 이 컨테이너의 cam1 · entrance 노드가 모델을 직접 돌려 판정합니다 (검사 서버 없음).
# 빌드 맥락은 저장소 루트입니다 (같은 폴더의 Dockerfile.dockerignore 가 필요한 것만 남김). 자세한 것은 docker/README.md.
#   bash docker/build.sh       # = DOCKER_BUILDKIT=1 docker build -f docker/Dockerfile -t nuclear-intake-cameras:latest .
# 실행: bash docker/run.sh     (기준 폴더 models/weights 를 읽기 전용으로 붙임, 호스트 네트워크, GPU)
#
# 파이썬 패키지는 검사 서버의 모델용 venv (intake_inspection/models.sh) 와 같은 판: torch 2.7.0+cu128, torchvision 0.22.0,
# timm 1.0.32, OpenCV 4.11.0.86, scipy 1.15.3, Pillow 11.3.0 (점수가 같게). numpy 는 ROS 2 jazzy 의 것 (1.26.x, 메시지 모듈과 맞춤).
# 모델 패키지는 /opt/venv (--system-site-packages) 에 넣고, 노드 (/usr/bin/python3) 는 entrypoint 가 PYTHONPATH 로 그곳을 봅니다.
FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_CACHE_DIR=1
RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-venv python3-pip python3-numpy python3-yaml libglib2.0-0 \
       python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
RUN python3 -m venv --system-site-packages /opt/venv \
    && echo "numpy<2" > /opt/venv/constraints.txt \
    && /opt/venv/bin/pip install -c /opt/venv/constraints.txt \
        --index-url https://download.pytorch.org/whl/cu128 --extra-index-url https://pypi.org/simple \
        "torch==2.7.0" "torchvision==0.22.0" \
    && /opt/venv/bin/pip install -c /opt/venv/constraints.txt \
        "timm==1.0.32" \
        "zxing-cpp==3.2.2" \
        "opencv-python-headless==4.11.0.86" \
        "scipy==1.15.3" \
        "Pillow==11.3.0" \
    && /opt/venv/bin/python -c "import torch, numpy, cv2, timm, scipy, PIL, zxingcpp; assert torch.__version__.startswith('2.7.0'), torch.__version__; assert numpy.__version__.startswith('1.'), numpy.__version__"
# ROS 2 패키지: 메시지, 반입 라인 노드, 검사 모니터 브리지 (nuclear_intake 가 exec_depend), 검출 라이브러리
WORKDIR /app/ros2_ws
COPY ros2_ws/src/nuclear_interfaces src/nuclear_interfaces
COPY ros2_ws/src/nuclear_intake_monitor_bridge src/nuclear_intake_monitor_bridge
COPY ros2_ws/src/drum_vision src/drum_vision
COPY ros2_ws/src/nuclear_intake src/nuclear_intake
RUN bash -c "source /opt/ros/jazzy/setup.bash && colcon build --packages-up-to nuclear_intake --event-handlers console_direct- \
             && rm -rf build log"
# 라벨 판독기의 기준 그림 (드럼 에셋 폴더의 것)
COPY isaacsim/scene/assets/drum_overpack_band/textures/label_base_intermediate.png \
     isaacsim/scene/assets/drum_overpack_band/textures/label_base_low.png \
     isaacsim/scene/assets/drum_overpack_band/textures/op320_sticker_albedo.png \
     isaacsim/scene/assets/drum_overpack_band/textures/label_digits.png \
     /app/label_textures/
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 0755 /entrypoint.sh \
    && /entrypoint.sh python3 -c "import rclpy, torch, timm, cv2; import drum_vision.inspector, drum_vision.anomaly; from nuclear_intake.logic import gate_inspection"
# 기준 폴더는 run.sh 가 /weights 로 붙입니다 (읽기 전용: 백본 캐시 hub 와 기준 inspection 을 미리 만들어 둠)
ENV INTAKE_WEIGHTS_DIR=/weights \
    INTAKE_LABEL_TEXTURES=/app/label_textures \
    HOME=/tmp \
    ROS_LOG_DIR=/tmp/ros_log \
    HF_HUB_OFFLINE=1 \
    MPLCONFIGDIR=/tmp/matplotlib
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "launch", "nuclear_intake", "gate_cameras.launch.py"]
