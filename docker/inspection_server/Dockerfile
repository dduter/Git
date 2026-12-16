# syntax=docker/dockerfile:1
# 반입 검사 서버 이미지 (외형 이상 탐지 AnomalyDINO 등 + OpenCV 라벨 판독). --control local 실행에서만 씁니다
# (요청이 영상을 파일 경로로 보내므로 Isaac Sim 과 같은 PC). --control ros 는 docker/Dockerfile (ROS 2 카메라 노드) 를 씁니다.
#
# 빌드 맥락은 저장소 루트입니다 (같은 폴더의 Dockerfile.dockerignore 가 가중치 · venv · 산출물을 뺌):
#   bash docker/inspection_server/build.sh         # = docker build -f docker/inspection_server/Dockerfile -t drum-vision-inspection .
# 실행: bash docker/inspection_server/run.sh  (가중치를 읽기 전용으로, 산출물 폴더를 같은 절대 경로로 붙임)
#
# 모델용 venv (intake_inspection/models.sh, Isaac Sim python 3.11) 와 같은 판: torch 2.7.0+cu128, numpy 1.26.0, timm 1.0.32.
# 이미지 안 배치는 저장소와 같습니다: /app/ros2_ws/src/drum_vision, /app/isaacsim/scene/intake_inspection (코드 · 설정만).
FROM pytorch/pytorch:2.7.0-cuda12.8-cudnn9-runtime

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1 \
    PIP_NO_CACHE_DIR=1

# opencv-python-headless 가 쓰는 공유 라이브러리
RUN apt-get update \
    && apt-get install -y --no-install-recommends libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# 판은 intake_inspection/constraints-training.txt · requirements-models.txt 와 맞춤 (torch · torchvision 은 바탕 이미지의 것).
# OpenCV · scipy 는 Isaac Sim 이 함께 주는 판 (모델용 venv 가 그것을 씀)
RUN python -m pip install \
        "numpy==1.26.0" \
        "timm==1.0.32" \
        "zxing-cpp==3.2.2" \
        "opencv-python-headless==4.11.0.86" \
        "PyYAML==6.0.2" \
        "Pillow==11.3.0" \
        "scipy==1.15.3" \
    && python -c "import torch, numpy; assert torch.__version__.startswith('2.7.0'), torch.__version__; assert numpy.__version__ == '1.26.0'"

# 검출 라이브러리 (ros2_ws/src/drum_vision) 와 반입 검사 코드 · 설정. 가중치는 run.sh 가 붙입니다.
COPY ros2_ws/src/drum_vision /app/ros2_ws/src/drum_vision
COPY isaacsim/scene/intake_inspection /app/isaacsim/scene/intake_inspection
# 검사 계획이 읽는 시설 배치 (게이트 카메라 위치), 라벨 판독기의 기준 그림
COPY isaacsim/scene/facility/config/facility_zones.yaml /app/isaacsim/scene/facility/config/facility_zones.yaml
COPY isaacsim/scene/assets/drum_overpack_band/textures/label_base_intermediate.png \
     isaacsim/scene/assets/drum_overpack_band/textures/label_base_low.png \
     isaacsim/scene/assets/drum_overpack_band/textures/op320_sticker_albedo.png \
     isaacsim/scene/assets/drum_overpack_band/textures/label_digits.png \
     /app/isaacsim/scene/assets/drum_overpack_band/textures/

# drum_vision 은 설치하지 않고 경로로 씁니다 (intake_inspection/__init__.py 도 저장소 안 상대 위치로 같은 폴더를 넣음)
RUN mkdir -p /app/isaacsim/scene/intake_inspection/models/weights \
    && python -m compileall -q /app/ros2_ws/src/drum_vision/drum_vision /app/isaacsim/scene/intake_inspection

WORKDIR /app/isaacsim/scene
# 가중치 폴더는 읽기 전용으로 붙이므로 내려받기 · 설정 쓰기는 하지 않습니다 (백본은 가중치 폴더의 hub 에 미리 받아 둔 것)
ENV PYTHONPATH=/app/ros2_ws/src/drum_vision \
    HOME=/tmp \
    HF_HUB_OFFLINE=1 \
    MPLCONFIGDIR=/tmp/matplotlib
# 반입 라인 (intake_line.sh) 과 같은 검사 설정: 서버는 시작할 때 기준 (calibration.json) 의 장면 자르기 상자 · 센서 잡음 설정이
# 지금 설정과 같은지 봅니다. 기준은 Cam1 1280 x 800 · 센서 잡음 없이 모았으므로 둘이 없으면
# "기준을 만든 뒤 장면 cam1_075 의 설정이 바뀌었습니다" 로 서지 않습니다. run.sh 에서 바꿀 수 있습니다.
ENV INTAKE_CAMERA_RESOLUTION=cam1=1280x800 \
    INTAKE_SENSOR_NOISE=off

EXPOSE 47613
ENTRYPOINT ["python", "-m", "intake_inspection.inspection_server", "--host", "0.0.0.0", "--port", "47613"]
