# docker

도커 이미지를 한곳에 모았습니다. 빌드 맥락은 저장소 루트이므로 이 저장소만 있으면 어느 PC 에서든 `build.sh` 로 이미지를 만들고
`run.sh` 로 컨테이너를 띄울 수 있습니다.

```
docker/
├── Dockerfile                  게이트 검사 카메라 노드 이미지 (ROS 2 jazzy + 외형 모델 + 라벨 판독, GPU)
├── Dockerfile.dockerignore     빌드 맥락에서 COPY 하는 것만 남김 (BuildKit)
├── entrypoint.sh               ROS 2 · 작업 공간을 불러오고 모델 패키지 (/opt/venv) 를 노드의 파이썬에 보이게 함
├── build.sh                    이미지 만들기 (nuclear-intake-cameras:latest)
├── run.sh                      컨테이너 실행 (ros2 launch nuclear_intake gate_cameras.launch.py)
├── run_ros_pc.sh               ROS PC 원클릭 통합 실행 (카메라 Docker + bringup.launch.py + 종료 시 자동 정리)
└── inspection_server/          (예전) 검사 서버 이미지. Isaac Sim 안에서 검사하는 --control local 실행에서만 씀
    ├── Dockerfile, Dockerfile.dockerignore, build.sh, run.sh
```

## 게이트 검사 카메라 노드 (`docker/`)

`intake_line.sh --control ros` (cams 포함) 로 돌리면 검사 서버를 띄우지 않습니다. Isaac Sim 은 찍은 영상을 ROS 2 토픽으로
보내기만 하고, 이 컨테이너의 cam1 · entrance 노드가 영상을 받아 모델을 직접 돌려 판정합니다. 파일 경로는 주고받지 않으므로
Isaac Sim 과 다른 PC 에서 돌려도 됩니다.

```
Isaac Sim PC                                         ROS PC (이 컨테이너)
  /intake/cam1/rgb · depth       (sensor_msgs/Image)   ─>  cam1 노드     ─ 외형 (AnomalyDINO + 형상 채널) · 라벨 판독
  /intake/entrance/rgb · depth   (sensor_msgs/Image)   ─>  entrance 노드 ─ 외형
  /intake/sim/captures           (찍은 일: 드럼 · 장면 · image_stamp)
  /intake/sim/manifest           (반입 목록, latched)
  /intake/sim/layout             (장면 · 판정기 설정 · 영상 토픽, latched)
                                                       <─  /intake/<카메라>/verdict (DrumVerdict) -> conveyor 노드
                                                       <─  /intake/<카메라>/inspection_reply (이상 맵 · 판독 그림) -> 모니터 브리지
```

판정 코드는 `ros2_ws/src/drum_vision/drum_vision/inspector.py` 입니다 (검사 서버와 같은 코드). 노드는
`ros2_ws/src/nuclear_intake/nuclear_intake/camera_node.py` · `logic/gate_inspection.py` 입니다.

### 다른 PC 에서 준비할 것 (필수 설치 및 빌드 명령어)

1. 저장소를 받아 옵니다.
   ```bash
   git clone <저장소_URL>
   cd rokey_project_b1_pjt3
   ```
2. Docker 와 NVIDIA Container Toolkit 을 설치합니다 (NVIDIA 드라이버 570 이상 필요, RTX 50 계열 포함).
   ```bash
   # Docker 설치 (미설치 시)
   sudo apt-get update && sudo apt-get install -y docker.io docker-buildx-plugin
   sudo usermod -aG docker "$USER"   # 적용을 위해 재로그인 필요

   # nvidia-container-toolkit 설치 및 Docker GPU 런타임 등록
   sudo apt-get install -y nvidia-container-toolkit
   sudo nvidia-ctk runtime configure --runtime=docker
   sudo systemctl restart docker

   # GPU 인식 확인
   docker run --rm --gpus all ubuntu nvidia-smi
   ```
3. 호스트 PC 의 ROS 2 Jazzy 및 워크스페이스 필수 패키지를 설치하고 빌드합니다 (`run_ros_pc.sh` 실행용).
   ```bash
   # ROS 2 Jazzy 기본 · Nav2 · RMW · 빌드 도구 (ROS 2 Jazzy 저장소 등록 후)
   sudo apt-get update && sudo apt-get install -y \
     ros-jazzy-desktop \
     ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
     ros-jazzy-rmw-fastrtps-cpp \
     python3-colcon-common-extensions python3-rosdep \
     python3-yaml python3-flask python3-numpy python3-opencv

   # 워크스페이스 의존성 설치 및 빌드
   source /opt/ros/jazzy/setup.bash
   cd ros2_ws
   rosdep update && rosdep install --from-paths src --ignore-src -r -y
   colcon build --symlink-install
   cd ..
   ```
4. 모델 기준 폴더를 내려받거나 옮겨 옵니다: 현재 `main` (`M7` 120드럼) 기준 가중치 묶음은 [Google Drive](https://drive.google.com/file/d/1iPSRU05GG9-5nmAhviLrrMEl0g-loiCS/view?usp=drive_link)에서 받아 아래처럼 풀어 둡니다 (`hub/` + `inspection/`). 다른 자리면 `INTAKE_WEIGHTS_DIR=<폴더>` 로 줍니다.
   ```bash
   mkdir -p isaacsim/scene/intake_inspection/models/weights
   tar -xf ~/Downloads/m7_weights_slim.tar -C isaacsim/scene/intake_inspection/models/weights
   ```
   기준을 새로 만들 때는 Isaac Sim PC 에서 `intake_line.sh --calibrate-only` 로 만듭니다 (영상을 모으는 데 Isaac Sim 이 필요).
   이미지에는 가중치를 넣지 않습니다.

### 이미지 만들기

```bash
bash docker/build.sh                    # nuclear-intake-cameras:latest (처음에는 torch 를 받느라 오래 걸리고 수 GB)
bash docker/build.sh --no-cache         # 나머지 인자는 docker build 에 그대로
NUCLEAR_INTAKE_IMAGE=이름:태그 bash docker/build.sh
```

노드 코드 (`ros2_ws/src/nuclear_intake`, `drum_vision` 등) 를 바꾸면 이미지를 다시 만듭니다 (코드는 이미지 안에 복사됨).
파이썬 패키지는 검사 서버의 모델용 venv 와 같은 판입니다 (torch 2.7.0+cu128, torchvision 0.22.0, timm 1.0.32, OpenCV
4.11.0.86, scipy 1.15.3, Pillow 11.3.0, zxing-cpp 3.2.2). numpy 는 ROS 2 jazzy 의 1.26 입니다.

### 실행

```bash
bash docker/run.sh                      # 포그라운드 (Ctrl+C 로 멈춤), ROS_DOMAIN_ID 129
bash docker/run.sh -d                   # 백그라운드: docker logs -f nuclear-intake-cameras-129 / docker stop nuclear-intake-cameras-129
ROS_DOMAIN_ID=130 bash docker/run.sh
bash docker/run.sh -- ros2 topic list   # -- 뒤의 명령을 launch 대신 (예: -- bash)
```

| 환경 변수 | 기본 | 뜻 |
| --- | --- | --- |
| `ROS_DOMAIN_ID` | 129 | Isaac Sim (`intake_line.sh --ros-domain`) 과 같게 |
| `RMW_IMPLEMENTATION` | rmw_fastrtps_cpp | Isaac Sim 과 같게 |
| `INTAKE_WEIGHTS_DIR` | 저장소의 `isaacsim/scene/intake_inspection/models/weights` | 기준 폴더 (`/weights` 로 읽기 전용) |
| `INTAKE_GPUS` | all | `docker run --gpus` 값. none 이면 GPU 없이 (판정이 아주 느려 게이트 판정이 늦음) |
| `FASTDDS_BUILTIN_TRANSPORTS` | UDPv4 | 컨테이너와 호스트 사이에 공유 메모리를 쓰지 않음 |
| `NUCLEAR_INTAKE_IMAGE` | nuclear-intake-cameras:latest | 이미지 |

컨테이너는 호스트 네트워크 (`--network host`) 로 붙고, 이 PC 의 사용자 id 로 돕니다. 판정기는 처음 layout 을 받을 때
불러옵니다 (수십 초). 그 전에 온 드럼은 `server_ok false` 로 판정되고 conveyor 노드는 드럼에 정해 둔 값을 씁니다.

### 한 번에 돌리는 순서

```bash
# 1) Isaac Sim PC
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros        # 검사 서버를 띄우지 않음

# 2) ROS PC (카메라 DINO Docker + ROS 2 제어 · 대시보드 · 모니터 · 순찰 · 지게차 원클릭 실행)
bash docker/run_ros_pc.sh
```

- `Ctrl+C` 로 종료하면 백그라운드로 띄운 카메라 Docker 컨테이너(`nuclear-intake-cameras-129`)도 함께 자동 종료됩니다.
- 대시보드 접속: `http://<ROS_PC_IP>:8090` (SCADA 관제), `http://<ROS_PC_IP>:47615` (반입 라인 모니터). 별도 대시보드 PC 없이 발표용 브라우저에서만 접속하면 됩니다.
- 따로 띄우고 싶을 때는 아래처럼 두 터미널로 나눌 수 있습니다:
  ```bash
  bash docker/run.sh                                                          # cam1 · entrance (모델, GPU)
  ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false   # 나머지 노드 전부 (호스트 ROS 2)
  ```

확인: `ros2 topic hz /intake/cam1/rgb` (드럼마다 몇 장), `ros2 topic echo /intake/cam1/verdict`, 컨테이너 기록의
`판정기 준비` · `드럼 #N cam1 판정` 줄.

### 네트워크

- 두 PC 는 같은 `ROS_DOMAIN_ID` · RMW 를 쓰고 서로 멀티캐스트 (DDS 찾기) 가 되어야 합니다 (방화벽).
- 영상 한 장이 약 2.8 MB (Cam1 800 x 500 rgb8 1.2 MB + 32FC1 1.6 MB, 2026-12-16 전 1280 x 800 은 2.56 배) 라 UDP 로 조각나 갑니다. 놓치는 조각이 많으면 받는 PC 의 소켓 버퍼를
  늘립니다 (예: `sudo sysctl -w net.core.rmem_max=33554432 net.core.rmem_default=33554432`).

## 검사 서버 (`docker/inspection_server/`)

Isaac Sim 안에서 검사하는 실행 (`--control local`) 에서, 모델용 venv 대신 도커로 검사 서버를 띄울 때만 씁니다. 요청이 영상을
파일 경로로 보내므로 Isaac Sim 과 같은 PC 에서 돌립니다.

```bash
bash docker/inspection_server/build.sh       # drum-vision-inspection:latest
bash docker/inspection_server/run.sh         # 포트 47613
INTAKE_INSPECTION_SERVER=external bash isaacsim/scene/conveyor_diverter/intake_line.sh
```

## 출처 · 라이선스

바탕 이미지 `ros:jazzy-ros-base` (Open Robotics, Apache-2.0), `pytorch/pytorch:2.7.0-cuda12.8-cudnn9-runtime` (검사 서버,
BSD-3-Clause). 모델 코드의 출처는 `ros2_ws/src/drum_vision/drum_vision/anomaly/licenses/` 에 있습니다.
