# nuclear_vision

Cam1 영상을 받아 저준위 드럼(`drum_low`, B)과 중준위 드럼
(`drum_intermediate`, A)을 판정하는 ROS 2 Jazzy 패키지입니다. 모델은 저장소에
있는 팀의 YOLOv8 가중치 `isaacsim/vision/models/best.pt`를 사용합니다.
패키지의 라이선스는 MIT이며, 추론 의존성은 [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)를 사용합니다.

저장소 루트에서 ROS 2 워크스페이스를 빌드한 뒤 실행합니다. Isaac Sim과 GPU
메모리를 공유하지 않도록 추론은 CPU에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install ultralytics 'numpy<2' 'opencv-python<4.12'
ROS_DOMAIN_ID=59 .venv/bin/python install/nuclear_vision/lib/nuclear_vision/scanner_node \
  --ros-args -p weights:="$PWD/isaacsim/vision/models/best.pt"
```

- `/facility/scanner/image`는 `sensor_msgs/Image`의 BGR8 Cam1 프레임입니다.
  이 요청 토픽은 `header.frame_id`에 정차 중인 드럼 ID를 담습니다.
- `/facility/scanner/verdict`는 동일 ID, 등급, 모델 클래스 및 신뢰도를 담은
  JSON 문자열입니다. 검출이 없으면 등급을 비워 시뮬레이터의 기존 센서 분기
  규칙을 적용합니다. 추론 자체가 실패하면 시뮬레이터가 다시 영상을 보냅니다.

전체 구성은 [시설 실행 절차](../../isaacsim/scene/facility/README.md#ros-2-통합-실행)를 참고하세요.
