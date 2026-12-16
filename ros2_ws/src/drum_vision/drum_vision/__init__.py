"""drum_vision: 반입 드럼 검출 라이브러리 (Isaac Sim · ROS 2 를 import 하지 않는 순수 파이썬).

Isaac Sim 쪽 (isaacsim/scene/...) 과 ROS 2 노드 (ros2_ws/src/nuclear_intake) 가 같은 검출 코드를 쓰도록 한곳에 둡니다.
import 할 때는 numpy 만 있으면 됩니다. OpenCV · PyYAML · torch · timm · zxing-cpp 는 그것이 필요한 모듈 · 함수에서만 씁니다.

  verdicts        외형 · 오염 · 라벨 판정 합치기 (표준 라이브러리만)
  round_surface   Cam2 픽업 확인: 내려다본 깊이로 드럼 윗면 원의 중심 · 높이 · 기울기 (numpy)
  top_camera      재포장 공간 상단 RGB-D: 드럼 윗 테두리 · 기울기 · 발자국, 오버팩 입구, 덮개 볼트 구멍 (numpy, 허프 원만 OpenCV)
  depth_shape     외형 검사 형상 채널에 넣을 깊이 그림 · 드럼 영역 (numpy + OpenCV)
  label_reader    드럼 라벨 판독 (OpenCV + zxing-cpp)
  anomaly         이상 탐지 모델 AnomalyDINO · SubspaceAD · CFM 과 장면별 모델 묶음 (torch · timm)

오염 · 손상은 anomaly 의 모델 점수로만 판정합니다 (밝기 · 색 규칙 없음).
"""
__version__ = "0.1.0"
