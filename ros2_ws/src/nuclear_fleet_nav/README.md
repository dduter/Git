# nuclear_fleet_nav

순찰로봇(Isaac Sim `isaacsim/nova_carter`, `patrol_sim.sh`)을 ROS 2 노드로 제어하는 패키지입니다 (`project` 브랜치 `ros2_ws/src/nuclear_intake` 와 동일한 3단 계층 · 경계 토픽 규약).

- 순찰 전체를 관리하는 `/patrol/manager` 아래에 주행·도킹을 맡는 `/patrol/navigator`와 촬영·판정을 맡는 `/patrol/inspector`가 붙습니다.
- Isaac Sim은 센서 값 · 촬영 영상 파일 · 에어록 문 상태만 보내고, 받은 명령을 물리 스텝에 반영해 실행합니다 (판단은 하지 않습니다).
- 타 공정 패키지(`nuclear_interfaces`, `nuclear_manager` 등)에 전혀 의존하지 않으며 표준 ROS 2 메시지(`std_msgs/String` JSON, `std_msgs/Bool`, `std_srvs/Trigger`)로만 통신합니다.

```text
/patrol/manager          운전(start) · 정지(stop) · 비상정지(estop) · 리셋(reset), 하위 노드 종속성 표 판정, 기록 집계
├─ /patrol/navigator     Nav2 주행 · 2D LiDAR 정차/도킹 · 빈 구획 스캔 · 에어록 이중문 통과 · ALARA 안전 감시
└─ /patrol/inspector     마스트 2축 Pan-Tilt 촬영 요청 · OpenCV/ZXing 라벨 판독 · 2채널(상·하단) 선량 역산 · 단일 드럼 특정

선량 역산은 정차 위치마다 이웃 드럼을 '정상 공칭'으로 보고 빼기 때문에, 이웃에 이상 드럼이 있으면 센서가 멀수록 오차가 커집니다
(시뮬 부하와는 무관: 측정 경로는 해석식이고 거리 절단이 없음). `DoseReconciler`(`pallet_inspection.py`, 두 벌 동일)가 다른 정차 위치의
추정값을 이웃 값으로 써서 이를 줄입니다 (`PatrolInspectorEngine(reconcile_neighbor_dose=False)` 면 이전 동작).
이상 드럼 쪽 정차 위치를 먼저 지나갈 때 효과가 크고(정차 위치 +3 m 에서 평균 오차 23% → 10.5%), 나중에 지나가면 그보다 앞서 보고한
위치는 이상을 몰라 보고 시점의 효과가 제한됩니다. 같은 단(tier) 드럼 둘은 한 지점에서 분리되지 않아 평균으로 나오며 그 분리는 `localize_hot_drum` 이 합니다.

**수정 보고**: 새 정차 위치 측정이 들어올 때마다 이미 보고한 위치를 다시 계산해, 추정 표면 선량이 `max(0.3 mSv/h, 50%)` 이상 달라졌거나
기준 판정이 뒤집힌 것만 `/patrol/inspect/verdict` 에 `report_type: DOSE_REVISION`(INFO) 으로 냅니다. 이상 드럼 1~2개와 정차 위치 순서를
무작위로 둔 모의 시험에서 수정의 88~97% 가 실제에 더 가까워졌고, 판정이 뒤집힌 수정 중 '경보 해제'는 거의 전부 실제 정상이었습니다.
반면 '새 경보'는 대부분 틀렸습니다(정차 위치 +0.5 m 에서 4건 모두 오경보). 그래서 수정 보고는 경보를 새로 올리지 않고 기존 경보를 자동으로
해제하지도 않습니다 — 운영자가 보고 판단합니다. 대시보드의 '최근 점검'에는 이 수정 보고도 같은 목록에 들어갑니다.
Isaac Sim (PATROL_CONTROL=ros)   /patrol/sim/* 로 센서·촬영 값을 보내고 받은 명령을 다음 물리 스텝에 실행
```

## 구성

```text
nuclear_fleet_nav/
├── nuclear_fleet_nav/
│   ├── patrol_manager_node.py     /patrol/manager 노드 (entry point: manager)
│   ├── patrol_navigator_node.py   /patrol/navigator 노드 (entry point: navigator)
│   ├── patrol_inspector_node.py   /patrol/inspector 노드 (entry point: inspector)
│   ├── pallet_inspect_runner.py   LiDAR 도킹 · 에어록 직진 · inspector 위임 실행기
│   ├── patrol_topics.py           /patrol/* 및 /patrol/sim/* 토픽·서비스 이름
│   └── logic/                     rclpy 없이 쓰는 순수 파이썬 판단 (테스트 대상)
│       ├── planner.py             순찰 경로 · 우회 · 에어록 순서 계획
│       ├── safety.py              안전 감시기 · 워치독 · 종속성 판정기(PatrolDependencyEngine)
│       ├── docking.py             2D LiDAR 드럼 쌍 원 피팅 · 통로 벽 중앙 정렬
│       ├── inspection.py          촬영 위치 · 동적 매니페스트 · 2채널 선량 역산 · 단일 드럼 NNLS 특정
│       └── inspector.py           점검 세션 · 라벨 판독 · 정형 판정(PatrolInspectorEngine)
├── config/
│   ├── patrol.yaml                3노드 ROS 2 파라미터 (/patrol/{manager, navigator, inspector})
│   ├── nav2_patrol.yaml           Nav2 스택 파라미터 (/nova_carter 네임스페이스)
│   ├── facility_zones*.yaml       시설 · 슬롯 · 에어록 배치 (isaacsim/scene/facility/config 와 동기화)
│   └── drum_specs.yaml            드럼 · 선량 기준
├── maps/                          정적 점유 격자 지도 (generate_facility_map 생성)
├── launch/
│   ├── patrol.launch.py           ROS 2 3노드(/patrol/*) + Nav2 실행
│   ├── patrol_all.launch.py       Isaac Sim(patrol_sim.sh) + ROS 2 전체 한 줄 실행 (창 닫으면 전체 종료)
│   └── patrol_nav2.launch.py      하위 호환 런치 진입점
└── test/                          CPU 및 ROS 2 단위·통합 테스트
```

## 실행

```bash
# 빌드
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select nuclear_fleet_nav
source install/setup.bash

# 1) 한 줄 통합 실행 (Isaac Sim + Nav2 + /patrol 3노드)
ros2 launch nuclear_fleet_nav patrol_all.launch.py demo:=true auto_start:=true

# 2) Isaac Sim 과 ROS 2 를 따로 띄울 때
bash isaacsim/nova_carter/patrol_sim.sh --control ros --demo --cutaway-roof --no-decor
ros2 launch nuclear_fleet_nav patrol.launch.py demo:=true use_rviz:=true

# 3) 운전 · 정지 · 비상정지 · 리셋 · 지정 촬영면 재점검
ros2 service call /patrol/manager/start std_srvs/srv/Trigger
ros2 service call /patrol/manager/stop  std_srvs/srv/Trigger
ros2 service call /patrol/manager/estop std_srvs/srv/Trigger
ros2 service call /patrol/manager/reset std_srvs/srv/Trigger
ros2 topic pub --once /patrol/manager/command std_msgs/msg/String \
  '{data: "{\"action\":\"RECHECK\",\"target_viewpoints\":[\"B1_FRONT\"]}"}'
```

## 테스트

```bash
python3 -m pytest -q ros2_ws/src/nuclear_fleet_nav/test          # rclpy / Isaac Sim 없이 순수 로직 검사
# ROS 2 source 환경에서는 3노드 기동·전이 테스트까지 함께 실행됩니다.
```
