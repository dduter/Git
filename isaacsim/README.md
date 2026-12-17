# isaacsim

Isaac Sim에서 쓰는 에셋, USD, 시뮬레이션 코드입니다. `scene`은 공용 환경이고 나머지는 로봇 종류별 디렉토리입니다. 무엇을 어디에 두는지는 [최상위 README의 저장 규칙](../README.md#저장-규칙)을 따릅니다.

이 디렉토리와 `scene/`에는 `__init__.py`를 만들지 않습니다. 만들면 Isaac Sim의 `isaacsim` 파이썬 패키지를 가립니다.

## scene

공용 환경. 자세한 내용은 [scene/README.md](scene/README.md), 시설 씬은 [scene/facility/README.md](scene/facility/README.md).

```
scene/
├── facility/                     통합 시설 실행기, 공정 이벤트 기반 Cam1·Cam2·Cam3 검사
├── assets/                       개별 에셋, 폴더 하나가 에셋 하나
│   ├── drum_200l/                제염 시뮬레이션용 200L 드럼 (옆면 · 윗면이 서브셋 · UV · PBR 텍스처로 나뉨)
│   ├── drum_overpack_band/       200L 밴드 드럼(중준위·저준위 Code128 바코드·런타임 파손) + 320L 오버팩 USD 에셋
│   ├── wood_pallet/              산업용 팔레트 목재 PBR 텍스처
│   ├── steel_pallet/             저장고 강철 팔레트 체크판 PBR 텍스처
│   ├── overpack_320l_flange/     플랜지 볼트 체결형 320L 오버팩: 본체 · 뚜껑 · M16 볼트 · 조립 USD (tools/ 가 생성)
│   └── {props,robots,materials,sensors}/nvidia_*/   NVIDIA 공식 에셋 캐시 (Git 제외, 받아서 생성)
├── usd/
│   └── textures/                 시설 벽체·차폐벽·바닥·스테인리스 공용 PBR 텍스처
├── tools/                        USD 소프트웨어 PBR 미리보기 렌더러 (render_preview.py),
│                                 플랜지 오버팩 생성기 (build_flange_bolt_overpack.py 와 container_parts · usdkit · cylasset · texgen)
├── flange_closure/               플랜지 오버팩의 충돌 그룹, 120 Hz용 굵은 나사산, NVIDIA Factory · RealSense 캐시 스크립트, tests/
├── conveyor_diverter/            재생 버튼으로 도는 반입 라인 (intake_line.sh 하나로 실행, 기능은 INTAKE_* 환경 변수로 끔):
│                                 물리 벨트, 분기점 두 곳(우회 터널 · 제염)의 광전 센서(Lightbeam Sensor)와 스윙 암, 끝 구간 정지(끝 빔 → 벨트 정지), 드럼 투입,
│                                 모델 연동 실행 (diverter*.py, line_runtime.py, intake_line_behavior.py, build_intake_line.py, open_intake_line.py)
│                                 · 본선 끝 팔레타이저: ARM #1 이 드럼을 집어 팔레트에 쌓음 (palletizer*.py, pickup_camera.py, pallet_camera.py)
│                                 · 팔레트 교체: Forklift C 가 꽉 찬 팔레트를 저장 구역으로 (기본 forklift_c/goal_nav 주행, INTAKE_FORKLIFT_VEHICLE=forklift_b 면 forklift_b_cell.py 경유 forklift_b 제어), ARM #1 이 공급 컨베이어의 빈 팔레트 보충 (forklift_cell*.py, forklift_b_cell.py, config/forklift.yaml).
│                                 · pickup_guide.py: 벨트 끝 픽업 가이드 (깔때기 · 평행 레일 · 멈춤판, ARM #1 · ARM #2), steel_pallet_v2.py: v2 갈고리 진입구가 있는 강철 팔레트
│                                   주행 계산은 forklift_drive.py (--control ros 면 ROS 2 노드 forklift_node.py 가)
│                                 · 순찰: Nova Carter 를 함께 띄움 (nova_carter/intake_patrol.py, --patrol on|ros|off)
│                                 · 재포장: 우회 터널 굽이 · 핫셀 받침 정지 빔 · ARM #2 가 상단 RGB-D 카메라(못 쓰면 위치 측정 커튼)로 잰 자리에서 집어 오버팩에 넣음
│                                   (bypass_tunnel*.py, overpack_cell*.py, drum_locator*.py, repack_camera*.py, repack_runtime.py, overpack_kind.py)
│                                 · 덮개 · 볼트 체결: ARM #2 가 플랜지 오버팩에 덮개를 덮고 ARM #3 (P3020 + 볼트 러너)이 볼트 8 개를 조임 (lid_seal*.py, perf_probe.py)
│                                 · 제염 루프: 제염 드럼을 세척대에서 씻고 선량을 다시 재서 본선 · 우회 터널로 (decon_loop*.py, decon_runtime.py, config/decon.yaml)
│                                 · ROS 2 발행 (로봇 관절 상태 · 검사가 찍은 사진, ros_bridge.py) 과 ROS 2 제어 (--control, ros2_ws/src/nuclear_intake 의 노드, ros_control.py, monitor_taps.py)
│                                 · 궤적 계획을 프레임 밖에서: ROS 2 경로 계획 노드 (Isaac Sim 의 Lula IK, 다른 PC 도 됨) · 계산 프로세스
│                                   (plan_worker.py, plan_codec.py, plan_node.py, plan_node.sh, lula_ik.py), 볼트 머리 검출 스레드 (background.py),
│                                   PhysX 결과를 Fabric 에만 (physx_output.py)
│                                 config/, tests/, docs/ (설명 페이지: 동작 원리, ROS 2 구성 그래프, 허프 검출 확인)
├── intake_inspection/            반입 드럼 손상 · 오염 검사 (검출 코드는 ros2_ws/src/drum_vision, models/ · label_reader · repack_camera · workcell_vision 은 다시 내보냄): 드럼 구성(drum_mix.py), 오염 얼룩(contamination.py), 재생 중 모델 판정(inspection*.py, live_inspection.py), 센서 잡음(sensor_noise.py), 검사 카메라 두 대(시설 Cam1 자리 + 입구 위 D455, gate_camera*.py),
│                                 드럼 파손 5종(drum_damage*.py), 이상 탐지 모델(models/ 와 models.sh, 검사 기준 models/weights/inspection/), config/, tests/
├── monitoring/                   검사 모니터 (웹 화면, monitor_server.py): 반입 라인의 투입 · 촬영 · 판정 · 적재 · 재포장 단계를 드럼별로 보여 줌, tests/
├── forklift_nav/                 지게차 단독 주행 (forklift.sh): 반입 라인 맵에서 로봇팔 3 대를 빼고 Forklift B 만, AMR 지도 + 장면 장애물 격자에서
│                                 차체 크기를 지키는 Hybrid A* → Stanley · LQI · MPC (+ 도킹) + 속도 PID, 바닥에 격자 · 경로 그림, CPU · Isaac 실행기, config/, tests/
├── facility/                     43.2 m × 28 m 시설 씬 빌더와 실행기 (순찰 개편 + 북쪽 4 m 확장 맵)
│   ├── config/                   구역 · 드럼 규격 yaml (ros2_ws/src/nuclear_fleet_nav/config · ros2_ws/src/nuclear_manager/config 와 같은 내용)
│   ├── facility_builder.py 외    빌더, 자동문, 컨베이어, 팔레트, 평면도 렌더
│   ├── safety_fence.py           ARM #1 안전 펜스 기하 · 뮤팅 라이트 커튼 판정 (Isaac Sim 없이 import)
│   ├── estop_buttons.py          ARM #1 펜스 비상정지 버튼 모형 (위치 계산은 Isaac Sim 없이 import)
│   ├── sim_runner.py             Isaac Sim 실행 진입점
│   ├── test_facility.py          단위 테스트
│   └── tests/                    반입 라인 연결 · 팔레트 배치 · 작업 위치 비전 · 펜스 · 뮤팅 단위 테스트
├── launch/radiation.sh           방사선 필드 데모 실행
├── scripts/radiation_demo.py     방사선 필드와 계측기 프로브를 Isaac Sim에 그리는 코드
├── config/                       radiation.yaml, isaac.env
├── runtime/                      방사선 세기 계산 모델, 필드 노이즈, GM 계수관 계측기 모델
├── tests/                        방사선 모델 · 계측기 단위 테스트
├── artifacts/                    실행 산출물 (Git 제외)
├── RADIATION_DEMO.md             방사선 데모 조작법
└── requirements.txt              tools/ 실행용 파이썬 패키지
```

## nova_carter

순찰 로봇. [nova_carter/README.md](nova_carter/README.md).

```
nova_carter/
├── patrol_runtime.py             Nova Carter 스폰, 마스트 Pan-Tilt·1프레임 캡처·2채널 선량·에어록 런타임
├── ros_control.py                `/patrol/sim/*` 경계 (`PatrolSimControlLink`, 격리 rclpy.Context, 워치독·estop)
├── run_patrol_sim.py             순찰 단독 Isaac Sim 실행기
├── patrol_sim.sh                 순찰 시뮬레이션 실행 래퍼
├── carter_usd_setup.py           센서 끄기, ROS 2 네임스페이스, 마스트 카메라 USD 설정
├── inspection_camera_usd.py      On-Demand 스냅샷 촬영·라벨 부착
├── pallet_inspection.py          팔레트 촬영면·2채널 선량·단일 이상 드럼 역산
├── standalone_patrol_driver.py   비-ROS2 단독 순찰 데모 드라이버
├── intake_patrol.py              반입 라인 (intake_line.sh) 에 Carter 를 함께 띄우는 연결 (USD 얹기 · 재생 중 순찰 · 지게차와 서로 비킴)
├── label_worker.py               라벨·바코드 서브프로세스 판독기
├── config/ros_control.yaml       `/patrol/sim/*` 토픽·주기·워치독 설정
├── tests/                        CPU 단위 테스트 (`test_pallet_inspection.py`, `test_patrol_sim_control.py`)
├── assets/                       비어 있음 (.gitkeep)
└── usd/                          비어 있음 (.gitkeep)
```

로봇 USD는 Isaac Sim 내장 `Nova_Carter_ROS.usd`를 실행 중에 불러옵니다. ROS 2 쪽 순찰 및 MCR 비상 원격제어 오버라이드 코드는 `ros2_ws/src/nuclear_fleet_nav`에 있습니다.

## forklift_b

자율 무인 지게차 (ABB Flexley Stack AMR F702). [forklift_b/README.md](forklift_b/README.md).

```
forklift_b/
├── forklift_rig.py               무센서 자율 지게차 컨트롤러 및 무진동 1.36 m 슬랫형 물리 팔레트 빌더
├── forklift_safety.py            ISO 3691-4 안전 감독기, 3단계 바퀴 제염, 무센서 자율 경로 플래너
├── forklift_clearance.py         차체와 벽·기둥·팔레트 사이의 SAT 여유거리 검사기 (CPU 전용)
├── forklift_sensors.py           경량 2D LiDAR · 온디맨드 도킹 카메라 모듈
├── docs/                         지게차 제어 흐름 설명 문서 (forklift_flow.html)
├── test_forklift_b.py            CPU 단위 테스트
├── path_tracking/                빈 바닥 위 경로 추종 비교 · 벤치마크 (Pure Pursuit · Stanley · LQI · MPC · 도킹 · G2 · ILC): 궤적 생성, 기구학 · 외란 모델, 제어기, QP, 평가, CPU · Isaac 실행기, config/, tests/
├── lift_collision/               리프트 링크 충돌 형상 생성기 (원본 메시 → 볼록 조각), tests/
├── assets/
│   └── lift_collision/           생성된 볼록 조각 lift_collision.json, preview.png
├── usd/                          비어 있음 (.gitkeep)
└── artifacts/                    경로 추종 평가 결과 (Git 제외)
```

로봇 USD는 Isaac Sim 내장 `forklift_b.usd`를 불러옵니다. 중량 방사성 드럼 전도 방지를 위해 수동 원격제어(Teleop)는 두지 않고 무센서 자율 미션(`/forklift_b/mission_cmd`)으로만 운용합니다.

## forklift_c

NVIDIA 공식 에셋 Forklift C (Forklift B 보다 큼, 3.73 × 1.36 m) 와 목적지 명령 주행. [forklift_c/README.md](forklift_c/README.md).

```
forklift_c/
├── goal_nav/                     목적지 명령 주행 (goal_nav.sh): 명령 (TCP, send_goal.py) → 지금 자세에서 Hybrid A* (scene/forklift_nav) → 조향 제어기 (forklift_b/path_tracking) + 속도 PID.
│                                 목적지 이름 · 자세 (config/goal_nav.yaml), 애커먼 조향 · 바퀴 속도 모델, 가로채기 · 줄, Isaac · CPU 실행기, 에셋 캐시 스크립트, tests/
│                                 --ros: 같은 명령을 ROS 2 토픽으로도 (ros_link.py, 액션 노드는 ros2_ws/src/forklift_c/nuclear_forklift_goal_nav)
│                                 pallet_ops.py · isaac_plant.py: 반입 라인 팔레트 교체 임무 · 관절 구동 (scene/conveyor_diverter/forklift_drive.py · forklift_cell.py 가 씀)
├── assets/                       비어 있음 (.gitkeep)
├── usd/                          비어 있음 (.gitkeep). 받은 NVIDIA 에셋은 nvidia_forklift_c/ (Git 제외)
└── artifacts/                    실행 결과 (Git 제외)
```

로봇 USD 는 NVIDIA 에셋 서버의 `Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd` 를 실행 중에 참조합니다 (받아 두면 그 사본). 반입 라인 (`scene/conveyor_diverter/forklift_cell*.py`) 의 지게차도 기본으로 이 기종 · 주행을 쓰며, `INTAKE_FORKLIFT_VEHICLE=forklift_b` 로 `forklift_b` 제어기(`forklift_b_cell.py`)로 전환할 수 있습니다.

## fanuc_m900ib700e

로봇팔과 200L 드럼용 그리퍼 (`ARM #1`, `ARM #2`). [fanuc_m900ib700e/README.md](fanuc_m900ib700e/README.md).

```
fanuc_m900ib700e/
├── facility_arm_controller.py    양팔 고공 무충돌 기구학 플래너, 그리퍼 색상 동기화, 안전 실행기
├── test_facility_arms.py         시설 배치 기준 양팔 리치 · 무충돌 · 인터록 단위 테스트
├── assets/
│   ├── radial_gripper/           그리퍼 v1 URDF와 설계 사양 JSON (gripper/ 가 생성)
│   ├── radial_gripper_v2/        그리퍼 v2 URDF · JSON · OBJ 메시 · 미리보기 (gripper/ 가 생성, 시설 시뮬레이션 기본)
│   └── kinematics/               로봇 USD에서 뽑은 관절 사슬 JSON (motion/ 이 생성)
├── usd/
│   ├── m900ib700e/               로봇 USD + configuration/ + LICENSE
│   ├── radial_gripper/           그리퍼 v1 USD + configuration/
│   └── radial_gripper_v2/        그리퍼 v2 USD + configuration/
├── gripper/                      그리퍼 생성기, 가반하중 검사, tests/
├── motion/                       CPU 기구학, 관절 사슬 추출, tests/
├── sim/                          Isaac Sim 시험 스크립트 (test_gripper_g*.py 는 pytest가 아님)
└── artifacts/                    시험 로그 (Git 제외)
```

드럼과 오버팩은 `scene/assets/drum_overpack_band/`를 씁니다.

## doosan_p3020

플랜지 볼트 체결형 320L 오버팩의 M16 볼트 8개를 조이는 로봇팔 (Doosan P3020 + 볼트 러너 + 손목 RealSense D455). [doosan_p3020/README.md](doosan_p3020/README.md).

```
doosan_p3020/
├── assets/
│   ├── doosan_robot2/                  Doosan 공식 dsr_description2 의 P3020 URDF · xacro · mesh + LICENSE (수정 없는 사본)
│   ├── p3020_bolt_runner_description/  공구를 붙인 URDF · xacro · mesh · JSON (bolt_runner/ 가 생성)
│   └── COLCON_IGNORE                   루트 colcon build 에서 위 두 패키지를 제외
├── usd/p3020_bolt_runner/              로봇 + 공구 + D455 USD + configuration/
├── bolt_runner/                        공구 생성기, URDF → USD 임포트, URDF 기구학 · 중력 보상, tests/
├── sim/                                Isaac Sim 검증 (체결 · 인발 · 풀기, 손목 카메라), flange_bolt.sh
└── artifacts/                          검증 결과 (Git 제외)
```

오버팩은 `scene/assets/overpack_320l_flange/`를 씁니다. 시설 씬에는 아직 연결하지 않았습니다.

## kawasaki_rs080n

오버팩 뚜껑 픽업 · 안착 · 모듈형 체결 로봇팔 (`ARM #3`, Kawasaki RS080N). [kawasaki_rs080n/README.md](kawasaki_rs080n/README.md).

```
kawasaki_rs080n/
├── kawasaki_lid_controller.py    RS080N 6축 기구학, ARM #2↔#3 교대 구역 인터록, 뚜껑 픽업·안착·모듈형 체결 제어기
├── test_kawasaki_rs080n.py       기구학 · 하중 · 순차 핸드셰이크 단위 테스트
├── assets/kinematics/            공식 NVIDIA USD에서 추출한 6축 관절 사슬 JSON
└── usd/                          비어 있음 (.gitkeep, Isaac Sim 공식 에셋 참조)
```

## vision

시설 실행기(`scene/facility/sim_runner.py`)의 컨베이어 Cam1 판정 신호 (`conveyor_vision.py`). `fake` (가짜 판정, 기본) 또는 `ros2` (외부 노드의 판정을 기다림) 로 고릅니다 (`sim_runner.py --vision-backend`). 원래 저장소의 YOLO 백엔드와 가중치(`models/best.pt`)는 뺐습니다.

```
vision/
├── conveyor_vision.py            판정 신호 백엔드 (fake · ros2)
└── test_conveyor_vision.py       단위 테스트
```
