# rokey_b1 — 반입 라인 정리본

방사성폐기물 드럼을 인수·분류·오버팩·저장하는 시설을 Isaac Sim으로 만들고, 그 안에서 로봇을 움직이는 프로젝트입니다. `rokey_project_b1_pjt3` 저장소(`project_wonjun` 작업 트리, 2026-12-16)에서 **반입 라인 (`isaacsim/scene/conveyor_diverter/intake_line.sh`) 과 지게차 단독 주행 · Forklift C 목적지 주행을 돌리는 데 필요한 것만** 골라 옮긴 디렉토리입니다. 이 디렉토리에서 바로 실행합니다 (아래 "실행").

- 버전 이름으로 나누지 않습니다. 원래 저장소의 `intake_v2.sh` ~ `intake_v6.sh` 는 `intake_line.sh` 하나가 되었고 (원래의 v6 와 같은 라인 · 검사 기준), 재생용 USD · 기록 · 검사 기준 · 영상 폴더 이름에도 버전을 붙이지 않습니다.
- YOLO 드럼 종류 분류는 쓰지 않아 뺐습니다 (드럼 종류는 OpenCV 라벨 판독기가 읽음).

- Isaac Sim 5.1, ROS 2 Jazzy (`ROS_DOMAIN_ID=129`)
- Isaac Sim 쪽은 `isaacsim/`, ROS 2 패키지는 `ros2_ws/src/`에 둡니다 (`ros2_ws/` 가 colcon 워크스페이스).
- 맵: 43.2 × 28 m. project 브랜치의 순찰 개편 (순찰 에어록 · 저장 구역) 위에 minjin 브랜치의 북쪽 4 m 확장 (본선 y 24.00, 빈 팔레트 공급 벨트)을 합쳤습니다. minjin 의 지게차 로직(계획기 · 센서)은 넣지 않았고, 반입 라인 지게차는 Forklift C 기종에 우리 목적지 주행(`forklift_c/goal_nav`)을 씁니다. 순찰 Nova Carter 도 반입 라인과 함께 뜹니다.

## 현재 구성

```
rokey_b1/
├── README.md                 이 문서
├── AGENTS.md                 코딩 에이전트용 저장 규칙
├── CLAUDE.md                 Claude Code가 AGENTS.md를 읽게 하는 한 줄
├── isaacsim/                 Isaac Sim 쪽: 에셋, USD, 시뮬레이션 코드
│   ├── scene/                공용 환경: 드럼·오버팩 에셋, 시설 씬 · 맵, 방사선 필드 · 계측기, 반입 검사(Cam1 · 입구 카메라 · 이상 탐지 모델), 반입 컨베이어 라인 (intake_line.sh), 검사 모니터, 지게차 단독 주행 (forklift_nav)
│   ├── nova_carter/          순찰 로봇 (시설 실행기 sim_runner.py 가 import)
│   ├── forklift_b/           무인 지게차 (팔레트 교체, 리프트 충돌 형상, 경로 추종 제어기 path_tracking)
│   ├── forklift_c/           NVIDIA 공식 Forklift C: 목적지 명령 → Hybrid A* 계획 → 추종 (반입 라인 지게차 코드와 따로)
│   ├── fanuc_m900ib700e/     양팔 로봇팔(ARM #1·#2) + 200L 드럼 방사상 4갈고리 그리퍼
│   ├── kawasaki_rs080n/      오버팩 뚜껑 로봇팔 제어기 (시설 실행기가 import)
│   ├── doosan_p3020/         볼트 러너 로봇팔 (반입 라인 ARM #3, 플랜지 오버팩 M16 볼트 체결)
│   └── vision/               컨베이어 Cam1 판정 신호 (시설 실행기가 import, fake · ros2)
├── docker/                   도커 이미지: 게이트 검사 카메라 노드 (ROS 2 + 모델, GPU. build.sh · run.sh · run_ros_pc.sh), inspection_server/ (--control local 용 검사 서버)
└── ros2_ws/                  ROS 2 colcon 워크스페이스 (여기서 colcon build, build · install · log 는 커밋하지 않음)
    └── src/                  ROS 2 패키지
        ├── doosan_p3020/
        │   └── nuclear_bolt_fastening/   ARM #3 오버팩 볼트 체결 노드 (반입 라인)
        ├── forklift_c/
        │   └── nuclear_forklift_goal_nav/   Forklift C 목적지 주행 액션 노드
        ├── nova_carter/
        │   └── nuclear_patrol_kg/   순찰 지식그래프 (점검 기록 재생 · 위치 판정 근거 · 이력 비교 · 관제 Q&A)
        ├── drum_vision/          Isaac Sim 쪽과 ROS 2 노드가 함께 쓰는 검출 라이브러리 (순수 파이썬)
        ├── nuclear_dashboard/    드럼 DB (SQLite drums.db) 노드 + 웹 대시보드 (:5000), 순찰 지식그래프 조회
        ├── nuclear_interfaces/   공용 msg · srv · action
        ├── nuclear_fleet_nav/    Nova Carter Nav2 순찰 및 MCR 비상 원격제어, Nav2 지도 (maps/facility.pgm)
        ├── nuclear_intake/       반입 라인 ROS 2 제어 (manager → conveyor → 카메라 · ARM, Isaac Sim 반입 라인과 연결)
        ├── nuclear_intake_monitor_bridge/   반입 라인 ROS 2 제어의 검사 결과를 검사 모니터(웹 화면)로 넘기는 노드
        └── nuclear_manager/      시설 오케스트레이션, 규정 검증, 웹 관제 대시보드
```

| 경로 | 내용 | 문서 |
| --- | --- | --- |
| `isaacsim/scene` | 200L 밴드 드럼(중준위·저준위 Code128 바코드·10자리 일련번호·런타임 파손), 320L 차폐 오버팩(`"재검출 필요"` 스티커 + 분리형 덮개), 팔레트·시설 공용 PBR 텍스처, USD 미리보기 렌더러, 방사선 필드 표시 데모(필드 노이즈, GM 계수관 계측기 모델) | [README](isaacsim/scene/README.md) |
| `isaacsim/scene/assets/overpack_320l_flange`, `isaacsim/scene/flange_closure` | 플랜지 볼트 체결형 320L 오버팩(본체 + 뚜껑 + M16 볼트 8개, SDF 나사산)과 그 충돌 그룹 · NVIDIA 에셋 캐시 스크립트. 시설 씬에는 아직 쓰이지 않음 | [README](isaacsim/scene/README.md) |
| `isaacsim/scene/intake_inspection` | 반입 게이트 드럼 손상 검사: 스캐너 게이트 기둥과 입구 위에 단 RealSense D455 두 대(컬러 + 깊이)와 DINO 계열 이상 탐지 모델 3종(AnomalyDINO · SubspaceAD · CFM). 드럼 파손 5종 생성(`drum_damage*.py`), 반입 라인 재생 중 모델 판정 (검사 서버), 반입 드럼 구성(파손 · 겉면 오염 · 등급 · 선량 이상치를 확률과 시드로), 오염 얼룩 표현(`contamination.py`), 깊이 그림으로 파손과 오염을 가르는 형상 채널, 받아 온 OpenCV 라벨 판독기 포함. 검사 기준은 드럼 자리를 흔들어 모은 영상으로 만든 것 (`models/weights/inspection/`) | [README](isaacsim/scene/intake_inspection/README.md) |
| `isaacsim/scene/conveyor_diverter` | 재생 버튼으로 도는 반입 컨베이어 라인 (`intake_line.sh`): 본선과 두 분기(우회 터널, 제염)의 물리 벨트(표면 속도), 분기점마다 광전 센서(Isaac Sim Lightbeam Sensor) 3개와 스윙 암, 확률 · 시드로 뽑은 드럼 투입. 파손 → 첫 분기, 파손 아닌 오염 → 둘째 분기, 선량 초과 → 첫 분기. 본선 끝(픽업 지점)에서는 끝 빔에 걸리면 끝 구간 벨트만 서서 드럼이 멈춰 기다리고, ARM #1 (FANUC M-900iB/700E + 갈고리 그리퍼)이 집어 등급별 팔레트에 쌓음. 팔레트가 차면 Forklift C 가 청정 자동문을 지나 저장 구역으로 옮기고 (`forklift_c/goal_nav` 의 Hybrid A* + MPC) ARM #1 이 팔레트 공급 컨베이어 끝의 빈 강철 팔레트(`steel_pallet_v2.py`)를 v2 갈고리로 집어 적재 자리에 놓음 (`forklift_cell*.py`). ARM #1 둘레 안전 펜스의 지게차 출입구는 뮤팅 라이트 커튼이고, 커튼이 무언가를 감지하는 동안 ARM #1 은 멈춤. 지게차는 적재 자리에서 팔레트를 든 뒤 2.50 m 곧게 후진해 나옴. 팔레트에 놓은 드럼은 라벨이 바깥을 봄. 벨트 끝 픽업 가이드(`pickup_guide.py`)로 드럼이 늘 같은 자리에 섬. 순찰 Nova Carter 도 함께 띄워 저장 구역 · 순찰 에어록을 돌고, 지게차가 임무 중이면 가까운 순찰 에어록 안으로 비켜 섬 (`nova_carter/intake_patrol.py`, `--patrol on|ros|off`). 첫 분기 드럼은 우회 터널 굽이를 돌아 핫셀 받침에 서고, ARM #2 가 위치 측정(상단 RGB-D 카메라, 못 쓰면 광전 센서 커튼)으로 잰 자리에서 집어 플랜지 오버팩에 넣은 뒤 덮개를 덮고, ARM #3 (P3020 + 볼트 러너)이 체결 정지 지점에서 볼트 8 개를 조여 출구 도크로 내보냄. 제염 분기 드럼은 제염 부스 세척대에서 씻고(오염은 코드에서 지움) 선량을 다시 재서 2.0 mSv/h 이상이면 우회 터널, 미만이면 본선으로 합류 (`decon_loop*.py`, ROS 모드에서도 설비 내부 제어는 Isaac Sim). 재생하는 동안 로봇 관절 상태와 검사가 찍은 사진을 ROS 2 로 보내고 (도메인 129), `--control ros` 면 본선 · 검사 카메라 판정 · ARM #1 · #2 · #3 작업 · 터널 · 오버팩 레인 · Forklift C 주행 계산 (`forklift_node.py`) · 순찰 (Nav2) 을 ROS 2 노드가 제어함 (기본은 `--control local`, Isaac Sim 안에서). 내보낸 시설 USD 위에 얹은 USD 로 돌며 시설 실행기와는 별개 | [README](isaacsim/scene/conveyor_diverter/README.md) |
| `isaacsim/scene/facility` | 43.2 m × 28 m 차폐 시설 씬 빌더와 실행기(`sim_runner.py`, `--fast-dev` 지원). Cam1 판정 신호와 Cam2 픽업·Cam3 뚜껑 안착 검사, 로봇팔·지게차 공정, 저장 구역, ARM #1 안전 펜스 · 뮤팅 라이트 커튼(`safety_fence.py`) | [README](isaacsim/scene/facility/README.md) |
| `isaacsim/scene/forklift_nav` | 지게차 단독 주행 (`forklift.sh`): 반입 라인 맵에서 로봇팔 3 대를 빼고 Forklift B 만 두고, 무작위 자리에서 AMR 지도 (+ 팔레트 · 닫힌 문 · 장면 충돌체) 로 차체 크기를 지키는 Hybrid A* 경로를 만들어 Stanley · LQI · MPC (+ 도킹 자세 제어, 조향) + 속도 PID (구동) 로 팔레트 앞까지 감. 팔레트 A · B 는 옵션, 곡률이 이어지는 궤적 (`--smooth`), 바닥에 격자 · 계획 경로 그림 | [README](isaacsim/scene/forklift_nav/README.md) |
| `isaacsim/nova_carter` | Nova Carter 순찰 물리 런타임(`patrol_runtime.py`), `/patrol/sim/*` ROS 2 경계(`ros_control.py`, `config/ros_control.yaml`), 순찰 단독 실행기(`run_patrol_sim.py`, `patrol_sim.sh`), 마스트 Pan-Tilt 카메라·2채널 선량·라벨 촬영 모듈, 반입 라인에 함께 띄우는 연결(`intake_patrol.py`) | [README](isaacsim/nova_carter/README.md) |
| `isaacsim/forklift_b` | ABB Flexley F702 무인 지게차 무센서 자율 주행 · 안전 감독기, 무진동 1.36 m 슬랫형 물리 팔레트, 3단계 바퀴 제염 인터록 (수동 원격제어 제외). 빈 바닥 위 경로 추종 방법 비교 · 벤치마크 (`path_tracking/`: Pure Pursuit · Stanley · LQI · 외란 추정 MPC · 도킹 자세 제어 · G2 경로 · ILC). 리프트 링크 충돌 형상을 원본 메시 모양의 볼록 조각으로 (`lift_collision/` → `assets/lift_collision/`) | [README](isaacsim/forklift_b/README.md) |
| `isaacsim/forklift_c` | NVIDIA 공식 Forklift C (3.73 × 1.36 m, 앞 고정 바퀴 + 뒤 애커먼 조향 바퀴 둘) 목적지 명령 주행 (`goal_nav/goal_nav.sh`): 목적지는 이름으로만 정해 두고 (`config/goal_nav.yaml`, facility_zones 의 팔레트 · 스택 · 저장 칸 · 대기 자리), TCP 명령 (`send_goal.py`) 이 오면 지금 자세에서 AMR 지도 격자 위 Hybrid A* (`scene/forklift_nav`) 로 계획해 MPC 등 (`forklift_b/path_tracking`) + 속도 PID 로 따라감. 가로채기 · 줄 세우기 · 출발 자세 빼내기, Isaac Sim 없이 기구학 모델로도 (`--cpu`). `--ros` 면 같은 명령을 ROS 2 로도 받음 (액션 노드는 `ros2_ws/src/forklift_c/nuclear_forklift_goal_nav`). 반입 라인 팔레트 교체 (`forklift_cell`) 도 이 주행을 씀 (`pallet_ops.py` · `isaac_plant.py`) | [README](isaacsim/forklift_c/README.md) |
| `isaacsim/fanuc_m900ib700e` | FANUC M-900iB/700E 로봇 USD, FANUC 옐로우/블랙 동기화 방사상 4갈고리 그리퍼, 고공 무충돌 기구학 플래너(`ARM #1`, `ARM #2`), Isaac Sim 시험 스크립트 | [README](isaacsim/fanuc_m900ib700e/README.md) |
| `isaacsim/kawasaki_rs080n` | Kawasaki RS080N(`ARM #3`, 80 kg · 2.10 m) 6축 기구학, `ARM #2↔#3` 교대 구역 인터록, 320L 오버팩 뚜껑 픽업 · 정밀 안착 · 모듈형 체결 제어기 | [README](isaacsim/kawasaki_rs080n/README.md) |
| `isaacsim/doosan_p3020` | Doosan P3020 + 임팩트 볼트 러너 + 손목 RealSense D455. URDF · xacro 설명 패키지, 로봇 USD, 볼트 8개 체결 · 인발 · 풀기 검증과 손목 카메라 검증 | [README](isaacsim/doosan_p3020/README.md) |
| `isaacsim/vision` | 시설 실행기의 컨베이어 Cam1 판정 신호 (`conveyor_vision.py`): `fake` (가짜 판정) 또는 `ros2` (외부 노드의 판정을 기다림) | 아래 isaacsim README |
| `ros2_ws/src/nuclear_interfaces` | 프로젝트 공용 인터페이스. msg 7개, srv 2개, action 6개 (`ament_cmake`) | 없음 |
| `ros2_ws/src/nuclear_fleet_nav` | Nova Carter 3노드 순찰 제어(`/patrol/manager` → `/patrol/navigator` · `/patrol/inspector`), `logic/` 순수 판단 모듈, 정적 맵 생성, 2채널 선량 역산 및 원클릭 런처(`patrol_all.launch.py`) (`ament_python`) | [README](ros2_ws/src/nuclear_fleet_nav/README.md) |
| `ros2_ws/src/nuclear_intake` | 반입 라인 ROS 2 제어: 중앙 `nuclear_manager` (운전 · 비상 정지 · 투입 정책 · 드럼 기록, `/intake/manager/*`) 아래 conveyor 노드가 Isaac Sim (`intake_line.sh --control ros`)의 센서 값으로 본선 · 끝 구간 벨트, 분기 암, 투입, 게이트 경로, 터널 · 오버팩 레인을 정하고, 그 아래 카메라 노드(cam1 · entrance · cam2, `DrumVerdict`. cam1 · entrance 는 Isaac Sim 이 토픽으로 보낸 영상을 받아 외형 모델 · 라벨 판독기를 직접 돌림, 검사 서버 없음. 보통 `docker/` 이미지로 띄움)와 ARM #1 · ARM #2 노드(`IntakeArmTask` 액션)를 둠. ARM #1 · ARM #2 궤적 계획은 경로 계획 노드(`planner.launch.py` 가 `isaacsim/scene/conveyor_diverter/plan_node.sh` 를 띄움, Isaac Sim 의 Lula IK, 다른 PC 도 됨)가, Forklift C 팔레트 교체 주행 (임무 · Hybrid A* · MPC · 양보) 은 주행 노드(`forklift.launch.py` 가 `forklift_node.py` 를 띄움, 다른 PC 도 됨)가 하고, 순찰 (`nuclear_fleet_nav patrol.launch.py`) 도 함께 띄움. 전체 실행은 `intake_all.launch.py` (`ament_python`) | [README](ros2_ws/src/nuclear_intake/README.md) |
| `ros2_ws/src/nuclear_intake_monitor_bridge` | 반입 라인 웹 브리지 (검사 모니터 브리지) 노드 `monitor_bridge`: 받는 것은 모두 `nuclear_manager` 를 거쳐 옴 (`/manager/monitor/*`). ROS 2 제어에서 검사 모니터(`isaacsim/scene/monitoring`, 따로 띄움)에 붙는 유일한 쪽. Isaac Sim 이 `/intake/sim/monitor` 로 낸 이벤트(투입 · 촬영 · 나감 · 실시간 영상 · 적재 · 재포장 단계)와 카메라 노드의 판정(외형 이상 맵 · 모델 배율, OpenCV 라벨 판독, 그림은 메시지에 실음), conveyor 노드의 게이트 판정, Cam2 픽업 확인을 모니터의 feed 형식으로 보냄. `intake.launch.py` 가 함께 띄움 (`ament_python`) | [README](ros2_ws/src/nuclear_intake_monitor_bridge/README.md) |
| `ros2_ws/src/drum_vision` | 반입 드럼 검출 라이브러리 (외형 이상 탐지 AnomalyDINO · SubspaceAD · CFM, OpenCV 라벨 판독, 상단 카메라 깊이 추정, Cam2 윗면 원 맞춤). Isaac Sim 쪽과 ROS 2 노드가 함께 import 하는 순수 파이썬 (`ament_python`, `pip install -e` 도 됨). 검사 서버 · ROS 2 카메라 노드가 같은 판정기 (`inspector.py`) 를 씀 | [README](ros2_ws/src/drum_vision/README.md) |
| `ros2_ws/src/doosan_p3020/nuclear_bolt_fastening` | ARM #3 (Doosan P3020 + 볼트 러너) 볼트 체결 노드 `arm3`: 반입 라인 (`intake_line.sh --control ros`)의 체결 정지 지점에 선 오버팩에 볼트 8 개를 대각 순서로 조이도록 작업 명령을 보내고, 다시 조이기 · 그만두기 · 체결 판정을 함 (`IntakeArmTask` 액션, task `fasten`). conveyor 노드 아래 (`ament_python`) | [README](ros2_ws/src/doosan_p3020/nuclear_bolt_fastening/README.md) |
| `ros2_ws/src/forklift_c/nuclear_forklift_goal_nav` | Forklift C 목적지 주행 액션 노드 `goal_nav`: `/forklift_c/navigate` (`ForkliftNavigate`, 목적지 이름 또는 자세 · 줄 세우기 · 취소) 를 받아 Isaac Sim (`isaacsim/forklift_c/goal_nav/goal_nav.sh --ros`) 에 `/forklift_c/sim/*` JSON 토픽으로 명령을 보내고, 진행 상황을 피드백 · 결과로 돌려줌. 지금 자세 · 계획 경로를 `PoseStamped` · `Path` 로 냄. `send_goal` CLI, 한 번에 띄우는 `goal_nav_all.launch.py` (`ament_python`) | [README](ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/README.md) |
| `ros2_ws/src/nuclear_dashboard` | 드럼 DB: `db_node` 가 반입 라인 토픽(`/intake/cam1/verdict`, `/intake/conveyor/drum_status`)을 SQLite `drums.db` 에 기록 (검사 기록 · 오버팩 · 준위별 팔레트). 뜨면 씬에 미리 놓인 보관소 적재분 (팔레트 드럼 20 개, Q2 오버팩 2 개) 을 채움. 웹 대시보드 `web_server` (Flask, :5000) 는 보관소 배치 · 검사 기록 · 순찰 지식그래프 경보 · 드럼별 근거를 보여 줌. `intake.launch.py` 가 함께 띄움 (`drum_db:=false` 로 끔). yongsoo `f8daafc` 정리본 + namhj `6fd2022` 원본 스키마 (`ament_python`) | [README](ros2_ws/src/nuclear_dashboard/README.md) |
| `ros2_ws/src/nova_carter/nuclear_patrol_kg` | 순찰 지식그래프: 팔레트 점검 JSONL 재생 → SQLite (드럼별 위치 판정 · 근거 · 재확인 큐 · 이력 비교 · 온톨로지 그래프), 로컬 Ollama 관제 Q&A. `nuclear_dashboard` 가 씀. yongsoo `f8daafc` (`ament_python`) | [README](ros2_ws/src/nova_carter/nuclear_patrol_kg/README.md) |
| `ros2_ws/src/nuclear_manager` | 중앙 관리 노드: NSSC/KORAD 규정 검증기, 지게차·순찰 오케스트레이터, 실시간 관제 대시보드. 반입 라인 (`intake_line.sh --control ros`) 에 물린 넷을 관리 (`intake_link.py`): 컨베이어 (`/intake/manager/*`), 웹 브리지 (`/manager/monitor/*` 로 넘김), AMR (`/patrol/manager/*`), Forklift C 임무 (요청 → 저장 칸을 골라 임무). 시설 비상정지가 넷 모두에 걸림. 전부 한 번에 띄우기: `ros2 launch nuclear_manager bringup.launch.py` (`ament_python`) | [README](ros2_ws/src/nuclear_manager/README.md) |

| `docker` | 도커 이미지. `Dockerfile` · `build.sh` · `run.sh` · `run_ros_pc.sh`: 게이트 검사 카메라 노드 (ROS 2 jazzy + AnomalyDINO 등 + 라벨 판독, GPU) 빌드 · 실행 및 ROS PC 원클릭 통합 실행 (`--control ros`). `inspection_server/`: `--control local` 에서 쓰는 검사 서버 이미지 | [README](docker/README.md) |

`isaacsim/` 아래 각 디렉토리가 지금 무엇을 담고 있는지는 [isaacsim/README.md](isaacsim/README.md)에 한 단계 더 자세히 적었습니다.

## 저장 규칙

### 어디에 둘지 정하기

| 넣으려는 것 | 위치 |
| --- | --- |
| 여러 로봇이 함께 쓰는 환경, 용기, 소품, 씬 | `isaacsim/scene/` |
| 로봇 한 종류만 쓰는 USD, 툴(그리퍼), 제어 · 시험 코드 | `isaacsim/<로봇 이름>/` |
| ROS 2 노드, launch, 메시지 정의 | `ros2_ws/src/<패키지 이름>/` |
| 로봇 한 종류만 쓰는 ROS 2 노드 패키지 | `ros2_ws/src/<로봇 이름>/<패키지 이름>/` (로봇 이름은 `isaacsim/<로봇 이름>/` 과 같게, 패키지 이름은 기능으로) |

로봇 디렉토리 이름은 모델명을 소문자 snake_case로 씁니다 (`nova_carter`, `fanuc_m900ib700e`). 새 로봇은 같은 방식으로 `isaacsim/` 바로 아래에 디렉토리를 만듭니다.

### `isaacsim/scene`, `isaacsim/<로봇 이름>` 안의 구성

`scene`과 로봇 디렉토리는 같은 틀을 씁니다.

| 하위 디렉토리 | 저장하는 것 | 저장 형태 |
| --- | --- | --- |
| `assets/` | USD가 참조하는 재료와 USD를 만드는 원본 | `assets/<에셋 이름>/` 폴더 하나가 에셋 하나입니다. 그 안에 USD, `textures/`, 원본 mesh(`source/`), URDF · JSON, 미리보기 PNG를 함께 둡니다 |
| `usd/` | Isaac Sim에서 바로 여는 USD | `scene`은 `usd/<씬 이름>.usda`, 로봇은 `usd/<모델 이름>/<모델 이름>.usd`와 `configuration/` |
| `<기능 이름>/` | 기능별 코드 | 코드와 그 기능의 `config/`, `tests/`를 한 디렉토리에 둡니다 (예: `facility/`, `gripper/`, `motion/`, `sim/`) |
| `tools/` | 에셋을 만드는 스크립트 | `scene/tools/`가 `assets/`와 `usd/`의 파일을 생성합니다 |
| `artifacts/` | 실행 로그, 녹화 등 산출물 | `.gitkeep`만 커밋하고 내용은 올리지 않습니다 |
| `README.md` | 그 디렉토리의 구성, 실행 방법, 출처 | 디렉토리마다 하나 |

`assets/`와 `usd/`의 구분은 이렇습니다.

- `scene/assets/`: 용기나 소품 하나를 담은 개별 에셋. USD도 여기에 둡니다 (`assets/drum_overpack_band/assets_drums_packs.usd`, `overpack_320L.usd`).
- `scene/usd/textures/`: 시설 씬 공용 벽체·바닥·금속 PBR 텍스처를 둡니다.
- `<로봇>/assets/`: USD가 아닌 원본과 생성 데이터 (`assets/radial_gripper/radial_gripper.urdf`, `assets/kinematics/*.json`).
- `<로봇>/usd/`: 로봇과 툴의 USD (`usd/m900ib700e/`, `usd/radial_gripper/`).

지금 구성 중 이 틀과 다른 곳이 있습니다.

- 방사선 필드 코드는 기능 디렉토리로 묶이지 않고 `scene/` 바로 아래 `launch/`, `scripts/`, `config/`, `runtime/`, `tests/`에 나뉘어 있습니다.
- `scene/assets/drum_overpack_band/`는 생성 · 배치 스크립트를 에셋 폴더 안에 함께 둡니다. 폴더째로 받아 쓰는 에셋이라 그대로 둡니다.
- `scene/facility/`는 시설 빌더 테스트를 `test_facility.py`에 두고, 그 밖의 테스트(반입 라인 연결, 팔레트 배치, 작업 위치 비전, 안전 펜스 · 뮤팅 등)는 `tests/`에 둡니다.
- `nova_carter/`는 코드가 하나뿐이라 기능 디렉토리 없이 바로 아래에 둡니다. 로봇 USD는 Isaac Sim 내장 에셋을 쓰므로 `assets/`, `usd/`는 비어 있습니다.

### `ros2_ws/src/<패키지 이름>` 안의 구성

ROS 2 패키지 표준 구조를 따릅니다. `ros2_ws/` 가 colcon 워크스페이스이므로 `ros2_ws/` 에서 `colcon build`를 실행합니다 (`build/` · `install/` · `log/` 도 그 안에 생기며 커밋하지 않음). launch 파일은 Isaac Sim 쪽 스크립트 (`intake_line.sh` · `plan_node.py` · `forklift_node.py`) 를 launch 파일 위치에서 위로 올라가며 찾으므로 `--symlink-install` 로 빌드합니다.
colcon 은 `ros2_ws/src/` 아래를 깊이 찾으므로 로봇 디렉토리 안의 패키지(`ros2_ws/src/doosan_p3020/nuclear_bolt_fastening/`, `ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/`)도 그대로 빌드됩니다.
로봇 디렉토리(`ros2_ws/src/<로봇 이름>/`)에는 패키지 디렉토리와 `README.md` 만 둡니다.

| 패키지 종류 | 구성 |
| --- | --- |
| 인터페이스 (`ament_cmake`) | `msg/`, `srv/`, `action/`, `CMakeLists.txt`, `package.xml` |
| 노드 (`ament_python`) | `<패키지 이름>/`(모듈), `launch/`, `config/`, `maps/`, `scripts/`, `test/`, `resource/`, `setup.py`, `setup.cfg`, `package.xml` |

메시지 · 서비스 · 액션 정의는 `nuclear_interfaces`에 모으고, 다른 패키지는 이를 의존성으로 씁니다.

## 디렉토리 사이의 연결

파일을 옮기거나 이름을 바꿀 때 함께 확인해야 하는 곳입니다.

- **USD 상대 참조**: USD끼리는 상대 경로로 참조합니다. `assets/`와 `usd/`의 상대 위치를 유지해야 하고, 옮기면 참조도 고쳐야 합니다.
- **경로 계산**: 코드는 `Path(__file__)` 기준으로 경로를 구합니다. 절대 경로를 쓰지 않습니다.
- **로봇팔 · 지게차 · 컨베이어 → 공용 드럼 에셋**: `fanuc_m900ib700e/`, `forklift_b/`, `scene/facility/`는 모두 `scene/assets/drum_overpack_band/`의 200L 드럼 · 320L 오버팩으로 일원화하여 사용합니다.
- **시설 씬 → 순찰 로봇**: `scene/facility/sim_runner.py`가 `nova_carter/carter_usd_setup.py`를 import합니다.
- **같은 설정 여러 벌**: `facility_zones.yaml`, `drum_specs.yaml`은 `isaacsim/scene/facility/config/`와 `ros2_ws/src/nuclear_fleet_nav/config/`에 같은 내용으로 있습니다 (`facility_zones.yaml` 은 `ros2_ws/src/nuclear_manager/config/` 에도). Nav2 지도 `ros2_ws/src/nuclear_fleet_nav/maps/facility.pgm` 은 이 설정에서 `generate_facility_map` 으로 만듭니다. 한쪽을 고치면 다른 쪽도 고쳐야 하며, `ros2_ws/src/nuclear_fleet_nav/test/test_patrol_safety.py`가 두 벌이 같은지 검사합니다.
- **`isaacsim` 이름 충돌**: `isaacsim/`과 `isaacsim/scene/`에는 `__init__.py`를 두지 않습니다. 두면 이 디렉토리가 Isaac Sim의 `isaacsim` 파이썬 패키지를 가립니다. 코드는 상위 디렉토리를 `sys.path`에 넣고 `facility.…`, `nova_carter.…`로 import합니다.
- **Isaac Sim과 ROS 2 분리**: `isaacsim/` 코드는 `ros2_ws/src/`의 ROS 2 패키지를 import하지 않고, `ros2_ws/src/` 패키지는 `isaacsim`, `omni`, `pxr`를 import하지 않습니다. 두 쪽은 ROS 2 토픽으로만 연결됩니다.
- **반입 라인의 검사 모니터 형식 두 벌**: ROS 2 제어에서 Isaac Sim 은 모니터 이벤트를 ROS 2 토픽(`/intake/sim/monitor`)으로만 내고, `ros2_ws/src/nuclear_intake_monitor_bridge` 가 검사 모니터(`isaacsim/scene/monitoring`, Isaac Sim 밖에서 도는 웹 서버, 따로 띄움)의 feed 에 TCP 로 붙습니다 (카메라 노드가 검사 서버에 붙는 것과 같은 방식). 모니터 코드를 import 하지 않으므로 `monitoring/feed.py` 의 메시지 형식과 `sim_publisher.py` 의 이벤트 필드를 `logic/wire.py` · `logic/events.py` 에 옮겨 두었습니다. 한쪽을 바꾸면 다른 쪽도 고칩니다.

## Git에 올리지 않는 것

`.gitignore`에 들어 있습니다.

| 대상 | 경로 |
| --- | --- |
| ROS 2 빌드 결과와 로그 | `build/`, `install/`, `log/`, `logs/` |
| 실행 산출물 | `isaacsim/*/artifacts/` 안의 파일 (`.gitkeep` 제외) |
| NVIDIA 공식 에셋 캐시 | `isaacsim/scene/assets/*/nvidia_*/`. `scene/facility/cache_facility_assets.py`(시설), `scene/flange_closure/cache_assets.py`(Factory M16 볼트 · 너트, RealSense D455)로 다시 받습니다 |
| 시설 씬을 내보낸 USD | `isaacsim/scene/facility/*.usd` (`facility.usd`, D455 를 얹은 `facility_gate_d455.usd`, `facility_diverter1.usd`, 재생용 반입 라인 `facility_intake_line.usd`, 검사 기준을 모으는 라인 `facility_intake_line_calibration.usd`) |
| 이상 탐지 모델 가중치와 venv | `isaacsim/scene/intake_inspection/models/weights/`, `.venv-models/`. 현재 `main` 의 `M7` 설정(`inspection.yaml`)에 맞는 120드럼 가중치(`inspection/` + `hub/` 백본 캐시)는 Git 제외 대상이므로 [Google Drive](https://drive.google.com/file/d/1iPSRU05GG9-5nmAhviLrrMEl0g-loiCS/view?usp=drive_link)에서 받아 `isaacsim/scene/intake_inspection/models/weights/` 아래에 풀어 넣습니다. venv 는 `intake_inspection/models.sh --setup` 으로 다시 만듭니다 |
| 파이썬 캐시, 가상환경 | `__pycache__/`, `.pytest_cache/`, `.venv/` |

## 실행

이 디렉토리(`~/rokey_b1`)에서 실행합니다. Isaac Sim 은 `isaacsim/scene/config/isaac.env` 의 경로 (기본 `$HOME/isaacsim`) 를 씁니다.

```bash
cd ~/rokey_b1

# 외형 검출 모델 가중치 다운로드 및 압축 해제 (최초 1회, M7 120드럼 기준)
# 다운로드: https://drive.google.com/file/d/1iPSRU05GG9-5nmAhviLrrMEl0g-loiCS/view?usp=drive_link
mkdir -p isaacsim/scene/intake_inspection/models/weights
tar -xf ~/Downloads/m7_weights_slim.tar -C isaacsim/scene/intake_inspection/models/weights

# 반입 라인 (Isaac Sim, 로컬 제어): 첫 실행에서 시설 USD 와 재생용 USD 를 다시 만듭니다 (몇 분)
bash isaacsim/scene/conveyor_diverter/intake_line.sh
bash isaacsim/scene/conveyor_diverter/intake_line.sh --headless --drums 20     # 창 없이
bash isaacsim/scene/conveyor_diverter/intake_line.sh --help                    # 옵션

# ROS 2 패키지 빌드 (한 번, ros2_ws 를 옮겼으면 build · install · log 를 지우고 다시). ROS 2 를 source 한 셸에서
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install)
source ros2_ws/install/setup.bash

# 반입 라인 + ROS 2 제어 노드를 한 번에
ros2 launch nuclear_intake intake_all.launch.py
# 또는 따로: Isaac Sim 쪽과 노드 (검사 서버 없음: 게이트 카메라 노드가 영상 토픽을 받아 모델로 판정)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros
bash docker/build.sh && bash docker/run.sh                                     # 게이트 카메라 노드 (모델 · GPU, 다른 PC 도 됨)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py gate_cameras:=false   # 나머지 노드

# ROS 2 쪽 전부 한 번에: nuclear_manager + 컨베이어 · 웹 (브리지 · 검사 모니터 화면) · AMR · 지게차 노드
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false   # sim:=true 면 Isaac Sim 도

# 검사 모니터 (웹 화면 http://127.0.0.1:47615). 로컬 제어면 intake_line.sh, ROS 2 제어면 위 launch 가 함께 띄웁니다
python3 isaacsim/scene/monitoring/monitor_server.py

# 검사 기준을 다시 모을 때 (검사 구간만의 라인을 창 없이, 약 30 분 + 기준 만들기)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --calibrate-only

# 지게차 단독 주행 (Forklift B, 반입 라인 USD 를 열어 로봇팔을 끔)
bash isaacsim/scene/forklift_nav/forklift.sh
# Forklift C 목적지 주행 (Isaac Sim) 과 명령 보내기
bash isaacsim/forklift_c/goal_nav/goal_nav.sh
python3 isaacsim/forklift_c/goal_nav/send_goal.py --wait load_a         # 다른 셸 (--list: 목적지 목록)

# 시설 씬 · 순찰 (ROS 2 없이 / Nav2 순찰)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2
ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false
```

- 실행 기록은 `isaacsim/scene/artifacts/conveyor_diverter/`, 검사 영상은 `isaacsim/scene/artifacts/intake_inspection/live/` 에 쌓입니다 (Git 제외).
- `intake_line.sh` 는 재포장 · 덮개 · 볼트 체결 · 팔레트 교체 · 제염 루프 · 순찰 Nova Carter 를 모두 켜고, 가벼운 검사 카메라 설정(Cam1 800 × 500 등)을 환경 변수로 줍니다. 끄려면 `INTAKE_REPACK` · `INTAKE_SEAL` · `INTAKE_FORKLIFT` · `INTAKE_DECON` · `INTAKE_PATROL` 을 `off` 로 줍니다 (순찰은 `--patrol ros` 면 Nav2 순찰 노드가 몲). 재생용 USD 를 만든 인자가 바뀌거나 코드가 USD 보다 새것이면 다시 만듭니다.
- 검사 기준 (`intake_inspection/models/weights/inspection/`) 은 원래 저장소의 `inspection_v6` 이고, 북쪽 4 m 확장 전의 맵에서 모은 영상으로 만든 것입니다. 카메라는 벨트와 함께 옮겨졌지만 조명 · 배경이 달라졌습니다. 확장 맵 실행 (드럼 64 개, 2026-12-16) 에서 파손은 14 / 14 를 가렸지만 정상 46 개 중 44 개를 입구 색 영상 때문에 겉면 오염으로 보냈으므로 `--calibrate-only` 로 다시 모아야 합니다 (`conveyor_diverter/README.md` 의 "검사 기준").
- 그 기준을 만든 영상 (원래 저장소의 `calibration_v6`, 1.1 GB) 은 `isaacsim/scene/artifacts/intake_inspection/calibration/` 에 옮겼습니다 (Git 제외). `captures.jsonl` 의 영상 경로를 새 자리로 고쳤고, 기준의 `calibration.json` 은 그 폴더와 고친 파일의 지문을 가리킵니다. `collect_summary.json` 의 재생용 USD 경로는 모을 때의 기록이라 그대로입니다.
- 반입 라인의 Forklift C USD 는 받아 둔 사본 (`python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py`, 약 500 MB) 이 없으면 NVIDIA 에셋 서버에서 참조합니다 (`conveyor_diverter/config/forklift.yaml` 의 `usd_cache` · `usd_url`). 단독 주행 (`forklift_nav`) 의 Forklift B 는 `facility/cache_facility_assets.py` 의 사본을 씁니다.
- 모델용 venv 는 원래 저장소의 것을 그대로 복사했습니다. `models.sh` 는 요구 파일의 지문(절대 경로가 들어감)이 바뀌면 pip 설치를 다시 하므로, 새 경로의 지문을 `.venv-models/.models-ready` 에 적어 두었습니다. 이 디렉토리를 다른 곳으로 옮기면 첫 실행에서 pip 가 한 번 돕니다.

## 확인 (Isaac Sim 없이)

[AGENTS.md](AGENTS.md) 의 "확인" 명령입니다. 2026-12-16 에 이 디렉토리에서 모두 통과했습니다 (scene unittest 의 `test_radiation_sources` 는 pxr 가 없어 오류, 원래 저장소와 같음).

## 옮기지 않은 것

반입 라인 · 지게차 주행 · 시설 실행에 쓰이지 않아 원래 저장소(`rokey_project_b1_pjt3`)에만 있습니다.

| 대상 | 내용 |
| --- | --- |
| `isaacsim/doosan_h2515`, `isaacsim/scene/drum_decon`, `isaacsim/scene/usd/drum_decon_h2515_*.usda` | H2515 분사 세척 데모 (반입 라인의 제염 루프는 `conveyor_diverter/decon_*.py` 로 따로 돌아 이것을 쓰지 않음) |
| `ros2_ws/src/nuclear_vision` | Cam1 YOLO 분류 노드 (반입 라인 ROS 2 제어는 `nuclear_intake` 의 카메라 노드를 씀) |
| YOLO 드럼 종류 분류 | `intake_inspection/label_classifier.py` · `requirements-yolo.txt`, 검사 서버 · `intake_line.sh` 의 `--yolo`, `isaacsim/vision/models/best.pt`, `conveyor_vision.py` 의 `yolo` 백엔드, 모델용 venv 의 `ultralytics`, 도커 이미지의 `--yolo` |
| 버전별 실행 스크립트 | `conveyor_diverter/intake_v2.sh` ~ `intake_v6.sh` (`intake_line.sh` 하나로), `inspection.yaml` 의 `variants` |
| 형상 채널 일반화 실험 | `intake_inspection/shape_experiment.py` 와 그 입력 영상 (한 자리에서 모은 `calibration_v2`, ROS 실행 `live_v2`). 결과는 `intake_inspection/README.md` 에 남김 |
| `isaacsim/scene/intake_inspection/models/weights/` 의 예전 `inspection`, `inspection_v2*`, `label_reader`, `point_mae_encoder.pth`, `ultralytics/`, `hub/` 의 다른 백본 | 예전 검사 기준과 쓰지 않는 가중치 |
| `*/artifacts/` | 실행 기록, 예전 기준 영상 (`calibration_v6` 은 `calibration/` 으로 옮김) |
| 단독 확인 스크립트 | `conveyor_diverter/run_diverter.py`, `intake_inspection/view_gate_camera.py` · `render_label_views.py` · `eval_label_views.py` (원래 저장소에서도 Git 제외) |

`isaacsim/scene/facility/tests/test_pallet_layout*.py` (CPU 로 오래 걸리는 팀 팔레트 배치 시험)는 옮겼지만 위 확인에서는 돌리지 않았습니다.

## 출처

| 대상 | 가져온 곳 |
| --- | --- |
| `isaacsim/scene`의 용기 에셋, 배치 씬, `tools/`, 방사선 필드 | `wonjun` 브랜치의 `isaac_sim/` |
| `isaacsim/fanuc_m900ib700e` | `songhs-arm` 브랜치의 `Newton_physics/` |
| `scene/assets/drum_overpack_band` | 팀원이 제원서를 바탕으로 만든 에셋. 폴더 안 README 참고 |
| FANUC 로봇 USD | Isaac Sim 6.0 공식 에셋 사본 (CC BY 4.0, `usd/m900ib700e/LICENSE`) |
| 시설 씬의 NVIDIA 에셋 | [NVIDIA_FACILITY_ASSETS.md](isaacsim/scene/facility/NVIDIA_FACILITY_ASSETS.md) |
| `isaacsim/scene/assets/overpack_320l_flange`, `scene/flange_closure`, `isaacsim/doosan_p3020` | `wonjun` 브랜치의 `isaac_sim/` |
| Doosan P3020 URDF · mesh | [doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2` 사본 (Apache-2.0, `isaacsim/doosan_p3020/assets/doosan_robot2/LICENSE`) |
| `scene/assets/drum_200l`, 방사선 계측기 · 필드 노이즈 | `wonjun` 브랜치의 `isaac_sim/` |
| Factory M16 볼트 · 너트, RealSense D455 | NVIDIA Isaac Sim 5.1 공식 에셋 (캐시, Git 제외) |
| `ros2_ws/src/drum_vision/drum_vision/anomaly` (코드), `isaacsim/scene/intake_inspection/models` (다시 내보냄 · 라이선스 사본) | AnomalyDINO · SubspaceAD (Apache-2.0), CFM (연구 · 교육 전용, 상업적 이용 금지)의 검출 핵심을 옮긴 것. 라이선스는 `anomaly/licenses/`, `anomaly/cfm/LICENSE.txt` (`models/` 에도 사본) |

원본 브랜치에 있던 ROBOTIS K1 + HX5, Doosan M0609, 수업 예제, 실행 기록은 이 프로젝트에서 쓰지 않아 가져오지 않았습니다.


## ROS 웹 서버와 LAN 접속

`--control ros`에서는 ROS launch를 실행하는 PC가 웹 서버입니다. 기본으로 HTTP를 `0.0.0.0`에 바인딩하므로 같은 LAN의 시뮬레이션 PC와 다른 PC에서 다음 주소로 접속합니다.

- 검사 모니터: `http://<ROS_PC_IP>:47615`
- 관제 대시보드: `http://<ROS_PC_IP>:8090`

`0.0.0.0`은 서버 바인딩 주소입니다. 브라우저에는 ROS PC의 실제 LAN IP를 입력합니다. 검사 모니터 feed(47614)는 ROS PC 내부의 `127.0.0.1` 연결을 사용합니다. 방화벽이 켜져 있으면 ROS PC에서 LAN의 TCP 47615·8090 접속을 허용합니다.

```bash
# ROS PC: 웹 서버와 ROS 노드 (Isaac Sim은 별도 PC에서 --control ros)
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false
# 이 PC 안에서만 보려면
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py monitor_web_host:=127.0.0.1 manager_dashboard_host:=127.0.0.1
```

`intake_all.launch.py`도 같은 주소 옵션을 받습니다. 매니저 단독 실행(`manager.launch.py`)의 주소 옵션은 `dashboard_host`입니다. 기존 웹 서버가 실행 중이면 새 바인딩이 적용되도록 해당 ROS launch를 종료하고 다시 실행합니다. `--control ros` 실행만으로 다른 PC의 ROS launch가 시작되지는 않습니다.


## 통합 관제 화면

ROS 관제 주소 `http://<ROS_PC_IP>:8090`에서 시설 지도·검사 영상·분류·적재·재포장을 봅니다. 상단 탭은 같은 주소의 `/inspection/` 경로를 사용하며 검사 서버의 이미지와 SSE를 관제 서버가 전달합니다. ROS launch의 `monitor_bridge`와 `monitor_web`은 켜 둡니다. 기존 47615 주소도 호환됩니다. 내부 모니터 HTTP 포트를 변경하면 매니저와 모니터 launch 모두 같은 `INTAKE_MONITOR_HTTP_PORT` 환경 변수를 사용합니다.

시설 지도는 현재 `facility_zones.yaml`의 벽·문·컨베이어·핫셀·안전 펜스·팔레트·저장 칸·로봇팔·카메라 좌표를 표시합니다. 2 m 격자와 지도 확대/축소 버튼을 제공합니다. 정적 저장 팔레트 표시는 설정 배치 기준이며 실시간 재고는 별도 저장 현황에서 확인합니다.

카메라 칸의 기본값은 게이트 검사 영상이며 입구·순찰 연속 영상·순찰 최근 스냅샷을 선택할 수 있습니다. 반입 실행은 순찰 연속 카메라를 성능 때문에 끄므로 해당 토픽을 기다리는 옛 화면에서는 영상이 나오지 않았습니다. 순찰 스냅샷은 촬영 버튼으로 요청합니다. 별도 PC에서도 표시되도록 시뮬레이터는 PNG 바이트(`png_base64`)를 `/patrol/sim/cam/captures`에 포함하고 매니저는 자기 `logs/snapshots/`에 저장합니다. 파일 경로만 보내는 예전 시뮬레이터는 PC 사이에서 스냅샷을 공유하지 못합니다.

검사 영상이 없으면 `/inspection/healthz`, `/inspection/api/state`의 `feed`, `live`, 드럼별 `views`를 확인합니다. 연결 대기 페이지는 5초마다 재시도합니다. JPEG가 정상 응답해도 검사 결과·이상 맵이 없다면 카메라 노드의 판정 토픽과 웹 브리지 연결을 따로 확인합니다.
