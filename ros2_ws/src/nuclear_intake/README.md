# nuclear_intake

반입 라인(Isaac Sim `isaacsim/scene/conveyor_diverter`, `intake_line.sh --control ros`)을 ROS 2 노드로 제어하는 패키지입니다.

- 맨 위는 중앙 `nuclear_manager` (패키지 `ros2_ws/src/nuclear_manager`) 입니다. 여기에 넷이 물려 있습니다:
  컨베이어 (conveyor 노드), 웹 브리지 (검사 모니터 브리지), AMR (순찰 Nova Carter), 지게차 (Forklift C).
  - 예전의 이 패키지 manager 노드는 지웠습니다. 그 일 (운전 · 비상 정지 · 투입 정책 · 드럼 집계) 은 `nuclear_manager` 의
    `intake_link.py` 가 같은 토픽 · 서비스 이름 (`/intake/manager/*`) 으로 합니다.
  - 시설 비상정지 (`/manager/emergency_stop`, 대시보드) 가 걸리면 반입 라인도 비상 정지하고 지게차에 새 임무를 내지 않습니다.
- conveyor 노드가 중간 관리자이고, 그 아래에 검사 카메라 노드 3개와 로봇 팔 노드 3개가 붙습니다.
- Isaac Sim 은 센서 값 · 영상 · 로봇 결과를 보내고, 받은 명령을 기존 구동기 · 계획기로 실행합니다.
  - 로봇 관절은 ROS 2 로 보내지 않습니다. ARM 노드는 "작업 명령"만 보냅니다.

```
/nuclear_manager_node    중앙 관리 (nuclear_manager). 시설 비상정지 · SCADA 대시보드 (http://127.0.0.1:8090) 와 함께:
│                        컨베이어: /intake/manager/* (운전 · 멈춤 · 비상 정지 · 리셋, 투입 간격 · 개수, 드럼 기록 집계)
│                        웹 브리지: 모니터로 갈 것을 모두 받아 /manager/monitor/* 로 넘김
│                        AMR: /patrol/manager/* (명령 · 상태 · 알림 · 비상 정지)
│                        지게차: /intake/sim/forklift/request (Isaac Sim) -> 저장 칸을 골라 forklift/mission
├─ /intake/conveyor      빔 → 본선 · 끝 구간 벨트 · 분기 암, 투입, 게이트 경로 판정, 터널 · 오버팩 레인, 작업 배분
│  ├─ /intake/cam1       게이트 앞 Cam1 (옆면 · 라벨): 영상 토픽을 받아 외형 모델 · 라벨 판독기를 직접 돌림 → DrumVerdict
│  ├─ /intake/entrance   게이트 앞 입구 카메라 (뒷면 · 윗면): 영상 토픽을 받아 외형 모델을 직접 돌림 → DrumVerdict
│  │                     (두 노드는 torch · GPU 가 필요해 보통 도커로: docker/run.sh = gate_cameras.launch.py)
│  ├─ /intake/cam2       픽업 지점 위 깊이 카메라: 드럼 윗면 원 맞추기 → 집을 자리 (DrumVerdict, stage pickup)
│  ├─ /intake/arm1       ARM #1 팔레타이저 (IntakeArmTask 액션): 자리 장부 · 다시 시도 · 대역 · 팔레트 교체
│  ├─ /intake/arm2       ARM #2 오버팩 (IntakeArmTask 액션): 위치 측정 재시도 · 위에서 놓기 · 대역 넣기
│  └─ /intake/arm3       ARM #3 볼트 체결 (IntakeArmTask task fasten): 패키지 ros2_ws/src/doosan_p3020/nuclear_bolt_fastening
├─ /intake/monitor_bridge  웹 브리지: manager 가 넘긴 /manager/monitor/* (Isaac Sim 모니터 이벤트 · 카메라 판정 · 게이트 판정 ·
│                        Cam2 확인) 를 검사 모니터(웹 화면)로: 패키지 ros2_ws/src/nuclear_intake_monitor_bridge
├─ /patrol/*             AMR 순찰 Nova Carter: Nav2 (/nova_carter) + manager · navigator · inspector (nuclear_fleet_nav patrol.launch.py)
└─ intake_forklift_node  Forklift C 주행: manager 가 정한 임무 실행 · Hybrid A* · MPC · 순찰 로봇 양보 (/intake/sim/forklift/state ·
                         mission -> forklift/cmd · events). 노드 코드는 isaacsim/scene/conveyor_diverter/forklift_node.py (forklift.launch.py)
intake_plan_node         경로 계획: ARM #1 · ARM #2 궤적 (/intake/sim/plan/request -> plan/result, Isaac Sim 의 Lula IK, 다른 PC 도 됨)
                         노드 코드는 isaacsim/scene/conveyor_diverter/plan_node.py (planner.launch.py 가 프로세스로 띄움)
Isaac Sim (INTAKE_CONTROL=ros)   /intake/sim/* 로 센서 값 · 사실 (팔레트가 참 등) 을 보내고 받은 명령 · 작업 · 임무를 실행
```

## 구성

```
nuclear_intake/
├── nuclear_intake/
│   ├── conveyor_node.py      conveyor 노드 (Isaac Sim 과 /intake/sim 토픽으로 연결, 카메라 판정 받기, ARM 액션 클라이언트)
│   ├── camera_node.py        카메라 노드 (파라미터 camera: cam1 | entrance | cam2). 영상은 sensor_msgs/Image 토픽으로 받음
│   ├── arm_node.py           ARM 노드 (entry point arm1 · arm2, IntakeArmTask 액션 서버)
│   └── logic/                rclpy 없이 쓰는 판단 (테스트 대상)
│       ├── line.py           BeamGate · DiverterController · LineController · OutfeedController
│       ├── routing.py        게이트 경로 판정 decide()
│       ├── feeding.py        투입 일정 (본선 벨트가 돈 시간으로 간격을 셈)
│       ├── layout.py         Isaac Sim 이 보내는 라인 배치 읽기 (부분별: cameras · arm1 · repack)
│       ├── conveyor.py       conveyor 노드의 판단 묶음 (빔 → 명령, 게이트 판정 기다리기, 픽업 확인, 터널 · 레인, 비상 정지)
│       ├── verdicts.py       카메라 판정 합치기 (투표 · 형상 채널로 파손 / 오염 가르기 · 라벨 고르기)
│       ├── pickup.py         Cam2 드럼 윗면 원 맞추기 (시설 Cam2 와 같은 식 · 허용치)
│       ├── pallets.py        ARM #1 팔레트 자리 장부
│       ├── tunnel.py         우회 터널 벨트 · 셔터 · 받침 정지
│       ├── lane.py           오버팩 레인 벨트 · 이송대 · 출구 문, 내보내기
│       ├── arms.py           ARM #1 · ARM #2 노드의 작업 판단 (Arm1Logic · Arm2Logic)
│       └── gate_inspection.py     영상 (image_stamp) · 찍은 일 · 반입 목록 맞추기, 판정기 (drum_vision.inspector) 를 따로 도는
│                                  스레드에서 불러오고 돌리기, 판정 -> inspection_reply JSON (reply_record, 그림은 base64 JPEG)
├── config/intake.yaml        노드 파라미터
├── launch/intake.launch.py       nuclear_manager (manager.launch.py) + 노드 6개를 /intake 네임스페이스에 띄움
│                                 (arm3 · monitor_bridge · 순찰은 그 패키지가 있으면 함께). manager:=false 면 manager 는 따로.
│                                 gate_cameras:=false 면 cam1 · entrance 는 빼고 (도커에서 따로 띄울 때)
├── launch/gate_cameras.launch.py cam1 · entrance 만 (판정기, GPU). 도커 이미지 (저장소의 docker/) 가 이것을 띄움
├── launch/intake_all.launch.py   Isaac Sim (intake_line.sh --control ros) + 노드 전부 (전체 실행)
├── launch/planner.launch.py      경로 계획 노드 (isaacsim/scene/conveyor_diverter/plan_node.sh) 를 띄움. intake.launch.py 가 포함
├── launch/forklift.launch.py     Forklift C 주행 노드 (isaacsim/scene/conveyor_diverter/forklift_node.py) 를 띄움. intake.launch.py 가 포함
└── test/                     판단 로직 단위 테스트 (test_line_logic.py, test_parts_logic.py, test_repack_seal_logic.py 등)
```

같은 규칙이 두 벌 있습니다. `logic/` 은 Isaac Sim 쪽 코드를 옮긴 것입니다.

| `logic/` | Isaac Sim 쪽 원본 |
| --- | --- |
| `line.py` | `conveyor_diverter/diverter.py` |
| `routing.py` | `intake_inspection/inspection.py` 의 `decide()` |
| `verdicts.py` | `ros2_ws/src/drum_vision` 의 `drum_vision.verdicts` 를 다시 내보냄 (Isaac Sim 쪽 `inspection.py` 와 같은 코드) |
| `pickup.py` | `ros2_ws/src/drum_vision` 의 `drum_vision.round_surface` 를 다시 내보냄 (`facility/workcell_vision.py` 와 같은 코드) |
| `pallets.py`, `arms.py` (ARM #1) | `palletizer.py` |
| `tunnel.py` | `bypass_tunnel.py` 의 `TunnelController` |
| `lane.py` | `overpack_cell.py` 의 `PalletLaneController` |
| `arms.py` (ARM #2) | `repack_runtime.py` 의 `OverpackCell` |

- Isaac Sim 의 `--control local` 은 원본을 씁니다. 그래서 규칙을 바꾸면 두 곳을 함께 고칩니다.
- 형상 · 시간 값은 이 패키지에 두지 않고 Isaac Sim 이 보내는 `/intake/sim/layout` 을 씁니다. 예: 빔 이름, 벨트 가감속, 암 각도, 카메라 장면, 팔레트 자리 순서, 터널 · 레인 치수, 집는 횟수.

## 실행

```bash
# 빌드 (ros2_ws 에서: cd ros2_ws)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drum_vision nuclear_interfaces nuclear_intake nuclear_intake_monitor_bridge nuclear_bolt_fastening
source install/setup.bash

# 한 번에 (nuclear_manager 쪽): manager + 컨베이어 · 웹 (브리지 · 검사 모니터 화면) · AMR · 지게차 노드 전부
ros2 launch nuclear_manager bringup.launch.py                          # Isaac Sim 은 따로 (sim:=true 면 함께)
ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false      # cam1 · entrance 는 도커에서

# 전체 실행: Isaac Sim (intake_line.sh --control ros) + 노드 전부 (arm3 · monitor_bridge · 경로 계획 포함)
ros2 launch nuclear_intake intake_all.launch.py
ros2 launch nuclear_intake intake_all.launch.py sim_args:="--headless --drums 20"
ros2 launch nuclear_intake intake_all.launch.py control:=line,arm1 count:=5      # 일부만 ROS 2 로
ros2 launch nuclear_intake intake_all.launch.py sim:=false                       # 노드만

# 따로 띄우기
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros  # 셸 1: Isaac Sim (도메인 129)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py      # 셸 2: 노드
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py auto_start:=false count:=5 interval_s:=6.0
```

`intake_all.launch.py` 는 다음과 같이 동작합니다.
- `ROS_DOMAIN_ID` 를 `domain` 인자(기본 129)로 Isaac Sim 과 노드에 같게 넣습니다.
- Isaac Sim 스크립트는 저장소의 `isaacsim/scene/conveyor_diverter/intake_line.sh` 입니다 (재포장 · 덮개 · 볼트 체결 · 팔레트 교체 · 제염 루프가 있는 라인).
  - 찾는 순서: launch 파일 위치에서 위로 올라가며 찾습니다 (저장소 안에서 `colcon build` 한 경우).
  - 못 찾으면 `repo:=<저장소 경로>` 또는 환경 변수 `NUCLEAR_REPO` 로 알려 줍니다.
- Isaac Sim 이 끝나면 (창을 닫거나 `--headless` 재생이 끝나면) 노드도 함께 멈춥니다.
- 재포장 라인(터널 · 레인 · 체결 정지 지점 · ARM #2 의 넣기 · 덮개)은 conveyor · arm2 노드가, ARM #3 볼트 체결(`bolts`)은 arm3 노드가 맡습니다. 제염 루프는 Isaac Sim 안의 제어에서만 돕니다.
- `control` 인자(기본 `ros`)는 `intake_line.sh --control` 로 넘어갑니다. 값은 `ros` (전부, 순찰도 ros)이거나, `line` · `cams` · `arm1` · `repack` · `bolts` · `forklift` 중 쉼표로 고른 것입니다 (`line` 필수).
- arm3 노드는 `ros2_ws/src/doosan_p3020/nuclear_bolt_fastening` 패키지에 있습니다. 빌드돼 있으면 `intake.launch.py` 가 함께 띄웁니다 (`bolts:=false` 로 끔).
- 검사 모니터 브리지 `monitor_bridge` 는 `ros2_ws/src/nuclear_intake_monitor_bridge` 패키지에 있습니다. 빌드돼 있으면 `intake.launch.py` 가 함께 띄웁니다 (`monitor_bridge:=false` 로 끔).
  - ROS 2 제어에서는 Isaac Sim 이 검사 모니터에 붙지 않고 `/intake/sim/monitor` 로만 내므로, 이 노드가 있어야 모니터에 무엇이든 보입니다 (`cams` 면 이상 맵 · 모델 배율 · 라벨 판독 · 카메라 판정도 이 노드가 만듦).
  - 검사 모니터(웹 화면, `isaacsim/scene/monitoring/monitor_server.py`, http://127.0.0.1:47615) 도 브리지 launch 가 이 셸의 python3 로 함께 띄웁니다 (`monitor_web:=false` 로 끔, 이미 떠 있으면 그것을 씀, 다른 PC 에서 보려면 `monitor_web_host:=0.0.0.0`). ROS 2 제어에서는 `intake_line.sh` 가 띄우지 않습니다.
- `nuclear_manager` 의 `bringup.launch.py` 는 `intake_all.launch.py` 를 감싸기만 합니다 (인자 이름 그대로, `sim` 만 기본 false). 노드 구성은 이 패키지 launch 한 곳에서 고칩니다.
- 경로 계획 노드 `intake_plan_node` 는 `planner.launch.py` 로 띄웁니다. `intake.launch.py` · `intake_all.launch.py` 가 `planner:=true` (기본) 면 함께 띄웁니다.
  - ARM #1 (적재 · 빈 팔레트 보충) · ARM #2 (드럼 넣기 · 덮개) 의 궤적을 계산해 Isaac Sim 에 돌려줍니다. Isaac Sim 은 프레임을 멈추지 않고 답을 기다립니다.
  - 노드 코드는 Isaac Sim 쪽 계획기와 Isaac Sim 의 Lula IK 를 쓰므로 `isaacsim/scene/conveyor_diverter/plan_node.py` 에 있고, 이 launch 는 `plan_node.sh` 를 프로세스로 띄우기만 합니다 (저장소는 `intake_all.launch.py` 와 같은 식으로 찾음, `repo:=`).
  - `planner_ik:=lula` (기본, Isaac Sim 의 파이썬) | `numeric` (이 셸의 파이썬 + `kinematics.py` 의 수치 IK: Isaac Sim 이 없는 PC).
  - 다른 PC 에서 돌리기: 그 PC 에서 `ROS_DOMAIN_ID=129 ros2 launch nuclear_intake planner.launch.py` (또는 `bash isaacsim/scene/conveyor_diverter/plan_node.sh --ros-domain 129`), 이쪽은 `planner:=false`.
  - 노드가 없거나 10 s 안에 답이 없으면 Isaac Sim 이 띄운 계산 프로세스가 계산합니다 (`conveyor_diverter/README.md` 의 "프레임 속도").
- Forklift C 주행 노드 `intake_forklift_node` 는 `forklift.launch.py` 로 띄웁니다. `intake.launch.py` · `intake_all.launch.py` 가 `forklift:=true` (기본) 면 함께 띄웁니다.
  - Isaac Sim 은 관절 구동 · 팔레트 옮기기 · 자동문 · 인터록만 하고, 임무 단계 · 계획 격자 · Hybrid A* · MPC · 순찰 로봇 양보는 이 노드가 합니다 (`isaacsim/scene/conveyor_diverter/forklift_drive.py`).
  - 이 셸의 ROS 2 파이썬으로 띄웁니다 (numpy · scipy · PyYAML, Isaac Sim 없어도 됨). 노드 코드는 `isaacsim/` 쪽 계획 · 추종 코드를 쓰므로 `isaacsim/scene/conveyor_diverter/forklift_node.py` 에 있습니다 (rclpy · numpy 만, isaacsim · omni · pxr 는 import 하지 않음).
  - 다른 PC 에서 돌리기: 그 PC 에서 `ROS_DOMAIN_ID=129 ros2 launch nuclear_intake forklift.launch.py`, 이쪽은 `forklift:=false`. 계획 격자를 그 PC 의 저장소 설정으로 만드므로 저장소는 같은 판이어야 합니다.
  - `forklift_controller:=lqi` 등으로 추종 제어기를 바꿀 수 있습니다 (기본은 `goal_nav.yaml` 의 mpc).
  - 노드가 없으면 Isaac Sim 의 지게차는 서 있습니다 (`ros_control.yaml` 의 `forklift_cmd_timeout_s`).
- 드럼 DB (`nuclear_dashboard` 의 `dashboard.launch.py`: `drum_db_node` + 웹 `drum_dashboard_web`, http://127.0.0.1:5000) 도 빌드돼 있으면 함께 띄웁니다 (`drum_db:=false` 로 끔). 뜨면 `drums.db` (launch 한 폴더, `drum_db_path:=...`) 를 비우고 씬에 미리 놓인 보관소 적재분 (A1 · A2 · B1 팔레트 드럼 20 개, Q2 오버팩 2 개) 을 채운 뒤, `/intake/cam1/verdict` · `/intake/conveyor/drum_status` 로 반입 기록을 이어 씁니다. 웹은 Flask 가 필요합니다 (`sudo apt install python3-flask`).
- 순찰 Nova Carter 노드는 `nuclear_fleet_nav` 의 `patrol.launch.py` 입니다. 빌드돼 있으면 `intake.launch.py` 가 함께 띄웁니다 (`patrol:=false` 로 끔, `patrol_auto_start:=true` 기본).
  - Isaac Sim 은 `--control ros` 면 순찰도 `--patrol ros` 로 띄웁니다 (Carter 를 Nav2 가 `cmd_vel` 로 몲). `--patrol on` 을 주면 Isaac Sim 안의 내장 순찰이고, 그때는 `patrol:=false` 로 둡니다.
- ROS 2 에 넘기지 않은 부분은 Isaac Sim 안에서 돌고, 그 부분의 노드는 layout 을 보고 아무것도 하지 않습니다.

어느 쪽을 먼저 띄워도 됩니다.
- Isaac Sim 이 재생을 시작할 때마다 라인 배치를 다시 보내고, 노드들은 그때 새 재생(`session`)으로 처음부터 시작합니다.
- conveyor 노드가 없으면 Isaac Sim 은 명령이 끊긴 것으로 보고 벨트를 세우고 로봇 팔을 그 자리에 멈춥니다.
- ARM 노드가 없으면 conveyor 노드가 작업 목표를 쥐고 기다립니다 (드럼은 픽업 지점 · 받침에서 기다림).

운전 조작:

```bash
export ROS_DOMAIN_ID=129
ros2 service call /intake/manager/start std_srvs/srv/Trigger     # 투입 시작 (auto_start:=false 일 때)
ros2 service call /intake/manager/stop std_srvs/srv/Trigger      # 투입 멈춤 (라인 위 드럼은 계속 감)
ros2 service call /intake/manager/estop std_srvs/srv/Trigger     # 비상 정지: 모든 벨트 · 로봇 팔을 세움
ros2 service call /intake/manager/reset std_srvs/srv/Trigger     # 비상 정지 풂 (그 뒤 start). 시설 비상정지 중이면 거절
ros2 service call /manager/emergency_stop std_srvs/srv/Trigger   # 시설 비상정지: 반입 라인 · 순찰 · 지게차 임무 모두
ros2 service call /manager/reset_all std_srvs/srv/Trigger        # 시설 리셋: 라인 비상 정지도 풂 (운전은 멈춘 채, start 로)
ros2 topic echo /intake/manager/status                            # 투입 · 나감 · 잃음 · 팔레트 · 오버팩 개수, 지게차 임무 (forklift)
ros2 topic echo /intake/conveyor/drum_status                      # 드럼마다 진행 (nuclear_interfaces/IntakeDrumStatus)
ros2 topic echo /intake/cam1/verdict                              # 카메라 판정 (nuclear_interfaces/DrumVerdict)
ros2 topic echo /intake/cam1/inspection_reply                     # 판정 하나하나 (검사 모니터 브리지가 받음)
ros2 topic hz /intake/cam1/rgb                                    # Isaac Sim 이 보낸 검사 영상 (드럼마다 몇 장)
ros2 topic echo /intake/conveyor/gate_verdict                     # 게이트 판정과 그 근거 (외형 · 오염 · 라벨)
ros2 action send_goal /intake/arm1/task nuclear_interfaces/action/IntakeArmTask "{drum_index: 3, task: palletize, grade: A}" --feedback
```

## 토픽 · 액션

| 이름 | 형식 | 보내는 쪽 → 받는 쪽 | 내용 |
| --- | --- | --- | --- |
| `/intake/manager/line_mode` | `std_msgs/String` JSON, transient local | nuclear_manager → conveyor | `{"run", "estop", "interval_s", "count"}` (`null` = Isaac Sim 설정) |
| `/intake/manager/status` | `std_msgs/String` JSON, 1 Hz | nuclear_manager → | 운전 모드, 재생 번호, 투입 · 나감(쪽마다) · 잃음 · 팔레트에 올림 · 오버팩에 넣음, 터널 · 레인 · 게이트 요약, `forklift` (요청 · 보낸 임무 · 다음 칸), `monitor_relayed` (웹 브리지로 넘긴 수) |
| `/manager/monitor/*` | 받은 메시지 그대로 | nuclear_manager → monitor_bridge | `sim` · `layout` (Isaac Sim), `<cam1\|entrance>/inspection_reply`, `gate_verdict`, `cam2/verdict` |
| `/intake/sim/forklift/storage` → `/patrol/manager/slot_manifest` | `std_msgs/String` JSON | Isaac Sim → nuclear_manager → 순찰 (patrol_manager → navigator) | 지게차가 저장 구역에 놓은 팔레트 (칸 · 층 · 드럼 일련번호) · Q1 오버팩 (latched, 바뀔 때와 5 초마다). 매니저가 시설 모형 팔레트 (`slots_xy` · `slot_tiers`) 에 더해 순찰 점검 목록으로 발행합니다 (`intake_link.patrol_slot_manifest`, 5 초마다 다시). 받은 적이 없으면 보내지 않아 순찰은 `facility_zones.yaml` 을 씁니다 |
| `/intake/sim/forklift/request` · `mission` | `std_msgs/String` JSON | Isaac Sim → nuclear_manager → 주행 노드 · Isaac Sim | 교체 · 보충 · 오버팩 (재포장 셀 출구 도크 → 격리 저장 Q1) 요청 (적재 자리 · 저장 칸 목록 · 찬 칸) → 임무 (고른 칸). [conveyor_diverter README](../../isaacsim/scene/conveyor_diverter/README.md) |
| `/intake/conveyor/status` | `std_msgs/String` JSON, 2 Hz | conveyor → nuclear_manager | 벨트 비율, 분기 암, 투입, 게이트 기다림 · 시간 초과, 픽업 확인, 터널 · 레인, 보낸 작업 목표, Isaac Sim 쪽 명령 지연 |
| `/intake/conveyor/drum_status` | `nuclear_interfaces/IntakeDrumStatus` | conveyor → nuclear_manager | 드럼 단계, 경로 · 사유, 나간 쪽 · 센서로 확인한 쪽 · 가져간 쪽 (아래 단계 목록) |
| `/intake/conveyor/gate_verdict` | `std_msgs/String` JSON | conveyor → nuclear_manager → monitor_bridge | 게이트 판정마다: `session`, `index`, `route`, `reasons`, `dose_measured_msvh`, `dose_limit_msvh`, `gate_source` (cameras / model / preset), `source`, `damaged`, `contaminated`, `hits`, `stain_hits`, `label_status`, `label_kind`, `missing`, `detail` |
| `/intake/{cam1,entrance,cam2}/verdict` | `nuclear_interfaces/DrumVerdict` | 카메라 → conveyor | `gate`: 장면별 외형 · 형상 판정, 못 본 장면, 라벨. `pickup`: Cam2 로 잰 중심 · 높이 · 기울기 |
| `/intake/{cam1,entrance}/inspection_reply` | `std_msgs/String` JSON | 카메라 → nuclear_manager → monitor_bridge | 판정 하나마다: `session`, `camera`, `drum`, `kind` (damage / label), `shot`, `stamp` (영상의 image_stamp), `reply` (판정기의 답 그대로), `jpeg` (이상 맵 · 판독 표시 그림, base64 JPEG). 파일 경로 없음. 판정에는 쓰지 않음. 지난 재생의 늦은 답은 내지 않음 |
| `/intake/{cam1,entrance}/{rgb,depth}` | `sensor_msgs/Image` (rgb8 · 32FC1) | Isaac Sim → 카메라 | 검사가 찍은 영상 한 장씩 (header.stamp = 찍은 일의 `image_stamp`). 토픽 이름은 layout 의 `cameras.images` |
| `/intake/cam2/request` | `std_msgs/String` JSON | conveyor → cam2 | `{"drum", "request"}` 픽업 지점에 선 드럼을 재 달라는 요청 |
| `/intake/arm1/task` | `nuclear_interfaces/IntakeArmTask` 액션 | conveyor → arm1 | `task: palletize`, 등급(라벨 판독 종류 → 등급, 없으면 투입 때 등급), Cam2 로 잰 자리 |
| `/intake/arm2/task` | `nuclear_interfaces/IntakeArmTask` 액션 | conveyor → arm2 | `task: overpack` |
| `/intake/arm3/task` | `nuclear_interfaces/IntakeArmTask` 액션 | conveyor → arm3 | `task: fasten`, `unit` (Isaac Sim 의 `seal` 토픽 `at_seal_stop` 을 받으면). 결과 `sealed` · `partial` |
| `/intake/sim/*` | `std_msgs/String` JSON, `std_srvs/Trigger` | Isaac Sim ↔ 노드 | [conveyor_diverter README 의 "ROS 2 제어"](../../isaacsim/scene/conveyor_diverter/README.md) |

드럼 단계는 다음과 같습니다.
- 본선: `fed` → `gating` (카메라 판정 기다림) → `gated` → `at_pickup`
- 본선 끝: `palletized` (ARM #1 이 팔레트에 올림) 또는 `exited`
- 우회 터널: `at_stand` (핫셀 받침) → `packed` (오버팩에 넣음)
- 이상: `lost`

서비스는 `/intake/manager/{start,stop,estop,reset}` (`std_srvs/Trigger`, nuclear_manager 가 엶) 입니다.

`intake.launch.py` 의 manager 인자: `manager` (기본 true), `manager_dashboard` (SCADA 대시보드, 기본 true),
`manager_startup_latch` (기본 false). `nuclear_manager` 는 원래 뜰 때마다 시설 비상정지로 시작해 운전원 리셋을 기다립니다.
반입 라인과 띄울 때는 이것을 끄고, 리셋하지 않은 정지 기록 (`logs/facility_estop_latch.json`) 이 남았을 때만 정지로 시작합니다.

### 판단

- **게이트 판정** (`cams`)
  - 드럼이 게이트를 지나면 conveyor 가 cam1 · entrance 판정이 다 올 때까지 기다립니다.
    - 기다리는 시간은 Isaac Sim 검사 설정의 `gate_wait_s`, 시뮬레이션 시간입니다.
    - 기다리는 동안 본선 벨트를 세웁니다. 경로 요청 순서가 드럼 순서와 같아야 분기 암이 맞는 드럼에 열리기 때문입니다.
  - 판정을 합치는 규칙:
    - 장면 하나 안에서는 모델들을 투표 규칙으로 합칩니다.
    - 형상 채널이 이상이면 파손입니다. 형상은 정상인데 색 영상이 이상이면 오염입니다.
    - 카메라 노드 로그는 형상 채널을 쓸 때 `형상 이상 …, 색 영상 이상 …` 으로 나눠 적습니다 (형상 이상 = 파손, 색만 이상 = 오염).
    - 못 본 장면이 있으면 정상이라고 하지 않습니다.
  - 판정기가 준비되지 않았거나 (`server_ok false`) 판정이 오지 않으면, 드럼에 정해 둔 값(`preset`)을 씁니다 (Isaac Sim 안의 제어기와 같음).
  - 오염 · 손상은 카메라 노드 안의 모델(AnomalyDINO 등, `drum_vision.inspector` = 검사 서버와 같은 코드)이 판정합니다. 카메라 노드는 밝기 · 색 규칙을 쓰지 않습니다.
  - 영상은 Isaac Sim 이 `sensor_msgs/Image` 로 보내고, 찍은 일 (`/intake/sim/captures`) 의 `image_stamp` 로 맞춥니다. 반입 목록은 `/intake/sim/manifest` (latched). 파일 경로를 주고받지 않으므로 카메라 노드는 다른 PC 에서 돌려도 됩니다. 모델 기준 폴더 (`models/weights`) 만 그 PC 에 있으면 됩니다.
- **픽업 확인** (`cams` + `arm1`)
  - 드럼이 픽업 지점에 서면 ARM #1 의 가라앉기 시간 뒤 Cam2 를 찍습니다.
  - 윗면 원을 맞춰 잰 중심을 ARM #1 의 집을 자리로 넘깁니다. 허용치(중심 20 mm, 높이 35 mm, 기울기 3°) 밖이어도 잰 자리를 씁니다.
  - 못 맞추면 2 초 뒤 다시 잽니다. 3 번 실패하면 Isaac Sim 의 드럼 자세로 집습니다.
- **ARM #1** (`arm1`)
  - 등급 팔레트의 빈 자리를 먼 자리부터 잡아 `palletize` 를 보냅니다.
  - 못 잡으면 한 드럼에 2 번까지 다시 시도하고, 넘으면 대역이 치웁니다. 궤적을 못 만들면 바로 대역입니다.
  - 4 자리가 차면 `exchange_after_s` 뒤 팔레트를 교체합니다. Isaac Sim 이 `started` 를 보낸 뒤 Forklift C 가 꽉 찬 팔레트를 옮기고 ARM #1 이 빈 팔레트를 놓으면 `exchanged` 를 보냅니다 (그때 자리 장부를 비움, 그동안 그 등급 팔레트는 찬 것으로 둠).
  - 꽉 찬 팔레트를 어느 저장 칸으로 보낼지와 보충 스택을 언제 채울지는 `nuclear_manager` 가 정합니다 (`forklift/request` → `forklift/mission`).
- **터널 · 레인** (`repack`)
  - 터널 벨트 · 셔터 · 받침 정지와 레인 벨트 · 이송대 · 출구 문을 conveyor 가 정합니다.
  - 오버팩이 차면 `seal_stand_in_s` 뒤 내보냅니다. 레인 모드를 `out` 으로 바꾸면 Isaac Sim 이 팔레트를 출구로 보냅니다.
  - 덮개가 있으면 (layout 의 `repack.lid`): 덮개를 덮은 오버팩(`units` 의 `lid_on`)을 바로 내보냅니다. 출구 벨트를 체결 정지 지점(`lane.seal_b`)에 세워 `seal_hold` 로 알리고, `seal` 의 `released` 를 받으면 다시 돌립니다 (정지 지점이 출구 문 앞 `door_open_before` 안이면 문을 다 연 뒤). 정지 지점까지의 벨트가 비어야 다음 오버팩을 내보냅니다.
- **ARM #2** (`repack`)
  - 받침의 드럼과 적재 지점의 오버팩 중심을 위치 측정 커튼으로 잽니다.
  - 오버팩 팔레트 일(`units`)을 놓치면 `arm2/state` 의 오버팩 목록(5 Hz)으로 메꿉니다. 재생을 시작하자마자 보낸 첫 오버팩의 `at_load` 는 ROS 2 연결이 맺어지기 전이라 사라질 수 있습니다.
  - 측정이 검증을 못 지나면 `retry_s` 뒤 다시 잽니다. 횟수를 넘으면 맞춘 값(명목 자리 근처일 때)이나 PhysX 자세를 씁니다.
  - 그렇게 검증되지 않은 자리로 넣을 때는 위에서 놓습니다 (`drop_release auto`).
  - 못 잡거나 못 넣거나 궤적을 못 만들면 대역이 오버팩에 넣습니다. 드럼을 지우지 않습니다.
  - 상단 카메라가 있으면 Isaac Sim 이 그것으로 먼저 잽니다. `measured` 의 `camera` (발자국 틈 `tight`, 상한 테두리 `hooks_on_damage`, 기울기 `leaning`, 넣는 자리 옮기기 `shifted`)로도 위에서 놓을지 정하고, `pack` 에 그대로 돌려줍니다.
  - 넣은 드럼: `lid_ready` 의 `drum_view` (PhysX 자세)이 덮개에 걸리면 (`drum_blocks_lid`, Isaac Sim 의 `lid_seal.SealSpec.drum_blocks_lid` 와 같은 규칙) 덮기 전에 대역이 바로 세우게 합니다 (`straighten`, 한 번).
  - 덮개 단계가 `lid.give_up_s` − 30 s 를 넘기면 그만두게 합니다 (`lid_give_up`). ARM #2 가 덮개를 옮기는 중이면 그 한 바퀴 뒤에 다시 보냅니다.
  - 덮개: `lid_ready` 면 `lid` 를 보냅니다 (넣기보다 먼저). `lid_checked` 가 어긋났으면 `lid.max_attempts` 번까지, 덮개가 `lid.regrasp_tilt_deg` 보다 기울지 않았으면 다시 덮고, 아니면 대역(`lid_stand_in`)입니다. ARM #2 를 못 쓰거나 궤적을 못 만들어도 대역입니다.
- **비상 정지**
  - conveyor 가 모든 벨트(터널 · 레인 포함)를 0.3 s 에 걸쳐 세우고 투입을 멈춥니다. `line_cmd` 의 `estop` 으로 Isaac Sim 에 알립니다.
  - Isaac Sim 은 ARM #1 · ARM #2 를 그 자리에 멈춥니다. ARM 노드는 새 작업을 보내지 않습니다.
  - 분기 암 · 셔터 · 출구 문은 계속 제어합니다.

## 테스트

```bash
python3 -m pytest -q ros2_ws/src/nuclear_intake/test        # 저장소 루트에서, rclpy 없이
```

Isaac Sim · ROS 2 없이 판단 로직만 검사합니다.

- `test_line_logic.py`
  - 빔 깜빡임 무시 · 통과 판정, 분기 암, 끝 구간 정지
  - 경로 판정, 투입, 라인 배치 읽기
- `test_parts_logic.py`
  - 카메라 판정 합치기, Cam2 윗면 맞추기, 팔레트 장부
  - 게이트 판정 → `gate_verdict`, 라인 배치의 `cameras` (영상 토픽 · 판정기 설정) 읽기
- `test_gate_inspection.py`
  - `sensor_msgs/Image` 필드 → numpy (rgb8 · bgr8 · 32FC1 · 16UC1, step 여백)
  - 찍은 일과 영상을 `image_stamp` 로 맞추기 (순서 상관없이), 반입 목록 기다리기, 시간 초과 · 판정기 실패의 오류 답
  - 판정 → `inspection_reply` (그림은 base64 JPEG)
  - 터널 받침 정지 · 셔터, 레인 내보내기
  - ARM #1 다시 시도 · 대역 · 팔레트 교체
  - ARM #2 위치 측정 · 위에서 놓기 · 대역 넣기
  - 게이트 판정 기다리기 · 시간 초과, 픽업 확인 → ARM #1 목표, 비상 정지, 오버팩 내보내기 시각
- `test_repack_seal_logic.py` (덮개 · 볼트 체결이 있는 `repack`)
  - 체결 정지 지점에 세우고 `released` 로 풀기, 덮개를 덮은 오버팩 내보내기
  - 상단 카메라 값으로 위에서 놓기, ARM #2 덮개 다시 덮기 · 대역
  - 놓친 `at_load` 를 `arm2/state` 의 목록으로 메꾸기, 넣은 드럼 바로 세우기 · 덮개 단계 그만두기

노드와 Isaac Sim 사이의 실제 통신은 위 실행으로 확인합니다.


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

### ROS 모드 제염 복귀

제염 부스 입구에서 드럼을 완료 처리하지 않고 설비 내부 세척·선량 재측정 후 본선 또는 우회 터널로 합류시킵니다. 내부 제염 설비는 Isaac Sim이 구동하며 본선 명령 단절·비상 정지 때 함께 멈춥니다. `decon_entered`·`decon_rejoined` 이벤트 동안 conveyor 노드는 드럼 장부를 유지하고 본선 복귀 후 ARM #1 픽업을 이어갑니다. 최종 exit에는 최초 분기(`exit`)와 합류 뒤 마지막 출구(`final_exit`)를 구분해 보냅니다.
