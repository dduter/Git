# forklift_c

NVIDIA Isaac Sim 공식 에셋 Forklift C (`Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd`) 를 쓰는 지게차입니다. 시설에서 쓰던 Forklift B (`forklift_b.usd`) 보다 큽니다.
지금 들어 있는 기능은 **목적지 명령 주행** (`goal_nav/`) 하나입니다. 목적지는 이름으로만 정해 둡니다. 명령이 들어오면 지금 자세에서 그곳까지 AMR 지도 격자 위의 Hybrid A* 로 경로를 만들고, 그 경로를 따라갑니다.

| | Forklift B | Forklift C |
| --- | --- | --- |
| 외곽 (길이 × 폭 × 높이) | 3.03 × 1.13 × 2.93 m | 3.73 × 1.36 × 2.17 m |
| 바퀴 | 뒤 조향 · 구동 바퀴 1 개, 앞 롤러 4 개 | 앞 고정 바퀴 2 개 (반지름 0.323 m), 뒤 조향 바퀴 2 개 (반지름 0.257 m, 바퀴마다 ±45 도) |
| 축간거리 | 1.39 m | 1.65 m |
| 최소 회전 반지름 | 1.30 m (조향 0.82 rad) | 2.06 m (애커먼, 안쪽 바퀴 45 도). 설정의 조향 한계 0.66 rad 로 2.13 m, 계획은 2.84 m |

## 구성

```
forklift_c/
├── goal_nav/                     목적지 명령 주행
│   ├── goal_nav.sh               실행기 (Isaac Sim, --cpu 면 기구학 모델)
│   ├── run_isaac.py              Isaac Sim: 반입 라인 맵 + Forklift C, 명령 → 계획 → 추종
│   ├── run_cpu.py                Isaac Sim 없이 기구학 모델로 같은 흐름
│   ├── goal_navigator.py         상태 기계 (idle · stopping · planning · driving), 줄 · 가로채기, 출발 자세 빼내기
│   ├── destinations.py           목적지 이름 → 마지막 자세 · A* 목표 (facility_zones.yaml 의 자리)
│   ├── forklift_c_model.py       Forklift C 기하, 애커먼 조향, 바퀴 각속도
│   ├── command_link.py           명령 받는 TCP 포트 (한 줄에 JSON 또는 단어 하나)
│   ├── ros_link.py               --ros: 같은 명령 JSON 을 ROS 2 토픽 (/forklift_c/sim/*, std_msgs/String) 으로도 주고받음
│   ├── send_goal.py              명령 보내는 CLI (표준 라이브러리만)
│   ├── session.py                두 실행기가 함께 쓰는 틀: 명령 · 진행 알림 · 지도 창 · 결과
│   ├── nav_config.py             설정 읽기 (forklift_c.geometry → vehicle · footprint)
│   ├── pallet_ops.py             팔레트 다루기 임무: 목적지 · 곧게 밀고 들어가기 · 리프트 · 이벤트, 좁은 자리 빠져나오기 (Isaac Sim 없이 import)
│   ├── isaac_plant.py            Isaac Sim 관절 구동: 자세 · 리프트 읽기, 속도 PID · 조향 · 바퀴 · 리프트 쓰기 (반입 라인이 씀)
│   ├── cache_forklift_c.py       NVIDIA 에셋 받아 두기 (선택, 약 500 MB, Git 제외)
│   ├── config/goal_nav.yaml      장면 · Forklift C · 목적지 · 계획기 · 제어기 · 명령 포트
│   └── tests/                    CPU 단위 테스트 (test_goal_nav.py, test_pallet_ops.py)
├── assets/                       비어 있음 (.gitkeep)
├── usd/                          비어 있음 (.gitkeep). cache_forklift_c.py 가 nvidia_forklift_c/ 에 받음 (Git 제외)
└── artifacts/                    실행 결과 (Git 제외)
```

## project 의 지게차 코드와 떼어 둔 것

- **쓰지 않고 고치지 않는 것**: `forklift_b/forklift_rig.py`, `forklift_b/forklift_safety.py`, `scene/conveyor_diverter/forklift_cell*.py`, `scene/conveyor_diverter/config/forklift.yaml`, `nuclear_interfaces/action/ForkliftTransport.action`, `/forklift_b/*` 토픽. project 의 웨이포인트 계획기 (`ForkliftAutonomousPlanner`) 대신 이 기능이 목적지까지의 경로를 직접 만듭니다.
- **장면**: 장면 파일은 그대로 둡니다. 세션 레이어에서 Forklift B (`/World/Robots/ForkliftB`) 를 끄고 `/World/Robots/ForkliftC` 를 새로 둡니다.
- **함께 쓰는 코드**: 어제 만든 것이고 project 브랜치에는 없습니다.
  - `scene/forklift_nav/` 의 격자 (`occupancy.py`), Hybrid A* (`hybrid_astar.py`), 궤적 (`nav_task.py`), 속도 PID, OpenCV 지도 창
  - `forklift_b/path_tracking/` 의 조향 제어기 · 궤적 생성 · 평가
  - 차량 값은 모두 설정으로 넘기므로 Forklift B 값은 쓰지 않습니다.
  - 하나 남은 연결: `forklift_b/path_tracking` 을 import 하면 `forklift_b/__init__.py` 가 `forklift_safety` 를 import 합니다. 부르지는 않습니다.
- **반입 라인의 팔레트 교체도 이 주행을 씁니다** (`scene/conveyor_diverter/forklift_cell.py`, `intake_line.sh`): `pallet_ops.MissionRunner` 가 목적지 주행 두 벌 (빈 차체 · 실은 차체) 로 교체 · 보충 임무를 차례로 돌리고, `isaac_plant.ForkliftCPlant` 가 관절에 씁니다. 다른 로봇이 길을 막으면 `MissionRunner.replan` 으로 다시 계획합니다.
- **ROS 2 는 따로 붙입니다** (`--ros`). 액션 노드는 `ros2_ws/src/forklift_c/nuclear_forklift_goal_nav` 에 있고, `Forklift B` 의 `ForkliftTransport` 액션 · `nuclear_manager` 오케스트레이터와는 따로입니다. 아래 [ROS 2](#ros-2) 를 보세요.

## 실행

```bash
bash isaacsim/forklift_c/goal_nav/goal_nav.sh                                  # 창을 띄우고 명령을 기다림
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --goals load_a storage_a1 home   # 처음에 줄 세울 목표 (그 뒤에도 명령을 받음)
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --headless --goals load_b home   # 창 없이, 다 가면 끝
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --controller lqi --smooth        # 조향 제어기 (기본 mpc) · G2 궤적
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --pallets none                   # 적재 자리 팔레트 A · B 를 끔
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --goals load_a home        # Isaac Sim 없이 기구학 모델로
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --serve                    # 기구학 모델로 명령을 기다림
```

- 장면은 반입 라인 `intake_line.sh` 가 만드는 `scene/facility/facility_intake_line.usd` 입니다 (43.2 × 28 m 맵). 없으면 먼저 `bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild` 로 만듭니다 (만든 뒤 창을 닫아도 됨).
  - 이때 시설 설정이 내보낸 `facility/facility.usd` 보다 새것이면 시설 USD 도 다시 내보냅니다 (1 분쯤). 시설 USD 는 재생용 USD 의 아래 깔개입니다.
  - 다른 장면을 쓰려면 `--line-usd` 로 줍니다.
- Forklift C USD 는 NVIDIA 에셋 서버에서 바로 읽습니다. 텍스처까지 약 500 MB 라 처음에는 느립니다.
- 미리 받아 두려면 `python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py` 를 실행합니다. `usd/nvidia_forklift_c/` 에 받고 Git 에는 넣지 않습니다.
- 다른 파일을 쓰려면 `--forklift-usd` 로 경로나 URL 을 줍니다.
- 창 모드는 창을 닫을 때까지 돕니다.
- `--headless --goals ...` 는 줄 세운 목표가 다 끝나면 끝납니다. `--serve` 를 붙이면 계속 기다립니다.

## 명령

다른 터미널에서 보냅니다.

```bash
python3 isaacsim/forklift_c/goal_nav/send_goal.py --list                # 목적지 목록
python3 isaacsim/forklift_c/goal_nav/send_goal.py --wait load_a         # 바로 감, 도착 · 실패까지 진행 상황
python3 isaacsim/forklift_c/goal_nav/send_goal.py --queue storage_b2    # 지금 목표 뒤에 줄 세움
python3 isaacsim/forklift_c/goal_nav/send_goal.py --pose 30,15,0        # 자세 (기준점 P x,y, 포크 방향 도)
python3 isaacsim/forklift_c/goal_nav/send_goal.py --status              # 지금 자세 · 목표 · 줄
python3 isaacsim/forklift_c/goal_nav/send_goal.py --cancel cli-123     # 그 목표만 취소
python3 isaacsim/forklift_c/goal_nav/send_goal.py --stop                # 목표와 줄을 모두 지우고 섬 (--clear 는 줄만)
python3 isaacsim/forklift_c/goal_nav/send_goal.py --watch               # 진행 상황만 계속 봄
echo load_a | nc -q1 127.0.0.1 47820                                    # nc 로도 됨
```

한 줄에 명령 하나를 보냅니다. JSON (`{"cmd": "goto", "goal": "load_a", "id": "job-1"}`) 이나 단어 (`load_a`, `queue home`, `pose 30 15 0`, `stop`) 모두 됩니다.

| 명령 | 하는 일 |
| --- | --- |
| `goto` | 가던 목표를 그만두고 (`preempted`) 바로 이 목표로 갑니다. 줄은 그대로 둡니다. |
| `queue` | 줄 끝에 세웁니다. |
| `cancel` | `id` 를 준 목표만 취소합니다 (가던 목표면 서고, 줄에 있으면 뺍니다). `id` 없이 보내면 `stop` 과 같습니다. |
| `stop` | 목표와 줄을 모두 지우고 섭니다. 줄에서 뺀 목표에도 `cancelled` 를 알립니다. |
| `clear` | 줄만 지웁니다 (뺀 목표마다 `cancelled`). |
| `list` | 목적지 목록을 돌려줍니다. |
| `status` | 지금 상태를 돌려줍니다. |

명령마다 바로 답이 옵니다 (`ok`, `id`). 진행 상황은 붙어 있는 모든 연결에 JSON 한 줄씩 보냅니다. 순서는 `accepted` · `queued` → `stopping` → `planning` → `planned` → `driving` → `arrived` · `failed` · `preempted` · `cancelled` 이고, 끝난 이벤트에는 마지막 자세 오차 (`pose_err`: 옆 · 앞뒤 · 방향) 와 추종 결과가 붙습니다.

## 목적지

`config/goal_nav.yaml` 의 `destinations` 에 둡니다. 자리는 `scene/facility/config/facility_zones.yaml` 의 점 경로 (`at`) 와 포크 방향 (`fork`) 으로 적습니다.

| kind | 서는 자리 |
| --- | --- |
| `pickup` | 팔레트 · 스택 가운데를 향해 포크를 돌리고, 포크 끝이 팔레트 앞면에서 `dock.standoff_m` (0.30 m) 떨어진 자리에 섭니다. |
| `drop` | 포크 가운데가 칸 가운데 위에 오게 섭니다 (팔레트를 내려놓을 자리). |
| `park` | 기준점 P 가 그 자리, 방향이 `fork` 입니다. 명령으로 준 자세도 이것으로 봅니다. |

- `pickup` · `drop` 은 마지막 자세에서 `dock.run_in_m` (2.5 m) 뒤가 A* 목표입니다. 거기서부터는 `run_in_speed_mps` 로 곧게 들어갑니다.
- 기본 목적지:
  - `home` (Forklift B 대기 자리)
  - `load_a`, `load_b` (ARM #1 적재 자리 팔레트, 북향)
  - `arm1_stack` (ARM #1 보충 스택, 서향)
  - `empty_stack` (빈 팔레트 스택)
  - `storage_a1`, `a2` · `storage_b1`, `b2` (청정 저장 칸 앞줄), `storage_b3` (B 뒷줄 서쪽)
  - `storage_q1` ~ `q4` (격리 Q1 앞줄 · 뒷줄), `storage_q5`, `q6` (격리 Q2 앞줄)
  - 저장 칸은 `facility_zones.yaml` 의 바닥 구획선 칸 (`floor_slot_markers_xy`) 중 지금 맵에서 비어 있는 칸입니다. 모형 팔레트가 놓인 칸 (`slots_xy`) 은 뺐습니다.
  - 격리 앞줄 칸 (y 6.20) 은 진입 구간을 1.5 m 로 줄였습니다 (`run_in_m`). 2.5 m 면 진입 시작 자세에서 차체 뒤가 남쪽 벽에 닿습니다.
  - 자리는 모두 `facility_zones.yaml` 을 읽으므로 맵이 바뀌면 따라갑니다. 지금 맵은 project 순찰 개편 + minjin 북쪽 4 m 확장 (43.2 × 28 m) 입니다. 적재 자리는 y 22.45, 청정 저장 앞줄은 y 21.85 입니다.

## ROS 2

`--ros` 를 주면 TCP 포트와 같은 명령 JSON 을 ROS 2 토픽으로도 주고받습니다 (`goal_nav/ros_link.py`).
- Isaac Sim 의 rclpy (jazzy, 파이썬 3.11) 는 `nuclear_interfaces` 를 쓰지 못합니다. 그래서 반입 라인처럼 경계는 `std_msgs/String` JSON 만 씁니다.
- 액션은 ROS 2 쪽 노드 [nuclear_forklift_goal_nav](../../ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/README.md) 의 `goal_nav` 가 받습니다 (`/forklift_c/navigate`, `nuclear_interfaces/action/ForkliftNavigate`).

```
send_goal · ros2 action · 다른 노드
└─ /forklift_c/navigate (ForkliftNavigate)        goal_nav 노드 (ros2_ws/src/forklift_c/nuclear_forklift_goal_nav)
   └─ /forklift_c/sim/command · reply · events · state · destinations   (std_msgs/String JSON)
      └─ Isaac Sim goal_nav.sh --ros (ros_link.py -> GoalNavigator)
```

```bash
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --ros                     # Isaac Sim (도메인 기본 129, --ros-domain N)
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --cpu --ros               # 기구학 모델 (ROS 2 jazzy 를 source 한 셸)
ROS_DOMAIN_ID=129 ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal load_a
ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py           # 한 번에 (cpu:=true 면 기구학 모델)
```

- **Isaac Sim 쪽:** `goal_nav.sh --ros` 는 `intake_line.sh` 처럼 Isaac Sim 의 jazzy 라이브러리 (`exts/isaacsim.ros2.bridge/jazzy/lib`) 와 `ROS_DISTRO` · `RMW_IMPLEMENTATION` · `ROS_DOMAIN_ID` 를 맞춥니다. `run_isaac.py` 가 `isaacsim.ros2.bridge` 를 켠 뒤 그 rclpy 로 연결합니다.
- **--cpu --ros:** 시스템 `python3` 의 rclpy 를 씁니다.
- **--ros 를 주면:** `--headless --goals` 여도 목표가 끝난 뒤 끝나지 않고 명령을 기다립니다.

| 토픽 (`ros.namespace`, 기본 `/forklift_c/sim`) | 방향 | 내용 |
| --- | --- | --- |
| `command` | ROS → Isaac | 명령 한 줄 (TCP 와 같은 꼴). `req` 를 붙이면 답에 그대로 돌려줌 |
| `reply` | Isaac → ROS | 명령마다 답 (`ok`, `id`, `req`, `error`) |
| `events` | Isaac → ROS | 진행 상황. `planned` 에는 `path` (0.25 m 간격 `[x, y, 도, 방향]`) 를 붙임 |
| `state` | Isaac → ROS | `ros.state_hz` (10 Hz, 시뮬레이션 시간): 자세 · 속도 · 조향 · 가는 목표 · 줄 · 남은 거리 |
| `destinations` | Isaac → ROS | 목적지 목록 (latched) |

## 동작

- **지도**:
  - AMR (Nova Carter Nav2) 지도 `ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml` 를 씁니다.
  - 여기에 팔레트, 팔레트 스택, `scene.open_doors` 에 없는 닫힌 자동문을 더합니다.
  - Isaac 실행에서는 장면 충돌체 (바닥 위 0.06 ~ 2.6 m) 도 더합니다.
  - 청정 · 격리 자동문은 여는 제어기가 없어서, 문짝 prim 을 끄고 열린 것으로 봅니다 (기본 둘 다).
- **명령 → 계획**:
  - 움직이는 중이면 먼저 세운 뒤 지금 자세 (위치는 정확히 안다고 가정) 에서 Hybrid A* 로 계획합니다. 계획기는 `scene/forklift_nav/hybrid_astar.py` 이고, 차체를 원 6 개로 덮고 여유는 0.15 m 입니다.
  - 계획은 따로 도는 스레드에서 돌고, 그동안 지게차는 섭니다.
  - 계획한 경로는 3 차 Hermite 궤적 (`--smooth` 면 5 차 G2) 으로 바꿉니다.
- **출발 자세 빼내기**:
  - 계획기는 원 덮개라 차체 앞뒤 끝을 실제보다 약 0.7 m 크게 봅니다. 그래서 팔레트 앞 standoff 자리에 선 채로는 계획을 시작할 수 없습니다.
  - 이때는 실제 사각형이 닿지 않는 한 곧게 뒤로 (안 되면 앞으로) `goal.escape_max_m` (2.5 m) 까지 빼낸 자리에서 계획하고, 그 곧은 구간을 경로 앞에 붙입니다.
- **목적지 자세 검사**: 원 덮개가 아니라 실제 차체 사각형 둘레와 장애물 사이 거리 (`goal.final_min_clearance_m`) 로 봅니다. 궤적 어디서든 차체가 닿으면 실패로 알립니다.
- **추종**: 조향 제어기는 `forklift_b/path_tracking` 의 것을 씁니다. 기본은 MPC (외란 추정 칼만 필터 + LTV-MPC) 이고 Stanley · LQI · `*_dock` 도 됩니다. 속도는 PID 로 맞춥니다.
- **조향 (Isaac)**:
  - 자전거 모델 조향각 δ 를 애커먼으로 두 rotator 관절에 나눕니다. 회전 중심은 앞바퀴 축 연장선 위에 옵니다.
  - 뒷바퀴 i 의 각은 `φ_i = -atan(tan δ / (1 - tan δ · y_i / L))` 입니다 (y_i = 킹핀 ±0.406 m).
  - 잰 조향각은 두 관절 값을 거꾸로 풀어 평균합니다.
- **구동 (Isaac)**:
  - PID 가 낸 기준점 속도를, 잰 조향각으로 정한 강체 운동 (속도 v, 각속도 v tan δ / L) 에 맞는 바퀴 각속도로 나눕니다.
  - 기본은 앞바퀴 둘만 구동합니다 (`forklift_c.drive_wheels: front`, 실제 카운터밸런스 지게차와 같음). 이때 뒷바퀴는 감쇠 0 으로 자유롭게 구릅니다.
  - `all` 이면 네 바퀴를 모두 구동합니다.
- **지도 창**: OpenCV 지도 창 (`scene/forklift_nav/map_viewer.py`) 에 목적지 (보라 화살표 · 이름 · 칸), 계획, 지게차 자세, 자취를 그립니다.

## Forklift C 에셋에서 읽은 것

`forklift_c.usd` (Isaac Sim 5.1 에셋) 를 pxr 로 열어 읽은 값입니다. 모두 `config/goal_nav.yaml` 의 `forklift_c.geometry` 에 둡니다.

- **루트**: `/SM_Forklift_C01_01` (ArticulationRoot, scale 0.01 이라 몸체 좌표가 cm), 포크 쪽 = +X.
- **관절**:
  - `left/right_front_wheel_joint` (x 0.269, y ±0.597)
  - `left/right_rotator_joint` (조향, x -1.386, y ±0.406, ±45 도)
  - `left/right_back_wheel_joint` (x -1.383, y ±0.622)
  - `lift_joint` (직선)
- **원본 구동**:
  - 뒷바퀴에만 감쇠 10000 이 있습니다. 그대로 두면 브레이크가 됩니다.
  - 왼쪽 앞바퀴는 acceleration 형입니다.
  - 그래서 세션 레이어에서 바퀴 구동을 모두 force 형으로 바꾸고, 이득은 `world.reset` 뒤에 줍니다.
- **질량**: 원본에는 없어서 충돌 형상 부피 × 기본 밀도로 정해집니다. 몸체 3800 kg, 리프트 450 kg 으로 덮어씁니다 (`forklift_c.mass_kg`, 3 t 급 어림값).
- **관절 부호**: USD 의 관절 축과 body0 에서 읽었습니다. 조향 관절 + 는 위에서 보아 반시계, 바퀴 관절 + 는 포크 쪽으로 구릅니다. 반대면 `steer_joint_sign` · `drive_joint_sign` 만 바꿉니다.

## 결과

`isaacsim/forklift_c/artifacts/goal_nav/{isaac,cpu}_<시각>/` 에 남습니다. 목표마다 다음 파일이 생깁니다.

- `goal_XX_<목적지>.csv`
- `_plan.png` · `_speed.png` · `_map.png` · `_pid.csv`

전체 요약은 `summary.md` · `summary.json` 입니다. 요약에는 계획 길이, 방향 전환, 옆 오차 RMS · 최대, 실제 차체 여유, 끝 자세 오차가 들어갑니다.

## 한계

- **Isaac Sim 에서 아직 돌려 보지 않았습니다.** 확인할 것:
  - 관절 부호
  - 구동 · 조향 이득
  - 질량
  - 문짝 prim 을 끈 결과
  - 저장 칸 · 격리 칸에서 Forklift C 가 돌아 들어갈 자리 (청정 통로 폭 2.8 m, 격리 통로 폭 3.2 m)
  - 장면 안에서 Forklift C 의 크기에 맞는 통로 폭
- 위치 추정 없이 루트 자세를 그대로 씁니다. 움직이는 장애물 (Nova Carter 등) 은 피하지 않습니다.
- 리프트는 0 에 둡니다. 팔레트를 들거나 끼우지 않고 목적지 자세에 서기만 합니다.
- 계획은 출발 때 한 번입니다. 추종 중 막히면 다시 계획하지 않고, 시간 초과로 실패를 알립니다.
- ROS 2 연결 (`ros_link.py`, `ros2_ws/src/forklift_c/nuclear_forklift_goal_nav`) 도 돌려 보지 않았습니다 (colcon build, Isaac Sim 의 jazzy rclpy 로 토픽 주고받기, 액션 취소).

## 확인

```bash
python3 -m pytest -q isaacsim/forklift_c/goal_nav/tests
python3 -m pytest -q ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/test
```

## 출처 · 라이선스

- Forklift C USD 는 NVIDIA Isaac Sim 5.1 에셋 `Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd` (와 `configuration/`, 텍스처) 입니다.
  - 저장소에 넣지 않고 수정하지 않습니다. 실행할 때 에셋 서버에서 참조하거나 `cache_forklift_c.py` 로 받은 사본을 씁니다 (NVIDIA Isaac Sim 에셋 라이선스).
  - 배치 · 구동 형 · 질량은 참조하는 쪽 세션 레이어에서 덮어씁니다.
- 함께 쓰는 계획기 · 제어기의 출처는 [scene/forklift_nav/README.md](../scene/forklift_nav/README.md) 와 [forklift_b/path_tracking/README.md](../forklift_b/path_tracking/README.md) 에 있습니다.
