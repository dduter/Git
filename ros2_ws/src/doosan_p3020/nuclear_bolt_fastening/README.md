# nuclear_bolt_fastening

ARM #3 (Doosan P3020 + 볼트 러너)의 오버팩 볼트 체결을 ROS 2 노드로 제어하는 패키지입니다.

- 반입 라인 (Isaac Sim `isaacsim/scene/conveyor_diverter/intake_line.sh --control ros`)과 연결합니다.
- 노드 `arm3` 은 반입 라인 conveyor 노드 아래에 붙습니다 (`ros2_ws/src/nuclear_intake`).

```
/intake/manager
└─ /intake/conveyor        Isaac Sim 의 seal 토픽 at_seal_stop 을 받으면 IntakeArmTask (task fasten) 목표를 보냄
   └─ /intake/arm3         이 패키지: 볼트 순서 · 다시 조이기 · 그만두기 · 체결 판정 -> Isaac Sim 에 작업 명령
Isaac Sim (INTAKE_CONTROL 에 bolts)   P3020 궤적 · 볼트 러너 토크 감지 정지로 작업을 실행하고 결과를 알림
```

## 하는 일

오버팩 하나가 체결 정지 지점에 서면 다음 순서로 진행합니다.

1. Isaac Sim 이 오버팩을 잡고 나사 관절을 켠 뒤 `at_seal_stop` 을 알립니다.
   - 덮개는 ARM #2 가 덮은 뒤입니다 (덮개 단계는 Isaac Sim 안에서 돎).
2. conveyor 노드가 `arm3` 에 목표를 보냅니다.
3. `arm3` 이 볼트를 대각 순서(`config/seal.yaml` 의 `order`, Isaac Sim 이 layout 으로 보냄)대로 하나씩 `fasten` 합니다.
   - Isaac Sim 은 볼트마다 머리 위로 가서 소켓을 느리게 씌우고, 토크 감지로 멈춘 뒤 올라옵니다.
   - 결과로 체결 높이에 앉았는지, 머리 높이 차, 토크, 멈춘 이유를 알려 줍니다.
4. 앉지 않은 볼트(토크 감지 없이 시간 초과, 머리가 뜸)는 `bolt_max_attempts` 번까지 다시 조입니다.
   - 그래도 안 되면 그 볼트를 남기고 다음 볼트로 갑니다.
5. 다 돌면 `finish` 를 보냅니다.
   - Isaac Sim 은 쉬는 자세로 돌아간 뒤 오버팩을 가볍게 바꿔 출구로 내보냅니다.
   - 못 조인 볼트가 있으면 그 이유를 남깁니다.
6. 목표 결과는 `sealed` (8 개 모두) 또는 `partial` 입니다.

그만두는 경우:
- `give_up_s` 를 넘기면, 하던 볼트가 끝난 뒤 `finish` 로 그만둡니다. 기본값은 Isaac Sim 의 `seal.give_up_s` - 30 s 입니다.
- ARM #3 을 쓰지 못하면 바로 `finish` 합니다.
- Isaac Sim 의 `seal.give_up_s` 는 마지막 안전장치로 남습니다. 노드가 없거나 멈춰도 오버팩은 그 시간 뒤 나갑니다.

비상 정지 (`/intake/manager/estop`)일 때:
- conveyor 가 `line_cmd` 의 `estop` 으로 알리면 Isaac Sim 이 팔과 스핀들을 그 자리에 세웁니다.
- 풀리면 이어 갑니다.
- 그동안 노드는 새 작업을 보내지 않습니다.

토크 감지 정지(`lid_seal.TorqueStop`)는 Isaac Sim 에 둡니다.
- 볼트 러너 제어기 안의 일이고, 물리 스텝마다(120 Hz) 스핀들 속도 · 슬라이드 위치를 봐야 하기 때문입니다.
- 로봇 관절 · 스핀들 값은 ROS 2 로 보내지 않습니다.

## 구성

```
nuclear_bolt_fastening/
├── nuclear_bolt_fastening/
│   ├── fastening_node.py        arm3 노드 (IntakeArmTask 액션 서버, Isaac Sim 과 /intake/sim 토픽)
│   └── logic/fastening.py       rclpy 없이 쓰는 판단 (FasteningLogic, layout 의 arm3 읽기)
├── config/bolt_fastening.yaml   노드 파라미터
├── launch/bolt_fastening.launch.py
└── test/test_fastening_logic.py
```

- 원래 규칙은 `isaacsim/scene/conveyor_diverter/lid_seal_runtime.py` 의 `_bolt_sequence` 입니다 (`--control local` 이 씀).
  - 그쪽은 다시 조이지 않고 8 개를 한 번씩 조입니다.
  - 순서 · 판정 규칙을 바꾸면 두 곳을 함께 고칩니다.
- 볼트 수 · 순서 · 토크 · 시간 초과 · 체결 높이 허용치는 이 패키지에 두지 않습니다.
  - Isaac Sim 이 보내는 `/intake/sim/layout` 의 `arm3` 을 씁니다 (`config/seal.yaml`).

## 실행

```bash
# 빌드 (ros2_ws 에서: cd ros2_ws)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drum_vision nuclear_interfaces nuclear_intake nuclear_bolt_fastening
source install/setup.bash

# 한 번에: Isaac Sim + 반입 라인 노드 전부 + arm3
ros2 launch nuclear_intake intake_all.launch.py

# 따로
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros            # 셸 1 (본선 · 카메라 · ARM #1 · 재포장 · ARM #3 을 ROS 2 가)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py                 # 셸 2: arm3 도 함께 뜸
ROS_DOMAIN_ID=129 ros2 launch nuclear_bolt_fastening bolt_fastening.launch.py # arm3 만
```

- `intake_line.sh --control line,bolts` 면 본선과 ARM #3 만 ROS 2 가 맡습니다.
- 재포장 라인(터널 · 레인 · 체결 정지 지점 · ARM #2 · 덮개)은 `repack` 으로 `nuclear_intake` 의 conveyor · arm2 노드가 맡습니다. 체결 정지 지점에 세우는 것은 conveyor 노드, 볼트를 조이는 것은 이 노드입니다.
- `nuclear_intake` 의 `intake.launch.py` 는 이 패키지가 빌드돼 있으면 `bolt_fastening.launch.py` 를 함께 띄웁니다 (`bolts:=false` 로 끔).

```bash
export ROS_DOMAIN_ID=129
ros2 topic echo /intake/arm3/status                    # 체결한 · 못 다 조인 오버팩 수, 로봇 상태
ros2 topic echo /intake/sim/seal                       # 체결 정지 지점의 오버팩 (at_seal_stop · finished · released)
ros2 action send_goal /intake/arm3/task nuclear_interfaces/action/IntakeArmTask "{task: fasten, unit: 2}" --feedback
```

## 토픽 · 액션

| 이름 | 형식 | 방향 | 내용 |
| --- | --- | --- | --- |
| `/intake/arm3/task` | `nuclear_interfaces/IntakeArmTask` 액션 | conveyor → arm3 | `task: fasten`, `unit` (오버팩 팔레트 번호), `drum_index`. 결과 `sealed` · `partial`, 피드백은 조인 볼트 수 · 하는 볼트 |
| `/intake/arm3/status` | `std_msgs/String` JSON, 1 Hz | arm3 → | 로봇 상태, 기다리는 오버팩, 체결 · 부분 체결 수, 보낸 작업 수 |
| `/intake/sim/arm3/job` | `std_msgs/String` JSON | arm3 → Isaac Sim | `fasten {job, unit, bolt}` · `finish {job, unit, problem}` |
| `/intake/sim/arm3/events` | `std_msgs/String` JSON | Isaac Sim → arm3 | `started` · `bolt_done {bolt, seated, record}` · `parked` · `rejected` · `failed` |
| `/intake/sim/arm3/state` | `std_msgs/String` JSON, 5 Hz | Isaac Sim → arm3 | `ready`, `failed`, `busy`, `parked`, `estop`, `paused` |
| `/intake/sim/seal` | `std_msgs/String` JSON | Isaac Sim → conveyor · arm3 | `at_seal_stop` · `finished {sealed, bolts_seated, problem}` · `released` |

## 테스트

```bash
python3 -m pytest -q ros2_ws/src/doosan_p3020/nuclear_bolt_fastening/test      # 저장소 루트에서, rclpy 없이
```

다음 판단을 검사합니다.
- 대각 순서로 조이기, 앉지 않은 볼트 다시 조이기 · 남기기
- 로봇이 바쁠 때 · 비상 정지일 때 기다리기, 거절된 작업 다시 보내기
- 시간 초과 · 로봇 고장 때 그만두기, Isaac Sim 이 먼저 끝낸 오버팩

노드와 Isaac Sim 사이의 실제 통신은 위 실행으로 확인합니다.
