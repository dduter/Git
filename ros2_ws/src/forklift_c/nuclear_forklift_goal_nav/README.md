# nuclear_forklift_goal_nav

Forklift C 목적지 주행을 ROS 2 액션으로 받는 패키지입니다.
- 계획 · 추종은 Isaac Sim 쪽 [isaacsim/forklift_c/goal_nav](../../../isaacsim/forklift_c/README.md) 이 합니다.
- 노드 `goal_nav` 는 액션 목표를 Isaac Sim 명령으로 바꿔 보내고, 진행 상황을 피드백 · 결과로 돌려줍니다.

```
액션 클라이언트 (send_goal, ros2 action, 다른 노드)
└─ /forklift_c/navigate      ForkliftNavigate 액션 (이 패키지의 goal_nav 노드)
   └─ /forklift_c/sim/*      std_msgs/String JSON 토픽
      └─ Isaac Sim           goal_nav.sh --ros (ros_link.py): 명령 -> Hybrid A* 계획 -> MPC + 속도 PID 추종
```

Isaac Sim 의 rclpy (jazzy, 파이썬 3.11) 는 `nuclear_interfaces` 를 쓰지 못합니다. 그래서 반입 라인 (`ros2_ws/src/nuclear_intake`) 처럼 경계는 `std_msgs/String` JSON 토픽만 쓰고, 액션은 이 노드가 받습니다.

## 인터페이스

| 이름 | 종류 | 내용 |
| --- | --- | --- |
| `/forklift_c/navigate` | 액션 `nuclear_interfaces/action/ForkliftNavigate` | 목표: `destination` (이름) 또는 `pose` `[x, y, 도]`, `queue`. 피드백: 상태 · 자세 · 속도 · 남은 거리 · 앞 목표 수. 결과: `outcome` · 끝 자세 오차 · 경로 길이 · 주행 시간 · 옆 오차 RMS |
| `/forklift_c/stop` | 서비스 `std_srvs/Trigger` | 목표와 줄을 모두 지우고 섬 (진행 중인 액션은 `cancelled` 로 끝남) |
| `/forklift_c/list_destinations` | 서비스 `std_srvs/Trigger` | 목적지 목록 (`message` 에 JSON) |
| `/forklift_c/pose` | 토픽 `geometry_msgs/PoseStamped` | 지금 자세. 기준점 P (앞바퀴 축 가운데), `frame_id` map (시설 좌표 = AMR 지도 좌표) |
| `/forklift_c/plan` | 토픽 `nav_msgs/Path` (latched) | 계획한 궤적 (0.25 m 간격) |

Isaac Sim 쪽 토픽은 `sim_namespace` (기본 `/forklift_c/sim`) 아래에 있습니다.

| 토픽 | 방향 | 내용 |
| --- | --- | --- |
| `command` | 노드 → Isaac Sim | `{"cmd": "goto" \| "queue", "goal" \| "pose", "id"}`, `{"cmd": "cancel", "id"}`, `{"cmd": "stop"}` |
| `reply` | Isaac Sim → 노드 | 명령마다 답 (`ok`, `id`, `error`) |
| `events` | Isaac Sim → 노드 | `accepted` · `queued` · `stopping` · `planning` · `planned` (+ `path`) · `driving` · `arrived` · `failed` · `preempted` · `cancelled` |
| `state` | Isaac Sim → 노드 | 10 Hz (시뮬레이션 시간): 자세 · 속도 · 조향 · 가는 목표 · 줄 · 남은 거리 |
| `destinations` | Isaac Sim → 노드 | 목적지 목록 (latched) |

같은 JSON 은 TCP 포트 (`send_goal.py`, 127.0.0.1:47820) 로도 보낼 수 있습니다. 두 곳에서 온 명령은 한 줄로 섞입니다.

## 액션 목표가 끝나는 경우

액션 목표 하나는 Isaac Sim 목표 id 하나입니다 (`ros-<노드 태그>-<번호>`).

| outcome | 액션 상태 | 언제 |
| --- | --- | --- |
| `arrived` | succeeded | 마지막 자세에 섬 (이미 그 자리였으면 detail `이미 그 자리`) |
| `failed` | aborted | 계획 실패 (경로 없음 · 목적지 자세에서 차체가 닿음), 주행 시간 초과, Isaac Sim 이 거절 (모르는 목적지) |
| `preempted` | aborted | `queue=false` 인 다른 목표가 들어와 그쪽으로 바뀜 |
| `cancelled` | canceled | 이 목표를 취소함 (cancel 명령을 보냄) |
| `cancelled` | aborted | 다른 쪽의 `stop` · `clear` 로 지워짐 |
| `lost` | aborted | Isaac Sim 이 명령을 받았다고 알리지 않음 (`accept_timeout_s`), 상태가 끊김 (`sim_timeout_s`), 상태에 목표가 없음 (다시 띄움, `unknown_grace_s`) |

- 새 목표는 Isaac Sim 상태가 오는 동안만 받습니다.
- Isaac Sim 이 알려 준 목적지 목록에 없는 이름은 바로 거절합니다.
- 판단은 rclpy 없이 `logic/jobs.py` 에 있습니다 (`test/test_jobs.py`).

## 실행

```bash
# 1) 빌드 (ros2_ws 에서, ROS 2 jazzy 를 source 한 셸)
colcon build --packages-select nuclear_interfaces nuclear_forklift_goal_nav
source install/setup.bash

# 2) 한 번에: Isaac Sim + 노드 (domain 기본 129)
ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py
ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py cpu:=true          # Isaac Sim 없이 기구학 모델로
ros2 launch nuclear_forklift_goal_nav goal_nav_all.launch.py sim_args:="--controller lqi"

# 2') 따로: Isaac Sim 과 노드를 다른 셸에서 (같은 ROS_DOMAIN_ID)
bash isaacsim/forklift_c/goal_nav/goal_nav.sh --ros                             # 또는 --cpu --ros
ROS_DOMAIN_ID=129 ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py

# 3) 목표 보내기
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal load_a
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal --queue storage_a1
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal --pose 30 15 0
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal --list
ROS_DOMAIN_ID=129 ros2 run nuclear_forklift_goal_nav send_goal --stop
ROS_DOMAIN_ID=129 ros2 action send_goal --feedback /forklift_c/navigate nuclear_interfaces/action/ForkliftNavigate "{destination: load_a}"
```

- `send_goal` 는 기다리는 동안 Ctrl+C 를 누르면 그 목표를 취소합니다.
- `--no-wait` 는 받았는지만 보고 끝납니다. 목표는 계속 갑니다.
- RViz 에서는 `/forklift_c/pose` · `/forklift_c/plan` 을 AMR 지도 (`ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml`, frame map) 위에 띄웁니다.

## 구성

```
nuclear_forklift_goal_nav/
├── nuclear_forklift_goal_nav/
│   ├── goal_nav_node.py       goal_nav 노드 (ForkliftNavigate 액션 서버, stop · list_destinations 서비스, pose · plan 토픽)
│   ├── send_goal.py           액션 CLI (ros2 run ... send_goal)
│   └── logic/jobs.py          rclpy 없이 쓰는 판단: 명령 만들기, 이벤트 · 상태 -> 피드백 · 결과, 끊김
├── config/goal_nav.yaml       노드 파라미터 (namespace, sim_namespace, 시간 상한, 스레드 수)
├── launch/goal_nav.launch.py  노드만
├── launch/goal_nav_all.launch.py   Isaac Sim (goal_nav.sh --ros [--cpu]) + 노드
└── test/test_jobs.py
```

- 진행 중이거나 줄 선 목표마다 executor 스레드를 하나씩 씁니다 (`executor_threads` 16).
- Isaac Sim 쪽 토픽 이름 앞부분은 `isaacsim/forklift_c/goal_nav/config/goal_nav.yaml` 의 `ros.namespace` 와 같아야 합니다.

## 확인

```bash
python3 -m pytest -q ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/test
```

아직 실행해 보지 않았습니다 (colcon build, 노드 실행, Isaac Sim 연결 모두).
