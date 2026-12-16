# ros2_ws/src/forklift_c

Forklift C (NVIDIA 공식 에셋) 한 종류만 쓰는 ROS 2 패키지를 모읍니다. 로봇 이름은 Isaac Sim 쪽 [isaacsim/forklift_c](../../isaacsim/forklift_c/README.md) 과 같고, 그 안의 패키지 이름은 기능으로 짓습니다.

| 패키지 | 내용 |
| --- | --- |
| [nuclear_forklift_goal_nav](nuclear_forklift_goal_nav/README.md) | 목적지 주행 액션 노드 `goal_nav` (`/forklift_c/navigate`, `ForkliftNavigate`). Isaac Sim `goal_nav.sh --ros` 와 `/forklift_c/sim/*` JSON 토픽으로 연결 |

project 의 Forklift B 코드 (`ForkliftTransport` 액션, `nuclear_manager` 의 지게차 오케스트레이터) 와는 따로입니다.

colcon 은 `src/` 아래를 깊이 찾으므로 `ros2_ws/` 에서 `colcon build` 하면 이 디렉토리 안의 패키지도 빌드됩니다.
