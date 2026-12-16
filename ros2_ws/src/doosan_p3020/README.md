# ros2_ws/src/doosan_p3020

Doosan P3020 한 종류만 쓰는 ROS 2 패키지를 모읍니다. 로봇 이름은 Isaac Sim 쪽 [isaacsim/doosan_p3020](../../isaacsim/doosan_p3020/README.md) 과 같고, 그 안의 패키지 이름은 기능으로 짓습니다.

| 패키지 | 내용 |
| --- | --- |
| [nuclear_bolt_fastening](nuclear_bolt_fastening/README.md) | ARM #3 (P3020 + 볼트 러너) 오버팩 볼트 체결 노드 `arm3`. 반입 라인 (`intake_line.sh --control ros`) 과 연결 |

colcon 은 `src/` 아래를 깊이 찾으므로 `ros2_ws/` 에서 `colcon build` 하면 이 디렉토리 안의 패키지도 빌드됩니다.
