# Nova Carter 순찰로봇 (`isaacsim/nova_carter`)

Isaac Sim 5.1.0 내장 `Nova_Carter_ROS.usd`를 시설 씬(`HOME_SAFE: 27.55, 12.20`)에 소환할 때 불필요한 카메라·3D LiDAR 그래프를 비활성화하여 FPS를 확보하고, `/nova_carter` ROS 2 네임스페이스 및 On-Demand 1프레임 스냅샷 카메라를 설정하는 모듈입니다.

## 구성
- `carter_usd_setup.py`: CPU Import-Safe USD/OmniGraph 패치 헬퍼 (`SimulationApp` 자동 실행 없음)
  - `prune_unused_carter_sensors()`: 미사용 스테레오/어안 카메라 및 3D·후방 LiDAR 비활성화
  - `configure_carter_ros2_namespace()`: `/nova_carter/{scan, odom, cmd_vel, tf, tf_static}` 네임스페이스 설정
  - `configure_on_demand_snapshot_camera()`: 평시 카메라 렌더링 부하 `0%` 유지 + 이벤트 시 1프레임 PNG 촬영용 카메라 경로 반환
- `assets/`, `usd/`: 커스텀 센서/보조 USD 추가용 디렉토리

## ROS 2 자율 순찰 실행 (`src/nuclear_fleet_nav`)
```bash
colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false
```
