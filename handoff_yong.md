# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 11:20 · **브랜치**: `yongsoo` (`origin/project` 구조 분리 + `29.5m × 17.8m` 개정 씬 통합 완료)
- **담당 범위**: Isaac Sim 독립 환경(`isaacsim/{facility,decon_booth,nova_carter,assets,config}`) + ROS 2 독립 패키지(`src/{nuclear_interfaces,nuclear_fleet_nav,nuclear_manager,nuclear_decon_arm}`)

## 1. 완료 및 검증 요약 (100% PASS)
- **`29.5m × 17.8m` 개정 시설 씬 정식 반영**:
  - 북측 밀폐벽(`NorthWall_Solid`), `FloorBase` `Z=+0.002m` (+2mm), `ARM #1 (12.50, 14.55)` 7시/5시 바닥 마킹 `Load A/B` + 남쪽 `0.70m` 임시 거치 3단계 지게차 교환(`STEP1_TO_BUFFER → STEP2_REFILL_EMPTY → STEP3_DELIVER_BAY`), 고정 카메라 2대, `HOME_SAFE (27.55, 12.20)` / `Q_SAFE (27.55, 2.20)`, `590×356` Nav2 맵 동기화.
- **`isaacsim/` ↔ `src/` 100% 상호 무의존 완전 분리**:
  - 루트 `config/` 및 임시 `isaacpjt/` 완전 제거 → `isaacsim/config/`, `src/nuclear_fleet_nav/{config,maps}/`, `src/nuclear_manager/config/` 독립 내장.
  - `isaacsim/__init__.py` 미생성 및 하위 폴더 기준 import로 NVIDIA 공식 `isaacsim` 패키지 충돌 원천 차단, 양방향 교차 import 0건.
- **5단계 검증 통과**: 클린 `colcon build` 4개 패키지 통과, 통합 **`51 / 51 PASS`**, `/tmp` 물리 격리(`isaacsim/` 단독 `5 passed` + 도면 PNG / `src/` 단독 `46 passed` + 3개 노드 실기동) 전부 통과.

## 2. 다음 PC별 할 일 (Next Steps)
1. **GPU PC 단독 렌더링·FPS 즉시 확인 (ROS 2 불필요)**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/facility/sim_runner.py --no-ros2
   ```
2. **ROS 2 단독 빌드·실행**: `colcon build --symlink-install && source install/setup.bash` 후 `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py` / `ros2 launch nuclear_manager manager.launch.py`.
3. **NVIDIA 공식 에셋 캐시 복원 (GPU PC 최초 1회)**: `~/isaacsim/python.sh isaacsim/assets/cache_facility_assets.py` 및 `cache_water_tank.py`.

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 부모 쉘의 `/opt/ros/jazzy` 혼입 금지 → 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 사용 (ROS 브리지 켜면 내장 `jazzy/lib` `LD_LIBRARY_PATH` 지정).
- 자동화 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지), 팀 통합: `ROS_DOMAIN_ID=129`.
