# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 데스크탑 PC (Ubuntu 24.04.5 / RTX 4070 SUPER 12GB / Isaac Sim 5.1.0 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 01:12 · **기준 브랜치**: `yongsoo` (`Choiwonjun3/rokey_project_b1_pjt3`)
- **담당 범위**: v6.1 시설 씬·안전 자동문·3분기 컨베이어(`isaacpjt/facility_v6/`) + 순찰로봇(`nuclear_fleet_nav`) + 중앙 관제·SCADA(`nuclear_manager`) + 제염실(`nuclear_decon_arm`)

## 1. 완료 및 검증 요약 (100% PASS)
- **단위·빌드 검증**: 전체 **48 / 48 PASS** (`test_facility_v6.py` + `nuclear_fleet_nav` + `nuclear_manager` + `nuclear_decon_arm`), `colcon build --symlink-install` 전 패키지 통과.
- **v6.1 3D 시설 씬 & 에셋 정리 (`isaacpjt/facility_v6/`, `isaacpjt/assets/`)**:
  - `wonjun` 브랜치 공용 에셋을 `isaacpjt/assets/`로 이관(`nvidia_*` 캐시는 `.gitignore` 제외, `cache_*.py`로 복원)하고 `isaac_sim_ours/` 삭제.
  - `config/facility_v6_zones.yaml` · `config/maps/facility_v6.pgm` (`550×356 @ 0.05m/px`) · `config/nav2_patrol_v6.yaml` 단일 소스 구축 (`ARM #1` 리치 `1.6~1.9m`, `5.05m` 지게차 통로, 로봇 5대 고정).
- **산업안전 자동문·이중 에어락 (`auto_door_controller.py`)**:
  - 4대 자동문(`CLEAN ISO 13849+RPM`, `QUARANTINE Airlock+3초 바퀴제염`, `PATROL AIRLOCK 2.2m 이중 롤업문+3초 제염`, `HOTCELL 320L 밀봉 출구`) + 4개 음압 셔터 인터락 (`airlock_invariant_ok=True` 실검증).
- **3분기 컨베이어 & 목업 팔레트 (`conveyor_router.py`, `mockup_pallet_factory.py`)**:
  - 방사능 농도순 `[1]` 밀폐 차폐 바이패스 / `[2]` 제염부스(PASS 전용 청정 리턴·원래 등급 유지 / FAIL 공유벽 밀폐 직행) / `[3]` Clean 픽업 + 북측 `Load A` 단축·동쪽 3초 인터락 크로스 트랜스퍼·`Load B` 남쪽 배출 + 남측 320L 오버팩+1×1 팔레트·내부 `320L Lid Magazine` — 4가지 드럼 케이스 실실행 PASS.
- **순찰로봇 ALARA·에어락·On-Demand 스냅샷 & SCADA 통합**:
  - `HOME_SAFE`(청정 창고 `25.55, 12.20`) / `Q_SAFE`(격리실 비상 대피 `25.55, 2.20`), `/facility/gate/state` 폐루프 에어락 핸드셰이크, `front_hawk` 상시 비활성화(`0%` 유휴 GPU) + On-Demand 1프레임 PNG 스냅샷, `RotationShimController` 정지마찰 데드락(`max_angular_accel: 6.0, closed_loop: False`) 해결.
  - `nuclear_manager` SCADA `/api/v6/gate`, `/api/v6/snapshot`, `/api/v6/conveyor_drum`, `/api/v6/snapshot_file/<name>` 연동 및 `ROS_DOMAIN_ID=59` **Isaac Sim 5.1 + Nav2 + Patrol Airlock + SCADA 풀 E2E PASS (`PatrolZone SUCCEEDED, alerts=0`)**.

## 2. 다음 PC별 할 일 (Next Steps)
1. **작업 시작 전**: `git pull origin yongsoo` (다른 PC에서 NVIDIA 캐시 필요 시 `isaacpjt/assets/cache_facility_assets.py` 실행).
2. **v6.1 전체 실행 명령 (단일 PC 또는 2-PC 분산)**:
   ```bash
   # 터미널 1 (Isaac Sim 5.1 v6.1 + ROS 2 브리지 — 반드시 시스템 ROS 환경 격리)
   ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
     LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
     env -u PYTHONPATH -u AMENT_PREFIX_PATH ~/isaacsim/python.sh isaacpjt/facility_v6/sim_v6_runner.py
   # 터미널 2 (Nav2 + Patrol v6.1)
   ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true map:=config/maps/facility_v6.yaml params_file:=config/nav2_patrol_v6.yaml facility_zones_file:=facility_v6_zones.yaml
   # 터미널 3 (SCADA 관제)
   ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090
   ```
3. **팀원 연동**: 팔레트 제작 팀원의 최종 4드럼 팔레트 USD 수령 시 `mockup_pallet_factory.py`에 교체 연결 · ARM #1/#2·Forklift 제어기 연결.

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 부모 쉘에 `source /opt/ros/jazzy/setup.bash`가 섞이면 `_rclpy_pybind11` ABI 충돌 → 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH` + Isaac Sim 내장 `jazzy/lib` 전용 `LD_LIBRARY_PATH` 사용.
- 자동화 테스트는 반드시 `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지), 팀 통합은 `ROS_DOMAIN_ID=129`.
