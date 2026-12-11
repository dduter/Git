# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 14:36 · **현재 브랜치**: `yongsoo` (지게차 + 양팔 FANUC + 드럼/오버팩 에셋 통합·검증 완료)
- **담당 범위**: 시설 씬(`isaacsim/scene/facility/`) + 매니퓰레이터 통합(`isaacsim/fanuc_m900ib700e/`) + 지게차 통합(`isaacsim/forklift_b/`) + 순찰로봇(`isaacsim/nova_carter/` · `src/nuclear_fleet_nav`) + 관제(`src/nuclear_manager`)

## 1. 완료 및 검증 요약 (100% PASS)
- **FANUC M-900iB/700E + 4갈고리 방사상 그리퍼 (`ARM #1` · `ARM #2`) & `drum_overpack_band` 에셋 통합**:
  - `project` 브랜치 `isaacsim/fanuc_m900ib700e/` 및 `isaacsim/scene/assets/drum_overpack_band/`(`assets_drums_packs.usd`, `overpack_320L.usd`, `drum_dent.py`) 반입 완료.
  - `0.35m` 중량 강철 마운팅 페데스탈 + 후열 우선(Back-to-Front) 2×2 적재 순서로 **`ARM #1 (12.70, 15.55, 0.35)` 9개 지점** 및 **`ARM #2 (9.20, 5.40, 0.35)` 4개 지점** 수직 직선 IK 100% 수렴 검증.
  - **안전·규정 인터록 (`facility_arm_controller.py`)**: C7 45° 대각 갈고리 정렬(`+35mm` 인접 드럼 간극 보장), 320L 오버팩 내부 전용 해제(`14.0mm`, 내벽 `3.9mm` 여유 보호), `380kg` 하중·손목 모멘트 검사, `100mm` 시험 인양(러그 걸림/기울기 검사), `≥4.0s` S-curve + `0.05m/s` 무충격 안착, ISO 10218-2 지게차 도크 진입 시 일시정지, 핫셀 음압 에어락 연동.
- **Forklift B (`ABB Flexley F702`) 물리 · 안전 통합 (`isaacsim/forklift_b/`)**:
  - 4방향 포크 진입 물리 팔레트(`Load A`: 200L 밴드 드럼 3본+`ARM #1` 적재용 빈 1칸, `Load B`: 4본 완적, `ExitDock`: 밀봉 320L 오버팩), ISO 3691-4 속도·마스트 크립·AMR 레이저 보호정지, 오염 바퀴 청정문 차단 및 격리문 60초 3단계 바퀴 제염 홀드, 키보드+ROS 2 하이브리드(`/forklift_b/odom` 등).
- **빌드·검증**: `colcon build` 3패키지 성공, 전체 `ROS_DOMAIN_ID=59 pytest` **108/108 PASS**.

## 2. 다음 PC별 할 일 (Next Steps)
1. **커밋·푸시 후 GPU PC 단독 렌더링 · 지게차 조종 · 양팔 데모 확인**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --demo-arms
   ```
2. **ROS 2 통합 실행 (`ROS_DOMAIN_ID=129`)**:
   - 터미널 1: `sim_runner.py --enable-ros2 --demo-arms --decon-time-scale 15.0`
   - 터미널 2: `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false`
   - 터미널 3 (`yongsoo`): `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090`

## 3. 환경 주의사항
- Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 필수.
- 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지).
