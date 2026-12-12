# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 데스크탑 GPU PC (Ubuntu 24.04.5 / RTX 4070 SUPER 12GB / Isaac Sim 5.1.0 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-12 10:50 · **현재 브랜치**: `yongsoo` (`ARM #3 D_COLLET_CRIMP` 체결 확정 + GPU PC 풀 E2E 검증 완료)
- **주의**: `isaacsim/`(시뮬레이션) · `src/`(ROS 2) 분리 유지 (`isaacpjt/` 제거 완료, NVIDIA 캐시는 `isaacsim/scene/assets/*/nvidia_*/` 로컬 보관 + `.gitignore`)

## 1. 완료 및 검증 요약 (100% PASS)
- **단위·빌드 검증**: `colcon build --symlink-install` **3/3 PASS**, 통합 CPU `pytest` **121 / 121 PASS** (`test_facility.py`·`test_forklift_b.py` 로컬 캐시 목업 `_Prim.GetReferences()` 보완 + `test_d_collet_crimp_3stage_fastening_and_lock_verification` 추가).
- **`ARM #3 (Kawasaki RS080N)` 체결 방식 확정 (`D_COLLET_CRIMP`)**:
  - **32 kg 8조 방사형 콜릿 크림핑 벨** (툴 32kg + 뚜껑 6kg = 38kg, 정격 80kg의 47.5%, 무볼트 동축 압착).
  - 3단계 시퀀스(`FASTEN_D_COLLET_CLOSE` → `VERIFY/LOCK 180 bar + J6 ±8° 토크 검증` → `OPEN`) + 3D 애니메이션 8조 조·유압 칼라·녹색 밀봉 LED 링 구현 (`--only arm3` 실실행 **`39.5 FPS`**, `collet_lock_verified=True`).
- **GPU PC 실실행 디버깅 3건 해결**:
  1. 라이브 `ARM #1/#2` 구동 시 정적 `TeammateRobots` FANUC 2대가 중복 생성되던 버그 제거 (`sim_runner.py`).
  2. `ARM #2` 적입 후 `J1=0°`(동쪽) 복귀로 `ARM #3` 작업구역과 겹치던 현상 → `J1=-160°` 서측 안전 퇴피 자세로 수정 (`facility_arm_controller.py`).
  3. `Cam1` 스캐너 북측 기둥 가림 보정 (`position_xyz: [2.85, 17.05, 1.26]`, 3개 `facility_zones.yaml` 동기화) 및 `--capture-milestones` 단계별 3D 캡처 추가.
- **전체 `36×20m` ROS 2 + Nav2 + SCADA 통합 E2E (`ROS_DOMAIN_ID=59`)**:
  - `SCADA(/api/facility/*)` + `/arm_3/state` + `/forklift_b/odom` 연결, 자동문·에어락 동시 개방 차단(`airlock_invariant_ok=True`), `/arm_3/cmd` 원격 `D_COLLET_CRIMP` 완료, On-Demand 스냅샷(`297 KB` PNG) 서빙, **`HOME_SAFE → Bay B → Patrol Airlock → Q2` `SUCCEEDED` (`alerts=0`)**.

## 2. 다음 PC별 할 일 (Next Steps)
1. **작업 시작 전**: `git pull origin yongsoo` (신규 GPU PC는 `isaacsim/scene/facility/cache_facility_assets.py` 1회 실행).
2. **후속 작업 후보**:
   - `nuclear_manager` SCADA 웹 대시보드 UI에 `/arm_1~3/state`(특히 `ARM #3 D_COLLET_CRIMP` 압력·잠금 상태) 및 `36×20m` 중앙 평면도 캔버스 연동.
   - 2-PC 폐쇄망 분산(`ROS_DOMAIN_ID=129`)으로 5대 로봇 + Nav2 + SCADA 동시 구동 시 `30 FPS+` 튜닝.
   - 필요 시 `project` 브랜치 머지(사용자 명시 지시 시에만 진행).

## 3. 환경 주의사항
- Isaac Sim 실행 시 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` + `LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"` 격리 (`isaacsim/__init__.py` 생성 금지).
- 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지).
