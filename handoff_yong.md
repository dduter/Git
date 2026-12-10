# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 08:50 · **브랜치**: `yongsoo`
- **담당 범위**: 시설 씬·자동문·3분기 컨베이어(`isaacpjt/facility/`) + 순찰(`nuclear_fleet_nav`) + 관제·SCADA(`nuclear_manager`) + 제염(`nuclear_decon_arm`)

## 1. 완료 및 검증 요약 (100% PASS)
- **버전 표기(`v6`) 전면 제거 및 정식 기본값 승격**:
  - `isaacpjt/facility_v6/` → `isaacpjt/facility/` (`facility_builder.py`, `sim_runner.py`, `test_facility.py`), USD 경로 `/World/Facility`, SCADA API `/api/facility/*` 통일.
  - 확정 시설(`27.5×17.8m`)을 정식 기본값(`config/facility_zones.yaml`, `config/nav2_patrol.yaml`, `config/maps/facility.pgm/.yaml`, `patrol_nav2.launch.py` 기본맵)으로 승격; 구버전 `18×13m` PoC는 `config/facility_2lane_zones.yaml`, `config/nav2_patrol_2lane.yaml`로 보존.
  - `FacilitySafetyEngine`·`build_facility_map()`이 정식/2-라인 설정을 자동 호환하도록 정리.
- **빌드·단위 검증**: `colcon build --symlink-install` 전 4개 패키지 통과, **`48 / 48 PASS`** (`3.42s`, 0 skipped), 잔존 `v6` 참조 0건 확인.

## 2. 다음 PC별 할 일 (Next Steps)
1. **작업 시작 전**: `git pull origin yongsoo` (다른 PC에서 NVIDIA 캐시 복원 시 `isaacpjt/assets/cache_facility_assets.py`).
2. **남은 미세 마감 3건 (선택·우선순위순)**:
   - `isaacpjt/facility/facility_builder.py` `FloorBase`를 `Z=+0.002m`로 2mm 상향 (`add_default_ground_plane()` 파란 그리드 비침 제거).
   - `dashboard_server.py` 중앙 2D 미니맵(`mapCanvas`)을 `18×13m` → `27.5×17.8m` 도면으로 동기화 & 브라우저 화면 확인.
   - 2-PC 폐쇄망 분산 또는 `--no-teammate-robots` 경량 모드로 `30 FPS+` 확인.
3. **실행 명령**: 상세 실행법은 `isaacpjt/facility/README.md` 참조 (`ROS_DOMAIN_ID=129`).
4. **팀원 연동**: 최종 4드럼 팔레트 USD 수령 시 `mockup_pallet_factory.py` 교체 · `ARM #1/#2`·`Forklift` 제어기 연결.

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 부모 쉘의 `/opt/ros/jazzy` 혼입 금지 → 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` + 내장 `jazzy/lib` 전용 `LD_LIBRARY_PATH` 사용.
- 자동화 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지), 팀 통합: `ROS_DOMAIN_ID=129`.
