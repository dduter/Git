# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 데스크탑 PC (Ubuntu 24.04.5 / RTX 4070 SUPER 12GB / Isaac Sim 5.1.0 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 02:00 · **기준 커밋**: `e34717b` (+ 문서화 커밋) · **브랜치**: `yongsoo`
- **담당 범위**: v6.1 시설 씬·자동문·3분기 컨베이어(`isaacpjt/facility_v6/`) + 순찰(`nuclear_fleet_nav`) + 관제·SCADA(`nuclear_manager`) + 제염(`nuclear_decon_arm`)

## 1. 완료 및 검증 요약 (100% PASS)
- **단위·빌드 검증**: 전체 **48 / 48 PASS** (`2.28s`, 0 skipped), `colcon build --symlink-install` 전 4개 패키지 통과.
- **v6.1 3D 시설·자동문·컨베이어·목업 팔레트 (`isaacpjt/facility_v6/`)**:
  - `wonjun` 공용 에셋 → `isaacpjt/assets/` 이관(`nvidia_*` 캐시 `.gitignore`), `isaac_sim_ours/` 삭제.
  - `config/facility_v6_zones.yaml` · `config/maps/facility_v6.pgm` · `config/nav2_patrol_v6.yaml` 단일 소스 (`ARM #1` `1.6~1.9m`, `5.05m` 통로, 로봇 5대 고정).
  - 4대 산업안전 자동문 + 4개 음압 셔터 (`airlock_invariant_ok=True`), 방사능 농도순 3분기 컨베이어 4가지 드럼 케이스 실실행 PASS, 북/남 벽 목업 팔레트·320L+내부 `Lid Magazine` 구축.
- **순찰·SCADA 풀 E2E (`ROS_DOMAIN_ID=59`)**:
  - `HOME_SAFE`/`Q_SAFE` 분리 대피, `/facility/gate/state` 폐루프 에어락, On-Demand 1프레임 PNG 스냅샷(`0%` 유휴 GPU, `497 KB` SCADA 서빙), `RotationShimController` 180° 마찰 데드락 해결 → **`HOME_SAFE → Bay B → Patrol Airlock → Q2` `SUCCEEDED` (`alerts=0`, `20.9 FPS`)**.
- **문서화**: `isaacpjt/facility_v6/README.md`, `config/ros_contract.yaml`, `worklog_yong.md`(5단 누적), `handoff_yong.md` 동기화 완료.

## 2. 다음 PC별 할 일 (Next Steps)
1. **작업 시작 전**: `git pull origin yongsoo` (다른 PC에서 NVIDIA 캐시 복원 시 `isaacpjt/assets/cache_facility_assets.py`).
2. **남은 미세 마감 3건 (선택·우선순위순)**:
   - `facility_v6_builder.py` `FloorBase`를 `Z=+0.002m`로 2mm 상향 (`add_default_ground_plane()` 파란 그리드 비침 제거).
   - `dashboard_server.py` 중앙 2D 미니맵(`mapCanvas`)을 `18×13m` → `v6.1 (27.5×17.8m)` 도면으로 동기화 & 브라우저 화면 확인.
   - 2-PC 폐쇄망 분산 또는 `--no-teammate-robots` 경량 모드로 `30 FPS+` 확인.
3. **v6.1 실행 명령**: 상세 실행법은 `isaacpjt/facility_v6/README.md` 참조 (`ROS_DOMAIN_ID=129`).
4. **팀원 연동**: 최종 4드럼 팔레트 USD 수령 시 `mockup_pallet_factory.py` 교체 · `ARM #1/#2`·`Forklift` 제어기 연결.

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 부모 쉘의 `/opt/ros/jazzy` 혼입 금지 → 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` + 내장 `jazzy/lib` 전용 `LD_LIBRARY_PATH` 사용.
- 자동화 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지), 팀 통합: `ROS_DOMAIN_ID=129`.
