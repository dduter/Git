# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (노트북 / Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-10 22:35 · **기준 커밋**: `830267e` (+ 본 문서 갱신)
- **브랜치**: `yongsoo` (`Choiwonjun3/rokey_project_b1_pjt3`, 프로젝트 전용) / `yongsoo-practice` (`3a31b2e`, 실습 백업)
- **담당 범위**: 자율 순찰로봇 (`nuclear_fleet_nav`) + 중앙 관제·SCADA (`nuclear_manager`) + 격리 제염실 `UR10` (`nuclear_decon_arm`)
  - *(이관/분리 완료: `Forklift B`·`nuclear_arm_control` → `dduter/Git` 백업 / 실습 34개 → `yongsoo-practice` 분리)*

## 1. 완료 및 검증 요약 (100% PASS)
- **단위·빌드 검증**: `nuclear_manager` + `nuclear_fleet_nav` + `nuclear_decon_arm` 전체 **42 / 42 PASS** (`1 skipped`), `colcon build --symlink-install` 통과, `ROS_DOMAIN_ID=59` 제염·순찰 E2E PASS.
- **순찰로봇 (`Nova Carter` + `Nav2`) — 2-PC 폐쇄망 실주행 안정화 (`830267e`)**:
  - 10종 센서 프루닝(`carter_usd_setup.py`) + `/clock` 발행(`570b454`) → 2-PC 폐쇄망(`10.10.0.5 ↔ 10.10.0.2`) `/clock` `88.8 Hz` · `/odom` `89.1 Hz` · `2D LiDAR` `15.0 Hz`.
  - 실측 기반 안정화: `obstacle_min_range`/`raytrace_min_range: 0.46m` + `footprint_clearing_enabled: True`(`0.408m` 후방 자기 차체 반사·잔상 제거), `SmacPlanner2D tolerance: 0.85m`, 탐지 최적 속도 **`0.45 m/s` · 가속 `0.55 m/s²`**, 베이 헛회전 제거(`0°`/`180°` 정렬, `bay_dwell_sec:=0.0`), `collision_monitor` 범퍼 기준 정밀화(`0.38~0.52m` 정지 / `0.52~0.90m` 감속).
  - 안전 기능: ISO 3691-4 방호구역, Latching E-Stop, Watchdog, ALARA(`>=1.0`/`>=2.0 mSv/h` 비상 후퇴·`RETREAT_HOLD`), Keepout(`X<0.35m`), 지게차 양보(`YIELD_AISLE_LOCK`), 저배터리 RTB.
- **격리 제염실 `UR10` (`nuclear_decon_arm` + `isaacpjt/decon_booth/`) — 모듈화 & ROS 2 브리지 (`115ddf6`)**:
  - `config/facility_zones.yaml` `cells.decon_booth` 좌표 확정(`[-6.6,-5.4,-3.6,-1.8]`, 중심 `[-5.1,-3.6,0.0]`) 및 HMI 평면도 단일소스 동기화.
  - `isaacpjt/decon_booth/decon_booth_builder.py` · `export_decon_booth_usd.py`: CPU import-safe 재사용 빌더(렌더링 안전 `cone` 기본, `PhysicsScene` 중복 없는 USD 익스포터).
  - `decon_ros_bridge.py` · `poc6_decon_arm_sim.py --ros2 --facility-pose`: `/decon_arm/start_decon`·`/abort_decon`·`/command_json`·`/status_json`·`/nova_carter/estop` 실연동 및 전 활성 단계 E-Stop 차단 보강 (`RTX 5080` 실검증: `fluid` `57.7 FPS`, `particles` `34.2~34.3 FPS`).
- **중앙 관제 · NUREG-0700 HMI (`nuclear_manager`)**:
  - `ros_contract.yaml` 14/14 인터페이스, 3갈래 입고 분기(`PASS`/`DECON_REQUIRED`/`FAIL`), 제염 완료 자동 후속배차, 역압 인터록, 4단계 RBAC + 2인 교차 승인 E-Stop 해제, 3테마(다크/라이트/고대비), FOV 콘, 사고 스냅샷·`incident_records.jsonl`.
- **상세 타임라인 · 트러블슈팅 · 미채택 실험(`RPP`/V2X 롤백 등)**: `worklog_yong.md`에 누적 완료.

## 2. 다음 PC별 할 일 (Next Steps)
1. **작업 시작 전 공통**: `git pull origin yongsoo` (코드 충돌 시 `git fetch origin && git reset --hard origin/yongsoo`).
2. **2-PC 폐쇄망 실주행 / 팀 통합 테스트 (목표: 전 통합 `30 FPS+`)**:
   ```bash
   # [GPU PC] 터미널 1 (Isaac Sim 전담): isaac_ros && isaac_python src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py
   # [GPU PC] 제염실 ROS 연동: isaac_ros && isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --ros2 --facility-pose --spray-mode cone
   # [노트북] 터미널 1 (Nav2+RViz2): QT_QPA_PLATFORM=xcb ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=false use_sim_time:=true use_rviz:=true
   # [노트북] 터미널 2 (관제 HMI): ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090
   # [노트북] 순찰 출동: ros2 action send_goal --feedback /nova_carter/patrol_zone nuclear_interfaces/action/PatrolZone "{target_zones: ['Q1', 'Q2', 'C', 'B', 'A'], stop_on_alert: false}"
   ```
3. **팀 통합 시 30 FPS+ 체크**: 동시 활성 카메라 최대 2대(`≤640×480`, `5~10 Hz`), 제염 `cone` 기본 유지, `PhysicsScene` 1개만 유지, 컨베이어는 `Surface Velocity`/키네마틱 방식 사용.

## 3. 환경 주의사항 (3-PC 공통)
- 팀 공통: `ROS_DOMAIN_ID=129`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, 유선망 `fastdds_whitelist.xml`(`10.10.0.1~7`), Isaac Sim 연동 시 `use_sim_time:=true`.
- **Isaac Sim 프로젝트 에셋 관리**: 프로젝트에서 직접 생성·저장하는 `.usd`/씬 빌더는 프로젝트 루트 내 `isaacpjt/`에 일괄 관리.
- 자동화 테스트 격리: 반드시 `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지).
- 공유 GPU PC(`IsaacSim12`): `--packages-select nuclear_interfaces nuclear_decon_arm nuclear_fleet_nav nuclear_manager`로 선택 빌드 · 개인 레포 푸시 시 계정(`SongHS-dev`) 주의.
- 통합 당일: 팀원 1 최종 3D 씬 좌표 변경 시 `config/facility_zones.yaml` 수정 + 2D 맵 재생성으로 일괄 동기화 (최종 씬 `/clock` 퍼블리셔 포함 필수).
