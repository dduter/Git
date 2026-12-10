# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (노트북 / Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-10 20:22
- **브랜치**: `yongsoo` (`Choiwonjun3/rokey_project_b1_pjt3`, 프로젝트 전용) / `yongsoo-practice` (`3a31b2e`, 실습 파일 아카이브)
- **담당 범위**: 자율 순찰로봇 (`nuclear_fleet_nav`) + 중앙 관제·SCADA (`nuclear_manager`) + 격리 제염실 `UR10` (`nuclear_decon_arm`)
  - *(타 파트 아카이빙 완료: `Forklift B`·`nuclear_arm_control` → 개인 레포 `dduter/Git` 백업 후 팀 브랜치 제거)*
  - *(실습 파일 분리 완료: `L0~L11`·`pick_place_color.py`·캡처 사진 2장·비디오 8개 총 34개 → `yongsoo-practice` 브랜치 아카이빙, `yongsoo` 브랜치에서 `isaacpjt/`·`src/basic/` 제거)*

## 1. 완료 및 검증된 상태 (100% PASS)
- **유닛 테스트 (`pytest`)**: `nuclear_decon_arm` + `nuclear_manager` + `nuclear_fleet_nav` 전체 **42 / 42 PASS** (`1 skipped` — PIL 폴백 테스트; 2-PC 폐쇄망 실주행 튜닝 검증 완료)
- **순찰로봇 주행 안정화 튜닝 (`nuclear_fleet_nav`, FPS 영향 0%)**:
  - `nav2_patrol.yaml`: `obstacle_min_range`/`raytrace_min_range` `0.46m` + `footprint_clearing_enabled: True`(후방 `0.408m` 자기 차체 반사·잔상 제거), `SmacPlanner2D tolerance: 0.85m`(체크포인트 장애물 우회), 탐지 최적 순찰 속도 **`0.45 m/s` · 가속 `0.55 m/s²`**, 헛회전 제거(`yaw_goal_tolerance: 3.14`, `rotate_to_goal_heading: False`, `angular_dist_threshold: 1.40`), `collision_monitor` 범퍼 기준 정밀화(`0.38~0.52m` 정지 / `0.52~0.90m` 감속)
  - `patrol_planner.py` · `patrol_nav2.launch.py`: 베이 목표 방향을 통로 진행 방향(`0°`/`180°`)으로 정렬 및 `bay_dwell_sec:=0.0` 기본값으로 불필요한 제자리 회전·정지 제거
- **격리 제염실 `UR10` 6축 2탱크 습식 제염 (`nuclear_decon_arm` + `isaacpjt/decon_booth/`) — 설계 1~4단계 & ROS 2 브리지 완료**:
  - `config/facility_zones.yaml` `cells.decon_booth` 좌표 확정(`[-6.6,-5.4,-3.6,-1.8]`, 중심 `[-5.1,-3.6,0.0]`) 및 `facility_safety.py` HMI 평면도 단일 소스 동기화
  - `isaacpjt/decon_booth/decon_booth_builder.py` · `export_decon_booth_usd.py`: CPU import-safe 재사용 USD 빌더(렌더링 안전 `cone` 기본 + GPU `particles`/`fluid` 옵션, `PhysicsScene` 중복 없는 익스포터)
  - `decon_ros_bridge.py` · `decon_node.py` · `poc6_decon_arm_sim.py --ros2 --facility-pose`: Isaac Sim ↔ ROS 2 실시간 브리지(`/decon_arm/start_decon`, `/abort_decon`, `/command_json`, `/status_json`, `/nova_carter/estop`), 전 활성 단계(`LOADING`/`VERIFY`/`SPOT_RESPRAY`/`UNLOADING` 포함) E-Stop 차단 보강
  - `decon_engine.py`: 36셀(측면 32 + 상단 뚜껑 4셀 45° 분사) 3D 커버리지 엔진, 롤러 턴테이블 `LOADING`→분사→`VERIFY`→지능형 `SPOT_RESPRAY`→90° `UNLOADING`, LRS 배수 인터록(`80%/90%`)·에어락 셔터
  - `scripts/poc6_decon_arm_sim.py`: Isaac Sim 5.1 공식 내장 `UR10` 6축 IK + 유리 셔터 + 3모드 스위치(`--spray-mode fluid|particles|cone`, `--scenario loose|spot|fixed`) + 36개 오염 패치 실시간 제거 시각화
  - **GPU PC 패치 & 실검증 완료 (`RTX 5080 Laptop GPU`)**: `UsdShade.Material(...)` 래핑 + `enable_gpu_dynamics(True)`/`set_broadphase_type("GPU")` 적용으로 `fluid`/`particles` 모드 폴백 없이 정상 구동 확인:
    - `fluid` + `loose`: `DECON_PASS` | `36/36` | `max=2.80 Bq/cm²` | `57.7 FPS`
    - `particles` + `spot`: `DECON_PASS` | `36/36` | `spot_resprays=1` | `max=2.80 Bq/cm²` | `34.3 FPS`
    - `particles` + `fixed`: `DECON_FAIL_OVERPACK` | `32/36` | `spot_resprays=1` | `max=8.95 Bq/cm²` | `34.2 FPS`
- **5로봇 통합 관제·자동 후속배차·역압 인터록 (`nuclear_manager`)**:
  - 3갈래 입고 분기(`PASS`/`DECON_REQUIRED`/`FAIL`), 제염 완료 자동 후속배차(`DECON_PASS`→청정 / `DECON_FAIL_OVERPACK`→320L, 중복 차단), 역압 반입 대기(`backpressure_hold`), 자동 차폐문 명령(`/facility/gate/cmd`), 드럼 기울기(`>10°`) 인터록, YAML 동적 레이아웃 기반 신규 구도 HMI 평면도 완료 *(※ `facility_zones.yaml` 좌표만 최종 22m×16m USD 확정 시 교체하면 2D 지도·HMI·순찰 일괄 전환)*
- **방사성폐기물 인수·저장시설 제어시스템 HMI 고도화 (`nuclear_manager`)**:
  - NUREG-0700 2×3(50:50) 고정 레이아웃, 4단계 RBAC(팀원 5인 `총괄 제어자`, `20001 김안전` 안전관리자, `30001 박운전` 운전원, `40001 최감시` 열람전용), `비상정지 해제` 2인 교차 승인(`approver_id` 감사 기록), `시연·시험 도구` 실운전 분리
  - `다크 모드`/`라이트 모드`/`고대비 모드`(Okabe-Ito 색각보조), 이모지 0건, 내장 `기능 안내` 모달, 시설 평면도 내비게이션형 로봇 시야각(FOV) 콘(`robots.yaws_rad` 실연동), 카메라 3단계 화질 선택(`low`/`medium`/`high`)
  - 비상/경보 시 실제 JPEG 스냅샷(`logs/snapshots/*.jpg`, 오프라인 시 PIL 텔레메트리+평면도 JPEG 자동 렌더링) + `logs/incident_records.jsonl` 영구 저장 및 웹 이력/사진 뷰어(`/api/incidents`, `/api/snapshot/<file>`)
- **개인 PC 정밀 패치 (팀 통합 전 사전 보정)**:
  - `nuclear_fleet_nav/carter_usd_setup.py` 분리: 팀원 1이 `SimulationApp` 충돌 없이 직접 임포트 가능
  - `patrol_safety.py` / `patrol_node.py`: `HIGH_DOSE_RETREAT` 후 `RETREAT_HOLD` 래치 및 지게차 양보 타임아웃 우회 분기 수정
  - `facility_safety.py` 4드럼 배치 `rollback_slot` 보정, `config/ros_contract.yaml` GPU 검증 `/nova_carter/tf` 규격 동기화
- **순찰로봇 (`Nova Carter` + `Nav2`) & 2-PC 폐쇄망 실주행 검증**:
  - 2D LiDAR 활성화·미사용 센서 10종 프루닝(GPU 17%, VRAM 3.55GB, 22.8 FPS), 2-PC 폐쇄망(`10.10.0.5 ↔ 10.10.0.2`, `ROS_DOMAIN_ID=129`, `fastdds_whitelist.xml`) 자율 순찰 실동작 확인 *(※ 1Gbps LAN에서 `--with-front-camera` 비압축 RGB는 LiDAR 드롭 유발 → 텔레메트리 전용 기본 권장)*
  - `poc4_patrol_nav2_sim.py` `/clock` 발행 보강(`570b454`): `Nova_Carter_ROS.usd` 단독 실행 시 `/clock` 퍼블리셔가 없어 `use_sim_time:=true`에서 `global_costmap: no map received`가 발생하던 문제를 `setup_sim_clock_graph("/World/ROS2_SimClock")` (`ROS2PublishClock`) 추가로 해결 *(※ 팀원 1 최종 씬 USD 통합 시에도 씬 쪽 `/clock` 퍼블리셔 1개 필수 확인)*
  - 산업안전 기능: ISO 3691-4 2단계 방호구역, Latching E-Stop, Watchdog, ALARA(`>=1.0`/`>=2.0 mSv/h`·`patrol_audit.jsonl`), Keepout(`X<0.35m`), 동적 속도제한, 저배터리 RTB *(※ 횡단통로 3초 바퀴 제염은 씬 담당자 로봇암 배수 제염 구역 확정 시까지 `0.0s`로 임시 제외)*
- **중앙 관제 · 전사 안전 · SCADA (`nuclear_manager`)**:
  - `ros_contract.yaml` **14 / 14 인터페이스** 전체 연결, 4로봇 오케스트레이터, 오프라인 SCADA 웹 UI(`http://127.0.0.1:8090`), `mock_facility_servers`
  - 실무 보완 7종: 비전 중복 `drum_id` 차단, ISO 10218-2 도크 인터록, Pre-Reset 위험 재검증 + `operator_audit.jsonl`, `COMM_LOST` 5초 감시, 실패 시 슬롯 롤백, ISA-18.2 알람 병합(`×N`), `facility_state_snapshot.json`(`restore_state:=true`) — 4로봇 파이프라인 + Isaac Sim 실연동 E2E PASS
- **상세 이력/트러블슈팅/최적화**: `worklog_yong.md`에 통합 누적 완료

## 2. 다음 PC에서 바로 할 일 (Next Steps)
1. **어느 PC든 작업 시작 전**: `git pull origin yongsoo`
2. **개인 PC (노트북)**: 발표 자료/문서 보강, 코드 리팩토링, CPU 유닛 테스트(`python3 -m pytest src/nuclear_manager/test/ src/nuclear_fleet_nav/test/ -v`)
3. **공동 GPU PC / 데스크탑 PC**: 팀원 시연 또는 타 파트(팀원 1 최종 3D 씬, 팀원 3 KUKA, 팀원 4 비전, 지게차) 합동 통합 테스트
   ```bash
   # 터미널 1: isaac_python src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py
   # 터미널 2: ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=false use_sim_time:=true use_rviz:=true
   # 터미널 3: ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090
   # 터미널 4(선택): ros2 run nuclear_manager mock_facility_servers
   ```

## 3. 환경 주의사항 (3-PC 공통)
- 팀 공통: `ROS_DOMAIN_ID=129` *(노트북 `.bashrc` 기준 — 데스크탑/공동 GPU PC도 `129`로 통일 확인)*, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, Isaac Sim 연동 시 `use_sim_time:=true`
- **공동 GPU PC (`IsaacSim12`) 주의사항**:
  - `ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`(`nav2_msgs`) 설치 완료 확인 (신규 PC 세팅 시 미설치 상태라면 `sudo apt update && sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup` 필요)
  - `colcon build` 시 타 워크스페이스 예제 패키지가 섞여 있으면 `--packages-select nuclear_interfaces nuclear_decon_arm nuclear_fleet_nav nuclear_manager`로 선택 빌드 권장
  - 공유 PC GitHub 자격증명이 팀원 계정(`SongHS-dev`)으로 저장되어 있어 개인 레포(`dduter/Git`) 푸시 시 `403` 발생 → 팀 레포 `yongsoo-practice` 브랜치 활용 또는 `dduter` PAT 재인증 필요
- 자동화 테스트 격리 시: 반드시 `ROS_DOMAIN_ID=59` 사용 및 명시적 PID 종료 (`pkill -f` 금지)
- **Isaac Sim 프로젝트 에셋/파일 관리 규칙**: 프로젝트에서 직접 생성·저장하는 Isaac Sim 관련 파일(커스텀 `.usd`, 씬, 에셋 등)이 생기면 외부 워크스페이스가 아닌 프로젝트 루트 내 `isaacpjt/` 디렉토리를 생성해 일괄 관리
- 통합 당일 체크: 팀원 1 최종 3D 씬의 벽/베이 좌표 변경 시 `config/facility_zones.yaml` 수정 후 2D 맵만 재생성하면 전체 자동 동기화됨
