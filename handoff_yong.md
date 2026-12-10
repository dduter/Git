# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (노트북 / Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-10 10:59
- **브랜치**: `yongsoo` (`Choiwonjun3/rokey_project_b1_pjt3`)
- **담당 범위**: 자율 순찰로봇 (`nuclear_fleet_nav`) + 중앙 관제·SCADA (`nuclear_manager`) + 격리 제염실 로봇팔 (`nuclear_decon_arm`)
  - *(타 파트 아카이빙 완료: `Forklift B`·`nuclear_arm_control` → 개인 레포 `dduter/Git` 백업 후 팀 브랜치 제거)*

## 1. 완료 및 검증된 상태 (100% PASS)
- **유닛 테스트 (`pytest`)**: `nuclear_decon_arm` + `nuclear_manager` + `nuclear_fleet_nav` 전체 **38 / 38 PASS** (`colcon build` 전 패키지 통과)
- **격리 제염실 2탱크 습식 제염 (`nuclear_decon_arm`)**:
  - `decon_engine.py`: 200L 드럼 32셀 3D 노즐 Ray/Cone 커버리지 물리 엔진(4단 스텝 래스터, `≤ 4.0 Bq/cm²` 판정, 고착성 오염 시 `DECON_FAIL_OVERPACK` 분기), `decon_node.py` ROS 2 노드(E-Stop 즉시 밸브 차단)
  - `scripts/poc6_decon_arm_sim.py`: GPU PC에서 퀄리티·FPS 비교용 3모드 스위치(`--spray-mode fluid | particles | cone`) + 32개 오염 패치 실시간 제거 시각화 완비 (GPU PC에서 실행·FPS 비교 예정)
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
- 자동화 테스트 격리 시: 반드시 `ROS_DOMAIN_ID=59` 사용 및 명시적 PID 종료 (`pkill -f` 금지)
- 통합 당일 체크: 팀원 1 최종 3D 씬의 벽/베이 좌표 변경 시 `config/facility_zones.yaml` 수정 후 2D 맵만 재생성하면 전체 자동 동기화됨
