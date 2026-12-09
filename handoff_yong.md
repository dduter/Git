# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 데스크탑 PC (`ddu`, RTX 4070 SUPER / Ubuntu 24.04 / ROS 2 Jazzy / Isaac Sim 5.1.0)
- **마지막 갱신**: 2026-12-10 00:19
- **브랜치**: `yongsoo` (`Choiwonjun3/rokey_project_b1_pjt3`)
- **담당 범위**: 자율 순찰로봇 (`nuclear_fleet_nav`) + 중앙 관제·전사 안전·SCADA 웹 대시보드 (`nuclear_manager`)
  - *(타 파트 아카이빙 완료: `Forklift B`·`nuclear_arm_control` → 개인 레포 `dduter/Git` 백업 후 팀 브랜치 제거)*

## 1. 완료 및 검증된 상태 (100% PASS)
- **유닛 테스트 (`pytest`)**: `nuclear_manager` + `nuclear_fleet_nav` 전체 **29 / 29 PASS** (`1.22s`)
- **순찰로봇 (`Nova Carter` + `Nav2`)**:
  - 2D LiDAR 활성화·미사용 센서 10종 프루닝(GPU 17%, VRAM 3.55GB, 22.8 FPS), 장애물 회피, `--block-clean-lane` 동측 우회, 지게차 양보, 상시 반복 순찰(`continuous_patrol`, `259.3s`) PASS
  - 산업안전 7대 기능: ISO 3691-4 전방 2단계 방호구역(`0.40~0.62m`/`0.62~1.25m`), Latching E-Stop, Watchdog, 실시간 ALARA(`>=1.0`/`>=2.0 mSv/h` 비상 후퇴·3초 `DECON`·누적 `mSv`·`patrol_audit.jsonl`), KUKA Keepout(`X<0.35m`), 동적 속도제한, 저배터리 RTB — 실시간 E2E PASS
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
- 팀 공통: `ROS_DOMAIN_ID=50`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, Isaac Sim 연동 시 `use_sim_time:=true`
- 자동화 테스트 격리 시: 반드시 `ROS_DOMAIN_ID=59` 사용 및 명시적 PID 종료 (`pkill -f` 금지)
- 통합 당일 체크: 팀원 1 최종 3D 씬의 벽/베이 좌표 변경 시 `config/facility_zones.yaml` 수정 후 2D 맵만 재생성하면 전체 자동 동기화됨
