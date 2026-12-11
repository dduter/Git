# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 13:38 · **브랜치**: `yongsoo` & `project` 동시 반영 완료
- **담당 범위**: 시설 씬(`isaacsim/scene/facility/`) + 순찰로봇(`isaacsim/nova_carter/` · `src/nuclear_fleet_nav`) + 관제 대시보드(`src/nuclear_manager`)

## 1. 완료 및 검증 요약 (100% PASS)
- **무광(Matte) 마감 + 제염 탱크·노즐 배관 + 무파지 직교 컨베이어 고도화 (FPS 향상)**:
  - 광택 반사(`ORM`/`Normal`) 제거 및 전 재질 무광(`roughness 0.82~0.95, metallic 0.0~0.10`) 전환으로 빛 번짐 제거 및 RTX FPS 향상.
  - 압력용기형 제염 탱크(`T1/T2`) → 혼합 펌프 스키드 → 격벽 기밀 벌크헤드 → UR10 매니폴드 → 플렉시블 호스 → 분사 노즐 직결 구현.
  - 고선량 우회 `(3.35, 3.50)`·오버팩 `(10.30, 4.80)` **`ㄱ`자 코너 빈틈 0mm 연결** + 무파지 **`Z=0.65m` 전동 롤러 턴테이블 `(5.10, 6.60)` + 팝업 직각 분기 `(6.35, 6.60)`**(`PASS→북측 중·저준위 벨트` / `FAIL→동측 핫셀 재포장 직진`) 구현.
  - 동측 저장고 **32슬롯 확장**(64드럼 + 320L 16기) `UsdGeom.PointInstancer` + **통합 블록 콜라이더 4개**.
- **3단계 에어락·바퀴 제염 프로토콜 및 시간 배속 (`--decon-time-scale`)**:
  - `[1/3 WASH 25s]`(청색) → `[2/3 AIR_DRY 20s]`(황색) → `[3/3 RPM_VERIFY 15s <= 4.0 Bq/cm² PASS]`(녹색) = 실공정 **`60.0s`**.
  - 기본 `15.0x` 배속(`4.0s` 시연 대기) 및 `1.0x` 실시간(`60.0s`) 전환 지원 (`patrol_node.py` 75초 대기 호환).
- **순찰로봇 동기화 및 검증**: `720×400` Nav2 정적 맵 재생성, `HOME_SAFE (33.60, 13.20)` / `Q_SAFE (33.60, 2.50)` / `keepout_x < 20.10m`, `colcon build` + `pytest` 42/42 PASS (`yongsoo`), 17/17 PASS (`project`).

## 2. 다음 PC별 할 일 (Next Steps)
1. **GPU PC 단독 렌더링·FPS 및 납유리/인스턴싱 확인 (ROS 2 불필요)**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2
   ```
2. **통합 실행 (`ROS_DOMAIN_ID=129`)**:
   - 터미널 1: `sim_runner.py --enable-ros2 --decon-time-scale 15.0` (실시간 모드는 `1.0`)
   - 터미널 2: `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false`
   - 터미널 3 (`yongsoo` 브랜치): `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090`

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 적용.
- 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지).
