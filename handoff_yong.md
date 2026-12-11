# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 13:05 · **브랜치**: `yongsoo` & `project` 동시 반영 완료
- **담당 범위**: 시설 씬(`isaacsim/scene/facility/`) + 순찰로봇(`isaacsim/nova_carter/` · `src/nuclear_fleet_nav`) + 관제 대시보드(`src/nuclear_manager`)

## 1. 완료 및 검증 요약 (100% PASS)
- **`36.0m × 20.0m` 실차폐 스케일 + 산업용 PBR 외관 실사화 (드럼·팔레트 제외, FPS 저하 0%)**:
  - 구역별 차등 콘크리트 차폐벽(`0.80m` 거푸집 콘크리트 / `1.00m`·`0.60m` 중량 콘크리트 PBR 타일링 + 강철 걸레받이) + 강철 창틀 납유리 관측창(`opacity=0.42`) + 음압 HEPA 배기 유닛.
  - 브러시드 스테인리스 차폐 자동문(강철 포털 문틀·안전 볼라드·RPM 스테인리스 하우징) + 지지 다리형 차콜 고무벨트/롤러 컨베이어(단일 비가시 `guide` 콜라이더 유지).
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
