# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy)
- **마지막 갱신**: 2026-12-11 11:38 · **브랜치**: `yongsoo` (`origin/project` `e23be8d` 1:1 구조 동기화 + 관제 대시보드 포함)
- **담당 범위**: 시설 씬(`isaacsim/scene/facility/`) + 순찰로봇(`isaacsim/nova_carter/` · `src/nuclear_fleet_nav`) + 관제 대시보드(`src/nuclear_manager`)

## 1. 완료 및 검증 요약 (100% PASS)
- **`origin/project` 업로드 완료 (`e23be8d`)**:
  - `isaacsim/scene/`(공용 용기 에셋 + `wood_pallet` + `facility/` `29.5m×17.8m` 씬), `isaacsim/nova_carter/`, `src/{nuclear_interfaces,nuclear_fleet_nav}`만 선별 반영 (제염처리·관제 대시보드·개인 문서 제외).
- **`yongsoo` 브랜치 프로젝트 전체 동기화**:
  - `project` 브랜치와 100% 동일한 `isaacsim/` + `src/` 독립 구조 위에 관제 대시보드(`src/nuclear_manager`) 및 개인 문서 유지 (업무 배제된 제염 패키지 제거).
  - 순찰로봇 `29.5m×17.8m` 좌표 보정 5건 반영 (`fx >= 18.60m` 통로 잠금, 에어락 대기점 `(27.55, 8.40)`, 청정 통로 `1.10 m/s` 순항 복구, `['B','A','Q2','Q1']` 기본 순찰, `590×356` 맵 & RViz 시점).
- **검증**: 클린 `colcon build` 3개 패키지 통과 + 전체 `pytest` **100% PASS**.

## 2. 다음 PC별 할 일 (Next Steps)
1. **GPU PC 단독 렌더링·FPS 확인 (ROS 2 불필요)**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2
   ```
2. **통합 실행 (`ROS_DOMAIN_ID=129`)**:
   - 터미널 1: `sim_runner.py --enable-ros2` (내장 `jazzy/lib` `LD_LIBRARY_PATH` 적용)
   - 터미널 2: `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false`
   - 터미널 3: `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090`

## 3. 환경 주의사항
- Isaac Sim Python 3.11 실행 시 반드시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH`로 시스템 ROS 2 환경변수 격리.
- 테스트 격리: `ROS_DOMAIN_ID=59` + 명시적 PID 종료 (`pkill -f` 금지).
