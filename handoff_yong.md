# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy, 로컬 GPU/Isaac Sim 미설치)
- **마지막 갱신**: 2026-12-11 18:20 · **현재 브랜치**: `yongsoo` (`ARM #3 Kawasaki RS080N` 통합 + 전체 문서화 완료 · `pytest` 116/116 PASS)
- **주의**: `project` 브랜치는 사용자 명시 지시 시에만 반영 (`origin/project`는 `e64939f`에 `isaacsim/` 반영 완료 상태)

## 1. 완료 및 검증 요약
- **v3 드럼 에셋 단일화 및 정리**: 표준 경로 `isaacsim/scene/assets/drum_overpack_band/`(200L 중·저준위 Code128 바코드·10자리 일련번호 `label_tex.py` + `drum_dent.py` 파손 + 320L `"재검출 필요"` 스티커)로 통합하고, 미사용 구형 용기(`drum_200l*`, `overpack_320l`, `hic`, `concrete_container_16`, `radwaste_lineup.usda`) 및 오프라인 YOLO 학습 스크립트를 모두 제거(`Quatd` `90°` 회전 스택 보존 적용).
- **오버팩 뚜껑 로봇 `ARM #3` (`Kawasaki RS080N`, `isaacsim/kawasaki_rs080n`) 구축**:
  - 핫셀 북동 대각(`[13.15, 6.45, 0.35]`, `yaw=180°`) + 옆 뚜껑 매거진(`[13.15, 7.95]`, 거리 `1.50m`) 배치, 공식 USD 기본 소형 `OnRobot RG2` 비활성화 및 모듈형 뚜껑 핸들링 어댑터 장착.
  - `ARM #2`(200L 적입·서측 퇴피) ↔ `ARM #3` 교대 안전 인터록(`ISO10218_ARM2/ARM3_HOTCELL_ZONE_INTERLOCK`) → 뚜껑 픽업·정밀 수직 안착(`lid: none→on`) → 모듈형 체결 단계(`fastening_mode="PLACEHOLDER_HOLD"`, 추후 C/D/E/F 체결 헤드 교체 가능) → 북동 홈 복귀 → 핫셀 반출 에어락 개방 및 남측 `[1×1 팔레트 + 빈 320L 오버팩]` 자동 보충 전 구간 연결 완료.
- **시설·비전·로봇 고도화 유지**: 중앙벽 `X=23.00m`(동측 16슬롯, 핫셀 `7.60×7.80m` 코너 마감, 블랙박스 제염), `2안 보완` 저고도 카메라 2대(`1.25m`, `24mm/20.955mm`) + `Load A/B` L자 가이드·안착 센서, `1.36m` 무진동 팔레트, `Forklift B` 무센서 자율 전용, `Nova Carter` MCR 비상 원격점검 단독 유지.
- **검증 수치**: `colcon build` **3/3 성공**, 통합 `pytest` **116/116 PASS**, `isaacsim/` 순수 격리 `pytest` **21/21 PASS**, OpenUSD 방사선 테스트 **7/7 PASS**.

## 2. 다음 PC별 할 일 (GPU PC 실주행 확인 및 후속 결정)
1. **고속 디버그 전체 흐름 실행 (`ARM #1` + `ARM #2 → ARM #3` + `Forklift B`)**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --fast-dev --demo-arms --demo-forklift
   ```
2. **`ARM #3` (`Kawasaki RS080N`) 단독 동작 확인**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --fast-dev --only arm3 --demo-arms
   ```
3. **전체 씬 + ROS 2 통합 실행 (`ROS_DOMAIN_ID=129`)**:
   - 터미널 1: `sim_runner.py --enable-ros2 --demo-arms --demo-forklift`
   - 터미널 2: `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false`
   - 터미널 3: `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090`
4. **후속 검토**: GPU PC에서 앞단~뚜껑 안착~반출 흐름 확인 후 `ARM #3` 체결 그리퍼 방안(C/D/E/F) 확정 및 필요 시 `nuclear_manager` 대시보드에 `/arm_1~3/state`·원격제어 UI 연동.

## 3. 환경 주의사항
- Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 필수 (`isaacsim/__init__.py` 생성 금지).
- 테스트 격리: `ROS_DOMAIN_ID=59` 사용 및 명시적 경로 지정 `pytest` 실행.
