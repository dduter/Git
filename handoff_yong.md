# 3-PC 작업 인수인계 (`개인 PC ↔ 공동 GPU PC ↔ 데스크탑 PC`)

- **마지막 작업 PC**: 개인 PC (Ubuntu 24.04 / ROS 2 Jazzy, 로컬 GPU/Isaac Sim 미설치)
- **마지막 갱신**: 2026-12-11 17:52 · **현재 브랜치**: `yongsoo` (`origin/project` `e64939f`에 `isaacsim/` 반영 완료 · `colcon build` 3/3 & `pytest` 113/113 PASS)
- **주의**: `project` 브랜치는 사용자 명시 지시 시에만 반영 (`src/`·개인 문서 제외, 이번에는 사용자 지시로 `isaacsim/` 파일만 푸시)

## 1. 완료 및 검증 요약
- **`nuclear_drum_assets_v3` (`origin/project` `efc8fab`) 정식 통합 및 보정**:
  - `AGENTS.md` 저장소 구조 원칙에 맞춰 중복 폴더(`isaacsim/nuclear_drum_assets_v3/`) 및 미사용 구형 용기 에셋(`drum_200l`, `drum_200l_damaged`, `overpack_320l`, `hic`, `concrete_container_16`, `radwaste_lineup.usda`)을 모두 제거(시설 벽체·스테인리스 텍스처는 `isaacsim/scene/usd/textures/`로 보존)하고 표준 경로 `isaacsim/scene/assets/drum_overpack_band/` 하나로 완전 일원화.
  - 하드코딩 경로(`/home/사용자이름/...`) 제거, 에셋 폴더에 섞여 있던 오프라인 Replicator/YOLO 학습 스크립트(`replicator_drums.py`, `rep_scene.py`, `convert_to_yolo.py`, `train_yolo.py`, `README_replicator.md`) 삭제 후 순수 USD 에셋·라벨·찌그러짐 모듈만 유지.
  - v3 USD 네이티브 `xformOp:translate`(`Vec3d`) + `xformOp:orient`(`Quatd`) 스택을 보존하도록 `facility_arm_controller.py` 및 `forklift_rig.py` 보완 (`yaw_deg=90.0°` 회전 유지로 북측 근접 카메라 정면 지향 보장).
- **무진동 `1.36m` 팔레트 · 랜덤 반입 · 오버팩 자동공급 · 그리퍼 색상 · `2안 보완` 비전**:
  - 반입 컨베이어 연속 랜덤 스폰(`중준위`/`저준위`/`파손` + Code128 일련번호) 및 남측 터널 `[1×1 팔레트 + 빈 320L 오버팩]` 자동 슬라이드 보충(`[11.95, -0.80] → [11.95, 5.20]`).
  - 비전(`2안 보완`): 천장 카메라 0대, 북측 저고도(`Z=1.26m`, 거리 `1.25m`, `24mm / 20.955mm` Replicator 동일 광학계) 근접 카메라 2대(`Cam #1`, `Cam #2`) + `Load A/B` 기계식 L자 가이드·안착 센서 인터록 적용 (`Kawasaki RS080N` 체결 로봇은 그리퍼 수정 후 연동).
  - 중앙 차폐벽 `X=23.00m`(동측 16슬롯, 핫셀 `7.60m×7.80m` 코너 결손 완전 마감, 제염부스 `black_box`), `Forklift B` 무센서 자율 전용(Teleop 제거), `Nova Carter` MCR 비상 원격점검 단독 유지.

## 2. 다음 PC별 할 일 (GPU PC 실주행 확인)
1. **고속 디버그 단독 실행**:
   ```bash
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --fast-dev --demo-arms --demo-forklift
   ```
2. **전체 씬 + ROS 2 통합 실행 (`ROS_DOMAIN_ID=129`)**:
   - 터미널 1: `sim_runner.py --enable-ros2 --demo-arms --demo-forklift`
   - 터미널 2: `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false`
   - 터미널 3: `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090`

## 3. 환경 주의사항
- Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 필수 (`isaacsim/__init__.py` 생성 금지).
- 테스트 격리: `ROS_DOMAIN_ID=59` 사용 및 명시적 경로 지정 `pytest` 실행.
