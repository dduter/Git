# Handoff — `yongsoo` Branch (Multi-PC Continuity)

## 1. 마지막 작업 정보
- **마지막 PC**: 데스크탑 GPU PC (Ubuntu 24.04.5 LTS, RTX 4070 SUPER 12GB, Isaac Sim 5.1.0, ROS 2 Jazzy)
- **마지막 시각**: 2026-12-12 13:15 KST
- **브랜치**: `yongsoo` (노트북 `56fb461` `PE1~PE7` ZPA 포토센서 LED·90° 코너 2D 원판 가드 100% 보존 + 데스크탑 GPU PC 6대 고도화 통합·검증 완료)
- **저장소 구조**: `isaacsim/` (Isaac Sim 3D 씬·로봇·에셋) / `src/` (ROS 2 패키지 3종) 엄격 분리

## 2. 완료 및 검증 요약
- **`Forklift B` 통신 제어 3단계 팔레트 교환·빈 팔레트 보충 (`forklift_safety.py`, `forklift_rig.py`, `sim_runner.py`)**:
  - `/forklift_b/mission_cmd` JSON FIFO 미션 큐(`EXCHANGE_CLEAN_PALLET`, `REFILL_EMPTY_PALLET`, `DELIVER_SEALED_OVERPACK`, `TRANSPORT`, `CANCEL`) 및 만재·밀봉 시 자동 디스패치 연동.
  - USD 구동륜 위치 강성 스프링(`kp=5729.6 → 0.0`) 해제 + 전륜 마스트 lookahead(`+0.50 m`) 추종으로 `Load → Buffer → 빈 팔레트 보충 → Bay 적치` 실구동 캡처 완료.
- **저속 가감속 컨베이어(`0.32 m/s`) + `PE1~PE7` ZPA 포토센서 LED & `ARM #1` 먼 슬롯 우선 적재**:
  - `speed_mps=0.32`, `accel=0.36`, `decel=0.40`, $v=\sqrt{2 a_{\text{dec}} d}$ 제동 포락선 + `PE1~PE7` 4상태 LED + 90° 코너 2D 원판 간격 가드(`≥1.08 m`, 제염 벨트 `OFF` 유지).
  - 초기 `Load A` 빈 팔레트(`0/4`) 시작 + `ordered_pallet_slots_far_to_near`로 가장 먼 `Slot 0`(`2.251 m`)부터 순차 직립 적재.
- **`ARM #3 (Kawasaki RS080N)` 무볼트 토글 레버-락 V-밴드 (`LEVER_LOCK_BAND`, `kawasaki_lid_controller.py`)**:
  - `overpack_320L.usd` V-밴드 규격 일치: 3-죠 L-림 언더훅 스파이더(`37 kg` 총하중 = 정격 `46.25%`) + `1,100 N` 홀드다운 플래튼 + 접선 캠-레버 암으로 오렌지 토글 레버 `105° → 0°` 폴딩 잠금 및 세이프티 키퍼 체결.
- **`Nova Carter` 단독 자율 순찰 & 3D 동적 방사능 필드 (`standalone_patrol_driver.py`, `radiation_overlay.py`)**:
  - `--no-ros2` 내장 OmniGraph 비활성화 + 차동 바퀴 구동으로 전 구역 순찰·에어락 3단계 제염·지게차 `2.6 m` 양보 주행.
  - `4.0 Hz` 무충돌 `PointInstancer` 실시간 선량 시각화 + 오버팩 V-밴드 잠금 즉시 **86% 차폐 감쇠(`×0.14`)** 반영.
- **검증 수치**: CPU `pytest` **`127 / 127 PASS`** (`88 IsaacSim + 39 ROS 2`), GPU 5대 로봇 + 3D 방사능 필드 **`42.8 FPS`**, `airlock_ok=True`.

## 3. 다음 PC별 할 일
- **개인 PC(노트북)**: `git pull origin yongsoo` 후 `/forklift_b/mission_cmd`·`/facility/scanner/verdict` 외부 관제 시나리오 확장 및 CPU `pytest`.
- **GPU PC(공동/데스크탑)**: 팀원 비전(`Cam #1`/`Cam #2`) 실노드 통합 시연 및 `project` 통합 PR 준비.

## 4. 환경 주의사항
- `isaacsim/__init__.py` 및 `isaacsim/scene/__init__.py` 생성 금지 (`isaacsim/` vs `src/` 패키지 격리 유지).
- GPU Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH ~/isaacsim/python.sh ...` 필수 (`ROS_DOMAIN_ID=59` 테스트 격리).
