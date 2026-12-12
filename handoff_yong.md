# Handoff — `yongsoo` Branch (Multi-PC Continuity)

## 1. 마지막 작업 정보
- **마지막 PC**: 데스크탑 GPU PC (Ubuntu 24.04.5 LTS, RTX 4070 SUPER 12GB, Isaac Sim 5.1.0, ROS 2 Jazzy)
- **마지막 시각**: 2026-12-12 11:39 KST
- **브랜치**: `yongsoo` (이전 커밋 `856b3d8` 이후 **신호 기반 컨베이어(제염 OFF) + `ARM #3` 베이오넷 회전 잠금·이중 안전 볼트** 구현·검증 완료)
- **저장소 구조**: `isaacsim/` (Isaac Sim 3D 씬·로봇·에셋) / `src/` (ROS 2 패키지 3종) 엄격 분리

## 2. 완료 및 검증 요약
- **신호 기반 컨베이어 재설계 & 제염 구역 완전 OFF (`conveyor_router.py`, `facility_builder.py`, `sim_runner.py`, `facility_zones.yaml` ×3)**:
  - `conveyors.decon_enabled: false` 기본 고정 + 제염 분기 벨트 암회색 비활성화 및 `Decon_LockoutBar` 설치, 3종 제염 셔터 상시 폐쇄(제염 진입 드럼 0건; 오염/손상/고선량 전원 바이패스 직행).
  - 투입 시 `PENDING_SCAN` → 스캐너 정지(`AT_SCANNER_WAIT_SIGNAL`) → 외부 `/facility/scanner/verdict` 또는 자동 스캐너 판독 신호 → 다이버터 #1 전환 + `1.08 m` 포토아이 간격 유지(`CLAIMED_BY_ARM1/2` 포함 점유 보호) + `belt_hold` 지원.
  - `CleanPickup`/`Bypass` 도착 신호 시 `ARM #1`/`ARM #2` 자동 출동 + FK 정밀 추종으로 **실제 컨베이어 드럼** 픽업·안착(`Load A` 빈 3번 슬롯 4/4 직립 적재 및 핫셀 오버팩 적입 육안 검증).
- **`ARM #3 (Kawasaki RS080N)` 실제 핫셀 베이오넷 회전 잠금 + 이중 안전 볼트 (`BAYONET_LOCK_BOLT`)**:
  - `34 kg` 베이오넷 드라이버·서보 너트러너 헤드 + `6 kg` 뚜껑 = `40 kg` (`50.0%` of `80 kg`).
  - 6단계(`-25°` 러그 정렬 → `-8 mm` `1,200 N` 가스켓 예압 → `J6 +25.0°` 6-러그 회전 잠금 `95 Nm` → SE 안전 락 볼트 #1 `45 Nm` → 180° 대향 NW 안전 락 볼트 #2 `45 Nm` → `bayonet_lock_verified=True`) + 3D 회전 러그·하강 볼트(`-18 mm`)·LED 링 실구동 육안 검증 완료.
- **검증 수치**: CPU `pytest` **`123 / 123 PASS`** (`84 IsaacSim + 39 ROS 2`), GPU 5대 로봇 전체 파이프라인(`v37_bayonet_conveyor_full` + `v37_arm1_fk_final`) 육안 검수 완료.

## 3. 다음 PC별 할 일
- **개인 PC(노트북)**: `git pull origin yongsoo` 후 비전 노드(`/facility/scanner/verdict`) 또는 SCADA 제어 연동 로직 확장·CPU `pytest`.
- **GPU PC(공동/데스크탑)**: 팀원 비전(`Cam #1`/`Cam #2`) 실노드와 `/facility/scanner/verdict` 실시간 연결 시연 및 `project` 통합 PR 준비.

## 4. 환경 주의사항
- `isaacsim/__init__.py` 및 `isaacsim/scene/__init__.py` 생성 금지 (pytest 격리 테스트가 검사).
- GPU Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH ~/isaacsim/python.sh ...` 필수 (`ROS_DOMAIN_ID=59` 테스트 격리).
