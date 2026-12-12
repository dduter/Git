# Handoff — `yongsoo` Branch (Multi-PC Continuity)

## 1. 마지막 작업 정보
- **마지막 PC**: 데스크탑 GPU PC (Ubuntu 24.04.5 LTS, RTX 4070 SUPER 12GB, Isaac Sim 5.1.0, ROS 2 Jazzy)
- **마지막 시각**: 2026-12-12 15:50 KST
- **브랜치**: `yongsoo` (실구동 피드백 6대 전면 재설계 + 플러그인 컨베이어 비전 파이프라인 + GPU 시각 검증 완료)
- **저장소 구조**: `isaacsim/` (3D 씬·로봇·비전·에셋) / `src/` (ROS 2 패키지 3종) 엄격 분리

## 2. 완료 및 검증 요약
- **`ARM #1` 즉시 기동 & 빈 `Load A/B (0/4)` 시작 (`forklift_safety.py`, `forklift_rig.py`, `sim_runner.py`)**:
  - `handoff_interlock_arm1`을 도크별(`load_a`, `load_b`, `arm1_swing`) ISO 10218-2 인터록으로 분리해 `Load B` 작업 중에도 `ARM #1` 정지 현상 제거.
  - 실파이프라인 시작 시 `Load A/B` 모두 빈 팔레트(`0/4`) 및 `ExitDock` 비움 상태 유지 → `ARM #1`이 컨베이어 드럼을 원거리→근거리 순으로 직접 적재.
- **320L 오버팩 뚜껑 단일 에셋 통일 & `ARM #2`/`ARM #3` 역할 재분담 (`overpack_lid_asset.py`, `facility_arm_controller.py`, `kawasaki_fastener_controller.py`)**:
  - `LidStand320L (10.30, 7.20)`의 팀 `overpack_320L.usd` 뚜껑 + 200L 호환 원격 파지 칼라(`r=0.3075 m`)를 `ARM #2`가 픽업·안착해 형상 변형 0건 달성.
  - `ARM #3 (Kawasaki RS080N)`를 체결 전담 소형 캠-롤러 헤드(`14 kg` = `17.5%`) + 손목 카메라(`LidSeatingVerifier`)로 경량화, 안착 불량 시 잠금 중단 안전 인터록 + 토글 레버 `105°→0°` 폴딩 및 86% 방사선 차폐 검증.
- **Forklift B 정면 직진 포켓 도킹 (`forklift_safety.py`, `sim_runner.py`)**:
  - 사전 정렬 스테이징(`pre_align_m=1.20 m`) + 전륜 Stanley 직진 추종 + 도착 각도 게이트(`±3.0°`, 이탈 시 후진 재시도) + 강체 적재 각도 오프셋(`carry_yaw_offset_deg`) + `dispense_xy (21.00, 16.05)` 빈 팔레트 분리 도킹. GPU 실측 픽업 각도 **`179.6°` (`0.4°` 오차)**.
- **플러그인 컨베이어 비전 파이프라인 (`isaacsim/vision/conveyor_vision.py`, `models/best.pt`)**:
  - 팀원 YOLOv8n(`best.pt`, `{0: 'drum_intermediate', 1: 'drum_low'}`) 통합 및 `--vision-backend {fake,yolo,ros2}` 지원(기본 `fake` 구조화 신호, `yolo` 실가중치 CPU 스모크 통과, `DrumInspection.msg` 호환).
- **검증 수치**: CPU `pytest` **`67 / 67 PASS`** (`29 IsaacSim/Vision + 38 ROS 2`, 1 skipped), `best.pt` 실로드 검증 완료, GPU 5대 로봇 풀-사이클(`44.7~46.3 FPS`) + `ARM #3` 체결 + `Forklift B` 정면 도킹 시각 검수 통과.

## 3. 다음 PC별 할 일
- **개인 PC(노트북)**: `git pull origin yongsoo` 후 CPU `pytest` 및 ROS 2 외부 비전 노드(`/facility/scanner/verdict`) 시나리오 확장.
- **GPU PC(공동/데스크탑)**: GUI 실연 확인(`--vision-backend fake` 또는 `ultralytics` 설치 후 `--vision-backend yolo`) 및 팀원 통합 PR 준비.

## 4. 환경 주의사항
- `isaacsim/__init__.py` 및 `isaacsim/scene/__init__.py` 생성 금지 (`isaacsim/` vs `src/` 패키지 격리 유지).
- GPU Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH ~/isaacsim/python.sh ...` 필수 (`ROS_DOMAIN_ID=59` 테스트 격리).
