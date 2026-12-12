# Handoff — `yongsoo` Branch (Multi-PC Continuity)

## 1. 마지막 작업 정보
- **마지막 PC**: 데스크탑 GPU PC (Ubuntu 24.04.5 LTS, RTX 4070 SUPER 12GB, Isaac Sim 5.1.0, ROS 2 Jazzy)
- **마지막 시각**: 2026-12-12 16:45 KST
- **브랜치**: `yongsoo` (v40 6대 실구동 재설계 + v41 5대 로봇 풀-통합 E2E 검증 완료)
- **구조**: `isaacsim/` (가상 공장·로봇·센서 하드웨어) ⇄ ROS 2 토픽 ⇄ `src/` (ROS 2 제어·관제·비전 두뇌)

## 2. 완료 및 검증 요약
- **6대 실구동 재설계 완료 (`70c2aab`)**:
  - `ARM #1` 도크별 인터록 분리 & 빈 `Load A/B (0/4)` 시작, `ARM #2` 200L 적입+동일 팀 320L 뚜껑 안착(형상 점프 0건), `ARM #3` 14kg 캠-롤러 체결 전담+손목 카메라 검증·V-밴드 잠금(86% 차폐), `Forklift B` 정면 포켓 도킹(`179.6°`), 플러그인 비전(`--vision-backend {fake,yolo,ros2}`, `best.pt`).
- **검증 수치**: CPU `pytest` **`67/67 PASS`** (`29 IsaacSim/Vision + 38 ROS 2`), GPU 5대 로봇 풀-통합 250s E2E **`41.4 FPS`** (`airlock_ok=True`), VRAM `4.8/10 GiB`.

## 3. 다음 할 일 — ROS 2 수업 의도 통합 3단계 (로봇 하드웨어 ⇄ ROS 2 두뇌 분리)
현재 `sim_runner.py`는 `--no-ros2` 단독 시운전 검증을 마쳤으며, 다음 단계에서 아래 3가지를 `--enable-ros2`로 동시 연결해야 함:
1. **비전 분리 (`--vision-backend ros2`)**: `sim_runner` 내부 가짜 판별을 끄고, ROS 2 비전 노드가 `best.pt`로 판별 후 `/facility/scanner/verdict`를 발행해 컨베이어 `Diverter #1` 분기 제어.
2. **관제 분리 (`nuclear_manager` + `dashboard_server`)**: `manager_node.py`가 상태를 구독해 만재·밀봉 시 `/forklift_b/mission_cmd`, `/facility/gate/cmd`를 직접 발행하고 대시보드에 표시.
3. **순찰 분리 (`--no-patrol` + `nuclear_fleet_nav` Nav2)**: `sim_runner` 내장 순찰을 끄고, ROS 2 Nav2가 `/nova_carter/scan`·`/nova_carter/odom`을 받아 `/nova_carter/cmd_vel`로 자율주행.

## 4. PC별 실행 역할
- **개인 PC(노트북)**: `git pull origin yongsoo` 후 `src/` ROS 2 노드 연동 테스트 및 CPU `pytest`.
- **GPU PC(공동/데스크탑)**: `sim_runner.py --enable-ros2 --vision-backend ros2 --no-patrol` + `nuclear_manager` + `nuclear_fleet_nav` 동시 기동 및 `ros2 topic echo` 통합 시연.

## 5. 환경 주의사항
- `isaacsim/__init__.py` 및 `isaacsim/scene/__init__.py` 생성 금지 (`isaacsim/` vs `src/` 패키지 격리).
- GPU Isaac Sim 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH ~/isaacsim/python.sh ...` 필수 (`ROS_DOMAIN_ID=59` 격리).
