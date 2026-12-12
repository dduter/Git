# Project Worklog

## 2026-12-09 14:10 — Day 1 기초 아키텍처 동결 · `nuclear_interfaces` 빌드 · Isaac Sim PoC 2종 작성

- **Goal / Background**: 확정된 청사진(`AI 기반 중·저준위 방폐물 무인 인수검사 · 차폐 재포장 · 저장고 자율 순찰 시스템`, 2-라인 물리 분리, `KUKA KR210` 2대 + `Forklift B` + `Nova Carter`, 실물 중량 `150~200kg`, Sim-to-Real 산업 안전 규율, 적정 기술 분리)을 팀 저장소(`yongsoo` 브랜치)에 Day 1 기초 산출물로 구축.
- **Responsible Agent(s)**: Antigravity (Gemini) 직접 설계 · 구현 · ROS 2 빌드 검증.
- **Detailed Changes**:
  - `config/drum_specs.yaml`: KORAD 200L(`Ø600×884mm`, `150~200kg`) / 320L 오버팩(`Ø713×955mm`, 12면 벽체, `0.1x` 차폐 감쇠) / 팔레트 / `2×2` Pack 규격, 등급 임계치(`A/B/C`), 안전 규율(`Forklift` 적재 감속 `0.5m/s`, 과적 정지 `250kg`, `Zone Lock`, 핸드오프 인터록) 정의.
  - `config/facility_zones.yaml`: `18m×13m` 2-라인(Clean Lane / Quarantine Lane / 동측 횡단 통로) 차폐 저장동 좌표, 게이트, `KUKA #1·#2`, `Bay A/B/C`, `Quarantine Q1/Q2`, `Forklift B`, `Nova Carter` 순찰 웨이포인트 정의.
  - `src/nuclear_interfaces/`: 5개 `.msg`(`DoseReading`, `DrumInspection`, `SortDecision`, `PatrolAlert`, `FacilityState`), 2개 `.srv`(`EvaluateDrum`, `QuerySlot`), 4개 `.action`(`ScanAndSort`, `ExecuteOverpack`, `ForkliftTransport`, `PatrolZone`) 작성.
  - `isaacpjt/nuclear_poc/poc1_kuka_overpack.py`: 공식 내장 `KUKA KR210 L150` DOF 확인 + `180kg` 200L 드럼 → 속 빈 12면 벽체 `320L` 오버팩 수직 안착 물리 검증 스크립트.
  - `isaacpjt/nuclear_poc/poc2_facility_2lane_scene.py`: YAML 기반 2-라인 차폐 저장동 자동 생성 + 4대 로봇 동시 구동 FPS 측정 + `scene/env_facility_2lane_poc.usd` 저장 스크립트.
  - `isaacpjt/nuclear_poc/README.md`: GPU PC 실행 가이드.
- **Trial-and-Error / Troubleshooting (시행착오)**:
  - 현재 노트북(`yongsoo`)은 GPU/Isaac Sim 미설치 환경이므로 ROS 2 인터페이스 빌드 검증 및 Python 구문 검증까지 로컬에서 완료하고, Isaac Sim 물리/FPS 실행은 공용 GPU 노트북(또는 데스크탑)에서 수행하도록 PoC 스크립트를 분리 구성.
  - 속 빈 320L 오버팩의 Convex Hull 입구 막힘 문제를 예방하기 위해 12면 벽체 + 바닥 분할 Collider 빌더(`build_hollow_overpack`)를 PoC 1에 선반영.
- **Verification & Review**:
  - `colcon build --packages-select nuclear_interfaces` 성공 (`16.3s`), `ros2 interface package nuclear_interfaces`로 11개 인터페이스 등록 확인.
  - `python3 -m py_compile`로 PoC 스크립트 2종 구문 오류 없음 확인.
- **Follow-ups / Caveats**:
  - 공용 GPU PC / 데스크탑에서 `poc1_kuka_overpack.py`, `poc2_facility_2lane_scene.py` 실행 후 출력된 `KUKA KR210` DOF 이름·오버팩 안착 결과·FPS를 공유받으면 바로 `nuclear_manager`(결정론 규칙·안전 인터록·가상 계측) 및 `nuclear_arm_control`(Lula IK + 상단 클램프) 구현 착수.

## 2026-12-09 14:16 — `nuclear_manager` 핵심 안전 · 전수검사 판정 · ALARA 이력 패키지 구현 및 단위 테스트 검증

- **Goal / Background**: GPU 없이 로컬 ROS 2 환경에서 바로 검증 가능한 중앙 관제 핵심 패키지(`nuclear_manager`)를 구현해, 청사진의 산업 안전 규율 6종과 결정론적 전수검사 분기 로직을 선행 완성.
- **Responsible Agent(s)**: Antigravity (Gemini) 직접 구현 및 빌드·단위 테스트 검증.
- **Detailed Changes**:
  - `src/nuclear_manager/nuclear_manager/safety_guard.py`: Clean/Quarantine 교차 오염 차단, 차폐 게이트 단일 통행 Zone Lock, ISO 10218 핸드오프 인터록(지게차 도크 진입 시 KUKA 정지), 적재 감속(`1.0 -> 0.5 m/s`), LMM 명령 Allowlist 검증 구현.
  - `src/nuclear_manager/nuclear_manager/rule_validator.py`: 외관 불량 · 중량(`120~250kg`, `>250kg SAFETY_STOP`) · 표면 선량 등급(`A/B/C`) · 라벨-선량 불일치 판정, `Q1 -> Q2` 만석 전환 및 전 구역 만석 인터록 구현.
  - `src/nuclear_manager/nuclear_manager/audit_logger.py`: 드럼 전 생애 이력(JSONL/CSV) 및 ALARA 예상 피폭 절감량(`mSv`) 자동 기록.
  - `src/nuclear_manager/nuclear_manager/manager_node.py`: `/manager/evaluate_drum`, `/manager/query_slot`, `/manager/facility_state`, `/vision/patrol_alert`(바닥 누설 1차 경고 알람) ROS 2 노드.
  - `src/nuclear_manager/test/test_safety_and_rules.py`: 정상 등급 분기, 라벨-선량 불일치, 과적 `SAFETY_STOP`, `Q1 -> Q2` 전환 및 만석 인터록, `SafetyGuard` 인터록 5종, `AuditLogger` 검증 테스트 6건.
- **Trial-and-Error / Troubleshooting (시행착오)**: 특이 오류 없이 1회 빌드 및 전 테스트 통과.
- **Verification & Review**:
  - `colcon build --packages-select nuclear_manager` 성공 (`1.93s`).
  - `python3 -m pytest src/nuclear_manager/test/test_safety_and_rules.py -v` 결과 `6 passed in 0.16s`.
- **Follow-ups / Caveats**:
  - 공용 GPU PC / 데스크탑에서 PoC 1·2 실행 결과를 확인한 뒤, `nuclear_sim_bridge`(가상 저울·선량계) 및 `nuclear_arm_control`(Lula IK) 연동을 이어서 진행.

- **2026-12-09 14:16 (정리)**: 적정 기술 원칙에 따라 과설계였던 외부 LLM/VLM 계층을 `drum_specs.yaml`, `safety_guard.py`, `test_safety_and_rules.py` 및 청사진에서 완전 제거(100% 결정론적 관제 + YOLO 비전 AI 구조로 통일, `pytest 6 passed`).

- **2026-12-09 14:23 (4드럼 일괄 적재 반영)**: 적합 드럼 `2×2(4드럼)` 일괄 적재·운반(`1.3m` 팔레트, 등급별 A/B/C 3개 도크 분리, 혼적 금지 `SafetyGuard`, 스트랩 고정, 지게차 왕복 75% 절감) 및 부적합·누설 드럼 즉시 1개 최우선 격리 정책을 `drum_specs.yaml`, `facility_zones.yaml`, `nuclear_interfaces`, `nuclear_manager` 및 청사진에 일괄 반영 후 재빌드·`pytest` 검증 완료.

- **2026-12-09 14:25 (청사진 이동)**: 최종 청사진을 프로젝트 루트 `nuclear_waste_architecture_blueprint.md`로 배치.

- **2026-12-09 14:29 (입고 터널 스폰 반영)**: 차폐 반입 터널(`X=-7.2m`) 내부 1개씩 이벤트 기반 순차 스폰(시드 고정, 정상 70%/이상 30%) 설정과 터널·A/B/C 팔레트 도크 시각화를 `nuclear_waste_architecture_blueprint.md`, `facility_zones.yaml`, `drum_specs.yaml`, `poc2_facility_2lane_scene.py`에 반영 및 구문·단위 테스트 통과.

- **2026-12-09 14:42 (엔드이펙터 · 무충격 안착 반영)**: 진공 흡착 대신 기계식 상단 드럼 림 클램프(Liftomatic Parrot-Beak® / Morse 92 Series 레퍼런스) 및 오버팩 저속 바닥 안착(`0.05 m/s`, 낙하 `0 mm`) 규율을 `nuclear_waste_architecture_blueprint.md`와 `config/drum_specs.yaml`에 반영 후 `origin/yongsoo` 푸시.

- **2026-12-09 14:56 (프로젝트명 · 통합 디버깅 로그 설계 반영)**: `nuclear_waste_architecture_blueprint.md` 제목을 `방사능 폐기물 처리 로봇`으로 변경하고, 1.4절 오류·충돌·디버깅용 통합 로그 파일 설계(`logs/system_debug.log`, `logs/collision_error.jsonl`, `logs/drum_audit_log.jsonl/.csv`) 및 4.1·4.2절 패키지 역할을 추가.
- **2026-12-09 14:58 (PC 간 인수인계 규칙 추가)**: `nuclear_waste_architecture_blueprint.md`에 1.5절 `개인 PC(디버깅) ↔ GPU PC(테스트) GitHub 작업 인수인계 규칙` 및 `HANDOFF.md`/`WORKLOG.md` 디렉터리 항목 추가.
- **2026-12-09 15:00 (부록 추가)**: `nuclear_waste_architecture_blueprint.md` 하단에 개인 PC ↔ GPU PC Git 커밋 이력 구분 팁(선택 적용 부록) 추가 및 개인 PC 로컬 `user.name`(`yongsoo-pc`) 설정.
- **2026-12-09 15:09 (가상 방사능 필드 모델 반영)**: `nuclear_waste_architecture_blueprint.md`(1.6절·2절·4.2절) 및 `config/drum_specs.yaml`(`radiation_field` 파라미터)에 다중 선원 중첩·오버팩(`0.10x`)/콘크리트 차폐벽(`0.05x`) 감쇠·순찰 로봇 샘플링·`/sim/radiation_field_grid` 2Hz 히트맵 사양 추가.
- **2026-12-09 15:12 (팀원 도메인 조사 기반 법령·규격·가반하중 전면 보정)**: `DOT-17H`/`UN 1A2(IP-2)` 코드, 한수원 200L 잡고체 드럼 범위(`105~180kg`, 빈 드럼 `22kg`, `KUKA KR210` 210kg-그리퍼 30kg=`180kg` 과적 인터록 및 `KR500` 비교), 원안위 고시 제2025-11호 + `Cs-137` 단일 지표 핵종 가정 + KORAD 표면선량률 인수 상한 `2.0 mSv/h`(초과 시 `320L` 오버팩 격리)를 `nuclear_waste_architecture_blueprint.md`, `config/drum_specs.yaml`, `rule_validator.py`, `test_safety_and_rules.py`에 일괄 반영 (`pytest 7/7 passed`).
- **2026-12-09 15:16 (라벨-실측 불일치 양방향 실측 우선 재분류 반영)**: 외관 정상·`105~180kg`·`≤ 2.0 mSv/h` 조건에서 표기 준위와 실측 선량 준위가 다를 경우(저→중, 중→저 양방향) 오버팩 격리 대신 실측 준위 `Bay A/B/C`로 자동 재분류(`RECLASSIFIED_PASS` + `LABEL_MISMATCH_RECLASSIFIED` 경보/이력 기록)하도록 `rule_validator.py`, `safety_guard.py`, `manager_node.py`(기본 로그 경로 `logs/` 통일), `SortDecision.msg`, `test_safety_and_rules.py`, `nuclear_waste_architecture_blueprint.md`, `HANDOFF.md` 일괄 업데이트.
- **2026-12-09 15:38 (팀 배포용 최종 킥오프 패키지 완성)**: `config/ros_contract.yaml`(토픽·서비스·액션·TF·USD Prim 경로 계약서) 및 `src/nuclear_manager/nuclear_manager/debug_logger.py`(공용 오류·충돌 로거) 신규 작성; `drum_specs.yaml`, `facility_zones.yaml`, `PatrolAlert.msg`, `nuclear_waste_architecture_blueprint.md`에 매립/영구처분·순찰 누수 제외, 오버팩 자동 공급 터널+뚜껑 밀봉, 90°×4 턴테이블, 3초 제염 체크포인트, 5인 균등 업무 배분표(각 20%), 공용 GPU PC 무병목 배분표, 6절 팀 협업·변경 동기화 프로토콜 반영.
- **2026-12-09 15:40 (통일 항목 요약표 & 분리 개발 소유권 정비 후 푸시)**: `nuclear_waste_architecture_blueprint.md`에 4.0절(전 팀원 Day 1 동결 통일 항목 6종 요약표) 추가 및 4.1·4.2절을 분리 개발 중심 소유권(KUKA 셀 USD=팀원 3, 드럼 에셋 USD=팀원 4, 파트별 단독 Mock 검증 방식)으로 정비 후 `origin/yongsoo` 푸시.

## 2026-12-09 15:58 — 1순위 `nuclear_arm_control` 패키지 및 GPU PC 독립 오버팩·뚜껑 밀봉 PoC 3 구현

- **Goal / Background**: 타 팀원이 시설 씬과 방사능 필드를 구현하는 동안 대기 병목 없이 가장 물리 실패 리스크가 큰 `KUKA KR210 #2`의 상단 림 클램프 파지 · `320L` 오버팩 무충격(`0.05 m/s`, 낙하 `0 mm`) 안착 · `5 kg` 뚜껑 밀봉을 독립 패키지 및 GPU PC 검증 스크립트로 선구현.
- **Responsible Agent(s)**: Antigravity (Gemini) 직접 구현 및 로컬 단위 테스트·ROS 2 빌드 검증.
- **Detailed Changes**:
  - `src/nuclear_arm_control/`: ROS 2 `ament_python` 패키지 신규 생성 (`package.xml`, `setup.py`, `setup.cfg`).
  - `src/nuclear_arm_control/nuclear_arm_control/dls_ik.py`: 외부 URDF/Lula YAML 없이도 Isaac Sim PhysX 실시간 Jacobian으로 동작하는 Damped Least Squares(DLS) 카테시안 속도 IK + 플랜지 접근 축 자동 탐지(`detect_local_approach_axis`) 구현.
  - `src/nuclear_arm_control/nuclear_arm_control/overpack_planner.py`: `config/drum_specs.yaml` 연동 19-웨이포인트 무충격 안착(`0.05 m/s`, `0 mm` 낙하) + 뚜껑 밀봉 플래너, `>180 kg` 과적 / ISO 10218 도크 인터록 사전 검증, `40 mm` 반경 여유 감시 구현.
  - `isaacpjt/nuclear_poc/poc3_kuka2_overpack_seal.py`: GPU PC 독립 셀 실행 스크립트 (고하중 드라이브 게인 튜닝, 상대 변환 보존 무충격 `UsdPhysics.FixedJoint` 림 클램프 체결/해제, `stage.GetRootLayer().Export`로 `scene/cell_overpack_kuka2_poc.usd` 저장, `SystemDebugLogger` 연동).
  - `src/nuclear_arm_control/test/test_overpack_and_ik.py`: CPU 전용 단위 테스트 5건 작성.
  - `HANDOFF.md` 및 `isaacpjt/nuclear_poc/README.md`: PoC 3 실행 명령어 및 GPU PC 테스트 판정 기준 갱신.
- **Trial-and-Error / Troubleshooting (시행착오)**:
  - GPU PC에서 `KR210_L150` USD의 플랜지 로컬 축(`+X` vs `+Z`)과 고정 베이스 Articulation Jacobian 인덱싱(`num_bodies - 1` 오프셋) 불확실성을 사전에 제거하기 위해, 런타임 자동 축 탐지 및 Jacobian shape 동적 분기를 코드에 선반영.
  - Isaac Sim 5.1에서 `SurfaceGripper` ActionGraph 복잡도 대신, 현재 월드 변환에서 정확한 상대 오프셋(`t_target * inv(t_flange)`)을 계산해 스냅 없이 체결하는 `UsdPhysics.FixedJoint` 림 클램프 방식을 채택.
- **Verification & Review**:
  - `pytest src/nuclear_arm_control/test/test_overpack_and_ik.py -v` → `5 passed in 0.15s`.
  - `python3 -m py_compile isaacpjt/nuclear_poc/poc3_kuka2_overpack_seal.py` → 통과.
  - `colcon build --packages-select nuclear_arm_control` → 성공 (`1.75s`).
- **Follow-ups / Caveats**:
  - GPU PC 또는 데스크탑에서 `poc3_kuka2_overpack_seal.py` (`--mass 150`, `--mass 180`) 실행 후 `logs/system_debug.log`와 `logs/collision_error.jsonl` 결과를 회신받아 드라이브 게인·IK 추적 정밀도를 미세 튜닝하고, ROS 2 Action 서버(`overpack_arm_node.py`)로 래핑 예정.

## 2026-12-09 16:22 — `rokey_project_b1_pjt3` (`yongsoo` 브랜치) 수업 가이드 기준 폴더 정리

- **Goal / Background**: 수업 Git 가이드(`GPU-개인PC — Git`) 구조에 맞춰 `rokey_project_b1_pjt3` 내 개인 실습 폴더를 분리하고, 진행 중인 프로젝트 패키지와 로컬/GitHub `yongsoo` 브랜치를 깔끔하게 정리.
- **Responsible Agent(s)**: Antigravity (Gemini) 직접 정리 및 구문·경로 검증.
- **Detailed Changes**:
  - `isaacpjt/M0609/basic/*.py` (16개 파일) → `isaacpjt/basic/yongsoo/`로 이동 (`git mv`).
  - 이동한 `L4~L7` 8개 스크립트(`L4_practice.py`, `L4_robot_joints.py`, `L5_main_loop_quiz.py`, `L5_main_loop_quiz_before.py`, `L6_practice.py`, `L6_task_controller.py`, `L7_gripper_steps.py`, `L7_practice.py`)의 `ROBOT_USD` 상대경로를 `Path(__file__).resolve().parents[2] / "M0609" / "robot" / "m0609_rg2_d455.usd"`로 보정.
  - `src/m0609/yongsoo/.gitkeep` 생성 (`src/basic/yongsoo/.gitkeep` 및 프로젝트 패키지 `src/nuclear_*`, `isaacpjt/nuclear_poc/`, `config/`, `.gitignore` 팀 설정 `#*.usd`는 그대로 유지).
  - 로컬 `main` 브랜치를 `origin/main`과 fast-forward 동기화 (`~/cobot3_ws`는 사용자 요청에 따라 미변경).
- **Trial-and-Error / Troubleshooting (시행착오)**:
  - `isaacpjt/M0609/basic/` 스크립트를 `isaacpjt/basic/yongsoo/`로 이동할 때 기존 `parents[1] / "robot" / ...` 상대경로가 깨지는 문제를 사전 점검으로 확인하고 `parents[2] / "M0609" / "robot" / ...`로 일괄 보정.
- **Verification & Review**:
  - `py_compile`로 이동된 16개 파이썬 파일 전체 구문 검사 통과 및 `ROBOT_USD` 실제 파일 존재 확인.
  - 기존 프로젝트 코드·문서 내 `M0609/basic` 깨진 참조 없음(`grep` 0건) 확인.
- **Follow-ups / Caveats**:
  - 공용 GPU 노트북에서 작업 이어받을 때 `cd ~/rokey_project_b1_pjt3 && git pull origin yongsoo` 실행.

- **2026-12-09 16:33** (`fix(poc3)[pc]`): Isaac Sim 5.1 GPU 테스트에서 `Articulation.get_body_poses()` AttributeError 발생 → `isaacpjt/nuclear_poc/poc3_kuka2_overpack_seal.py`의 플랜지/손목 포즈 조회를 `SingleXFormPrim.get_world_pose()`로 교체 (`py_compile` 통과).
- **2026-12-09 16:40** (`chore(repo)[pc]`): 프로젝트 파일과 이론 수업 파일 완전 분리 — `isaacpjt/nuclear_poc/` → 루트 `nuclear_poc/`로 이동(`ROOT` 경로 `parents[2]`→`parents[1]` 및 `HANDOFF.md`/`README.md` 갱신), `src/m0609/` 제거하여 `isaacpjt/`는 이론 수업 전용으로 정리 (`py_compile` 통과).
- **2026-12-09 16:43** (`chore(repo)[pc]`): 설계 트리(`nuclear_waste_architecture_blueprint.md` 4.1절) 기준 정리 — 루트 `nuclear_poc/` 제거 후 `poc1`/`poc3`/`README.md` → `src/nuclear_arm_control/scripts/`, `poc2` → `src/nuclear_sim_bridge/scripts/`로 이동(`ROOT` `parents[3]` 보정 및 `HANDOFF.md` 갱신, `py_compile` 통과).
- **2026-12-09 16:58** (`docs/config[pc]`): 표면선량률 법령 근거 정정(`2.0 mSv/h`=일반 운반물 법정 한도 기반 보수적 ALARA 차폐 기준, 실제 KORAD `WAC-SIL`/전용운반 드럼 상한=`10.0 mSv/h` 명시 및 분류 고시 제2025-11호와 운반·인수 규정 분리) 및 `C`등급 하한 `0.01→0.0 mSv/h` 보정을 `config/drum_specs.yaml`, `rule_validator.py`, `test_safety_and_rules.py`, `nuclear_waste_architecture_blueprint.md`에 반영.
- **2026-12-09 17:03** (`docs/config[pc]`): 개별 드럼 표면 기준(`2.0 mSv/h`)과 순찰 통로 공간선량률 경보 기준 분리(`zone_dose_alert_msvh: 2.0 → 1.0 mSv/h`) 및 가상 방사능 필드 점선원 정규화 식(`S_i = D_surf * r_min^2`)을 `config/drum_specs.yaml`, `nuclear_waste_architecture_blueprint.md`에 반영 (로컬 전용, GitHub 미푸시).
- **2026-12-09 17:29** (`feat(manager)[pc]`): 방법 2 반영 — 준위 분류(`AprilTag` → `waste_manifest_db` 원안위 고시 제2025-11호 실제 `Cs-137` 농도 `0.1`/`10`/`1.11×10⁶ Bq/g`)와 차폐 격리(선량계 실측 `> 2.0 mSv/h` → `320L` 오버팩) 완전 분리. ROS 인터페이스 무수정(`DrumInspection.apriltag_id` 활용), `config/drum_specs.yaml`, `rule_validator.py`, `manager_node.py`, `test_safety_and_rules.py`, `nuclear_waste_architecture_blueprint.md` 갱신 (로컬 전용, GitHub 미푸시).

## 2026-12-09 18:27 — 순찰로봇 `nuclear_fleet_nav` 1단계 구현 (2D 지도 · Nav2 장애물 회피 · 지게차 양보 · PatrolZone Action 서버)

- **Goal / Background**: 최종 3D 씬 및 타 파트 구현 완료 전에도 개인 PC(CPU)에서 순찰로봇(`Nova Carter`, `/nova_carter`)을 단독 개발·검증하고, 추후 자율주행 지게차(`Forklift B`)와의 멀티로봇 공존(우선 양보·게이트 락) 및 좁은 통로 장애물 회피·차단 우회 고도화 기반을 마련.
- **Responsible Agent(s)**: Antigravity (Gemini) 직접 구현 및 단위 테스트·ROS 2 빌드 검증 (로컬 전용, GitHub 미푸시).
- **Detailed Changes**:
  - `src/nuclear_fleet_nav/` (`ament_python` 패키지 신규 생성):
    - `nuclear_fleet_nav/map_generator.py`: `config/facility_zones.yaml` 기반 정적 2D OccupancyGrid 지도 자동 생성 → `config/maps/facility_2lane.pgm` (`360×260 @ 0.05m/px`) 및 `facility_2lane.yaml` 생성.
    - `nuclear_fleet_nav/patrol_planner.py`: 동측 횡단통로(`[8.8, 0.0]`) 자동 경유 경로 생성, `Forklift B` 우선 양보(`YIELD_GATE_LOCK` / `YIELD_SAME_LANE` / `YIELD_WAYPOINT_OCCUPIED`), 통로 완전 차단 시 동측 횡단통로 우회/스킵 복구(`plan_detour_on_block`), 순찰 통로 공간선량률 경보(`≥ 1.0 mSv/h` `DOSE_SPIKE`) 구현.
    - `nuclear_fleet_nav/patrol_node.py`: `/nova_carter/patrol_zone` (`PatrolZone.action`) 서버 구현. `use_mock_nav=true`(개인 PC 단독 테스트)와 `use_mock_nav=false`(실제 Nav2 `NavigateToPose` + 주행 중 지게차 실시간 양보) 이중 모드 지원.
    - `launch/patrol_nav2.launch.py`: Mock 단독 / Full Nav2 겸용 런치 파일.
    - `test/test_patrol_and_map.py`: 2D 지도 기하·게이트·웨이포인트 검증, 횡단통로 경유, 지게차 양보, 차단 우회·선량 경보 단위 테스트 4건.
  - `config/nav2_patrol.yaml`: ROS 2 Jazzy 설치 플러그인 사전 확인 후 `SmacPlanner2D` + `RotationShimController(DWBLocalPlanner)` + LiDAR 실시간 장애물 회피(`obstacle_layer` + `inflation_radius: 0.60`) + `/nova_carter` 네임스페이스 격리 설정 작성.
- **Trial-and-Error / Troubleshooting (시행착오)**:
  - 작성 전 `/opt/ros/jazzy/lib/`의 실제 설치 플러그인을 점검해 `nav2_mppi_controller`가 미설치 상태임을 사전 확인하고, 기본 설치된 `SmacPlanner2D` + `RotationShimController` + `DWBLocalPlanner` 조합으로 구성해 런타임 플러그인 누락 오류를 예방.
- **Verification & Review**:
  - `python3 -m nuclear_fleet_nav.map_generator` → `config/maps/facility_2lane.pgm/.yaml` 생성 성공.
  - `pytest src/nuclear_fleet_nav/test/test_patrol_and_map.py -v` → `4 passed in 0.08s`.
  - `colcon build --packages-select nuclear_fleet_nav` → 성공 (`0.99s`).
- **Follow-ups / Caveats**:
  - 개인 PC에서 `ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=true use_sim_time:=false` + `ros2 action send_goal /nova_carter/patrol_zone ...`로 즉시 동작 확인 가능.
  - 다음 단계로 GPU PC에서 `Nova Carter` ROS 2 브리지(`/nova_carter/scan`, `/odom`, `/cmd_vel`, `TF`)를 띄워 `use_mock_nav:=false`로 Nav2 실주행·장애물 회피 검증 진행.

- **2026-12-09 18:36** (`feat(nav)[pc]`): GPU PC 단독 Nav2 장애물 회피·지게차 공존 테스트 스크립트 `src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py` 작성(2D 지도와 1:1 일치하는 차폐벽/Bay 격벽 + 부분 장애물/전도 드럼/`--block-clean-lane`/`--with-forklift` 옵션 + `Nova_Carter_ROS.usd` `/nova_carter` 네임스페이스 자동 패치), `map_generator.py` Bay 격벽 반영 및 `config/maps/facility_2lane.pgm/.yaml` 재생성 (`pytest 4/4`, `py_compile` 통과, 로컬 전용).

## 2026-12-09 22:25 — GPU PC(RTX 4070 SUPER) PoC 4 `Nova Carter` + `Nav2` 실주행 디버깅 · 경량화 · 가짜 통신 3종 E2E PASS

- **Goal / Background**: GPU PC에서 Isaac Sim 5.1.0 + ROS 2 Jazzy `Nav2`로 `PoC 4` 감시로봇 자율 순찰을 실주행 검증하고, 발견된 네임스페이스/LiDAR/타임아웃 버그를 수정한 뒤 타 파트 Mock 통신 3종(`YIELD`, `FALLEN_DRUM`, `DOSE_SPIKE`)까지 E2E 통과 검증.
- **Detailed Changes**:
  - `config/nav2_patrol.yaml`: `nav2_bringup`의 `RewrittenYaml(root_key=namespace)` 중복 슬래시 크래시(`/nova_carter//nova_carter/`, exit -6) 해결을 위해 최상단 `/nova_carter/` 접두어 제거; Jazzy `navigation_launch.py` 필수 노드(`smoother_server`, `route_server`, `waypoint_follower`, `collision_monitor`, `docking_server`) 파라미터 추가; `/nova_carter/tf` 내 `odom`/`base_link` 프레임 정합.
  - `src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py`: `Nova_Carter_ROS.usd`의 상위 `ConstantString` 네임스페이스 노드 일괄 패치, 비활성화돼 있던 `front_2d_lidar_render_product` 활성화(`/nova_carter/scan`), 미사용 카메라 그래프 8종·3D LiDAR·후방 2D LiDAR 프루닝(`--with-front-camera` 시 좌측 RGB 1대만 활성), 조감도 초기 카메라(`set_camera_view`), `--with-forklift`/`--forklift-move` 시 `map` 좌표 `/forklift_b/odom` OmniGraph 발행 추가.
  - `src/nuclear_fleet_nav/nuclear_fleet_nav/patrol_node.py`: `/nova_carter/amcl_pose` 기반 `map` 좌표 추적, `nav_timeout_sec=120s`(ROS 시계 기준), Nav2 기동 직후 목표 거절 재시도(`max_goal_reject_retries=5`), 무한 우회 방지(`max_detour_attempts=3`), 베이 정면 관측 정지(`bay_dwell_sec=1.5s`), 상시 반복 순찰(`continuous_patrol`), `SystemDebugLogger`(`logs/system_debug.log` & `collision_error.jsonl`) 연동 추가.
  - `src/nuclear_fleet_nav/launch/patrol_nav2.launch.py` & `config/patrol_rviz.rviz`: `use_rviz:=true` 관제 프리셋(`/nova_carter/tf` 자동 리매핑, 지도·Costmap·LiDAR·경로·AMCL·방사능 히트맵) 및 런치 인자 추가.
  - `src/nuclear_fleet_nav/scripts/mock_patrol_events.py`: 타 팀원 토픽 3종(`/forklift_b/odom`, `/vision/patrol_alert`, `/sim/patrol/dose_msvh`) 독립 검증용 Mock 주입기 작성.
- **Verification & Review**:
  - `colcon build --packages-select nuclear_fleet_nav` 성공, `pytest src/nuclear_fleet_nav/test/test_patrol_and_map.py` `4 passed`.
  - GPU PC 실주행(`poc4_patrol_nav2_sim.py` + `patrol_nav2.launch.py use_rviz:=true` + `mock_patrol_events.py`): `Q1 → Q2` 장애물 회피 주행 중 `YIELD_SAME_LANE:QUARANTINE`(대기 후 자동 재출발) → `FALLEN_DRUM` 수신 → `1.5s` 베이 관측 → `DOSE_SPIKE (1.80 mSv/h)` 발동 → **`Patrol SUCCEEDED in 47.4s (alerts=2)`** 확인 (GPU 부하 17%, VRAM 3.55 GB).
  - **2026-12-09 22:33 (`--block-clean-lane` 완전 차단 우회 E2E PASS)**: `poc4_patrol_nav2_sim.py --headless --block-clean-lane --no-obstacles` (`ROS_DOMAIN_ID=59`, 23.2 FPS)에서 `C → B → A(바리케이드 차단) → Q2` 실행 → `CROSS_AISLE → C → B` 도달 후 `A` 차단 감지(`[LANE_BLOCKED] zone=A` 발행 + `logs/collision_error.jsonl` `PATH_BLOCKED` 기록) → `Detour recovery`로 동측 횡단통로 우회 후 `Q2` 도달 → **`Patrol SUCCEEDED in 308.4s (alerts=1)`** 통과.
  - **2026-12-09 22:37 (`PoC 3` KUKA KR210 #2 150kg / 180kg 오버팩·뚜껑 밀봉 E2E PASS)**: `poc3_kuka2_overpack_seal.py --headless --mass 150` 및 `--mass 180` 실행 완료 — `DOFs=['joint_a1'..'joint_a6']`, `ee=tool0`, `detected_axis=[1.0, 0.0, 0.0]`, 두 하중 모두 **`drum_Z=0.622m` (기대 `0.622m`), `drum_radial_err=0.5mm` (허용 `<35mm`), `lid_Z=1.155m` (기대 `1.155m`), 벽면 충돌 0건**으로 완벽 통과.
  - **2026-12-09 23:08 (`Nav2` 속도·회피 튜닝 & 상시 반복 순찰 `continuous_patrol` E2E PASS)**:
    - `config/nav2_patrol.yaml`: 직진/회전 속도 상향(`max_vel_x: 0.85 → 1.10 m/s`, `max_vel_theta: 1.0 → 1.35 rad/s`), 목표 허용오차(`xy: 0.35m`, `yaw: 0.45rad`), costmap inflation(`0.55/0.60m`, `cost_scaling_factor: 5.0`) 및 `collision_monitor`(`time_before_collision: 0.6s`) 튜닝으로 횡단통로/코너 구간 주행 시간 약 30~35% 단축.
    - `src/nuclear_fleet_nav/nuclear_fleet_nav/patrol_node.py`: `continuous_patrol:=true` 시 `use_sim_time` + 동일 노드 내부 ActionClient 자기호출 멈춤 버그를 전용 워커 스레드(`_continuous_patrol_worker`) 방식으로 수정.
    - 헤드리스 실주행 검증(`poc4_patrol_nav2_sim.py --headless` 장애물 활성 + `patrol_nav2.launch.py continuous_patrol:=true`): 수동 명령 없이 **Loop #1 `A → B → C → Q2 → Q1` 전 11개 웨이포인트 장애물 회피 완주(`Patrol SUCCEEDED in 259.3s, alerts=0`, 22.8 FPS) → 5초 후 Loop #2 자동 시작**까지 통과.
  - **상용 산업안전(ISO 3691-4 / IEC 61508 / ALARA) 7대 기능 구현 & 실시간 Isaac Sim + Nav2 E2E PASS**:
    - 신규 안전 엔진 `src/nuclear_fleet_nav/nuclear_fleet_nav/patrol_safety.py` 및 유닛 테스트 `src/nuclear_fleet_nav/test/test_patrol_safety.py` 추가 (`pytest 11/11 PASS`).
    - **#1 ISO 3691-4 2단계 전방 방호구역**: `config/nav2_patrol.yaml`의 `collision_monitor`에 전방 정지 구역(`PolygonStop`: `0.40~0.62m`, `polygon_stop`) + 50% 감속 경고구역(`PolygonSlowdown`: `0.62~1.25m`, `polygon_slowdown`) 추가 및 `config/patrol_rviz.rviz` 빨강/노랑 폴리곤 시각화 연결. (1차 E2E에서 차체 자체 반사 간섭을 잡아내어 전방 범퍼 기준 규격으로 교정)
    - **#2 Latching 소프트웨어 E-Stop & 리셋**: `/nova_carter/estop` (`Bool`), `/nova_carter/reset_estop` (`Trigger`), 선택적 `/manager/facility_state` 인터록 연동.
    - **#3 Fail-Safe Watchdogs**: 2D LiDAR(`/nova_carter/scan` 3.0s 타임아웃), AMCL 주행 중 타임아웃(10.0s) 및 공분산(`> 1.5 m^2`) 감시, `/forklift_b/odom` 4.0s stale 정리 (미연결 시 오탐 방지).
    - **#4 실시간 ALARA 방사선 방호**: 이동 중 실시간 `>= 1.0 mSv/h` `DOSE_SPIKE` 경보, `>= 2.0 mSv/h` `HIGH_DOSE_RETREAT` 즉시 취소·안전지대`(1.2, -2.5)` 비상 후퇴, 누적 피폭선량(`cumulative_msv`) 적분, `QUARANTINE → CLEAN` 횡단 시 `CROSS_AISLE_MID` `3.0s` 의무 바퀴 오염 검사(`DECON`), `logs/patrol_audit.jsonl` 규제 감사 로그 자동 기록.
    - **#5 KUKA 작업셀 Keepout 구역**: `X < 0.35m` 진입 차단 및 위반 시 즉시 `KEEPOUT_VIOLATION` 정지.
    - **#6 구역별 동적 속도 제한**: `/nova_carter/speed_limit` (`0.45 m/s` 코너·게이트·베이 진입·고선량 vs `1.10 m/s` 직선 통로).
    - **#7 1Hz 안전 상태 브로드캐스트 & 저배터리 자동 복귀**: `/nova_carter/safety_status` (JSON), `/nova_carter/battery_pct` (`<= 20%` `LOW_BATTERY` 자동 `HOME_SAFE` 귀환).
    - `mock_patrol_events.py`에 `--estop`, `--reset-estop`, `--battery` 옵션 추가.
    - **실시간 Isaac Sim 5.1 + Nav2 E2E 검증 (`ROS_DOMAIN_ID=59`) 전체 PASS**:
      - Test A (Latching E-Stop): 주행 중 `--estop` → `4.37s` 즉시 `ABORTED (ESTOP:TOPIC_/nova_carter/estop)` → 후속 Goal `Rejected` → `--reset-estop` 후 `IDLE` 복귀.
      - Test B (3.0s Decon + 고선량 비상 후퇴): `CROSS_AISLE_MID`에서 `DECON_COMPLETE (dwell=3.0s)` 확인 → 청정 통로 진입 중 `2.60 mSv/h` 인가 → `HIGH_DOSE_RETREAT` 발동 → `HOME_SAFE (1.45, -2.54)` 무충돌 귀환(`SAFE_RETREAT_END ok=True`, `cumulative_msv=0.005422 mSv`).
      - Test C (저배터리 RTB): `Q2` 주행 중 `--battery 15.0` 인가 → `LOW_BATTERY` 발동 → `HOME_SAFE (1.48, -2.44)` 자동 복귀(`SAFE_RETREAT_END ok=True`, `35.1s`).
  - **중앙 관제 오케스트레이터·전사 안전 엔진·실시간 SCADA 웹 대시보드 (`nuclear_manager`) 구현 및 통합 E2E PASS**:
    - 신규 모듈: `facility_safety.py` (전사 안전 상태머신 `NORMAL/WARNING/INTERLOCK_HOLD/EMERGENCY_STOP`, 자동 차폐 게이트 Zone Lock 추적, 구역별 누적 선량 적분, 심각 경보·충돌 `>=50N`·과적 `>180kg` 자동 E-Stop 격상), `dashboard_server.py` (외부 CDN 없는 오프라인 산업용 SCADA 웹 UI, `http://localhost:8090`, 실시간 2D 시설 맵 + Nova Carter/Forklift 텔레메트리 + 원클릭 E-Stop/리셋/순찰 출동/데모 드럼 투입), `mock_facility_servers.py` (KUKA #1/#2·Forklift B 계약 규격 Mock Action 서버), `launch/manager.launch.py`.
    - `manager_node.py` 확장: 기존 `/manager/evaluate_drum`, `/manager/query_slot`, `/manager/facility_state` 100% 유지 + `/vision/drum_inspection` 수신 시 KUKA #1 → (FAIL 시) KUKA #2 → Forklift B 자동 오케스트레이션 + `/manager/emergency_stop`, `/manager/reset_all`, `/manager/dispatch_patrol`, `/manager/status_json` 추가.
    - **유닛 테스트 (`pytest`)**: `nuclear_manager` + `nuclear_fleet_nav` 통합 **25 / 25 PASS** (`1.30s`).
    - **실시간 E2E 검증 (`ROS_DOMAIN_ID=59`) 전체 PASS**:
      - Suite 1 (4로봇 파이프라인 + SCADA HTTP API): 정상 A 4드럼 2×2 배치 이송(`Bay A[0]`) + 누출 FAIL 드럼 오버팩·격리 이송(`Bay Q1[0]`, `ALARA_saved=0.72mSv`) + 195kg 과적 자동 `EMERGENCY_STOP` → `/api/reset` `NORMAL` 복구 PASS.
      - Suite 2 (Isaac Sim 5.1 + Nav2 Nova Carter + `nuclear_manager` 실시간 통합): 웹 대시보드(`/api/patrol`) 출동 → 주행 중 속도제한 자동 전환(`0.45→1.10 m/s`) → 대시보드 `/api/estop` 클릭 시 관제·순찰로봇 동시 정지(`ESTOP`) → `/api/reset` 동시 해제(`IDLE`) → 재출동 `Q1` 완주(`5.8s`, `PATROL_SUCCEEDED`) PASS.
  - **관제·안전 SCADA 실무 보완 7대 항목 구현 & 실시간 통합 E2E PASS (`pytest 29/29`)**:
    - **#1 비전 중복 드럼 ID 차단(`processed_drum_ids`)**: 10회 연속 발행된 동일 `DRUM_DUP_01` → 1회만 처리 확인.
    - **#2 ISO 10218-2 도크 인터록 실연결**: `/forklift_b/odom` 기반 `clean_pallet_dock_A/B/C`·`overpack_pallet_dock` 실시간 점유 추적 및 KUKA #1/#2 배차 전 `can_kuka_move()` 대기 적용(실제 `facility_zones.yaml` 도크 좌표 연동).
    - **#3 Pre-Reset 위험 해소 재검증 & 조작자 감사 로그**: `195kg` 과적·Keepout·`>=2.0 mSv/h` 고선량 잔존 시 리셋 거부 + 대시보드 2단계 확인 + `logs/operator_audit.jsonl` 불변 기록.
    - **#4 순찰로봇 통신 두절 감시(`COMM_LOST`)**: `/nova_carter/safety_status` 5초 무응답 시 `COMM_LOST` 및 `WARNING` 경보.
    - **#5 작업 실패 시 슬롯 롤백(`rollback_slot`)**: Action 실패·E-Stop 취소 시 예약 슬롯/버퍼 자동 해제 + `INTERLOCK_HOLD`.
    - **#6 ISA-18.2 알람 폭주 억제**: 5초 내 동일 경보 병합(`count` 표시, 5회 과적 경보 → 1건 `×5` 확인).
    - **#7 시설 상태 영속성 스냅샷(`logs/facility_state_snapshot.json`)**: `restore_state:=true` 재기동 시 Bay A/Q1 점유 상태 자동 복원 확인 (`Suite 2` Isaac Sim 5.1 + Nav2 통합 `PATROL_SUCCEEDED` `9s` PASS).


---

## [종합 정리] 트러블슈팅 · 기술 최적화 · 미채택/아카이빙 이력 (2026-12-09 ~ 12-10)

### 1. 주요 시행착오 & 트러블슈팅 (Root Cause → 해결)
1. **Isaac Sim 실행 멈춤 & `libcuda.so.1` 누락 (`NVK AD104`)**
   - 원인: 기본 오픈소스 드라이버(`nouveau`) 로드로 CUDA/Vulkan GPU 가속 비활성화.
   - 해결: `nvidia-driver-580-open` 설치 + Wayland 비활성화(`Xorg`) + Secure Boot MOK 등록 및 재부팅으로 RTX 4070 SUPER 가속 정상화.
2. **비대화형 셸 Isaac Sim ROS 2 브리지 로드 실패 (`Could not find node type interface`)**
   - 원인: `isaacsim/python.sh`(Python 3.11)에 `ROS_DISTRO=jazzy`·`LD_LIBRARY_PATH=.../jazzy/lib` 누락 및 시스템 ROS 2 Python 3.12 `PYTHONPATH` 충돌.
   - 해결: `env -u PYTHONPATH` 격리 및 `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `LD_LIBRARY_PATH` 명시 주입.
3. **다운로드 폴더 `isaac-sim-standalone` 삭제 후 자동 재생성**
   - 원인: 백그라운드 `nautilus`(PID 8183)가 zip 압축 해제를 반복 재시도.
   - 해결: `nautilus -q` 종료 후 잔여 디렉터리 삭제.
4. **Nav2 `component_container_isolated` 즉시 크래시 (`exit code -6`, `/nova_carter//nova_carter/`)**
   - 원인: Jazzy `RewrittenYaml(root_key="nova_carter")`와 `nav2_patrol.yaml` 최상위 네임스페이스 중복 + Jazzy 필수 라이프사이클 노드(`smoother_server`, `route_server`, `collision_monitor`, `docking_server`) 누락.
   - 해결: 최상위 네임스페이스 중복 제거 + 10개 라이프사이클 노드 전체 구성 + `/nova_carter/tf` 내 `odom → base_link → front_2d_lidar` TF 트리 연결.
5. **Nova Carter OmniGraph 네임스페이스 미반영 & `/scan` 무출력**
   - 원인: 상위 `omni.graph.nodes.ConstantString`이 `inputs:nodeNamespace`를 덮어쓰고, `front_2d_lidar_render_product`가 기본 `False`.
   - 해결: `configure_carter_ros2_namespace()`에서 `ConstantString.inputs:value` 패치 + 2D LiDAR 활성화(`topicName="scan"`, Best Effort).
6. **ISO 3691-4 `PolygonStop` 추가 직후 스폰 지점 영구 정지**
   - 원인: `collision_monitor`의 `scan` 소스에 `min_range` 필터가 없어 후방 포함 `PolygonStop([-0.45..0.52])`이 차체 자체 LiDAR 반사를 장애물로 오인.
   - 해결: 전방 범퍼 기준 2단계 방호구역(`PolygonStop: 0.40~0.62m`, `PolygonSlowdown: 0.62~1.25m`)으로 교정 → 오정지 0건.
7. **`use_sim_time:=true` 환경에서 `continuous_patrol` 교착 & AMCL 정지 중 타임아웃 오탐 위험**
   - 원인: 내부 `create_timer` + 자기 자신 `ActionClient` 콜백 경합 / AMCL은 `update_min_d(0.15m)` 이동 시에만 발행.
   - 해결: Wall-clock 데몬 스레드 직접 실행 전환 + `/nova_carter/odom` 이동 시에만 AMCL 타임아웃(10s) 감시(LiDAR 3s 및 AMCL 공분산 `> 1.5 m^2`은 상시 감시).
8. **자동화 테스트 `pkill -f` 자폭(exit 137) & Mock ROS 2 단발 메시지 유실**
   - 원인: `pkill -f`가 테스트 셸 커맨드라인과 자기 매칭 / DDS 디스커버리 전 `publish()` 유실.
   - 해결: 명시적 PID + `trap cleanup EXIT`, `ROS_DOMAIN_ID=59` 격리, `mock_patrol_events.py`에 `wait_for_subscriber()` 추가.
9. **`colcon build` 버전 변경(`0.1.0 → 0.2.0`) 후 `ros2 run` 실패 (`StopIteration`)**
   - 원인: 기존 `build/`·`install/`에 구버전 `egg-info` 잔존.
   - 해결: `build/nuclear_manager`, `install/nuclear_manager` 클린 삭제 후 재빌드.
10. **SCADA 실무 통합 맹점 (비전 10~30Hz 중복 드럼 예약, 위험 미해소 리셋, 알람 폭주)**
    - 해결: `processed_drum_ids` Idempotency 가드, Pre-Reset 위험 재검증, ISA-18.2 5초 알람 병합(`×N`), ISO 10218-2 도크 인터록, 실패 시 슬롯 롤백, `COMM_LOST` 감시, 스냅샷 영속성 7종 반영.

### 2. 기술 전환 및 최적화 사례 (Before → After)
| 영역 | Before | After | 효과 |
|---|---|---|---|
| **센서 렌더링** | 3D LiDAR + 스테레오/어안 카메라 8종 전부 활성 | `prune_unused_carter_sensors()`로 전방 2D LiDAR 1종만 유지 | **FPS <15 → 22.8 FPS**, **GPU 17% · VRAM 3.55 GB** |
| **안전 방호구역** | `FootprintApproach` 단일 감시 | **ISO 3691-4 전방 2단계**(`PolygonStop` + `PolygonSlowdown` + RViz2 시각화) | 산업용 안전 스캐너 규격 구현, 차체 오탐 0건 |
| **속도 제어** | 전 구간 단일 속도 | 직선 `1.10 m/s` ↔ 코너·게이트·베이·고선량 `0.45 m/s` (`/nova_carter/speed_limit`) | 순찰 효율 + 위험 구간 감속 동시 확보 |
| **방사선 방호(ALARA)** | 웨이포인트 도착 시 1회 확인 | 실시간 `>=1.0` 경보 / `>=2.0 mSv/h` 비상 후퇴 / 누적 `mSv` / 3초 `DECON` | 원전 ALARA 절차 구현, GPU 추가 부하 **0%** |
| **연속 순찰** | `create_timer` + 내부 `ActionClient` | Wall-clock 데몬 스레드 직접 실행 | `use_sim_time:=true` 무한 순찰 안정화 |
| **SCADA 웹 UI** | 외부 프레임워크/CDN 의존 고려 | Python 내장 `ThreadingHTTPServer` + 오프라인 HTML5 Canvas | **추가 설치 0개**, 폐쇄망 100% 동작 |
| **다중 로봇 인터록** | `SafetyGuard` 정적 유닛 로직만 존재 | `/forklift_b/odom` 기반 게이트 Zone Lock + ISO 10218-2 도크 인터록 + 슬롯 롤백 | 충돌·유령 슬롯 원천 차단 |
| **테스트 격리** | 수동 터미널 반복 실행 | `ROS_DOMAIN_ID=59` 격리 + CPU 유닛(29개) + 헤드리스 E2E 자동화 | 2분 내 전체 회귀 검증, GUI 세션 무간섭 |

### 3. 시도했으나 미채택 · 아카이빙한 접근 (Tried & Discarded / Archived)
| 항목 | 시도 내용 | 미채택 / 이관 사유 | 대안 · 보관 위치 |
|---|---|---|---|
| **Forklift B (`PoC 5`)** | Ackermann Nav2 + `forklift_planner.py`(745kg `0.5m/s`, 게이트 Lock, 3초 제염) + `poc5` 시뮬 검증(유닛 4/4 PASS) | 팀 내 역할 분담 정리(순찰 + 중앙 관제 집중) | 개인 레포(`dduter/Git`, `91bc225`) 아카이빙 후 팀 브랜치 제거 |
| **KUKA #2 (`nuclear_arm_control` / `PoC 1, 3`)** | PhysX DLS IK + 19-WP 무충격 안착(150/180kg, `radial_err=0.5mm`, 충돌 0건) | 타 팀원(팀원 3) 전담 이관 | 개인 레포(`dduter/Git`, `f776ce3`)에 `src/nuclear_arm_control` + USD 아카이빙 후 팀 브랜치 제거 |
| **Nova Carter 3D LiDAR + 카메라 8종 유지** | USD 기본 센서 전체 활성 유지 | GPU/VRAM 과부하(<20 FPS), 2D Nav2에 불필요 | 2D LiDAR 1종만 유지, 나머지 프루닝 |
| **전방+후방 통합 `PolygonStop([-0.45..0.52])`** | 차체 둘레 전체 정지 폴리곤 | 차체 자체 LiDAR 반사로 영구 정지 | 전방 범퍼 기준 2단계(`0.40~0.62m` / `0.62~1.25m`)로 교체 |
| **공용 2D 맵(`facility_2lane.pgm`)에 Keepout 마스킹** | 정적 지도의 `X<0.35m` 직접 장애물 칠하기 | Forklift B 공용 지도·도크 경로 및 기존 테스트 침해 | 순찰로봇 소프트웨어 Keepout + 관제 감시로 분리 |
| **ROS 2 `create_timer` 내부 자기호출** | 타이머에서 자기 ActionServer 호출 | `use_sim_time:=true`에서 교착 | Wall-clock 스레드 직접 호출로 교체 |
| **전도 드럼(`fallen_drum`) & 극저준위(`Grade C`) 실운영** | 초기 설계 기반 구현 | 팀 스코프 축소 합의 | 코드·호환성 유지하되 관제 기본 순찰 경로(`['A','B','Q2','Q1']`)에서 제외 |

### 4. 핵심 성과 지표 요약
- **테스트**: CPU 유닛 테스트 **29 / 29 PASS** (`1.22s`) + Isaac Sim 5.1/Nav2 실시간 헤드리스 E2E 전 시나리오 PASS
- **성능**: RTX 4070 SUPER 기준 **GPU 17% · VRAM 3.55 GB · 22.8 FPS**, 산업안전·중앙관제·SCADA 추가 GPU 부하 **0%**
- **통합 대비**: `config/ros_contract.yaml` **14 / 14 인터페이스 100% 연결** + `mock_facility_servers` 독립 시연 완비

---

## 2026-12-10 08:25 — 개인 PC 정밀 코드 점검 및 팀원 통합 전 버그·계약 보정

- **Goal / Background**: 데스크탑 GPU 작업분(`9eef05f`) 풀 후 줄 단위 정밀 리뷰 및 타 팀원 공유 규격 대조 결과 발견된 런타임 버그·통합 충돌 요소 사전 제거.
- **Detailed Changes**:
  - `src/nuclear_fleet_nav/nuclear_fleet_nav/carter_usd_setup.py` 신규 분리 + `poc4_patrol_nav2_sim.py` 리팩터링: 팀원 1 씬 스크립트에서 `prune_unused_carter_sensors()` / `configure_carter_ros2_namespace()` 임포트 시 `SimulationApp` 중복 실행 크래시 방지.
  - `patrol_safety.py` / `patrol_node.py`: `HIGH_DOSE_RETREAT` 완료 후 `RETREAT_HOLD` 래치(`is_motion_blocked()`)로 `continuous_patrol` 고선량 구역 재진입 차단(명시적 `/nova_carter/reset_estop` 시 해제, 후퇴 주행 자체는 `allow_retreat_motion=True`로 허용) + 지게차 양보 20초 타임아웃 시 무한 대기 대신 우회(`plan_detour_on_block`) 분기로 정상 진입하도록 수정.
  - `dashboard_server.py`: `escHtml()` 적용해 `<` 기호(`X < 0.35m` 등) 포함 경보 렌더링 깨짐/XSS 방지.
  - `facility_safety.py` / `manager_node.py`: 4드럼 배치 이송 실패 시 `rollback_slot`이 `batch_drum_ids` 4개 전원을 `processed_drum_ids`에서 해제하도록 보정.
  - `config/ros_contract.yaml`: GPU 실주행 검증된 `/nova_carter/tf` + `odom`/`base_link`/`front_2d_lidar` 및 신규 토픽·서비스 규격으로 동기화.
  - 회귀 테스트 2건 추가 (`test_carter_usd_setup_helper_is_import_safe`, `test_four_drum_batch_rollback_clears_all_batch_drum_ids`) 및 고선량 후퇴 래치 검증 강화.
- **2026-12-10 09:38** (`feat(dashboard)[pc]`): SCADA 웹 대시보드(`dashboard_server.py`) 전 영역 사람 친화적 한국어 문구·상태 번역 적용 + 선택형 저부하 순찰 전방 카메라 뷰어(`manager_node.py` 최대 5 FPS `480px` JPEG 릴레이 `/api/camera.jpg`, 미수신 시 0% 부하 `204 No Content`) 추가 및 테스트·빌드 검증 완료.
- **2026-12-10 10:02** (`feat(dashboard)[pc]`): SCADA 대시보드 12컬럼 드래그앤드롭 카드 순서 변경 + 우하단(`◢`) 자유 가로·세로 크기 조절 + `↔ 너비` 원클릭 전환 + `localStorage` 자동 저장 및 `📐 화면 초기화` 기능 추가 (`pytest 31/31`, `colcon build` 통과).
- **2026-12-10 10:09** (`feat(dashboard)[pc]`): SCADA 웹 대시보드 초기 출입 인증 화면(`POST /api/login`) 추가 — 인가 담당자 5인(`10051 김용수`, `10217 고민진`, `10087 송현석`, `10124 최원준`, `10164 남현진`) 사번+이름 일치 시 입장 및 모든 조작의 감사 로그(`operator_audit.jsonl`) `operator_id` 자동 연동.
- **2026-12-10 10:15** (`feat(dashboard)[pc]`): 산업용 원자력 주제어실 HMI(IEC 62241/NUREG-0700 Dull-Screen) 전면 고도화 — 무채색 다크 기본+라이트+색각보조(Okabe-Ito 고대비·테두리/텍스트 구분) 3모드, 이모지 0건 제거, 공식명칭(`방사성폐기물 인수·저장시설 통합 감시제어시스템 (RWMS-HMI)`), 실무 용어+연한 한글 보조설명, 상단 실시간 안전경보 팝업/하단 이력 분리, 중복 버튼 단일화(드롭다운+실행 1버튼).
- **2026-12-10 10:30** (`feat(hmi/archive)[pc]`): 제어시스템 2차 고도화 및 실연동 아카이빙 구현 — ① 시설 평면도 내비게이션형 로봇 진행 방향·시야각(FOV) 콘 시각화(`robots.yaws_rad` 쿼터니언/변위 실연동), ② 순찰 카메라 3단계 화질 선택(`low 240p` / `medium 480p` / `high 800p`, `POST /api/camera_quality`), ③ 비상·경보 시 실제 JPEG 스냅샷(`logs/snapshots/*.jpg`, 카메라 미수신 시 PIL 텔레메트리+평면도 JPEG 자동 생성) 및 `logs/incident_records.jsonl` 영구 저장 + HMI 스냅샷·이력 뷰어 모달(`/api/incidents`, `/api/snapshot/<file>`), ④ 공식 명칭 `방사성폐기물 인수·저장시설 제어시스템`·테마명(`다크 모드`/`라이트 모드`/`고대비 모드`)·사번 입력 힌트 제거(`숫자 5자리 사번 입력`)·`로그아웃` 우측 끝 이동·`[정상]` 등 대괄호 접두어 제거 및 자연어 명사형 종결·내장 `기능 안내` 모달 추가 (`colcon build` + `pytest 33/33 PASS`).
- **2026-12-10 10:33** (`chore(decon)[pc]`): 씬 담당자 제염 구역 재정의(로봇암 구역 확장 + 배수시설 위 노즐 분사 제염 구상)에 따라 순찰로봇 횡단통로 바퀴 제염 3초 정지(`quarantine_decon_checkpoint_sec: 0.0`) 및 대시보드 지도 `제염점검 3초` 표시를 확정 시까지 임시 제외(설정값으로 재활성화 가능 구조 유지).
- **2026-12-10 10:42** (`feat(hmi/rbac/aisle)[pc]`): 현업 원자력 주제어실(NUREG-0700 / Two-Person Rule / RBAC) 기준 6종 보강 — ① 첨부 기준 2×3(50:50) 고정 레이아웃 전환(드래그/리사이즈/배치 초기화 제거), ② `모의 투입`을 헤더 `시연·시험 도구` 모달로 실운전 화면과 분리, ③ 4단계 권한 분리(팀원 5인 `총괄 제어자` + `20001 김안전` 안전관리자 + `30001 박운전` 운전원 + `40001 최감시` 감시자) 및 `비상정지 해제` 2인 교차 승인(`#resetModal` + 백엔드 `403` 강제 + `operator_audit.jsonl` `approver_id` 기록), ④ `patrol_planner.py` 통로 단위 배타 잠금(`YIELD_AISLE_LOCK`), ⑤ `≥2.0 mSv/h` 이상선원·차폐손상 의심 철수 문구 정합화, ⑥ 설비 현황 영문(`Waiting for inspection`/`Standby`) 한국어화 및 지도 라벨 겹침 해소 (`colcon build` + `pytest 33/33 PASS`).
- **2026-12-10 10:59** (`feat(decon)[pc]`): 격리 제염실 신규 패키지 `src/nuclear_decon_arm` 구현 — ① `decon_engine.py`: 200L 드럼 외벽 32셀(`8방위×4높이`) 3D 노즐 Ray/Cone 커버리지 물리 엔진(KORAD `≤ 4.0 Bq/cm²` 판정, 4단 스텝 래스터 스캔으로 상·하단 사각지대 제거, 탱크1 약품→탱크2 상단→하단 린스→건조→재측정→`DECON_PASS`/`DECON_FAIL_OVERPACK` 분기), ② `decon_node.py`: `/decon_arm/status_json`·`/decon_arm/start_decon`·`/decon_arm/abort_decon` + E-Stop 즉시 밸브 차단, ③ `scripts/poc6_decon_arm_sim.py`: GPU PC에서 퀄리티·FPS를 직접 비교 전환할 수 있는 `--spray-mode fluid | particles | cone` 3모드(공식 PhysX GPU Fluid Isosurface / GPU PointInstancer 풀 재활용 / 초경량 Cone) + 32개 오염 패치 실시간 제거 시각화 (`colcon build` + `pytest 38/38 PASS`).
- **2026-12-10 12:08** (`feat(arch/sync)[pc]`): 최종 확정 `22m×16m` 완전 격리형 설계 보완사항 코드 일괄 반영 — ① `config/drum_specs.yaml`·`config/ros_contract.yaml`: `drum_contaminated`·LRS 배수조 수위 인터록(`80%/90%`)·컨베이어 전도(`>10°`)·320L 1:1 자동 공급 터널·5로봇(`/decon_arm/*`, `/facility/gate/cmd`) 규격 동기화, ② `nuclear_decon_arm`: LRS 자동 배수/90% 차단 인터록 및 북·동 유리 셔터 에어락(분사 중 잠금·동시 개방 차단) 추가, ③ `nuclear_manager`: `rule_validator.py` 3갈래 분기(`DECON_REQUIRED` vs 파손·고선량 우회 `FAIL`), `facility_safety.py`/`manager_node.py` 자동 차폐문 명령(`/facility/gate/cmd`)·드럼 기울기 전도 인터록(`DRUM_TIPPED`)·5번째 로봇(`decon_arm`) 텔레메트리 및 HMI 연동 (`colcon build` 3개 패키지 + `pytest 40/40 PASS`; `facility_zones.yaml` 좌표는 최종 22m×16m USD 수령 시 전환 예정).
- **2026-12-10 13:26** (`feat(decon-ur10)[pc]`): 제염 로봇팔 `UR10` 확정 고도화 — `decon_engine.py`를 36셀(측면 32셀 + 상단 뚜껑 4셀 45° 경사 분사), 롤러 턴테이블 `LOADING`(북쪽 셔터)→`CHEM_SPRAY`→`RINSE_SPRAY`→`AIR_DRY`→`VERIFY`(프로브 스캔)→지능형 1회 국소 집중 재분사(`SPOT_RESPRAY`)→90° `UNLOADING`(동쪽 출하 도크) 전체 8단계 FSM으로 확장; `poc6_decon_arm_sim.py`에 Isaac Sim 5.1 공식 내장 `UR10` 6축 해석적 IK·슬라이딩 유리 셔터 애니메이션·36개 오염 패치 연동 (`colcon build` + `pytest 40/40 PASS`).
- **2026-12-10 13:38** (`feat(manager/hmi)[pc]`): 제염 완료 자동 후속배차(`DECON_PASS`→청정 저장고 / `DECON_FAIL_OVERPACK`→로봇팔 #2 320L 오버팩, 5Hz 중복 차단 Idempotency 포함), 병목 방지 상류 역압 인터록(`backpressure_hold` → `FacilityState.intake_interlock_active` 및 HMI 표시), YAML 기반 동적 평면도(`facility_layout`) + 신규 완전 격리 구도(밀폐 제염부스·320L 재포장·중앙 단일 차폐문·전면 가로 차폐벽+격리문 실시간 개폐) 대시보드 반영 (`colcon build` 3개 패키지 + `pytest 41/41 PASS`, `origin/yongsoo` 푸시).

---

## 2026-12-10 14:20 ~ 16:28 — 공동 GPU PC (`IsaacSim12`, RTX 5080 Laptop GPU) 실검증 · PhysX GPU 패치 · 브랜치 정리

- **Goal / Background**: 공동 GPU PC(`IsaacSim12`)에서 `yongsoo` 브랜치 프로젝트 패키지(`nuclear_decon_arm`, `nuclear_manager`, `nuclear_fleet_nav`)의 실환경 GPU 시뮬레이션·빌드·통합 테스트를 수행하고, 팀 레포 `yongsoo` 브랜치에서 실습 파일을 분리하여 순수 프로젝트 코드만 유지.
- **Detailed Changes**:
  - **`src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py` PhysX GPU 파티클/유체 핵심 버그 2건 수정**:
    1. `PhysXSprayPool._setup()`에서 `_bind_material(stage.GetPrimAtPath(ps_path), stage.GetPrimAtPath(pmat_path))`가 `UsdShade.Material` 대신 `Usd.Prim`을 전달해 `fluid`·`particles` 초기화가 실패하고 `cone` 모드로만 떨어지던 버그 → `UsdShade.Material(...)` 래핑으로 수정.
    2. Isaac Sim 5.1 기본 CPU PhysX 환경에서 `Particles feature is only supported on GPU` 오류로 GPU 파티클/유체가 동작하지 않던 문제 → `args.spray_mode in ("fluid", "particles")` 시 `world.get_physics_context().enable_gpu_dynamics(True)` 및 `set_broadphase_type("GPU")` 명시 활성화 추가.
  - **GPU PC (`RTX 5080 Laptop GPU`) `PoC 6` 실검증 결과 (전체 PASS, 폴백 0건)**:
    - **구버전(32셀, `e7e702d` + 패치) `particles` 실검증**: `loose` → `DECON_PASS` (`32/32`, `max=3.49 Bq/cm²`, `effluent=2.89 L`, `39.4 FPS`) / `fixed` → `DECON_FAIL_OVERPACK` (`28/32`, `max=9.85 Bq/cm²`, `36.7 FPS`).
    - **최신 `UR10` 36셀 버전(`6450175` + 패치) 3시나리오 실검증**:
      - `--spray-mode fluid --scenario loose`: **`DECON_PASS` | `36/36` | `spot_resprays=0` | `max=2.80 Bq/cm²` | `57.7 FPS`**
      - `--spray-mode particles --scenario spot`: **`DECON_PASS` | `36/36` | `spot_resprays=1` | `max=2.80 Bq/cm²` | `34.3 FPS`**
      - `--spray-mode particles --scenario fixed`: **`DECON_FAIL_OVERPACK` | `32/36` | `spot_resprays=1` | `max=8.95 Bq/cm²` | `34.2 FPS`**
  - **빌드 & 통합 테스트 (`IsaacSim12`, `ROS_DOMAIN_ID=59` 격리)**:
    - `colcon build --packages-select nuclear_interfaces nuclear_decon_arm nuclear_fleet_nav nuclear_manager` 4개 패키지 빌드 통과 (`5.85s`).
    - `pytest` 전체 **40 passed, 1 skipped** (`1.08s`, `PIL` 미설치로 폴백 JPEG 테스트 1건 skip).
    - `nuclear_manager` (`manager.launch.py`, 포트 `18090`) + `mock_facility_servers` 기동 및 `/api/status` (`safety_state: NORMAL`, `patrol_comm_ok: True`, `nodes_active: 4`) 정상 확인.
  - **브랜치 분리 및 실습 파일 정리 (로컬 `songhs-arm` 워크트리 무간섭)**:
    - 실습 파일 총 34개(`L0~L11` 파이썬 코드 23개 + `pick_place_color.py` 1개 + 캡처 사진 2장 + 녹화 비디오 8개) → 팀 레포 `yongsoo-practice` 브랜치(`3a31b2e`)로 아카이빙 확인.
    - `yongsoo` 브랜치(`4e51c01`)에서 실습 전용 폴더(`isaacpjt/`, `src/basic/`, 85개 파일) 제거 → 프로젝트 패키지·설정·문서만 유지 (`pytest 40 passed, 1 skipped` 검증 후 푸시).
- **오늘의 주요 시행착오 & 트러블슈팅 (`IsaacSim12`)**:
  1. **`poc6_decon_arm_sim.py`에서 `fluid`·`particles`만 실패하고 `cone`만 동작**:
     - 원인: `PBDMaterial` 바인딩 시 `Usd.Prim` 직접 전달 타입 오류 + `enable_gpu_dynamics(True)`/`set_broadphase_type("GPU")` 미설정(`Particles feature is only supported on GPU`).
     - 해결: `UsdShade.Material` 래핑 및 GPU Dynamics 활성화 패치 후 3모드 모두 정상 초기화·실행 확인.
  2. **공유 PC 로컬 `songhs-arm` 브랜치 위에서 `src/`만 당겼을 때 `pytest` 1건 실패 (`3.0 != 0.0`)**:
     - 원인: `src/`만 최신화하고 `config/drum_specs.yaml` 등 `config/` 5개 파일을 구버전(`quarantine_decon_checkpoint_sec: 3.0`)으로 남겨둠.
     - 해결: `config/` 5개 파일 동기화 후 즉시 `pytest` 통과.
  3. **`IsaacSim12`에서 `patrol_nav2.launch.py` / `patrol_node` 기동 실패**:
     - 원인: 해당 GPU PC에 `ros-jazzy-navigation2`·`ros-jazzy-nav2-bringup`(`nav2_msgs`) 패키지 미설치 (`PackageNotFoundError: nav2_bringup`, `ModuleNotFoundError: nav2_msgs`).
     - 해결: 순찰 실연동 전 `sudo apt update && sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup` 설치 필요 사항을 인수인계 문서에 명시.
  4. **공유 PC에서 개인 레포(`dduter/Git`) 푸시 `403` 거부**:
     - 원인: `~/.git-credentials`에 팀원 계정(`SongHS-dev`) 자격증명이 저장되어 있음.
     - 해결: 팀 레포의 별도 브랜치(`yongsoo-practice`)에 실습 파일 34개를 안전 보관하고 `yongsoo` 브랜치를 프로젝트 전용으로 정리.
  5. **Nav2 실연동 시 RViz2 `global costmap: no map received` 발생 (`16:36`~`16:59`, `570b454`)**:
     - 원인: `map_server`(`/nova_carter/map`), `amcl`, `planner_server`, `global_costmap`은 모두 `active`였고 `/nova_carter/tf`·`/nova_carter/scan`도 발행 중이었으나, `Nova_Carter_ROS.usd` 자체에 `/clock` 퍼블리셔가 없어 `/clock`이 `Publisher count: 0` 상태였음. 이로 인해 `use_sim_time:=true` 환경에서 `global_costmap`의 `update_frequency`/`publish_frequency` 타이머가 실행되지 않아 `/nova_carter/global_costmap/costmap`이 발행되지 않음.
     - 해결: `src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py`에 `setup_sim_clock_graph("/World/ROS2_SimClock")` (`isaacsim.ros2.bridge.ROS2PublishClock` → `/clock`)를 명시 추가하여 해결 (`570b454` 푸시). *(팀원 1 최종 통합 씬에서도 `/clock` 퍼블리셔 포함 여부 필수 확인)*

---

## 2026-12-10 18:20 ~ 22:35 — 제염실 모듈화·ROS 2 브리지 · 2-PC 폐쇄망 순찰 안정화 · 미채택 실험 정리

### 1. 타임라인별 작업 이력
| 시각 / 단계 | 커밋 해시 | 핵심 산출물 및 변경 요약 |
|---|---|---|
| **18:25 (규칙 정립)** | `20abef6` | 프로젝트 전용 Isaac Sim 에셋(`*.usd`, 씬 빌더)을 루트 내 `isaacpjt/`로 일괄 관리하는 3-PC 규칙 수립 (`handoff_yong.md`) |
| **18:57 (제염 1~4단계)** | `115ddf6` | `config/facility_zones.yaml` `cells.decon_booth` 좌표 확정(`[-6.6,-5.4,-3.6,-1.8]`, 중심 `[-5.1,-3.6,0.0]`) + `facility_safety.py` HMI 단일소스 동기화; `isaacpjt/decon_booth/decon_booth_builder.py` · `export_decon_booth_usd.py`(렌더링 안전 `cone` 기본, `PhysicsScene` 미포함 익스포터); `decon_ros_bridge.py` · `decon_node.py` · `poc6_decon_arm_sim.py --ros2 --facility-pose` 실시간 브리지 및 전 활성 단계 E-Stop 보강 (`pytest 42 passed`, `ROS_DOMAIN_ID=59` 제염 E2E PASS) |
| **19:17 ~ 20:03 (V2X·RPP 실험 → 원복)** | `a3effa3` → `a77dd72` | V2V/V2I 가상 장애물(`PointCloud2`) 주입 + `RegulatedPurePursuitController (RPP)` 교체 실험 후 2-PC 실주행에서 장애물 앞 정지·FPS 저하(`40~50대`) 확인 → `git revert a3effa3`로 검증된 `RotationShim + DWB` 원복 |
| **20:22 (순찰 정밀 안정화)** | `830267e` | `nav2_patrol.yaml` · `patrol_planner.py` · `patrol_nav2.launch.py` 최소 정밀 튜닝: `0.46 m` LiDAR 자기 차체 필터, `0.45 m/s` 탐지 최적 순찰 속도, 베이 헛회전 제거, `SmacPlanner2D tolerance: 0.85 m`, `collision_monitor` 범퍼 기준 정밀화 (`pytest 42 passed`, FPS 영향 `0%`) |

### 2. 주요 시행착오 & 트러블슈팅
1. **순찰로봇 자기 차체 장애물 인식 & 지나온 경로 긴 하늘색/빨간색 잔상**
   - **근본 원인**: 실시간 `/nova_carter/scan` 프로빙 결과, 전방 2D LiDAR(`-180°~+179.9°`)의 후방 `±167.4°` · 거리 `0.400~0.408 m`에 매 프레임 20개 포인트가 `Nova Carter` 후방 차체/기둥에 맞아 반사됨. 기존 `obstacle_min_range: 0.25 m`가 이를 장애물로 통과시켜 주행 궤적 뒤편에 잔상이 누적됨.
   - **해결**: `local_costmap` · `global_costmap`의 `obstacle_min_range` / `raytrace_min_range`를 `0.46 m`로 상향하고 `footprint_clearing_enabled: True` 활성화 (`830267e`).
   - **검증**: `local_costmap` 로봇 중심 `9×9` 셀 `min=0, max=0, lethal=0` 확인.
2. **베이 앞 불필요한 제자리 회전("앞으로 조금 가다가 갑자기 돌다가 전진")**
   - **근본 원인**: `patrol_planner.py`가 각 저장고 베이(`A/B/C/Q1/Q2`) 도착 목표 각도를 벽 쪽(`±90°`)으로 고정 + `bay_dwell_sec: 1.5s` + `yaw_goal_tolerance: 0.45` · `RotateToGoal`이 결합돼 베이마다 90° 회전 → 1.5초 정지 → 90° 복귀를 반복함.
   - **해결**: `patrol_planner.py` 베이 목표 `yaw_rad`를 통로 진행 방향(`CLEAN: π`, `QUARANTINE: 0.0`)으로 정렬, `bay_dwell_sec` 기본값 `0.0`, `yaw_goal_tolerance: 3.14`, `rotate_to_goal_heading: False`, `angular_dist_threshold: 1.40`(80° 이상 급코너에서만 제자리 회전), `RotateToGoal` 제거 (`830267e`).
3. **장애물 멀리서 멈춤 & 급가속(`1.10 m/s`)**
   - **근본 원인**: `collision_monitor`의 `FootprintApproach`(`0.6s`)가 장애물 우회 전 과민 정지를 유발했고, `max_vel_x: 1.10 m/s` · `acc_lim_x: 1.8 m/s²`가 실내 순찰·비전 탐지 대비 과속이었음.
   - **해결**: `FootprintApproach` 비활성화, `PolygonStop`(`0.38~0.52 m`) · `PolygonSlowdown`(`0.52~0.90 m, 65%`) 범퍼 기준 정밀화, `SmacPlanner2D tolerance: 0.25 → 0.85 m`(체크포인트 장애물 옆 자동 통과), 순찰 속도 `0.45 m/s` · 가속 `0.55 m/s²`로 조정 (`830267e`).
4. **제염 노드(`decon_node.py`) E-Stop 누락 단계 보완**
   - **근본 원인**: 기존 `_on_estop`이 `CHEM_SPRAY`/`RINSE_SPRAY`/`AIR_DRY` 3단계만 중단하고 `LOADING`/`VERIFY`/`SPOT_RESPRAY`/`UNLOADING` 중 비상정지를 누락함.
   - **해결**: 공용 `DeconRosBridge`(`decon_ros_bridge.py`)에서 7개 전 활성 단계(`ACTIVE_DECON_STAGES`) 즉시 중단 + 밸브/셔터 차단 + 중복 시작 방지 구현 (`115ddf6`, `ROS_DOMAIN_ID=59` E2E PASS).

### 3. 기술 전환 및 최적화 사례
| 영역 | Before | After | 정량 효과 |
|---|---|---|---|
| **제염 부스 렌더링 기본값** | `poc6` 단독 스크립트, `--spray-mode fluid` 기본(GPU 유체 상시 연산) | `isaacpjt/decon_booth/` 모듈화 + `--spray-mode cone` 기본(`fluid`/`particles` 선택·자동 폴백) | 팀 씬 통합 시 GPU 유체 부하 `0%`, `PhysicsScene` 중복 원천 차단 |
| **제염 ↔ 관제 연동** | `poc6`(ROS 없음) / `decon_node`(Isaac Sim 없음) 이원화 | `DeconRosBridge` 단일 통합 (`poc6 --ros2 --facility-pose`) | HMI·관제 `/decon_arm/start_decon`으로 실제 3D `UR10` 실시간 제어 |
| **순찰 속도 · 탐지 해상도** | `1.10 m/s`, `acc 1.8 m/s²`, 베이마다 ±90° 회전·1.5s 정지 | `0.45 m/s`, `acc 0.55 m/s²`, 통로 방향 연속 순찰 (`0.46 m` 자기 차체 필터) | LiDAR `15 Hz` 기준 `3 cm`/스캔, YOLO `5 Hz` 기준 `9 cm`/프레임, 헛회전·잔상 `0건`, FPS 추가 부하 `0%` |
| **2-PC 폐쇄망 분산 시뮬레이션** | GPU PC 단독 전부 실행 + 매 수정마다 `git push/pull/build` | GPU PC = Isaac Sim 전담 / 노트북 = Nav2·관제·RViz2 분산 (`10.10.0.5 ↔ 10.10.0.2`) | `/clock` `88.8 Hz` · `/odom` `89.1 Hz` · `/scan` `15.0 Hz`, 통합 `30 FPS+` 목표 기반 확보 |

### 4. 시도했으나 미채택 · 롤백한 접근 (Tried & Discarded)
| 시도 내용 | 미채택 / 롤백 사유 | 대안 / 현재 상태 |
|---|---|---|
| **`RegulatedPurePursuitController (RPP)` 교체** | `rotate_to_heading`의 `odom` 폐루프 계산(`1.6 × 0.05s = 0.08 rad/s`)이 바퀴 정지 마찰력 미만이라 `(0.0, -0.08)` 데드락 발생, `use_collision_detection`이 장애물 앞에서 `CollisionAhead` → BT `Spin` 복구 유발 | 검증된 `RotationShim + DWB` 원복 후 최소 튜닝 (`a77dd72` → `830267e`) |
| **V2V/V2I 가상 장애물(`PointCloud2`) 상시 주입 + Costmap 발행 2배 상향 (`a3effa3`)** | `map`-frame `PointCloud2` `clearing: True`로 `Sensor origin out of map bounds` 경고 발생 + Costmap `10/2 Hz` 발행으로 FPS가 `40~50`대로 하락 | `git revert a3effa3` (`a77dd72`) — 기존 `2D LiDAR 15 Hz` + `patrol_planner` 지게차 양보(`YIELD_AISLE_LOCK`) 유지 |
| **풀 Visual SLAM 도입 검토** | 단색 콘크리트 차폐벽 특징점 부족(드리프트) + 1 Gbps LAN 비압축 영상 포화 우려 | `정적 2D 지도 + AMCL + 2D LiDAR 15 Hz` 유지 |
| **컨베이어 벨트 다중 물리 롤러(`RevoluteJoint`) 검토** | 180 kg 드럼 다점 접촉 연산으로 FPS 저하 및 떨림·전도 위험 | Isaac Sim `Surface Velocity` 또는 키네마틱 + 텍스처 UV 스크롤 방식 확정 |

### 5. 핵심 성과 지표 요약 (발표 · 포트폴리오용)
- **자동화 테스트**: `nuclear_manager` + `nuclear_fleet_nav` + `nuclear_decon_arm` 전체 **`42 / 42 PASS`** (`1 skipped` — PIL 폴백) + `ROS_DOMAIN_ID=59` 제염·순찰 E2E PASS.
- **성능 및 통합 30 FPS+ 전략**: 2-PC 폐쇄망 분산 + 10종 센서 프루닝(`/clock` `88.8 Hz`, `2D LiDAR` `15.0 Hz`) + 제염 `cone` 경량 기본값(`fluid`/`particles` GPU 실검증 `34.2~57.7 FPS`).
- **설계 의사결정 완성도**: 단순 기능 구현을 넘어 실측 기반 트러블슈팅(`0.408 m` LiDAR 자기 차체 반사 규명, `RPP` `0.08 rad/s` 마찰 데드락 규명 후 `DWB` 회귀)과 팀 씬 통합 모듈화(`isaacpjt/decon_booth/`, `carter_usd_setup.py`) 완료.


---

## 세션 추가 기록 — 2026-12-11 (데스크탑 PC · v6.1 시설 씬·안전 자동문·3분기 컨베이어·순찰·관제 풀 통합)

### 1. 타임라인별 작업 이력
| 단계 (Phase) | 커밋 해시 | 핵심 산출물 및 변경 내용 |
|---|---|---|
| **1. 공용 에셋 정리 & 아키텍처 도안 확정 (v2→v6.1)** | `e34717b` | `origin/wonjun` 재사용 에셋을 `isaacpjt/assets/`로 통합(`nvidia_*` 대용량 캐시는 `.gitignore` 처리), `isaac_sim_ours/` 삭제. 방사선 차폐·로봇 리치·교차 동선을 반영해 v6.1 도안 확정 (`Load A` 단축 + `ARM #1` 중앙 `<2.0m`, 음압 제염부스↔핫셀 공유벽 직결, 5.05m 지게차 통로, 로봇 5대 고정) |
| **2. v6.1 3D 시설 씬 & 2D 맵 구축** | `e34717b` | `config/facility_v6_zones.yaml`, `config/maps/facility_v6.pgm` (`550×356 @ 0.05m/px`), `config/nav2_patrol_v6.yaml`, `isaacpjt/facility_v6/{layout_spec,facility_v6_builder,sim_v6_runner}.py` 구축 |
| **3. 산업안전 자동문·3분기 컨베이어·목업 팔레트** | `e34717b` | `auto_door_controller.py`(4대 자동문+4개 음압 셔터 상호 배타 인터락), `conveyor_router.py`(고→저 선량순 3분기 + 북측 `Load A` 3초 교차 인터락 + 남측 320L), `mockup_pallet_factory.py`(2×2 목업 팔레트·320L+1×1 팔레트·내부 `320L Lid Magazine`) |
| **4. 순찰로봇 ALARA·에어락·스냅샷 & SCADA 통합** | `e34717b` | `patrol_planner.py`·`patrol_safety.py`·`patrol_node.py`·`carter_usd_setup.py` (`HOME_SAFE`/`Q_SAFE` 분리 대피, `/facility/gate/state` 폐루프 에어락 핸드셰이크, On-Demand 1프레임 PNG 스냅샷), `manager_node.py`·`dashboard_server.py` (`/api/v6/gate`, `/api/v6/snapshot`, `/api/v6/conveyor_drum`, `/api/v6/snapshot_file/<name>`) |
| **5. 단위·실실행 E2E 검증 & 문서화** | `e34717b` + 본 커밋 | `test_facility_v6.py` 포함 `48/48 PASS`, Isaac Sim 5.1.0 + Nav2 + Patrol Airlock + SCADA 풀 E2E `SUCCEEDED`, `isaacpjt/facility_v6/README.md` · `ros_contract.yaml` · `worklog_yong.md` · `handoff_yong.md` 갱신 |

### 2. 주요 시행착오 & 트러블슈팅
1. **외부 USD 에셋 `xformOp:translate already exists` 오류**
   - **근본 원인**: NVIDIA 캐시 에셋(`stainlesssteelibctank_a01.usd`) 루트 프림에 이미 `xformOp:translate`가 존재해 직접 `AddTranslateOp()` 호출 시 `pxr.Tf.ErrorException` 발생.
   - **해결**: `facility_v6_builder.py` `_try_reference_asset()`에서 상위 래퍼 `Xform`(`prim_path`)에 위치/회전을 주고 하위 자식(`prim_path/Asset`)에 USD 참조를 부착, 참조 로봇의 `UsdPhysics.Joint`도 함께 비활성화.
2. **스냅샷 `RenderProduct` 누수로 FPS `14.9` 급락**
   - **근본 원인**: `omni.replicator` `rgb_annot.detach([rp])` 호출 시 `'HydraTexture' object has no attribute 'split'` 예외가 발생해 `rp.destroy()`가 건너뛰어지며 3개 RTX 뷰포트(`1440×960`×2 + `960×540`)가 상시 잔존.
   - **해결**: `sim_v6_runner.py` `_capture_camera_png()`에 `try/finally` + 무인자 `rgb_annot.detach()` + `rp.destroy()` 적용, `carter_usd_setup.py` `configure_on_demand_snapshot_camera()`에서 `front_hawk` 상시 ActionGraph를 완전 비활성화(`0%` 유휴 GPU).
   - **검증**: 3D 상단/투시/순찰카메라 캡처 3/3 성공 및 단독 FPS `14.9 → 23.3 FPS` 회복.
3. **중복 `PhysicsScene` 경고 & Isaac Sim Python 3.11 ROS 2 ABI 충돌**
   - **근본 원인**: `World()`의 `/physicsScene`과 빌더의 `/World/PhysicsScene`이 중복 생성됐고, 부모 쉘에 `source /opt/ros/jazzy/setup.bash`가 섞일 때 Python 3.11 `_rclpy_pybind11`이 시스템 Ubuntu 24.04 Jazzy C++ 라이브러리를 로드해 `Aborted (core dumped)` 발생.
   - **해결**: 빌더에서 `any(p.IsA(UsdPhysics.Scene))` 체크로 단일 `PhysicsScene` 보장 + 실행 시 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 및 Isaac Sim 내장 `jazzy/lib` 전용 `LD_LIBRARY_PATH` 격리.
4. **Nav2 180° 제자리 회전 정지마찰 데드락 (`cmd_vel = (0.0, 0.05)`)**
   - **근본 원인**: `Bay B` 도달 후 `AIRLOCK_NORTH_WAIT`로 180° 선회 시 `RotationShimController`가 `odom.twist.angular.z(0.0) + max_angular_accel(1.1) × dt(0.05s) = 0.055 rad/s`를 명령했으나 Nova Carter 캐스터 휠 정지마찰력 미만이라 `odom=0` 피드백 루프에 120초간 고착.
   - **해결**: `config/nav2_patrol_v6.yaml` 및 `config/nav2_patrol.yaml`에서 `RotationShimController`를 `max_angular_accel: 6.0`, `closed_loop: False`로 변경.
   - **검증**: 180° 회전 시 즉시 `0.75 rad/s` 도달, `Bay B → AIRLOCK_NORTH_WAIT` 정상 진입.
5. **에어락 1.6초 고정 대기 중 하드웨어 인터락 정상 차단**
   - **근본 원인**: 20 FPS 실속도에서 북측 문 폐쇄 완료(`~1.85s`) 직전 1.6초 고정 대기 후 남측 문 개방 명령이 발행돼 `AIRLOCK_INTERLOCK_BLOCKED_BY:patrol_airlock_north`로 차단됨.
   - **해결**: `patrol_node.py`가 `/facility/gate/state`를 구독해 `CLOSED`/`OPEN` 리미트스위치 상태를 확인하는 **폐루프 에어락 핸드셰이크**(`_wait_for_door_status`)로 전환.
   - **검증**: `HOME_SAFE → Bay B → Patrol Airlock(북 개방→진입→북 폐쇄→남 개방→퇴출→남 폐쇄) → Q2` 전 구간 `SUCCEEDED`, `airlock_invariant_ok=True`.

### 3. 기술 전환 및 최적화 사례
| 영역 | Before | After | 정량 효과 |
|---|---|---|---|
| **Patrol Airlock 도어 기구** | `1.8m` 폭 수평 슬라이딩(`slide_x`, 개방 시 문짝이 통로 돌출) + 고정 1.6초 대기 | `2.2m` 폭 수직 클린룸 롤업문(`axis: z`) + `/facility/gate/state` 폐루프 핸드셰이크 | 통로 돌출 장애물 `0m`, FPS 변동과 무관하게 동시 개방 `0건` 보장 |
| **순찰 카메라 운용** | 상시 스트리밍 또는 완전 삭제(로그 불가) | `front_hawk` ActionGraph 비활성화 + `omni.replicator` 1프레임 On-Demand PNG (`try/finally` 즉시 파괴) | 평시 GPU 부하 `0%`, 경보·요청 시 `497 KB` PNG 즉시 저장 및 SCADA 서빙 |
| **격리실 비상 대피(ALARA)** | 전 구역 일괄 `HOME_SAFE` 복귀 (오염 상태 청정구역 역진입 위험) | 청정구역→`HOME_SAFE`, 격리실→`Q_SAFE` 분리 대피 (`select_safe_retreat_target`) | 고선량(`≥2.0 mSv/h`) 비상 시 청정 저장고 교차오염 `0%` |
| **컨베이어·자동문 물리** | 다중 물리 롤러·고정 기구 | 키네마틱 경로 라우팅 + 1-DOF 슬라이딩/롤업(변경 시에만 USD 갱신) + 단일 `PhysicsScene` | 4가지 드럼 케이스 전 경로 결정적 검증 + `20.9~23.3 FPS` 안정 구동 |

### 4. 시도했으나 미채택 · 보류한 접근 (Tried & Discarded)
| 시도 내용 | 미채택 / 보류 사유 | 대안 / 현재 상태 |
|---|---|---|
| **`image-generator` 서브에이전트 도안 생성** | `HTTP 503 UNAVAILABLE` (모델 용량 부족) 및 텍스트/좌표 정밀도 한계 | Python `matplotlib` 160 DPI 정밀 CAD 도안 스크립트로 전환 (오타 `0`, cm 단위 정합) |
| **제염 PASS/FAIL 공용 `Diverter #3` 롤러 & 개방형 `ARM #2`** | 표면오염 잔존 드럼(FAIL)과 청정 드럼(PASS)의 롤러 교차오염 및 작업홀 대기 노출 위험 | 음압 제염부스 ↔ 밀폐 오버팩 핫셀 공유벽 직결(`Sealed Direct FAIL Shutter`) + 전용 `Clean PASS Auto Shutter` 채택 |
| **`Bay A/B Outfeed` 대안 A(1터널 4방향)·B(디스펜서)·C(7축 레일)** | 3안 비교 도안(`bay_ab_options_abc.png`) 검토 후 기존 v6.1 구조(단축 `Load A` + 동쪽 인터락 Outfeed + `Load B` 남쪽 Outfeed) 유지 결정 | 현행 v6.1 확정안 유지 (`facility_draft_v6.md`) |
| **64 MB 단일 `facility_v6.usd` 바이너리 Git 커밋** | 외부 참조가 평탄화되어 64 MB로 비대화(Git 저장소 오염) | `isaacpjt/facility_v6/*.usd` `.gitignore` 처리 + 경량 Python USD 빌더(`368 KB`)로 코드 관리 |

### 5. 핵심 성과 지표 요약 (발표 · 포트폴리오용)
- **자동화 단위 테스트**: `isaacpjt/facility_v6/test_facility_v6.py` 포함 전 4개 패키지 **`48 / 48 PASS`** (`2.28s`, `0 skipped`), `colcon build --symlink-install` 전 패키지 통과.
- **Isaac Sim 5.1.0 실실행 풀 E2E (`ROS_DOMAIN_ID=59`)**: 3D 상단/투시/1인칭 스냅샷 렌더 정상, 4가지 드럼 컨베이어 라우팅 PASS(`exposed_to_open_air_while_contam=false`), SCADA 자동문·이중 인터락·컨베이어·PNG 스냅샷 서빙 PASS, `Nav2 + Patrol Airlock` 자율주행 **`SUCCEEDED` (`alerts=0`, `airlock_invariant_ok=True`)**.
- **실측 성능 및 후속 마감 항목**: 단일 PC 풀스택(Isaac Sim RayTraced + Nav2 + SCADA + 로봇 4종) 실측 **`20.9 FPS`**(단독 `23.3 FPS`); 후속 미세 보완 3건(`FloorBase` +2mm 바닥 그리드 정리, 2-PC 분산 `30 FPS+`, SCADA 중앙 2D 캔버스 v6.1 동기화)을 `handoff_yong.md`와 `isaacpjt/facility_v6/README.md`에 명시.


---

## 2026-12-11 (08:38 ~ 08:50) — `facility_v6` 버전 표기 전면 제거 및 정식 기본값 승격 (`yongsoo` 브랜치)

### 1. 작업 개요 및 커밋 이력
- 확정된 `27.5m × 17.8m` 시설 코드·설정·맵·USD 경로·SCADA API에서 임시 버전 표기(`v6`/`v6.1`)를 전면 제거하고 프로젝트 정식 기본값으로 승격.
- 기존 `18m × 13m` 2-라인 PoC 설정(`facility_zones.yaml`, `nav2_patrol.yaml`)은 `facility_2lane_zones.yaml`, `nav2_patrol_2lane.yaml`로 분리 보존해 기존 PoC 스크립트·회귀 테스트 호환성 유지.
- 주요 변경: `isaacpjt/facility/` (`facility_builder.py`, `sim_runner.py`, `test_facility.py`), `config/facility_zones.yaml`, `config/nav2_patrol.yaml`, `config/maps/facility.{pgm,yaml}`, `/World/Facility`, `/api/facility/*`, `patrol_nav2.launch.py` 기본값 승격, `build_facility_map()`·`FacilitySafetyEngine` 자동 호환.

### 2. 검증 결과
- 활성 코드/설정 대상 잔존 `v6` 참조 검색: **0건**.
- `colcon build --symlink-install` 전 4개 패키지(`nuclear_interfaces`, `nuclear_decon_arm`, `nuclear_fleet_nav`, `nuclear_manager`) 통과 및 `pytest` **`48 / 48 PASS`** (`3.42s`, 0 skipped).


---

## 세션 추가 기록 — 2026-12-11 (개인 PC · `36×20m` 전면 고도화 · v3 드럼 에셋 일원화 · `2안 보완` 근접 비전 · `ARM #3 Kawasaki RS080N` 오버팩 뚜껑 로봇 구축)

### 1. 타임라인별 작업 이력
| 단계 (Phase) | 커밋 해시 | 핵심 산출물 및 변경 내용 |
|---|---|---|
| **1. 지게차·양팔 FANUC·밴드 드럼 1차 통합** | `fddaade` | `isaacsim/forklift_b`, `isaacsim/fanuc_m900ib700e`(`ARM #1`, `ARM #2`), 밴드 드럼·오버팩 USD 및 산업안전 인터록 1차 통합 |
| **2. 12개 피드백 전면 반영 & `2안 보완` 비전 구축** | `e64939f` (`project`) / `087cde3` (`yongsoo`) | `1.36 m` 무진동 슬랫형 팔레트, 그리퍼 FANUC 옐로우/블랙 색상 동기화, 중앙 차폐벽 `X=19.60→23.00 m` 이동(동측 16슬롯 축소 · 핫셀 `7.60×7.80 m` 확장 · 4코너 결손 마감), 제염부스 `black_box` 전환, 배경 물리(`collide=False`) 제거, `--fast-dev`/`--only` 추가, 지게차 무센서 자율화(Teleop 제거) + 순찰로봇 MCR 비상 원격제어 단독 유지, `2안 보완` 저고도 카메라 2대(`Cam #1`, `Cam #2`) + `Load A/B` L자 가이드·안착 센서 인터록 구축 |
| **3. v3 드럼 에셋 일원화 · 미사용 에셋 정리 · `project` 반영** | `e64939f` (`project`) / `087cde3` (`yongsoo`) | `origin/project`의 v3 드럼 에셋(Code128C 바코드 + 10자리 고유번호 `label_tex.py`, 320L `"재검출 필요"` 스티커, `drum_dent.py`)을 표준 경로 `isaacsim/scene/assets/drum_overpack_band/`로 단일 통합. 구형/미사용 용기(`drum_200l`, `drum_200l_damaged`, `overpack_320l`, `hic`, `concrete_container_16`, `radwaste_lineup.usda`) 및 오프라인 YOLO 학습 스크립트 제거. `project` 브랜치에는 `isaacsim/` 파일만 무결성 검증 후 푸시(`e64939f`) |
| **4. 오버팩 뚜껑 로봇 `ARM #3` (`Kawasaki RS080N`) 및 문서 완성** | 본 커밋 (`yongsoo`) | `isaacsim/kawasaki_rs080n` 신규 구축(공식 `rs080n_onrobot_rg2.usd` 6축 사슬 추출, 기본 RG2 그리퍼 비활성화, 모듈형 뚜껑 핸들링 어댑터 장착). 핫셀 북동 대각 `(13.15, 6.45, 0.35)` + 매거진 `(13.15, 7.95)` 배치 및 `ARM #2 → ARM #3 → 핫셀 반출 에어락/남측 자동 보충` 순차 핸드셰이크 완성. 전체 README · `worklog_yong.md` · `handoff_yong.md` 최신화 |

### 2. 주요 시행착오 & 트러블슈팅
1. **팔레트 위 `2×2` 4드럼 미세 떨림(Jitter) 현상**
   - **근본 원인**: 기존 `1.30 m` 팔레트의 상단 테두리 턱 콜라이더 내측(`±0.615 m`)과 200L 드럼 하단 차임 외곽(`±0.605 m + contactOffset`)이 미세 중첩됐고, 가벼운 팔레트(`28 kg`) 위에 `720~1400 kg` 드럼 4개가 올라가 질량비 불균형이 발생함.
   - **해결**: `forklift_rig.py`에서 팔레트 규격을 표준 `1.36 m × 1.36 m` (`55 kg`)로 확장하고 상판 물리 충돌체를 **단일 평면 가이드 콜라이더**로 단순화(7슬랫 목재·4코너 강철 초크는 `collide=False` 시각 메쉬로 분리), PhysX TGS `24 pos / 8 vel` 반복·`contactOffset = 0.004 m`·`maxDepenetrationVelocity = 0.5 m/s`·`sleepThreshold = 0.005` 적용.
   - **검증**: 드럼 간 간격 `625 mm > 585 mm` 및 테두리 간섭 `0 mm` 확보 (`test_forklift_b.py` 통과).
2. **`ARM #1` 이송 중 컨베이어 가드레일·인접 드럼 충돌 및 리치 한계**
   - **근본 원인**: 낮은 수평 이송 높이에서 드럼 바닥이 컨베이어 측면 레일이나 이미 적재된 드럼 상단(`Z = 1.194 m`)과 간섭할 수 있었고, 구 배치에서는 최외곽 팔레트 슬롯이 수직 손목 리치 경계에 걸림.
   - **해결**: `ARM #1`을 `(14.60, 15.88, 0.35)`, 픽업 포켓을 무레일 `(12.80, 15.85)`(`r = 1.80 m`), `Load A/B`를 `(13.55/15.65, 14.40)`(`r = 1.82 m`)로 재배치하고 `HIGH_CLEARANCE_EE_Z_WORLD_M = 2.38 m`(드럼 바닥 `1.296 m > 1.194 m`, 여유 `+102 mm`) 및 남향 전용 스윙(`J1: -179° → -40°`) 적용.
   - **검증**: `ARM #1`·`ARM #2` 전 작업점 IK 오차 `< 0.1 mm`, 가반 모멘트 `≤ 80.5%` (`test_facility_arms.py` 통과).
3. **확장 오버팩 핫셀 4개 외벽 꼭짓점 `30×30 cm` 결손(Notch) 및 Z-fighting**
   - **근본 원인**: `0.60 m` 두께 중심선 벽 4개를 같은 꼭짓점 구간(`[hc[0]..hc[2]]`, `[hc[1]..hc[3]]`)으로 생성해 외곽 모서리에 `hc_t/2 × hc_t/2`(`30×30 cm`) 빈틈과 내부 중첩면이 동시 발생.
   - **해결**: `layout_spec.py`에서 북·남벽은 외곽 전체 폭(`[hc[0]-0.30 .. hc[2]+0.30]`)을 덮고 서·동벽은 내측 구간(`[hc[1]+0.30 .. hc[3]-0.30]`)에 맞대기(Butt-joint) 결합하도록 수정하고, `facility_builder.py`에 4코너 강철 필라스터·상단 코핑 트림 추가.
   - **검증**: `test_facility.py`에서 내·외측 8개 코너 샘플점 모두 정확히 단일 벽체(`len(hits) == 1`)만 점유함을 수학적으로 검증.
4. **v3 드럼 에셋 `xformOp:orient`(`Quatd`) 회전 풀림 및 `forklift_rig` `sys` 누락**
   - **근본 원인**: v3 `assets_drums_packs.usd`는 `["xformOp:translate", "xformOp:orient", "xformOp:scale"]`(`Vec3d` + `Quatd`) 변환 스택을 쓰는데, `UsdGeom.XformCommonAPI`는 오일러 `rotateXYZ`만 지원해 `False`를 반환하며 `ClearXformOpOrder()` 폴백 시 `90°` 바코드 지향 회전이 소실될 수 있었음. 또한 `forklift_rig.py` 상단에 `import sys`가 빠져 일련번호 라벨 적용 블록이 예외 폴백되고 있었음.
   - **해결**: `facility_arm_controller.py` 및 `forklift_rig.py`에서 네이티브 `xformOp:translate`·`xformOp:orient`(`Gf.Quatd`) 속성을 직접 갱신하도록 수정하고 `import sys` 추가.
   - **검증**: `yaw_deg = 90.0°` 쿼터니언(`cos 45°, 0, 0, sin 45°`) 유지 및 `compose_label` `1440×960` 바코드 라벨 합성 단위 테스트 통과.
5. **제염 실패(`DECON_FAIL`) 드럼 투입 직후 핫셀 반출 에어락 개방 거부**
   - **근본 원인**: `conveyor_router.py`에서 `decon_fail_shutter` 닫힘 명령과 `hotcell_exit_airlock` 개방 요청이 동일 틱에 호출되어, 아직 닫히는 중인 셔터 때문에 상호 배타 에어락 인터록이 정상적으로 개방을 거부함.
   - **해결**: `"ARM3_SEALING_LID" → "SEALED_WAITING_AIRLOCK"` 상태 전이를 도입해 반입 셔터가 완전히 `CLOSED`되고 `ARM #3` 뚜껑 밀봉이 끝난 뒤 개방을 재요청하도록 보완.
   - **검증**: 4종 드럼 라우팅 + 남측 오버팩 자동 공급 3회 연속 사이클 `100%` 통과 (`airlock_invariant_ok = True`).
6. **`Kawasaki RS080N` 공식 USD의 소형 `OnRobot RG2` 분리 프림 및 월드 고정 조인트(`root_joint`)**
   - **근본 원인**: 공식 `rs080n_onrobot_rg2.usd`를 `usd-core`로 분석한 결과, 기본 부착된 `OnRobot RG2`의 핑거 링크 8개가 `link6` 하위가 아닌 `/khi_rs080n` 직속 형제 프림으로 퍼져 있고, `/khi_rs080n/root_joint`가 `body0 = []`(월드 원점 `(0,0,0)`)에 고정되어 있어 단순 루트 이동 시 `world.reset()`에서 원점으로 끌려가는 구조였음.
   - **해결**: `kawasaki_lid_controller.py`에서 `link6/rs080n2rg2` 및 8개 RG2 형제 프림 총 9개를 초기화 전 `SetActive(False)`로 완전 제거해 순수 6-DOF(`joint1~joint6`)만 남기고, `root_joint`의 `localPos0`/`localRot0`를 받침대 좌표 `(13.15, 6.45, 0.35)` 및 `yaw = 180°`로 함께 시프트함.
   - **검증**: 매거진 픽업·상공 스윙·오버팩 안착 전 경로 IK 오차 `0.0000 mm` 및 `ARM #2 → ARM #3` 교대 인터록 테스트(`test_kawasaki_rs080n.py`) 통과.

### 3. 기술 전환 및 최적화 사례
| 영역 | Before | After | 정량 효과 |
|---|---|---|---|
| **작업홀 vs 동측 저장고 비율** | 중앙벽 `X = 19.60 m`, 동측 32슬롯, 비좁은 핫셀 | 중앙벽 `X = 23.00 m`, 동측 **16슬롯**, 핫셀 **`7.60 m × 7.80 m`** 확장 (`36×20 m` 외곽 유지) | `ARM #2`·`ARM #3` 대각 `3.11 m` 이격 수용 및 지게차 통로 `7.70 m` 확보 |
| **제염부스 & 배경 물리 경량화** | 투명 부스 + 액체/탱크/배관/UR10 + 전 컨베이어 콜라이더 | **`mode: black_box` 밀폐 하우징** + 배경 컨베이어·상부 인방 `collide=False` + `--fast-dev` 플래그 | 스테이지 총 프림 `≤ 840` 유지, 불필요 물리 접촉 연산 대폭 제거 |
| **비전 카메라 & 팔레트 정위치 (`2안 보완`)** | `4.4 m` 천장 카메라 검토 (측면 Code128 바코드 거리 초과·인식 불가) | 천장 카메라 `0대` + **북측 `Z = 1.26 m`, 거리 `1.25 m` 근접 카메라 2대(`24 mm / 20.955 mm`)** + 바닥 **기계식 L자 가이드·안착 센서** + DB 슬롯 관리 | 바코드 인식 한계(`≤ 1.50 m`) 이내 정면 판독 보장 + 빈 바닥 드럼 낙하 사고 원천 차단 |
| **다중 이동로봇 센서 · 원격제어 정책** | 지게차·순찰로봇 모두 RTX 센서 + 지게차 키보드/Twist Teleop 포함 | **지게차(`Forklift B`)**: RTX 센서 `0개` 자율 전용(Teleop 제거) / **순찰로봇(`Nova Carter`)**: 2D LiDAR 1개 + MCR 비상 원격점검 단독 유지 | RTX 센서 렌더링 부하 최소화 및 중량 방사성 드럼 수동 오조작 전도 위험 `0%` |
| **핫셀 재포장 분업 (`ARM #2` + `ARM #3`)** | `ARM #2` 단독 적입 + 가상 즉시 밀봉 | **`ARM #2`(`FANUC` 200L 적입)** + **`ARM #3`(`Kawasaki RS080N` 뚜껑 픽업·안착·모듈형 체결)** 교대 핸드셰이크 | 기존 v3 오버팩 뚜껑 에셋 무수정 활용 + 체결 그리퍼(C/D/E/F) 플러그인 확장 구조 확보 |

### 4. 시도했으나 미채택 · 아카이빙 · 보류한 접근 (Tried & Discarded / Deferred)
| 항목 | 미채택 / 삭제 / 보류 사유 | 대안 / 현재 상태 |
|---|---|---|
| **구형 고폴리곤 STL 파손 드럼(`drum_200l_damaged`) 및 구형 용기 4종(`drum_200l`, `overpack_320l`, `hic`, `concrete_container_16`)** | 용량·폴리곤 중복 및 v3 바코드 라벨 미지원 | 로컬 및 `project` 브랜치에서 완전 삭제 후 `isaacsim/scene/assets/drum_overpack_band/`(v3 + `drum_dent.py`) 단일 세트로 통일 (벽체·금속 텍스처 9종만 `scene/usd/textures/`로 보존) |
| **드럼 에셋 폴더 내 오프라인 Replicator / YOLOv8 학습 스크립트 5종** | 순수 USD 에셋 폴더에 비전 학습 파이프라인 코드가 혼재됨 | `replicator_drums.py`, `rep_scene.py`, `convert_to_yolo.py`, `train_yolo.py`, `README_replicator.md` 삭제 후 순수 에셋·라벨·찌그러짐 모듈만 유지 |
| **지게차(`Forklift B`) 원격/수동 조종(`forklift_teleop.py`)** | 실제 방폐물 처리장에서 중량 드럼 운반 AGV는 전도·충돌 방지를 위해 수동 원격주행을 금지함 | `forklift_teleop.py` 삭제, 비상 원격 조종은 육안 점검용 순찰로봇(`Nova Carter`)에만 속도(`≤ 0.45 m/s`)·차폐벽 Keepout 클램프와 함께 유지 |
| **천장 팔레트 비전 카메라 (`Cam #3`)** | 개발 속도·렌더링 경량화 및 기계식 가이드의 높은 현장 신뢰성 | 천장 카메라 제외 → `Load A/B` 기계식 L자 정렬 스토퍼(`±5 mm`) + 안착 감지 센서 인터록 + DB 슬롯 추적으로 대체 (`2안 보완`) |
| **`ARM #3` (`Kawasaki RS080N`) 최종 체결 그리퍼 세부 형상 확정** | 앞단 반입~뚜껑 안착~반출까지의 전체 공정 연결성 먼저 확인 후 C/D/E/F 체결 방식 비교 결정 예정 | `fastening_mode = "PLACEHOLDER_HOLD"` 모듈형 어댑터로 전 공정 연결 완료 (추후 확정 시 체결 헤드만 즉시 교체) |

### 5. 핵심 성과 지표 요약 (발표 · 포트폴리오용)
- **빌드 및 자동화 테스트**: ROS 2 `colcon build --symlink-install` **3/3 패키지 성공(`1.97s`)**, 통합 단위 테스트 **`116 / 116 PASS` (`8.67s`)**, `isaacsim/` 순수 격리 테스트(`PYTHONPATH` 해제) **`21 / 21 PASS` (`3.58s`)**, OpenUSD 방사선 단위 테스트 **`7 / 7 PASS`**.
- **아키텍처 분리 무결성**: `isaacsim/` ↔ `src/` 간 교차 import **0건** AST 자동 검증 유지 및 `origin/project`(`e64939f`)에 `isaacsim/` 단독 무결성 반영 완료.
- **공정 완결성 & 경량화**: 연속 랜덤 드럼 반입 → `1.25 m` 근접 바코드 스캔 → 청정 `2×2` 무진동 팔레타이징(`ARM #1` + L자 가이드/안착 센서) & 핫셀 재포장(`ARM #2` 적입 → `ARM #3 Kawasaki RS080N` 뚜껑 안착·밀봉 → 남측 오버팩 자동 공급) → 무센서 지게차·순찰로봇 공존까지 스테이지 프림 예산 **`≤ 840`** 이내로 구현 완료.


---

## 세션 추가 기록 — 2026-12-12 (데스크탑 GPU PC · `ARM #3 D_COLLET_CRIMP` 확정 및 36×20m 5대 로봇+ROS 2 풀 E2E 디버깅)

### 1. 타임라인별 작업 이력
| 단계 (Phase) | 핵심 산출물 및 변경 내용 |
|---|---|
| **1. 브랜치 구조 정렬 & 에셋 캐시 이관** | 구형 `isaacpjt/` 1.25GB NVIDIA 캐시를 `isaacsim/scene/assets/`로 이관 후 `isaacpjt/` 제거, `Kawasaki RS080N` 공식 USD 캐싱 완료 (`isaacsim/` · `src/` 완전 분리) |
| **2. `ARM #3` 뚜껑 체결 방식 확정 (`D_COLLET_CRIMP`)** | `kawasaki_lid_controller.py` 및 3개 `facility_zones.yaml` 기본값을 `D_COLLET_CRIMP`(32kg 8조 방사형 콜릿 크림핑 벨)로 확정, 3단계 체결 시퀀스(`CLOSE → VERIFY/LOCK 180 bar + J6 ±8° → OPEN`) + 3D 애니메이션 8조 조·유압 칼라·녹색 밀봉 LED 링 구현 |
| **3. GPU PC 실실행 디버깅 & 단계별 캡처** | `sim_runner.py` 중복 FANUC 플레이스홀더 제거·`--capture-milestones` 추가, `facility_arm_controller.py` `ARM #2` 서측 안전 퇴피(`J1=-160°`) 적용, `Cam1` 시야 가림 보정, CPU 목업 테스트 `_Prim.GetReferences()` 보완 |
| **4. 전체 단위·단독·통합 E2E 검증** | `pytest 121/121 PASS`, `ARM #3` 단독 `39.5 FPS` PASS, 5대 로봇 고속 디버그 PASS, `36×20m` Isaac Sim + Nav2 + `/arm_3/cmd` + Forklift + SCADA 풀 E2E (`ROS_DOMAIN_ID=59`) **`SUCCEEDED`** |

### 2. 주요 시행착오 & 트러블슈팅
1. **GPU PC 로컬 캐시 환경에서 CPU 목업 `pytest` 2건 실패 (`_Prim has no attribute 'GetReferences'`)**
   - **근본 원인**: 노트북에서는 `nvidia_fanuc` 캐시가 없어 `_try_reference_asset()`이 조기 반환됐으나, GPU PC에서는 실제 파일이 존재해 `asset_prim.GetReferences().AddReference()` 분기를 타며 목업 `_Prim`에서 예외 발생.
   - **해결**: `test_facility.py` · `test_forklift_b.py` 목업 `_Prim`에 `GetReferences()` 스텁 추가 → `121 / 121 PASS`.
2. **라이브 `ARM #1/#2` 위에 정적 FANUC 플레이스홀더 2대 중복 생성 & `ARM #2`/`ARM #3` 물리 겹침**
   - **근본 원인**: 3D 단계별 캡처 육안 검수에서 `sim_runner.py`가 `enable_arm1/2=True`인데도 `include_teammate_robots=True`로 정적 FANUC을 중복 스폰했고, `plan_arm2_overpack()`이 `standby_q_deg` 미지정으로 `J1=0°`(동쪽 320L 오버팩 방향)로 복귀해 `ARM #3` 체결 구역과 겹침을 발견.
   - **해결**: `include_teammate_robots=(not args.no_teammate_robots) and (not enable_arm1) and (not enable_arm2)` 적용 + `plan_arm2_overpack()`에 서측 안전 퇴피 자세(`standby_q_deg=[-160, -15, 15, 0, -30, 0]`) 지정 → 육안 캡처로 겹침 `0건` 검증.
3. **`Cam1` 스캐너 기둥 가림**
   - **근본 원인**: `Cam1 (2.35, 17.05)`→`(2.05, 15.85)` 광선이 `Scanner_PostN (2.05, 16.49)`을 정면 통과.
   - **해결**: `Cam1`을 스캐너 출구 포켓 우측 `[2.85, 17.05, 1.26]` → `[2.55, 15.85, 1.09]`로 이동(3개 `facility_zones.yaml` 일괄 동기화).
4. **단독 `--only arm3` 모드에서 320L 시각 뚜껑 미전환**
   - **근본 원인**: `dual_arms=None`일 때 `overpack_prim_path=""`로 전달되고 프로시저럴 오버팩에 `lid` 변형 세트가 없음.
   - **해결**: `sim_runner.py` 기본 경로 `/World/Facility/Pallets/ActiveOverpackInCell` 폴백 + `kawasaki_lid_controller.py`에 `SeatedColletLid` 시각 폴백 추가.

### 3. 기술 전환 및 최적화 사례
| 영역 | Before | After | 정량 효과 |
|---|---|---|---|
| **`ARM #3` 뚜껑 체결 헤드** | `PLACEHOLDER_HOLD` (1.2s 단순 대기, 체결 기구 없음) | **`D_COLLET_CRIMP`** (32kg 8조 방사형 콜릿 크림핑 벨 + 180 bar·J6 ±8° 검증 + 녹색 LED) | 무볼트(낙하 위험 `0`), 동축 대칭 압착(전도 토크 `0`), 하중 47.5%(`38/80 kg`), `--only arm3` **`39.5 FPS`** |
| **`ARM #2 ↔ ARM #3` 핫셀 공간 분리** | `ARM #2` 종료 후 `J1=0°`(동쪽) 복귀 → `ARM #3` 작업 구역 간섭 | `ARM #2` 서측 퇴피(`J1=-160°`) + `ISO10218` 교대 인터록 | 핫셀 내부 물리 간섭 `0건`, 3D 캡처로 완벽 이격 확인 |

### 4. 시도했으나 미채택한 체결 대안 (Tried & Discarded)
| 대안 | 미채택 사유 | 확정 대안 |
|---|---|---|
| **`C_SPLIT_CLAMP` (볼트 클램프 링)** | 핫셀 내부에서 소모성 볼트 낙하·나사산 손상 시 인력 복구 불가 | `D_COLLET_CRIMP` (무볼트 8조 방사형 동축 압착) |
| **`E_ORBITAL_WELD` (오비탈 용접)** | 방사성 드럼 내부 가스 팽창·열영향 및 사후 재개방/검사 불가 | `D_COLLET_CRIMP` (기계적 밀봉) |
| **`F_SERVO_CGUN` (4점 C-건, 45kg)** | 4점 순차 이동으로 사이클 지연 + 편심 하중·툴 중량 최대(`51kg`) | `D_COLLET_CRIMP` (1회 동축 압착, `38kg`) |

### 5. 핵심 성과 지표 요약
- **자동화 테스트**: `colcon build` 3/3 PASS, CPU `pytest` **`121 / 121 PASS`** (`7.2s`).
- **GPU PC 실실행 검증**: `ARM #3 D_COLLET_CRIMP` 단독 **`39.5 FPS`** (`completed_count=1`, `collet_lock_verified=True`), 5대 로봇 고속 디버그 완료, `36×20m` ROS 2 + Nav2 + `/arm_3/cmd` + Forklift + SCADA 풀 E2E **`SUCCEEDED` (`alerts=0`, `airlock_invariant_ok=True`)**.

---

## [2026-12-12 (2차)] 신호 기반 컨베이어(제염 OFF) 전면 재설계 및 `ARM #3` 베이오넷 회전 잠금·이중 안전 볼트 구현

### 1. 문제 배경 및 요구사항
- 기존 `conveyor_router.py`가 투입 시점에 4개 경로를 미리 확정해 논스톱 이동하고, 끝단 도착 시 드럼을 `MakeInvisible()` 처리해 `ARM #1`/`ARM #2`와 신호 단절 상태였던 점 확인.
- 사용자 확정 사항: ① **제염 구역 컨베이어 완전 OFF**(드럼 진입 0건, 오염/손상/고선량 전원 바이패스 직행) + 스캐너 신호 기반 분기 및 로봇팔 실드럼 핸드오프 연동, ② `ARM #3` 체결 방식을 실제 원전 핫셀 차폐 오버팩 표준인 **베이오넷(Bayonet / Breech-Lock) 회전 잠금 + 2× 풀림방지 안전 락 볼트(`BAYONET_LOCK_BOLT`)**로 고도화.

### 2. 핵심 구현 내용
- **신호 기반 컨베이어 & 제염 OFF** (`conveyor_router.py`, `facility_builder.py`, `sim_runner.py`, `facility_zones.yaml` ×3):
  - `conveyors.decon_enabled: false` 기본 설정, 제염 분기 벨트 암회색 비활성화 및 `Decon_LockoutBar_Intake/Return` 설치, 제염 셔터 3종 상시 폐쇄.
  - 드럼 투입 시 `PENDING_SCAN` → `scanner_xy` 정지(`AT_SCANNER_WAIT_SIGNAL`) → 외부 `/facility/scanner/verdict` 또는 자동 스캐너 판독 → 다이버터 #1 전환 + `1.08 m` 포토아이 간격 보호 + `belt_hold` 정지/재개 구현.
  - `CleanPickup` / `Bypass` 도착 신호 시 `ARM #1` / `ARM #2` 자동 출동 및 실제 도착 컨베이어 드럼 핸드오프 연결.
- **`ARM #3` 베이오넷 + 2× 안전 락 볼트** (`kawasaki_lid_controller.py`, `test_kawasaki_rs080n.py`):
  - `34 kg` 베이오넷 드라이버 + 신축식 동축 서보 너트러너 헤드(`40 kg` 총 하중 = 정격 `50%`).
  - `-25°` 러그 정렬 → `-8 mm`(`1,200 N`) 가스켓 예압 → `J6 +25.0°` 6-러그 회전 잠금(`95 Nm`) → SE(`-45°`)·NW(`+135°`) 180° 대향 캡티브 안전 락 볼트 2개(`45 Nm`, `-18 mm` 하강) 3D 애니메이션 및 전 구간 RS080N 관절 한계 검증 완료.

### 3. 실구동 육안 검수 중 발견·해결한 시행착오 3건
1. **사전 적재 팔레트 슬롯 충돌**: `ForkliftRig`의 `Load A`가 0·1·2번 슬롯에 3개 드럼을 사전 배치한 상태에서 `ARM #1`이 0번 슬롯에 투하 → `arm1_open_slots`를 사전 적재 상태와 동기화해 빈 **3번 슬롯** 우선 적재 및 `4/4` 만재 시 대기하도록 수정.
2. **포토아이 인터록 누락으로 픽업 중 뒤 드럼 추돌**: `_is_blocked_ahead`가 `CLAIMED_BY_ARM1/2` 상태를 건너뛰어 로봇팔이 잡으려는 드럼을 뒤 컨베이어 드럼이 밀어 넘어뜨림 → `"DELIVERED"`만 제외하도록 수정해 픽업 완료 전까지 뒤 드럼이 `1.08 m` 앞에서 정지하도록 해결.
3. **`world.reset()` 이후 동적 생성 드럼의 PhysX `kinematic→dynamic` 전환 미응답**: 컨베이어에서 도착한 드럼을 PhysX 전환하는 대신, `ARM #1`/`ARM #2`의 `K.fk(chain, q_deg) + base_xyz` 정밀 FK 좌표에 맞춰 `_ARM_CARRY_PHASES` 동안 드럼을 그리퍼 후크 바로 아래에 밀리미터 단위로 추종·안착시켜 100% 직립 적재 확보.

### 4. 검증 결과
- CPU `pytest`: **`123 / 123 PASS`** (`84 IsaacSim + 39 ROS 2`).
- GPU 5대 로봇 전체 실구동: 컨베이어 스캐너 정지 → 제염 OFF 차단 → `ARM #1` 실드럼 공중 이송 & `Load A` 4/4 직립 적재 → `ARM #2` 바이패스 드럼 오버팩 적입 → `ARM #3` 베이오넷 +25° 회전 잠금 & SE/NW 안전 볼트 2개 체결 완료까지 전 단계 3D 캡처 육안 검수 통과.

---

## [2026-12-12 (3차 · 개인 PC 선별 병합)] `78cd8ec` 기반 무부하 ZPA 포토센서(`PE1~PE7`) LED · 90° 코너 2D 원판 가드 · `4/4` 만재 `Forklift B` 자동 출동 결합

- **병합 원칙**: 데스크탑 GPU PC에서 실구동 검수 완료된 `78cd8ec`(`decon_enabled: false` + `Decon_LockoutBar`, `/facility/scanner/verdict`, `arm1_open_slots` 3번 슬롯 우선 적재, `CLAIMED_BY_ARM1/2` 점유 보호, `ARM #3 BAYONET_LOCK_BOLT` + 2× 안전 락 볼트)는 단 한 줄의 회귀도 없이 100% 보존하고, 충돌 없는 3가지 경량 보강만 선별 추가.
- **선별 추가 내역**:
  1. **`PE1~PE7` 가상 포토센서 브래킷 & 4상태 실시간 LED (`facility_builder.py`, `facility_zones.yaml` ×3, `render_floorplan.py`, `sim_runner.py`)**: PhysX/RTX 부하 `0%`인 `collide=False` 포스트+LED 추가(`CLEAR` 녹 / `HOLD` 황 / `OCCUPIED` 적, `decon_enabled: false`일 때 제염 구간 `PE4·PE5`는 자동으로 `OFF` 암회색 점등).
  2. **90° L자 코너 2D 유클리드 원판 간격 가드 & 버스트 대기열 스태거링 (`conveyor_router.py`)**: 기존 직선 `perp < 0.65m` 조건을 `min_fwd = sqrt(R² - perp²)` 완전 2D 원판 투영(`R = 1.08m`)으로 보강하고 동시 다중 투입 시 서측 터널 대기 간격을 자동 확보해 바이패스 90° 코너 선회 중 대각선 추돌까지 `0건` 보장.
  3. **`Load A/B` `4/4` 만재 완료 시 `Forklift B` 자동 출동 신호 (`conveyor_router.py`, `sim_runner.py`)**: `ARM #1`이 `Load A` 빈 3번 슬롯을 채워 `4/4` 만재(`FULL_WAITING_FORKLIFT`)가 되는 즉시 `forklift_dispatch_events`를 발행해 대기 중인 `Forklift B`가 해당 등급 저장고(`Bay A/B`)로 자율 출동하도록 연결 (`colcon build` 3/3, `pytest` **124 / 124 PASS**).

---

## [2026-12-12 (4차 · 데스크탑 GPU PC)] 6대 물리·현장 사실성 고도화: 지게차 통신 팔레트 교환·보충, 컨베이어 부드러운 가감속, `ARM #3` 무볼트 레버-락 V-밴드, `ARM #1` 먼 슬롯 우선 적재, `Nova Carter` 단독 자율 순찰, 3D 실시간 방사능 필드

### 1. 사용자 피드백 및 요구사항 (6개 항목)
1. **지게차 통신 기반 팔레트 이송·보충 제어**: 어느 만재 팔레트를 어디로 옮기고 어느 도크에 빈 팔레트를 채울지 통신 명령으로 제어.
2. **컨베이어 저속·부드러운 정지/출발**: 벨트 속도를 낮추고 스캐너·대기 구간에서 급정거 대신 매끄럽게 감속·가속.
3. **물리적으로 타당한 무볼트 오버팩 뚜껑 체결**: 흡착+나사 조임 방식(`BAYONET_LOCK_BOLT`) 대신 실제 핫셀·`overpack_320L.usd` V-밴드에 부합하는 무볼트 체결(`LEVER_LOCK_BAND`)로 재설계.
4. **순찰로봇(`Nova Carter`) 주행 복구**: 단독 GUI(`--no-ros2`)에서도 정지해 있지 않고 전 구역 자율 순찰 수행.
5. **`ARM #1` 먼 슬롯 우선 적재**: 4드럼 팔레트 적재 시 로봇 몸체에서 먼 슬롯부터 채워 기존 드럼과의 스윙 간섭 방지.
6. **3D 실시간 방사능 필드 적용**: 드럼·오버팩 위치 및 차폐 밀봉 여부가 반영되는 3D 방사능 시각화 연동.

### 2. 핵심 구현 및 최적화 내역
- **`Forklift B` 통신 미션 큐 & 3단계 팔레트 교환 (`forklift_safety.py`, `forklift_rig.py`, `sim_runner.py`)**:
  - `/forklift_b/mission_cmd` JSON FIFO 미션 큐(`EXCHANGE_CLEAN_PALLET`, `REFILL_EMPTY_PALLET`, `DELIVER_SEALED_OVERPACK`, `TRANSPORT`, `CANCEL`) 구현 및 `ARM #1` 만재·`ARM #3` 오버팩 밀봉 완료 시 자동 발송 연동.
  - `Load → Buffer 임시 하역 → 북동측 빈 팔레트 스택 픽업 → Load 빈 팔레트 우선 보충(ARM #1 잠금 해제) → Buffer 재픽업 → 차폐 자동문 통과·Bay 적치` 시퀀스 완성.
- **컨베이어 부드러운 가감속 + `PE1~PE7` ZPA 2D 원판 가드 통합 (`conveyor_router.py`, `facility_zones.yaml` ×3)**:
  - `speed_mps: 0.32 m/s`, `accel_mps2: 0.36 m/s²`, `decel_mps2: 0.40 m/s²`로 하향하고 남은 정지 거리 $d$에 대해 $v_{\text{env}} = \sqrt{2 a_{\text{dec}} d}$ 제동 포락선 및 코너 감속(`0.22 m/s`) 적용(`PE1~PE7` 상태 LED 및 2D 유클리드 원판 간격 가드와 완전 결합).
- **`ARM #3 (Kawasaki RS080N)` 무볼트 오버센터 토글 레버 V-밴드 (`LEVER_LOCK_BAND`, `kawasaki_lid_controller.py`)**:
  - 팀 `overpack_320L.usd` V-밴드(`Ø713 mm`)에 맞춰 **3-암 스파이더 + 3× 슬라이딩 L-림 언더훅 죠 + `1,100 N` 홀드다운 플래튼 + 접선 캠-레버 클로저 암**(`37 kg` 총하중 = 정격 `46.25%`) 및 **안전 오렌지 토글 레버(`105° → 0°`) + 스프링 세이프티 키퍼** 구현. (`BAYONET_LOCK_BOLT`는 레거시 파라미터 옵션으로 보존·미채택 전환)
- **`ARM #1` 먼 슬롯 우선 정렬 (`facility_arm_controller.py`)**:
  - `ordered_pallet_slots_far_to_near(grade)`로 `ARM #1` 베이스 `(14.60, 15.88)` 기준 유클리드 거리 내림차순 슬롯 정렬(`Load A`: `[0, 1, 2, 3]` = `2.251 m → 1.381 m`) 및 초기 빈 팔레트(`0/4`) 시작 적용.
- **`Nova Carter` 단독 자율 순찰 & 3D 동적 방사능 필드 (`standalone_patrol_driver.py`, `radiation_overlay.py`)**:
  - 내장 ROS 2 OmniGraph 비활성화 + 바퀴 감쇠 게인(`kp=0, kd>=1e4`) 설정으로 단독 모드 자율 순찰·이중 에어락 3단계 제염·지게차 `2.6 m` 양보 주행 구현.
  - `radiation_field.py` 모델을 `4.0 Hz` 무충돌 `UsdGeom.PointInstancer`로 연결하고 오버팩 V-밴드 밀봉 시 **86% 차폐 감쇠(`×0.14`)** 실시간 반영.

### 3. 실구동 디버깅 중 해결한 핵심 시행착오 4건
1. **`Nova_Carter_ROS.usd` 단독 모드 정지 현상**: `--no-ros2` 실행 시 에셋 내장 ROS 2 Differential/Twist OmniGraph가 매 프레임 바퀴 목표 속도를 `0.0`으로 덮어씀 → `StandalonePatrolRig` 초기화 시 해당 ActionGraph 프림을 자동 비활성화해 해결.
2. **`ForkliftB` USD 구동륜 약 8m 주행 후 정지 현상**: 공식 `forklift_b.usd`의 `back_wheel_drive` 관절에 기본 위치 강성(`kp = 5729.6`)이 설정되어 있어 바퀴 누적 회전각이 커지면 위치 복원 스프링 토크(`-kp·θ`)가 속도 구동 토크(`kd·ω_cmd`)와 평형을 이루며 멈춤 → `initialize_after_reset()`에서 `kps = 0.0, kds = 5.0e5` 순수 속도 구동으로 재설정해 영구 해결.
3. **후륜 조향 지게차의 비최소위상(Non-minimum phase) `0.66 m` 원형 선회**: 후륜 조향 특성상 차체 후미 기준점(`xy`)을 추종하면 조향 시 후미가 바깥으로 스윙하며 목표점 주위 `0.66 m` 반경 궤도를 형성 → 전진 시 전륜 마스트 기준점(`+0.50 m` lookahead) 추종 및 K-턴 정렬을 적용해 1회 진입 도킹 달성.
4. **팔레트 픽업 순간 PhysX 키네마틱-동적 마스트 침투 반발 및 속성명 불일치**: 키네마틱 전환된 팔레트의 `CollisionAPI`가 활성 상태로 지게차 동적 마스트와 겹치며 무한 반발력이 발생하던 문제를 `CollisionEnabled=False` 및 포크 적재 오프셋 `1.44 m` 정렬로 해결하고, 보충 직후 `MockupPalletState.drum_ids → drums` 속성명을 교정.

### 4. 검증 결과
- **자동화 단위 테스트**: CPU `pytest` **`127 / 127 PASS`** (`88 IsaacSim + 39 ROS 2`).
- **GPU 실구동 & 렌더링 검수**: 5대 로봇 + `4.0 Hz` 3D 방사능 필드 동시 구동 **`42.8 FPS`**, `ARM #3` 토글 레버 폴딩·86% 차폐 감쇠, `ARM #1` 먼 슬롯(`Slot 0`) 직립 적재, `Forklift B` 버퍼 하역(`08a`)·빈 팔레트 보충(`08b`), `Nova Carter` 자율 순찰(`09`) 전 항목 3D 캡처 육안 검수 통과.

---

## [2026-12-12 v40] 6대 실구동 피드백 전면 재설계 + 플러그인 컨베이어 비전 파이프라인 (`yongsoo`)

### 1. 사용자 실구동 검수 기반 6대 개선 과제
1. **`ARM #1` 시작 시 정지 버그 해소**: 지게차 단일 `handoff_interlock_arm1`을 도크별(`load_a` / `load_b` / `arm1_swing`) ISO 10218-2 구역 인터록으로 분리해 타 도크 지게차 진입 시에도 `ARM #1`이 멈추지 않도록 수정.
2. **초기 빈 팔레트(`0/4`) 실물 적재 전환**: 실파이프라인(`use_conveyor_arm_handoff=True`) 시작 시 `Load A`/`Load B`를 모두 빈 4-way 팔레트(`0/4`)로, `ExitDock`을 비운 상태로 시작해 배경 더미 드럼 없이 `ARM #1`의 원거리→근거리 실제 적재와 핫셀 반출 오버팩만 지게차가 운반하도록 개선.
3. **320L 오버팩 뚜껑 단일 에셋 통일 (`overpack_lid_asset.py`)**: 기존 임의 실린더(`CarriedOverpackLid`) 삭제 후 스탠드·이송·안착 뚜껑 전체를 팀 공식 `overpack_320L.usd` `Lid` 지오메트리 + `200L` 차임 호환 원격 파지 칼라(`r=0.3075 m`)로 통일해 안착 시 형상 점프 0건 달성.
4. **핫셀 `ARM #2` / `ARM #3` 물리 타당 역할 재분담 (`facility_arm_controller.py`, `kawasaki_fastener_controller.py`)**:
   - `ARM #2`가 `200L` 드럼 적입 직후 동일 4-훅 그리퍼로 `LidStand320L (10.30, 7.20)`(`r=2.00 m`)에서 `320L` 뚜껑까지 올려놓도록 통합.
   - `ARM #3 (Kawasaki RS080N)`를 기존 대형 3-죠 스파이더(`37 kg`) 대신 체결 전담 **소형 캠-롤러 클로저 헤드(`14 kg` = 정격 `17.5%`, J5 모멘트 `8.41%`) + 손목 카메라(`WristCamera/Camera`) + `LidSeatingVerifier`**로 전면 재설계(구 `kawasaki_lid_controller.py` 삭제).
5. **Forklift B 정면 직진 포켓 도킹 (`forklift_safety.py`, `sim_runner.py`)**:
   - 대각선(`132°`) 팔레트 픽업을 근본 제거하기 위해 사전 정렬 스테이징(`pre_align_m=1.20 m`) → 전륜 Stanley 횡방향 추종 → 도착 정렬 게이트(`±3.0°`, `±0.05 m`, 미달 시 후진 재정렬) → 정지 승강 → 직진 후진 이탈 시퀀스와 강체 적재 각도 오프셋(`carry_yaw_offset_deg`), 그리고 빈 팔레트 분리 픽업지점(`dispense_xy=[21.00, 16.05]`) 도입.
6. **플러그인 컨베이어 비전 파이프라인 (`isaacsim/vision/conveyor_vision.py`, `models/best.pt`)**:
   - 팀원 공유 YOLOv8n 가중치(`best.pt`, `6.5 MB`, `{0: 'drum_intermediate', 1: 'drum_low'}`) 다운로드·메타데이터 검증 완료.
   - `--vision-backend {fake,yolo,ros2}` 3모드 구현(기본 `fake` 구조화 신호로 60 FPS 유지, `yolo` 모드 시 `Cam1_IntakeScanner` 온디맨드 RGB 추론, `ros2` 모드 시 `/facility/scanner/verdict` 및 `DrumInspection.msg` 규격 파싱 즉시 연동).

### 2. 구현·검증 중 해결한 시행착오
- **지게차 도킹 초기 5회 재시도 발생**: Pure-pursuit 기준점을 목표점 `2.4 m` 근접부터 전환했을 때 정렬 오차가 커져 5회 후진 재시도 발생 → `pre_align_m=1.20 m` 사전 정렬 + 전륜 기준점 Stanley 횡오차 제어 적용으로 6개 전체 미션 **재시도 0회, 최대 각도 오차 `0.46°~1.87°`, GPU 실측 픽업 `179.6°` (`0.4°` 오차)** 달성.
- **`LidSeatingObservation` 인자 불일치 GPU 포착**: 첫 `--only arm3` GPU 실행에서 `sim_runner.py`가 `LidSeatingObservation`에 구 인자명(`concentric_err_mm`)을 전달해 `VISION_VERIFY_LID_SEATED` 진입 시 조기 종료된 것을 즉시 포착, 실좌표 필드(`lid_center_xy`, `overpack_center_xy`, `lid_bottom_z_m`, `overpack_rim_z_m`, `lid_tilt_deg`)로 교정 후 정상 통과.
- **팔레트 픽업 순간 180° 회전 플립 방지**: 지게차가 서향(`180°`)으로 `0°` 팔레트를 집을 때 단순 `yaw=fk_heading` 대입 시 드럼 앞뒤가 뒤집히는 문제를 픽업 순간 `carry_yaw_offset_deg = bundle_yaw - fk_heading` 강체 오프셋 고정으로 해결.
- **씬 프림 예산(`≤840`) 준수**: `EmptyPalletDispense` 바닥 마킹 추가 시 842프림으로 예산 초과 → `EmptyPalletStack` 바닥 마킹을 실제 픽업 위치(`dispense_xy`)에 단일 배치해 840프림 예산 내 유지.

### 3. 검증 수치
- **CPU 단위 테스트**: `67 / 67 PASS` (`29 IsaacSim/Vision + 38 ROS 2`, 1 skipped) + 실제 `best.pt` CPU 추론 스모크 테스트 통과.
- **GPU Isaac Sim 5.1.0 시각 검증**:
  - 5대 로봇 통합 파이프라인(`v40_redesign_full` / `v40_full_210s`): `44.7~46.3 FPS`, `ARM #1` 빈 `Load A/B` 원거리→근거리 적재, `VISION_FAKE_SIGNAL` 분기, `ARM #2` 동일 팀 320L 뚜껑 픽업·안착(`01`, `01b`), `Nova Carter` 순찰 + 3D 방사능 필드 동시 확인.
  - `ARM #3` 체결 전담(`v40_arm3_fasten`): 손목 카메라 검증 PASS(`center_offset=1.12 mm`, `gap=1.0 mm`, `tilt=0.15°`) → 캠-롤러 레버 `105°→0°` 폴딩(`4,200 N`) → 86% 방사선 차폐 감쇠(`02`, `03`, `04`).
  - `Forklift B` 정면 포켓 도킹(`v40_forklift_square`): `Load B` 픽업 각도 **`179.6°` (`0.4°` 오차)** 정면 포켓 삽입(`08_forklift_square_pickup.png`) 확인.

---

## [2026-12-12 v41] 5대 로봇 풀-통합 E2E 검증 & ROS 2 디지털 트윈 통합 3단계 정리 (`yongsoo`)

### 1. v41 5대 로봇 풀-통합 250초 GPU E2E 완주 검증
- **실행 조건**: `sim_runner.py --headless --fast-dev --no-ros2 --demo-arms --vision-backend fake --intake-seed 42 --duration-sec 250`
- **결과**: 10,352프레임 **`41.4 FPS`**, `airlock_ok=True`, GPU VRAM `4.8 GiB / 10.0 GiB` 여유.
- **실물 연계 확인**: `Cam1` 비전 분기(`VISION_FAKE_SIGNAL`) → `ARM #1` 빈 `Load A/B` 원거리→근거리 적재(3기) → `ARM #2` 200L 적입 + 동일 팀 320L 뚜껑 안착 → `ARM #3` 손목 카메라 PASS(`1.12 mm / 1.0 mm / 0.15°`)·V-밴드 레버 `105°→0°` 잠금(`4,200 N`, 86% 방사선 차폐) → `ExitDock` 자동 반출 → `Forklift B` 자동 디스패치(`DELIVER_OVERPACK_TO_Q1_SLOT_0`) → `Nova Carter` 3단계 에어락 제염(`0.30 Bq/cm² PASS`) 포함 1바퀴 순찰 완료.

### 2. ROS 2 수업 의도(디지털 트윈 분리) 통합 3단계 인수인계 정의
- **아키텍처**: `isaacsim/`(가상 공장·실물 로봇·센서 하드웨어) ⇄ **ROS 2 토픽** ⇄ `src/`(ROS 2 제어·관제·비전 두뇌).
- **통합 3단계 과제**:
  1. **비전 분리 (`--vision-backend ros2`)**: `sim_runner` 내부 가짜 판별 대신 ROS 2 비전 노드가 `/facility/scanner/verdict`를 발행해 컨베이어 분기 제어.
  2. **관제 분리 (`nuclear_manager` + `dashboard_server`)**: `manager_node.py`가 상태를 구독해 만재·밀봉 이벤트에 맞춰 `/forklift_b/mission_cmd`, `/facility/gate/cmd`를 직접 발행.
  3. **순찰 분리 (`--no-patrol` + `nuclear_fleet_nav` Nav2)**: `sim_runner` 내장 순찰을 끄고 ROS 2 Nav2가 `/nova_carter/scan`, `/nova_carter/odom`을 받아 `/nova_carter/cmd_vel`로 주행.
