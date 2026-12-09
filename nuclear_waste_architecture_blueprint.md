# 방사능 폐기물 처리 로봇 — 전체 구조 · 파이프라인 · 라이브러리 청사진

> [!NOTE]
> 확정된 범위(**반입 → 전수검사(중량·선량·Eye-in-Hand 다각도 스캔) → 적합/재포장 분기 → 적합 `2×2`(4드럼) 일괄 운반 & 부적합 즉시 1개 격리 → Clean/Quarantine 2-통로 분리 이송 → 임시보관 → 저장고 순찰 및 돌발(누적·장애물·만석) 대응, 바닥 누설은 1차 경고 알람**)만 포함하며, 외부 LLM API·영구 처분(동굴 사일로)·X선 투시·HIC·곡면 OCR·바닥 흡착패드 물리 투입은 범위에서 제외합니다.

### 최종 시연 플로우
`차폐 반입 터널 내부 200L 드럼 1개씩 순차 스폰(시드 고정 랜덤) → 컨베이어 진입` → `전수검사 (저울 중량 + 선량 게이트 + 팔 #1 손목 D455 다각도 스캔)` → `결정론적 적합/부적합 판정` → **[적합]** `팔 #1이 등급별 팔레트(A/B/C)에 2×2(4드럼) 일괄 적재 → 4개 만재 시 스트랩 고정 후 Forklift B Clean 통로 일괄 이송 → 차폐 저장고 A/B/C 보관` / **[부적합]** `팔 #1이 재포장 라인 즉시 분기 → 팔 #2 320L 오버팩 밀봉 → 대기 없이 즉시 Forklift B Quarantine 통로 → 격리 구역 Q1/Q2 보관` → `Nova Carter 저장고 상시 순찰 (전도·누설 경고 알람 + 누적/장애물/만석 돌발 대응)`

---

## 1. 취급 용기 규격 · 실물 중량 · 산업 안전 규율 (Sim-to-Real 대비)

### 1.1 취급 대상 3종 규격 및 물리 설정 기준

| 대상 | 실제 규격 (mm) · 공식 코드 | 시뮬레이션 실물 질량 | 충돌체(Collider) & 파지 기준 | 피해야 할 설정 |
|---|---|---|---|---|
| **200L 표준 드럼** *(잡고체·압축 DAW 대상)* | 외경 `Ø600 × H 884`<br>**`DOT-17H`** *(IP-2형 운반용기)* | 빈 드럼 **22 kg** (한수원 기준)<br>실물 **105 ~ 180 kg** *(그리퍼 ~30kg 포함 `KR210` 210kg 이내; 초과 시 `SAFETY_STOP` → 고하중 `KR500`/크레인 이관)* | `Rigid Body` + `Convex Hull`, **기계식 상단 드럼 림 클램프** *(실물 레퍼런스: Liftomatic Parrot-Beak® / Morse 92 Series, Isaac Sim 내부 `Surface Gripper` 체결)* | 진공 흡착 단독(파손·부식 드럼 누설/정전 낙하 위험), 시멘트 고화 드럼(`350~500kg`)을 `KR210`으로 무리하게 취급, `M0609` 파지 |
| **320L 차폐 오버팩** | 외경 `Ø713` (내경 `Ø680`) × `H 955`<br>**`UN 1A2 / UN 1A2T`** *(IP-2형)* | 빈 용기 **35 kg** *(200L 투입 후 총 `140~215 kg`)* | **속 빈 원통 → 12면 벽체 + 바닥 분할 Collider** *(좌우 여유 `40 mm`)* + **무충격 저속 안착(`0.05 m/s`, 낙하 `0 mm`)** | 기본 `Convex Hull` (입구 막힘), 공중 낙하 투입(충격·오염 비산 위험) |
| **운반 팔레트 (`2×2` 4드럼) & 처분용기** | 팔레트 `1300 × 1300 × 150`<br>Pack `1500 × 1500 × 950` | 팔레트 **25 kg**<br>4드럼 만재 총 **~625~745 kg** | 포크 삽입구 2개 개방 + **4구 고정 테두리(턱)** + 주행 중 **스트랩 고정(`FixedJoint`)** 모사, 마찰 `0.85` | 단일 `Box Collider`, 2단 적재 상태로 주행(전복 위험) |

> **로봇 가반하중 고증 (`KUKA KR210` vs `KR500`)**: 한수원 기준 200L 드럼은 내용물에 따라 `105~500 kg`까지 분포합니다. `KUKA KR 210 R2700`(도달거리 `2696 mm`, 정격 `210 kg`)은 림 클램프 무게(`~30 kg`)를 제외하면 **순수 드럼 `180 kg` 이하(잡고체·압축 폐기물 주력 라인)**에 적합하며, `180 kg` 초과 고화 드럼 유입 시 `SAFETY_STOP`으로 차단합니다. 실제 현장에서 `350~500 kg` 시멘트 고화 드럼까지 일괄 자동화할 경우 동일 제어 아키텍처에 하드웨어만 **`KUKA KR500` 계열 또는 오버헤드 크레인**으로 스케일업합니다.

### 1.2 외관 불량 · 등급 표식 · 적정 도메인 랜덤화 기준

| 항목 | 적용 기준 | 비고 |
|---|---|---|
| **외관 불량 4종 (YOLO 학습)** | `drum_normal`, `drum_dented_corroded`, `drum_leaking`, `drum_label_damaged` (+ 저장고 `fallen_drum`, `floor_leak`) | 명확한 PBR 텍스처 + 형태 변형 적용 |
| **드럼 외관 표식 3종 & 법령 기준 (OpenCV/AprilTag + 가상 선량계)** | ① **고유 ID(`AprilTag`)** → 전산 DB 서류 조회 키<br>② **준위(=등급) 색상 띠**: **빨강=중준위(`A`: `0.5~2.0 mSv/h`)**, **노랑=저준위(`B`: `0.1~0.5 mSv/h`)**, **초록=극저준위(`C`: `0.01~0.1 mSv/h`)**<br>③ **방사선 표지(삼엽 마크)** PBR 텍스처 | **원안위 고시 제2025-11호** 기준 법적 분류는 핵종별 농도(`Bq/g`)이며 무게로 분류 불가 → 대표 감마 핵종 **`Cs-137` 단일 가정**으로 표면선량률(`mSv/h`)과 농도 준위를 1:1 매핑 |
| **라벨-실측 불일치 처리 (실측 우선 재분류)** | 외관 정상 · 중량 `105~180kg` · 선량 `≤ 2.0 mSv/h`인데 **표기 준위 ≠ 실측 준위**인 경우 *(저준위 표기→실측 중준위, 중준위 표기→실측 저준위 양방향 동일)* → **오버팩 미투입, 실측 선량 준위 `Bay A/B/C`로 자동 재분류(`RECLASSIFIED_PASS`)** | 이력 로그·관제 UI에 `LABEL_MISMATCH_RECLASSIFIED` 경보 기록(재라벨링 대상). `320L` 오버팩은 파손·부식·누설·라벨 판독 불가·**`> 2.0 mSv/h` 초과** 등 실제 격리가 필요한 경우에만 투입 |
| **입고 스폰 방식 (이전 공정 은닉)** | 컨베이어 시작 끝단(`X=-7.2m`) **불투명 차폐 반입 터널 내부**에서 1개씩 스폰 후 컨베이어 진출 | 검사대 공석 + `SAFETY_STOP` 해제 시에만 투입(충돌·적체 방지), 시드 고정으로 100회 비교 재현 |
| **적정 도메인 랜덤화** | 조명 `±20%`, 드럼 위치 `±40 mm`, 회전각 `0°~360°`, 카메라 각도 `±3°` | 과도한 왜곡 배제, 실제 실내 공장 변동 폭만 반영 |
| **가상 센서 현실화** | 가상 선량계(역제곱 + 오버팩 차폐 `0.1x`) & 컨베이어 저울에 **`±2%` 경량 노이즈** | 카메라·LiDAR 인위적 노이즈 주입 불필요 |

### 1.3 Sim-to-Real 대비 산업 안전 규율 & 인터록 6종 (Safety-by-Design)

| 안전 규율 항목 | 실제 산업 표준 / 근거 | 시뮬레이션 적용 상세 |
|---|---|---|
| **① Clean/Quarantine & 등급 혼적 차단** | 방사선 구역 교차 오염 · 혼적 금지 | `SafetyGuard`가 부적합 드럼의 `Clean` 배정 및 **서로 다른 등급(`A/B/C`)의 동일 팔레트 혼적을 원천 차단** |
| **② 셀 안전 펜스 & 핸드오프 인터록** | ISO 10218 (산업용 로봇 방호) | `KUKA #1·#2` 셀 안전 펜스 + **`Forklift B`가 팔레트 도크 진입 중에는 해당 KUKA 동작 일시 정지** |
| **③ 1단 4드럼 일괄 운반 · 스트랩 · 감속** | 지게차 전복 방지 수칙 | 적합 드럼 **1단 `2×2`(4드럼, ~745kg) 스트랩 고정** 일괄 운반(왕복 75% 절감), 2단 주행 금지, 빈 차 `1.0 m/s` → **적재 시 `0.5 m/s` 감속** *(부적합은 대기 없이 1개 즉시 격리)* |
| **④ 차폐 게이트 단일 통행 락** | 차폐 구역 출입 통제 | `Clean Gate` / `Quarantine Gate` 동시 1대 통행(`Zone Lock`) |
| **⑤ 과적 · 고선량 · 파지 실패 · 무충격 안착 · 만석 비상정지** | KORAD 인수 기준 · Fail-Safe 인터록 | 중량 **`180kg` 초과**(그리퍼 포함 `KR210` 210kg 한계), 림 클램프 잠금 미확인, 전 구역 만석 시 입고 즉시 정지(`SAFETY_STOP`) + **표면선량률 `2.0 mSv/h` 초과 시 즉시 `320L` 오버팩 격리** + **오버팩 투입 시 `0.05 m/s` 저속 바닥 접촉 후 해제(낙하 `0 mm`)** |
| **⑥ 인수검사 이력 추적 & ALARA** | 원안위 고시 제2025-11호 · KORAD 관리 기준(`20 mSv/yr`, 법정 `50 mSv/yr`) | 방폐물 검사 작업자 예측 피폭(**연 `3.39 mSv`**, 원전 종사자 평균 `0.5 mSv`의 **약 7배**)을 무인화로 저감 + 드럼별 전 생애 이력(JSONL/CSV) 및 절감 피폭량(`mSv`) 자동 집계 |

### 1.4 오류 · 충돌 · 디버깅용 통합 로그 파일 설계

시뮬레이션 디버깅(파지 실패, 오버팩 벽면 충돌, Nav2 경로 막힘, ROS 2 통신 타임아웃)과 정량 검증을 위해 **모든 노드와 시뮬레이터가 공통 규격의 로그 파일을 `logs/`에 자동 저장**하도록 구현합니다.

| 로그 파일 | 형식 | 기록 대상 및 필수 필드 | 주요 활용처 |
|---|---|---|---|
| **`logs/system_debug.log`** | 텍스트 (레벨별 `INFO/WARN/ERROR`) | `timestamp`, `node_name`, `robot_id`, `state/phase`, `message`, `traceback` | ROS 2 노드 예외, Action 타임아웃, 상태 머신 전이 추적 |
| **`logs/collision_error.jsonl`** | JSON Lines (이벤트 단위) | `timestamp`, `event_type` (`COLLISION`/`GRASP_FAIL`/`PATH_BLOCKED`/`INTERLOCK`/`OVERLOAD`), `robot_id`, `object_pair` (예: `drum_04 ↔ overpack_wall_03`), `contact_force_n`, `pose_world`, `joint_positions`, `snapshot_path` | **물리 충돌 · 드럼 끼임 · 파지 미끄러짐의 정확한 시점·좌표·관절각 역추적** 및 안전성 KPI(충돌 횟수) 자동 집계 |
| **`logs/drum_audit_log.jsonl` / `.csv`** | JSONL + CSV | `timestamp`, `drum_id`, `defect_class`, `label/dose_grade`, `weight_kg`, `dose_msvh`, `result`, `target_zone/slot`, `alara_saved_msv` | 드럼 전 생애 이력 관리 및 Baseline 비교 실험 리포트 생성 |

> **디버깅 규칙**: 충돌(`COLLISION`) 또는 비상정지(`SAFETY_STOP`) 발생 시 직전 관절 상태(`joint_positions`)·로봇 좌표(`pose_world`)·카메라 스냅샷 경로를 함께 기록해, 시뮬레이션을 재현하지 않아도 원인을 즉시 특정할 수 있게 합니다.

### 1.5 개인 PC(디버깅) ↔ GPU PC(테스트) GitHub 작업 인수인계 규칙

코드 수정·디버깅은 **개인 PC**에서, Isaac Sim 물리·센서 시뮬레이션 실행은 **GPU PC**에서 GitHub(`yongsoo` 브랜치)로 오가며 진행하므로, **매 `push` 직전에 아래 내용을 간단히 정리**해 컨텍스트 단절과 중복 테스트를 방지합니다 (`HANDOFF.md` 또는 `WORKLOG.md` 최상단 + 커밋 메시지).

- **개인 PC → GPU PC (`push` 전 필수 정리)**:
  1. **직전 수정 요약**: 변경한 파일 경로와 핵심 수정 내용 (1~3줄)
  2. **GPU PC 테스트 항목**: 실행할 정확한 명령어, 확인할 정상 동작 기준 (예: `KUKA KR210` DOF 출력, 오버팩 바닥 안착 시 충돌 0건, 4대 동시 구동 FPS)
  3. **가져올 결과물**: 실패/이상 시 개인 PC로 공유할 로그(`logs/collision_error.jsonl`, `logs/system_debug.log` 발췌 또는 터미널 출력)
- **GPU PC → 개인 PC (테스트 직후 필수 정리)**:
  1. **테스트 결과 (PASS / FAIL)** 및 발생 증상 한 줄 요약
  2. **관측 수치 · 오류 로그**: 충돌 좌표·관절각·FPS·에러 메시지를 기록해 개인 PC에서 즉시 원인 분석 및 디버깅 착수

### 1.6 가상 방사능 필드 (Radiation Field) 모델링

몬테카를로 입자 시뮬레이션 같은 과설계 없이, 순수 Python 해석식 기반의 **실시간 2D/3D 가상 방사능 필드**를 `nuclear_sim_bridge`에서 연산해 계측·순찰·시각화를 하나로 연결합니다.

- **다중 선원 중첩 & 차폐 계산식**:
  $$D(\mathbf{p}) = D_{\text{bg}} + \sum_{i} \frac{S_i \cdot \alpha_{\text{overpack},i} \cdot \beta_{\text{wall},i}}{\max(r_i, r_{\min})^2} + \mathcal{N}(0, \sigma^2)$$
  - **점선원($S_i$)**: 시설 내 모든 활성 드럼(`2×2` 적재 4드럼 합산 포함)과 돌발 `floor_leak` 지점을 동적 선원으로 등록 (`r_min = 0.30 m`, 자연 배경 $D_{\text{bg}} = 0.0002\text{ mSv/h}$, 경량 노이즈 $\pm 2\%$)
  - **오버팩 차폐($\alpha_{\text{overpack}}$)**: `320L` 차폐 오버팩 밀봉 시 `0.10x` 즉시 적용 (표면 선량 90% 감쇠 검증)
  - **콘크리트 격벽 차폐($\beta_{\text{wall}}$)**: 선원과 측정점 사이 선분이 중앙 콘크리트 차폐 격벽 또는 Clean/Quarantine 분리벽을 통과할 때마다 `0.05x` 감쇠 적용 → **2-라인 차폐 구조의 물리적 효과**를 수치로 입증
- **연동 센서 및 시각화**:
  - **입고 선량 게이트**: 컨베이어 검사대 좌표에서 드럼 표면 선량률 측정 → 등급(`A/B/C`) 및 라벨 불일치 판정
  - **`Nova Carter` 순찰 가상 선량계**: 주행 중인 로봇 현재 좌표의 필드 값을 실시간 샘플링해 **저장고 누적 선량 경고(`≥ 2.0 mSv/h`)** 및 **바닥 누설 핫스팟 확인**
  - **실시간 히트맵 토픽 (`/sim/radiation_field_grid`)**: `0.25 m` 격자 `nav_msgs/OccupancyGrid`를 `2 Hz`로 발행해 `RViz2`·관제 UI에서 오버팩 밀봉 전후 및 누설 구역 선량 분포를 즉시 시각화

---

## 2. 계층별 적정 기술 스택 맵 (과설계 X · 부족 X)

| 작업 | 선택 기술 (적정 수준) | 배제한 과설계 / 부족한 기술 | 실행 위치 |
|---|---|---|---|
| **시뮬레이션 & 물리** | `Isaac Sim 5.1` (`isaacsim.core.api`, `ros2_bridge`) | 실물 중량 무시한 축소 모형 (부족 X) | 공용 GPU PC A |
| **로봇팔 제어 (`KUKA #1·#2`)** | Isaac Sim 내장 **`Lula IK / RMPflow`** + 상단 클램프 | `MoveIt 2` 풀 셋업(과설계 X) · 고정 각도 하드코딩(부족 X) | 공용 GPU PC A ↔ 개인 PC |
| **지게차 자율주행 (`Forklift B`)** | **`ROS 2 Nav2`** (`SmacPlannerHybrid` Ackermann + 적재 감속) + `LiDAR` | End-to-End RL 주행(과설계 X) | 개인 PC ↔ GPU PC A |
| **저장고 순찰 (`Nova Carter`)** | **`ROS 2 Nav2`** (`Waypoint Follower` + `AMCL`) | 평지 저장고에 12관절 사족보행 RL(과설계 X) | 개인 PC ↔ GPU PC A |
| **비정형 외관 · 누설 탐지** | **`YOLOv8n`** (`ultralytics`, Replicator 600~900장) | OpenCV 임계값 단독 사용(조명 변화 오탐 — 부족 X) | 공용 GPU PC B |
| **등급 표식 & 3D 파지 좌표** | **`OpenCV HSV` + `apriltag_ros`** + Depth/`tf2_ros` + `minAreaRect` | 등급 YOLO 학습 / 6D Pose 딥러닝 / 수동 캘리브레이션(과설계 X) | 공용 GPU PC B / 개인 PC |
| **가상 중량 · 선량 & 방사능 필드** | 순수 Python ROS 2 노드 (다중 선원 역제곱 + 오버팩/콘크리트벽 차폐 + `±2%` 노이즈 + `OccupancyGrid` 히트맵) | 몬테카를로 입자 시뮬레이션 · 카메라/LiDAR 인위적 노이즈 주입(과설계 X) | 개인 PC |
| **판정 · 돌발 복구 · 안전 인터록** | **100% 결정론적 Python 관제 (`RuleValidator + Recovery FSM + SafetyGuard`)** | 외부 LLM/VLM API (지연·환각 위험, 원전 제어 부적합 — 과설계 X) | 개인 PC |
| **관제 모니터링 · 누설 알람** | **`RViz2` + 경량 `Streamlit` (또는 터미널+CSV 로그)** | 커스텀 풀스택 웹 프론트엔드(과설계 X) | 개인 PC |

---

## 3. 유지보수성 · 효율성 기반 2-라인 물리 분리 월드 레이아웃

```mermaid
flowchart LR
    subgraph Left["좌측 구역 (입고 · 전수검사 · 재포장)"]
        Tunnel["차폐 반입 터널 (내부 1개씩 스폰)"] --> Conv["입고 컨베이어 (저울 + 선량 게이트)"] --> K1["KUKA KR210 #1 + 손목 D455 (다각도 스캔 · 분류)"]
        K1 -- "적합 (PASS · 등급별 2×2 4드럼)" --> CleanDock["적합 팔레트 도크 A / B / C (혼적 금지)"]
        K1 -- "부적합 (FAIL · 즉시 분기)" --> RepackRail["부적합 이송 레일"]
        RepackRail --> K2["Zone 2: KUKA KR210 #2 (320L 오버팩 밀봉 전담)"]
        K2 --> QuarDock["격리 팔레트 도크 (1개 즉시 출고)"]
    end

    subgraph Gate["중앙 콘크리트 차폐 격벽"]
        CG["Clean Gate (적합 전용)"]
        QG["Quarantine Gate (격리 전용)"]
    end

    subgraph Right["우측 구역 (차폐 임시저장고 — 중앙 분리벽 격리)"]
        CL["Clean Lane (Forklift B 4드럼 일괄 운반)"] --> BayABC["차폐 저장고 A(중준위) / B(저준위) / C(극저준위)"]
        QL["Quarantine Lane (Nova Carter 상시 순찰)"] --> BayQ["격리 보관고 Q1(주) / Q2(예비)"]
        CL -. "우측 끝 횡단 통로 (통로 차단 우회 · 정비)" .- QL
    end

    CleanDock --> CG --> CL
    QuarDock --> QG --> QL
```

---

## 4. 전체 ROS 2 워크스페이스 & 모듈 구조

### 4.1 디렉터리 트리
```text
rokey_project_b1_pjt3/
├── config/
│   ├── drum_specs.yaml
│   ├── facility_zones.yaml
│   ├── nav2_forklift.yaml
│   ├── nav2_patrol.yaml
│   └── weights/
│       └── nuclear_drum_yolov8n.pt
├── scene/
│   ├── main_world.usd
│   ├── env_facility_2lane.usd
│   ├── cell_inspection_kuka1.usd
│   ├── cell_overpack_kuka2.usd
│   └── assets_drums_packs.usd
├── logs/                            # 실행 시 자동 생성 (.gitignore 제외)
│   ├── system_debug.log
│   ├── collision_error.jsonl
│   └── drum_audit_log.csv
├── HANDOFF.md                       # 개인 PC ↔ GPU PC 직전 수정·테스트 인수인계 메모
├── WORKLOG.md                       # 누적 작업·시행착오 기록
└── src/
    ├── nuclear_interfaces/
    ├── nuclear_sim_bridge/
    ├── nuclear_vision/
    ├── nuclear_arm_control/
    ├── nuclear_fleet_nav/
    └── nuclear_manager/
```

### 4.2 폴더 · 패키지별 역할 및 담당

| 위치 / 패키지 | 담당 | 주요 파일 및 역할 |
|---|---|---|
| **`config/`** | 공통 (Day 1 동결) | `drum_specs.yaml`(규격·중량·4드럼 배치·안전 규율), `facility_zones.yaml`(2-라인·A/B/C 팔레트 도크·슬롯 좌표), `nav2_*.yaml`, YOLO 가중치 |
| **`scene/`** | 구역별 Reference 분리 | `main_world.usd`(최상위 조합), `env_facility_2lane.usd`, `cell_inspection_kuka1.usd`, `cell_overpack_kuka2.usd`, `assets_drums_packs.usd` |
| **`nuclear_interfaces`** | 팀원 5 | `msg/`(5종: `DrumInspection`, `DoseReading`, `SortDecision`, `PatrolAlert`, `FacilityState`), `srv/`(2종), `action/`(4종: `ForkliftTransport` 4드럼 배치·스트랩 포함) |
| **`nuclear_sim_bridge`** | 팀원 1 | `facility_spawner.py`, `virtual_scale_node.py`(`±2%`), `virtual_dosimeter_node.py`(다중 선원 방사능 필드 · 오버팩 `0.1x`/차폐벽 `0.05x` · `/sim/radiation_field_grid` 2Hz 히트맵), **PhysX 충돌 감지 이벤트 퍼블리셔** |
| **`nuclear_vision`** | 팀원 4 | `eye_in_hand_scanner.py`, `yolo_defect_node.py`(6클래스), `grade_pose_estimator.py`(OpenCV/AprilTag + `tf2`), `replicator_sdg.py` |
| **`nuclear_arm_control`** | 팀원 3 | `kuka_lula_controller.py`(Lula IK + 클램프 + 핸드오프 인터록), `sorter_arm_node.py`(팔 #1), `overpack_arm_node.py`(팔 #2) |
| **`nuclear_fleet_nav`** | 팀원 2 | `forklift_controller.py`(Nav2 Ackermann + 4드럼 스트랩 + 적재 감속 `0.5m/s`), `patrol_controller.py`(Nova Carter), `traffic_zone_lock.py` |
| **`nuclear_manager`** | 팀원 5 | `rule_validator.py`(2×2 배치 버퍼 + 즉시 격리), `recovery_fsm.py`(횡단 통로 우회·만석·누적 복구), `safety_guard.py`(혼적·교차 차단), `audit_logger.py`(**오류·충돌·디버깅·이력 통합 로거**), `monitor_ui.py` |

---

## 5. 노드 간 통신 및 핵심 동작 흐름

```mermaid
sequenceDiagram
    participant Sim as 컨베이어/가상계측
    participant A1 as KUKA #1 (스캔·분류)
    participant Vis as Vision (YOLO+OpenCV)
    participant Mgr as RuleValidator + SafetyGuard
    participant A2 as KUKA #2 (오버팩)
    participant Fk as Forklift B

    Sim->>Mgr: 차폐 반입 터널 1개 스폰 → 컨베이어 검사대 도착 + 중량(kg) + 선량률(mSv/h)
    Mgr->>A1: 다각도 스캔 실행 (상면 1점 + 측면 3점)
    A1->>Vis: 각 시점 RGB-D + /tf 전달
    Vis-->>Mgr: 외관 불량(YOLO) + 표기 등급(OpenCV) + world 3D 좌표
    Mgr->>Mgr: 결정론 검증 (외관 · 중량 105~180kg · 선량 ≤2.0mSv/h · 표기/실측 대조)
    alt 적합 또는 실측 기준 등급 정정 (PASS / RECLASSIFIED_PASS — 2×2 4드럼)
        Mgr->>A1: 실측 선량 준위(A/B/C) 전용 팔레트 빈 슬롯(0..3) 적재 *(불일치 시 정정 경보 로그)*
        A1-->>Mgr: 적재 완료
        opt 해당 등급 팔레트 4드럼(2×2) 만재 도달 시
            Mgr->>Fk: 스트랩 고정 → Clean 통로(0.5m/s) → Bay A/B/C 4드럼 일괄 이송
        end
    else 부적합 (FAIL — 파손·누설·라벨 훼손·>2.0mSv/h 초과 → 1개 즉시 격리)
        Mgr->>A1: 부적합 레일로 즉시 분기 (Quarantine Line)
        A1-->>Mgr: 분기 완료
        Mgr->>A2: 320L 차폐 오버팩 저속 바닥 안착(0.05m/s, 낙하 0mm) 및 격리 팔레트 적재
        A2-->>Mgr: 오버팩 완료 (선량 0.1배 감쇠 확인)
        Mgr->>Fk: Quarantine 통로(0.5m/s) → 격리 구역 Q1(만석 시 Q2) 즉시 이송
    end
```

### 저장고 순찰 & 돌발 대응 (결정론 FSM)
- **바닥 누설 (`floor_leak`)**: `Nova Carter` 안전 거리 정지 + 스냅샷 저장 → 관제 모니터에 위치·사진·선량 **경고 알람** 발행 + 해당 구역 진입 제한 표시
- **통로 장애물**: 부분 장애물 → `Forklift B` Nav2 실시간 우회 / 완전 차단 → `Recovery FSM`이 동측 **횡단 통로(Cross-Aisle)** 우회 경유지 자동 할당
- **구역 만석 & 누적**: `Q1` 만석 → `Q2` 자동 전환 / `Q1+Q2` 또는 전 구역 만석 → **입고 안전 인터록(`SAFETY_STOP`)**

---

## 부록. 개인 PC ↔ GPU PC Git 커밋 이력 구분 팁 (필요시 선택 적용)

동일한 개인 브랜치에서 개인 PC(디버깅·수정)와 공용 GPU PC(시뮬레이션 테스트)를 오가며 작업할 때, 어느 PC에서 올린 커밋인지 구분이 필요하면 아래 방법을 선택 적용할 수 있습니다.

1. **PC별 로컬 `user.name` 분리 (자동 기록)**: `user.email`은 GitHub 계정 이메일 그대로 유지하고 저장소별 `user.name`만 구분합니다.
   ```bash
   # 개인 PC (레포 폴더 내 1회 설정)
   git config --local user.name "<이름>-pc"

   # 공용 GPU PC (팀원별 별도 clone 폴더 내 1회 설정)
   git config --local user.name "<이름>-gpu"
   git config --local user.email "<GitHub 계정 이메일>"
   ```
2. **커밋 메시지 태그 병행 (한눈에 확인)**: `git log --oneline`에서 바로 보이도록 `[pc]` / `[gpu]` 태그를 붙입니다.
   - 예: `fix(arm)[pc]: 오버팩 하강 속도 조정` / `test(sim)[gpu]: poc1 안착 확인 및 USD 저장`
3. **공용 GPU PC 폴더 분리**: 여러 팀원이 같은 GPU PC를 공유할 경우, 동일 폴더 대신 팀원별 별도 폴더에 클론해 `--local` 설정이 섞이지 않도록 합니다.
