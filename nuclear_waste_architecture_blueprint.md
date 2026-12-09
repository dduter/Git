# 방사능 폐기물 처리 로봇 — 팀 배포용 최종 아키텍처 · 운영 청사진

> [!IMPORTANT]
> **확정 범위 (Scope Freeze)**
> **반입(차폐 터널 자동 공급) → 전수검사(중량 · 선량 · 90°×4 턴테이블 + Eye-in-Hand 스캔) → 적합/실측 재분류/재포장 분기 → 적합 `2×2`(4드럼) 자동 결속 일괄 운반 & 부적합 `320L` 오버팩(자동 공급 터널) 밀봉 후 즉시 격리 → Clean/Quarantine 2-통로 분리 이송(제염 체크포인트 포함) → 임시보관 → 저장고 정기 순찰(전도/이탈 · 이상 선량 · 통로 장애물)**
>
> **명시적 제외 범위**: **매립 및 모든 영구 처분 공정(동굴·표층·매립형 처분)**, 외부 LLM/VLM API, X선 투시·핵종 시료 채취, HIC 대형 용기, 곡면 OCR, **순찰 중 바닥 누수 및 이송 중 드럼 전도/내용물 유출 예외**는 범위에서 완전 제외합니다.

### 최종 시연 플로우
`차폐 반입 터널 200L 드럼 1개씩 순차 스폰(시드 고정) → 컨베이어 진입` → `검사대 전수검사 (저울 중량 + 선량 게이트 + 90°×4 턴테이블 & 팔 #1 손목 D455 2자세 촬영)` → `결정론 판정` → **[적합 / 실측 재분류]** `팔 #1이 실측 준위별 팔레트(A/B/C)에 2×2(4드럼) 적재 → 4개 만재 시 자동 결속 후 Forklift B Clean 통로 일괄 이송 → 차폐 임시저장고 A/B/C 보관` / **[부적합]** `팔 #1이 부적합 이송 → 팔 #2가 오버팩 자동 공급 터널에서 격리 팔레트 위에 대기 중인 빈 320L 오버팩에 200L 드럼 무충격 바닥 안착(0.05m/s) → 320L 뚜껑 밀봉(선량 0.10x) → Forklift B 즉시 출고 → Q1/Q2 보관 → Quarantine Gate 제염 체크포인트(3초) 복귀` → `Nova Carter 저장고 상시 순찰 (전도 드럼 · 구역 이상 선량 · 통로 장애물 탐지 및 우회)`

---

## 1. 취급 용기 규격 · 실물 중량 · 산업 안전 규율 (Sim-to-Real 대비)

### 1.1 취급 대상 3종 규격 및 물리 설정 기준

| 대상 | 실제 규격 (mm) · 공식 코드 | 시뮬레이션 실물 질량 | 충돌체(Collider) · 공급 & 파지 기준 | 피해야 할 설정 |
|---|---|---|---|---|
| **200L 표준 드럼** *(잡고체·압축 DAW 대상)* | 외경 `Ø600 × H 884`<br>**`DOT-17H`** *(IP-2형 운반용기)* | 빈 드럼 **22 kg** (한수원 기준)<br>실물 **105 ~ 180 kg** *(그리퍼 ~30kg 포함 `KR210` 210kg 이내; 초과 시 `SAFETY_STOP` → 고하중 `KR500`/크레인 이관)* | `Rigid Body` + `Convex Hull`, **기계식 상단 드럼 림 클램프** *(실물 레퍼런스: Liftomatic Parrot-Beak® / Morse 92 Series, Isaac Sim 내부 `Surface Gripper` 체결)* | 진공 흡착 단독(부식 드럼 누설·정전 낙하 위험), 시멘트 고화 드럼(`350~500kg`)을 `KR210`으로 무리하게 취급, `M0609` 파지 |
| **320L 차폐 오버팩 + 뚜껑(Lid)** | 외경 `Ø713` (내경 `Ø680`) × `H 955`<br>**`UN 1A2 / UN 1A2T`** *(IP-2형)* | 빈 본체 **35 kg** + 뚜껑 **5 kg**<br>*(밀봉 후 총 `145~220 kg`)* | **불투명 오버팩 자동 공급 터널**에서 **격리 팔레트 위에 올려진 빈 본체 + 옆 거치대 뚜껑**을 이벤트 기반으로 1세트씩 자동 공급 → `KUKA #2`는 **200L 저속 바닥 안착(`0.05 m/s`, 낙하 `0 mm`) → 뚜껑 덮기 밀봉**만 수행 *(무거운 220kg 오버팩 재이송 불필요!)* | 기본 `Convex Hull`(입구 막힘), 공중 낙하 투입, 뚜껑 없는 미밀봉 이송, 빈 오버팩 수동 조달/재이송 구현 |
| **임시보관 운반 팔레트 (`2×2` 4드럼)** | 팔레트 `1300 × 1300 × 150` | 팔레트 **25 kg**<br>4드럼 만재 총 **~625~745 kg** | 포크 삽입구 2개 개방 + **4구 고정 테두리(턱)** + **자동 결속 프레임(Auto-Clamp Dock)** *(4드럼 만재 시 자동 잠금 `FixedJoint`)*, 마찰 `0.85` | 단일 `Box Collider`, 2단 적재 주행(전복 위험), 수동 결속 가정 |

> **로봇 가반하중 고증 (`KUKA KR210` vs `KR500`)**: 한수원 기준 200L 드럼은 내용물에 따라 `105~500 kg`까지 분포합니다. `KUKA KR 210 R2700`(도달거리 `2696 mm`, 정격 `210 kg`)은 림 클램프(`~30 kg`)를 제외하면 **순수 드럼 `180 kg` 이하(잡고체·압축 폐기물 주력 라인)**에 적합하며, `180 kg` 초과 고화 드럼 유입 시 `SAFETY_STOP`으로 차단합니다. `320L` 오버팩은 자동 공급 터널에서 격리 팔레트 위에 바로 대기하므로 `KUKA #2`도 `180 kg` 이하 200L 드럼과 `5 kg` 뚜껑만 들어 올려 가반하중을 완벽히 준수합니다. 실제 현장에서 `350~500 kg` 시멘트 고화 드럼까지 일괄 자동화할 경우 동일 제어 아키텍처에 하드웨어만 **`KUKA KR500` 또는 오버헤드 크레인**으로 스케일업합니다.

### 1.2 외관 불량 · 드럼 표식 · 자동 재분류 · 스캔 기준

| 항목 | 적용 기준 | 비고 |
|---|---|---|
| **YOLO 외관 · 순찰 5클래스** | 입고 검사 4종: `drum_normal`, `drum_dented_corroded`, `drum_leaking`(외관 얼룩/부적합), `drum_label_damaged`<br>저장고 순찰 1종: `fallen_drum`(전도/슬롯 이탈) | 순찰 중 바닥 누수(`floor_leak`)·이송 중 전도 유출 예외는 제외 |
| **드럼 외관 표식 3종 & 법령 기준 (OpenCV/AprilTag + 전산 DB + 가상 선량계)** | ① **고유 ID(`AprilTag`)** → 발생지 핵종분석 전산 DB(`Cs-137` 농도 `Bq/g`) 조회 키<br>② **준위(=등급) 색상 띠**: **빨강=중준위(`A`: `≥ 1.11×10⁶ Bq/g`)**, **노랑=저준위(`B`: `10 ~ 1.11×10⁶ Bq/g` 미만)**, **초록=극저준위(`C`: `0.1 ~ 10 Bq/g` 미만)** *(자체처분 `< 0.1 Bq/g`)*<br>③ **방사선 표지(삼엽 마크)** PBR 텍스처 | **분류와 차폐의 완전 분리 (법령 정석)**:<br>• **준위 분류(`A/B/C`)**: **원안위 고시 제2025-11호** 실제 `Cs-137` 농도(`Bq/g`)를 `AprilTag` 전산 DB(`waste_manifest_db`)에서 조회해 판정<br>• **차폐 격리(`320L` 오버팩)**: 가상 선량계 실측 표면선량률로 별도 판정 — KORAD `WAC-SIL`·전용운반 상한은 `10.0 mSv/h`이나, 본 시스템은 **일반 운반물 법정 한도(`2.0 mSv/h`, 「방사성물질등의 포장 및 운반에 관한 규정」)**를 보수적 사내 ALARA 차폐 기준으로 적용하여 고선량 중준위 폐필터(`> 2.0 mSv/h`) 등을 즉시 오버팩 격리 |
| **라벨-DB 불일치 처리 (핵종 DB 우선 재분류)** | 외관 정상 · 중량 `105~180kg` · 선량 `≤ 2.0 mSv/h`인데 **표기 색상 띠 ≠ 전산 DB 핵종분석 준위(`Bq/g`)**인 경우 *(저→중, 중→저 양방향 동일)* → **오버팩 미투입, DB 공식 준위 `Bay A/B/C`로 자동 재분류(`RECLASSIFIED_PASS`)** | 이력 로그·관제 UI에 `LABEL_MISMATCH_RECLASSIFIED` 경보 기록(재라벨링 대상). `320L` 차폐 오버팩은 파손·부식·외관 누설·라벨 판독 불가·**표면선량률 `> 2.0 mSv/h` 초과(고선량 중준위 폐필터 등)**처럼 실제 차폐·격리가 필요한 경우에만 투입 |
| **360° 무사각지대 스캔 방식** | 검사대 **90°×4 회전 턴테이블** + `KUKA #1` 손목 `D455` **상면 1자세 + 측면 1자세 고정 촬영** | 로봇팔이 드럼 뒤편을 돌아다닐 필요 없이 사각지대 `0%` & IK 실패 최소화 |
| **입고 · 오버팩 자동 공급 터널** | ① 입고: 컨베이어 끝단(`X=-7.2m`) **불투명 차폐 반입 터널** 내부 1개씩 스폰<br>② 재포장: `KUKA #2` 옆 **불투명 오버팩 자동 공급 터널**에서 격리 팔레트 위 빈 `320L` + 뚜껑 1세트씩 스폰 | 검사대/오버팩 도크 공석 + `SAFETY_STOP` 해제 시에만 이벤트 스폰(충돌 방지, 시드 고정 100회 재현) |
| **적정 도메인 랜덤화 & 가상 센서** | 조명 `±20%`, 드럼 위치 `±40 mm`, 회전각 `0°~360°`, 카메라 각도 `±3°` / 가상 저울·선량계 **`±2%`** 경량 노이즈 | 카메라·LiDAR 인위적 노이즈 주입 불필요 |

### 1.3 Sim-to-Real 대비 산업 안전 규율 & 인터록 6종 (Safety-by-Design)

| 안전 규율 항목 | 실제 산업 표준 / 근거 | 시뮬레이션 적용 상세 |
|---|---|---|
| **① Clean/Quarantine 분리 · 등급 혼적 차단 · 제염 체크포인트** | 방사선 구역 교차 오염 · 혼적 금지 | `SafetyGuard`가 부적합 드럼의 `Clean` 배정 및 **서로 다른 등급(`A/B/C`)의 동일 팔레트 혼적을 원천 차단**. 지게차는 **뚜껑 밀봉 완료된 `320L` 오버팩**만 운반하고, `Quarantine Gate` 출구 **자동 제염/표면오염 체크포인트(3초 정지)** 통과 후 복귀 |
| **② 셀 안전 펜스 & 핸드오프 인터록** | ISO 10218 (산업용 로봇 방호) | `KUKA #1·#2` 셀 안전 펜스 + **`Forklift B`가 팔레트 도크 진입 중에는 해당 KUKA 동작 일시 정지** |
| **③ 1단 4드럼 자동 결속 · 일괄 운반 · 감속** | 지게차 전복 방지 수칙 | 적합 드럼 **1단 `2×2`(4드럼, ~625~745kg) 자동 결속 도크(Auto-Clamp)** 일괄 운반(왕복 75% 절감), 2단 주행 금지, 빈 차 `1.0 m/s` → **적재 시 `0.5 m/s` 감속** *(부적합은 대기 없이 1개 즉시 격리)* |
| **④ 차폐 게이트 단일 통행 락** | 차폐 구역 출입 통제 | `Clean Gate` / `Quarantine Gate` 동시 1대 통행(`Zone Lock`) |
| **⑤ 과적 · 고선량 · 파지 실패 · 무충격 안착 · 만석 비상정지** | 방사성물질 포장·운반 규정(일반 `2.0` / 전용운반·KORAD `WAC-SIL` `10.0 mSv/h`) · Fail-Safe 인터록 | 중량 **`180kg` 초과**, 림 클램프 잠금 미확인, 전 구역 만석 시 입고 즉시 정지(`SAFETY_STOP`) + **보수적 사내 ALARA 차폐 기준(일반 운반물 법정 한도 `2.0 mSv/h`) 초과 시 즉시 `320L` 오버팩 밀봉 격리** + **오버팩 투입 시 `0.05 m/s` 저속 바닥 접촉 후 해제(낙하 `0 mm`) → 뚜껑 밀봉** |
| **⑥ 인수검사 이력 추적 & ALARA** | 원안위 고시 제2025-11호 · KORAD 관리 기준(`20 mSv/yr`, 법정 `50 mSv/yr`) | 방폐물 검사 작업자 예측 피폭(**연 `3.39 mSv`**, 원전 종사자 평균 `0.5 mSv`의 **약 7배**)을 무인화로 저감 + 드럼별 전 생애 이력(JSONL/CSV) 및 절감 피폭량(`mSv`) 자동 집계 |

### 1.4 오류 · 충돌 · 디버깅용 통합 로그 파일 설계

모든 노드와 시뮬레이터는 공용 유틸(`nuclear_manager/debug_logger.py`, `audit_logger.py`)을 통해 아래 규격으로 `logs/`에 자동 저장합니다.

| 로그 파일 | 형식 | 기록 대상 및 필수 필드 | 주요 활용처 |
|---|---|---|---|
| **`logs/system_debug.log`** | 텍스트 (`INFO/WARN/ERROR`) | `timestamp`, `node_name`, `robot_id`, `state/phase`, `message`, `traceback` | ROS 2 노드 예외, Action 타임아웃, 상태 머신 전이 추적 |
| **`logs/collision_error.jsonl`** | JSON Lines (이벤트 단위) | `timestamp`, `event_type` (`COLLISION`/`GRASP_FAIL`/`PATH_BLOCKED`/`INTERLOCK`/`OVERLOAD`), `robot_id`, `object_pair`, `contact_force_n`, `pose_world`, `joint_positions`, `snapshot_path` | **물리 충돌 · 드럼 끼임 · 파지 미끄러짐의 정확한 시점·좌표·관절각 역추적** 및 충돌 횟수 KPI 집계 |
| **`logs/drum_audit_log.jsonl` / `.csv`** | JSONL + CSV | `timestamp`, `drum_id`, `defect_class`, `label/dose_grade`, `weight_kg`, `dose_msvh`, `result`, `target_zone/slot`, `alara_saved_msv` | 드럼 전 생애 이력 관리 및 Baseline 비교 실험 리포트 생성 |

### 1.5 개인 PC(디버깅) ↔ GPU PC(테스트) GitHub 작업 인수인계 규칙

- **개인 PC → GPU PC (`push` 전 `HANDOFF.md` + 커밋 메시지 정리)**: ① 직전 수정 요약(1~3줄), ② GPU PC 실행 명령어 및 정상 판정 기준, ③ 실패 시 회신할 로그(`logs/collision_error.jsonl`, `logs/system_debug.log` 또는 터미널 출력)
- **GPU PC → 개인 PC (테스트 직후 정리)**: ① PASS/FAIL 결과 및 증상 한 줄 요약, ② 관측 수치(DOF 이름, 충돌 좌표, FPS, 오류 로그)

### 1.6 가상 방사능 필드 (Radiation Field) 모델링

몬테카를로 입자 시뮬레이션 같은 과설계 없이, 순수 Python 해석식 기반의 **실시간 2D/3D 가상 방사능 필드**를 `nuclear_sim_bridge`에서 연산합니다.

- **다중 선원 중첩 & 차폐 계산식**:
  $$D(\mathbf{p}) = D_{\text{bg}} + \sum_{i} \frac{S_i \cdot \alpha_{\text{overpack},i} \cdot \beta_{\text{wall},i}}{\max(r_i, r_{\min})^2} + \mathcal{N}(0, \sigma^2), \qquad S_i = D_{\text{surf},i} \cdot r_{\min}^2$$
  - **점선원($S_i$)**: 시설 내 모든 활성 드럼(`2×2` 적재 4드럼 합산 포함, 철제 자가차폐는 점선원 중첩으로 근사)을 동적 선원으로 등록. 드럼 외경 `0.60 m`(반지름 $r_{\min} = 0.30\text{ m}$) 표면에서 $D_{\text{surf},i}$가 일치하도록 **$S_i = D_{\text{surf},i} \cdot r_{\min}^2$ 정규화** 적용 (자연 배경 $D_{\text{bg}} = 0.0002\text{ mSv/h}$, 경량 노이즈 $\pm 2\%$)
  - **오버팩 차폐($\alpha_{\text{overpack}}$)**: `320L` 오버팩 뚜껑 밀봉 완료 시 `0.10x` 즉시 적용 (표면 선량 90% 감쇠 검증)
  - **콘크리트 격벽 차폐($\beta_{\text{wall}}$)**: 선원과 측정점 사이 선분이 중앙 차폐 격벽 또는 Clean/Quarantine 분리벽을 통과할 때마다 `0.05x` 감쇠 적용
- **연동 센서 & 시각화**: 입고 선량 게이트 판정(개별 드럼 표면 `≤ 2.0 mSv/h`), `Nova Carter` 주행 중 실시간 **순찰 통로 공간선량률 고방사선 경고(`≥ 1.0 mSv/h`, `Bay A` 16드럼 만재 시 통로 정상치 `~0.27~0.36 mSv/h`)**, `/sim/radiation_field_grid` (`0.25 m`, `2 Hz` `OccupancyGrid`) `RViz2`/UI 히트맵 시각화

---

## 2. 계층별 적정 기술 스택 맵 (과설계 X · 부족 X)

| 작업 | 선택 기술 (적정 수준) | 배제한 과설계 / 부족한 기술 | 실행 위치 |
|---|---|---|---|
| **시뮬레이션 & 물리** | `Isaac Sim 5.1` (`isaacsim.core.api`, `ros2_bridge`) | 실물 중량 무시한 축소 모형 (부족 X) | 공용 GPU PC A |
| **로봇팔 제어 (`KUKA #1·#2`)** | Isaac Sim 내장 **`Lula IK / RMPflow`** + 상단 림 클램프 | `MoveIt 2` 풀 셋업(과설계 X) · 고정 각도 하드코딩(부족 X) | 개인 PC(코드) → GPU PC A |
| **지게차 자율주행 (`Forklift B`)** | **`ROS 2 Nav2`** (`SmacPlannerHybrid` Ackermann + 감속) + `LiDAR` | End-to-End RL 주행(과설계 X) | 개인 PC ↔ GPU PC A |
| **저장고 순찰 (`Nova Carter`)** | **`ROS 2 Nav2`** (`Waypoint Follower` + `AMCL`) | 평지 저장고 12관절 사족보행 RL(과설계 X) | 개인 PC ↔ GPU PC A |
| **비정형 외관 · 전도 탐지** | **`YOLOv8n`** (5클래스, Replicator 600~900장) | OpenCV 임계값 단독 사용(부족 X) | 공용 GPU PC B |
| **준위 표식 & 3D 파지 좌표** | **`OpenCV HSV` + `apriltag_ros`** + Depth/`tf2_ros` + `minAreaRect` | 등급 YOLO 학습 / 6D Pose 딥러닝(과설계 X) | GPU PC B / 개인 PC |
| **가상 중량 · 선량 & 방사능 필드** | 순수 Python ROS 2 노드 (다중 선원 역제곱 + 오버팩/차폐벽 감쇠 + `OccupancyGrid`) | 몬테카를로 입자 시뮬레이션(과설계 X) | 개인 PC |
| **판정 · 돌발 복구 · 안전 인터록** | **100% 결정론 Python 관제 (`RuleValidator + Recovery FSM + SafetyGuard`)** | 외부 LLM/VLM API(지연·환각 위험 — 과설계 X) | 개인 PC |
| **관제 모니터링** | **`RViz2` + 경량 `Streamlit` (또는 터미널+CSV 로그)** | 커스텀 풀스택 웹 프론트엔드(과설계 X) | 개인 PC |

---

## 3. 유지보수성 · 효율성 기반 2-라인 물리 분리 월드 레이아웃

```mermaid
flowchart LR
    subgraph Left["좌측 구역 (입고 · 전수검사 · 자동 재포장)"]
        Tunnel["차폐 반입 터널 (200L 1개씩 스폰)"] --> Conv["입고 컨베이어 + 저울/선량 + 90°×4 턴테이블"] --> K1["KUKA KR210 #1 + 손목 D455 (2자세 스캔 · 분류)"]
        K1 -- "적합 / 실측 재분류 (등급별 2×2)" --> CleanDock["자동 결속 팔레트 도크 A / B / C (혼적 금지)"]
        K1 -- "부적합 (FAIL · 즉시 분기)" --> RepackRail["부적합 전달 위치"]
        OverpackTunnel["오버팩 자동 공급 터널 (격리 팔레트 위 빈 320L + 뚜껑 대기)"] --> K2["Zone 2: KUKA KR210 #2 (200L 저속 안착 → 뚜껑 밀봉)"]
        RepackRail --> K2
    end

    subgraph Gate["중앙 콘크리트 차폐 격벽"]
        CG["Clean Gate (적합 전용 · Zone Lock)"]
        QG["Quarantine Gate (격리 전용 · 출구 3초 제염 체크포인트)"]
    end

    subgraph Right["우측 구역 (차폐 임시저장고 — 매립/영구처분 제외)"]
        CL["Clean Lane (Forklift B 4드럼 일괄 운반)"] --> BayABC["차폐 임시저장고 A(중준위) / B(저준위) / C(극저준위)"]
        QL["Quarantine Lane (Nova Carter 상시 순찰)"] --> BayQ["격리 임시보관고 Q1(주) / Q2(예비)"]
        CL -. "우측 끝 횡단 통로 (통로 차단 우회 · 정비)" .- QL
    end

    CleanDock --> CG --> CL
    K2 --> QG --> QL
```

---

## 4. 전 팀원 통일(동결) 사항 · 분리 개발 중심 업무 배분 · GPU 무병목 운영

### 4.0 지금 통일(동결) 완료된 사항 한눈에 보기 (Day 1 확정)

아래 6개 항목은 이미 저장소에 파일로 고정 완료되었으며, **전 팀원이 동일한 기준·파일을 그대로 import/참조**해 개발합니다.

| 통일 항목 | 고정 파일 / 위치 | 확정된 공통 기준 |
|---|---|---|
| **① 개발 환경 & 좌표 단위** | `config/ros_contract.yaml` | `Ubuntu 24.04` · `ROS 2 Jazzy` · `Isaac Sim 5.1` · `rmw_fastrtps_cpp` · 단위 **`1 unit = 1m`**, **`Z-up`** |
| **② 용기 · 물리 · 법령 · 안전 수치** | `config/drum_specs.yaml` | `200L DOT-17H`(`105~180kg`, 빈 드럼 `22kg`, `>180kg SAFETY_STOP`), `320L UN 1A2`(12면 벽체+`5kg` 뚜껑, `0.05m/s` 낙하 `0mm`, `0.10x` 차폐), **준위 분류=원안위 고시 제2025-11호 `Cs-137` 농도(`Bq/g`: `0.1`/`10`/`1.11×10⁶`, `AprilTag` DB 조회)** + **차폐 격리=`>2.0 mSv/h`**(일반운반 법정 한도 보수적 ALARA; KORAD 전용운반 `10.0`), 라벨 불일치 양방향 `RECLASSIFIED_PASS`, `2×2` 자동 결속 팔레트, 지게차 `1.0/0.5 m/s`, `3초` 제염 체크포인트, 가상 방사능 필드 파라미터 |
| **③ 시설 좌표 · 터널 · 슬롯** | `config/facility_zones.yaml` | `/map` 기준 `18m×13m` 2-라인 저장동, 차폐 반입 터널(`X=-7.2`), 90° 턴테이블(`[-4.5, 4.2]`), 오버팩 공급 터널(`[-2.2, -5.2]`), `A/B/C` 팔레트 도크, `Bay A/B/C`·`Q1/Q2`·횡단 통로·게이트 좌표 |
| **④ ROS 2 통신 · TF · USD 경로** | `config/ros_contract.yaml`<br>`src/nuclear_interfaces/` | `5 msg / 2 srv / 4 action`, 전체 토픽·서비스·액션 이름, 로봇 네임스페이스(`/kuka_sorter`, `/kuka_overpack`, `/forklift_b`, `/nova_carter`), `TF` 프레임(`map`, `*_optical_frame`), USD Prim 경로(`/World/Facility`, `/World/Robots/*`, `/World/Drums/*`) |
| **⑤ 공용 디버깅 · 충돌 · 이력 로그** | `nuclear_manager/debug_logger.py`<br>`nuclear_manager/audit_logger.py` | 모든 노드가 동일 포맷으로 `logs/system_debug.log`, `logs/collision_error.jsonl`, `logs/drum_audit_log.jsonl/.csv` 기록 (`.gitignore` 제외) |
| **⑥ Git 협업 · 인수인계 규약** | `HANDOFF.md` · 본 문서 1.5절/6절 | 개인 브랜치 작업 + PC 전환 시 `HANDOFF.md` 정리 + 타 파트 영향 시 6절 Change-Sync 동기화 + (선택) `[pc]`/`[gpu]` 커밋 구분 |

### 4.1 디렉터리 트리 및 공통 계약 파일
```text
rokey_project_b1_pjt3/
├── config/                          # [전 팀원 공유 · Day 1 동결]
│   ├── ros_contract.yaml            # 토픽·서비스·액션·TF·USD Prim 경로 계약서
│   ├── drum_specs.yaml              # 용기 규격·105~180kg·Cs-137·2.0mSv/h·방사능 필드
│   ├── facility_zones.yaml          # 2-라인·터널·도크·제염 체크포인트·슬롯 좌표
│   ├── nav2_forklift.yaml
│   ├── nav2_patrol.yaml
│   └── weights/nuclear_drum_yolov8n.pt
├── scene/                           # 파트별 USD 소유권 분리 (Reference 조립)
│   ├── main_world.usd               # [팀원 1] 최상위 Reference 조립만 담당
│   ├── env_facility_2lane.usd       # [팀원 1] 건물·격벽·게이트·터널·턴테이블
│   ├── cell_inspection_kuka1.usd    # [팀원 3] KUKA #1 셀·손목 D455·클램프
│   ├── cell_overpack_kuka2.usd      # [팀원 3] KUKA #2 셀·오버팩 도크·뚜껑 거치대
│   └── assets_drums_packs.usd       # [팀원 4] 드럼 외관 불량 텍스처·색상 띠·AprilTag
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

### 4.2 분리 개발 중심 5인 업무 배분표 (낮은 결합도 · 대기 시간 0)

> **배분 원칙**: 억지로 작업량을 쪼개지 않고, **각자가 다른 파트의 완성을 기다리지 않고 자기 패키지 + 자기 USD/Mock만으로 100% 독립 개발·검증한 뒤 `config/ros_contract.yaml` 인터페이스로 바로 조립**할 수 있는 경계로 나눴습니다.

| 담당 | 독점 소유 영역 (코드 + USD) | 핵심 책임 | 타 파트 없이 독립 개발 · 검증하는 방법 |
|---|---|---|---|
| **팀원 1** *(월드 · 가상계측)* | `nuclear_sim_bridge`<br>`env_facility_2lane.usd`<br>`main_world.usd` *(조립)* | ① 2-라인 차폐 저장동·게이트·터널·90° 턴테이블<br>② 반입/오버팩 터널 이벤트 스포너(`facility_spawner.py`)<br>③ 가상 저울(`±2%`) + 다중 선원 방사능 필드·2Hz 히트맵(`virtual_dosimeter_node.py`)<br>④ PhysX 충돌 모니터(`collision_monitor_node.py`) | 타 파트 코드 없이 씬+브리지 단독 실행 → `ros2 topic echo`와 `RViz2` 히트맵, `collision_error.jsonl` 기록만으로 독립 검증 |
| **팀원 2** *(이동로봇 물류·순찰)* | `nuclear_fleet_nav`<br>`config/nav2_*.yaml` | ① `Forklift B` Nav2 Ackermann(적재 `0.5 m/s` 감속·자동 결속 팔레트·`Quarantine Gate` 3초 제염 체크포인트)<br>② `Nova Carter` 저장고 순찰(`Waypoint Follower`+`AMCL`+실시간 선량 샘플링)<br>③ 통로 장애물 우회(Nav2 + 횡단 통로) & 게이트 `Zone Lock` | `facility_zones.yaml` 기반 정적 2D 맵 + 이동로봇 2대만 띄워 `ros2 action send_goal` CLI로 KUKA·Vision 없이 100% 독립 검증 |
| **팀원 3** *(로봇팔 2대 · 오버팩)* | `nuclear_arm_control`<br>`cell_inspection_kuka1.usd`<br>`cell_overpack_kuka2.usd` | ① `KUKA KR210` 공용 `Lula IK / RMPflow` + 상단 림 클램프(`kuka_lula_controller.py`)<br>② `KUKA #1` 2자세 촬영 + `A/B/C` `2×2` 적재 / 부적합 분기<br>③ `KUKA #2` `320L` 저속 바닥 안착(`0.05 m/s`, 낙하 `0 mm`) + `5 kg` 뚜껑 밀봉 + 도크 인터록 | **본인이 소유한 KUKA 셀 USD만 단독 실행** + 고정 좌표 `ScanAndSort`/`ExecuteOverpack` Goal 전송으로 Forklift·Vision 없이 100% 독립 검증 |
| **팀원 4** *(AI 비전 · 드럼 에셋)* | `nuclear_vision`<br>`assets_drums_packs.usd` | ① 드럼 불량 PBR 텍스처·준위 띠·AprilTag 에셋 제작<br>② Replicator 600~900장 생성 + `YOLOv8n` 5클래스 학습(`yolo_defect_node.py`)<br>③ `OpenCV HSV` + `apriltag_ros` + Depth/`tf2` 3D 파지 좌표 + 전도 드럼 탐지 | **본인이 소유한 드럼 에셋 단독 Replicator** + 샘플 RGB-D로 `/vision/drum_inspection`, `/vision/patrol_alert` 발행까지 전체 씬 완성 전에도 100% 독립 검증 |
| **팀원 5** *(관제 · 안전 · 통합 오너)* | `nuclear_interfaces`<br>`nuclear_manager`<br>`config/` *(계약 오너)* | ① 공통 계약(`ros_contract.yaml`, `drum_specs.yaml`, `facility_zones.yaml`) 관리<br>② 결정론 전수검사·`RECLASSIFIED_PASS`·`SafetyGuard`·`Recovery FSM`<br>③ 공용 로거(`debug_logger.py`, `audit_logger.py`), `RViz2`+`Streamlit` 대시보드, E2E 통합 런치 & Baseline KPI | Mock 서비스/토픽 호출과 `pytest`로 **GPU 없이 개인 PC에서 100% 독립 개발** 후, Day 4부터 GPU PC B에서 각 파트 Action 서버를 연결해 통합 |

### 4.3 공용 GPU PC 2대 + 야간 데스크탑 무병목 배분표

> **핵심 원칙**: **코드 작성 · ROS 2 로직 디버깅 · `pytest` 단위 테스트는 100% 각자 개인 PC(CPU)에서 수행**합니다. 공용 GPU PC 앞에서 코드 편집을 하지 않고, **`git pull → 10~15분 실행·로그 확보 → 결과 기록`만 수행**해 대기 병목을 없앱니다.

| 장비 | 주 용도 | 배정 인원 / 시기별 운영 | 병목 방지 규칙 |
|---|---|---|---|
| **공용 GPU PC A** | **Isaac Sim 물리 · 씬 · 제어 검증 전용** | 팀원 1 (씬/스포너/충돌), 팀원 2 (Nav2/Forklift/Carter), 팀원 3 (KUKA IK/오버팩) | ① 팀원별 별도 폴더 클론(`/home/<user>/ws_<이름>/rokey_project_b1_pjt3`)<br>② `scene/`을 구역별 USD Reference로 분리해 각자 독립 테스트<br>③ 1회 점유 최대 **15분 타임슬롯** (에러 로그만 챙겨 개인 PC로 복귀해 디버깅) |
| **공용 GPU PC B** | **Day 1~3: Replicator · YOLO 학습 전용**<br>**Day 4~10: 전체 통합 테스트 · 리허설 전용** | Day 1~3: 팀원 4 (합성 데이터 600~900장 + YOLOv8n 학습)<br>Day 4~: 팀원 5 주도 전체 E2E 통합·시연 리허설 (GPU PC A와 병렬 운영!) | Day 3까지 YOLO 가중치(`nuclear_drum_yolov8n.pt`)를 확정해 GPU PC B를 통합 테스트 전용기로 전환 |
| **개인 데스크탑 (야간/퇴근 후)** | **장시간 배치 작업 오프로드** | 대량 Replicator 렌더링, YOLO 추가 학습, 시드 고정 100회 Baseline 비교 실험 | 낮 시간 공용 GPU PC를 점유하는 긴 배치 실행을 모두 야간 데스크탑으로 이관 |

---

## 5. 노드 간 통신 및 핵심 동작 흐름

```mermaid
sequenceDiagram
    participant Sim as 터널/컨베이어/가상계측
    participant A1 as KUKA #1 (스캔·분류)
    participant Vis as Vision (YOLO+OpenCV)
    participant Mgr as RuleValidator + SafetyGuard
    participant A2 as KUKA #2 (오버팩·뚜껑)
    participant Fk as Forklift B

    Sim->>Mgr: 차폐 반입 터널 1개 스폰 → 검사대 도착 + 중량(kg) + 선량률(mSv/h)
    Mgr->>A1: 90°×4 턴테이블 회전 + 손목 D455 상면/측면 2자세 촬영
    A1->>Vis: 4면 RGB-D + /tf 전달
    Vis-->>Mgr: 외관 불량(YOLO) + AprilTag ID/준위 띠(OpenCV) + world 3D 좌표
    Mgr->>Mgr: 결정론 검증 (외관 · 105~180kg · ≤2.0mSv/h · 표기/실측 대조)
    alt 적합 또는 실측 기준 등급 정정 (PASS / RECLASSIFIED_PASS — 2×2 4드럼)
        Mgr->>A1: 실측 준위(A/B/C) 전용 팔레트 빈 슬롯(0..3) 적재 *(불일치 시 정정 경보 로그)*
        A1-->>Mgr: 적재 완료
        opt 해당 등급 팔레트 4드럼(2×2) 만재 도달 시
            Mgr->>Fk: 자동 결속(Auto-Clamp) → Clean 통로(0.5m/s) → Bay A/B/C 일괄 이송
        end
    else 부적합 (FAIL — 파손·외관누설·라벨 훼손·>2.0mSv/h → 1개 즉시 격리)
        Mgr->>A1: 부적합 전달 위치로 즉시 분기
        A1-->>Mgr: 분기 완료
        Mgr->>A2: 자동 공급 터널 대기 중인 격리 팔레트 위 320L 오버팩에 200L 저속 안착(0.05m/s) → 뚜껑 밀봉
        A2-->>Mgr: 밀봉 완료 (선량 0.10x 감쇠 확인)
        Mgr->>Fk: Quarantine 통로(0.5m/s) → Q1(만석 시 Q2) 즉시 이송 → 출구 제염 체크포인트(3초) 복귀
    end
```

### 저장고 순찰 & 돌발 대응 (결정론 FSM — 누수·이송중 유출 제외)
- **보관 드럼 전도/이탈 (`FALLEN_DRUM`)**: `Nova Carter` 순찰 중 쓰러지거나 슬롯을 이탈한 드럼 포착 → 위치·현장 스냅샷·구역 선량 관제 경보 발행
- **구역 이상 선량 (`DOSE_SPIKE`, `≥ 1.0 mSv/h`)**: 순찰 중 가상 선량계가 통로 공간선량률 고방사선 임계치 초과 감지 → 관제 모니터에 위치·선량 히트맵 경고 발행
- **통로 장애물 (`LANE_BLOCKED`)**: 부분 장애물 → `Forklift B` Nav2 실시간 우회 / 완전 차단 → `Recovery FSM`이 동측 **횡단 통로(Cross-Aisle)** 우회 경유지 자동 할당
- **구역 만석 & 과적**: `Q1` 만석 → `Q2` 자동 전환 / `Q1+Q2` 또는 전 구역 만석, 중량 `> 180 kg` 과적 → **입고 안전 인터록(`SAFETY_STOP`)**

---

## 6. 팀 협업 · 변경 동기화 (Change-Sync) 프로토콜

각자 개인 브랜치에서 독립 개발하되, **본인 파트 수정이 타 파트에 영향이나 충돌을 줄 수 있을 때는 아래 규칙으로 반드시 싱크를 맞추며 진행**합니다.

### 6.1 변경 영향도에 따른 동기화 절차
| 변경 유형 | 예시 | 필수 절차 |
|---|---|---|
| **① 파트 내부 수정** *(타 파트 영향 없음)* | 본인 노드 내부 알고리즘 개선, 파라미터 미세 튜닝 | 본인 개인 브랜치에서 자유 수정·테스트 후 일일 싱크 때 공유 |
| **② 경미한 공유 값 조정** *(좌표 미세 보정 등)* | 도크 좌표 `±0.05m` 조정, 웨이포인트 미세 이동 | 수정자가 **변경 전·후 값과 영향 대상 파트**를 팀 채널/`HANDOFF.md`에 먼저 명시해 알린 뒤 반영 |
| **③ 계약·구조 변경** *(타 파트 코드 깨짐 위험)* | 토픽/서비스/액션 이름·메시지 필드 추가, `TF` 프레임·`USD Prim` 경로 변경, 상태 머신 결과값 변경 | **임의 단독 수정 금지!** → ① 영향받는 파트 담당자들과 짧게 토의·합의 → ② 공통 계약 오너(**팀원 5**)가 `config/ros_contract.yaml` · `nuclear_interfaces`를 갱신해 기준 브랜치에 반영 → ③ **전 팀원 즉시 `git pull`로 동기화** |

### 6.2 일일 싱크 & 경계 오류 해결 원칙
1. **1일 1회 정기 싱크 (매일 마감 전 10분)**: 각자 ① 오늘 완료한 것, ② **타 파트 영향 여부 (`없음` / `있음: 담당자 확인 필요`)**, ③ 내일 GPU PC 필요 시간만 짧게 공유합니다.
2. **임시 하드코딩 우회 금지**: 파트 간 경계(예: Vision 좌표와 Arm 파지 위치 불일치, Sim 브리지 토픽명 불일치)에서 오류가 나면 한쪽 코드에 임시 보정값(`+0.12` 하드코딩 등)을 숨기지 말고, **`logs/system_debug.log`와 `logs/collision_error.jsonl`을 근거로 양쪽 담당자가 함께 확인해 `config/ros_contract.yaml` 또는 `config/facility_zones.yaml` 기준으로 정식 동기화**합니다.
3. **공통 파일 충돌 예방**: `config/*.yaml`, `nuclear_interfaces/`, `scene/main_world.usd`는 오너 외 직접 수정하지 않고 요청·합의 후 일괄 반영합니다.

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
