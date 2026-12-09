# PC 간 작업 인수인계 (`개인 PC ↔ GPU PC`)

> **마지막 갱신**: 2026-12-09 15:16 (개인 PC → GPU PC)
> **브랜치**: `yongsoo`

## 1. 직전 수정 내역 (개인 PC)
- **가상 방사능 필드 모델 추가**: `nuclear_waste_architecture_blueprint.md`(1.6절) 및 `config/drum_specs.yaml`(`radiation_field`: 다중 선원 역제곱 + 오버팩 `0.10x`/콘크리트벽 `0.05x` 차폐 + `2Hz` 히트맵)
- **팀원 도메인 조사 기반 법령·규격·가반하중 보정**:
  - `DOT-17H` / `UN 1A2 (IP-2)` 코드, 200L 잡고체 드럼 범위(`105~180kg`, 빈 드럼 `22kg`, `KUKA KR210` 210kg − 클램프 30kg = `180kg` 과적 인터록 & `KR500` 비교)
  - 원안위 고시 제2025-11호 + **`Cs-137` 단일 지표 핵종** + KORAD 표면선량률 인수 상한 **`2.0 mSv/h`** (초과 시 `FAIL` → `320L` 오버팩 격리)
- **라벨-실측 불일치 실측 우선 자동 재분류 (`RECLASSIFIED_PASS`)**:
  - `rule_validator.py`, `safety_guard.py`, `manager_node.py`, `SortDecision.msg`, `test_safety_and_rules.py` 반영 (`B→A`, `A→B` 양방향 모두 실측 선량 준위 `Bay A/B/C`로 재분류 + 경보 로그 기록, `audit_dir` 기본 경로를 `logs/`로 통일, `pytest 7/7 통과`)

## 2. GPU PC에서 바로 테스트할 항목
```bash
cd ~/rokey_project_b1_pjt3
git pull origin yongsoo
```

### 테스트 ①: PoC 1 — `KUKA KR210` DOF 및 180kg 드럼 → 320L 오버팩 물리 안착
```bash
isaac_python isaacpjt/nuclear_poc/poc1_kuka_overpack.py
```
- **정상 기준**:
  1. 터미널에 `KUKA KR210` 관절(DOF) 이름 목록 정상 출력
  2. `180kg` 200L 드럼이 속 빈 320L 오버팩(12면 벽체) 내부로 튕김·끼임 없이 안착

### 테스트 ②: PoC 2 — 2-라인 차폐 저장동(반입 터널 · A/B/C 팔레트 도크) + 로봇 4대 FPS
```bash
isaac_python isaacpjt/nuclear_poc/poc2_facility_2lane_scene.py
```
- **정상 기준**:
  1. `KUKA #1·#2`, `Forklift B`, `Nova Carter` 4대 동시 구동 시 **20~30 FPS 이상** 유지
  2. 차폐 반입 터널·A/B/C 도크·2-라인 구조 확인 및 `scene/env_facility_2lane_poc.usd` 생성

## 3. 테스트 후 개인 PC로 회신할 정보
- **PASS / FAIL 요약** (증상 1줄)
- `poc1`에서 출력된 **`KUKA KR210` DOF 이름 목록** 및 드럼 안착 Z 높이 / 튕김 여부
- `poc2`에서 측정된 **4대 동시 구동 평균 FPS** 및 USD 로드 오류 메시지(있는 경우)
