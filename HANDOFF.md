# PC 간 작업 인수인계 (`개인 PC ↔ GPU PC`)

> **마지막 갱신**: 2026-12-09 14:58 (개인 PC → GPU PC)
> **브랜치**: `yongsoo`

## 1. 직전 수정 내역 (개인 PC)
- `nuclear_waste_architecture_blueprint.md`:
  - 프로젝트명을 **`방사능 폐기물 처리 로봇`**으로 확정
  - **1.4절**: 오류·충돌·디버깅 통합 로그 파일 규격(`logs/system_debug.log`, `logs/collision_error.jsonl`, `logs/drum_audit_log.jsonl/.csv`) 및 `nuclear_sim_bridge` PhysX 충돌 퍼블리셔 / `nuclear_manager` 통합 로거 역할 추가
  - **1.5절**: 개인 PC(디버깅) ↔ GPU PC(테스트) GitHub 인수인계 규칙 추가
- `.gitignore`: 런타임 로그 폴더(`logs/`) 제외 추가
- (직전 커밋 포함) `config/drum_specs.yaml`, `config/facility_zones.yaml`, `isaacpjt/nuclear_poc/poc1_kuka_overpack.py`, `poc2_facility_2lane_scene.py`, `src/nuclear_interfaces`, `src/nuclear_manager` 준비 완료 (`pytest 6/6 통과`)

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
