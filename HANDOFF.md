# PC 간 작업 인수인계 (`개인 PC ↔ GPU PC`)

> **마지막 갱신**: 2026-12-09 15:38 (개인 PC → GPU PC / 팀 배포본 확정)
> **브랜치**: `yongsoo`

## 1. 직전 수정 내역 (개인 PC)
- **팀 배포용 최종 청사진 완성 (`nuclear_waste_architecture_blueprint.md`)**:
  - **매립·영구처분 완전 제외** 명시, **순찰 누수(`floor_leak`)·이송 중 전도 유출 제외**
  - **오버팩 자동 공급 터널** 설계(격리 팔레트 위 빈 320L+뚜껑 자동 스폰 → 빈 용기 운반 제거 & `KUKA #2` 200L 안착+5kg 뚜껑 밀봉만 수행)
  - 검사대 **90°×4 턴테이블**, 팔레트 **자동 결속 프레임(Auto-Clamp)**, `Quarantine Gate` **3초 제염 체크포인트** 반영
  - **5인 균등 업무 배분표(각 20%)**, **공용 GPU PC A/B + 야간 데스크탑 무병목 배분표**, **팀 협업·변경 동기화(Change-Sync) 프로토콜(6절)** 추가
- **전 팀원 공통 계약 & 로거 추가**:
  - `config/ros_contract.yaml` 신규 생성 (토픽·서비스·액션·TF·USD Prim 경로 동결)
  - `src/nuclear_manager/nuclear_manager/debug_logger.py` 신규 구현 (`logs/system_debug.log`, `logs/collision_error.jsonl` 공용 로거)
  - `config/drum_specs.yaml`, `config/facility_zones.yaml`, `PatrolAlert.msg` 동기화 (`pytest 8/8 통과`)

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
