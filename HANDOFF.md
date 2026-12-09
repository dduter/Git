# PC 간 작업 인수인계 (`개인 PC ↔ GPU PC`)

> **마지막 갱신**: 2026-12-09 15:58 (개인 PC → GPU PC)
> **브랜치**: `yongsoo`

## 1. 직전 수정 내역 (개인 PC)
- **신규 패키지 `src/nuclear_arm_control/` 구현 (`pytest 5/5 통과`, `colcon build` 성공)**:
  - `dls_ik.py`: PhysX 실시간 Jacobian 기반 DLS(Damped Least Squares) 카테시안 속도 IK + 플랜지 접근 축 자동 감지(`+X`/`+Z`)
  - `overpack_planner.py`: `config/drum_specs.yaml` 기반 19-웨이포인트 무충격 안착(`0.05 m/s`, 낙하 `0 mm`) + `5 kg` 뚜껑 밀봉 궤적 플래너, `>180 kg` 과적 및 ISO 10218 도크 인터록 사전 검증, `40 mm` 반경 여유 감시
- **GPU PC 독립 셀 검증 스크립트 신규 작성**:
  - `src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py`: 다른 팀원 씬 없이 `KUKA KR210 #2` + `150~180kg` 200L 드럼 + 속 빈 12면 `320L` 오버팩 + `5kg` 뚜껑을 띄워 상단 림 클램프(`FixedJoint`) 파지 → 무충격 삽입 → 뚜껑 밀봉 전 과정을 실행하고 `logs/system_debug.log` 및 `logs/collision_error.jsonl` 자동 저장

## 2. GPU PC에서 바로 테스트할 항목
```bash
cd ~/rokey_project_b1_pjt3
git pull origin yongsoo
```

### 최우선 테스트: PoC 3 — `KUKA KR210 #2` 320L 오버팩 무충격 안착 + 뚜껑 밀봉
```bash
# 1차 기본 하중 (150kg) 테스트
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py

# 2차 최대 하중 (180kg) 스트레스 테스트
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py --mass 180
```
- **정상 판정 기준**:
  1. 시작 시 터미널과 `logs/system_debug.log`에 `KUKA KR210`의 `DOFs`, `bodies`, `detected_axis`가 정상 출력됨
  2. `200L` 드럼을 상단 림 클램프(`LOCK_DRUM`)로 들어 올려 처짐·낙하 없이 `320L` 오버팩 내부로 **`0.05 m/s` 저속 바닥 안착(`drum_Z ≈ 0.622 m`, `drum_radial_err < 35 mm`)** 완료
  3. 이어서 `5 kg` 뚜껑을 파지해 오버팩 상단에 안착(`lid_Z ≈ 1.155 m`) 후 `RETURN_HOME` 완료
  4. `logs/collision_error.jsonl`에 벽면 충돌 기록 **0건**

## 3. 테스트 후 개인 PC로 회신할 정보
- **PASS / FAIL 요약** (어느 단계에서 멈추거나 어긋났는지 1~2줄)
- `logs/system_debug.log`의 `[INIT]` 줄(`DOFs`, `bodies`, `detected_axis`)과 마지막 `[DONE]` 줄(`drum_Z`, `drum_radial_err`, `lid_Z`)
- 실패·충돌 시 `logs/collision_error.jsonl` 내용 또는 터미널 에러 메시지
