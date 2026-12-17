# ARM #1 · ARM #2 이송 속도 최적화 — 인수인계 (2026-12-17)

브랜치 `songhs-main` (`origin/main` 15123e1 기준). **아래 변경은 아직 커밋하지 않았습니다.**

## 1. 한 줄 요약

선회 시간을 고정 4 s 대신 J1 회전각으로 정하고 (드럼을 든 J1 최고 45 도/s, G13 근거), 빈 공구 상하 이동을 1.6 배로, 라벨 180 도 회전을 상하 이동에도 나눠 실어 **ARM #1 한 번 평균 38.9 s → 30.4 s (계획기, −22 %)**. Isaac Sim 에서 110 kg · 360 kg 각 8 자리, 낙하 0.

## 2. 배경

- 드럼 투입 12 s 마다, ARM #1 한 번 약 39 s → **로봇팔이 라인 병목** (픽업 지점 대기 약 21 s).
- 시간의 대부분은 선회가 아니라 상하 직선 이동 (평균 내역: 선회 19 %, 놓으러 내려가기 16 %, 놓은 뒤 올라가기 16 %, 집으러 내려가기 14 %).
- 근거 시험: `README.md` 의 **G13 이송 속도** (380 kg, 90 도). 6 · 4 · 3 s PASS (J1 최고 22.5 · 33.8 · 45.0 도/s), 2 · 1.7 s FAIL. 3 s 는 오버팩 넣을 때 축 어긋남 5.6 mm > 5.
- 문제였던 점
	- 선회가 회전각과 상관없이 4 s: Load A (43 ~ 69 도) 는 여유가 컸고, Load B 자리 3 (135 도) 은 J1 최고 약 51 도/s 로 G13 PASS 범위 (45) 를 넘음.
	- ARM #2 (우회 → 오버팩, 162 도, 4.5 s) 는 J1 최고 약 54 도/s, 게다가 J1 · 손목 · 공중 회전 상한이 `if arm1:` 아래에만 있어 ARM #2 에는 걸리지 않았음.
	- 남쪽 자리 라벨 180 도 회전을 선회 구간에서만 해서 선회가 10.8 s 로 늘어남.

## 3. 바꾼 것

| 파일 | 내용 |
| --- | --- |
| `facility_arm_controller.py` | `J1_LOADED_PEAK_DEG_S = 45.0` (드럼을 든 선회), `J1_PEAK_DEG_S = 64.0` (빈 공구), `MIN_SWING_SEC = 1.5`, `EMPTY_LINE_SPEED_SCALE = 1.6`, `EMPTY_LINE_SPEED_MAX_MPS = 0.30` |
| 〃 `_build_transfer_plan` · `move()` | 선회 하한 `max(MIN_SWING_SEC, transfer_sec)`, 실제 시간은 J1 · J6 · 공중 회전 상한이 정함. 상한을 **두 팔 공통**으로 (`if arm1:` 제거) |
| 〃 빈 공구 직선 | 집으러 내려가기의 빠른 구간 · 놓은 뒤 올라가기에 `empty_fast()` (1.6 배, 최고 0.30 m/s) |
| 〃 `PALLETIZE_CLEAN` | 라벨 회전을 들고 올라가기 · 놓으러 내려가기에도 나눔 (J6 만 바꿈 → 공구 끝 위치 그대로, 각 구간 회전 ≤ 25 도/s 의 80 %, 내려가기는 접촉 0.30 m 위에서 끝). 놓은 뒤 올라가기는 회전 없는 경로 (`place_retreat`) |
| `scene/conveyor_diverter/config/diverter.yaml` | `palletizer.transfer_s` 4.0 → 1.5 (하한만, 실제는 회전각으로) |
| `scene/conveyor_diverter/palletizer.py` | 주석만 |
| `scene/conveyor_diverter/tests/test_palletizer.py` | 테스트 3 개 추가, 1 개 기준 수정 (아래) |

**바꾸지 않은 것**: 접촉 직전 0.05 m/s 구간, 시험 들기 (0.08 m/s, 0.45 s), 드럼을 든 상하 속도 (0.16 · 0.18 m/s), 갈고리 닫기 · 열기 시간, `repack.yaml` (ARM #2 `transfer_s: 4.5`, 이제 하한), 빈 팔레트 보충 설정.

## 4. 계획기 결과 (Isaac 없이)

| | 전 | 후 |
| --- | --- | --- |
| ARM #1 평균 (8 자리) | 38.9 s | **30.4 s** |
| ARM #1 북쪽 자리 | 35.1 ~ 35.8 s | 28.7 ~ 32.4 s |
| ARM #1 남쪽 자리 (라벨 180 도) | 41.9 ~ 43.0 s | 29.7 ~ 31.6 s |
| ARM #1 Load B 자리 3 선회 J1 최고 | 약 51 도/s | 45 도/s |
| ARM #2 우회 → 오버팩 (162 도) | 36.1 s, J1 약 54 도/s | 35.4 s, J1 45 도/s |
| 빈 팔레트 보충 | 47.6 s | 47.2 s |

## 5. 테스트

```bash
python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests isaacsim/fanuc_m900ib700e/gripper/tests \
  isaacsim/fanuc_m900ib700e/motion/tests isaacsim/fanuc_m900ib700e/test_facility_arms.py isaacsim/scene/facility/test_facility.py
```

343 passed (2026-12-17). 새로 넣은 것 (`test_palletizer.py`):
- `test_loaded_swing_respects_g13_j1_peak_for_both_arms`: 두 팔 모두 드럼을 든 선회 J1 최고 ≤ 45 도/s, 43 도 선회 < 4 s.
- `test_empty_tool_lines_faster_but_contact_zone_unchanged`: 빈 공구 직선 빨라짐 (≤ 0.30 m/s), 접촉 직전 0.05 m/s · 드럼을 든 속도 그대로.
- `test_label_spin_shared_with_vertical_moves`: 든 구간 공중 회전 ≤ 25 도/s, 공구 끝 위치 변화 < 1 mm, 접촉 근처 회전 없음, 놓은 뒤 올라가기 회전 없음, 남쪽 자리 < 33 s.
- 수정: `test_pallet_refill_line_speed_scale_shortens_only_free_moves` 의 단축 기준 10 → 5 s (빈 공구 이동이 기본으로 빨라져 배율 차이가 줄어듦).

## 6. Isaac Sim 확인 (공용 GPU 노트북, 사용자 승인)

시험 폴더 `~/songhs_arm/run_1217_arm_speed` (이 작업본 복사, 로그는 `isaacsim/scene/artifacts/run_logs/`).

**(a) 라인 전체, 기본 시작 상태** (`intake_arm_speed.log`, 사용자 요청으로 중간에 멈춤): 드럼 8 개 (147 ~ 284 kg) 낙하 0, 시험 들기 모두 107 mm, 실제 시간이 계획과 1 s 안, 오차 7 ~ 9 mm. 드럼 #14 는 Load A 커튼 뮤팅 동안 25.7 s 들고 멈췄다가 재개해도 정상 (오차 8 mm).

**(b) 질량 고정 2 회** (`mass_runs.sh`, `mass_110.log` · `mass_360.log`): 원격 폴더의 `drum_mix.yaml` 만 잠시 바꿈 (seed 20261217 = 처음 8 개가 A 4 · B 4, 파손 · 오염 · 선량 이상 0, 질량 고정), `INTAKE_FORKLIFT=off` (4 개 차면 대역이 드럼을 지움, 팔레트는 남음), 재포장 · 덮개 · 제염 끔, headless, 드럼 8 개. 끝나고 설정 원래대로.

| 드럼 | 자리 | 회전 | J1 | 시간 | 오차 110 kg | 오차 360 kg |
| --- | --- | --- | --- | --- | --- | --- |
| #1 | A1 (남) | 180 | 69 | 31.8 s | 6 mm | 8 mm |
| #2 | B3 (북) | 0 | 135 | 33.8 s | 8 mm | 10 mm |
| #3 | B1 (남) | 180 | 124 | 33.0 s | 6 mm | 9 mm |
| #4 | A3 (북) | 0 | 61 | 30.7 s | 8 mm | 10 mm |
| #5 | A0 (남) | 180 | 54 | 32.1 s | 6 mm | 8 mm |
| #6 | B2 (북) | 0 | 118 | 32.8 s | 8 mm | 8 mm |
| #7 | A2 (북) | 0 | 43 | 30.2 s | 8 mm | 9 mm |
| #8 | B0 (남) | 180 | 109 | 32.3 s | 8 mm | 8 mm |

요약: 두 질량 모두 집기 8 / 못 잡음 0, 놓음 8 / 놓친 것 0, 놓은 뒤 기울기 0.0 도. 오차 최대 8 mm (110) · 10 mm (360), 운반 중 기울기 최대 0.5 도 · 0.6 도. 시간은 질량과 상관없이 같음 (계획기가 질량을 보지 않음).

## 7. 아직 판단하지 못한 것 (다음 작업)

1. **팔레트 놓기 허용 오차가 없음** → 6 ~ 10 mm 가 합격인지 판정 불가. 정해야 함 (예: L 자 가이드 ±5 mm 기준?).
2. **오차가 질량 · 자리와 상관없이 6 mm 이상**: 12-16 (`project` 브랜치) 에는 Load A 북쪽 자리 1 ~ 3 mm 도 있었음. 선회를 느리게 만든 자리 (B3) 도 8 ~ 10 mm 라 이번 속도 변경보다 `main` 쪽 변경이 원인일 수 있음 — 확인 필요.
3. **갈고리 여유 미측정**: 라인 실행은 남은 걸림 · 축 들림 · 손목 토크를 재지 않음. G13 기준으로 판정하려면 `sim/test_gripper_g11_transfer.py` (G11 / G13) 에 옵션을 더해 380 kg · 110 kg 으로 (계획 2 단계).
4. **드럼을 든 상하 속도 (0.16 · 0.18 m/s) 는 시험한 적 없음** → 2 단계에서 0.20 / 0.25 / 0.30 m/s 시험하면 약 28 s 까지 기대 (계산 추정).
5. **공중 회전 상한 25 도/s 는 시험값이 아님** (12-16 낙하 67 도/s 뒤 정한 값).
6. **ARM #2 미확인**: 선회 상한이 새로 걸림 (4.5 → 약 5.4 s) — 오버팩 넣기 (축 어긋남 ≤ 5 mm) 와 파손 드럼은 G8 방식으로 따로. 덮개 놓기 (6 kg) 에도 공중 회전 상한이 걸림.
7. 반복성: 질량당 1 회, seed 1 개.

## 7-1. 후속 결과 (2026-12-17 오후, `origin/main` b8be19c 위, 물리 60 Hz)

시험 폴더 `~/songhs_arm/run_1217b/{new,base}` (`new` = 이 변경, `base` = 이 변경에서 `facility_arm_controller.py` · `diverter.yaml` 만 HEAD 로), 로그 `logs/`. ④ (드럼을 든 상하 속도) · ⑥ (ARM #2) · ⑦ (반복성) 은 사용자 지시로 하지 않음.

**① 허용 오차 = ±15 mm (사용자 결정).** `diverter.yaml` `palletizer.place_precise_tolerance_m: 0.015` → 기록 `place_precise`, 요약 `imprecise`, 로그 「정밀 기준 ±15 mm 밖」, 모니터 「정밀 놓기」. 넘어도 팔레트에 둠 (놓친 것으로 치우는 기준은 그대로 0.08 m). 근거: 자리 간격 0.64 - 드럼 지름 0.60 = 40 mm, 이웃 둘이 마주 15 mm 씩 어긋나도 10 mm 남음.

**② 오차 원인 = 이번 속도 변경 (60 Hz 에서도).** 같은 seed 20261217 · 360 kg · 드럼 8 개, 놓기 오차 [mm] (기록에 `place_offset_m` x · y 와 시험 들기 때 밀림 `lift_offset_m` 추가):

| 자리 | A0 | A1 | A2 | A3 | B0 | B1 | B2 | B3 | 한 번 |
|---|---|---|---|---|---|---|---|---|---|
| base, 60 Hz | 1.2 | 1.6 | 0.9 | 2.6 | 1.0 | 2.7 | 9.9 | 9.5 | 37 ~ 45 s |
| **new, 60 Hz** | 6.4 | 8.1 | 5.7 | 10.3 | 9.1 | 9.0 | 5.0 | 9.5 | **30 ~ 34 s** |
| base, 120 Hz | 4.2 | 4.7 | 1.3 | 2.6 | 7.2 | 7.2 | 8.6 | 8.1 | 37 ~ 45 s |

- 시험 들기 때 밀림 ≤ 0.2 mm → 어긋남은 집을 때가 아니라 나른 뒤 생김. B 북쪽 (B2 · B3) 은 원래부터 y +10 mm.
- 계획에는 선회 끝과 놓으러 내려가기 사이에 멈춤이 없음 (`SWING_TRANSFER*` 바로 다음 `DESCEND_PLACE_ZERO_DROP`). 선회가 짧아져 (A 자리 4 s → 1.5 ~ 2.3 s) 남은 흔들림을 안은 채 내려가는 것으로 추정 — **미확인**. 확인 방법: 선회 뒤 0.5 s 멈춤을 넣어 같은 조건으로 1 회.
- 모든 자리 ≤ 10.3 mm → ±15 mm 기준 안. 낙하 0, 기울기 0.0 도.
- G11 에서도 120 Hz (5.7 mm) 가 60 Hz (0.2 mm) 보다 놓기 축 어긋남이 큼.

**③ 갈고리 여유 · ⑤ 공중 회전: G11 (v2, 60 Hz, 90° 3.0 s = J1 45°/s) 11 개 모두 PASS.** 남은 걸림 11.4 ~ 11.7 mm (≥ 6), 축 들림 ≤ 0.49 mm (≤ 2), 손목 ≤ 17 % (380 kg). 든 채 J6 180° 를 최고 67°/s 까지 돌려도 미끄러짐 없음 (옆 이동 0.28 mm, 110 kg 0.57 mm). 표는 `README.md` 「G13 반입 라인 조건」. 단 멈춘 채 J6 만 돌린 값이라 상한 25°/s 를 올리려면 반입 라인에서 다시 확인.

## 7-2. ARM #1 설정을 ARM #2 에 적용 (2026-12-17, 사용자 요청)

- `repack.yaml` `transfer_s` · `seal.yaml` `lid_transfer_s` 4.5 → 1.5 (ARM #1 과 같은 하한, 실제 시간은 회전각 / 45 도/s 와 공중 회전 상한).
- `facility_arm_controller.py`: 든 물체 회전을 상하 이동에 나눠 싣기를 `PALLETIZE_CLEAN` 에서 `PLACE_LID` (덮개 볼트 방위 맞추기) 까지 넓힘.
  J1 · J6 · 공중 회전 상한과 빈 공구 빠른 직선은 이미 두 팔 공통.
- 계획기 (Isaac 없이): 덮개 놓기 회전 0 · 90 · 180 도 = 41.0 · 44.1 · 51.8 s → 39.1 · 41.3 · 43.9 s. 오버팩 넣기는 J1 상한이 정해 35.4 s 그대로.
- 테스트 `test_arm2_uses_arm1_swing_settings`. **Isaac 미확인** (덮개를 돌리며 올라가기 · 내려가기, 오버팩 넣기 축 어긋남 ≤ 5 mm).

## 7-3. 보호정지 · 출입 연동과 J1 30 도/s (2026-12-18)

- 라이트 커튼 정지를 제어 정지 (Stop Category 2) 로: 0.16 s 감속 (ISO 13855: 커튼 선 ~ 작업 반경 끝 0.48 m, 커튼 해상도 30 mm 가정 -> T <= 0.176 s).
- G11 선회 중 정지 (360 kg): 45 도/s 는 손목 J4 110 % · 갈고리 1.54 mm 로 FAIL -> **J1_LOADED_PEAK_DEG_S 45 -> 30 도/s** 에서 J4 76 %, 갈고리 0.96 mm, 걸림 7.4 mm 로 PASS (README G13 「선회 중 보호정지」).
- 그 대가: 계획기 ARM #1 평균 32.1 -> 33.4 s (360 kg, 8 자리, 최대 33.8 -> 36.1 s).
- 지게차 출입 연동 (`conveyor_diverter/entry_gate.py`), 펜스 비상정지 버튼 모형 (`facility/estop_buttons.py`), 커튼 침입 시험 `INTAKE_CURTAIN_TEST`.
- 남은 일: 갈고리 0.96 mm 는 한도 1 mm 에 가까움. 커튼 선을 바깥으로 옮기거나 출입구 근처 감속이면 여유가 생김 (맵을 안 바꾸는 쪽은 후자).

## 8. 실행 중 본 경고 (이번 변경과 무관해 보임)

- `경로 계획 계산 프로세스: 보내지 못함 (BrokenPipeError) -> 메인 스레드에서 계산` — 매 실행.
- ARM #3 손목 카메라 prim 없음 (기존, 팀 위키 PF-006).
- 재포장: `Empty typeName for .../Unit_001/Seal/Bolts/bolt_0/factory_bolt_loose.xformOpOrder` (기본 라인 실행에서 1 회).
- `main` 에는 `project` 브랜치의 시작 상태 환경 변수 (`INTAKE_PREFILL_*`, `INTAKE_STORAGE_*`, `INTAKE_FORKLIFT_SPEED_SCALE`) 가 없음.

## 9. 관련

- G13 표: `isaacsim/fanuc_m900ib700e/README.md`
- 팀 위키 (`songhs-arm`): FM-ARM-002 (라벨 회전 중 미끄러짐), ADR-006 (공중 회전 상한) — 이번 결과로 Evidence 추가 후보
- 12-16 작업: `project` 브랜치 커밋 33ca506 ~ cf7ed46
