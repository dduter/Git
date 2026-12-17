# fanuc_m900ib700e

FANUC M-900iB/700E 로봇팔 + 방사상 4갈고리 그리퍼(radial gripper)로 200L 드럼을 집어 팔레트 · 320L 오버팩에 옮기는 Isaac Sim 시험 코드와 에셋.
USD끼리는 상대 경로로 참조하므로 `assets/`, `usd/`, `../scene/assets/drum_overpack_band/`의 상대 위치를 유지해야 합니다.
이 폴더는 `rokey_project_b1_pjt3`의 `songhs-arm` 브랜치 `Newton_physics/`에서 필요한 것만 옮긴 것입니다 (전체 설계 · 계획은 그 브랜치의 `PLAN_GRIPPER_OVERPACK320L.md`).

## 구조

| 경로 | 내용 |
| --- | --- |
| `assets/radial_gripper/` | 그리퍼 URDF `radial_gripper.urdf`와 설계 사양 `radial_gripper.json`. `gripper/radial_gripper.py`가 생성한 파일이라 직접 고치지 않음 |
| `assets/kinematics/fanuc_m900ib700e_chain.json` | 로봇 USD에서 뽑은 관절 사슬 (`motion/extract_chain.py` 산출물, CPU 기구학 입력) |
| `usd/m900ib700e/` | FANUC M-900iB/700E 로봇 USD (Isaac Sim 6.0 공식 에셋 사본, `LICENSE` 동봉) |
| `usd/radial_gripper/` | 그리퍼 USD (`radial_gripper.usd` + `configuration/`). URDF를 Isaac Sim에서 변환한 결과 |
| `assets/radial_gripper_v2/`, `usd/radial_gripper_v2/` | 그리퍼 v2 (산업용 형상) URDF · JSON · OBJ 메시 · 미리보기와 변환된 USD. `gripper/radial_gripper_v2.py`가 생성. 아래 「그리퍼 v2」 참고 |
| `gripper/` | 그리퍼 생성기 `radial_gripper.py`(v1) · `radial_gripper_v2.py`(v2) (치수 · 강도 · 간섭 검사 + URDF/JSON 생성), `payload_check.py`(로봇 가반 · 모멘트 사용률), `tests/` |
| `motion/` | CPU 기구학 `kinematics.py`(FK, 그리퍼 수직 DLS IK, 수직 직선 경로), `extract_chain.py`, `tests/` |
| `sim/` | Isaac Sim 시험 스크립트. `fanuc_asset.py`(로봇 로더), `gripper_rig.py`(로봇 + 그리퍼 조립 공통 코드), `test_gripper_g*.py`, `show_scene_cob.py`, `probe_drum_collider.py` |
| `artifacts/` | 시험 로그 출력 위치 (`.gitkeep`만 커밋) |

드럼 · 오버팩은 팀 공용 에셋 `isaacsim/scene/assets/drum_overpack_band/`(`assets_drums_packs.usd`, `overpack_320L.usd`)를 기본으로 씁니다.

## 실행

모든 명령은 저장소 루트에서 실행합니다.

### CPU 시험 (Isaac Sim 불필요, `usd-core` · `numpy` · `pytest`)
```
python3 -m pytest -q isaacsim/fanuc_m900ib700e/gripper/tests isaacsim/fanuc_m900ib700e/motion/tests
```

### 그리퍼 파일 다시 만들기
```
python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper.py               # 검사 + URDF/JSON 생성 (assets/radial_gripper/)
python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper.py --check-only  # 검사만
python3 isaacsim/fanuc_m900ib700e/gripper/payload_check.py                # 가반 · 모멘트 표
python3 isaacsim/fanuc_m900ib700e/motion/extract_chain.py --usd isaacsim/fanuc_m900ib700e/usd/m900ib700e/m900ib700e.usd   # 관절 사슬 JSON
```
그리퍼 USD(`usd/radial_gripper/`)는 저장소에 들어 있어 평소에는 다시 만들지 않습니다. URDF를 바꿨다면 `REIMPORT_GRIPPER=1`을 붙여 실행하면 Isaac Sim이 URDF에서 USD를 다시 변환합니다 (`usd/radial_gripper/`를 지우고 새로 만듦).

### Isaac Sim 시험 (Isaac Sim 5.1+)
```
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g1g2.py                    # G1 부착 · 질량, G2 열기 · 닫기
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g3.py 380                  # G3 드럼 매달기 (100 | 380 | 420 kg)
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g4.py 380                  # G4 이송 · 기울이기
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g8.py 380                  # G8 오버팩에 넣고 해제
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g10.py 380 0.625           # G10 팔레트 칸 놓기 (질량, 드럼 간격)
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g11_transfer.py pallet 4.0 380    # G11 / G13 픽업 -> J1 90° 이송 -> 적재 (pallet | overpack, 이송 s, 질량)
GRIPPER_VERSION=v2 G11_PHYSICS_HZ=60 G11_SPIN_DEG=180 G11_SPIN_PEAK=25 ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g11_transfer.py pallet 3.0 380   # 반입 라인 조건
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/probe_drum_collider.py                  # 드럼 콜라이더 경계 진단 (headless)
~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/show_scene_cob.py                       # 팀 scene 위에 로봇 · 드럼 · 팔레트 · 오버팩을 놓고 창으로 보기
```
- 로그는 `artifacts/`에 남습니다 (예: `gripper_g3_380.log`).
- `show_scene_cob.py [scene_usd] [hold_minutes=30]`: `scene_usd`를 생략하면 기본 바닥·조명 스테이지를 새로 만들어 로봇·드럼·팔레트·오버팩을 배치합니다. 이 스크립트는 항상 창을 띄웁니다.
- `ISAAC_GUI=1`을 붙이면 창을 띄우는 시험 스크립트(G 시험)가 headless 대신 GUI로 실행됩니다. 예: `ISAAC_GUI=1 ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g3.py 380`
- 다른 드럼 에셋 폴더를 쓰려면 `TEAM_DRUM_DIR=<assets_drums_packs.usd 와 overpack_320L.usd 가 든 폴더>`를 붙입니다. 예: `TEAM_DRUM_DIR=~/Downloads/drum_assets ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g11_transfer.py overpack`
- 로봇 모델은 `FANUC_MODEL=m900ib700e|m900ib700|m900ib280` 또는 인자로 고릅니다. 기본 `m900ib700e`만 `usd/`에 있고, 나머지는 Isaac 6.0 S3 원본을 직접 참조합니다.

## 출처 · 라이선스

| 대상 | 출처 | 라이선스 |
| --- | --- | --- |
| `usd/m900ib700e/` | Isaac Sim 6.0 에셋 라이브러리 `Isaac/Robots/Fanuc/m900ib700e` 사본 (수정 없음) | CC BY 4.0 (`usd/m900ib700e/LICENSE`) |
| `../scene/assets/drum_overpack_band/` | 팀원이 만든 200L 드럼 · 320L 오버팩 (제원서 기반) | 팀 자료 |
| `assets/radial_gripper/`, `usd/radial_gripper/` | `gripper/radial_gripper.py`가 생성 (URDF/JSON), Isaac Sim URDF importer가 변환 (USD) | 이 저장소 |

## Isaac 시험 결과

2026-12-11, 공용 노트북 Isaac Sim 5.1, FANUC M-900iB/700E, 드럼 에셋은 팀원 에셋(제원서대로, 콜라이더 32각). 로그 원본은 노트북 `logs/`. 전체 계획 · 결정 · 남은 일은 `rokey_project_b1_pjt3`의 `songhs-arm` 브랜치 `PLAN_GRIPPER_OVERPACK320L.md` §8 참고.

| 시험 | 결과 | 핵심 값 (measured: 노트북 logs/) |
|:---|:---|:---|
| P2-0 700E 로봇 | PASS | 관절 한계 · 토크 · 속도 = 기대값, 0 자세 유지 오차 0.0017 rad |
| G1 부착 · 질량 | PASS | 그리퍼 관절 4개 articulation 안, 질량 80.72 kg = 생성기, 부착 오차 0 mm |
| G2 열기 · 닫기 | PASS | 파지 · 해제 · 열림 위치 오차 0.01 mm |
| G3 100 / 380 / 420 kg 매달기 10초 | PASS | 미끄러짐 ≤ 0.04 mm, 기울기 ≤ 0.017°, 드럼 축 어긋남 ≤ 0.14 mm |
| G4 이송 · ±15° 기울이기 (팔레트 들어올리기 방식) | FAIL | 드럼이 갈고리 안에서 옆으로 4.2 mm (막대-밴드 틈 3 mm + 32각 손실) → 남은 걸림 5.8 mm (< 6) |
| G8 오버팩 넣고 해제 (오버팩 들어올리기 방식) | PASS | 벽 접촉 없음, 안착 0.043 m/s, 해제 14.0 mm, 드럼이 오버팩과 함께 내려감 |
| G10 팔레트 칸 놓기 (팔레트 들어올리기 방식) | 갈고리 쪽 PASS | 옆 드럼 생성 위치 문제로 G10c 는 무효 → G11 로 대체 |
| **G11 로봇이 픽업 → J1 90° 이송 → 적재** | **PASS** (팔레트 · 오버팩) | 경로 추종 ≤ 0.89 mm, 안착 0.050 m/s, 오버팩 중심 차 3.05 mm, 옆 드럼 이동 0 mm |
| **G13 이송 속도** (90°, 팔레트) | 아래 표 | |

**G13 이송 시간별** (380 kg)

| 90° 이송 시간 | J1 최고 | 남은 걸림 (≥ 6) | 축 들림 (≤ 2) | 손목 최대 (700E 대비) | 놓을 때 드럼 축 어긋남 | 판정 |
|---:|---:|---:|---:|---:|---:|:---|
| 6.0 s | 22.5°/s | 9.5 mm | 1.2 mm | 20 % | 1.2 mm | PASS |
| **4.0 s** | **33.8°/s** | **8.7 mm** | **1.3 mm** | **23 %** | **3.1 mm** | **PASS** |
| 3.0 s | 45.0°/s | 7.6 mm | 1.2 mm | 26 % | 5.6 mm | PASS |
| 2.0 s | 67.5°/s | 5.1 mm | 3.8 mm | 58 % (J4) | 11.4 mm | FAIL |
| 1.7 s | 79.5°/s | 4.6 mm | 1.2 mm | 72 % (J4) | 9.5 mm | FAIL |

**G13 반입 라인 조건** (v2, 90° 이송 3.0 s = J1 최고 45°/s = 시설 `J1_LOADED_PEAK_DEG_S`, 2026-12-17). `G11_PHYSICS_HZ` · `G11_SPIN_DEG` · `G11_SPIN_PEAK` 로 물리 Hz 와 드럼을 든 채 J6 회전을 고릅니다.

| 조건 | 남은 걸림 (≥ 6) | 축 들림 (≤ 2) | 손목 최대 (700E 대비) | 놓을 때 드럼 축 어긋남 | 판정 |
|---|---:|---:|---:|---:|:---|
| 팔레트 380 kg, 60 Hz | 11.7 mm | 0.46 mm | 17 % | 0.2 mm | PASS |
| 팔레트 380 kg, 120 Hz | 9.7 mm | 1.26 mm | 24 % | 5.7 mm | PASS |
| 팔레트 110 kg, 60 Hz | 11.6 mm | 0.39 mm | 7 % | 1.0 mm | PASS |
| 오버팩 380 / 110 kg, 60 Hz | 11.7 / 11.6 mm | 0.46 / 0.39 mm | 17 / 7 % | 0.2 / 1.0 mm | PASS |
| 팔레트 380 kg, 60 Hz, 든 채 J6 180° (최고 25 · 35 · 45 · 67°/s) | 11.7 mm | ≤ 0.49 mm | 17 % | 0.8 ~ 0.9 mm | PASS |
| 팔레트 110 kg, 60 Hz, 든 채 J6 180° (최고 25 · 67°/s) | 11.5 / 11.4 mm | ≤ 0.42 mm | 7 % | 1.5 / 1.7 mm | PASS |

든 채 회전은 이송 높이에서 멈춘 채 J6 만 돌린 값입니다 (시설은 상하 이동과 겹쳐 돌림).

**G13 선회 중 보호정지** (v2, 360 kg, 60 Hz, 선회 한가운데에서 정지, 4 s 멈춘 뒤 같은 시간으로 재가속, 2026-12-18). `G11_STOP_AT` · `G11_STOP_RAMP` · `G11_STOP_HOLD`.
정지 시간 0.16 s 는 ISO 13855 안전 거리 (커튼 선 ~ ARM #1 작업 반경 끝 0.48 m) 에서 정함 (`facility_arm_controller.PROTECTIVE_STOP_RAMP_SEC`).

| J1 최고 | 정지 | 더 돈 J1 | 남은 걸림 (≥ 6) | 축 들림 (≤ 2) | 손목 J4 (700E 대비) | 갈고리 (± 1 mm) | 판정 |
|---:|---|---:|---:|---:|---:|---:|:---|
| 45°/s | 즉시 (1/60 s) | 0° | 6.8 mm | 8.5 mm | 236 % | 2.46 mm | FAIL |
| 45°/s | 0.16 s | 3.2° | 6.9 mm | 1.75 mm | 110 % | 1.54 mm | FAIL |
| **30°/s** | **0.16 s** | **2.2°** | **7.4 mm** | **0.45 mm** | **76 %** | **0.96 mm** | **PASS** |

그래서 드럼을 든 J1 최고 속도 `J1_LOADED_PEAK_DEG_S` 를 30°/s 로 둡니다 (90° 선회 4.5 s).

## 그리퍼 v2 (산업용 형상)

v1(허브 + 긴 상자 막대)은 시뮬레이션에서는 잡지만 실제로는 막대 굽힘이 커서 파손되기 쉬운 형상이라, 같은 갈고리 원리로 형상을 다시 만들었습니다. `sim/`의 G 시험 스크립트는 기본값이 여전히 v1이고, **`GRIPPER_VERSION=v2`** 를 붙이면 v2를 씁니다. 시설 시뮬레이션(`facility_arm_controller.py`)은 **기본값이 v2**입니다. 그리퍼 USD와 갈고리 위치 · 질량 · 무게중심 사양 JSON을 같은 버전으로 읽으며, `GRIPPER_VERSION=v1`을 붙이면 v1로 돌아갑니다. `test_facility_arms.py`도 같은 환경변수를 따릅니다.

| 항목 | v1 | v2 |
| --- | --- | --- |
| 구조 | 허브 상자 + 막대 103 mm 매달림 | 드럼 윗면 바로 위 4갈래 캐리어, 막대 레버 61 mm, 기둥-캐리어 이음에 삼각 보강판 8장 |
| 구동 | 갈고리마다 서보 | 모터 1개 + 자기 잠금 웜 + 베벨 + TR16 나사 4개 동기 (질량으로 반영) |
| 걸림 e / 틈 c | 10 / 3 mm | 12 / 2 mm, 오버팩 안 풀 위치는 입술-밴드 = 막대-벽 3.05 mm 로 균형 |
| 갈고리 위치 (파지 / 풀기 / 열기) | 0 / 14.0 / 29.6 mm | 0 / 15.9 / 31.8 mm |
| 질량 · 380 kg 손목 사용률 | 80.7 kg · 76.4 % | 64.0 kg · 75.6 % |
| 색 | — | 로봇 에셋 재질과 같게 (노랑 1,1,0 / 검정 / 회색 0.8) |

```
GRIPPER_VERSION=v2 ISAAC_GUI=1 ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/test_gripper_g11_transfer.py overpack 4.0 380
GRIPPER_VERSION=v2 ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/show_scene_cob.py isaacsim/scene/usd/radwaste_lineup.usda
python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper_v2.py      # 검사 + assets/radial_gripper_v2/ 생성
```
- 생성기를 바꾸면 `GRIPPER_VERSION=v2 REIMPORT_GRIPPER=1`로 한 번 실행해 `usd/radial_gripper_v2/`를 다시 만듭니다.
- 시험 결과 (팀원 드럼 380 kg, 이송 4 s): 이 폴더 구성 그대로 G1/G2 · G4 · G11 오버팩 통과 (USD 질량 64.01 kg = JSON, G4a 남은 걸림 8.98 mm, G4d 여유 0.68 mm, G11 오버팩 중심 오차 4.12 mm). G3 · G8 · G11 팔레트는 보강판 추가 전 형상으로 통과. G4 는 「남은 걸림 ≥ 6 mm」(G4a) 와 「흔든 뒤 갈고리 쪽 쏠림 < 풀 때 틈」(G4d) 으로 판정합니다.
- 설계 근거 · 시험 기록: `songhs-arm` 브랜치 `PLAN_GRIPPER_OVERPACK320L.md` §9.
