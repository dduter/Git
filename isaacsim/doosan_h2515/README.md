# doosan_h2515

Doosan H2515(6축, 도달 1.5 m, 가반 25 kg) 플랜지에 분사 랜스 노즐을 달아, 돌리지 않는 200L 드럼의 표면 오염을 물로 씻어 내는 로봇 셀입니다. 오염 모델 · 세척 스테이션 씬 · 세척 플래너 · 실행 루프는 공용 기능 [../scene/drum_decon/](../scene/drum_decon/README.md)에 있고, 이 디렉토리는 로봇 에셋과 셀 설정을 가집니다.

- **천장 부스 셀**(기본): 두 벽과 천장으로 된 부스(나머지 두 면은 뚫림)의 천장에 로봇을 거꾸로 매답니다. 드럼 축 바로 위, 0.15 m 랜스, 분사각 30°.
- **받침대 셀**(`--pedestal`): 드럼 옆 받침대 위에 세운 이전 셀. 0.5 m 튜브 노즐, 분사각 15°.
- 시설 씬(`../scene/facility/`)에는 연결하지 않았습니다. 시설의 제염부스는 그대로이고, 이 디렉토리는 세척 방식을 따로 구현한 것입니다.

> 천장 부스 셀은 물을 포함한 전체 세척 검증(`--validate`)을 아직 돌리지 않았습니다. 확인한 것은 계획(실패 0건), 단위 테스트, Isaac Sim에서 씬이 열리고 세척이 시작되는 것까지입니다. 30° 원뿔이 제염률에 주는 영향도 아직 재지 않았습니다.

## 구조

| 경로 | 내용 |
| --- | --- |
| `assets/doosan_robot2/` | Doosan Robotics 공식 `dsr_description2`의 H2515 URDF(흰색) · xacro · 시각/충돌 mesh. 수정 없는 사본이며 `LICENSE`(Apache-2.0)와 `SOURCE.json`(커밋, 파일별 SHA-256) 동봉 |
| `assets/COLCON_IGNORE` | 저장소 루트에서 `colcon build`할 때 위 패키지를 건너뛰게 함 |
| `usd/h2515/` | 로봇 USD (`H2515.usd` + `configuration/`)와 요약 `H2515.json`. URDF를 Isaac Sim에서 변환한 결과라 직접 고치지 않음 |
| `drum_wash/cache_doosan_h2515.py` | 공식 설명 파일을 고정 커밋에서 받아 `assets/doosan_robot2/`에 둠 (이미 있으면 받지 않고 SHA-256만 다시 기록) |
| `drum_wash/import_h2515.py` | URDF → `usd/h2515/` (관절 위치 드라이브, 자기 충돌 끔) |
| `drum_wash/wash_workspace.py` | 시뮬레이터 없이 베이스 위치 · 높이 · 노즐 장착을 바꿔 가며 도달 범위를 비교하고, 전체 세척을 계획 |
| `drum_wash/config/drum_decon_ceiling.yaml`, `drum_decon_pedestal.yaml` | 셀 설정: 드럼, 오염, 방사선 감시기, 부스 또는 받침대, 로봇 캡슐 · 홈 자세, 경로 규칙. 경로는 모두 `isaacsim/` 기준 상대 경로 |
| `drum_wash/tests/` | 공식 URDF 사슬과 두 셀 설정의 단위 테스트 |
| `sim/drum_decon.sh` | 실행기 (`--import`, `--workspace`, `--pedestal`, 그 밖에는 `../scene/drum_decon/sim_runner.py`로 전달) |
| `artifacts/` | 도달 범위 비교 결과 출력 위치 (`.gitkeep`만 커밋) |

세척 씬 파일은 실행할 때 `../scene/usd/drum_decon_h2515_ceiling.usda`(받침대 셀은 `…_pedestal.usda`)에 다시 쓰이고, 실행 결과는 `../scene/artifacts/drum_decon/`에 쌓입니다.

## 실행

모든 명령은 저장소 루트에서 실행합니다.

### CPU 시험 (Isaac Sim 불필요, `numpy` · `pyyaml` · `pytest`)
```bash
python3 -m pytest -q isaacsim/doosan_h2515/drum_wash/tests isaacsim/scene/drum_decon/tests
```

### Isaac Sim (Isaac Sim 5.1, GPU 필요)
```bash
bash isaacsim/doosan_h2515/sim/drum_decon.sh                                   # 창으로 보기, 세척 1회
bash isaacsim/doosan_h2515/sim/drum_decon.sh --headless --validate --preview   # 검증 + 보고서 + 이미지
bash isaacsim/doosan_h2515/sim/drum_decon.sh --pedestal --headless --validate  # 받침대 셀
bash isaacsim/doosan_h2515/sim/drum_decon.sh --headless --no-water --seconds 20 --preview   # 물 없이 빠르게
```
옵션과 출력은 [../scene/drum_decon/README.md](../scene/drum_decon/README.md#실행)에 있습니다. 처음 실행하면 세척 궤적을 계획하느라 1분쯤 더 걸리고(천장 셀 52초, 받침대 셀 38초), 그 뒤로는 캐시를 씁니다.

### 배치를 바꿀 때 (시뮬레이터 없이, Lula만 사용)
```bash
bash isaacsim/doosan_h2515/sim/drum_decon.sh --workspace --coarse            # workspace.grid 의 후보를 성긴 경로로 비교
bash isaacsim/doosan_h2515/sim/drum_decon.sh --workspace --plan              # workspace.chosen 으로 전체 세척 계획
bash isaacsim/doosan_h2515/sim/drum_decon.sh --workspace --plan --config isaacsim/doosan_h2515/drum_wash/config/drum_decon_pedestal.yaml
```

### 로봇 USD를 다시 만들 때
```bash
python3 isaacsim/doosan_h2515/drum_wash/cache_doosan_h2515.py     # assets/doosan_robot2/ (네트워크 필요)
bash isaacsim/doosan_h2515/sim/drum_decon.sh --import             # URDF -> usd/h2515/
```

## 로봇

- 관절 `joint_1`~`joint_6`은 `/h2515/joints/`에, 링크 `link_1`~`link_6`은 `/h2515/` 아래에 있습니다. `link_6`이 공구 플랜지이고 z축이 플랜지 밖을 향합니다.
- 관절 한계: 1 · 4 · 5 · 6축 ±360°, 2축 ±125°, 3축 ±160°. 어깨는 베이스에서 0.3443 m, 상완 0.7595 m, 전완 0.6195 m, 손목 0.121 m입니다.
- 팔 관절은 강한 위치 드라이브(1e6 N·m/rad, 감쇠 1e5)라 명령한 자세를 그대로 따릅니다. 토크 · 속도 한계는 URDF 값입니다.
- 노즐은 로봇 USD에 없습니다. 세척 씬을 만들 때 `link_6` 아래에 시각 형상으로 붙습니다(충돌체 없음, 플래너는 캡슐로 봄).

## 천장 부스 셀 (`drum_wash/config/drum_decon_ceiling.yaml`)

**부스** (`scene.booth`)

- 배수조 위에 천장을 얹은 두 벽입니다. 벽은 드럼 축에서 ±y로 1.45 m(안쪽 면), 배수조 바로 바깥 바닥에 섭니다.
  ±x 두 면은 뚫려 있습니다. 벽 두께와 천장 두께는 0.15 m, 천장 밑면 높이는 2.32 m입니다.
- 벽과 천장에는 충돌체가 있어 물이 튕깁니다. 플래너도 벽과 천장을 장애물(평면)로 봅니다.
- 방사선 감시기는 −y 벽 안쪽 면 앞(드럼 축에서 1.4 m)에 그대로 있습니다.
- 카메라(`camera:`)는 +x 열린 면으로 들여다봅니다.

**로봇 배치** (`workspace.chosen`, `scene.robot.mount: ceiling`)

- 베이스는 드럼 축 바로 위, 높이 2.30 m(천장 밑면의 2 cm 마운트 판 아래)입니다. 로봇 1축이 드럼 축과 같아서
  옆면 링은 1축 회전만으로 한 바퀴를 돕니다.
- `drum_wash/wash_workspace.py --coarse`로 비교한 결과(성긴 격자, 노즐 0.15 m):

| 베이스 높이 | 2.0 m | 2.15 | 2.3 | 2.45 |
|---|---|---|---|---|
| 옆면 도달(기존 분사 규칙, 드럼 바로 위) | 0.98 | 0.98 | 0.65 | 0.49 |
| 뚜껑 도달 | 0.30 | 0.10 | 0.93 | 1.00 |

  - 낮으면 뚜껑 위에서 팔을 접을 자리가 없고, 높으면 아래쪽 링에 닿지 않습니다.
  - 아래쪽 링을 더 가파르게 내려 뿌리도록 바꾸면(`low_tilt_deg: 45`, `low_tilt_below: 0.5`) 2.3 m에서
    옆면 0.98, 뚜껑 1.00이 됩니다. 이 조합을 골랐습니다.
  - 드럼 축에서 0.2 m 이상 벗어나면 점수가 떨어집니다.
- 홈 자세는 `[-90, 90, -90, 0, 0, 0]`°입니다(상완은 천장 아래 수평, 전완은 +y 벽 쪽에서 아래로).
  전부 0이면 팔이 드럼을 뚫고 곧게 내려오므로, 씬 파일에 홈 자세를 관절 초기 상태로 적어 둡니다.
- 2축은 계획에서 15~125°로 제한합니다(`robot.planning_limits_deg`). 뚜껑이 어깨 0.74 m 아래에 있어 상완이
  수직 아래를 지나갈 수 없고, 그래서 2축 부호가 다른 두 자세 계열은 서로 이어지지 않습니다.

**노즐** (`scene.nozzle_shape: lance`, `nozzle_overrides.spray_angle: 30`)

- 길이 0.15 m, 플랜지 축에서 120°로 장착합니다. 구성은 스위블 볼 조인트(Ø34 mm), 육각 커플링 너트,
  Ø15 mm 랜스 파이프, 육각 노즐 몸체, 끝이 가늘어지는 팁과 오리피스입니다.
  이전에는 Ø36 mm 통짜 튜브 0.5 m였습니다. 충돌체 없는 시각 형상이라는 점은 같습니다.
- 분사 원뿔 전체 각을 15°에서 30°로 넓혔습니다. 0.35 m 거리에서 분사 자국 지름은 약 0.12 m에서 0.21 m가 됩니다.
  같은 유량이 넓게 퍼지므로 한 번 지날 때의 세기는 줄어듭니다. 제염률에 미치는 영향은 아직 재지 않았습니다.
- 물이 나오는 원판 반지름(`nozzle_radius` 0.012 m)은 그대로입니다. 입자 방출과 커버리지 모델이 이 값을 씁니다.

**경로 규칙** (`trajectory:`)

- 옆면: 링 10개를 ±180° 지그재그로 돌고, 전 구간 수직 분사입니다(`normal_arc_deg: 180`, `split_front: false`).
- 뚜껑: 래스터 대신 드럼 축 중심의 동심원 3개(반지름 0.05, 0.12, 0.19 m)를 안에서 밖으로 돕니다
  (`top_pattern: circles`). 래스터는 손목이 로봇 1축 위를 가로질러 관절이 튑니다.
  분사는 접선 방향으로 30° 기울여, 물을 돌려 밀어내고 노즐이 축 위에 오지 않게 합니다.
- 패스 사이 이동: 직선 관절 이동이 막히면 접기–회전–펴기 경유를 시도하고, 그래도 안 되면 관절공간 탐색
  (RRT-Connect)으로 길을 찾습니다. 지금 계획에서는 테두리 패스에서 옆면으로 갈 때 탐색이 쓰입니다.
- 1축은 ±360°라 같은 자세가 한 바퀴 차이로 둘 있습니다. 패스가 한계에 걸리면 한 바퀴 옮긴 시작점으로 다시 계획합니다.

**계획 결과** (`sim/drum_decon.sh --workspace --plan`, Isaac Sim 안에서도 같은 값)

- 3,451점, 실패 0건, 최소 클리어런스 3.4 cm, 총 230 s(분사 199 s)
- 옆면 링 10개 모두 ±179.1°, 뚜껑 원과 테두리 패스 360°

## 받침대 셀 (`drum_wash/config/drum_decon_pedestal.yaml`)

같은 로봇을 받침대에 올려 드럼 옆에 세운 이전 셀입니다(0.5 m 튜브 노즐, 분사각 15°).

- 점수는 옆면 링이 닿는 둘레 비율(면적 가중)과 뚜껑 경로의 도달 비율입니다. 성긴 격자(1,296개)의 최고 점수:

| 드럼 축–로봇 축 거리 | 0.55 m | 0.60 | 0.65 | 0.70 | 0.75 | 0.80 |
|---|---|---|---|---|---|---|
| 최고 점수 | 0.983 | 0.979 | 0.965 | 0.943 | 0.918 | 0.910 |

| 랜스 길이 | 0.2 m | 0.35 | 0.5 |
|---|---|---|---|
| 최고 점수 | 0.950 | 0.972 | 0.983 |

- 받침대 높이(베이스 z)는 0.65~0.85 m에서 같고(0.983), 0.55 m와 1.05 m에서는 0.967, 0.965로 떨어집니다.
- **선택**(`workspace.chosen`): 거리 0.60 m, 베이스 z 0.75 m, 랜스 0.5 m를 플랜지 축에서 60°로 장착.
  0.55 m가 조금 더 높지만 받침대와 드럼 벽 사이가 0.10 m밖에 남지 않아 0.60 m(틈 0.15 m)로 정했습니다.
- 받침대는 반지름 0.14 m 강철 기둥이고, 배수조 바닥에서 그레이팅을 지나 올라옵니다(`scene.pedestal`).
- 드럼에서 2.0 m 떨어져 세우면 H2515는 옆면의 절반 정도만 닿습니다(팔 길이로 어림한 값, 뚜껑은 닿지 않음).

**가까이 선 팔을 위한 경로 규칙** (`trajectory:`)

- 로봇과 드럼 사이에는 노즐을 똑바로 들 자리가 없습니다. 정면 ±40° 안에서는 노즐을 옆으로 최대 55° 돌려
  비스듬히 뿌립니다(`front_arc_deg`, `front_approach_deg`).
- 링 하나를 왼쪽·오른쪽 두 호로 나눕니다(`split_front`). 두 호는 정면에서 약 5° 겹치고 뒤쪽에서 만납니다.
  패스 이름은 `side_left`, `side_right`입니다.
- 수직 분사는 정면 ±60°까지(`normal_arc_deg`), 접근·이탈 직선은 0.10 m입니다.
- 홈 자세가 곧게 선 자세라 Lula IK가 첫 점에서 해를 못 찾습니다. 패스 첫 점은 굽힌 자세 격자에서도 풉니다
  (`planner.start_seeds`).
- 패스가 중간에 막히면(관절 한계, 팔꿈치 특이점) 첫 점에 닿는 다른 팔 자세들로 다시 계획해 가장 멀리 가는 것을 씁니다.
- 패스 사이 이동이 장애물에 가까우면 일부 관절을 먼저 움직이는 경유점을 씁니다.

**결과** (2026-12-11, 원본 브랜치에서 `--headless --validate --preview`로 잰 값)

| | H2515 받침대 셀 | FANUC (참고) |
|---|---|---|
| 계획 | 2,756점, 실패 0건, 최소 클리어런스 3.05 cm | 2,573점, 0건, 3.01 cm |
| 옆면 링 도달 | 좌우 각각 정면 −5°에서 뒤 174~179°까지 | ±177~179° |
| 시간 | 236 s (분사 211 s) | 213 s (196 s) |
| 추적 오차 | 관절 0.07°, 노즐 1.2 mm | 0.26°, 1.1 cm |
| 제염률 | 97.9% (옆 97.6%, 위 99.7%) | 98.7% (옆 98.5%, 위 99.7%) |
| 오염 영역 중 분사가 닿은 비율 | 옆 99.1%, 위 99.8% | 옆 99.5%, 위 99.8% |
| 50% / 90% 도달 | 117 s / 203 s | 108 s / 165 s |

- 이 저장소로 옮긴 뒤 같은 명령(`sim/drum_decon.sh --pedestal --headless --validate --preview`)으로 다시 돌린 결과: 계획 2,754점 · 실패 0건, 제염률 97.9%(옆 97.6%, 위 99.7%), 50% / 90% 도달 117 s / 202 s, 검증 항목 모두 통과.
- 검증 항목은 모두 통과했습니다. 방사선 감시기 경보는 194 s에 마지막으로 울렸고, 종료 시 오염에 의한 선량률은 0.09 µSv/h였습니다.
- 남은 오염은 FANUC 때와 같은 곳(롤링 후프, 위·아래 테두리)과 뒤쪽 이음부 근처입니다.
- 감시기(로봇 반대편, 드럼 축에서 1.4 m)와 로봇 링크 원점의 최소 거리는 1.08 m입니다.
- **한계**: 드럼 뒤쪽은 팔이 거의 다 펴져야 닿습니다(팔꿈치 특이점 근처). 그래서 계획이 작은 변화에 민감합니다.
  베이스 위치를 1 mm 옮긴 시험에서는 다른 팔 자세를 모두 시도해도 관절 점프 6건이 남았습니다.
  배치나 경로 설정을 바꾸면 `sim/drum_decon.sh --workspace --plan`으로 실패 0건인지 먼저 확인하세요.

## 출처 · 라이선스

- `assets/doosan_robot2/`: [doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2`의 사본 (커밋 `8a17c43590f30ed21b229fa9beb0047e66def641`, Apache-2.0, `assets/doosan_robot2/LICENSE`). 파란색 변형과 Doosan이 배포하는 USD는 쓰지 않아 넣지 않았습니다.
- 나머지는 `wonjun` 브랜치의 `isaac_sim/`(`scripts/cache_doosan_h2515.py`, `import_h2515.py`, `wash_workspace.py`, `config/drum_decon*.yaml`)에서 옮겼습니다.
