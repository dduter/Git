# intake_inspection

반입 게이트에서 들어오는 200L 드럼의 손상을 검사하기 위한 디렉토리입니다. 시설 Cam1 자리의 카메라와 입구 위 RealSense D455, 그리고 정상 드럼만으로 기준을 만드는 이상 탐지 모델(DINO 계열)을 담습니다.

**현재 상태**: 카메라 두 대를 달고 영상을 읽는 것과, 드럼에 파손 5종을 만들어 그 카메라로 찍는 것까지 되어 있습니다. 모델은 파일만 가져와 로드를 확인했고, 카메라 영상과는 아직 연결하지 않았습니다. 시설 실행기(`facility/sim_runner.py`)에도 아직 붙이지 않았습니다.

## 구성

검출 코드 (이상 탐지 모델, 판정 합치기 · 임계값, 형상 채널 깊이 그림, 라벨 판독) 는 저장소의 [ros2_ws/src/drum_vision](../../../ros2_ws/src/drum_vision/README.md)
라이브러리에 있고, 여기 있는 같은 이름의 모듈은 그것을 다시 내보내거나 설정(plan)의 값을 넣어 부릅니다. 이 패키지를 import 하면
`__init__.py` 가 `ros2_ws/src/drum_vision` 을 `sys.path` 에 넣습니다 (설치하지 않아도 됨). ROS 2 노드(ros2_ws/src/nuclear_intake)도 같은 라이브러리를 씁니다.

```
intake_inspection/
├── config/gate_camera.yaml   검사 카메라 두 대(cam1 = 시설 Cam1 자리, entrance = 입구 위 D455)의 위치, 보는 지점, 찍는 위치, 해상도, 검사 조명(lighting)
├── drum_mix.py               반입 드럼 구성: 확률과 시드로 등급 · 파손 · 겉면 오염 · 선량 계측값 뽑기, 게이트 판정 (Isaac Sim 없이 import)
├── config/drum_mix.yaml      그 확률 · 시드 · 투입 간격
├── contamination.py          겉면 오염(얼룩) 표현: 드럼 몸체 그림에 얼룩을 입혀 그 드럼에만 붙이기 (그림은 NumPy · PIL, 붙이기는 pxr)
├── inspection.py             검사 연동의 공통 부분: 찍는 위치, 잘라 낼 영역, 게이트 판정 (Isaac Sim 없이 import).
│                             임계값 · 형상 채널 깊이 그림 · 파손 / 오염 판정은 drum_vision.verdicts · depth_shape 에 설정값을 넣어 부름
├── config/inspection.yaml    그 설정: 서버 포트, 외형 모델, 형상 채널(오염 판정), 라벨 촬영 위치, 기준 만들기
├── sensor_noise.py           저장하는 영상에 넣는 D455 센서 잡음: 컬러(광자 · 읽기 잡음), 깊이(시차 잡음 · 가림 그림자 · 경계 빠짐)
├── live_inspection.py        재생 중 D455 영상 찍기 · 저장(별도 스레드) · 서버에 보내기 (Isaac Sim 파이썬)
├── inspection_client.py      검사 서버와 주고받는 쪽 (표준 라이브러리만)
├── inspection_server.py      검사 서버: 이상 탐지 모델 + 라벨 판독기 (모델용 venv)
├── inspection_fit.py         모은 영상으로 외형 검사의 기준 만들기 (모델용 venv)
├── feature_viz.py            표상 보기: 기준 · 드럼 패치 특징의 PCA RGB, 패치 거리 히트맵, 점수, 드럼 단위 차이 벡터 그림 + UMAP 용 features.npz (모델용 venv)
├── feature_umap.py           features.npz 의 패치 특징을 UMAP 으로 그림 (numpy · umap-learn · matplotlib 만, 별도 venv)
├── feature_probe.py          표상의 성질을 통제 실험으로 봄: 국소 변화가 번지는 범위, 이동 · 깊이 차 · 밝기 · 센서 잡음, 찌그러짐 검출 한계, 층별 AUROC, 잔차 방향 선형 분류 (모델용 venv)
├── inspection_models.py      장면마다 모델을 하나씩 다루는 부분 (모델용 venv). drum_vision.anomaly.bank 에 기준 폴더 · 점 맵 계산을 넣음
├── gate_camera.py            설정 읽기, 장착 자세, 투영 · 점 맵 계산, 옆면이 보이는 범위 (numpy 만 사용, Isaac Sim 없이 import)
├── gate_camera_usd.py        USD 에 D455 달기, 시설 + D455 USD 쓰기, 컬러 · 깊이 프레임 읽기 (Isaac Sim 파이썬)
├── drum_damage.py            드럼 파손 5종의 변형 식, 찌그러진 충돌체의 볼록 조각 나누기 (numpy 만 사용, Isaac Sim 없이 import)
├── drum_damage_usd.py        스테이지의 드럼에 파손 적용 · 되돌리기 (겉모양 + 충돌체, pxr)
├── models/                   이상 탐지 모델 AnomalyDINO · SubspaceAD · CFM: drum_vision.anomaly 를 다시 내보내고 가중치 폴더를 알려 줌
│   │                         (자세한 내용은 models/README.md, 라이선스 사본은 그대로 둠)
│   └── weights/              가중치 · 기준 약 4.4 GB (Git 제외. 도커 이미지에는 넣지 않고 실행 때 읽기 전용으로 붙임)
├── models.sh                 모델용 venv 를 만들고 Isaac Sim 파이썬으로 모델 코드를 실행
├── requirements-models.txt   모델에 추가로 필요한 패키지 (timm)
├── constraints-training.txt  Isaac Sim 에 들어 있는 torch · numpy 버전 고정
├── .venv-models/             models.sh 가 만드는 venv (Git 제외)
└── tests/                    장착 자세 · 투영 · 파손 형상 단위 테스트 (Isaac Sim 없이 실행)
```

## 검사 카메라 (Cam1 + 입구 D455)

> **2026-12-14 변경**: 게이트 상판의 D455(`gate`)를 없애고 시설의 Cam1 자리 카메라(`cam1`)로 바꿨습니다.
> - `cam1`: 시설 설정 `vision_cameras.cam_1_intake_scanner` 의 광학(24 mm, 1920 × 1080, 화각 약 47° × 28°)과 자세를 쓰되, 판정 지점 0.75 m 앞의 드럼을 보도록 상류로 옮겼습니다 (위치 (1.60, 17.05, 1.26), 보는 곳 (1.30, 15.85, 1.09)). 벨트 북쪽에서 드럼 옆면의 **라벨 높이 띠(약 0.6 m)만** 봅니다. prim 은 `/World/Facility/Equipment/IntakeCam1`.
> - 드럼은 라벨을 북쪽(Cam1 쪽)으로 두고 올라옵니다 (`drum_mix.yaml` 의 `drum_yaw_deg: 90`).
> - `entrance` D455 의 위치와 방향은 그대로이고, 찍는 위치만 0.45 m 한 곳으로 줄였습니다 (전에는 0.45 m, 0.25 m 두 곳). 옆면을 전체 높이로 보는 범위는 계산값으로 104° → 84° 입니다.
> - **아래 표 · 보이는 범위 · `view_gate_camera.py` 설명은 바꾸기 전(`gate` D455) 기준이고 다시 정리하지 않았습니다.** `view_gate_camera.py` 는 `intake_line.sh` 가 쓰지 않아 저장소에 넣지 않았습니다 (로컬 확인용). 지금 값은 `config/gate_camera.yaml` 과 `tests/test_gate_camera.py` 가 기준입니다.

| 항목 | `gate` | `entrance` |
| --- | --- | --- |
| 위치 | 스캐너 게이트 상판의 입구 쪽 면 가운데 (벨트 축 위). 센서 원점 (2.06, 15.85, 1.80) m (상판 면에서 0.08 m, 드럼 위 끝보다 0.25 m 위) | 입구 벽 안쪽 면, 반입 개구부 위 가운데 (벨트 축 위). 센서 원점 (0.90, 15.85, 2.10) m |
| 방향 | 입구(서쪽 반입 터널) 쪽을 37° 내려다봄 | 나가는 쪽(동쪽)을 48° 내려다봄 |
| 보는 곳 | 드럼의 앞면(라벨)과 윗면 | 드럼의 뒷면과 윗면(덮개 · 밴드) |
| 찍는 위치 (드럼 중심 x) | 1.10 | 1.80, 1.60 (지나가는 동안 두 번) |
| prim | `/World/Facility/Equipment/GateD455` | `/World/Facility/Equipment/EntranceD455` |

- **두 대 모두 벨트 축 위에서 비스듬히 내려다봅니다** (2026-12-14 변경. 전에는 `gate` 가 북쪽 기둥의 드럼 몸통 높이, `entrance` 가 개구부 남쪽 모서리 위에서 대각선으로 봤습니다). 드럼이 라벨을 진행 방향으로 두고 나오므로(`drum_mix.yaml` 의 `drum_yaw_deg: 0`), 게이트 상판에서 내려다보면 라벨이 정면에 옵니다. 위에서 보면 라벨의 세로만 눌리고 바코드의 막대 폭은 줄지 않습니다.
- **게이트 구조물을 옮겼습니다** (`config/gate_camera.yaml` 의 `gate_structure`, `gate_camera_usd.attach_gate_structure`). 시설 USD 의 스캐너 게이트(`Conveyors/Scanner_*` 네 개)는 이 기능이 만드는 USD 에서만 끄고, 같은 단면 · 재질로 `/World/Facility/Equipment/IntakeGate` 에 다시 만듭니다. `facility/` 의 파일과 `facility_zones.yaml` 은 바꾸지 않았습니다.
  - 판정 지점(`scanner_xy` = 2.05)보다 **0.30 m 하류**(x = 2.35): 카메라가 반입 터널을 다 빠져나온 드럼을 보게.
  - 상판을 **0.29 m 낮춤** (z 1.78 ~ 2.00, 기둥 높이 1.95): 카메라가 라벨에 가까워지게. 드럼 위 끝(1.53)과 상판 아래 사이는 0.25 m.
  - 선량 계측과 경로 판정은 전과 같이 `scanner_xy` 에서 합니다 (첫 분기점의 입구 빔 2.40 보다 앞이어야 하기 때문). 첫 분기점의 입구 빔은 옮긴 게이트의 두 기둥 사이를 지납니다.
- 컬러 카메라 prim 은 `RSD455/Camera_OmniVision_OV9782_Color` (에셋과 같은 이름), 화각 약 90.5° × 64.9° 입니다. 해상도는 두 대 모두 800 × 500 입니다 (2026-12-16 에 1280 × 800 에서 내림, 줄인 영상으로 본 시험 결과는 `conveyor_diverter/README.md` 의 "검사 카메라 800 × 500"). 예전 게이트 카메라를 960 × 600 으로 직접 렌더했을 때는 움직이는 드럼의 라벨 판독이 떨어졌으니, 다시 모은 영상으로 라벨 판독을 꼭 확인합니다.
- 깊이는 컬러 카메라 시점에서 잰 영상 평면까지 거리(m)라 컬러 영상과 픽셀이 맞습니다.
- 거리의 기준점(판정 지점), 벨트 높이, 입구 방향은 `facility/config/facility_zones.yaml` 에서 읽고 `config/gate_camera.yaml` 에는 기준점에서 잰 오프셋만 적습니다.
- **받침**: 면에 붙는 판 → 봉 → 볼 조인트 → 봉 → 카메라 뒷면 받이로 이어집니다. 카메라 본체(폭 124 × 높이 29 × 깊이 26 mm)는 받이 앞면에만 닿고 상판 · 벽에서 3 cm 넘게 떨어져 있습니다. 치수는 `config/gate_camera.yaml` 의 `mount_hardware`, 형상은 `gate_camera.bracket_parts` 입니다.
- 본체는 기본으로 **단순 형상**(상자 + 앞 유리 + 렌즈 자리 표시)과 카메라 prim 하나로 만듭니다 (`config/gate_camera.yaml` 의 `sensor.body: simple`). `asset` 으로 바꾸면 NVIDIA 공식 D455 에셋을 불러오는데, 그 본체는 강체로 저장돼 있어 달 때 강체 · 질량 스키마를 떼고 IMU 를 끕니다.
- **이 배치로는 모델 기준을 아직 다시 만들지 않았습니다.** `models/weights/inspection/` 의 기준은 옮기기 전 장면의 것이라 맞지 않습니다. 검출을 다시 돌리려면 `intake_line.sh --calibrate` 로 영상을 새로 모아야 하고, 그 전에는 `intake_line.sh --no-models` 로 돌립니다. 아래 문서의 판정 · 라벨 판독 수치도 옮기기 전 배치에서 잰 것입니다.

### 검사 조명

1.2 배 맵 (project 브랜치)에서는 시설 천장 등기구(`facility/facility_builder.py` 의 `Lighting`, 예전 맵 자리 그대로)가 검사 지점에서 멀어져 (가장 가까운 HallWest 까지 7.6 m → 9.7 m) 드럼 옆면이 어두웠습니다. 이 기능이 만드는 USD 에만 첫 검출부 조명을 더합니다 (`config/gate_camera.yaml` 의 `lighting`, `gate_camera_usd.attach_inspection_lights`, `/World/Facility/Equipment/IntakeInspectionLights`). 시설 파일은 바꾸지 않습니다.

| 조명 | 자리 | 하는 일 |
| --- | --- | --- |
| `overhead` | 판정 지점 상류 0.50 m, 벨트 위 2.70 m, 1.40 × 0.36 m, 아래로 (시설 등기구 모양의 함체 · 확산판) | 드럼 윗면 · 옆면 위쪽. 입구 D455 보다 하류 2.0 m 안쪽이라 덮개의 반사가 렌즈에 오지 않음 |
| `cam1_key` | Cam1 쪽 (벨트 축에서 1.00 m), 높이 2.25 m, 1.20 × 0.40 m, 드럼 중심을 향해 | 라벨이 있는 옆면. 판 아래 끝이 2.0 m 위라 둥근 옆면의 정반사가 카메라 높이(1.26 m)에 오지 않음 (라벨 · 바코드 번들거림 없음) |

색은 시설 등기구와 같은 (0.93, 0.96, 1.0) 입니다. 렌더만 해서 잰 드럼 영역 밝기 (8 비트 평균, 2026-12-15): Cam1 35 → 177, 입구 D455 59 → 156, 포화 화소 0 % (라벨 최대 240). 조명 세기를 바꾸면 모델 기준을 다시 만듭니다 (`intake_line.sh --rebuild --calibrate-only`).

### 두 대로 보이는 범위

방위는 월드 기준(+X = 동쪽이 0°, 반시계)입니다. 계산값입니다 (`gate_camera.side_coverage`).

| | 옆면이 안 보이는 방위 (입사각 80° 초과 또는 화면 밖) |
| --- | --- |
| `gate` 한 대 | 60° ~ 304° (244° 폭) |
| 두 대 | **60° ~ 130° (북쪽 옆면)**, **234° ~ 304° (남쪽 옆면)**: 합 140° |

- **옆면 사각이 넓어졌습니다.** 두 대가 모두 벨트 축 위에서 앞 · 뒤를 보기 때문에 드럼의 양옆(북, 남)을 스치듯 보게 됩니다. 옮기기 전(대각선 배치)에는 사각이 합 72° (100° ~ 142°, 302° ~ 332°) 였습니다. 옆면에 난 찌그러짐(`dent_side`, `dents`)은 놓칠 수 있고, 옮긴 배치에서 얼마나 잡히는지는 아직 확인하지 않았습니다.
- 대신 윗면(덮개 · 밴드, `crushed_top`)과 앞면의 라벨은 더 잘 보입니다.
- 범위 계산은 `gate_camera.side_coverage` · `blind_ranges` 에 있습니다. 카메라 위치를 바꾸면 테스트의 수치도 함께 봅니다.

`view_gate_camera.py` 는 기본으로 파손을 찍는 카메라 쪽(`--damage-face camera`)으로 냅니다. 아래 "드럼 파손"의 `face_deg` 를 보이지 않는 쪽으로 주면 파손이 있어도 영상에는 나타나지 않습니다. 반입 라인의 드럼 방향으로 보려면 `--drum-yaw 0` 을 줍니다 (기본 90 은 시설 실행기의 방향).

### 실행

내보낸 시설 USD(`scene/facility/facility.usd`)가 먼저 있어야 합니다. 없으면 스크립트가 내보내는 명령을 알려 줍니다. `sensor.body: asset` 인데 D455 에셋 캐시가 없으면 `~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py` 로 받습니다.

```bash
# 영상 저장 (창 없이)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/intake_inspection/view_gate_camera.py

# 창을 띄우고 뷰포트를 D455 시점으로 (--view entrance 로 입구 위 카메라)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/intake_inspection/view_gate_camera.py --gui
```

| 옵션 | 내용 |
| --- | --- |
| `--drum-yaw` | 드럼 라벨이 향하는 방위(도). 기본 90 (시설 실행기와 같음) |
| `--kinds` | 만들 파손 종류 (쉼표로 구분). 기본은 5종 전부 `dents,dent_side,crushed_top,buckled,squashed` |
| `--seed` | 파손 모양 시드. 종류마다 이 값에서 1 씩 늘려 씀. 기본 1 |
| `--dent-count` | `dents` 의 찌그러짐 개수. 기본 5 |
| `--damage-face` | 파손이 향하는 쪽. `camera`(기본, 찍는 카메라 쪽), `label`, 또는 방위 숫자(도, 월드) |
| `--no-sweep` | 둘레 범위 확인(찌그러짐을 30° 마다 옮겨 보기)을 건너뜀 |
| `--view` | `--gui` 에서 뷰포트에 둘 카메라 `gate`(기본) / `entrance` |
| `--label` | 라벨 종류 `intermediate`(중준위, 기본) / `low`(저준위) |
| `--frames` | 영상 한 장에 누적할 RTX 서브프레임 수. 기본 64 |
| `--out` | 영상 저장 폴더. 기본 `scene/artifacts/intake_inspection/` |

스크립트가 하는 일:

1. `scene/facility/facility.usd` 를 sublayer 로 깔고 D455 두 대만 얹은 `scene/facility/facility_gate_d455.usd` 를 씁니다. 두 파일 모두 Git 제외이고, 이 파일을 Isaac Sim 에서 열면 카메라가 달린 시설을 볼 수 있습니다.
2. 카메라마다 그 검사 지점에 드럼을 세우고, 정상 상태와 파손 종류별 상태로 차례로 바꿔 가며 컬러 · 깊이 영상을 저장합니다.
3. 찌그러짐 하나를 드럼 둘레 30° 마다 옮겨 가며 어느 카메라의 깊이 영상에 잡히는지 봅니다. 드럼은 세션 레이어에만 올려서 USD 에는 저장되지 않습니다.
4. 카메라마다 아래를 확인하고 `GATE_D455_RESULT` 한 줄과 `gate_d455.json` 을 남깁니다.
   - USD 에 달린 카메라의 위치 · 방향이 설정에서 계산한 값과 같은지
   - 드럼 전체가 화면에 들어오는지
   - 드럼 표면의 깊이 값이 기하에서 계산한 거리와 맞는지
   - 파손 종류마다 깊이 영상이 정상 드럼과 달라지는지 (5 mm 넘게 바뀐 픽셀 수)
   - 파손을 지우면 처음의 정상 드럼과 같은 깊이 영상으로 돌아오는지

저장되는 파일 (`scene/artifacts/intake_inspection/`, Git 제외):

| 파일 | 내용 |
| --- | --- |
| `<카메라>_d455_color_<상태>.png` | D455 컬러 영상. 카메라 = `gate`, `entrance`. 상태 = `normal`, `dents`, `dent_side`, `crushed_top`, `buckled`, `squashed` |
| `<카메라>_d455_depth_<상태>.png`, `.npy` | 깊이 영상 (가까울수록 붉은색), `.npy` 는 m 단위 원본 |
| `<카메라>_d455_damage_sheet.jpg` | 모든 상태의 컬러 영상을 한 장에 모은 것 |
| `<카메라>_d455_mount.png` | 카메라가 달린 모습을 밖에서 본 장면 |
| `gate_d455.json` | 카메라별 자세 · 내부 파라미터 · 파손 매개변수, 두 대로 보이는 범위, 확인 결과 |

### 코드에서 쓰기

```python
from intake_inspection import gate_camera as gc
from intake_inspection.gate_camera_usd import GateCameraStream, attach_gate_camera

spec = gc.load_spec("gate")               # 또는 "entrance", 전부는 gc.load_specs()
attach_gate_camera(stage, spec)            # 열려 있는 스테이지에 D455 달기
stream = GateCameraStream(spec)
frame = stream.grab(frames=8)              # frame["rgb"]: H x W x 3 uint8, frame["depth"]: H x W float32 (m)
xyz = gc.depth_to_points(spec, frame["depth"])    # RGB 와 픽셀이 맞는 점 맵 (CFM 입력용)
```

`isaacsim/scene` 을 `sys.path` 에 넣고 `intake_inspection.…` 으로 import 합니다 (`facility.…` 와 같은 방식).

## 드럼 파손

현재 표준 드럼(`assets/drum_overpack_band/assets_drums_packs.usd`)에 파손 형상을 만듭니다. 에셋 파일은 그대로 두고 씬에서 점 위치만 덮어씁니다.

| 종류 | 모양 | 시드로 바뀌는 값 |
| --- | --- | --- |
| `dents` | 둥근 찌그러짐 여러 개. 개수를 `count` 로 지정 (생략하면 2 ~ 6 개) | 위치, 가로 · 세로 반지름 5 ~ 14 cm, 깊이 2 ~ 5 cm |
| `dent_side` | 지게차 포크 충돌. 아래 보강 링에 걸친 바닥이 평평한 넓은 찌그러짐과 위쪽 가장자리 주름, 반대쪽에 작은 둥근 찌그러짐 | 깊이 3 ~ 4.5 cm, 폭, 높이 |
| `crushed_top` | 윗테두리로 떨어짐. 밴드가 직선으로 눌리고 아래 · 안쪽으로 밀리며 그 아래에 주름 | 내려앉는 양 4 ~ 6.5 cm, 범위 |
| `buckled` | 적재 과하중. 아래 · 가운데 보강 링 사이에 마름모꼴 좌굴, 키가 줄고 윗부분이 기울어짐 | 줄어드는 높이 4 ~ 6.5 cm, 주름 수 4 ~ 6, 기울기 2 ~ 4° |
| `squashed` | 옆에서 눌림. 단면이 타원이 되고 한쪽 면이 평평하게 눌림 | 타원 정도, 눌린 깊이 5 ~ 8 cm |

```python
from intake_inspection.drum_damage_usd import apply_damage, get_damage, reset_damage

apply_damage(stage, "/World/Drum", "dents", seed=7, count=6)              # 찌그러짐 6 개, 라벨 쪽
apply_damage(stage, "/World/Drum", "crushed_top", seed=3, face_deg=-57)   # 라벨에서 -57 도 쪽
get_damage(stage, "/World/Drum")                                          # "crushed_top"
reset_damage(stage, "/World/Drum")                                        # 에셋 원래 모양으로
```

- `seed` 가 같으면 같은 모양입니다. `face_deg` 는 파손이 향하는 방위(드럼 좌표, 라벨이 0°)이고 생략하면 라벨 쪽입니다.
- 몸체뿐 아니라 덮개 · 밴드 · 바닥 · 러그 · 라벨까지 함께 변형합니다. 몸체 메시는 주름이 보이도록 한 번 세분합니다 (둘레 128 → 256 칸).
- 드럼 prim 에 `drum:damage_kind`, `drum:damage_seed`, `drum:damage_face_deg` 를 기록하고, `drum_dent.py` 와 맞춰 `drum:defect` 도 `"dented"` / `"none"` 으로 씁니다.
- **충돌체도 같은 식으로 찌그러뜨립니다** (`collision=True`, 기본). PhysX 는 동적 강체에 오목한 충돌체를 못 쓰므로, 에셋의 충돌체 여섯 개(`Collision/Body`, `Top`, `Chime`, `Ring1~3`)를 이 레이어에서 끄고 볼록 조각들(`Collision/Damage/Piece_NNN`, 보이지 않는 메시 + convexHull, 원래와 같은 물리 재질)로 바꿉니다.
  - 나누는 법 (`drum_damage.collision_pieces`): 충돌체 단면을 높이 구간(바닥 이음부 · 몸통 · 보강 링 · 덮개) → 띠(9 cm 이하) → 방위 칸(22.5 도, 16 칸)으로 나누고, 칸마다 바깥면과 축 위의 점을 같은 변형 식으로 옮깁니다. 볼록 껍질은 칸 안의 찌그러짐을 메우므로 칸을 작게 두고, 변형이 없는 칸은 구간 높이 전체 · 90 도까지 하나로, 변형됐어도 단면이 볼록한 칸(눌린 타원 등)은 옆 칸과 합칩니다. 조각마다 점은 64 개(PhysX hull 한도) 이하입니다.
  - 조각 수는 파손 종류에 따라 수십 개입니다 (`apply_damage` 기록의 `collision_pieces`). 정상 드럼은 그대로 여섯 개입니다.
  - 2026-12-17: 칸을 15 도 × 6 cm 에서 22.5 도 × 9 cm 로 약간 키웠습니다 (종류마다 시드 20 개 평균 72.3 → 59.6 개, −18 %: 찌그러짐 −20 ~ −29 %, 눌린 윗부분 −7 %, 좌굴 −18 %, 납작 −21 %). 찌그러짐 가운데 깊이는 그대로 남습니다 (깊이 2 ~ 4 cm 찌그러짐에서 90 ~ 96 %, 전과 같음). 조각이 모두 고유해 드럼마다 새로 cooking 하므로 파손 드럼이 나올 때의 튐과 접촉 쌍이 그만큼 줄어듭니다.
  - 렌더만 하는 `render_label_views.py` 는 `collision=False` 로 부릅니다. `reset_damage` 는 조각을 지우고 원래 충돌체를 다시 켭니다.
- 한 드럼에 `drum_dent.dent_drum` 과 함께 쓰지 않습니다 (둘 다 몸체의 점을 덮어씁니다). 둥근 찌그러짐은 `dents` 로 만듭니다.
- `dent_side` · `crushed_top` · `buckled` · `squashed` 는 예전 200L 드럼(다른 메시)용 `make_damaged_drums.py` 의 변형 식을 옮긴 것입니다. 그 도구가 변형량에 맞춰 칠이 벗겨진 텍스처를 만들던 부분은 옮기지 않아서, **파손 부위의 칠은 정상 드럼과 같습니다.**
- 드럼 제원은 `drum_damage.DrumShape` 에 적혀 있습니다. `make_drum_assets.py` 의 치수를 바꾸면 테스트가 알려 줍니다.

## 반입 드럼 구성 (확률 · 시드)

`drum_mix.py` 는 컨베이어에 올릴 드럼 하나하나를 `config/drum_mix.yaml` 의 확률로 뽑습니다. Isaac Sim 없이 import 할 수 있고, 재생용 반입 라인(`conveyor_diverter/`)이 이것으로 드럼을 올립니다.

| 항목 | 기본값 | 내용 |
| --- | --- | --- |
| `seed` | 20261213 | n 번째 드럼은 시드와 n 만으로 정해집니다. 같은 시드면 언제 재생해도 같은 순서 |
| `interval_sec` | 24.0 | 투입 간격 (2026-12-17 에 12 → 24 초). 벨트 속도 0.32 m/s 에서 드럼 간격 7.68 m (분기에 필요한 3.4 m 보다 넓어야 함) |
| `drum_yaw_deg` | 0 | 올릴 때 드럼 방향 = 라벨이 향하는 방위. 0 이면 라벨이 본선 진행 방향(앞)을 보고 나옴. 시설 실행기는 90 (라벨이 북쪽) |
| `grade` | 중준위 0.45 / 저준위 0.55 | 라벨 종류 (드럼 에셋의 label variant) |
| `damage.probability`, `damage.kinds` | 0.105 (2026-12-17 에 0.21 의 절반), 다섯 종류의 비율 | 파손 여부와 종류 (아래 "드럼 파손") |
| `contamination.probability`, `contamination.pool` | 0.0525 (2026-12-17 에 0.105 의 절반), 24 | 겉면 오염(얼룩) 여부와 얼룩 무늬 가짓수. 파손 · 선량과 따로 뽑음 |
| `radiation.outlier_probability` | 0.15 | 선량 이상치 비율. 이상치는 2.3 ~ 6.0 mSv/h (한도 2.0 초과) |

- 정상 드럼의 선량은 등급의 정상 범위(중준위 0.5 ~ 1.9, 저준위 0.1 ~ 0.5 mSv/h)에서 뽑습니다. 범위 · 한도 · 계측 잡음(±2 %)은 `facility/config/drum_specs.yaml` 에서 읽습니다.
- 게이트 계측값 = 실제 값 × 계측 잡음. `DrumMix.decide(drum)` 이 경로를 정합니다:

  | 드럼 | 경로 |
  | --- | --- |
  | 파손 (오염 · 선량과 상관없이) | `BYPASS` 첫 분기, 우회 터널 |
  | 파손은 아니고 겉면 오염 (선량과 상관없이) | `DECON` 둘째 분기, 제염 |
  | 파손도 오염도 아니고 계측값이 한도 초과 | `BYPASS` |
  | 그 밖 | `STRAIGHT` 본선 직진 |

  기본값에서 우회 약 32 %, 제염 약 8 % 입니다 (파손 · 오염 확률은 처음 값 0.30 · 0.15 의 0.7 배). 오염이 없는 드럼의 판정은 `facility/conveyor_router.py` 의 첫 분기와 같습니다. 오염 드럼이 선량 한도도 넘는 경우는 그 규칙(우회)과 달리 제염으로 보냅니다.
- 오염 항목은 맨 뒤에 뽑아서, 오염 확률을 바꿔도 같은 시드의 등급 · 무게 · 파손 · 선량은 그대로입니다.
- 검사 서버 없이 돌리면 파손 · 오염은 뽑을 때 정한 값을 그대로 씁니다. 모델 결과는 `decide(drum, damaged=…, contaminated=…)` 로 넘깁니다 (서버가 있으면 `inspection.decide`).

```python
from intake_inspection import drum_mix

mix = drum_mix.load_mix()                 # load_mix(seed=7, interval_sec=5.0, contamination_probability=0.3) 처럼 바꿔 읽을 수도 있음
drum = mix.drum(12)                       # 12 번째 드럼: label, grade, mass_kg, damage, contaminated, dose_msvh, dose_measured_msvh, serial
route, reasons = mix.decide(drum)         # ("decon", ["겉면 오염"])
```

### 겉면 오염 (얼룩)

`contamination.py` 는 드럼 몸체의 색 그림(`assets/drum_overpack_band/textures/drum200_body_albedo.png`)에 얼룩을 입힌 그림을 만들어, 오염 드럼의 몸체 재질(`<드럼>/Looks/Body/AlbedoTex`)에만 붙입니다. 드럼마다 일련번호 라벨 그림을 바꾸는 것과 같은 방식이고 에셋 파일은 건드리지 않습니다.

- 얼룩 하나는 번진 자국(지름 9 ~ 20 cm)과 거기서 아래로 흘러내린 줄기 1 ~ 3 개이고, 드럼마다 2 ~ 4 개가 둘레의 아무 방향에 놓입니다. 색은 검게 마른 찌꺼기, 녹슨 갈색, 녹색 기가 도는 침전물 중 하나입니다. 몸체 옆면의 1 ~ 5 % 를 덮습니다.
- 그림은 `scene/artifacts/intake_inspection/contamination_textures/` 에 24 가지를 만들어 돌려 씁니다 (Git 제외, 한 장 2048 × 1024 · 약 0.6 MB). 같은 무늬 번호면 같은 그림입니다.
- 색만 바뀝니다. 거칠기 · 금속성 · 요철 그림은 그대로라 얼룩에도 원래 표면의 반사가 남습니다.
- 얼룩이 카메라 두 대가 못 보는 쪽에만 있으면 영상으로는 알 수 없습니다 ("검사 연동"의 확인된 범위).

```python
from intake_inspection import contamination

contamination.apply_contamination(stage, "/World/Drum", seed=3)    # 그 드럼 몸체에 3 번 얼룩
mask = contamination.stain_mask(3)                                 # 얼룩이 덮은 정도 (512 x 1024, 0 ~ 1)
```

## 라벨 판독 (OpenCV)

라벨 판독기는 `ros2_ws/src/drum_vision` 의 `drum_vision.label_reader` 를 씁니다 (라벨 찾기 → 펴기 → 중준위 / 저준위 → 바코드 · 일련번호 → DB 비교. 설명은 드럼 에셋 폴더의 `label_reader.md`). 코드는 드럼 에셋 폴더의 `scene/assets/drum_overpack_band/label_reader.py` 에서 옮긴 것이고, 그 파일은 같은 이름으로 다시 내보내며 명령줄 실행만 둡니다. 기준 그림은 드럼 에셋 폴더의 `textures/` 그대로입니다. 전에 이 폴더에 두었던 사본(`label_reader/`)은 없앴습니다: 에셋 폴더의 것이 작은 바코드를 키워 읽고 숫자를 두 가지로 펴서 맞을 때만 믿는 새 버전입니다. 아래 확인 결과는 **옛 버전 · 옛 카메라 배치**의 것입니다. 게이트 D455 영상으로 읽히는지 Isaac Sim 렌더링으로 확인했습니다.

라벨 장면만 따로 만들어 읽어 보는 스크립트(`render_label_views.py`, `eval_label_views.py`)는 `intake_line.sh` 가 쓰지 않아 저장소에 넣지 않았습니다. 라벨 판독 결과는 `intake_line.sh --calibrate` 의 기준 만들기 출력과 실행 요약에 나옵니다.

아래 표는 **게이트 카메라가 북쪽 기둥에 있고 드럼이 라벨을 북쪽으로 두고 올라오던 때**(2026-12-13 까지)의 결과입니다. 지금은 드럼이 라벨을 진행 방향으로 두고 나오고 게이트 카메라가 상판에서 내려다보므로, 이 수치는 지금 배치에 해당하지 않습니다.

**라벨이 북쪽(게이트 카메라 쪽)을 향한 드럼이 벨트를 지나갈 때** (드럼 6 개: 중준위 3, 저준위 3)

| 드럼 중심이 게이트 앞 | 화면 속 라벨 | 찾음 | 종류 맞힘 | 번호 맞힘 (PASS) |
| --- | --- | --- | --- | --- |
| 1.15 m (기존 검사 지점) | 47 px, 70° 비스듬 | 0 / 6 | - | - |
| 0.85 m | 91 px, 60° | 0 / 6 | - | - |
| 0.70 m | 140 px, 52° | 6 / 6 | 6 / 6 | 4 / 6 (2 장은 다시 찍기) |
| **0.60 m** | 200 px, 44° | 6 / 6 | 6 / 6 | **6 / 6** |
| **0.50 m** | 308 px, 33° | 6 / 6 | 6 / 6 | **6 / 6** |
| 0.40 m 이하 | 라벨이 화면 밖으로 잘림 | 0 / 6 | - | - |

- **구분됩니다.** 드럼 중심이 게이트 앞 0.5 ~ 0.7 m 를 지나는 약 0.3 초 동안 찍은 영상에서 중준위 / 저준위를 18 장 모두 맞혔고, 틀린 번호나 틀린 판정은 없었습니다.
- 지금 파손 검사에 쓰는 지점(1.15 m)과 입구 위 카메라에서는 라벨을 못 읽습니다. 라벨 판독에는 0.55 m 쯤에서 한 장 더 찍어야 합니다.
- 라벨 방향: 북쪽에서 카메라 쪽으로 30° 돌아간 것까지는 읽혔고, 반대쪽으로 15° 만 돌아가도 0.60 m 에서는 못 찾았습니다 (0.45 m 에서 2 장 중 1 장). 드럼이 라벨을 북쪽으로 두고 올라온다는 전제가 필요합니다.
- 라벨 면 파손: `dents`, `dent_side` 는 읽혔고(4 / 4), `buckled` 는 라벨이 구겨져 못 찾았습니다(0 / 2).
- 확인하지 못한 것: 움직이는 드럼의 번짐. 렌더링은 멈춘 장면입니다. 0.5 m 거리에서 0.65 m/s 면 화면에서 초당 약 900 px 를 움직이므로 노출이 2 ms 를 넘으면 바코드가 번집니다.

## 검사 연동 (재생 중 모델 판정)

반입 라인(`conveyor_diverter/`)을 재생하는 동안 드럼이 게이트 앞을 지날 때 D455 영상을 찍어 모델로 판정합니다. 실행은 `conveyor_diverter/intake_line.sh` 가 합니다 ([../conveyor_diverter/README.md](../conveyor_diverter/README.md)).

```
Isaac Sim (live_inspection.py)                       모델용 venv (inspection_server.py)
  드럼이 촬영 위치를 지남 -> 영상 저장(별도 스레드)  ->   외형: 이상 탐지 모델 (장면마다 기준 · 임계값)
                                                        색 영상 채널 + 형상 채널(깊이 그림) -> 파손 / 겉면 오염
  게이트에서 결과를 모아 경로 판정                  <-   라벨: label_reader (종류 · 일련번호 · 반입 목록 대조)
```

| 찍는 위치 (게이트 앞) | 카메라 | 쓰임 |
| --- | --- | --- |
| 0.75 m | cam1 | 외형 · 오염 (`cam1_075`). 라벨 높이의 띠(약 0.6 m)만 보입니다 |
| 0.45 m | entrance | 외형 · 오염 (`entrance_045`). 0.25 m 장면은 2026-12-14 에 뺐습니다: 수집분 120 개에서 두 장면이 잡는 드럼이 같았습니다 (파손 45 / 47, 오염 27 / 28 그대로) |
| 0.85 m, 0.75 m, 0.65 m | cam1 | 라벨 판독 (화면 속 라벨 폭 약 358 / 376 / 395 px) |

위 위치는 게이트 카메라를 Cam1 로 바꾼 뒤(2026-12-14)의 값입니다. 결과는 아래 "확인된 범위"에 있습니다.

- **파손과 겉면 오염 가르기** (`inspection.judge`). 색 영상(RGB)을 본 AnomalyDINO 는 찌그러짐도 얼룩도 "정상과 다르다"고만 알려 줍니다. 그래서 같은 장면의 깊이 영상을 회색 그림으로 바꿔(가까울수록 밝게, `inspection.depth_image`) AnomalyDINO 에 한 번 더 넣습니다. 이것이 형상 채널입니다. 얼룩은 형상을 바꾸지 않으므로

  | 형상 채널 (깊이 그림) | 색 영상 채널 | 판정 |
  | --- | --- | --- |
  | 어느 장면에서든 이상 | 상관없음 | 파손 |
  | 모든 장면 정상 | 어느 장면에서든 이상 | 겉면 오염 |
  | 모든 장면 정상 | 모든 장면 정상 | 정상 |

  밝기 · 색을 직접 비교하는 규칙은 쓰지 않습니다 (그림자를 오염으로 볼 수 있어서). 두 채널 모두 정상 드럼만으로 만든 기준과의 차이를 봅니다. `inspection.yaml` 의 `contamination.enabled` 를 끄면 형상 채널 없이 색 영상의 이상을 모두 파손으로 봅니다.
- **드럼이 찍히는 자리가 몇 픽셀 달라도 버티게 하기** (2026-12-15). 같은 조건(창 없이, 팔 · ROS 끔)에서 모은 기준은 드럼 120 개가 거의 한 자리에서 찍혀, 창을 띄우거나 ROS 를 켠 실행에서 드럼이 1 ~ 3 px 만 다른 자리에서 찍혀도 정상 드럼이 파손으로 나왔습니다 (Cam1 형상 1.1 ~ 1.6 배, ROS 실행에서는 색 영상도 1.05 ~ 1.4 배). AnomalyDINO 는 영상을 고정된 격자의 조각으로 나눠 조각마다 정상 조각과의 거리를 재고 상위 1 % 조각으로 점수를 내므로, 드럼 윤곽선에 걸친 조각 몇 개가 점수를 정합니다. 그래서
  - 형상 채널은 드럼 영역 경계에서 `contamination.shape_model.edge_px` (36 px) 안쪽만 봅니다. 같은 드럼을 3 px 다르게 찍은 두 영상의 회색값 차이가 경계 6 ~ 18 px 에서 37 ~ 108, 30 px 안쪽부터 5 이하였습니다.
  - 기준을 만들 때 정상 영상을 상하좌우로 2 · 4 · 8 px 민 것도 함께 기억합니다 (색 영상 `damage.model_options.anomalydino.shift_px`, 형상 채널 `shape_model.shift_px`). 기준이 그만큼 커집니다 (장면 · 채널마다 수백 MB).
- 형상 채널 항목이 생기기 전에 만든 기준 (`calibration.json` 에 그 항목이 없음) 은 그 전 동작의 값 (`inspection.SHAPE_LEGACY`) 으로 보고 지금 설정과 견줍니다. 설정이 다르면 그 모델의 기준을 다시 만듭니다.
- **드럼이 몇 mm 다른 자리에서 찍혀도 버티게 하기** (2026-12-15, 아래 "형상 채널 일반화 실험" 에서 채택). 예전 기준 (한 자리에서 모은 깊이 회색 기준, 정상 점수 규칙, 잡음 사본 없음) 으로 라인을 ROS 2 제어로 돌리면 정상 드럼 표면 일부가 기준보다 2 ~ 8 mm 옮겨져 찍혀 형상 채널이 정상 드럼 15 개를 모두 이상으로 봤습니다 (한 자리에서 모은 기준 + 정상 점수 바로 위 임계값). 그래서
  - 기준 영상을 모을 때 드럼마다 투입 위치 (벨트 옆 ±5 mm) · 방향 (±3 도), 장면마다 찍는 위치 (벨트 방향 ±5 mm) 를 흔듭니다 (`calibration.jitter`, 모을 때만. 흔든 값은 `captures.jsonl` 의 `jitter`). `INTAKE_COLLECT_JITTER=off` 또는 `yaw_deg=0,...` 으로 끄거나 항목만 바꿉니다.
  - 형상 채널 입력을 장면마다 고릅니다: Cam1 은 고역 잔차 (흐린 깊이 − 12 px 로 넓게 흐린 깊이, ±10 mm → 0 ~ 255), 입구는 깊이 회색 (`shape_model.input`, `input_by_view`). 표면 법선 (`normals`) 도 고를 수 있습니다.
  - 기준에 D455 깊이 잡음을 넣은 사본을 하나씩 더 넣습니다 (`shape_model.noise_copies`).
  - 임계값을 정상 쪽 최댓값과 파손 tune 반쪽의 하위 10 % 분위 사이 (로그 눈금 가운데) 에 둡니다 (`shape_model.threshold: gap`). 간격이 없으면 (정상 최대 > 파손 하위) 전처럼 정상 점수로 정합니다.
- **ROS 2 카메라 노드에 영상을 넘기는 실행**(`INTAKE_CONTROL` 에 cams)도 영상을 `artifacts/intake_inspection/live/` 에 씁니다. 전에는 기준 영상 폴더(`calibration/`)에 써서, 시작할 때 모아 둔 영상을 지웠습니다.
- **모델 고르기**: `intake_line.sh --model anomalydino | subspacead | cfm` (기본값은 `inspection.yaml` 의 `damage.models`). AnomalyDINO 와 SubspaceAD 는 학습 없이 정상 영상만 기억 · 비교하는 모델이고, 고른 모델이 색 영상과 형상 채널을 모두 봅니다 (기준은 `models/weights/inspection/<모델>/`, `shape_<모델>/`). CFM 은 색 영상 + 점 맵을 함께 보는 모델이라 형상 채널에는 쓰지 못하고, CFM 만 고르면 형상 채널은 AnomalyDINO 가 봅니다.
- **게이트 판정** (`inspection.decide`): 파손(또는 판정이 제때 오지 않음, `on_no_result` 기본값 우회) → 첫 분기. 파손은 아니고 겉면 오염 → 둘째 분기. 둘 다 아니고 선량 한도 초과나 라벨 불일치 → 첫 분기.
- 영상은 드럼의 실제 위치보다 2 ~ 3 프레임(약 3 cm) 늦은 모습입니다. 그래서 점수에 넣는 드럼 영역은 계산값이 아니라 정상 드럼과 빈 벨트의 깊이 영상 차이로 구합니다 (`inspection.depth_mask`).
- **기준 만들기**: `intake_line.sh --calibrate-only` (또는 만든 뒤 이어서 실행하는 `--calibrate`). 검사 구간만 있는 라인을 창 없이 돌려 정상 · 오염 · 파손 드럼 영상 120 개 분을 `artifacts/intake_inspection/calibration/` 에 모으고(`inspection.yaml` 의 `calibration`), `inspection_fit.py` 가 파손도 오염도 없는 드럼의 일부로 두 채널의 기준을, 나머지로 임계값을 만들어 `models/weights/inspection/` 에 저장합니다 (Git 제외). 카메라 위치 · 해상도 · 본체 형상을 바꾸면 다시 만들어야 합니다.
- 실행 중 찍은 영상과 이상 맵(`<장면>_map.jpg`), 라벨 표시 그림(`<장면>_read.jpg`), 드럼별 결과(`results.jsonl`)는 `artifacts/intake_inspection/live/` 에 최근 40 개 드럼만 남습니다.
- 검사 모니터([../monitoring/README.md](../monitoring/README.md))가 떠 있으면 찍은 영상과 검사 서버의 답(이상 맵, 라벨 판독 결과)도 그쪽으로 보냅니다 (`LiveInspection.attach_monitor`, `InspectionClient.on_reply`). 라벨 답에는 라벨 네 모서리(`quad`)와 `box` 가 들어 있어 모니터가 라벨을 정면으로 펴서 보여 줍니다.
- 모델용 venv 에는 `timm` 과 바코드 판독용 `zxing-cpp` 가 들어갑니다 (`requirements-models.txt`, `models.sh --setup`).

### 센서 잡음

렌더링한 영상은 잡음이 없어서 그대로 기준을 만들면 실제 카메라보다 판정이 쉬워집니다. 그래서 **저장하는 영상에** D455 를 흉내 낸 잡음을 넣습니다 (`sensor_noise.py`, 설정은 `config/gate_camera.yaml` 의 `sensor.noise`). 저장 스레드에서 드럼마다 다섯 장에만 넣으므로 프레임 시간은 늘지 않습니다 (한 장에 컬러 약 65 ms, 깊이 약 50 ms).

| 대상 | 모델 | 기본값 |
| --- | --- | --- |
| 컬러 | 선형 밝기에서 광자 잡음(밝기의 제곱근에 비례) + 읽기 잡음 | 중간 회색에서 약 2.6 / 255 |
| 깊이 | 시차에 잡음 → 오차가 거리의 제곱에 비례: `z² × 0.08 / (640 × 0.095)` | 0.8 m 에서 0.8 mm, 1.3 m 에서 2.2 mm |
| 깊이 | 눈금 1 mm, 0.52 m 보다 가깝거나 10 m 보다 멀면 값 없음(0) | |
| 깊이 | 가림 그림자: 가까운 물체 **왼쪽** 배경에 값 없는 띠 (오른쪽 영상기가 못 보는 곳) | 드럼 0.8 m · 배경 3 m 면 약 40 px |
| 깊이 | 깊이가 끊기는 경계 픽셀의 절반이 빠짐 | |

- 잡음은 (설정의 seed, 드럼 구성의 seed, 드럼 번호, 장면 이름)으로 정해지므로 같은 실행을 다시 돌리면 같은 영상이 나옵니다.
- 값은 D455 제원(기선 95 mm)과 흔히 쓰는 수치(시차 잡음 0.08 px)로 잡은 것입니다. 실물 카메라로 평면을 찍어 맞추면 더 좋습니다.
- `sensor.noise` 를 바꾸면 기준을 다시 만들어야 합니다 (`intake_line.sh --calibrate`). 기준에 그때의 설정이 적혀 있어, 다르면 검사 서버가 시작하지 않고 알려 줍니다.
- 드럼 영역(`inspection.depth_mask`)은 값 없는 픽셀을 세지 않고, 차이의 기준을 배경 거리의 3 % 이상으로 잡아 먼 배경의 깊이 잡음에 견딥니다.
- Isaac Sim 의 RTX 깊이 센서(`SingleViewDepthSensor`, `DepthSensorDistance`)는 쓰지 않습니다. 무늬가 있어야 값이 나오는 수동 스테레오 모델이라 단색 드럼 면이 비었고, 켜면 같은 렌더 제품의 컬러 출력이 바뀌었습니다 (2026-12-13, Isaac Sim 5.1 에서 확인). 렌즈 왜곡과 움직임 번짐은 넣지 않았습니다.

전에 모아 둔 잡음 없는 영상(게이트 1280 × 800)에 이 잡음을 넣어 본 결과: 드럼 영역은 잡음 없는 것과 99.5 % 겹쳤고, AnomalyDINO(컬러)는 파손 52 / 52 를 그대로 잡았습니다. 파손 드럼 점수의 여유는 임계값의 4.9 배(중앙값)에서 2.3 ~ 2.7 배로 줄었고, 다른 실행의 정상 드럼 3 개는 0.45 ~ 0.77 배였습니다. 이 잡음을 넣은 채로 Isaac Sim 에서 기준을 다시 만든 결과는 아래 "확인된 범위"에 있습니다 (카메라를 옮기기 전 배치).

확인된 범위 (2026-12-14):

- **지금 배치(Cam1 + 입구 D455)**: 드럼 120 개(정상 45, 오염만 28, 파손 47)를 모아 기준을 만든 결과입니다. 정상 드럼은 기준을 만든 것과 같은 묶음이라 **새 드럼에서의 오검출률은 재지 않았습니다.**
  - 색 영상 채널: AnomalyDINO 파손 44 / 47, 오염만 28 / 28 (놓친 3 개는 모두 `dents`). SubspaceAD 파손 45 / 47, 오염만 28 / 28.
  - 형상 채널(깊이 그림 + AnomalyDINO): 장면별로 파손 37 ~ 40 / 47, 오염만 있는 드럼 0 ~ 1 / 28.
  - 드럼 단위 판정: 파손 47 개 → 파손 45, 정상 2. 오염만 28 개 → 오염 27, 파손 1.
  - 라벨 판독(Cam1 장면 3 장): 장면마다 119 / 120 을 찾아 모두 맞혔고 틀린 것은 없습니다.
- 아래는 옮기기 직전 배치(게이트 카메라가 북쪽 기둥, 1280 × 800, 센서 잡음, 드럼 120 개를 Isaac Sim 에서 모음)의 결과입니다. 지금 배치의 성능이 아닙니다.
  - 색 영상 채널: AnomalyDINO 와 SubspaceAD 모두 파손 47 / 47, 오염만 있는 드럼 28 / 28 을 이상으로 봤습니다.
  - 형상 채널(깊이 그림 + AnomalyDINO): 장면별로 파손 34 ~ 44 / 47 이 임계값을 넘었고, 오염만 있는 드럼은 게이트 장면에서 4 / 28 이 넘었습니다.
  - 드럼 단위 판정: 파손 47 개 → 파손 47. 오염만 28 개 → 오염 24, 파손 4 (우회 분기로 가는 쪽으로 틀림), 정상 0. 임계값을 정한 것과 같은 자료라서, 다른 시드로 돌린 확인은 아닙니다. 정상 드럼의 오검출도 따로 재지 않았습니다.
  - SubspaceAD 의 형상 채널 기준은 만들다가 멈췄습니다 (카메라를 옮기게 되어).
  - 라벨(드럼이 라벨을 진행 방향으로, 카메라는 옆 기둥): 360 장 중 249 장에서 라벨을 찾았고 찾은 것은 중준위 / 저준위를 모두 맞혔지만, **바코드는 한 장도 읽지 못했습니다** (화면 속 라벨 폭 93 ~ 113 px, 판독기가 "라벨이 작음"으로 돌려줌). 카메라를 상판으로 옮긴 이유입니다.
- 그 전 배치(드럼이 라벨을 북쪽으로)에서 본 것: 게이트 카메라를 960 × 600 으로 직접 렌더링하면 움직이는 드럼의 바코드 끝 막대가 뭉개져 판독이 떨어졌습니다 (0.5 m 장면 83 → 54 / 90). 그래서 1280 × 800 을 씁니다.
- 깊이 그림은 드럼 위치가 달라지는 것에 컬러보다 민감합니다 (한 프레임 늦게 찍혀 13 mm 밀린 정상 드럼이 임계값의 3.9 배로 걸린 적이 있음).

## 이상 탐지 모델

`models/` 는 `wonjun` 작업 폴더의 `isaac_sim/models/` 에서 실행에 필요한 파일만 가져온 것입니다. 코드는 이제 `ros2_ws/src/drum_vision/drum_vision/anomaly/` 에 있고, `models/` 의 파일은 그것을 같은 이름으로 다시 내보냅니다 (`from intake_inspection.models import AnomalyDINO` 그대로). 가중치 폴더(`models/weights/`)는 그대로이며 `models/__init__.py` 가 라이브러리에 알려 줍니다 (`drum_vision.anomaly.set_weights_dir`). 구조 설명 문서(`docs/architecture.html` 과 그림)는 가져오지 않았습니다. 사용법과 원본과 달라진 점은 [models/README.md](models/README.md)에 있습니다.

```bash
# venv 생성 (timm 설치, torch 는 Isaac Sim 것을 그대로 씀)
isaacsim/scene/intake_inspection/models.sh --setup

# 가중치를 받고(이미 있으면 건너뜀) 세 모델을 로드 · 동작 확인
isaacsim/scene/intake_inspection/models.sh -m intake_inspection.models.load
```

- ROS 2 환경을 source 한 셸에서는 앞에 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH` 를 붙입니다.
- CFM 은 기준을 만들 때 GPU 메모리를 12 GB 넘게 씁니다. Isaac Sim 창이 열려 있으면 메모리 부족으로 실패할 수 있습니다.

### 검사 서버를 도커로

`--control local` 에서 검사 서버만 도커 이미지로 띄울 수 있습니다 (저장소 최상위 `docker/inspection_server/`, 자세한 내용은 [docker/README.md](../../../docker/README.md), [ros2_ws/src/drum_vision/README.md](../../../ros2_ws/src/drum_vision/README.md)).
이미지에는 `ros2_ws/src/drum_vision` 과 이 폴더의 코드 · 설정, 시설 배치(`facility/config/facility_zones.yaml`), 라벨 기준 그림 4 장만 들어갑니다.
기준 · 백본 가중치(`models/weights/`)는 실행 때 읽기 전용으로 붙이므로 **기준은 모델용 venv 로 먼저 만들어 둡니다** (`intake_line.sh --calibrate-only`).

```bash
bash docker/inspection_server/build.sh                      # 이미지 drum-vision-inspection
bash docker/inspection_server/run.sh                        # 127.0.0.1:47613, 설정의 모델. 인자는 inspection_server 에 그대로 (--models ...)
INTAKE_INSPECTION_SERVER=external bash isaacsim/scene/conveyor_diverter/intake_line.sh    # 떠 있는 서버를 씀 (서버를 띄우지 않음)
```

- 요청은 영상 · 반입 목록을 **파일 경로**로 보내므로 `run.sh` 가 `isaacsim/scene/artifacts` 를 같은 절대 경로로 붙이고, 서버가 그 옆에 판정 그림을 쓰도록 같은 사용자(`--user`)로 돌립니다.
- 설정(`config/*.yaml`)을 바꾸면 이미지를 다시 만듭니다 (이미지 안에 복사됨). `INTAKE_INSPECTION_PORT` 는 `run.sh` 가 넘깁니다.
- 서버 주소는 `inspection_server.py --host` 로 바꿀 수 있습니다 (기본 `config/inspection.yaml` 의 `server.host`).

### 표상 보기 (PCA RGB · 패치 히트맵 · UMAP)

만든 기준이 드럼 영상에서 무엇을 보는지 그림으로 봅니다. 기준과 임계값은 바꾸지 않고, 모은 영상의 드럼을 기준 정상 · 정상(기준 밖) · 오염만 · 파손 5 종으로 나눠 실행 때와 같은 방법으로 패치 특징과 거리를 다시 계산합니다 (점수가 `calibration.json` 과 같은지 첫 드럼 세 개로 확인함).

```bash
# 1. 특징 · 그림 (모델용 venv, GPU). 모은 영상 calibration/ 과 기준 inspection/ 을 읽음 (--data, --weights 로 바꿈)
isaacsim/scene/intake_inspection/models.sh -m intake_inspection.feature_viz
# 2. UMAP (umap-learn 은 모델용 venv 에 없음. 그 venv 를 건드리지 않게 따로 만든 venv 로)
python3 -m venv /tmp/umapenv && /tmp/umapenv/bin/pip install umap-learn matplotlib
/tmp/umapenv/bin/python isaacsim/scene/intake_inspection/feature_umap.py
```

통제 실험 (`feature_probe.py`) 은 기준 · 임계값 파일을 바꾸지 않고, 실험용 기준 (층별, 센서 잡음을 넣은 것, 깊이 법선 지도) 은 메모리에서만 만듭니다. GPU 에서 약 16 분 걸립니다.

```bash
isaacsim/scene/intake_inspection/models.sh -m intake_inspection.feature_probe   # -> artifacts/intake_inspection/feature_probe/results.json
```

출력은 `scene/artifacts/intake_inspection/feature_viz/` (Git 제외): `pipeline.png` (표상 뽑기 순서), `<갈래>_<장면>_bank.png` (기준 PCA RGB), `<갈래>_<장면>_classes.png` (종류별 대표 드럼의 PCA RGB · 거리 히트맵), `<갈래>_<장면>_sheet_<종류>.jpg` (종류의 모든 드럼), `scores.png`, `drums.png`, `similarity.png`, `umap_<갈래>_<장면>.png`, `summary.json`, `features.npz`, `umap.json`. 갈래는 `rgb` (색 영상) 와 `shape` (형상 채널) 입니다.

2026-12-15 예전 기준 (한 자리에서 모은 영상과 그 기준, 지금은 이 저장소에 없음) 으로 본 것:

- 형상 채널은 오염만 드럼 28 개를 두 장면 모두 임계값 아래로 보고, 파손 47 개 중 46 (Cam1) · 47 (입구) 개를 넘깁니다. 색 영상은 Cam1 에서 오염만 27/28, 파손 40/47 이 넘습니다.
- 형상 채널은 정상 드럼끼리 깊이 차이가 1 mm 안이라 (센서 잡음 꺼짐) 임계값이 코사인 거리 0.0024 · 0.0016 으로 아주 작고, 파손 드럼은 드럼 패치의 대부분이 임계값을 넘습니다. 그래서 히트맵이 파손 위치를 좁게 짚지 못합니다. `classes.png` 넷째 줄 (드럼 안에서 상대 거리) 로 위치를 봅니다.
- Cam1 형상 점수가 낮은 파손 드럼 (dents 6, crushed_top 4) 은 파손이 Cam1 반대쪽 (방위 197 ~ 301°) 을 향한 것입니다.
- 파손 드럼 상당수는 벨트 위에서 옆으로 3.5 ~ 4 mm 비켜 서 있습니다 (정상은 1 mm 안). 충돌체를 바꾼 탓으로 보이며, 형상 채널 결과에 섞여 있을 수 있습니다.
- 통제 실험 (`feature_probe.py`): 형상 기준은 기준에 넣은 이동 (2 · 4 · 8 px) 만 통과시켜, 입구에서 기준에 없는 1 px 이동만으로 정상 드럼이 모두 넘습니다. D455 깊이 잡음 (`sensor_noise.py`) 을 넣으면 지금 기준은 정상 드럼을 모두 넘기고 (90 ~ 146 배), 잡음을 넣어 다시 만든 기준의 찌그러짐 검출 한계는 Cam1 5 mm · 입구 10 mm 입니다 (잡음 없을 때 2 · 3 mm). 색 영상도 광자 잡음만으로 정상 드럼이 모두 넘습니다. 기준에 센서 잡음 · 자리 흔들림 · 조명 변화를 넣어야 실제 영상에서 임계값이 맞을 것으로 봅니다 (실제 영상으로 확인하지 않음).

### 형상 채널 일반화 실험

정상 드럼이 몇 mm 다른 자리에서 찍히면 형상 채널이 이상으로 보는 문제 (ROS 2 제어 실행, 2026-12-15) 에 대해 기준 영상 흔들기 (`calibration.jitter`), 간격 임계값 (`shape_model.threshold: gap`), 입력 (`depth` · `normals` · `residual`), 잡음 사본 (`noise_copies`) 을 견준 실험입니다. 결과로 채택한 설정이 지금 `inspection.yaml` 입니다. A = 한 자리에서 모은 예전 기준 영상, B = 흔들어 모은 영상 (지금 `calibration/`), L = ROS 2 제어 실행에서 찍힌 드럼 20 개.

실험 스크립트 (`shape_experiment.py`) 와 A · L 영상은 이 저장소로 옮기지 않았습니다 (`~/rokey_project_b1_pjt3` 의 `project_wonjun` 작업 트리에 있음).

2026-12-15 결과 (드럼 단위, 잡음 없는 시험 영상, 정상 쪽 = 정상 + 오염만):

| 기준 · 입력 · 임계값 | 같은 묶음 오경보 · 파손 | 다른 묶음 오경보 · 파손 | ROS 실행 오경보 · 파손 |
| --- | --- | --- | --- |
| A · 깊이 회색 · 지금 규칙 (예전 기준) | 0/14 · 23/23 | 71/73 · 23/23 | 15/15 · 5/5 |
| A · 깊이 회색 · 간격 | 0/14 · 23/23 | 57/73 · 23/23 | 15/15 · 5/5 |
| B · 깊이 회색 · 지금 규칙 | 2/14 · 21/23 | 0/73 · 21/23 | 0/15 · 5/5 |
| B · Cam1 잔차 + 입구 깊이 · 잡음 사본 · 간격 (채택) | 0/14 · 23/23 | 0/73 · 23/23 | 0/15 · 5/5 |

- 흔들어 모은 기준이 효과가 가장 큽니다. 간격 임계값만으로는 A 의 오경보가 남습니다. Cam1 은 잔차가 파손을 가장 많이 잡고, 입구는 깊이 회색이 ROS 실행 정상 드럼과의 여유가 가장 큽니다 (0.67 배. 잔차 0.98, 법선 0.93). 입구는 파손이 반대쪽을 향한 드럼이 많아 간격이 없어 정상 점수 규칙으로 정해집니다.
- D455 깊이 잡음을 넣은 시험 영상: 잡음 사본 없는 기준은 법선 · 잔차의 파손 검출이 5 ~ 8 / 23 으로 떨어지고, 사본을 넣으면 19 ~ 20 / 23 (채택 설정: 오경보 0/14 · 2/73 · 0/15, 파손 20/23).
- 이 설정으로 `models/weights/inspection` 을 B (`calibration/`) 로 만들었습니다 (2026-12-16 같은 영상으로 다시 맞춰 임계값이 같음을 확인). 같은 묶음: 오염만 28 → 오염 28, 파손 47 → 파손 47, Cam1 형상 임계값 0.0360 (정상 최대 0.0085), 입구 0.0048. ROS 실행 드럼 20 개를 검사 서버와 같은 방법으로 판정하면 19 / 20 이 맞습니다 (예전 기준 5 / 20: 정상 · 오염만도 모두 파손). 틀린 하나는 입구 색 영상이 1.12 배로 넘긴 정상 드럼입니다 (색 영상 채널의 입구 여유가 작음).
- 파손 검출 수는 부풀려져 있습니다: 파손 드럼은 충돌체가 달라 벨트 위에 2 ~ 4 mm 비켜 서고 아래 테가 다른 줄에 찍혀, Cam1 반대쪽을 향한 찌그러짐도 그 차이로 넘습니다. 국소 찌그러짐의 검출 한계는 위 통제 실험을 봅니다.
- 시뮬레이션 영상만이고, 이 기준으로 Isaac Sim 라인 (`intake_line.sh`) 을 돌려 보지는 않았습니다.

## 테스트

```bash
python3 -m pytest -q isaacsim/scene/intake_inspection/tests
```

두 카메라의 장착 위치와 방향, 드럼이 화면에 다 들어오는지, 두 대로 보이는 범위, 투영과 점 맵 계산이 서로 맞는지, 파손 종류마다 모양이 설명과 같은지(개수, 방향, 시드 재현, 영향 범위), 찌그러진 충돌체 조각이 에셋 충돌체 치수 · PhysX hull 꼭짓점 한도를 지키고 찌그러짐을 메우지 않는지를 검사합니다. Isaac Sim 은 필요 없습니다. 파손을 실제 드럼 에셋에 적용하는 부분(`drum_damage_usd.py`)은 `view_gate_camera.py` 실행으로 확인합니다.

## 출처 · 라이선스

| 대상 | 출처 | 라이선스 |
| --- | --- | --- |
| RealSense D455 에셋 (`sensor.body: asset` 일 때만) | NVIDIA Isaac Sim 5.1 공식 에셋 (`scene/assets/sensors/nvidia_realsense/`, 캐시, Git 제외) | NVIDIA 에셋 약관 |
| 파손 형상 4종 | `wonjun` 브랜치 `isaac_sim/isaac_scene/tools/make_damaged_drums.py` 의 변형 식 (팀에서 만든 코드) | 저장소와 같음 |
| AnomalyDINO | [dammsi/AnomalyDINO](https://github.com/dammsi/AnomalyDINO) 의 검출 핵심을 옮김 (코드는 `ros2_ws/src/drum_vision/drum_vision/anomaly/`) | Apache-2.0 (`models/licenses/AnomalyDINO-LICENSE`, 라이브러리에도 같은 사본) |
| SubspaceAD | [CLendering/SubspaceAD](https://github.com/CLendering/SubspaceAD) 의 핵심을 옮김 | Apache-2.0 (`models/licenses/SubspaceAD-LICENSE`) |
| CFM | [CVLAB-Unibo/crossmodal-feature-mapping](https://github.com/CVLAB-Unibo/crossmodal-feature-mapping) 을 옮김 | 연구 · 교육 목적 전용, 상업적 이용 금지 (`models/cfm/LICENSE.txt`). 재배포 허용 조항이 없어 공개 저장소에 올리기 전에 확인 필요 |
| 가중치 | DINO · DINOv2 (Apache-2.0), DINOv3 (Meta DINOv3 License), Point-MAE (원 저장소 조건) | Git 제외 |

### RGB 오염 판정 여유

`intake_inspection/config/inspection.yaml`의 `contamination.appearance_threshold_scale`은 형상 채널을 사용할 때 학습된 RGB 임계값에 곱하는 실행 정책입니다. 기본 설정은 2.5, 예전 기준은 1.0입니다. 형상 파손 임계값·가중치는 바꾸지 않으며 기준을 다시 만들 필요가 없습니다. `Plan → model_spec → drum_vision.inspector.Spec`으로 전달하므로 로컬 검사 서버와 ROS 카메라 노드가 같은 기준을 사용합니다. 적용 시 시뮬레이터와 검사 서버 또는 ROS 카메라 노드를 재시작합니다.

2026-12-17 현장 기록의 비파손·비오염 표본 12개는 기존 RGB 기준에서 9개가 오염으로 분류되었고 2.5배에서는 0개입니다. 기존 기준 데이터의 오염 영상 28개는 RGB 이상 검출이 28/28로 유지됐습니다. 같은 기준 데이터의 재검사이므로 새 오염 조건에 대한 일반화 검증은 아닙니다. 진단 결과는 `scene/artifacts/intake_inspection/diagnostics/`에만 저장합니다.
