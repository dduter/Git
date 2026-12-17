# drum_vision

반입 드럼 검출 라이브러리입니다. Isaac Sim 쪽 코드(`isaacsim/scene/...`)와 ROS 2 노드(`ros2_ws/src/nuclear_intake`)가 **같은 검출 코드**를 쓰도록 한곳에 모았습니다.
`rclpy` · `isaacsim` · `omni` · `pxr` 를 import 하지 않는 순수 파이썬이라 양쪽 어디서든 import 할 수 있습니다.

오염 · 손상은 이상 탐지 모델(`anomaly`)의 점수로만 판정합니다. 밝기 · 색 규칙은 쓰지 않습니다.

## 구성

```
ros2_ws/src/drum_vision/
├── drum_vision/
│   ├── __init__.py          패키지 설명만 (무거운 import 없음)
│   ├── verdicts.py          외형 · 오염 · 라벨 판정 합치기, 임계값 (표준 라이브러리만)
│   ├── round_surface.py     Cam2 픽업 확인: 내려다본 깊이로 드럼 윗면 원의 중심 · 높이 · 기울기, 허용치 판정 (numpy)
│   ├── top_camera.py        재포장 공간 상단 RGB-D: 드럼 윗 테두리 · 기울기 · 발자국, 오버팩 입구, 덮개 볼트 구멍
│   │                        (numpy. 허프 원만 OpenCV, load_config 만 PyYAML 을 함수 안에서 import)
│   ├── depth_shape.py       외형 검사 형상 채널: 드럼 영역 · 깊이 범위 · 입력 그림 (깊이 회색 · 표면 법선 · 고역 잔차) ·
│   │                        간격 임계값 gap_threshold (numpy, OpenCV 는 함수 안에서)
│   ├── label_reader.py      드럼 라벨 판독 (OpenCV + zxing-cpp): 라벨 찾기 → 펴기 → 종류 → 바코드 · 번호 → DB 대조
│   └── anomaly/             이상 탐지 모델 (torch · timm · scipy · OpenCV 가 있는 환경에서만 import)
│       ├── backbone.py      DINO 계열 백본 (timm), 가중치 폴더 set_weights_dir() / DRUM_VISION_WEIGHTS
│       ├── anomalydino.py   AnomalyDINO
│       ├── subspacead.py    SubspaceAD
│       ├── cfm/             CFM (RGB + 점 맵), Point-MAE
│       ├── bank.py          장면(카메라 + 드럼 위치)마다 모델 하나씩: 기준 만들기 · 점수 · 저장 · 불러오기, 형상 채널
│       │                    (shape_options["input"] 로 입력 그림을 고름, noise_copies 면 깊이 잡음 사본을 기준에 더함)
│       └── licenses/        AnomalyDINO · SubspaceAD 라이선스 (CFM 은 cfm/LICENSE.txt)
├── test/                    단위 테스트 (Isaac Sim · ROS 2 · torch 없이)
├── package.xml · setup.py · setup.cfg · resource/drum_vision     ament_python 패키지 (pip install -e 로도 설치 가능)
└── README.md
```

## 필요한 것

| 모듈 | import 할 때 | 쓸 때 |
| --- | --- | --- |
| `drum_vision`, `verdicts` | 없음 | 없음 |
| `round_surface`, `top_camera`, `depth_shape` | numpy | `top_camera.load_config` 는 PyYAML, 허프 원 · `depth_shape` 는 OpenCV |
| `label_reader` | numpy, OpenCV | (선택) zxing-cpp (없으면 숫자만 읽음) |
| `anomaly` | torch, torchvision, timm, scipy, Pillow, OpenCV | 가중치 폴더 |

- ROS 2 쪽(시스템 python 3.12, OpenCV 4.6, torch 없음)은 `verdicts` · `round_surface` 만 씁니다.
- Isaac Sim python 3.11 은 `top_camera` · `round_surface` · `verdicts` 를, 모델용 venv(`isaacsim/scene/intake_inspection/models.sh`)와 도커 이미지는 전부를 씁니다.

## 쓰는 곳 (옛 import 경로는 그대로 됩니다)

| 옛 모듈 | 지금 | 방식 |
| --- | --- | --- |
| `isaacsim/scene/conveyor_diverter/repack_camera.py` | `drum_vision.top_camera` | 전부 다시 내보냄 + 설정 파일 위치 `CONFIG`, `load_config(path=None)` |
| `isaacsim/scene/assets/drum_overpack_band/label_reader.py` | `drum_vision.label_reader` | 전부 다시 내보냄 + 명령줄 `main()`, `default_tex_dir()` |
| `isaacsim/scene/facility/workcell_vision.py` 의 `measure_round_surface` | `drum_vision.round_surface` | import (`TriggeredFrame` 은 그대로 그 파일에) |
| `isaacsim/scene/intake_inspection/inspection.py` 의 판정 · 임계값 · 깊이 그림 | `drum_vision.verdicts`, `drum_vision.depth_shape` | 설정(plan)의 값을 넣어 부름 |
| `isaacsim/scene/intake_inspection/inspection_models.py` | `drum_vision.anomaly.bank` | 기준 폴더 · 점 맵 계산을 넣은 하위 클래스 |
| `isaacsim/scene/intake_inspection/models/*.py` | `drum_vision.anomaly.*` | 다시 내보냄 + 가중치 폴더 `models/weights` 를 알려 줌 |
| `ros2_ws/src/nuclear_intake/nuclear_intake/logic/verdicts.py` | `drum_vision.verdicts` (`combine_cameras`, `best_status`) | 다시 내보냄 |
| `ros2_ws/src/nuclear_intake/nuclear_intake/logic/pickup.py` | `drum_vision.round_surface` | 다시 내보냄 |

설치하지 않아도 됩니다: Isaac Sim 쪽은 각 파일 기준 상대 위치(`Path(__file__).resolve().parents[N] / "src" / "drum_vision"`)를 `sys.path` 에 넣고,
`nuclear_intake` 는 `import drum_vision` 이 안 되면 저장소 안 상대 위치를 넣습니다. colcon 으로 빌드할 때는 `nuclear_intake` 의
`exec_depend` 로 함께 설치됩니다.

```bash
colcon build --packages-select drum_vision nuclear_intake        # ROS 2 쪽
pip install -e ros2_ws/src/drum_vision                                   # 다른 python 환경 (선택: [camera] [label] [models])
```

## 사용

```python
from drum_vision import verdicts, round_surface, top_camera

verdicts.judge_views("any", True, {"gate_115": {"anomalydino": True}}, {"gate_115": False})   # -> 겉면 오염
round_surface.check_pickup(depth, spec, camera_xy, camera_z, expected_z)                  # Cam2 픽업 확인
cfg = top_camera.load_config("isaacsim/scene/conveyor_diverter/config/repack_camera.yaml")  # 설정 파일은 쓰는 쪽에

from drum_vision import anomaly                                   # 모델용 venv · 도커 이미지에서만
anomaly.set_weights_dir("isaacsim/scene/intake_inspection/models/weights")
model = anomaly.AnomalyDINO("dinov2_vits14").fit(normal_images, masks)
```

가중치(약 4.4 GB, Git 제외)는 라이브러리에 두지 않습니다. 반입 검사는 `isaacsim/scene/intake_inspection/models/weights` 를 쓰고
(`intake_inspection/models/__init__.py` 가 알려 줌), 다른 곳에서는 `anomaly.set_weights_dir()` 또는 환경 변수 `DRUM_VISION_WEIGHTS` 로 줍니다.

## 도커 이미지

도커 파일은 저장소 최상위 `docker/` 에 모았습니다 ([docker/README.md](../../../docker/README.md)).
`--control ros` 에서 영상 토픽을 받아 판정하는 ROS 2 카메라 노드 이미지는 `docker/` (build.sh · run.sh) 이고,
아래는 `--control local` 에서만 쓰는 검사 서버 이미지 (`docker/inspection_server/`) 입니다.

`isaacsim/scene/intake_inspection/inspection_server.py` 를 GPU 컨테이너로 띄웁니다. 바탕은 `pytorch/pytorch:2.7.0-cuda12.8-cudnn9-runtime`
(모델용 venv 와 같은 torch 2.7.0+cu128, numpy 1.26.0, timm 1.0.32, zxing-cpp 3.2.2, OpenCV 4.11 headless, scipy 1.15.3) 입니다.
빌드 맥락은 저장소 루트이고, `docker/inspection_server/Dockerfile.dockerignore` 가 가중치 · `.venv-models` · 산출물을 뺍니다 (BuildKit 필요).

```bash
bash docker/inspection_server/build.sh            # 이미지 drum-vision-inspection:latest (DRUM_VISION_IMAGE 로 바꿈)
bash docker/inspection_server/run.sh              # 127.0.0.1:47613 (INTAKE_INSPECTION_PORT), 인자는 inspection_server 에 그대로
INTAKE_INSPECTION_SERVER=external bash isaacsim/scene/conveyor_diverter/intake_line.sh     # 반입 라인이 이 서버를 씀
```

- `run.sh` 는 `--gpus all --network host --user $(id -u):$(id -g)` 로 띄우고, 가중치 폴더를 **읽기 전용**으로,
  `isaacsim/scene/artifacts` 를 **같은 절대 경로**로 붙입니다. 검사 요청이 영상 · 반입 목록을 파일 경로로 보내고, 서버가 그 옆에 판정 그림을 쓰기 때문입니다.
- 가중치 폴더가 읽기 전용이라 기준과 백본 가중치는 미리 있어야 합니다 (`intake_line.sh --calibrate-only` 를 모델용 venv 로 한 번). 컨테이너 안에서는 내려받지 않습니다 (`HF_HUB_OFFLINE=1`).
- 설정(`intake_inspection/config/*.yaml`, `facility/config/facility_zones.yaml`)은 이미지에 복사되므로 바꾸면 다시 빌드합니다.
- 기준은 `intake_inspection/models/weights/inspection/` 하나입니다 (`intake_line.sh` 와 같음).
- 검사 설정 환경 변수 `INTAKE_CAMERA_RESOLUTION=cam1=800x500` · `INTAKE_SENSOR_NOISE=off` 를 이미지에 넣었습니다 (`run.sh` 로 바꿈, `run.sh` 가 넘기는 값이 이미지 값보다 앞서므로 2026-12-16 에 1280 x 800 에서 바꾼 뒤 이미지를 다시 빌드하지 않아도 됩니다). `intake_line.sh` 가 주는 값과 같고, 기준을 모을 때의 값입니다. 없으면 서버가 시작할 때 `기준을 만든 뒤 장면 cam1_075 의 설정이 바뀌었습니다` 로 섭니다.
- 이미지와 같은 파일 배치 (Dockerfile 의 COPY 만, 가중치는 붙임) 를 모델용 venv 로 띄워 `INSPECTION_SERVER_READY` 까지 확인했습니다 (2026-12-16, CPU). 도커로 빌드 · 실행해 보지는 않았습니다 (이 PC 에 도커 없음).
- 다른 PC (ROS PC) 에서 띄우면: 가중치 폴더를 그 PC 에 복사해 붙여야 하고, 지금 검사 요청은 Isaac Sim 이 저장한 영상 · 반입 목록 (`manifest.csv`) 의 **파일 경로**라 그 PC 에서 같은 경로로 읽을 수 있어야 합니다 (영상을 ROS 2 로 받도록 바꾸기 전까지).

## 테스트

```bash
python3 -m pytest -q ros2_ws/src/drum_vision/test
```

판정 합치기 규칙, 윗면 원 맞춤 · 허용치, 상단 카메라 설정 읽기, 라이브러리 규칙(ROS 2 · Isaac Sim import 없음, 가벼운 모듈은 numpy 만),
옛 import 경로가 같은 객체를 주는지를 봅니다. 상단 카메라 추정 · 이상 탐지 모델은 원래 자리의 테스트
(`isaacsim/scene/conveyor_diverter/tests/test_repack_camera.py`, `intake_inspection/tests`)가 다시 내보낸 모듈로 확인합니다.

## 출처 · 라이선스

| 대상 | 출처 | 라이선스 |
| --- | --- | --- |
| `verdicts`, `round_surface`, `top_camera`, `depth_shape`, `anomaly/bank.py` | 팀에서 만든 코드 (반입 검사 · 시설 실행기 · 반입 라인에서 옮김) | 팀 코드 (package.xml 표기 MIT, nuclear_intake 와 같음) |
| `label_reader` | 팀에서 만든 코드 (`isaacsim/scene/assets/drum_overpack_band/label_reader.py` 에서 옮김) | 팀 코드 (package.xml 표기 MIT, nuclear_intake 와 같음) |
| `anomaly/anomalydino.py` | [dammsi/AnomalyDINO](https://github.com/dammsi/AnomalyDINO) 의 검출 핵심 | Apache-2.0 (`anomaly/licenses/AnomalyDINO-LICENSE`) |
| `anomaly/subspacead.py` | [CLendering/SubspaceAD](https://github.com/CLendering/SubspaceAD) 의 핵심 | Apache-2.0 (`anomaly/licenses/SubspaceAD-LICENSE`) |
| `anomaly/cfm/` | [CVLAB-Unibo/crossmodal-feature-mapping](https://github.com/CVLAB-Unibo/crossmodal-feature-mapping) | 연구 · 교육 목적 전용, 상업적 이용 금지 (`anomaly/cfm/LICENSE.txt`). 재배포 허용 조항이 없어 공개 저장소 · 공개 이미지에 올리기 전에 확인 필요 |
| 가중치 (이 패키지에 없음) | DINO · DINOv2 (Apache-2.0), DINOv3 (Meta DINOv3 License), Point-MAE (원 저장소 조건) | Git 제외 |

### RGB 오염 판정 여유

`intake_inspection/config/inspection.yaml`의 `contamination.appearance_threshold_scale`은 형상 채널을 사용할 때 학습된 RGB 임계값에 곱하는 실행 정책입니다. 기본 설정은 2.5, 예전 기준은 1.0입니다. 형상 파손 임계값·가중치는 바꾸지 않으며 기준을 다시 만들 필요가 없습니다. `Plan → model_spec → drum_vision.inspector.Spec`으로 전달하므로 로컬 검사 서버와 ROS 카메라 노드가 같은 기준을 사용합니다. 적용 시 시뮬레이터와 검사 서버 또는 ROS 카메라 노드를 재시작합니다.

2026-12-17 현장 기록의 비파손·비오염 표본 12개는 기존 RGB 기준에서 9개가 오염으로 분류되었고 2.5배에서는 0개입니다. 기존 기준 데이터의 오염 영상 28개는 RGB 이상 검출이 28/28로 유지됐습니다. 같은 기준 데이터의 재검사이므로 새 오염 조건에 대한 일반화 검증은 아닙니다. 진단 결과는 `scene/artifacts/intake_inspection/diagnostics/`에만 저장합니다.

## 파손 드럼 라벨 판독 개선

카메라 해상도는 유지하고, 기존 판독이 실패했을 때 바코드 높이별 띠와 얇은 가로 단면을 따로 읽습니다. 국소 대비 보정을 추가하고, 원통 보정이 사각형 재검출 성공 때만 실행되던 조건을 수정했습니다. Code128 체크섬과 숫자 10자리 조건은 유지합니다.

저장된 파손 드럼 16개·48장 비교에서 한 장 이상 정확히 판독한 드럼이 8개에서 10개로 늘었습니다. 정상 비교군 12개·36장은 4개에서 6개로 늘었습니다. 이 표본의 결과이며 운영 전체의 인식률은 아닙니다. 파손군의 기존 잘못된 번호 판독 1건은 여전히 미등록으로 차단됩니다.

남은 개선은 눌린 표면의 구간별 보정과 여러 촬영 시점의 동일 번호 합의입니다. 가림·반사로 막대가 사라진 경우에는 재촬영으로 처리하며, DB의 비슷한 번호로 강제 보정하지 않습니다. 새 가중치는 필요하지 않습니다. 검출 코드가 포함된 카메라 실행 환경 또는 도커 이미지를 갱신해야 합니다.
