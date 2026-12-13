# AGENTS.md

이 저장소에서 작업하는 코딩 에이전트가 따를 규칙입니다. 목적은 파일을 정해진 구조에 맞게 저장하는 것입니다. 전체 구조와 현재 구성은 [README.md](README.md), `isaacsim/` 상세는 [isaacsim/README.md](isaacsim/README.md)에 있습니다.

## 작업 전에

1. [README.md](README.md)의 "저장 규칙"을 읽습니다.
2. 건드릴 디렉토리의 `README.md`를 읽습니다.
3. 새 파일을 만들기 전에 아래 "저장 위치"로 자리를 정합니다. 맞는 자리가 없으면 임의로 새 최상위 디렉토리를 만들지 말고 사용자에게 묻습니다.

## 저장 위치

최상위에는 `isaacsim/`과 `src/`만 둡니다.

| 만들려는 것 | 위치 |
| --- | --- |
| 여러 로봇이 함께 쓰는 용기 · 소품 에셋 | `isaacsim/scene/assets/<에셋 이름>/` |
| 에셋을 배치한 씬 USD | `isaacsim/scene/usd/<씬 이름>.usda` |
| 에셋을 만드는 스크립트 | `isaacsim/scene/tools/` |
| 환경 기능 코드 (시설, 방사선 등) | `isaacsim/scene/<기능 이름>/` |
| 로봇 · 툴 USD | `isaacsim/<로봇 이름>/usd/<모델 이름>/` |
| 로봇의 URDF · MJCF · mesh · 생성 JSON | `isaacsim/<로봇 이름>/assets/<에셋 이름>/` |
| 로봇 한 종류만 쓰는 기능 코드 | `isaacsim/<로봇 이름>/<기능 이름>/` |
| ROS 2 메시지 · 서비스 · 액션 | `src/nuclear_interfaces/{msg,srv,action}/` |
| ROS 2 노드 · launch · 설정 | `src/<패키지 이름>/` (새 기능은 독립 패키지로) |
| 실행 로그, 녹화, 벤치마크 결과 | `isaacsim/<소유 디렉토리>/artifacts/` (커밋하지 않음) |

판단 기준:

- 로봇 두 종류 이상이 쓰면 `scene`, 한 종류만 쓰면 그 로봇 디렉토리입니다.
- 로봇에 붙는 툴(그리퍼 등)은 그 로봇 디렉토리에 둡니다.
- Isaac Sim이나 USD를 다루는 코드는 `isaacsim/`, `rclpy` 노드는 `src/`입니다.

## 디렉토리 구성 규칙

- 새 로봇은 `isaacsim/<모델명 소문자 snake_case>/`로 만들고 `assets/`, `usd/`, `README.md`를 둡니다. 비어 있는 디렉토리에는 `.gitkeep`을 넣습니다.
- 에셋은 `assets/<에셋 이름>/` 폴더 하나에 USD, `textures/`, `source/`(원본 mesh), 미리보기 PNG를 함께 둡니다. 텍스처를 여러 에셋이 공유하는 폴더로 빼지 않습니다.
- 기능 코드는 `<기능 이름>/` 디렉토리 하나에 모으고, 그 기능의 설정은 `<기능 이름>/config/`, 테스트는 `<기능 이름>/tests/test_*.py`에 둡니다.
- ROS 2 패키지는 표준 구조를 씁니다: `<패키지 이름>/`, `launch/`, `config/`, `test/`, `resource/`, `setup.py`, `package.xml`.
- 파일 · 디렉토리 이름은 소문자 snake_case입니다. 기존 USD 파일 이름(`assets_drums_packs.usd`, `overpack_320L.usd` 등)은 다른 USD와 코드가 참조하므로 바꾸지 않습니다.

## 지켜야 할 것

- **`isaacsim/__init__.py`, `isaacsim/scene/__init__.py`를 만들지 않습니다.** 이 디렉토리가 Isaac Sim의 `isaacsim` 파이썬 패키지를 가려 모든 Isaac 스크립트가 깨집니다. `scene/facility/test_facility.py`가 검사합니다.
- **`isaacsim.scene.…` 형태로 import하지 않습니다.** 상위 디렉토리를 `sys.path`에 넣고 `facility.…`, `nova_carter.…`처럼 import합니다. 기존 코드의 방식을 따릅니다.
- **절대 경로를 쓰지 않습니다.** 코드는 `Path(__file__).resolve()` 기준으로, USD는 상대 경로로 참조합니다.
- **USD를 옮기거나 이름을 바꾸면 참조도 고칩니다.** 그 파일을 참조하는 USD와 코드를 찾아 함께 수정하고, 스테이지를 열어 풀리지 않는 참조가 없는지 확인합니다.
- **Isaac Sim과 ROS 2 코드를 섞지 않습니다.** `isaacsim/` 코드는 `nuclear_*` 패키지를 import하지 않고, `src/` 코드는 `isaacsim`, `omni`, `pxr`를 import하지 않습니다. 둘은 ROS 2 토픽 · 서비스 · 액션으로만 연결합니다.
- **두 벌인 설정은 함께 고칩니다.** `facility_zones.yaml`, `drum_specs.yaml`은 `isaacsim/scene/facility/config/`와 `src/nuclear_fleet_nav/config/`에 같은 내용으로 있습니다.
- **생성된 파일을 직접 고치지 않습니다.** 생성기를 고치고 다시 만듭니다.
  - `isaacsim/fanuc_m900ib700e/assets/radial_gripper/` ← `gripper/radial_gripper.py`
  - `isaacsim/fanuc_m900ib700e/assets/kinematics/` ← `motion/extract_chain.py`
  - `isaacsim/scene/assets/drum_overpack_band/` ← 같은 폴더의 `make_drum_assets.py` (유일한 표준 드럼·오버팩 에셋 세트)
  - `isaacsim/scene/assets/overpack_320l_flange/` ← `scene/tools/build_flange_bolt_overpack.py`
  - `isaacsim/doosan_p3020/assets/p3020_bolt_runner_description/` ← `bolt_runner/build_p3020_bolt_runner.py`
  - `isaacsim/doosan_p3020/usd/p3020_bolt_runner/` ← `bolt_runner/import_p3020_bolt_runner.py`
  - `isaacsim/doosan_h2515/usd/h2515/` ← `drum_wash/import_h2515.py`
  - `isaacsim/scene/usd/drum_decon_h2515_*.usda` ← `scene/drum_decon/nozzle_scene.py` (세척을 실행할 때마다 다시 씀)
  - `src/nuclear_fleet_nav/maps/` ← `generate_facility_map`
- **받아 온 에셋은 수정하지 않습니다.** `usd/m900ib700e/`(Isaac Sim 공식 에셋 사본), `doosan_p3020/assets/doosan_robot2/` · `doosan_h2515/assets/doosan_robot2/`(Doosan 공식 설명 파일 사본)는 `LICENSE`와 함께 그대로 둡니다. 배치나 물리 값은 이를 참조하는 쪽에서 덮어씁니다.

## 커밋하지 않는 것

`.gitignore`에 이미 들어 있습니다. 새 종류의 산출물이 생기면 `.gitignore`에 먼저 추가합니다.

- `artifacts/` 안의 로그, GIF, PNG, 벤치마크 결과
- `isaacsim/scene/assets/*/nvidia_*/` (NVIDIA 에셋 캐시)
- `isaacsim/scene/facility/*.usd` (내보낸 시설 씬)
- `build/`, `install/`, `log/`, `logs/`, `.venv/`, `__pycache__/`
- `handoff_yong.md`, `worklog_yong.md`, `nuclear_waste_architecture_blueprint.md` (개인 브랜치 `yongsoo` 전용 문서 — `project` 브랜치에는 커밋·푸시 금지)

용량이 큰 파일(수십 MB 이상)을 새로 추가하기 전에는 사용자에게 확인합니다.

## 문서

- 디렉토리를 추가하거나 구성을 바꾸면 그 디렉토리의 `README.md`와 최상위 [README.md](README.md)의 "현재 구성", [isaacsim/README.md](isaacsim/README.md)의 트리를 함께 고칩니다.
- 디렉토리 README에는 구성, 실행 명령, 출처 · 라이선스를 적습니다.
- 받아 온 에셋은 출처와 라이선스를 적습니다.
- 문서는 한국어로 씁니다.

## 확인

Isaac Sim 없이 돌릴 수 있는 테스트입니다. 저장소 루트에서 실행합니다.

```bash
python3 -m pytest -q isaacsim/scene/facility/test_facility.py
python3 -m pytest -q isaacsim/fanuc_m900ib700e/gripper/tests isaacsim/fanuc_m900ib700e/motion/tests
python3 -m pytest -q src/nuclear_fleet_nav/test
python3 -m pytest -q isaacsim/doosan_p3020/bolt_runner/tests isaacsim/scene/flange_closure/tests
python3 -m pytest -q isaacsim/scene/drum_decon/tests isaacsim/doosan_h2515/drum_wash/tests
(cd isaacsim/scene && python3 -m unittest discover -s tests)
```

- 저장소 루트에서 경로 없이 `pytest`를 실행하지 않습니다. `isaacsim/fanuc_m900ib700e/sim/test_gripper_g*.py`는 이름만 `test_`일 뿐 `~/isaacsim/python.sh`로 실행하는 Isaac Sim 스크립트입니다.
- Isaac Sim 스크립트는 `~/isaacsim/python.sh <스크립트>`로 실행합니다. ROS 2 환경을 source한 셸에서는 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH`를 앞에 붙입니다.
- Isaac Sim이 없는 환경에서 작업했다면, Isaac Sim에서 확인하지 못했다고 보고합니다.

## Git

- 작업 브랜치는 `project`입니다.
- 커밋과 push는 사용자가 요청했을 때만 합니다.
- 다른 사람이 만든 디렉토리의 파일을 바꿔야 하면 바꾸기 전에 범위를 사용자에게 알립니다.
- 작업 하기 전에 만약 pull 없이 작업을 진행하고 있다면 pull 하고 진행하겠습니다.