# AGENTS.md

이 저장소에서 작업하는 코딩 에이전트가 따를 규칙입니다. 이 디렉토리(`rokey_b1`)는 `rokey_project_b1_pjt3` 에서 반입 라인 · 지게차 주행 실행에 필요한 것만 옮긴 정리본입니다 (옮기지 않은 것은 [README.md](README.md) 의 "옮기지 않은 것"). 목적은 파일을 정해진 구조에 맞게 저장하는 것입니다. 전체 구조와 현재 구성은 [README.md](README.md), `isaacsim/` 상세는 [isaacsim/README.md](isaacsim/README.md)에 있습니다.

## 작업 전에

1. [README.md](README.md)의 "저장 규칙"을 읽습니다.
2. 건드릴 디렉토리의 `README.md`를 읽습니다.
3. 새 파일을 만들기 전에 아래 "저장 위치"로 자리를 정합니다. 맞는 자리가 없으면 임의로 새 최상위 디렉토리를 만들지 말고 사용자에게 묻습니다.

## 저장 위치

최상위에는 `isaacsim/`, `ros2_ws/`(colcon 워크스페이스, 패키지는 `ros2_ws/src/`), `docker/`(도커 이미지)만 둡니다.

| 만들려는 것 | 위치 |
| --- | --- |
| 여러 로봇이 함께 쓰는 용기 · 소품 에셋 | `isaacsim/scene/assets/<에셋 이름>/` |
| 에셋을 배치한 씬 USD | `isaacsim/scene/usd/<씬 이름>.usda` |
| 에셋을 만드는 스크립트 | `isaacsim/scene/tools/` |
| 환경 기능 코드 (시설, 방사선 등) | `isaacsim/scene/<기능 이름>/` |
| 로봇 · 툴 USD | `isaacsim/<로봇 이름>/usd/<모델 이름>/` |
| 로봇의 URDF · MJCF · mesh · 생성 JSON | `isaacsim/<로봇 이름>/assets/<에셋 이름>/` |
| 로봇 한 종류만 쓰는 기능 코드 | `isaacsim/<로봇 이름>/<기능 이름>/` |
| ROS 2 메시지 · 서비스 · 액션 | `ros2_ws/src/nuclear_interfaces/{msg,srv,action}/` |
| ROS 2 노드 · launch · 설정 | `ros2_ws/src/<패키지 이름>/` (새 기능은 독립 패키지로) |
| 로봇 한 종류만 쓰는 ROS 2 노드 패키지 | `ros2_ws/src/<로봇 이름>/<기능에 맞는 패키지 이름>/` (로봇 이름은 `isaacsim/<로봇 이름>/` 과 같게) |
| Isaac Sim 쪽과 ROS 2 노드가 함께 쓰는 검출 코드 (순수 파이썬) | `ros2_ws/src/drum_vision/drum_vision/` |
| 도커 이미지 (Dockerfile · build.sh · run.sh) | `docker/` (이미지가 여럿이면 `docker/<이미지 이름>/`, 빌드 맥락은 저장소 루트) |
| 실행 로그, 녹화, 벤치마크 결과 | `isaacsim/<소유 디렉토리>/artifacts/` (커밋하지 않음) |

판단 기준:

- 로봇 두 종류 이상이 쓰면 `scene`, 한 종류만 쓰면 그 로봇 디렉토리입니다.
- 로봇에 붙는 툴(그리퍼 등)은 그 로봇 디렉토리에 둡니다.
- Isaac Sim이나 USD를 다루는 코드는 `isaacsim/`, `rclpy` 노드는 `ros2_ws/src/`입니다.

## 디렉토리 구성 규칙

- 새 로봇은 `isaacsim/<모델명 소문자 snake_case>/`로 만들고 `assets/`, `usd/`, `README.md`를 둡니다. 비어 있는 디렉토리에는 `.gitkeep`을 넣습니다.
- 에셋은 `assets/<에셋 이름>/` 폴더 하나에 USD, `textures/`, `source/`(원본 mesh), 미리보기 PNG를 함께 둡니다. 텍스처를 여러 에셋이 공유하는 폴더로 빼지 않습니다.
- 기능 코드는 `<기능 이름>/` 디렉토리 하나에 모으고, 그 기능의 설정은 `<기능 이름>/config/`, 테스트는 `<기능 이름>/tests/test_*.py`에 둡니다.
- ROS 2 패키지는 표준 구조를 씁니다: `<패키지 이름>/`, `launch/`, `config/`, `test/`, `resource/`, `setup.py`, `package.xml`.
- 실행 스크립트 · 재생용 USD · 기록 폴더 · 검사 기준 · 영상 폴더 이름에 버전(`intake_v6.sh`, `_v2`, `inspection_v6` 등)을 붙여 나누지 않습니다. 바꿀 때는 그 자리를 고치고, 예전 것은 Git 기록으로 봅니다. 기능을 골라 끄는 것은 환경 변수 · 옵션으로 합니다 (`INTAKE_REPACK=off` 등). 예외로 참조가 걸린 에셋 이름(`radial_gripper_v2` 등)은 그대로 둡니다.
- 파일 · 디렉토리 이름은 소문자 snake_case입니다. 기존 USD 파일 이름(`assets_drums_packs.usd`, `overpack_320L.usd` 등)은 다른 USD와 코드가 참조하므로 바꾸지 않습니다.

## 지켜야 할 것

- **`isaacsim/__init__.py`, `isaacsim/scene/__init__.py`를 만들지 않습니다.** 이 디렉토리가 Isaac Sim의 `isaacsim` 파이썬 패키지를 가려 모든 Isaac 스크립트가 깨집니다. `scene/facility/test_facility.py`가 검사합니다.
- **`isaacsim.scene.…` 형태로 import하지 않습니다.** 상위 디렉토리를 `sys.path`에 넣고 `facility.…`, `nova_carter.…`처럼 import합니다. 기존 코드의 방식을 따릅니다.
- **절대 경로를 쓰지 않습니다.** 코드는 `Path(__file__).resolve()` 기준으로, USD는 상대 경로로 참조합니다.
- **USD를 옮기거나 이름을 바꾸면 참조도 고칩니다.** 그 파일을 참조하는 USD와 코드를 찾아 함께 수정하고, 스테이지를 열어 풀리지 않는 참조가 없는지 확인합니다.
- **Isaac Sim과 ROS 2 코드를 섞지 않습니다.** `isaacsim/` 코드는 `nuclear_*` 패키지를 import하지 않고, `ros2_ws/src/` 코드는 `isaacsim`, `omni`, `pxr`를 import하지 않습니다. 둘은 ROS 2 토픽 · 서비스 · 액션으로만 연결합니다 (예외: 아래의 `ros2_ws/src/drum_vision`).
- **`ros2_ws/src/drum_vision` 은 양쪽이 함께 import 하는 순수 라이브러리입니다.** `isaacsim/` 코드와 `ros2_ws/src/` 노드 모두 import 할 수 있습니다 (Isaac 쪽은 `Path(__file__).resolve().parents[N] / "ros2_ws" / "src" / "drum_vision"` 을 `sys.path` 에 넣음). 이 라이브러리는 `rclpy` · `isaacsim` · `omni` · `pxr` · `nuclear_*` 를 import 하지 않고, 패키지 루트 · `verdicts` · `round_surface` · `top_camera` · `depth_shape` 는 numpy 만으로 import 되게 둡니다 (OpenCV · PyYAML 은 함수 안에서, torch 는 `anomaly` 에서만). 가중치는 넣지 않고 경로로 받습니다. 검출 로직은 여기서 고치고, 원래 자리의 shim(`repack_camera.py`, `label_reader.py`, `intake_inspection/models/` 등)은 다시 내보내기만 합니다.
- **여러 벌인 설정은 함께 고칩니다.** `facility_zones.yaml`, `drum_specs.yaml`은 `isaacsim/scene/facility/config/`와 `ros2_ws/src/nuclear_fleet_nav/config/`에 같은 내용으로 있습니다. `facility_zones.yaml` 은 `ros2_ws/src/nuclear_manager/config/` 에도 있습니다. 시설 설정을 바꾸면 Nav2 지도(`ros2_ws/src/nuclear_fleet_nav/maps/facility.pgm`)를 `generate_facility_map` 으로 다시 만듭니다.
- **생성된 파일을 직접 고치지 않습니다.** 생성기를 고치고 다시 만듭니다.
  - `isaacsim/fanuc_m900ib700e/assets/radial_gripper/` ← `gripper/radial_gripper.py`
  - `isaacsim/fanuc_m900ib700e/assets/kinematics/` ← `motion/extract_chain.py`
  - `isaacsim/scene/assets/drum_overpack_band/` ← 같은 폴더의 `make_drum_assets.py` (유일한 표준 드럼·오버팩 에셋 세트)
  - `isaacsim/scene/assets/overpack_320l_flange/` ← `scene/tools/build_flange_bolt_overpack.py`
  - `isaacsim/forklift_b/assets/lift_collision/` ← `forklift_b/lift_collision/build_lift_collision.py`
  - `isaacsim/doosan_p3020/assets/p3020_bolt_runner_description/` ← `bolt_runner/build_p3020_bolt_runner.py`
  - `isaacsim/doosan_p3020/usd/p3020_bolt_runner/` ← `bolt_runner/import_p3020_bolt_runner.py`
  - `ros2_ws/src/nuclear_fleet_nav/maps/` ← `generate_facility_map`
- **받아 온 에셋은 수정하지 않습니다.** `usd/m900ib700e/`(Isaac Sim 공식 에셋 사본), `doosan_p3020/assets/doosan_robot2/`(Doosan 공식 설명 파일 사본)는 `LICENSE`와 함께 그대로 둡니다. 배치나 물리 값은 이를 참조하는 쪽에서 덮어씁니다.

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
python3 -m pytest -q isaacsim/fanuc_m900ib700e/gripper/tests isaacsim/fanuc_m900ib700e/motion/tests isaacsim/fanuc_m900ib700e/test_facility_arms.py
python3 -m pytest -q isaacsim/doosan_p3020/bolt_runner/tests isaacsim/scene/flange_closure/tests
python3 -m pytest -q isaacsim/scene/intake_inspection/tests isaacsim/scene/conveyor_diverter/tests isaacsim/scene/monitoring/tests
python3 -m pytest -q ros2_ws/src/nuclear_intake/test ros2_ws/src/doosan_p3020/nuclear_bolt_fastening/test ros2_ws/src/nuclear_intake_monitor_bridge/test
python3 -m pytest -q ros2_ws/src/drum_vision/test
PYTHONPATH=ros2_ws/src/nuclear_dashboard:ros2_ws/src/nuclear_dashboard/test:ros2_ws/src/nova_carter/nuclear_patrol_kg:ros2_ws/src/nuclear_fleet_nav python3 -m pytest -q ros2_ws/src/nuclear_dashboard/test ros2_ws/src/nova_carter/nuclear_patrol_kg/test
python3 -m pytest -q isaacsim/scene/facility/tests/test_intake_line_bridge.py isaacsim/scene/facility/tests/test_workcell_vision.py
python3 -m pytest -q isaacsim/nova_carter/tests isaacsim/forklift_b/test_forklift_b.py isaacsim/forklift_b/lift_collision isaacsim/vision/test_conveyor_vision.py
python3 -m pytest -q isaacsim/forklift_b/path_tracking isaacsim/scene/forklift_nav isaacsim/forklift_c
(cd isaacsim/scene && python3 -m unittest discover -s tests)
# ROS 2 패키지: ROS 2 와 ros2_ws/install 을 source 한 셸에서 (ros2_ws 에서 colcon build --symlink-install 뒤)
python3 -m pytest -q ros2_ws/src/nuclear_fleet_nav/test ros2_ws/src/nuclear_manager/test ros2_ws/src/forklift_c/nuclear_forklift_goal_nav/test
```

- 저장소 루트에서 경로 없이 `pytest`를 실행하지 않습니다. `isaacsim/fanuc_m900ib700e/sim/test_gripper_g*.py`는 이름만 `test_`일 뿐 `~/isaacsim/python.sh`로 실행하는 Isaac Sim 스크립트입니다.
- Isaac Sim 스크립트는 `~/isaacsim/python.sh <스크립트>`로 실행합니다. ROS 2 환경을 source한 셸에서는 `env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH`를 앞에 붙입니다.
- Isaac Sim이 없는 환경에서 작업했다면, Isaac Sim에서 확인하지 못했다고 보고합니다.

## Git

- 이 디렉토리는 아직 Git 저장소가 아닙니다. `main` 브랜치에 올릴 정리본이며, 원래 저장소의 작업 브랜치는 `project` (반입 라인은 `project_wonjun`) 입니다.
- 커밋과 push는 사용자가 요청했을 때만 합니다.
- 다른 사람이 만든 디렉토리의 파일을 바꿔야 하면 바꾸기 전에 범위를 사용자에게 알립니다.
- 작업 하기 전에 만약 pull 없이 작업을 진행하고 있다면 pull 하고 진행하겠습니다.