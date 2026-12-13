# rokey_isaacsim_project

방사성폐기물 드럼을 인수·분류·오버팩·저장하는 시설을 Isaac Sim으로 만들고, 그 안에서 로봇을 움직이는 프로젝트입니다. `rokey_project_b1_pjt3` 저장소의 `project` 브랜치이며, 팀이 실제로 쓰는 것만 모읍니다.

- Isaac Sim 5.1, ROS 2 Jazzy (`ROS_DOMAIN_ID=129`)
- Isaac Sim 쪽은 `isaacsim/`, ROS 2 패키지는 `src/`에 둡니다.

## 현재 구성

```
rokey_isaacsim_project/
├── README.md                 이 문서
├── AGENTS.md                 코딩 에이전트용 저장 규칙
├── CLAUDE.md                 Claude Code가 AGENTS.md를 읽게 하는 한 줄
├── isaacsim/                 Isaac Sim 쪽 전부: 에셋, USD, 시뮬레이션 코드
│   ├── scene/                공용 환경: v3 드럼·오버팩 에셋, 시설 씬, 방사선 필드 · 계측기, 드럼 제염(오염 · 세척)
│   ├── nova_carter/          순찰 로봇 (MCR 비상 원격 점검 오버라이드 지원)
│   ├── forklift_b/           자율 무인 지게차 (무센서 AGV 경로 + 무진동 1.36 m 슬랫형 팔레트)
│   ├── fanuc_m900ib700e/     양팔 로봇팔(ARM #1·#2) + 200L 드럼 방사상 4갈고리 그리퍼
│   ├── kawasaki_rs080n/      오버팩 뚜껑 로봇팔(ARM #3) — 뚜껑 픽업·안착·모듈형 체결
│   ├── doosan_p3020/         볼트 러너 로봇팔 — 플랜지 볼트 체결형 320L 오버팩의 M16 볼트 체결 (시설 씬 미연결)
│   └── doosan_h2515/         제염 로봇팔 — 천장에 매달려 200L 드럼을 분사 노즐로 세척 (시설 씬 미연결)
└── src/                      ROS 2 패키지 (colcon 워크스페이스의 src)
    ├── nuclear_interfaces/   공용 msg · srv · action
    ├── nuclear_fleet_nav/    Nova Carter Nav2 순찰 및 MCR 비상 원격제어
    ├── nuclear_manager/      시설 오케스트레이션, 규정 검증, 웹 관제 대시보드
    └── nuclear_vision/       Cam1 영상의 ROS 2 분류 판정 노드
```

| 경로 | 내용 | 문서 |
| --- | --- | --- |
| `isaacsim/scene` | v3 200L 밴드 드럼(중준위·저준위 Code128 바코드·10자리 일련번호·런타임 파손), 320L 차폐 오버팩(`"재검출 필요"` 스티커 + 분리형 덮개), 팔레트·시설 공용 PBR 텍스처, USD 미리보기 렌더러, 방사선 필드 표시 데모(필드 노이즈, GM 계수관 계측기 모델) | [README](isaacsim/scene/README.md) |
| `isaacsim/scene/assets/overpack_320l_flange`, `isaacsim/scene/flange_closure` | 플랜지 볼트 체결형 320L 오버팩(본체 + 뚜껑 + M16 볼트 8개, SDF 나사산)과 그 충돌 그룹 · NVIDIA 에셋 캐시 스크립트. 시설 씬에는 아직 쓰이지 않음 | [README](isaacsim/scene/README.md) |
| `isaacsim/scene/drum_decon`, `isaacsim/scene/assets/drum_200l` | 200L 드럼 표면 오염 · 분사 세척 시뮬레이션: UV 오염 맵과 제거 법칙, 분사 커버리지, 세척 스테이션 씬(배수조 · 부스 · 물 입자), 세척 경로 플래너(Lula), 오염을 방사선원으로 보는 감시 계측기. 시설 씬에는 아직 쓰이지 않음 | [README](isaacsim/scene/drum_decon/README.md) |
| `isaacsim/scene/facility` | 36 m × 20 m 차폐 시설 씬 빌더와 실행기(`sim_runner.py`, `--fast-dev` 지원). Cam1 분류와 Cam2 픽업·Cam3 뚜껑 안착 검사, 로봇팔·지게차 공정, 16슬롯 저장고 | [README](isaacsim/scene/facility/README.md) |
| `isaacsim/nova_carter` | Isaac Sim 내장 Nova Carter를 시설 씬에 올릴 때 쓰는 설정 모듈. 미사용 센서 끄기(2D LiDAR 단독 유지), `/nova_carter` ROS 2 네임스페이스, On-Demand 스냅샷 카메라 | [README](isaacsim/nova_carter/README.md) |
| `isaacsim/forklift_b` | ABB Flexley F702 무인 지게차 무센서 자율 주행 · 안전 감독기, 무진동 1.36 m 슬랫형 물리 팔레트, 3단계 바퀴 제염 인터록 (수동 원격제어 제외) | [README](isaacsim/forklift_b/README.md) |
| `isaacsim/fanuc_m900ib700e` | FANUC M-900iB/700E 로봇 USD, FANUC 옐로우/블랙 동기화 방사상 4갈고리 그리퍼, 고공 무충돌 기구학 플래너(`ARM #1`, `ARM #2`), Isaac Sim 시험 스크립트 | [README](isaacsim/fanuc_m900ib700e/README.md) |
| `isaacsim/kawasaki_rs080n` | Kawasaki RS080N(`ARM #3`, 80 kg · 2.10 m) 6축 기구학, `ARM #2↔#3` 교대 구역 인터록, 320L 오버팩 뚜껑 픽업 · 정밀 안착 · 모듈형 체결 제어기 | [README](isaacsim/kawasaki_rs080n/README.md) |
| `isaacsim/doosan_p3020` | Doosan P3020 + 임팩트 볼트 러너 + 손목 RealSense D455. URDF · xacro 설명 패키지, 로봇 USD, 볼트 8개 체결 · 인발 · 풀기 검증과 손목 카메라 검증 | [README](isaacsim/doosan_p3020/README.md) |
| `isaacsim/doosan_h2515` | Doosan H2515 + 분사 랜스 노즐. 공식 URDF 사본, 로봇 USD, 천장 부스 셀 · 받침대 셀 설정, 도달 범위 비교 도구, 드럼 세척 실행기 | [README](isaacsim/doosan_h2515/README.md) |
| `src/nuclear_interfaces` | 프로젝트 공용 인터페이스. msg 5개, srv 2개, action 4개 (`ament_cmake`) | 없음 |
| `src/nuclear_fleet_nav` | Nova Carter Nav2 자율 순찰 노드, 시설 정적 맵, 방사선 안전 대피 및 MCR 비상 원격제어 오버라이드 (`ament_python`) | 없음 |
| `src/nuclear_manager` | NSSC/KORAD 규정 검증기, 지게차·순찰 오케스트레이터, 실시간 관제 대시보드 (`ament_python`) | 없음 |
| `src/nuclear_vision` | Cam1 BGR 영상을 받아 CPU YOLO로 분류하고 ROS 2 판정을 발행하는 노드 (`ament_python`) | [README](src/nuclear_vision/README.md) |

`isaacsim/` 아래 각 디렉토리가 지금 무엇을 담고 있는지는 [isaacsim/README.md](isaacsim/README.md)에 한 단계 더 자세히 적었습니다.

## 저장 규칙

### 어디에 둘지 정하기

| 넣으려는 것 | 위치 |
| --- | --- |
| 여러 로봇이 함께 쓰는 환경, 용기, 소품, 씬 | `isaacsim/scene/` |
| 로봇 한 종류만 쓰는 USD, 툴(그리퍼), 제어 · 시험 코드 | `isaacsim/<로봇 이름>/` |
| ROS 2 노드, launch, 메시지 정의 | `src/<패키지 이름>/` |

로봇 디렉토리 이름은 모델명을 소문자 snake_case로 씁니다 (`nova_carter`, `fanuc_m900ib700e`). 새 로봇은 같은 방식으로 `isaacsim/` 바로 아래에 디렉토리를 만듭니다.

### `isaacsim/scene`, `isaacsim/<로봇 이름>` 안의 구성

`scene`과 로봇 디렉토리는 같은 틀을 씁니다.

| 하위 디렉토리 | 저장하는 것 | 저장 형태 |
| --- | --- | --- |
| `assets/` | USD가 참조하는 재료와 USD를 만드는 원본 | `assets/<에셋 이름>/` 폴더 하나가 에셋 하나입니다. 그 안에 USD, `textures/`, 원본 mesh(`source/`), URDF · JSON, 미리보기 PNG를 함께 둡니다 |
| `usd/` | Isaac Sim에서 바로 여는 USD | `scene`은 `usd/<씬 이름>.usda`, 로봇은 `usd/<모델 이름>/<모델 이름>.usd`와 `configuration/` |
| `<기능 이름>/` | 기능별 코드 | 코드와 그 기능의 `config/`, `tests/`를 한 디렉토리에 둡니다 (예: `facility/`, `gripper/`, `motion/`, `sim/`) |
| `tools/` | 에셋을 만드는 스크립트 | `scene/tools/`가 `assets/`와 `usd/`의 파일을 생성합니다 |
| `artifacts/` | 실행 로그, 녹화 등 산출물 | `.gitkeep`만 커밋하고 내용은 올리지 않습니다 |
| `README.md` | 그 디렉토리의 구성, 실행 방법, 출처 | 디렉토리마다 하나 |

`assets/`와 `usd/`의 구분은 이렇습니다.

- `scene/assets/`: 용기나 소품 하나를 담은 개별 에셋. USD도 여기에 둡니다 (`assets/drum_overpack_band/assets_drums_packs.usd`, `overpack_320L.usd`).
- `scene/usd/textures/`: 시설 씬 공용 벽체·바닥·금속 PBR 텍스처를 둡니다.
- `<로봇>/assets/`: USD가 아닌 원본과 생성 데이터 (`assets/radial_gripper/radial_gripper.urdf`, `assets/kinematics/*.json`).
- `<로봇>/usd/`: 로봇과 툴의 USD (`usd/m900ib700e/`, `usd/radial_gripper/`).

지금 구성 중 이 틀과 다른 곳이 있습니다.

- 방사선 필드 코드는 기능 디렉토리로 묶이지 않고 `scene/` 바로 아래 `launch/`, `scripts/`, `config/`, `runtime/`, `tests/`에 나뉘어 있습니다.
- `scene/assets/drum_overpack_band/`는 생성 · 배치 스크립트를 에셋 폴더 안에 함께 둡니다. 폴더째로 받아 쓰는 에셋이라 그대로 둡니다.
- `scene/facility/`는 테스트를 `tests/` 없이 `test_facility.py` 한 파일로 둡니다.
- `nova_carter/`는 코드가 하나뿐이라 기능 디렉토리 없이 바로 아래에 둡니다. 로봇 USD는 Isaac Sim 내장 에셋을 쓰므로 `assets/`, `usd/`는 비어 있습니다.

### `src/<패키지 이름>` 안의 구성

ROS 2 패키지 표준 구조를 따릅니다. 저장소 루트가 colcon 워크스페이스이므로 루트에서 `colcon build`를 실행합니다.

| 패키지 종류 | 구성 |
| --- | --- |
| 인터페이스 (`ament_cmake`) | `msg/`, `srv/`, `action/`, `CMakeLists.txt`, `package.xml` |
| 노드 (`ament_python`) | `<패키지 이름>/`(모듈), `launch/`, `config/`, `maps/`, `scripts/`, `test/`, `resource/`, `setup.py`, `setup.cfg`, `package.xml` |

메시지 · 서비스 · 액션 정의는 `nuclear_interfaces`에 모으고, 다른 패키지는 이를 의존성으로 씁니다.

## 디렉토리 사이의 연결

파일을 옮기거나 이름을 바꿀 때 함께 확인해야 하는 곳입니다.

- **USD 상대 참조**: USD끼리는 상대 경로로 참조합니다. `assets/`와 `usd/`의 상대 위치를 유지해야 하고, 옮기면 참조도 고쳐야 합니다.
- **경로 계산**: 코드는 `Path(__file__)` 기준으로 경로를 구합니다. 절대 경로를 쓰지 않습니다.
- **제염 로봇 → 공용 제염 기능**: `doosan_h2515/sim/drum_decon.sh`가 `scene/drum_decon/sim_runner.py`를 실행하고, 셀 설정(`doosan_h2515/drum_wash/config/*.yaml`)의 경로는 모두 `isaacsim/` 기준입니다(`scene/assets/drum_200l/`, `scene/usd/`, `doosan_h2515/usd/h2515/`). 세척 씬 `scene/usd/drum_decon_h2515_*.usda`는 로봇 USD를 `../../doosan_h2515/usd/h2515/H2515.usd`로 참조합니다.
- **로봇팔 · 지게차 · 컨베이어 → 공용 드럼 에셋**: `fanuc_m900ib700e/`, `forklift_b/`, `scene/facility/`는 모두 `scene/assets/drum_overpack_band/`의 v3 200L 드럼 · 320L 오버팩으로 일원화하여 사용합니다.
- **시설 씬 → 순찰 로봇**: `scene/facility/sim_runner.py`가 `nova_carter/carter_usd_setup.py`를 import합니다.
- **같은 설정 두 벌**: `facility_zones.yaml`, `drum_specs.yaml`은 `isaacsim/scene/facility/config/`와 `src/nuclear_fleet_nav/config/`에 같은 내용으로 있습니다. 한쪽을 고치면 다른 쪽도 고쳐야 하며, `src/nuclear_fleet_nav/test/test_patrol_safety.py`가 두 벌이 같은지 검사합니다.
- **`isaacsim` 이름 충돌**: `isaacsim/`과 `isaacsim/scene/`에는 `__init__.py`를 두지 않습니다. 두면 이 디렉토리가 Isaac Sim의 `isaacsim` 파이썬 패키지를 가립니다. 코드는 상위 디렉토리를 `sys.path`에 넣고 `facility.…`, `nova_carter.…`로 import합니다.
- **Isaac Sim과 ROS 2 분리**: `isaacsim/` 코드는 `src/`의 ROS 2 패키지를 import하지 않고, `src/` 패키지는 `isaacsim`, `omni`, `pxr`를 import하지 않습니다. 두 쪽은 ROS 2 토픽으로만 연결됩니다.

## Git에 올리지 않는 것

`.gitignore`에 들어 있습니다.

| 대상 | 경로 |
| --- | --- |
| ROS 2 빌드 결과와 로그 | `build/`, `install/`, `log/`, `logs/` |
| 실행 산출물 | `isaacsim/*/artifacts/` 안의 파일 (`.gitkeep` 제외) |
| NVIDIA 공식 에셋 캐시 | `isaacsim/scene/assets/*/nvidia_*/`. `scene/facility/cache_facility_assets.py`(시설), `scene/flange_closure/cache_assets.py`(Factory M16 볼트 · 너트, RealSense D455)로 다시 받습니다 |
| 시설 씬을 내보낸 USD | `isaacsim/scene/facility/*.usd` |
| 파이썬 캐시, 가상환경 | `__pycache__/`, `.pytest_cache/`, `.venv/` |

## 실행

실행 명령은 각 디렉토리의 README에 있습니다. Isaac Sim 스크립트는 `~/isaacsim/python.sh`로 실행하고, 저장소 루트를 기준으로 경로를 적습니다.

```bash
# 시설 씬 (ROS 2 없이)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2

# ROS 2 패키지 빌드와 순찰 실행
colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_sim_time:=true use_mock_nav:=false
```

## 출처

| 대상 | 가져온 곳 |
| --- | --- |
| `isaacsim/scene`의 용기 에셋, 배치 씬, `tools/`, 방사선 필드 | `wonjun` 브랜치의 `isaac_sim/` |
| `isaacsim/fanuc_m900ib700e` | `songhs-arm` 브랜치의 `Newton_physics/` |
| `scene/assets/drum_overpack_band` | 팀원이 제원서를 바탕으로 만든 에셋. 폴더 안 README 참고 |
| FANUC 로봇 USD | Isaac Sim 6.0 공식 에셋 사본 (CC BY 4.0, `usd/m900ib700e/LICENSE`) |
| 시설 씬의 NVIDIA 에셋 | [NVIDIA_FACILITY_ASSETS.md](isaacsim/scene/facility/NVIDIA_FACILITY_ASSETS.md) |
| `isaacsim/scene/assets/overpack_320l_flange`, `scene/flange_closure`, `isaacsim/doosan_p3020` | `wonjun` 브랜치의 `isaac_sim/` |
| Doosan P3020 URDF · mesh | [doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2` 사본 (Apache-2.0, `isaacsim/doosan_p3020/assets/doosan_robot2/LICENSE`) |
| `isaacsim/scene/drum_decon`, `scene/assets/drum_200l`, 방사선 계측기 · 필드 노이즈, `isaacsim/doosan_h2515` | `wonjun` 브랜치의 `isaac_sim/` |
| Doosan H2515 URDF · mesh | [doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2` 사본 (Apache-2.0, `isaacsim/doosan_h2515/assets/doosan_robot2/LICENSE`) |
| Factory M16 볼트 · 너트, RealSense D455 | NVIDIA Isaac Sim 5.1 공식 에셋 (캐시, Git 제외) |

원본 브랜치에 있던 ROBOTIS K1 + HX5, Doosan M0609, 수업 예제, 실행 기록은 이 프로젝트에서 쓰지 않아 가져오지 않았습니다.
