# isaacsim

Isaac Sim에서 쓰는 에셋, USD, 시뮬레이션 코드입니다. `scene`은 공용 환경이고 나머지는 로봇 종류별 디렉토리입니다. 무엇을 어디에 두는지는 [최상위 README의 저장 규칙](../README.md#저장-규칙)을 따릅니다.

이 디렉토리와 `scene/`에는 `__init__.py`를 만들지 않습니다. 만들면 Isaac Sim의 `isaacsim` 파이썬 패키지를 가립니다.

## scene

공용 환경. 자세한 내용은 [scene/README.md](scene/README.md), 시설 씬은 [scene/facility/README.md](scene/facility/README.md).

```
scene/
├── facility/                     통합 시설 실행기, 공정 이벤트 기반 Cam1·Cam2·Cam3 검사
├── assets/                       개별 에셋, 폴더 하나가 에셋 하나
│   ├── drum_200l/                제염 시뮬레이션용 200L 드럼 (옆면 · 윗면이 서브셋 · UV · PBR 텍스처로 나뉨)
│   ├── drum_overpack_band/       v3 200L 밴드 드럼(중준위·저준위 Code128 바코드·런타임 파손) + 320L 오버팩 USD 에셋
│   ├── wood_pallet/              산업용 팔레트 목재 PBR 텍스처
│   ├── overpack_320l_flange/     플랜지 볼트 체결형 320L 오버팩: 본체 · 뚜껑 · M16 볼트 · 조립 USD (tools/ 가 생성)
│   └── {props,robots,materials,sensors}/nvidia_*/   NVIDIA 공식 에셋 캐시 (Git 제외, 받아서 생성)
├── usd/
│   ├── drum_decon_h2515_*.usda   드럼 세척 스테이션 씬 (drum_decon/ 이 실행할 때마다 다시 씀)
│   └── textures/                 시설 벽체·차폐벽·바닥·스테인리스 공용 PBR 텍스처
├── tools/                        USD 소프트웨어 PBR 미리보기 렌더러 (render_preview.py),
│                                 플랜지 오버팩 생성기 (build_flange_bolt_overpack.py 와 container_parts · usdkit · cylasset · texgen)
├── drum_decon/                   200L 드럼 표면 오염 · 분사 세척: 오염 모델, 분사 커버리지, 세척 스테이션 씬, 세척 플래너(Lula),
│                                 실행 루프(sim_runner.py), config/, tests/
├── flange_closure/               플랜지 오버팩의 충돌 그룹, NVIDIA Factory · RealSense 캐시 스크립트, tests/
├── facility/                     36 m × 20 m 시설 씬 빌더와 실행기
│   ├── config/                   구역 · 드럼 규격 yaml (src/nuclear_fleet_nav/config 와 같은 내용)
│   ├── facility_builder.py 외    빌더, 자동문, 컨베이어, 팔레트, 평면도 렌더
│   ├── sim_runner.py             Isaac Sim 실행 진입점
│   └── test_facility.py          단위 테스트
├── launch/radiation.sh           방사선 필드 데모 실행
├── scripts/radiation_demo.py     방사선 필드와 계측기 프로브를 Isaac Sim에 그리는 코드
├── config/                       radiation.yaml, isaac.env
├── runtime/                      방사선 세기 계산 모델, 필드 노이즈, GM 계수관 계측기 모델
├── tests/                        방사선 모델 · 계측기 단위 테스트
├── artifacts/                    실행 산출물 (Git 제외)
├── RADIATION_DEMO.md             방사선 데모 조작법
└── requirements.txt              tools/ 실행용 파이썬 패키지
```

## nova_carter

순찰 로봇. [nova_carter/README.md](nova_carter/README.md).

```
nova_carter/
├── carter_usd_setup.py           센서 끄기, ROS 2 네임스페이스, 스냅샷 카메라 설정
├── assets/                       비어 있음 (.gitkeep)
└── usd/                          비어 있음 (.gitkeep)
```

로봇 USD는 Isaac Sim 내장 `Nova_Carter_ROS.usd`를 실행 중에 불러옵니다. ROS 2 쪽 순찰 및 MCR 비상 원격제어 오버라이드 코드는 `src/nuclear_fleet_nav`에 있습니다.

## forklift_b

자율 무인 지게차 (ABB Flexley Stack AMR F702). [forklift_b/README.md](forklift_b/README.md).

```
forklift_b/
├── forklift_rig.py               무센서 자율 지게차 컨트롤러 및 무진동 1.36 m 슬랫형 물리 팔레트 빌더
├── forklift_safety.py            ISO 3691-4 안전 감독기, 3단계 바퀴 제염, 무센서 자율 경로 플래너
├── test_forklift_b.py            CPU 단위 테스트
├── assets/                       비어 있음 (.gitkeep)
└── usd/                          비어 있음 (.gitkeep)
```

로봇 USD는 Isaac Sim 내장 `forklift_b.usd`를 불러옵니다. 중량 방사성 드럼 전도 방지를 위해 수동 원격제어(Teleop)는 두지 않고 무센서 자율 미션(`/forklift_b/mission_cmd`)으로만 운용합니다.

## fanuc_m900ib700e

로봇팔과 200L 드럼용 그리퍼 (`ARM #1`, `ARM #2`). [fanuc_m900ib700e/README.md](fanuc_m900ib700e/README.md).

```
fanuc_m900ib700e/
├── facility_arm_controller.py    양팔 고공 무충돌 기구학 플래너, 그리퍼 색상 동기화, 안전 실행기
├── test_facility_arms.py         시설 배치 기준 양팔 리치 · 무충돌 · 인터록 단위 테스트
├── assets/
│   ├── radial_gripper/           그리퍼 URDF와 설계 사양 JSON (gripper/ 가 생성)
│   └── kinematics/               로봇 USD에서 뽑은 관절 사슬 JSON (motion/ 이 생성)
├── usd/
│   ├── m900ib700e/               로봇 USD + configuration/ + LICENSE
│   └── radial_gripper/           그리퍼 USD + configuration/
├── gripper/                      그리퍼 생성기, 가반하중 검사, tests/
├── motion/                       CPU 기구학, 관절 사슬 추출, tests/
├── sim/                          Isaac Sim 시험 스크립트 (test_gripper_g*.py 는 pytest가 아님)
└── artifacts/                    시험 로그 (Git 제외)
```

드럼과 오버팩은 `scene/assets/drum_overpack_band/`를 씁니다.

## doosan_p3020

플랜지 볼트 체결형 320L 오버팩의 M16 볼트 8개를 조이는 로봇팔 (Doosan P3020 + 볼트 러너 + 손목 RealSense D455). [doosan_p3020/README.md](doosan_p3020/README.md).

```
doosan_p3020/
├── assets/
│   ├── doosan_robot2/                  Doosan 공식 dsr_description2 의 P3020 URDF · xacro · mesh + LICENSE (수정 없는 사본)
│   ├── p3020_bolt_runner_description/  공구를 붙인 URDF · xacro · mesh · JSON (bolt_runner/ 가 생성)
│   └── COLCON_IGNORE                   루트 colcon build 에서 위 두 패키지를 제외
├── usd/p3020_bolt_runner/              로봇 + 공구 + D455 USD + configuration/
├── bolt_runner/                        공구 생성기, URDF → USD 임포트, URDF 기구학 · 중력 보상, tests/
├── sim/                                Isaac Sim 검증 (체결 · 인발 · 풀기, 손목 카메라), flange_bolt.sh
└── artifacts/                          검증 결과 (Git 제외)
```

오버팩은 `scene/assets/overpack_320l_flange/`를 씁니다. 시설 씬에는 아직 연결하지 않았습니다.

## doosan_h2515

돌리지 않는 200L 드럼을 분사 노즐로 씻는 제염 로봇팔 (Doosan H2515 + 랜스 노즐, 천장 부스 셀과 받침대 셀). [doosan_h2515/README.md](doosan_h2515/README.md).

```
doosan_h2515/
├── assets/
│   ├── doosan_robot2/                  Doosan 공식 dsr_description2 의 H2515 URDF · xacro · mesh + LICENSE (수정 없는 사본)
│   └── COLCON_IGNORE                   루트 colcon build 에서 위 패키지를 제외
├── usd/h2515/                          로봇 USD + configuration/ + H2515.json (drum_wash/import_h2515.py 가 생성)
├── drum_wash/                          공식 파일 캐시, URDF → USD 임포트, 도달 범위 비교(wash_workspace.py), 셀 설정 config/, tests/
├── sim/drum_decon.sh                   실행기 (세척 실행은 scene/drum_decon/sim_runner.py)
└── artifacts/                          도달 범위 비교 결과 (Git 제외)
```

오염 모델과 세척 플래너는 `scene/drum_decon/`, 드럼은 `scene/assets/drum_200l/`를 씁니다. 시설 씬에는 아직 연결하지 않았습니다.

## kawasaki_rs080n

오버팩 뚜껑 픽업 · 안착 · 모듈형 체결 로봇팔 (`ARM #3`, Kawasaki RS080N). [kawasaki_rs080n/README.md](kawasaki_rs080n/README.md).

```
kawasaki_rs080n/
├── kawasaki_lid_controller.py    RS080N 6축 기구학, ARM #2↔#3 교대 구역 인터록, 뚜껑 픽업·안착·모듈형 체결 제어기
├── test_kawasaki_rs080n.py       기구학 · 하중 · 순차 핸드셰이크 단위 테스트
├── assets/kinematics/            공식 NVIDIA USD에서 추출한 6축 관절 사슬 JSON
└── usd/                          비어 있음 (.gitkeep, Isaac Sim 공식 에셋 참조)
```
