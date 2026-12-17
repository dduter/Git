# conveyor_diverter

반입 컨베이어를 물리로 움직이는 라인입니다. Isaac Sim 에서 USD 를 열고 **재생을 누르면 드럼이 하나씩 벨트에 올라와** 게이트에서 판정을 받고, **분기점 두 곳**에서 갈라집니다: 첫 분기점(diverter 1)은 핫셀 우회 터널, 둘째 분기점(diverter 2)은 제염 부스 쪽이고, 어느 쪽도 아니면 본선 끝(로봇 픽업 지점)까지 갑니다.

| 게이트 판정 | 가는 곳 |
| --- | --- |
| 파손 | 첫 분기 (우회 터널) |
| 파손은 아니고 겉면 오염 | 둘째 분기 (제염) |
| 파손도 오염도 아니고 선량 계측값이 한도 초과 | 첫 분기 (우회 터널) |
| 그 밖 | 본선 직진 |

`intake_line.sh` 는 둘째 분기(제염)로 빠진 드럼을 지우지 않고 제염 부스 세척대로 보내, 씻고(오염은 코드에서 지움) 선량을 다시 재서 2.0 mSv/h 이상이면 우회 터널(재포장, ARM #2), 미만이면 본선(ARM #1 팔레트)으로 돌려보냅니다 (아래 "제염 루프").

- **벨트**: 본선(투입 위치 → 로봇 픽업 지점)과 두 분기 벨트(우회 터널, 제염 부스 입구까지)에 표면 속도를 가진 충돌체를 깔아, 동적 강체 드럼이 0.32 m/s (`facility_zones.yaml` 의 `conveyors.speed_mps`) 로 실려 갑니다. 벨트 그림은 움직이지 않습니다.
- **끝 구간 정지**: 본선은 둘째 분기점 뒤(x = 5.80)에서 벨트가 나뉘어, 거기서 픽업 지점까지는 따로 도는 끝 구간 벨트입니다. 끝에 광전 센서가 하나 더 있어, 드럼이 가리면 끝 구간 벨트만 서서 **드럼이 픽업 지점(12.80)에 멈춰 기다립니다.** 드럼을 집어 가면 다시 돕니다 (아래 "끝 구간 정지").
- **광전 센서**: 분기점마다 3 개씩 (입구, 본선 출구, 분기 출구). 투광기에서 쏜 빔이 드럼에 가려지는 동안을 읽어 "드럼이 지났다"를 판정합니다. 첫 분기점의 장치는 `/World/Facility/Conveyors/IntakeLine` 아래, 둘째 분기점의 장치는 그 아래의 `Decon` 에 있습니다.
- **스윙 암**: 분기점마다 하나씩. 분기 입구의 하류 쪽 모서리를 축으로 도는 암입니다. 닫히면 분기 입구를 막는 레일이 되고, 열리면 본선을 비스듬히 막아 드럼이 암을 따라 미끄러져 분기 벨트로 들어갑니다.
- **드럼 투입**: 파손 여부 · 종류, 겉면 오염(얼룩), 중준위 / 저준위, 방사선 계측값(이상치 포함)을 확률과 시드로 뽑습니다 (`intake_inspection/drum_mix.py`). 오염 드럼은 몸체에 얼룩이 그려져 나옵니다 (`intake_inspection/contamination.py`).

시설 실행기(`facility/sim_runner.py`)와는 별개입니다. 내보낸 시설 USD 위에 얹은 USD 로 돌며 `facility/` 의 파일은 바꾸지 않았습니다. 시설 실행기의 드럼은 여전히 정해진 길을 따라 옮겨지는 kinematic 물체입니다.

## 물리 스텝 비교

반입 라인의 물리 스텝 기본값은 60 Hz (기존 120 Hz, dt 1/60초)입니다. `intake_line.sh`는 재생 전에 세션 레이어에 적용하므로 기존 USD를 재생성할 필요가 없습니다. 실행 중인 Isaac Sim은 종료하고 다시 실행합니다. 렌더 주기와 ROS 발행 주기는 그대로입니다.

```bash
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros
# 기존 120 Hz로 되돌려 비교 (생성된 USD를 직접 수정하지 않음)
INTAKE_PHYSICS_HZ=120 bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros
```

기본값은 `build_intake_line.py`의 `PHYSICS_HZ`이며 `INTAKE_PHYSICS_HZ`로 실행별 변경합니다. 실행 로그의 `[intake] 물리 스텝:`에서 적용값을 확인합니다. 60 Hz에서 드럼 접촉·그리퍼 집기·팔레트 안정성은 실제 시뮬레이션으로 비교해야 합니다.

## 구성

```
conveyor_diverter/
├── config/diverter.yaml        물리 구간, 레일, 마찰, 암, 빔 위치 (diverter = 첫 분기, decon_diverter = 둘째 분기)
├── config/repack.yaml          재포장 라인: 우회 터널 굽이 · 받침(tunnel), ARM #2 · 오버팩 팔레트 레인(cell),
│                               ARM #2 위치 측정 커튼(locator)
├── config/seal.yaml            덮개 · 볼트 체결: ARM #3 자리 · 쉬는 자세, 체결 정지 지점, 덮개 받침, 볼트 러너 속도 · 토크 · 정지 판정
├── config/repack_camera.yaml   재포장 공간 상단 RGB-D 카메라: 자리 · 광학계, 찍는 조건, 추정 허용치, 넣기 보정 한도
├── config/forklift.yaml        팔레트 교체: Forklift C USD · 주행 (nav, 적재 자리 후진 load_dock_exit_m) · 포크 다루기 (handling), 강철 팔레트 치수, ARM #1 빈 팔레트 옮기기 (v2 갈고리)
├── config/decon.yaml           제염 루프: 감속 · 붙잡는 틈, 합류 자리 확인 거리, 셔터, 씻는 · 재는 시간, 다시 잰 선량 비율
├── config/ros_bridge.yaml      ROS 2 발행 (기본 켬): /clock, 로봇 관절 상태 토픽, 검사 카메라의 네임스페이스 · 보낼 영상 · 주기
├── config/ros_control.yaml     ROS 2 제어 (--control): 토픽 네임스페이스, 명령이 끊겼다고 볼 시간 (본선 · 지게차), 투입 서비스 대기 시간
├── diverter.py                 설정 읽기, 형상 계산, 빔 통과 판정(BeamGate), 분기점 하나의 암 제어(DiverterController),
│                               두 분기점을 잇는 라인 제어(LineController) (Isaac Sim 없이 import)
├── diverter_usd.py             스테이지에 벨트 · 레일 · 암 · 광전 센서 만들기, 센서 읽기, 암 움직이기 (Isaac Sim 파이썬)
├── line_runtime.py             재생 중 동작: 드럼 투입, 게이트 판정, 센서 → 암, 벨트 끝에서 드럼 치우기
├── palletizer.py               본선 끝 팔레타이저: 픽업 지점의 드럼을 ARM #1 이 집어 등급별 팔레트에 쌓기 (자리 장부, 재생 중 구동)
├── palletizer_usd.py           ARM #1 (FANUC M-900iB/700E) + 갈고리 그리퍼, 팔레트 충돌체를 재생용 USD 에 얹기
├── entry_gate.py               지게차 출입 연동: 출입 요청 -> ARM #1 안전 자세 -> 진입 허가 (Isaac Sim 없이 씀)
├── forklift_cell.py            팔레트 교체: Forklift C 관절 구동 · 팔레트 묶음 옮기기 · 자동문 · 인터록, ARM #1 빈 팔레트 보충 요청 (주행 계산은 forklift_drive.py)
├── forklift_drive.py           Forklift C 주행 계산 (Isaac Sim · ROS 2 없이): 계획 격자 · 임무 단계 · Hybrid A* + MPC · 순찰 로봇 양보 (ForkliftDriver),
│                               ROS 2 로 맡길 때 Isaac Sim 쪽 (RemoteDriver) 과 노드 쪽 (DriveService)
├── forklift_node.py            Forklift C 주행 ROS 2 노드: forklift/state · mission 을 받아 forklift/cmd · events 로 (ROS 2 셸의 파이썬)
│                               (설정 읽기는 Isaac Sim 없이 import, ForkliftCell 은 재생 중에 palletizer 가 만듦)
├── forklift_cell_usd.py        Forklift C (forklift_c.usd) 와 적재 자리 · 공급 컨베이어 끝의 강철 팔레트를 재생용 USD 에 얹기
├── steel_pallet_v2.py          v2 갈고리 진입구가 있는 강철 팔레트 형상 · 충돌체 (충돌 없는 모형은 상판 Mesh 1 개)
├── pickup_guide.py             벨트 끝 픽업 가이드: 깔때기 레일 · 평행 레일 · 멈춤판 (ARM #1 픽업 지점, ARM #2 받침, Isaac Sim 없이 import)
├── decon_loop.py               제염 루프 형상 (벨트 · 정사각 모듈 · 셔터), 본선 · 터널의 합류 자리, 다시 재기, 제어기 (Isaac Sim 없이 import)
├── decon_loop_usd.py           제염 루프 벨트 · 모듈 · 레일 충돌체, 부스 안 벨트 · 불합격 벨트 그림 · 불합격 통로 개구부 · 셔터, 벨트 · 모듈 · 셔터 쓰기
├── decon_runtime.py            재생 중 동작: 세척대에서 씻기 · 오염 지우기 · 선량 다시 재기, 본선 · 터널로 합류 (DeconCell)
├── bypass_tunnel.py            우회 터널 굽이 · 받침 형상과 벨트 · 셔터 제어 (Isaac Sim 없이 import)
├── bypass_tunnel_usd.py        굽이 모듈(회전 표면) · 터널 벨트 · 레일을 재생용 USD 에 얹기, 벨트 · 셔터 쓰기
├── overpack_cell.py            오버팩 팔레트 레인 형상과 레인 벨트 · 이송대 · 출구 문 제어 (Isaac Sim 없이 import)
├── overpack_cell_usd.py        ARM #2, 레인 벨트 · 안내 레일, 오버팩 팔레트 원형(class prim)을 재생용 USD 에 얹기
├── drum_locator.py             ARM #2 위치 측정: 커튼 배치, 원 맞춤 · 검증 (Isaac Sim 없이 import)
├── drum_locator_usd.py         위치 측정 커튼(광선 하나짜리 Lightbeam Sensor 줄)을 재생용 USD 에 얹기, 재생 중에 읽기
├── repack_runtime.py           재생 중 동작: 터널(RepackCell), ARM #2 · 오버팩 팔레트(OverpackCell)
├── overpack_kind.py            오버팩 종류 (밴드형 · 플랜지 볼트 체결형)의 치수. 재생용 USD 에 적힌 종류를 따름 (Isaac Sim 없이 import)
├── lid_seal.py                 덮개 · 볼트 체결 설정, 높이 계산, 볼트 러너의 토크 감지 정지 (Isaac Sim 없이 import)
├── lid_seal_usd.py             플랜지 오버팩 · 덮개 · 볼트 원형과 나사 관절, 덮개 받침 충돌체, ARM #3 (P3020 + 볼트 러너)를 재생용 USD 에 얹기 (CPU PhysX)
├── lid_seal_runtime.py         재생 중 동작: 덮개를 받침에 올림 → ARM #2 가 덮음 → 체결 정지 지점에서 ARM #3 이 볼트 8 개를 조임 (LidSealer)
├── repack_camera.py            상단 RGB-D 카메라의 추정: 깊이 → 점, 드럼 윗 테두리 · 상한 구간 · 발자국, 오버팩 입구, 공구 회전각 · 넣는 자리
│                               (numpy 만 씀, Isaac Sim 없이 import)
├── repack_camera_usd.py        상단 카메라 prim 을 재생용 USD 에 얹기, 재생 중에 필요할 때만 찍어 추정하기 (RepackCamera,
│                               INTAKE_CAPTURE_VIEWS=shared 면 켜 둔 렌더 제품을 함께 씀: facility/capture_views.py)
├── perf_probe.py               화면 프레임 속도와 프레임 안의 물리 · 렌더 시간을 하는 일별로 재기 (요약의 seal.fps)
├── physx_output.py             PhysX 결과를 Fabric 에만 쓰기 (INTAKE_PHYSX_FABRIC), 되쓰지 않는 강체 값을 USD 로 바꿀 때 set_changed
├── plan_worker.py              ARM #1 · ARM #2 궤적 계획을 메인 스레드 밖에서: ROS 2 경로 계획 노드에 맡기고 (ROS 2 제어),
│                               없으면 Isaac Sim 이 띄운 계산 프로세스, 그것도 안 되면 메인 스레드 (Isaac Sim 없이 import)
├── plan_codec.py               계획 요청 · 결과 (ArmTrajectoryPlan) 의 JSON (Isaac Sim <-> 경로 계획 노드, numpy 만 씀)
├── plan_node.py                경로 계획 ROS 2 노드: plan/request 를 받아 계획기 (facility_arm_controller) 로 계산해 plan/result 로
│                               (Isaac Sim 의 파이썬 + Lula IK, 또는 --ik numeric. 다른 PC 에서 돌려도 됨)
├── plan_node.sh                plan_node.py 를 Isaac Sim 의 파이썬 · jazzy rclpy 로 띄우는 실행 스크립트 (--ros-domain, --ik)
├── lula_ik.py                  ARM #1 · ARM #2 IK 를 Isaac Sim 의 Lula (compute_ik_ccd) 로: 관절 사슬 JSON 으로 URDF 를 메모리에서 만들고
│                               kinematics.ik_down 자리에 끼움 (경로 계획 노드 프로세스 안에서만)
├── background.py               함수 하나를 스레드에서 (볼트 머리 검출을 프레임 밖에서)
├── hole_detect_check.py        암나사 구멍 · 볼트 머리 허프 검출 확인: 본체와 쌓은 덮개만 놓고 찍어 그림으로 남김 (Isaac Sim, 렌더만)
├── docs/                       설명 페이지 (HTML + 이미지): 동작 원리, ROS 2 구성 그래프, 허프 검출 확인. docs/README.md
├── feed_buffer.py              투입 버퍼: 본선 벨트를 뒤로 간이로 늘리고 드럼을 20 개씩 미리 만들어 줄 세움 (config/feed_buffer.yaml)
├── rigid_park.py               재생 중에 강체를 지우지 않고 바닥 아래로 치워 두기 (stow), 자리 잡은 강체를 kinematic 으로 굳히기 (freeze)
├── ros_bridge.py               ROS 2 발행: 로봇마다 관절 상태, 검사가 찍은 사진(컬러 · 깊이 · 카메라 정보, 장면마다 한 장), /clock
│                               (설정 · 고르기는 Isaac Sim 없이 import, RosBridge 는 재생 중에 line_runtime 이 만듦)
├── ros_control.py              ROS 2 제어 연결: 빔 값 · 드럼 일 · 영상 경로 · 로봇 결과를 보내고 ROS 2 노드(ros2_ws/src/nuclear_intake)의
│                               벨트 · 분기 암 · 터널 · 레인 명령, 경로 판정, 투입 요청, 로봇 작업을 받음
│                               (INTAKE_CONTROL. 설정 · 읽기는 Isaac Sim 없이 import)
├── pickup_camera.py            Cam2 픽업 확인 카메라: 픽업 지점 위에서 아래를 보는 깊이 카메라 (세션 레이어, 요청받을 때만 찍음)
├── monitor_taps.py            검사 모니터의 적재 · 재포장 탭: ARM #1 · Forklift C · ARM #2 · ARM #3 의 기록과 상단 · 손목 카메라 추정을 드럼별 판단 근거 · 사진으로 보냄 (읽기만 함)
├── pallet_camera.py           모니터용 팔레트 위 카메라: Load A · B 위에서 드럼을 놓은 뒤 한 장 (세션 레이어, 찍을 때만 렌더)
├── intake_line_behavior.py     USD 에 붙는 재생 스크립트 (omni.kit.scripting). line_runtime 을 부름
├── build_intake_line.py        재생용 USD 를 만들고, (선택) 창 없이 재생해 확인
├── intake_line.sh              실행 스크립트: 검사 서버(모델용 venv, --control local 일 때) + 검사 모니터(브라우저) + Isaac Sim 을 함께 띄움 (--control ros 면 검사 서버 없이 영상을 토픽으로)
│                               (재포장 · 덮개 · 볼트 체결 · 팔레트 교체 · 제염 루프 · 순찰 Nova Carter, 가벼운 검사 카메라 설정, ROS 2 발행이 기본)
├── open_intake_line.py         Isaac Sim 안에서 USD 를 열고 (선택) 재생 · 종료하는 스크립트 (intake_line.sh 가 부름)
├── intake_line_report.py       intake_line.sh --drums N 의 결과 요약
└── tests/                      형상 · 판정 · 제어 단위 테스트 (Isaac Sim 없이 실행)
```

위치 · 방향 · 벨트 높이 · 폭 · 속도는 `facility/config/facility_zones.yaml` 에서 읽습니다.

## 재생 버튼으로 돌리기

내보낸 시설 USD(`scene/facility/facility.usd`)가 먼저 있어야 합니다.

```bash
# 1. USD 만들기 (scene/facility/facility_intake_line.usd, Git 제외. intake_line.sh 가 만드는 것과 같은 전체 라인)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/conveyor_diverter/build_intake_line.py --repack --seal --forklift --decon

# 2. Isaac Sim 에서 열기 (저장소 루트에서)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH ~/isaacsim/isaac-sim.sh \
  --/app/scripting/ignoreWarningDialog=true \
  --exec "open_stage.py $PWD/isaacsim/scene/facility/facility_intake_line.usd"
```

3. 재생(Play)을 누릅니다. 0.5 초 뒤 첫 드럼이 반입 터널 안의 투입 위치에 올라오고 24 초마다 하나씩 이어집니다 (2026-12-17 에 12 → 24 초).
4. 멈춤(Stop)을 누르면 올린 드럼이 모두 치워지고 암이 닫힙니다. 다시 재생하면 같은 시드라 같은 드럼이 처음부터 나옵니다.

- 이미 떠 있는 Isaac Sim 에서 File > Open 으로 열어도 됩니다. 이때 "스크립트를 실행할까요" 확인 창이 뜨면 허용해야 드럼이 나옵니다 (`--/app/scripting/ignoreWarningDialog=true` 는 그 창을 건너뜁니다).
- 드럼마다 투입 · 게이트 판정 · 도착이 터미널에 `[intake]` 로 찍힙니다 (기록 파일 `isaac_sim.log` 에도 남음). Isaac Sim 창 아래 알림으로는 띄우지 않습니다: 띄우려면 `--ui-log` (`INTAKE_UI_LOG=on`). 드럼 prim 에는 `drum:grade`, `drum:dose_measured_msvh`, `drum:route`, `drum:damage_kind`, `drum:contaminated` 가 적힙니다.
- 뷰포트 카메라 목록에 `IntakeLine/Views/Line`, `Views/Junction`, `Views/Junctions`(두 분기점) 와 D455 두 대의 컬러 카메라가 있습니다.
- 드럼 구성은 `intake_inspection/config/drum_mix.yaml` (시드, 투입 간격, 파손 · 오염 · 등급 · 선량 이상치 확률)을 고치면 다음 재생부터 적용됩니다. USD 를 다시 만들 필요는 없습니다.
- `conveyor_diverter/config/diverter.yaml` 이나 카메라 설정을 바꿨으면 1 번으로 USD 를 다시 만듭니다. 직접 만든 뒤 `intake_line.sh` 로 돌릴 때는 `--rebuild` 를 한 번 줍니다 (`intake_line.sh` 는 자기가 만든 인자만 기억함).
- 검사 카메라 설정(아래 "검사 카메라 설정")은 `intake_line.sh` 가 환경 변수로 줍니다. 직접 열 때도 같은 값을 주어야 모델 기준과 같은 영상이 나옵니다.
- 재생 스크립트는 `omni.kit.scripting` 확장이 부릅니다. `isaac-sim.sh` (전체 앱)에는 켜져 있습니다.

### 한 드럼이 지나는 순서

| 위치 | 일어나는 일 |
| --- | --- |
| 투입 위치 (-1.20, 24.00) | `drum_mix` 가 뽑은 드럼을 올림: 라벨(중준위 / 저준위) + 일련번호, 무게, 파손이면 그 형상, 오염이면 몸체의 얼룩 |
| 판정 지점 (2.05, `scanner_xy`. 게이트 구조물은 0.30 m 하류인 2.35 에 서 있음) | 선량 계측값, 외형, 오염으로 경로를 정함: **파손 → 우회**, **파손은 아니고 오염 → 제염**, **둘 다 아니고 2.0 mSv/h 초과 → 우회**, 그 밖은 직진 |
| 첫 분기점의 `entry` 빔 (2.40) | 가려지면 우회할 드럼일 때만 첫 암을 엶 |
| 첫 분기점 (3.35) | 암이 열려 있으면 암을 따라 남쪽 우회 벨트로, 닫혀 있으면 직진 |
| 첫 분기점의 `main_exit` 빔 (4.05) | 가려지면 (= 본선으로 계속 가는 드럼) 그 드럼의 경로를 둘째 분기점에 넘김. 풀리면 첫 암을 닫음 |
| 둘째 분기점의 `entry` 빔 (4.25) | 가려지면 제염으로 갈 드럼일 때만 둘째 암을 엶 |
| 둘째 분기점 (5.10) | 암이 열려 있으면 남쪽 제염 벨트로, 닫혀 있으면 직진 |
| 둘째 분기점의 `main_exit` 빔 (5.80) | 여기서부터 끝 구간 벨트. 끝 구간이 서 있을 때 이 빔이 가려지면 본선 벨트도 섬 |
| 끝 빔 `end` (12.97) | 가려지면 끝 구간 벨트를 0.3 초에 걸쳐 세움 → 드럼 중심이 픽업 지점 (12.80) 에 멈춤 |
| 픽업 지점 (12.80) | 멈춰서 기다림. ARM #1 이 집어 올리면 끝 빔이 풀리고 0.5 초 뒤 끝 구간 벨트가 다시 돎. 드럼은 등급의 팔레트(저준위 Load A, 중준위 Load B)에 놓임. `--no-arm` 이면 4 초 뒤에 대역이 치움 |
| 우회 터널 첫 굽이 (3.35, 4.44) / 제염 부스 입구 셔터 앞 (5.10, 9.64) | 다음 공정으로 넘긴 것으로 치고 드럼을 치움 |

- 오염 드럼이 선량 한도도 넘으면 제염 쪽으로 갑니다 (오염이 선량보다 먼저). `facility/conveyor_router.py` 는 이 경우 우회로 보내므로 그 규칙과 다릅니다. 오염이 없는 드럼의 판정은 그 규칙의 첫 분기와 같습니다.
- 검사 서버 없이 열면 파손 · 오염은 드럼을 뽑을 때 정한 값을 그대로 씁니다. 서버가 떠 있으면 카메라 모델의 판정을 씁니다 (아래).

## 모델을 연동해 돌리기 (intake_line.sh)

기본 구성은 **외형 · 겉면 오염 = AnomalyDINO, 종류 · 일련번호 = OpenCV 라벨 판독기**입니다. 옵션 없이 실행하면 이 구성으로 돕니다.

```bash
bash isaacsim/scene/conveyor_diverter/intake_line.sh                         # 창이 뜨면 재생
bash isaacsim/scene/conveyor_diverter/intake_line.sh --calibrate-only        # 모델 기준만 다시 만들고 끝 (드럼 120 개, 약 30 분)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --headless --drums 20   # 창 없이 20 개 돌리고 결과 요약
bash isaacsim/scene/conveyor_diverter/intake_line.sh --no-models             # 모델 없이
bash isaacsim/scene/conveyor_diverter/intake_line.sh --model subspacead      # 다른 모델로 (anomalydino | subspacead | cfm, 기본 anomalydino)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --no-monitor            # 검사 모니터(브라우저 화면) 없이
```

`--model` 로 고른 모델이 색 영상과 형상 채널(깊이 그림)을 모두 봅니다. 그 모델의 기준이 아직 없으면 모아 둔 영상으로 먼저 만들고(몇 분) 시작합니다. 영상을 다시 모으지는 않습니다. 쉼표로 여러 개를 주면 모두 돌려 `inspection.yaml` 의 `vote` 규칙으로 합칩니다 (`--models` 도 같은 옵션).

스크립트가 차례로 하는 일: 시설 USD · 재생용 USD 가 없거나 낡았으면 만들기 (시설 USD 는 `facility_builder.py` · `layout_spec.py` · `facility_zones.yaml` 이 더 새것이면 다시 내보냄) → 모델용 venv 확인(`intake_inspection/models.sh`) → 모델 기준이 없으면 만들기 → 검사 서버 띄우기 → 검사 모니터 띄우기(브라우저를 엶) → Isaac Sim 띄우기. 창을 닫으면 검사 서버와 모니터도 끝납니다. 옵션은 `--help` 로 볼 수 있습니다 (`--play`, `--models`, `--seed`, `--port`, `--monitor-port`, `--no-browser`, `--rebuild`, `--verbose`, `--calibrate`, `--calibrate-only`).

재생용 USD 는 `facility/facility_intake_line.usd`, 기록은 `artifacts/conveyor_diverter/` 입니다. 기능을 빼고 돌려 보려면 `INTAKE_REPACK` · `INTAKE_SEAL` · `INTAKE_FORKLIFT` · `INTAKE_DECON` 을 `off` 로 줍니다 (`INTAKE_SEAL` · `INTAKE_DECON` 은 `INTAKE_REPACK` 이 필요). 인자가 바뀌면 재생용 USD 를 다시 만듭니다 (`artifacts/conveyor_diverter/build_intake_line.args`).

- 서버가 떠 있으면 외형과 겉면 오염은 드럼에 정해 둔 값 대신 **D455 영상(색 + 깊이)을 본 이상 탐지 모델의 결과**로, 라벨은 OpenCV 판독기로 판정합니다. 자세한 내용은 [../intake_inspection/README.md](../intake_inspection/README.md) 의 "검사 연동".
- 서버 없이 USD 만 열면(위의 "재생 버튼으로 돌리기") 드럼에 정해 둔 파손 · 오염 값으로 돕니다.
- 검사 모니터는 http://127.0.0.1:47615 에 뜹니다 ([../monitoring/README.md](../monitoring/README.md)). ROS 2 제어(`--control ros` 등)에서는 여기서 띄우지 않고 ROS 2 쪽 launch (웹 브리지 launch, `monitor_web`) 가 띄웁니다 (아래 "ROS 2 제어"). 포트가 이미 떠 있는 모니터의 것이면 새로 띄우지 않고 그것을 씁니다. 라인이 드럼마다 촬영 영상, 이상 맵, 읽은 라벨과 그것으로 다시 만든 라벨, 게이트 판정을 보내고, 실시간 D455 영상도 보냅니다 (`--no-models` 면 투입 · 판정 · 나감만). 화면은 분류 · 적재 · 재포장 탭으로 나뉘고, 적재 · 재포장 단계의 판단 근거와 사진도 보냅니다 (`monitor_taps.py`). Isaac Sim 이 끝나면 모니터도 꺼지므로, 지난 실행은 `monitoring/monitor_server.py --replay` 로 다시 봅니다.
- 화면에는 `[intake]` 줄만 보이고 전체 기록은 `scene/artifacts/conveyor_diverter/` 의 `isaac_sim.log`, `inspection_server.log`, `monitor_server.log` 에 남습니다.
- 프레임 수 (검사 구간만의 라인, 2026-12-14): D455 두 대(Cam1 1920 × 1080 · 입구 1280 × 800)를 매 프레임 렌더링하면 약 48 프레임/초였습니다 (카메라 없이는 60 Hz 상한, 상한을 풀면 170). 프레임 시간의 약 3/4 이 D455 렌더링이고 물리는 1 ms 미만입니다. 그래서 아래 "검사 카메라 설정" 으로 줄였습니다.

### 검사 카메라 설정

`intake_line.sh` 가 아래 환경 변수를 기본값으로 줍니다 (셸에 값이 있으면 그 값). 모델 기준도 이 값으로 모은 것이라, 바꾸면 `--rebuild --calibrate-only` 로 기준을 다시 만듭니다.

| 환경 변수 | `intake_line.sh` 값 | 읽는 곳 | 없을 때 |
| --- | --- | --- | --- |
| `INTAKE_CAPTURE_VIEWS` | `shared` | `facility/capture_views.py` (`intake_line.sh` 가 아래 두 값의 기본도 이것으로 정함) | `toggle`: 찍을 때만 렌더 제품을 켜고 끔 (아래 "찍을 때만 쓰는 카메라") |
| `INTAKE_CAPTURE_CANVAS` | `1280x800` (`intake_line.sh`, 환경 변수가 없으면 `off`) | `facility/capture_views.py` (`canvas`, `CanvasCrop`) | `off`: `shared` 에서 해상도마다 렌더 제품을 따로 켜 둠 (아래 "찍을 때만 쓰는 카메라") |
| `INTAKE_PATROL_TRIM` | `on` | `nova_carter/ros_graph_trim.py` (`prepare`, `open_intake_line.py` 가 재생 전에 부름) | `off`: 순찰 Carter 의 센서 · 관절 TF 를 프레임마다 `/nova_carter/tf` 로 내고 QoS 파이썬 노드 · IMU 5 개를 그대로 둠 |
| `INTAKE_POOL_STATIC` | `off` | `rigid_park.pool_static`, `line_runtime._prebuild` · `_unpool` | `on`: 미리 만든 드럼의 강체를 꺼낼 때까지 끔 (물리 튐이 늘어 기본 끔, 아래 "프레임 속도") |
| `INTAKE_CAMERA_GATING` | `off` (`INTAKE_CAPTURE_VIEWS=toggle` 이면 `on`) | `intake_inspection/live_inspection.py` (`LiveInspection.wanted_cameras`, `LiveCameras.tick`) | 검사 카메라를 매 프레임 렌더 |
| `INTAKE_CAMERA_LEAD_M` | (기본 0.10) | 같은 곳 | 찍을 때만 렌더할 때 촬영 위치보다 이만큼 앞에서 켬 |
| `INTAKE_CAMERA_WARMUP_FRAMES` | (기본 6) | 같은 곳 | 찍을 때만 렌더할 때 다시 켠 뒤 이 프레임 수만큼은 영상을 읽지 않음 |
| `INTAKE_CAMERA_HZ` | (끔) | `intake_inspection/live_inspection.py` (`LiveCameras.tick`) | 검사 카메라를 매 프레임 렌더 |
| `INTAKE_CAMERA_RESOLUTION` | `cam1=800x500` | `intake_inspection/gate_camera.py` | `gate_camera.yaml` · 시설 설정의 해상도 (Cam1 1920 × 1080) |
| `INTAKE_CAMERA_RENDER` | `cam1=1280x800` (`intake_line.sh`, `off` 이면 끔) | `intake_inspection/gate_camera.py` (`render_size`), `live_inspection.py`, `drum_vision.inspector.to_view_size` | 렌더 해상도 = `INTAKE_CAMERA_RESOLUTION`. 켜면 라벨은 렌더 해상도로 읽고, 외형은 판정 해상도로 줄여 (`drum_vision.inspector.shrink_view`: 색 `INTER_AREA`, 깊이 `INTER_NEAREST`) 판정합니다. 외형 기준선도 이렇게 줄인 영상으로 만들어야 합니다 (처음부터 800 × 500 으로 렌더해 만든 기준선은 형상 채널에서 정상 드럼을 오탐함). ROS 2 로는 렌더 해상도 영상과 그에 맞춘 `camera_info` 를 보냅니다 |
| `INTAKE_SENSOR_NOISE` | `off` | `intake_inspection/sensor_noise.py` | `gate_camera.yaml` 의 `sensor.noise` |
| `INTAKE_CAMERA_DEVICE` | `cuda` (`INTAKE_CAPTURE_VIEWS=toggle` 이면 `cpu`) | `intake_inspection/live_inspection.py` (`LiveCameras`) | `cpu`: 렌더한 프레임마다 카메라 영상(컬러 + 깊이)을 CPU 메모리로 복사 |
| `INTAKE_HEADLESS_UNCAPPED` | `on` | `intake_line.sh` | 창 없이 돌릴 때도 메인 루프 60 Hz 상한 |
| `INTAKE_CAPTURE_TIMING` | `render` | `intake_inspection/live_inspection.py` (`LiveInspection.observe`, `LiveCameras.render_lag`) | `frame`: 지금 프레임의 드럼 위치로 찍을 때를 정함 |

- 프레임 수 (2026-12-14, 검사 구간만의 라인을 창 없이 재생하며 검사 · 모니터는 끄고 잼): 카메라 없음 58 ~ 60 프레임/초 (상한 60), Cam1 1920 × 1080 + 입구 1280 × 800 을 매 프레임 렌더 39 ~ 40, Cam1 1280 × 800 50 ~ 51.
- `INTAKE_CAMERA_HZ=15` 는 시뮬레이션 시간 기준으로 카메라마다 4 프레임에 한 번만 렌더 제품을 켭니다 (`hydra_texture.set_updates_enabled`). 재 보니 1280 × 800 에서 42 ~ 43 프레임/초로 매 프레임 렌더보다 느려서 `intake_line.sh` 는 주지 않습니다 (렌더 제품을 켜고 끄는 데 드는 값이 렌더링보다 큼).
- 2026-12-16 부터 `intake_line.sh` 는 검사 카메라를 계속 렌더합니다 (`INTAKE_CAMERA_GATING=off`, `INTAKE_CAMERA_DEVICE=cuda`). 찍을 때만 켜고 끄면 켤 때마다 Kit 이 뷰포트를 새로 만들어 렌더가 멈추고 화면이 깜빡이기 때문입니다 (아래 "찍을 때만 쓰는 카메라"). 켠 직후 영상은 렌더러의 시간 누적이 아직 덜 된 것이라, 계속 렌더한 영상과 밝기가 조금 다를 수 있습니다: 기준 (`models/weights/inspection/`) 은 이 설정으로 다시 모읍니다 (`--calibrate-only`, 800 × 500 기준도 어차피 다시 모아야 함).
- `INTAKE_CAMERA_GATING=on` (찍을 때만 렌더): 카메라마다, 그 카메라로 아직 찍을 장면이 남은 드럼이 "장면의 위치 + `INTAKE_CAMERA_LEAD_M`" 안에 들어온 동안만 렌더 제품을 켭니다. 드럼 위치는 촬영에 쓰는 것과 같은 게이트 앞 거리이고, 지난 프레임 값을 씁니다. Cam1 은 0.95 → 0.65 m (라벨 0.85 · 0.75 · 0.65, 외관 0.75), 입구 D455 는 0.55 → 0.45 m 에서 켜져 있고, 벨트 0.32 m/s · 드럼 간격 24 초면 드럼마다 약 0.9 초 · 0.3 초입니다. 첫 드럼을 올리기 전 빈 벨트 영상을 찍는 동안(collect)도 켜 둡니다. 찍는 위치 · 장면은 매 프레임 렌더와 같아서 기준을 다시 만들 필요가 없습니다.
  - 다시 켠 직후에는 끄기 전 영상이 나옵니다. 2026-12-14 이 설정의 라인에서 카메라 앞에 프레임마다 옮기는 상자를 두고 잰 값: 다시 켠 뒤 0 ~ 2 프레임은 끄기 전 영상, 3 프레임째부터 (12 번 중 1 번은 4 프레임째부터) 계속 켜 둔 때와 같은 지연. 그래서 켠 뒤 `INTAKE_CAMERA_WARMUP_FRAMES`(기본 6) 프레임은 `grab()` 이 `None` 을 돌려주고, 그 사이 촬영 위치를 지나면 그 장면은 찍지 않고 `missed_frames` 로 셉니다 (늦게 찍으면 드럼 위치가 달라져 형상 채널이 흔들림). 선행 0.10 m 는 약 18 프레임이라 보통은 생기지 않습니다.
  - 드럼 사이에는 모니터의 실시간 카메라 영상이 마지막 장면에서 멈춰 있습니다.
  - `INTAKE_CAMERA_HZ` 와 함께 쓸 수 없습니다. 실행 요약(`intake_line_run.json` 의 `inspection.camera_switches`)에 렌더 제품을 켜고 끈 횟수가 남습니다.
  - 프레임 수 효과는 아직 재지 않았습니다.
- `INTAKE_HEADLESS_UNCAPPED=on`: 기준용 영상 모으기와 `--headless` 실행에만 `--/app/runLoops/main/rateLimitEnabled=false` 를 붙여 메인 루프 60 Hz 상한을 풉니다. 창을 띄우면 60 Hz 그대로입니다. Isaac Sim 은 프레임마다 시뮬레이션 시간을 1/60 초씩 진행하므로(`/app/player/useFixedTimeStepping`) 결과는 같고 실제로 걸리는 시간만 줄어듭니다. 게이트에서 검사 서버의 답을 기다리는 시간(`inspection.yaml` 의 `gate_wait_sec`, 실제 시간 3 초)은 그대로이고 그동안 시뮬레이션도 멈춰 있으므로, 서버가 그 안에 답하면 판정이 빠지지 않습니다. 2026-12-14 이 설정의 GUI 재생 중 상한을 잠시 풀었을 때 약 90 회/초(1.5 배속)였고 그때 GPU 가 전력 제한(80 W)에 닿았습니다. 창 없는 실행의 속도는 아직 재지 않았습니다.
- `INTAKE_CAPTURE_TIMING=render`: 찍을 때를 지금 드럼 위치가 아니라 영상이 그려진 시각의 드럼 위치로 정합니다. 영상이 그려진 시각은 Replicator 의 `ReferenceTime` annotator 를 `isaacsim.core.nodes` 의 `get_sim_time_at_time()` 으로 바꿔 구하고(`isaacsim.sensors.camera.Camera` 와 같은 방법), 드럼 위치는 최근 1 초 기록에서 그 시각 값을 씁니다. 영상 속 드럼이 찍을 위치를 지나면 찍고, 직전 프레임 영상이 더 가까우면 그것을 씁니다. 2026-12-14 `frame` 방식에서는 창을 띄우면 영상이 한 프레임쯤 더 늦어 드럼이 약 5 mm 다른 자리에서 찍혔고, 창 없이 모은 기준과 달라 정상 드럼이 모두 형상 이상(첫 분기)으로 나왔습니다. 방식을 바꾸면 기준을 다시 만들어야 합니다 (`--calibrate-only`). 기준 영상 폴더의 `capture_timing.json` 과 지금 방식이 다르면 재생할 때 경고를 냅니다. 실행 요약의 `inspection.capture_timing`, `render_lag_s`, `render_time_missing` 으로 지연과 렌더 시각을 몰라 지금 위치로 찍은 횟수를 볼 수 있습니다. `INTAKE_CAMERA_HZ` 와 함께 쓸 수 없습니다.
- `INTAKE_CAMERA_DEVICE`: `cuda` 는 Replicator annotator 를 GPU 쪽(`device="cuda"`)으로 만들어 매 프레임의 CPU 복사를 없애고 읽을 때만 `get_data(device="cpu")` 로 복사합니다. 찍을 때만 렌더와 함께 쓰면 다시 켠 직후 읽을 때 Isaac Sim 이 죽어서 (2026-12-14, warp 의 GPU → CPU 복사에서 Segmentation fault) 함께 쓸 수 없게 막았고, `intake_line.sh` 는 `cpu` 로 둡니다. 카메라가 꺼진 동안은 CPU 복사도 없어서 `cuda` 로 아끼던 몫은 대부분 그대로 빠집니다.
- 검사 카메라 800 × 500 (2026-12-16, Cam1 · 입구 모두 1280 × 800 에서 내림): 찍는 순간 읽고 · 잡음을 넣고 · ROS 2 로 보내는 픽셀이 2.56 배 적어 촬영 때의 프레임 튐을 줄이려는 것입니다 (줄어든 양은 아직 재지 않음). 기준 영상 120 개 (1280 × 800) 를 줄여 본 시험 결과 (`inspection.yaml` 의 `_px` 값도 0.625 배):
  - 라벨 판독: 드럼 단위 119 / 120 (1280 과 같음), 바코드가 읽힌 사진 338 / 360 (1280 은 354). 768 까지 비슷하고 640 에서 바코드 222 / 360, 512 에서 무너집니다.
  - 판정: 색 영상 모델 파손 45 / 47 · 오염 28 / 28 (1280 은 44 / 47 · 28 / 28), 형상 채널을 합친 최종 판정은 오염 28 · 파손 47 개 모두 맞음 (1280 과 같음). 입구 형상 채널은 정상과 파손 점수 사이 간격을 찾지 못해 정상 점수 규칙으로 정해집니다 (파손 36 / 47, 1280 은 38 / 47).
  - 지금 기준은 여백을 60 그대로 두고 만들었습니다 (위 시험은 여백도 0.625 배인 38 이라 입구 드럼이 잘라 낸 영역 위에 닿음). 색 영상 모델은 위와 같고 (파손 44 / 47 · 오염 28 / 28), 최종 판정은 파손 47 / 47, 오염만 드럼 28 개 중 1 개 (#34) 를 입구 형상 채널이 파손으로 봤습니다 (입구 형상 채널 파손 37 / 47).
  - 줄인 영상으로 본 것이라 실제 렌더와는 다를 수 있습니다. 예전 배치의 게이트 카메라는 960 × 600 으로 직접 렌더했을 때 움직이는 드럼의 바코드 끝 막대가 뭉개져 판독이 떨어졌습니다 (`intake_inspection/README.md`). 기준 (`models/weights/inspection/`) 은 그 줄인 영상 (`artifacts/intake_inspection/calibration_800x500/`) 으로 만든 임시 기준이라, `--calibrate-only` 로 800 × 500 영상을 다시 모아 만들어야 합니다. 1280 × 800 기준은 `models/weights/inspection_1280x800/` 에 남겨 두었습니다.
- (2026-12-16 전) Cam1 1280 × 800: 가로 화각은 시설 Cam1 과 같고, 세로는 16:10 에 맞춰 넓어집니다 (정사각 픽셀). 라벨은 1920 일 때의 2/3 크기(폭 약 240 ~ 260 px)로 찍힙니다. 기준용 라벨 영상 360 장을 2/3 로 줄여 OpenCV 판독기에 넣으면 356 장을 맞게 읽었습니다 (1920 은 357 장, 드럼 단위로는 둘 다 120 개 중 119 개). RTX 는 카메라 prim 의 세로 조리개(verticalAperture)를 그대로 쓰므로 재생용 USD 를 만들 때 그 값을 1280 × 800 에 맞춥니다 (해상도를 바꾸면 `--rebuild`).

## 창 없이 확인하기

```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/conveyor_diverter/build_intake_line.py --play-sec 120
```

USD 를 만든 뒤 열고, 재생하고(창에서 누르는 것과 같이 재생 스크립트가 불립니다), 멈추고, 다시 재생해 봅니다. `INTAKE_LINE_RESULT` 한 줄과 `scene/artifacts/conveyor_diverter/` 의 파일을 남깁니다 (Git 제외).

확인하는 것: 드럼이 간격대로 올라오는지, 뽑은 구성이 시드와 같은지, 판정이 파손 · 오염 · 선량 규칙과 같은지, 세 경로가 모두 나오는지, 오염 드럼에 얼룩 그림이 붙었는지, 모든 드럼이 판정한 쪽으로 나가고 출구 센서도 같은 쪽을 가리키는지, 드럼이 넘어지거나 벨트에서 뜨지 않는지, 벨트 속도가 일정한지, 멈추면 드럼이 치워지고 암이 닫히는지, 다시 재생하면 같은 드럼이 나오는지.

| 파일 | 내용 |
| --- | --- |
| `intake_line.json` | 드럼별 결과와 확인 결과 |
| `intake_line.gif`, `intake_line_frames.jpg` | 라인을 위에서 본 영상과 고른 장면 |
| `intake_line_cameras.jpg` | 드럼이 검사 지점을 지날 때 두 D455 에 찍힌 장면 |

첫 분기점만 따로 돌려 보는 `run_diverter.py` 는 `intake_line.sh` 가 쓰지 않아 저장소에 넣지 않았습니다 (로컬 확인용).

## 쓰는 Isaac Sim API

| 용도 | API | 비고 |
| --- | --- | --- |
| 광전 센서 | `isaacsim.sensors.physx` 의 Lightbeam Sensor: `IsaacLightBeamSensor` prim, `_range_sensor.acquire_lightbeam_sensor_interface().get_beam_hit_data(경로)` | PhysX 레이캐스트. 충돌체가 있는 물체만 잡습니다 |
| 벨트 | `PhysxSchema.PhysxSurfaceVelocityAPI` (kinematic 강체의 표면 속도) | `isaacsim.asset.gen.conveyor` 가 쓰는 것과 같은 방식. 끝 구간 정지는 재생 중에 `physxSurfaceVelocity:surfaceVelocity` 를 바꿔 씀 |
| 암 | kinematic 강체의 `xformOp:rotateZ` 를 물리 스텝마다 씀 | 관절 · 구동기 모델은 없음 (각도를 직접 지정) |
| 재생 스크립트 | `omni.kit.scripting` 의 `BehaviorScript` (prim 의 `omni:scripting:scripts`) | 재생 / 멈춤에 맞춰 불림 |

Lightbeam Sensor 는 투광기 한쪽만 있는 센서입니다. 수광기를 따로 두는 대신, 빔의 `maxRange` 를 수광기 자리까지로 정해 그 안에서 무엇이든 맞으면 "빔이 끊김"으로 읽습니다. 투광기 · 수광기 · 빔 선의 보이는 형상은 충돌체가 없어 센서에 잡히지 않습니다.

## 센서와 판정

분기점마다 빔이 세 개 있습니다. 위치는 그 분기점 기준입니다.

| 빔 | 위치 | 쓰임 |
| --- | --- | --- |
| `entry` | 분기점 0.95 m 상류 (둘째 분기점은 0.85 m), 본선을 가로지름 | 가려지면 그 드럼의 경로대로 암을 맞춤 |
| `main_exit` | 분기점 0.70 m 하류, 본선을 가로지름 | 풀리면 "본선으로 지나감". 첫 분기점에서는 가려질 때 그 드럼의 경로를 둘째 분기점에 넘김 |
| `branch_exit` | 분기 벨트 안 1.25 m, 분기 벨트를 가로지름 | 풀리면 "분기 벨트로 들어감", 암을 닫음 |

- 빔 높이는 벨트 위 0.45 m (드럼 몸통 가운데, 암보다 위)입니다. 본선 끝의 `end` 빔만 0.20 m 입니다 ("끝 구간 정지").
- `BeamGate` 는 가려졌다가 풀리면 통과 1 회로 세고, 0.03 초보다 짧은 깜빡임은 무시합니다.
- `LineController.request("straight" | "divert" | "decon")` 으로 다음 드럼의 경로를 줄 세웁니다. 분기점마다 `DiverterController` 가 하나씩 있고, 그 분기로 빠질 드럼일 때만 암을 엽니다. 요청 없이 들어온 드럼은 직진시키고 기록에 표시합니다.
- 둘째 분기점은 경로를 줄 선 순서가 아니라 **첫 분기점의 본선 출구 빔**으로 받습니다. 그래서 우회로 빠진 드럼은 둘째 분기점의 줄에 서지 않고, 우회하라고 했는데 본선으로 지나간 드럼이 있어도 뒤 드럼의 순서가 밀리지 않습니다. 두 빔의 순서(첫 분기점의 `main_exit` 가 둘째 분기점의 `entry` 보다 0.10 m 이상 상류)는 `load_specs` 가 검사합니다.
- 드럼 중심 간격이 **3.4 m** 보다 좁으면 앞 드럼이 나가기 전에 뒤 드럼이 들어옵니다 (`spacing_violations`). 기본 투입 간격(24 초 × 0.32 m/s = 7.68 m)은 이보다 넓습니다. 벨트 속도는 시설 설정에서 오므로, 속도가 바뀌면 `drum_mix.yaml` 의 `interval_sec` 도 함께 봐야 합니다 (`test_min_spacing_is_longer_than_the_junction` 이 검사).

## 끝 구간 정지

로봇이 드럼을 집는 본선 끝에서 드럼을 세우는 장치입니다. `config/diverter.yaml` 의 `diverter.end_stop`, 제어는 `diverter.OutfeedController`.

| 항목 | 값 | 뜻 |
| --- | --- | --- |
| 끝 구간 벨트 `Belts/Outfeed` | x = 5.80 ~ 13.21 (7.4 m) | 둘째 분기점의 `main_exit` 빔부터 받침대 끝까지. 그 앞은 `Belts/Main`. 분기 벨트 둘은 영향을 받지 않고 계속 돎 |
| 끝 빔 `Beams/end` | x = 12.97, 벨트 위 0.20 m | 드럼 앞쪽이 닿고 0.12 m 더 가서 멈추므로, 멈출 자리(드럼 중심 12.80)에 맞춰 자동으로 놓임. 집는 자리라 기둥을 낮게 둠 |
| `stop_time_s`, `start_time_s` | 0.30, 0.30 | 벨트 속도를 이 시간에 걸쳐 내리고 올림 (감속 2.2 m/s²: 드럼이 미끄러지거나 기울지 않음) |
| `restart_delay_s` | 0.50 | 끝 빔이 풀린 뒤 다시 돌리기까지 |
| `entry_guard_m` | 0.30 | 아래 "본선 벨트도 세우는 경우" |
| `takeaway_after_s` | 4.0 | 로봇 대역: 멈춘 드럼을 이 시간 뒤에 치움. **0 이면 치우지 않고**, 다른 것이 드럼을 들어 올리거나(벨트 위 8 cm 넘게) 벨트 밖으로 가져갈 때까지 기다림 |
| `enabled` | true | 끄면 본선이 한 벨트로 계속 돌고, 픽업 지점에 닿은 드럼을 바로 치움 (전과 같음) |

- **끝 구간 벨트 위의 드럼은 함께 섭니다.** 끝 구간은 벨트 하나라서, 끝에서 드럼 하나가 기다리는 동안 그 뒤 7 m 안에 있는 드럼도 같이 서 있습니다 (간격은 그대로).
- **본선 벨트도 세우는 경우**: 끝 구간이 서 있는 동안 다음 드럼이 끝 구간 입구(둘째 분기점의 `main_exit` 빔)에 닿으면 본선 벨트도 섭니다. 선 벨트 위로 드럼을 밀어 넣지 않기 위해서입니다. 막 올라온 드럼이 입구에서 0.30 m 를 가기 전에 끝 구간이 설 때도 본선을 함께 세웁니다 (뒤 드럼이 입구 빔에 닿고 서는 0.12 m 안에 앞 드럼이 있지 않게). 본선 위의 드럼들은 간격을 유지한 채 서고, 끝 구간이 다시 돌면 같이 돕니다.
- **투입도 미뤄집니다.** 투입 간격(24 초)은 본선 벨트가 돈 시간으로 셉니다. 본선이 선 동안에는 다음 드럼도 올라오지 않아 드럼 간격(7.68 m)이 유지됩니다. 그만큼 라인 전체의 처리량이 줄어듭니다: 드럼을 집어 가는 시간이 길수록 본선이 서 있는 시간이 깁니다.
- 드럼은 잠들지 않게 올립니다 (`physxRigidBody:sleepThreshold = 0`). 선 벨트 위에서 잠든 강체는 벨트가 다시 돌아도 깨어나지 않기 때문입니다.
- 재생 중 상태는 라인 prim 의 `intake:waiting_at_pickup` (기다리는 드럼 번호) 와 요약의 `end_stop` (`stops`, `main_holds`, `main_held_s`, `max_pickup_error_m`, `max_wait_s`) 로 볼 수 있습니다.
- **픽업 가이드** (`pickup_guide.py`, `DiverterSpec.pickup_guides`): 픽업 지점(ARM #1)과 핫셀 받침(ARM #2) 앞에 노란 깔때기 레일 → 평행 레일(드럼 바닥 테 + 틈 8 mm) → 멈춤판을 둡니다 (벨트 위 0.01 ~ 0.08 m, 멈춤판 0.15 m, 그리퍼가 잡는 윗면 테와 닿지 않음). 드럼은 가운데로 모여 멈춤판에 닿아 늘 같은 자리에 섭니다. 끝 빔 정지 자리는 0.01 m 하류 (`end_stop.stop_offset_m: 0.01`, 받침은 `bypass_tunnel.STAND_PUSH_M`) 입니다.
- 로봇 암(ARM #1)이 드럼을 집어 갑니다: 아래 "팔레타이저". 로봇을 끄면(`--no-arm` 또는 `palletizer.enabled: false`) `takeaway_after_s` 의 대역이 치웁니다.

## 팔레타이저 (본선 끝 ARM #1)

픽업 지점에 멈춘 드럼을 ARM #1 이 집어 등급별 팔레트(2×2)에 쌓습니다. 로봇 · 그리퍼 · 궤적은 `isaacsim/fanuc_m900ib700e` 의 것을 그대로 씁니다 (FANUC M-900iB/700E + 방사형 갈고리 그리퍼, `facility_arm_controller.py` 의 `DualFanucSafetyPlanner` · `ArmTaskExecutor`). 이 디렉토리의 `palletizer.py` 는 그것을 반입 라인에 잇기만 하고, 그쪽 파일은 고치지 않습니다.

- **드럼은 끝까지 동적 강체입니다** (컨베이어 위와 같은 설정). 갈고리 4 개가 드럼 밴드 아래로 닫혀 접촉으로만 들어 올립니다. 드럼을 그리퍼에 붙이거나 자세를 덮어쓰지 않습니다 (시설 실행기 `sim_runner.py` 는 운반 중 드럼을 kinematic 으로 두고 그리퍼 위치에 맞춰 옮깁니다).
- **순서**: 드럼이 멈추고 0.6 초 뒤 → 접근 → 하강 → 갈고리 닫기 → 100 mm 시험 들기 (드럼이 5 cm 넘게 따라 올라왔는지 확인) → 넘기기 → 내려놓기 → 갈고리 열기 → 복귀. 한 번에 37 초쯤 걸립니다.
- **로봇 자리**: 받침대 (14.60, 24.03), 장착 각도 -105 도 (`cells.kuka_1_sorter.yaw_deg`). USD 에서 로봇 · 그리퍼를 받침 중심으로 돌리고 (`facility_arm_controller._apply_arm1_mount_yaw`), 역기구학은 로봇 기준 좌표 · 각도로 풉니다. 쉬는 자세는 픽업 지점 옆입니다 (`arm1_standby_joints`, 재생 시작에 관절을 그 자세로 둠).
- **팔레트**: 라벨 판독 결과(없으면 드럼에 정해 둔 등급)가 저준위면 Load A, 중준위면 Load B. 자리는 J1 회전이 큰 자리부터 채웁니다 (`ordered_pallet_slots_by_j1_rotation`: 실제 궤적의 J1 회전량, 이미 놓인 드럼 위를 지나는 수, 픽업 지점에서의 거리 순). 시설의 팔레트는 충돌체가 없는 모형이라, 이 USD 에서만 그 위의 모형 드럼을 끄고 윗면(0.16 m)에 보이지 않는 충돌체를 둡니다. 팔레트 교체 셀이 있으면 (기본) 모형 대신 강철 팔레트(`steel_pallet_v2.py`, 윗면 0.31 m)를 씁니다.
- **팔레트가 차면** 4 초 뒤에 그 드럼 4 개를 치웁니다 (지게차가 팔레트를 바꿔 간 것으로 침). 팔레트 교체 셀이 있으면 (기본) Forklift C 가 저장 구역으로 옮기고 ARM #1 이 빈 팔레트를 놓습니다 (아래 "팔레트 교체").
- **못 잡으면** 빈 손으로 한 바퀴 돌고 다시 집어 봅니다. 2 번 못 잡으면 대역이 치웁니다. 내려놓은 자리가 8 cm 넘게 벗어나면 놓친 것으로 기록하고 그 드럼을 치웁니다.
- **처리량**: 로봇 한 번이 37 초라 직진 드럼이 이어서 오면 끝 구간과 본선이 서서 기다립니다 (투입도 그만큼 미뤄짐).
- 재생용 USD 에 로봇이 들어 있으므로 설정이나 `palletizer*.py` 를 바꾸면 USD 를 다시 만듭니다 (`intake_line.sh` 가 알아서 함). `intake_line.sh --no-arm` 은 로봇을 세워 두고 대역으로 치웁니다. 기준 영상 수집(`--calibrate`)은 로봇 없이 돕니다.
- 뷰포트 카메라 `Views/Palletizer` 가 픽업 지점 · 로봇 · 두 팔레트를 봅니다.

설정은 `config/diverter.yaml` 의 `palletizer` 입니다. 로봇 위치 · 픽업 지점 · 팔레트 위치는 시설 설정(`facility_zones.yaml`)을 따릅니다.

| 키 | 기본 | 뜻 |
| --- | --- | --- |
| `enabled` | true | 끄면 USD 에 로봇을 넣지 않음 |
| `pallets` | ActiveLoadA / ActiveLoadB | 등급 → 시설의 팔레트 prim |
| `deck_top_z_m`, `deck_size_m` | 0.16, 1.36 × 1.36 × 0.15 | 팔레트 윗면 높이와 충돌체 크기 |
| `settle_s` | 0.6 | 드럼이 멈춘 뒤 집기 시작까지 |
| `min_lift_m` | 0.05 | 시험 들기에서 이만큼 올라와야 잡은 것으로 봄 |
| `max_attempts` | 2 | 한 드럼을 집어 보는 횟수 |
| `place_tolerance_m` | 0.08 | 내려놓은 자리 오차 허용 |
| `exchange_after_s` | 4.0 | 팔레트가 찬 뒤 비우기까지 |

요약의 `palletizer` (`picked`, `placed`, `grasp_failures`, `dropped`, `on_pallet`, `exchanges`, `max_place_error_m`, `records`) 로 결과를 볼 수 있습니다.

## 재포장 라인

`build_intake_line.py --repack` (`INTAKE_REPACK=on`, 기본). `--headless --drums N` 은 재포장 라인이 빌 때까지 기다렸다 끝납니다.

**우회 터널 (첫 분기 → 핫셀 받침)**: 고선량 · 파손 드럼을 첫 분기 벨트 끝에서 지우지 않고 물리 벨트로 계속 보냅니다.

- 굽이 모듈: 안쪽 모서리를 중심으로 도는 kinematic 강체의 회전 표면 속도(`physxSurfaceVelocity:surfaceAngularVelocity`, 도/초)입니다. 드럼 중심은 반지름 = 벨트 반폭인 원호를 돕니다. 분기 벨트는 굽이 입구에서 끝납니다 (`branch_overrun = 0`).
- 굽이 뒤 직선 벨트(East) → 받침 벨트(Stand). ARM #1 의 끝 구간처럼 **받침 정지 빔**(`<터널>/Beams/stand`, 벨트 위 `stand_beam_height_m`)이 끊기면 받침 벨트를 줄여 세웁니다. 빔 자리는 드럼 중심이 `bypass_handoff_xy` 에 서도록 자동으로 정합니다 (몸통 반지름 − 빔 확정 지연 · 서는 동안 가는 거리). 빔이 풀리면 `restart_delay_s` 뒤 다시 돕니다. `stand_beam_height_m: 0` 이면 이전처럼 드럼 위치로 세웁니다.
- 받침에 드럼이 있으면 다음 드럼은 받침 벨트 앞(`hold_gap_m`)에서 기다립니다 (East · 굽이 · 분기 벨트를 함께 세움. 분기 입구에 드럼이 걸쳐 있으면 분기 벨트는 돌림).
- 핫셀 입구 셔터(`bypass_entry_shutter`)는 드럼이 `open_before_m` 앞에 오면 올리고 지나간 뒤 내립니다 (그림만, 충돌체 없음).

**ARM #2 오버팩 셀**: 받침에 선 드럼을 ARM #2(FANUC M-900iB/700E + 방사형 갈고리 그리퍼, ARM #1 과 같은 조립)가 집어 빈 오버팩에 넣습니다. 궤적은 `facility_arm_controller.DualFanucSafetyPlanner.plan_arm2_overpack` 이고, 아래 위치 측정 커튼으로 잰 드럼 중심(`bypass_handoff_xy`)과 오버팩 중심(`overpack_load_xy`)을 넣어 계획합니다. 그리퍼 축은 z 축과 나란하고(J6 각은 이전과 같음) x, y 만 잰 값으로 정합니다.

- **위치 측정 커튼** (`drum_locator.py`, `config/repack.yaml` 의 `locator`): ARM #1 끝 빔과 같은 광선 하나짜리 Lightbeam Sensor 를 같은 간격으로 늘어세운 커튼입니다. 광선이 원통 옆면 충돌체에 맞은 거리로 맞은 점을 얻고, 반지름을 아는 원을 맞춰 중심을 구합니다 (대수 맞춤 → 반지름도 푼 기하 맞춤 → 벗어난 점 빼기 → 반지름 고정 맞춤). 광선 거리에는 `noise_m` (σ) 잡음을 더합니다.
  - 받침: 받침 벨트 왼쪽 · 오른쪽 · 끝(막음판 너머), 벨트 위 0.45 m (보강 링 사이 몸통) → 드럼 몸통 중심. 드럼이 서고 `settle_s` 뒤, 집을 때마다(못 잡아 다시 집을 때도) 잽니다.
  - 적재 지점: 이송대의 들어오는 방향 끝 쪽 · 나가는 방향 반대쪽(팔레트가 지나는 두 쪽은 비움), 오버팩 밑면 위 0.50 m → 오버팩 벽 바깥 중심. 적재 지점에 서서 kinematic 이 된 뒤 한 번 잽니다.
  - 검증: 커튼마다 `min_hits` 광선 이상, 반지름도 풀어 맞춘 값이 `radius_tolerance_m` 안, 잔차 RMS `max_rms_m` 이하, 명목 자리에서 `max_offset_m` 안. 못 지나면 `retry_s` 뒤 다시 재고, `max_attempts` 번 넘으면 (찌그러진 드럼 등) 검증 없이 맞춘 값으로 집고 넣습니다 (`source: locator_unverified`). 맞춘 값이 명목 자리에서 `max_offset_m` 넘게 멀면 PhysX 자세를 씁니다 (`source: physx_fallback`).
  - 파손 드럼은 충돌체도 찌그러져 있어(`intake_inspection/drum_damage_usd.py`) 커튼에 찌그러진 그대로 보입니다. 찌그러진 면에 맞은 점은 벗어난 점으로 빠지고, 너무 많으면 반지름 · 잔차 검증에 걸려 다시 잽니다.
  - PhysX 자세는 계획에 쓰지 않고 추정 오차(`error_mm`)와 넣은 뒤 확인에만 씁니다. `locator.enabled: false` 면 커튼을 만들지 않고 PhysX 자세로 집고 넣습니다 (이전 방식).

- **오버팩 팔레트 레인**: 보이지 않는 레인 벨트 셋(`LaneIn` 들어오는 벨트, `Transfer` 적재 지점 직각 이송대, `LaneExit` 출구 벨트)과 안내 레일입니다. 자리는 시설 설정의 `pallet_lanes.south_overpack_lane`(spawn → load → exit_dock) 입니다. 이송대는 들어올 때 북쪽, 내보낼 때 동쪽으로 돕니다.
- **오버팩 팔레트**: 시설의 오버팩 팔레트 모양(판 17 장)에 충돌체를 단 동적 강체(45 kg) 위에 `scene/assets/drum_overpack_band` 의 `Overpack320L`(바닥 + 벽 32 장 충돌체, 덮개 없음)을 얹은 원형(`/OverpackUnitClass`, class prim)을 재생 중에 참조해 `ARM2_OverpackCell/Units/Unit_NNN` 으로 만듭니다. 처음 하나는 적재 지점에, 그 뒤로는 적재 지점이 차 있으면 하나를 레인 시작에 올려 둡니다 (들어오는 벨트 끝에서 기다림).
- **동적 강제 전환**: 레인 위에서는 팔레트 · 오버팩이 동적 강체로 벨트에 실려 갑니다. 적재 지점에 서면 둘을 kinematic 으로 고정하고, 내보낼 때 오버팩 → 팔레트 순으로 동적으로 되돌려 이송대 · 출구 벨트가 실어 갑니다.
- **드럼 · 그리퍼는 동적**: 드럼은 받침에서 오버팩까지 동적 강체이고, 그리퍼 갈고리(ARM #2 articulation 의 관절)가 접촉으로 들어 옮깁니다. 넣은 드럼도 kinematic 으로 바꾸지 않고 오버팩 바닥에 그대로 둡니다 (ARM #1 이 팔레트에 놓는 것과 같음).
- **출구**: 출구 에어록(`hotcell_exit_airlock`) 문은 팔레트가 오면 열고 지나가면 닫습니다 (그림만 움직이고 문짝 충돌체는 이 USD 에서 끔). 출구 도크에 서고 `dock_dwell_s` 뒤 팔레트 교체 지게차 (Forklift C) 에 맡겨 격리 저장 Q1 으로 옮깁니다 (아래 "팔레트 교체" 의 6). 지게차가 그 오버팩을 들 때까지 도크를 차지하므로 다음 오버팩은 출구 벨트로 나가지 않습니다. 지게차가 없거나 (`INTAKE_FORKLIFT=off`) 임무가 실패하면 예전처럼 가져간 것으로 치고 치웁니다 (대역).
- 덮개 · 볼트 체결을 끄면 (`INTAKE_SEAL=off`) 드럼을 넣고 `seal_stand_in_s` 뒤 내보냅니다. 켜면 아래 "덮개 · 볼트 체결".
- 못 잡으면 빈 손으로 한 바퀴 돌고 다시 집습니다 (`max_attempts`). 드럼이 오버팩 안(중심이 안쪽 반지름 안, 밑면이 테두리 아래)에 들어갔으면 벽에 기대거나 기울어도 넣은 것으로 치고 그대로 둡니다. 오버팩 중심에서 `place_tolerance_m`, 바닥 높이에서 `place_height_tolerance_m` 안이고 3 도 안으로 서 있으면 정확히 넣은 것(`place_precise`, 요약의 `placed_precise`)으로 따로 기록합니다.
- **위에서 놓기** (`cell.drop_release`): 내려가다 오버팩 테두리에 스칠 것 같으면 바닥까지 내리지 않고 `drop_release_height_m`(0.15 m, 오버팩 안쪽 바닥 위 드럼 밑면 높이)에서 갈고리를 풉니다. 오버팩 안에 완충재가 있다고 가정합니다. 드럼은 0.79 m 깊이까지 들어간 채로 놓이고, 갈고리 립은 테두리 위(밴드형 +45 mm)에 남아 벽 틈 3.9 mm 로 들어가지 않습니다. `auto` 는 받침 위치 측정이 원통 검증을 못 지난 드럼(좌굴 · 눌림 등)이나 위치를 검증하지 못한 오버팩일 때만 위에서 놓고, `always` / `never` 로 바꿀 수 있습니다. ARM #2 계획기에는 오버팩 바닥 두께에 놓는 높이를 더해 넘깁니다 (계획기는 고치지 않음). 요약의 `drop_released`, 기록의 `drop_release` · `release_height_m` 에 남습니다.
- **드럼을 지우지 않습니다**: `max_attempts` 번 못 잡거나, 오버팩 밖에 떨어뜨리거나, 궤적을 못 만들거나, ARM #2 를 쓸 수 없으면 대역이 그 드럼을 오버팩 안(바닥 위, 똑바로)으로 옮겨 넣습니다 (`xformOp` 를 써서 순간 이동, 속도 0, 동적 그대로). 요약의 `cell.stand_in_packed`, `repack.packed_by_stand_in` 에 남습니다. 지우는 것은 받침에 오기 전 터널에서 넘어지거나 벨트를 벗어난 드럼과, 레인에서 떨어진 오버팩 팔레트뿐입니다.
- 이 USD 에서 시설의 모형 오버팩 팔레트(`ActiveOverpackInCell`, `SealedExitDockSample`)와 출구 도크 고정 충돌체(`HotCell_ExitDock_Collider`)를 끕니다. 시설 USD 는 고치지 않습니다.
- 뷰포트 카메라 `Views/TunnelCorner`, `Views/HotCell` 이 굽이와 핫셀을 봅니다.

요약의 `repack` (`reached_stand`, `taken_by_arm2`, `max_stand_error_m`, `controller`, `cell` = `placed`, `shipped`, `max_place_error_m`, `lane`, `locator`, `records`, `shipped_units`) 로 결과를 볼 수 있습니다. `cell.locator` 의 `stand_stats` · `overpack_stats` 에 측정 횟수 · 실패 · 추정 오차(최대 · 평균 mm) · 잔차가, `records` 에 측정마다 맞은 광선 수 · 추정 · PhysX 자세 · 오차가 있습니다. `cell.records` 의 `pick_est_error_mm`, `overpack_est_error_mm` 은 그 작업에 쓴 추정의 오차입니다.

## 덮개 · 볼트 체결

재포장 라인에서 `seal_stand_in_s` 동안 세워 두던 자리에 덮개와 볼트 체결을 넣었습니다 (`INTAKE_SEAL=on`, 기본 → `build_intake_line.py --repack --seal`). 설정은 `config/seal.yaml` (덮개 · 볼트), `config/repack_camera.yaml` (상단 카메라) 입니다.

먼저 있어야 하는 것: NVIDIA Factory 볼트 (`~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py`), P3020 + 볼트 러너 USD (`bash isaacsim/doosan_p3020/sim/flange_bolt.sh --import`).

- **오버팩**: 플랜지 볼트 체결형 (`scene/assets/overpack_320l_flange`). 오버팩 원형(`/OverpackUnitClass`)의 `Overpack/Body` 가 플랜지 본체이고, `Seal` (덮개 `Lid` + 볼트 `Bolts/bolt_0..7` + 나사 관절 `Screws` + 볼트를 덮개에 붙드는 관절 `Keepers` + 덮개 고정 관절 `Weld`)은 꺼 둔 채로 들어 있습니다. 치수가 밴드형과 달라 (`overpack_kind.py`: 바닥 13 mm, 안쪽 반지름 0.347 m, 높이 0.955 m, 위치 측정 반지름 0.3596 m) 원형 prim 의 `intake:overpackKind` 에 종류를 적어 두고, 재생할 때 그 값으로 `overpack_cell.py` · `drum_locator.py` 의 치수를 맞춥니다.
- **물리**: 재포장 라인과 같은 CPU PhysX (TGS, 120 Hz) 그대로입니다. 나사산 접촉(SDF)은 GPU PhysX 에서만 되고 라인 전체를 GPU 솔버로 풀면 프레임이 무너지므로, 볼트마다 나사 관절을 씁니다 (`scene/flange_closure/screw_joint.py`: 돌린 각도 x 리드 4 mm 만큼 내려가고, 체결력에 비례해 돌리는 토크가 커짐). 소켓은 구동 핀으로 육각 머리를 돌립니다. 이 방식만 따로 확인: `~/isaacsim/python.sh isaacsim/doosan_p3020/sim/screw_bolt_check.py --headless`.
- **재포장 상단 카메라** (`repack_camera.py`, `repack_camera_usd.py`): 핫셀 받침 · 적재 지점 · 덮개 받침 위 3.35 m 에 아래를 보는 RGB-D 카메라 세 대 (`/World/RepackCameras`, D455 화각, 1280x720). 천장(3.50 m)에 브래킷으로 답니다. 받침 카메라는 바로 위에 두면 ARM #2 의 그리퍼가 대기 자세로 오갈 때 5 ~ 7 cm 옆을 지나가서 (-0.25, -0.25) m 옮겨 달았습니다 (`config/repack_camera.yaml` 의 `mount_offset_xy_m`. 팔 형상까지 0.41 m, 적재 지점 0.31 m, 덮개 받침 0.53 m: 씬 USD 형상과 계획 궤적으로 계산). 필요할 때만 한 장씩 찍습니다 (평소에는 렌더를 끔). 깊이로만 추정합니다:
  - 적재 지점: 빈 오버팩 입구의 중심 (실행에서 오차 0.0 ~ 0.1 mm). 못 보면 (가림) 측정 커튼으로 넘어갑니다. ARM #2 는 카메라를 가리지 않게 대기 자세에서 시작합니다.
  - 받침: 드럼 윗 테두리의 중심 · 높이 · 기울기 · 상한 구간, 위에서 본 발자국. 여기서 ARM #2 의 **넣는 동작**을 정합니다:
    - 집는 자리 = 윗 테두리 중심 (몸통 중심이 아님: 좌굴된 드럼은 윗부분이 20 mm 넘게 치우침).
    - 집는 높이 = 잰 테두리 높이. 좌굴된 드럼은 키가 40 ~ 65 mm 줄어 명목 높이에서는 갈고리가 립 위에서 닫혀 못 잡습니다 (상단 카메라 전에는 두 번 놓치고 대역이 넣던 경우).
    - 공구 회전각 (`plan_arm2_overpack(tool_yaw_deg=...)`): 상한 테두리 구간을 갈고리가 피하게, 테두리가 기울었으면 갈고리 4 개가 기운 방향의 ±45 도에 오게 돌립니다.
    - 넣는 자리: 내려놓은 드럼의 발자국이 오버팩 가운데에 오게 옮깁니다 (한도 `max_place_shift_m`). 기운 드럼은 테두리를 수평으로 들면 밑면이 옮겨 가므로 그만큼 되돌립니다. 틈이 `free_margin_m` 이상인 멀쩡한 드럼은 가운데 그대로.
    - 위에서 놓기 (`cell.drop_release: auto`): 발자국과 안벽의 틈이 `min_margin_m` 보다 작거나, 갈고리가 상한 구간을 피하지 못했거나, 넣는 자리를 옮겼으면 바닥까지 내리지 않고 위에서 (`drop_height` 0.15 m) 놓습니다.
    - 윗면이 기운 드럼 (좌굴)은 몸통이 기운 채 매달리므로 높은 데서 놓으면 모서리로 떨어져 벽에 기댑니다. 갈고리를 입구 안으로 내려 바닥 위 40 mm 에서 놓고 (`repack_runtime.LEAN_DROP_M`), 넣는 자리는 8 mm 까지만 옮깁니다 (`LEAN_SHIFT_M`: 갈고리 막대와 안벽의 틈). **아직 실행으로 확인하지 않았습니다.**
  - 찍은 사진과 추정값은 `scene/artifacts/conveyor_diverter/repack_camera/` 에 남습니다.
- **순서** (`lid_seal_runtime.LidSealer`, 오버팩 하나마다):
  1. 덮개는 ARM #2 옆의 덮개 받침(`lid_magazine_xy`, 윗면 0.90 m)에 `lid_stack_count` 장(4)을 세로로 쌓아 둡니다 (한 장마다 0.092 m, `/World/Robots/ARM3_SealCell/LidStack`: 그림만). 오버팩이 적재 지점에 서면 맨 위 칸의 그림을 숨기고 그 자리에 그 오버팩의 `Seal` (강체)을 켭니다. 다 쓰면 대역이 다시 쌓습니다. 볼트는 끝이 덮개 자리 면 위 1 mm 에 오도록 들어 올린 채 덮개에 **고정**되어 있어 (`Keepers`, 모든 축 잠금) 덮는 동안 덮개 + 볼트는 한 덩어리로 움직입니다.
  2. 드럼을 넣은 ARM #2 는 대기 자세로 돌아가지 않고 그 자리에서 바로 덮개를 가지러 갑니다 (`lid_seal.chain_plan`). 덮개 칼라(200L 드럼 윗부분과 같은 모양)를 갈고리로 잡아 본체에 덮습니다 (`plan_arm2_lid_place`, 덮개 + 볼트 35.8 kg).
     - **볼트 맞추기 (카메라)**: 적재 지점 카메라가 빈 오버팩을 찍을 때 플랜지 윗면의 암나사 구멍을, 받침 위 카메라(`/World/RepackCameras/Lid`)가 맨 위 덮개의 볼트 머리를 찾습니다. 깊이 영상에서 면보다 꺼진(솟은) 화소를 평면도로 그려 허프 변환(`cv2.HoughCircles`)으로 원을 찾고 (`repack_camera.ring_features`), 오버팩 입구 원의 중심과 덮개 원의 중심을 겹쳐 놓은 뒤 볼트마다 가장 가까운 구멍을 짝지어 가장 작은 회전각을 구합니다 (`lid_seal.match_turn`). 구멍이 45 도마다 있으므로 손목(J6)은 22.5 도 이하만 돕니다. 카메라가 못 본 쪽은 PhysX 자세로 채우고 로그에 남깁니다.
     - 전에는 덮개의 방향을 그대로 지키느라 손목이 J1 과 반대로 90 도 돌았고, 오버팩이 몇 mm 만 -y 로 서도 손목이 +135 → -180 도로 315 도를 2 초에 돌아 덮개 · 볼트를 떨어뜨렸습니다 (계획기가 덮개 계획에서는 손목 한 바퀴를 고르지 않았음: 고침).
  3. 덮개 · 볼트 자리를 PhysX 자세로 확인합니다 (덮개 ±4 mm, 볼트 중심 3 mm · 높이 3 mm). 벗어났으면 ARM #2 가 다시 집어 덮고 (`lid_max_attempts`), 다 쓰면 대역이 제자리에 놓습니다 (요약의 `lid_by: stand_in`, `lid_why`). 확인되면 덮개를 본체에 고정하고 덮개의 충돌체를 끕니다 (`weld_lid_on`).
      - `lid_correct: false` (기본): ARM #2 가 한 번 덮은 덮개는 허용치 밖이어도 다시 집거나 대역이 바로잡지 않고 그대로 다음 과정으로 보냅니다 (오차는 알림과 기록의 `lid_errors_mm` · `lid_out_of_tolerance` 에 남김). 궤적을 못 만들어 아예 덮지 못한 때만 대역이 놓습니다. `true` 면 위의 다시 집기 · 대역이 돕니다.
  4. 오버팩이 출구 벨트의 **체결 정지 지점** (적재 지점에서 1.45 m, `stop_b_m`)에 섭니다 (`overpack_cell.PalletLaneController` 의 seal stop, 실행에서 ±2 mm). 그동안 적재 지점은 다음 오버팩을 받습니다.
  5. 나사 관절을 켜고 (볼트가 덮개에서 풀려 암나사 입구로 내려감), ARM #3 (`/World/Robots/ARM3_P3020`, 시설 지정 자리 (13.15, 6.45) 의 받침대에 올림대를 얹어 0.80 m)이 대각 순서 (0, 4, 2, 6, 1, 5, 3, 7)로 조입니다: 칼라 위로 건너감 → 머리 위 30 mm → 30 rpm 으로 돌리며 소켓을 씌움 → 240 rpm · 8 N m 로 조이다 토크 감지 정지 (`lid_seal.TorqueStop`).
      - **볼트 자리 (ARM #3 손목 카메라)**: 조이기 전에 ARM #3 이 볼트 러너의 D455 를 덮개 위 0.80 m 에 아래를 보게 세우고 한 장 찍습니다 (`seal.yaml` 의 `bolt_camera`). 깊이 영상을 관절각의 정기구학으로 세계 좌표 점으로 바꾸고 (`repack_camera.posed_points`), 덮개 플랜지 면보다 솟은 화소를 평면도로 그려 허프 변환으로 볼트 머리를 찾은 뒤, 찾은 머리들(윗면 점의 무게중심)에 볼트 원을 맞춰 볼트 8 개의 좌표 · 덮개 면 높이를 냅니다 (`repack_camera.locate_bolts`). 공구가 시야 아래쪽을 가려 머리 하나는 안 보이는데, 그 자리도 맞춘 원에서 나옵니다. 좌표는 기록의 `bolt_view` 와 `repack_camera/bolts_*.json` · 사진에 저장하고 그 좌표로 조입니다. 못 구하면 (`min_found` 개 미만 등) PhysX 자세로 조이고 `bolt_view.source = physx` 로 남깁니다. ROS 2 제어(`--control bolts`)에서도 arm3 노드가 그 오버팩의 첫 볼트를 맡길 때 같은 방법으로 한 장 찍고, 이어지는 볼트는 저장한 좌표로 조입니다 (Isaac Sim 에서 실행으로 확인하지 않음). 렌더만 하는 확인(`hole_detect_check.py` 의 `wrist.png`)에서 7/8 검출, 좌표 오차 0.3 ~ 0.8 mm 였고, 라인에서의 동작은 아직 실행으로 확인하지 않았습니다.
      - **도는 길 (벽 여유)**: 쉬는 자세는 정지 지점 쪽 (받침 남쪽 0.50 m, 공구 높이 1.90 m)이라 쉬는 자세 · 카메라 자세 · 볼트 사이를 J1 30 도 안쪽으로 돌고, 링크 축이 핫셀 동쪽 벽 안쪽 면 (x 14.20)에서 0.45 m 떨어집니다. 예전 자리 (북쪽 0.75 m)는 J1 이 동쪽으로 165 도 돌며 벽에 부딪혔습니다 (1.2 배 맵에서 벽이 0.30 m 가까워짐). 크게 돌 때마다 `lid_seal.plan_swing` 이 관절 보간의 링크 축과 벽 (시설 설정의 핫셀 `rect_xy` · `wall_thickness_m`)의 거리를 재고, `wall_margin_m` (0.30 m)보다 가까우면 J1 을 반대로 돌리거나 공구를 접고 (`park.tuck_radius_m`) 돌린 뒤 펼칩니다. 시작할 때 `[intake] ARM #3 쉬는 자세 -> ... 벽 여유` 로 알리고, 요약의 `seal.arm3_swing_routes` 에 접어 돈 횟수를 남깁니다. 다른 로봇 · 설비와의 거리는 보지 않습니다.
  6. ARM #3 이 쉬는 자세로 돌아가면 다 닫은 오버팩을 가볍게 만들고 (`simplify_sealed`: 안의 드럼 prim 을 끄고 그 무게를 본체에 더함, 볼트 충돌체를 끔) 내보냅니다.
- **멈추지 않게**: 덮개 · 볼트 작업이 `give_up_s` (300 s)를 넘기거나 ARM #3 을 못 쓰면 그만두고 내보냅니다 (`problem` 에 이유). Isaac Sim 5.1 의 `Articulation` 은 스테이지에서 prim 이 지워질 때마다 물리 뷰를 버리므로 ARM #3 의 뷰는 그때마다 다시 잡습니다.
- **덮개 받침**: 시설 받침 기둥 위의 밴드형 모형 덮개 · 안내 기둥은 이 USD 에서 끄고 (지름 0.80 m 플랜지 덮개와 겹침), 기둥 윗면에 충돌체(`/World/Robots/ARM3_SealCell/LidRest`)를 둡니다.
- **ROS 2**: `/ARM3_P3020/joint_states` 가 더 나갑니다 (`config/ros_bridge.yaml` 의 `robots.root` 아래 로봇을 모두 보냄).

### 투입 버퍼

드럼 prim 을 만드는 일 (에셋 참조, 라벨 · 파손 형상 · 오염 얼룩, 물리 객체)은 재생 중에 프레임을 튀게 합니다. `feed_buffer.py` 가 본선 벨트를 투입 위치 뒤로 간이로 늘리고 (`<본선>/FeedBuffer`, 그림만, 15.6 m) 드럼을 `batch` (20) 개씩 한꺼번에 만들어 0.75 m 간격으로 줄 세웁니다. 줄 선 드럼은 kinematic 이라 물리 계산에 들지 않고, 투입 시각마다 줄 전체가 벨트 속도로 한 칸 가서 맨 앞 드럼이 투입 위치에서 동적 강체로 바뀝니다. 20 개를 다 쓰면 (투입 간격 12 s 면 4 분) 다음 20 개를 만듭니다. 드럼의 순서 · 내용은 `drum_mix.yaml` 의 seed 그대로입니다. 끄려면 `config/feed_buffer.yaml` 의 `enabled: false`. ROS 2 제어 (feed 서비스로 투입)에서는 쓰지 않습니다. **아직 실행으로 확인하지 않았습니다.**

**미리 만들기 · 치워 두기 · 굳히기** (`rigid_park.py`):

- 재생을 시작할 때 드럼 `prebuild` (70) 개를 한꺼번에 만들어 바닥 아래 (`PARK_Z` = -4 m) 에 kinematic 으로 세워 둡니다 (약 4 ~ 7 s). 투입 · 줄 세우기 · ROS 2 의 feed 서비스는 미리 만든 드럼을 옮겨 오기만 하고, 다 쓰면 그 뒤 드럼은 전처럼 쓸 때 만듭니다.
- 다 쓴 드럼 · 팔레트 · 오버팩은 지우지 않고 (지우면 Isaac Sim 의 Articulation 이 물리 뷰를 버려 로봇마다 다음 명령에서 85 ~ 220 ms 가 걸림) kinematic · 충돌 끔으로 바닥 아래로 옮깁니다. 닫을 때 지웁니다.
- 팔레트에 내려놓은 드럼, 다 조인 볼트처럼 더 움직일 일이 없는 강체는 PhysX 자세 그대로 kinematic 으로 굳혀 물리 계산에서 뺍니다 (내보낼 때 다시 동적으로).
- 덮개 · 볼트 자리 확인 (`bolt_xy`) 은 볼트마다 가장 가까운 암나사 구멍과 견줍니다. 덮개를 한 칸 안에서 가장 작게 돌려 덮으므로 볼트 k 가 구멍 k 에 오지 않을 수 있습니다.
- 기준 영상을 모을 때 (`INTAKE_LINE_INSPECTION=collect`) 는 `intake_inspection/config/inspection.yaml` 의 `calibration.jitter` 만큼 투입 위치 (벨트 옆) 와 드럼 방향을 드럼마다 흔듭니다. 방향을 흔들면 뒤쪽 분기가 어긋나는 드럼이 생깁니다 (드럼 15 개 시험: 8 개, 기울기 최대 3.7 도. 흔들기 끔 · 옆 위치만은 0 개). 영상은 분기 전에 찍어 영향이 없지만, 분기 결과까지 보려면 `INTAKE_COLLECT_JITTER=yaw_deg=0` (또는 `off`) 으로 모읍니다.

### 프레임 속도

창을 띄운 실행은 프레임마다 시뮬레이션 1/60 초 (물리 2 스텝)를 가므로, 프레임 속도가 60 아래면 그만큼 느리게 보입니다. `perf_probe.py` 가 10 초마다 한 줄을 찍습니다:

```
[intake] 성능: 48 프레임/초 (지난 10 초, pack, 물리 스텝 2.0 번/프레임. 프레임 20.8 ms = 물리 7.5 + 그 밖의 update 12.6 + 렌더 · 대기 0.7)
```

일(line · pack · lid · bolts)별 평균은 요약의 `repack.cell.seal.fps` 에 남습니다. GPU 가 아니라 메인 스레드(CPU)가 한계입니다. 줄인 것:

- 위치 측정 커튼의 광선 센서 90 개는 잴 때만 켭니다 (`drum_locator_usd.CurtainReader.gate`). 켜 두면 물리 스텝마다 센서 하나하나가 스테이지 변환을 다시 계산해 프레임마다 5 ms 남짓 듭니다.
- 팔레트에 내려놓은 드럼은 잠들 수 있게 합니다 (`palletizer.py`).
- 덮은 덮개는 바로 본체에 고정하고 충돌체를 끕니다 (위 3).
- 강체 속도를 USD 에 되쓰지 않는 설정(`lid_seal_runtime.VELOCITIES_TO_USD = False`)은 쓰지 않습니다: 끄면 강체를 옮겨 놓으며 속도를 0 으로 적는 것이 PhysX 에 전해지지 않습니다.
- 드럼은 투입할 때마다 만들지 않고 20 개씩 미리 만들어 늘린 벨트에 줄 세워 둡니다 (`feed_buffer.py`, 아래).
- 재생을 시작할 때 `gc.collect()` 뒤 `gc.freeze()` 로 그때 살아 있는 객체(Kit · 확장 · 라인 설정)를 가비지 컬렉션 대상에서 뺍니다 (`line_runtime._settle_gc`, 멈추면 `gc.unfreeze()`). 재생 중의 전체 수집(gen 2)이 이 객체들을 다시 훑으며 가끔 크게 멈추던 것을 줄입니다.
- PhysX 결과를 USD 에 되쓰지 않고 Fabric 에만 씁니다 (`physx_output.py`, `intake_line.sh` 가 `INTAKE_PHYSX_FABRIC=on` 을 기본으로 둠, `off` 면 예전처럼 되씀). 재생 직전에 `omni.physx.fabric` 을 켜고 `/physics/updateToUsd` · `updateVelocitiesToUsd` 등을 끕니다. 라인 코드는 강체 자세를 PhysX 에서 읽으므로 그대로 돕니다. 되쓰지 않으면 USD 의 강체 자세 · 속도는 처음 값으로 남아 같은 값을 다시 적으면 PhysX 에 전해지지 않으므로, 강체를 USD 로 옮기는 곳(덮개 · 볼트 옮기기, 대역 넣기, 투입 버퍼 드럼 내보내기)은 `physx_output.set_changed` 로 적습니다.
- 미리 만든 드럼(`_prebuild`)은 꺼낼 때까지 숨기고, 다 쓴 강체를 바닥 아래로 치울 때(`rigid_park.stow`)도 숨깁니다 (`rigid_park.set_visible`). 바닥 아래에 있어도 렌더 장면(RTX 가속 구조 · 재질 · 라벨 · 얼룩 텍스처)에는 들어가기 때문입니다. 물리는 그대로입니다. 효과는 아직 재지 않았습니다.
- 메인 스레드 몫 (Kit 프로파일러, 2026-12-16 19:56 실행, `INTAKE_PERF_TRACE=60:5`, 캔버스 · `INTAKE_POOL_STATIC` 끔, 24 프레임/초 = 41.5 ms): 메인 스레드가 쉬지 않고 돕니다 (렌더 스레드가 아니라 메인 스레드가 병목). 물리 14.6 ms (그중 PhysX 계산 2 ms 남짓), 렌더 제출 · 대기 (`UsdContext hydraRender`) 9.2 ms, OmniGraph 6.7 ms (순찰 Carter TF 4.9 ms + QoS 파이썬 노드 0.7 ms), 라인 런타임 파이썬 (`ScriptManager._on_stage_update`) 5.6 ms, 물리 스텝 파이썬 2.3 ms. 물리 스텝 12 번 (시뮬레이션 0.2 초) 마다 `[IsaacSim] IsaacSensor::onPhysicsStep` (IMU · 접촉 센서 플러그인) 이 31 ~ 35 ms 멈춥니다 (평소 0.4 ms, 늘 짝수 스텝, Carter RTX 라이다 스캔 발행 2 ms 뒤). 이것만 빼도 27 프레임/초입니다. 이 플러그인은 IMU prim 이 하나라도 있으면 그 부모 강체의 속도를 스텝마다 읽고 (GPU 뷰면 CUDA 동기화) 멈춤은 그 자리입니다. 반입 라인의 IMU 는 Carter 의 5 개뿐이라 `nova_carter/ros_graph_trim.py` 가 TF 와 함께 비활성으로 둡니다 (`INTAKE_PATROL_TRIM`). 20:22 실행 (TF 덜어내기 + IMU `enabled=False`): 28 ~ 31 프레임/초, 트레이스 29.8 프레임/초 (33.6 ms), OmniGraph 6.7 -> 1.8 ms. `enabled=False` 로는 강체 뷰가 남아 멈춤이 그대로 (4.2 ms/프레임) 여서 비활성으로 바꿨습니다 (아직 실행으로 확인 안 함). 광전 센서 83 개 (`RangeSensor`) 는 스텝마다 0.47 ms 로 작습니다 (위치 측정 커튼은 이미 잴 때만 켬).
- 순찰 Carter 의 앞 2D 라이다를 PhysX 광선 라이다로 바꾸는 선택(`INTAKE_PATROL_LIDAR=physx`, 기본 `rtx`)은 쓸 수 없습니다: 라이다 자리가 Carter 충돌체 안이라 광선이 모두 0.05 m 에서 맞습니다 (2026-12-16 확인, `nova_carter/README.md`).
- ROS 2 제어 받기(`ros_control.SimControlLink`)는 단일 스레드 executor 두 개(토픽 · 투입 서비스)가 메시지가 올 때만 깹니다. 예전의 `MultiThreadedExecutor` + `spin_once(0.05)` 순환은 실행 중인 콜백 그룹의 메시지를 계속 준비됨으로 보고 헛돌아 한 코어의 35 % (초당 1256 번 깸)를 쓰며 메인 스레드와 GIL 을 다퉜습니다.
- Cam2 픽업 확인 · 팔레트 위 모니터 카메라의 렌더 제품은 첫 촬영 때가 아니라 재생을 시작할 때 만들어 꺼 둡니다 (`pickup_camera.prepare_triggered`). 재생 중에 만들면 그 프레임이 한 번 크게 멈춥니다. 순찰 돛대 카메라도 순찰을 준비할 때 만듭니다 (`PatrolRuntime.prepare_capture`).
- 찍을 때만 쓰는 카메라의 렌더 제품을 재생 중에 켜고 끄지 않습니다 (`INTAKE_CAPTURE_VIEWS=shared`, 아래 "찍을 때만 쓰는 카메라").
- (기본 끔) 미리 만들어 바닥 아래에 숨긴 드럼의 강체를 꺼낼 때까지 끄는 선택 (`INTAKE_POOL_STATIC=on`, `rigid_park.pool_static` · `set_body_enabled`). `omni.physx.fabric` 은 kinematic 강체의 자세도 물리 스텝마다 Fabric 에 쓰므로 (Isaac Sim 기본), 움직이지 않는 70 개도 프레임마다 두 번씩 Fabric · 렌더 동기화로 넘어갔습니다. 강체를 끄면 PhysX 에서 정적 물체 (충돌체는 그대로) 가 됩니다. 꺼낼 때 (`line_runtime._unpool`) 다시 켜면 PhysX 가 옮긴 자리에서 kinematic 으로 새로 만들고, 투입할 때 예전처럼 동적으로 바꿉니다. 2026-12-16 19:24 실행 (켬) 에서 라인 구간 물리가 프레임당 12.4 → 18.5 ms 로 늘고, 물리 50 ms 넘는 튐 (약 70 ms) 이 꺼낸 드럼 수만큼 늘어 (드럼 2 개 분당 8 번 → 13 개 30 번, 예전 실행은 0 ~ 1 번) 기본을 껐습니다 (원인은 확정 못 함: 같은 실행에서 늘 켜 둔 뷰도 늘었음).

#### 찍을 때만 쓰는 카메라 (`INTAKE_CAPTURE_VIEWS`)

예전에는 검사 카메라 · 재포장 상단 카메라 · ARM #3 손목 카메라 · Cam2 · 적재 모니터 카메라 · 순찰 돛대 카메라가 카메라마다 렌더 제품을 두고 찍을 때만 켰습니다 (`hydra_texture.set_updates_enabled`). 그런데 Kit 은 켤 때 뷰포트를 새로 만들고 끌 때 지웁니다 (Kit 로그 `UsdContext::createViewportImpl` · `destroyViewport`). 그때마다 렌더러가 모든 뷰 (화면 뷰포트 · 순찰 Carter RTX 라이다 · 카메라) 의 배치를 다시 잡고 (`rtx.multigpumanager` 의 `switching to 1x1 layout`) RTX 라이다 센서를 다시 초기화해 (약 100 ms) 렌더가 한 번에 약 150 ms 멈추고, 화면 뷰포트의 시간 누적이 끊겨 화면 밝기가 한꺼번에 바뀌었습니다. 2026-12-16 21 분 실행에서 켜고 끄기 394 번 (켬: 순찰 돛대 71 · 검사 47 · 재포장 18 · Cam2 12 · 적재 모니터 11 · ARM #3 5), 파이썬 몫이 10 ms 안인 프레임 튐 301 번 중 190 번이 켜고 끈 프레임이었고 (아무 때나는 5 %), 뷰포트 화면 기록 (8 × 8 칸 밝기, 60 Hz) 에서는 켜고 끈 18 번 모두 0.3 초 안에 화면 칸 절반 넘게 밝기가 바뀌었습니다 (아무 때나는 8 %).

`INTAKE_CAPTURE_VIEWS=shared` (`intake_line.sh` 기본) 는 재생 중에 렌더 제품 수를 바꾸지 않습니다.

- 검사 카메라 (Cam1 · 입구 D455): 계속 렌더합니다 (`INTAKE_CAMERA_GATING=off`). 영상은 GPU 에 두고 찍을 때만 CPU 로 가져옵니다 (`INTAKE_CAMERA_DEVICE=cuda`).
- 나머지: 해상도가 같은 카메라끼리 켜 둔 렌더 제품 하나 (`facility/capture_views.SharedView`) 를 함께 쓰고, 찍을 때 그 렌더 제품의 카메라만 바꿉니다 (`UsdRender.Product` 의 camera 관계). 찍지 않을 때는 아무것도 보이지 않는 주차 카메라 (`/World/CaptureViews/Park`, 시설 아래 1 km, 클리핑 2 cm, 세션 레이어) 를 가리켜 렌더 몫을 줄입니다. 지금 묶음은 1280 × 720 (재포장 받침 · 적재 · 덮개 받침), 1280 × 800 (ARM #3 손목 · 순찰 돛대), 512 × 512 (Cam2), 800 × 600 (적재 모니터 A · B) 네 개입니다. 한 렌더 제품은 한 번에 한 카메라만 찍고, 다른 카메라가 쓰는 중이면 기다립니다 (보통 몇 프레임). 카메라를 바꾼 뒤 기다리는 프레임 수 (`repack_camera.yaml` 의 `warmup_frames`, `TriggeredFrame.WARMUP`) 는 예전과 같습니다. annotator 는 GPU 에 둡니다 (`INTAKE_CAPTURE_DEVICE`, 기본 `cuda`).
- 캔버스 (`INTAKE_CAPTURE_CANVAS=1280x800`, `intake_line.sh` 기본): 위 네 묶음을 1280 × 800 렌더 제품 하나로 모읍니다. 렌더러는 카메라 prim 의 가로 · 세로 조리개를 그대로 쓰므로, 찍는 동안만 그 카메라의 조리개를 캔버스에 맞춰 키우면 (가로 × 1280 / w, 세로 × 800 / h, 세션 레이어) 픽셀 하나의 화각과 광축이 그대로여서 캔버스 가운데 w × h 가 원래 해상도로 렌더한 영상과 같습니다 (`CanvasCrop`, 놓을 때 조리개를 되돌림). 1280 × 800 카메라 (ARM #3 손목 · 순찰 돛대) 는 조리개를 바꾸지 않습니다. 카메라 하나씩만 찍으므로 기다림이 늘 수 있습니다 (요약의 `waits`). 실행으로는 아직 확인하지 않았습니다 (잘라 낸 영상이 예전과 같은지, 늘 켜 둔 뷰 3 개를 줄여 얻는 프레임 속도).
- 늘어난 몫: 계속 렌더하는 뷰가 6 개 (검사 2 + 묶음 4, 캔버스면 검사 2 + 1) 늘어납니다. 주차 중인 묶음은 그릴 것이 없어 GPU 몫은 작지만 뷰마다 렌더 스레드 (CPU) 몫은 남습니다. 예전 측정 (2026-12-14, 창 없이, annotator CPU 복사): 카메라 없음 58 ~ 60 프레임/초 (상한 60), Cam1 1280 × 800 하나를 매 프레임 렌더 50 ~ 51. 켜고 끄기를 없애 얻는 것 (튐 · 깜빡임) 과 이 몫은 아직 함께 재지 않았습니다. 예전대로는 `INTAKE_CAPTURE_VIEWS=toggle`. 2026-12-16 19:24 실행 (묶음 4 개, 검사 카메라 늘 켬, `INTAKE_POOL_STATIC=on`) 은 재생 중 `createViewportImpl` 0 번 · 되돌아오는 깜빡임 0 번이었지만 라인 구간 프레임/초 중앙이 28 → 22 로 떨어졌습니다 (18:29 `toggle` 실행 대비).
- 확인할 것: Kit 로그 (`~/.nvidia-omniverse/logs/Kit/Isaac-Sim Full/5.1/kit_*.log`) 에서 재생 중 `createViewportImpl` · `destroyViewport` 줄이 더 나오지 않아야 합니다. 성능 줄의 프레임/초와 프레임 튐 수를 `toggle` 과 견줍니다. 실행 요약 (`intake_line_run.json`) 의 `capture_views` 에 렌더 제품마다 찍기 시작한 횟수 (`claims`) · 다른 카메라를 기다린 프레임 (`waits`) · 찍다 만 요청을 내보낸 횟수 (`evictions`) 가 남습니다.

위 측정값(커튼 · 잠들기 적용)은 line 48 ~ 56, pack 43 ~ 48, lid 37 ~ 51, bolts 29 ~ 34 프레임/초입니다. 캡티브 볼트(`Keepers`), 덮개 고정(`weld_lid_on`), 속도 쓰기 끄기, 덮개 적층 · 카메라 볼트 맞추기, 투입 버퍼는 그 뒤에 넣었고 **아직 실행으로 확인하지 않았습니다.**

Fabric 비교 (2026-12-15, 43.2 × 24 m 맵의 전체 라인 `--control local --drums 10`, 창 띄움, 10 초 줄 65 개씩, 같은 seed):

| | 프레임/초 | 프레임 ms | 물리 ms | 그 밖의 update ms | 스텝 파이썬 ms |
| --- | --- | --- | --- | --- | --- |
| USD 되쓰기 (off) | 39.1 (처음 45 -> 끝 34) | 26.2 | 10.1 | 15.2 | 3.8 |
| Fabric (on) | 43.3 (처음 50 -> 끝 38) | 23.7 | 11.0 | 11.8 | 4.4 |

두 실행 모두 시간이 갈수록 물리(드럼 · 오버팩 · 볼트가 쌓임)와 스텝 파이썬(`step:repack>lane` · `step:repack>seal`)이 늘어 느려집니다.
가끔 크게 튀는 프레임은 Fabric 과 상관없이 한 프레임 안에서 무거운 파이썬을 한 번에 돌리는 곳입니다:
투입 버퍼가 드럼 20 개를 한 번에 만듦 (1.0 ~ 1.4 s), ARM #2 가 드럼 · 덮개를 집기 시작할 때의 궤적 계획 (230 ~ 350 ms),
ARM #1 이 드럼을 집기 시작할 때의 궤적 계획 (170 ~ 250 ms, `plan_arm1_palletize` 가 직선 구간 IK 를 89 번 풂, Isaac Sim 밖에서도 140 ms),
빈 팔레트 보충 계획 (350 ms), ARM #3 손목 카메라의 볼트 머리 검출 (120 ~ 135 ms).
이 가운데 궤적 계획과 볼트 머리 검출은 그 뒤 프레임 밖으로 옮겼습니다 (아래 두 항목).

- **궤적 계획** (`plan_worker.py`): ARM #1 적재 · 빈 팔레트 보충, ARM #2 드럼 넣기 · 덮개의 `plan_*` 를 메인 스레드에서 부르지 않고 맡긴 뒤
  프레임마다 답이 왔는지만 봅니다 (기다리는 동안 그 로봇은 바쁜 것으로 둠).
  - ROS 2 제어 (`--control ros`, `arm1` · `repack`) 면 먼저 **경로 계획 노드**에 맡깁니다 (`<namespace>/plan/request` → `plan/result`, 아래 ROS 2 제어).
  - 노드가 없거나 `plan_timeout_s` (10 s) 안에 답이 없으면, Isaac Sim 이 재생을 시작할 때 띄운 **계산 프로세스** (Isaac Sim 의 파이썬, 표준 입출력 파이프) 가 계산합니다. `--control local` 은 처음부터 이쪽입니다.
  - 계산 프로세스도 못 쓰면 (`INTAKE_PLAN_WORKER=off` 포함) 예전처럼 메인 스레드에서 계산합니다.
  - 요약의 `plans`: 노드 · 계산 프로세스 · 메인 스레드에서 한 수 (`ros`, `worker`, `local`), 시간 초과 (`ros_timeouts`), 노드의 Lula · DLS IK 수 (`ik_lula`, `ik_dls`), 계산 · 기다린 시간.
- **볼트 머리 검출**: ARM #3 손목 카메라 (`lid_seal_runtime.detect_bolts`) 와 받침 위 덮개를 보는 상단 카메라 (`repack_camera_usd._estimate_lid`) 의
  깊이 → 점 → 허프 원 계산을 스레드에서 합니다 (`background.py`).
  - 메인 스레드는 영상 · 카메라 자세만 읽어 넘기고, 다음 프레임부터 끝났는지 봅니다. 깊이 잡음도 그 스레드에서 더합니다 (시드는 메인 스레드에서 뽑음).
  - 손목 카메라는 덮개 근처 화소만 점으로 바꿉니다 (`repack_camera.bolt_window`: 덮개 원기둥이 맺히는 범위. 결과는 영상 전체와 같음).
  - 걸린 시간은 기록의 `detect_ms` 에 남습니다.

구간별 파이썬 시간: `line_runtime._instrument` 가 하위 부분의 `update` · `physics_step` 을 감싸 (`perf_probe.SECTIONS`) 10 초 줄 끝에 프레임당 평균이 큰 구간을 붙이고, 프레임이 `INTAKE_PERF_HITCH_MS` (기본 100 ms) 를 넘으면 그 프레임의 구간을 따로 알립니다. 가비지 컬렉션이 멈춘 시간도 `gc0` · `gc1` · `gc2` 로 나옵니다. 요약의 `fps.python_ms_per_frame` · `fps.hitches` 에도 남습니다.

```
[intake] 성능: 24 프레임/초 (...) | 파이썬 ms/프레임: step:all 6.1, repack 4.0, repack>seal 3.2, arm1 2.5, ... | 튐 2 번 (최대 340 ms)
[intake] 성능: 프레임 튐 340 ms (pack, 물리 12 ms / 2 스텝, 파이썬 ms: repack 310.2, repack>overpack 305.0, ...)
```

- 구간 이름: `step:` 은 물리 스텝마다 도는 것 (`step:all` = 스텝 파이썬 전체), `>` 는 앞 구간 안에서 도는 것 (앞 구간 시간에 들어 있음). `arm1` (ARM #1 · `arm1>forklift`), `repack` (`>overpack` 오버팩 셀 · ARM #2, `>seal` 덮개 · ARM #3), `decon`, `inspection`, `monitor_taps`, `monitor_live`, `ros` · `ros_io` (ROS 2 제어), `feed` · `make_drum` (드럼 만들기) 입니다.
- 파이썬 구간 합보다 `그 밖의 update` 가 크게 남으면 그 나머지는 Kit 쪽 (렌더 준비 · USD / Fabric 동기화 · OmniGraph) 입니다.

더 볼 때: `INTAKE_PERF_PROFILE=<파일>` (cProfile), `INTAKE_PERF_TRACE=<시작>:<길이>[:<주기>]` (Kit 프로파일러. `perf_probe.py` 머리말 참고). `intake_line.sh` 는 `INTAKE_PERF_TRACE` 가 있으면 Kit 을 프로파일러와 함께 띄워 창을 닫을 때 기록 폴더의 `kit_trace.json` (chrome trace) 에 남깁니다. 예: `INTAKE_PERF_PHASE=line INTAKE_PERF_TRACE=60:5 bash intake_line.sh ...` (라인이 시작되고 60 초 뒤 5 초).

요약의 `repack.cell.seal`: `units`, `sealed`, `drop_released`, `drums_straightened`, `lid_by_arm2`, `lid_by_stand_in`, `lid_retries`, `simplified`, `bolts`, `bolts_seated`, `max_head_error_mm`, `fps`, `records` (오버팩마다 볼트별 `seated`, `head_error_mm`, `seconds`, `stopped_by`, `torque_nm`, `jams`, `stop_trace`), `errors`. `repack.cell.camera`: 상단 카메라가 찍은 장수와 추정 기록. `repack.cell.records` 의 드럼마다 `tool_yaw_deg`, `place_shift_mm`, `footprint_margin_mm`, `pick_lower_mm`.

## 맵

시설 설정 `facility/config/facility_zones.yaml` (43.2 × 28 m). 라인 · 검사 카메라 · 재포장 셀 · ARM #1 은 이 파일에서 자리를 읽으므로 따로 옮기지 않습니다. 시설 USD 는 시설 코드 · 설정이 바뀌면 처음 실행에서 다시 내보냅니다.

- 1.2 배 맵 (43.2 × 24 m): 본선 y 15.85 → 20.00, 우회 터널 11.85 → 16.0 m, 핫셀 [7.20, 1.40, 14.50, 8.50], ARM #2 (10.30, 4.85), 덮개 받침 (10.30, 6.85), 출구 도크 (15.65, 5.20).
- 순찰 개편 (project `fe9a5ee` · `8c813c9` · `98ea639`): 순찰 에어록(x 40.32 → 29.20) · 동쪽 교차 통로 · 임시 거치 B · 저장 구역(A 에 팔레트 2 개, A1 은 2 단, B 에 1 개 2 단, 바닥 구획 4 칸씩)이 바뀌었습니다.
- 북쪽 4 m 확장 (minjin `63fa90c` · `99a0015` · `783074a` 의 맵 부분, 2026-12-16): 시설 43.2 × 28 m. 본선 · Cam1 · Cam2 · ARM #1 · 적재 자리(Load A (13.60, 22.45) · Load B (15.60, 22.45)) · 보충 스택(16.30, 24.15)이 y 20 → 24 로, 우회 터널과 제염 분기는 4 m 길어졌습니다. 순찰 대기 자리와 북쪽 홀 경유점, 저장 칸 · 바닥 구획도 4 m 북쪽입니다. 북벽에서 보충 스택 자리로 빈 팔레트 공급 벨트(`conveyors.pallet_supply`)가 들어왔습니다.
  - (2026-12-16 project `cf7ed46` 반영) 이 라인도 공급 벨트를 씁니다: 벨트는 켜 두고 끝의 모형 팔레트(`SupplyBeltPallet`)만 끄고, 그 자리에 강철 팔레트를 놓습니다 (아래 "팔레트 교체" 3).
- 제염 부스 · 핫셀 옮김 (2026-12-16): 제염 부스 [4.40, 5.40, 7.50, 9.20] · 핫셀 [7.50, 1.40, 15.80, 9.50] (8.30 × 8.10 m). 두 부스를 동쪽으로 0.30 m 옮겨 제염 벨트(x 5.10 · 6.35)의 셔터 개구부가 부스 북쪽 벽 가운데에 오게 했고 (전에는 통과 개구부 동쪽 벽이 2.5 cm), 핫셀은 동쪽 · 북쪽으로 1 m 씩 넓혔습니다. 핫셀 안 장비(받침 · ARM #2 · ARM #3 · 덮개 받침 · 적재 지점)는 그대로이고, 벽에 붙은 우회 터널 셔터 (x 7.50) · 출구 에어록 (x 15.80) · 출구 도크 (x 16.95) 는 벽과 함께 옮겼습니다. 출구 벨트가 길어져 체결 정지 지점이 출구 문에서 멀어졌으므로, 풀린 오버팩은 문을 기다리지 않고 바로 갑니다 (문은 다가갈 때 열림).
  - minjin 의 지게차 변경(RTX 센서 · 계획기 · 순찰 양보 · 저장실 빈 채로 시작 · `sim_runner` 의 저장 순서)은 넣지 않았습니다. 지게차는 Forklift C 기종에 우리 목적지 주행(`forklift_c/goal_nav`)을 씁니다 (아래 "팔레트 교체").
  - **검사 기준은 4 m 확장 전의 맵에서 모은 것입니다.** 카메라는 벨트와 함께 옮겨졌지만 천장 조명과 배경이 달라졌으므로, 판정이 흔들리면 `--calibrate-only` 로 다시 모읍니다.

## 팔레트 교체

`build_intake_line.py --forklift` (`INTAKE_FORKLIFT=on`, 기본). 팔레트 교체를 대역 대신 Forklift C 와 ARM #1 이 합니다.

- **ARM #1**: 위의 "팔레타이저" (장착 각도, 쉬는 자세, J1 순서). 적재 자리 Load A · Load B (13.60, 22.45) · (15.60, 22.45) 는 바닥에 놓인 강철 팔레트 (`steel_pallet_v2.py`: v2 갈고리 진입구 4 개, 다리를 0.16 m 높여 윗면 0.31 m, Forklift C 포크 구멍 0.014 ~ 0.258 m)이고, 대기 중에는 키네마틱 강체에 윗면(`Deck_*`)만 충돌합니다.
- **라벨 방향**: 팔레트에 놓은 드럼은 라벨이 바깥을 봅니다 (북쪽 두 자리 2 · 3 = 북, 남쪽 두 자리 0 · 1 = 남). 픽업 지점에서 드럼 자세로 라벨 방위(에셋 customData `drum.label_face_deg`)를 읽어 (`palletizer.label_world_deg`) 이송 중에 돌립니다 (`DualFanucSafetyPlanner.label_outward_turn`, 계획 프로세스에 `tool_yaw_deg` · `place_turn_deg` 로 넘김). 갈고리는 90 도마다 같으므로 집을 때 공구를 미리 틀어 두어 놓을 때 공구 각도는 평소와 같습니다. 든 드럼이 도는 속도(J1 + J6)는 `LOAD_SPIN_PEAK_DEG_S` (25 도/s), 손목 J6 은 `J6_PEAK_DEG_S` (60 도/s) 로 묶습니다.
- **지게차**: NVIDIA Forklift C (`/World/Robots/ForkliftC`, 관절 바퀴 4 · 뒷바퀴 조향 2 · 리프트 1). 주행은 `forklift_c/goal_nav` 를 그대로 씁니다: 이름 붙은 목적지 -> Hybrid A* (차체를 원 6 개로 덮어 격자에서 검사) -> MPC 추종 + 속도 PID (`isaac_plant.ForkliftCPlant` 가 바퀴 · 조향 · 리프트 관절에 씀). 계획은 스레드에서 돌고 (최대 몇 초), 그동안 지게차는 섭니다. 제어는 `nav.control_dt_s` (30 Hz) 마다입니다. 이 계산 (격자 · 임무 단계 · 계획 · 추종 · 양보) 은 `forklift_drive.ForkliftDriver` 하나에 있고, `--control ros` (`forklift`) 면 ROS 2 노드 `forklift_node.py` 가 돌립니다 (아래 "ROS 2 제어").
  - **격자**: AMR 지도 (`facility_zones.yaml` 에서 만든 것과 같은 규칙, `nuclear_fleet_nav.map_generator`, ARM #1 안전 펜스의 막힌 변 · 볼라드 포함) + 이 USD 의 충돌체 상자 (`nav.stage_skip` 의 드럼 · Nova Carter · ARM #1 팔은 뺌) + 적재 자리 · 저장 칸 · 보충 자리의 팔레트 + 순찰 Nova Carter. 팔레트 공급 컨베이어(`pallet_supply`)는 이 라인도 쓰므로 격자에 그대로 둡니다 (`nav.amr_clear: []`).
  - **포크 다루기** (`goal_nav/pallet_ops.py`, `handling`): 팔레트 앞 `standoff` 에 서서 -> 포크 끝이 팔레트 가운데 `hold_x_m` (1.55 m) 에 올 때까지 곧게 밀고 들어감 (방향 · 옆 어긋남 보정) -> 리프트 `lift_contact_m` -> `carry_lift_m` 로 들고 -> 적재 자리(Load A · B)에서는 들어온 방향 그대로 `nav.load_dock_exit_m` (2.50 m) 곧게 후진해 펜스 · 라이트 커튼 밖으로 나온 뒤 (`pallet_ops.exchange_steps` 의 `exit_m`) -> 내려놓을 자리까지 실은 차체 (앞이 팔레트 끝까지) 로 계획 -> 내려놓고 곧게 뒤로 빠짐. 좁은 자리에서 차체 덮개 원이 벽에 닿아 계획이 시작되지 못하면 고정 조향 호로 먼저 빠져나옵니다 (`arc_escape`).
- **팔레트 교체** (`forklift_cell.py`):
  1. 팔레트 4 자리가 차고 `exchange_after_s` 뒤 교체 임무(`EXCHANGE_A` · `EXCHANGE_B`)를 냅니다. 저장 칸(`forklift_cell.storage_slots`)은 차례로 씁니다: 시설 설정에 바닥 구획선(`floor_slot_markers_xy`)이 없으면 등급 구역의 `slots_xy` 4 칸, 있으면 모형 팔레트(`slots_xy`)가 없는 구획 중 열마다 통로에 가장 가까운 구획입니다. 지금 맵에서는 A (32.50, 21.85) · (35.20, 21.85), B (37.50, 21.85) · (40.20, 21.85) 를 씁니다. 저장 칸에는 `storage_fork` (+y, 북쪽을 보며) 로 내려놓습니다.
  2. Forklift C 가 적재 자리에 들어가 팔레트를 드럼째 들고 (`PICK_DOCK_PALLET`), 청정 자동문(`clean_auto_door`: 7 m 안에 오면 열고, 3.6 m 안에서 다 열리기 전이면 섬. 이 USD 에서는 문짝 충돌체를 끔)을 지나 저장 칸에 내려놓고 (`DROP_AT_STORAGE`) 대기 자리(`robots.forklift_b.home_xy`)로 돌아갑니다. 팔레트 묶음은 키네마틱으로 포크를 따라 옮기고, 내려놓을 때 0.25 m 격자 · 90 도 방향으로 맞춥니다. 저장 칸이 다 찬 뒤 다시 쓰는 칸은 교체 명령을 낼 때 먼저 있던 팔레트를 치웁니다 (`storage_clear`, 바닥을 다시 쓰면 그 위 2 층도).
  - **저장 칸 장부 → 순찰 점검 목록**: ROS 2 제어 (`forklift`) 면 지게차 셀이 저장 칸 장부 (칸 · 층 · xy · 드럼 일련번호와 팔레트 기준 자리, Q1 오버팩) 를 `forklift/storage` (latched, 바뀔 때와 5 초마다) 로 보내고, `nuclear_manager` 가 시설 모형 팔레트에 더해 `/patrol/manager/slot_manifest` 로 발행합니다. 전에는 이 토픽을 아무도 내지 않아 순찰이 `facility_zones.yaml` 의 모형 칸만 보고, 지게차가 놓은 칸 · Q1 오버팩은 장부에 없었습니다. 로컬 제어 (`--control local`) 에서는 보내지 않습니다.
  - **2 층 적재** (`nav.storage_stack`, project `c7d0831` 과 같은 순서): 칸 0 바닥 → 칸 0 2 층 → 칸 1 바닥 → 칸 1 2 층 → (다 차면) 칸 0 부터 다시 (`forklift_cell.choose_position`, ROS 2 제어면 `nuclear_manager` 의 같은 이름 함수가 `forklift/request` 의 `levels` · `occupied_levels` 로 고름). 2 층은 칸 `standoff_m` (1.80 m) 앞에 서서 리프트를 1.45 m (아래 팔레트 윗면 0.31 + 드럼 0.884 + `lift_contact_m` 0.14 + `clearance_m` 0.12) 로 올리고 (`STACK_OVER`), 곧게 들어가 리프트를 1.194 m 로 내려 아래 드럼 위에 얹은 뒤 (`DROP_AT_STORAGE` 의 `level` 1) 포크를 빼고 리프트를 내립니다. 들어가고 빼는 구간은 격자를 보지 않는 CREEP 입니다. 실은 팔레트는 `STACK_OVER` 뒤 아래 드럼 위 (rest) 아래로 내려가지 않게 그립니다. 운동학 모형으로 시설 격자 위에서 2 층 교체를 끝까지 돌렸고 (`tests/test_forklift_cell.py`), Isaac Sim 에서는 아직 (Forklift C 리프트 1.45 m · 높이 든 채 들어가기) 확인하지 않았습니다.
  3. 팔레트가 떠난 적재 자리에는 ARM #1 이 팔레트 공급 컨베이어 끝 (`arm1_pallet_stack` (16.30, 24.15), 벨트 윗면 `floor_z_m` 0.562 m, 처음 1 장)의 빈 팔레트를 옮겨 놓습니다 (`facility_arm_controller.plan_arm1_pallet_refill`: 팔레트 윗면이 TCP 아래 `pallet_top_tcp_m` 0.189 m, 시험 들기 · 높은 호 · J1 속도 제한). 맨 위 팔레트만 동적 강체로 바꿔 v2 갈고리 4 개의 접촉으로 집습니다 (공구에 붙이지 않음, v1 그리퍼면 시작하지 않음). 100 mm 시험 들기에서 6 cm 넘게 올라오지 않거나 3 도 넘게 기울면, 또 내려놓은 자리가 적재 자리에서 5 cm · 높이 3 cm 넘게 벗어나면 보충한 것으로 치지 않고 팔레타이저를 멈춥니다 (`Palletizer._refill_failed`, 대역이 대신 놓지 않음). 빈 팔레트는 55 kg 이라 상하 직선 이동을 1.6 배 (`refill_line_speed_scale`, 접촉 직전 0.05 m/s 구간 · 시험 들기는 그대로), 선회를 10 s (`refill_transfer_s`) 로 합니다. 라이트 커튼 A · B 가 모두 빈 뒤 `refill_clear_s` (1 s) 가 지나야 시작합니다.
     놓은 팔레트가 적재 자리에 서면 (물리 자세 그대로 등록) 공급 컨베이어 입구(북벽 투입구)에서 새 팔레트를 하나 만들어 0.45 m/s 로 끝까지 보냅니다 (`ForkliftCell._start_supply_feed` · `_step_supply_feed`). 픽업 자리에는 벨트 윗면 높이의 정적 받침(`SupplyPickupSupport`, 보이지 않음)을 둡니다.
  4. 새 팔레트가 서면 그 등급의 자리 장부를 비우고 다시 채웁니다. 그동안 그 등급 드럼은 픽업 지점에서 기다립니다 (다른 등급은 계속).
  5. 먼 빈 팔레트 더미(`empty_pallet_stack`)에서 지게차가 가져오는 보충(`RESTOCK`)은 쓰지 않습니다 (`restock: false`). 코드는 남아 있어 `restock: true` 면 예전처럼 돕니다.
- **인터록 (뮤팅 라이트 커튼)**: ARM #1 둘레 안전 펜스(`facility/safety_fence.py`, 설정은 `facility_zones.yaml` 의 `cells.kuka_1_sorter.safety_fence`)의 지게차 출입구는 적재 자리마다 하나 (Load A · Load B, 폭 1.98 m) 이고 뮤팅 라이트 커튼이 있습니다. **커튼 A · B 중 하나라도 무언가를 감지하면(뮤팅 중 · 보호정지) ARM #1 은 제어 정지하고 새 작업을 시작하지 않습니다** (`ForkliftCell.curtain_stop`). 제어 정지 = IEC 60204-1 Stop Category 2: 궤적을 따라 0.16 s 동안 감속해 멈추고 (`facility_arm_controller.PROTECTIVE_STOP_RAMP_SEC`, 드럼을 든 선회 중이면 J1 이 약 3.6 도 더 돎), 두 커튼이 비면 같은 시간 동안 다시 가속합니다. 0.16 s 는 ISO 13855 안전 거리에서 정했습니다: 커튼 선 ~ ARM #1 작업 반경 끝 0.48 m, S = 2000 T + 8 (d - 14), 커튼 해상도 30 mm -> 0.176 s 에서 커튼 반응 약 15 ms 를 뺌. 비상정지 (`line_cmd` 의 `estop`) 는 그 자리에서 바로 멈춥니다.
- **출입 연동 (출입 요청 -> ARM #1 안전 자세 -> 진입 허가, `entry_gate.py`)**: 셀 수준 연동입니다 (실제의 셀 안전 PLC 와 AGV 직접 신호, 관제는 상태만 봄). 설정은 `config/forklift.yaml` 의 `entry_gate`.
  - Forklift C 차체가 커튼 선 바깥 `notice_depth_m` (6 m) 안에 들어오면 **출입 요청**: ARM #1 은 새 작업 (적재 · 빈 팔레트 보충, ROS 2 제어면 arm1 노드 작업을 `rejected` 로 돌려 `retry_s` 뒤 다시) 을 시작하지 않고 하던 일을 마쳐 대기 자세로 갑니다.
  - 지게차는 커튼 선 바깥 `hold_depth_m` (1.5 m, 바깥 뮤팅 센서보다 바깥) 에서 **허가가 날 때까지 멈춥니다** (주행 `hold`, 로컬 · ROS 2 주행 같음).
  - ARM #1 에 작업 · 궤적이 없으면 **진입 허가**: 지게차가 들어가 팔레트를 들고 나옵니다 (커튼은 뮤팅). 허가 뒤 지게차가 멈춤 구역 (커튼 바깥 1.5 m) 을 `clear_s` (0.5 s) 동안 벗어나면 ARM #1 이 다시 작업합니다 (나가는 지게차는 요청 구역을 다 벗어날 때까지 다시 요청하지 않음). 빈 팔레트 보충은 두 커튼이 빈 뒤 `refill_clear_s` (0.5 s) 에 시작합니다.
  - 상태는 `arm1/state` 의 `entry` (closed · requested · granted) 와 요약 `forklift.entry_gate` (요청 수, 허가까지 기다린 시간) 로 나옵니다. 뮤팅 라이트 커튼은 허가 없이 들어오는 것 · 사람을 막는 두 번째 방호로 그대로 둡니다.
  - 뮤팅: 커튼 선 바깥 S1 · S2, 안쪽 S3 · S4 (선에서 0.30 · 0.60 m) 중 이웃 두 센서가 0.05 ~ 10 s 차이로 차례로 가려지면 지게차로 보고 뮤팅합니다 (기둥 위 표시등 `MutingLamp_LoadA/B` 켬). 센서가 모두 풀리면 끝, 180 s 를 넘기면 보호정지. 뮤팅 없이 커튼이 가려지면 보호정지 (커튼이 빈 뒤 3 s 에 리셋하는 것은 시뮬레이션 대역, 실제는 펜스 밖 수동 리셋). 보호정지 동안은 ARM #1 이 하던 일도 멈춥니다 (`arm_lock`).
  - 판정은 매 프레임 Forklift C 차체 바닥 사각형 (USD 원점 기준 앞 `body_front_x_m` · 뒤 `body_rear_x_m` · 반폭, 짐을 실으면 짐 끝까지) 으로 합니다. `INTAKE_FORKLIFT_TRACK=<csv 경로>` 면 지게차 자세를 0.1 s 마다 적습니다. 비상 정지는 지게차 · 자동문에도 걸립니다.
- **순찰 로봇 양보**: 순찰 Nova Carter (아래 "순찰") 가 지게차 차체에서 `nav.others.body_clear_m` 안이거나 주행 경로 앞 `look_ahead_m` 안에 있으면 지게차가 서고, `replan_after_s` 뒤 Carter 를 장애물로 넣어 다시 계획합니다. Carter 쪽은 지게차가 임무 중이면 (`ForkliftCell.forklift_busy`: 지금 · 기다리는 임무가 있음) 제자리에서 서지 않고 가장 가까운 순찰 에어락 안으로 비켜 섰다가 (`REFUGE_FOR_FORKLIFT`) 지게차가 쉬면 순찰을 이어 갑니다 (`nova_carter/standalone_patrol_driver.py`). 쉬는 지게차가 2.6 m 안에 오면 예전처럼 섭니다. ROS 2 순찰(`--patrol ros`)에는 아직 넘기지 않습니다.
- **지게차를 못 쓰면** (USD 없음, 관절을 못 잡음, 임무 실패): 교체는 대역이 드럼을 지우고, 빈 팔레트는 ARM #1 이 그대로 놓습니다. 실패 이유는 요약의 `failed_missions` · `errors` 에 남습니다.
- **ROS 2 제어**: arm1 노드의 `exchange` 를 받으면 `started` 를 보내고 위 순서로 한 뒤, 새 팔레트가 서면 `exchanged` 를 보냅니다. `forklift` 를 넘기면 주행 계산은 `forklift_node.py` 가 하고 Isaac Sim 은 관절 구동 · 팔레트 옮기기 · 자동문 · 인터록만 합니다 (요약의 `drive` = ros).
- **요약**: `palletizer.forklift` (`forklift` = "Forklift C", `mission`, `completed_missions`, `failed_missions`, `exchanges`, `refills`, `restocks`, `overpacks_stored`, `overpacks_waiting`, `stack_left`, `storage`, `curtains`, `curtain_trips`, `curtain_events`, `records`, `errors`).
- Forklift C USD 는 `forklift_c/goal_nav/cache_forklift_c.py` 로 받은 사본 (`forklift_c/usd/nvidia_forklift_c/`, 약 500 MB, 커밋하지 않음) 을 상대 경로로 참조합니다. 없으면 NVIDIA 에셋 서버 주소 (Isaac Sim 5.1) 로 참조하므로 USD 를 만들 때와 열 때 인터넷이 필요합니다.
  6. **봉인된 오버팩 → 격리 저장 Q1** (`Missions.overpack`, `nav.overpack`): 재포장 셀 출구 도크 (16.95, 5.20, 롤러 윗면 0.25 m) 에 선 오버팩을 지게차가 동쪽에서 서쪽으로 포크를 넣어 듭니다. 도크 앞에 서면 (`OVERPACK_READY`) 오버팩 묶음 (팔레트 · 몸체 · 덮개 · 볼트 · 드럼) 의 강체를 지금 자세 그대로 kinematic · 충돌 끔으로 굳히고, 레인 끝 막음판 (`ARM2_OverpackCell/Lane/Guides/ExitEnd`, z 0.25 ~ 0.40 m 로 포크 높이) 의 충돌을 끕니다 (계획 격자에서도 뺌). 포크를 입구 높이 (`entry_lift_m` 0.19) 로 올려 넣고 (`PICK_OVERPACK`) `carry_lift_m` 0.35 로 들어 `dock_exit_m` 1.5 m 곧게 후진한 뒤, 격리 자동문 (`quarantine_auto_door`, 청정 자동문과 같이 다가가면 엶) 을 지나 Q1 뒷줄 칸 (`slots_xy` [33.20, 9.00] · [35.60, 9.00]) 에 북쪽으로 1.0 m 들어가 내려놓고 (`DROP_OVERPACK`, 막음판 충돌을 다시 켬) 대기 자리로 돌아갑니다. 앞줄 (y 6.2) 은 쓰지 않습니다: 놓으면 포크를 뺀 자리가 놓은 팔레트와 남벽 (y 0.8) 사이에 끼어 돌아 나오지 못했습니다. 묶음의 강체는 `rigid_park.write_pose` 로 세계 자세를 씁니다 (`forklift_cell._rigid_bundle` · `_move_rigid`). ROS 2 제어면 `forklift/request` 의 `overpack` 으로 `nuclear_manager` 가 칸을 고릅니다. 칸이 다 찬 뒤 다시 쓰는 칸의 이전 오버팩은 치웁니다 (반출 대역).
- 안전 펜스 기둥 · 볼라드의 충돌은 기둥마다 상자 하나입니다 (`facility_builder._build_arm1_safety_fence`). 예전처럼 합친 Mesh 에 충돌을 붙이면 계획 격자 (충돌체마다 AABB 하나) 가 펜스 사각형 전체를 막아, 2026-12-16 실행에서 교체 A 가 "목적지 자세에서 차체 둘레 여유 0.00 m" 로 실패하고 대역으로 넘어갔습니다. 시설 USD 를 다시 만들어야 적용됩니다 (`intake_line.sh` 가 facility_builder 가 바뀐 것을 보고 다시 만듦).
- **확인한 것 · 아직인 것**: 시설 격자 · 이 USD 의 충돌체 상자 위에서 운동학 모형으로 교체 A · 보충 · 교체 B (+ 두 번째 칸) 임무를 끝까지 돌려 봤습니다 (내려놓은 자리 오차 0.014 m 안). 펜스를 넣은 지도에서 2.50 m 후진이 들어간 교체 A 를 운동학 모형으로 다시 돌렸습니다 (`tests/test_forklift_cell.py`, `tests/test_forklift_drive.py`). 2026-12-16: 이 USD 의 충돌체 상자 (펜스 기둥 · 볼라드는 하나씩으로 바꿔 넣음) 위에서 교체 A → 오버팩 → 교체 B → 오버팩 네 임무를 운동학 모형으로 끝까지 돌렸습니다 (588 s). 오버팩 운반은 **Isaac Sim 실행으로 확인하지 않았습니다** (포크가 오버팩 팔레트 틈에 맞는지, 굳힌 묶음을 write_pose 로 옮길 때 덮개 고정 관절 · 볼트가 따라오는지). 공급 컨베이어 · v2 갈고리 보충 · 라이트 커튼 · 라벨 회전은 project 브랜치 `cf7ed46` 에서 옮긴 것으로, **이 라인(Forklift C)에서는 아직 Isaac Sim 실행으로 확인하지 않았습니다**. **Isaac Sim 에서는 아직 실행으로 확인하지 않았습니다**: 관절 부호 · 리프트 · 마찰, 포크가 팔레트 틈에 들어가는지, 실은 팔레트와 문 · 벽 사이.

## 순찰

`build_intake_line.py --patrol` (`intake_line.sh --patrol on|ros|off`, `INTAKE_PATROL`, 기본은 `--control ros` 면 ros, 아니면 on). project 브랜치의 순찰 로봇 코드 (`isaacsim/nova_carter/`, `ros2_ws/src/nuclear_fleet_nav`) 를 반입 라인과 함께 띄웁니다. 연결은 `nova_carter/intake_patrol.py` 입니다.

- **USD**: NVIDIA `Nova_Carter_ROS.usd` 를 `/World/Robots/NovaCarter` 에 참조해 `robots.patrol_carter.home_safe_xy` (29.00, 26.45) 에 세웁니다. 쓰지 않는 센서는 끄고, ROS 2 토픽은 `/nova_carter/*`, 마스트 카메라는 요청 때만 렌더합니다. 청정 저장 구역 드럼의 일련번호 라벨 그림은 `nova_carter/artifacts/intake_labels/` 에 쓰고 상대 경로로 참조합니다. 에셋 서버 주소가 필요해 USD 를 만들 때 인터넷이 필요합니다.
- **on (로컬 제어의 기본)**: Isaac Sim 안의 내장 순찰 (`standalone_patrol_driver.StandalonePatrolRig`): 청정 저장 구역 -> 순찰 에어록 -> 격리 저장 구역 -> 돌아옴. 선량 프로브 · 에어록 문 (`patrol_airlock_north` · `south`) · 비상 정지는 `patrol_runtime.PatrolRuntime` 이 맡습니다. 청정 자동문은 지게차 셀이 맡습니다.
- **ros (`--control ros` 의 기본)**: `/patrol/sim/*` 로 Nav2 와 순찰 노드 (`/patrol/{manager, navigator, inspector}`) 가 몹니다. `ros2 launch nuclear_intake intake.launch.py` 가 `nuclear_fleet_nav patrol.launch.py` 를 함께 띄웁니다 (`patrol:=false` 로 끔, `patrol_auto_start:=true` 기본). 순찰만 따로면 `ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol.launch.py auto_start:=true`. ROS 2 발행이 켜져 있어야 합니다 (`--no-ros` 와 함께 못 씀). Carter 는 Nav2 의 `cmd_vel` 로 움직이고, 지게차 양보 (지게차 쪽) 는 그대로 Carter 의 자리를 봅니다.
- **off**: Carter 를 넣지 않습니다 (바꿨으면 `--rebuild`).
- **요약**: `patrol` (`mode`, `ready`, `state`, `xy`, `errors`). 켜지 못하면 경고만 하고 라인은 그대로 돕니다.
- **아직 Isaac Sim 에서 실행으로 확인하지 않았습니다** (World 없이 반입 라인의 물리 단계에서 Carter 관절을 잡는 것, 에어록 문 열림, 지게차와 서로 비키기).

## 제염 루프

`build_intake_line.py --decon` (`INTAKE_DECON=on`, 기본, 재포장 라인이 필요).

제염 분기(둘째 분기)로 빠진 드럼을 분기 벨트 끝에서 지우지 않고 제염 부스로 보냅니다. 드럼은 처음부터 끝까지 동적 강체이고 벨트 표면 속도로만 움직입니다. 설정은 `config/decon.yaml`, 자리는 `facility_zones.yaml` 의 세척대(`enclosures.decon_booth.turntable_xy` (5.10, 6.40)), 통과 모듈(`popup_diverter_xy` (6.35, 6.40)), 본선 합류 자리(`intake_mainline.return_merge_xy` (6.35, 24.00)), 입구 · 통과 셔터(`gates.decon_intake_shutter` · `decon_pass_shutter`)를 씁니다.

```
제염 분기 벨트 끝 (5.10, 9.64) -> Intake (남쪽, 입구 셔터) -> Wash 세척대 -> 씻기 wash_s · 오염 지우기 -> 선량 다시 재기 measure_s
   합격 (< 2.0 mSv/h): Wash -> East -> Turn -> Return (북쪽 12.7 m, 통과 셔터) -> MainMerge (본선 끝 구간 벨트 위) -> 픽업 지점 -> ARM #1
   불합격 (>= 2.0):     Wash -> FailChute (남쪽, 부스 남쪽 벽을 지남) -> TunnelMerge (우회 터널 동쪽 벨트 위) -> 핫셀 받침 -> ARM #2
```

- **모듈** (Wash · Turn · MainMerge · TunnelMerge, 벨트 폭짜리 정사각 벨트): 드럼이 들어오면 가운데 앞 `stop_lead` (벨트가 서는 동안 가는 거리)에서 줄여 가운데에 세우고, 선 뒤에 표면 속도의 방향을 바꿔 내보냅니다 (서 있는 드럼은 그 방향으로 곧게 나감). 세척대는 한 번에 한 드럼만 받고, 차 있으면 다음 드럼을 Intake 끝에서 붙잡고 제염 분기 벨트도 세웁니다 (분기 입구를 지나는 드럼이 있으면 그 드럼이 벗어날 때까지 돎).
- **합류**: MainMerge · TunnelMerge 는 평소 놓인 벨트(본선 끝 구간 벨트, 터널 동쪽 벨트)와 같은 방향 · 속도로 돌고, 그 벨트의 충돌체와 레일은 그 자리만 비웁니다 (`decon_loop.with_merges`). 합류할 드럼은 앞 벨트(Return · FailChute) 끝에서 붙잡아 두었다가, 합류 모듈 상류 `merge_window_up_m` · 하류 `merge_window_down_m` 안에 본선 · 터널 드럼이 없을 때만 받아 가운데에 세운 뒤 놓인 벨트 방향으로 돌립니다. 본선에 합류한 드럼은 다시 본선 드럼이 되어 끝 구간 정지 · ARM #1 이 그대로 처리하고, 터널에 합류한 드럼은 재포장 라인(`RepackCell`)이 받습니다.
- **씻기 · 다시 재기**: `wash_s` 가 지나면 얼룩 그림을 입히기 전 그림으로 되돌리고 (`intake_inspection/contamination.remove_contamination`), `measure_s` 뒤 선량을 다시 잽니다 (`decon_loop.remeasure`: 실제 선량 × `residual_ratio` 에 게이트와 같은 계측 잡음, 드럼 번호 · 시드로 정해짐). 겉면 오염을 지워도 드럼 안의 선량은 그대로라 `residual_ratio` 는 1.0 입니다. 한도(`drum_specs.yaml` 의 `korad_surface_dose_limit_msvh`) 이상이면 불합격입니다. 불합격 경로를 보려면 `force_fail_drums` 에 드럼 번호를 넣습니다.
- **셔터**: 드럼 앞면이 셔터 `open_before_m` 앞에 오면 열고 뒷면이 `close_after_m` 을 지나면 닫습니다 (우회 터널 셔터와 같음). 시설의 셔터는 충돌체가 없는 그림입니다.
- **그림**: 충돌체는 보이지 않는 벨트 · 모듈이고, 그림은 따로 그립니다 (`draw_belts`): 부스 안 (시설 벨트 그림이 부스 북쪽 벽에서 끝남) 의 Intake · Return 끝, East, 세척대 (돌림판 · 분사 링) · 통과 모듈, 부스 남쪽 벽과 우회 터널 사이의 불합격 벨트를 시설 컨베이어 모양 (판 · 벨트 · 레일 · 다리) 으로 그립니다. 불합격 벨트가 지나는 부스 남쪽 벽 · 터널 북쪽 차폐벽 · 레일에는 개구부를 내고 (`fail_passage.cuts`), 벽 개구부에는 입구 셔터와 같은 셔터를 달아 불합격 드럼이 지날 때만 엽니다. 핫셀로 곧장 가는 시설의 불합격 컨베이어 그림 (`Decon_FailDirect_*`, 이름 끝 `*` 는 그 이름으로 시작하는 prim 모두) 은 이 USD 에서 끕니다. 뷰포트 카메라 `Views/DeconMerge` 가 본선 합류 자리를 봅니다.
- **기록**: 드럼 기록의 `line_exit` (분기 벨트 끝: 제염 드럼은 `decon`), `decon` (게이트 선량, 씻은 시각, 얼룩을 지웠는지, 다시 잰 선량, 합격 여부), 요약의 `decon_loop` (합격 · 불합격 · 잃은 드럼, 합류 횟수, 합류를 기다린 시간). 모니터의 `exit` 에 `decon`, `decon_dose_msvh` 를 실어 보냅니다.
- **ROS 2 제어 (`--control ros`)에서도 제염 루프를 사용합니다**. 제염 설비 내부의 세척·재측정·합류는 Isaac Sim의 `DeconCell`이 구동하고 본선·로봇팔 명령은 ROS 노드가 담당합니다. 본선 명령 단절·비상 정지 때 제염 벨트·모듈도 멈추고 세척 타이머를 동결합니다. 합격 드럼은 본선으로 돌아와 ARM #1에 전달되며 `decon_entered`·`decon_rejoined` 이벤트로 ROS 장부를 유지합니다.
- **아직 Isaac Sim 에서 실행으로 확인하지 않았습니다.** 특히 모듈에서 드럼이 가운데에 서는지 (마찰로 미끄러지는 양), 합류 모듈 위로 본선 드럼이 지날 때의 이음매, 부스 남쪽 벽 · 터널 덮개를 지나는 드럼의 모습.

## 검사 기준

`intake_inspection/config/inspection.yaml` 의 설정은 형상 채널 일반화 실험 (2026-12-15) 에서 채택한 것입니다. 기준은 `intake_inspection/models/weights/inspection/`, 모은 영상은 `artifacts/intake_inspection/calibration/`, 실행 영상은 `artifacts/intake_inspection/live/` 입니다.

- 기준 영상을 모을 때 드럼 자리를 흔듭니다 (투입 위치 ±5 mm, 방향 ±3 도, 찍는 위치 ±5 mm, `calibration.jitter`). 한 자리에서만 모은 기준은 ROS 2 제어처럼 드럼이 몇 mm 다른 자리에서 찍히면 정상 드럼도 형상 이상 -> 첫 분기로 보냈습니다.
- 형상 채널: Cam1 은 고역 잔차, 입구는 깊이 회색 그림. D455 깊이 잡음 사본을 하나씩 더 넣고, 임계값은 정상과 파손 점수 사이 (`threshold: gap`).
- 왜 바꿨는지 · 실험 결과: [../intake_inspection/README.md](../intake_inspection/README.md) 의 "형상 채널 일반화 실험". ROS 2 제어 실행에서 모은 드럼 20 개를 한 자리 기준은 5 개, 이 기준은 19 개 맞게 판정했습니다.
- **4 m 확장 맵에서는 다시 모아야 합니다** (2026-12-16): 지금 기준은 확장 전 맵 (본선 y 20.0) 에서 모은 것입니다. 확장 맵 (본선 y 24.0) 실행 64 개에서 파손 14 개는 모두 파손으로 갔지만, 정상 46 개 중 44 개가 겉면 오염으로 제염 쪽에 갔습니다. 입구 D455 색 영상이 약 14 % 어두워지고 배경 조명이 바뀌어 정상 드럼의 입구 색 점수가 임계값의 1.08 ~ 1.30 배가 됩니다 (기준을 모을 때 정상 최대 0.86 배). `intake_line.sh --calibrate-only` 로 다시 모읍니다.
- **`--calibrate-only`** · **`--calibrate`**: 로봇 · 지게차 · 재포장 · 제염 루프 없이 검사 구간만 있는 라인(`facility/facility_intake_line_calibration.usd`, `build_intake_line.py` 를 기능 인자 없이)을 창 없이 돌려 모읍니다. 기록은 `artifacts/conveyor_diverter/calibration/` 에 남습니다. `--calibrate` 는 모은 뒤 전체 라인을 이어서 띄웁니다.
- 지금 기준 (2026-12-16 에 옮긴 것) 은 4 m 확장 전 맵의 검사 구간 라인에서 모은 영상으로 만들었습니다. **아직 Isaac Sim 에서 지금 맵으로 실행해 확인하지 않았습니다.**

## ROS 2 발행 (기본 켬)

`intake_line.sh` 는 재생하는 동안 로봇 관절 상태와 검사가 찍은 사진을 ROS 2 로 보냅니다 (도메인 129, `--no-ros` 로 끔). 라인 제어를 ROS 2 에 맡기는 것은 아래 "ROS 2 제어" 입니다.

```bash
bash isaacsim/scene/conveyor_diverter/intake_line.sh                                   # 로봇 · 카메라 모두
bash isaacsim/scene/conveyor_diverter/intake_line.sh --ros-cameras cam1                # 카메라는 Cam1 만
bash isaacsim/scene/conveyor_diverter/intake_line.sh --ros-robots ARM2_Fanuc700E --ros-cameras none
bash isaacsim/scene/conveyor_diverter/intake_line.sh --no-ros                          # 보내지 않음
bash isaacsim/scene/conveyor_diverter/intake_line.sh --ros-domain 59                   # 도메인 바꾸기
```

| 토픽 | 메시지 | 보내는 때 |
| --- | --- | --- |
| `/ARM1_Fanuc700E/joint_states`, `/ARM2_Fanuc700E/joint_states` | `sensor_msgs/JointState` (팔 6 축 + 그리퍼 갈고리) | 재생 중 화면 프레임마다 |
| `/intake/cam1/rgb`, `/intake/entrance/rgb` | `sensor_msgs/Image` rgb8 | 검사가 장면을 찍을 때마다 한 장 (드럼마다 Cam1 3 장, 입구 1 장) |
| `/intake/cam1/depth`, `/intake/entrance/depth` | `sensor_msgs/Image` 32FC1 (영상 평면까지 m) | 위와 같음 |
| `/intake/cam1/camera_info`, `/intake/entrance/camera_info` | `sensor_msgs/CameraInfo` | 위와 같음 |
| `/clock` | `rosgraph_msgs/Clock` (시뮬레이션 시각) | 재생 중 화면 프레임마다 |

- **로봇**: `config/ros_bridge.yaml` 의 `robots.root`(`/World/Robots`) 아래에서 관절 로봇(ArticulationRootAPI)을 찾아, 그 바로 아래 prim 이름을 네임스페이스로 씁니다. 로봇을 USD 에 더하면 따로 적지 않아도 함께 나갑니다. 스테이지에 없는 로봇을 고르면 (`INTAKE_REPACK=off` 로 만든 USD 의 ARM #2 등) 건너뛰었다고 알립니다. `--ros-robots` 는 대소문자를 가리지 않습니다.
- **카메라**: 영상을 흘려보내지 않고, 검사 연동(`intake_inspection/live_inspection.py`)이 장면을 찍을 때마다 그 사진 한 장을 보냅니다. 모델에 보낸 바로 그 영상입니다 (센서 잡음을 켠 실행이면 잡음이 든 영상). 드럼 하나에 Cam1 은 0.85 · 0.75 · 0.65 m 에서 3 장 (0.75 m 의 외관 장면 `cam1_075` 과 라벨 장면 `label_075` 은 같은 영상이라 한 장), 입구 D455 는 0.45 m 에서 1 장입니다. 라벨만 찍는 장면도 깊이를 함께 보냅니다. `header.stamp` 는 그 영상이 그려진 시뮬레이션 시각(`INTAKE_CAPTURE_TIMING=render` 면 찍은 프레임 시각 − 렌더 지연)이라 `/clock` · 관절 상태와 맞춰 볼 수 있습니다. 어느 드럼 · 어느 장면인지는 토픽에 싣지 않습니다 (시각으로 기록과 맞춤).
- 보내는 방법: 검사 연동의 저장 스레드가 PNG 를 쓴 뒤 영상을 큐에 넣기만 하고, 메시지를 만들어 보내는 일은 따로 도는 스레드가 Isaac Sim 의 ROS 2 브리지가 올린 rclpy (jazzy, `isaacsim.ros2.bridge` 의 내장 rclpy) 로 합니다. 렌더 제품에 ROS 2 writer 를 붙이거나 렌더 · 시뮬레이션 루프에서 보내지 않아 화면 프레임이 튀지 않습니다. 1280x800 한 장(rgb + depth + camera_info)을 보내는 데 약 2 ms 입니다 (구독자 없이, Isaac Sim 밖에서 잰 값). 큐(8 장)가 차면 기다리지 않고 버리고 `dropped` 로 셉니다.
- QoS 는 reliable, keep last `image_qos_depth` (기본 6, `config/ros_bridge.yaml`), transient local 입니다. 늦게 붙은 구독자도 마지막 사진들을 받고, 보통(volatile) 구독자와도 맞습니다.
- `--control ros` (cams) 면 이 영상이 곧 판정 입력입니다: 카메라 노드 (cam1 · entrance) 가 받아 모델을 돌립니다. 그래서 `INTAKE_ROS_CAMERAS` 로 빼도 검사 카메라는 보냅니다 (알림에 적음). 이 실행에서는 PNG · npy 를 저장하지 않습니다.
- 검사 연동이 꺼진 실행(`--no-models`, 검사 서버 없음)에서는 찍는 사진이 없어 카메라는 보내지 않습니다. 로봇 · `/clock` 은 보냅니다.
- `camera_info` 는 검사가 쓰는 `gate_camera.intrinsics` 와 같은 핀홀(왜곡 없음)입니다. TF 는 아직 보내지 않습니다.
- **ROS 환경**: `intake_line.sh` 가 마지막 Isaac Sim 실행에만 Isaac Sim 에 든 jazzy 라이브러리(`~/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib`)와 `ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION`(셸 값, 없으면 `rmw_fastrtps_cpp`), `ROS_DOMAIN_ID` 를 줍니다. `/opt/ros` 라이브러리는 그 실행의 `LD_LIBRARY_PATH` 에서 뺍니다. 시스템 rclpy 는 파이썬 3.12 라 Isaac Sim(3.11)과 맞지 않습니다. 브리지가 뜨지 못하면 Isaac Sim 출력의 `ROS2 Bridge startup failed` 가 화면에 나오고, 라인은 ROS 없이 돕니다.
- 관절 상태 · `/clock` 그래프(`/IntakeRos2`)는 세션 레이어에 만들어 재생할 때 만들고 멈추면 지웁니다. 사진을 보내는 rclpy 노드(`intake_cameras`)도 멈출 때 (남은 사진을 보낸 뒤) 닫습니다. 창에서 저장해도 USD 파일에 들어가지 않습니다.
- 요약의 `ros` (`robots`, `missing_robots`, `cameras` = 카메라마다 `topics`, 보낸 사진 `sent`, 큐가 차서 버린 `dropped`, 같은 영상이라 건너뛴 `duplicates`, 다 보낸 사진 `published`, `errors`) 로 결과를 볼 수 있습니다.

받는 쪽에서 확인하기 (다른 셸, 도메인을 맞춤):

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=129
ros2 topic list
ros2 topic echo --once /ARM1_Fanuc700E/joint_states
ros2 topic echo --once --field header /intake/cam1/rgb   # 드럼이 Cam1 촬영 위치를 지날 때 한 장씩 들어옵니다
```

## ROS 2 제어 (--control)

본선의 판단을 ROS 2 노드(`ros2_ws/src/nuclear_intake`)가 합니다 (`intake_line.sh --control ros`, `INTAKE_CONTROL=ros`). Isaac Sim 은 센서 값을 보내고 받은 명령을 쓰기만 합니다. 노드 구성 · 실행은 [ros2_ws/src/nuclear_intake/README.md](../../../ros2_ws/src/nuclear_intake/README.md) 에 있습니다.

```bash
ros2 launch nuclear_intake intake_all.launch.py                          # Isaac Sim + 노드 전부 (전체 실행)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros       # Isaac Sim 만 (ROS 2 가 전부 제어)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py            # 다른 셸: 노드 전부
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control line,arm1 # 본선 · ARM #1 만 ROS 2 로
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros --patrol on   # 순찰만 Isaac Sim 안에서
bash isaacsim/scene/conveyor_diverter/intake_line.sh                     # Isaac Sim 안의 제어기로 (기본 local)
```

`--control` (`INTAKE_CONTROL`) 으로 부분을 고릅니다. `ros` 는 전부 (지게차 주행 `forklift` 포함, 순찰도 기본으로 ros) 이고, 부분을 고를 때 `line` 은 꼭 넣습니다.

검사 모니터에는 ROS 2 로만 붙습니다. `--control` 이 `local` 이 아니면 `intake_line.sh` 는 모니터를 띄우지 않고, Isaac Sim 은 모니터 이벤트를 `/intake/sim/monitor` 토픽으로 냅니다 (`line_runtime._open_monitor` → `monitoring/sim_publisher.TopicPublisher` → `ros_control.SimControlLink.publish_monitor`). `monitor_bridge` 노드(`ros2_ws/src/nuclear_intake_monitor_bridge`, `intake.launch.py` 가 띄움)가 받아 모니터로 넘깁니다. 모니터 (http://127.0.0.1:47615) 는 그 브리지 launch 가 함께 띄웁니다 (`monitor_web:=false` 면 따로: `python3 isaacsim/scene/monitoring/monitor_server.py`).
ROS 2 쪽 전부 (nuclear_manager + 컨베이어 · 웹 · AMR · 지게차 노드) 는 `ros2 launch nuclear_manager bringup.launch.py` 한 줄로 띄웁니다.

> **실행 순서 · 비상정지 해제:** `use_sim_time:=true` 환경에서는 `SimClockWatch` 가 `/clock` 을 감시해 ROS 2 를 Isaac Sim 보다 먼저 띄워도 순찰 비상정지가 걸리지 않으며, 이전 세션의 순찰 래치 파일도 복구하지 않습니다. 운전 중 비상정지가 걸렸다면 아래 순서로 해제·재개합니다(대시보드 `8090` 에서도 동일하게 조작 가능).
> ```bash
> ROS_DOMAIN_ID=129 ros2 service call /manager/reset_all std_srvs/srv/Trigger '{}'
> ROS_DOMAIN_ID=129 ros2 service call /intake/manager/start std_srvs/srv/Trigger '{}'
> ROS_DOMAIN_ID=129 ros2 service call /patrol/manager/start std_srvs/srv/Trigger '{}'
> ```

| 부분 | ROS 2 가 맡는 것 | Isaac Sim 에 남은 것 |
| --- | --- | --- |
| 본선 (`line`) | 투입 시각 (본선 벨트가 돈 시간으로 셈), 빔 → 본선 · 끝 구간 벨트 비율, 분기 암 각도, 게이트 경로 판정 (외형 · 오염 · 선량 · 라벨), 비상 정지 | 드럼 만들기 (투입 자리가 비었을 때만), 벨트 가감속 · 암 스윙 속도 제한, 명령이 끊기면 벨트 · 로봇 팔 정지 |
| 검사 카메라 (`cams`) | cam1 · entrance 영상을 받아 카메라 노드가 모델로 직접 판정 (검사 서버 없음, 보통 저장소 최상위 `docker/` 의 이미지로 다른 PC 에서), 게이트에서 판정 기다리기, Cam2 로 드럼 윗면을 재 ARM #1 의 집을 자리 정하기 | 찍기 (검사 설정 그대로, `LiveInspection` 의 relay 모드: 저장하지 않고 영상을 `sensor_msgs/Image` 로 보냄), Cam2 는 요청받을 때만 찍어 깊이를 토픽으로 보냄 |
| ARM #1 (`arm1`) | 팔레트 자리, 다시 시도 · 대역, 팔레트 교체 시각 (arm1 노드의 작업 명령), 궤적 계획 (경로 계획 노드) | 궤적 실행 (계획 노드가 없으면 계산 프로세스가 계획), 잡았는지 · 놓았는지 판정, 대역 · 교체 실행 |
| 재포장 (`repack`) | 터널 벨트 · 셔터 · 받침 정지, 오버팩 레인 벨트 · 이송대 · 출구 문, 내보낼 시각, ARM #2 위치 측정 재시도 · 위에서 놓기 · 대역 넣기 (arm2 노드). 덮개가 있으면 더해서 덮개를 덮을지 · 다시 덮을지 · 대역을 쓸지 (arm2 노드), 덮개를 덮은 오버팩 내보내기 · 출구 벨트의 체결 정지 지점에 세우고 풀기 (conveyor 노드) | 위치 측정 한 번 재기 (상단 카메라가 있으면 먼저, 못 쓰면 커튼), ARM #2 궤적 계획 · 실행, 오버팩 팔레트 만들기 · 고정 · 내보내기. 덮개가 있으면 받침에 덮개 · 볼트 놓기, 막는 드럼 바로 세우기, 덮은 자리 확인 (PhysX 자세), 대역 덮기, `seal.give_up_s` 지키기 |
| 지게차 (`forklift`) | Forklift C 임무 단계 (팔레트 앞에 서기 · 포크 넣기 · 들기 · 내려놓기 · 빼기), 계획 격자 (AMR 지도 + 장면 충돌체 + 놓인 팔레트 + 순찰 Carter), Hybrid A* 계획, MPC 추종, 순찰 로봇 양보 · 다시 계획 (`forklift_node.py`) | 장면 충돌체 상자 읽기 (USD, 한 번), 관절 구동 (속도 PID · 애커먼 · 리프트), 팔레트 묶음 붙이기 · 내려놓기, 청정 자동문 · 문 앞 대기, ARM #1 인터록, 교체 · 보충 임무 내기, 명령이 끊기면 정지 |
| 볼트 체결 (`bolts`) | ARM #3 볼트 순서 · 다시 조이기 · 그만두기 · 체결 판정 (arm3 노드, `ros2_ws/src/doosan_p3020/nuclear_bolt_fastening`) | 오버팩을 체결 정지 지점에 세워 잡기 · 나사 관절, P3020 궤적, 볼트 러너 토크 감지 정지, 다 조인 오버팩 가볍게 만들어 내보내기 |

- 덮개 · 볼트 체결도 `repack` 과 `bolts` 로 넘깁니다: `intake_line.sh --control ros` (기본은 local), 한 번에 `ros2 launch nuclear_intake intake_all.launch.py`. arm1 의 `exchange` 는 지게차 교체로 합니다. 제염 설비 내부 제어는 두 모드 모두 Isaac Sim에서 돌며 본선 합류를 ROS에 알립니다.
  - 위치 측정 (`locate_drum` · `locate_overpack`)은 상단 RGB-D 카메라로 먼저 잽니다. 찍는 동안 몇 프레임 늦게 답하고, 못 쓰면 측정 커튼으로 잽니다. 카메라가 본 기울기 · 상한 테두리 · 발자국 틈은 `measured` 의 `camera` 에 실리고, arm2 노드가 이 값으로 위에서 놓을지 정해 `pack` 에 그대로 돌려줍니다.
  - 덮개: 드럼이 가라앉으면 `units` 의 `lid_ready` (드럼 번호 `drum`, 넣은 드럼의 PhysX 자세 `drum_view`) → arm2 노드가 `lid` (ARM #2 가 덮음) 또는 `lid_stand_in` (대역) → 덮은 뒤 `arm2/events` 의 `lid_checked` (`ok`, `attempts`, `tilt_deg`, `errors_mm`). 어긋났으면 `lid.settle_s` 뒤 다시 `lid_ready`. 다 덮으면 `units` 의 `lid_on`.
  - 넣은 드럼이 덮개에 걸리는지(`lid_seal.SealSpec.drum_blocks_lid`)도 arm2 노드가 같은 수치(layout 의 `repack.lid.drum_block`)로 판단해 `straighten` (대역이 바로 세움, 한 번)을 보냅니다.
  - 덮개 단계가 `seal.give_up_s` − 30 s 를 넘기면 arm2 노드가 `lid_give_up` 으로 그만두게 합니다. Isaac Sim 의 `seal.give_up_s` 는 노드가 없을 때의 안전망입니다.
  - conveyor 노드는 `lid_on` 이면 오버팩을 내보내고, 출구 벨트를 체결 정지 지점에 세워 `line_cmd.lane.seal_hold` 로 알립니다. 볼트 체결이 끝나 Isaac Sim 이 `seal` 의 `released` 를 보내면 문을 열고 다시 돌립니다.
  - 광선 커튼은 잴 때만 켭니다 (화면 30 FPS 를 지키려고).
- **경로 계획 노드** (`plan_node.py`): `arm1` 이나 `repack` 을 넘기면 ARM #1 · ARM #2 의 궤적 계획도 ROS 2 로 맡깁니다.
  - `intake.launch.py` · `intake_all.launch.py` 가 `planner:=true` (기본) 면 `planner.launch.py` 로 함께 띄웁니다.
  - 다른 PC 에서 돌리려면 그 PC 에서 `bash isaacsim/scene/conveyor_diverter/plan_node.sh --ros-domain 129` 를 띄우고 이쪽은 `planner:=false` 로 둡니다 (같은 ROS_DOMAIN_ID · RMW, 같은 판의 저장소. 시설 설정이 다르면 노드 · Isaac Sim 이 경고함).
  - 노드는 Isaac Sim 쪽과 같은 계획기 (`fanuc_m900ib700e/facility_arm_controller.DualFanucSafetyPlanner`) 로 계산하고, IK 는 Isaac Sim 의 **Lula** (`lula_ik.py`, `compute_ik_ccd`) 로 풉니다.
    - FANUC M-900iB/700E 의 Lula 설정은 Isaac Sim 에 없어, `fanuc_m900ib700e/assets/kinematics/` 의 관절 사슬 JSON 으로 URDF · 로봇 설명을 메모리에서 만듭니다 (정기구학 차이 1e-9 m).
    - 시작 자세 (q0) 에서 한 번만 내려가고, 답을 `kinematics.py` 의 정기구학으로 다시 재 그 허용치 (위치 0.1 mm, 자세 0.05°) 를 넘으면 `kinematics.py` 의 DLS 로 풉니다.
    - 계획 10 개의 IK 907 번 중 904 번을 Lula 가 풀었고, 계획 시간은 DLS 1.2 s → Lula 0.8 s, 관절각 차이는 0.1° 안입니다.
  - Lula 는 Isaac Sim 의 파이썬에서만 불러오므로 노드는 `isaacsim/` 에 있고 (`ros2_ws/src/` 는 Isaac Sim 쪽 코드를 import 하지 않음), `plan_node.sh` 가 Isaac Sim 의 파이썬 · jazzy rclpy 로 띄웁니다.
  - Isaac Sim 이 없는 PC 는 ROS 2 셸에서 `python3 isaacsim/scene/conveyor_diverter/plan_node.py --ik numeric` (`planner_ik:=numeric`) 으로 돌립니다.
  - 계획 하나는 JSON 25 ~ 30 KB 입니다. 오류 (닿지 않는 자리 등) 도 그대로 돌려줘 Isaac Sim 쪽에서 예전과 같이 처리합니다.
- **지게차 주행 노드** (`forklift_node.py`, `forklift_drive.py`): `forklift` 를 넘기면 Forklift C 의 주행 계산을 ROS 2 로 맡깁니다.
  - `intake.launch.py` · `intake_all.launch.py` 가 `forklift:=true` (기본) 면 `forklift.launch.py` 로 이 셸의 ROS 2 파이썬으로 띄웁니다 (numpy · scipy · PyYAML. Isaac Sim 이 없어도 됨). 다른 PC 면 그 PC 의 ROS 2 셸에서 `python3 isaacsim/scene/conveyor_diverter/forklift_node.py` 를 띄우고 이쪽은 `forklift:=false`.
  - 계획 격자는 노드가 그 PC 의 저장소 설정 (AMR 지도 규칙 · `facility_zones.yaml` · `forklift.yaml` · `goal_nav.yaml`) 으로 만들고, USD 에서만 알 수 있는 장면 충돌체 상자만 Isaac Sim 이 `forklift/layout` (latched) 으로 보냅니다. 저장소는 같은 판이어야 합니다.
  - Isaac Sim 은 제어 주기 (`nav.control_dt_s`, 30 Hz, 시뮬레이션 시간) 마다 `forklift/state` 를 보내고 노드는 그때마다 `forklift/cmd` (기준점 속도 · 조향 · 리프트 목표) 로 답합니다. Isaac Sim 은 받은 마지막 명령을 다음 제어 주기에 씁니다 (한 주기 늦음).
  - 명령이 `forklift_cmd_timeout_s` (0.5 s, 시뮬레이션 시간) 넘게 없으면 지게차를 세웁니다 (리프트는 그 높이). 노드를 띄우지 않으면 지게차는 서 있고 몇 초 뒤 알립니다.
  - 재생마다 `run` id 가 새로 붙어 노드가 계산을 처음부터 다시 만들고, 노드를 다시 띄우면 Isaac Sim 이 끝나지 않은 임무를 다시 보냅니다 (처음 단계부터. 팔레트를 실은 채였으면 그 임무는 실패할 수 있음).
  - Isaac Sim 없이 `tests/test_forklift_drive.py` 가 두 쪽 사이를 JSON 으로만 오가게 해 교체 A · 보충 임무를 끝까지 돌려 봅니다.
- 넘기지 못한 부분(예: 끝 구간 정지가 없어 ARM #1 이 없는 라인)도 경고하고 Isaac Sim 안에서 돕니다.
- Cam2 는 `config/ros_control.yaml` 의 `pickup_camera` 로 둡니다.
  - 픽업 지점 윗면에서 1.15 m 위, 24 mm, 512 × 512 깊이 영상입니다.
  - 시설 실행기의 Cam2 와 같은 허용치입니다 (중심 20 mm, 높이 35 mm, 기울기 3°).

토픽 (`config/ros_control.yaml` 의 `namespace` = `/intake/sim`). Isaac Sim 의 rclpy 는 `nuclear_interfaces` 를 쓰지 못해 경계에서는 표준 메시지만 씁니다.

| 토픽 | 방향 | 메시지 | 내용 |
| --- | --- | --- | --- |
| `/intake/sim/layout` | Isaac → ROS | `std_msgs/String` JSON, transient local | 라인 배치: 분기점 · 빔 이름 · 암 여는 각도 · 스윙 시간, 벨트, 끝 구간 정지 시간, 투입 간격 · 개수 기본값, 경로 규칙 (ROS 쪽이 형상 설정을 따로 두지 않음) |
| `/intake/sim/beams` | Isaac → ROS | `std_msgs/String` JSON | 물리 스텝마다 (120 Hz) `{"seq", "t", "beams": {분기점: {빔: 가려짐}}}`. `repack` 이면 `"tunnel": {"drums": [[u, v, z, 받침까지 거리]], "stand_beam", "mouth_busy"}`, `"lane": {"pallets": [[a, b]]}` 도 |
| `/intake/sim/drums` | Isaac → ROS | `std_msgs/String` JSON | `fed` (투입: 번호 · 일련번호 · 무게 · 등급), `gate` (선량 계측 + 외형 판정 입력: `damaged`, `contaminated`, `label_status`, `hits`, `source` = model / preset / cameras, cameras 면 `preset` 도), `at_pickup`, `exit` (나간 쪽 · 잃은 이유 · 가져간 쪽), `at_stand` (받침 정지), `packed` (오버팩에 넣음), `tunnel_left` (터널에서 치움 · 잃음) |
| `/intake/sim/actuators` | Isaac → ROS | `std_msgs/String` JSON | 10 Hz: 적용한 벨트 비율 · 암 각도, 마지막 명령 뒤 시간, 끊김(`stale`), 명령 지연 |
| `/intake/sim/line_cmd` | ROS → Isaac | `std_msgs/String` JSON | 빔 값을 받을 때마다 `{"seq": 계산에 쓴 빔 순번, "belts": {"Main", "Outfeed"}, "diverters": {분기점: 각도}, "estop"}`. `repack` 이면 `"tunnel": {"belts": {Branch, Corner, East, Stand}, "shutter"}`, `"lane": {"belts": {LaneIn, Transfer, LaneExit}, "door", "mode": in / hold / out, "seal_hold" (체결 정지 지점에 잡아 둠)}` 도 |
| `/intake/sim/routes` | ROS → Isaac | `std_msgs/String` JSON | 게이트 판정 `{"index", "route", "reasons"}` (기록 · 알림 · 터널 인계용. 암은 line_cmd 로 움직임) |
| `/intake/sim/feed` | ROS → Isaac | `std_srvs/Trigger` 서비스 | 투입 자리가 비었으면 다음 드럼을 올림. 개수를 다 넣었거나 자리가 차 있으면 실패로 답함 |
| `/intake/sim/captures` | Isaac → ROS (`cams`) | `std_msgs/String` JSON | 찍은 일 `{"drum", "shot", "kind", "camera", "stamp", "upstream", "sim_time", "image_stamp": [sec, nanosec]}` (라벨 장면은 `manifest_window` 도). 영상은 파일 경로가 아니라 `/intake/{cam1,entrance}/{rgb,depth}` 의 `sensor_msgs/Image` 로 따로 가고, 카메라 노드가 `image_stamp` (= header.stamp) 로 맞춤. Cam2 는 `captured`, `camera_xy`, `camera_z`, `expected_z`, `focal_ratio` 도 (깊이는 `cam2/depth`) |
| `/intake/sim/manifest` | Isaac → ROS (`cams`) | `std_msgs/String` JSON, transient local | 반입 목록 `{"window", "rows": [[일련번호, 라벨 종류], ...]}` (라벨 판독의 DB, 예전 manifest.csv 대신) |
| `/intake/sim/cam2/depth` | Isaac → ROS (`cams`) | `sensor_msgs/Image` 32FC1 | Cam2 깊이 한 장 (header.stamp = captures 의 `image_stamp`) |
| `/intake/sim/cam2/request` | ROS → Isaac (`cams`) | `std_msgs/String` JSON | `{"op": "capture", "drum", "request"}` Cam2 한 장 찍기 |
| `/intake/sim/arm1/job` | ROS → Isaac (`arm1`) | `std_msgs/String` JSON | `palletize {job, index, grade, slot, pick_xy}` · `stand_in {index}` · `exchange {grade, indices}` |
| `/intake/sim/arm1/events` · `arm1/state` | Isaac → ROS (`arm1`) | `std_msgs/String` JSON | 작업 결과 (started · rejected · plan_failed · placed · not_grasped · dropped · stand_in · exchanged), 5 Hz 상태 (ready · busy · phase · estop) |
| `/intake/sim/arm2/job` | ROS → Isaac (`repack`) | `std_msgs/String` JSON | `locate_drum {index}` · `locate_overpack {unit}` · `pack {index, unit, drum_xy, overpack_xy, drop, camera}` · `stand_in_pack {index, unit, why}`. 덮개가 있으면 `lid {unit}` · `lid_stand_in {unit, why}` · `straighten {unit, why}` · `lid_give_up {unit, why}` 도 |
| `/intake/sim/arm3/job` | ROS → Isaac (`bolts`) | `std_msgs/String` JSON | `fasten {job, unit, bolt}` (볼트 하나) · `finish {job, unit, problem}` (쉬는 자세로 돌아가 내보냄) |
| `/intake/sim/arm3/events` · `arm3/state` · `seal` | Isaac → ROS (`bolts`, `seal` 은 덮개가 있는 `repack` 도) | `std_msgs/String` JSON | 작업 결과 (started · bolt_done · parked · rejected · failed), 5 Hz 상태 (ready · busy · parked · estop), 체결 정지 지점의 오버팩 (at_seal_stop · finished · released) |
| `/intake/sim/arm2/events` · `arm2/state` · `units` | Isaac → ROS (`repack`) | `std_msgs/String` JSON | 작업 결과 (measured · started · placed · not_grasped · not_placed · stand_in_packed ..., 덮개가 있으면 덮개의 started · lid_checked · failed · stand_in · straightened · gave_up), 상태, 오버팩 팔레트 일 (spawned · at_load · filled · outbound · docked · shipped · dropped, 덮개가 있으면 lid_ready · lid_on) |
| `/intake/sim/forklift/layout` | Isaac → ROS (`forklift`) | `std_msgs/String` JSON, transient local | `{"version", "run", "forklift_path", "control_dt_s", "boxes": [[x0, y0, x1, y1]]}` 장면 충돌체 상자 (지게차 · 팔레트 · 바닥 · 열어 두는 문 뺌) |
| `/intake/sim/forklift/state` | Isaac → ROS (`forklift`) | `std_msgs/String` JSON | 제어 주기마다 `{"run", "seq", "t", "dt", "ref": [x, y, heading, v, steer] (기준점 P), "origin": [x, y, heading], "lift_q", "carried", "hold", "obstacles": {"version", "rects"}, "others": {"nova_carter": [x, y]}}` |
| `/intake/sim/forklift/request` | Isaac → nuclear_manager (`forklift`) | `std_msgs/String` JSON | 임무 요청 (사실만): `{"kind": "exchange", "id", "run", "t", "grade", "indices", "job", "dock_xy", "slots": [[x, y]], "occupied": [칸]}` · `{"kind": "restock", "id", "run", "t", "count"}`. 답 (그 `id` 를 `request` 에 실은 임무) 이 올 때까지 5 초마다 다시 보냄 (`forklift_drive.REQUEST_RESEND_S`) |
| `/intake/sim/forklift/mission` | nuclear_manager → 주행 노드 · Isaac (`forklift`) | `std_msgs/String` JSON | manager 가 정한 임무: `{"kind": "exchange", "grade", "slot", "slot_xy", "dock_xy", "id", "run", "request", "by"}` · `{"kind": "restock", "id", "run", "request", "by"}`. Isaac 도 보냄: `{"kind": "abort", "reason", "run"}`, 주행 노드가 다시 떴을 때 끝나지 않은 임무 |
| `/intake/sim/forklift/cmd` | ROS → Isaac (`forklift`) | `std_msgs/String` JSON | state 마다 `{"run", "brain", "seq", "t", "v", "steer", "lift", "phase", "status": {"mission", "step", "missions", "ids", ...}}` |
| `/intake/sim/forklift/events` | ROS → Isaac (`forklift`) | `std_msgs/String` JSON | 임무 이벤트 (`PICK_DOCK_PALLET` · `DROP_AT_STORAGE` · `DISPENSE_EMPTY_STACK` · `PICK_EMPTY_STACK` · `DROP_AT_ARM1_STACK` · `MISSION_DONE` · `MISSION_FAILED`, `id` · `grade` · `slot` · `drop_xy` · `xy`), 알림 `NOTE` |
| `/intake/sim/plan/request` | Isaac → ROS (`arm1` · `repack`) | `std_msgs/String` JSON | 궤적 계획 요청 `{"id", "method", "args", "kwargs", "planner": {집는 · 넣는 자리}, "label", "config_sha1"}` (`plan_codec.py`) |
| `/intake/sim/plan/result` | ROS → Isaac (`arm1` · `repack`) | `std_msgs/String` JSON | `{"id", "ok", "plan": {구간마다 times_sec · joints_deg ...}, "compute_ms", "ik"}` 또는 `{"id", "ok": false, "error", "error_type"}` |

- **명령 지연**: 명령에는 계산에 쓴 빔 순번이 실려 옵니다. Isaac Sim 은 그 빔 값을 보낸 시각과 명령을 적용한 시각의 차(시뮬레이션 초)를 재서 `actuators` 와 요약의 `control.latency_s` 에 남깁니다. 끝 빔에서 30 ms 늦으면 드럼이 약 1 cm 더 가서 섭니다 (벨트 0.32 m/s). 지연이 크면 정지 빔 위치 식에 그만큼 더해야 합니다 (아직 보정하지 않음).
- **명령이 끊기면**: `command_timeout_s`(0.25 s, 시뮬레이션 시간) 동안 새 명령이 없으면 본선 · 끝 구간 벨트를 끝 구간 정지 시간으로 줄여 세우고 알립니다. 암은 그 자리에 둡니다. conveyor 노드를 띄우지 않고 재생하면 벨트가 서 있습니다.
- **구동기 한계**: 받은 벨트 비율은 가감속 시간(`end_stop.stop_time_s` · `start_time_s`)보다 빨리, 암 각도는 스윙 속도보다 빨리 바꾸지 않습니다. 정상 명령은 이미 그 속도로 바뀌므로 그대로 따라갑니다.
- **비상 정지**: `line_cmd` 의 `estop` 이 참이면 ARM #1 · ARM #2 · ARM #3 (`bolts`, 스핀들 포함)을 그 자리에 멈춥니다 (명령이 끊겼을 때도 같음). 벨트는 ROS 2 가 세운 값을 따릅니다.
- **같은 규칙 두 벌**: 노드의 판단(`ros2_ws/src/nuclear_intake/nuclear_intake/logic/`)은 이 폴더의 `diverter.py` · `bypass_tunnel.py` (TunnelController) · `overpack_cell.py` (PalletLaneController) · `palletizer.py` · `repack_runtime.py` 와 `intake_inspection/inspection.py` (`decide`, `judge`), `facility/workcell_vision.py` (`measure_round_surface`) 를 옮긴 것입니다. ARM #3 볼트 순서 · 판정은 `lid_seal_runtime.py` 의 `_bolt_sequence` 와 `ros2_ws/src/doosan_p3020/nuclear_bolt_fastening/.../logic/fastening.py` 두 벌입니다. `--control local` 은 이쪽을 씁니다. 규칙을 바꾸면 두 곳을 함께 고칩니다.
- 켜지 못하면 (ROS 2 가 꺼짐, 브리지 없음) 경고하고 Isaac Sim 안의 제어기로 돕니다. 요약의 `control` (`parts`, 보낸 · 받은 개수, `latency_s`, 끊겨 세운 횟수 `stale_stops`) 로 볼 수 있습니다.

## 암

| 항목 | 값 |
| --- | --- |
| 회전축 | 분기 입구의 하류 쪽 모서리: 첫 분기 (3.765, 15.435), 둘째 분기 (5.515, 15.435) |
| 길이 · 높이 | 0.91 m · 벨트 위 0.09 ~ 0.25 m (레일보다 위, 드럼 아래 보강 링보다 아래) |
| 열린 각도 | 60° (본선 반대편 레일까지 닿음) |
| 여닫는 시간 | 0.6 초 |

열린 각도를 45° 로 하면 분기 입구의 상류 쪽 모서리와 암 사이가 0.56 m 라 드럼(0.585 m)이 낍니다. 60° 에서는 0.70 m 입니다. `load_specs` 가 이 틈을 검사해 좁으면 오류를 냅니다. 두 암의 값은 같습니다 (`decon_diverter` 에 따로 적으면 그 값).

## 코드에서 쓰기

```python
from conveyor_diverter import diverter as dv
from conveyor_diverter.diverter_usd import BeamReader, attach_line, set_arm_angle, set_belt_speed, set_physics_rate

specs = dv.load_specs()                      # (우회 분기점, 제염 분기점). dv.load_spec() 은 첫째만
attach_line(stage, specs)                    # 열려 있는 스테이지에 벨트 · 레일 · 암 · 센서 만들기
set_physics_rate(stage, 120)
readers = {spec.name: BeamReader(spec) for spec in specs}
line = dv.LineController(specs)

line.request(dv.DECON)                       # 검사 결과: 다음 드럼은 제염 쪽 (dv.STRAIGHT | dv.BYPASS | dv.DECON)
# 물리 스텝마다
angles = line.update(t, dt, {name: reader.read() for name, reader in readers.items()})   # {"Bypass": 각도, "Decon": 각도}
for spec in specs:
    set_arm_angle(stage, spec, angles[spec.name])

dv.line_exit(specs, drum_xy)                 # 드럼이 닿은 끝: "straight" | "divert" | "decon" | None

# 끝 구간 정지 (specs[0].end_stop 이 있을 때)
outfeed = dv.OutfeedController(specs[0])
beams = {name: reader.read() for name, reader in readers.items()}
end = specs[0].end_stop
out, main = outfeed.update(t, dt, beams[specs[0].name][dv.END_BEAM], beams[end.entry_junction][end.entry_beam])
set_belt_speed(stage, specs[0], dv.OUTFEED_BELT, out)     # 0 ~ 1 (정격의 배수)
set_belt_speed(stage, specs[0], dv.MAIN_BELT, main)
```

- 분기점 하나만 쓰려면 `dv.DiverterController(spec)` 와 `attach_diverter(stage, spec)` 를 그대로 쓸 수 있습니다.
- `config/diverter.yaml` 의 `decon_diverter` 블록을 지우면 분기점이 하나인 라인이 됩니다. 이때 `drum_mix.yaml` 의 `contamination.probability` 도 0 으로 둡니다 (오염 드럼을 보낼 곳이 없으면 시작할 때 오류).
- 드럼은 충돌체가 있는 **동적 강체**여야 암에 밀리고 벨트에 실려 갑니다.
- 드럼을 세션 레이어에 올리면 PhysX 가 쓰는 자세가 가려져 화면에는 제자리에 그려집니다. 루트 레이어에 올립니다.

## 알아 둘 점

- **시설 쪽 컨베이어 설정과의 관계.** 벨트 속도 · 본선 좌표 · 분기점 위치는 `facility/config/facility_zones.yaml` 의 값을 그대로 읽습니다. 반입 컨베이어의 동작(정지 · 분기 · 센서)은 시설 실행기(`facility/conveyor_router.py` 의 신호 대기 방식, ZPA 가상 광전 센서)가 아니라 이 라인의 것을 씁니다. 그래서 이 라인의 USD 에서는 시설의 제염 분기 잠금 바(`Decon_LockoutBar_*`)와 가상 센서 기둥(`ConveyorSensors`)을 끕니다 (`config/diverter.yaml` 의 `facility_overrides.deactivate`. 시설 USD 는 그대로). 시설 설정은 제염 분기를 꺼 두었지만(`decon_enabled: false`) **이 라인은 오염 드럼을 제염 분기로 보냅니다.** 시설의 제염 분기 벨트 그림은 꺼진 색(회색)으로 남습니다.

- 재생용 USD는 본선·우회 터널·제염 부스·복귀 벨트의 물리 표면을 포함합니다. 제염 루프가 없는 USD라면 `--rebuild`로 다시 만듭니다.
- 본선의 복귀 합류부는 보이지 않는 레일 충돌체로 막혀 있습니다 (그림의 레일은 그 자리가 비어 있음). 둘째 분기 입구는 닫힌 암이 막습니다.
- 물리 장면을 120 Hz 로 덮어씁니다 (시설 USD 는 60 Hz). 드럼이 암에 밀려 꺾이는 접촉을 120 Hz 로 확인했기 때문입니다.
- 분기하는 드럼은 암과 레일을 따라 미끄러지느라 분기점에서 3 초쯤 더 걸립니다.
- 레일과 암의 마찰 계수는 0.10 으로 두었습니다 (마찰을 줄인 라이너를 붙였다고 본 값). `config/diverter.yaml` 의 `friction.guide`.
- 드럼은 재생 중에 스테이지의 루트 레이어에 만들어졌다가 멈추면 지워집니다. 재생 중에 저장하면 드럼이 파일에 들어갑니다.
- 일련번호 라벨 그림은 `assets/drum_overpack_band/generated_labels/` 에 번호마다 하나씩 만들어집니다 (Git 제외, 200 개를 돌려 씀).
- 오염 얼룩 그림은 `scene/artifacts/intake_inspection/contamination_textures/` 에 24 가지가 만들어집니다 (Git 제외, 한 장 0.6 MB). 처음 재생할 때 몇 초 걸립니다.

## 테스트

```bash
python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests
python3 -m pytest -q isaacsim/scene/facility/tests/test_capture_views.py
```

벨트가 투입 위치부터 픽업 지점까지 깔리는지, 레일이 시설의 레일과 같은 자리인지, 닫힌 암이 직진 드럼과 닿지 않는지, 열린 암 틈으로 드럼이 지나가는지, 통과 판정과 깜빡임 무시, 암 제어 순서를 검사합니다. 재포장 라인은 굽이 원호 · 받침 정지(드럼 위치 · 받침 정지 빔) · 기다림 · 셔터(`test_bypass_tunnel.py`), 오버팩 레인의 대기 · 적재 지점 정지 · 출구 도크 정지 · 문 열림(`test_overpack_cell.py`), 위치 측정 커튼의 배치 · 잡음 속 중심 추정 · 반지름 / 광선 수 / 명목 자리 검증 · 벗어난 점 빼기(`test_drum_locator.py`)를 검사합니다. 제염 루프는 시설 자리로 푼 형상 · 본선과 터널의 합류 자리 비우기 · 다시 재기 · 드럼을 표면 속도로만 옮기는 모형에서의 합격 / 불합격 경로와 합류 기다리기(`test_decon_loop.py`)를 검사합니다. ROS 2 제어 연결은 모드 고르기 · 설정 · 라인 배치 · 명령 / 경로 읽기 검사 · 지연 재기(`test_ros_control.py`)를, 지게차 주행을 ROS 2 노드로 나눈 것은 명령이 없을 때 서기 · 다른 재생의 명령 버리기 · layout 전에 온 임무 · 노드 재시작 뒤 임무 다시 보내기 · JSON 만으로 교체 A + 보충 끝까지 · 순찰 로봇 양보(`test_forklift_drive.py`)를, ROS 2 발행은 설정 · 로봇 이름 네임스페이스 · 로봇 / 카메라 고르기 · OmniGraph 구성 · camera_info · 영상 메시지 변환 · 드럼마다 찍은 장면당 한 장씩 보내는지 · 실행 스크립트 옵션(`test_ros_bridge.py`)과 검사 연동이 찍은 영상을 넘기는지(`intake_inspection/tests/test_capture_listener.py`)을 검사합니다 (실제 발행은 Isaac Sim 에서 확인). 실제 물리 동작은 `build_intake_line.py --play-sec` 과 `intake_line.sh --headless --drums N` 으로 확인합니다.

## 출처 · 라이선스

| 대상 | 출처 | 라이선스 |
| --- | --- | --- |
| Lightbeam Sensor, 표면 속도, 재생 스크립트 | NVIDIA Isaac Sim 5.1 (`isaacsim.sensors.physx`, PhysX 스키마, `omni.kit.scripting`) | Isaac Sim 라이선스 |

### 지게차 자동문 통과 목표점

Load A/B 운반은 청정 자동문, 오버팩 운반은 격리 자동문을 지날 때 문 중심에서 양쪽 3.2 m의 목표점을 차례로 거칩니다 (`forklift.yaml`의 `nav.door.align_distance_m`, 계획 기준점 P). 진입 전 문 폭 방향에 수직으로 차체를 정렬하고 반대편 목표점까지 직선으로 통과한 뒤 저장 칸으로 계획합니다. 빈 차 복귀도 반대 방향으로 같은 순서를 따릅니다. 문 열림 대기와 차체·적재물 충돌 검사는 기존대로 적용됩니다. 로컬·ROS 제어는 같은 `Missions`를 사용하며 변경 후 해당 실행기를 재시작합니다.

### 지게차 속도와 FPS 확인

일반 주행 상한은 빈 차 전진 2.4 / 후진 0.9 m/s (기존의 3배), 적재 전진 2.0 / 후진 0.75 m/s (기존의 2.5배)입니다. `config/forklift.yaml`의 `nav.speed`·`nav.loaded_speed`로 나누며 로컬·ROS 양쪽에 적용합니다. 곡선의 횡가속·조향 한계, 가감속 한계, 문·도킹 직선 진입 0.30 m/s와 포크 조작 0.20 m/s는 유지하므로 전체 임무 시간이 같은 비율로 줄지는 않습니다.

2026-12-17 실행 로그에서 19~23 FPS 구간의 `arm1>forklift>carry`는 프레임당 약 9~11 ms였습니다. 운반 묶음의 USD 자세 갱신이 확인된 병목입니다. 경로 계산은 ROS PC에서 수행됩니다. 자세 쓰기 핸들 캐시·USD 변경 알림 묶기·정지 중 중복 쓰기 생략을 우선 비교할 수 있으며, 이 성능 최적화 자체는 아직 적용하지 않았습니다.

### ROS 연결 그래프

[현재 ROS 2 구성 그래프](docs/ros_graph/index.html)는 전체·반입·웹·순찰·DB를 나눠 보여 줍니다. 소스와 재생성은 `render_ros_graph.py`, 관측 정보는 `docs/ros_graph/graph_snapshot.json`입니다.
