# Nova Carter 순찰로봇 (`isaacsim/nova_carter` · `ros2_ws/src/nuclear_fleet_nav`)

**"ROS 2 노드가 판단하고, Isaac Sim 이 움직입니다 — 둘은 `/patrol/sim` 아래 표준 메시지 토픽으로만 만납니다."**

타 공정 패키지(`nuclear_interfaces`, `nuclear_manager` 등)에 전혀 의존하지 않는 순찰로봇 단독 수직 모듈입니다. `isaacsim/nova_carter/`와 `ros2_ws/src/nuclear_fleet_nav/` 두 디렉토리만 복사하면 어떤 팀 통합 워크스페이스에도 그대로 이식됩니다.

## 1. 계층 및 파일 구성

### ROS 2 판단 계층 (`ros2_ws/src/nuclear_fleet_nav`)
- `/patrol/manager` (`patrol_manager_node.py`): 최상위 순찰 매니저. 운전(`start`) · 정지(`stop`) · 비상정지(`estop`) · 해제(`reset`) `std_srvs/Trigger` 서비스, 하위 노드 종속성 판정(`navigator` + `inspector`), 실시간 슬롯 매니페스트 중계(`/patrol/manager/slot_manifest`), 점검 기록·경보 집계(`/patrol/manager/{status,inspection_log,alerts}`).
- `/patrol/navigator` (`patrol_navigator_node.py`, `pallet_inspect_runner.py`): Nav2 경로 주행, 2D LiDAR 정차·도킹, 빈 구획 미등록 적재물 LiDAR 스캔, 순찰 에어록 이중문 통과, ALARA 속도 제한·대피·안전 감시.
- `/patrol/inspector` (`patrol_inspector_node.py`, `inspector_engine.py`): 마스트 2축 Pan-Tilt 촬영 요청, OpenCV/ZXing 바코드·숫자 판독(감마 보정 포함), 하단(0.55 m)·상단(1.58 m) 2채널 선량 연립 역산 및 NNLS 단일 이상 드럼 특정.

### 경계 토픽 (`/patrol/sim/*` — `std_msgs/String` JSON · `std_msgs/Bool`)
- `/patrol/sim/layout` (`TRANSIENT_LOCAL` 래치), `/patrol/sim/state` ← 배치 정보 1회 및 링크 상태·지연 계측
- `/patrol/sim/drive_cmd`, `/patrol/sim/estop` → Isaac Sim 주행 워치독(`command_timeout_s`) 및 비상정지
- `/patrol/sim/facility_estop` (중앙 `nuclear_manager`, 래치) → 순찰 매니저 출발·귀환·리셋 금지, Isaac Sim 주행 차단. 중앙 매니저가 보이는데 값을 아직 못 받았으면 정지로 봅니다. 통합 운용에서는 `require_facility_estop:=true` 로 값을 받기 전까지 출발을 막습니다. 중앙 리셋은 시설 래치를 먼저 풀고 순찰 래치를 풉니다. 중앙 매니저는 리셋 기록(`logs/facility_estop_cleared.json`)이 없으면 정지 상태로 시작하므로 처음 한 번은 리셋이 필요합니다.
- `/patrol/sim/cam/request` ↔ `/patrol/sim/cam/captures` → 마스트 2축 Pan-Tilt(`tier`, `camera_pan_deg`, `camera_pitch_deg`) 촬영 및 2채널 선량 동시 기록
- `/patrol/sim/dose` ← 2 Hz 하단·상단 공간선량 및 좌표
- `/patrol/sim/gates/cmd` ↔ `/patrol/sim/gates/state` → 순찰 에어록 북문·남문 개폐 및 3단계 제염
- Nav2 센서·구동은 Isaac Sim 내장 OmniGraph `/nova_carter/{scan, odom, cmd_vel, tf, tf_static}`을 그대로 사용합니다.

### Isaac Sim 물리 실행 계층 (`isaacsim/nova_carter`)
- `config/ros_control.yaml` & `ros_control.py` (`PatrolSimControlLink`): `PATROL_CONTROL`(`local` | `ros` | `drive,cam,dose,gates`)로 제어 부분을 고르고, 격리된 `rclpy.Context` + 백그라운드 executor 스레드로 반입 라인 `SimControlLink`와 충돌 없이 공존합니다.
- `patrol_runtime.py` (`PatrolRuntime`): 노바카터 스폰, 미사용 센서 18개 비활성화, 마스트 2축 Pan-Tilt D455 및 상·하 선량 프로브 구동, `TriggeredFrame` 캡처 (1280 × 800, 2026-12-16 에 1920 × 1200 에서 내림: 줄인 사진 시험에서 라벨 PASS 가 절반으로 줄어 먼 라벨은 다시 찍기가 늘 수 있음, `inspection_camera_usd.RESOLUTION`), 에어록 문 물리 구동을 담당합니다(판단 로직 없음).
  - 돛대 카메라 촬영 (`TriggeredFrame`) 은 반입 라인에서 순찰을 준비할 때 렌더 제품을 만듭니다 (`PatrolRuntime.prepare_capture`, 예전에는 재생 중 첫 촬영 때 만들며 한 번 멈춤). `INTAKE_CAPTURE_VIEWS=shared` (반입 라인 `intake_line.sh` 기본) 면 렌더 제품을 찍을 때만 켜고 끄지 않고, 같은 1280 × 800 인 ARM #3 손목 카메라 (캔버스 `INTAKE_CAPTURE_CANVAS=1280x800` 이면 재포장 · Cam2 · 적재 모니터 카메라도) 와 켜 둔 렌더 제품 하나를 함께 씁니다 (`scene/facility/capture_views.py`: 켜고 끌 때마다 Kit 이 뷰포트를 다시 만들어 렌더가 약 150 ms 멈추고 화면이 깜빡임. 2026-12-16 반입 라인 21 분에 돛대 카메라만 71 번 켬).
- `patrol_sim.sh` & `run_patrol_sim.py`: 컨베이어·로봇팔·지게차 없이 시설 건물·창고 드럼·에어록·노바카터만 띄우는 순찰 전용 단독 실행기입니다.
- `carter_usd_setup.py`, `inspection_camera_usd.py`, `pallet_inspection.py`, `standalone_patrol_driver.py`: USD/카메라/라벨/내장 단독 주행 보조 모듈.
- `intake_patrol.py`: 반입 라인 (`scene/conveyor_diverter/intake_line.sh --patrol on|ros|off`) 에 Carter 를 함께 띄우는 연결. USD 를 만들 때 `attach_patrol`, 재생 중 `IntakePatrol` 이 `PatrolRuntime` · `PatrolSimControlLink` · (on 일 때) `StandalonePatrolRig` 를 돌립니다. World 없이 반입 라인 물리 단계에서 돌고, 순찰 에어록 문만 움직이며, 지게차 (Forklift C) 와 서로 비킵니다. 지게차가 임무 중이면 (`forklift_busy`) Carter 는 제자리에서 서지 않고 가장 가까운 순찰 에어록 안으로 피해 문을 닫고 기다렸다가 (`REFUGE_FOR_FORKLIFT`, `standalone_patrol_driver.py`) 지게차가 쉬면 순찰을 이어 갑니다 (테스트 `tests/test_patrol_clears_for_forklift.py`). 시설 실행기(`sim_runner.py`)도 Forklift B 계획기가 바쁘면 같은 값을 넘깁니다. `--patrol` 을 주지 않으면 라인 제어를 따라갑니다: `--control ros` 면 ros (Nav2 · 순찰 노드가 몲, `ros2 launch nuclear_intake intake.launch.py` 가 `nuclear_fleet_nav patrol.launch.py` 를 함께 띄움), 아니면 on (Isaac Sim 안). 테스트 `tests/test_intake_patrol.py`.
- `ros_graph_trim.py`: 반입 라인에서 재생 전에 Carter 의 쓰지 않는 일을 덜어냅니다 (세션 레이어, `INTAKE_PATROL_TRIM=on` 기본, `off` 로 끔). Kit 프로파일러 (2026-12-16) 에서 `transform_tree_odometry` 의 `tf_tree_base_link_to_sensors` (센서 프레임 20 여 개) 2.6 ms + `tf_tree_base_link_to_chassis` (관절 트리 전체) 2.3 ms + `ros2_qos_profile` 파이썬 노드 0.7 ms 를 프레임마다 메인 스레드에서 썼습니다. ① 두 TF 트리를 `/nova_carter/tf_static` (정적, transient local) 으로 바꾸고 `IsaacSimulationGate` 로 60 틱마다 한 번만 냅니다. base_link 에 붙어 움직이지 않는 프레임이라 tf2 에는 같습니다 (바퀴 · 캐스터 관절 각도만 멈춘 값으로 보임). `odom -> base_link` 와 `/nova_carter/odom` 은 그대로 프레임마다 냅니다 (`ros_contract.yaml`: odom -> base_link -> front_2d_lidar). ② `ros2_qos_profile` 을 떼어 냅니다 (프로필이 기본값 reliable · depth 10 이라 비운 것과 같음). ③ 읽는 그래프가 이미 꺼진 IMU 5 개 (차체 · Hawk) 를 비활성 prim 으로 두고 센서 TF 대상에서도 뺍니다. `isaacsim.sensors.physics` 는 IMU prim 이 하나라도 있으면 재생 때 부모 (chassis_link) 강체 뷰를 만들어 물리 스텝마다 속도를 읽는데 (`PluginInterface.cpp` 의 `onPhysicsStep`: `getVelocities`, GPU 뷰면 `cudaStreamSynchronize`), 반입 라인에서는 물리 스텝 12 번마다 RTX 라이다 스캔이 끝난 직후 여기서 31 ~ 35 ms 멈췄습니다. `enabled=False` 로는 뷰가 그대로라 멈춤도 그대로였습니다 (2026-12-16 20:22 실행). 미리 확인해서 그래프 · 노드 · 속성이 맞지 않으면 아무것도 바꾸지 않고 경고만 합니다. Isaac Sim 실행으로는 아직 확인하지 않았습니다. 테스트 `tests/test_ros_graph_trim.py`.
  - 앞 2D 라이다: 기본은 RTX 입니다. **`INTAKE_PATROL_LIDAR=physx` 는 이 Carter 에서 쓸 수 없습니다**: 라이다 자리가 Carter 충돌체 안이라 광선이 모두 최소 거리 0.05 m 에서 맞습니다 (2026-12-16 반입 라인에서 확인, 첫 스캔 검사가 경고함). 아래는 physx 를 줄 때의 동작입니다. 재생을 누르기 전에 RTX 라이다 대신 PhysX 광선 라이다를 씁니다 ( `prepare_lidar` → `carter_usd_setup.use_physx_front_lidar`, 세션 레이어라 USD 를 다시 만들지 않음). RTX 라이다 prim 과 같은 자세에 `chassis_link/physx_front_2d_lidar` 를 두고 `IsaacReadLidarBeams` → `ROS2PublishLaserScan` 그래프(`ros_physx_lidar`)로 같은 `/nova_carter/scan` (frame `front_2d_lidar`, 360°, 0.1125°, 0.05 ~ 30 m, 10 Hz, 시뮬레이션 시간)을 냅니다. RTX 렌더 제품 노드는 `inputs:enabled=False`(에셋의 원래 상태)로 끕니다. 렌더 스레드가 병목인 반입 라인에서 렌더 제품 하나를 빼려는 것입니다. 다른 점: 충돌체만 보므로 볼라드 · 탱크 같은 장식(`collide=False`)은 안 보이고, 맞지 않은 광선은 -1 대신 최대 거리입니다. 재생 3 초 뒤 첫 스캔을 한 번 보고, 광선이 거의 다 최소 거리 안(라이다가 Carter 충돌체 안)이면 경고합니다. 라이다를 충돌체 밖으로 옮기려면 frame 과 TF 를 함께 바꿔야 해서 하지 않았습니다.

## 2. 내 PC에서 순찰 단독 시뮬레이션 실행

**방법 A — 원클릭 통합 실행 (`intake_all.launch.py` 와 동일 방식, 창 닫으면 전체 종료):**
```bash
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --symlink-install --packages-select nuclear_fleet_nav)
source ros2_ws/install/setup.bash
ros2 launch nuclear_fleet_nav patrol_all.launch.py demo:=true auto_start:=true use_rviz:=true
```

**방법 B — Isaac Sim 과 ROS 2 를 터미널별로 분리 실행:**
```bash
# 터미널 1 (Isaac Sim 순찰 전용 실행기 — ROS 2 셸 환경변수를 자동 정리함)
bash isaacsim/nova_carter/patrol_sim.sh --control ros --demo --cutaway-roof --no-decor

# 터미널 2 (ROS 2 Nav2 + /patrol/{manager, navigator, inspector} 3노드)
source /opt/ros/jazzy/setup.bash && source install/setup.bash
export ROS_DOMAIN_ID=129 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch nuclear_fleet_nav patrol.launch.py demo:=true use_rviz:=true
```

터미널 3 — 운영자 / 상위 매니저 제어 명령:
```bash
# 운전 · 정지 · 비상정지 · 리셋
ros2 service call /patrol/manager/start std_srvs/srv/Trigger
ros2 service call /patrol/manager/stop  std_srvs/srv/Trigger
ros2 service call /patrol/manager/estop std_srvs/srv/Trigger
ros2 service call /patrol/manager/reset std_srvs/srv/Trigger

# 특정 팔레트 면 1회 재점검 (예: B1_FRONT)
ros2 topic pub --once /patrol/manager/command std_msgs/msg/String \
  '{data: "{\"action\":\"RECHECK\",\"target_viewpoints\":[\"B1_FRONT\"]}"}'
```
런치 시 바로 출발시키려면 `auto_start:=true`를 덧붙입니다.

## 3. 팀 통합 씬 이식 방법 (3줄 연결)

팀 통합 Isaac Sim 실행기에서 노바카터를 붙일 때는 아래 3단계만 호출하면 됩니다:
```python
from nova_carter.patrol_runtime import PatrolRuntime
from nova_carter.ros_control import PatrolSimControlLink

# 1) 스테이지 생성 시 (기존 공유 door_ctrl 전달 가능; 격리 rclpy Context 로 반입 SimControlLink 와 충돌 없음)
patrol_rt = PatrolRuntime.spawn_in_stage(world, stage, cfg, use_ros2=True, door_ctrl=door_ctrl, owns_doors=False)
patrol_link = PatrolSimControlLink(control="ros", zones_file=args.zones_file, start_ros=True)

# 2) 매 물리 스텝 루프 안에서 (종료 시 patrol_link.close())
patrol_link.step(patrol_rt, dt_step, sim_now)
```
상위 전사 통합 매니저(또는 대시보드)는 `/patrol/manager/{start,stop,estop,reset}` 서비스와 `/patrol/manager/{command,slot_manifest,status,inspection_log,alerts}` 토픽만 연결하면 됩니다.

## 고도화 백로그 (구현 보류)

> 아래 항목은 모두 설계 기록이며 현재는 구현하지 않습니다.

### 1. 목표와 핵심 구조
- **목표** — 팔레트 점검 결과가 들어오면 Nova Carter가 관련 관측과 이력을 자동 조회해 이상 여부(등록·관측 위치 불일치, 반복 판독 실패)를 판단하고, 부족한 증거를 예정 순찰 경로 안에서 능동적으로 확인해 불필요한 재촬영·재방문을 줄입니다.
- **시설 온톨로지 · 지식그래프** — 현장 배치에 맞춰 `구역(청정·격리·에어록) → 팔레트 → 촬영 면(FRONT·MID_N·MID_S·REAR) → 드럼` 관계에 카메라 시점별 가시성(`camera_id`), 구역 선량 한계, 에어록 통과 규칙, 적재·이동 이력을 시간·출처와 함께 연결합니다.
- **입력 조합** — 사진과 바코드 결과에 촬영 면, `camera_id`, LiDAR 도킹(`shift_m`, 원 피팅 드럼 수), 선량(`dose_msvh`), 직전 순찰 결과, 마지막 적재·이동 기록을 조합합니다.
- **구조화된 출력** — 정형 판정(`status`: `정상` / `재점검 필요` / `위치 불일치` / `판정 보류`, `next_action`, `evidence_ids`)과 관제자용 근거 요약(`summary`)을 함께 기록합니다.

### 2. 자율 판단 · 재점검 연동 흐름과 확장
1. **점검 결과 수신** — 팔레트 점검마다 촬영 면, 사진, 바코드 판독, 도킹 결과를 해당 팔레트의 이전 관측과 연결합니다.
2. **부족한 근거 확인** — 최근 적재·이동 이력과 LiDAR 결과를 대조해 드럼 존재와 ID 확인 여부를 구분합니다.
3. **후속 관측 선택** — 기존 관측으로 ID를 확인하면 추가 촬영 없이 갱신하고, 확인이 필요하면 같은 드럼이 보이는 **이번 순찰의 남은 예정 촬영 지점**을 우선 선택합니다.
4. **판정과 재방문 후보 갱신** — 예정 지점에서 ID가 확인되면 재방문 후보를 해제합니다. 다른 위치에서 확인되면 위치 불일치를 기록하고, 끝까지 미확인이면 `판독 미확인(판정 보류)`으로 남겨 우선순위에 따라 재방문 후보에 올립니다.

- **순찰 행동 · 공정 · 대시보드 연동** — 그래프 출력을 관제 알림에만 쓰지 않고, 예정 경로 내 재확인 플래그·재방문 취소, 반복 실패 면을 피한 촬영 면 우선순위 조정, 이상 구역 우선 순찰에 반영합니다. 반입 라인(`/intake/manager` 등)과 지게차 이동 이력이 들어오면 도착 구역 검증 순찰이나 후속 작업 후보를 생성하며, 대시보드에서는 같은 그래프와 근거 ID를 조회하는 읽기 전용 자연어 질의(Q&A)로 확장합니다.
- **이벤트 기반 추가 촬영** — 청정 창고 A·B의 정기 라벨 점검 외에도, 격리 구역(Q1/Q2) 입·출고 및 선량 이상 확인, 지게차 이동 직후 위치 불일치 검증, 장애물·도킹 실패·안전 경보 시점의 현장 증거 확보가 필요할 때만 요청 기반 1장 스냅샷을 촬영합니다.
- **도입 순서 (3단계)** — ① **기존 로그 재생**(규칙·LLM 비교 및 효과 검증) → ② **실시간 판단 기록**(관제에 판정·근거·후보 기록) → ③ **예정 경로에 재점검 연동**

### 3. 사전 수집 데이터와 검증 기준
- **수집 항목** — ① **순찰 관측**(회차, 시각, 구역·팔레트·면, `camera_id`, 원본 사진, 바코드 결과, 도킹 성공 여부 — 첫 촬영·재촬영 모두), ② **적재·이동 이력**(드럼 ID, 출발·도착 위치, 실제 이동 시각, 기록 반영 시각), ③ **촬영 면별 관측 결과**(어느 면에서 보이고 읽혔는지), ④ **실제 상태와 원인**(씬 배치 기준 정답, 가림·저조도·도킹 실패·주행 이탈·실제 위치 불일치 구분), ⑤ **재점검 비용**(방문 순서, 추가 촬영 횟수, 재방문 거리·시간, 순찰 종료 시 미확인 드럼 수)
- **수집 원칙** — B2 같은 팔레트 한 곳부터 정상 판독, 한 면 미판독, 다른 면 확인 성공, 위치 불일치 사례를 모읍니다. 주행 경로 안정화 전이라도 도킹·촬영이 이루어진 구간부터 먼저 수집하되, 주행·도킹 실패에 의한 미판독은 라벨링 시 분리하고 순찰 효율·재방문 거리 벤치마크는 주행 안정화 이후 로그로 평가합니다.
- **도입 · 검증 기준** — 기존 방식과 같은 필수 점검 범위에서 실제 위치 불일치 탐지율, 판독 실패→누락 오분류 건수, 판정 보류 해소율, 불필요한 추가 촬영·재방문 거리를 비교합니다. LLM은 같은 입출력에서 규칙 기반 판단보다 의미 있는 개선이 확인될 때 채택합니다.

### 4. 안전 경계 · 통신 · 자원 분리 원칙
- **주행 안전 3원칙** — 실시간 주행·충돌 방지·비상정지는 기존 Nav2·`collision_monitor`·`patrol_safety.py`가 전담합니다. ① 금지 구역(고선량 제한 구역, 로봇팔 반경, 미개방 구역, 벽 주변)은 Keepout으로 차단하고, ② 지식그래프는 `facility_zones.yaml`에 등록된 **검증된 안전 관측 지점 목록 안에서만** 목적지·순서를 고르며, ③ 구역 이동 시 기존 `PatrolPlanner`·`_cross_airlock`·지게차 양보 절차를 반드시 거칩니다.
- **차체 · 카메라 시점 제약** — 하단 카메라(약 0.35 m)는 시선이 낮아 가림 한계가 있고, 상단 마스트 카메라는 가시성이 넓어지는 대신 전고(클리어런스)·근거리 하단 사각지대·LiDAR와의 높이 분리 보정이 필요합니다. 온톨로지에 `camera_id`별 화각·통과 높이·면별 물리적 관측 가능 여부를 관리해 불가능한 재촬영을 막고 필요 시 타 공정·지게차에 위임합니다.
- **최상단 매니저 노드 경유 원칙 (통신 구조 고정)** — 모든 기본 ROS 2 제어·상태·작업 요청·관제 알람 통신은 반드시 최상단 매니저 노드(`nuclear_manager` 등 각 라인·플리트 최상위 매니저)를 거칩니다. 판단 모듈·지식그래프·대시보드·타 공정 노드가 순찰 노드에 직접 P2P 명령을 보내 기존 통신 구조를 바꾸지 않으며, 사진 원본 대신 파일 경로와 경량 JSON 메타데이터만 이벤트 단위로 주고받습니다.
- **실행 환경 및 자원 분리** — 독립 수집기·규칙·SQLite 판단은 CPU·디스크 기반 별도 프로세스로 실행해 Isaac Sim 프레임과 GPU 점유율에 영향을 주지 않습니다. Isaac Sim과 로컬 GPU LLM은 동시에 띄우지 않고, 실시간 LLM 연동은 비동기 외부 API(또는 별도 머신)와 타임아웃·규칙 요약 폴백으로 처리합니다.

### 5. 참고 문헌 적용 및 우리 시설 맞춤 변형
- **KnowRob 2.0 (*Beetz et al., ICRA 2018*) — 가상 지식베이스**: 대형 그래프 DB(Neo4j 등) 상시 복제 없이, 정적 YAML(`facility_zones.yaml`·`drum_specs.yaml`)과 로그(`inspections.jsonl`·매니저 이력)를 SQLite 가상 뷰로 필요 시점에만 조합합니다.
- **SayPlan (*Rana et al., CoRL 2023, arXiv:2307.06135*) — 계층 축소 · 국소 서브그래프 · 검증 루프 + 도메인 변형**: 전체 그래프 대신 해당 팔레트(1-hop)와 관련 드럼 이력만 잘라 전달하고 경로 계획은 Nav2에 위임하며, `nuclear_manager` 하달 전 경량 규칙 검증기(허용 지점·에어록·문·선량·배터리)로 사전 검증합니다. 가정집 3D 씬 그래프를 **가시성(`camera_id`)·선량·에어록 제약이 포함된 시설 공정 그래프**로 변형합니다.
- **REFLECT (*Liu et al., CoRL 2023*) — 계층적 경험 요약 · 실패 역추적 변형**: 로그를 `센서·관측 요약 → 이벤트 요약 → 서브골 요약` 3단으로 압축하고, 오디오·관절 대신 **LiDAR 도킹(`shift_m`)·선량(`dose_msvh`)·에어록/지게차 이벤트**를 써서 *주행/에어록 실패 vs 도킹 실패 vs 가림*을 분리 진단합니다.
- **Active Perception / IPP (*Revisiting Active Perception, PMC6954017 등*) — 도메인 목적 함수 변형**: 3D 복원 대신 `(예정된 남은 면에서 미확인 드럼 ID 확인 확률 × 최근 이동·선량 중요도) ÷ 추가 이동·촬영 비용`으로 점수화해 비용이 거의 0인 예정 경로 내 지점을 최우선 선택합니다.
- **KnowNo (*Conformal Abstention*) — 자가 재확인 트리거 변형**: 사전 데이터셋으로 보정한 불확실성 임계값을 넘으면 바로 사람에게 묻지 않고 **예정 경로 내 추가 증거 수집**을 먼저 자동 실행하며, 그래도 모호할 때만 `판정 보류`로 관제에 넘깁니다.
- **Temporal Knowledge Graph + 객체 영속성 · LightRAG (*arXiv:2410.05779*)**: SQLite에서 `last_seen`·시간 감쇠 신뢰도를 계산하고, 로그 추가 시 증분 갱신만 수행하며 조회 시 저수준(특정 드럼·팔레트)과 고수준(구역·기간별 반복 패턴)을 함께 검색합니다.
- **System 1 / System 2 분리 및 배제 대상**: 1차 정형 판정은 CPU 규칙·그래프 질의(또는 Laya 같은 경량 분류기)로 즉시 처리하고 LLM은 이상 설명·Q&A에만 비동기로 씁니다. GPU 점유가 큰 3DGS/NeRF 기반 NBV(`NeU-NBV`, `ActiveGS`), GNN 예측기, 대형 VLM 상시 추론은 제외합니다.

### 별도 PC에서 순찰 스냅샷 보기

`ros_control.py`는 촬영 완료 이벤트에 8 MiB 이하 PNG의 `png_base64`를 포함합니다. 중앙 매니저가 이를 자기 스냅샷 폴더에 저장하므로 관제 PC와 시뮬레이션 PC가 달라도 통합 관제의 순찰 스냅샷을 볼 수 있습니다. 연속 카메라를 켜지는 않습니다.
