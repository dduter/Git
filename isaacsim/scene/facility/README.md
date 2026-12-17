# 방사성 폐기물 처리·저장 시설 씬 (`isaacsim/scene/facility`)

방사성 폐기물 인수·분류·재포장(오버팩)·저장 시설 **`36.0 m × 20.0 m` 중형 실차폐 스케일 씬**의 Isaac Sim 5.1.0 3D 빌더, 구역별 차등 중량 콘크리트 차폐벽·납유리 핫셀, 블랙박스 제염부스, `2안 보완` 저고도 근접 컨베이어 비전·기계식 L자 팔레트 가이드, 연속 랜덤 드럼 반입 및 남측 320L 오버팩 자동 공급, `ARM #1/#2/#3`·`Forklift B`·`Nova Carter` 통합 실행기 모듈입니다.

---

## 1. 핵심 시설 및 공정 규격 (`config/facility_zones.yaml`)

| 항목 | 현재 규격 및 배치 좌표 | 설계 의도 및 성능·안전 효과 |
| :--- | :--- | :--- |
| **시설 외곽 & 무광 마감** | **`36.0 m × 20.0 m`** (외벽 **`0.80 m`**, 중앙 차폐벽 **`X = 23.00 m` / 두께 `1.00 m`**, 저장고 격벽 **`1.00 m`**, 핫셀 **`0.60 m`**) | 전 재질 무광 Albedo(`roughness 0.84~0.95`, `ORM`/`Normal` 제거) 및 배경 구조물 `collide=False`로 70+ FPS 확보 |
| **v3 드럼 연속 랜덤 반입** | 서측 반입 터널 `[-1.20, 15.85]` → 메인 컨베이어 `Y = 15.85 m` (`중준위` / `저준위` / `런타임 찌그러짐 파손` + Code128 바코드·10자리 고유번호) | `yaw_deg = 90.0°` 정렬 상태로 이송하여 북측 근접 카메라에 `+X` 라벨·바코드·파손면 정면 노출 |
| **`2안 보완` 근접 비전 & 팔레트 센서** | 북측 저고도(`Z = 1.26 m`, `24 mm / 20.955 mm`) 근접 카메라 2대: **`Cam #1` `(2.35, 17.05)`**, **`Cam #2` `(12.50, 17.05)`** (거리 `1.25 m ≤ 1.40 m`) | Code128 바코드 판독 한계(`≤ 1.50 m`) 충족 + `Load A/B` 바닥 **기계식 L자 가이드(`±5 mm`)·안착 센서 인터록** + DB 슬롯 추적 |
| **블랙박스 제염부스** | `rect_xy: [4.40, 5.40, 7.50, 9.20]` (`mode: "black_box"` 불투명 음압 밀폐 하우징. 2026-12-16 동쪽으로 0.30 m: 제염 벨트 두 줄의 셔터 개구부가 북쪽 벽 가운데에 옴) | 액체 분사 물리 연산 배제로 디버그 속도 극대화 + 직교 컨베이어로 `PASS(북측 합류)` / `FAIL(핫셀 직결)` 분기 |
| **`ARM #1` & 무진동 `1.36 m` 팔레트** | `ARM #1` (`FANUC M-900iB/700E`): **`(14.60, 15.88, 0.35)`** ↔ 픽업 `(12.80, 15.85)` (`1.80 m`), `Load A (13.55, 14.40)` / `Load B (15.65, 14.40)` + 남측 `0.70 m` `Buffer A/B` | 고공 아치(`Z_ee = 2.38 m`) 무충돌 스윙, `1.36 m` 단일 평면 콜라이더 + 7슬랫 외형 팔레트로 4드럼 떨림 제로화 |
| **확장 오버팩 핫셀 (`ARM #2 → ARM #3`)** | `rect_xy: [7.50, 1.40, 15.80, 9.50]` (`8.30 m × 8.10 m`, 2026-12-16 제염 부스와 함께 동쪽으로 0.30 m, 가로 · 세로 1 m 씩 넓힘 (안 장비 자리는 그대로, 출구 에어록 x 15.80 · 출구 도크 x 16.95), 4개 코너 필라스터·코핑 완전 마감, 북·동 납유리 관측창)<br>• `ARM #2` (`FANUC`): **`(10.30, 5.20, 0.35)`** (200L 적입 전담)<br>• `ARM #3` (`Kawasaki RS080N`): **`(13.15, 6.45, 0.35)`** + 옆 뚜껑 매거진 **`(13.15, 7.95)`** | 대각 `3.11 m` 분리 + 교대 구역 인터록(`ISO10218_ARM2/ARM3_HOTCELL_ZONE_INTERLOCK`)으로 충돌 `0%`. `ARM #2`의 뚜껑 안착과 `ARM #3`의 V-밴드 체결 완료 후 반출 에어락 개방 및 남측 `[1×1 팔레트 + 빈 320L 오버팩]` 자동 보충 |
| **동측 16슬롯 저장고 & 다중로봇** | `Bay A/B` (각 4팔레트=16드럼, 총 32드럼) + `Q1/Q2` (각 4기, 320L 총 8기) / 지게차 통로 **`7.70 m`** | `PointInstancer` + 통합 블록 콜라이더 4개. `Forklift B`는 무센서 자율 전용(Teleop 제거), `Nova Carter`만 2D LiDAR 1개 + MCR 비상 원격제어 유지 |

---

## 2. 실행 명령어 (GPU PC)

```bash
# 1) 고속 디버그 모드 (UV 텍스처·장식·배경 인스턴서 생략, 빠른 부팅 및 양팔+뚜껑로봇+지게차 데모)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --fast-dev --demo-arms --demo-forklift

# 2) 특정 로봇만 단독 격리 디버깅 (--only scene | arms | arm1 | arm2 | arm3 | forklift | carter)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --fast-dev --only arm3 --demo-arms

# 3) 공식 NVIDIA 로봇/소품 에셋 로컬 캐시 복원 (최초 1회)
env -u PYTHONPATH ~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py

# 4) 전체 시설 씬 + ROS 2 브리지 구동 (시연용 15x 제염 배속 = 4.0초 / 실공정 1:1 = --decon-time-scale 1.0)
ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --enable-ros2 --demo-arms --demo-forklift

# 5) 단위 테스트 (ROS 2 미포함 순수 Python 격리 검증)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  python3 -m pytest -q isaacsim/scene/facility/test_facility.py isaacsim/scene/facility/tests/test_safety_fence.py isaacsim/scene/facility/tests/test_estop_buttons.py

# 6) 선택형 물리 반입 라인(--intake-line) 통합 실행 (conveyor_diverter + intake_inspection 연동)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --intake-line --intake-inspection auto
```

## 선택형 반입 라인 통합 (`intake_line_bridge.py`, `--intake-line`)

기본 실행(플래그 미지정)은 기존 시설 시뮬레이션 동작을 그대로 유지하며 `conveyor_diverter` / `intake_inspection` 을 import 하지 않습니다. `--intake-line` 을 주면 `intake_line_bridge.py` 어댑터가 시설 스테이지 위에 반입 게이트(`IntakeGate`), D455 카메라(`IntakeCam1`, `EntranceD455`), 물리 벨트·광전 센서·분기 암(`IntakeLine`, 120 Hz 물리 스텝)을 부착하고 `IntakeLineRuntime(arm=False)` 를 함께 구동합니다.

- **단일 ARM #1 소유권**: `FacilityDualArmRig` 가 `/World/Robots/ARM1_Fanuc700E` 와 `exec_arm1` 을 단독 소유하며, `IntakeLineRuntime` 은 `arm=False` 로 동작해 중복 스폰과 팔레트 충돌을 방지합니다.
- **우회 분기 연동**: 물리 분기점에서 `BYPASS` 로 빠져나간 드럼은 `conveyor_router.inject_bypass_corner_drum()` 으로 우회 터널 굽이에 이어져 기존 `ARM #2 → ARM #3 → ExitDock → Forklift B → Q1` 공정과 연결됩니다.
- **주요 옵션**:
  - `--intake-line`: 물리 반입 라인 활성화 (`--demo-conveyor-4cases` 와 병용 불가)
  - `--intake-inspection {auto,off,live,collect}` (기본 `auto`): 검사 서버 연동 모드 (`auto` 는 서버 미기동 시 자동으로 `off` 폴백, `live` 는 서버 미기동 시 즉시 종료)
  - `--intake-count N`: 반입 드럼 수 제한 (미지정 시 `drum_mix.yaml` 기본값)
  - `--intake-line-interval-sec SEC`: 반입 라인 투입 간격 (미지정 시 `drum_mix.yaml` 기본값)
  - 단위 테스트: `python3 -m pytest -q isaacsim/scene/facility/tests/test_intake_line_bridge.py`

## ARM #1 안전 펜스와 뮤팅 라이트 커튼 (`safety_fence.py`)

설정은 `config/facility_zones.yaml` 의 `cells.kuka_1_sorter.safety_fence` 입니다 (`ros2_ws/src/nuclear_fleet_nav/config/`, `ros2_ws/src/nuclear_manager/config/` 와 같은 내용). 바꾸면 Nav2 지도를 `generate_facility_map` 으로 다시 만듭니다 (펜스 막힌 변 · 볼라드가 지도에 들어감). KS B ISO 10218-2 · ISO 13857 · ISO 14119 를 참고해 배치했습니다.

| 항목 | 값 |
| --- | --- |
| 펜스 | `rect_xy` [11.55, 21.00, 17.65, 27.20] (로봇 작업 반경 2.55 m + 0.5 m 바깥), 높이 2.0 m, 하단 틈새 0.10 m (≤ 0.18 m), 반투명 철망 패널 + 기둥 (정적 충돌) |
| 벽 쪽 | 북쪽은 차폐 외벽이 방호 울을 대신해 펜스 없음 (`wall_sides`) |
| 지게차 출입구 | 남쪽, 적재 자리마다 하나: Load A x 12.60 ~ 14.58, Load B x 14.62 ~ 16.60 (폭 1.98 m) |
| 뮤팅 라이트 커튼 | 출입구마다 투광 · 수광 기둥, 뮤팅 센서 4 개 (커튼 선 바깥 S1 · S2, 안쪽 S3 · S4, 선에서 0.30 · 0.60 m, 높이 0.5 m), 뮤팅 표시등 (뮤팅 중에만 켬). 레이저 빔은 보이기만 함 (충돌 없음) |
| 그 밖의 개구부 | 서쪽 본선 컨베이어 (y 23.40 ~ 24.60), 북벽 팔레트 공급 투입구. 사람 침입 방호는 아직 없음 |
| 점검용 문 | 동쪽 y 21.60 ~ 22.50, 바깥으로 열림, ISO 14119 잠금 인터록 스위치 (닫힌 상태만 모델링, 지도에서는 벽) |
| 충돌 방지 볼라드 | 남쪽 펜스 바깥 모서리 (11.70, 20.85) · (17.50, 20.85), 높이 1.2 m |
| 비상정지 버튼 (모형) | `estop_buttons.py`: 출입할 수 있는 곳 (지게차 출입구 · 점검용 문 · 컨베이어 개구부) 마다 하나, 펜스 바깥 면, 개구부 가장자리에서 0.35 m, 높이 1.10 m (0.6 ~ 1.7 m), 노란 함 + 빨간 버섯형 Ø50 mm. ISO 13850 · IEC 60204-1 10.7 을 참고해 배치. 위치는 펜스 설정에서 계산 (설정 없음). **모형만: 눌러도 아무것도 멈추지 않습니다** (비상정지는 관제 -> `line_cmd` 의 `estop`) |

뮤팅 판정 (`MutingLightCurtain`, 순수 파이썬): 이웃 센서가 `t_seq_min_s` ~ `t_seq_max_s` 차이로 차례로 가려지면 뮤팅, 센서가 모두 풀리면 끝, `max_mute_s` 초과 또는 뮤팅 없이 커튼이 가려지면 보호정지 (커튼이 빈 뒤 `reset_after_clear_s` 에 리셋 = 시뮬레이션 대역). 반입 라인에서는 커튼 A · B 중 하나라도 감지하면 ARM #1 이 멈춥니다 (`conveyor_diverter/README.md` 의 "인터록"). 시설 실행기(`sim_runner.py`)의 Forklift B 에는 커튼을 아직 잇지 않았습니다.

정적 부품 병합: `_add_merged_parts` 는 같은 재질의 정적 상자 · 원기둥을 Mesh 하나로 만듭니다 (문틀 · 볼라드 · RPM 모니터, 셔터 레일 · 롤 후드, 컨베이어 다리 · 롤러, 펜스 기둥 · 센서 · 레이저). 펜스 기둥 · 볼라드의 합친 Mesh 는 보이기만 하고, 충돌은 기둥 · 볼라드마다 보이지 않는 상자 (`PostColliders/Post_NN`, `BollardColliders/Bollard_N`) 입니다. 합친 Mesh 에 충돌을 붙이면 지게차 계획 격자 (`forklift_nav.stage_map.collider_boxes`: 충돌체마다 AABB 하나) 가 펜스 사각형 전체와 두 볼라드 사이 출입구 앞을 막습니다 (2026-12-16 반입 라인에서 Load A 교체 실패).

## ROS 2 통합 실행

`ros2_ws/` 에서 `colcon build`로 ROS 2 패키지를 빌드합니다. 모든 노드는
`ROS_DOMAIN_ID=59`를 사용합니다. [Cam1 비전 노드](../../../ros2_ws/src/nuclear_vision/README.md)를
별도 터미널에서 실행한 뒤, ROS 2 터미널에서 관제와 순찰을 각각 기동합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/local_setup.bash
export ROS_DOMAIN_ID=59

# 관제 대시보드 http://127.0.0.1:8090
ros2 launch nuclear_manager manager.launch.py

# 별도 터미널에서 동일한 ROS 2 환경을 설정한 뒤 실행
ros2 launch nuclear_fleet_nav patrol_nav2.launch.py continuous_patrol:=true
```

GPU 터미널에서는 로컬 AI 프로세스가 종료된 상태에서 실행합니다.

```bash
ROS_DOMAIN_ID=59 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \
  isaac-safe ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py \
  --enable-ros2 --vision-backend ros2 --manager-dispatch --no-patrol --demo-arms
```

관제는 `/facility/conveyor/state`에서 4/4 만재 팔레트 또는 Exit Dock에 도착한
밀봉 오버팩의 배차 요청을 받고 `/forklift_b/mission_cmd`로 발행합니다.
시뮬레이터는 수락한 요청을 목록에서 제거합니다. 대시보드의 컨베이어 상태에서
대기 중인 배차 요청 수를 확인할 수 있습니다.


## 작업 위치 비전 검사

- Cam1은 드럼 정차 시 RGB 프레임을 요청합니다. 프레임은 일반 렌더 틱에서 받아
  분류기로 보내며, 촬영 대기 중에 시뮬레이션을 별도로 진행시키지 않습니다.
- ARM #1 픽업부의 고정 상방 깊이 카메라는 상면 높이·중심·기울기를 검사합니다.
  검사에 실패하면 그리퍼는 들어가지 않고 재촬영을 기다립니다. 기존 측면 Cam2는
  바코드와 측면을 관찰할 수 있도록 유지합니다.
- ARM #3 작업대의 고정 상방 깊이 카메라는 ARM #2가 물러난 뒤 뚜껑의 중심 편차,
  안착 틈새, 기울기를 검사합니다. V-밴드 레버는 빈 오버팩 공급 때부터 열려
  있으며, 뚜껑 검사 통과 후 같은 레버를 닫습니다.
- `--capture-milestones`를 지정하면 두 깊이 카메라의 최초 프레임도 저장합니다.
- 찍을 때만 쓰는 카메라 (`workcell_vision.TriggeredFrame`) 는 기본으로 렌더 제품을 찍을 때만 켭니다. 환경 변수
  `INTAKE_CAPTURE_VIEWS=shared` (반입 라인 `conveyor_diverter/intake_line.sh` 기본) 면 `capture_views.py` 가 해상도가 같은
  카메라끼리 켜 둔 렌더 제품 하나를 함께 쓰게 하고 찍을 때 그 카메라만 바꿉니다 (`INTAKE_CAPTURE_CANVAS=WxH` 면 그 크기 안에 드는
  해상도를 렌더 제품 하나로 모으고, 찍는 동안 조리개를 키운 뒤 가운데를 잘라 냄: `CanvasCrop`). Kit 은 렌더 제품을 켤 때마다 뷰포트를 새로
  만들고 끌 때 지우는데, 그때 모든 뷰 배치와 RTX 라이다를 다시 잡느라 렌더가 약 150 ms 멈추고 화면이 깜빡입니다
  (`conveyor_diverter/README.md` 의 "찍을 때만 쓰는 카메라"). 테스트: `python3 -m pytest -q isaacsim/scene/facility/tests/test_capture_views.py`.

## 천장과 실내 조명

기본 실행에는 높이 6.5 m의 콘크리트 지붕 패널과 하부 보, 높이 3.5 m의
핫셀 차폐 덮개가 배치됩니다. 제염부스에는 기존 밀폐 지붕을 유지합니다.
작업장·핫셀·제염부스·청정 및 격리 저장 구역에 고정형 등기구 6개를 배치하며,
외부용 DomeLight와 DistantLight는 낮은 세기로 유지합니다.
GUI의 기본 시점은 지붕 아래 작업장 전체를 조망하는 실내 카메라(`HallActionCam`)입니다. `--cutaway-roof`는 외부에서
내부 배치를 점검할 때 지붕만 화면에서 숨깁니다. 이 옵션에서도 지붕의 물리
충돌체는 유지됩니다. `--capture-views`는 외부 Top·Iso와 실내 Hall·HotCell
이미지를 별도로 저장합니다.
