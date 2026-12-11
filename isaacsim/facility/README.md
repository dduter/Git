# Nuclear Waste Facility (`isaacsim/facility`)

방사성 폐기물 인수·제염·오버팩·저장 시설 **개정 확정안 (`29.5m × 17.8m`)** 의 Isaac Sim 5.1.0 독립 3D 빌더, 산업안전 자동문·에어락, 3분기 컨베이어, 바닥 마킹 `Load A/B` + 남쪽 `0.70m` 임시 거치 3단계 지게차 교환 모듈입니다. (`src/` ROS 2 패키지와 100% 독립 관리)

---

## 1. 확정 시설 규격 (Single Source of Truth: `isaacsim/config/facility_zones.yaml`)

| 항목 | 확정 규격 | 검증 수치 |
| :--- | :--- | :--- |
| **시설 외곽** | **`29.5m × 17.8m`** (서측 작업홀 `18.6m` + 동측 저장고 `10.9m`, 벽 높이 `4.2m`, 북측 외벽 완전 밀폐 `NorthWall_Solid`) | 차폐벽 `38`개, `FloorBase` `Z=+0.002m` (+2mm 상향), 단일 `PhysicsScene` |
| **로봇 대수 (고정 5대)** | `ARM #1` (Clean), `ARM #2` (Overpack 전용), `Decon Arm` (UR10), `Forklift B` (x1), `Nova Carter` | 추가 로봇 0대 |
| **`ARM #1` 리치 & 7시/5시 배치** | 베이스 `(12.50, 14.55)` ↔ `[3] Clean 픽업 (10.65, 14.55)` (`1.85m`), `Load A (11.40, 12.70, 7시)` · `Load B (13.60, 12.70, 5시)` | 최외곽 드럼 `2.59m < 2.80m` |
| **남쪽 임시 거치 & 측면 보충** | `Buffer A (11.40, 10.70)` · `Buffer B (13.60, 10.70)` (테두리 간격 **`0.70m`**), `빈 팔레트 보충 스택 (17.20, 16.20)` | `ARM #1` 반경 외부(`3.23m`), 측면 진입 서측 `3.90m` · 동측 `4.15m` |
| **단일 지게차 3단계 교환** | `STEP1_TO_BUFFER (0.70m 직선 후진)` → `STEP2_REFILL_EMPTY (측면 빈 팔레트 선보충)` → `STEP3_DELIVER_BAY (Bay A/B 적재)` | `ARM #1` 적재 중단 시간 최소화 |
| **`ARM #2` 리치 & 남측 320L** | 핫셀 내부 `(9.10, 4.40)`, 남측 320L+1×1 팔레트 공급 + 내부 `320L Lid Magazine` | `Lid Mag 1.90m` · `Overpack 1.25m` · `FAIL 1.70m` · `Bypass 2.25m` |
| **지게차 중앙 통로** | 핫셀 동측 벽(`X=11.55`) ~ 중앙 차폐벽(`X=18.60`) | **`7.05m`** 여유 폭 |
| **고정 비전 카메라 (2대)** | `Cam1_IntakeScanner (1.65, 14.55, 3.20)` · `Cam2_PalletizingOverhead (12.30, 13.45, 4.10)` | `5 Hz` / On-Demand 경량 촬영 |
| **산업안전 자동문 4종** | `CLEAN AUTO-DOOR (ISO 13849+RPM)`, `QUARANTINE AUTO-DOOR (3초 바퀴제염)`, `PATROL AIRLOCK (이중 롤업문+3초 제염)`, `SEALED 320L EXIT AIRLOCK` | `airlock_invariant_ok = True` (동시 개방 원천 차단) |
| **순찰로봇 ALARA & 카메라** | 청정 창고 `HOME_SAFE (27.55, 12.20)` / 격리실 비상 대피 `Q_SAFE (27.55, 2.20)` / `front_hawk` 평시 OFF(`0%` 유휴 GPU) + On-Demand 스냅샷 | 2D 맵 `src/nuclear_fleet_nav/maps/facility.pgm` (`590×356 @ 0.05m/px`) |

---

## 2. 모듈 구성

| 파일 | 역할 | CPU Import-Safe |
| :--- | :--- | :---: |
| `layout_spec.py` | `isaacsim/config/facility_zones.yaml` 로드, 북측 밀폐벽 포함 38개 벽체 생성, 리치·후진 버퍼·측면 진입 여유폭 검증 | ✅ |
| `facility_builder.py` | Isaac Sim 5.1.0 3D USD 씬 빌더 (`FloorBase` +2mm, 바닥 마킹칸, 차폐벽, 자동문, 컨베이어, 카메라 2대) | ✅ |
| `auto_door_controller.py` | ISO 13849 / RPM / 3초 제염 / 이중 에어락 상호 배타 인터락 상태 머신 & JSON 명령 처리 | ✅ |
| `conveyor_router.py` | 방사능 농도순 3분기 라우터 + 단일 지게차 3단계 팔레트 교환 + 남측 320L & `Lid Magazine` | ✅ |
| `mockup_pallet_factory.py` | KORAD 2×2 4드럼 목업 팔레트, 320L 오버팩+1×1 팔레트, 내부 뚜껑 매거진 생성기 | ✅ |
| `sim_runner.py` | Isaac Sim 5.1.0 실실행기 (`--no-ros2` 단독 렌더링/FPS 및 `--enable-ros2` 브리지 지원) | - |
| `test_facility.py` | `isaacsim/` 단독 배치·자동문·3단계 지게차 교환·제염부스·패키지 격리 단위 테스트 | ✅ |
| `render_floorplan.py` | `isaacsim/config/facility_zones.yaml` 기반 2D CAD 평면도([facility_floorplan.png](./facility_floorplan.png)) · 동선 평면도([facility_floorplan_routes.png](./facility_floorplan_routes.png)) 생성기 | ✅ |

---

## 3. 실행 및 검증 명령어

### A. 독립 단위 테스트 (`isaacsim/` 단독 & `src/` 단독)
```bash
cd ~/rokey_project_b1_pjt3

# 1) Isaac Sim 모듈 단독 테스트 (ROS 2 미사용 환경에서도 실행 가능)
pytest -q isaacsim/facility/test_facility.py

# 2) ROS 2 패키지 전체 테스트
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ROS_DOMAIN_ID=59 pytest -q src/nuclear_fleet_nav/test/ src/nuclear_manager/test/ src/nuclear_decon_arm/test/
```

### B. 렌더링·FPS 단독 확인 및 ROS 2 통합 실행 (Isaac Sim 5.1.0 + Nav2 + SCADA)
> **주의**: Isaac Sim Python 3.11 실행 시 부모 쉘에 시스템 `/opt/ros/jazzy` 환경변수가 섞이면 `_rclpy_pybind11` ABI 충돌이 발생하므로 반드시 격리 실행합니다.

```bash
# [단독 렌더링·FPS 측정] ROS 2 없이 Isaac Sim 3D 시설만 즉시 구동
cd ~/rokey_project_b1_pjt3
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/facility/sim_runner.py --no-ros2

# [통합 터미널 1] Isaac Sim 5.1.0 + ROS 2 브리지
cd ~/rokey_project_b1_pjt3
ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/facility/sim_runner.py --enable-ros2

# [통합 터미널 2] Nav2 + Nova Carter 순찰 (내장 맵 share/nuclear_fleet_nav/maps/facility.yaml · 초기 자세 27.55, 12.20)
source /opt/ros/jazzy/setup.bash && source ~/rokey_project_b1_pjt3/install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol_nav2.launch.py \
  use_sim_time:=true use_mock_nav:=false

# [통합 터미널 3] 중앙 관제 + SCADA 웹 대시보드
source /opt/ros/jazzy/setup.bash && source ~/rokey_project_b1_pjt3/install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090
```
