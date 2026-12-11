# Nuclear Waste Facility (`isaacpjt/facility`)

방사성 폐기물 인수·제염·오버팩·저장 시설 **확정안**의 Isaac Sim 5.1.0 3D 빌더, 산업안전 자동문·에어락, 3분기 컨베이어, 목업 팔레트/320L 오버팩 공급, 순찰로봇·SCADA 관제 통합 패키지입니다.

---

## 1. 확정 시설 규격 (Single Source of Truth: `config/facility_zones.yaml`)

| 항목 | 확정 규격 | 검증 수치 |
| :--- | :--- | :--- |
| **시설 외곽** | `27.5m × 17.8m` (`X: 0~27.5`, `Y: 0~17.8`, 벽 높이 `4.2m`, 차폐벽 두께 `0.40m`) | 차폐벽 `42`개, 단일 `PhysicsScene` |
| **로봇 대수 (고정 5대)** | `ARM #1` (Clean), `ARM #2` (Overpack 전용), `Decon Arm`, `Forklift (x1)`, `Nova Carter` | 추가 로봇 0대 |
| **`ARM #1` 리치** | 베이스 `(10.55, 14.55)` (`Load A` 바로 남쪽, FANUC M-900iB `2.80m` 리치) | `[3] Pickup 1.90m` · `Load A 1.60m` · `Load B 1.90m` |
| **`ARM #2` 리치** | 핫셀 내부 `(9.10, 4.40)` (320L 삽입·뚜껑 밀봉 전용) | `Lid Mag 1.90m` · `Overpack 1.25m` · `FAIL 1.70m` · `Bypass 2.25m` |
| **지게차 중앙 통로** | 핫셀 동측 벽(`X=11.55`) ~ 중앙 차폐벽(`X=16.60`) | **`5.05m`** 직진 여유 폭 |
| **입고 3분기 (고→저 선량순)** | `[1]` `>2.0 mSv/h`·파손 (밀폐 차폐 터널) → `[2]` `>4.0 Bq/cm²` 제염부스 → `[3]` Clean (`A/B`) | `X: 3.15 < 5.05 < 8.65` |
| **제염부스 ↔ 핫셀 직결** | 음압 제염부스(`-25 Pa`) ↔ 밀폐 오버팩 핫셀(`-40 Pa`) 공유벽(`X=7.20`) 직결 | FAIL 대기 노출 `0%`, PASS 전용 청정 리턴(`원래 등급 유지`) |
| **북/남 벽 자동 공급** | 북측 2×2 목업 팔레트(`Load A` 단축·동쪽 3초 인터락 Outfeed / `Load B` 남쪽 Outfeed), 남측 320L+1×1 팔레트 + 내부 `320L Lid Magazine` | 4드럼 만재 시 자동 배출 및 교차 인터락 |
| **산업안전 자동문 4종** | 북측 `CLEAN AUTO-DOOR (ISO 13849+RPM)`, 남측 `QUARANTINE AUTO-DOOR (3초 바퀴제염)`, 동측 `PATROL AIRLOCK (2.2m 이중 롤업문+3초 제염)`, 핫셀 `SEALED 320L EXIT AIRLOCK` | `airlock_invariant_ok = True` (동시 개방 원천 차단) |
| **순찰로봇 ALARA & 카메라** | 청정 창고 `HOME_SAFE (25.55, 12.20)` / 격리실 비상 대피 `Q_SAFE (25.55, 2.20)` / `front_hawk` 평시 OFF(`0%` 유휴 GPU) + On-Demand 1프레임 PNG 스냅샷 | 2D 맵 `config/maps/facility.pgm` (`550×356 @ 0.05m/px`) |

---

## 2. 모듈 구성

| 파일 | 역할 | CPU Import-Safe |
| :--- | :--- | :---: |
| `layout_spec.py` | `config/facility_zones.yaml` 로드, 42개 벽체 좌표 생성, 리치·통로·방사선 순서 불변식 검증 | ✅ |
| `facility_builder.py` | Isaac Sim 5.1.0 3D USD 씬 빌더 (차폐벽·자동문·셔터·컨베이어·음압 부스·캐시 에셋 참조) | ✅ |
| `auto_door_controller.py` | ISO 13849 / RPM / 3초 제염 / 이중 에어락 상호 배타 인터락 상태 머신 & JSON 명령 처리 | ✅ |
| `conveyor_router.py` | 방사능 농도순 3분기 라우터 + 북측 `Load A/B` 교차 인터락 + 남측 320L & `Lid Magazine` | ✅ |
| `mockup_pallet_factory.py` | KORAD 2×2 4드럼 목업 팔레트, 320L 오버팩+1×1 팔레트, 내부 뚜껑 매거진 생성기 | ✅ |
| `sim_runner.py` | Isaac Sim 5.1.0 실실행기 + ROS 2 브리지 + 3D 뷰/On-Demand 스냅샷 캡처 + FPS 벤치마크 | - |
| `test_facility.py` | 배치·맵·자동문 인터락·4케이스 컨베이어·ALARA `Q_SAFE`·SCADA API 단위 테스트 | ✅ |
| `render_floorplan.py` | `config/facility_zones.yaml` 기반 2D CAD 평면도([facility_floorplan.png](./facility_floorplan.png)) · 동선 평면도([facility_floorplan_routes.png](./facility_floorplan_routes.png)) 생성기 | ✅ |

---

## 3. ROS 2 & SCADA 연동 인터페이스

### ROS 2 토픽 / 서비스
- `/facility/gate/cmd` (`std_msgs/String`, JSON) → 자동문·에어락 개폐 명령 (`gate_id`, `action`, `robot_id`, `from_quarantine`, `lid_sealed`)
- `/facility/gate/state` (`std_msgs/String`, 2 Hz JSON) ← 전 자동문·셔터 상태 및 `airlock_invariant_ok` (순찰로봇 폐루프 리미트스위치 핸드셰이크용)
- `/facility/conveyor/cmd` / `/facility/conveyor/state` (`std_msgs/String`, JSON) ↔ 드럼 투입 명령 및 3분기·팔레트·뚜껑 매거진 상태
- `/nova_carter/snapshot_request` / `/nova_carter/snapshot_saved` (`std_msgs/String`, JSON) & `/nova_carter/capture_snapshot` (`std_srvs/Trigger`) ↔ On-Demand 1프레임 PNG 촬영 (`logs/snapshots/`)

### SCADA HTTP API (`nuclear_manager`, 기본 포트 `8090`)
- `POST /api/facility/gate` · `POST /api/facility/conveyor_drum` · `POST /api/facility/snapshot`
- `GET /api/facility/snapshot_file/<filename>` (저장된 PNG 스냅샷 서빙)

---

## 4. 실행 및 검증 명령어

### A. 전체 단위 테스트 (`48 / 48 PASS`)
```bash
cd ~/rokey_project_b1_pjt3
source /opt/ros/jazzy/setup.bash && source install/setup.bash
PYTHONPATH=.:$PYTHONPATH pytest -q isaacpjt/facility/test_facility.py src/nuclear_fleet_nav/test/ src/nuclear_manager/test/ src/nuclear_decon_arm/test/
```

### B. 실실행 (Isaac Sim 5.1.0 + Nav2 + SCADA)
> **주의**: Isaac Sim Python 3.11 실행 시 부모 쉘에 시스템 `/opt/ros/jazzy` 환경변수가 섞이면 `_rclpy_pybind11` ABI 충돌이 발생하므로 반드시 격리 실행합니다.

```bash
# 터미널 1: Isaac Sim 5.1.0 (GUI 창 실행 시 --headless 제거)
cd ~/rokey_project_b1_pjt3
ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacpjt/facility/sim_runner.py

# 터미널 2: Nav2 + Nova Carter 순찰 (기본 맵 config/maps/facility.yaml & HOME_SAFE 초기 자세)
source /opt/ros/jazzy/setup.bash && source ~/rokey_project_b1_pjt3/install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_fleet_nav patrol_nav2.launch.py \
  use_sim_time:=true use_mock_nav:=false

# 터미널 3: 중앙 관제 + SCADA 웹 대시보드
source /opt/ros/jazzy/setup.bash && source ~/rokey_project_b1_pjt3/install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090
```

---

## 5. 타 팀원 연동 포인트 & 향후 미세 보완 항목
- **4드럼 팔레트 팀원**: 최종 4드럼 팔레트 USD 준비 시 `mockup_pallet_factory.py`의 `spawn_mockup_2x2_pallet()` 참조 경로만 교체하면 동일 좌표·리치(`1.30m × 1.30m × 0.15m`)로 즉시 연결됩니다.
- **ARM #1 / ARM #2 / Forklift 팀원**: 현재 `facility_builder.py`에서 캐시된 NVIDIA FANUC M-900iB(`2.80m` 리치) 2대와 ForkliftB를 경량 시각화 모드로 배치해 두었으며, 제어기 연동 시 `disable_physics_apis=False`로 전환합니다.
- **향후 미세 보완 예정 3건**:
  1. `FloorBase`를 `Z=+0.002m`로 2mm 상향해 `add_default_ground_plane()` 기본 파란 그리드 비침 제거.
  2. 단일 PC 통합 구동 시 `20.9 FPS` → 2-PC 폐쇄망 분산 또는 `--no-teammate-robots` 경량 모드로 `30 FPS+` 확보.
  3. SCADA 웹 대시보드 중앙 2D 캔버스(`mapCanvas`)를 기존 `18m×13m`에서 `27.5m×17.8m` 평면도로 동기화.
