# PC 간 작업 인수인계 (`개인 PC ↔ GPU PC`)

> **마지막 갱신**: 2026-12-10 00:01 (관제·안전 SCADA 실무 보완 7대 항목 E2E 검증 반영)
> **브랜치**: `yongsoo`

## 1. 최근 완료 및 GPU PC 실주행 검증 내역
- **중앙 관제 · 전사 안전 · 실시간 SCADA 웹 대시보드 (`nuclear_manager`) 실무 보완 7종 완료 & 통합 E2E PASS (`pytest 29/29`)**:
  - `facility_safety.py`, `dashboard_server.py`, `manager_node.py`, `mock_facility_servers.py`, `launch/manager.launch.py`
  - 보완 내역: 비전 중복 `drum_id` 차단, ISO 10218-2 도크 인터록 실연결, Pre-Reset 위험 해소 검증 + `operator_audit.jsonl`, 순찰로봇 `COMM_LOST` 5s Watchdog, Action 실패 시 슬롯 롤백, ISA-18.2 알람 폭주 억제(`×N`), `facility_state_snapshot.json` 상태 복원(`restore_state:=true`)
  - 실행: `ros2 launch nuclear_manager manager.launch.py use_sim_time:=true dashboard_port:=8090` → 브라우저 `http://127.0.0.1:8090`
  - 검증 결과: 10× 중복 드럼 차단 + 2×2 배치/누출 이송 + ISA-18.2 5회 병합 + 과적 미해소 시 리셋 거부/해소 후 리셋 PASS + `restore_state:=true` 재기동 복원 및 **Isaac Sim 5.1 + Nav2 순찰로봇 실연동**(`PATROL_SUCCEEDED`, `9s`) PASS
- **PoC 4 (`Nova Carter` + `Nav2` 감시로봇) 상용 산업안전 7대 기능 구현 및 E2E PASS (`pytest 11/11`)**:
  - ISO 3691-4 2단계 전방 방호구역(`PolygonStop` `0.40~0.62m` + `PolygonSlowdown` `0.62~1.25m`, RViz2 시각화), Latching E-Stop(`/nova_carter/estop`, `/nova_carter/reset_estop`), LiDAR/AMCL/Forklift Watchdog, 실시간 ALARA(`>=1.0` 경보 / `>=2.0 mSv/h` 비상 후퇴 / 누적 `mSv` / 격리→청정 3초 `DECON` / `logs/patrol_audit.jsonl`), KUKA Keepout(`X < 0.35m`), 구역별 동적 속도 제한(`/nova_carter/speed_limit`), 1Hz 안전 상태 JSON(`/nova_carter/safety_status`) 및 저배터리(`<=20%`) 자동 복귀 구현 완료
  - 실시간 Isaac Sim 5.1 + Nav2 E2E 검증 결과: E-Stop 래칭·거부·리셋 PASS (`4.37s`), 격리→청정 3.0s `DECON_COMPLETE` + `2.6 mSv/h` `HIGH_DOSE_RETREAT` → `HOME_SAFE` 귀환 PASS (`cumulative_msv=0.005422 mSv`), `15%` `LOW_BATTERY` 자동 귀환 PASS (`35.1s`)
- **PoC 4 (`Nova Carter` + `Nav2` 감시로봇) GPU PC 실주행 & 가짜 통신 3종 E2E PASS**:
  - `config/nav2_patrol.yaml`, `patrol_nav2.launch.py`, `patrol_node.py`, `poc4_patrol_nav2_sim.py`의 Jazzy `Nav2` 네임스페이스·2D LiDAR 활성화·미사용 3D LiDAR/카메라 프루닝·조감도 카메라·타임아웃·통합 로그(`logs/system_debug.log`) 수정 완료
  - `config/patrol_rviz.rviz` (`use_rviz:=true`) 및 `src/nuclear_fleet_nav/scripts/mock_patrol_events.py` 추가
  - 실주행 검증 결과: `Q1 → Q2` 장애물 회피 + 지게차 양보(`YIELD` → 재출발) + `FALLEN_DRUM` 수신 + `DOSE_SPIKE (1.80 mSv/h)` 경보 → **`SUCCEEDED` (`47.4s`, GPU 17%, VRAM 3.55 GB)**
  - `--block-clean-lane` 완전 차단 우회 검증 결과: `C → B → A(차단)` 감지 → `LANE_BLOCKED` & `collision_error.jsonl` 기록 → 동측 횡단통로 우회 → `Q2` 도달 → **`SUCCEEDED` (`308.4s`, `alerts=1`)**
  - `Nav2` 속도·회피 튜닝(`1.10 m/s`) & `continuous_patrol:=true` 상시 반복 순찰 검증 결과: 장애물 활성 상태에서 수동 명령 없이 **Loop #1 `A → B → C → Q2 → Q1` 전 구간 완주(`259.3s`, `alerts=0`, 22.8 FPS) → 5초 후 Loop #2 자동 재시작 PASS**
- **PoC 3 (`KUKA KR210 #2` 320L 오버팩 무충격 안착 + 5kg 뚜껑 밀봉) GPU PC 150kg / 180kg PASS**:
  - `DOFs=['joint_a1'..'joint_a6']`, `ee=tool0`, `detected_axis=[1.0, 0.0, 0.0]`
  - `150kg` & `180kg` 모두 `drum_Z=0.622m` (기대 `0.622m`), `drum_radial_err=0.5mm`, `lid_Z=1.155m` (기대 `1.155m`), 벽면 충돌 **0건** 통과
- **신규 패키지 `src/nuclear_arm_control/` 구현 (`pytest 5/5 통과`, `colcon build` 성공)**:
  - `dls_ik.py`: PhysX 실시간 Jacobian 기반 DLS(Damped Least Squares) 카테시안 속도 IK + 플랜지 접근 축 자동 감지(`+X`/`+Z`)
  - `overpack_planner.py`: `config/drum_specs.yaml` 기반 19-웨이포인트 무충격 안착(`0.05 m/s`, 낙하 `0 mm`) + `5 kg` 뚜껑 밀봉 궤적 플래너, `>180 kg` 과적 및 ISO 10218 도크 인터록 사전 검증, `40 mm` 반경 여유 감시
- **GPU PC 독립 셀 검증 스크립트 신규 작성**:
  - `src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py`: 다른 팀원 씬 없이 `KUKA KR210 #2` + `150~180kg` 200L 드럼 + 속 빈 12면 `320L` 오버팩 + `5kg` 뚜껑을 띄워 상단 림 클램프(`FixedJoint`) 파지 → 무충격 삽입 → 뚜껑 밀봉 전 과정을 실행하고 `logs/system_debug.log` 및 `logs/collision_error.jsonl` 자동 저장

## 2. GPU PC에서 바로 테스트할 항목
```bash
cd ~/rokey_project_b1_pjt3
git pull origin yongsoo
```

### 최우선 테스트: PoC 3 — `KUKA KR210 #2` 320L 오버팩 무충격 안착 + 뚜껑 밀봉
```bash
# 1차 기본 하중 (150kg) 테스트
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py

# 2차 최대 하중 (180kg) 스트레스 테스트
isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py --mass 180
```
- **정상 판정 기준**:
  1. 시작 시 터미널과 `logs/system_debug.log`에 `KUKA KR210`의 `DOFs`, `bodies`, `detected_axis`가 정상 출력됨
  2. `200L` 드럼을 상단 림 클램프(`LOCK_DRUM`)로 들어 올려 처짐·낙하 없이 `320L` 오버팩 내부로 **`0.05 m/s` 저속 바닥 안착(`drum_Z ≈ 0.622 m`, `drum_radial_err < 35 mm`)** 완료
  3. 이어서 `5 kg` 뚜껑을 파지해 오버팩 상단에 안착(`lid_Z ≈ 1.155 m`) 후 `RETURN_HOME` 완료
  4. `logs/collision_error.jsonl`에 벽면 충돌 기록 **0건**

### 신규 테스트: PoC 4 — `Nova Carter` + `Nav2` 단독 자율 순찰 · 장애물 회피 (`nuclear_fleet_nav`)
```bash
# 터미널 1: Isaac Sim 5.1 임시 2-라인 시설 + Nova Carter + 통로 장애물 (최종 씬 없이 단독 실행)
isaac_python src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py
# (옵션) 통로 완전 차단 우회 테스트: --block-clean-lane
# (옵션) 지게차 공존/양보 테스트:    --with-forklift

# 터미널 2: ROS 2 Nav2 + 순찰 Action 서버 실행
cd ~/rokey_project_b1_pjt3
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=false use_sim_time:=true

# 터미널 3: 순찰 명령 전송
cd ~/rokey_project_b1_pjt3
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 action send_goal --feedback /nova_carter/patrol_zone nuclear_interfaces/action/PatrolZone \
  "{target_zones: ['A', 'B', 'C', 'Q2', 'Q1'], stop_on_alert: false}"
```
- **정상 판정 기준**:
  1. 터미널 1 시작 시 `[PoC 4] Inspected/patched ... ROS 2 OmniGraph nodes` 로그와 `ros2 topic list | grep nova_carter`에 `/nova_carter/scan`, `/nova_carter/odom`, `/nova_carter/cmd_vel` 확인
  2. `Nova Carter`가 통로 부분 장애물(`aisle_crate_clean`, `aisle_crate_quarantine`)을 LiDAR + `Nav2`로 부드럽게 우회하며 `A → B → C → 동측 횡단통로 → Q2 → Q1` 완주
  3. `--block-clean-lane` 실행 시 차단 감지 → `LANE_BLOCKED` 발행 후 동측 횡단통로 우회 동작 확인

## 3. 테스트 후 개인 PC로 회신할 정보
- **PASS / FAIL 요약** (어느 단계에서 멈추거나 어긋났는지 1~2줄)
- `logs/system_debug.log`의 `[INIT]` 줄(`DOFs`, `bodies`, `detected_axis`)과 마지막 `[DONE]` 줄(`drum_Z`, `drum_radial_err`, `lid_Z`)
- 실패·충돌 시 `logs/collision_error.jsonl` 내용 또는 터미널 에러 메시지
