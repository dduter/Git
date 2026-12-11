# Forklift B (`ABB Flexley Stack AMR F702` 물리 · 안전 규격 통합 모듈)

NVIDIA Isaac Sim 5.1 공식 `ForkliftB/forklift_b.usd` 아티큘레이션에 **ABB Flexley Stack AMR F702 제조사 하중/마찰 스펙**과 **ISO 3691-4 · ISO 13849-1 PLd · ISO 10218-2 · IAEA/KORAD 방사선 교차오염 방지 규정**을 통합한 모듈입니다. (`src/` ROS 2 패키지와 100% 물리 분리되어 단독 실행 및 ROS 2 하이브리드 실행을 모두 지원합니다.)

## 1. 파일 구성

| 파일 | 역할 |
| :--- | :--- |
| `forklift_safety.py` | CPU 단독 검증 가능한 산업·원자력 안전 감독 엔진 (잔여 하중표, 포크 삽입 센서, 정차 중 리프트 인터록, 마스트 상승 시 저속 크립, 순찰로봇 레이저 보호정지, 로봇팔 작업구역 핸드오프 잠금, 오염 바퀴 청정문 진입 차단 및 격리문 3단계 바퀴 제염 대기) |
| `forklift_rig.py` | `ForkliftB` 물리 스폰(`/World/Robots/ForkliftB`, `(16.60, 10.20, 0.05)`), 4방향 진입(ISO 6780) + 40mm 이탈방지 턱 동적 물리 팔레트(`Load A`, `Load B`, `ExitDock`), 키보드 + ROS 2 하이브리드 입력 중재기 |
| `forklift_teleop.py` | `36.0m × 20.0m` 전체 시설 연동 실행(기본) 및 `--minimal-bench` 1팔레트 단독 물리 시험 실행기 |
| `test_forklift_b.py` | 안전 규정·하중표·자동문/제염 인터록·4방향 팔레트 USD 생성 CPU `pytest` 스위트 |

## 2. 적용된 산업 · 원자력 안전 규정

1. **ABB Flexley Stack AMR F702 & ISO 22915**:
   - 정격 하중 `2,000 kg` (리프트 힘 `24,525 N`, 차체 `2,500 kg`), 높이별 잔여 하중표(`≤4.5m: 2000kg`, `≤6.0m: 1183kg`, `≤8.5m: 564kg`) 초과 시 상승 거부.
   - 코드 고정(Fake Joint) 없이 **포크 끝 삽입 거리 확인(`1.30m 팔레트 ≤0.78m`, `1.10m 팔레트 ≤0.70m`) + 정차 상태(`≤0.08 m/s`) 확인 + 미끄럼 방지 패드 마찰(`0.85 / 0.75`)** 로 실제 지게차와 동일하게 인양.
2. **ISO 3691-4 무인 산업차량 동적 속도·안정성 제한**:
   - 방사성 드럼 적재 주행 시 전진 `≤ 0.50 m/s`, 후진 `≤ 0.30 m/s` 및 고속 조향각 제한(`±0.35 rad`, 전도 방지).
   - 포크 상승 상태(`> 0.35 m`) 주행 시 **`≤ 0.15 m/s` 크립(Creep)**, 고소 인양(`> 1.20 m`) 시 **`≤ 0.05 m/s`** 자동 감속.
   - 순찰로봇(Nova Carter) 접근 시 `≤ 3.0 m` 감속(`0.30 m/s`), `≤ 1.45 m` 레이저 보호필드 즉시 정지(`0.0 m/s`).
   - 비상정지(E-Stop) 시 주행 즉시 제동 + **유압 마스트 위치 홀드(매달린 방사성 드럼 낙하 방지)**.
3. **ISO 10218-2 로봇팔 작업셀 핸드오프 인터록**:
   - 지게차가 `Load A/B` 또는 `HotCell ExitDock` 반경(`≤ 2.35 m`) 진입 시 `handoff_interlock_arm1 / arm2 = True`를 발행해 매니퓰레이터 충돌을 방지.
4. **ISO 13849-1 PLd 자동문 & KORAD 3단계 바퀴 제염**:
   - 격리 저장고(`Q1/Q2`) 진입 시 `contaminated_wheels = True` 자동 래칭 → **제염 전 `CleanAutoDoor (19.60, 13.00)` 개방 및 통과 원천 차단**.
   - `QuarantineAutoDoor (19.60, 3.00)` 퇴출 시 자동으로 **60초 3단계 바퀴 제염(`[1/3 WASH 25s] → [2/3 AIR_DRY 20s] → [3/3 RPM_VERIFY 15s ≤ 4.0 Bq/cm² PASS]`)** 을 수행하며 제염 완료·문 개방 전까지 바퀴 주행을 인터록 홀드.

## 3. 실행 방법 (GPU PC)

```bash
# 1) 36.0m x 20.0m 전체 시설에서 키보드 조종 단독 실행 (ROS 2 불필요)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/forklift_b/forklift_teleop.py --no-ros2

# 2) ROS 2 브리지 활성화 (/forklift_b/odom, /forklift_b/state 발행 + /forklift_b/cmd_vel, /forklift_b/lift_cmd 구독)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --enable-ros2
```
- **조작키**: `↑/↓` 전진/후진, `←/→` 조향, `I/K` 포크 올림/내림, `Space` 정지, `E` 비상정지(E-Stop) 토글
