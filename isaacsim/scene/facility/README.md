# 방사성 폐기물 처리·저장 시설 씬 (`isaacsim/scene/facility`)

방사성 폐기물 인수·분류·오버팩·저장 시설 **`29.5m × 17.8m` 확정 씬**의 Isaac Sim 5.1.0 3D 빌더, 산업안전 자동문·에어락, 3분기 컨베이어, 바닥 마킹 `Load A/B` + 남쪽 `0.70m` 임시 거치 3단계 지게차 교환 모듈입니다.

---

## 1. 시설 규격 (`config/facility_zones.yaml`)

| 항목 | 규격 | 검증 수치 |
| :--- | :--- | :--- |
| **시설 외곽** | **`29.5m × 17.8m`** (서측 작업홀 `18.6m` + 동측 저장고 `10.9m`, 벽 높이 `4.2m`, 북측 밀폐벽 `NorthWall_Solid`) | 차폐벽 `38`개, `FloorBase` `Z=+0.002m`, 단일 `PhysicsScene` |
| **`ARM #1` & 7시/5시 팔레트** | 베이스 `(12.50, 14.55)` ↔ `[3] Clean 픽업 (10.65, 14.55)` (`1.85m`), `Load A (11.40, 12.70)` · `Load B (13.60, 12.70)` | 최외곽 드럼 `2.59m < 2.80m` |
| **남쪽 임시 거치 & 측면 보충** | `Buffer A (11.40, 10.70)` · `Buffer B (13.60, 10.70)` (테두리 간격 `0.70m`), `빈 팔레트 스택 (17.20, 16.20)` | 서측 `3.90m` · 동측 `4.15m` 진입 여유 |
| **지게차 중앙 통로** | 핫셀 동측 벽(`X=11.55`) ~ 중앙 차폐벽(`X=18.60`) | **`7.05m`** 직진 여유 폭 |
| **고정 비전 카메라 (2대)** | `Cam1_IntakeScanner (1.65, 14.55, 3.20)` · `Cam2_PalletizingOverhead (12.30, 13.45, 4.10)` | `5 Hz` / On-Demand 경량 촬영 |
| **순찰로봇 ALARA** | `HOME_SAFE (27.55, 12.20)` / 격리실 대피 `Q_SAFE (27.55, 2.20)` / 이중 에어락(`3s` 제염) | 2D 맵 `590×356 @ 0.05m/px` |

---

## 2. 실행 명령어

```bash
# 1) ROS 2 없이 Isaac Sim 3D 시설 단독 렌더링 & 실시간 FPS 확인
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2

# 2) 공식 NVIDIA 로봇/소품 에셋 캐시 복원 (최초 1회, isaacsim/scene/assets/ 하위에 캐시)
env -u PYTHONPATH ~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py
env -u PYTHONPATH ~/isaacsim/python.sh isaacsim/scene/facility/cache_water_tank.py

# 3) Isaac Sim + ROS 2 브리지 구동 (순찰로봇 Nav2 연동 시)
ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --enable-ros2

# 4) 단위 테스트
pytest -q isaacsim/scene/facility/test_facility.py
```
