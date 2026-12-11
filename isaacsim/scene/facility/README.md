# 방사성 폐기물 처리·저장 시설 씬 (`isaacsim/scene/facility`)

방사성 폐기물 인수·분류·오버팩·저장 시설 **`36.0m × 20.0m` 중형 실차폐 스케일(Option B) 씬**의 Isaac Sim 5.1.0 3D 빌더, 구역별 차등 중량 콘크리트 차폐벽·납유리 핫셀, `PointInstancer` 기반 32슬롯 저장고, 3단계 제염 에어락(`WASH → AIR_DRY → RPM_VERIFY` + 시간 배속), 3분기 컨베이어 및 3단계 지게차 교환 모듈입니다.

---

## 1. 시설 규격 (`config/facility_zones.yaml`)

| 항목 | 규격 | 검증 수치 및 FPS 최적화 |
| :--- | :--- | :--- |
| **시설 외곽 & 무광 재질** | **`36.0m × 20.0m`** (외벽 **`0.80m`**·중앙/격벽 **`1.00m`**·핫셀 **`0.60m`** 전 재질 무광 Albedo 타일링, `roughness 0.84~0.95`) | 광택 반사 레이(`ORM`/`Normal`) 제거로 텍스처 조회 `66%` 절감 및 FPS 향상 |
| **제염 탱크·배관 & 무파지 컨베이어** | 압력용기형 제염 탱크(`T1/T2`→펌프→격벽 벌크헤드→UR10 매니폴드→플렉시블 호스→노즐 직결) + **`Z=0.65m` 전동 롤러 턴테이블 `(5.10, 6.60)` + 팝업 직각 분기 `(6.35, 6.60)`** | 픽앤플레이스 없이 360° 세척 후 `PASS(북측 복귀)` / `FAIL(동측 재포장 직진)` 자동 분기 |
| **밀착 직교(`ㄱ`·`ㅜ`) 컨베이어** | 고선량 우회 `ㄱ`자 코너(`(3.35, 3.50)` 차폐 후드 포함), 320L 롤러 코너(`(10.30, 4.80)`), 메인 분기 가드레일 개구부 | 꼭짓점 빈틈 `0mm`, 장식 구조물 전부 `collide=False` |
| **32슬롯 동측 저장고** | `Bay A`·`Bay B` (각 `4×2=8`팔레트, 총 **64드럼**) / `Q1`·`Q2` (각 `8`기, **320L 16기**) | `UsdGeom.PointInstancer` + **통합 블록 콜라이더 4개** (FPS 저하 `0%`) |
| **3단계 에어락·바퀴 제염** | `[1/3 WASH 25s]` → `[2/3 AIR_DRY 20s]` → `[3/3 RPM_VERIFY 15s]` = **실제 `60.0s` 공정** | `--decon-time-scale 15.0` 기본 시연 **`4.0s`** (`1.0` 지정 시 `60.0s` 실시간) |
| **`ARM #1` & 7시/5시 팔레트** | 베이스 `(12.70, 15.55)` ↔ `[3] Clean 픽업 (10.85, 15.55)` (`1.85m`), `Load A/B` + 남쪽 `0.70m` `Buffer A/B` | 최외곽 드럼 `2.59m < 2.80m`, 서측 `4.06m` · 동측 `4.65m` 보충 여유 |
| **지게차 통로 & 순찰 ALARA** | 지게차 중앙 통로 **`7.25m`** / 순찰 `HOME_SAFE (33.60, 13.20)` · `Q_SAFE (33.60, 2.50)` | 2D Nav2 정적 맵 **`720×400 @ 0.05m/px`** |

---

## 2. 실행 명령어

```bash
# 1) ROS 2 없이 Isaac Sim 3D 시설 단독 렌더링 & 실시간 FPS 확인 (기본 15x 제염 배속 = 4.0초)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2

# 2) 공식 NVIDIA 로봇/소품 에셋 캐시 복원 (최초 1회, isaacsim/scene/assets/ 하위에 캐시)
env -u PYTHONPATH ~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py
env -u PYTHONPATH ~/isaacsim/python.sh isaacsim/scene/facility/cache_water_tank.py

# 3) Isaac Sim + ROS 2 브리지 구동 (시연용 15x 배속 = 4초 / 실공정 1:1 모드는 --decon-time-scale 1.0)
ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib" \
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --enable-ros2 --decon-time-scale 15.0

# 4) 단위 테스트
pytest -q isaacsim/scene/facility/test_facility.py
```
