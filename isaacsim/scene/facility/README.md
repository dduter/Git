# 방사성 폐기물 처리·저장 시설 씬 (`isaacsim/scene/facility`)

방사성 폐기물 인수·분류·재포장(오버팩)·저장 시설 **`36.0 m × 20.0 m` 중형 실차폐 스케일 씬**의 Isaac Sim 5.1.0 3D 빌더, 구역별 차등 중량 콘크리트 차폐벽·납유리 핫셀, 블랙박스 제염부스, `2안 보완` 저고도 근접 컨베이어 비전·기계식 L자 팔레트 가이드, 연속 랜덤 드럼 반입 및 남측 320L 오버팩 자동 공급, `ARM #1/#2/#3`·`Forklift B`·`Nova Carter` 통합 실행기 모듈입니다.

---

## 1. 핵심 시설 및 공정 규격 (`config/facility_zones.yaml`)

| 항목 | 현재 규격 및 배치 좌표 | 설계 의도 및 성능·안전 효과 |
| :--- | :--- | :--- |
| **시설 외곽 & 무광 마감** | **`36.0 m × 20.0 m`** (외벽 **`0.80 m`**, 중앙 차폐벽 **`X = 23.00 m` / 두께 `1.00 m`**, 저장고 격벽 **`1.00 m`**, 핫셀 **`0.60 m`**) | 전 재질 무광 Albedo(`roughness 0.84~0.95`, `ORM`/`Normal` 제거) 및 배경 구조물 `collide=False`로 70+ FPS 확보 |
| **v3 드럼 연속 랜덤 반입** | 서측 반입 터널 `[-1.20, 15.85]` → 메인 컨베이어 `Y = 15.85 m` (`중준위` / `저준위` / `런타임 찌그러짐 파손` + Code128 바코드·10자리 고유번호) | `yaw_deg = 90.0°` 정렬 상태로 이송하여 북측 근접 카메라에 `+X` 라벨·바코드·파손면 정면 노출 |
| **`2안 보완` 근접 비전 & 팔레트 센서** | 천장 카메라 `0대` · 북측 저고도(`Z = 1.26 m`, `24 mm / 20.955 mm`) 근접 카메라 2대: **`Cam #1` `(2.35, 17.05)`**, **`Cam #2` `(12.50, 17.05)`** (거리 `1.25 m ≤ 1.40 m`) | Code128 바코드 판독 한계(`≤ 1.50 m`) 충족 + `Load A/B` 바닥 **기계식 L자 가이드(`±5 mm`)·안착 센서 인터록** + DB 슬롯 추적 |
| **블랙박스 제염부스** | `rect_xy: [4.10, 5.40, 7.20, 9.20]` (`mode: "black_box"` 불투명 음압 밀폐 하우징) | 액체 분사 물리 연산 배제로 디버그 속도 극대화 + 직교 컨베이어로 `PASS(북측 합류)` / `FAIL(핫셀 직결)` 분기 |
| **`ARM #1` & 무진동 `1.36 m` 팔레트** | `ARM #1` (`FANUC M-900iB/700E`): **`(14.60, 15.88, 0.35)`** ↔ 픽업 `(12.80, 15.85)` (`1.80 m`), `Load A (13.55, 14.40)` / `Load B (15.65, 14.40)` + 남측 `0.70 m` `Buffer A/B` | 고공 아치(`Z_ee = 2.38 m`) 무충돌 스윙, `1.36 m` 단일 평면 콜라이더 + 7슬랫 외형 팔레트로 4드럼 떨림 제로화 |
| **확장 오버팩 핫셀 (`ARM #2 → ARM #3`)** | `rect_xy: [7.20, 1.40, 14.80, 9.20]` (`7.60 m × 7.80 m`, 4개 코너 필라스터·코핑 완전 마감, 북·동 납유리 관측창)<br>• `ARM #2` (`FANUC`): **`(10.30, 5.20, 0.35)`** (200L 적입 전담)<br>• `ARM #3` (`Kawasaki RS080N`): **`(13.15, 6.45, 0.35)`** + 옆 뚜껑 매거진 **`(13.15, 7.95)`** | 대각 `3.11 m` 분리 + 교대 구역 인터록(`ISO10218_ARM2/ARM3_HOTCELL_ZONE_INTERLOCK`)으로 충돌 `0%`. `ARM #3` 뚜껑 픽업·안착·모듈형 체결(`PLACEHOLDER_HOLD`) 완료 후 반출 에어락 개방 및 남측 `[1×1 팔레트 + 빈 320L 오버팩]` 자동 보충 |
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
  python3 -m pytest -q isaacsim/scene/facility/test_facility.py
```
