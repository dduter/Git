# Forklift B (`ABB Flexley Stack AMR F702` 자율 AGV · 안전 인터록 모듈)

방사성폐기물 처리장 실무 안전 기준에 따라 **중량 드럼 이송용 무인 지게차(`Forklift B`)에서는 수동 원격 조종(Teleop)과 무거운 RTX 센서(LiDAR/카메라 RenderProduct)를 완전히 배제**하고, **사전 검증된 자율 웨이포인트 주행(`ForkliftAutonomousPlanner`) + `/forklift_b/odom` 기반 통로 우선권(Zone Lock) + 산업·원자력 안전 인터록**만으로 구동하는 경량·고정밀 모듈입니다. *(비상 원격 수동 조종 기능은 이상 징후 육안 점검용 순찰로봇 `Nova Carter`에만 유지됩니다.)*

## 1. 핵심 구성 및 특징

| 파일 | 역할 |
| :--- | :--- |
| `forklift_safety.py` | ABB F702 잔여 하중표(`2000/1183/564 kg`), 포크 삽입·정차 인양 인터록, ISO 3691-4 속도·마스트 크립 제한, 순찰로봇 근접 가상 보호정지(`1.45m`), ISO 10218-2 로봇팔 도크 잠금, 오염 바퀴 청정문 차단 및 격리문 60초 3단계 바퀴 제염 홀드, 무센서 웨이포인트 플래너(`ForkliftAutonomousPlanner`) |
| `forklift_rig.py` | `/World/Robots/ForkliftB` `(19.20, 10.20, 0.05)` 스폰 및 **떨림(Jitter) 제로 `1.36m × 1.36m` 실물형 7슬랫 목재+강철 코너 초크 4방향 물리 팔레트** 생성 |
| `test_forklift_b.py` | 자율 미션, 하중표, 3단계 제염 홀드, 실물형 4방향 팔레트 CPU 단위 테스트 |
| `path_tracking/` | 빈 바닥 위 지게차 하나로 경로 추종 방법 비교 · 벤치마크: Pure Pursuit · Stanley · LQI · 외란 추정 MPC · 도킹 자세 제어 · 곡률 연속 (G2) 경로 · ILC (궤적 생성, CPU 기구학 · 외란 모델 · Isaac Sim 평가). [path_tracking/README.md](path_tracking/README.md) |
| `lift_collision/` | 리프트 링크 충돌 형상 생성기 (원본 메시 → 볼록 조각 196 개) 와 테스트. [lift_collision/README.md](lift_collision/README.md) |
| `assets/lift_collision/` | 생성된 볼록 조각 (`lift_collision.json`, lift 링크 좌표) 과 미리보기 `preview.png`. `forklift_rig.install_lift_collision_shapes` 가 씀 |
| `artifacts/` | 실행 결과 (Git 제외) |

## 2. 4드럼 팔레트 떨림(Jitter) 해결 및 실물 외형 적용

- **원인 해결**: 기존 `1.30m` 팔레트 안쪽 테두리 턱 콜라이더(`±0.615m`)와 2×2 200L 드럼 하단 차임 콜라이더(`±0.605m + contactOffset`) 간 미세 간섭 및 경량 팔레트(`28kg`) 대비 고중량 드럼(`720kg`) 질량비를 해결하기 위해:
  1. 팔레트 규격을 표준 화학·방폐물 4드럼 규격 **`1.36m × 1.36m` (`55 kg`)** 로 확장하고 상판 충돌면을 **단일 평면 가이드 콜라이더**로 단순화(모서리 강철 초크는 드럼 외곽 바깥에 시각 전용 배치),
  2. PhysX TGS 솔버 반복수(`24 pos / 8 vel`), `contactOffset = 0.004m`, `maxDepenetrationVelocity = 0.5 m/s`, 정지 슬립(`sleepThreshold = 0.005`)을 적용했습니다.
- **실물 외형**: 상판 7개 원목 슬랫(`wood_albedo.jpg` 무광 텍스처) + 3개 가로 멍에(Stringer) + `3×3` 9개 포크 블록 + 하부 스키드 러너 + 4개 흑철 코너 브래킷 + 등급 식별 명판으로 구현했습니다.

## 3. 빠른 단독 디버깅 실행 (GPU PC)

```bash
# 지게차만 단독 활성화하여 빠른 디버깅 (--only forklift --demo-forklift)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --only forklift --demo-forklift
```

## 밀봉 오버팩 우선 이송

밀봉 오버팩은 대기 중인 일반 팔레트 임무보다 먼저 배차합니다. 현재 수행 중인
팔레트 인양·운반은 완료한 뒤 전환합니다. 북향으로 대기하는 지게차는 후진으로
남측 출고 도크 접근점에 들어간 뒤 포크를 정렬합니다. 오버팩 이송 중에는 격리
차폐문만 개방을 요청하며, 청정 차폐문을 향해 접근하면 보호 정지합니다.

출고 도크의 롤러 받침은 팔레트 중앙을 받치고 동쪽 끝을 돌출시켜 F702 앞바퀴의
삽입 여유를 확보합니다. 오버팩 리프트의 삽입·운반·하역 높이는 실제 포크 상단과
팔레트 포켓 상면을 기준으로 계산합니다. 오버팩 도킹이 정렬 재시도 한도를 넘으면
인양을 보류하고 `/forklift_b/state`에 `dock_fault`를 표시합니다.
원본 F702의 리프트 외형은 그대로 참조합니다. 씬에서만 기존 일체형 충돌
메시를 좌우 포크와 캐리지의 별도 충돌 형상으로 대체해 팔레트 포켓 위의
빈 공간에 충돌이 생기지 않도록 합니다.

## 리프트 충돌 형상

`install_lift_collision_shapes(stage, prim_path, groups)` (`forklift_rig.py`) 가 원본의 통짜 볼록 분해 충돌을 끄고, 원본 메시를 실제 모양대로 나눈 볼록 조각을 `<지게차>/lift/CollisionHulls/` 에 놓습니다. 조각은 `assets/lift_collision/lift_collision.json` 에 있고 `lift_collision/build_lift_collision.py` 로 만듭니다 ([lift_collision/README.md](lift_collision/README.md)).

| 묶음 | 조각 | 내용 |
| --- | --- | --- |
| `fork_left` · `fork_right` | 2 · 2 | 포크 날 (차체 x -2.146 m 까지, 높이 0.180 ~ 0.232 m) + 세운 부분 |
| `carriage` | 117 | 캐리지 · 등받이 · 조작반과 그 뒤 (앞 끝 x ≥ -0.55 m) |
| `cab` | 75 | 포크 뿌리 위 운전석 틀 · 바닥판 · 손잡이 (앞 끝 x -1.13 m) |

- 기본 묶음 (`ForkliftRig._install_lift_collision_shapes`: 시설 실행, 반입 라인 USD) 은 `cab` 을 뺍니다. 시설과 반입 라인은 팔레트 가운데를 원점에서 `FORK_CENTER_FROM_ORIGIN_M` (1.44 m) 앞까지 넣는데, 그러면 팔레트 뒤쪽 0.37 m 와 그 위 드럼이 운전석 자리와 겹칩니다. `cab` 까지 쓰려면 팔레트를 운전석 앞면에서 멈추게 해야 합니다 (`scene/forklift_nav` 는 그렇게 씀).
- lift 링크 질량은 350 kg (추정값, `LIFT_LINK_MASS_KG`) 으로 정합니다. 정하지 않으면 PhysX 가 충돌 조각 부피에 밀도 1000 kg/m³ 를 곱합니다.
- 예전 상자 셋 (`TineLeft` · `TineRight` · `LiftCarriage`) 은 lift 링크가 차체에 대해 z 로 -90° 돌아 있는 것을 빼먹어 지게차 왼쪽 옆으로 나가 있었습니다 (포크 상자는 옆 0.95 ~ 2.15 m, `LiftCarriage` 는 y 0.15 ~ 0.81 m). 또 `LiftCarriage` 의 1.7 m³ 가 1.7 t 이 되어 지게차가 왼쪽으로 4.3° 기운 채 달렸습니다. 이미 만든 USD 에 남아 있으면 이 함수가 끕니다. 반입 라인 USD 에 반영하려면 `intake_line.sh --rebuild` 로 다시 만듭니다.
