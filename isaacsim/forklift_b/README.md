# Forklift B (`ABB Flexley Stack AMR F702` 자율 AGV · 안전 인터록 모듈)

방사성폐기물 처리장 실무 안전 기준에 따라 **중량 드럼 이송용 무인 지게차(`Forklift B`)에서는 수동 원격 조종(Teleop)과 무거운 RTX 센서(LiDAR/카메라 RenderProduct)를 완전히 배제**하고, **사전 검증된 자율 웨이포인트 주행(`ForkliftAutonomousPlanner`) + `/forklift_b/odom` 기반 통로 우선권(Zone Lock) + 산업·원자력 안전 인터록**만으로 구동하는 경량·고정밀 모듈입니다. *(비상 원격 수동 조종 기능은 이상 징후 육안 점검용 순찰로봇 `Nova Carter`에만 유지됩니다.)*

## 1. 핵심 구성 및 특징

| 파일 | 역할 |
| :--- | :--- |
| `forklift_safety.py` | ABB F702 잔여 하중표(`2000/1183/564 kg`), 포크 삽입·정차 인양 인터록, ISO 3691-4 속도·마스트 크립 제한, 순찰로봇 근접 가상 보호정지(`1.45m`), ISO 10218-2 로봇팔 도크 잠금, 오염 바퀴 청정문 차단 및 격리문 60초 3단계 바퀴 제염 홀드, 무센서 웨이포인트 플래너(`ForkliftAutonomousPlanner`) |
| `forklift_rig.py` | `/World/Robots/ForkliftB` `(19.20, 10.20, 0.05)` 스폰 및 **떨림(Jitter) 제로 `1.36m × 1.36m` 실물형 7슬랫 목재+강철 코너 초크 4방향 물리 팔레트** 생성 |
| `test_forklift_b.py` | 자율 미션, 하중표, 3단계 제염 홀드, 실물형 4방향 팔레트 CPU 단위 테스트 |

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
