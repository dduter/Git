# path_tracking — Forklift B 경로 추종 (Pure Pursuit · Stanley · LQI · MPC · 도킹 · G2 · ILC)

빈 바닥(ground plane) 위에 Forklift B (`forklift_b.usd`) 하나만 두고, 생성한 기준 궤적(위치 + 지게차 방향)을 Pure Pursuit, Stanley, LQI, 외란 추정 MPC 로 따라가게 한 뒤 같은 지표로 비교합니다. 여기에 구간 끝 자세 제어 (도킹), 곡률이 이어지는 경로 (G2), 반복 학습 (ILC) 을 덧붙인 방법까지 `benchmark.py` 로 한 번에 잽니다 (CPU 정상 · 외란 조건, Isaac Sim). 시설 씬 · 팔레트 · 안전 감독기는 쓰지 않습니다 (`forklift_b/` 의 기존 코드는 바꾸지 않고, 관절 이름 · 이득 · 방향 규약만 `forklift_rig.py` · `forklift_safety.py` 와 같게 둠).

## 구성

```
path_tracking/
├── config/tracking.yaml   차량 치수(USD 에서 잰 값), 속도 프로파일, 제어기 이득, 경로(고정 4 + 무작위 3), 평가 기준, Isaac 설정
├── path_gen.py            자세 웨이포인트 (x, y, 방향) -> 3 차 Hermite -> 호 길이 등간격 궤적 + 속도 프로파일, 무작위 경로
├── vehicle_model.py       지게차 기하 (기준점 P, 축 거리 L, 포크 위치), CPU 기구학 모델 (조향 · 속도 1 차 지연)
├── trackers.py            PathTracker (구간 · 정지 · 방향 전환 · 조향 한계), PurePursuitTracker, StanleyTracker, LqiTracker (+ numpy 이산 LQR),
│                          MpcTracker (외란 추정 칼만 필터 + LTV-MPC), PostureDockMixin (*_dock)
├── qp.py                  상자 제약 QP 풀이기 (ADMM, OSQP 와 같은 방식, numpy 만)
├── ilc.py                 반복 학습 (ILC): 앞 주행의 옆 오차로 다음 주행의 조향 앞먹임을 고침
├── disturbance.py         외란 조건 CPU 모델 (조향 지연 · 치우침, 곡률 치우침, 옆 미끄럼, 측정 잡음)
├── tracking_eval.py       실행 루프, 오차 · 요약 지표 (계산 시간 포함), CSV · 표 · 그림
├── run_kinematic.py       CPU 평가 (Isaac Sim 없이, 몇 초)
├── benchmark.py           방법 벤치마크 (CPU, 정상 · 외란 조건, ILC 반복)
├── run_isaac.py           Isaac Sim 평가 (빈 바닥 + 지게차, 창 모드 · headless, --methods 로 벤치마크 방법)
└── tests/test_path_tracking.py, tests/test_methods.py
```

결과는 `isaacsim/forklift_b/artifacts/path_tracking/<kinematic|isaac|benchmark>_<시각>/` (Git 제외): `summary.md · csv · json`, 주행별 CSV (`runs/`), 그림 (`plots/<경로>.png`, `plots/overview.png`).

## 실행

```bash
# CPU 기구학 모델 (몇 초)
python3 isaacsim/forklift_b/path_tracking/run_kinematic.py

# Isaac Sim: 창을 띄워 보기 (카메라가 지게차를 따라감, 다 돈 뒤 창 유지)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --keep-open

# Isaac Sim: 화면 없이 평가만 (경로 7 개 x 제어기 3 개)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --headless

# 일부만
... run_isaac.py --paths dock_kturn s_curve --controllers stanley
... run_kinematic.py --controllers stanley lqi                 # Stanley 와 LQI 만 비교

# 방법 벤치마크 (CPU, 정상 · 외란 조건, 방법 15 개, ILC 8 번 반복, 약 3 분)
python3 isaacsim/forklift_b/path_tracking/benchmark.py
python3 isaacsim/forklift_b/path_tracking/benchmark.py --methods stanley lqi mpc --scenarios disturbed --ilc-iters 0

# 같은 방법을 Isaac Sim 에서 (빈 바닥, 약 15 분)
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --headless \
  --methods pure_pursuit stanley lqi mpc mpc_dock lqi+g2 stanley+ilc --ilc-iters 8

# 테스트
python3 -m pytest -q isaacsim/forklift_b/path_tracking/tests
```

지게차 USD 는 `--usd <forklift_b.usd>` 로 주거나, `scene/assets/robots/nvidia_forklift/` 캐시 (`scene/facility/cache_facility_assets.py`)를 쓰고, 없으면 NVIDIA 에셋 서버에서 받습니다.

## 차량 모델

`forklift_b.usd` 에서 잰 값 (몸체 좌표, 포크 쪽 = -X):

| 항목 | 값 |
| --- | --- |
| 조향 + 구동 바퀴 (`back_wheel_swivel` 축, 뒤) | x = +0.5775 m, 반지름 0.158 m, 조향 한계 ±60 도 (여기서는 0.82 rad 로 제한) |
| 수동 롤러 두 쌍 (고정 축) | x = -0.910, -0.718 m → 가운데 -0.814 m = 기준점 P |
| 축 거리 L | 1.39 m, 최대 곡률 0.77 1/m (최소 회전 반지름 1.30 m) |
| 포크 가운데 | x = -1.44 m (P 보다 0.626 m 앞) |

P 의 속도는 늘 지게차 방향과 나란하므로 `x' = v cos th, y' = v sin th, th' = v tan(delta) / L` (v: 포크 쪽 +, delta: 조향 관절 위치, 전진에서 + 조향 = 반시계). Isaac 실행은 처음에 이 부호를 확인합니다 (첫 실행: 조향 +0.4 rad x 2 s → +13.8 도, 모델 +13.9 도).

뒷바퀴 조향이라 포크 쪽으로 갈 때 조향 바퀴가 뒤에서 끌려갑니다 (앞바퀴 조향 차의 후진과 같은 꼴).

- **Pure Pursuit**: 기준점 P (고정 축). 앞보기 Ld = clip(1.2 + 0.8|v|, 1.2, 3.5) m, kappa = 2 sin(alpha) / d, delta = dir · atan(L kappa).
- **Stanley**: 전진에서는 P 에서 L 앞의 가상 앞축 C = P + L h (포크 끝 근처)를 씁니다. C 의 속도 방향이 정확히 heading + delta 라 원래 Stanley 오차 식이 성립합니다 (실제 조향 바퀴를 쓰면 방향이 발산). 후진에서는 진행 방향으로 앞선 실제 조향 바퀴 C = P - L h, 조향은 -delta. C 가 따라갈 곡선은 "P 가 기준 경로 위 · 기준 방향일 때 C 가 지나는 곡선"이라 곡선 구간에서도 P 가 안쪽으로 파고들지 않습니다. delta_travel = psi_e - atan(1.2 e / (0.4 + |v|)).
- **LQI** (LQR + 곡률 앞먹임 + 옆 오차 적분): 기준점 P. 진행 방향 기준 상태 [z, e, psi, w] (z = 옆 오차의 거리 적분, e = 옆 오차, psi = 진행 방향 - 경로 진행 방향, w = 실제 진행 곡률 tan(dir·delta)/L - 경로 곡률) 를 호 길이 s 로 쓰면 dz/ds = e, de/ds = psi, dpsi/ds = w, dw/ds = (w_cmd - w)/(|v| tau) 로 속도와 거의 무관한 사슬이 됩니다 (tau = 조향 1 차 지연 0.08 s). 이를 한 주기 (ds = |v| dt) 로 이산화해 LQR 이득 K(|v|) 를 0.05 m/s 간격으로 풀어 두고 (numpy 만, 구조 보존 배가법) 보간합니다. 조향 = dir · atan(L (kappa(앞보기 0.1 s) - K [z, e, psi, w])). 가중치는 Bryson 규칙 (1 / 허용 크기²: z 0.15 m·m, e 0.10 m, psi 0.15 rad, w 1.0 /m, 입력 0.20 /m) 이고, 이때 K ≈ [1.3, 3.5, 3.0~3.2, 0.05~0.24], 닫힌 고리 극점은 호 길이 기준 -0.73, -1.09 ± 0.78j (1/m) 로 모든 속도에서 같습니다. 적분은 구간이 바뀌거나 정지 · 조향 맞춤일 때 비우고, 적분항이 낼 수 있는 곡률은 0.15 /m (조향 약 0.21 rad), 조향이 포화되면 쌓지 않습니다. Stanley 는 비례 제어라 조향 치우침 · 미끄럼 · 기운 차체 같은 일정한 외란을 옆 오차를 남긴 채 버티는데, LQI 는 적분으로 이 오차를 0 으로 만듭니다 (조향 0.05 rad 치우침: Stanley 전진 정상 상태 약 5 cm, 계산값).
- **MPC** (`mpc`, 외란 추정 LTV-MPC): LQI 와 같은 호 길이 모델 [e, psi, c] (c = 실제 조향 곡률) 에 일정한 외란 세 개 [d_e 옆 미끄럼 (거리당 옆 이동), d_psi 곡률 치우침, d_c 조향 치우침] 를 더해 칼만 필터로 함께 추정합니다 (측정: 옆 · 방향 오차, 조향 관절 각). 앞 25 걸음 × 0.08 s (2 s) 를 기준 속도로 나아가며 경로 곡률을 읽어 시변 모델을 만들고 (이산화는 1 차 지연을 정확히 적분한 닫힌 꼴), 상태 오차 · 입력 · 입력 변화율 비용에 조향 한계 (곡률 ±tan(0.98·0.82)/L) 와 조향 속도 한계 (걸음당) 를 제약으로 둔 QP 를 `qp.py` (ADMM) 로 풉니다. 정상 상태 목표는 e = 0, psi = -d_e (미끄럼만큼 비스듬히), c = kappa - d_psi 라서 일정한 외란이 있어도 옆 오차가 0 으로 갑니다 (offset-free). 가중치는 Bryson 규칙 (옆 0.03 m, 방향 0.15 rad, 곡률 편차 0.20 /m, 변화율 1.0 /m²). 외란 추정은 전진 · 후진을 따로 둡니다. `mpc_nod` 는 외란 추정을 끈 비교용입니다.
- **도킹** (`*_dock`, 극좌표 자세 제어): 구간 끝 2 m 안에서 경로가 끝 자세의 직선 가까이 (2 cm · 0.10 rad 안) 있는 부분에 들어오면 기준 제어기 대신 끝 자세로 바로 갑니다. rho = 끝까지 거리, alpha = 끝을 보는 방향 - 진행 방향, beta = 끝 방향 - 끝을 보는 방향, kappa = (5 alpha - 4 beta) / max(rho, 0.25 m). tau = -ln rho 로 두면 선형 시불변이고 k_alpha > 1, k_beta < 0 에서 안정이며 오차가 rho² 로 줄어듭니다. 자세 제어에는 적분이 없어서, 들어오는 순간 기준 제어기가 외란을 메우던 곡률 (LQI 적분, MPC 외란 추정, Stanley 적분) 과 MPC 가 추정한 옆 미끄럼 각을 이어받습니다. 모든 구간 끝 (방향 전환 자리 포함) 에 씁니다 (`controllers.dock`).
- **G2 경로** (`+g2`, `path_gen.continuity: g2`): 같은 웨이포인트를 5 차 Hermite 로 이어 곡률까지 이어지게 합니다. 노드 곡률은 양쪽 3 차 조각의 끝 곡률 평균 (양 끝은 한쪽 값). 설정 경로에서 표본 사이 곡률 점프 최대 0.52 → 0.015 /m, dκ/ds 최대 10.4 → 0.30 /m², 최대 곡률 0.26 → 0.33 /m.
- **ILC** (`+ilc`, 반복 학습): 같은 경로를 여러 번 달리며 ff_{j+1}(s) = Q[ff_j(s) - gain · e_j(s + lead)] 로 진행 방향 조향 앞먹임을 고칩니다 (gain 1.0 rad/m, lead 1.0 m, Q = 호 길이 가우시안 0.4 m, 한계 0.3 rad, `ilc`). Stanley · LQI 는 조향 명령에 더하고, MPC 는 명령에 더하면 칼만 필터 · 변화율 제약이 그것을 자기 출력으로 여겨 되돌리거나 쌓아서 (Isaac 에서 발산) 예측 모델의 방향 변화 항에 "그 자리에서 더 필요했던 곡률" 로 넣습니다.
- 모든 제어기는 같은 속도 명령(기준 속도 프로파일), 같은 조향 한계 · 조향 속도 한계(1.2 rad/s), 같은 구간 처리(끝에서 정지 → 다음 구간 조향을 먼저 맞춤 → 출발)를 씁니다.
- Isaac 구동: 조향 = `back_wheel_swivel` 위치 목표, 구동 = `back_wheel_drive` 속도 목표 v / (r cos delta) + 속도 PI, 리프트 0 고정. 구동 kp 0 · kd 5e5, 몸체 2500 kg 은 `ForkliftRig` 와 같음.

## 경로

웨이포인트 `[x, y, 지게차 방향 도]` 를 구간마다 3 차 Hermite 로 잇습니다 (웨이포인트에서 위치 · 방향이 맞고, 곡률은 끊길 수 있음). 후진 구간은 진행 방향 = 지게차 방향 + 180 도. 기준 속도는 전진 1.0 · 후진 0.3 m/s, 횡가속도 0.3 m/s², 가속 0.3 · 감속 0.4 m/s², 구간마다 정지 → 정지.

| 이름 | 내용 |
| --- | --- |
| `lane_change` | 3 m 차선 변경 |
| `s_curve` | 반지름 4 m 왼쪽 90 도 → 오른쪽 90 도 (곡률 부호가 계단처럼 뒤집힘) |
| `loop` | 반지름 3 m 모서리의 닫힌 한 바퀴 |
| `dock_kturn` | 북향 도크로 전진 진입 → 후진으로 빠지며 서향 → 전진으로 떠남 (방향 전환 두 번) |
| `random_1~3` | seed 2026, 웨이포인트 5 개, 간격 5~9 m, 방향 변화 ±80 도, 곡률 ≤ 0.46 1/m |

## 평가 지표

출발 자세를 경로 시작에서 왼쪽 0.30 m, +5 도 어긋나게 둡니다. "정착 뒤" 지표는 처음 5 m 와 정지 · 조향 맞춤 시간을 뺀 추종 구간입니다.

- 옆 오차: 기준점 P 의 옆 오차 (경로 진행 방향 왼쪽 +). 방향 오차: 지게차 방향 - 기준 방향
- 포크 옆 오차: 포크 가운데의 옆 오차. 구간 끝 오차: 구간마다 멈춘 자리의 위치 · 방향 오차 (도킹 · 방향 전환 자세)
- 조향 속도 RMS, 조향 포화 비율 (제어기 출력이 조향 한계를 넘은 비율)

## 외란 조건 (CPU, `disturbance.py`)

정상 조건은 조향 지연 0.08 s · 속도 지연 0.25 s 기구학 모델입니다. 외란 조건은 제어기 모델과 다른 차를 씁니다: 참 조향 지연 0.15 s, 바퀴 각 = 관절 + 0.03 rad (각도계는 모름), 방향 변화율에 v × 0.02 /m, 옆 미끄럼 |v| × 2 %, 바퀴 미끄럼 10 %, 측정 잡음 (위치 5 mm, 방향 0.003 rad, 조향 0.003 rad, 속도 0.01 m/s). 제어기는 잡음 섞인 값을 보고, 지표는 참 위치로 셉니다 (`benchmark.TruthPlant`).

## 방법 벤치마크 (2026-12-15)

경로 7 개 × 방법 15 개. 지표는 경로 평균 (최대는 경로 최대), "구간 끝" 은 구간마다 멈춘 자리의 경로 끝 기준 오차의 최댓값, ILC 는 8 번째 반복. 결과: `artifacts/path_tracking/benchmark_cpu_20261215/`, `isaac_bench_20261215/`.

### CPU 기구학 모델 (60 Hz)

| 방법 | 정상: 옆 RMS / 최대 cm | 정상: 구간 끝 옆 cm / 방향 도 | 외란: 옆 RMS / 최대 cm | 외란: 구간 끝 옆 cm / 방향 도 | 외란: 조향 속도 RMS rad/s | 계산 ms 평균 / p99 |
|---|---|---|---|---|---|---|
| Pure Pursuit | 4.58 / 19.6 | 6.40 / 6.06 | 11.72 / 22.3 | 14.80 / 7.70 | 0.54 | 0.009 / 0.012 |
| Stanley | 1.44 / 13.3 | 2.02 / 0.60 | 11.22 / 23.5 | 12.91 / 2.31 | 0.70 | 0.009 / 0.011 |
| Stanley + 옆 오차 적분 | 2.99 / 10.6 | 2.68 / 0.53 | 4.94 / 16.9 | 7.17 / 1.99 | 0.70 | 0.010 / 0.014 |
| LQI | 0.58 / 8.8 | 0.60 / 0.47 | 0.70 / 8.9 | 0.85 / 1.37 | 0.99 | 0.017 / 0.018 |
| MPC (외란 추정) | 0.16 / 0.9 | 0.05 / 0.46 | 0.22 / 1.2 | 0.16 / 1.39 | 0.37 | 0.412 / 1.727 |
| MPC (외란 추정 끔) | 0.16 / 0.9 | 0.06 / 0.46 | 2.99 / 3.9 | 2.94 / 1.44 | 0.26 | 0.404 / 1.734 |
| Stanley + 도킹 | 1.39 / 13.3 | 0.08 / 0.46 | 10.79 / 23.5 | 10.84 / 17.43 | 0.72 | 0.008 / 0.011 |
| LQI + 도킹 | 0.57 / 8.8 | 0.04 / 0.47 | 0.72 / 8.9 | 1.19 / 4.08 | 0.99 | 0.016 / 0.018 |
| MPC + 도킹 | 0.16 / 0.9 | 0.03 / 0.46 | 0.21 / 1.0 | 0.75 / 2.60 | 0.44 | 0.376 / 1.696 |
| Stanley, G2 경로 | 0.60 / 2.8 | 0.39 / 0.45 | 11.02 / 14.1 | 11.42 / 1.91 | 0.68 | 0.009 / 0.011 |
| LQI, G2 경로 | 0.16 / 1.2 | 0.11 / 0.49 | 0.28 / 2.8 | 0.34 / 1.30 | 0.98 | 0.017 / 0.018 |
| MPC, G2 경로 | 0.16 / 0.7 | 0.11 / 0.54 | 0.25 / 1.9 | 0.23 / 1.41 | 0.36 | 0.399 / 1.733 |
| Stanley + ILC 8 회 | 0.28 / 3.2 | 0.29 / 0.49 | 0.32 / 3.1 | 0.15 / 1.07 | 0.69 | 0.009 / 0.011 |
| LQI + ILC 8 회 | 0.52 / 3.8 | 0.25 / 0.47 | 0.38 / 4.6 | 0.63 / 1.36 | 0.98 | 0.016 / 0.018 |
| MPC + ILC 8 회 | 0.16 / 0.8 | 0.04 / 0.46 | 0.20 / 1.2 | 0.18 / 1.41 | 0.37 | 0.419 / 2.215 |

### Isaac Sim (빈 바닥, 물리 60 Hz, headless)

| 방법 | 완주 | 옆 RMS / 최대 cm | 구간 끝 옆 cm / 방향 도 / 앞뒤 cm | 방향 RMS 도 | 조향 속도 RMS rad/s | 계산 ms 평균 / p99 |
|---|---|---|---|---|---|---|
| Pure Pursuit | 7/7 | 5.40 / 20.7 | 10.69 / 6.44 / 0.9 | 1.80 | 0.20 | 0.029 / 0.038 |
| Stanley | 7/7 | 1.96 / 13.6 | 2.26 / 0.74 / 0.8 | 0.63 | 0.27 | 0.029 / 0.038 |
| Stanley + 옆 오차 적분 | 7/7 | 2.50 / 9.7 | 3.06 / 0.56 / 1.0 | 0.59 | 0.27 | 0.030 / 0.039 |
| LQI | 7/7 | 0.76 / 7.2 | 1.38 / 0.67 / 1.0 | 0.57 | 0.33 | 0.049 / 0.062 |
| MPC (외란 추정) | 7/7 | 0.45 / 3.2 | 0.67 / 1.14 / 1.0 | 0.52 | 0.32 | 0.807 / 3.764 |
| MPC (외란 추정 끔) | 7/7 | 0.55 / 2.3 | 0.94 / 0.68 / 0.7 | 0.41 | 0.27 | 0.842 / 4.098 |
| Stanley + 도킹 | 7/7 | 1.62 / 11.3 | 2.30 / 2.45 / 2.6 | 0.62 | 0.29 | 0.030 / 0.044 |
| LQI + 도킹 | 7/7 | 0.79 / 8.6 | 0.71 / 1.58 / 2.5 | 0.60 | 0.34 | 0.049 / 0.067 |
| MPC + 도킹 | 7/7 | 0.55 / 5.2 | 0.60 / 1.60 / 2.9 | 0.63 | 0.34 | 0.777 / 3.820 |
| Stanley, G2 경로 | 7/7 | 1.64 / 8.3 | 2.01 / 0.66 / 0.9 | 0.37 | 0.21 | 0.029 / 0.039 |
| LQI, G2 경로 | 7/7 | 0.62 / 4.2 | 1.13 / 0.81 / 0.9 | 0.41 | 0.28 | 0.049 / 0.063 |
| MPC, G2 경로 | 7/7 | 0.49 / 5.4 | 0.63 / 0.41 / 0.8 | 0.55 | 0.30 | 0.797 / 3.795 |
| Stanley + ILC 8 회 | 7/7 | 1.13 / 6.4 | 3.17 / 0.66 / 0.9 | 0.45 | 0.29 | 0.029 / 0.036 |
| LQI + ILC 8 회 | 7/7 | 0.76 / 7.2 | 0.51 / 0.87 / 1.0 | 0.51 | 0.35 | 0.048 / 0.055 |
| MPC + ILC 8 회 | 7/7 | 0.45 / 3.2 | 0.19 / 1.00 / 1.0 | 0.54 | 0.31 | 0.927 / 6.014 |


ILC 반복별 옆 RMS 평균 (cm, Isaac, 0 = 학습 전):

| 방법 | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|---|
| Stanley + ILC | 1.62 | 1.63 | 1.28 | 1.19 | 1.16 | 1.51 | 1.39 | 1.26 | 1.13 |
| LQI + ILC | 0.78 | 0.67 | 0.93 | 0.73 | 0.58 | 0.64 | 0.73 | 0.65 | 0.76 |
| MPC + ILC | 0.47 | 0.61 | 0.54 | 0.41 | 0.55 | 0.40 | 0.48 | 0.50 | 0.45 |

### 읽은 것

- **외란 추정 MPC 가 가장 정확합니다.** CPU 정상 옆 RMS 0.16 cm (Stanley 1.44, LQI 0.58), 외란 0.22 cm (Stanley 11.2, LQI 0.70). 외란 추정을 끄면 외란 조건에서 2.99 cm 로 커져서, 정확도는 예측보다 추정 (offset-free) 에서 옵니다. 대신 계산이 걸음당 평균 0.4 ms · p99 1.7 ms (Stanley 0.009 ms) 이고, 조향 속도 RMS 는 LQI 보다 작습니다 (외란 0.37 vs 0.99 rad/s).
- **LQI 는 거의 공짜로 Stanley 를 크게 앞섭니다.** 외란 조건에서 Stanley 11.2 cm → LQI 0.70 cm (적분), 계산 0.017 ms. 다만 곡률이 뒤집히는 곳에서 최대 8.9 cm 가 남는데, G2 경로로 바꾸면 2.8 cm 로 줄어듭니다.
- **G2 경로는 조향 지연 때문에 생기던 오차를 지웁니다.** 정상 조건 Stanley 1.44 → 0.60, LQI 0.58 → 0.16 cm. 일정한 외란에는 효과가 없습니다 (Stanley 외란 11.0 cm).
- **ILC 는 같은 경로를 되풀이할 때만 씁니다.** 외란 조건 Stanley 11.2 → 0.32 cm (8 번), LQI 0.70 → 0.38 cm. MPC 는 이미 외란을 추정하고 있어 더 줄지 않습니다 (0.22 → 0.20).
- **도킹 자세 제어는 끝 옆 오차를 지우지만, 미끄럼이 있으면 방향을 잃습니다.** 정상 조건 구간 끝 옆 오차 Stanley 2.0 → 0.08, LQI 0.60 → 0.04 cm (방향 그대로). 외란 조건에서는 끝 방향 오차가 커집니다 (LQI 1.37 → 4.08 도, MPC 1.39 → 2.60 도, Stanley 는 들어올 때 10 cm 넘게 벗어나 있어 17 도). 극좌표 법칙은 일정한 옆 미끄럼이 있으면 위치를 맞추느라 방향을 버리기 때문입니다. 외란을 추정하는 제어기를 쓰면 도킹 없이도 끝 옆 오차가 1 cm 안입니다.
- **Isaac 에서도 순서는 같습니다.** 옆 RMS MPC 0.45 < LQI 0.76 < Stanley 1.96 < Pure Pursuit 5.40 cm. 차이는 CPU 보다 작습니다: Isaac 에는 일정한 외란을 넣지 않았고, 대신 바퀴 접촉 · 조향 관절 PD 에서 오는 오차가 섞여 MPC 도 CPU 0.16 → 0.45 cm 입니다. 외란 추정을 끈 MPC (0.55 cm, 최대 2.3 cm) 와의 차이도 작습니다.
- **G2 경로는 Isaac 에서도 최대 오차를 줄입니다.** Stanley 13.6 → 8.3, LQI 7.2 → 4.2 cm. MPC 는 3.2 → 5.4 cm 로 오히려 커졌습니다 (RMS 는 비슷).
- **도킹은 Isaac 에서도 끝 옆 오차와 끝 방향 · 앞뒤 오차를 맞바꿉니다.** LQI 끝 옆 1.38 → 0.71 cm 이지만 끝 방향 0.67 → 1.58 도, 앞뒤 1.0 → 2.5 cm. MPC 는 0.67 → 0.60 cm 로 거의 그대로입니다.
- **Isaac 에서는 ILC 이득이 주행마다의 편차에 묻힙니다.** 같은 설정인 Stanley (1.96) 와 Stanley + ILC 0 번째 (1.62) 가 0.3 cm 넘게 다를 만큼 주행마다 결과가 흔들려서, Stanley 1.62 → 1.13 cm 는 고르게 줄지 않고 (5 번째에 1.51), LQI · MPC 는 줄지 않습니다. CPU 에서 ILC 가 크게 듣던 것은 일정한 외란이 있었기 때문입니다.
- Isaac 파이썬에서 MPC 계산은 걸음당 평균 0.8 ms · p99 3.8 ms 입니다.

## 1 차 결과 (2026-12-15, Isaac Sim 5.1 headless, 물리 60 Hz)

LQI 를 넣기 전 Pure Pursuit · Stanley 두 제어기로 잰 결과입니다. LQI 는 아직 재지 않았습니다 (CPU · Isaac 모두).

모든 주행 완주 (14/14). 주행 501 s 를 벽시계 38 s 에 돌림.

| 경로 | 길이 m | 제어기 | 옆 오차 RMS / 최대 cm | 방향 오차 RMS / 최대 도 | 포크 옆 오차 최대 cm | 구간 끝 위치 cm / 방향 도 | 조향 속도 RMS rad/s |
|---|---|---|---|---|---|---|---|
| lane_change | 22.68 | Pure Pursuit | 5.0 / 9.3 | 1.95 / 6.2 | 9.6 | 0.3 / 0.04 | 0.214 |
| lane_change | 22.68 | Stanley | 1.0 / 2.9 | 0.32 / 1.3 | 1.8 | 0.1 / 0.07 | 0.279 |
| s_curve | 24.53 | Pure Pursuit | 8.7 / 20.2 | 3.15 / 12.2 | 23.9 | 0.5 / 0.36 | 0.239 |
| s_curve | 24.53 | Stanley | 4.2 / 13.2 | 1.63 / 8.2 | 17.2 | 0.3 / 0.04 | 0.364 |
| loop | 38.8 | Pure Pursuit | 6.6 / 14.2 | 2.28 / 8.1 | 17.2 | 6.2 / 6.44 | 0.194 |
| loop | 38.8 | Stanley | 1.7 / 4.4 | 0.70 / 3.4 | 5.8 | 0.5 / 0.24 | 0.286 |
| dock_kturn | 33.97 | Pure Pursuit | 5.3 / 12.2 | 2.13 / 7.5 | 14.1 | 7.1 / 5.29 | 0.175 |
| dock_kturn | 33.97 | Stanley | 1.1 / 3.1 | 0.49 / 2.5 | 3.9 | 1.9 / 0.81 | 0.235 |
| random_1 | 28.27 | Pure Pursuit | 4.4 / 9.0 | 1.35 / 4.1 | 10.2 | 2.9 / 1.16 | 0.198 |
| random_1 | 28.27 | Stanley | 1.6 / 5.5 | 0.34 / 1.4 | 4.6 | 0.7 / 0.22 | 0.245 |
| random_2 | 32.26 | Pure Pursuit | 3.0 / 7.7 | 0.93 / 3.9 | 8.4 | 5.9 / 1.16 | 0.178 |
| random_2 | 32.26 | Stanley | 1.1 / 2.6 | 0.24 / 1.0 | 2.9 | 2.0 / 0.32 | 0.219 |
| random_3 | 28.57 | Pure Pursuit | 3.5 / 7.4 | 1.11 / 2.9 | 8.1 | 5.4 / 2.81 | 0.203 |
| random_3 | 28.57 | Stanley | 2.6 / 6.3 | 0.52 / 1.2 | 6.7 | 2.4 / 0.33 | 0.258 |

| 제어기 | 옆 오차 RMS 평균 | 옆 오차 최대 | 방향 오차 RMS 평균 | 구간 끝 위치 최대 | 구간 끝 방향 최대 | 조향 속도 RMS 평균 |
| --- | --- | --- | --- | --- | --- | --- |
| Pure Pursuit | 5.2 cm | 20.2 cm (s_curve) | 1.84 도 | 7.1 cm | 6.44 도 | 0.200 rad/s |
| Stanley | 1.9 cm | 13.2 cm (s_curve) | 0.61 도 | 2.4 cm | 0.81 도 | 0.269 rad/s |

- Stanley 가 모든 경로에서 옆 · 방향 오차가 작고, 특히 구간 끝 자세(도킹 · 방향 전환)가 정확함 (`dock_kturn` 1.9 cm / 0.8 도, Pure Pursuit 7.1 cm / 5.3 도).
- Pure Pursuit 는 앞보기 때문에 곡률이 바뀌는 곳에서 미리 돌아 모서리를 자르고, 구간 끝에서 방향이 덜 맞음. 대신 조향이 더 부드러움 (조향 속도 RMS 약 25 % 작음).
- 둘 다 가장 나쁜 곳은 `s_curve` 의 곡률이 뒤집히는 지점 (Hermite 는 곡률이 끊기고, 조향 속도 한계 1.2 rad/s 로 바로 따라가지 못함).
- CPU 기구학 모델과 Isaac 결과가 거의 같음 (옆 오차 RMS 평균: 모델 Pure Pursuit 4.6 · Stanley 1.4 cm, Isaac 5.2 · 1.9 cm).

## 한계 · 다음 단계

- 빈 포크 · 평지만. 짐을 실은 경우(감속 0.5 m/s, 무게 중심), 바퀴 미끄럼, 시설 씬의 바닥은 아직.
- 이득 · 앞보기 거리를 경로별로 훑어 고르는 작업, 속도를 바꿔 가며 비교하는 작업은 아직. MPC 이득은 옆 오차 가중치만 0.10 → 0.03 m 로 한 번 골랐습니다.
- 외란 조건은 CPU 모델의 일정한 외란입니다. Isaac 에는 이런 외란을 넣지 않았습니다 (물리 엔진의 바퀴 · 관절 동역학만).
- 도킹 자세 제어는 옆 미끄럼 각을 추정하는 제어기 (MPC) 에서만 그 각을 이어받습니다. LQI · Stanley 에도 미끄럼 각 추정을 붙이거나, 끝 0.3 m 에서 방향 우선으로 바꾸는 것은 아직.
- MPC 는 걸음당 p99 1.7 ms (CPU) · 2~4 ms (Isaac 파이썬) 라 60 Hz 에서는 넉넉하지만, 실제 제어기로 옮길 때는 OSQP 같은 C 풀이기를 쓰는 편이 낫습니다.
- `ForkliftAutonomousPlanner` (forklift_safety.py) 의 현재 추종 법칙에 연결하는 것은 따로 정해야 함 (이 디렉토리는 독립 비교용).

## 출처

MPC 는 Pannocchia · Rawlings, "Disturbance models for offset-free model-predictive control" (AIChE J. 2003) 의 외란 모델과 Stellato et al., "OSQP: an operator splitting solver for quadratic programs" (Math. Prog. Comp. 2020) 의 ADMM 을 numpy 로 새로 쓴 것입니다. 도킹은 Siegwart · Nourbakhsh, "Introduction to Autonomous Mobile Robots" 의 극좌표 자세 제어 법칙, ILC 는 Bristow · Tharayil · Alleyne, "A survey of iterative learning control" (IEEE CSM 2006) 의 앞먹임 갱신 꼴입니다.

차량 치수는 Isaac Sim 공식 에셋 `/Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd` 의 관절 · 링크 위치를 `pxr` 로 읽은 값입니다. 에셋 자체는 저장소에 넣지 않습니다.
