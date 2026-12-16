# forklift_nav

지게차 단독 주행 (`forklift.sh`). 반입 라인 `intake_line.sh` 의 맵 (`facility/facility_intake_line.usd`, 43.2 × 28 m. AMR 지도 `ros2_ws/src/nuclear_fleet_nav/maps/facility.pgm` 도 864 × 560 칸) 에서 로봇팔 3 대를 빼고 Forklift B 만 둡니다. 무작위 자리에서 출발한 지게차가 AMR 지도로 차체 크기를 지키는 Hybrid A* 경로를 만들고, 조향 제어기 (기본 Stanley, `--controllers` 로 LQI · 외란 추정 MPC · 도킹 자세 제어) 와 속도 PID (구동) 로 팔레트 앞까지 따라갑니다. 위치는 정확히 안다고 가정합니다 (지게차 루트 자세를 그대로 읽고, 위치 추정은 하지 않음).

경로 추종 부분 (궤적, 기구학 모델, Stanley · LQI · MPC · 도킹, G2 궤적, 외란 모델, 평가 지표) 은 [forklift_b/path_tracking](../../forklift_b/path_tracking/README.md) 의 것을 그대로 씁니다.

## 구성

| 파일 | 내용 |
| --- | --- |
| `forklift.sh` | 실행 진입점. Isaac Sim (`run_isaac.py`), `--cpu` 면 기구학 모델 (`run_cpu.py`) |
| `run_isaac.py` | 반입 라인 장면 열기 → 로봇팔 · 팔레트 끄기 → 지게차 리프트 충돌 형상 바꾸기 → 장면 충돌체를 격자에 더하기 → 계획 → 바닥에 격자 · 경로 그리기 → 지게차 옮기기 → 추종 → 결과 |
| `run_cpu.py` | Isaac Sim 없이 같은 계획 · 제어를 기구학 모델 (바퀴 미끄럼 10 % 포함) 로. `--disturb` 면 외란 조건 모델 (조향 지연 · 치우침, 곡률 치우침, 옆 미끄럼, 측정 잡음) 로 돌리고 지표는 참 위치로 셈. 결과 그림 · 요약 함수는 Isaac 쪽도 씀 |
| `map_viewer.py` | OpenCV 지도 창: AMR 지도 위에 지게차 자세 · 방향, 목표, 경로, 자취를 실시간으로 (시스템 python3 + OpenCV 로 따로 돎). 정해 둔 목적지를 그리는 `marks` 메시지도 받음 (forklift_c/goal_nav 가 씀) |
| `viewer_link.py` | 실행기 → 지도 창 연결 (자식 프로세스 + 표준 입력 JSON 줄), 지도 창 바탕 그림 |
| `occupancy.py` | AMR 지도 (.yaml + .pgm) 읽기, 점유 격자 · 거리장, 차체 외곽 (`Footprint`) 충돌 검사 |
| `hybrid_astar.py` | 차체 크기를 지키는 A* (Hybrid A*), 2D 휴리스틱 |
| `nav_task.py` | 계획용 격자 (AMR 지도 + 장면 장애물), 팔레트 진입 자세, 무작위 출발 자세, 계획 경로 → 추종 궤적, 속도 제한 |
| `speed_pid.py` | 종방향 속도 PID |
| `stage_map.py` | USD 스테이지의 충돌체를 축 정렬 상자로 (pxr 만) |
| `nav_plot.py` | 지도 · 격자 · 계획 · 차체 외곽 · 자취 그림, 속도 · 조향 그림 |
| `config/forklift_nav.yaml` | 장면에서 뺄 프림, 지도, 차체 외곽, 계획 · 진입 · 속도 · 제어 · PID 값 |
| `tests/test_forklift_nav.py` | Isaac Sim 없이 도는 확인 |

## 실행

```bash
bash isaacsim/scene/forklift_nav/forklift.sh                                 # 창, 팔레트 A · B, 목표 A, 무작위 출발 1 번
bash isaacsim/scene/forklift_nav/forklift.sh --keep-open                     # 다 간 뒤 창을 닫지 않음
bash isaacsim/scene/forklift_nav/forklift.sh --pallets b --target b          # 팔레트 B 만 두고 B 로
bash isaacsim/scene/forklift_nav/forklift.sh --pallets none --goal 20,6,0    # 팔레트 없이 목표 자세 (x, y, 도)
bash isaacsim/scene/forklift_nav/forklift.sh --start 21,8,180                # 출발 자세를 정함
bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1  # 창 없이 무작위 출발 5 번
bash isaacsim/scene/forklift_nav/forklift.sh --insert                        # 팔레트 앞면이 운전석 앞에 닿기 직전까지 포크를 끼움 (리프트는 쓰지 않음)
bash isaacsim/scene/forklift_nav/forklift.sh --cpu --trials 10 --seed 1      # Isaac Sim 없이 기구학 모델로
bash isaacsim/scene/forklift_nav/forklift.sh --no-viewer                     # OpenCV 지도 창 없이
bash isaacsim/scene/forklift_nav/forklift.sh --controllers lqi               # 조향을 LQI 로
bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1 --controllers stanley lqi   # 같은 출발 자세에서 비교
bash isaacsim/scene/forklift_nav/forklift.sh --cpu --trials 10 --seed 1 --controllers stanley lqi --no-viewer
bash isaacsim/scene/forklift_nav/forklift.sh --controllers mpc               # 조향을 외란 추정 MPC 로
bash isaacsim/scene/forklift_nav/forklift.sh --controllers lqi_dock          # LQI + 진입 직선에서 도킹 자세 제어
bash isaacsim/scene/forklift_nav/forklift.sh --smooth                        # 곡률이 이어지는 5 차 (G2) 궤적
# 제어기 벤치마크 (CPU 외란 조건, 같은 출발 자세 10 개)
bash isaacsim/scene/forklift_nav/forklift.sh --cpu --disturb --trials 10 --seed 1 --no-viewer --no-plots \
  --controllers stanley lqi mpc stanley_dock lqi_dock mpc_dock
```

- 자세는 모두 기준점 P (앞 롤러 고정 축 가운데) 와 지게차 방향 (포크가 향하는 쪽, +X = 0 도) 입니다.
- `--pallets` (`ab` · `a` · `b` · `none`) 은 장면에 둘 팔레트이고, 장면과 계획용 격자 양쪽에 반영됩니다. `--target` 은 갈 팔레트 자리입니다 (팔레트가 없어도 그 자리 앞으로 감).
- 재생용 USD 가 없으면 먼저 `bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild` 로 만듭니다 (만든 뒤 창을 닫아도 됨).
- Forklift B USD 는 `--forklift-usd`, 없으면 `scene/assets/robots/nvidia_forklift/` 캐시 (`facility/cache_facility_assets.py` 로 받음), 그것도 없으면 장면의 참조 (NVIDIA 에셋 서버) 를 씁니다.
- `--controllers` 는 조향 제어기 (`stanley` · `lqi` · `mpc` · `pure_pursuit`, 뒤에 `_dock` 을 붙이면 진입 직선에서 도킹 자세 제어로 바꿈) 입니다. 없으면 `config` 의 `tracking.controller` (`stanley`). 둘 이상 주면 주행마다 같은 계획 · 출발 자세로 차례로 돌리고 (Isaac 에서는 출발 자세로 다시 옮김), 파일 이름이 `trial_XX_<제어기>` 가 되며, `summary.md` 끝에 제어기별 표 (옆 RMS 평균, 옆 최대, 방향 RMS, 실제 차체 여유 최소, 진입 옆 · 방향 오차 절댓값 최대) 가 붙습니다. Isaac 창에서는 자취를 제어기 색 (Stanley 주황, LQI 초록, MPC 노랑, 도킹은 기준 제어기 색) 으로 겹쳐 그립니다.
- `--smooth` 는 `path_gen.continuity` 를 `g2` 로 바꿉니다. 같은 A* 노드를 5 차 Hermite 로 이어 곡률까지 이어지게 하고, 그 궤적의 차체 여유가 `g2_min_clearance_m` (0.10 m, 3 차 궤적이 그보다 좁으면 3 차 궤적의 여유) 보다 작으면 3 차 궤적으로 되돌립니다. `summary.md` 의 `궤적` 칸이 실제로 쓴 쪽입니다.
- `--disturb` 는 `--cpu` 에서만 씁니다 (외란 값은 `config` 의 `disturbance`, 바퀴 미끄럼은 기존 10 % 를 그대로 씀).
- 결과: `isaacsim/scene/artifacts/forklift_nav/{isaac,cpu}_<시각>/` (`trial_XX_plan.png` · `_speed.png` · `_map.png` · `.csv` · `_pid.csv`, `summary.md` · `json`, Git 제외).

## OpenCV 지도 창

실행하면 Isaac Sim 창과 따로 OpenCV 창이 뜹니다. AMR 지도 좌표 (= 시설 좌표) 위에 지금 지게차와 계획을 그립니다. Isaac Sim 파이썬의 OpenCV 는 창을 못 띄우는 빌드라서, `forklift.sh` 가 시스템 `python3` (OpenCV + Qt) 로 `map_viewer.py` 를 띄우고 실행기가 표준 입력으로 지게차 자세를 보냅니다 (`viewer.rate_hz` 20 Hz). `python3` 에 `cv2` 가 없으면 창 없이 돕니다 (`sudo apt install python3-opencv`).

| 그림 | 뜻 |
| --- | --- |
| 흰색 · 짙은 회색 · 빨강 · 베이지 | 빈 곳 · AMR 지도 장애물 · AMR 지도에 없는 장면 장애물 (팔레트 · 문 · 충돌체) · 차 폭 때문에 기준점 P 가 갈 수 없는 곳 |
| 파랑 · 주황 선, 회색 점 | 계획 경로 전진 · 후진, A* 노드 |
| 자홍 | 팔레트, pre_dock 차체 (포크 끝이 팔레트 앞), A* 목표 (원 + 화살표) |
| 초록 사각형 · 화살표, 검은 점, 빈 원 | 차체 외곽 · 포크 방향, 기준점 P, 조향 바퀴 |
| 하늘색 | 제어기 기준점 (Stanley: C, LQI: P) 과 그 경로 위 점 |
| 청록 선, 회색 사각형 | 지나온 자취, 출발 자세 |

아래 글줄은 시간 · 단계 · 구간 (FWD / REV), P 의 자세 · 속도 (기준) · 조향 (명령), P 의 경로 오차 (옆 · 방향), 제어기가 보는 값 (Stanley: C 의 옆 오차, psi_e = C 경로 접선 − 진행 방향이라 굽은 곳에서는 곡률 몫이 들어 있음. LQI: P 의 옆 오차, psi_e = 경로 진행 방향 − 진행 방향), pre_dock 까지 거리 · 방향, 끝난 뒤 결과입니다. `q` / Esc 로 창을 닫고 (시뮬레이션은 계속), `s` 로 그림을 결과 폴더에 저장합니다. 주행이 끝날 때마다 마지막 그림을 `trial_XX_map.png` 로 저장합니다. `--cpu` 에서는 창이 있으면 실제 시간의 `viewer.cpu_speed` (3) 배로 돕니다.

## 장면

`facility_intake_line.usd` 를 열고 세션 레이어에서만 고칩니다 (파일은 바꾸지 않음).

- 끔: ARM #1 · ARM #2 (FANUC + 그리퍼 + 장착 조인트), ARM #3 (P3020), `--pallets` 에 없는 `IntakePallets/LoadA` · `LoadB`.
- 바꿈: 지게차 리프트 링크의 충돌 형상. 반입 라인 USD 에 든 상자 셋 (`ForkliftB/lift/TineLeft` · `TineRight` · `LiftCarriage`) 을 끄고, 원본 메시를 실제 모양대로 나눈 볼록 조각 196 개 ([forklift_b/assets/lift_collision](../../forklift_b/assets/lift_collision/preview.png), 포크 · 캐리지 · 운전석) 를 놓습니다 (`scene.lift_collision_groups`, `forklift_b/forklift_rig.install_lift_collision_shapes`).
  - 예전 상자는 lift 링크가 차체에 대해 z 로 -90° 돌아 있는 것을 빼먹어, 포크 상자가 지게차 왼쪽 옆으로 1 ~ 2 m 튀어나와 있었습니다. 1.7 m³ 짜리 `LiftCarriage` 도 왼쪽 옆 (y 0.15 ~ 0.81 m) 에 있었고, lift 링크에 질량이 없어 밀도 기본값 1000 kg/m³ 로 1.7 t 이 되었습니다.
  - 그래서 차체가 왼쪽으로 -4.3°, 앞뒤로 +1.8° 기울고 2 cm 들린 채 달렸습니다 (직진 0.8 m/s 명령에 0.52 m/s). 리프트를 5 cm 올려도 그대로여서 바닥 접촉이 아니라 이 질량 때문이었습니다.
  - `LiftCarriage` 를 끄면 0° · 0.81 m/s 였습니다 (2026-12-15, 창 없이 정지 → 직진 → 선회로 잼).
  - 이제 lift 링크 질량은 350 kg (추정) 으로 정해 둡니다.
- 비움: 라인 behavior script (`/World/Facility/Conveyors/IntakeLine` 의 `omni:scripting:scripts`). 재생해도 컨베이어 · 로봇 제어가 돌지 않습니다.
- 그대로: 시설, 컨베이어, 로봇 받침대, 자동문 (여는 제어기가 없어 닫힌 채), ARM #1 보충 스택, 빈 팔레트 스택, Forklift B.
- 바닥에 그림: 1 m 격자, 계획 경로 둘레 계획 격자 (0.25 m), 막힌 칸 (회색 = AMR 지도, 빨강 = 장면에만 있는 것, 옅은 노랑 = 차 폭 때문에 기준점이 갈 수 없는 곳), 계획 경로 (파랑 전진 · 주황 후진), 1.5 m 마다 차체 외곽, 출발 · 진입 차체, 실제 자취 (초록).

## 지도

계획용 격자 (0.05 m) = AMR 지도 ∪ AMR 지도에 없는 것 ∪ 장면 충돌체.

- AMR 지도: `ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml` (Nova Carter Nav2 가 쓰는 지도). 파일만 읽고 `nuclear_*` 는 import 하지 않습니다. 모르는 칸은 막힌 것으로 봅니다.
- AMR 지도에 없는 것 (`extra_obstacles`, `facility_zones.yaml` 의 자리): 팔레트 A · B (1.36 m, 고른 것만), ARM #1 보충 스택, 빈 팔레트 스택, 닫힌 청정 · 격리 자동문. AMR 지도는 문을 열린 길로 비워 둡니다.
- 장면 충돌체 (`run_isaac.py`, `stage_map.py`): 바닥 위 0.06 ~ 2.6 m 에 걸친 충돌체의 축 정렬 상자. 끈 프림과 지게차 자신은 빠집니다. 끄려면 `--no-stage-obstacles`.

## 경로 계획 (Hybrid A*)

차 폭만 부풀린 격자 A* 는 지게차가 길어서 (기준점에서 앞 1.33 m · 뒤 1.70 m) 모퉁이에서 차체가 벽을 긁고, 외접원 (반지름 약 1.8 m) 으로 부풀리면 문 · 통로가 막힙니다. 그래서 자세 (x, y, 방향) 위에서 A* 를 돌립니다.

- 노드: 기준점 P 의 자세. 0.25 m × 0.25 m × 5 도 칸마다 비용이 가장 작은 노드 하나.
- 펼치기: 곡률 5 가지 (최대 = 0.7 × 최대 조향 곡률 = 0.54 1/m, 반지름 1.85 m) × 전진 · 후진, 0.6 m 원호.
- 충돌: 차체 사각형 (`footprint`, 사방 여유 0.15 m) 을 덮는 원 4 개를 거리장으로 검사. 만든 궤적은 사각형 둘레 점으로 다시 재서 `계획 차체 여유` 로 남깁니다.
- 비용: 거리 (후진 × 2) + 방향 전환 6 m + 곡률 · 곡률 변화 벌점.
- 휴리스틱: 차 폭 + 여유보다 좁은 곳을 막은 2D 격자 (0.25 m) 에서 목표까지 Dijkstra 거리와 직선 거리 중 큰 값 × 1.3.
- 목표 10 m 안에서는 목표 자세까지 3 차 Hermite 곡선 (곡률 · 충돌 검사) 으로 바로 이어 봅니다.
- 무작위 출발 자세: 차체가 장애물에서 여유 + 0.3 m 떨어지고, 2D 휴리스틱으로 목표에 닿을 수 있는 곳. 목표에서 6 m 이상. 계획이 안 되면 다시 뽑습니다 (8 번).

## 팔레트 진입

팔레트 자리의 `refill_approach_dir` (+y, 포크가 북쪽) 로 들어갑니다.

| 자세 | 뜻 |
| --- | --- |
| approach | A* 의 목표. pre_dock 에서 `run_in_m` (2.0 m) 뒤 |
| pre_dock | 포크 끝이 팔레트 앞면에서 `standoff_m` (0.30 m). approach → pre_dock 는 곧은 진입 (0.30 m/s) |
| engaged | `--insert` 일 때만 (0.15 m/s). 팔레트 앞면이 운전석 (`cab`) 앞면 (차체 x -1.13 m) 에서 `insert_clearance_m` (0.03 m) 남을 때까지 들어가서, 포크는 1.36 m 팔레트에 0.99 m 들어갑니다. `lift_collision_groups` 에서 `cab` 을 빼면 예전처럼 포크 가운데 = 팔레트 가운데. 이 구간은 팔레트에 닿는 것이 정상이라 차체 여유에서 뺌 |

## 제어

- 궤적: A* 노드 자세 (0.6 m 간격) 를 방향이 같은 구간끼리 묶어 Hermite 로 잇고 (기본 3 차, `--smooth` 면 곡률이 이어지는 5 차) 0.05 m 로 다시 뽑음. 방향이 바뀌는 곳에서는 멈춘 뒤 조향을 먼저 맞추고 출발합니다 (`path_tracking` 의 STOP → ALIGN).
- 기준 속도: 전진 0.8 · 후진 0.3 m/s, 옆 가속 0.3 m/s², 가속 0.3 · 감속 0.4 m/s². 여기에 더해 기준 조향 atan(L κ) 가 빨리 바뀌는 곳 (원호 조각이 바뀌는 곳) 은 조향 속도 한계 (1.2 rad/s) 의 0.6 배 안에 들게 속도를 낮춥니다 (`limit_speed_by_steer_rate`). 이것이 없으면 곡률이 +0.27 → -0.54 로 바뀌는 곳을 0.75 m/s 로 지나 조향이 포화되고 옆 오차가 27 cm 까지 났습니다 (CPU, 아래 표의 A 목표 trial_08, 고친 뒤 5.6 cm).
- 조향 (횡방향): Stanley. 전진은 가상 앞 축 (P + L h), 후진은 실제 조향 바퀴를 기준으로 그 점의 경로를 따라감. δ = k_h ψe − atan(k e / (k_soft + |v|)) − 적분항, k = 1.2, k_h = 1.0, k_soft = 0.4 m/s. 옆 오차 적분항 (`k_i_cte` 0.05, 한계 0.10 rad) 은 미끄럼 · 조향 치우침 같은 정상 상태 오차를 지우며, 0 이면 원래 Stanley 입니다 (`forklift_b/path_tracking/trackers.py`).
- 조향 (횡방향) 다른 선택: LQI (`--controllers lqi`). 기준점 P 의 [옆 오차 거리 적분, 옆 오차, 방향 오차, 곡률 오차] 를 호 길이 기준 모델로 두고 속도별 LQR 이득을 풀어 쓰며, 곡률 앞먹임 (0.1 s 앞) 과 옆 오차 적분 (곡률 한계 0.15 /m, 조향 약 0.21 rad) 이 들어 있습니다. 미끄럼 · 조향 치우침 · 기운 차체 같은 일정한 외란이 남기는 옆 오차를 적분으로 지우려는 것입니다. 설명과 이득은 [path_tracking README](../../forklift_b/path_tracking/README.md) 와 `config/forklift_nav.yaml` 의 `controllers.lqi` 에 있습니다.
- 조향 (횡방향) 다른 선택: 외란 추정 MPC (`--controllers mpc`). 같은 호 길이 모델에 옆 미끄럼 · 곡률 치우침 · 조향 치우침을 칼만 필터로 함께 추정하고, 앞 2 s (25 걸음 × 0.08 s) 를 보는 QP (조향 · 조향 속도 한계를 제약으로) 를 걸음마다 풉니다 (`controllers.mpc`, 걸음당 약 0.3 ms).
- 도킹 (`*_dock`): 각 구간 끝 2 m 안에서 경로가 끝 자세의 직선 가까이 (2 cm · 0.10 rad 안) 있는 부분, 곧 approach → pre_dock 진입 직선에서 극좌표 자세 제어 kappa = (5 alpha - 4 beta) / max(rho, 0.25 m) 로 끝 자세에 바로 갑니다. 들어갈 때 기준 제어기의 외란 보정 (LQI · Stanley 적분, MPC 외란 추정 · 옆 미끄럼 각) 을 이어받습니다 (`controllers.dock`).
- 속도 (종방향): 바퀴 접점 선속도 = v_ref / cos δ (앞먹임) + kp e + ki ∫e + kd d(−v)/dt, e = v_ref − 잰 속도. kp 0.6, ki 0.4, kd 0.02, 적분 한계 0.3 m/s, 보정 한계 0.5 m/s. v_ref = 0 (정지 · 조향 맞춤) 이면 적분을 비우고 0 (구동 관절 감쇠가 브레이크), 방향이 바뀌면 적분을 비웁니다. Isaac Sim 에서는 바퀴 각속도 = −선속도 / 0.158 m 를 `back_wheel_drive` 속도 목표로, 조향은 `back_wheel_swivel` 위치 목표로 줍니다.

## 결과 (CPU 기구학 모델)

`run_cpu.py --trials 10`, 바퀴 미끄럼 10 %, 60 Hz. 출발 자리는 무작위 (청정 홀, 문이 닫혀 있어 가운데 벽 동쪽은 나오지 않음).

| 목표 | 완주 | 계획 길이 | 방향 전환 있는 주행 | 옆 오차 RMS | 옆 오차 최대 | 차체 여유 최소 (실제) | 진입 옆 오차 | 진입 방향 오차 | 포크 끝 ~ 팔레트 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| A (`--seed 1`) | 10 / 10 | 8.8 ~ 17.6 m | 3 | 0.3 ~ 2.6 cm | 5.6 cm | 22.5 cm | 1.3 cm 이하 | 0.40 도 이하 | 0.299 ~ 0.300 m |
| B, `--insert` (`--seed 101`) | 10 / 10 | 9.6 ~ 15.6 m | 1 | 0.1 ~ 1.3 cm | 4.5 cm | 27.5 cm | 0.9 cm 이하 | 0.25 도 이하 | 0.299 ~ 0.301 m |

위 표는 Stanley 입니다 (제어기 비교 전, 2026-12-15 오전).

계획 시간은 0.7 s 이하입니다. 차체 여유 최소 27.5 cm 는 pre_dock 에서 포크 끝과 팔레트 사이 (standoff 0.30 m − 격자 반 칸) 입니다. 위 표는 engaged 가 포크 가운데 = 팔레트 가운데이던 때 잰 것입니다.

## 제어기 벤치마크 (2026-12-15)

목표 A, 무작위 출발. 각 칸은 출발 자세들의 옆 오차 RMS 평균 / 최대 (cm). 진입 오차는 pre_dock 자세에 가장 가까이 간 순간의 옆 오차 cm / 방향 오차 도의 절댓값 최대입니다. "3 차" 는 기본 궤적, "G2" 는 `--smooth`. 결과: `isaacsim/scene/artifacts/forklift_nav/bench_cpu_20261215/` · `bench_isaac_20261215/`.

### CPU 기구학 모델 (`--trials 10 --seed 1`, 모두 10 / 10 완주)

정상은 바퀴 미끄럼 10 % 모델, 외란은 `--disturb` 입니다.

옆 오차 RMS / 최대 (cm):

| 제어기 | 정상 · 3 차 | 정상 · G2 | 외란 · 3 차 | 외란 · G2 |
|---|---|---|---|---|
| Stanley | 0.9 / 5.6 | 0.6 / 2.7 | 7.5 / 13.7 | 7.5 / 12.5 |
| LQI | 0.5 / 4.5 | 0.1 / 0.6 | 1.1 / 7.7 | 0.8 / 3.5 |
| MPC | 0.4 / 1.5 | 0.5 / 1.8 | 0.5 / 2.4 | 0.6 / 2.3 |
| Stanley + 도킹 | 0.9 / 5.6 | 0.6 / 2.7 | 7.3 / 13.7 | 7.2 / 12.5 |
| LQI + 도킹 | 0.5 / 4.5 | 0.3 / 1.3 | 1.1 / 7.7 | 0.8 / 3.5 |
| MPC + 도킹 | 0.4 / 1.5 | 0.7 / 2.2 | 0.5 / 2.4 | 0.7 / 2.3 |

진입 옆 cm / 방향 도:

| 제어기 | 정상 · 3 차 | 정상 · G2 | 외란 · 3 차 | 외란 · G2 |
|---|---|---|---|---|
| Stanley | 1.3 / 0.40 | 0.6 / 0.09 | 6.1 / 1.51 | 6.3 / 1.60 |
| LQI | 0.2 / 0.56 | 0.0 / 0.05 | 0.7 / 1.01 | 0.7 / 1.14 |
| MPC | 0.9 / 0.37 | 0.7 / 0.19 | 0.9 / 1.50 | 0.7 / 1.33 |
| Stanley + 도킹 | 0.9 / 0.21 | 0.6 / 0.28 | 3.3 / 3.67 | 3.6 / 8.82 |
| LQI + 도킹 | 0.0 / 0.17 | 0.0 / 0.17 | 0.7 / 3.67 | 0.7 / 5.33 |
| MPC + 도킹 | 0.9 / 0.37 | 0.7 / 0.19 | 0.9 / 2.28 | 0.7 / 2.25 |

### Isaac Sim (`--headless --trials 5 --seed 1`)

옆 오차 RMS / 최대 (cm):

| 제어기 | 3 차 | G2 |
|---|---|---|
| Stanley | 7.4 / 15.1 | 7.3 / 15.3 |
| LQI | 2.8 / 7.8 | 2.6 / 6.4 |
| MPC | 0.8 / 3.6 | 0.8 / 3.6 |
| Stanley + 도킹 | 7.2 / 15.1 | 7.2 / 15.3 |
| LQI + 도킹 | 2.5 / 7.8 | 2.4 / 6.4 |
| MPC + 도킹 | 1.2 / 3.8 | 1.0 / 3.6 |

진입 옆 cm / 방향 도:

| 제어기 | 3 차 | G2 |
|---|---|---|
| Stanley | 3.6 / 1.74 | 4.3 / 1.90 |
| LQI | 4.0 / 0.90 | 4.1 / 0.81 |
| MPC | 0.2 / 0.28 | 0.3 / 0.76 |
| Stanley + 도킹 | 0.4 / 7.92 | 2.0 / 15.21 |
| LQI + 도킹 | 0.6 / 5.16 | 3.0 / 8.57 |
| MPC + 도킹 | 0.4 / 4.94 | 0.5 / 7.09 |

### 읽은 것

- 외란 조건에서 옆 오차 RMS 는 Stanley 7.5 cm → LQI 1.1 cm → MPC 0.5 cm 이고, 최대는 13.7 → 7.7 → 2.4 cm 입니다. 차체 여유 최소도 Stanley 15.5 · LQI 17.5 · MPC 22.5 cm 로 MPC 만 계획 여유를 지킵니다.
- G2 궤적은 LQI 의 남은 오차 (곡률이 뒤집히는 곳) 를 줄입니다: 외란 최대 7.7 → 3.5 cm, 정상 4.5 → 0.6 cm. MPC 는 3 차에서도 이미 2.4 cm 라 차이가 없습니다.
- 도킹은 정상 조건에서 진입 방향 오차를 줄이지만 (Stanley 0.40 → 0.21, LQI 0.56 → 0.17 도), 외란 조건에서는 진입 방향 오차를 키웁니다 (LQI 1.0 → 3.7 도 (3 차) · 1.1 → 5.3 도 (G2)). 일정한 옆 미끄럼이 있으면 극좌표 법칙이 위치를 맞추느라 방향을 버리기 때문입니다. 진입 옆 오차는 외란을 추정하는 LQI · MPC 만으로 1 cm 안이어서, 이 장면에서는 도킹 없이 LQI 또는 MPC 를 쓰는 편이 낫습니다.
- Isaac 에서도 MPC 가 가장 정확합니다 (3 차 궤적): 옆 RMS / 최대 Stanley 7.4 / 15.1, LQI 2.8 / 7.8, MPC 0.8 / 3.6 cm, 진입 옆 · 방향 오차 MPC 0.2 cm · 0.28 도 (LQI 4.0 cm · 0.90 도). Isaac 의 Stanley 오차는 CPU 정상 조건 (0.9 cm) 보다 CPU 외란 조건 (7.5 cm) 에 가깝습니다. 모두 5 / 5 완주했습니다.
- Isaac 에서 도킹은 진입 옆 오차를 줄이지만 (Stanley 3.6 → 0.4, LQI 4.0 → 0.6 cm) 진입 방향 오차를 크게 키웁니다 (Stanley 1.7 → 7.9, LQI 0.9 → 5.2, MPC 0.28 → 4.9 도, G2 궤적에서는 15.2 · 8.6 · 7.1 도). 실제 차체 여유 최소도 27.5 → 22.5 cm 로 줄어듭니다. 팔레트에 포크를 넣으려면 방향이 중요하므로 도킹은 기본으로 쓰지 않습니다.
- G2 궤적은 Isaac 에서 LQI 최대를 7.8 → 6.4 cm 로 조금 줄이고, 나머지는 거의 같습니다. 5 번 모두 G2 궤적을 썼습니다 (3 차로 되돌린 것 없음).
- MPC 계산은 Isaac 파이썬에서 걸음당 평균 0.7 ms 입니다.

## 한계

- 계획은 출발할 때 한 번만 합니다. 움직이는 장애물 · 다시 계획은 없습니다.
- 자동문을 여는 제어기가 없어 문은 닫힌 장애물입니다. 가운데 벽 반대쪽으로는 가지 않습니다.
- `--insert` 는 포크를 끼우기만 하고 리프트는 0 에 둡니다.
- Isaac 에서 `--insert` 와 제어기 여럿을 함께 주면, 앞 제어기가 팔레트를 밀었을 경우 다음 제어기는 밀린 팔레트 앞에서 돕니다 (팔레트 자리는 다시 놓지 않음).
- Forklift B 는 포크 뿌리 위에 운전석 틀이 있어 1.36 m 팔레트를 포크 가운데까지 넣지 못합니다 (팔레트가 포크 끝 밖으로 0.37 m 나옴). 반입 라인의 팔레트 교체는 포크 가운데까지 넣으므로 `cab` 충돌 형상을 쓰지 않습니다.
- 장면 충돌체는 축 정렬 상자로 칠해서, 기울어진 물체는 실제보다 넓게 막힙니다.
- 기본 (3 차) 궤적은 원호 조각 사이의 곡률 계단을 속도를 낮춰 넘깁니다. `--smooth` (G2) 는 곡률을 잇지만 A* 노드 사이에서 조금 벗어나므로, 차체 여유가 모자라면 3 차로 되돌립니다.
- 외란 조건은 CPU 모델에만 있습니다. Isaac 에서는 물리 엔진의 바퀴 · 관절 동역학이 외란입니다.

## 확인

```bash
python3 -m pytest -q isaacsim/scene/forklift_nav/tests
```

## 출처 · 라이선스

모두 이 저장소에서 새로 쓴 코드입니다. Hybrid A* 는 Dolgov et al., "Path Planning for Autonomous Vehicles in Unknown Semi-structured Environments" (IJRR 2010) 의 방법을, Stanley 는 Hoffmann et al., "Autonomous Automobile Trajectory Tracking for Off-Road Driving" (ACC 2007) 을 따릅니다. LQI 는 표준 이산 LQR (적분 상태를 더한 꼴) 을 이 지게차의 기구학에 맞춰 새로 쓴 것입니다. MPC · 도킹 · G2 궤적의 출처는 [path_tracking README](../../forklift_b/path_tracking/README.md) 에 있습니다. 지게차 USD 는 NVIDIA Isaac Sim 5.1 에셋 `forklift_b.usd` 를 참조만 합니다.
