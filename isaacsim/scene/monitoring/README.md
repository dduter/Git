# monitoring

반입 라인을 브라우저로 보는 모니터입니다. 화면은 공정별 탭 세 개로 나뉩니다. 탭마다 드럼별로 **판단 근거(잰 값 · 기준 · 판정)와 그때 찍은 사진**을 보여 줍니다.

| 탭 | 공정 | 드럼마다 보이는 것 |
| --- | --- | --- |
| **분류** | 검사 카메라(Cam1, 입구 D455) · 이상 탐지 · 라벨 판독 · 게이트 | 장면별 이상 맵과 형상 · 색 배율, 찾은 라벨과 판독 결과로 다시 만든 라벨, 게이트 판정(직진 / 제염 / 우회)과 이유. 라벨 종류(중준위 / 저준위 / 판독 실패 · 대기)별 레인 |
| **적재** | 직진한 드럼: ARM #1 이 등급별 팔레트에 놓고, 찬 팔레트를 Forklift B 가 저장 구역으로 | 왜 이 팔레트인가(라벨 종류 → 등급 → Load A / B, 자리), 시험 들기 · 놓은 자리 · 높이 · 기울기와 기준, 놓은 뒤 팔레트 위 사진, 팔레트 교체 · 저장 칸. Load A · B 의 자리 현황 |
| **재포장** | 우회한 드럼: ARM #2 가 오버팩에 넣고 덮개를 덮고, ARM #3 가 볼트를 조임 | 왜 재포장인가(게이트 판정 이유 · 이상 맵), 받침 · 오버팩 · 덮개 받침 상단 카메라와 ARM #3 손목 카메라 사진과 그 추정값(테두리 원 맞춤, 기울기, 상한 테두리 → 공구 회전, 안벽과 틈, 허프 원 검출한 구멍 · 볼트 머리), 넣은 결과, 덮개 오차, 볼트별 토크 · 멈춘 이유 · 체결 판정 |

반입 라인(`conveyor_diverter/intake_line.sh`)을 돌리면 모니터가 함께 뜨고, 라인 코드가 투입 · 촬영 · 검사 결과 · 판정 · 나감과 실시간 D455 영상을 보냅니다. 팔레타이저나 재포장 셀이 있으면 적재 · 재포장 단계도 보냅니다 (아래 "반입 라인에서 보내는 자리"). 지난 실행은 다시보기(`--replay`)로 볼 수 있습니다 (분류 탭만). **적재 · 재포장 탭은 Isaac Sim 에서 아직 돌려 보지 않았습니다.**

ROS 2 는 쓰지 않습니다. 카메라 영상은 Isaac Sim 의 렌더 제품(replicator annotator)에서 직접 받습니다. 반입 라인이 이미 이 방식으로 D455 영상을 읽고 있습니다 (`intake_inspection/live_inspection.py` 의 `LiveCameras`).

## 구성

```
monitoring/
├── config/monitoring.yaml   포트(feed 47614, HTTP 47615), 실시간 영상 주기 · 폭, 남길 드럼 수, 라벨 그림 크기
├── feed.py                  설정 읽기, 시뮬레이터 -> 모니터 메시지 형식(JSON 한 줄 + JPEG), 영상 압축 (양쪽이 같이 씀)
├── sim_publisher.py         Isaac Sim 쪽 송신: 큐에 넣기만 하고 압축 · 전송 · 다시 연결은 별도 스레드 (omni import 없음).
│                            ROS 2 제어면 TopicPublisher 가 모니터 대신 ROS 2 토픽(/intake/sim/monitor)으로 냄
├── drum_board.py            모니터 상태: 이벤트 -> 드럼별 상태, 라벨 종류 레인, 적재 · 재포장 단계(stages) · 팔레트 자리(yard), 요약, 브라우저 구독(SSE)
├── label_render.py          라벨 다시 만들기(assets/drum_overpack_band/label_tex.py 의 compose_label), 영상 속 라벨 펴기
├── monitor_server.py        실행 진입점: feed(TCP) 받기 + HTTP · SSE 로 화면 내주기, --replay
├── live_replay.py           지난 실행 기록(artifacts/intake_inspection/live/)을 시뮬레이터처럼 다시 흘려 보내기
├── web/                     화면 (index.html, app.js, style.css). 탭: 분류 · 적재 · 재포장 (주소의 #classify · #pallet · #repack). 외부 CDN 없음
└── tests/                   메시지 · 라벨 · 상태 · 서버(송신 -> 화면) · 다시보기 · 반입 라인 송신 지점 테스트 (Isaac Sim 없이 실행)
```

```
Isaac Sim (반입 라인)                                     monitor_server.py (시스템 python3)              브라우저
  sim_publisher ──TCP 127.0.0.1:47614 (feed)──▶  DrumBoard ── HTTP 127.0.0.1:47615 + SSE ──▶  index.html
   찍은 영상(JPEG), 검사 서버의 판정 답,            그림을 메모리에 (최근 40 드럼)                이벤트마다 갱신
   게이트 경로, 실시간 D455 영상                     라벨 재구성, 이상 맵 파일 읽기
```

- 모니터는 시스템 `python3`(numpy, PIL, PyYAML)로 돕니다. Isaac Sim, 모델용 venv, ROS 2 는 필요 없습니다.
- 시뮬레이터 쪽은 모니터가 없으면 이벤트를 조용히 버리고 2 초마다 다시 연결해 봅니다. 그래서 라인 동작에는 영향이 없습니다. 실시간 영상은 모니터가 연결돼 있을 때만 찍습니다 (`want_live`).
- 이상 맵(`<장면>_map.jpg`)과 판독 표시 그림(`<샷>_read.jpg`)은 검사 서버가 영상 옆에 저장한 파일을 모니터가 읽습니다. 모니터는 `scene/artifacts/` 아래의 그림 파일만 읽습니다.
- 적재 · 재포장 단계는 `conveyor_diverter/monitor_taps.py` 가 실행부의 기록(팔레타이저 · 지게차 · 오버팩 셀 · 덮개 셀의 `records`, 재포장 상단 카메라의 추정 기록)을 프레임마다 읽어 보냅니다. 읽기만 하고 제어에는 끼지 않습니다.

## 실행

```bash
# 반입 라인과 함께: 검사 서버 + 모니터(브라우저를 엶) + Isaac Sim 을 한 번에 띄움
bash isaacsim/scene/conveyor_diverter/intake_line.sh            # --no-monitor 로 끄고, --monitor-port N, --no-browser

# 모니터만 따로 띄워 시뮬레이터 연결을 기다림 (intake_line.sh 는 이미 떠 있는 모니터를 그대로 씀)
python3 isaacsim/scene/monitoring/monitor_server.py
# -> 브라우저에서 http://127.0.0.1:47615

# 지난 실행 기록 다시보기 (Isaac Sim 없이 화면 확인)
python3 isaacsim/scene/monitoring/monitor_server.py --replay [폴더] [--loop] [--drum-sec 2]

# 시뮬레이터 흉내: 떠 있는 모니터의 feed 포트로 기록을 보냄 (송신 -> TCP -> 화면 전체 경로 확인)
python3 isaacsim/scene/monitoring/live_replay.py --via-feed
```

| 옵션 (`monitor_server.py`) | 내용 |
| --- | --- |
| `--host`, `--port` | 화면 주소 · 포트 (기본 127.0.0.1:47615). 다른 PC 에서 보려면 `--host 0.0.0.0` (드럼 영상이 보이므로 믿을 수 있는 망에서만) |
| `--feed-port` | 시뮬레이터가 연결할 포트 (기본 47614) |
| `--replay [폴더]` | 시뮬레이터 대신 기록 다시보기 (기본 `scene/artifacts/intake_inspection/live/`) |
| `--open` | 브라우저를 엽니다 |
| `--verbose` | 받은 메시지와 HTTP 요청을 모두 찍습니다 |

포트는 환경 변수 `INTAKE_MONITOR_FEED_PORT`, `INTAKE_MONITOR_HTTP_PORT` 로도 바꿀 수 있습니다. 시뮬레이터 쪽 송신은 `INTAKE_MONITOR=off` 나 `monitoring.yaml` 의 `feed.enabled: false` 로 끕니다.

### ROS 2 제어 (`--control ros`): ROS 2 로만 붙음

`intake_line.sh --control ros` (`local` 이 아닌 값 모두, `intake_all.launch.py` 포함)면 Isaac Sim 은 모니터에 붙지 않습니다. **모니터는 ROS 2 쪽 웹 브리지 launch 가 띄웁니다** (`nuclear_intake_monitor_bridge` 의 `monitor_bridge.launch.py`, `monitor_web:=false` 면 따로).

```
Isaac Sim ── /intake/sim/monitor (std_msgs/String JSON, 영상은 base64 JPEG) ──> monitor_bridge 노드 ── feed (TCP 47614) ──> monitor_server.py
                         카메라 노드 · conveyor 노드 · cam2 노드의 검사 결과 ──┘    (ros2_ws/src/nuclear_intake_monitor_bridge)        (브리지 launch 가 띄움)
```

```bash
python3 isaacsim/scene/monitoring/monitor_server.py                       # 셸 1: 모니터 (http://127.0.0.1:47615)
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros        # 셸 2: Isaac Sim (모니터를 띄우지 않음)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py             # 셸 3: 노드 + monitor_bridge
```

- Isaac Sim 은 같은 이벤트를 `sim_publisher.TopicPublisher` 로 `ros_control.SimControlLink.publish_monitor` 에 넘깁니다 (`<namespace>/monitor`, reliable 100). 영상이 있는 이벤트(`capture` · `live` · `photo`)는 JPEG 를 base64 로 `jpeg` 칸에 넣습니다.
- 토픽을 받는 쪽(브리지)이 있으면 '연결됨'으로 보고 `run` 을 다시 내며, 실시간 영상은 그때만 찍습니다. 브리지는 마지막 `run` 을 모니터에 붙을 때마다 먼저 보냅니다.
- ROS 2 제어 연결을 열지 못해 Isaac Sim 안의 제어로 돌면 예전처럼 모니터에 직접 붙어 봅니다 (모니터를 따로 띄워 두었으면 그대로 보임).
- 브리지 노드의 설정 · 토픽은 `ros2_ws/src/nuclear_intake_monitor_bridge/README.md` 에 있습니다.

`intake_line.sh` 가 모니터를 띄우는 방식 (`--control local`): 시스템 `python3` 로 띄우고(numpy · PIL · PyYAML 이 없으면 Isaac Sim 의 파이썬, `INTAKE_MONITOR_PYTHON` 으로 지정 가능), 준비되면 창 모드에서 브라우저를 엽니다. Isaac Sim 에는 `INTAKE_MONITOR=on`, `INTAKE_MONITOR_FEED_PORT` 를 넘기고(`--no-monitor` 면 `INTAKE_MONITOR=off`), Isaac Sim 이 끝나면 모니터도 끕니다. 기록은 `scene/artifacts/conveyor_diverter/monitor_server.log` 입니다. 라인을 끝낸 뒤 결과를 다시 보려면 `--replay` 를 씁니다.

## 화면

| 영역 | 내용 |
| --- | --- |
| 요약 | 검사한 드럼, 중준위 / 저준위 / 판독 실패 · 대기, 외형 이상(겉면 오염), 직진 / 제염 / 우회. 실행 전체를 셉니다 |
| 실시간 D455 | 게이트 · 입구 카메라의 최근 영상 (시뮬레이터가 보낼 때만 보임) |
| 지금 보는 드럼 | 가장 최근에 찍힌 드럼을 따라갑니다. 레인의 카드를 누르면 그 드럼에 고정되고, "최신 드럼 따라가기"로 풀립니다 |
| · 파손 상태 | 장면마다 이상 맵 (또는 "카메라 원본"), 형상(깊이) 배율과 색 영상 배율 (형상 이상 = 파손, 형상 정상 · 색만 이상 = 겉면 오염), 막대는 파손을 정하는 형상 배율 (0 ~ 2×, 세로 선이 임계값 1×; 형상 채널이 없으면 색 영상 배율) |
| · 라벨 | 카메라에서 찾은 라벨을 정면으로 편 그림과, 판독한 종류 · 일련번호로 다시 만든 라벨. 판독이 맞으면 바코드 · 숫자가 같아 보입니다 |
| · 게이트 판정 | 경로, 이유, 선량, 나간 곳 |
| 라벨 종류별 레인 | 판독한 종류로 나눈 드럼 카드 (다시 만든 라벨 + 가장 높은 이상 맵) |
| 표로 보기 | 같은 내용을 표로 (적재 · 재포장 상태 열 포함) |

적재 · 재포장 탭:

| 영역 | 내용 |
| --- | --- |
| 요약 | 적재: 직진, 팔레트에 올림(Load A · B), ARM #1 작업 중, 잡지 못함 · 놓지 못함, 팔레트 교체, 저장 구역 보관. 재포장: 우회, 받침에 도착, 오버팩에 넣음(대역), 볼트 체결 완료, 체결 문제 |
| 팔레트 자리 (적재) | Load A · B 팔레트의 자리 0 ~ 3 에 놓인 드럼(누르면 그 드럼), 교체 횟수, 저장 구역에 둔 팔레트. 자리 번호는 ARM #1 이 채우는 순서 |
| 지금 보는 드럼 | 그 공정에서 가장 최근에 소식이 온 드럼을 따라갑니다. 목록의 카드를 누르면 고정되고 "최신 드럼 따라가기"로 풀립니다. "분류 탭에서 보기"로 같은 드럼의 검사 화면으로 갑니다 (분류 탭의 게이트 판정에서는 "적재 · 재포장 단계 보기") |
| · 왜 이 공정인가 | 적재: 게이트 판정 이유, 찾은 라벨 · 다시 만든 라벨 (등급을 정한 근거). 재포장: 게이트 판정 이유, 파손을 정한 배율이 큰 장면의 이상 맵 |
| · 단계별 판단 근거 | 단계마다 번호 · 이름 · 통과 여부, 무엇을 했는지, 판단 근거 표(잰 값 · 기준 · 판정: ✓ 기준 안 / ✕ 기준 밖 / 참고), 그 단계에서 찍은 사진(누르면 원본). 아직 오지 않은 단계는 "아직" |
| 목록 | 그 공정으로 간 드럼 (게이트 경로가 직진 / 우회이거나 단계 소식이 온 드럼), 사진 · 상태 |

단계 (`conveyor_diverter/monitor_taps.py` 가 보냄, 기준 값은 각 설정 파일에서 읽음):

| 공정 | 단계 | 판단 근거 | 사진 |
| --- | --- | --- | --- |
| 적재 | grade | 라벨 판독 종류 -> 등급 (저준위 A, 중준위 B, 못 읽으면 투입 정보의 등급), 자리, 집는 자리(Cam2 / 시뮬레이터 자세), 무게, 시도 | – |
| | palletize | 시험 들기 ≥ `min_lift_m`, 놓은 자리 오차 ≤ `place_tolerance_m`, 높이 오차 ± 30 mm, 기울기 < 3 도 (`config/diverter.yaml` 의 palletizer) | 팔레트 위 카메라 (놓은 뒤) |
| | exchange | Forklift B 가 들었음 / 저장 구역 칸, 함께 나간 드럼 (대역 교체면 반출) | – |
| 재포장 | stand | 테두리 둘레 비율, 원 맞춤 반지름 · 잔차, 윗면 기울기, 상한 테두리 -> 공구 회전, 키 줄어듦 -> 낮춰 잡음, 발자국 -> 안벽과 틈 ≥ `min_margin_m`, 넣는 자리 옮김, 놓는 방법 | 받침 위 상단 카메라 |
| | overpack | 입구 둘레 · 반지름 · 잔차, 암나사 구멍 개수(허프 원 검출) · 방위 | 적재 지점 위 상단 카메라 |
| | pack | 집은 자리 · 오버팩 자리의 출처와 추정 오차, 시험 들기, 넣은 중심 오차 ≤ 오버팩 안쪽 반지름 (정밀 허용치 `place_tolerance_m`), 바닥 높이, 기울기 (`config/repack.yaml`) | – |
| | lid_view | 맨 위 덮개의 볼트 머리 개수 · 방위 | 덮개 받침 위 상단 카메라 |
| | lid_turn | 구멍 방위 · 볼트 방위 (카메라 / 시뮬레이터 자세), 손목을 돌릴 각, 짝지은 볼트 · 남는 차이 | – |
| | lid | 덮은 쪽(ARM #2 / 대역), 덮개 중심 · 높이 ≤ `lid_seat_tolerance_m`, 볼트 중심 · 높이 ≤ 3 mm (`config/seal.yaml`) | – |
| | bolt_view | 찾은 볼트 머리 ≥ `min_found` 개(허프 원 검출), 맞춘 자리 차이, 돌아 있는 각 | ARM #3 손목 카메라 |
| | bolts | 체결된 볼트 8/8, 조인 좌표의 출처, 볼트별 멈춘 이유(토크 감지 / 깊이 도달 / 회전 수 도달 / 시간 초과) · 토크 · 시간 · 머리 높이 오차 ≤ `seated_within_m` · 체결력 · 다시 조임 | – |

- 오버팩 쪽 단계 · 사진(overpack, lid_view, lid_turn, bolt_view)은 오버팩 번호로 생기므로, 드럼을 넣어 번호가 이어지면 그 드럼에 붙습니다.
- "추정 오차 (확인용)" 은 시뮬레이터 자세와 견준 값으로 제어에는 쓰지 않습니다.
- 팔레트 위 카메라(`conveyor_diverter/pallet_camera.py`)는 모니터에 보낼 사진만 찍습니다. Load A · B 팔레트 중심 위 3.1 m (팔레트 윗면 기준)에서 아래를 보는 컬러 카메라 두 대(`/World/IntakeMonitor/PalletCam_A · _B`, 800 x 600, 24 mm)를 세션 레이어에 두고 드럼을 놓은 뒤에만 한 장 렌더합니다 (재생용 USD 에 저장되지 않음, Cam2 픽업 확인과 같은 방식). 모니터가 꺼져 있으면 만들지 않습니다.
- 화면에서 내리는 드럼(`board.keep_drums`)은 가장 오래 소식이 없던 드럼부터입니다. 아직 적재 · 재포장 중인 드럼은 소식이 계속 와서 남습니다. 내린 드럼의 단계 소식은 요약 숫자만 고칩니다.

- 라벨을 여러 장 읽었으면 게이트 판정과 같은 규칙(`intake_inspection.inspection.best_label`)으로 하나를 고릅니다. PASS > 번호는 읽었지만 어긋남 > 다시 찍기 순입니다.
- 색은 라벨 종류(중준위 파랑, 저준위 주황)에만 씁니다. 판정(PASS, 이상, 경로)은 상태색에 항상 아이콘(✓ ✕ ⚠ !)과 글자를 함께 붙입니다. 밝은 / 어두운 화면은 OS 설정을 따르고 "화면 밝기" 버튼으로 바꿉니다.
- 이상 맵은 검사 서버(`intake_inspection/inspection_server.py`)가 그린 그림을 그대로 보여 줍니다 (JET 색, 붉을수록 정상 드럼 기준과 많이 다름).
- "시뮬레이션 정답"은 드럼을 뽑을 때 정한 값입니다 (모델은 모름). `monitoring.yaml` 의 `board.show_truth` 로 끕니다.

## 메시지 (시뮬레이터 -> 모니터)

JSON 한 줄 + (있으면) 바로 뒤에 JPEG 바이트입니다. `"blob"` 에 바이트 수를 적습니다 (`feed.py`).

| type | 보내는 때 | 내용 |
| --- | --- | --- |
| `run` | 재생 시작 | `run_id`(바뀌면 화면을 비움), `seed`, `interval_sec`, `views` · `label_shots`(이름, 카메라, 위치), `models` |
| `spawn` | 드럼 투입 | `drum`, `truth`(label, serial, damage, contaminated, dose_measured_msvh) |
| `capture` + JPEG | 촬영 위치를 지남 | `drum`, `shot`, `kind`(damage / label), `camera`, `src_w` · `src_h`(원본 크기) |
| `damage` | 검사 서버 · ROS 2 카메라 노드의 외형 답 | `view`, `scores`, `thresholds`, `flags`, `shape`, `ms`, `map`(이상 맵 파일 경로, 검사 서버) 또는 이미지(이상 맵 JPEG, ROS 2 카메라 노드) |
| `label` | 검사 서버 · ROS 2 카메라 노드의 라벨 답 | `shot`, `found`, `status`, `kind`, `serial`, `note`, `quad`(라벨 네 모서리, 원본 좌표), `read`(판독 표시 그림 경로, 검사 서버) 또는 이미지(판독 표시 JPEG, ROS 2 카메라 노드) |
| `verdict` | 게이트 판정 | `route`, `reasons`, `damaged`, `contaminated`, `dose_measured_msvh`, `dose_limit_msvh` |
| `exit` | 라인을 나감 | `exit_route`, `lost`, `ok` |
| `live` + JPEG | 실시간 영상 (`live.hz`) | `camera`, `sim_time`. `live.width` 폭으로 줄여 보냄 |
| `step` | 적재 · 재포장 단계 하나 (`monitor_taps.py`) | `stage`(pallet / repack), `step`, `ok`(True / False / None = 진행 · 참고), `title`, `summary`, `checks`([{name, value, limit, ok, note}]), `data`, `t`, `stage_status`(이 단계로 정한 드럼 상태), `yard`(팔레트 자리: occupancy, exchanges, storage) |
| `photo` + JPEG | 그 단계의 사진 | `stage`, `name`, `step`(붙일 단계), `caption`, `camera`, `t` |

## 반입 라인에서 보내는 자리

반입 라인 코드가 아래 자리에서 `sim_publisher` 를 부릅니다. 모두 큐에 넣기만 하므로 시뮬레이션 루프를 막지 않고, 모니터 쪽 오류는 라인 동작을 멈추지 않습니다 (런타임의 `errors` 에만 남음).

| 파일 | 자리 | 보내는 것 |
| --- | --- | --- |
| `conveyor_diverter/line_runtime.py` | 런타임을 만들 때 (`_open_monitor`) | `run`: seed, 투입 간격, 검사 연동 방식, 외형 장면 · 라벨 샷(이름, 카메라, 위치), 모델, 선량 한도 |
| | `_spawn` | `spawn`: 정답(라벨 종류, 일련번호, 파손, 오염, 계측 선량) |
| | `_report_measurements` (게이트 판정을 알릴 때) | `verdict`: 경로, 이유, 외형 · 오염 판정, 선량. 모델 판정이면 `source="model"`, 모델 없이 드럼에 정해 둔 값이면 `"preset"` |
| | `_finish` | `exit`: 나간 곳, 넘어짐 · 벗어남, 요청과 같은 쪽으로 나갔는지 |
| | `update` (프레임마다, `_send_live`) | `live`: 모니터가 연결돼 있을 때만 `live.hz` 마다 D455 컬러 영상. 렌더 제품은 `LiveInspection.cameras` 의 것을 같이 씀 |
| | `close` | 남은 이벤트를 1 초까지 보내고 닫음. `summary()["monitor"]` 에 보낸 수 · 버린 수 |
| `intake_inspection/live_inspection.py` | `_capture` 의 저장 스레드 일(`work`), 잡음을 넣은 뒤 · 서버 요청 전 | `capture`: 모델에 보낸 그 영상 (`attach_monitor` 로 붙임) |
| `intake_inspection/inspection_client.py` | 답을 받는 스레드 (`on_reply`) | 요청과 답을 `sim_publisher.inspection_reply` 로 넘김 -> `damage`(이상 맵 `<장면>_map.jpg`) · `label`(판독 표시 그림 `<샷>_read.jpg`) |
| `intake_inspection/inspection_server.py` | `label()` 의 답 | `quad`(라벨 네 모서리), `box` 를 함께 돌려줌 -> 모니터가 라벨을 정면으로 펴서 보여 줌 |
| `conveyor_diverter/line_runtime.py` | `_open_monitor` 끝, `update` (재포장 셀 다음), `close` | 팔레타이저나 재포장 셀이 있으면 `monitor_taps.StageTaps` 를 만들고 프레임마다 `update`, 닫을 때 팔레트 위 카메라를 지움. `summary()["monitor"]["stage_taps"]` 에 보낸 수 · 오류 |
| `conveyor_diverter/monitor_taps.py` | 프레임마다 | `step` · `photo`: 팔레타이저(`job`, `records`), Forklift B(`records`), 대역 교체(`book.exchanges`), 오버팩 셀(`units`, `records`), 덮개 셀(`records`, `seal.turn`), 상단 · 손목 카메라 추정 기록 |
| `conveyor_diverter/repack_camera_usd.py` | `RepackCamera._log` (찍어 추정할 때마다) | `on_shot(기록, RGB)` 을 부름 -> monitor_taps 가 받아 둠 |

- `--no-models` 로 돌리면 `LiveInspection` 이 없어 촬영 영상 · 이상 맵 · 라벨 · 실시간 영상이 없습니다. 투입, 게이트 판정(드럼에 정해 둔 값), 나감만 보이고, 라벨을 읽지 않으므로 드럼은 "판독 실패 · 대기" 레인에 놓입니다. 실시간 영상을 보려고 렌더 제품을 따로 만들면 렌더링 부담이 늘어납니다 (D455 두 대: 약 60 -> 48 프레임/초, `conveyor_diverter/README.md`).
- `--calibrate` 의 영상 모으기(`collect`)에서도 모니터가 떠 있으면 찍은 영상을 보냅니다 (`intake_line.sh` 는 이때 모니터를 띄우지 않음).
- **Isaac Sim 에서는 아직 돌려 보지 않았습니다.** USD · 물리(`pxr`, `omni.physx`, 광전 센서)를 가짜로 바꾸고 런타임의 투입 -> 촬영 -> 검사 서버(가짜) -> 판정 -> 나감을 실제 코드로 돌려 모니터에 모두 도착하는지만 확인했습니다. 실시간 영상이 프레임 수에 주는 영향도 아직 재지 않았습니다.

## 다시보기에서 보이지 않는 것

기록(`results.jsonl`, 드럼 폴더)에는 아래가 남지 않아 다시보기에서는 빠집니다.

- 모델 점수의 원래 값: 임계값 대비 배율만 남아 있어 임계값을 1 로 둡니다.
- 라벨 위치(`quad`): "정면으로 편 라벨" 대신 판독 표시 그림을 보여 줍니다.
- 가장 잘 읽힌 샷이 아닌 다른 라벨 샷의 결과, 선량, 경로를 정한 이유, 실시간 영상.
- 끝까지 가지 않은 드럼(기록 중에 멈춘 실행)은 찍은 영상만 보입니다.

찍는 위치 설정(`inspection.yaml` 의 `label.capture_upstream_from_gate_m` 등)이 기록 뒤에 바뀌어도, 다시보기는 기록에 있는 파일 이름(`label_060.png` 등)을 기준으로 삼습니다.

## 테스트

```bash
python3 -m pytest -q isaacsim/scene/monitoring/tests
python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests/test_monitor_taps.py
```

적재 · 재포장 단계 · 사진 · 팔레트 자리가 드럼에 모이는지, 아직 단계 중인 드럼이 화면에 남는지(`test_monitor_board.py`), 실행부 기록 -> 단계 · 판단 근거 · 사진, 오버팩 번호로 생긴 사진이 드럼이 정해진 뒤에 붙는지(`conveyor_diverter/tests/test_monitor_taps.py`, 가짜 실행부), 메시지 주고받기(끊김 · 잘못된 메시지 포함), 라벨 재구성이 드럼 라벨 생성기와 같은 그림인지, 비스듬히 찍힌 라벨을 펴면 원래 라벨과 맞는지, 이벤트 -> 레인 · 요약 · 오래된 드럼 내리기 · 실행 바뀜, `scene/artifacts/` 밖의 파일을 읽지 않는지, 송신 -> TCP -> HTTP · SSE 전체, 모니터가 없을 때 송신이 막히지 않는지, 다시보기를 검사합니다. `test_monitor_hooks.py` 는 실제 `LiveInspection` · `InspectionClient` 를 가짜 검사 서버 · 가짜 D455 영상으로 돌려 촬영 영상, 이상 맵, 라벨(정면으로 편 그림 · 다시 만든 그림)이 모니터에 도착하는지, `on_reply` 오류가 답 받기를 멈추지 않는지 검사합니다.

## 출처 · 라이선스

팀에서 만든 코드이며 저장소와 같습니다. 외부 라이브러리 · CDN 은 쓰지 않습니다. 라벨 그림은 `assets/drum_overpack_band/label_tex.py` 와 그 텍스처(`assets/drum_overpack_band/textures/label_*.png`)로 만듭니다.


## ROS 웹 서버와 LAN 접속

`--control ros`에서는 ROS launch를 실행하는 PC가 웹 서버입니다. 기본으로 HTTP를 `0.0.0.0`에 바인딩하므로 같은 LAN의 시뮬레이션 PC와 다른 PC에서 다음 주소로 접속합니다.

- 검사 모니터: `http://<ROS_PC_IP>:47615`
- 관제 대시보드: `http://<ROS_PC_IP>:8090`

`0.0.0.0`은 서버 바인딩 주소입니다. 브라우저에는 ROS PC의 실제 LAN IP를 입력합니다. 검사 모니터 feed(47614)는 ROS PC 내부의 `127.0.0.1` 연결을 사용합니다. 방화벽이 켜져 있으면 ROS PC에서 LAN의 TCP 47615·8090 접속을 허용합니다.

```bash
# ROS PC: 웹 서버와 ROS 노드 (Isaac Sim은 별도 PC에서 --control ros)
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false
# 이 PC 안에서만 보려면
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py monitor_web_host:=127.0.0.1 manager_dashboard_host:=127.0.0.1
```

`intake_all.launch.py`도 같은 주소 옵션을 받습니다. 매니저 단독 실행(`manager.launch.py`)의 주소 옵션은 `dashboard_host`입니다. 기존 웹 서버가 실행 중이면 새 바인딩이 적용되도록 해당 ROS launch를 종료하고 다시 실행합니다. `--control ros` 실행만으로 다른 PC의 ROS launch가 시작되지는 않습니다.


## 통합 관제 화면

ROS 관제 주소 `http://<ROS_PC_IP>:8090`에서 시설 지도·검사 영상·분류·적재·재포장을 봅니다. 상단 탭은 같은 주소의 `/inspection/` 경로를 사용하며 검사 서버의 이미지와 SSE를 관제 서버가 전달합니다. ROS launch의 `monitor_bridge`와 `monitor_web`은 켜 둡니다. 기존 47615 주소도 호환됩니다. 내부 모니터 HTTP 포트를 변경하면 매니저와 모니터 launch 모두 같은 `INTAKE_MONITOR_HTTP_PORT` 환경 변수를 사용합니다.

시설 지도는 현재 `facility_zones.yaml`의 벽·문·컨베이어·핫셀·안전 펜스·팔레트·저장 칸·로봇팔·카메라 좌표를 표시합니다. 2 m 격자와 지도 확대/축소 버튼을 제공합니다. 정적 저장 팔레트 표시는 설정 배치 기준이며 실시간 재고는 별도 저장 현황에서 확인합니다.

카메라 칸의 기본값은 게이트 검사 영상이며 입구·순찰 연속 영상·순찰 최근 스냅샷을 선택할 수 있습니다. 반입 실행은 순찰 연속 카메라를 성능 때문에 끄므로 해당 토픽을 기다리는 옛 화면에서는 영상이 나오지 않았습니다. 순찰 스냅샷은 촬영 버튼으로 요청합니다. 별도 PC에서도 표시되도록 시뮬레이터는 PNG 바이트(`png_base64`)를 `/patrol/sim/cam/captures`에 포함하고 매니저는 자기 `logs/snapshots/`에 저장합니다. 파일 경로만 보내는 예전 시뮬레이터는 PC 사이에서 스냅샷을 공유하지 못합니다.

검사 영상이 없으면 `/inspection/healthz`, `/inspection/api/state`의 `feed`, `live`, 드럼별 `views`를 확인합니다. 연결 대기 페이지는 5초마다 재시도합니다. JPEG가 정상 응답해도 검사 결과·이상 맵이 없다면 카메라 노드의 판정 토픽과 웹 브리지 연결을 따로 확인합니다.
