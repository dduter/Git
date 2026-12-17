# nuclear_intake_monitor_bridge

반입 라인을 ROS 2 제어로 돌릴 때 검사 모니터(`isaacsim/scene/monitoring`, 웹 화면)에 붙는 유일한 쪽입니다.

- Isaac Sim 만으로 돌리면 (`--control local`) Isaac Sim 이 모니터에 직접 붙어 보냅니다 (`monitoring/sim_publisher.MonitorPublisher`). `intake_line.sh` 가 모니터도 띄웁니다.
- ROS 2 제어 (`intake_v*.sh --control ros` 등 `local` 이 아닌 값)에서는 **Isaac Sim 이 모니터에 붙지 않고 ROS 2 토픽으로만 냅니다**.
  - Isaac Sim 은 모니터 이벤트(투입 · 촬영 · 판정 · 나감 · 실시간 영상 · 적재 · 재포장 단계)를 `/intake/sim/monitor` 토픽으로 냅니다 (`monitoring/sim_publisher.TopicPublisher`).
  - `INTAKE_CONTROL` 에 `cams` 가 있으면 Isaac Sim 은 영상을 찍어 저장만 하고 (relay), 검사 서버의 답은 `ros2_ws/src/nuclear_intake` 의 카메라 노드가 받습니다. 이상 탐지 결과(AnomalyDINO 색 · 형상 배율, 이상 맵)와 OpenCV 라벨 판독 결과, 게이트 판정은 그 노드들의 토픽에서 이 노드가 만듭니다.
- **이 토픽들은 모두 중앙 `nuclear_manager` 를 거쳐 옵니다.** manager (`intake_link.py`) 가 받은 메시지를 그대로
  `/manager/monitor/{sim, layout, <카메라>/inspection_reply, gate_verdict, cam2/verdict}` 로 넘기고, 이 노드는 그것을 받습니다
  (파라미터 `source_prefix`, 기본 `/manager/monitor`. 비우면 원래 토픽에서 바로 받음: manager 없이 시험할 때).
- 노드 `monitor_bridge` 가 이 토픽들을 받아 모니터가 쓰는 형식(`monitoring/feed.py`: JSON 한 줄 + 영상)으로 모니터의 feed (TCP `127.0.0.1:47614`)에 보냅니다.
- **모니터(`monitor_server.py`, 웹 화면)는 이 패키지의 launch 가 함께 띄웁니다** (`monitor_web:=true` 기본, 이 셸의 python3 · numpy · PIL · PyYAML). ROS 2 제어에서는 `intake_line.sh` 가 띄우지 않습니다.
  - 포트는 모니터 설정 (`monitoring/config/monitoring.yaml`, `INTAKE_MONITOR_HTTP_PORT` · `INTAKE_MONITOR_FEED_PORT`) 을 따르고, 이미 떠 있는 모니터가 있으면 그것을 씁니다.

```
Isaac Sim ── /intake/sim/monitor (run · spawn · capture · exit · live · 적재 · 재포장 단계, 영상은 base64 JPEG) ──────────┐
   │                                                                                                                      │
   └─ (relay) /intake/sim/captures (영상 경로) ──> camera 노드 cam1 · entrance ──> 검사 서버 (이상 맵 · 판독 표시 그림 저장) │
                                                     │ /intake/<카메라>/inspection_reply (요청 + 답)                       v
                              conveyor 노드 ─────────┤ /intake/conveyor/gate_verdict (게이트 판정)               monitor_bridge ──> 검사 모니터 feed
                              cam2 노드 ─────────────┤ /intake/cam2/verdict (Cam2 픽업 확인)                       ^      (monitor_server.py, 따로 띄움)
                                                     └──> nuclear_manager ── /manager/monitor/* (그대로) ─────────────┘
```
(왼쪽 토픽은 모두 `nuclear_manager` 가 받아 `/manager/monitor/*` 로 넘기고, 브리지는 그것만 받습니다.)

## 구성

```
nuclear_intake_monitor_bridge/
├── nuclear_intake_monitor_bridge/
│   ├── bridge_node.py           monitor_bridge 노드 (토픽 받기, 판정 다시 보내기, ~/status)
│   └── logic/                   rclpy 없이 쓰는 부분 (테스트 대상)
│       ├── events.py            토픽 값 -> 모니터 이벤트 (damage · label · verdict · step)
│       ├── wire.py              모니터 feed 형식 (monitoring/feed.py 의 encode · read 와 같음)
│       ├── topics.py            받을 토픽 (source_prefix: nuclear_manager 가 넘긴 것 또는 원래 토픽)
│       └── sender.py            보내는 스레드: 막히지 않는 큐, 오래된 것부터 버림, 다시 연결 (간격을 두 배씩)
├── config/monitor_bridge.yaml   노드 파라미터 (모니터 주소는 monitoring.yaml 과 같은 값)
├── launch/monitor_bridge.launch.py
└── test/test_monitor_bridge.py
```

같은 규칙이 두 벌 있습니다. `ros2_ws/src/` 는 `isaacsim/` 를 import 하지 않으므로 모니터 쪽 코드를 옮겨 둡니다. 한쪽을 바꾸면 다른 쪽도 고칩니다.

| 이 패키지 | Isaac Sim 쪽 원본 |
| --- | --- |
| `logic/wire.py` | `isaacsim/scene/monitoring/feed.py` 의 `TYPES` · `encode` · `read` |
| `logic/events.py` 의 `sim_event` (`SIM_IMAGE_KEY` "jpeg") | `monitoring/sim_publisher.py` 의 `TopicPublisher._deliver` |
| `logic/events.py` 의 `reply_event` | `monitoring/sim_publisher.py` 의 `damage` · `label` (`_LABEL_KEYS`) |
| `logic/events.py` 의 `verdict_event` | `conveyor_diverter/line_runtime.py` 의 `_report_measurements` 가 보내는 `verdict` |
| `logic/sender.py` | `monitoring/sim_publisher.py` 의 `MonitorPublisher` (보내는 스레드) |
| `config/monitor_bridge.yaml` 의 `host` · `port` · `reconnect_s` | `monitoring/config/monitoring.yaml` 의 `feed` |

## 실행

```bash
# 빌드 (ros2_ws 에서: cd ros2_ws)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select drum_vision nuclear_interfaces nuclear_intake nuclear_intake_monitor_bridge nuclear_bolt_fastening
source install/setup.bash

# 한 번에: nuclear_manager + 반입 라인 노드 전부 + monitor_bridge + 검사 모니터 화면 (http://127.0.0.1:47615)
ros2 launch nuclear_manager bringup.launch.py                              # Isaac Sim 은 따로 (sim:=true 면 함께)
ros2 launch nuclear_intake intake_all.launch.py                            # Isaac Sim 까지
ros2 launch nuclear_intake intake_all.launch.py monitor_bridge:=false      # 브리지 · 화면 없이 (모니터에 아무것도 가지 않음)
ros2 launch nuclear_intake intake_all.launch.py monitor_web:=false         # 브리지만 (화면은 따로: python3 isaacsim/scene/monitoring/monitor_server.py)

# 따로
bash isaacsim/scene/conveyor_diverter/intake_line.sh --control ros                        # 셸 1: Isaac Sim (모니터는 띄우지 않음)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake intake.launch.py                             # 셸 2: 노드 (monitor_bridge · 화면도 함께 뜸)
ROS_DOMAIN_ID=129 ros2 launch nuclear_intake_monitor_bridge monitor_bridge.launch.py      # 브리지 + 화면만
```

- 검사 모니터(`monitor_server.py`)는 노드가 아니라 이 패키지의 launch 가 프로세스로 띄웁니다. `intake_line.sh` 는 ROS 2 제어일 때 띄우지 않습니다.
- 어느 쪽을 먼저 띄워도 됩니다.
  - 모니터가 없으면 `reconnect_s` 부터 두 배씩 `max_backoff_s` 까지 늘려 가며 다시 붙어 보고, 그동안 보낼 것은 `queue` 개까지 쌓아 둡니다 (넘치면 오래된 것부터 버림. 실시간 영상은 쌓지 않음). 콜백은 막히지 않습니다.
  - 마지막으로 받은 `run` (실행 정보)은 모니터에 붙을 때마다 먼저 보냅니다. 재생 중에 모니터를 띄우거나 다시 띄워도 화면이 그 실행으로 맞춰집니다 (그 전의 드럼은 쌓아 둔 만큼만 보임).
  - Isaac Sim 은 `/intake/sim/monitor` 를 받는 쪽(이 노드)이 생기면 `run` 을 다시 내고, 받는 쪽이 있을 때만 실시간 영상을 찍습니다.
- 모니터 포트를 바꿨으면 (`INTAKE_MONITOR_FEED_PORT`) 노드를 띄우는 셸에도 같은 환경 변수를 둡니다. 설정 파일의 `port` 보다 먼저 씁니다 (모니터와 같은 규칙). `INTAKE_MONITOR=off` 면 보내지 않습니다.

```bash
export ROS_DOMAIN_ID=129
ros2 topic echo /intake/monitor_bridge/status          # 넘긴 수 (Isaac Sim 이벤트 종류별 · damage · label · verdict · step), 모니터 연결, 보낸 · 버린 · 쌓인 수
ros2 topic echo /intake/sim/monitor --field data --truncate-length 300     # Isaac Sim 의 모니터 이벤트 (영상 칸이 길어 자름)
ros2 topic echo /intake/cam1/inspection_reply          # 카메라 노드가 낸 검사 서버의 답
ros2 topic echo /intake/conveyor/gate_verdict          # conveyor 노드의 게이트 판정
```

## 토픽 · 파라미터

| 이름 | 형식 | 방향 | 내용 |
| --- | --- | --- | --- |
| `/intake/sim/monitor` | `std_msgs/String` JSON, reliable 100 | Isaac Sim → nuclear_manager → 브리지 (`/manager/monitor/sim`) | 모니터 이벤트 그대로 (`monitoring/README.md` 의 "메시지": `run`, `spawn`, `capture`, `verdict`, `exit`, `live`, `step`, `photo`, Isaac Sim 이 검사할 때는 `damage` · `label` 도). 영상이 있는 이벤트는 JPEG 를 base64 로 `jpeg` 칸에 |
| `/intake/{cam1,entrance}/inspection_reply` | `std_msgs/String` JSON | 카메라 노드 → nuclear_manager → 브리지 (`/manager/monitor/<카메라>/inspection_reply`) | 검사 서버의 답 하나마다: `session`, `camera`, `drum`, `kind` (damage / label), `shot` (외형 장면 · 라벨 샷), `rgb`, `depth`, `db`, `map` (외형: 서버가 그린 이상 맵 `<장면>_map.jpg`), `read` (라벨: 판독 표시 그림 `<샷>_read.jpg`), `reply` (서버의 답 그대로: `scores` · `thresholds` · `flags` · `shape` / `found` · `status` · `kind` · `serial` · `quad` …) |
| `/intake/conveyor/gate_verdict` | `std_msgs/String` JSON | conveyor → nuclear_manager → 브리지 (`/manager/monitor/gate_verdict`) | 게이트 판정마다: `session`, `index`, `t`, `route`, `reasons`, `dose_measured_msvh`, `dose_limit_msvh`, `gate_source` (cameras / model / preset), `source`, `damaged`, `contaminated`, `hits`, `stain_hits`, `label_status`, `label_kind`, `missing`, `detail` |
| `/intake/cam2/verdict` | `nuclear_interfaces/DrumVerdict` | cam2 → nuclear_manager → 브리지 (`/manager/monitor/cam2/verdict`) | `stage pickup` 만: Cam2 로 잰 중심 · 높이 · 기울기 |
| `/intake/sim/layout` | `std_msgs/String` JSON, transient local | Isaac Sim → nuclear_manager → 브리지 (`/manager/monitor/layout`) | Cam2 허용치 (`cameras.pickup`), 새 재생 알아채기 (밀린 다시 보내기를 버림) |
| `/intake/monitor_bridge/status` | `std_msgs/String` JSON, 1 Hz | 브리지 → | 넘긴 이벤트 수, 모니터 연결 · 보낸 · 버린 · 쌓인 수, 최근 오류 |

모니터로 보내는 이벤트 (`monitoring/README.md` 의 "메시지" 표와 같은 필드):

| 받은 것 | 모니터 이벤트 | 화면 |
| --- | --- | --- |
| `/intake/sim/monitor` | 같은 이벤트 (`jpeg` 칸은 영상 바이트로) | 실행 정보, 드럼 카드 · 촬영 영상, 실시간 영상, 나감, 적재 · 재포장 탭 |
| `inspection_reply` (`kind` damage) | `damage`: `view`, `ok`, `scores`, `thresholds`, `flags`, `shape`, `ms`, `error`, `map` | 장면별 색 · 형상 배율, 이상 맵 |
| `inspection_reply` (`kind` label) | `label`: `shot`, `ok`, `read`, `found`, `status`, `kind`, `serial`, `quad` … | 라벨 레인, 판독 표시 · 편 라벨 · 다시 만든 라벨 |
| `gate_verdict` (`gate_source` cameras 만) | `verdict`: `route`, `reasons`, `damaged`, `contaminated`, `hits`, `stain_hits`, `dose_measured_msvh`, `dose_limit_msvh`, `label_status`, `source` | 게이트 판정 카드, 외형 · 오염 · 경로 숫자 |
| `cam2/verdict` (`stage` pickup) | `step`: 적재(pallet) 탭의 `cam2_pickup` (중심 · 높이 · 기울기와 허용치, 집을 자리) | 적재 탭 단계 목록 끝 (`stage_status` 는 보내지 않음) |

- 모니터는 그림 경로(`map` · `read`)의 파일을 직접 읽습니다 (`isaacsim/scene/artifacts/` 아래 것만). relay 모드도 영상을 `artifacts/intake_inspection/live*/` 에 저장하므로 그대로 보입니다. 검사 서버를 `--no-maps` 로 띄웠거나 라벨을 못 찾았으면 그림 없이 숫자만 보입니다.
- 카메라 노드는 지난 재생의 늦은 답을 내지 않습니다 (새 재생에서 드럼 번호가 겹치므로).

| 파라미터 | 기본값 | 내용 |
| --- | --- | --- |
| `host` · `port` | `127.0.0.1` · `47614` | 모니터 feed (`monitoring.yaml` 의 `feed.host` · `feed.port`). `INTAKE_MONITOR_FEED_PORT` 가 있으면 그 포트 |
| `reconnect_s` · `max_backoff_s` | 2.0 · 10.0 | 다시 붙어 보는 간격 (두 배씩 늘림) |
| `queue` | 256 | 보내지 못한 이벤트를 쌓는 개수 (넘치면 오래된 것부터 버림) |
| `camera_nodes` | `[cam1, entrance]` | `inspection_reply` 를 받을 카메라 노드 |
| `sim_namespace` | `/intake/sim` | Isaac Sim 쪽 `ros_control.yaml` 의 `namespace` (`layout` · `monitor` 를 받음) |
| `forward_sim` · `forward_replies` · `forward_verdict` · `forward_pickup` | true | 넘길 것 고르기 |
| `verdict_resend_s` | 0.0 | > 0 이면 게이트 판정을 이 시간 뒤 한 번 더 보냄 (아래). 0 = 다시 보내지 않음 |

### 게이트 판정

- `INTAKE_CONTROL` 에 `cams` 를 넘기면 Isaac Sim 은 게이트 판정(`verdict`)을 모니터에 보내지 않습니다 (`line_runtime._report_measurements`: Isaac Sim 은 카메라 판정을 모르고 드럼에 정해 둔 값만 알기 때문). 그 드럼의 판정은 이 브리지가 conveyor 노드가 실제로 쓴 판정(카메라 노드 판정을 합친 것)으로 보냅니다.
- 모니터는 나중에 온 `verdict` 로 바꿉니다. 예전 Isaac Sim 쪽 코드와 함께 쓰면 `verdict_resend_s` 를 1.5 정도로 두어 한 번 더 보내게 합니다.
- Isaac Sim 이 검사 서버에 직접 맡긴 드럼 (`gate_source` model)이나 모델 없이 돈 드럼 (`preset`)은 Isaac Sim 의 판정이 맞으므로 브리지가 보내지 않습니다.

### 모니터에 아직 없는 것

- 적재 탭의 `cam2_pickup` 단계는 모니터 화면의 단계 목록(`web/app.js` 의 `STEPS.pallet`)에 이름이 없어 목록 끝에 이름 그대로 붙습니다.

## 테스트

```bash
python3 -m pytest -q ros2_ws/src/nuclear_intake_monitor_bridge/test      # 저장소 루트에서, rclpy 없이
```

- 검사 서버 답 → `damage` · `label` (Isaac Sim 쪽 `sim_publisher` 와 같은 필드), 게이트 판정 → `verdict` (카메라 노드가 판정한 드럼만), Cam2 → 적재 단계
- feed 형식 (빈칸 없는 JSON 한 줄 + 이미지 바이트, 모르는 종류 거절)
- Isaac Sim 의 모니터 토픽 → 같은 이벤트 (base64 영상을 바이트로, 모르는 종류 · 틀린 영상 거절)
- 모니터가 없을 때 막히지 않고 오래된 것부터 버림, 모니터가 뜨면 쌓인 것부터 차례로 보냄, 붙을 때마다 `run` 을 먼저 보냄

노드 · 모니터 · Isaac Sim 사이의 실제 통신은 위 실행으로 확인합니다.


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
