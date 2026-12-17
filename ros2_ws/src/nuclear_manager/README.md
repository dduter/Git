# nuclear_manager

시설 비상정지·운전·순찰·지게차 임무를 관리하고 통합 관제 웹을 제공합니다.

## 구성

- `nuclear_manager/manager_node.py`: ROS 연결과 관제 서버 실행, 영상·스냅샷 수신
- `nuclear_manager/dashboard_server.py`: 관제 HTTP, 지도·카메라 선택·검사 화면 통합
- `nuclear_manager/facility_safety.py`: 시설 상태와 지도용 YAML 좌표 제공
- `launch/`: 매니저 단독 실행과 전체 bringup
- `config/`: 시설·드럼·ROS 계약 설정
- `test/`: 안전·오케스트레이션·웹 통합 검사

## 실행

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ROS_DOMAIN_ID=129 ros2 launch nuclear_manager bringup.launch.py gate_cameras:=false
```

브라우저는 `http://<ROS_PC_IP>:8090`으로 접속합니다. 카메라 노드를 도커에서 실행하지 않으면 `gate_cameras:=true`로 실행합니다.

### 실행 순서와 비상정지 해제

`use_sim_time:=true` 시뮬레이션에서는 순찰 노드가 `/clock`을 감시해 ROS 2를 Isaac Sim보다 먼저 띄워도 비상정지가 걸리지 않으며, 이전 세션의 `patrol_estop_latch.json`도 복구하지 않습니다. 운전 중 비상정지가 걸렸다면 리셋 후 반입·순찰을 재개합니다(웹 `8090`의 `비상정지 해제` → `반입 시작` · `순찰`과 동일).

```bash
ROS_DOMAIN_ID=129 ros2 service call /manager/reset_all std_srvs/srv/Trigger '{}'
ROS_DOMAIN_ID=129 ros2 service call /intake/manager/start std_srvs/srv/Trigger '{}'
ROS_DOMAIN_ID=129 ros2 service call /patrol/manager/start std_srvs/srv/Trigger '{}'
```

## 확인

```bash
python3 -m pytest -q ros2_ws/src/nuclear_manager/test/test_dashboard_inspection.py
```

팀이 작성한 저장소 코드입니다. 외부 에셋을 추가하지 않으며 웹은 외부 CDN 없이 동작합니다.

## 통합 관제 화면

ROS 관제 주소 `http://<ROS_PC_IP>:8090`에서 시설 지도·검사 영상·분류·적재·재포장을 봅니다. 상단 탭은 같은 주소의 `/inspection/` 경로를 사용하며 검사 서버의 이미지와 SSE를 관제 서버가 전달합니다. ROS launch의 `monitor_bridge`와 `monitor_web`은 켜 둡니다. 기존 47615 주소도 호환됩니다. 내부 모니터 HTTP 포트를 변경하면 매니저와 모니터 launch 모두 같은 `INTAKE_MONITOR_HTTP_PORT` 환경 변수를 사용합니다.

시설 지도는 현재 `facility_zones.yaml`의 벽·문·컨베이어·핫셀·안전 펜스·팔레트·저장 칸·로봇팔·카메라 좌표를 표시합니다. 2 m 격자와 지도 확대/축소 버튼을 제공합니다. 정적 저장 팔레트 표시는 설정 배치 기준이며 실시간 재고는 별도 저장 현황에서 확인합니다.

카메라 칸의 기본값은 게이트 검사 영상이며 입구·순찰 연속 영상·순찰 최근 스냅샷을 선택할 수 있습니다. 반입 실행은 순찰 연속 카메라를 성능 때문에 끄므로 해당 토픽을 기다리는 옛 화면에서는 영상이 나오지 않았습니다. 순찰 스냅샷은 촬영 버튼으로 요청합니다. 별도 PC에서도 표시되도록 시뮬레이터는 PNG 바이트(`png_base64`)를 `/patrol/sim/cam/captures`에 포함하고 매니저는 자기 `logs/snapshots/`에 저장합니다. 파일 경로만 보내는 예전 시뮬레이터는 PC 사이에서 스냅샷을 공유하지 못합니다.

검사 영상이 없으면 `/inspection/healthz`, `/inspection/api/state`의 `feed`, `live`, 드럼별 `views`를 확인합니다. 연결 대기 페이지는 5초마다 재시도합니다. JPEG가 정상 응답해도 검사 결과·이상 맵이 없다면 카메라 노드의 판정 토픽과 웹 브리지 연결을 따로 확인합니다.

### 반입 시작·투입 중지

관제 상단의 반입 상태 옆에 `반입 시작`·`투입 중지` 버튼이 있습니다. 운전 권한으로 로그인한 사용자가 조작하며 비상 정지 중 시작은 거부됩니다. 시설 리셋은 운전을 재개하지 않으므로 리셋 뒤 `반입 시작`을 누릅니다. `투입 중지`는 신규 투입만 중지하고 진행 중인 공정은 계속합니다. 웹 `/api/intake/{start,stop}`과 ROS `/intake/manager/{start,stop}`은 같은 `IntakeLink.set_running` 규칙을 사용합니다.

### 점검 사건의 실제 스냅샷

`[INSPECT] <위치>` 사건은 같은 점검 위치에서 120초 이내 수신한 실제 순찰 PNG를 JPEG로 보존합니다 (`snapshot_source=PATROL_INSPECTION`). 원본 파일명·촬영 위치·수신 후 경과 시간을 사건 기록에 남깁니다. 일치하는 사진이 없으면 기존 연속 카메라 또는 `TELEMETRY_FALLBACK`을 사용하며 다른 위치의 최근 사진으로 대체하지 않습니다. 기존 사건 기록은 소급 변경하지 않습니다.
