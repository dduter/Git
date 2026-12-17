# nuclear_dashboard

반입 라인 ROS 2 토픽을 SQLite(`drums.db`)에 기록하고, 보관소 현황·반입 검사 로그와 Nova Carter 순찰 지식그래프(`nuclear_patrol_kg`) 경보·이력·드럼별 판정 근거·이동 이력을 함께 조회하는 독립 ROS 2 패키지입니다.

## 구성

```
ros2_ws/src/nuclear_dashboard/
├── config/
│   ├── schema.sql                      SQLite 테이블(4개)·트리거(4개)·drum_location 뷰 (namhj 원본, 6fd2022)
│   └── patrol_demo_storage_drums.csv   보관소 초기 적재 드럼 22개 CSV
├── launch/
│   └── dashboard.launch.py             db_node + web_server 통합 런치
├── nuclear_dashboard/
│   ├── db_node.py                      ROS 2 DB 노드 (/intake/cam1/verdict, /intake/conveyor/drum_status → drums.db)
│   ├── patrol_bridge.py                순찰 KG(경보·이력·드럼 근거·사진·Q&A) 및 drums.db → KG 이동 이력 변환
│   ├── web_server.py                   Flask 웹 서버 (기본 포트 5000)
│   └── static/dashboard.html           보관소 배치·검사 로그·드럼 목록·순찰 KG 통합 대시보드
└── test/                               pytest 단위·통합 테스트
```

## DB 스키마 (`config/schema.sql`)

`config/schema.sql` 은 `namhj` 브랜치 커밋 `6fd2022` ("빠진파일들") 의 원본입니다. 실제 `drums.db` 의 `.schema` 덤프이며 테이블 `pallets` / `overpacks` / `drums` / `inspections`, 트리거 4 개 (팔레트당 드럼 4 개 · 드럼과 팔레트 준위 일치, 각각 INSERT · UPDATE), 뷰 `drum_location` 입니다.

- 오버팩 표의 키는 `overpacks.overpack` 입니다. 사유는 `damaged` · `high_dose` · `contaminated` · `decon_fail` 입니다.
- 원본에는 "오버팩 1 개당 드럼 1 개" 트리거가 없습니다. 대신 한 드럼이 팔레트와 오버팩에 동시에 들 수 없게 하는 CHECK 가 있습니다.
- 덤프에 들어 있는 `CREATE TABLE sqlite_sequence(...)` 는 SQLite 가 직접 만드는 표라 `init_db` 가 적용할 때 건너뜁니다.

`db_node`는 기본적으로 `auto_init:=true`로 시작해 `drums.db`가 없으면 `config/schema.sql`을 자동 적용하고 보관소 22개 드럼을 채웁니다. 수동 초기화도 가능합니다.

```bash
sqlite3 drums.db < ros2_ws/src/nuclear_dashboard/config/schema.sql
```

## main 반입 라인에서

`ros2 launch nuclear_intake intake.launch.py` (그리고 `intake_all.launch.py`, `nuclear_manager bringup.launch.py`) 가 이 패키지의 `dashboard.launch.py` 를 함께 띄웁니다 (`drum_db:=false` 로 끔).

- DB 노드가 뜨면 `drums.db` 를 비우고 `config/patrol_demo_storage_drums.csv` 로 씬에 미리 놓인 보관소 적재분을 채웁니다: A1 2 층 · A2 1 층 · B1 2 층 팔레트의 드럼 20 개, Q2 오버팩 2 개. `facility_zones.yaml` 의 `slots_xy` · `slot_tiers` · Q2 자리와 같고, 일련번호는 순찰 로봇이 기대하는 번호와 같습니다. CSV 의 `x_m` · `y_m` 은 북쪽 4 m 확장 전 좌표이지만 DB 에는 쓰지 않습니다 (위치는 `A-1` 처럼 구역-자리로 기록).
- 그 뒤 Isaac Sim 재생 번호(`session`)가 바뀔 때마다 다시 비우고 채웁니다.
- `drums.db` 는 launch 를 실행한 폴더에 생깁니다 (`drum_db_path:=...` 로 바꿈, 커밋하지 않음).
- 웹 화면은 `http://<이 PC>:5000` 입니다. Flask 가 필요합니다 (`sudo apt install python3-flask`). 없으면 웹 서버 프로세스만 죽고 DB 노드는 그대로 기록합니다.

## 실행

### 1) 빌드

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select nuclear_patrol_kg nuclear_dashboard
source install/setup.bash
```

### 2) ROS 2 통합 실행 (DB 노드 + 웹 대시보드)

```bash
export ROS_DOMAIN_ID=129
ros2 launch nuclear_dashboard dashboard.launch.py db_path:=/path/to/drums.db patrol_log_dir:=/path/to/logs
```

`drums.db` 초기화 전에는 웹 서버만 단독 실행할 수 있습니다.

```bash
ros2 launch nuclear_dashboard dashboard.launch.py start_db_node:=false patrol_log_dir:=isaacsim/nova_carter/artifacts/kg_evidence_recording_m0nbha
```

### 3) 파이썬 단독 실행 (ROS 2 없이 오프라인 조회)

```bash
PYTHONPATH=ros2_ws/src/nuclear_dashboard:ros2_ws/src/nova_carter/nuclear_patrol_kg \
  python3 -m nuclear_dashboard.web_server --no-ros \
    --db /path/to/drums.db \
    --patrol-log-dir isaacsim/nova_carter/artifacts/kg_evidence_recording_m0nbha \
    --port 5000
```

브라우저에서 `http://localhost:5000` 접속.

### 4) `drums.db` 배치를 순찰 KG 이동 이력(`--moves`)으로 내보내기

```bash
PYTHONPATH=ros2_ws/src/nuclear_dashboard python3 -m nuclear_dashboard.patrol_bridge /path/to/drums.db --out /tmp/db_moves.jsonl
PYTHONPATH=ros2_ws/src/nova_carter/nuclear_patrol_kg python3 -m nuclear_patrol_kg.replay \
  --input <inspections.jsonl> --moves /tmp/db_moves.jsonl --db /tmp/patrol_kg.sqlite --run move-check
```

## API

| 경로 | 설명 |
| --- | --- |
| `GET /` | 통합 웹 대시보드 (`dashboard.html`) |
| `GET /api/drums` | `drums.db` `drum_location` 전체 (`serial`, `level`, `radrate`, `담긴곳`, `위치`) |
| `GET /api/inspections` | `drums.db` 최근 반입 검사 기록 50건 |
| `GET /api/patrol/summary` | 순찰 KG 경보(ROS 실시간 또는 결정 로그), 지난 순찰 대비 변화(`HISTORY`), `GRAPH_CHECK`, KG 드럼 요약 |
| `GET /api/patrol/drum/<serial>` | 드럼 1개의 순찰 KG 회차별 판정 근거·사진 토큰 + `drums.db` 현재 상태 + DB 이동 이력 |
| `GET /api/patrol/photo/<token>` | 경보·판정 근거에 등록된 PNG 사진만 허용 목록으로 제공 |
| `GET /api/patrol/moves` | `drums.db` 기반 `nuclear_patrol_kg` 이동 이력(`?serial=` 필터 지원) |
| `POST /api/patrol/ask` | 로컬 Ollama 기반 순찰 기록 관제 Q&A (Isaac Sim 실행 중 자동 차단) |

## 테스트

```bash
PYTHONPATH=ros2_ws/src/nuclear_dashboard:ros2_ws/src/nuclear_dashboard/test:ros2_ws/src/nova_carter/nuclear_patrol_kg:ros2_ws/src/nuclear_fleet_nav \
  python3 -m pytest -q ros2_ws/src/nuclear_dashboard/test
```

웹 서버 테스트(`test_web_server.py`)는 Flask 가 없으면 건너뜁니다.

## 출처 · 라이선스

- 패키지 정리 (저장소 계층 `DrumDbStore` · ROS 노드 분리, 자동 초기화, launch, 테스트, 순찰 KG 연동): 팀 저장소 `origin/yongsoo` 커밋 `f8daafc` 의 `src/nuclear_dashboard` 를 2026-12-17 에 main 으로 옮김
- DB 노드(`db_node.py`)·웹 서버(`web_server.py`)·대시보드 UI(`dashboard.html`) 기본 구조: 팀 저장소 `origin/namhj` 브랜치 커밋 `df689d4` (`src/basic/new_namhj/{db_node3.py,web_server.py,dashboard.html,DBREADME.md}`)
- `config/schema.sql` · `config/patrol_demo_storage_drums.csv`: `origin/namhj` 커밋 `6fd2022` 원본 (CSV 는 yongsoo 것과 내용이 같음)
- 순찰 KG 연동 브리지(`patrol_bridge.py`) 및 확장 UI: 프로젝트 자체 구현 (MIT 라이선스)
