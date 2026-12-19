# Nova Carter 순찰 기록 재생

팔레트 점검 JSONL을 발생 순서대로 읽어 SQLite에 원문, 드럼별 위치 판정, 근거 이벤트 ID, 재확인 후보를 저장합니다. 새 점검 로그의 각 행에는 점검 시작 시 참조한 A·B 팔레트 배치표가 포함됩니다. 재생 명령은 이 경우 `--input`, `--db`, `--run`만으로 실행할 수 있습니다. 배치표가 없는 과거 로그는 당시의 `--zones`와 `--specs`를 지정합니다. 원본 로그에 포함된 선량 경보와 점검 상태는 결과의 `problems`, `inspection_status`에서 확인합니다. `NORMAL`은 해당 ID의 등록 팔레트 확인을 뜻합니다.

## 실행

저장소 루트에서 Python 3와 PyYAML로 실행합니다. 아래 예시는 로컬 시연 로그와 시연 배치를 사용합니다.

```bash
PYTHONPATH=ros2_ws/src/nova_carter/nuclear_patrol_kg:ros2_ws/src/nuclear_fleet_nav python3 -m nuclear_patrol_kg.replay \
  --zones ros2_ws/src/nuclear_fleet_nav/config/facility_zones_patrol_demo.yaml \
  --specs ros2_ws/src/nuclear_fleet_nav/config/drum_specs.yaml \
  --input isaacsim/nova_carter/artifacts/ros2_demo_sweep_20261215_122456/snapshots/pallet_inspection/inspections.jsonl \
  --db /tmp/patrol_kg.sqlite --run demo-122456
python3 -m pytest -q ros2_ws/src/nova_carter/nuclear_patrol_kg/test
```

ROS 2 작업공간에 설치하면 같은 인자를 `ros2 run nuclear_patrol_kg patrol_replay`에 전달합니다. 회차의 예정 촬영 순서를 알고 있으면 `--route B1_REAR B1_FRONT`처럼 지정합니다. 추천은 남은 순서 중 해당 ID를 관측할 수 있도록 등록된 면에서 고릅니다. 시설에서 추가 가시성을 확인했다면 `--visibility`에 촬영 면을 키로, 같은 팔레트에서 추가로 읽을 수 있는 ID 목록을 값으로 둔 JSON 파일을 전달합니다. 이 입력은 재점검 후보만 확장합니다. 후보가 없으면 `next_view`는 null이며, 미판독 항목은 재확인 큐에서 조회할 수 있습니다.

## 배치표와 판독 결과

`manifest_snapshot.views`에 촬영 면별 팔레트, 등록 ID, 적재 단수를, `results`에 실제 판독을 기록합니다. `source`는 로컬 배치일 때 `yaml`, 매니저 적재 목록일 때 `manager`이며 매니저의 로컬 갱신 번호는 `revision`에 남습니다. 점검 도중 배치가 갱신돼도 진행 중이던 점검은 시작 시점의 배치를 사용합니다. 매니저가 보내지 않아 자동 생성한 ID는 `inferred_serials`에 기록하고 재생 시 해당 ID의 등록 판정을 보류합니다. SQLite에서는 `events.payload`에 이 배치표와 관측 원문이 함께 보존됩니다.

## 입력과 통합

- 한 회차의 추가 전용 JSONL 한 개에 고유한 `--run`을 부여합니다. 같은 입력으로 다시 실행하면 기존 행을 확인하고 새 이벤트의 결과만 출력합니다. 이벤트 ID 생략 시 줄 번호를 사용하므로 기존 행 순서를 보존합니다.
- `catalog.py`는 순찰 패키지의 `build_viewpoints`를 사용합니다. SQLite의 `visibility`에서 회차별 구역·팔레트·촬영 면·드럼 ID·단수를 조회할 수 있습니다. 선량 정책과 에어록 설정은 `runs.settings`에 참조용으로 보존합니다.
- `replay.py`는 기존 `inspections.jsonl`의 `viewpoint`, `results`, `missing`, `expected`, 도킹·사진·선량 정보를 읽습니다. 점검 결과와 정적 배치가 맞지 않으면 `HOLD`를 기록합니다.
- 통합본 어댑터는 회차 설정 등록 후 `engine.record`에 이벤트를 도착 순서대로 전달할 수 있습니다. 이동 완료 예시는 `{"type":"move","event_id":"forklift-41","serial":"2026200011","pallet":"B1","timestamp":110.0}`입니다. `timestamp`는 이동과 촬영 양쪽에서 동일한 시계 기준의 초 값입니다. 시각이 없는 구형 점검과 이동 이력이 함께 있으면 시간 판단을 보류합니다.
- `events`에 원문을 보존하고 `drum_events`, `verdicts`, `recheck_queue`를 회차별로 조회합니다. 같은 이벤트 ID와 내용은 한 번만 반영합니다. 근거 ID는 회차 안에서 유일합니다. 이동 이력의 시간 가중치 `move_recency`는 경과 시간에 따라 1에서 0까지 선형 감소합니다. `--move-max-age` 기본 3600초는 검증용 설정입니다.
- 위치 판정은 `NORMAL`, `RECHECK_NEEDED`, `LOCATION_MISMATCH`, `HOLD` 중 하나입니다. 출력과 큐는 오프라인 분석용입니다.
- 등록 드럼의 바코드와 인쇄 숫자가 다르게 읽힌 `CODE_CONFLICT`는 순찰 중 먼저 재촬영합니다(정면 두 장 → 좌우 이동 → 재방문, `pallet_inspection.evaluate`). 같은 점검에서 그 ID가 `PASS`로 확인되면 `NORMAL`로 보고, 끝까지 충돌하면 `RECHECK_NEEDED`로 재확인 큐에 넣습니다.
- DB에 없는 번호(`UNREGISTERED`)와 등급 불일치 라벨(`MISMATCH`)도 사진 한 장에서만 나오면 오인식으로 보고, 못 읽은 등록 드럼이 남아 있으면 계속 재촬영합니다. 서로 다른 두 장에서 같은 번호가 나오거나 재촬영을 다 해도 등록 드럼이 확인되지 않으면 경보입니다. 등록 드럼이 모두 확인되면 그 번호는 `transient_reads`에만 남고 판정하지 않습니다.

## 출처와 라이선스

프로젝트 자체 구현이며 기존 순찰 시설 모델과 동일한 MIT 라이선스를 사용합니다.

## 순찰 중 실시간 판단 (`kg:=true`)

`/patrol/reasoner` 노드(`live_node.py`, 판단 조건은 `live.py`)가 순찰 중 `inspections.jsonl`을 따라 읽어 면마다 판정합니다. 순찰이 `SUCCEEDED`로 끝났을 때 재확인 큐가 남아 있으면 `/patrol/manager/command`에 기존 `RECHECK` 명령을 한 번 보냅니다. 정지·비상정지·실패·다른 순찰이 끼어들면 보내지 않고, 재확인 순찰 뒤에는 다시 요청하지 않습니다. 기본값은 꺼짐입니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select nuclear_fleet_nav nuclear_patrol_kg
source install/setup.bash

# 터미널 1: Isaac Sim
export ROS_DOMAIN_ID=59
bash isaacsim/nova_carter/patrol_sim.sh --control ros --demo --cutaway-roof --no-decor

# 터미널 2: 순찰 + 판단기
export ROS_DOMAIN_ID=59
ros2 launch nuclear_fleet_nav patrol.launch.py demo:=true kg:=true auto_start:=true
```

판정과 재확인 요청 기록은 `log_dir`의 `patrol_kg_decisions.jsonl`, `patrol_kg.sqlite`에 남습니다.

### 경보 해제

판단기는 촬영 면별 경보 상태를 `/patrol/reasoner/alarms`(JSON, latched)로 발행합니다. 드럼을 못 읽은 것만이 원인인 경보는 같은 면의 재점검이 `OK`이면 `RESOLVED`가 됩니다. 선량·라벨 불일치·미등록·판독 충돌 경보는 자동 해제하지 않습니다. 기존 `/patrol/manager/alerts`는 구독 측이 모든 메시지를 새 경보로 처리하므로 해제 알림에 쓰지 않습니다.

### 지난 순찰과 비교

순찰이 `SUCCEEDED` 로 끝나면 판단기가 이번 회차를 `patrol_kg.sqlite` 의 이전 회차들과 비교해 `patrol_kg_decisions.jsonl` 에 `HISTORY` 로 남깁니다 (`history.py`). 대시보드 `순찰 재확인` 창과 관제 Q&A 에 함께 나옵니다. 같은 `log_dir` 를 계속 써야 이전 회차가 있습니다.

- `MOVED` — 지난번과 다른 팔레트에서 읽힘 (다른 팔레트에서 읽힌 것은 순찰이 `WRONG_PLACE` 로 판정한 경우만 인정)
- `NOT_SEEN` — 지난번에 읽힌 드럼이, 같은 촬영 면을 이번에도 찍었는데 어디서도 안 읽힘
- `NEW` — 지난번에도 찍은 촬영 면에서 처음 읽힌 등록 드럼

## 온톨로지 · 지식그래프

`nuclear_patrol_kg/ontology.yaml` 이 클래스(구역 · 팔레트 · 촬영 면 · 드럼 · 순찰 · 점검 · 사진 · 선량 · 이상), 관계와 그 방향, 이상 종류별 위험도, 안전 검사 규칙을 정의합니다. `graph.py` 가 점검 기록(`events`)을 읽어 `patrol_kg.sqlite` 의 `nodes`, `edges` 테이블을 만듭니다.

- 온톨로지에 없는 클래스 · 관계 · 속성은 들어가지 않습니다. 맞지 않는 점검 1건은 통째로 거부하고 사유를 `kg_ingested` 에 남기며, 안전 검사에 `INGEST_REJECTED` 로 나옵니다.
- 모든 edge 에 순찰 회차(`run`)와 근거 점검 번호(`seq`)가 있습니다.
- 있어야 할 것(`registeredAt`)과 본 것(`observedAt`)은 다른 관계입니다. `observedAt` 은 사진이 있고, 등록 면에서 읽었거나 순찰이 `WRONG_PLACE` 로 판정한 경우에만 생깁니다.
- 못 읽음(`notRead`)은 '드럼이 없음' 이 아니고, 선량 역산 결과(`suspects`)는 확정(`concerns`)과 구분합니다.
- 배치표(`manifest_snapshot`)가 없는 과거 기록은 건너뜁니다. 그래프는 파생물이라 `rebuild` 로 언제든 다시 만들 수 있습니다.

판단기는 순찰이 끝날 때마다 그래프를 갱신하고 그 회차의 안전 검사(`checks`)를 `patrol_kg_decisions.jsonl` 에 `GRAPH_CHECK` 로 남깁니다. 검사 결과는 기록과 로그만 남기며 로봇 동작이나 경보 해제를 바꾸지 않습니다.

```bash
ros2 run nuclear_patrol_kg patrol_graph <log_dir> check            # 순찰별 안전 검사
ros2 run nuclear_patrol_kg patrol_graph <log_dir> drum 2026100000  # 드럼 1개의 이력
ros2 run nuclear_patrol_kg patrol_graph <log_dir> drum 2026100000 --json  # 점검별 근거 전체
ros2 run nuclear_patrol_kg patrol_graph <log_dir> rebuild          # 그래프 다시 만들기
```

드럼 이력은 점검 번호와 원본 이벤트 ID를 기준으로 당시 배치표의 출처·등록 팔레트·촬영 면·적재 단수와 실제 관측 위치를 연결합니다. JSON 출력에는 해당 점검의 사진 경로, 도킹 상태, 드럼 판독 결과, 저장된 판정과 사유가 포함됩니다. 사진 경로는 점검 단위로 연결됩니다.

도킹 실패나 사진 누락은 관측 불가로, 촬영했지만 ID를 읽지 못한 경우는 미확인으로 표시합니다. 같은 배치표에서 드럼이 여러 팔레트에 등록되거나 한 회차에 여러 팔레트에서 관측되면 그 회차의 위치 변경 판단을 보류합니다. 이전 버전에서 만든 그래프에도 관측 자격 기준을 반영하려면 `rebuild`를 실행합니다.

## 연속 순찰과 검증

순찰 기본값은 **연속 순찰**입니다 (`continuous_patrol: true`, 완료 후 홈에서 `continuous_interval_sec: 45` 초 쉬고 기본 구역 B, A, Q2, Q1 전체를 다시 돕니다). 판단기의 재확인(`RECHECK`)은 순찰이 성공하면 매니저가 쉬는 즉시 요청되어 45초 대기보다 먼저 끝나고, 재확인이 끝난 시점부터 다시 45초를 셉니다.

| 용도 | 설정 |
| --- | --- |
| 기록 쌓기 · 이력 비교(MOVED/NOT_SEEN) · 위키 · 시연 | 기본값 그대로 |
| 기능 검증 · 정확도 측정 · 로그 분석 · 녹화 · 지게차와 동시 구동 첫 확인 | `continuous_patrol:=false` 를 줍니다 (`ros2 launch nuclear_fleet_nav patrol.launch.py continuous_patrol:=false ...`). 한 바퀴 뒤 멈춰 `MISSION_END` 가 한 번만 나옵니다 |

장시간 연속 구동에서 로그 · DB 크기와 위키 컴파일 부담은 아직 확인하지 않았습니다. 켜 두고 돌리기 전에 30분 정도 자원 사용량을 먼저 봅니다.

## 원인 추측: 확률 모델 · 공정 순서 · 인수 기준

생애주기 역추적(`lifecycle.build_causal_chain`)은 규칙표가 고른 원인 1개에 더해 아래 세 가지를 같이 냅니다. 규칙표 단독 판정은 `rule_root_cause` 로 남습니다.

| 모듈 | 하는 일 | 결과 필드 |
| --- | --- | --- |
| `causal_bayes.py` | 원인 6개를 켜짐/꺼짐 변수로 두고 leaky noisy-OR 로 사후 확률을 계산합니다 (64개 조합을 모두 세어 정확히 계산). 정상으로 측정된 지표도 증거로 씁니다. `fit_model` 로 정답 라벨에서 CPT 를 보정합니다 | `candidates`(상위 3개 + 확률), `confidence`, `p_no_fault` |
| `process_sequence.py` | 반입→(제염)→적재→밀봉→이송→보관 순서·누락·대기 시간을 검사합니다. **기록이 실제로 남는 단계만** 누락으로 판정합니다 (반입 라인을 거치지 않은 시드 드럼은 검사 안 함) | `sequence_findings` (`seq_skip_*`, `seq_order`, `seq_dwell`) |
| `waste_acceptance.py` | 표면선량·제염 잔류·볼트/뚜껑·용기 건전성·라벨 항목별 PASS/FAIL/UNKNOWN 과 IAEA GSG-1 분류명 대응 | `wac` — **시연용 매핑이며 규제 판정이 아닙니다.** 한도(표면선량 2.0 mSv/h, 제염 잔류 4.0 Bq/cm² 등)는 이 프로젝트 설정값이고, 실제 처분장(KORAD 등) 인수 기준 수치는 확인하지 못했습니다. 확인된 문서로 `WAC_LIMITS` 한 곳을 바꿉니다 |

### 랜덤 고장으로 정확도 재기

```bash
# 고장 드럼 비율을 높게 (정상 드럼이 많으면 의미 없음). 학습/시험 분할 뒤 규칙표 · 기본 CPT · 보정 CPT 를 비교
python3 -m nuclear_patrol_kg.causal_eval --drums 800 --fault-prob 0.9     # 설치 후에는 patrol_causal_eval
# 판단기 + 수집기를 랜덤 모드로 (alarm_prob: 고장 드럼을 고정 센서가 감지해 역추적을 시작시킬 확률, 기본 0)
ros2 launch nuclear_patrol_kg kg_dashboard.launch.py telemetry_mode:=random anomaly_rate:=0.9 alarm_prob:=0.85
```

생성기(`fault_injection.py`)는 부분 관측 · 공유 증상(`dent_score` 등) · 원인과 무관한 오탐 · 복합 고장 · 공정 순서 결함을 섞습니다. 추론 모델은 생성기의 값을 보지 못하고 학습분의 정답 라벨로만 보정합니다. 시드 8개 평균(드럼 1000개, 고장 85%, 시험 드럼 약 330개): 규칙표 top-1 73% → 확률 모델(라벨로 보정) top-1 94%, top-2 99%, 복합 고장(시드당 약 100건)에서 두 원인이 모두 상위 2개에 든 비율 84% (시드별 80~90%). **이것은 시뮬레이션 세계 안의 수치이며 실제 설비 정확도가 아닙니다.** 인용한 방법의 출처는 Heckerman, *A Tractable Inference Algorithm for Diagnosing Multiple Diseases* (UAI 1989, noisy-OR 로 여러 원인을 진단)에서 확인했고, Pearl (1988) 은 원문을 확인하지 못했습니다. 같은 가정으로 만든 생성기와 모델이라 실측 로그가 쌓이면 `fit_model` 로 다시 보정하고 이 평가를 다시 돌려야 합니다.

### 알람 없는 의심 후보 · 장비 상태 전파

고정 센서·로봇 알람이 없으면 역추적을 시작하지 않는 것이 원칙입니다. 대신 **기록만 보고도 원인 확률이 0.90 이상**이면 `unalarmed_suspect` 로 "의심 후보(참고용)"를 위키·`SUSPECT_FINDING` 로그·관제 요약에 따로 표시합니다. 경고·조치 등급·`root_cause` 는 바꾸지 않습니다.

`equipment_context.py` 는 같은 장비(지게차·팔·제염부스·반입 게이트/카메라)를 거친 **앞뒤 이웃 드럼 8개**의 이상 비율로 그 장비가 열화 상태일 확률을 이항 가능도로 계산하고, 이를 이 드럼의 원인 사전확률로 넘깁니다 (자기 자신은 이웃에서 제외). 그 장비의 평소 이상 비율은 데이터에서 추정하므로 고장이 흔한 환경에서 모든 장비를 열화로 보지 않습니다. 사전확률만 움직이므로 자기 증거가 강하면 증거가 우선하고, 증거 없이 장비 경향만으로 의심 후보를 내는 경로(`suspect_basis: EQUIPMENT_CONTEXT`)는 0.85 이상일 때만 엽니다 (`CONTEXT_SUSPECT_MIN_PROB`).

```bash
python3 -m nuclear_patrol_kg.causal_eval --line --drums 1500 --episode-prob 0.01   # 설치 후 patrol_causal_eval --line
```

판단기와 수집기를 이 세계로 돌리려면 `ros2 launch nuclear_patrol_kg kg_dashboard.launch.py telemetry_mode:=random anomaly_rate:=0.08 alarm_prob:=0.85 episode_prob:=0.04 miss_prob:=0.3` (`episode_prob` 기본 0 이면 드럼마다 독립, 0 보다 크면 시리얼 순서대로 시각을 벌려 장비 열화 구간을 넣음).

열화 구간이 있는 라인 생성기(`generate_line`)로 3 시드 평균을 냈습니다 (드럼 1500, 알람 85%, 기록 누락 30%):

| 열화 구간 시작률/장비 | 알람 놓친 고장 재현율 (전파 없음→있음) | 알람 난 고장 top-1 | 정상 드럼 오표시 |
| --- | --- | --- | --- |
| 0.4% | 51% → 57% | 90.9% → 93.1% | 1.1% → 1.3% |
| 1% | 39% → 45% | 90.6% → 92.5% | 0.9% → 1.1% |
| 4% | 36% → 44% | 91.8% → 93.3% | 0.8% → 1.2% |
| 구간 없음 | 35% → 35% | 89.7% → 89.7% | 0.9% → 1.1% |

임계값 0.50 이면 재현율이 더 오르지만 정상 드럼 오표시가 8~9% 로 늘어 0.85 로 정했습니다. **한계**: 생성기와 추론 모델을 같은 사람이 같은 가정(열화 구간이 연속 드럼에 영향)으로 만들었기 때문에 이 수치는 시뮬레이션 안의 값이며, 실제 설비가 그렇게 열화한다는 증거가 아닙니다. 알람을 놓친 고장의 절반 가까이는 여전히 못 찾습니다. 장비 열화는 실제 로그가 쌓인 뒤 `EquipmentContextParams` 를 보정해야 합니다.

### 실제 센서만으로 돌릴 때의 한계 (2026-12-19 확인)

지게차 · 반입 · 순찰을 Isaac 에서 동시에 돌리고 KG 를 `telemetry_mode:=off` (시연 데이터 없이 실제 입력만) 로 붙였을 때:

- 기본으로 들어오는 것은 `drums.db` 의 반입 이력(`drum_history`: 선량, 결함, 경로, 제염 · 오버팩 단계)과 순찰 기록입니다. 시뮬은 충격(g) · 기울기 같은 **공정 지표를 대부분 내보내지 않으므로** 지표가 없는 원인은 근거가 비어 `UNEXPLAINED_*` 로 끝납니다 (실측: 드럼 72개, 모순 5건, 의심 후보 0건).
- 수집기는 시뮬이 실제로 내보내는 팔 이벤트 세 가지를 구독합니다 (`drums_db` 파라미터로 `drums.db` 를 읽기 전용으로 열어 시리얼을 찾습니다).
  - `/intake/sim/arm3/events` 의 `bolt_done` → `bolt_head_error_mm` (SEALED, 허용 −6 ~ +2 mm, 시뮬의 안착 기준과 같음). 이벤트에는 반입 번호가 없어서, `/intake/sim/arm2/events` 의 `pack` 이벤트에서 오버팩 `unit` → 드럼 `index` 를 배우고, `drum_history` 의 `INTAKE_GATED.drum_index` 로 시리얼을 찾습니다. (매니저의 `container` 오버팩 번호는 시뮬 번호와 달라 쓰지 않습니다.) 같은 `index` 가 여러 번 나오면 가장 최근 시리얼을 씁니다.
  - `/intake/sim/arm1/events` 의 `palletize` placed / dropped → `palletize_dropped`, `place_tilt_deg` (허용 ≤ 3°). 단위 시험만 했고 실주행에서는 ARM #1 이 대역(stand-in)으로 넘어가 한 번도 발생하지 않았습니다.
  - 이 실제 이벤트 행에는 정답 라벨(ground truth)을 만들어 넣지 않습니다.
- 한계: 임계값은 시뮬 자체 기준을 따른 **잠정값**이고, 시뮬의 볼트 토크(≈0.05 N·m)는 의미 있는 값이 아니라 쓰지 않습니다. 지게차 충격 · 기울기는 시뮬이 내보내지 않아 근거가 없습니다. 장비 상태 전파와 의심 후보는 여전히 시연 모드(`hybrid` · `random`)에서만 의미가 있습니다.
- `telemetry_mode:=off` 로 띄울 때는 `db_path` 를 매니저가 쓰는 `drums.db` (기본은 저장소 루트) 로 줍니다. 빈 경로를 주면 KG 가 실제 이력을 보지 못합니다.

## 관제 Q&A (`patrol_ask`)

순찰 점검 기록을 근거로 로컬 Ollama 모델(기본 `qwen3.5:9b`)이 답합니다. 답변이 인용한 근거 번호와 사진 경로를 함께 출력하고, 기록에 없는 번호를 인용하면 경고합니다. 경보 상태는 LLM 이 아니라 판단기 규칙으로 계산합니다. 순찰이 끝나고 Isaac Sim 을 끈 뒤 실행합니다.

```bash
ros2 run nuclear_patrol_kg patrol_ask <순찰 log_dir> "지금 확인이 필요한 곳은?"
```

## 시연 모드와 관제 화면

첫 촬영에서 드럼 하나를 못 읽은 것으로 만들어 `경보 → 자동 재촬영 → 경보 해제`를 매번 보여 줄 수 있습니다. 지정한 촬영 면의 첫 점검 1회에만 적용되고, 기본값은 꺼짐입니다.

```bash
# 터미널 1: Isaac Sim
bash isaacsim/nova_carter/patrol_sim.sh --control ros --demo
# 터미널 2: 순찰 + 판단기 + 시연 모드
ros2 launch nuclear_fleet_nav patrol.launch.py demo:=true kg:=true demo_hide:=A2_FRONT:2026101000
# 터미널 3: 드럼 DB · 순찰 통합 웹 대시보드
ros2 launch nuclear_dashboard dashboard.launch.py
```

- 통합 대시보드(`http://localhost:5000`)의 `순찰 지식그래프(KG)` 섹션에서 열린/해제된 경보, 경보·재점검 사진, 지난 순찰 대비 변화, 드럼별 판정 근거, 관제 Q&A를 봅니다.
- `patrol_log_dir` 는 순찰의 `log_dir` 와 같아야 질의와 판정 근거 조회가 점검 기록을 찾습니다 (둘 다 기본값이면 `<실행 위치>/logs`).
- 질의는 로컬 Ollama(`qwen3.5:9b`)를 쓰므로 Isaac Sim 이 켜져 있는 동안은 거절됩니다.

## 다른 대시보드에 붙이기

판단기는 대시보드를 모릅니다. 대시보드를 새로 만들어도 순찰 · 판단기 코드는 고칠 것이 없고, 아래 셋만 연결하면 됩니다.

1. **경보 상태** — `/patrol/reasoner/alarms` 구독 (`std_msgs/String`, QoS `TRANSIENT_LOCAL` depth 1). 메시지 하나가 전체 상태이므로 받은 값으로 통째로 바꿉니다.

   ```json
   {"A2_FRONT": {"state": "RESOLVED", "auto_clearable": true,
                 "missing": ["2026101000"], "problems": [],
                 "photo": "<경보 당시 PNG 경로>", "resolved_photo": "<재점검 PNG 경로>"}}
   ```

   `state` 는 `OPEN` 또는 `RESOLVED` 입니다. `resolved_photo` 는 해제된 뒤에만 있습니다.

2. **사진** — 위 두 경로의 PNG 를 그대로 보여 줍니다. 브라우저에서 받은 값을 파일 경로로 쓰지 않습니다.
3. **점검 기록 질의** (선택) — `nuclear_patrol_kg.ask` 의 `load_evidence`, `build_prompt`, `ollama`, `citations` 를 부릅니다.

Python 대시보드라면 `ros2_ws/src/nuclear_dashboard/nuclear_dashboard/patrol_bridge.py` 가 1~3 및 `drums.db` 이동 이력 변환을 화면 코드 없이 구현해 두었으므로 그대로 가져다 쓸 수 있습니다. 현재 통합 대시보드(`nuclear_dashboard`)는 `/api/patrol/summary`, `/api/patrol/drum/<serial>`, `/api/patrol/photo/<token>`, `/api/patrol/moves`, `/api/patrol/ask` 로 연결합니다.
