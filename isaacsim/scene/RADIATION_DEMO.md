# 드럼통 방사선 필드 데모

저장소 루트에서 실행 (Isaac Sim이 설치된 PC):

```bash
bash isaacsim/scene/launch/radiation.sh
```

정상 드럼 한 개를 별도 씬에 로드합니다. 원점은 바닥 중심이며 선원은 로컬
`(0, 0, 0.442)`입니다. `Drum200L` 또는 그 안의 `geom`을 이동·회전하면
실제 mesh의 월드 변환을 읽어 필드 중심이 따라갑니다. 원본 USD는 수정하지 않습니다.
물리 시뮬레이션은 비활성화한 편집용 데모입니다. 로봇 씬과의 연결 및
동적 강체/Fabric 자세 추적은 후속 작업입니다.

컨트롤 창에서:

- `PointInstancer` / `DebugDraw`: 같은 필드의 표시 방법을 전환합니다.
- `Spread`: 구형 표시 범위가 1m/s로 증가하고 잠시 유지한 뒤 반복합니다.
- `Full field`: 전체 범위를 표시합니다.
- `Pause / resume`, `Restart`: 확산 연출을 정지하거나 처음부터 재생합니다.
- `3D` / `Horizontal slice`: 공간 분포와 선원 높이의 수평 단면을 전환합니다.
- `Select drum`: 드럼통 루트를 선택합니다. W 이동 도구로 옮겨볼 수 있습니다.
- `Drum -X/+X 0.5m`: 드럼통을 이동해 필드 추적을 확인합니다.
- `Move demo on/off`: 드럼통의 자동 왕복 이동을 켜거나 끕니다.

이동을 확인할 때는 `Full field`를 선택하면 분포 중심을 비교하기 쉽습니다.
`Pause`는 확산 연출과 자동 이동을 멈추며, 수동 이동에 대한 필드 추적은 계속됩니다.

자동 왕복 이동과 필드 추적 GIF:

```bash
bash isaacsim/scene/launch/radiation.sh --move-demo --headless --seconds 4 --record artifacts/radiation_follow.gif
```

USD 추적 회귀 검증은 Kit 초기화가 필요합니다:

```bash
bash isaacsim/scene/launch/radiation.sh --move-demo --check-follow --headless --seconds 1
```

점은 임의로 움직이는 입자가 아니라 공간상의 필드 샘플입니다. 표시 범위만
바깥쪽으로 넓어집니다. 거리 제곱 반비례 모델의 상대 강도를 고정 로그 스케일로
청록→노랑→빨강으로 표시합니다. 확산 속도는 연출용이며 실제 방사선 전파 속도가
아닙니다. 재질 차폐 및 산란 계산은 포함하지 않습니다.

## 필드 노이즈

`runtime/radiation_field.py`의 `FieldNoise`가 결정론적 필드 위에 가우시안 요동을 얹습니다.

- `source_sigma`: 선원별 방출 세기 요동(상대값). Ornstein-Uhlenbeck 과정이라
  `correlation_time` 동안 상관이 유지되고, 한 선원 주변의 모든 점이 함께 오르내립니다.
- `sample_sigma`: 샘플마다 독립인 상대 산포(모델에 없는 산란·드럼 내부 불균일).

둘 다 0이면 기존 `evaluate()`와 완전히 같은 값입니다. 데모 창의 `Field noise on/off`로
비교할 수 있습니다. 시설 씬(`facility/`)의 필드 표시는 아직 노이즈 없이
`evaluate()`를 그대로 씁니다.

## 방사선 계측기 (GM 계수관 서베이미터)

`runtime/radiation_sensor.py`의 `GeigerCounter`는 실제 펄스 계수형 계측기의 신호 경로를 따릅니다.

1. 프로브 위치의 필드 값 → 선량률: `usv_h_per_unit`(데모 보정값, 상대 단위 1 = 10 µSv/h)에
   자연 배경 `background_usv_h`를 더합니다.
2. 선량률 → 계수관 반응률: `sensitivity_cps_per_usv_h` + 관 자체 계수 `intrinsic_cps`.
3. 불감시간 손실(비마비형): 관측률 = n / (1 + n·τ).
4. 푸아송 계수: 매 스텝 `Poisson(관측률 × dt)`개의 펄스를 셉니다. 선량이 낮을수록 값이 크게 튑니다.
5. RC 레이트미터: `time_constant_s`로 평활하므로 프로브를 움직이면 표시값이 몇 초 늦게 따라옵니다.
6. 표시: 불감시간 보정, `resolution_usv_h` 단위 반올림, `max_usv_h` 초과 시 overrange,
   `alarm_usv_h` 이상이면 경보.

계측기 자체의 가우시안 오차는 전원 인가 시 정해지는 교정 오차 `gain_sigma`와
느린 이득 드리프트 `drift_sigma`입니다. 관 상수는 SBM-20급 대표값이고, 필드→선량률 보정값은
데모용 설정이지 실제 드럼의 선량률이 아닙니다.

1초(`report_period_s`)마다 `Reading`이 하나 나옵니다: `counts`, `cps`, `cpm`,
`dose_rate_usv_h`, 누적 `dose_usv`, `relative_uncertainty`, `alarm`, `overrange`,
그리고 검증용 참값 `true_dose_rate_usv_h`(실제 계측기는 알 수 없는 값).

```python
from runtime.radiation_field import FieldNoise
from runtime.radiation_sensor import DetectorConfig, GeigerCounter
from runtime.radiation_sources import prim_position

noise, detector = FieldNoise(source_sigma=0.05, sample_sigma=0.03), GeigerCounter(DetectorConfig())
# 매 스텝:
noise.step(dt)
value = noise.evaluate([prim_position(stage, probe_path)], centers, strengths)[0]
reading = detector.step(dt, value)   # 게이트가 닫힐 때만 Reading, 그 외에는 None
```

데모 씬에는 `/World/Detector` 프로브(원점이 감응점)가 있습니다. 뷰포트에서 옮기거나
`Detector -X/+X 0.25m`, `Sweep on/off`(드럼에서 0.6~3.0 m 왕복)를 쓰면 창 아래쪽 표시값이 바뀝니다.
같은 값이 프림 속성 `radiation:sensor:doseRate_uSv_h`, `cps`, `counts`, `dose_uSv`, `alarm`에도
기록되고, 경보 시 프로브의 램프가 빨갛게 바뀝니다.

왕복 측정을 CSV로 남기기 (헤드리스에서는 콘솔에도 매초 출력):

```bash
bash isaacsim/scene/launch/radiation.sh --headless --seconds 80 --sensor-sweep --seed 7 --sensor-log artifacts/radiation_sensor.csv
```

`--seed`를 주면 필드 노이즈와 계측기 난수가 고정되어 같은 결과가 반복됩니다.

`config/radiation.yaml`에서 범위, 격자 간격, 색상 범위, 연출 속도를 조절합니다.
첫 버전은 선원 반경 0.55m 안쪽의 샘플과 바닥 아래 샘플을 표시하지 않습니다.

확인용 GIF와 마지막 프레임 PNG 생성:

```bash
bash isaacsim/scene/launch/radiation.sh --headless --seconds 4.4 --record artifacts/radiation.gif
```

수치 검증 (Isaac Sim Python 환경에서):

```bash
cd isaacsim/scene
~/isaacsim/python.sh -m unittest discover -s tests -p "test_radiation*.py"
```

계측기와 노이즈의 통계 검증은 NumPy만 있으면 됩니다:

```bash
cd isaacsim/scene
python3 -m unittest discover -s tests -p test_radiation_sensor.py
```
