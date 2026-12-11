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
아닙니다. 물리적 선량률 보정, 재질 차폐 및 산란 계산은 포함하지 않습니다.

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
