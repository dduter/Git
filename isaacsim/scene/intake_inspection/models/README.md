# models: 드럼 손상 이상 탐지 모델

> 코드는 `ros2_ws/src/drum_vision/drum_vision/anomaly/` 로 옮겼습니다 (Isaac Sim 쪽과 검사 서버 도커 이미지가 같은 코드를 씀).
> 이 폴더의 `.py` 는 그것을 같은 이름으로 다시 내보내고, `__init__.py` 가 가중치 폴더(`weights/`)를 라이브러리에 알려 줍니다.
> 아래 설명의 파일 이름은 라이브러리 쪽 파일과 같습니다. `load.py`(로드 확인 스크립트)와 라이선스 사본은 여기 그대로 둡니다.

정상 드럼만으로 기준을 만들고(`fit`), 새 영상의 이상 점수와 이상 맵을 내는(`score`) 세 가지 모델입니다.
원 저장소에서 탐지에 필요한 핵심만 옮기고, 벤치마크 데이터셋·평가·시각화·실험용 옵션은 뺐습니다.

| 모델 | 파일 | 입력 | 백본(기본값) | 정상 기준 |
| --- | --- | --- | --- | --- |
| AnomalyDINO | `anomalydino.py` | RGB | DINOv2 ViT-S/14, 448 px | 정상 패치 특징 메모리 + 최근접 코사인 거리 |
| SubspaceAD | `subspacead.py` | RGB | DINOv2 ViT-L/14 (register), 448 px | 정상 패치 특징의 PCA 부분공간 + 복원 잔차 |
| CFM | `cfm/` | RGB + 점 맵(xyz) | DINO ViT-B/8 + Point-MAE, 224 px | 2D↔3D 특징 매핑 MLP 2개(정상 데이터로 학습) |

백본은 `backbone.py` 하나로 불러옵니다(timm). `Backbone("dinov3_vits16")`처럼 이름만 바꾸면 DINOv3로 교체됩니다.

## 실행

저장소 루트에서 실행합니다. `models.sh`는 `isaacsim/scene`으로 옮겨 가서 실행하므로 모듈 이름은 `intake_inspection.models.…`입니다.

```bash
isaacsim/scene/intake_inspection/models.sh --setup                               # .venv-models 생성, timm 설치 (torch는 Isaac 번들 그대로)
isaacsim/scene/intake_inspection/models.sh -m intake_inspection.models.load      # 가중치를 models/weights에 받고 세 모델을 로드·동작 확인
isaacsim/scene/intake_inspection/models.sh -m intake_inspection.models.load --dinov3 --out isaacsim/scene/artifacts/intake_inspection/maps   # DINOv3 백본 포함, 이상 맵 저장
```

가중치는 `models/weights/`(Git 제외, 약 2.9 GB)에 저장됩니다. 첫 다운로드 때 Isaac 번들의 오래된 `filelock`
때문에 `UnixFileLock ... _context` 경고가 여러 번 찍히지만 다운로드와 로드에는 영향이 없습니다.

## 사용

```python
from intake_inspection.models import AnomalyDINO, SubspaceAD, CFM      # isaacsim/scene 이 sys.path 에 있을 때

model = AnomalyDINO().fit(normal_images)          # H x W x 3 uint8 RGB 목록, masks=[...]로 드럼 영역 지정 가능
result = model.score(image, mask=None)            # result.score, result.map (H x W), result.patches
model.save("drum.pt"); AnomalyDINO().load("drum.pt")

cfm = CFM()
cfm.fit([(rgb, xyz), ...], epochs=50)             # xyz: rgb와 정렬된 H x W x 3 점 맵, 점이 없는 픽셀은 0
result = cfm.score(rgb, xyz)
```

점수의 크기는 모델과 백본마다 다르므로 임계값은 구성별로 정상 영상의 점수 분포에서 따로 정해야 합니다.

## 원본과 달라진 점

- 공통: 백본을 timm으로 통일했고, 전경 마스크는 원본의 자동 추정 대신 호출자가 넘깁니다(시뮬레이션에서는 분할 결과를 그대로 쓸 수 있음). 회전 증강은 뺐습니다(드럼은 항상 세워져 있으므로 필요하면 다른 시점 영상을 더 넣습니다).
- AnomalyDINO: faiss 대신 torch로 정확한 최근접 탐색을 합니다.
- SubspaceAD: 원본 few-shot 설정은 ViT-G/14, 672 px입니다. 여기 기본값은 노트북 GPU에 맞춘 ViT-L/14, 448 px입니다. 이상 맵은 입력 해상도로 돌려줍니다.
- CFM: 특징 추출기를 eval 모드로 고정했습니다. 원본은 학습 모드로 남아 있어 Point-MAE의 batch norm과 drop-path가 켜져 있습니다. 컴파일이 필요한 `pointnet2_ops`와 `wandb`는 제거했습니다. xyz 값은 원본처럼 스케일 조정 없이 Point-MAE에 들어가므로 학습과 추론에서 단위를 같게 유지해야 합니다.

## 라이선스

- AnomalyDINO, SubspaceAD: Apache-2.0 (`licenses/`).
- CFM: 연구·교육 목적 전용, 상업적 이용 금지 (`cfm/LICENSE.txt`). 재배포 허용 조항이 명시되어 있지 않으므로 공개 저장소에 올리기 전에 확인이 필요합니다.
- 가중치: DINO·DINOv2는 Apache-2.0, DINOv3는 Meta의 DINOv3 License, Point-MAE는 원 저장소(Pang-Yatian/Point-MAE)의 조건을 따릅니다.

## 확인된 범위

`models.load`는 정상 정면 렌더 1장으로 기준을 만들고, 그 영상에 균열을 그려 넣은 합성 결함에 각 모델이 반응하는지만 봅니다.
실제 손상 드럼에서의 검출 성능은 아직 측정하지 않았습니다.
