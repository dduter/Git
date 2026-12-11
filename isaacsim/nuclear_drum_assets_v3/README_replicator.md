# Replicator → YOLOv8n (200L 드럼 중준위/저준위)

이 파일들은 `drum_assets` 폴더 안에 같이 있어야 함 (`assets_drums_packs.usd`, `drum_dent.py` 와 같은 폴더).

## 1단계: 학습 이미지 900장 만들기 (Isaac Sim, GPU 노트북)
```bash
cd ~/isaacsim
./python.sh ~/Downloads/drum_assets/replicator_drums.py --headless --out ~/drum_rep
```
- 640×640, 900장 (`--frames` 로 바꿈). 50장마다 진행 상황과 남은 시간이 출력됨
- 처음엔 `--frames 20` 으로 짧게 돌려서 `~/drum_rep/rgb_0000.png` 가 제대로 나오는지 먼저 확인할 것
- 화면을 보면서 돌리고 싶으면 `--headless` 를 빼면 됨 (더 느림)

매 장면마다 무작위로 바뀌는 것 (`rep_scene.py` 맨 위에서 범위 조절):
| 항목 | 범위 |
|---|---|
| 카메라 | 거리 1.4~3.0 m, 높이 0.8~2.5 m, 방향 360°, 초점거리 24 mm (화각 약 47°) |
| 드럼 | 1~6개 (카메라 시야에 맞춰), 줄지어 놓고 앞뒤로 흩뜨림 |
| 라벨 방향 | **카메라 쪽 ±60° 안** (라벨이 안 보이는 드럼은 만들지 않음) |
| 라벨 종류 | 중준위/저준위 반반 |
| 찌그러짐 | 30% |
| 방해 물체 | 320L 오버팩(40%), 회색 상자 0~3개 — 정답에는 안 들어감 |
| 조명·바닥 | 밝기, 방향, 색온도, 바닥 색 |

결과: `rgb_XXXX.png`, `bounding_box_2d_tight_XXXX.npy`, `bounding_box_2d_tight_labels_XXXX.json`,
`meta/frame_XXXX.json` (드럼별 라벨·찌그러짐·라벨 각도·카메라 위치 기록)

## 2단계: YOLO 형식으로 변환 (일반 파이썬)
```bash
cd ~/Downloads/drum_assets
python3 convert_to_yolo.py --src ~/drum_rep --dst ~/drum_yolo
```
→ `~/drum_yolo/images/{train,val}`, `labels/{train,val}`, `data.yaml` (학습 720장 / 검증 180장)
클래스: `0 drum_intermediate`, `1 drum_low`

## 3단계: 학습 + 평가 (GPU)
```bash
pip install ultralytics
python3 train_yolo.py train --data ~/drum_yolo/data.yaml
python3 train_yolo.py eval  --data ~/drum_yolo/data.yaml
```
- 결과 모델: `runs_drum/train/weights/best.pt`, 평가 숫자: `results.json`
- 드럼 단위 정확도 = 정답 드럼마다 가장 확신 높은 검출의 클래스가 맞았는지
- 좌우 뒤집기 증강은 끔 (글자가 거울처럼 뒤집히지 않게)

## 문제가 생기면
- 1단계에서 에러: 터미널 마지막 30줄을 보내 주세요 (Isaac Sim 버전에 따라 Replicator 함수 이름이 조금 다를 수 있음)
- 사진은 나오는데 정답 박스가 비어 있음: 드럼을 선택하고 Semantics 창에서 `class: drum_intermediate` 가 보이는지 확인
