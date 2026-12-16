# 드럼 라벨 판독기 사용법

드럼 사진에서 라벨을 찾아 **중준위/저준위**, **바코드**, **일련번호**를 읽고, DB와 비교해서 **통과 / 이상 / 다시 찍기**를 판정합니다.
OpenCV만 씁니다 (GPU, YOLO 필요 없음).

---

## 1. 파일

모두 **같은 폴더**에 있어야 합니다 (드럼 에셋 폴더, `drum_dent.py`가 있는 곳).

| 파일 | 하는 일 | 실행 방법 |
|---|---|---|
| `label_reader.py` | 판독기 본체 | 일반 `python3` |
| `isaac_capture_labels.py` | Isaac Sim에서 시험 사진 찍기 | Isaac Sim의 `./python.sh` |
| `check_label_shots.py` | 찍은 사진을 판독하고 결과표 보여 주기 | 일반 `python3` |

판독기가 쓰는 기준 그림은 에셋의 `textures/` 폴더에 있는 4개입니다 (자동으로 찾음):
`label_base_intermediate.png`, `label_base_low.png`, `op320_sticker_albedo.png`, `label_digits.png`

아래 설명에서는 에셋 폴더를 이렇게 부릅니다. 각자 컴퓨터의 위치로 바꿔 주세요.
```bash
DRUM=~/cobot3_ws/rokey_project_b1_pjt3/isaacsim/scene/assets/drum_overpack_band
```
(터미널에 이 줄을 먼저 붙여 넣으면 아래 명령어를 그대로 쓸 수 있습니다. 터미널을 새로 열면 다시 붙여 넣기)

---

## 2. 설치 (처음 한 번만, 일반 터미널)

```bash
sudo apt install python3-opencv python3-numpy
pip install --user --break-system-packages --no-deps zxing-cpp
```

확인:
```bash
python3 -c "import cv2, zxingcpp, numpy; print(cv2.__version__, numpy.__version__, 'OK')"
```
`4.6.0 1.26.4 OK` 처럼 나오면 성공.

> ⚠ `pip install numpy` 나 `pip install opencv-python` 은 하지 마세요. 새 numpy(2.x)가 들어와 ROS2의 `cv_bridge`가 깨질 수 있습니다.
> `pip install` 이 `externally-managed-environment` 에러로 막히는 것은 정상입니다 (Ubuntu 24.04). 위 명령어를 쓰면 됩니다.

Isaac Sim 쪽(`./python.sh`)은 따로 설치할 것 없습니다.

---

## 3. 빠르게 해 보기: Isaac Sim에서 찍고 → 판독

### ① 사진 찍기 (Isaac Sim이 자동으로 켜졌다 꺼짐)
```bash
cd ~/isaacsim
./python.sh $DRUM/isaac_capture_labels.py --out ~/label_shots
```
- 드럼 4개(중준위 2, 저준위 2)를 한 줄로 놓고, 드럼마다 거리 0.8 / 1.2 / 1.6 / 2.2 m × 각도 0 / 30 / 50°로 찍음 → 48장 + 전체를 멀리서 1장
- Isaac Sim 창이 뜨고 카메라가 돌아가며 찍는 게 보임. 창 없이 찍으려면 끝에 `--headless`
- 찌그러짐은 기본으로 꺼져 있음 (라벨 시험용). 켜려면 `--defect-ratio 0.3`
- 끝나면 `~/label_shots/` 에 생기는 것:
  - 사진 49장 (`shot_01_0.8m_+0deg.png` …)
  - `ground_truth.csv`: 드럼 정보 = 시험용 DB
  - `shots.csv`: 사진마다 어떤 드럼을 어떻게 찍었는지
- 마지막에 나오는 `[Warning] ... already released` 는 꺼질 때 나오는 정상 메시지

### ② 판독하고 결과 보기 (일반 터미널)
```bash
python3 $DRUM/check_label_shots.py ~/label_shots
```
마지막에 결과표가 나옵니다 (칸마다 드럼 4개 결과):
```
거리 \ 각도        0°      30°      50°
   0.8 m         OOOO     OOOO     OOOO
   1.2 m         OOOO     OOOO     RRRR
   1.6 m         OOOO     OOOO     RRRR
   2.2 m         RRRR     RRRR     RRRR
맞게 통과 28/48,  틀림 0
```
| 기호 | 뜻 |
|---|---|
| O | 번호를 읽고 DB와 맞게 통과 |
| R | 라벨은 찾았지만 번호를 확실히 못 읽음 → 다시 찍기 |
| - | 라벨을 못 찾음 |
| X | 틀린 판정 (나오면 담당자에게 알려 주세요) |

판정을 표시한 사진: `~/label_shots/check/` (초록 통과, 빨강 이상, 파랑 다시 찍기, 주황 재검출 스티커)

---

## 4. 팀 씬에서 찍기

```bash
cd ~/isaacsim
./python.sh $DRUM/isaac_capture_labels.py --out ~/label_shots_team \
    --scene ~/팀씬폴더/팀씬.usd --origin 2.0 -1.0 0
```
- 팀 씬의 조명·벽·바닥 그대로 찍음 (기본 조명은 넣지 않음)
- `--origin`: 시험 드럼 4개를 놓을 빈자리 (m). 여기서 +y 방향으로 1.3 m 간격 한 줄, 카메라는 +x 쪽에서 찍음 → 그 자리 +x 쪽으로 2.5 m쯤 비어 있어야 함
- 시험 드럼은 `/World/LabelTestDrums` 에 따로 들어가서 팀 씬 물체는 안 건드림
- 씬이 Z-up이 아니거나, 단위가 m가 아니거나, 조명이 없으면 ⚠ 경고가 나옴

판독은 똑같이:
```bash
python3 $DRUM/check_label_shots.py ~/label_shots_team
```

### 찍기 옵션
| 옵션 | 뜻 | 기본값 |
|---|---|---|
| `--out 폴더` | 사진 저장 폴더 | `~/label_shots` |
| `--count 4` | 드럼 개수 | 4 |
| `--dists 0.8 1.2 1.6 2.2` | 카메라~라벨 거리 (m) | 0.8 1.2 1.6 2.2 |
| `--angles 0 30 50` | 라벨을 비스듬히 보는 각도 (°) | 0 30 50 |
| `--cam-down 10` | 카메라가 내려다보는 각도 (°) | 10 |
| `--res 1280 720` | 사진 크기 | 1280 720 |
| `--focal 24` | 렌즈 초점거리 (mm) | 24 |
| `--low-ratio 0.5` | 저준위 비율 | 0.5 |
| `--defect-ratio 0` | 찌그러진 드럼 비율 | 0 |
| `--serial-start 2026000001` | 첫 드럼 일련번호 | 2026000001 |
| `--scene 파일.usd` | 팀 씬 열기 | 새 씬 |
| `--origin x y z` | 시험 드럼 위치 (m) | 0 0 0 |
| `--headless` | 창 없이 실행 | 창 켬 |

---

## 5. 내 사진으로 판독하기 (판독기만 쓰기)

```bash
python3 $DRUM/label_reader.py 사진.png --db DB.csv
python3 $DRUM/label_reader.py 사진폴더/ --db DB.csv --out 결과폴더 --save-crops
```
- 결과: `결과폴더/` 에 판정 표시한 사진 + `results.json` (기본 폴더: `label_results`)
- `--save-crops`: 펼친 라벨 그림도 저장 (문제 확인용)
- 터미널 출력 예:
  ```
  shot_01_0.8m_+0deg.png: PASS   번호=2026000001  종류=중준위  (라벨 323px) 중준위 확인
  ```

### DB 파일 (CSV)
`serial`, `label` 두 열이 있으면 됩니다. `label` 은 `intermediate`(중준위) 또는 `low`(저준위).
```
serial,label
2026000001,intermediate
2026000002,low
```
드럼 배치 코드(`spawn_drums`, `run_drum_scene.py`, `isaac_capture_labels.py`)가 만드는 `ground_truth.csv` 를 그대로 쓸 수 있습니다.

### 이상 판정 시험해 보기
`ground_truth.csv` 를 복사해서 일부를 바꾼 뒤 그 파일을 `--db` 로 주면 됩니다.
- 어떤 드럼의 `label` 을 반대로 바꾸기 → 그 드럼은 `MISMATCH`
- 어떤 드럼 줄을 지우기 → 그 드럼은 `UNREGISTERED`

### 다른 코드에서 쓰기 (ROS2 노드 등)
```python
import sys, cv2
sys.path.insert(0, "/home/rokey/.../drum_overpack_band")   # label_reader.py 가 있는 폴더
import label_reader as LR

T = LR.Templates(LR.default_tex_dir())     # 기준 그림 (한 번만)
db = LR.load_db("ground_truth.csv")        # DB (한 번만)

bgr = cv2.imread("사진.png")               # 또는 카메라 이미지 (BGR)
for r in LR.read_labels(bgr, T, db):
    print(r["status"], r["serial"], r["kind"], r["reason"])
```
`r` 안의 값:
| 키 | 뜻 |
|---|---|
| `status` | 판정 (아래 표) |
| `serial` | 최종 번호 (못 읽으면 `None`) |
| `kind` | 라벨 종류 `intermediate` / `low` / `recheck` / `unknown` |
| `barcode`, `digits` | 바코드로 읽은 번호, 숫자로 읽은 번호 |
| `label_px` | 사진 속 라벨 가로 크기 (px) |
| `box`, `quad` | 사진 속 라벨 위치 (사각형 / 꼭짓점 4개) |
| `reason` | 판정 이유 (한국어) |

---

## 6. 판정 결과

| 판정 | 뜻 | 색 |
|---|---|---|
| `PASS` | DB에 있고 종류도 같음 → 통과 | 초록 |
| `MISMATCH` | 번호는 DB에 있는데 종류가 다름 → 이상 | 빨강 |
| `UNREGISTERED` | DB에 없는 번호 → 이상 | 빨강 |
| `CODE_CONFLICT` | 바코드 번호와 숫자가 다름 → 이상 | 빨강 |
| `RECHECK` | 320L 오버팩 "재검출 필요" 스티커 | 주황 |
| `RETAKE` | 라벨은 찾았지만 번호를 확실히 못 읽음 → 가까이 가서 다시 찍기 | 파랑 |

**애매하면 추측하지 않고 `RETAKE`** 를 냅니다. 숫자는 두 가지 방법(원통 펴기 / 평면 펴기)으로 읽어서 **둘이 같을 때만** 믿습니다.

---

## 7. 어디까지 읽히나 (Isaac Sim 시험 결과)

1280×720, 24 mm 렌즈, 기본 장면 조명, 48장 기준:

| 조건 | 결과 |
|---|---|
| **거리 1.6 m 이내 + 라벨 정면에서 30° 이내** | **32/32 통과** |
| 50°로 비스듬함 | 0.8 m에서만 통과 |
| 2.2 m | 전부 다시 찍기 (라벨이 너무 작음) |
| 틀린 판정 | **0** |

→ 로봇은 ① 멀리서 찍어 라벨 위치를 찾고 ② 그 드럼 앞 1.6 m 이내(여유 있게 약 1 m), 정면 30° 이내로 가서 다시 찍으면 됩니다.
카메라가 다르면(해상도·렌즈) 거리는 달라지지만, **사진 속 라벨 가로가 약 160px 이상**이면 읽힌다고 보면 됩니다.

---

## 8. 자주 나는 문제

| 증상 | 해결 |
|---|---|
| `can't open file '.../check_label_shots.py'` | 지금 터미널 위치에 파일이 없음. 파일 경로를 전부 쓰거나(`$DRUM/check_label_shots.py`) 그 폴더로 `cd` |
| `can't find '__main__' module in '...폴더'` | `./python.sh` 뒤에 폴더만 씀. `.py` 파일 이름까지 쓰기 |
| `.python.sh: command not found` | `./python.sh` (점 다음 슬래시) 이고, `~/isaacsim` 폴더에서 실행 |
| `externally-managed-environment` | 2번 설치 방법대로 |
| `기준 그림이 없음: .../label_base_intermediate.png` | `textures/` 폴더를 못 찾음 → `--tex 텍스처폴더경로` 추가 |
| `에셋(assets_drums_packs.usd)을 못 찾음` | `--asset .usd파일경로` 추가 |
| 사진이 까맣게 나옴 | 팀 씬에 조명이 없음 → 팀원에게 확인, 또는 `--scene` 빼고 기본 씬으로 |
| 결과에 X(틀림)가 나옴 | 그 사진 원본과 터미널 출력을 판독기 담당에게 전달 |

### 값 조정 (보통은 안 건드림)
`label_reader.py` 맨 위:
| 값 | 기본 | 뜻 |
|---|---|---|
| `LABEL_MIN_SCORE` | 0.55 | 라벨처럼 생겼는지 기준. 라벨을 못 찾으면 낮추고, 엉뚱한 걸 찾으면 높임 |
| `DIGIT_MIN_MARGIN` | 0.085 | 숫자 판독 확신 기준. 낮추면 더 많이 읽지만 잘못 읽을 위험 증가 |
| `MIN_READ_PX` | 150 | 이보다 작은 라벨은 "가까이 가서 다시 찍기" 메시지 |

속도: 1280×720 한 장에 약 0.4초. 사진 한 장씩 판정하는 데는 충분하고, 실시간 영상에는 느립니다.
