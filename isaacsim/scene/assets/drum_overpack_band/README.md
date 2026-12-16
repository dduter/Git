# 방사성폐기물 드럼 에셋: 200L 드럼 + 320L 오버팩 (nuclear_vision)

- 200L: 「200L 방사성폐기물 드럼 Isaac Sim 에셋 제원서」(MRW-PD-21-01 Rev.4 제작도면 2 기반) 대로.
  중준위/저준위 라벨, 실행 중 무작위 찌그러짐, 물리(강체·질량·콜라이더) 포함.
- 320L: 「320L 오버팩 에셋 제원 (추정)」 대로. 200L 드럼을 넣는 속이 빈 은색 통 + 따로 움직이는 덮개.

| 파일 | Isaac Sim에 드래그하면 |
|---|---|
| `assets_drums_packs.usd` | 200L 드럼 (두 에셋이 모두 이 파일 안에 있음) |
| `overpack_320L.usd` | 320L 오버팩 (위 파일을 불러오는 작은 파일) |

## 실행
```bash
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ~/isaacsim/python.sh isaacsim/scene/assets/drum_overpack_band/run_drum_scene.py
```
옵션: `--overpacks 2` 오버팩 수(기본 1), `--overpack-lid none|side|on` 오버팩 덮개(기본 side), `--count 12` 드럼 수, `--defect-ratio 0.25` 불량 비율, `--low-ratio 0.5` 저준위 비율, `--seed 3`,
`--scene 팀씬.usd` 기존 씬에 추가, `--origin x y z` 첫 드럼 위치(m), `--save 결과.usd` 씬 저장, `--headless`

이미 Isaac Sim을 켜 둔 경우: Window > Script Editor 에 `isaac_spawn_drums.py`(기본 경로 `isaacsim/scene/assets/drum_overpack_band` 또는 환경변수 `TEAM_DRUM_DIR`) 또는
`isaac_test_dent.py`(선택한 드럼 찌그러뜨리기/되돌리기)를 붙여 넣고 Run.

## 팀 코드에서 쓰기
```python
import sys; sys.path.insert(0, "isaacsim/scene/assets/drum_overpack_band")
import omni.usd
from drum_dent import spawn_drums, dent_drum, reset_drum, set_label, randomize_drum, get_defect
stage = omni.usd.get_context().get_stage()
truth = spawn_drums(stage, "isaacsim/scene/assets/drum_overpack_band/assets_drums_packs.usd", count=10, defect_ratio=0.3, seed=0)
```

## 에셋 구조 (`/Drum200L`, 단위 m, Z 위, 원점 = 바닥면 중심)
| 경로 | 내용 |
|---|---|
| (맨 위) | **강체 하나**. 몸체·덮개·밴드·라벨이 모두 한 덩어리로 움직임 (떨어지지 않음) |
| `Visual/Shell` | 몸체 옆면(외경 567) + 보강 링 3개(외경 583, 중심 z 286/591/801). **찌그러짐 적용 부분** |
| `Visual/Bottom` | 바닥 이음부(외경 585, 높이 21) + 바닥면 |
| `Visual/Top` | 밴드 V 단면(최대 외경 615, z 856~884) + 덮개(가운데 판 25 mm 오목) |
| `Visual/Lug` | 밴드 볼트 체결부. 각도는 배치할 때 랜덤 |
| `Label` | 분류 라벨 **180×120 mm**, 중심 z 0.44 m, +X 방향 (보강 링 #1·#2 사이). 중준위/저준위 글자 + **Code128 바코드** + **일련번호** |
| `Collision/*` | 볼록 조각 6개: 몸체 r283.5, 윗부분 회전체, 바닥 원판 r292.5, 보강 링 원판 r291.5 ×3 (보이지 않음) |

Variant `label`: `intermediate`(중준위) / `low`(저준위). 바꾸면 semantic class 라벨(`semantics:labels:class`)도
`drum_intermediate` / `drum_low` 로 같이 바뀜 (Replicator에서 YOLO 정답 박스용).

## 라벨과 일련번호
- 일련번호: 숫자 10자리 (예: `2026000101`), 라벨에는 `2026-000101` 로 표시. 바코드(Code128)에 같은 번호가 들어 있음
- `spawn_drums(..., serial_start=2026000001)` / `run_drum_scene.py --serial-start 2026000001`: 드럼마다 1씩 증가
- 드럼마다 라벨 그림이 에셋 폴더의 `generated_labels/` 에 만들어져 그 드럼에만 붙음 (`apply_label` 함수)
- 정답(`ground_truth.csv`)에 일련번호가 같이 저장됨 → DB 매칭 시험용으로 쓸 수 있음
- 라벨 그림은 `label_tex.py` 가 만듦 (Isaac Sim 컴퓨터에 한글 글꼴이 없어도 동작)
- 근거: 「중·저준위 방사성폐기물 인도규정」 제5조 (고유번호·분류 등 표시). 크기·배치는 공개 규격이 없어 프로젝트 가정

### 바코드 읽기 시험 결과 (간이 렌더, 1920×1080, 초점거리 24 mm)
| 카메라 거리 | 라벨 가로 | 바코드 인식 |
|---|---|---|
| 1.0 m | 약 300 px | 성공 |
| 1.5 m | 약 180 px | 성공 |
| 2.0 m | 약 130 px | 실패 |
- 바코드 막대 한 칸이 화면에서 약 2 px 이상이어야 읽힘. 사진을 확대(업스케일)해도 해상도 부족은 해결되지 않음
- 디코더: `pip install zxing-cpp` 추천 (`pyzbar` 도 가능, `sudo apt install libzbar0` 필요). 시험한 OpenCV 5.0의 내장 바코드 검출기는 이 바코드를 읽지 못했음

## 320L 오버팩 스티커
- 200L 라벨과 같은 180×120 mm, "재검출 필요" 글자, 몸통 +X 방향 중심 z 0.47 m (보강 링 #1·#2 사이). 몸통 강체의 일부라 떨어지지 않음

## 물리 (제원서 값)
- 질량: 에셋 기본 240 kg, 배치할 때 **100~380 kg 균일 랜덤** (`randomize_drum`)
- 질량 중심: z = 0.44 m 고정, 관성: 비워 둠 → PhysX가 콜라이더 형상으로 계산
- 물리 재질: 정지마찰 0.6, 동마찰 0.5, 반발 0.1
- 찌그러짐은 겉모양(`Visual/Shell`)만 바꾸고 콜라이더는 그대로 (제원서 원칙)

## 외관
- #D1AE43 (sRGB 209, 174, 67) 도장 강판, metallic 0.2, roughness 0.5 + 긁힘·때 텍스처
- 벽 두께 1.2 mm는 만들지 않음 (제원서 간략화 원칙: 바깥면만)

## 정답 기록
- 각 드럼 속성: `drum:defect` (`dented`/`none`), `drum:dent_seed`
- `ground_truth.csv`: 경로, 라벨, 불량 여부, 찌그러짐 번호, 위치, 질량, 러그 각도

## 제원서와 다르거나 정한 것
- 라벨 위치·크기(제원서 "미정"): 보강 링 #1·#2 사이에 240×160 mm로 정함
- 보강 링 단면: 제원서는 "속이 찬 링"이지만 겉모양은 상세 B처럼 둥글게 튀어나온 모양 (콜라이더는 제원서대로 원판)
- 찌그러짐: 보강 링도 같이 찌그러짐 (링만 원래 모양으로 떠 있지 않게). 라벨 위, 바닥 이음부, 밴드는 찌그러지지 않음
- 러그 크기(제원서 "확인 필요"): 폭 36 × 돌출 약 12 × 높이 22 mm로 임의로 정함, 콜라이더 없음

---

## 320L 오버팩 (`/Overpack320L`)
| 경로 | 내용 |
|---|---|
| `Body` | **강체** (29 kg). 속이 빈 은색 통: 외경 680, 높이 948, 안쪽 반지름 338.8, 보강 링 3개(외경 696, z 309/639/866), 바닥 이음부(외경 698) |
| `Body/Collision` | 바닥 원판(z 0~10 mm) + 벽 상자 32개 (안쪽 반지름 338.8 유지, 바깥으로 10 mm 두께) |
| `Lid` | **별도 강체** (6 kg). 덮개(외경 695) + 밴드 V 단면(최대 외경 713). 콜라이더는 덮개 원판 하나 |

Variant `lid`: `none`(기본, 뚜껑 연 상태·덮개 없음) / `side`(덮개를 뒤집어 -X 쪽 바닥에) / `on`(닫힘, 최상단 955)
semantic class: `overpack_320l`. 200L 드럼(최대 외경 615, 높이 884)이 안에 들어감 (안쪽 지름 677.6, 깊이 938).

### 제원서와 다르거나 정한 것
- 안쪽 바닥: 1.2 mm 판은 무거운 드럼이 뚫고 지나갈 수 있어, 바닥 콜라이더를 10 mm로 두껍게 하고 겉모양의 안쪽 바닥도 z 10 mm에 맞춤 (안쪽 깊이 948 → 938 mm)
- 공중량 35 kg을 몸통 29 + 덮개·밴드 6 으로 나눔 (덮개가 따로 움직이므로)
- 덮개의 밴드는 겉모양만, 콜라이더는 덮개 원판 (밴드 콜라이더를 넣으면 닫을 때 벽과 겹침)
- 덮개를 `on`으로 하면 몸통과 별개의 강체가 위에 얹힌 상태 (고정 아님)
