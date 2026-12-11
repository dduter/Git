# scene

Isaac Sim용 방사성폐기물 용기 씬. 참조 시트: 200L 표준 드럼 / 320L 오버팩 / HIC / 16-pack 콘크리트 처분용기.

모든 에셋 공통: m 단위, Z-up, 원점은 바닥 중심. UsdPreviewSurface PBR 재질(albedo sRGB + ORM[R=AO, G=roughness, B=metallic] + OpenGL 노멀맵).
강체(RigidBody), 충돌체, 물리 재질(마찰/반발)이 들어 있습니다.

## 환경
```
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

## 에셋
| 경로 | 치수 / 내용 | 질량 | 충돌체 |
|---|---|---|---|
| `assets/drum_200l/Drum200L_Radioactive.usda` | Ø567 몸통, 링 Ø600, 러그 포함 615, H 884 mm, 외곽 체적 221 L. 노란 에나멜, 검은 클램프 링, 아연도금 마개, 옆면 앞뒤(±X) W003 표지 | 20 kg (빈 드럼) | convex hull |
| `assets/overpack_320l/Overpack320L.usda` | 굴림 링 Ø713, H 955 mm, 내경 694 mm, 내부 356 L, 개방형 | 38 kg | 원기둥 바닥 + 32각 벽 |
| `assets/overpack_320l/Overpack320L_Lid.usda` | Ø728 레버링 뚜껑 (별도 강체) | 6.5 kg | convex hull |
| `assets/hic/HIC_750L.usda` | 본체 Ø1000, 플랜지 Ø1104, 러그 포함 H 1344 mm, 내부 약 750 L. 주철 도장 본체, 스테인리스 선반가공 뚜껑, M30×24 / M16×8 볼트, 인양 러그, 경고 라벨 | 1400 kg | convex hull ×2 |
| `assets/concrete_container_16/ConcreteContainer16.usda` | 2.73 × 2.73 × 1.14 m, 벽 0.12 m, 내부 2.49 × 2.49 × 0.94 m, 포크리프트 포켓, 코너 캐스팅, 모따기 | 4937 kg (2.06 m³ × 2400) | 박스 14개 |
| `assets/drum_overpack_band/assets_drums_packs.usd`, `overpack_320L.usd` | 팀원 제작 200L 밴드 드럼(밴드 V 단면 Ø615, 러그, 보강 링 3개, 중준위/저준위 라벨 variant, 런타임 찌그러짐)과 속이 빈 320L 오버팩 + 별도 덮개. 텍스처 · 생성 · 배치 스크립트와 README 동봉. `overpack_320L.usd`는 `assets_drums_packs.usd`를 상대 경로로 참조 | 드럼 기본 240 kg (배치 시 100–380 kg 랜덤) | 볼록 조각(convex piece) 6개 (몸체, 밴드 V 단면 윗부분, 바닥, 보강 링 ×3) |
| `usd/radwaste_lineup.usda` | 위 용기들을 참조 시트처럼 일렬 배치. 오버팩 안에 드럼 1, 뚜껑은 기대어 세움, 콘크리트 용기에 드럼 4×4. 드럼은 instanceable. 물리 씬, 바닥, Dome/Distant 조명, `Camera_Hero` | | |

### 손상 드럼 (`assets/drum_200l_damaged/`, 바이너리 `.usd`, 원본 형상과 같은 단면을 6 mm 간격으로 재샘플링한 12만 삼각형)
| 파일 | 손상 | 최대 변위 | 결과 |
|---|---|---|---|
| `Drum200L_Damaged_DentSide.usd` | 지게차 포크 충돌: 하단 링 높이에 바닥이 평평한 깊이 38 mm 찍힘 + 주름, 반대편에 둥근 찍힘 | 42 mm | 220 L |
| `Drum200L_Damaged_CrushedTop.usd` | 모서리로 낙하: 테두리가 직선으로 눌려 내려앉음, 뚜껑 가장자리 휨, 아래쪽 주름 | 86 mm | 219 L |
| `Drum200L_Damaged_Buckled.usd` | 적재 하중 과다: 링 사이 5엽 다이아몬드 좌굴, 높이 884 → 844 mm, 상부 약 3° 기울어짐 | 76 mm | 209 L |
| `Drum200L_Damaged_Squashed.usd` | 측면 압착: 단면이 타원으로 찌그러짐, +X면(표지 쪽)이 평평하게 눌림 | 102 mm | 205 L |

- `source/*.stl`: 변형된 mesh (mm).
- `usd/drum_damage_lineup.usda`: 정상 드럼과 손상 드럼 4개를 나란히 배치한 씬.
- UV는 변형 전 형상 기준이라 도장이 금속과 함께 변형됩니다. 주름과 찍힘 가장자리(꺾임각 변화, 늘어남)에 도장 균열·박리, 긁힘, 먼지가 집중됩니다.
- 재생성: `tools/make_damaged_drums.py` (`--only DentSide,Buckled` 등). 변형 함수는 같은 파일의 `dent_side`, `crushed_top`, `buckled`, `squashed`입니다.

각 에셋 폴더의 `*.preview.png`, `usd/radwaste_lineup.preview.png`, `assets/drum_200l/drum_200l_front.png`는
USD를 직접 읽어 `tools/render_preview.py`로 렌더한 확인용 이미지입니다(Isaac Sim 렌더가 아님).

## 다시 만들기
```
cd tools
../.venv/bin/python make_drum_stl.py ../assets/drum_200l/source/drum_200l_procedural.stl
../.venv/bin/python stl_to_isaac_usd.py ../assets/drum_200l/source/drum_200l_procedural.stl ../assets/drum_200l
../.venv/bin/python build_containers.py            # --only overpack,hic,concrete
../.venv/bin/python build_scene.py
../.venv/bin/python render_preview.py ../usd/radwaste_lineup.usda out.png --mode scene \
    --views "hero:7.4,2.2,3.9:0,2.75,0.45:37.3"
```

## 다운로드한 드럼 STL 변환
```
../.venv/bin/python stl_to_isaac_usd.py 받은파일.stl ../assets/drum_200l_dl   # 단위/축 자동, 높이 884 mm
#   --flip  --up x|y|z  --diameter 0.585      축/스케일 보정
#   --wear 0.45 --dirt 0.45 --rust 0.15       사용감 (0 = 새것)
#   --paint E9AE16  --symbol-style trefoil  --symbol 0.22  --ring-band 0 (링 없는 모델)
#   --mass 300                                 충전된 폐기물 드럼
```

## 메모
- 텍스처는 전부 절차적으로 생성합니다(재현 가능, `--seed`). 마모와 오염 위치는 메시 단면 형상에서 계산합니다
  (돌출부 = 도장 마모, 오목부 = 먼지/AO).
- Isaac Sim 안에서 직접 확인하지는 않았습니다. 조명 세기(Dome 1000, Distant 3000)는 Isaac Lab 예제의 일반값이니 노출에 맞게 조정하세요.
- 드럼 질량 20 kg은 빈 드럼 기준입니다. 씬에서 충전 드럼으로 쓰려면 각 드럼의 `physics:mass`를 덮어쓰세요(통상 200–400 kg).

## 방사선 필드
드럼을 점 선원으로 보고 주변의 상대 세기를 계산해 Isaac Sim 화면에 점으로 표시합니다. 값은 상대 세기이며 보정된 선량률이 아닙니다. 조작법과 옵션은 [RADIATION_DEMO.md](RADIATION_DEMO.md)에 있습니다.

```
bash launch/radiation.sh                  # Isaac Sim이 설치된 PC에서 실행
```

| 경로 | 내용 |
|---|---|
| `launch/radiation.sh` | Isaac Sim Python으로 데모를 실행. 설치 경로는 `config/isaac.env` (기본 `$HOME/isaacsim`) |
| `scripts/radiation_demo.py` | 드럼 한 개를 새 씬에 올리고 필드를 PointInstancer 또는 DebugDraw로 표시. 드럼을 옮기면 필드가 따라감 |
| `config/radiation.yaml` | 선원 에셋(`assets/drum_200l/Drum200L_Radioactive.usda`), 선원 위치(`center_local`, 드럼 높이의 절반인 0.442 m), 1 m 기준 세기, 표시 반경·간격·색 범위 |
| `runtime/radiation_field.py` | `evaluate`(여러 선원의 세기 합산, 거리 제곱 반비례), `color_bins`(로그 색 구간), `sample_grid`(선원 주변 구형 격자) |
| `runtime/radiation_sources.py` | `source_center`: 드럼 mesh의 월드 변환을 읽어 선원 중심을 구함 |
| `tests/test_radiation_*.py` | 위 두 모듈의 단위 테스트 |

```
python -m unittest discover -s tests      # numpy, usd-core 필요. 이 디렉토리에서 실행
```

`--record`로 만든 GIF·PNG는 `artifacts/`에 저장되며 Git에 올리지 않습니다.
