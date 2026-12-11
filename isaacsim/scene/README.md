# scene

Isaac Sim용 방사성폐기물 처리 시설 공용 에셋 및 방사선 필드 데모 디렉토리입니다. (시설 전체 36m × 20m 레이아웃과 실행기는 [facility/README.md](facility/README.md) 참조)

모든 에셋 공통: m 단위, Z-up, 원점은 바닥 중심. UsdPreviewSurface PBR 재질, 강체(RigidBody), 충돌체, 물리 재질(마찰/반발)이 포함되어 있습니다.

## 환경
```bash
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
```

## 현재 사용 에셋
| 경로 | 치수 / 내용 | 질량 | 충돌체 |
|---|---|---|---|
| `assets/drum_overpack_band/assets_drums_packs.usd` | v3 200L 밴드 드럼(몸체 Ø567, 보강 링 3개 Ø583, 밴드 V 단면 Ø615 + 체결 러그, H 884 mm, **180×120 mm 중준위/저준위 라벨 + Code128 바코드 + 10자리 고유 일련번호** `label_tex.py`, 런타임 파손·찌그러짐 `drum_dent.py`) | 기본 240 kg (배치 시 100–380 kg 랜덤) | 볼록 조각(convex piece) 6개 (몸체, 밴드 윗부분, 바닥, 보강 링 ×3) |
| `assets/drum_overpack_band/overpack_320L.usd` | v3 320L 차폐 오버팩(외경 Ø680, 밴드 Ø713, H 955 mm, 내경 677.6 mm 속이 빈 은색 통 + **`"재검출 필요"`** 스티커) + 별도 덮개 강체(`lid` variant: `none` / `side` / `on`). `assets_drums_packs.usd`의 `/Overpack320L`을 상대 경로로 참조 | 공중량 35 kg (몸통 29 + 덮개 6) | 바닥 원판 + 32각 벽 상자 + 덮개 원판 |
| `assets/wood_pallet/` | `1.36 m × 1.36 m` 무진동 산업용 4방향 슬랫 팔레트 목재 PBR 텍스처(`wood_albedo.jpg` 외) | 55 kg (시설 런타임 팔레트) | 단일 평면 데크 + 3×3 블록 콜라이더 |
| `usd/textures/` | 시설 벽체(`concrete_*`), 중량 차폐벽(`casting_*`), 에폭시 바닥(`floor_*`), 브러시드 스테인리스(`stainless_brushed_*`) 공용 PBR 텍스처 | — | — |

## 에셋 재생성 및 미리보기 렌더
```bash
# v3 200L 드럼 + 320L 오버팩 USD 재생성 (usd-core, numpy, pillow 필요)
.venv/bin/python assets/drum_overpack_band/make_drum_assets.py

# Isaac Sim 없이 USD 에셋 PBR 미리보기 이미지 렌더
.venv/bin/python tools/render_preview.py assets/drum_overpack_band/overpack_320L.usd artifacts/preview.png
```

## 방사선 필드 데모
드럼을 점 선원으로 보고 주변의 상대 세기를 계산해 Isaac Sim 화면에 점으로 표시합니다. 값은 상대 세기이며 보정된 선량률이 아닙니다. 조작법과 옵션은 [RADIATION_DEMO.md](RADIATION_DEMO.md)에 있습니다.

```bash
bash launch/radiation.sh                  # Isaac Sim이 설치된 PC에서 실행
```

| 경로 | 내용 |
|---|---|
| `launch/radiation.sh` | Isaac Sim Python으로 데모를 실행. 설치 경로는 `config/isaac.env` (기본 `$HOME/isaacsim`) |
| `scripts/radiation_demo.py` | 드럼 한 개를 새 씬에 올리고 필드를 PointInstancer 또는 DebugDraw로 표시. 드럼을 옮기면 필드가 따라감 |
| `config/radiation.yaml` | 선원 에셋(`assets/drum_overpack_band/assets_drums_packs.usd`), 선원 위치(`center_local`, 드럼 높이의 절반인 0.442 m), 1 m 기준 세기, 표시 반경·간격·색 범위 |
| `runtime/radiation_field.py` | `evaluate`(여러 선원의 세기 합산, 거리 제곱 반비례), `color_bins`(로그 색 구간), `sample_grid`(선원 주변 구형 격자) |
| `runtime/radiation_sources.py` | `source_center`: 드럼 mesh의 월드 변환을 읽어 선원 중심을 구함 |
| `tests/test_radiation_*.py` | 위 두 모듈의 단위 테스트 |

```bash
python -m unittest discover -s tests      # numpy, usd-core 필요. 이 디렉토리에서 실행
```

`--record`로 만든 GIF·PNG는 `artifacts/`에 저장되며 Git에 올리지 않습니다.
