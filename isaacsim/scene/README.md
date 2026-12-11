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
| `assets/overpack_320l_flange/Overpack320L_FlangeBody.usda` | 플랜지 볼트 체결형 320L 오버팩 본체(속이 빈 드럼). 플랜지 Ø800×14 mm, PCD Ø756에 M16 암나사 구멍 8개(나사 깊이 13 mm). 내경 694 mm, H 955 mm | 56.5 kg | 원기둥 바닥 + 32각 벽 + 구멍을 비운 플랜지 조각 + 암나사 SDF 8개 |
| `assets/overpack_320l_flange/Overpack320L_FlangeLid.usda` | 뚜껑(별도 강체). 플랜지 Ø800×8 mm, Ø17.5 관통 구멍 8개, O링 홈(EPDM), 센터링 스피곳 Ø686, 인양 핀틀 Ø70 | 23.2 kg | 볼록 조각 + 구멍마다 10각 안내면 |
| `assets/overpack_320l_flange/M16_Bolt.usda` | 회색 M16 육각볼트(머리 24 mm × 10, 나사부 25 mm, 선단 파일럿 4 mm). NVIDIA Factory M16 볼트 참조. 머리가 위로 가도록 뒤집어(rotateX 180) 사용 | 0.5 kg (시뮬레이션용) | 나사 SDF(암나사 전용) + 머리 · 축 · 파일럿 볼록체 |
| `assets/overpack_320l_flange/Overpack320L_FlangeReady.usda`, `…Closed.usda` | 본체 + 뚜껑 + 볼트 8개. `Ready`는 조이기 전(볼트가 뚜껑 구멍에 서 있음), `Closed`는 체결된 상태. 충돌 그룹 포함. `flange_closure.json`에 볼트 좌표, 높이, 피치, 회전수 | | |
| `usd/textures/` | 시설 벽체(`concrete_*`), 중량 차폐벽(`casting_*`), 에폭시 바닥(`floor_*`), 브러시드 스테인리스(`stainless_brushed_*`) 공용 PBR 텍스처 | — | — |

## 에셋 재생성 및 미리보기 렌더
```bash
# v3 200L 드럼 + 320L 오버팩 USD 재생성 (usd-core, numpy, pillow 필요)
.venv/bin/python assets/drum_overpack_band/make_drum_assets.py

# Isaac Sim 없이 USD 에셋 PBR 미리보기 이미지 렌더
.venv/bin/python tools/render_preview.py assets/drum_overpack_band/overpack_320L.usd artifacts/preview.png

# 플랜지 볼트 체결형 320L 오버팩 재생성 (NVIDIA Factory 캐시가 먼저 있어야 함, 아래 참고)
.venv/bin/python tools/build_flange_bolt_overpack.py           # --only body,lid,bolt,ready,closed
```

## 플랜지 볼트 체결형 320L 오버팩
너트 없이 볼트만 위에서 아래로 조이는 뚜껑 구조입니다. 에셋 사용법은 [assets/overpack_320l_flange/README.md](assets/overpack_320l_flange/README.md), 충돌 그룹은 [flange_closure/README.md](flange_closure/README.md), 볼트를 조이는 로봇과 검증은 [../doosan_p3020/README.md](../doosan_p3020/README.md)에 있습니다. 시설 씬의 표준 오버팩은 여전히 `assets/drum_overpack_band/overpack_320L.usd`이고, 이 에셋은 시설 씬에 아직 쓰이지 않습니다.

| 경로 | 내용 |
|---|---|
| `assets/overpack_320l_flange/` | 위 표의 USD 5개, `flange_closure.json`, `textures/`. `tools/build_flange_bolt_overpack.py`가 생성한 파일이라 직접 고치지 않음 |
| `tools/build_flange_bolt_overpack.py` | 생성기. `tools/container_parts.py`(회전체 · 불리언 · 충돌체), `usdkit.py`(USD 쓰기), `cylasset.py` · `texgen.py`(도장 · 마모 PBR 텍스처)를 씀. 시드가 같으면 같은 파일이 나옴 |
| `flange_closure/collision_groups.py` | 충돌 그룹 정의. 볼트의 SDF 나사 메시는 암나사하고만 충돌하고, 소켓 · 뚜껑 · 바닥은 볼트의 볼록 머리와 축에 닿음 (NVIDIA Franka Nut and Bolt 데모와 같은 방식) |
| `flange_closure/cache_assets.py` | NVIDIA 공식 에셋을 받아 `assets/props/nvidia_factory/`, `assets/sensors/nvidia_realsense/`에 둠 (Git 제외) |
| `flange_closure/tests/` | 충돌 그룹과 생성된 에셋의 단위 테스트 (`usd-core`, `pytest`) |

```bash
~/isaacsim/python.sh flange_closure/cache_assets.py            # 처음 한 번. 이 디렉토리에서 실행
.venv/bin/python -m pytest -q flange_closure/tests             # usd-core, pytest 필요
```

- 볼트와 암나사는 NVIDIA Isaac Lab Factory M16 에셋(`factory_bolt_m16.usd`, `factory_nut_m16.usd`)을 수정 없이 참조합니다. 암나사는 Factory 너트의 SDF 충돌체를 뒤집어 플랜지 안에 고정한 것입니다. SDF 나사 접촉에는 GPU PhysX가 필요합니다.
- 볼트는 뒤집힌 상태로, 원점(머리 윗면)이 `seated_origin_z`일 때 yaw `seated_yaw_deg`에서 나사산이 맞물립니다. 2 mm 올릴 때마다 한 바퀴입니다.
- `FlangeReady/Closed.usda`에는 충돌 그룹이 들어 있습니다. 장면에 로봇을 더할 때는 `collision_groups.add_to_other(stage, '<조립 경로>/CollisionGroups', ['/World/Robot'])`로 `Other` 그룹에 넣습니다. 그룹이 아예 없을 때와 비교해 로봇이 볼트 2개를 조이는 동안 물리 스텝이 14.2 → 10.8 ms로 줄었습니다.
- 뚜껑은 따로 `Lid` 그룹이라 암나사 윗면에 계속 얹힙니다. 이걸 빼면 8개 동시 체결 후 1개가 풀리지 않았습니다.
- 볼트 질량 0.5 kg은 실제의 10배입니다. 0.05 kg에서는 240 Hz, 솔버 32회 조건에서 2~5 kN 인발에 뚜껑이 빠졌습니다.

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
