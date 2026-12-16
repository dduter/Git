# drum_200l

제염(표면 오염 세척) 시뮬레이션용 200L 방사성폐기물 드럼입니다. 옆면 · 윗면 · 바닥 · 안쪽이 GeomSubset(`side`, `top`, `bottom`, `interior`)으로 나뉘고 서브셋마다 UV와 PBR 텍스처가 따로 있어, [../../drum_decon/](../../drum_decon/README.md)이 `side` · `top`의 UV 맵에 오염을 두고 Albedo를 실시간으로 다시 칠합니다.

시설 씬의 표준 드럼은 `../drum_overpack_band/`입니다. 이 에셋은 제염 시뮬레이션에서만 씁니다.

| 파일 | 내용 |
| --- | --- |
| `Drum200L_Radioactive.usda` | Ø567 몸통, 링 Ø600, 러그 포함 615, H 884 mm, 외곽 체적 221 L. 노란 에나멜, 검은 클램프 링, 아연도금 마개, 옆면 앞뒤(±X) W003 표지. 20 kg(빈 드럼, 쓰는 쪽에서 덮어씀), convex hull 충돌체. m 단위, Z-up, 원점은 바닥 중심 |
| `textures/` | 서브셋별 albedo · normal · ORM (JPG) |
| `source/drum_200l_procedural.stl` | USD를 만든 원본 형상 |
| `preview.png`, `drum_200l_front.png` | 미리보기 |

출처: `wonjun` 브랜치의 `isaac_sim/isaac_scene/assets/drum_200l/`(절차적으로 만든 에셋). 생성 스크립트(`make_drum_stl.py`, `stl_to_isaac_usd.py`)는 원본 브랜치에 있고 이 저장소에는 옮기지 않았으므로, 형상을 바꾸려면 원본 브랜치에서 다시 만들어 폴더째로 교체합니다.
