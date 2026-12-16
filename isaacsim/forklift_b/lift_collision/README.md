# Forklift B 리프트 충돌 형상

Forklift B 리프트 링크 (포크 · 캐리지 · 운전석) 의 충돌 형상을 원본 메시 모양대로 볼록 조각으로 나눕니다. 쓰는 곳은 `forklift_b/forklift_rig.install_lift_collision_shapes` 이고, 묶음 · 기본값은 [../README.md](../README.md) 의 "리프트 충돌 형상" 에 있습니다.

![조각 미리보기](../assets/lift_collision/preview.png)

## 구성

| 파일 | 내용 |
| --- | --- |
| `build_lift_collision.py` | 생성기. `forklift_b.usd` 의 `lift/SM_Forklift_OperatorCab_B01_01` 를 읽어 `../assets/lift_collision/lift_collision.json` · `preview.png` 를 씀 |
| `tests/test_lift_collision.py` | 조각 모양 (꼭짓점 64 개 이하, 닫힌 볼록), 포크 치수, 팔레트가 들어갈 자리가 비었는지, 설치 함수가 lift 링크 좌표로 놓는지 |

## 실행

```bash
# 다시 만들기 (pxr + scipy: scene/.venv). forklift_b.usd 는 facility/cache_facility_assets.py 로 받은 사본이 기본
isaacsim/scene/.venv/bin/python isaacsim/forklift_b/lift_collision/build_lift_collision.py --usd <forklift_b.usd>
# 미리보기만 (matplotlib: 시스템 python3)
python3 isaacsim/forklift_b/lift_collision/build_lift_collision.py --preview-only
# 확인 (마지막 테스트는 pxr 가 있을 때만)
python3 -m pytest -q isaacsim/forklift_b/lift_collision/tests
```

`lift_collision.json` 은 생성 파일입니다. 고치려면 생성기를 고치고 다시 만듭니다 (2 분 정도).

## 나누는 방법

1. 메시를 붙어 있는 부품으로 나눕니다. 가장 긴 변이 6 cm 보다 작은 부품 (볼트 · 단추, 97 개) 은 빼고, 볼록 껍질이 3 L 보다 작은 부품 (손잡이 · 레버) 은 껍질 하나로 둡니다.
2. 부품마다 표면을 4 mm 간격으로 뽑고 1 cm 복셀로 채웁니다.
3. 볼록 껍질 표면이 재료에서 1.5 cm 넘게 떨어지면 (오목하면) 축에 수직인 면으로 자릅니다. 자를 자리 후보는 단면 재료 양이 크게 바뀌는 곳 (기둥 · 판 · 포크 꺾임의 가장자리) 과 가운데입니다. 한 면 또는 두 면으로 자르고, 떨어진 덩어리는 따로 셉니다. 그중 껍질 부피 합이 가장 작은 자르기를 고릅니다.
4. 이웃 조각을 합쳐도 1.5 cm 안이면 합칩니다. 12 cm 보다 작은 조각은 붙어 있는 다른 부품의 조각에 3.5 cm 까지 합칩니다. 다른 조각 안에 다 들어가는 조각은 뺍니다.
5. 조각마다 실제 표면 점의 볼록 껍질을 꼭짓점 64 개 이하로 줄입니다 (PhysX `convexHull` 한도).

결과 (2026-12-15):

- 조각 196 개이고, 부피 합은 0.156 m³ 입니다. 예전 상자 셋은 1.73 m³ 였습니다.
- 조각 표면에서 실제 메시 표면까지 가장 먼 곳은 5.4 cm 로, 조작반의 작은 부품을 껍질 하나로 둔 것입니다. 2 cm 를 넘는 조각은 45 개입니다.
- 포크 위와 두 포크 사이 (팔레트가 들어갈 자리) 에는 조각이 없습니다.

## 출처 · 라이선스

조각은 NVIDIA Isaac Sim 에셋 `Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd` 의 메시에서 계산한 볼록 껍질입니다. 원본 에셋은 저장소에 넣지 않고 수정하지 않습니다 (NVIDIA Isaac Sim 에셋 라이선스).
