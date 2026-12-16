# 플랜지 볼트 체결형 320L 오버팩 (overpack_320l_flange)

속이 빈 320L 드럼 본체와 뚜껑을 M16 볼트 8개로 닫는 에셋입니다. 너트와 스터드 없이, 뚜껑 구멍에 꽂힌 볼트를 위에서 아래로 본체 플랜지의 암나사에 조입니다. 나사산은 SDF 충돌체라 실제로 맞물려 돌아갑니다(GPU PhysX 필요).

모든 파일 공통: m 단위, Z-up, 원점은 본체 바닥 중심.

| 파일 | Isaac Sim에 드래그하면 | 질량 |
|---|---|---|
| `Overpack320L_FlangeReady.usda` | 본체 + 뚜껑 + 볼트 8개가 뚜껑 구멍에 서 있는 상태(조이기 전). 보통 이 파일을 씁니다 | |
| `Overpack320L_FlangeClosed.usda` | 볼트 8개가 체결된 상태 | |
| `Overpack320L_FlangeBody.usda` | 본체만. 플랜지 Ø800 × 14 mm, PCD Ø756에 M16 암나사 구멍 8개(나사 깊이 13 mm), 내경 694 mm, H 955 mm | 56.5 kg |
| `Overpack320L_FlangeLid.usda` | 뚜껑만. 플랜지 Ø800 × 8 mm, Ø17.5 관통 구멍 8개, O링 홈, 센터링 스커트 Ø692(자리 아래 46 mm까지), 그리퍼용 칼라 Ø615(윗면이 자리 위 70 mm) | 31.8 kg |
| `M16_Bolt.usda` | 회색 M16 육각볼트 하나. 머리 24 mm × 10, 나사부 25 mm, 선단 파일럿 4 mm. 머리가 위로 가게 뒤집어(rotateX 180) 씁니다 | 0.5 kg |
| `flange_closure.json` | 제어 코드가 읽는 수치: 볼트 좌표, 높이, 피치, 회전수 | |
| `textures/` | 본체 · 뚜껑의 도장 · 마모 PBR 텍스처 (21 MB) | |

볼트 질량 0.5 kg은 실제의 10배로, 시뮬레이션 안정성을 위한 값입니다(0.05 kg에서는 2~5 kN 인발에 뚜껑이 빠졌습니다).

## 처음 한 번: NVIDIA 나사 에셋 받기
볼트와 암나사는 NVIDIA Isaac Lab Factory M16 에셋을 수정 없이 참조합니다. 이 캐시는 Git에 없어서, 받기 전에는 참조가 풀리지 않아 볼트 몸체와 나사산 충돌체가 없습니다.

```bash
~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py     # -> isaacsim/scene/assets/props/nvidia_factory/
```

## 팀 코드에서 쓰기
```python
import sys; sys.path.insert(0, "isaacsim/scene")
from pxr import UsdPhysics
from flange_closure import collision_groups

overpack = stage.DefinePrim("/World/Overpack", "Xform")
overpack.GetReferences().AddReference("isaacsim/scene/assets/overpack_320l_flange/Overpack320L_FlangeReady.usda")
UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/World/Overpack/body")).CreateRigidBodyEnabledAttr(False)   # 본체 고정
# 볼트에 닿을 수 있는 다른 것(로봇, 바닥, 그리퍼)을 충돌 그룹 Other 에 넣습니다
collision_groups.add_to_other(stage, "/World/Overpack/CollisionGroups", ["/World/Robot", "/World/Floor"])
```

- 물리 씬은 GPU dynamics, GPU broadphase, 240 Hz로 둡니다. 120 Hz는 `flange_closure/coarse_thread.py`의 굵은 나사산과 토크 감지 정지를 함께 쓸 때 검증했습니다([../../../doosan_p3020/README.md](../../../doosan_p3020/README.md)의 "빠른 설정").
- 프림 경로: 본체 `…/body`, 뚜껑 `…/lid`, 볼트 강체 `…/bolts/bolt_{0..7}/factory_bolt_loose`, 암나사 `…/body/threads/thread_{0..7}`.
- 본체를 고정하지 않은 상태(빈 드럼이 자유 강체)는 검증하지 않았습니다.
- 위 예시는 Isaac Sim 5.1에서 실행해 확인했습니다(볼트 8개가 뚜껑 구멍에 서 있고 소켓이 볼트 0 위에 내려앉음).

## 볼트를 조일 때 알아야 할 수치 (`flange_closure.json`)

| 항목 | 값 |
|---|---|
| 볼트 위치 `bolt_xy` | PCD 반지름 0.378 m, 첫 볼트 22.5°, 45° 간격 8개 |
| 나사 | M16, 피치 2 mm, 오른나사. 위에서 보아 시계 방향이 조임 |
| 볼트 머리 윗면 높이 | 풀린 상태 `loose_head_top_z` 0.990 m, 체결 `seated_head_top_z` 0.973 m |
| 이동 거리 · 회전수 | 17 mm, 8.5회전 |
| 머리 | 대변 24 mm, 높이 10 mm |

- 볼트 원점은 머리 윗면입니다. 원점이 `seated_origin_z`일 때 yaw `seated_yaw_deg`에서 나사산이 맞물리고, 2 mm 올릴 때마다 한 바퀴입니다.
- 검증된 구동 조건은 정지토크 8 N·m, 240 rpm이며 볼트가 멈추는 즉시 모터를 꺼야 합니다. 조이는 로봇과 검증 결과는 [../../../doosan_p3020/README.md](../../../doosan_p3020/README.md)에 있습니다.

## 로봇이 뚜껑을 덮을 때 (`flange_closure.json`의 `lid`)

뚜껑은 반입 라인의 ARM #2(FANUC M-900iB/700E + 방사형 갈고리 그리퍼)가 들어 덮도록 만들었습니다 (실행: `conveyor_diverter/intake_line.sh`, 볼트는 ARM #3 P3020 이 조임). 높이는 뚜껑이 본체에 앉는 면(자리) 기준입니다.

| 부분 | 치수 | 이유 |
|---|---|---|
| 칼라 `grapple` | 200L 드럼 윗부분과 같은 모양: 밴드 꼭짓점 반지름 0.3075 m(윗면 아래 15 mm), 아랫다리 끝 0.286 m(28 mm), 목 0.2835 m. 윗면이 자리 위 70 mm | 드럼을 집는 갈고리가 그대로 뚜껑을 듭니다. 윗면이 `top_local_z`인 200L 드럼으로 보고 집으면 됩니다. 갈고리 최저점이 뚜껑 플랜지 위 11 mm, 열린 갈고리 바깥면이 볼트 머리 안쪽 16 mm입니다 |
| 스커트 `skirt` | 반지름 0.346 m(본체 내경과 한쪽 1 mm), 자리 아래 26 mm까지 그대로, 46 mm에서 0.332 m로 좁아짐 | 15 mm까지 어긋나 내려와도 잡아 주고, 뚜껑에 실린 볼트 끝(자리 아래 21 mm)이 본체에 닿기 전에 중심을 맞춥니다. 안에 든 드럼 윗면보다 12 mm 위입니다 |
| 실린 볼트 `carried_bolt` | 볼트 원점이 자리 위 18 mm(머리가 뚜껑 플랜지에 얹힘), 끝이 자리 아래 21 mm | 볼트 8개를 뚜껑 구멍에 꽂은 채로 들어 옮깁니다 |
| 쌓기 `stack_pitch` | 0.092 m | 볼트를 꽂은 뚜껑을 아래 뚜껑의 칼라 위에 얹어 쌓는 간격 |

- 뚜껑 31.8 kg + 볼트 8개 4 kg = 35.8 kg입니다(ARM #2 뚜껑 계획의 상한 40 kg).
- 스커트는 중심만 맞춥니다. 볼트가 암나사를 찾으려면 뚜껑의 회전 각도도 맞아야 하고(PCD에서 약 2 mm, 0.3° 이내로 추정), 이를 맞춰 주는 핀은 없습니다.
- 이 치수는 `flange_closure/tests/test_lid_handling.py`가 그리퍼 산정값(`fanuc_m900ib700e/assets/radial_gripper/radial_gripper.json`)과 맞춰 봅니다. Isaac Sim에서 갈고리로 들어 덮는 동작은 아직 확인하지 않았습니다.

## 충돌체 구성
볼트 하나에 충돌체가 네 개 있고, 조립 USD(`Ready`, `Closed`)에 충돌 그룹이 들어 있습니다. 자세한 내용은 [../../flange_closure/README.md](../../flange_closure/README.md).

## 다시 만들기
이 폴더의 USD와 JSON, 텍스처는 생성된 파일입니다. 직접 고치지 않고 생성기의 수치를 고친 뒤 다시 만듭니다. 시드가 같으면 같은 파일이 나옵니다.

```bash
isaacsim/scene/.venv/bin/python isaacsim/scene/tools/build_flange_bolt_overpack.py    # --only body,lid,bolt,ready,closed
```

## 출처
- 본체 · 뚜껑 형상과 텍스처: `isaacsim/scene/tools/build_flange_bolt_overpack.py`로 생성. `wonjun` 브랜치의 `isaac_sim/`에서 옮김. 실제 제품 도면이 아니라 320L 오버팩 외형 치수에 볼트 플랜지를 설계해 붙인 것입니다.
- 볼트 · 암나사 나사산: NVIDIA Isaac Sim 5.1 공식 에셋 `Isaac/IsaacLab/Factory/factory_bolt_m16.usd`, `factory_nut_m16.usd` (캐시, Git 제외).
