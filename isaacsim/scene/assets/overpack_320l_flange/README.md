# 플랜지 볼트 체결형 320L 오버팩 (overpack_320l_flange)

속이 빈 320L 드럼 본체와 뚜껑을 M16 볼트 8개로 닫는 에셋입니다. 너트와 스터드 없이, 뚜껑 구멍에 꽂힌 볼트를 위에서 아래로 본체 플랜지의 암나사에 조입니다. 나사산은 SDF 충돌체라 실제로 맞물려 돌아갑니다(GPU PhysX 필요).

모든 파일 공통: m 단위, Z-up, 원점은 본체 바닥 중심.

| 파일 | Isaac Sim에 드래그하면 | 질량 |
|---|---|---|
| `Overpack320L_FlangeReady.usda` | 본체 + 뚜껑 + 볼트 8개가 뚜껑 구멍에 서 있는 상태(조이기 전). 보통 이 파일을 씁니다 | |
| `Overpack320L_FlangeClosed.usda` | 볼트 8개가 체결된 상태 | |
| `Overpack320L_FlangeBody.usda` | 본체만. 플랜지 Ø800 × 14 mm, PCD Ø756에 M16 암나사 구멍 8개(나사 깊이 13 mm), 내경 694 mm, H 955 mm | 56.5 kg |
| `Overpack320L_FlangeLid.usda` | 뚜껑만. 플랜지 Ø800 × 8 mm, Ø17.5 관통 구멍 8개, O링 홈, 센터링 스피곳 Ø686, 인양 핀틀 Ø70 | 23.2 kg |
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

- 물리 씬은 GPU dynamics, GPU broadphase, 240 Hz로 둡니다. 이 조건에서만 검증했습니다.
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
