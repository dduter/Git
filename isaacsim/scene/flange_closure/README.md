# flange_closure

플랜지 볼트 체결형 320L 오버팩(`../assets/overpack_320l_flange/`)을 물리적으로 닫을 때 필요한 공용 코드입니다. 볼트를 조이는 로봇은 [../../doosan_p3020/](../../doosan_p3020/README.md)에 있습니다.

| 파일 | 내용 |
|---|---|
| `collision_groups.py` | 볼트 · 암나사 · 뚜껑 · 그 밖의 충돌 그룹을 정의하는 `thread_collision_groups()`, 로봇 등을 그룹에 더하는 `add_to_other()`. `pxr`만 필요 |
| `coarse_thread.py` | 120 Hz로 돌리기 위한 굵은 나사산(피치 4 mm 사다리꼴, 볼트 3,170점 · 암나사 1,760점). `apply()`가 열린 스테이지의 나사산 충돌 mesh만 덮어씀(에셋 파일은 그대로). mesh 함수는 `numpy`만, `apply()`는 `pxr` 필요. 쓰는 곳과 측정값은 [../../doosan_p3020/README.md](../../doosan_p3020/README.md)의 "빠른 설정" |
| `screw_joint.py` | 나사산 접촉(SDF, GPU PhysX 전용) 없이 CPU PhysX 로 볼트를 조이는 나사 관절: 볼트마다 D6 관절 하나로 돌린 각도 x 리드(4 mm)만큼 내려가고, 체결력에 비례해 돌리는 토크가 커집니다 (T = K·D·F). `ScrewCoupling`(리드 · 토크 계산)은 `pxr` 없이, 관절을 만들고 켜는 `author()` · `engage()` 는 `pxr` 필요. 반입 라인 `conveyor_diverter/intake_line.sh` 와 `doosan_p3020/sim/screw_bolt_check.py` 가 씀 |
| `tests/test_lid_handling.py` | 뚜껑의 칼라 · 스커트 · 실린 볼트 치수를 갈고리 그리퍼 산정값과 맞춰 보는 CPU 시험 (`flange_closure.json`만 읽음) |
| `cache_assets.py` | NVIDIA 공식 에셋(Factory M16 볼트 · 너트, RealSense D455)을 받아 `../assets/props/nvidia_factory/`, `../assets/sensors/nvidia_realsense/`에 둠. Git에 올리지 않음 |
| `tests/` | 충돌 그룹과 생성된 에셋의 단위 테스트 |

```bash
~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py          # 처음 한 번
python3 -m pytest -q isaacsim/scene/flange_closure/tests                    # usd-core 가 없으면 건너뜀
```

## 충돌 그룹이 필요한 이유
볼트의 나사산 충돌체는 22,395점짜리 SDF 메시입니다. 이 메시가 소켓, 뚜껑 구멍, 바닥과도 충돌 계산을 하면 느려서, 나사 메시는 암나사하고만 충돌하게 하고 나머지 접촉은 단순한 볼록체가 맡습니다. NVIDIA의 Franka Nut and Bolt 데모(`omni.physx.demos`)와 같은 방식입니다.

볼트 하나의 충돌체:

| 충돌체 | 형상 | 역할 |
|---|---|---|
| `collisions` | Factory SDF 나사 메시 | 암나사와 맞물림 |
| `head_collision` | 볼록 육각 기둥 | 소켓이 돌리는 면, 뚜껑을 누르는 면 |
| `shank_collision` | 볼록 원기둥 | 뚜껑 구멍 안에서 볼트 위치를 잡음 |
| `pilot_collision` | 볼록 선단 | 볼트를 암나사 중심으로 안내 |

그룹:

| 그룹 | 들어가는 것 | 충돌하는 상대 |
|---|---|---|
| `ThreadMale` | 볼트의 SDF 메시 | 암나사, 파일럿 |
| `ThreadFemale` | 본체 플랜지의 암나사 SDF | 볼트 SDF 메시, 파일럿, 뚜껑 |
| `Lid` | 뚜껑 | 볼트 SDF 메시를 뺀 전부 |
| `Other` | 본체, 볼트 머리 · 축, 로봇, 바닥 등 | 두 나사 SDF를 뺀 전부 |

파일럿은 어느 그룹에도 넣지 않아 전부와 충돌합니다.

## 쓰는 법
조립 USD(`Overpack320L_FlangeReady.usda`, `…Closed.usda`)에는 그룹이 이미 들어 있습니다. 장면에 로봇이나 바닥을 더하면 `Other`에 넣습니다.

```python
import sys; sys.path.insert(0, "isaacsim/scene")
from flange_closure import collision_groups
collision_groups.add_to_other(stage, "/World/Overpack/CollisionGroups", ["/World/Robot", "/World/Floor"])
```

본체 · 뚜껑 · 볼트를 따로 배치한 장면에서는 그룹을 직접 만듭니다(`../../doosan_p3020/sim/flange_bolt_check.py`가 이렇게 합니다).

```python
collision_groups.thread_collision_groups(
    stage, "/World/CollisionGroups",
    bolt_bodies,                      # 볼트 강체 경로 목록 (…/factory_bolt_loose)
    "/World/Overpack/body/threads",   # 암나사를 담은 프림
    "/World/Overpack/lid",            # 뚜껑
    ["/World/Overpack/body/collision", "/World/Floor", "/World/Robot"])
```

## 측정한 것 (Isaac Sim 5.1, 240 Hz, RTX 5080 Laptop)
- 그룹이 없을 때와 있을 때: 로봇이 볼트 2개를 조이는 동안 물리 스텝 14.2 → 10.8 ms (3회 반복, 같은 값).
- 뚜껑을 `Other`에 넣어 암나사와 분리하면 안 됩니다. 뚜껑이 플랜지로 0.03 mm 더 가라앉고, 8개를 동시에 조인 뒤 1개가 조임 토크의 1.5배로도 풀리지 않았습니다. 그래서 뚜껑은 따로 `Lid` 그룹입니다.
- 로봇을 `Other`에 넣지 않아도 동작은 합니다. 소켓이 볼록 머리와 SDF 메시 양쪽에 닿게 됩니다. 소켓이 볼트 위에 가만히 얹힌 상태에서는 스텝 시간 차이가 없었고(8.3 ms), 조이는 동안의 차이는 재지 않았습니다.
