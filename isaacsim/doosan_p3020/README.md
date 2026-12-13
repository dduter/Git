# doosan_p3020

Doosan P3020(가반 30 kg, 리치 2.03 m, 5축) 손목에 임팩트 볼트 러너와 RealSense D455를 달아, 플랜지 볼트 체결형 320L 오버팩(`../scene/assets/overpack_320l_flange/`)의 M16 볼트 8개를 조이고 푸는 모듈입니다.

- 뚜껑을 본체 플랜지에 올리면 회색 볼트 8개가 뚜껑 구멍에 서 있고, 로봇이 소켓으로 눌러 돌려 본체 플랜지의 암나사에 조입니다. 너트와 스터드는 없습니다.
- 볼트와 암나사는 SDF 나사산끼리 실제로 맞물려 돌아갑니다(GPU PhysX). 스냅이나 스크립트 이동은 없습니다.
- 시설 씬(`../scene/facility/`)에는 아직 연결하지 않았습니다. 시설의 오버팩 뚜껑 담당은 `../kawasaki_rs080n/`(`ARM #3`)이고 체결 단계는 그쪽에서 `PLACEHOLDER_HOLD`입니다. 이 디렉토리는 볼트 체결 방식을 따로 검증한 것입니다.

## 구조

| 경로 | 내용 |
| --- | --- |
| `assets/doosan_robot2/` | Doosan Robotics 공식 `dsr_description2`의 P3020 URDF · xacro · mesh. 수정 없는 사본이며 `LICENSE`(Apache-2.0)와 `SOURCE.json`(커밋, 파일별 SHA-256) 동봉 |
| `assets/p3020_bolt_runner_description/` | 공구를 붙인 ROS 2 설명 패키지: `urdf/p3020_bolt_runner.urdf`(ROS 없이 쓰는 단일 URDF), `xacro/`, `meshes/`, `config/bolt_runner.json`. `bolt_runner/build_p3020_bolt_runner.py`가 생성한 파일이라 직접 고치지 않음 |
| `assets/COLCON_IGNORE` | 저장소 루트에서 `colcon build`할 때 위 두 패키지를 건너뛰게 함 |
| `usd/p3020_bolt_runner/` | 로봇 + 공구 + D455 USD (`P3020_BoltRunner.usd` + `configuration/`). URDF를 Isaac Sim에서 변환한 결과 |
| `bolt_runner/` | `build_p3020_bolt_runner.py`(공구 mesh · xacro · URDF · JSON 생성), `import_p3020_bolt_runner.py`(URDF → USD, 드라이브 · 카메라 설정), `p3020_bolt_runner.py`(URDF 기구학, 공구 수치, 중력 보상), `cache_doosan_p3020.py`, `tests/` |
| `sim/` | Isaac Sim 검증 스크립트 `flange_bolt_check.py`(체결 · 인발 · 풀기), `p3020_d455_check.py`(손목 카메라), 실행기 `flange_bolt.sh` |
| `artifacts/` | 검증 결과 출력 위치 (`.gitkeep`만 커밋) |

로봇 USD는 D455를 `../scene/assets/sensors/nvidia_realsense/`의 NVIDIA 공식 `rsd455.usd`로 참조합니다(payload, 상대 경로). 이 캐시는 Git에 없으므로 처음 한 번 받아야 합니다.

## 실행

모든 명령은 저장소 루트에서 실행합니다.

### 처음 한 번: NVIDIA 에셋 캐시
```bash
~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py     # Factory M16 볼트 · 너트, RealSense D455
```

### CPU 시험 (Isaac Sim 불필요, `numpy` · `pytest`)
```bash
python3 -m pytest -q isaacsim/doosan_p3020/bolt_runner/tests
```

### Isaac Sim 검증 (Isaac Sim 5.1, GPU 필요)
```bash
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless              # 로봇이 8개를 대각 순서로 체결, 2 kN 인발
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --loosen     # … 다시 풀기까지
bash isaacsim/doosan_p3020/sim/flange_bolt.sh                         # 창으로 보기
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --headless --driver joint --loosen   # 로봇 없이 체결 구조만
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --camera                # 손목 D455로 볼트를 내려다보기
```
결과는 `artifacts/flange_bolt/`(`report.json`, `d455_*.png`, `d455.json`)에 쓰고, 마지막 줄에 `FLANGE_BOLT_RESULT PASS|FAIL` 또는 `P3020_D455_RESULT {...}`를 출력합니다. `SimulationApp.close()`가 종료 코드를 0으로 만들기 때문에 `flange_bolt_check.py`의 성공 여부는 종료 코드가 아니라 이 줄로 판단합니다.

### 공구를 고쳤을 때
```bash
isaacsim/scene/.venv/bin/python isaacsim/doosan_p3020/bolt_runner/build_p3020_bolt_runner.py   # mesh · xacro · URDF · JSON
bash isaacsim/doosan_p3020/sim/flange_bolt.sh --import                                         # URDF -> usd/p3020_bolt_runner/
```
생성기는 `isaacsim/scene/requirements.txt`의 패키지(`trimesh`, `manifold3d`, `usd-core` 등)를 씁니다.

## 로봇과 공구

- 관절 사슬: `link_6 → bolt_runner_base → (bolt_runner_slide) bolt_runner_quill → (bolt_runner_spindle) bolt_runner_socket`. TCP `bolt_runner_tcp`는 플랜지 면에서 +Z 320 mm(스프링이 풀린 상태의 소켓 입구)입니다.
- `bolt_runner_slide`: 스프링 행정 40 mm. 볼트가 내려가는 동안 소켓을 머리에 눌러 줍니다. URDF에는 스프링 요소가 없어 강성(1000 N/m)은 임포트 스크립트가 USD 드라이브로 넣습니다.
- `bolt_runner_spindle`: 모터. +가 조임(공구 뒤에서 보아 시계 방향). 모터 곡선으로 구동합니다(감쇠 = 정지토크 / 무부하 속도).
- 소켓: 대변 24.6 mm, 깊이 9 mm(머리 10 mm보다 얕아 뚜껑을 긁지 않음). 공구 무게 3.82 kg(카메라 · 브래킷 포함), 무게중심과 Doosan 컨트롤러용 TCP 설정값은 `config/bolt_runner.json`.
- P3020은 5축(`joint_4` 고정)이라 공구가 수직 아래를 향하는 자세만 씁니다: `p3020_bolt_runner.Kinematics().ik_down((x, y, z))`.
- 팔 관절은 위치 드라이브(2e6 N·m/rad, 감쇠 4e4)입니다. 드라이브만으로는 팔 무게 때문에 공구가 0.1~0.4 mm 처지므로 초당 60회 `p3020_bolt_runner.gravity_feedforward(robot, arm)`로 중력 토크를 더합니다(소켓 위치 오차 0.004 mm 이하). TCP 측정값으로 목표를 적분 보정하는 방식은 드라이브 지연 때문에 오차가 오히려 커졌습니다(0.3~1.4 mm).
- xacro: `xacro/p3020_bolt_runner.urdf.xacro`는 Doosan의 `p3020.urdf.xacro`(드라이버, ros2_control 포함)에 공구를 붙인 것입니다. `tool_joints:=fixed`(기본, 실제 로봇) / `active`(공구 관절 상태를 따로 발행할 때). 공구만 쓰려면 `xacro/bolt_runner.xacro`의 `<xacro:bolt_runner parent="link_6"/>`.
- ROS 2에서 쓰려면 `assets/p3020_bolt_runner_description/`와 공식 `dsr_description2`를 colcon 워크스페이스에 두어야 합니다. 이 저장소의 `src/`에는 넣지 않았습니다(Doosan 드라이버 연동 전).

### 손목 카메라 (RealSense D455)

- 플랜지 쪽 브래킷에 달려 공구 축(+Z)과 나란히 앞을 봅니다. 영상의 위쪽이 플랜지 +Y이고, 앞유리 중심은 플랜지 기준 `(0, 65, 44) mm`입니다.
- URDF에는 브래킷 링크 `d455_bracket`(카메라 무게 포함)과 프레임 `camera_link`, `camera_depth_optical_frame`, `camera_color_optical_frame`이 있습니다. 이름과 배치는 `realsense2_camera`와 같습니다(`camera_link` = 왼쪽 이미저, 컬러는 59 mm 오른쪽). 실제 카메라 노드가 광학 프레임을 직접 발행하면 `camera_optical_frames:=false`로 URDF 쪽을 끕니다.
- USD에서는 컬러가 `…/RSD455/Camera_OmniVision_OV9782_Color`, 깊이가 `…/Camera_OmniVision_OV9782_Left`이며 URDF 프레임과 일치합니다(차이 0.0004 mm 이하). `Camera_Pseudo_Depth`는 본체 중심에 있어 깊이 프레임과 47.5 mm 어긋납니다. 카메라의 강체 API는 제거했고(브래킷 링크의 일부) IMU는 껐습니다.
- 카메라를 볼트 위에 수직으로 세우기: `Kinematics(tip='camera_color_optical_frame').ik_down((x, y, z))`.
- 영상 아래쪽 가운데는 공구 하우징과 소켓이 가립니다.

## 팀 코드에서 쓰기

동작하는 전체 예시는 `sim/flange_bolt_check.py`입니다. 뼈대만 옮기면 이렇습니다.

```python
import sys; sys.path[:0] = ["isaacsim", "isaacsim/scene"]
import numpy as np
from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020
from flange_closure import collision_groups

robot_prim = stage.DefinePrim("/World/Robot", "Xform")
robot_prim.GetReferences().AddReference(str(p3020.USD))               # 로봇 베이스를 원하는 곳에 배치
collision_groups.add_to_other(stage, "/World/Overpack/CollisionGroups", ["/World/Robot"])
# … World 생성, robot = Articulation("/World/Robot"), world.reset() …

tool = p3020.tool_info()                                              # config/bolt_runner.json
kin = p3020.Kinematics()                                              # tip = bolt_runner_tcp
arm = [robot.get_dof_index(name) for name in p3020.ARM]
spindle = robot.get_dof_index(tool["joints"]["spindle"])

q = kin.ik_down(np.array([x, y, z]) - robot_base_xyz)                 # 소켓 입구를 (x, y, z)에, 공구는 수직 아래
robot.set_joint_position_targets(np.array([[q[n] for n in p3020.ARM]]), joint_indices=arm)
p3020.gravity_feedforward(robot, arm)                                 # 초당 60회 반복

# 모터 곡선: 정지토크 8 N·m, 무부하 240 rpm (+가 조임). 멈추면 kd = 0.5, 속도 0 으로 브레이크
w = 240 * np.pi / 30
kps, kds = robot.get_gains()
kps[0, spindle], kds[0, spindle] = 0.0, 8.0 / w
robot.set_gains(kps=kps, kds=kds)
robot.set_joint_velocity_targets(np.array([[w]]), joint_indices=[spindle])
```

체결 순서는 볼트마다 이렇습니다: 볼트 머리 위 30 mm로 이동 → 30 rpm · 2 N·m로 천천히 돌리며 내려가 소켓을 머리에 씌움 → 240 rpm · 8 N·m로 조임 → 스핀들이 멈추면 즉시 모터 끔 → 상승. 대각 순서(0, 4, 2, 6, 1, 5, 3, 7)로 조입니다.

## 검증 결과

Isaac Sim 5.1, 240 Hz, 볼트 0.5 kg(시뮬레이션용, 실제의 10배), 정지토크 8 N·m, 240 rpm, 본체 고정, RTX 5080 Laptop.

| 검사 | 결과 |
| --- | --- |
| 로봇 체결 (`--headless --loosen`) | 풀린 볼트 8개를 모두 체결. 볼트당 1.8~2.3초, 7~9회전. 소켓 착지 오차 0.004 mm 이하 |
| 유지 · 인발 | 체결 후 되돌아간 각도 0.11°, 뚜껑을 2 kN으로 당겼을 때 들림 0.004 mm |
| 풀기 | 12 N·m(조임의 1.5배)로 8개 모두 풀림 |
| 관절 구동 (`--driver joint --loosen`) | 8개 동시 체결 · 인발 들림 0.0007 mm · 8개 풀림 |
| 카메라 (`--camera`) | 볼트 0 위 0.45 m에서 예측 픽셀 (640.0, 360.0), 깊이 오차 0.0 mm |
| 속도 | 헤드리스에서 물리 스텝당 약 10 ms(실시간의 0.41배) |

- 볼트가 정지하는 즉시 모터를 꺼야 합니다. `--no-shutoff`로 계속 돌리면 소켓이 육각면을 두드려 더 조여지고, 8개 중 1개만 풀렸습니다.
- 검증 스크립트는 Fabric을 켜고 돌립니다. USD의 xformOp은 시작값 그대로이고, 뷰포트와 `RigidPrim` / `Articulation` 조회는 정상입니다. USD 변환값을 직접 읽어야 하면 `--no-fabric`(약 10% 느림).
- 화면은 물리와 따로 `world.render()`로 그립니다(`--render-fps`, 기본 15). `world.step(render=True)`는 물리를 렌더 주기만큼(4스텝) 더 진행시킵니다.
- 확인하지 않은 것: 창을 띄운 실행, 본체를 고정하지 않은 드럼, 실제 `realsense2_camera` 노드와 Doosan 드라이버, 시설 씬 안에서의 동작.

## 출처

| 대상 | 가져온 곳 |
| --- | --- |
| `assets/doosan_robot2/` | [DoosanRobotics/doosan-robot2](https://github.com/DoosanRobotics/doosan-robot2) `dsr_description2`, Apache-2.0. 커밋은 `SOURCE.json` |
| 볼트 러너 공구 | 공개된 임팩트 렌치 · 너트 러너 URDF가 없어 생성기로 직접 모델링 |
| RealSense D455 | NVIDIA Isaac Sim 5.1 공식 에셋 `Isaac/Sensors/Intel/RealSense/rsd455.usd` (캐시, Git 제외) |
| 이 디렉토리의 코드 | `wonjun` 브랜치의 `isaac_sim/`에서 옮김 |
