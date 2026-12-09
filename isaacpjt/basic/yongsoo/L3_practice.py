"""[L3 연습 문제] 원뿔 두 개 추가 + 위치/자세 복사 + 각도 출력

실행: isaac_python L3_practice.py
"""

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCone, VisualCone
from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

# 연습 문제 1: 원뿔 두 개 추가
red = world.scene.add(
    DynamicCone(
        prim_path="/World/RedCone",
        name="red",
        position=np.array([0.4, 0.0, 0.5]),
        orientation=euler_angles_to_quat(np.array([60.0, 0.0, 0.0]), degrees=True),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 0.0, 0.0]),
    )
)
yellow = world.scene.add(
    VisualCone(
        prim_path="/World/YellowCone",
        name="yellow",
        position=np.array([0.4, 0.0, 0.8]),
        radius=0.05,
        height=0.15,
        color=np.array([1.0, 1.0, 0.0]),
    )
)
world.reset()

# ============================================================
# 3. 메인 루프
# ============================================================
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    # 연습 문제 2: 매 프레임 yellow가 red보다 0.3 m 위에서 같은 자세를 따라 함
    red_pos, red_ori = red.get_world_pose()
    yellow.set_world_pose(
        position=red_pos + np.array([0.0, 0.0, 0.3]),
        orientation=red_ori,
    )

    # 연습 문제 3: 60 프레임마다 red의 위치와 각도(deg) 출력
    if frame % 60 == 0:
        red_angles = quat_to_euler_angles(red_ori, degrees=True)
        print(f"{frame} 프레임 | red 위치 {np.round(red_pos, 3)} | 각도(deg) {np.round(red_angles, 1)}")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
