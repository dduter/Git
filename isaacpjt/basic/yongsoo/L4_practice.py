"""[L4 연습 문제] 고개 젓는 로봇 (joint_1 좌우 45 deg 왕복 + 그리퍼 개폐 + 도착 판정)

실행: isaac_python L4_practice.py
"""

from pathlib import Path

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
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[2] / "M0609" / "robot" / "m0609_rg2_d455.usd"

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()

arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")

# 홈 자세로 순간이동: [0, 0, 90, 0, 90, 0] deg, 그리퍼 열기 (0.0 rad)
home = np.zeros(robot.num_dof)
home[arm] = np.radians([0, 0, 90, 0, 90, 0])
home[finger] = 0.0
robot.set_joint_positions(home)

# 왕복 목표 목록: (joint_1 목표 각도 deg, 그리퍼 목표 rad)
# 왼쪽(-45 deg)으로 갈 때는 그리퍼 닫기(0.9), 오른쪽(45 deg)으로 갈 때는 열기(0.0)
TARGETS = [
    (-45, 0.9),
    (45, 0.0),
]
TOLERANCE_DEG = 1.0  # 도착 판정 오차 허용 범위 (deg)


def send_target(j1_deg: float, grip_rad: float):
    cmd = home.copy()
    cmd[arm] = np.radians([j1_deg, 0, 90, 0, 90, 0])
    cmd[finger] = grip_rad
    robot.apply_action(ArticulationAction(joint_positions=cmd))


# 첫 목표(-45 deg, 그리퍼 닫기) 전송
target_idx = 0
send_target(*TARGETS[target_idx])

# ============================================================
# 3. 메인 루프
# ============================================================
frame = 0
while simulation_app.is_running():
    world.step(render=True)
    frame += 1

    q = robot.get_joint_positions()
    current_deg = np.degrees(q[arm[0]])
    target_deg, _ = TARGETS[target_idx]

    # 도착 판정 후 반대쪽 목표로 출발
    if abs(current_deg - target_deg) < TOLERANCE_DEG:
        print(f"{frame} 프레임 | joint_1 {current_deg:6.1f} deg, {target_deg} deg 도착")
        target_idx = 1 - target_idx
        send_target(*TARGETS[target_idx])

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
