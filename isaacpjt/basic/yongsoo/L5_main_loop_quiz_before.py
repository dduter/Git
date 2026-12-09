"""[L5 연습 - 수정 전 에러 확인용] Stop -> Play 시 None 에러 재현

실행: isaac_python L5_main_loop_quiz_before.py
      창에서 Play 중에 Stop -> 다시 Play 를 눌러 에러 확인
"""

from pathlib import Path

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[2] / "M0609" / "robot" / "m0609_rg2_d455.usd"
HOME_DEG = [0, 0, 90, 0, 90, 0]
TOLERANCE_DEG = 1.0

world = World(stage_units_in_meters=1.0)
world.scene.add_default_ground_plane()
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
robot = world.scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
world.reset()
arm = [robot.get_dof_index(f"joint_{i}") for i in range(1, 7)]
finger = robot.get_dof_index("finger_joint")

home = np.zeros(robot.num_dof)
home[arm] = np.radians(HOME_DEG)
robot.set_joints_default_state(positions=home)
robot.set_joint_positions(home)


def send_goal(goal_deg):
    target = home.copy()
    target[arm[0]] = np.radians(goal_deg)
    target[finger] = 0.9 if goal_deg < 0 else 0.0
    robot.apply_action(ArticulationAction(joint_positions=target))


goal_deg = -45.0
send_goal(goal_deg)

while simulation_app.is_running():
    world.step(render=True)
    if world.is_playing():
        joint_1_deg = np.degrees(robot.get_joint_positions()[arm[0]])
        if abs(joint_1_deg - goal_deg) < TOLERANCE_DEG:
            print(f"시각 {world.current_time:5.2f} s | joint_1 {joint_1_deg:6.1f} deg, {goal_deg:.0f} deg 도착")
            goal_deg = -goal_deg
            send_goal(goal_deg)

simulation_app.close()
