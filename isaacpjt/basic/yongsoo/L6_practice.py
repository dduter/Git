"""[L6 연습 문제] 큐브를 바라보는 로봇 (Task + Controller)

실행: isaac_python L6_practice.py
      실행 중 파란 큐브를 마우스로 움직여 보면 로봇이 joint_1 을 돌려 큐브 쪽을 바라본다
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
from isaacsim.core.api.controllers import BaseController
from isaacsim.core.api.objects import DynamicCuboid
from isaacsim.core.api.tasks import BaseTask
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction

ROBOT_USD = Path(__file__).resolve().parents[2] / "M0609" / "robot" / "m0609_rg2_d455.usd"
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_DEG = [0, 0, 90, 0, 90, 0]


# ------------------------------------------------------------
# (가) Task: 바닥 + M0609 + 파란 큐브, 관측값에 로봇 관절과 큐브 위치 포함
# ------------------------------------------------------------
class LookAtCubeTask(BaseTask):
    """바닥, M0609 로봇, 파란 큐브를 배치하고 관측값을 돌려준다"""

    def set_up_scene(self, scene):
        super().set_up_scene(scene)
        scene.add_default_ground_plane()
        add_reference_to_stage(usd_path=str(ROBOT_USD), prim_path="/World/m0609_rg2_d455")
        self._robot = scene.add(SingleArticulation(prim_path="/World/m0609_rg2_d455", name="m0609"))
        self._cube = scene.add(
            DynamicCuboid(
                prim_path="/World/BlueCube",
                name="blue_cube",
                position=np.array([0.45, 0.20, 0.026]),
                size=0.0515,
                color=np.array([0.0, 0.0, 1.0]),
            )
        )
        self._task_objects[self._robot.name] = self._robot
        self._task_objects[self._cube.name] = self._cube

    def post_reset(self):
        home = np.zeros(self._robot.num_dof)
        for name, angle in zip(ARM_JOINTS, np.radians(HOME_DEG)):
            home[self._robot.get_dof_index(name)] = angle
        self._robot.set_joint_positions(home)

    def get_observations(self):
        return {
            self._robot.name: {"joint_positions": self._robot.get_joint_positions()},
            self._cube.name: {"position": self._cube.get_world_pose()[0]},
        }

    def get_params(self):
        return {
            "robot_name": {"value": self._robot.name},
            "cube_name": {"value": self._cube.name},
        }


# ------------------------------------------------------------
# (나) Controller: 큐브 방향 각도로 joint_1 만 회전 (나머지는 홈 자세)
# ------------------------------------------------------------
class LookAtController(BaseController):
    """원점(로봇)에서 큐브를 바라보는 방향 각도로 joint_1 을 제어한다"""

    def __init__(self, name, arm_indices):
        super().__init__(name)
        self._arm_indices = arm_indices

    def forward(self, cube_position):
        yaw = np.arctan2(cube_position[1], cube_position[0])
        goal_arm = np.radians(HOME_DEG)
        goal_arm[0] = yaw
        return ArticulationAction(joint_positions=goal_arm, joint_indices=self._arm_indices)


# ------------------------------------------------------------
# (다) 등록과 준비
# ------------------------------------------------------------
world = World(stage_units_in_meters=1.0)
omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
task = LookAtCubeTask(name="look_at_cube_env")
world.add_task(task)
world.reset()

params = task.get_params()
robot_name = params["robot_name"]["value"]
cube_name = params["cube_name"]["value"]
robot = world.scene.get_object(robot_name)
arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
controller = LookAtController("look_at_controller", arm_indices=arm)

# ============================================================
# 3. 메인 루프
# ============================================================
frame = 0
reset_needed = False
while simulation_app.is_running():
    world.step(render=True)

    if world.is_stopped() and not reset_needed:
        reset_needed = True
    if world.is_playing():
        if reset_needed:
            world.reset()
            controller.reset()
            frame = 0
            reset_needed = False
            print("reset 완료: 처음부터 다시 시작")

        frame += 1
        observations = world.get_observations()
        current_arm = observations[robot_name]["joint_positions"][arm]
        cube_pos = observations[cube_name]["position"]

        action = controller.forward(cube_pos)
        robot.apply_action(action)

        if frame % 60 == 0:
            print(f"{frame} 프레임 | 큐브 x {cube_pos[0]:5.2f} y {cube_pos[1]:5.2f} m | joint_1 {np.degrees(current_arm[0]):6.1f} deg")

# ============================================================
# 4. 종료
# ============================================================
simulation_app.close()
