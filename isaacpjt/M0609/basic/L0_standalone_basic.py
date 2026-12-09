from isaacsim import SimulationApp
simulation_app = SimulationApp({"headless": False})     # 1. Application (반드시 최상단)

import numpy as np
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCuboid

world = World(stage_units_in_meters=1.0)                # 2. World (미터 단위)
stage = omni.usd.get_context().get_stage()              # 3. Stage (USD 씬 접근)

cube_prim = DynamicCuboid(                              # 4. Prim (물리 적용 큐브)
    prim_path="/World/BlueCube",
    name="blue_cube",
    position=np.array([0.0, 0.0, 0.5]),
    scale=np.array([0.15, 0.15, 0.15]),
    color=np.array([0.0, 0.0, 1.0]),
)

world.scene.add_default_ground_plane()                  # 5. Scene (바닥 및 오브젝트 등록)
world.scene.add(cube_prim)

world.reset()                                           # 물리 초기화 + 씬 확정

while simulation_app.is_running():                      # 6. Simulation (메인 루프)
    world.step(render=True)

simulation_app.close()
