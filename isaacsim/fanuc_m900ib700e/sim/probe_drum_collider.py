"""진단: 팀 드럼 콜라이더의 실제 경계를 광선으로 잰다 (headless, 몇 초).
실행: ~/isaacsim/python.sh isaacsim/fanuc_m900ib700e/sim/probe_drum_collider.py
높이 z_d (드럼 바닥 기준) 와 방위각마다, 바깥(r = 0.45 m)에서 축 쪽으로 쏜 광선이 처음 맞는 반경을 출력한다.
기대 (제원서): z 851 -> 몸체 283.5 / z 862 -> 경사면 ~296 / z 869 -> 꼭짓점 307.5 / z 880 -> 윗다리 ~289
"""
import math
import os
import sys
from pathlib import Path

from isaacsim import SimulationApp
app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402

world = World(stage_units_in_meters=1.0)
sys.path.insert(0, str(Path(__file__).resolve().parent))
import gripper_rig as rig  # noqa: E402
_asset = rig.drum_asset(240)
add_reference_to_stage(_asset, "/World/Drum")
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
d = SingleRigidPrim("/World/Drum"); world.scene.add(d)
world.reset()
d.set_world_pose(position=np.array([0.0, 0.0, 1.0]))   # 공중에 두고 중력 끔 효과를 위해 한 스텝만
world.step(render=False)
d.set_world_pose(position=np.array([0.0, 0.0, 1.0])); d.set_linear_velocity(np.zeros(3))
sq = get_physx_scene_query_interface()
print(f"[probe] asset: {_asset}", flush=True)
for zd in (0.851, 0.862, 0.866, 0.869, 0.875, 0.880):
    row = []
    for ang in (0, 22.5, 45, 67.5):
        a = math.radians(ang)
        o = (0.45 * math.cos(a), 0.45 * math.sin(a), 1.0 + zd)
        hit = sq.raycast_closest(o, (-math.cos(a), -math.sin(a), 0.0), 1.0)
        r = 0.45 - hit["distance"] if hit["hit"] else float("nan")
        row.append(f"{ang:5.1f}°: r={r * 1000:6.1f} ({str(hit.get('collision', '')).split('/')[-1]})")
    print(f"[probe] z_d={zd * 1000:.0f} mm  " + " | ".join(row), flush=True)
app.close()
