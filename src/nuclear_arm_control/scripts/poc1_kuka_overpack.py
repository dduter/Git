"""[Day 1-2 PoC 1] KUKA KR210 L150 + 200L Drum (180kg) -> Hollow 320L Overpack Physics Check

실행 (GPU PC A / 데스크탑):
    isaac_python src/nuclear_arm_control/scripts/poc1_kuka_overpack.py

검증 항목:
1. Isaac Sim 5.1 공식 내장 KUKA KR210 L150 USD 로드 및 관절(Drive) 목록 출력
2. 실물 중량 200L 드럼(180kg) 및 속 빈 320L 오버팩(12면 벽체 Collider) 물리 안정성 확인
3. 200L 드럼이 320L 오버팩 내부로 입구 막힘/튕김 없이 수직 안착되는지 확인
"""

from pathlib import Path
import math
import yaml

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCylinder, FixedCuboid
from isaacsim.core.prims import SingleArticulation
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom, UsdPhysics

ROOT = Path(__file__).resolve().parents[3]
DRUM_CFG = yaml.safe_load((ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))


def build_hollow_overpack(stage, root_path: str, center_xy: tuple[float, float], base_z: float):
    """Build a hollow 320L overpack using floor + 12 wall segments (avoids Convex Hull cap)."""
    op = DRUM_CFG["containers"]["overpack_320l"]
    inner_r = op["inner_diameter_m"] / 2.0
    wall_t = op["wall_thickness_m"]
    height = op["height_m"]
    n_seg = int(op["wall_segments"])
    cx, cy = center_xy

    UsdGeom.Xform.Define(stage, root_path)

    # Bottom plate
    floor_h = 0.03
    FixedCuboid(
        prim_path=f"{root_path}/floor",
        name="overpack_floor",
        position=np.array([cx, cy, base_z + floor_h / 2.0]),
        scale=np.array([op["outer_diameter_m"], op["outer_diameter_m"], floor_h]),
        size=1.0,
        color=np.array([0.85, 0.35, 0.05]),
    )

    # 12 cylindrical wall segments around inner radius + wall_t/2
    ring_r = inner_r + wall_t / 2.0
    seg_w = 2.0 * ring_r * math.tan(math.pi / n_seg) * 1.04
    for i in range(n_seg):
        theta = 2.0 * math.pi * i / n_seg
        wx = cx + ring_r * math.cos(theta)
        wy = cy + ring_r * math.sin(theta)
        wz = base_z + floor_h + height / 2.0
        # Quaternion for yaw = theta around Z
        half = theta / 2.0
        quat = np.array([math.cos(half), 0.0, 0.0, math.sin(half)])
        FixedCuboid(
            prim_path=f"{root_path}/wall_{i:02d}",
            name=f"overpack_wall_{i:02d}",
            position=np.array([wx, wy, wz]),
            orientation=quat,
            scale=np.array([wall_t, seg_w, height]),
            size=1.0,
            color=np.array([0.90, 0.40, 0.08]),
        )


def main():
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets root path not found. Check Nucleus/local asset config.")

    kuka_usd = f"{assets_root}/Isaac/Robots/Kuka/KR210_L150/kr210_l150.usd"
    print(f"[PoC 1] Loading KUKA KR210 L150 from: {kuka_usd}")
    add_reference_to_stage(usd_path=kuka_usd, prim_path="/World/kuka_kr210")
    kuka = world.scene.add(SingleArticulation(prim_path="/World/kuka_kr210", name="kuka_kr210"))

    # Pallet base under 320L overpack
    pal = DRUM_CFG["containers"]["pallet"]
    overpack_xy = (1.65, 0.0)
    FixedCuboid(
        prim_path="/World/overpack_pallet",
        name="overpack_pallet",
        position=np.array([overpack_xy[0], overpack_xy[1], pal["height_m"] / 2.0]),
        scale=np.array([pal["length_m"], pal["width_m"], pal["height_m"]]),
        size=1.0,
        color=np.array([0.55, 0.42, 0.28]),
    )

    # Hollow 320L overpack on top of pallet
    build_hollow_overpack(world.stage, "/World/overpack_320l", overpack_xy, pal["height_m"])

    # Real-weight 200L drum positioned above the 320L overpack mouth for vertical drop/fit test
    d200 = DRUM_CFG["containers"]["drum_200l"]
    op320 = DRUM_CFG["containers"]["overpack_320l"]
    drop_z = pal["height_m"] + op320["height_m"] + d200["height_m"] / 2.0 + 0.25
    drum = world.scene.add(
        DynamicCylinder(
            prim_path="/World/drum_200l_test",
            name="drum_200l_test",
            position=np.array([overpack_xy[0], overpack_xy[1], drop_z]),
            radius=d200["outer_diameter_m"] / 2.0,
            height=d200["height_m"],
            mass=d200["nominal_mass_kg"],
            color=np.array([0.95, 0.78, 0.05]),
        )
    )

    world.reset()

    print(f"[PoC 1] KUKA KR210 DOF count: {kuka.num_dof}")
    for idx, name in enumerate(kuka.dof_names):
        print(f"  DOF[{idx}]: {name}")

    # Sweep joint 0 gently while verifying 180kg drum drops cleanly inside hollow 320L overpack
    frame = 0
    while simulation_app.is_running():
        world.step(render=True)
        frame += 1
        if frame == 60:
            q = np.zeros(kuka.num_dof)
            if kuka.num_dof >= 3:
                q[0] = math.radians(20.0)
                q[1] = math.radians(-15.0)
                q[2] = math.radians(20.0)
            kuka.apply_action(ArticulationAction(joint_positions=q))
        if frame % 60 == 0 and frame <= 240:
            pos, _ = drum.get_world_pose()
            print(f"[Frame {frame:3d}] 200L Drum(180kg) center Z = {pos[2]:.3f} m (expected seated ~{pal['height_m'] + 0.03 + d200['height_m']/2:.3f} m)")

    simulation_app.close()


if __name__ == "__main__":
    main()
