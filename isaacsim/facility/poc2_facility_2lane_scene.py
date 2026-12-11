"""[Day 1-2 PoC 2] 2-Lane Concrete-Shielded Nuclear Waste Facility + All 4 Robots FPS Check

실행 (GPU PC A / 데스크탑):
    ~/isaacsim/python.sh isaacsim/facility/poc2_facility_2lane_scene.py

검증 항목:
1. isaacsim/config/facility_2lane_zones.yaml 좌표 기반 2-라인(Clean / Quarantine) 콘크리트 차폐벽 · 게이트 · A/B/C · Q1/Q2 자동 생성
2. KUKA KR210 2대 + Forklift B + Nova Carter 동시 로드 시 실시간 FPS 측정
3. 생성된 씬을 isaacsim/facility/usd/env_facility_2lane_poc.usd로 저장
"""

from pathlib import Path
import math
import time
import yaml

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

import numpy as np
import omni.kit.commands
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom

ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
ZONES = yaml.safe_load((ISAACSIM_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))


def add_wall(name: str, x: float, y: float, sx: float, sy: float, sz: float, color=(0.58, 0.59, 0.60)):
    FixedCuboid(
        prim_path=f"/World/Facility/Walls/{name}",
        name=name,
        position=np.array([x, y, sz / 2.0]),
        scale=np.array([sx, sy, sz]),
        size=1.0,
        color=np.array(color),
    )


def add_floor_marker(name: str, x: float, y: float, sx: float, sy: float, color):
    FixedCuboid(
        prim_path=f"/World/Facility/Markers/{name}",
        name=name,
        position=np.array([x, y, 0.004]),
        scale=np.array([sx, sy, 0.008]),
        size=1.0,
        color=np.array(color),
    )


def set_prim_pose(stage, prim_path: str, xyz, yaw_deg: float = 0.0):
    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
    if abs(yaw_deg) > 1e-6:
        xform.AddRotateZOp().Set(float(yaw_deg))


def build_facility_walls():
    b = ZONES["facility"]["bounds_m"]
    h = ZONES["facility"]["shielding_wall_height_m"]
    t = ZONES["facility"]["shielding_wall_thickness_m"]
    cx = (b["x_min"] + b["x_max"]) / 2.0
    cy = (b["y_min"] + b["y_max"]) / 2.0
    lx = b["x_max"] - b["x_min"]
    ly = b["y_max"] - b["y_min"]

    # Outer perimeter shielding walls (North, West, East; South open for cutaway visibility)
    add_wall("outer_north", cx, b["y_max"], lx, t, h)
    add_wall("outer_west", b["x_min"], cy, t, ly, h)
    add_wall("outer_east", b["x_max"], cy, t, ly, h)

    # Central vertical shielding wall at X = 0.0 with Clean Gate (Y=2.2) & Quarantine Gate (Y=-2.5)
    # Segments: North [3.5..6.5], Middle [-1.2..0.9], South [-6.5..-3.8]
    add_wall("div_north", 0.0, 5.0, t, 3.0, h)
    add_wall("div_mid", 0.0, -0.15, t, 2.1, h)
    add_wall("div_south", 0.0, -5.15, t, 2.7, h)

    # Horizontal shielding divider separating Clean Lane & Quarantine Lane (X = 0.2 .. 7.4, leaving East Cross-Aisle open!)
    add_wall("lane_divider", 3.8, -0.15, 7.2, t, h * 0.8)

    # Bay dividers on North (A/B/C) and South (Q1/Q2)
    for idx, bx in enumerate([0.8, 3.6, 6.4, 9.2]):
        add_wall(f"bay_abc_div_{idx}", bx, 5.0, 0.30, 3.0, h * 0.85)
    for idx, qx in enumerate([1.4, 4.7, 8.0]):
        add_wall(f"bay_q_div_{idx}", qx, -5.1, 0.30, 2.8, h * 0.85)

    # Floor zone color markers
    add_floor_marker("bay_A_marker", 2.2, 5.1, 2.4, 2.2, (0.85, 0.20, 0.20))  # Red ILW
    add_floor_marker("bay_B_marker", 5.0, 5.1, 2.4, 2.2, (0.90, 0.78, 0.15))  # Yellow LLW
    add_floor_marker("bay_C_marker", 7.8, 5.1, 2.4, 2.2, (0.20, 0.75, 0.30))  # Green VLLW
    add_floor_marker("bay_Q1_marker", 3.0, -5.2, 2.6, 2.2, (0.95, 0.45, 0.10))
    add_floor_marker("bay_Q2_marker", 6.4, -5.2, 2.6, 2.2, (0.95, 0.65, 0.15))

    # Intake conveyor table + opaque shielding entry tunnel (hides 1-by-1 drum spawn)
    conv = ZONES["cells"]["intake_conveyor"]
    FixedCuboid(
        prim_path="/World/Facility/intake_conveyor",
        name="intake_conveyor",
        position=np.array([-5.8, conv["inspect_stop_xy"][1], conv["surface_z_m"] / 2.0]),
        scale=np.array([3.4, 0.95, conv["surface_z_m"]]),
        size=1.0,
        color=np.array([0.32, 0.35, 0.38]),
    )

    tcx, tcy = conv["tunnel_center_xy"]
    tsx, tsy, tsz = conv["tunnel_size_xyz"]
    wall_t = 0.12
    # Tunnel back wall (West), side walls (North/South), and roof; East side open onto conveyor
    add_wall("intake_tunnel_west", tcx - tsx / 2.0, tcy, wall_t, tsy, tsz, color=(0.35, 0.36, 0.38))
    add_wall("intake_tunnel_north", tcx, tcy + tsy / 2.0, tsx, wall_t, tsz, color=(0.35, 0.36, 0.38))
    add_wall("intake_tunnel_south", tcx, tcy - tsy / 2.0, tsx, wall_t, tsz, color=(0.35, 0.36, 0.38))
    FixedCuboid(
        prim_path="/World/Facility/Walls/intake_tunnel_roof",
        name="intake_tunnel_roof",
        position=np.array([tcx, tcy, tsz + wall_t / 2.0]),
        scale=np.array([tsx, tsy + wall_t, wall_t]),
        size=1.0,
        color=np.array([0.85, 0.65, 0.10]),
    )

    # 3 Grade-dedicated 2x2 Clean Pallet Dock floor markers (within KUKA #1 reach)
    dock_colors = {"A": (0.85, 0.20, 0.20), "B": (0.90, 0.78, 0.15), "C": (0.20, 0.75, 0.30)}
    for g, dxy in ZONES["cells"]["kuka_1_sorter"]["clean_pallet_docks_xy"].items():
        add_floor_marker(f"clean_dock_{g}", dxy[0], dxy[1], 1.35, 1.35, dock_colors[g])


def main():
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

    build_facility_walls()

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets root path not found.")

    stage = world.stage
    kuka_usd = f"{assets_root}/Isaac/Robots/Kuka/KR210_L150/kr210_l150.usd"
    forklift_usd = f"{assets_root}/Isaac/Robots/IsaacSim/ForkliftB/forklift_b_sensor.usd"
    carter_usd = f"{assets_root}/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"

    # Spawn all 4 robots at frozen YAML coordinates
    k1 = ZONES["cells"]["kuka_1_sorter"]
    add_reference_to_stage(kuka_usd, "/World/Robots/kuka_1_sorter")
    set_prim_pose(stage, "/World/Robots/kuka_1_sorter", k1["base_xyz"], k1["yaw_deg"])

    k2 = ZONES["cells"]["kuka_2_overpack"]
    add_reference_to_stage(kuka_usd, "/World/Robots/kuka_2_overpack")
    set_prim_pose(stage, "/World/Robots/kuka_2_overpack", k2["base_xyz"], k2["yaw_deg"])

    fk = ZONES["robots"]["forklift_b"]
    add_reference_to_stage(forklift_usd, "/World/Robots/forklift_b")
    set_prim_pose(stage, "/World/Robots/forklift_b", fk["spawn_xyz"], 0.0)

    pc = ZONES["robots"]["patrol_carter"]
    add_reference_to_stage(carter_usd, "/World/Robots/patrol_carter")
    set_prim_pose(stage, "/World/Robots/patrol_carter", pc["spawn_xyz"], 0.0)

    # Save generated PoC USD stage (Export root layer so World/Stage context stays intact)
    out_usd = ISAACSIM_ROOT / "facility" / "usd" / "env_facility_2lane_poc.usd"
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    stage.GetRootLayer().Export(str(out_usd))
    print(f"[PoC 2] Saved 2-Lane Facility PoC USD -> {out_usd}")

    world.reset()

    t0 = time.perf_counter()
    frames = 0
    while simulation_app.is_running():
        world.step(render=True)
        frames += 1
        if frames % 120 == 0:
            elapsed = time.perf_counter() - t0
            print(f"[PoC 2] Average FPS (4 robots + 2-lane facility): {frames / elapsed:.1f} FPS")

    simulation_app.close()


if __name__ == "__main__":
    main()
