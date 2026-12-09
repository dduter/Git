"""[PoC 5] Standalone GPU PC Isaac Sim 5.1 Testbed: Forklift B Clean/Quarantine Transport & 3s Decon Checkpoint

실행 (GPU PC):
    cd ~/rokey_project_b1_pjt3
    isaac_ros
    isaac_python src/nuclear_fleet_nav/scripts/poc5_forklift_transport_sim.py
    # 헤드리스 자동 검증:
    isaac_python src/nuclear_fleet_nav/scripts/poc5_forklift_transport_sim.py --headless --mode auto
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src" / "nuclear_fleet_nav"))
sys.path.insert(0, str(ROOT / "src" / "nuclear_manager"))

parser = argparse.ArgumentParser(description="PoC 5: Forklift B 2-lane Clean/Quarantine transport & 3s decon testbed")
parser.add_argument("--headless", action="store_true", help="Run Isaac Sim headless")
parser.add_argument("--mode", choices=["auto", "clean", "quarantine"], default="auto", help="Scenario to execute")
ARGS, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np
import omni.graph.core as og
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import FixedCuboid
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom

from nuclear_fleet_nav.forklift_planner import ForkliftPlanner
from nuclear_manager.debug_logger import SystemDebugLogger

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

ZONES = yaml.safe_load((ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
SPECS = yaml.safe_load((ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))


def add_wall(name: str, x: float, y: float, sx: float, sy: float, sz: float, color=(0.58, 0.59, 0.60)):
    FixedCuboid(
        prim_path=f"/World/Facility/Walls/{name}",
        name=name,
        position=np.array([x, y, sz / 2.0]),
        scale=np.array([sx, sy, sz]),
        size=1.0,
        color=np.array(color),
    )


def build_facility():
    b = ZONES["facility"]["bounds_m"]
    h = float(ZONES["facility"]["shielding_wall_height_m"])
    t = float(ZONES["facility"]["shielding_wall_thickness_m"])
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    cx, cy = (x_min + x_max) / 2.0, (y_min + y_max) / 2.0
    lx, ly = x_max - x_min, y_max - y_min

    add_wall("outer_north", cx, y_max - t / 2.0, lx, t, h)
    add_wall("outer_south_low", cx, y_min + t / 2.0, lx, t, 0.70, color=(0.50, 0.52, 0.54))
    add_wall("outer_west", x_min + t / 2.0, cy, t, ly, h)
    add_wall("outer_east", x_max - t / 2.0, cy, t, ly, h)

    cg_y, cg_w = float(ZONES["gates"]["clean_gate"]["center_xy"][1]), float(ZONES["gates"]["clean_gate"]["width_m"])
    qg_y, qg_w = float(ZONES["gates"]["quarantine_gate"]["center_xy"][1]), float(ZONES["gates"]["quarantine_gate"]["width_m"])
    add_wall("div_north", 0.0, (cg_y + cg_w / 2.0 + y_max) / 2.0, t, y_max - (cg_y + cg_w / 2.0), h)
    add_wall("div_mid", 0.0, (qg_y + qg_w / 2.0 + cg_y - cg_w / 2.0) / 2.0, t, (cg_y - cg_w / 2.0) - (qg_y + qg_w / 2.0), h)
    add_wall("div_south", 0.0, (y_min + qg_y - qg_w / 2.0) / 2.0, t, (qg_y - qg_w / 2.0) - y_min, h)
    add_wall("lane_divider", 3.8, -0.3, 7.2, t, h * 0.8)

    # Highlight Quarantine Decon Checkpoint floor pad at [-0.8, -2.5]
    dx, dy = ZONES["gates"]["quarantine_gate"]["decon_checkpoint_xy"]
    FixedCuboid(
        prim_path="/World/Facility/DeconCheckpointPad",
        name="decon_pad",
        position=np.array([float(dx), float(dy), 0.005]),
        scale=np.array([1.4, 2.2, 0.01]),
        size=1.0,
        color=np.array([0.15, 0.75, 0.90]),
    )


def set_prim_pose(stage, prim_path: str, x: float, y: float, z: float, yaw_rad: float):
    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), float(z)))
    xform.AddRotateZOp().Set(math.degrees(yaw_rad))


def setup_forklift_odom_graph(graph_path: str, initial_xyz):
    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PublishOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
            ],
            keys.SET_VALUES: [
                ("PublishOdom.inputs:topicName", "/forklift_b/odom"),
                ("PublishOdom.inputs:odomFrameId", "map"),
                ("PublishOdom.inputs:chassisFrameId", "forklift_b/base_link"),
                ("PublishOdom.inputs:position", np.array(initial_xyz, dtype=float)),
                ("PublishOdom.inputs:orientation", np.array([0.0, 0.0, 0.0, 1.0], dtype=float)),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishOdom.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishOdom.inputs:timeStamp"),
                ("Context.outputs:context", "PublishOdom.inputs:context"),
            ],
        },
    )
    return f"{graph_path}/PublishOdom.inputs:position"


def main():
    logger = SystemDebugLogger(ROOT / "logs", "poc5_forklift_transport_sim")
    planner = ForkliftPlanner(ZONES, SPECS)

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    build_facility()

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets root path not found.")

    stage = world.stage
    fk_root = "/World/Robots/ForkliftB"
    fk_usd = f"{assets_root}/Isaac/Robots/IsaacSim/ForkliftB/forklift_b_sensor.usd"
    add_reference_to_stage(fk_usd, fk_root)

    spawn = ZONES["robots"]["forklift_b"]["spawn_xyz"]
    cur_x, cur_y, cur_yaw = float(spawn[0]), float(spawn[1]), 0.0
    set_prim_pose(stage, fk_root, cur_x, cur_y, 0.0, cur_yaw)
    odom_pos_attr = setup_forklift_odom_graph("/World/Robots/ForkliftB_OdomGraph", [cur_x, cur_y, 0.0])

    world.reset()
    if not ARGS.headless:
        set_camera_view(
            eye=np.array([1.0, -16.0, 14.5]),
            target=np.array([1.0, 0.0, 0.0]),
            camera_prim_path="/OmniverseKit_Persp",
        )

    scenarios = []
    if ARGS.mode in ("auto", "clean"):
        scenarios.append(("CLEAN", "A", 745.0))
    if ARGS.mode in ("auto", "quarantine"):
        scenarios.append(("QUARANTINE", "Q1", 240.0))

    dt = 1.0 / 60.0
    max_loaded_v_seen = 0.0
    decon_dwell_completed = False

    for lane, zone, mass_kg in scenarios:
        plan = planner.build_transport_plan(lane=lane, target_zone=zone, target_slot_index=0, payload_mass_kg=mass_kg)
        assert plan.valid, f"Invalid plan: {plan.reason}"
        print(f"[PoC 5] Executing {lane} -> {zone} ({mass_kg:.0f}kg, loaded_v={plan.loaded_speed_mps:.2f}m/s)", flush=True)
        logger.log_debug("INFO", f"PoC 5 start {lane}->{zone} mass={mass_kg}kg", robot_id="forklift_b", state_phase="START")

        for step in plan.steps:
            dist = math.hypot(step.x - cur_x, step.y - cur_y)
            if dist > 0.02:
                heading = math.atan2(step.y - cur_y, step.x - cur_x)
                v = step.max_speed_mps
                if step.is_loaded:
                    max_loaded_v_seen = max(max_loaded_v_seen, v)
                n_frames = max(1, int(math.ceil((dist / v) / dt)))
                sx, sy = cur_x, cur_y
                for f in range(1, n_frames + 1):
                    frac = f / n_frames
                    cur_x = sx + (step.x - sx) * frac
                    cur_y = sy + (step.y - sy) * frac
                    cur_yaw = heading if f < n_frames else step.yaw_rad
                    set_prim_pose(stage, fk_root, cur_x, cur_y, 0.0, cur_yaw)
                    og.Controller.attribute(odom_pos_attr).set(np.array([cur_x, cur_y, 0.0], dtype=float))
                    world.step(render=not ARGS.headless)
            else:
                cur_yaw = step.yaw_rad
                set_prim_pose(stage, fk_root, cur_x, cur_y, 0.0, cur_yaw)
                world.step(render=not ARGS.headless)

            if step.dwell_sec > 0.0:
                dwell_frames = max(1, int(math.ceil(step.dwell_sec / dt)))
                for _ in range(dwell_frames):
                    world.step(render=not ARGS.headless)
                if step.label == "DECON_CHECKPOINT":
                    decon_dwell_completed = True
                    print(f"[PoC 5] DECON_CHECKPOINT dwell verified ({step.dwell_sec:.1f}s at [{cur_x:.2f}, {cur_y:.2f}])", flush=True)

            logger.log_debug(
                "INFO",
                f"Step {step.phase}/{step.label} done at ({cur_x:.2f}, {cur_y:.2f}) v={step.max_speed_mps:.2f}m/s",
                robot_id="forklift_b",
                state_phase=step.phase,
            )

    summary = (
        f"[PoC 5] FORKLIFT TRANSPORT COMPLETE | scenarios={len(scenarios)} | "
        f"max_loaded_speed={max_loaded_v_seen:.2f}m/s (limit<=0.50m/s) | decon_3s_verified={decon_dwell_completed}"
    )
    print(summary, flush=True)
    logger.log_debug("INFO", summary, robot_id="forklift_b", state_phase="DONE")
    simulation_app.close()


if __name__ == "__main__":
    main()
