"""[PoC 4] Standalone GPU PC Isaac Sim 5.1 Testbed: Nova Carter + Nav2 Obstacle Avoidance & Forklift Yield

팀원 1의 최종 3D 씬(env_facility_2lane.usd) 없이도, config/facility_zones.yaml 좌표 그대로
2-라인 차폐 저장동 + Nova Carter ROS 2 브리지 + 통로 장애물을 띄워 Nav2 자율 순찰과 장애물 회피를
즉시 검증하는 독립 테스트 스크립트입니다.

실행 (GPU PC — 터미널 1: Isaac Sim 씬):
    isaac_python src/nuclear_fleet_nav/scripts/poc4_patrol_nav2_sim.py
    # 장애물 회피 테스트 (기본 켜짐; 끄려면 --no-obstacles)
    # 통로 완전 차단 우회 테스트: --block-clean-lane
    # 지게차 양보(Yield) 동시 테스트: --with-forklift

실행 (GPU PC — 터미널 2: Nav2 + 순찰 Action 서버):
    cd ~/rokey_project_b1_pjt3
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=false use_sim_time:=true

실행 (GPU PC — 터미널 3: 순찰 명령 전송):
    cd ~/rokey_project_b1_pjt3
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    ros2 action send_goal --feedback /nova_carter/patrol_zone nuclear_interfaces/action/PatrolZone \
      "{target_zones: ['A', 'B', 'C', 'Q2', 'Q1'], stop_on_alert: false}"
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src" / "nuclear_manager"))

parser = argparse.ArgumentParser(description="PoC 4: Nova Carter standalone Nav2 obstacle avoidance testbed")
parser.add_argument("--headless", action="store_true", help="Run Isaac Sim headless")
parser.add_argument("--no-obstacles", action="store_true", help="Disable partial aisle obstacles")
parser.add_argument(
    "--block-clean-lane", action="store_true", help="Place a full barricade across Clean Lane to test East Cross-Aisle detour"
)
parser.add_argument(
    "--with-forklift", action="store_true", help="Spawn Forklift B in Clean Lane (and publish /forklift_b/odom) to test Yield"
)
parser.add_argument(
    "--forklift-move",
    action="store_true",
    help="With --with-forklift: hold at [2.2, 2.2] for 25s then exit Clean Lane at 0.5 m/s so Nova Carter yields & resumes",
)
parser.add_argument(
    "--with-front-camera",
    action="store_true",
    help="Keep single front left RGB camera active (for YOLO fallen_drum vision); default prunes all cameras & 3D LiDAR for max FPS",
)
parser.add_argument("--namespace", type=str, default="/nova_carter", help="ROS 2 namespace for Nova Carter")
ARGS, _ = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np
import omni.graph.core as og
import omni.kit.commands
import omni.usd
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCylinder, FixedCuboid
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.viewports import set_camera_view
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, UsdGeom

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


def build_facility_matching_2d_map():
    """Build 3D walls matching nuclear_fleet_nav/map_generator.py (1:1 AMCL LiDAR alignment)."""
    b = ZONES["facility"]["bounds_m"]
    h = float(ZONES["facility"]["shielding_wall_height_m"])
    t = float(ZONES["facility"]["shielding_wall_thickness_m"])
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    cx = (x_min + x_max) / 2.0
    cy = (y_min + y_max) / 2.0
    lx = x_max - x_min
    ly = y_max - y_min

    # Perimeter walls (South wall kept at 0.70m height so cutaway camera stays clear while 2D LiDAR detects it)
    add_wall("outer_north", cx, y_max - t / 2.0, lx, t, h)
    add_wall("outer_south_low", cx, y_min + t / 2.0, lx, t, 0.70, color=(0.50, 0.52, 0.54))
    add_wall("outer_west", x_min + t / 2.0, cy, t, ly, h)
    add_wall("outer_east", x_max - t / 2.0, cy, t, ly, h)

    # Central vertical shielding wall at X=0.0 leaving Clean Gate (y=2.2, w=2.6) & Quarantine Gate (y=-2.5, w=2.6) open
    cg_y, cg_w = float(ZONES["gates"]["clean_gate"]["center_xy"][1]), float(ZONES["gates"]["clean_gate"]["width_m"])
    qg_y, qg_w = float(ZONES["gates"]["quarantine_gate"]["center_xy"][1]), float(ZONES["gates"]["quarantine_gate"]["width_m"])

    n_y0, n_y1 = cg_y + cg_w / 2.0, y_max
    m_y0, m_y1 = qg_y + qg_w / 2.0, cg_y - cg_w / 2.0
    s_y0, s_y1 = y_min, qg_y - qg_w / 2.0
    add_wall("div_north", 0.0, (n_y0 + n_y1) / 2.0, t, n_y1 - n_y0, h)
    add_wall("div_mid", 0.0, (m_y0 + m_y1) / 2.0, t, m_y1 - m_y0, h)
    add_wall("div_south", 0.0, (s_y0 + s_y1) / 2.0, t, s_y1 - s_y0, h)

    # Horizontal divider separating Clean Lane & Quarantine Lane (X=0.2..7.4, East Cross-Aisle open!)
    add_wall("lane_divider", 3.8, -0.3, 7.2, t, h * 0.8)

    # Storage bay shielding dividers (exact match with map_generator.py)
    for idx, bx in enumerate((0.8, 3.6, 6.4, 9.2)):
        add_wall(f"bay_abc_div_{idx}", bx, 5.0, 0.30, 3.0, h * 0.85)
    for idx, qx in enumerate((1.4, 4.7, 8.0)):
        add_wall(f"bay_q_div_{idx}", qx, -5.1, 0.30, 2.8, h * 0.85)

    # Zone floor markers
    add_floor_marker("bay_A_marker", 2.2, 5.1, 2.4, 2.2, (0.85, 0.20, 0.20))
    add_floor_marker("bay_B_marker", 5.0, 5.1, 2.4, 2.2, (0.90, 0.78, 0.15))
    add_floor_marker("bay_C_marker", 7.8, 5.1, 2.4, 2.2, (0.20, 0.75, 0.30))
    add_floor_marker("bay_Q1_marker", 3.0, -5.2, 2.6, 2.2, (0.95, 0.45, 0.10))
    add_floor_marker("bay_Q2_marker", 6.4, -5.2, 2.6, 2.2, (0.95, 0.65, 0.15))


def spawn_test_obstacles():
    """Spawn dynamic/static aisle obstacles to verify LiDAR + Nav2 obstacle avoidance."""
    if not ARGS.no_obstacles:
        # 1. Partial crate obstacle on North side of Clean Lane (leaves ~1.6m bypass gap on South side)
        FixedCuboid(
            prim_path="/World/TestObstacles/aisle_crate_clean",
            name="aisle_crate_clean",
            position=np.array([3.6, 2.75, 0.35]),
            scale=np.array([0.70, 0.65, 0.70]),
            size=1.0,
            color=np.array([0.85, 0.55, 0.15]),
        )
        # 2. Partial obstacle in Quarantine Lane near Q2 (leaves ~1.6m bypass gap)
        FixedCuboid(
            prim_path="/World/TestObstacles/aisle_crate_quarantine",
            name="aisle_crate_quarantine",
            position=np.array([4.8, -2.95, 0.35]),
            scale=np.array([0.65, 0.65, 0.70]),
            size=1.0,
            color=np.array([0.85, 0.40, 0.15]),
        )
        # 3. Visual fallen drum sample near Bay B entrance (for obstacle avoidance + future vision test)
        d200 = SPECS["containers"]["drum_200l"]
        DynamicCylinder(
            prim_path="/World/TestObstacles/fallen_drum_sample",
            name="fallen_drum_sample",
            position=np.array([5.2, 3.65, d200["outer_diameter_m"] / 2.0]),
            orientation=np.array([0.7071, 0.7071, 0.0, 0.0]),  # lying horizontally
            radius=d200["outer_diameter_m"] / 2.0,
            height=d200["height_m"],
            mass=150.0,
            color=np.array([0.90, 0.78, 0.15]),
        )
        print("[PoC 4] Spawned 2 partial aisle obstacles + 1 fallen drum sample.")

    if ARGS.block_clean_lane:
        # Full barricade across Clean Lane between Bay A and Bay B to trigger LANE_BLOCKED + East Cross-Aisle detour
        FixedCuboid(
            prim_path="/World/TestObstacles/clean_lane_full_barricade",
            name="clean_lane_full_barricade",
            position=np.array([3.8, 2.2, 0.50]),
            scale=np.array([0.50, 2.40, 1.00]),
            size=1.0,
            color=np.array([0.90, 0.15, 0.15]),
        )
        print("[PoC 4] Spawned FULL Clean Lane barricade at x=3.8 for detour recovery test.")


def prune_unused_carter_sensors(stage, robot_prim_root: str, keep_front_left_camera: bool = False):
    """Deactivate (prune from stage/graph/renderer) all sensors not used in our architecture."""
    unused_rel_paths = [
        # Unused stereo & fisheye camera action graphs
        "back_hawk",
        "left_hawk",
        "right_hawk",
        "front_owl",
        "back_owl",
        "left_owl",
        "right_owl",
        # Unused 3D RTX LiDAR & rear 2D LiDAR nodes (we only use front 2D LiDAR /nova_carter/scan)
        "ros_lidars/front_3d_lidar_render_product",
        "ros_lidars/publish_front_3d_lidar_scan",
        "ros_lidars/back_2d_lidar_render_product",
        "ros_lidars/publish_back_2d_lidar_scan",
    ]
    if keep_front_left_camera:
        # Keep only single monocular front left RGB camera; prune unused right stereo camera
        unused_rel_paths.extend(
            [
                "front_hawk/right_camera_render_product",
                "front_hawk/right_camera_publish_image",
            ]
        )
    else:
        unused_rel_paths.append("front_hawk")

    pruned = []
    for rel in unused_rel_paths:
        prim = stage.GetPrimAtPath(f"{robot_prim_root}/{rel}")
        if prim and prim.IsValid():
            # For nodes inside an active ActionGraph (e.g. ros_lidars), also disable & disconnect execIn
            en_attr = prim.GetAttribute("inputs:enabled")
            if en_attr and en_attr.IsValid():
                en_attr.Set(False)
            exec_attr = prim.GetAttribute("inputs:execIn")
            if exec_attr and exec_attr.IsValid():
                exec_attr.ClearConnections()
            prim.SetActive(False)
            pruned.append(rel)

    print(f"[PoC 4] Pruned {len(pruned)} unused Nova Carter sensor graphs/nodes: {pruned}")


def configure_carter_ros2_namespace(stage, robot_prim_root: str, namespace: str):
    """Patch built-in Nova_Carter_ROS OmniGraph nodes for /nova_carter/* topics, /nova_carter/tf & 2D LiDAR."""
    ns_clean = namespace.strip("/")
    ns_prefix = f"/{ns_clean}" if ns_clean else ""
    patched = []

    for prim in stage.Traverse():
        path_str = str(prim.GetPath())
        if not path_str.startswith(robot_prim_root):
            continue
        type_attr = prim.GetAttribute("node:type")
        if not type_attr or not type_attr.IsValid():
            continue
        node_type = str(type_attr.Get())

        # 1. Patch upstream ConstantString namespace nodes (otherwise they overwrite inputs:nodeNamespace!)
        if node_type == "omni.graph.nodes.ConstantString":
            pname = prim.GetName().lower()
            if "namespace" in pname:
                val_attr = prim.GetAttribute("inputs:value")
                if val_attr and val_attr.IsValid():
                    cur = str(val_attr.Get() or "").strip("/")
                    if "camera" in pname or "_owl/" in path_str:
                        new_ns = f"{ns_prefix}/{cur}" if cur else ns_prefix
                    else:
                        new_ns = ns_prefix
                    val_attr.Set(new_ns)
                    patched.append(f"{path_str.removeprefix(robot_prim_root)} (ConstantString)='{new_ns}'")
            continue

        # 2. Enable front 2D LiDAR render product (disabled by default in Nova_Carter_ROS.usd)
        if prim.GetName() == "front_2d_lidar_render_product":
            en_attr = prim.GetAttribute("inputs:enabled")
            if en_attr and en_attr.IsValid():
                en_attr.Set(True)
                patched.append(f"{prim.GetName()} enabled=True")
            continue

        if "ROS2" not in node_type or "Clock" in node_type:
            continue

        # Set nodeNamespace directly on unconnected ROS2 nodes (e.g., front/left/back IMU)
        ns_attr = prim.GetAttribute("inputs:nodeNamespace")
        if ns_attr and ns_attr.IsValid() and not ns_attr.GetConnections():
            ns_attr.Set(ns_prefix)

        topic_attr = prim.GetAttribute("inputs:topicName")
        cur_topic = str(topic_attr.Get() or "") if (topic_attr and topic_attr.IsValid()) else ""

        if prim.GetName() == "publish_front_2d_lidar_scan" and topic_attr and topic_attr.IsValid():
            topic_attr.Set("scan")
        elif prim.GetName() == "ros2_publish_odometry" and topic_attr and topic_attr.IsValid():
            topic_attr.Set("odom")
        elif prim.GetName() == "ros2_subscribe_twist" and topic_attr and topic_attr.IsValid():
            topic_attr.Set("cmd_vel")
        elif topic_attr and topic_attr.IsValid() and cur_topic.startswith("/"):
            topic_attr.Set(cur_topic.lstrip("/"))

        # Keep frame IDs as odom / base_link inside /nova_carter/tf so ROS2PublishTransformTree
        # (base_link -> front_2d_lidar) stays connected and matches nav2_bringup's /tf -> tf remap.
        if prim.GetName() == "ros2_publish_odometry":
            for attr_name, frame_val in (("inputs:odomFrameId", "odom"), ("inputs:chassisFrameId", "base_link")):
                attr = prim.GetAttribute(attr_name)
                if attr and attr.IsValid():
                    attr.Set(frame_val)

        final_topic = str(topic_attr.Get()) if (topic_attr and topic_attr.IsValid()) else ""
        patched.append(f"{prim.GetName()} ({node_type}) topic='{final_topic}'")

    print(f"[PoC 4] Inspected/patched {len(patched)} ROS 2 OmniGraph nodes under {robot_prim_root}:")
    for line in patched:
        print(f"  - {line}")


def setup_forklift_odom_graph(graph_path: str, initial_xyz):
    """Create a lightweight OmniGraph publisher emitting Forklift B map-frame pose on /forklift_b/odom."""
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
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

    build_facility_matching_2d_map()
    spawn_test_obstacles()

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets root path not found.")

    stage = world.stage
    carter_usd = f"{assets_root}/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
    carter_root = "/World/Robots/NovaCarter"
    pc = ZONES["robots"]["patrol_carter"]
    add_reference_to_stage(carter_usd, carter_root)
    set_prim_pose(stage, carter_root, pc["spawn_xyz"], 0.0)
    prune_unused_carter_sensors(stage, carter_root, keep_front_left_camera=ARGS.with_front_camera)
    configure_carter_ros2_namespace(stage, carter_root, ARGS.namespace)

    fk_root = "/World/Robots/ForkliftB"
    fk_pos_attr_path = None
    fk_xyz = [2.2, 2.2, 0.0]
    if ARGS.with_forklift:
        forklift_usd = f"{assets_root}/Isaac/Robots/IsaacSim/ForkliftB/forklift_b_sensor.usd"
        add_reference_to_stage(forklift_usd, fk_root)
        # Place Forklift B near Bay A in Clean Lane to test multi-robot obstacle avoidance & Yield
        set_prim_pose(stage, fk_root, fk_xyz, 0.0)
        fk_pos_attr_path = setup_forklift_odom_graph("/World/Robots/ForkliftB_OdomGraph", fk_xyz)
        print(
            f"[PoC 4] Spawned Forklift B at {fk_xyz[:2]} publishing /forklift_b/odom "
            f"(move={ARGS.forklift_move})."
        )

    world.reset()
    if not ARGS.headless:
        set_camera_view(
            eye=np.array([4.5, -14.0, 14.5]),
            target=np.array([4.5, 0.2, 0.0]),
            camera_prim_path="/OmniverseKit_Persp",
        )
    print("[PoC 4] Nova Carter Nav2 testbed running. Verify topics with:")
    print("  ros2 topic list | grep nova_carter")
    print("  ros2 launch nuclear_fleet_nav patrol_nav2.launch.py use_mock_nav:=false use_sim_time:=true")

    t0 = time.perf_counter()
    frames = 0
    while simulation_app.is_running():
        if ARGS.with_forklift and ARGS.forklift_move and fk_pos_attr_path is not None:
            sim_t = float(world.current_time)
            # Hold at [2.2, 2.2] for 25s so Nova Carter approaches and yields, then clear Clean Lane at 0.5 m/s
            if sim_t > 25.0 and fk_xyz[0] > -2.2:
                fk_xyz[0] = max(-2.2, 2.2 - 0.5 * (sim_t - 25.0))
                set_prim_pose(stage, fk_root, fk_xyz, 0.0)
                og.Controller.attribute(fk_pos_attr_path).set(np.array(fk_xyz, dtype=float))
        world.step(render=True)
        frames += 1
        if frames % 300 == 0:
            elapsed = time.perf_counter() - t0
            print(f"[PoC 4] Running smoothly ({frames / elapsed:.1f} FPS)")

    simulation_app.close()


if __name__ == "__main__":
    main()
