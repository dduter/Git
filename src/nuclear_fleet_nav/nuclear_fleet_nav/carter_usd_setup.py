"""Import-safe Isaac Sim USD / OmniGraph helpers for Nova Carter ROS 2 integration.

Safe to import from teammate scene scripts (e.g. Team 1 final env_facility_2lane.usd)
WITHOUT triggering SimulationApp instantiation at module import time.

Usage inside an existing Isaac Sim 5.1 script (after SimulationApp & enable_extension("isaacsim.ros2.bridge")):
    from nuclear_fleet_nav.carter_usd_setup import (
        prune_unused_carter_sensors,
        configure_carter_ros2_namespace,
    )
    add_reference_to_stage(carter_usd, "/World/Robots/NovaCarter")
    prune_unused_carter_sensors(stage, "/World/Robots/NovaCarter", keep_front_left_camera=True)
    configure_carter_ros2_namespace(stage, "/World/Robots/NovaCarter", "/nova_carter")
"""

from __future__ import annotations

from typing import List, Optional


def prune_unused_carter_sensors(
    stage,
    robot_prim_root: str = "/World/Robots/NovaCarter",
    keep_front_left_camera: bool = False,
) -> List[str]:
    """Deactivate (prune from stage/graph/renderer) all Nova Carter sensors unused in our architecture.

    Args:
        stage: Active USD Stage (`world.stage` or `omni.usd.get_context().get_stage()`).
        robot_prim_root: Prim path where `Nova_Carter_ROS.usd` was referenced.
        keep_front_left_camera: Set True when Team 4 runs YOLO `fallen_drum` detection on
            the patrol robot's front-left monocular RGB camera; False prunes all cameras for max FPS.
    Returns:
        List of relative prim paths deactivated.
    """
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
        # Keep only single monocular front-left RGB camera; prune unused right stereo camera
        unused_rel_paths.extend(
            [
                "front_hawk/right_camera_render_product",
                "front_hawk/right_camera_publish_image",
            ]
        )
    else:
        unused_rel_paths.append("front_hawk")

    pruned: List[str] = []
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

    print(f"[carter_usd_setup] Pruned {len(pruned)} unused Nova Carter sensor graphs/nodes: {pruned}")
    return pruned


def configure_carter_ros2_namespace(
    stage,
    robot_prim_root: str = "/World/Robots/NovaCarter",
    namespace: str = "/nova_carter",
) -> List[str]:
    """Patch built-in Nova_Carter_ROS OmniGraph nodes for /nova_carter/* topics, /nova_carter/tf & 2D LiDAR.

    Publishes:
        - /nova_carter/scan (LaserScan, frame_id: front_2d_lidar, Best Effort)
        - /nova_carter/odom (odom -> base_link)
        - /nova_carter/cmd_vel (Twist subscriber)
        - /nova_carter/tf & /nova_carter/tf_static (namespaced TF tree matching nav2_bringup remap)
        - /clock (global, untouched)
    """
    ns_clean = namespace.strip("/")
    ns_prefix = f"/{ns_clean}" if ns_clean else ""
    patched: List[str] = []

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

    print(f"[carter_usd_setup] Inspected/patched {len(patched)} ROS 2 OmniGraph nodes under {robot_prim_root}:")
    for line in patched:
        print(f"  - {line}")
    return patched


def configure_on_demand_snapshot_camera(
    stage,
    robot_prim_root: str = "/World/Robots/NovaCarter",
) -> Optional[str]:
    """Keep Nova Carter's front-left monocular Camera prim intact for 1-frame On-Demand PNG snapshots
    while completely deactivating the continuous `front_hawk` ActionGraph (0% idle GPU overhead).

    Returns the USD camera prim path if found, else None.
    """
    fh_graph = stage.GetPrimAtPath(f"{robot_prim_root}/front_hawk")
    if fh_graph and fh_graph.IsValid():
        fh_graph.SetActive(False)

    # Locate the actual UsdGeom.Camera prim on chassis_link (independent of front_hawk ActionGraph)
    for candidate in (
        f"{robot_prim_root}/chassis_link/sensors/front_hawk/left/camera_left",
        f"{robot_prim_root}/chassis_link/front_hawk/left/camera_left",
    ):
        p = stage.GetPrimAtPath(candidate)
        if p and p.IsValid():
            return candidate
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if pstr.startswith(robot_prim_root) and prim.GetTypeName() == "Camera" and "front" in pstr.lower() and "left" in pstr.lower():
            return pstr
    return None

