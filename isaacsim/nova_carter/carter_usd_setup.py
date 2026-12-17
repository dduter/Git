"""Import-safe Isaac Sim USD / OmniGraph helpers for Nova Carter ROS 2 integration.

Safe to import from teammate scene scripts (e.g. Team 1 final env_facility_2lane.usd)
WITHOUT triggering SimulationApp instantiation at module import time.

Usage inside an existing Isaac Sim 5.1 script (after SimulationApp & enable_extension("isaacsim.ros2.bridge")):
    from nova_carter.carter_usd_setup import (
        prune_unused_carter_sensors,
        configure_carter_ros2_namespace,
    )
    add_reference_to_stage(carter_usd, "/World/Robots/NovaCarter")
    prune_unused_carter_sensors(stage, "/World/Robots/NovaCarter", keep_front_left_camera=True)
    configure_carter_ros2_namespace(stage, "/World/Robots/NovaCarter", "/nova_carter")
"""

from __future__ import annotations

from typing import List, Optional

# Single mid-height mast + 2-axis Pan-Tilt D455 inspection camera (attached to chassis_link)
# chassis_link sits at ~0.14 m above floor when resting on wheels -> local z=0.98 m puts lens at ~1.12 m world Z
# (exact vertical midpoint between 1st-tier z=0.60 m and pallet-stacked 2nd-tier z=1.634 m).
MAST_CAMERA_REL_ROOT = "chassis_link/mast_inspection_camera"
MAST_PAN_REL_PATH = f"{MAST_CAMERA_REL_ROOT}/pan_mount"
MAST_TILT_REL_PATH = f"{MAST_PAN_REL_PATH}/tilt_mount"
MAST_CAMERA_REL_PATH = f"{MAST_TILT_REL_PATH}/camera"
MAST_BASE_Z_M = 0.36
MAST_PIVOT_XYZ_M = (0.10, 0.0, 0.98)  # x=0.10 matches pallet_inspection.CAMERA_FORWARD_M
MAST_LOWER_PROBE_Z_M = 0.41           # Local Z -> ~0.55 m world Z (matches STORAGE_SENSOR_Z_M)
MAST_UPPER_PROBE_Z_M = 1.44           # Local Z -> ~1.58 m world Z (matches STORAGE_UPPER_SENSOR_Z_M)
MAST_TIER1_PITCH_DEG = -35.0          # Downward tilt for 1st-tier drum labels (z=0.60 m)
MAST_TIER2_PITCH_DEG = 35.0           # Upward tilt for 2nd-tier pallet-stacked drum labels (z=1.634 m)
# 1280x800 공유 렌더 해상도를 유지하면서 1·2단 드럼 라벨 폭(140~175 px)을 확보하기 위한 초점거리 (기존 1.93 mm, ~90.5° -> 2.70 mm, ~71.6°)
MAST_D455_FOCAL_MM = 2.70
MAST_D455_H_APERTURE_MM = 3.896
MAST_D455_V_APERTURE_MM = 2.453


def pitch_deg_for_tier(tier: Optional[int], default_pitch_deg: float = MAST_TIER1_PITCH_DEG) -> float:
    """Return recommended mast camera pitch (deg; +up, -down) for drum stack tier (1 or 2)."""
    if tier == 2:
        return MAST_TIER2_PITCH_DEG
    if tier == 1:
        return MAST_TIER1_PITCH_DEG
    return float(default_pitch_deg)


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
        # Unused 3D RTX LiDAR, rear 2D LiDAR, IMU & wheel-visual TF nodes (we only use front 2D LiDAR /nova_carter/scan + /nova_carter/odom)
        "ros_lidars/front_3d_lidar_render_product",
        "ros_lidars/publish_front_3d_lidar_scan",
        "ros_lidars/back_2d_lidar_render_product",
        "ros_lidars/publish_back_2d_lidar_scan",
        "chassis_imu",
        "transform_tree_odometry/tf_tree_base_link_to_wheel_base",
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
        unused_rel_paths.extend(
            [
                "front_hawk/left_camera_render_product",
                "front_hawk/left_camera_publish_image",
                "front_hawk/right_camera_render_product",
                "front_hawk/right_camera_publish_image",
                "front_hawk",
            ]
        )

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
    lidar_frame_skip: int = 0,
) -> List[str]:
    """Patch built-in Nova_Carter_ROS OmniGraph nodes for /nova_carter/* topics, /nova_carter/tf & 2D LiDAR.

    Note: `lidar_frame_skip` defaults to 0 (`publishStepSize=1`) because `ROS2RtxLidarHelper`
    applies `PostProcessDispatchIsaacSimulationGate(step = frameSkipCount + 1)`. With `step=2`
    under 60 Hz `rendering_dt` (`sim_runner.py`), a 10 Hz RTX LiDAR (6 frames/rev, even) can
    phase-lock onto odd frames (especially after `TriggeredFrame` SDG ticks) and stop publishing
    `/nova_carter/scan` indefinitely.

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
            skip_attr = prim.GetAttribute("inputs:frameSkipCount")
            if skip_attr and skip_attr.IsValid() and int(lidar_frame_skip) >= 0:
                skip_attr.Set(int(lidar_frame_skip))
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


# 앞 2D 라이다를 PhysX 광선 라이다로 (use_physx_front_lidar)
PHYSX_LIDAR_REL = "chassis_link/physx_front_2d_lidar"
PHYSX_LIDAR_GRAPH_REL = "ros_physx_lidar"
RTX_FRONT_LIDAR_NODES = ("ros_lidars/front_2d_lidar_render_product", "ros_lidars/publish_front_2d_lidar_scan")
FRONT_LIDAR_SPEC = dict(min_range=0.05, max_range=30.0, horizontal_resolution_deg=0.1125, rotation_hz=10.0)  # RTX 와 같은 값


def _front_lidar_prim(stage, robot_prim_root: str, frame_id: str):
    """RTX 앞 2D 라이다 prim: 렌더 제품 노드의 cameraPrim, 없으면 이름이 frame_id 인 prim."""
    from pxr import Usd

    node = stage.GetPrimAtPath(f"{robot_prim_root}/{RTX_FRONT_LIDAR_NODES[0]}")
    rel = node.GetRelationship("inputs:cameraPrim") if node else None
    targets = rel.GetTargets() if rel else []
    if targets and stage.GetPrimAtPath(targets[0]):
        return stage.GetPrimAtPath(targets[0])
    root = stage.GetPrimAtPath(robot_prim_root)
    for prim in Usd.PrimRange(root, Usd.TraverseInstanceProxies()) if root else ():
        if prim.GetName() == frame_id:
            return prim
    return None


def use_physx_front_lidar(stage, robot_prim_root: str = "/World/Robots/NovaCarter", namespace: str = "/nova_carter", *,
                          frame_id: str = "front_2d_lidar", layer=None) -> Optional[str]:
    """앞 2D 라이다를 RTX 에서 PhysX 광선 라이다로 바꿉니다. 재생을 누르기 전에 부릅니다.

    RTX 라이다는 렌더 스레드에서 렌더 제품을 하나 더 그리고 결과를 읽어 옵니다 (반입 라인은 렌더 스레드가 병목).
    PhysX 라이다는 물리 스텝에서 충돌체에 광선을 쏩니다 (한 바퀴 3200 개, 10 Hz). 같은 자리 (RTX 라이다 prim 의 자세를
    chassis_link 기준으로 옮김) · 같은 /<namespace>/scan · frame_id · 360 도 · 0.05 ~ 30 m · 10 Hz 로 냅니다.
    다른 점: 충돌체만 봅니다 (볼라드 · 탱크 같은 장식은 안 보임), 맞지 않은 광선은 -1 대신 최대 거리.
    layer 를 주면 (세션 레이어) 거기에만 씁니다. 만든 라이다 prim 경로를 돌려줍니다. 그래프를 만들지 못하면 만든 것을
    지우고 RTX 를 그대로 둔 채 예외를 냅니다. RTX 렌더 제품 노드는 inputs:enabled=False (에셋의 원래 상태) 로 끕니다.
    """
    import contextlib

    import omni.graph.core as og
    import omni.kit.commands
    import usdrt.Sdf
    from pxr import Gf, Usd, UsdGeom

    ns_clean = namespace.strip("/")
    ns_prefix = f"/{ns_clean}" if ns_clean else ""
    rtx = _front_lidar_prim(stage, robot_prim_root, frame_id)
    chassis = stage.GetPrimAtPath(f"{robot_prim_root}/chassis_link")
    if rtx is None or not chassis:
        raise RuntimeError(f"{robot_prim_root} 에서 RTX 앞 라이다 ({frame_id}) 나 chassis_link 를 찾지 못했습니다")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    local = Gf.Transform(cache.GetLocalToWorldTransform(rtx) * cache.GetLocalToWorldTransform(chassis).GetInverse())
    path = f"{robot_prim_root}/{PHYSX_LIDAR_REL}"
    graph_path = f"{robot_prim_root}/{PHYSX_LIDAR_GRAPH_REL}"
    spec = FRONT_LIDAR_SPEC
    edit = Usd.EditContext(stage, layer) if layer is not None else contextlib.nullcontext()
    with edit:
        try:
            if not stage.GetPrimAtPath(path):
                ok, _ = omni.kit.commands.execute(
                    "RangeSensorCreateLidar", path=path, parent=None, min_range=spec["min_range"],
                    max_range=spec["max_range"], draw_points=False, draw_lines=False, horizontal_fov=360.0,
                    vertical_fov=30.0, horizontal_resolution=spec["horizontal_resolution_deg"], vertical_resolution=4.0,
                    rotation_rate=spec["rotation_hz"], high_lod=False, yaw_offset=0.0, enable_semantics=False,
                    translation=Gf.Vec3d(local.GetTranslation()), orientation=Gf.Quatd(local.GetRotation().GetQuat()))
                if not ok or not stage.GetPrimAtPath(path):
                    raise RuntimeError("RangeSensorCreateLidar 가 라이다 prim 을 만들지 못했습니다")
            if not stage.GetPrimAtPath(graph_path):
                keys = og.Controller.Keys
                beams = ("azimuthRange", "depthRange", "horizontalFov", "horizontalResolution", "intensitiesData",
                         "linearDepthData", "numCols", "numRows", "rotationRate")
                og.Controller.edit(
                    {"graph_path": graph_path, "evaluator_name": "execution"},
                    {
                        keys.CREATE_NODES: [
                            ("Tick", "omni.graph.action.OnPlaybackTick"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("ReadBeams", "isaacsim.sensors.physx.IsaacReadLidarBeams"),
                            ("Publish", "isaacsim.ros2.bridge.ROS2PublishLaserScan"),
                        ],
                        keys.SET_VALUES: [
                            ("Context.inputs:useDomainIDEnvVar", True),
                            ("ReadBeams.inputs:lidarPrim", [usdrt.Sdf.Path(path)]),
                            ("Publish.inputs:topicName", "scan"),
                            ("Publish.inputs:nodeNamespace", ns_prefix),
                            ("Publish.inputs:frameId", frame_id),
                        ],
                        keys.CONNECT: [
                            ("Tick.outputs:tick", "ReadBeams.inputs:execIn"),
                            ("ReadBeams.outputs:execOut", "Publish.inputs:execIn"),     # 한 바퀴를 다 돌면
                            ("Context.outputs:context", "Publish.inputs:context"),
                            ("SimTime.outputs:simulationTime", "Publish.inputs:timeStamp"),
                            *[(f"ReadBeams.outputs:{name}", f"Publish.inputs:{name}") for name in beams],
                        ],
                    },
                )
        except BaseException:
            for leftover in (graph_path, path):
                if stage.GetPrimAtPath(leftover):
                    stage.RemovePrim(leftover)
            raise
        for rel in RTX_FRONT_LIDAR_NODES:
            node = stage.GetPrimAtPath(f"{robot_prim_root}/{rel}")
            attr = node.GetAttribute("inputs:enabled") if node else None
            if attr and attr.IsValid():
                attr.Set(False)
    print(f"[carter_usd_setup] 앞 2D 라이다: RTX ({rtx.GetPath()}) 대신 PhysX 라이다 {path} -> {ns_prefix}/scan "
          f"(frame {frame_id}, {spec['rotation_hz']:g} Hz)")
    return path


def lidar_scan_stats(path: str) -> Optional[dict]:
    """PhysX 라이다의 마지막 스캔 요약 (재생 중): 광선 수, 최소 거리 근처 (몸체 안에서 쏨) · 최대 거리 (맞지 않음) 비율."""
    import numpy as np
    from isaacsim.sensors.physx import _range_sensor

    li = _range_sensor.acquire_lidar_sensor_interface()
    if not li.is_lidar_sensor(path):
        return None
    depth = np.asarray(li.get_linear_depth_data(path), dtype=float).ravel()
    if depth.size == 0:
        return dict(rays=0)
    spec = FRONT_LIDAR_SPEC
    return dict(rays=int(depth.size), near=float(np.mean(depth <= spec["min_range"] + 0.01)),
                miss=float(np.mean(depth >= spec["max_range"] - 0.01)), median_m=float(np.median(depth)))


def create_ros2_clock_graph(stage, graph_path: str = "/World/ROS2Clock") -> None:
    """시뮬레이션 시간을 `/clock` 으로 발행합니다 (센서 타임스탬프와 같은 시간).

    없으면 `use_sim_time` 노드들의 시간이 0 에 멈춰, 오래된 스캔 정지 같은 검사가 동작하지 않습니다.
    """
    import omni.graph.core as og

    if stage.GetPrimAtPath(graph_path).IsValid():
        return
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            og.Controller.Keys.CREATE_NODES: [
                ("Tick", "omni.graph.action.OnPlaybackTick"),
                ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            og.Controller.Keys.CONNECT: [
                ("Tick.outputs:tick", "Clock.inputs:execIn"),
                ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ],
        },
    )


def attach_mast_inspection_camera(
    stage,
    robot_prim_root: str = "/World/Robots/NovaCarter",
    pitch_deg: float = MAST_TIER1_PITCH_DEG,
    pan_deg: float = 0.0,
) -> Optional[str]:
    """Attach a mid-height aluminum mast + 2-axis Pan-Tilt D455 camera on Nova Carter's chassis_link.

    Visual-only low-poly geometry (no rigid-body/collision schemas) mounted inside the robot footprint
    so Nav2, 2D LiDAR, airlock clearance (2.20 m), and contact telemetry are unaffected.
    Returns the UsdGeom.Camera prim path, or None if chassis_link is missing.
    """
    from pxr import Gf, UsdGeom

    chassis = stage.GetPrimAtPath(f"{robot_prim_root}/chassis_link")
    if not chassis or not chassis.IsValid():
        return None

    mast_root = f"{robot_prim_root}/{MAST_CAMERA_REL_ROOT}"
    pan_path = f"{robot_prim_root}/{MAST_PAN_REL_PATH}"
    tilt_path = f"{robot_prim_root}/{MAST_TILT_REL_PATH}"
    cam_path = f"{robot_prim_root}/{MAST_CAMERA_REL_PATH}"

    def _box(path: str, center, size, color) -> None:
        cube = UsdGeom.Cube.Define(stage, path)
        cube.CreateSizeAttr(1.0)
        cube.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        xf = UsdGeom.Xformable(cube)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*center))
        xf.AddScaleOp().Set(Gf.Vec3f(*size))

    def _cyl(path: str, center, radius: float, height: float, color, axis: str = "Z") -> None:
        cyl = UsdGeom.Cylinder.Define(stage, path)
        cyl.CreateRadiusAttr(float(radius))
        cyl.CreateHeightAttr(float(height))
        cyl.CreateAxisAttr(axis)
        cyl.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        xf = UsdGeom.Xformable(cyl)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*center))

    UsdGeom.Xform.Define(stage, mast_root)
    px, py, pz = MAST_PIVOT_XYZ_M
    pole_h = max(0.05, pz - MAST_BASE_Z_M - 0.05)
    # Mounting flange + anodized aluminum T-slot mast pole + mid-height collar
    _box(f"{mast_root}/BasePlate", (px, py, MAST_BASE_Z_M + 0.006), (0.11, 0.11, 0.012), (0.12, 0.13, 0.15))
    _cyl(f"{mast_root}/BaseFlange", (px, py, MAST_BASE_Z_M + 0.020), 0.042, 0.018, (0.20, 0.22, 0.25))
    _box(f"{mast_root}/Pole", (px, py, MAST_BASE_Z_M + 0.024 + pole_h * 0.5), (0.036, 0.036, pole_h), (0.22, 0.24, 0.27))
    _cyl(f"{mast_root}/MidCollar", (px, py, MAST_BASE_Z_M + 0.024 + pole_h * 0.5), 0.026, 0.032, (0.14, 0.15, 0.18))
    # Rear offset upper extension pole for 2nd-tier dosimeter probe (behind pan-tilt sweep, inside footprint)
    ext_x = px - 0.052
    ext_bot = pz - 0.055
    ext_h = max(0.05, MAST_UPPER_PROBE_Z_M - ext_bot - 0.025)
    _box(f"{mast_root}/UpperOffsetArm", (px - 0.026, py, ext_bot), (0.056, 0.030, 0.020), (0.15, 0.16, 0.19))
    _box(f"{mast_root}/UpperPole", (ext_x, py, ext_bot + ext_h * 0.5), (0.026, 0.026, ext_h), (0.22, 0.24, 0.27))
    # 2-channel industrial radiation dosimeter probes (lower ~0.55 m world Z, upper ~1.58 m world Z)
    _box(f"{mast_root}/LowerDosimeterBody", (px + 0.040, py, MAST_LOWER_PROBE_Z_M), (0.042, 0.046, 0.072), (0.92, 0.74, 0.10))
    _box(f"{mast_root}/LowerDosimeterCap", (px + 0.040, py, MAST_LOWER_PROBE_Z_M + 0.040), (0.044, 0.048, 0.014), (0.12, 0.13, 0.15))
    _cyl(f"{mast_root}/LowerDosimeterWindow", (px + 0.062, py, MAST_LOWER_PROBE_Z_M), 0.012, 0.006, (0.14, 0.15, 0.17), axis="X")
    _box(f"{mast_root}/UpperDosimeterBody", (ext_x, py, MAST_UPPER_PROBE_Z_M), (0.042, 0.046, 0.072), (0.92, 0.74, 0.10))
    _box(f"{mast_root}/UpperDosimeterCap", (ext_x, py, MAST_UPPER_PROBE_Z_M + 0.040), (0.044, 0.048, 0.014), (0.12, 0.13, 0.15))
    _cyl(f"{mast_root}/UpperDosimeterWindow", (ext_x + 0.022, py, MAST_UPPER_PROBE_Z_M), 0.012, 0.006, (0.14, 0.15, 0.17), axis="X")

    # 2-axis Pan-Tilt actuator assembly: pan_mount (RotateZ) -> tilt_mount (RotateY) -> camera
    pan_xf = UsdGeom.Xform.Define(stage, pan_path)
    pan_api = UsdGeom.Xformable(pan_xf)
    pan_api.ClearXformOpOrder()
    pan_api.AddTranslateOp().Set(Gf.Vec3d(px, py, pz - 0.036))
    pan_api.AddRotateZOp().Set(float(pan_deg))

    # Pan servo turret housing + accent ring + U-yoke + side tilt servo caps
    _cyl(f"{pan_path}/PanServoHousing", (0.0, 0.0, 0.0), 0.028, 0.034, (0.14, 0.16, 0.20))
    _cyl(f"{pan_path}/PanServoRing", (0.0, 0.0, 0.014), 0.030, 0.008, (0.16, 0.52, 0.88))
    _box(f"{pan_path}/BracketBase", (0.0, 0.0, 0.020), (0.040, 0.120, 0.010), (0.12, 0.13, 0.15))
    _box(f"{pan_path}/BracketLeft", (0.0, 0.056, 0.038), (0.034, 0.008, 0.044), (0.12, 0.13, 0.15))
    _box(f"{pan_path}/BracketRight", (0.0, -0.056, 0.038), (0.034, 0.008, 0.044), (0.12, 0.13, 0.15))
    _cyl(f"{pan_path}/TiltServoLeft", (0.0, 0.063, 0.036), 0.014, 0.012, (0.16, 0.52, 0.88), axis="Y")
    _cyl(f"{pan_path}/TiltServoRight", (0.0, -0.063, 0.036), 0.014, 0.012, (0.14, 0.16, 0.20), axis="Y")

    # Tilt mount (+pitch_deg = tilt UP toward 2nd tier -> RotateY = -pitch_deg)
    tilt_xf = UsdGeom.Xform.Define(stage, tilt_path)
    xf_api = UsdGeom.Xformable(tilt_xf)
    xf_api.ClearXformOpOrder()
    xf_api.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.036))
    xf_api.AddRotateYOp().Set(float(-pitch_deg))

    # D455 camera housing (124 x 29 x 26 mm, behind lens plane so it never occludes view)
    _box(f"{tilt_path}/D455Body", (-0.016, 0.0, 0.0), (0.026, 0.124, 0.029), (0.62, 0.64, 0.67))
    _box(f"{tilt_path}/D455FrontGlass", (-0.002, 0.0, 0.0), (0.002, 0.114, 0.022), (0.04, 0.04, 0.06))

    # Single UsdGeom.Camera with exact RealSense D455 optics (aligned to +X forward, +Y left, +Z up)
    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    cam.CreateFocalLengthAttr(MAST_D455_FOCAL_MM)
    cam.CreateHorizontalApertureAttr(MAST_D455_H_APERTURE_MM)
    cam.CreateVerticalApertureAttr(MAST_D455_V_APERTURE_MM)
    cam.CreateFStopAttr(0.0)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))

    m = Gf.Matrix4d(1.0)
    m[0, 0], m[0, 1], m[0, 2] = 0.0, -1.0, 0.0   # camera +X (right) -> robot -Y
    m[1, 0], m[1, 1], m[1, 2] = 0.0, 0.0, 1.0    # camera +Y (up)    -> robot +Z
    m[2, 0], m[2, 1], m[2, 2] = -1.0, 0.0, 0.0   # camera +Z (back)  -> robot -X (looks +X)
    m[3, 0], m[3, 1], m[3, 2] = 0.002, 0.0, 0.0  # 2 mm in front of front glass
    cam_xf = UsdGeom.Xformable(cam)
    cam_xf.ClearXformOpOrder()
    cam_xf.AddTransformOp().Set(m)

    print(
        f"[carter_usd_setup] Attached 2-axis Pan-Tilt D455 mast at {cam_path} "
        f"(pivot={MAST_PIVOT_XYZ_M}, pan={float(pan_deg):+.1f} deg, pitch={float(pitch_deg):+.1f} deg)",
        flush=True,
    )
    return cam_path


def set_mast_camera_pan_deg(
    stage,
    pan_deg: float,
    robot_prim_root: str = "/World/Robots/NovaCarter",
) -> bool:
    """Adjust the mast camera yaw/pan angle in degrees (+left, -right around +Z)."""
    from pxr import UsdGeom

    pan_prim = stage.GetPrimAtPath(f"{robot_prim_root}/{MAST_PAN_REL_PATH}")
    if not pan_prim or not pan_prim.IsValid():
        return False
    xf = UsdGeom.Xformable(pan_prim)
    for op in xf.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeRotateZ:
            op.Set(float(pan_deg))
            return True
    xf.AddRotateZOp().Set(float(pan_deg))
    return True


def set_mast_camera_pitch_deg(
    stage,
    pitch_deg: float,
    robot_prim_root: str = "/World/Robots/NovaCarter",
) -> bool:
    """Adjust the mast camera tilt angle in degrees (+up for 2nd tier, -down for 1st tier)."""
    from pxr import UsdGeom

    tilt_prim = stage.GetPrimAtPath(f"{robot_prim_root}/{MAST_TILT_REL_PATH}")
    if not tilt_prim or not tilt_prim.IsValid():
        return False
    xf = UsdGeom.Xformable(tilt_prim)
    for op in xf.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeRotateY:
            op.Set(float(-pitch_deg))
            return True
    xf.AddRotateYOp().Set(float(-pitch_deg))
    return True


def set_mast_camera_pan_tilt_deg(
    stage,
    pan_deg: float = 0.0,
    pitch_deg: float = MAST_TIER1_PITCH_DEG,
    robot_prim_root: str = "/World/Robots/NovaCarter",
) -> bool:
    """Adjust both mast pan (deg) and pitch (deg) in one call."""
    ok_pan = set_mast_camera_pan_deg(stage, pan_deg, robot_prim_root)
    ok_pitch = set_mast_camera_pitch_deg(stage, pitch_deg, robot_prim_root)
    return ok_pan and ok_pitch


def configure_on_demand_snapshot_camera(
    stage,
    robot_prim_root: str = "/World/Robots/NovaCarter",
    *,
    use_mast_camera: bool = True,
    pitch_deg: float = MAST_TIER1_PITCH_DEG,
) -> Optional[str]:
    """Configure a single On-Demand snapshot camera on Nova Carter with 0% idle GPU overhead.

    Deactivates the continuous `front_hawk` ActionGraph and, by default, attaches the single
    mid-height tiltable mast D455 camera (`z ≈ 1.05 m` world) capable of reading both 1st-tier
    and 2nd-tier drum barcode labels. Set `use_mast_camera=False` to fall back to `front_hawk`.
    """
    fh_graph = stage.GetPrimAtPath(f"{robot_prim_root}/front_hawk")
    if fh_graph and fh_graph.IsValid():
        fh_graph.SetActive(False)

    if use_mast_camera:
        mast_cam = attach_mast_inspection_camera(stage, robot_prim_root, pitch_deg=pitch_deg)
        if mast_cam is not None:
            return mast_cam

    # Fallback: locate the built-in front-left UsdGeom.Camera prim on chassis_link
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



class CarterDriveGate:
    """비상정지 · 워치독 정지 중 `cmd_vel` 이 바퀴에 닿지 않게 막는 주행 그래프 차단기.

    Nova_Carter_ROS 의 `differential_drive` 그래프는 매 프레임 마지막으로 받은 `cmd_vel` 로
    DifferentialController → ArticulationController 를 다시 계산해 바퀴 목표 속도를 덮어씁니다.
    그래서 바퀴 드라이브 목표만 0 으로 바꾸면 Nav2 가 속도를 계속 보낼 때 다시 움직입니다.
    여기서는 DifferentialController 의 선속도 · 각속도 입력 연결을 끊고 0 을 넣어, 컨트롤러가
    감속 한도(maxDeceleration)로 멈춘 뒤 0 rad/s 를 계속 내도록 합니다. 해제하면 원래 연결을 되돌립니다.
    """

    _INPUTS = ("inputs:linearVelocity", "inputs:angularVelocity")
    _ARTICULATION_INPUTS = ("inputs:velocityCommand",)
    _WHEEL_JOINTS = ("joint_wheel_left", "joint_wheel_right", "left_wheel_joint", "right_wheel_joint")
    _RETRY_SEC = 1.0

    def __init__(self, stage, robot_prim_root: str):
        self.stage = stage
        self.robot_prim_root = str(robot_prim_root)
        self.engaged = False
        self.fallback_engaged = False
        self.last_error: str = ""
        self._links: List[tuple] = []                # [(src attr path, dst attr path)]
        self._articulation_links: List[tuple] = []   # fallback: ArticulationController 입력 연결
        self._controller_path: Optional[str] = None
        self._graph_path: Optional[str] = None       # fallback: 주행 ActionGraph prim 경로
        self._held_twist_attrs: List[str] = []       # ROS2SubscribeTwist 의 마지막 수신값 출력
        self._fallback_art_disconnected: bool = False
        self._fallback_graph_disabled: bool = False
        self._next_try_t: float = 0.0

    def _discover(self) -> bool:
        """주행 그래프를 찾습니다. 못 찾은 결과는 저장하지 않고 _RETRY_SEC 마다 다시 찾습니다."""
        if self._links or self._graph_path:
            return True
        import time

        now = time.monotonic()
        if now < self._next_try_t:
            return False
        self._next_try_t = now + self._RETRY_SEC
        from pxr import Usd

        root = self.stage.GetPrimAtPath(self.robot_prim_root)
        if not root or not root.IsValid():
            self.last_error = f"robot prim not found: {self.robot_prim_root}"
            return False
        links: List[tuple] = []
        art_links: List[tuple] = []
        held: List[str] = []
        controller = None
        graph_path = None
        for prim in Usd.PrimRange(root):
            t = prim.GetAttribute("node:type")
            tname = str(t.Get() or "") if t else ""
            if tname.endswith("DifferentialController") and controller is None:
                controller = str(prim.GetPath())
                parent = prim.GetParent()
                while parent and parent.IsValid() and str(parent.GetPath()) != self.robot_prim_root:
                    if parent.GetTypeName() == "OmniGraph":
                        graph_path = str(parent.GetPath())
                        break
                    parent = parent.GetParent()
                for name in self._INPUTS:
                    attr = prim.GetAttribute(name)
                    for src in (attr.GetConnections() if attr else []):
                        links.append((str(src), f"{controller}.{name}"))
                        # BreakVector3.outputs:x ← inputs:tuple ← ROS2SubscribeTwist.outputs:*Velocity
                        vec_node = self.stage.GetPrimAtPath(str(src).split(".")[0])
                        tup = vec_node.GetAttribute("inputs:tuple") if vec_node else None
                        for up in (tup.GetConnections() if tup else []):
                            held.append(str(up))
            elif tname.endswith("ArticulationController"):
                p_str = str(prim.GetPath())
                if graph_path is None or p_str.startswith(graph_path + "/"):
                    for name in self._ARTICULATION_INPUTS:
                        attr = prim.GetAttribute(name)
                        for src in (attr.GetConnections() if attr else []):
                            art_links.append((str(src), f"{p_str}.{name}"))
        if not links and not graph_path:
            self.last_error = "DifferentialController cmd_vel input links not found"
            return False
        self._controller_path = controller
        self._graph_path = graph_path
        self._links = links
        self._articulation_links = art_links
        self._held_twist_attrs = held
        self.last_error = ""
        return True

    @property
    def available(self) -> bool:
        return self._discover()

    def _zero_inputs(self) -> None:
        if not self._controller_path:
            return
        import omni.graph.core as og

        for name in self._INPUTS:
            og.Controller.set(og.Controller.attribute(f"{self._controller_path}.{name}"), 0.0)

    def _links_disconnected(self, link_list: List[tuple]) -> bool:
        if not link_list:
            return False
        from pxr import Sdf

        for _src, dst in link_list:
            attr = self.stage.GetAttributeAtPath(Sdf.Path(dst))
            if attr and attr.GetConnections():
                return False
        return True

    def _inputs_disconnected(self) -> bool:
        return self._links_disconnected(self._links)

    def _halt_wheel_drives(self) -> None:
        try:
            from pxr import Usd, UsdPhysics
        except Exception:  # noqa: BLE001
            return
        root = self.stage.GetPrimAtPath(self.robot_prim_root)
        if not root or not root.IsValid():
            return
        for prim in Usd.PrimRange(root):
            if prim.GetName() in self._WHEEL_JOINTS:
                for axis in ("angular", "rotX", "rotY", "rotZ"):
                    drv = UsdPhysics.DriveAPI.Get(prim, axis)
                    if drv and drv.GetTargetVelocityAttr().IsValid():
                        drv.GetTargetVelocityAttr().Set(0.0)

    def _engage_fallback(self) -> bool:
        """주 입력 연결 해제가 부분 실패했을 때 ArticulationController 속도 입력 차단(+0 주입) 또는 주행 그래프 비활성화로 폴백합니다."""
        import omni.graph.core as og

        # 1) ArticulationController.inputs:velocityCommand 연결만 끊고 [0.0, 0.0] 을 주입해
        #    execIn 이 살아 있는 상태로 매 프레임 0 rad/s 제동을 걸도록 합니다.
        if self._articulation_links:
            if not self._links_disconnected(self._articulation_links):
                for src, dst in self._articulation_links:
                    if self._is_connected(src, dst):
                        try:
                            og.Controller.disconnect(src, dst)
                        except Exception:  # noqa: BLE001
                            pass
            if self._links_disconnected(self._articulation_links):
                for _src, dst in self._articulation_links:
                    try:
                        og.Controller.set(og.Controller.attribute(dst), [0.0, 0.0])
                    except Exception:  # noqa: BLE001
                        pass
                self._halt_wheel_drives()
                self._fallback_art_disconnected = True
                self.fallback_engaged = True
                return True

        # 2) 주행 OmniGraph prim 자체를 비활성화하고 바퀴 DriveAPI 목표 속도를 0 으로 덮어씁니다.
        if self._graph_path:
            gprim = self.stage.GetPrimAtPath(self._graph_path)
            if gprim and gprim.IsValid():
                try:
                    if gprim.IsActive():
                        gprim.SetActive(False)
                except Exception as exc:  # noqa: BLE001
                    self.last_error = f"fallback graph deactivate failed: {exc!r}"
                    return False
                if not gprim.IsActive():
                    self._halt_wheel_drives()
                    self._fallback_graph_disabled = True
                    self.fallback_engaged = True
                    return True
        return False

    def engage(self) -> bool:
        """정지 중 매 스텝 호출해도 됩니다. 주 차단 또는 검증된 폴백 차단이 확인될 때만 True."""
        if not self._discover():
            return False
        import omni.graph.core as og

        try:
            if not self.engaged:
                # 일부 연결만 끊긴 상태여도 engaged 로 두고, 남은 연결은 아래 확인에서 잡아 폴백/재시도합니다.
                self.engaged = True
                for src, dst in self._links:
                    try:
                        og.Controller.disconnect(src, dst)
                    except Exception as exc:  # noqa: BLE001
                        self.last_error = f"disconnect failed: {exc!r}"
            elif not self._inputs_disconnected() and not self.fallback_engaged:
                for src, dst in self._links:
                    try:
                        og.Controller.disconnect(src, dst)
                    except Exception:  # noqa: BLE001
                        pass
            try:
                self._zero_inputs()
            except Exception as exc:  # noqa: BLE001
                self.last_error = f"zero inputs failed: {exc!r}"
            if self._inputs_disconnected():
                self.last_error = ""
                return True
            # 주 입력 연결 해제가 부분 실패했으면 ArticulationController / OmniGraph 비활성화 폴백을 적용하고 검증합니다.
            if self._engage_fallback():
                self.last_error = ""
                return True
            self.last_error = self.last_error or "cmd_vel input still connected after disconnect and fallback"
            return False
        except Exception as exc:  # noqa: BLE001
            if self._engage_fallback():
                self.last_error = ""
                return True
            self.last_error = f"engage failed: {exc!r}"
            return False

    def _is_connected(self, src: str, dst: str) -> bool:
        from pxr import Sdf

        attr = self.stage.GetAttributeAtPath(Sdf.Path(dst))
        if not attr:
            return False
        return any(str(c) == src for c in attr.GetConnections())

    def release(self) -> bool:
        """차단을 풉니다. 다시 잇지 못하면 차단된 채로 두고 False (멈춘 쪽이 안전)."""
        if not self.engaged or (not self._links and not self.fallback_engaged):
            return True
        import omni.graph.core as og

        try:
            if self._fallback_graph_disabled and self._graph_path:
                gprim = self.stage.GetPrimAtPath(self._graph_path)
                if gprim and gprim.IsValid():
                    gprim.SetActive(True)
                    if not gprim.IsActive():
                        self.last_error = "fallback graph reactivate failed"
                        return False
                self._fallback_graph_disabled = False
            if self._fallback_art_disconnected:
                for src, dst in self._articulation_links:
                    if not self._is_connected(src, dst):
                        og.Controller.connect(src, dst)
                self._fallback_art_disconnected = False
            self.fallback_engaged = False
            self._zero_inputs()
            # 정지 전에 받아 둔 속도가 해제 즉시 다시 적용되지 않게 지웁니다. 새 cmd_vel 이 와야 움직입니다.
            for path in self._held_twist_attrs:
                og.Controller.set(og.Controller.attribute(path), [0.0, 0.0, 0.0])
            for src, dst in self._links:
                if not self._is_connected(src, dst):
                    og.Controller.connect(src, dst)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"release failed: {exc!r}"
            return False
        self.engaged = False
        return True
