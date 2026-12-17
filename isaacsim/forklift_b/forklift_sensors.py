"""Lightweight Sim2Real sensor suite for Forklift B (`ABB F702`).

1. Single horizontal 2D RTX LiDAR (`/forklift_b/scan` when ROS 2 bridge is active)
2. On-Demand low-resolution docking camera (`320x240`, 0% idle GPU overhead):
   activated only during final pallet pocket approach to estimate `(dx, dy, dyaw)`
   fine alignment offset.

Note: Intentionally uses Isaac Sim's native sensor execution without custom
cross-sensor rate limiters or sync timers so global sensor scheduling can be
tuned later at the facility level without conflicts.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple


DEFAULT_LIDAR_CONFIG = "Example_Rotary_2D"
DEFAULT_LIDAR_TOPIC = "/forklift_b/scan"
DEFAULT_LIDAR_FRAME = "forklift_b/base_scan"
DEFAULT_DOCK_CAM_RES = (320, 240)
DEFAULT_DOCK_TRIGGER_DIST_M = 1.60


class _FallbackTriggeredFrame:
    """Minimal On-Demand RenderProduct wrapper matching `facility.workcell_vision.TriggeredFrame`."""

    def __init__(self, camera_path: str, annotator_name: str, resolution: Tuple[int, int]):
        self.camera_path = camera_path
        self.annotator_name = annotator_name
        self.resolution = resolution
        self.product = None
        self.annotator = None
        self.frame_started: Optional[int] = None

    def acquire(self, frame_number: int):
        import numpy as np

        try:
            if self.frame_started is None:
                import omni.replicator.core as rep

                if self.product is None:
                    self.product = rep.create.render_product(self.camera_path, self.resolution)
                    self.annotator = rep.AnnotatorRegistry.get_annotator(self.annotator_name)
                    self.annotator.attach([self.product.path])
                self.product.hydra_texture.set_updates_enabled(True)
                self.frame_started = frame_number
                return False, None
            elapsed = frame_number - self.frame_started
            if elapsed < 4:
                return False, None
            data = self.annotator.get_data()
            if data is not None and np.size(data):
                image = np.array(data, copy=True)
                self.cancel()
                return True, image
            if elapsed < 16:
                return False, None
        except Exception as exc:
            print(f"[forklift_sensors] {self.camera_path}: {exc}", flush=True)
        self.cancel()
        return True, None

    def cancel(self) -> None:
        if self.frame_started is not None and self.product is not None:
            self.product.hydra_texture.set_updates_enabled(False)
            self.frame_started = None

    def close(self) -> None:
        self.cancel()
        if self.product is not None:
            try:
                self.annotator.detach([self.product.path])
            except Exception:
                pass
            try:
                self.product.destroy()
            except Exception:
                pass
            self.product = None


def _make_triggered_frame(camera_path: str, resolution: Tuple[int, int]):
    try:
        from facility.workcell_vision import TriggeredFrame

        return TriggeredFrame(camera_path, "rgb", resolution)
    except Exception:
        return _FallbackTriggeredFrame(camera_path, "rgb", resolution)


def attach_forklift_2d_lidar(
    stage,
    forklift_prim_path: str = "/World/Robots/ForkliftB",
    *,
    config_name: str = DEFAULT_LIDAR_CONFIG,
    topic_name: str = DEFAULT_LIDAR_TOPIC,
    frame_id: str = DEFAULT_LIDAR_FRAME,
) -> Optional[str]:
    """Attach a single horizontal 2D RTX LiDAR under ForkliftB and optionally bridge `/forklift_b/scan`.

    Returns the created LiDAR prim path on success, or `None` if Isaac Sim RTX sensor
    extensions are unavailable (e.g. pure-CPU unit tests).
    """
    try:
        import omni.kit.app
        import omni.kit.commands
        from pxr import Gf, UsdGeom
    except Exception:
        return None

    parent_path = f"{forklift_prim_path}/chassis_link"
    parent_prim = stage.GetPrimAtPath(parent_path)
    if not parent_prim or not parent_prim.IsValid():
        parent_path = forklift_prim_path
        parent_prim = stage.GetPrimAtPath(parent_path)
    if not parent_prim or not parent_prim.IsValid():
        return None

    lidar_path = f"{parent_path}/front_2d_lidar"
    if not stage.GetPrimAtPath(lidar_path).IsValid():
        try:
            # Mount at front-low bumper height facing fork-forward (-X in ForkliftB local frame)
            _, sensor = omni.kit.commands.execute(
                "IsaacSensorCreateRtxLidar",
                path=lidar_path,
                parent=None,
                config=config_name,
                translation=(0.0, 0.0, 0.25),
                orientation=Gf.Quatd(0.0, 0.0, 0.0, 1.0),  # 180 deg around Z -> -X forward
            )
            if sensor is None:
                return None
        except Exception as exc:
            print(f"[forklift_sensors] 2D RTX LiDAR creation skipped: {exc}", flush=True)
            return None

    # Bridge to ROS 2 `/forklift_b/scan` only if `isaacsim.ros2.bridge` is already active.
    try:
        ext_mgr = omni.kit.app.get_app().get_extension_manager()
        if ext_mgr.is_extension_enabled("isaacsim.ros2.bridge"):
            graph_path = f"{forklift_prim_path}/ForkliftLidarROS2Graph"
            if not stage.GetPrimAtPath(graph_path).IsValid():
                import omni.graph.core as og
                import omni.replicator.core as rep

                rp = rep.create.render_product(lidar_path, (1, 1))
                og.Controller.edit(
                    {"graph_path": graph_path, "evaluator_name": "execution"},
                    {
                        og.Controller.Keys.CREATE_NODES: [
                            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("PublishScan", "isaacsim.ros2.bridge.ROS2RtxLidarHelper"),
                        ],
                        og.Controller.Keys.CONNECT: [
                            ("OnPlaybackTick.outputs:tick", "PublishScan.inputs:execIn"),
                        ],
                        og.Controller.Keys.SET_VALUES: [
                            ("PublishScan.inputs:renderProductPath", rp.path),
                            ("PublishScan.inputs:topicName", topic_name),
                            ("PublishScan.inputs:frameId", frame_id),
                            ("PublishScan.inputs:type", "laser_scan"),
                            ("PublishScan.inputs:fullScan", True),
                        ],
                    },
                )
    except Exception as exc:
        print(f"[forklift_sensors] 2D RTX LiDAR ROS 2 bridge skipped: {exc}", flush=True)

    return lidar_path


def create_forklift_docking_camera(
    stage,
    forklift_prim_path: str = "/World/Robots/ForkliftB",
    *,
    focal_length_mm: float = 18.0,
) -> Optional[str]:
    """Create a low-res forward-looking USD camera on the lift carriage for On-Demand docking."""
    try:
        from pxr import Gf, UsdGeom
    except Exception:
        return None

    lift_path = f"{forklift_prim_path}/lift"
    lift_prim = stage.GetPrimAtPath(lift_path)
    if not lift_prim or not lift_prim.IsValid():
        return None

    cam_path = f"{lift_path}/docking_camera"
    if not stage.GetPrimAtPath(cam_path).IsValid():
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(float(focal_length_mm))
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(0.10, 25.0))
        # Look forward (-X in lift local frame) and slightly downward toward the pallet pockets
        view = Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(-0.82, 0.0, 1.05),
            Gf.Vec3d(-2.50, 0.0, 0.25),
            Gf.Vec3d(0.0, 0.0, 1.0),
        )
        cam.AddTransformOp().Set(view.GetInverse())
    return cam_path


def estimate_pallet_dock_offset_from_rgb(
    rgb_image,
    *,
    horizontal_fov_rad: float = 1.05,
    nominal_distance_m: float = 1.40,
    max_lateral_m: float = 0.08,
    max_yaw_rad: float = 0.04,
) -> Optional[Tuple[float, float, float]]:
    """Estimate `(dx_local_m, dy_local_m, dyaw_rad)` of a pallet in front of the forks from RGB.

    Returns `(dx_local_m, dy_local_m, dyaw_rad)` in fork-local frame (`+X` forward, `+Y` left),
    or `None` if no reliable pallet/pocket silhouette is detected.
    """
    import numpy as np

    if rgb_image is None:
        return None
    img = np.asarray(rgb_image)
    if img.ndim != 3 or img.shape[0] < 32 or img.shape[1] < 32 or img.shape[2] < 3:
        return None

    rgb = img[..., :3].astype(np.float32)
    h, w, _ = rgb.shape
    # Focus on lower-center ROI where the pallet deck & fork pockets appear during approach
    y0, y1 = int(h * 0.42), int(h * 0.92)
    x0, x1 = int(w * 0.15), int(w * 0.85)
    roi = rgb[y0:y1, x0:x1]
    if roi.size == 0:
        return None

    r, g, b = roi[..., 0], roi[..., 1], roi[..., 2]
    # Detect warm wood pallet slats or bright steel pallet edges against dark concrete floor
    wood_mask = (r > g * 1.08) & (g > b * 1.05) & (r > 65.0)
    bright_mask = (r > 110.0) & (g > 110.0) & (b > 105.0)
    mask = wood_mask | bright_mask
    count = int(mask.sum())
    if count < 40:
        return None

    _, cols = np.nonzero(mask)
    cx_roi = float(cols.mean()) + x0
    # Positive image-right offset corresponds to target being to the right (-Y in fork-local frame)
    norm_u = (cx_roi - (w * 0.5)) / (w * 0.5)
    angle_rad = -norm_u * (horizontal_fov_rad * 0.5)
    dy_local_m = max(-max_lateral_m, min(max_lateral_m, nominal_distance_m * math.tan(angle_rad)))
    dyaw_rad = max(-max_yaw_rad, min(max_yaw_rad, angle_rad * 0.5))
    return (0.0, float(dy_local_m), float(dyaw_rad))


class ForkliftDockingCamera:
    """On-Demand docking vision controller with 0% idle GPU overhead."""

    def __init__(
        self,
        camera_path: Optional[str],
        *,
        resolution: Tuple[int, int] = DEFAULT_DOCK_CAM_RES,
    ):
        self.camera_path = camera_path
        self.resolution = resolution
        self._trigger = _make_triggered_frame(camera_path, resolution) if camera_path else None
        self.last_offset_local: Optional[Tuple[float, float, float]] = None

    def step_capture(self, frame_number: int) -> Tuple[bool, Optional[Tuple[float, float, float]]]:
        """Advance On-Demand capture by one frame. Returns `(done, offset_local)`."""
        if self._trigger is None:
            return True, None
        done, img = self._trigger.acquire(frame_number)
        if not done:
            return False, None
        # [한글] 촬영이 끝나면 렌더 화면을 없앤다. 남겨 두면 이후 모든 프레임이 느려진다
        self._trigger.close()
        offset = estimate_pallet_dock_offset_from_rgb(img)
        self.last_offset_local = offset
        return True, offset

    def cancel(self) -> None:
        if self._trigger is not None:
            self._trigger.cancel()

    def close(self) -> None:
        if self._trigger is not None:
            self._trigger.close()
