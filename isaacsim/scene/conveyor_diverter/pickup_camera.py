"""Cam2 픽업 확인 (ROS 2 제어 cams): 픽업 지점 위에서 아래를 보는 깊이 카메라. 요청을 받을 때만 렌더합니다.

Isaac Sim 파이썬에서만 씁니다 (line_runtime 이 INTAKE_CONTROL 에 cams 가 있을 때 만듦). 시설 sim_runner 의 Cam2_PickupDepth 와
같은 배치 · 렌즈입니다 (config/ros_control.yaml 의 pickup_camera). 카메라 prim 은 세션 레이어에 만들어 재생용 USD 에 저장되지
않고, 렌더 제품은 facility/workcell_vision.py 의 TriggeredFrame 으로 찍을 때만 켭니다.

    camera = PickupCamera(stage, config, pickup_xy, top_z)
    camera.request({"drum": 3, "request": 7})       # cam2/request 를 받으면
    shot = camera.update()                          # 화면 프레임마다. 다 찍으면 (captures 로 보낼 일, 깊이 영상 | None), 아니면 None
    camera.close()

깊이 영상은 파일로 저장하지 않습니다: line_runtime 이 cam2/depth 토픽 (sensor_msgs/Image 32FC1) 으로 보내고, 그 header.stamp 를
일의 image_stamp 로 적습니다. 드럼 윗면 원 맞춤은 ROS 2 의 cam2 노드가 합니다.
"""
from __future__ import annotations

from collections import deque
from typing import Deque, Dict, Optional, Tuple

import numpy as np


def prepare_triggered(frame) -> None:
    """facility.workcell_vision.TriggeredFrame 의 렌더 제품을 미리 만들어 꺼 둡니다.

    TriggeredFrame 은 첫 촬영 때 렌더 제품을 만드는데, 재생 중에 만들면 그 프레임이 한 번 크게 멈춥니다 (렌더 텍스처 ·
    annotator 그래프를 새로 만듦). 재생을 시작할 때 만들어 두면 찍을 때는 켜고 끄기만 합니다. 실패하면 처음처럼 찍을 때 만듭니다.
    """
    if frame.product is not None:
        return
    try:
        import omni.replicator.core as rep

        frame.product = rep.create.render_product(frame.camera_path, frame.resolution)
        frame.annotator = rep.AnnotatorRegistry.get_annotator(frame.annotator_name)
        frame.annotator.attach([frame.product.path])
        frame.product.hydra_texture.set_updates_enabled(False)
    except Exception as exc:
        print(f"[intake] {frame.camera_path}: 렌더 제품을 미리 만들지 못함, 찍을 때 만듭니다 ({exc!r})", flush=True)
        product, frame.product, frame.annotator = frame.product, None, None
        if product is not None:
            try:
                product.destroy()
            except Exception:
                pass


class PickupCamera:
    def __init__(self, stage, config, xy: Tuple[float, float], top_z: float):
        from pxr import Gf, Usd, UsdGeom

        from facility.workcell_vision import TriggeredFrame

        self.stage, self.config = stage, config
        self.xy = (float(xy[0]), float(xy[1]))
        self.top_z = float(top_z)
        self.camera_z = self.top_z + config.height_above_top
        self.path = config.prim_path
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            camera = UsdGeom.Camera.Define(stage, self.path)
            camera.GetFocalLengthAttr().Set(float(config.focal_mm))
            camera.GetHorizontalApertureAttr().Set(float(config.aperture_mm))
            camera.GetVerticalApertureAttr().Set(float(config.aperture_mm))
            camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 20.0))
            eye = Gf.Vec3d(self.xy[0], self.xy[1], self.camera_z)
            target = Gf.Vec3d(self.xy[0], self.xy[1], self.top_z)
            # 바로 아래를 봅니다. 영상 위쪽 = 월드 +y, 오른쪽 = 월드 +x (cam2 노드의 원 맞춤 결과가 곧 월드 오프셋)
            matrix = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0.0, 1.0, 0.0)).GetInverse()
            xform = UsdGeom.Xformable(camera)
            xform.ClearXformOpOrder()
            xform.AddTransformOp().Set(matrix)
        self.frame = TriggeredFrame(self.path, "distance_to_image_plane", tuple(config.resolution))
        prepare_triggered(self.frame)                               # 첫 요청 때 렌더 제품을 만들며 멈추지 않게
        self._pending: Deque[Dict] = deque()
        self._current: Optional[Dict] = None
        self._frames = 0
        self.captured = 0
        self.failed = 0

    def request(self, request: Dict) -> None:
        self._pending.append(dict(request))

    def update(self) -> Optional[Tuple[Dict, Optional[np.ndarray]]]:
        """화면 프레임마다. 요청 하나를 찍어 끝나면 (captures 로 보낼 일, 깊이 영상 H x W float32 m | 못 찍었으면 None)."""
        self._frames += 1
        if self._current is None:
            if not self._pending:
                return None
            self._current = self._pending.popleft()
        done, depth = self.frame.acquire(self._frames)
        if not done:
            return None
        request, self._current = self._current, None
        drum = int(request.get("drum", 0))
        if depth is not None:
            depth = np.ascontiguousarray(depth, dtype=np.float32)
            self.captured += 1
        else:
            self.failed += 1
        return (dict(drum=drum, shot="pickup", kind="pickup", camera="cam2", request=request.get("request"),
                     captured=depth is not None, camera_xy=[round(self.xy[0], 4), round(self.xy[1], 4)],
                     camera_z=round(self.camera_z, 4), expected_z=round(self.top_z, 4),
                     focal_ratio=round(self.config.focal_ratio, 6)), depth)

    def close(self) -> None:
        from pxr import Usd

        try:
            self.frame.close()
        finally:
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                if self.stage.GetPrimAtPath(self.path):
                    self.stage.RemovePrim(self.path)

    def summary(self) -> Dict:
        return dict(path=self.path, xy=list(self.xy), camera_z=round(self.camera_z, 3), captured=self.captured,
                    failed=self.failed, pending=len(self._pending) + (self._current is not None))
