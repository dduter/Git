"""적재 자리 위 모니터 카메라: Load A · Load B 팔레트를 위에서 한 장씩 찍어 검사 모니터의 적재 탭에 보냅니다.

Isaac Sim 파이썬에서만 씁니다 (monitor_taps.StageTaps 가 모니터가 켜져 있고 팔레타이저가 있을 때 만듦). 카메라 prim 은
세션 레이어에 만들어 재생용 USD 에 저장되지 않고, 렌더 제품은 facility/workcell_vision.py 의 TriggeredFrame 으로 찍을 때만
켭니다 (Cam2 픽업 확인 pickup_camera.py 와 같은 방식. 렌더 제품은 만들 때 미리 만들어 꺼 둠: pickup_camera.prepare_triggered). 제어에는 쓰지 않습니다: 드럼을 내려놓은 뒤 기록용 사진만 찍습니다.

    camera = PalletCamera(stage, {"A": (13.60, 18.45), "B": (15.60, 18.45)}, deck_top_z=0.31)
    camera.request("A", tag)            # 드럼을 내려놓았을 때
    done = camera.update()              # 화면 프레임마다: 다 찍으면 (등급, tag, RGB 또는 None)
    camera.close()
"""
from __future__ import annotations

from collections import deque
from typing import Deque, Dict, Optional, Tuple

import numpy as np

ROOT = "/World/IntakeMonitor"
HEIGHT_ABOVE_DECK_M = 3.1          # 팔레트 윗면 위 카메라 높이: 드럼 윗면(약 0.9 m 위)에서 2.2 m
FOCAL_MM = 24.0                    # 가로 화각 약 47 도: 팔레트 윗면에서 2.7 x 2.0 m (팔레트 1.36 m 와 둘레)
APERTURE_MM = 20.955
RESOLUTION = (800, 600)


class PalletCamera:
    def __init__(self, stage, centers: Dict[str, Tuple[float, float]], deck_top_z: float, *,
                 height: float = HEIGHT_ABOVE_DECK_M, focal_mm: float = FOCAL_MM, resolution=RESOLUTION):
        from pxr import Gf, Usd, UsdGeom

        from facility.workcell_vision import TriggeredFrame

        from .pickup_camera import prepare_triggered

        self.stage = stage
        self.resolution = tuple(int(v) for v in resolution)
        self.paths: Dict[str, str] = {}
        self.frames: Dict[str, TriggeredFrame] = {}
        aspect = self.resolution[1] / self.resolution[0]
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdGeom.Scope.Define(stage, ROOT)
            for grade, (x, y) in sorted(centers.items()):
                path = f"{ROOT}/PalletCam_{grade}"
                camera = UsdGeom.Camera.Define(stage, path)
                camera.GetFocalLengthAttr().Set(float(focal_mm))
                camera.GetHorizontalApertureAttr().Set(APERTURE_MM)
                camera.GetVerticalApertureAttr().Set(APERTURE_MM * aspect)
                camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 20.0))
                eye = Gf.Vec3d(float(x), float(y), float(deck_top_z) + float(height))
                target = Gf.Vec3d(float(x), float(y), float(deck_top_z))
                # 바로 아래를 봅니다. 영상 위쪽 = 월드 +y (ARM #1 쪽), 오른쪽 = 월드 +x
                matrix = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0.0, 1.0, 0.0)).GetInverse()
                xform = UsdGeom.Xformable(camera)
                xform.ClearXformOpOrder()
                xform.AddTransformOp().Set(matrix)
                self.paths[grade] = path
                self.frames[grade] = TriggeredFrame(path, "rgb", self.resolution)
        for frame in self.frames.values():                          # 첫 사진 때 렌더 제품을 만들며 멈추지 않게
            prepare_triggered(frame)
        self._pending: Deque[Tuple[str, object]] = deque()
        self._current: Optional[Tuple[str, object]] = None
        self._frames = 0
        self.captured = 0
        self.failed = 0

    def request(self, grade: str, tag) -> None:
        if grade in self.frames:
            self._pending.append((grade, tag))

    def update(self) -> Optional[Tuple[str, object, Optional[np.ndarray]]]:
        """화면 프레임마다. 요청 하나를 찍어 끝나면 (등급, tag, RGB uint8 또는 None) 을 돌려줍니다."""
        self._frames += 1
        if self._current is None:
            if not self._pending:
                return None
            self._current = self._pending.popleft()
        grade, tag = self._current
        done, image = self.frames[grade].acquire(self._frames)
        if not done:
            return None
        self._current = None
        rgb = None
        if image is not None and np.ndim(image) == 3 and np.shape(image)[2] >= 3:
            rgb = np.ascontiguousarray(np.asarray(image)[:, :, :3], dtype=np.uint8)
            self.captured += 1
        else:
            self.failed += 1
        return grade, tag, rgb

    def close(self) -> None:
        from pxr import Usd

        for frame in self.frames.values():
            try:
                frame.close()
            except Exception:
                pass
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            if self.stage.GetPrimAtPath(ROOT):
                self.stage.RemovePrim(ROOT)

    def summary(self) -> Dict:
        return dict(paths=dict(self.paths), captured=self.captured, failed=self.failed,
                    pending=len(self._pending) + (self._current is not None))
