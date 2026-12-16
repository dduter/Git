"""찍을 때만 쓰는 카메라를 렌더 제품을 켜고 끄지 않고 찍기 (Isaac Sim 안에서만: omni · pxr 은 함수 안에서).

왜: 렌더 제품을 찍을 때만 켜면 (hydra_texture.set_updates_enabled(True/False)) Kit 은 켤 때마다 뷰포트를 새로 만들고 끌 때마다
지웁니다 (Kit 로그의 UsdContext::createViewportImpl / destroyViewport). 그때마다 렌더러가 모든 뷰 (화면 뷰포트 · Nova Carter
RTX 라이다 · 카메라) 의 배치를 다시 잡고 (rtx.multigpumanager "switching to 1x1 layout") RTX 라이다 센서를 다시 초기화해
(약 100 ms) 렌더가 한 번에 약 150 ms 멈추고, 화면 뷰포트의 시간 누적이 끊겨 화면 밝기가 한꺼번에 바뀝니다 (깜빡임).
2026-12-16 반입 라인 21 분 실행: 켜고 끄기 394 번 (순찰 돛대 카메라 71 · 검사 47 · 재포장 18 · Cam2 12 · 적재 모니터 11 ·
ARM #3 5 번 켬), 파이썬 몫이 10 ms 안인 프레임 튐 301 번 중 190 번이 켜고 끈 프레임 (아무 때나는 5 %), 뷰포트 화면 기록에서는
켜고 끈 18 번 모두 0.3 초 안에 화면 칸 절반 넘게 밝기가 바뀜 (아무 때나는 8 %).

어떻게 (INTAKE_CAPTURE_VIEWS=shared): 해상도가 같은 카메라끼리 렌더 제품 하나 (SharedView) 를 재생 내내 켜 두고, 찍을 때
그 렌더 제품의 카메라만 바꿉니다 (UsdRender.Product 의 camera 관계, isaacsim.core.utils.render_product.set_camera_prim_path 와
같음). 찍지 않을 때는 아무것도 보이지 않는 주차 카메라 (PARK_CAMERA: 시설 아래 1 km, 클리핑 1 ~ 2 cm) 를 가리켜 렌더 몫을
줄입니다. 뷰 수가 재생 중에 바뀌지 않으므로 위의 다시 만들기가 없습니다. annotator 는 기본으로 GPU (cuda) 에 두어 매 프레임의
CPU 복사가 없고 읽을 때만 CPU 로 가져옵니다 (켜고 끄지 않으므로 live_inspection 의 cuda 문제 (다시 켠 직후 읽으면 죽음) 와
상관없음). 한 렌더 제품은 한 번에 한 카메라만 찍습니다: 다른 카메라가 쓰는 중이면 claim() 이 None 이고 다음 프레임에 다시 부릅니다.
카메라를 바꾼 직후 몇 프레임은 앞 카메라 영상이 나오므로 부르는 쪽이 예전처럼 warmup 프레임을 기다립니다 (claim() 이 돌려주는
번호가 바뀌면 처음부터 다시 셈).

한 장 (INTAKE_CAPTURE_CANVAS=WxH, intake_line.sh 기본 1280x800): 켜 둔 렌더 제품 하나하나가 매 프레임 렌더 스레드 몫을
쓰므로 (2026-12-16 19:24 실행: 검사 카메라 둘 + 공유 4 개를 켜 두자 라인 구간 28 -> 22 프레임/초), 그 크기 안에 들어가는
해상도의 카메라는 모두 그 크기의 렌더 제품 하나 (캔버스) 를 함께 씁니다. 렌더러는 카메라 prim 의 가로 · 세로 조리개를 그대로
쓰므로 (intake_v2 에서 시험으로 확인), 찍는 동안만 그 카메라의 조리개를 캔버스 크기에 맞춰 키우면 (가로 x W / w, 세로 x H / h,
세션 레이어) 픽셀 하나의 화각과 광축이 그대로여서 캔버스 가운데 w x h 를 잘라 낸 것이 원래 해상도로 렌더한 영상과 같습니다
(주점이 가운데이고 W - w, H - h 가 짝수일 때. 아니면 그 해상도는 따로 렌더 제품). 놓을 때 원래 조리개로 돌립니다.
캔버스와 같은 해상도의 카메라 (ARM #3 손목 · 순찰 돛대) 는 조리개를 바꾸지 않습니다.

  INTAKE_CAPTURE_VIEWS   toggle (환경 변수가 없을 때: 예전처럼 카메라마다 렌더 제품, 찍을 때만 켬) | shared (intake_line.sh 기본)
  INTAKE_CAPTURE_DEVICE  cuda (기본) | cpu      shared 렌더 제품의 annotator 자리 (cpu 면 매 프레임 CPU 로 복사)
  INTAKE_CAPTURE_CANVAS  WxH (shared 일 때 렌더 제품 하나로 모음) | 없음 · off (해상도마다 렌더 제품)

  view = capture_views.view((1280, 720), ("rgb", "distance_to_image_plane"))   # 재생 전에 (해상도가 같으면 같은 렌더 제품)
  generation = view.claim(owner, "/World/.../Cam")    # 프레임마다. None: 다른 카메라가 쓰는 중 / 번호가 바뀌면 warmup 다시
  rgb = view.read(owner, "rgb")                       # warmup 뒤 (CPU numpy, 아직 없으면 None)
  view.release(owner)                                 # 다 찍음: 주차 카메라로
"""
from __future__ import annotations

import os
from typing import Callable, Dict, Hashable, Iterable, Optional, Sequence, Tuple

import numpy as np

MODE_ENV = "INTAKE_CAPTURE_VIEWS"
MODES = ("toggle", "shared")
DEVICE_ENV = "INTAKE_CAPTURE_DEVICE"
DEVICES = ("cuda", "cpu")
CANVAS_ENV = "INTAKE_CAPTURE_CANVAS"
PARK_CAMERA = "/World/CaptureViews/Park"           # 세션 레이어에만 (재생용 USD 에 저장되지 않음)
PARK_Z = -1000.0                                   # 주차 카메라 높이 (m): 아래 (-z) 를 보면 아무것도 없음
PARK_CLIP = (0.01, 0.02)                           # 클리핑 (m): 2 cm 앞까지만 그림
STALE_FRAMES = 300                                 # 이만큼 (Kit 프레임) claim · read 를 부르지 않은 주인은 내보냄 (찍다 만 요청)


def mode() -> str:
    text = os.environ.get(MODE_ENV, "").strip().lower()
    if text in ("", "toggle"):
        return "toggle"
    if text == "shared":
        return "shared"
    raise ValueError(f"{MODE_ENV} 는 {' 또는 '.join(MODES)} 입니다: {text!r}")


def shared() -> bool:
    return mode() == "shared"


def device() -> str:
    text = os.environ.get(DEVICE_ENV, "").strip().lower() or "cuda"
    if text not in DEVICES:
        raise ValueError(f"{DEVICE_ENV} 는 {' 또는 '.join(DEVICES)} 입니다: {text!r}")
    return text


def canvas() -> Optional[Tuple[int, int]]:
    """INTAKE_CAPTURE_CANVAS 의 (W, H). 없거나 off 면 None (해상도마다 렌더 제품)."""
    text = os.environ.get(CANVAS_ENV, "").strip().lower()
    if text in ("", "off", "none", "0"):
        return None
    try:
        w, h = (int(v) for v in text.split("x"))
    except ValueError:
        raise ValueError(f"{CANVAS_ENV} 는 WxH (예: 1280x800) 또는 off 입니다: {text!r}") from None
    if w <= 0 or h <= 0:
        raise ValueError(f"{CANVAS_ENV} 는 양수 WxH 입니다: {text!r}")
    return w, h


def fits(resolution: Sequence[int], size: Sequence[int]) -> bool:
    """resolution 을 size 캔버스 가운데에서 잘라 낼 수 있는지 (작거나 같고, 남는 폭 · 높이가 짝수라 가운데가 픽셀 경계)."""
    w, h, cw, ch = int(resolution[0]), int(resolution[1]), int(size[0]), int(size[1])
    return 0 < w <= cw and 0 < h <= ch and (cw - w) % 2 == 0 and (ch - h) % 2 == 0


def host(data) -> np.ndarray:
    """annotator 값 -> CPU numpy (live_inspection._host 와 같음). 비어 있으면 크기 0 배열."""
    if isinstance(data, np.ndarray):
        return data
    if hasattr(data, "numpy"):                                   # 아직 비어 있는 Warp 배열 등
        return np.zeros((0,), np.uint8) if getattr(data, "size", 0) == 0 else np.asarray(data.numpy())
    if data is None:
        return np.zeros((0,), np.uint8)
    return np.asarray(data)


class SharedView:
    """해상도가 같은 카메라들이 함께 쓰는 렌더 제품 하나 (재생 내내 켜 둠). Isaac Sim 에 묶인 일은 받은 함수로만 합니다:

    attach(name) -> annotator     이 렌더 제품에 annotator 를 붙여 돌려줌
    aim(camera_path)              렌더 제품의 카메라를 바꿈
    clock() -> int                Kit 프레임 번호 (찍다 만 주인을 내보낼 때 씀)
    """

    def __init__(self, resolution: Sequence[int], product, attach: Callable[[str], object], aim: Callable[[str], None],
                 clock: Callable[[], int], park: str = PARK_CAMERA,
                 optics: Optional[Callable[[str, Optional[Tuple[float, float]]], None]] = None):
        """optics(camera_path, (가로 배율, 세로 배율) | None): 그 카메라의 조리개를 배율만큼 키움 / None 이면 원래대로 (캔버스)."""
        self.resolution = (int(resolution[0]), int(resolution[1]))
        self.product = product
        self._attach, self._aim, self._clock, self._optics = attach, aim, clock, optics
        self.park = str(park)
        self.annotators: Dict[str, object] = {}
        self.owner: Optional[Hashable] = None
        self.camera = self.park                     # 만들 때 주차 카메라를 가리킴
        self._scaled: Optional[str] = None          # 조리개를 키워 둔 카메라 (놓을 때 되돌림)
        self.generation = 0                         # 찍기를 새로 시작할 때마다 (주인 · 카메라가 바뀜) 1 씩
        self._touched = 0
        self.claims = 0                             # 찍기를 시작한 횟수
        self.waits = 0                              # 다른 카메라가 쓰는 중이라 기다린 프레임 수
        self.evictions = 0                          # 찍다 만 주인을 내보낸 횟수

    def want(self, names: Iterable[str]) -> None:
        """annotator 를 붙입니다 (이미 있으면 그대로). 재생 중에 붙이면 Replicator 그래프를 다시 만들므로 재생 전에 부릅니다."""
        for name in names:
            if name not in self.annotators:
                self.annotators[name] = self._attach(name)

    def claim(self, owner: Hashable, camera_path: str, scale: Optional[Tuple[float, float]] = None) -> Optional[int]:
        """owner 가 camera_path 로 찍습니다 (프레임마다 불러도 됨). 다른 주인이 쓰는 중이면 None.
        돌려주는 번호가 지난번과 다르면 카메라를 막 바꾼 것이라 warmup 을 처음부터 셉니다.
        scale: 캔버스보다 작은 해상도의 카메라면 조리개 배율 (CanvasCrop 이 줌)."""
        now = int(self._clock())
        if self.owner is not None and self.owner != owner and now - self._touched > STALE_FRAMES:
            self.owner = None                       # 찍다 말고 놓지 않은 주인
            self.evictions += 1
        if self.owner is not None and self.owner != owner:
            self.waits += 1
            return None
        if self.owner is None or self.camera != str(camera_path):
            self.owner = owner
            self.generation += 1
            self.claims += 1
            self._point(str(camera_path), scale)
        self._touched = now
        return self.generation

    def read(self, owner: Hashable, name: str) -> Optional[np.ndarray]:
        """지금 영상 (CPU numpy). 주인이 아니거나 아직 없으면 None."""
        if self.owner is None or self.owner != owner or name not in self.annotators:
            return None
        self._touched = int(self._clock())
        data = host(self.annotators[name].get_data(device="cpu"))
        return data if data.size else None

    def release(self, owner: Hashable) -> None:
        """다 찍음 (주인일 때만): 주차 카메라로 돌려 다음 주인을 받습니다."""
        if self.owner is not None and self.owner == owner:
            self.owner = None
            self._point(self.park)

    def _point(self, camera_path: str, scale: Optional[Tuple[float, float]] = None) -> None:
        if camera_path == self.camera:
            return
        if self._scaled is not None and self._optics is not None:
            self._optics(self._scaled, None)        # 앞 카메라의 조리개를 원래대로
            self._scaled = None
        if scale is not None and self._optics is not None and camera_path != self.park:
            self._optics(camera_path, scale)
            self._scaled = camera_path
        self._aim(camera_path)
        self.camera = camera_path

    def summary(self) -> Dict:
        return dict(resolution=list(self.resolution), annotators=sorted(self.annotators), claims=self.claims,
                    waits=self.waits, evictions=self.evictions, camera=self.camera)


class CanvasCrop:
    """캔버스 (더 큰 SharedView) 를 함께 쓰는 작은 해상도: 찍는 동안 카메라 조리개를 캔버스에 맞춰 키우고, 읽은 영상의
    가운데 resolution 만큼을 잘라 돌려줍니다 (모듈 설명). claim · read · release 는 SharedView 와 같습니다."""

    def __init__(self, base: SharedView, resolution: Sequence[int]):
        w, h = int(resolution[0]), int(resolution[1])
        cw, ch = base.resolution
        if not fits((w, h), (cw, ch)):
            raise ValueError(f"{w}x{h} 는 캔버스 {cw}x{ch} 가운데에서 잘라 낼 수 없습니다")
        self.base = base
        self.resolution = (w, h)
        self.scale = (cw / w, ch / h)
        self.offset = ((cw - w) // 2, (ch - h) // 2)

    @property
    def annotators(self) -> Dict[str, object]:
        return self.base.annotators

    def want(self, names: Iterable[str]) -> None:
        self.base.want(names)

    def claim(self, owner: Hashable, camera_path: str) -> Optional[int]:
        return self.base.claim(owner, camera_path, self.scale)

    def read(self, owner: Hashable, name: str) -> Optional[np.ndarray]:
        data = self.base.read(owner, name)
        if data is None:
            return None
        cw, ch = self.base.resolution
        if data.ndim < 2 or data.shape[0] != ch or data.shape[1] != cw:
            return None                             # 캔버스 크기가 아닌 값 (아직 렌더 전 등)
        (x, y), (w, h) = self.offset, self.resolution
        return np.ascontiguousarray(data[y:y + h, x:x + w])

    def release(self, owner: Hashable) -> None:
        self.base.release(owner)

    def summary(self) -> Dict:
        return dict(self.base.summary(), crop=list(self.resolution))


_VIEWS: Dict[Tuple[int, int], SharedView] = {}
_STAGE_ID: Optional[int] = None                     # 렌더 제품을 만든 스테이지 (다른 스테이지를 열면 새로 만듦)


def view(resolution: Sequence[int], annotators: Iterable[str] = ("rgb",)):
    """해상도 resolution 을 찍을 SharedView (없으면 만듦) 에 annotators 를 붙여 돌려줍니다. 재생 전에 부릅니다.
    캔버스 (INTAKE_CAPTURE_CANVAS) 안에 들어가는 해상도면 캔버스를 함께 쓰는 CanvasCrop (같은 크기면 캔버스 자체)."""
    import omni.usd

    global _STAGE_ID
    stage_id = int(omni.usd.get_context().get_stage_id())
    if stage_id != _STAGE_ID:
        _VIEWS.clear()
        _STAGE_ID = stage_id
    return _lookup((int(resolution[0]), int(resolution[1])), annotators, canvas(), _make)


def _lookup(key: Tuple[int, int], annotators: Iterable[str], size: Optional[Tuple[int, int]],
            make: Callable[[Tuple[int, int]], SharedView]):
    """view() 의 Isaac Sim 없는 부분 (시험용): 캔버스에 들어가면 캔버스 렌더 제품을, 아니면 해상도마다 렌더 제품을."""
    base_key = size if size is not None and fits(key, size) else key
    shared_view = _VIEWS.get(base_key)
    if shared_view is None:
        shared_view = _VIEWS[base_key] = make(base_key)
    shared_view.want(annotators)
    return shared_view if base_key == key else CanvasCrop(shared_view, key)


def views() -> Dict[Tuple[int, int], SharedView]:
    return dict(_VIEWS)


def summary() -> Dict:
    return {f"{w}x{h}": v.summary() for (w, h), v in sorted(_VIEWS.items())}


def _park_camera(stage) -> str:
    from pxr import Gf, Usd, UsdGeom

    prim = stage.GetPrimAtPath(PARK_CAMERA)
    if prim and prim.IsA(UsdGeom.Camera):
        return PARK_CAMERA
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        UsdGeom.Scope.Define(stage, PARK_CAMERA.rsplit("/", 1)[0])
        camera = UsdGeom.Camera.Define(stage, PARK_CAMERA)
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(*PARK_CLIP))
        xform = UsdGeom.Xformable(camera)
        xform.ClearXformOpOrder()
        xform.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, PARK_Z))   # 카메라는 -z (아래) 를 봄
    return PARK_CAMERA


def _make(resolution: Tuple[int, int]) -> SharedView:
    import omni.kit.app
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Usd, UsdGeom, UsdRender

    stage = omni.usd.get_context().get_stage()
    park = _park_camera(stage)
    product = rep.create.render_product(park, resolution)
    where = device()
    product_path = str(product.path)

    def attach(name: str):
        annotator = rep.AnnotatorRegistry.get_annotator(name, device=where)
        annotator.attach([product])
        return annotator

    def aim(camera_path: str) -> None:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdRender.Product(stage.GetPrimAtPath(product_path)).GetCameraRel().SetTargets([camera_path])

    originals: Dict[str, Tuple[float, float]] = {}

    def optics(camera_path: str, scale: Optional[Tuple[float, float]]) -> None:
        camera = UsdGeom.Camera(stage.GetPrimAtPath(camera_path))
        if not camera:
            return
        if camera_path not in originals:            # 처음 키우기 전의 값 (세션 레이어에 쓰기 전)
            originals[camera_path] = (float(camera.GetHorizontalApertureAttr().Get()),
                                      float(camera.GetVerticalApertureAttr().Get()))
        horizontal, vertical = originals[camera_path]
        sx, sy = (1.0, 1.0) if scale is None else scale
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            camera.GetHorizontalApertureAttr().Set(horizontal * float(sx))
            camera.GetVerticalApertureAttr().Set(vertical * float(sy))

    return SharedView(resolution, product, attach, aim, omni.kit.app.get_app().get_update_number, park=park,
                      optics=optics)
