"""반입 라인 실행 중의 검사: 드럼이 정해진 위치를 지날 때 D455 영상을 저장하고 검사 서버에 판정을 맡깁니다.

Isaac Sim 파이썬에서만 import 합니다 (conveyor_diverter/line_runtime.py 가 재생 중에 씁니다).

  mode "live"     영상을 저장하고 검사 서버(inspection_server.py)에 보냅니다. 게이트에서 verdict() 로 결과를 모읍니다.
  mode "collect"  영상과 정답(드럼을 뽑을 때 정한 값)만 저장합니다. inspection_fit.py 가 이것으로 기준을 만듭니다.
  mode "relay"    영상을 저장하지 않고, 찍은 일을 set_relay() 로 준 함수에 알리기만 합니다. 영상은 ROS 2 로 나가고
                  (add_capture_listener -> conveyor_diverter/ros_bridge.py), 판정은 ROS 2 카메라 노드 (ros2_ws/src 의 반입 라인
                  패키지, camera 노드) 가 모델을 직접 돌려서 합니다 (conveyor_diverter/ros_control.py 의 cams). verdict() 는 None.

영상은 재생 중에 계속 렌더링되는 D455 컬러 카메라의 최신 프레임을 읽은 것입니다 (드럼은 움직이는 중).
파일 저장(PNG 압축)과 서버에 보내는 일은 별도 스레드(_Saver)가 합니다. 시뮬레이션 루프는 프레임을 복사해 넘기기만 합니다.

attach_monitor() 로 검사 모니터(monitoring/sim_publisher.py)를 붙이면 찍은 영상과 검사 서버의 답도 모니터로 보냅니다.
"""
from __future__ import annotations

from collections import deque
import csv
import json
import math
import os
from pathlib import Path
import queue
import re
import shutil
import threading
import time
from typing import Callable, Dict, List, Optional

import numpy as np

from . import gate_camera as gc
from . import inspection as ins
from . import sensor_noise
from .inspection_client import InspectionClient, connect

DRUM_DIR = re.compile(r"^drum_\d{4,}$")
# 검사 카메라를 렌더하는 주기 (시뮬레이션 시간 기준 Hz, intake_line.sh 는 주지 않고 INTAKE_CAMERA_GATING 을 씀). 없거나 0 이면 매 프레임 렌더합니다.
CAMERA_HZ_ENV = "INTAKE_CAMERA_HZ"


def camera_hz() -> float:
    text = os.environ.get(CAMERA_HZ_ENV, "").strip()
    if not text:
        return 0.0
    try:
        hz = float(text)
    except ValueError:
        raise ValueError(f"{CAMERA_HZ_ENV} 는 숫자(Hz)입니다: {text!r}") from None
    if not math.isfinite(hz) or hz < 0.0:
        raise ValueError(f"{CAMERA_HZ_ENV} 는 0 이상입니다: {text!r}")
    return hz


# 카메라 영상(annotator)을 어디에 둘지. cpu(기본) = 매 프레임 CPU 메모리로 복사, cuda = GPU 에 두고 찍을 때만 CPU 로 복사
# (conveyor_diverter/intake_line.sh). 드럼마다 몇 장만 읽으므로 cuda 면 매 프레임의 복사(컬러 + 깊이)가 빠집니다.
CAMERA_DEVICE_ENV = "INTAKE_CAMERA_DEVICE"


def camera_device() -> str:
    device = os.environ.get(CAMERA_DEVICE_ENV, "").strip().lower() or "cpu"
    if device not in ("cpu", "cuda"):
        raise ValueError(f"{CAMERA_DEVICE_ENV} 는 cpu 또는 cuda 입니다: {device!r}")
    return device


# 찍을 때만 검사 카메라를 렌더 (conveyor_diverter/intake_line.sh). on 이면 카메라마다, 그 카메라로 아직 찍을 장면이 남은 드럼이
# "그 장면의 위치 + 선행 거리(INTAKE_CAMERA_LEAD_M)" 안에 들어와 있는 동안만 렌더 제품을 켭니다. 켠 뒤 처음 몇 프레임
# (INTAKE_CAMERA_WARMUP_FRAMES)은 끄기 전의 영상이 나오므로 읽지 않습니다.
# INTAKE_CAMERA_HZ 와 함께 쓸 수 없고, INTAKE_CAMERA_DEVICE=cuda 와도 함께 쓸 수 없습니다: GPU 에 둔 annotator 를 다시 켠
# 직후에 읽으면 Isaac Sim 이 죽었습니다 (2026-12-14, warp 의 GPU -> CPU 복사에서 Segmentation fault).
CAMERA_GATING_ENV = "INTAKE_CAMERA_GATING"
CAMERA_LEAD_ENV = "INTAKE_CAMERA_LEAD_M"
CAMERA_WARMUP_ENV = "INTAKE_CAMERA_WARMUP_FRAMES"
DEFAULT_LEAD_M = 0.10                                            # 벨트 0.32 m/s 에서 약 0.3 초 (18 프레임) 먼저 켬
# 2026-12-14 Cam1 · 입구 1280 x 800, annotator cpu 라인에서 잰 값: 다시 켠 뒤 0 ~ 2 프레임은 끄기 전 영상, 3 프레임째부터
# (12 번 중 1 번은 4 프레임째부터) 계속 켜 둔 때와 같은 지연의 영상이 나왔습니다. 여유를 두어 6 프레임.
DEFAULT_WARMUP_FRAMES = 6


def camera_gating() -> bool:
    text = os.environ.get(CAMERA_GATING_ENV, "").strip().lower()
    if text in ("", "0", "off", "false", "no"):
        return False
    if text in ("1", "on", "true", "yes"):
        return True
    raise ValueError(f"{CAMERA_GATING_ENV} 는 on 또는 off 입니다: {text!r}")


def camera_lead_m() -> float:
    text = os.environ.get(CAMERA_LEAD_ENV, "").strip()
    try:
        lead = float(text) if text else DEFAULT_LEAD_M
    except ValueError:
        raise ValueError(f"{CAMERA_LEAD_ENV} 는 숫자(m)입니다: {text!r}") from None
    if not math.isfinite(lead) or lead < 0.0:
        raise ValueError(f"{CAMERA_LEAD_ENV} 는 0 이상입니다: {text!r}")
    return lead


def camera_warmup_frames() -> int:
    text = os.environ.get(CAMERA_WARMUP_ENV, "").strip()
    if not text:
        return DEFAULT_WARMUP_FRAMES
    if not text.isdigit():
        raise ValueError(f"{CAMERA_WARMUP_ENV} 는 0 이상의 정수(프레임)입니다: {text!r}")
    return int(text)


# 언제 찍을지 (conveyor_diverter/intake_line.sh 는 render).
#   frame  (기본)      지금 프레임의 드럼 위치가 찍을 위치를 지나면 그때 읽은 영상을 씁니다. 읽은 영상은 몇 프레임 전 모습이고
#                      그 지연이 창을 띄울 때와 아닐 때 다릅니다 (2026-12-14: 창을 띄우면 드럼이 약 5 mm, 한 프레임만큼
#                      다른 자리에서 찍혀, 창 없이 모은 기준과 달라 정상 드럼이 모두 형상 이상으로 나옴).
#   render             영상이 그려진 시각(Replicator 의 ReferenceTime annotator -> isaacsim.core.nodes 의 시뮬레이션 시각)의
#                      드럼 위치로 따집니다. 영상 속 드럼이 찍을 위치를 지나면 찍고, 직전 프레임 영상이 더 가까우면 그것을 씁니다.
#                      창 유무 · 렌더 지연과 상관없이 같은 자리의 드럼이 찍힙니다. 바꾸면 모델 기준을 다시 만듭니다.
CAPTURE_TIMING_ENV = "INTAKE_CAPTURE_TIMING"
CAPTURE_TIMINGS = ("frame", "render")
HISTORY_SEC = 1.0                                                # 드럼 위치를 기억해 두는 시간 (렌더 지연보다 넉넉히)


JITTER_ENV = "INTAKE_COLLECT_JITTER"     # off = 모을 때도 흔들지 않음, "yaw_deg=0,lateral_m=0.003" 처럼 항목만 바꿀 수도 있음


def load_jitter(plan) -> Dict[str, float]:
    """inspection.yaml 의 calibration.jitter -> {capture_m, lateral_m, yaw_deg} (없거나 INTAKE_COLLECT_JITTER=off 면 0)."""
    text = os.environ.get(JITTER_ENV, "").strip()
    if text.lower() in ("0", "off", "false", "no"):
        return dict(capture_m=0.0, lateral_m=0.0, yaw_deg=0.0)
    raw = dict(plan.calibration.get("jitter") or {})
    for item in filter(None, (part.strip() for part in text.split(","))):
        key, _, value = item.partition("=")
        try:
            raw[key.strip()] = float(value)
        except ValueError:
            raise ValueError(f"{JITTER_ENV} 는 off 또는 '항목=값,...' 입니다: {text!r}") from None
    unknown = set(raw) - {"capture_m", "lateral_m", "yaw_deg"}
    if unknown:
        raise ValueError(f"calibration.jitter: 모르는 항목 {sorted(unknown)}")
    jitter = {k: float(raw.get(k, 0.0) or 0.0) for k in ("capture_m", "lateral_m", "yaw_deg")}
    if any(v < 0.0 or not math.isfinite(v) for v in jitter.values()):
        raise ValueError(f"calibration.jitter 는 0 이상입니다: {jitter}")
    return jitter


def _target(drum: Dict, shot) -> float:
    """이 드럼의 이 장면을 찍는 위치 (게이트 앞 m): 장면 위치 + 모을 때의 흔들기."""
    return shot.upstream + drum.get("offset", {}).get(shot.name, 0.0)
MAX_RENDER_LAG_SEC = 0.5                                         # 이보다 긴 지연은 잘못 읽은 값으로 봄


def capture_timing() -> str:
    text = os.environ.get(CAPTURE_TIMING_ENV, "").strip().lower() or "frame"
    if text not in CAPTURE_TIMINGS:
        raise ValueError(f"{CAPTURE_TIMING_ENV} 는 frame 또는 render 입니다: {text!r}")
    return text


TIMING_FILE = "capture_timing.json"                             # 기준 영상 폴더에 남기는 찍는 방식 (없으면 frame)


def calibration_timing(folder: Path) -> str:
    try:
        return str(json.loads((Path(folder) / TIMING_FILE).read_text(encoding="utf-8"))["timing"])
    except FileNotFoundError:
        return "frame"
    except Exception:
        return "?"


def position_at(history, t: float):
    """history = [(시각, 게이트 앞 거리, x, y), ...] (시각 순). 시각 t 의 (거리, x, y) 를 앞뒤 기록 사이에서 선형으로 구합니다.
    t 가 기록보다 앞이면 None (기록이 모자람), 뒤면 마지막 값."""
    if not history or t < history[0][0] - 1e-9:
        return None
    if t >= history[-1][0]:
        return tuple(history[-1][1:])
    for (t0, *a), (t1, *b) in zip(history, list(history)[1:]):
        if t0 - 1e-12 <= t <= t1:
            w = 0.0 if t1 - t0 <= 1e-12 else (t - t0) / (t1 - t0)
            return tuple(x0 + (x1 - x0) * w for x0, x1 in zip(a, b))
    return tuple(history[-1][1:])


def check_camera_options(gating: bool, hz: float, device: str, timing: str = "frame") -> None:
    """함께 쓸 수 없는 카메라 설정을 렌더 제품을 만들기 전에 막습니다."""
    if timing == "render" and hz > 0.0:
        raise ValueError(f"{CAPTURE_TIMING_ENV}=render 와 {CAMERA_HZ_ENV} 는 함께 쓸 수 없습니다 "
                         "(렌더하지 않은 카메라의 영상 시각을 알 수 없음)")
    if gating and hz > 0.0:
        raise ValueError(f"{CAMERA_GATING_ENV} 와 {CAMERA_HZ_ENV} 는 함께 쓸 수 없습니다")
    if gating and device != "cpu":
        raise ValueError(f"{CAMERA_GATING_ENV}=on 은 {CAMERA_DEVICE_ENV}=cpu 로만 씁니다 "
                         "(GPU 에 둔 영상을 렌더 제품을 다시 켠 직후 읽으면 Isaac Sim 이 죽습니다)")


def _host(data) -> np.ndarray:
    """annotator 값 -> numpy. GPU 에 둔 annotator 는 get_data(device="cpu") 가 여기서 복사한 배열을 줍니다."""
    if isinstance(data, np.ndarray):
        return data
    if hasattr(data, "numpy"):                                   # 아직 비어 있는 Warp 배열 등
        return np.zeros((0,), np.uint8) if getattr(data, "size", 0) == 0 else np.asarray(data.numpy())
    return np.asarray(data)


def _save_png(path: Path, rgb: np.ndarray) -> None:
    try:
        import cv2

        cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 1])
    except ImportError:
        from PIL import Image

        Image.fromarray(rgb).save(path, compress_level=1)


class _Saver:
    """저장 스레드 하나. 맡긴 일을 맡긴 순서대로 합니다 (영상 저장 -> 그 영상에 대한 요청 보내기)."""

    def __init__(self, on_error: Callable[[str], None]):
        self._jobs: "queue.Queue" = queue.Queue()
        self._on_error = on_error
        self._idle = threading.Condition()
        self._pending: Dict[object, int] = {}                    # 묶음(드럼 번호 등) -> 아직 안 끝난 일의 수
        self._thread = threading.Thread(target=self._run, name="inspection-saver", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None:
                return
            group, work = job
            try:
                work()
            except Exception as exc:
                self._on_error(f"저장 스레드: {exc!r}")
            finally:
                with self._idle:
                    self._pending[group] -= 1
                    if self._pending[group] <= 0:
                        del self._pending[group]
                    self._idle.notify_all()

    def put(self, group, work: Callable[[], None]) -> None:
        with self._idle:
            self._pending[group] = self._pending.get(group, 0) + 1
        self._jobs.put((group, work))

    def wait(self, group=None, timeout: float = 5.0) -> bool:
        """group 의 일(None 이면 모든 일)이 끝날 때까지 최대 timeout 초 기다립니다. 다 끝났으면 True."""
        deadline = time.monotonic() + max(0.0, timeout)
        with self._idle:
            while (self._pending if group is None else group in self._pending):
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return False
                self._idle.wait(remaining)
        return True

    def close(self, timeout: float = 10.0) -> None:
        self.wait(None, timeout)
        self._jobs.put(None)
        self._thread.join(timeout=2.0)


class LiveCameras:
    """D455 컬러 카메라마다 렌더 제품을 하나 만들어 두고 최신 컬러 · 깊이 프레임을 읽습니다.

    hz 를 주면 (기본: 환경 변수 INTAKE_CAMERA_HZ) tick() 이 카메라마다 그 주기의 프레임에만 렌더 제품을 켭니다.
    렌더하지 않는 프레임에는 마지막으로 렌더한 영상을 읽습니다 (그만큼 드럼이 덜 와 있는 모습: 0.32 m/s, 15 Hz 면 2 cm 이내).
    gating 이 켜져 있으면 (기본: 환경 변수 INTAKE_CAMERA_GATING) tick(sim_time, wanted) 의 wanted 에 든 카메라만 켜 두고,
    켠 뒤 warmup_frames 프레임이 지나기 전이나 꺼 둔 카메라는 grab() · grab_rgb() 가 None 을 돌려줍니다 (지난 영상을 쓰지 않게).
    device 가 cuda 면 (기본: 환경 변수 INTAKE_CAMERA_DEVICE) 영상을 GPU 에 두고 grab() 할 때만 CPU 로 복사합니다.
    """

    def __init__(self, specs: Dict[str, "ins.gc.GateCameraSpec"], names, hz: Optional[float] = None,
                 device: Optional[str] = None, gating: Optional[bool] = None, warmup_frames: Optional[int] = None,
                 timing: Optional[str] = None):
        import omni.replicator.core as rep

        self._products, self._rgb, self._depth = {}, {}, {}
        self.names = tuple(names)
        self.device = camera_device() if device is None else device
        self.hz = camera_hz() if hz is None else float(hz)
        self.period = 1.0 / self.hz if self.hz > 0.0 else 0.0
        self.gating = camera_gating() if gating is None else bool(gating)
        self.warmup_frames = camera_warmup_frames() if warmup_frames is None else int(warmup_frames)
        self.timing = capture_timing() if timing is None else str(timing)
        check_camera_options(self.gating, self.hz, self.device, self.timing)
        self._reference = None                                   # ReferenceTime annotator (timing == render)
        self._core_nodes = None
        self._due: Dict[str, float] = {}                         # 카메라 -> 다음에 렌더할 시뮬레이션 시각
        self._rendering = {name: True for name in self.names}
        self._frame = 0                                          # tick() 을 부른 횟수 (화면 프레임)
        self._on_since = {name: 0 for name in self.names}        # 카메라 -> 렌더 제품을 켠 프레임 (처음엔 모두 켜져 있음)
        self.switches = 0                                        # 렌더 제품을 켜고 끈 횟수
        for name in names:
            spec = specs[name]
            product = rep.create.render_product(spec.color_camera_path, spec.render_size)    # INTAKE_CAMERA_RENDER
            rgb = rep.AnnotatorRegistry.get_annotator("rgb", device=self.device)
            depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane", device=self.device)
            rgb.attach([product])
            depth.attach([product])
            self._products[name], self._rgb[name], self._depth[name] = product, rgb, depth
        self.reference_error: Optional[str] = None
        if self.timing == "render" and self._products:
            # 영상이 그려진 시각. isaacsim.sensors.camera.Camera 와 같은 방법입니다. 렌더 제품마다 따로 만들지 않는 annotator 라
            # 첫 렌더 제품 하나에만 붙입니다 (Replicator 는 여러 렌더 제품을 한 번에 붙이지 못함). 붙이지 못하면 라인은 그대로
            # 돌고, render_lag() 가 None 이라 지금 위치로 찍습니다 (render_time_missing 으로 셈).
            try:
                from isaacsim.core.nodes.bindings import _isaacsim_core_nodes

                self._core_nodes = _isaacsim_core_nodes.acquire_interface()
                self._reference = rep.AnnotatorRegistry.get_annotator("ReferenceTime")
                self._reference.attach([next(iter(self._products.values()))])
            except Exception as exc:
                self._reference, self.reference_error = None, repr(exc)

    def render_lag(self) -> Optional[float]:
        """지금 읽히는 영상이 지금보다 몇 초(시뮬레이션 시간) 전 모습인지. 알 수 없으면 None."""
        if self._reference is None:
            return None
        try:
            data = self._reference.get_data()
            numerator, denominator = int(data["referenceTimeNumerator"]), int(data["referenceTimeDenominator"])
            if denominator <= 0:
                return None
            lag = float(self._core_nodes.get_sim_time()) - float(self._core_nodes.get_sim_time_at_time((numerator, denominator)))
        except Exception:
            return None
        return lag if 0.0 <= lag <= MAX_RENDER_LAG_SEC else None

    def tick(self, sim_time: float, wanted=None) -> None:
        """프레임마다 (그 프레임을 렌더하기 전에). 주기를 줄였으면 차례가 된 카메라의 렌더 제품만 켭니다.
        gating 이면 wanted (이번 프레임에 렌더할 카메라 이름들) 에 든 카메라만 켭니다."""
        self._frame += 1
        if self.gating:
            wanted = set(wanted or ())
            for name in self.names:
                self._set_rendering(name, name in wanted)
            return
        if self.period <= 0.0:
            return
        for name in self.names:
            due = self._due.get(name)
            # 다시 재생하면 시뮬레이션 시각이 0 부터 다시 갑니다
            render = due is None or sim_time >= due - 1e-6 or sim_time < due - 2.0 * self.period
            if render:
                self._due[name] = float(sim_time) + self.period
            self._set_rendering(name, render)

    def _set_rendering(self, name: str, render: bool) -> None:
        if render == self._rendering[name]:
            return
        self._products[name].hydra_texture.set_updates_enabled(render)
        self._rendering[name] = render
        self._on_since[name] = self._frame if render else None
        self.switches += 1

    def ready(self, name: str) -> bool:
        """지금 읽는 영상이 이 프레임 무렵의 모습인지. gating 일 때만 따집니다 (켠 뒤 warmup_frames 프레임이 지나야 함)."""
        if not self.gating:
            return True
        since = self._on_since[name]
        return since is not None and self._frame - since >= self.warmup_frames

    def grab(self, name: str) -> Optional[Dict[str, np.ndarray]]:
        if not self.ready(name):
            return None                                          # 꺼 두었거나 막 켜서 지난 영상이 나오는 중
        rgb = _host(self._rgb[name].get_data(device="cpu"))
        depth = _host(self._depth[name].get_data(device="cpu"))
        if rgb.ndim != 3 or rgb.size == 0 or depth.ndim != 2 or depth.size == 0:
            return None                                          # 렌더 제품이 아직 준비되지 않음
        return {"rgb": rgb[:, :, :3].astype(np.uint8).copy(), "depth": depth.astype(np.float32).copy()}

    def grab_rgb(self, name: str) -> Optional[np.ndarray]:
        """최신 컬러 프레임만 (모니터의 실시간 영상)."""
        if not self.ready(name):
            return None
        rgb = _host(self._rgb[name].get_data(device="cpu"))
        if rgb.ndim != 3 or rgb.size == 0:
            return None
        return rgb[:, :, :3].astype(np.uint8)                    # astype 이 새 배열을 만듭니다

    def close(self) -> None:
        for name in list(self._products):
            try:
                self._products[name].hydra_texture.set_updates_enabled(True)     # 꺼 둔 채로 지우지 않게
            except Exception:
                pass
            for annotator in (self._rgb[name], self._depth[name]):
                try:
                    annotator.detach()
                except Exception:
                    pass
        if self._reference is not None:
            try:
                self._reference.detach()
            except Exception:
                pass
            self._reference = None
            try:
                self._products[name].destroy()
            except Exception:
                pass
        self._products.clear()


class LiveInspection:
    def __init__(self, mix, *, mode: str, out_dir: Optional[Path] = None, notify: Optional[Callable[[str], None]] = None,
                 client: Optional[InspectionClient] = None):
        if mode not in ("live", "collect", "relay"):
            raise ValueError(f"mode 는 live, collect, relay 중 하나입니다: {mode!r}")
        self.mode = mode
        self.mix = mix
        self.plan = ins.load_plan()
        self.notify = notify or (lambda text: print(text, flush=True))
        # 기준 영상 폴더(CALIBRATION_DIR)는 모으는 실행(collect)만 씁니다. relay(ROS 2 카메라 노드에 넘김)도 live 폴더에 씁니다:
        # 시작할 때 저장 폴더의 드럼 폴더 · captures.jsonl · 배경 영상을 지우므로, 기준 영상 폴더를 쓰면 모은 영상이 사라집니다.
        self.out_dir = Path(out_dir) if out_dir else (ins.CALIBRATION_DIR if mode == "collect" else ins.LIVE_DIR)
        self.client = client
        self.server_info: Dict = {}
        self.monitor = None                                      # attach_monitor()
        self._capture_listeners: List[Callable] = []             # add_capture_listener() (conveyor_diverter/ros_bridge.py)
        self._relay: Optional[Callable[[Dict], None]] = None     # set_relay() (mode relay)
        self._relay_manifest: Optional[Callable[[Dict], None]] = None
        if mode == "live":
            self.client = client or connect(self.plan.host, self.plan.port, self.plan.connect_timeout)
            if self.client is None:
                raise ConnectionError(f"검사 서버에 연결하지 못했습니다 ({self.plan.host}:{self.plan.port})")
            self.server_info = self.client.call({"op": "hello"}, timeout=10.0) or {}
            if not self.server_info.get("ok"):
                raise ConnectionError(f"검사 서버가 준비되지 않았습니다: {self.server_info.get('error', '응답 없음')}")
        self.shots = self.plan.shots
        self.cameras = LiveCameras(self.plan.cameras, sorted({s.camera for s in self.shots}))
        self.camera_lead_m = camera_lead_m()                     # 찍을 때만 렌더하는 경우 (INTAKE_CAMERA_GATING) 먼저 켜는 거리
        self._near: Dict[int, float] = {}                        # 지난 프레임에 본 드럼 -> 게이트 앞 거리 (m)
        self._drums: Dict[int, Dict] = {}
        self._lock = threading.Lock()                            # 드럼별 요청 번호 (저장 스레드가 적고 시뮬레이션 루프가 읽음)
        self._kept: List[Path] = []
        self._manifest_window = None
        self._background = set(self.cameras.names) if mode == "collect" else set()
        self.captured = 0
        self.missed_frames = 0
        self.render_lags: List[float] = []                       # 찍은 영상의 렌더 지연 (timing == render)
        self.render_time_missing = 0                             # 렌더 시각을 몰라 지금 위치로 찍은 횟수
        self.errors: List[str] = []
        self._saver = _Saver(self._error)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self.noise = sensor_noise.load()                         # 저장하는 영상에 넣는 센서 잡음 (없으면 enabled False)
        # 모을 때 드럼 자리 흔들기 (inspection.yaml 의 calibration.jitter): 찍는 위치 · 투입 옆 위치 · 드럼 방향. 실행 때는 0
        self.jitter = load_jitter(self.plan) if mode == "collect" else dict(capture_m=0.0, lateral_m=0.0, yaw_deg=0.0)
        # 잡음은 렌더 해상도 영상에 넣으므로 그 해상도의 초점 거리 (픽셀)
        self._focal_px = {name: gc.intrinsics(spec)[0] * spec.render_size[0] / spec.resolution[0]
                          for name, spec in self.plan.cameras.items()}
        timing = getattr(self.cameras, "timing", "frame")
        if getattr(self.cameras, "reference_error", None):
            self.notify(f"[intake] 경고: 영상이 그려진 시각을 읽지 못해 지금 드럼 위치로 찍습니다 ({self.cameras.reference_error})")
        if mode == "collect":                                    # 기준이 어떤 잡음 설정으로 만든 것인지 남깁니다
            (self.out_dir / "sensor_noise.json").write_text(json.dumps(self.noise.describe(), indent=1), encoding="utf-8")
            (self.out_dir / TIMING_FILE).write_text(json.dumps({"timing": timing}), encoding="utf-8")
        else:                                                    # 기준을 모을 때와 찍는 방식이 다르면 알립니다
            made = calibration_timing(ins.CALIBRATION_DIR)
            if made != timing:
                self.notify(f"[intake] 경고: 모델 기준은 찍는 시점 {made} 로 모은 영상인데 지금은 {timing} 입니다 "
                            f"({CAPTURE_TIMING_ENV}). 정상 드럼도 이상으로 나올 수 있으니 --calibrate 로 기준을 다시 만드세요")
        for child in self.out_dir.iterdir():                     # 지난 실행의 드럼 폴더만 지웁니다
            if child.is_dir() and DRUM_DIR.match(child.name):
                shutil.rmtree(child, ignore_errors=True)
        for name in ("captures.jsonl", "results.jsonl", *(f"background_{c}{e}" for c in self.cameras.names
                                                         for e in (".png", "_depth.npy"))):
            (self.out_dir / name).unlink(missing_ok=True)

    def _error(self, text: str) -> None:
        if len(self.errors) < 20:
            self.errors.append(text)

    def attach_monitor(self, monitor) -> None:
        """검사 모니터로 보내는 쪽(monitoring/sim_publisher.MonitorPublisher)을 붙입니다. 드럼을 올리기 전에 부릅니다.

        찍은 영상(잡음을 넣은, 모델에 보낸 그 영상)과 검사 서버의 답(이상 맵 · 판독 결과)을 보냅니다. 모두 큐에 넣기만 합니다.
        """
        self.monitor = monitor
        if self.client is not None:
            self.client.on_reply = None if monitor is None else monitor.inspection_reply

    def set_relay(self, callback: Optional[Callable[[Dict], None]], manifest: Optional[Callable[[Dict], None]] = None) -> None:
        """mode relay: 장면을 찍으면 저장 스레드에서 callback(일) 을 부릅니다. 드럼을 올리기 전에 부릅니다.

        일 = {drum, shot, kind (damage | label), camera, stamp, upstream, manifest_window (label 만)}. 파일 경로는 없습니다:
        영상은 add_capture_listener 로 받은 쪽 (ros_bridge) 이 header.stamp = stamp 로 보냅니다 (cam1_075 와 label_075 처럼
        같은 프레임이면 한 장). stamp 는 반올림하지 않은 시각 (초) 입니다.
        manifest(목록) 은 반입 목록이 바뀔 때마다 (일련번호를 돌려 쓰는 구간마다) 시뮬레이션 루프에서 부릅니다:
        목록 = {window, rows: [[일련번호, 라벨 종류], ...]}. 라벨 장면의 manifest_window 와 같은 목록으로 판독합니다.
        """
        self._relay = callback
        self._relay_manifest = manifest
        if manifest is not None and self._manifest_window is not None:      # 이미 만든 목록도 알림
            self._tell_manifest(self._manifest_window)

    def add_capture_listener(self, callback: Callable) -> None:
        """찍은 영상을 받을 함수를 더합니다. 드럼을 올리기 전에 부릅니다.

        callback(drum=, shot=, camera=, upstream=, stamp=, rgb=, depth=) 를 저장 스레드에서, 장면마다 한 번 부릅니다.
        rgb 는 모델에 보낸 그 영상 (잡음을 켰으면 넣은 것), depth 는 전체 깊이 영상 (m), upstream 은 그 장면의 찍는 위치,
        stamp 는 영상이 그려진 시뮬레이션 시각입니다 (INTAKE_CAPTURE_TIMING=render 가 아니면 찍은 프레임의 시각).
        배열은 읽기만 하고, 오래 걸리는 일은 받는 쪽에서 다른 스레드로 넘깁니다 (저장 · 검사 요청이 밀리지 않게).
        """
        self._capture_listeners.append(callback)

    def _tell_listeners(self, info, shot, image, depth, stamp: float) -> None:
        for callback in getattr(self, "_capture_listeners", ()):
            try:
                callback(drum=info.index, shot=shot.name, camera=shot.camera, upstream=float(shot.upstream),
                         stamp=float(stamp), rgb=image, depth=depth)
            except Exception as exc:                             # 받는 쪽 때문에 검사가 멈추지 않게
                self._error(f"찍은 영상 알림: {exc!r}")

    def _tell_monitor(self, info, shot, image, record: Dict) -> None:
        monitor = self.monitor
        if monitor is None:
            return
        try:
            monitor.capture(info.index, shot.name, image, kind=shot.kind, camera=shot.camera,
                            upstream=record["upstream"], sim_time=record["sim_time"])
        except Exception as exc:                                 # 모니터 때문에 검사가 멈추지 않게
            self._error(f"모니터: {exc!r}")

    # ------------------------------------------------------------------ 드럼 등록 · 촬영
    def pose_jitter(self, index: int):
        """드럼 index 를 올릴 때 더할 (옆 위치 m, 방향 도). 모을 때만 0 이 아닙니다. 같은 seed · 드럼이면 같은 값."""
        if not (self.jitter["lateral_m"] or self.jitter["yaw_deg"]):
            return 0.0, 0.0
        rng = np.random.default_rng([int(self.mix.seed), int(index), 1])
        return (float(rng.uniform(-1.0, 1.0) * self.jitter["lateral_m"]), float(rng.uniform(-1.0, 1.0) * self.jitter["yaw_deg"]))

    def track(self, info) -> None:
        offset = {}
        if self.jitter["capture_m"]:                             # 장면마다 찍는 위치를 벨트 방향으로 조금씩 옮김
            rng = np.random.default_rng([int(self.mix.seed), int(info.index), 2])
            offset = {shot.name: float(rng.uniform(-1.0, 1.0) * self.jitter["capture_m"]) for shot in self.shots}
        self._drums[info.index] = dict(info=info, pending=list(self.shots), damage={}, label={}, files=[], offset=offset)
        self._write_manifest(info.index)

    def _write_manifest(self, index: int) -> None:
        """라벨 판독기가 비교할 반입 목록 (일련번호 -> 라벨 종류). 일련번호를 돌려 쓰는 구간마다 다시 씁니다."""
        pool = self.mix.serial_pool
        window = (index - 1) // pool
        if window == self._manifest_window:
            return
        self._manifest_window = window
        if self.mode == "relay":                                 # 파일 없이 ROS 2 로 (카메라 노드가 판독에 씀)
            self._tell_manifest(window)
            return
        with open(self.out_dir / "manifest.csv", "w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["serial", "label"])
            writer.writerows(self._manifest_rows(window))

    def _manifest_rows(self, window: int) -> List[List[str]]:
        pool = self.mix.serial_pool
        rows = []
        for i in range(window * pool + 1, (window + 1) * pool + 1):
            drum = self.mix.drum(i)
            rows.append([str(drum.serial), str(drum.label)])
        return rows

    def _tell_manifest(self, window: int) -> None:
        if self._relay_manifest is None:
            return
        try:
            self._relay_manifest(dict(window=int(window), rows=self._manifest_rows(window)))
        except Exception as exc:
            self._error(f"반입 목록 알림: {exc!r}")

    def tick(self, sim_time: float) -> None:
        """프레임마다 (그 프레임의 observe 보다 먼저): 검사 카메라를 렌더할지 (INTAKE_CAMERA_HZ, INTAKE_CAMERA_GATING)."""
        self.cameras.tick(sim_time, self.wanted_cameras() if self.cameras.gating else None)

    def wanted_cameras(self) -> set:
        """지금 렌더해야 할 카메라: 빈 벨트 영상을 아직 못 찍은 카메라와, 아직 찍지 않은 장면의 위치 + camera_lead_m 안에
        들어온 드럼이 있는 카메라. 드럼 위치는 지난 프레임의 observe() 값입니다 (한 프레임에 0.5 cm 남짓 움직임)."""
        wanted = set(self._background)
        for index, upstream in self._near.items():
            drum = self._drums.get(index)
            if drum is None:
                continue
            for shot in drum["pending"]:
                if upstream <= shot.upstream + self.camera_lead_m:
                    wanted.add(shot.camera)
        self._near.clear()                                       # 이번 프레임의 observe() 가 다시 채웁니다
        return wanted

    def observe_empty(self) -> None:
        """드럼을 올리기 전의 프레임마다 (collect): 빈 벨트의 영상을 한 번 저장합니다. 드럼 영역을 구할 때 씁니다."""
        for name in list(self._background):
            frame = self.cameras.grab(name)
            if frame is None:
                continue
            self._background.discard(name)

            def save(name=name, frame=frame):
                rgb, depth = self._to_resolution(name, *self._sensor(frame["rgb"], frame["depth"], name, "background", name))
                _save_png(self.out_dir / f"background_{name}.png", rgb)
                np.save(self.out_dir / f"background_{name}_depth.npy", depth)

            self._saver.put("background", save)

    def _to_resolution(self, camera: str, rgb, depth):
        """렌더 해상도 (INTAKE_CAMERA_RENDER) 영상 -> 외형 판정 해상도 (spec.resolution). 같으면 그대로.
        잡음을 넣은 뒤에 줄입니다: ROS 2 로 받은 원본을 카메라 노드가 줄이는 것과 같은 순서 · 방법 (drum_vision.inspector.shrink_view)."""
        size = tuple(self.plan.cameras[camera].resolution)
        if rgb is None or tuple(rgb.shape[1::-1]) == size:
            return rgb, depth
        from drum_vision.inspector import shrink_view

        return shrink_view(rgb, size), None if depth is None else shrink_view(depth, size, depth=True)

    def _sensor(self, rgb, depth, camera: str, *key):
        """렌더링한 영상 -> 센서가 내는 영상 (잡음 · 빠짐). 저장 스레드에서 부릅니다. key 가 같으면 같은 잡음입니다."""
        if not self.noise.enabled:
            return rgb, depth
        rng = sensor_noise.generator(self.noise, self.mix.seed, *key)
        rgb = sensor_noise.apply_color(rgb, self.noise.color, rng)
        if depth is not None:
            depth = sensor_noise.apply_depth(depth, self.noise.depth, rng, self._focal_px[camera])
        return rgb, depth

    def observe(self, index: int, upstream: float, xy, sim_time: float) -> None:
        """프레임마다: 드럼(중심이 게이트 앞 upstream m)이 찍을 위치를 지났으면 찍습니다.
        INTAKE_CAPTURE_TIMING=render 면 지금 위치가 아니라 읽히는 영상 속 드럼 위치로 따집니다 (render_observe)."""
        drum = self._drums.get(index)
        if drum is None:
            return
        self._near[index] = float(upstream)
        if getattr(self.cameras, "timing", "frame") == "render":
            self._render_observe(drum, float(upstream), xy, float(sim_time))
            return
        while drum["pending"] and upstream <= _target(drum, drum["pending"][0]):
            shot = drum["pending"].pop(0)
            try:
                self._capture(drum, shot, upstream, xy, sim_time)
            except Exception as exc:
                if len(self.errors) < 20:
                    self.errors.append(f"드럼 {index} {shot.name}: {exc!r}")

    def _render_observe(self, drum: Dict, upstream: float, xy, sim_time: float) -> None:
        history = drum.get("history")
        if history is None:
            history = drum["history"] = deque()
        if history and sim_time < history[-1][0] - 1e-9:        # 다시 재생 (시각이 처음으로)
            history.clear()
        history.append((sim_time, upstream, float(xy[0]), float(xy[1])))
        while history and history[0][0] < sim_time - HISTORY_SEC:
            history.popleft()
        if not drum["pending"]:
            return
        lag = self.cameras.render_lag()
        seen = None if lag is None else position_at(history, sim_time - lag)
        if seen is None:                                         # 렌더 시각을 모름: 지금 위치로 (기록에 render_lag_s 없음)
            lag, seen = None, (upstream, float(xy[0]), float(xy[1]))
        candidates = drum.setdefault("candidates", {})
        step = history[-2][1] - history[-1][1] if len(history) >= 2 else 0.0      # 한 프레임에 다가온 거리
        while drum["pending"]:
            shot = drum["pending"][0]
            target = _target(drum, shot)
            if seen[0] > target:
                # 다음 프레임 영상에서는 찍을 위치를 지날 것 같으면 이 영상을 후보로 둡니다 (둘 중 더 가까운 것을 씀)
                if step > 0.0 and seen[0] - step <= target + 1e-9 and lag is not None:
                    frame = self.cameras.grab(shot.camera)
                    if frame is not None:
                        candidates[(shot.camera, shot.upstream)] = (frame, seen, lag)
                break
            drum["pending"].pop(0)
            frame, use, use_lag = None, seen, lag
            previous = candidates.get((shot.camera, shot.upstream))
            if previous is not None and abs(previous[1][0] - target) < abs(seen[0] - target):
                frame, use, use_lag = previous
            if lag is None:
                self.render_time_missing += 1
            try:
                self._capture(drum, shot, use[0], use[1:], sim_time, frame=frame, render_lag=use_lag, trigger_upstream=upstream)
            except Exception as exc:
                if len(self.errors) < 20:
                    self.errors.append(f"드럼 {drum['info'].index} {shot.name}: {exc!r}")
            if not any((s.camera, s.upstream) == (shot.camera, shot.upstream) for s in drum["pending"]):
                candidates.pop((shot.camera, shot.upstream), None)

    def _capture(self, drum: Dict, shot, upstream: float, xy, sim_time: float, *, frame=None,
                 render_lag: Optional[float] = None, trigger_upstream: Optional[float] = None) -> None:
        info = drum["info"]
        if frame is None:
            frame = self.cameras.grab(shot.camera)
        if frame is None:
            self.missed_frames += 1
            return
        if render_lag is not None:
            self.render_lags.append(float(render_lag))
        folder = self.out_dir / f"drum_{info.index:04d}"
        if folder not in self._kept:
            self._kept.append(folder)
        rgb_path = folder / f"{shot.name}.png"
        depth_path = folder / f"{shot.name}_depth.npy" if shot.kind == "damage" else None
        view = self.plan.view(shot.name) if depth_path is not None else None
        full_depth = frame["depth"] if depth_path is not None else None
        self.captured += 1
        record = dict(drum=info.index, shot=shot.name, kind=shot.kind, camera=shot.camera, rgb=str(rgb_path),
                      depth=None if depth_path is None else str(depth_path), upstream=round(float(upstream), 4),
                      xy=[round(float(xy[0]), 4), round(float(xy[1]), 4)], sim_time=round(float(sim_time), 3))
        if getattr(self.cameras, "timing", "frame") == "render":     # upstream · xy 는 영상 속 드럼 위치
            record.update(render_lag_s=None if render_lag is None else round(float(render_lag), 4),
                          trigger_upstream=None if trigger_upstream is None else round(float(trigger_upstream), 4))
        if self.mode == "collect":
            lateral, yaw = self.pose_jitter(info.index)
            record.update(label=info.label, serial=info.serial, damage=info.damage, damage_seed=info.damage_seed,
                          damage_face_deg=info.damage_face_deg, drum_yaw_deg=round(self.mix.drum_yaw_deg + yaw, 3),
                          contaminated=info.contaminated, contamination_seed=info.contamination_seed)
            if any(self.jitter.values()):
                record["jitter"] = dict(capture_m=round(drum["offset"].get(shot.name, 0.0), 5), lateral_m=round(lateral, 5),
                                        yaw_deg=round(yaw, 3))
        rgb = frame["rgb"]
        raw_depth = frame.get("depth")                           # 라벨 장면은 깊이를 저장하지 않지만 받는 쪽에는 넘김
        stamp = float(sim_time) - (float(render_lag) if render_lag is not None else 0.0)    # 영상이 그려진 시각

        relay = self.mode == "relay"                            # 영상은 ROS 2 로만 (이 PC 에 저장하지 않음)

        def work():                                              # 저장 스레드에서: 파일을 쓰고, 다 쓴 뒤에 기록 · 요청
            sent, sent_depth = self._sensor(rgb, full_depth, shot.camera, info.index, shot.name)
            image, depth = sent, sent_depth
            if shot.kind == "damage":                            # 외형은 판정 해상도로, 라벨은 렌더 해상도 그대로 읽음
                image, depth = self._to_resolution(shot.camera, sent, sent_depth)
            if not relay:
                folder.mkdir(parents=True, exist_ok=True)
                _save_png(rgb_path, image)
            self._tell_monitor(info, shot, image, record)        # 서버의 답보다 먼저 가도록 요청 전에
            # ROS 2 로는 렌더 해상도 원본 (Cam1 0.75 m 는 외형 · 라벨이 같은 영상이라 브리지가 한 번만 보냄)
            self._tell_listeners(info, shot, sent, sent_depth if sent_depth is not None else raw_depth, stamp)
            if depth_path is not None and not relay:
                np.save(depth_path, ins.crop(view, depth))       # 잡음은 전체 영상에 넣고 (가림 그림자) 그 뒤에 잘라 냅니다
            if self.mode == "collect":
                with open(self.out_dir / "captures.jsonl", "a", encoding="utf-8") as f:
                    f.write(json.dumps(record, ensure_ascii=False) + "\n")
            elif relay:
                if self._relay is not None:
                    out = dict(drum=info.index, shot=shot.name, kind=shot.kind, camera=shot.camera, stamp=float(stamp),
                               upstream=record["upstream"], sim_time=record["sim_time"])
                    if shot.kind == "label":
                        out["manifest_window"] = (info.index - 1) // self.mix.serial_pool
                    self._relay(out)
            elif shot.kind == "damage":
                request = self.client.submit(dict(op="damage", drum=info.index, view=shot.name, rgb=record["rgb"], depth=record["depth"]))
                with self._lock:
                    drum["damage"][shot.name] = request
            else:
                request = self.client.submit(dict(op="label", drum=info.index, shot=shot.name, rgb=record["rgb"],
                                                  db=str(self.out_dir / "manifest.csv")))
                with self._lock:
                    drum["label"][shot.name] = request

        self._saver.put(info.index, work)

    # ------------------------------------------------------------------ 판정
    def verdict(self, index: int) -> Optional[Dict]:
        """게이트에서: 이 드럼의 결과를 모읍니다. 아직 안 온 답은 plan.gate_wait 초(실제 시간)까지 기다립니다."""
        drum = self._drums.get(index)
        if drum is None or self.mode != "live":
            return None
        start = time.monotonic()
        self._saver.wait(index, self.plan.gate_wait)             # 이 드럼의 영상이 아직 저장 중이면 그것부터
        with self._lock:
            damage_ids, label_ids = dict(drum["damage"]), dict(drum["label"])
        self.client.wait(list(damage_ids.values()) + list(label_ids.values()),
                         max(0.0, self.plan.gate_wait - (time.monotonic() - start)))
        waited_ms = (time.monotonic() - start) * 1000.0
        flags, ratios, missing = {}, {}, []
        shape, shape_ratio = {}, {}                              # 형상 채널 (서버가 쓰는 경우에만 옵니다)
        for view in self.plan.views:
            reply = self.client.result(damage_ids.get(view.name))
            if reply and reply.get("ok"):
                flags[view.name] = reply["flags"]
                ratios[view.name] = {m: round(reply["scores"][m] / max(reply["thresholds"][m], 1e-12), 3) for m in reply["scores"]}
                if reply.get("shape"):
                    shape[view.name] = bool(reply["shape"]["flag"])
                    shape_ratio[view.name] = round(reply["shape"]["score"] / max(reply["shape"]["threshold"], 1e-12), 3)
            else:
                missing.append(view.name)
                if reply and reply.get("error") and len(self.errors) < 20:
                    self.errors.append(f"드럼 {index} {view.name}: {reply['error']}")
        use_shape = self.plan.shape_enabled and bool(self.server_info.get("shape_channel"))
        judged = ins.judge(self.plan, flags, shape if use_shape else None)
        damaged, hits, contaminated = judged["damaged"], judged["hits"], judged["contaminated"]
        if missing and not damaged:
            damaged = None                                       # 못 본 장면이 있으면 정상이라고 하지 않습니다
            contaminated = contaminated or None
        label_replies = [self.client.result(i) for i in label_ids.values()]
        label = ins.best_label(label_replies)
        result = dict(drum=index, damaged=damaged, contaminated=contaminated, hits=hits, stain_hits=judged["stain_hits"],
                      score_ratio=ratios, shape_ratio=shape_ratio, missing=missing,
                      label=None if label is None else {k: label.get(k) for k in ("shot", "status", "kind", "serial", "note")},
                      label_tries=len(label_ids),
                      waited_ms=round(waited_ms, 1))
        drum["result"] = result
        return result

    def finish(self, index: int, record: Optional[Dict] = None) -> None:
        """드럼이 라인을 나갔을 때: 결과를 기록하고 오래된 영상을 지웁니다."""
        drum = self._drums.pop(index, None)
        if drum is None:
            return
        if self.mode in ("live", "relay"):
            if self.client is not None:
                with self._lock:
                    self.client.forget(list(drum["damage"].values()) + list(drum["label"].values()))
            old = []
            while len(self._kept) > max(1, self.plan.keep_drums):
                old.append(self._kept.pop(0))
            line = None if drum.get("result") is None else json.dumps(dict(drum["result"], **(record or {})), ensure_ascii=False)

            def work():                                          # 파일 일은 저장 스레드에서
                if line is not None:
                    with open(self.out_dir / "results.jsonl", "a", encoding="utf-8") as f:
                        f.write(line + "\n")
                for folder in old:
                    shutil.rmtree(folder, ignore_errors=True)

            self._saver.put("finish", work)

    def close(self) -> None:
        self.cameras.close()
        self._saver.close()                                      # 맡긴 저장이 끝난 뒤에 연결을 닫습니다
        if self.client is not None:
            self.client.close()
        self._drums.clear()
