"""팔레트 점검 촬영 (Isaac Sim): 보관 드럼 라벨 부착 + 노바 전방 카메라 촬영 + 판독 작업 프로세스.

촬영에는 Nova Carter 에 실제로 달린 전방 왼쪽 카메라(Hawk)를 그대로 씁니다. 가상 카메라 · 보조광은 없습니다.
GPU 부담: 정차해서 찍을 때만 렌더 프로덕트를 켭니다. 별도의 `sim_app.update()` 를 돌리지 않습니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import queue
import shutil
import subprocess
import threading
from typing import Dict, Optional

from nova_carter.pallet_inspection import (
    Viewpoint,
    apply_dose_check,
    build_viewpoints,
    database,
    DoseReconciler,
    estimate_viewpoint_dose,
    evaluate,
)

HERE = Path(__file__).resolve().parent
TEXTURES = HERE.parent / "scene" / "assets" / "drum_overpack_band" / "textures"
# 순찰 돛대 카메라 해상도 (16:10, 화각은 그대로). 2026-12-16 에 Hawk 기본 1920 x 1200 에서 내림: 찍을 때 렌더 제품을 4 ~ 16 프레임
# 켜는 부담을 줄이려는 것. 그날 찍은 순찰 사진 284 장을 줄여 순찰 검사 노드와 같은 판독기로 읽으면 PASS 가 1920 의 419 개에서
# 1280 은 210 개 (라벨 폭 중앙 164 -> 111 px), 960 은 17 개, 800 은 0 개였습니다. 통로 중앙에서 먼 라벨은 다시 찍기가 늘 수 있습니다.
RESOLUTION = (1280, 800)
LABEL_W_M, LABEL_H_M = 0.18, 0.12


def _label_material(stage, path: str, texture: Path):
    from pxr import Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    tex = UsdShade.Shader.Define(stage, f"{path}/Texture")
    tex.CreateIdAttr("UsdUVTexture")
    tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(texture)))
    reader = UsdShade.Shader.Define(stage, f"{path}/UV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), "rgb")
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _curved_label(stage, path: str, drum, material, segments: int = 10) -> None:
    """원통 표면에 붙는 휜 라벨 (에셋 라벨보다 1.5 mm 바깥)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    radius = drum.radius + 0.0015
    half = 0.5 * LABEL_W_M / radius
    nx, ny = math.cos(drum.face_yaw), math.sin(drum.face_yaw)
    axis_x, axis_y = drum.xyz[0] - nx * drum.radius, drum.xyz[1] - ny * drum.radius
    points, uvs, counts, indices = [], [], [], []
    for i in range(segments + 1):
        u = i / segments
        ang = drum.face_yaw - half + 2.0 * half * u   # 밖에서 볼 때 왼쪽 -> 오른쪽
        x, y = axis_x + radius * math.cos(ang), axis_y + radius * math.sin(ang)
        points += [Gf.Vec3f(x, y, drum.xyz[2] - LABEL_H_M / 2), Gf.Vec3f(x, y, drum.xyz[2] + LABEL_H_M / 2)]
        uvs += [Gf.Vec2f(u, 0.0), Gf.Vec2f(u, 1.0)]
    for i in range(segments):
        a = 2 * i
        counts.append(4)
        indices += [a, a + 2, a + 3, a + 1]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(points)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(indices)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(uvs)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)


def add_serial_labels(stage, cfg: Dict, out_dir: Path, root: str = "/World/Facility/PalletInspection") -> None:
    """청정 드럼의 공통 라벨 위에 자리마다 다른 일련번호 라벨을 덧붙입니다 (ROS 2 순찰에서도 사용)."""
    from PIL import Image
    from pxr import UsdGeom
    import sys

    sys.path.insert(0, str(TEXTURES.parent))
    import label_tex

    UsdGeom.Scope.Define(stage, root)
    for view in build_viewpoints(cfg):
        for k, drum in enumerate(view.drums):
            png = Path(out_dir) / "labels" / f"{drum.serial}.png"
            png.parent.mkdir(parents=True, exist_ok=True)
            img = label_tex.compose_label(drum.level, drum.serial, str(TEXTURES))
            img.resize((720, 480), Image.LANCZOS).save(png)
            _curved_label(stage, f"{root}/Label_{view.vid}_{k}", drum,
                          _label_material(stage, f"{root}/Looks/L{drum.serial}", png))


class PalletInspector:
    """`request(view, xy, yaw)` → 매 프레임 `step()` → `poll(vid)` 로 판정을 받습니다."""

    def __init__(self, stage, cfg: Dict, out_dir: Path, camera_path: str, root: str = "/World/Facility/PalletInspection"):
        self._stage = stage
        self.cfg = cfg
        self.out_dir = Path(out_dir)
        self.viewpoints = {v.vid: v for v in build_viewpoints(cfg)}
        self.db = database(list(self.viewpoints.values()))
        add_serial_labels(stage, cfg, self.out_dir, root)

        self.camera_path = str(camera_path)
        # 요청이 있을 때만 렌더 프로덕트를 켜고, 메인 루프의 렌더를 그대로 씁니다
        from facility.workcell_vision import TriggeredFrame

        self._capture = TriggeredFrame(self.camera_path, "rgb", RESOLUTION)

        self._pending: Optional[Viewpoint] = None
        self._frames = 0
        self._reports: Dict[str, Dict] = {}
        self._first_try: Dict[str, list] = {}   # 다시 찍는 중인 자리의 첫 판독 결과
        self._dose_samples: Dict[str, tuple] = {}
        self._replies: "queue.Queue[Dict]" = queue.Queue()
        self._worker = self._start_worker()
        print(f"[PalletInspector] viewpoints={len(self.viewpoints)} labels={len(self.db)} -> {self.out_dir}", flush=True)

    def _start_worker(self) -> subprocess.Popen:
        # Isaac 의 파이썬 환경 변수를 뺀 시스템 python3 로 실행 (OpenCV 가 거기 있음)
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD")}
        python = shutil.which("python3", path="/usr/bin:/bin") or "python3"
        proc = subprocess.Popen(
            [python, str(HERE / "label_worker.py")], env=env, text=True,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        )

        def read() -> None:
            for line in proc.stdout:
                try:
                    self._replies.put(json.loads(line))
                except ValueError:
                    pass

        threading.Thread(target=read, daemon=True).start()
        return proc

    def record_dose(
        self,
        view: Viewpoint,
        ambient_dose_msvh: float,
        sensor_xy=None,
        upper_dose_msvh: Optional[float] = None,
    ) -> None:
        """정차 촬영 시점의 주변 선량(mSv/h, 하단·선택 상단)과 로봇 위치(xy)를 기록합니다."""
        self._dose_samples[view.vid] = (
            float(ambient_dose_msvh),
            tuple(sensor_xy) if sensor_xy is not None else None,
            float(upper_dose_msvh) if upper_dose_msvh is not None else None,
        )

    def request(self, view: Viewpoint, pitch_deg: Optional[float] = None) -> None:
        """로봇이 `view` 를 향해 정차한 상태에서 부릅니다. 필요 시 마스트 카메라 틸트 각도를 조정합니다."""
        if pitch_deg is not None and getattr(self, "_stage", None) is not None:
            from nova_carter.carter_usd_setup import set_mast_camera_pitch_deg

            robot_root = "/".join(self.camera_path.split("/")[:4]) or "/World/Robots/NovaCarter"
            set_mast_camera_pitch_deg(self._stage, float(pitch_deg), robot_root)
        self._reports.pop(view.vid, None)
        self._capture.cancel()
        self._pending, self._frames = view, 0

    def step(self) -> None:
        """메인 루프에서 렌더가 한 번 끝날 때마다 부릅니다."""
        while not self._replies.empty():
            self._on_reply(self._replies.get())
        if self._pending is None:
            return
        self._frames += 1
        # 켠 직후 프레임은 노이즈가 남아 있어 3 배 느리게 세어 12 프레임 뒤에 받습니다
        done, data = self._capture.acquire(self._frames // 3)
        if not done:
            return
        view, self._pending = self._pending, None
        if data is None:
            self._report(view, [], error="촬영 실패")
            return
        if self._worker.poll() is not None:
            self._report(view, [], error="촬영 또는 판독 프로세스 실패")
            return
        from PIL import Image

        ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%f")
        png = self.out_dir / f"{ts}_{view.vid}.png"
        Image.fromarray(data[:, :, :3]).save(png, compress_level=1)
        self._worker.stdin.write(json.dumps({"id": view.vid, "image": str(png), "db": self.db}) + "\n")
        self._worker.stdin.flush()

    def _on_reply(self, reply: Dict) -> None:
        if reply.get("ready"):
            print(f"[PalletInspector] 판독기 준비 (바코드 {'사용' if reply.get('barcode') else '없음: zxing-cpp 미설치'})", flush=True)
            return
        view = self.viewpoints.get(reply.get("id"))
        if view is not None:
            self._report(view, reply.get("results", []), error=reply.get("error"))

    def _report(self, view: Viewpoint, results, error: Optional[str] = None) -> None:
        first = self._first_try.pop(view.vid, None)
        results = list(first or []) + list(results)
        report = evaluate(view, results)
        if report["status"] == "RECHECK_NEEDED" and error is None:
            if first is None:   # 한 번 다시 찍습니다
                self.request(view)
                self._first_try[view.vid] = results
                return
            report["status"] = "ALARM"   # 다시 찍어도 확인되지 않음
        dose_samples = getattr(self, "_dose_samples", {})
        sample = dose_samples.pop(view.vid, None)
        dose_text = ""
        if sample is not None and getattr(self, "cfg", None) is not None:
            upper_val = sample[2] if len(sample) >= 3 else None
            # 이웃 드럼을 공칭으로 가정하면 이상 이웃이 있을 때 먼 곳일수록 오차가 커지므로 다른 정차 위치 추정값을 씁니다.
            if getattr(self, "_dose_reconciler", None) is None:
                self._dose_reconciler = DoseReconciler()
            self._dose_reconciler.add(view, sample[0], upper_dose_msvh=upper_val, sensor_xy=sample[1])
            self._dose_reconciler.resolve(self.cfg)
            dose_check = estimate_viewpoint_dose(
                view, sample[0], self.cfg, sensor_xy=sample[1], upper_dose_msvh=upper_val,
                neighbor_doses_msvh=self._dose_reconciler.neighbor_doses(),
            )
            apply_dose_check(report, dose_check)
            dose_text = f" surf_dose={dose_check['estimated_surface_dose_msvh']:.2f}mSv/h"
        if error:
            report["error"] = error
        self._reports[view.vid] = report
        with (self.out_dir / "inspections.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps({**report, "results": results}, ensure_ascii=False) + "\n")
        mark = {"OK": "정상", "ALARM": "경보", "RECHECK_NEEDED": "확인 필요"}[report["status"]]
        print(
            f"[PalletInspector] {view.vid}: {mark} {report['confirmed']}/{report['expected']}{dose_text} "
            f"missing={report['missing']} problems={report['problems']}",
            flush=True,
        )

    def poll(self, vid: str) -> Optional[Dict]:
        return self._reports.get(vid)

    def close(self) -> None:
        self._capture.close()
        if self._worker.poll() is None:
            self._worker.terminate()
