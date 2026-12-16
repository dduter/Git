"""재포장 공간 상단 RGB-D 카메라: 카메라 prim (USD 를 만들 때)과 촬영 · 추정 (재생 중). Isaac Sim 안에서만 씁니다.

  attach_cameras   받침 위 · 적재 지점 위 천장에 카메라 두 대를 답니다 (build_intake_line.py --seal)
  RepackCamera     필요할 때만 찍습니다: 렌더 제품을 꺼 두었다가 요청이 오면 켜고, warmup_frames 프레임 뒤 컬러 · 깊이를 한 장
                   읽고 다시 끕니다. 깊이로 드럼 · 오버팩을 추정해 (repack_camera.py) OverpackCell 에 돌려줍니다.
                   INTAKE_CAPTURE_VIEWS=shared 면 켜고 끄지 않고, 해상도가 같은 카메라끼리 함께 쓰는 켜 둔 렌더 제품의 카메라를 찍을
                   때만 바꿉니다 (facility/capture_views.py: 켜고 끌 때마다 Kit 이 뷰포트를 다시 만들어 프레임이 튀고 화면이 깜빡임)

ROS 로 보내지 않습니다. 설정은 config/repack_camera.yaml.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import threading
from typing import Callable, Dict, Optional

import numpy as np

from . import repack_camera as rc
from .background import Background

ARTIFACTS = Path(__file__).resolve().parents[1] / "artifacts" / "conveyor_diverter"


def _seal_spec():
    """덮개 · 볼트 치수와 받침 자리 (config/seal.yaml). 읽지 못하면 None."""
    try:
        from .lid_seal import load_seal

        return load_seal()
    except Exception:
        return None


def camera_specs(cfg: rc.CameraConfig, tunnel, cell) -> Dict[str, rc.CameraSpec]:
    out = {rc.STAND: cfg.camera(rc.STAND, tunnel.stand_xy), rc.LOAD: cfg.camera(rc.LOAD, cell.load_xy)}
    seal = _seal_spec()
    if seal is not None:                                # 덮개 받침 위: 쌓인 덮개의 볼트 방위를 봅니다
        out[rc.LID] = cfg.camera(rc.LID, seal.lid_stand_xy)
    return out


def attach_cameras(stage, cfg: rc.CameraConfig, tunnel, cell) -> Dict:
    """카메라 두 대 (똑바로 아래를 봄: USD 카메라의 -Z 가 보는 방향, +Y 가 영상의 위)와 함체."""
    from pxr import Gf, UsdGeom

    UsdGeom.Scope.Define(stage, cfg.root_path)
    out = {}
    for name, spec in camera_specs(cfg, tunnel, cell).items():
        root = UsdGeom.Xform.Define(stage, str(Path(spec.prim_path).parent))
        UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*spec.xyz))
        camera = UsdGeom.Camera.Define(stage, spec.prim_path)
        camera.CreateProjectionAttr(UsdGeom.Tokens.perspective)
        camera.CreateFocalLengthAttr(spec.focal_length_mm)
        camera.CreateHorizontalApertureAttr(spec.horizontal_aperture_mm)
        camera.CreateVerticalApertureAttr(spec.vertical_aperture_mm)
        camera.CreateFStopAttr(0.0)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
        housing = UsdGeom.Cube.Define(stage, f"{root.GetPath()}/Housing")       # 렌즈 위 (영상에 안 들어옴)
        housing.CreateSizeAttr(1.0)
        housing.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
        housing.CreateDisplayColorAttr([Gf.Vec3f(0.10, 0.10, 0.11)])
        UsdGeom.Xformable(housing).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.03))
        UsdGeom.Xformable(housing).AddScaleOp().Set(Gf.Vec3f(0.124, 0.029, 0.04))
        if cfg.ceiling_z is not None:                   # 천장에 다는 브래킷: 천장 판 + 내림 기둥 (그림만, 영상에 안 들어옴)
            drop = cfg.ceiling_z - spec.xyz[2] - rc.HOUSING_TOP_M
            for part, z, size in (("Post", rc.HOUSING_TOP_M + (drop - 0.01) / 2.0, (0.03, 0.03, max(drop - 0.01, 0.001))),
                                  ("Plate", rc.HOUSING_TOP_M + drop - 0.005, (0.14, 0.14, 0.01))):
                box = UsdGeom.Cube.Define(stage, f"{root.GetPath()}/Mount{part}")
                box.CreateSizeAttr(1.0)
                box.CreateExtentAttr([Gf.Vec3f(-0.5), Gf.Vec3f(0.5)])
                box.CreateDisplayColorAttr([Gf.Vec3f(0.32, 0.33, 0.35)])
                UsdGeom.Xformable(box).AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, z))
                UsdGeom.Xformable(box).AddScaleOp().Set(Gf.Vec3f(*size))
        out[name] = dict(path=spec.prim_path, xyz=[round(v, 3) for v in spec.xyz])
    return out


def _estimate_lid(spec, depth, noise, window, stand_xy, seat_z: float, dims: Dict):
    """받침 위 맨 위 덮개 (스레드에서): 상단 카메라 깊이 영상 -> 점 -> rc.estimate_lid. noise = (표준편차, 시드) 면 잡음을 더함."""
    if noise is not None:
        std, seed = noise
        depth = depth + np.random.default_rng(seed).normal(0.0, std, depth.shape).astype(np.float32)
    points = spec.world_points(depth, window)
    return rc.estimate_lid(points, stand_xy, seat_z, float(dims["flange_radius"]), float(dims["bolt_circle_radius"]),
                           int(dims["bolt_count"]), pixel_m=(spec.xyz[2] - seat_z) / spec.fx,
                           head_radius=float(dims["bolt"]["across_flats"]) / 2.0)


def _save(folder: Path, stem: str, rgb: np.ndarray, record: Dict) -> None:
    try:
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f"{stem}.json").write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
        try:
            import cv2

            cv2.imwrite(str(folder / f"{stem}.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_PNG_COMPRESSION, 1])
        except ImportError:
            from PIL import Image

            Image.fromarray(rgb).save(folder / f"{stem}.png", compress_level=1)
    except Exception:
        pass                                                    # 기록을 못 남겨도 라인은 그대로


class RepackCamera:
    """OverpackCell 이 씁니다: drum() · overpack() 은 찍는 중이면 None, 못 쓰면 False, 되면 추정 결과 dict."""

    def __init__(self, stage, cfg: rc.CameraConfig, tunnel, cell, oc, *, notify: Callable[[str], None]):
        self.cfg, self.tunnel, self.cell, self.oc, self.notify = cfg, tunnel, cell, oc, notify
        self.specs = {name: spec for name, spec in camera_specs(cfg, tunnel, cell).items() if stage.GetPrimAtPath(spec.prim_path)}
        self.available = rc.STAND in self.specs and rc.LOAD in self.specs
        self.seal = _seal_spec()
        self.holes: Dict[int, Dict] = {}                # 오버팩 번호 -> 암나사 구멍 (phase_deg, angles_deg). overpack() 이 구함
        self._products, self._rgb, self._depth = {}, {}, {}
        self._paths: Dict[str, str] = {}                # 카메라 -> prim (shared 일 때 렌더 제품을 이 카메라로 돌림)
        self._pending: Dict[str, Dict] = {}             # 카메라 -> {frame, time, generation}
        self._tries: Dict[tuple, Dict] = {}             # (카메라, 번호) -> {n, next_at}
        self._jobs: Dict[tuple, Dict] = {}              # (카메라, 번호) -> 스레드에서 추정 중인 것 (lid)
        self._frame = 0
        self._rng = np.random.default_rng(7)
        self.shots = []                                 # 찍을 때마다 (추정 결과)
        self.on_shot: Optional[Callable[[Dict, Optional[np.ndarray]], None]] = None   # 검사 모니터 (monitor_taps)
        self.failures = 0
        self.out_dir = ARTIFACTS / "repack_camera" if cfg.save_shots else None
        if not self.available:
            return
        for name, spec in self.specs.items():
            self._add(name, spec.prim_path, spec.resolution)

    def _add(self, name: str, prim_path: str, resolution) -> None:
        """카메라 하나를 찍을 수 있게 둡니다. toggle: 렌더 제품을 만들어 꺼 둠 (찍을 때만 켬). shared: 해상도가 같은 카메라와 함께
        쓰는 켜 둔 렌더 제품 (capture_views.SharedView, 찍을 때만 카메라를 이 prim 으로)."""
        from facility import capture_views

        resolution = tuple(int(v) for v in resolution)
        self._paths[name] = str(prim_path)
        if capture_views.shared():
            self._products[name] = capture_views.view(resolution, ("rgb", "distance_to_image_plane"))
            return
        import omni.replicator.core as rep

        product = rep.create.render_product(prim_path, resolution)
        rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        rgb.attach([product])
        depth.attach([product])
        product.hydra_texture.set_updates_enabled(False)        # 찍을 때만 렌더
        self._products[name], self._rgb[name], self._depth[name] = product, rgb, depth

    def _owner(self, name: str):
        return ("repack_camera", id(self), name)

    def _shared(self, name: str):
        """shared 면 그 카메라의 SharedView, toggle 이면 None."""
        product = self._products.get(name)
        return product if hasattr(product, "claim") else None

    def tick(self) -> None:
        self._frame += 1

    def _again(self, name: str, index: int, time: float) -> bool:
        """추정하지 못했을 때: 다시 찍을 것이면 True (retry_s 뒤), 그만둘 것이면 False."""
        state = self._tries.setdefault((name, index), dict(n=0, next_at=0.0))
        state["n"] += 1
        if state["n"] >= self.cfg.max_attempts:
            self._tries.pop((name, index), None)
            return False
        state["next_at"] = time + self.cfg.retry
        return True

    def _shot(self, name: str, time: float, index: int = 0, noise: bool = True):
        """한 장. 아직이면 None, 시간 안에 안 나오면 False, 나오면 dict(rgb, depth).
        noise=False 면 깊이에 잡음을 더하지 않고 dict 의 noise 에 (표준편차, 시드) 를 실어 부르는 쪽이 더하게 합니다 (스레드에서)."""
        waiting = self._tries.get((name, index))
        if waiting is not None and time < waiting["next_at"]:
            return None
        state = self._pending.get(name)
        view = self._shared(name)
        if view is not None:
            generation = view.claim(self._owner(name), self._paths[name])
            if generation is None:                      # 같은 해상도의 다른 카메라가 찍는 중: 다음 프레임에 다시
                return None
            if state is None or state.get("generation") != generation:     # 카메라를 막 바꿈: warmup 을 처음부터
                self._pending[name] = dict(frame=self._frame, time=time if state is None else state["time"],
                                           generation=generation)
                return None
        elif state is None:
            self._products[name].hydra_texture.set_updates_enabled(True)
            self._pending[name] = dict(frame=self._frame, time=time)
            return None
        if self._frame - state["frame"] < self.cfg.warmup_frames:
            return None
        if view is not None:
            rgb, depth = (view.read(self._owner(name), key) for key in ("rgb", "distance_to_image_plane"))
            rgb = np.zeros((0,), np.uint8) if rgb is None else np.asarray(rgb)
            depth = np.zeros((0,), np.float32) if depth is None else np.asarray(depth)
        else:
            rgb = np.asarray(self._rgb[name].get_data())
            depth = np.asarray(self._depth[name].get_data())
        if rgb.ndim == 3 and rgb.size and depth.ndim == 2 and depth.size:
            self._off(name)
            depth = depth.astype(np.float32)
            extra = {}
            if self.cfg.depth_noise > 0.0:
                if noise:
                    depth = depth + self._rng.normal(0.0, self.cfg.depth_noise, depth.shape).astype(np.float32)
                else:
                    extra["noise"] = (float(self.cfg.depth_noise), int(self._rng.integers(2 ** 63 - 1)))
            return dict(rgb=rgb[:, :, :3].astype(np.uint8).copy(), depth=depth, **extra)
        if time - state["time"] > self.cfg.timeout:
            self._off(name)
            return False
        return None

    def _off(self, name: str) -> None:
        self._pending.pop(name, None)
        view = self._shared(name)
        if view is not None:
            view.release(self._owner(name))
            return
        self._products[name].hydra_texture.set_updates_enabled(False)

    def _log(self, kind: str, index: int, time: float, record: Dict, truth, rgb) -> Dict:
        entry = dict(kind=kind, index=index, t=round(time, 3), **record,
                     truth_xy=None if truth is None else [round(truth[0], 4), round(truth[1], 4)], error_mm=None)
        if record.get("xy") is not None and truth is not None:
            entry["error_mm"] = round(math.hypot(record["xy"][0] - truth[0], record["xy"][1] - truth[1]) * 1000.0, 2)
        self.shots.append(entry)
        if not record.get("ok"):
            self.failures += 1
        if self.on_shot is not None:                    # 검사 모니터의 재포장 탭: 추정 결과와 그 사진
            try:
                self.on_shot(dict(entry), rgb)
            except Exception:
                pass
        if self.out_dir is not None and rgb is not None:
            threading.Thread(target=_save, args=(self.out_dir, f"{kind}_{index:04d}_{len(self.shots):04d}", rgb, dict(entry)),
                             daemon=True).start()
        return entry

    def drum(self, time: float, index: int, truth, curtain: Optional[Callable] = None):
        """받침에 선 드럼. curtain() 은 측정 커튼의 결과 (LocateResult): 아래 몸통의 중심으로 윗부분이 기운 양을 봅니다."""
        shot = self._shot(rc.STAND, time, index)
        if shot is None:
            return None
        if shot is False:
            self._log("stand", index, time, dict(ok=False, reason="영상이 나오지 않음"), truth, None)
            self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 드럼 #{index} 영상이 나오지 않음 -> 측정 커튼으로")
            self._tries.pop((rc.STAND, index), None)
            return False
        cfg, spec, tunnel = self.cfg, self.specs[rc.STAND], self.tunnel
        height, rim = self.oc.DRUM_HEIGHT_M, tunnel.drum_rim_radius
        points = spec.world_points(shot["depth"], spec.window(tunnel.stand_xy, cfg.search_radius, tunnel.belt_z + height + 0.1))
        est = rc.estimate_drum(points, cfg, tunnel.stand_xy, tunnel.belt_z, height, rim, rim)
        record = est.record()
        if not est.ok:
            self._log("stand", index, time, record, truth, shot["rgb"])
            again = self._again(rc.STAND, index, time)
            self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 드럼 #{index} 을 추정하지 못함 ({est.reason}) -> "
                        + (f"{cfg.retry:.1f} s 뒤 다시" if again else "측정 커튼으로"))
            return None if again else False
        self._tries.pop((rc.STAND, index), None)
        if curtain is not None:
            try:
                result = curtain()
                if result is not None and result.ok and rc.lean_from_mid(est, result.xy, min_lean=cfg.min_lean):
                    record = est.record()
            except Exception as exc:                            # 커튼이 없어도 테두리만으로 넣습니다
                record["curtain_error"] = repr(exc)
        yaw, cost = rc.choose_tool_yaw(est.bad_deg, cfg.hook_window_deg, default=rc.tilt_yaw(est.tilt_dir_deg))
        plan = rc.place_plan(est, cfg, self.oc.OVERPACK_INNER_RADIUS_M)
        record.update(tool_yaw_deg=yaw, hooks_on_damage=round(cost, 2), **{k: v for k, v in plan.items() if k != "shift"},
                      shift=[round(v, 4) for v in plan["shift"]])
        entry = self._log("stand", index, time, record, truth, shot["rgb"])
        damage = f", 상한 테두리 {len(est.bad_deg) * 360 // rc.BINS} 도" if est.bad_deg else ""
        if est.bad_deg or est.tilt_dir_deg is not None:
            damage += f" -> 공구 회전 {yaw:+.0f} 도"
        if plan["lower_m"] > 0.0:
            damage += f", 키 {-est.short * 1000.0:+.0f} mm -> {plan['lower_m'] * 1000.0:.0f} mm 낮춰 잡음"
        self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 드럼 #{index} 테두리 중심 추정 오차 {entry['error_mm']:.1f} mm "
                    f"(둘레 {est.coverage * 100.0:.0f} %, 잔차 {est.rms * 1000.0:.1f} mm, 기울기 {est.tilt_deg:.1f} 도){damage}, "
                    f"발자국 반지름 {est.footprint_radius * 1000.0:.0f} mm -> 안벽과 틈 {plan['margin_mm']:.0f} mm, "
                    f"넣는 자리 {plan['shift_mm']:.0f} mm 옮김")
        return dict(xy=est.xy, source="camera", error_mm=entry["error_mm"], tool_yaw_deg=yaw, hooks_on_damage=cost,
                    place_shift=plan["shift"], margin_mm=plan["margin_mm"], tight=plan["tight"], shape=record,
                    pick_lower=plan["lower_m"], leaning=plan["leaning"], shifted=plan["shifted"], shift_mm=plan["shift_mm"])

    def overpack(self, time: float, index: int, truth):
        """적재 지점에 선 빈 오버팩."""
        shot = self._shot(rc.LOAD, time, index)
        if shot is None:
            return None
        if shot is False:
            self._log("overpack", index, time, dict(ok=False, reason="영상이 나오지 않음"), truth, None)
            self._tries.pop((rc.LOAD, index), None)
            return False
        cfg, spec, cell = self.cfg, self.specs[rc.LOAD], self.cell
        points = spec.world_points(shot["depth"], spec.window(cell.load_xy, cfg.search_radius, cell.rim_z + 0.1))
        est = rc.estimate_overpack(points, cfg, cell.load_xy, cell.rim_z, self.oc.OVERPACK_INNER_RADIUS_M)
        record, holes = est.record(), None
        dims = None if self.seal is None else self.seal.dims
        if est.ok and dims is not None and abs(float(dims["inner_radius"]) - self.oc.OVERPACK_INNER_RADIUS_M) < 1e-4:
            # 플랜지 윗면의 암나사 구멍: 덮개를 덮을 때 볼트를 가장 가까운 구멍에 맞춥니다 (lid_seal_runtime._lid_turn)
            holes = rc.ring_features(points, est.xy, float(dims["bolt_circle_radius"]), int(dims["bolt_count"]), eye=spec.xyz,
                                     pixel_m=(spec.xyz[2] - cell.rim_z) / spec.fx, low=rc.HOLE_DROP_M, band=0.010,
                                     feature_radius=float(dims["lid"]["hole_radius"]))
            record["holes"] = holes.record()
        entry = self._log("overpack", index, time, record, truth, shot["rgb"])
        if not est.ok:
            again = self._again(rc.LOAD, index, time)
            self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 오버팩 #{index} 을 추정하지 못함 ({est.reason}) -> "
                        + (f"{cfg.retry:.1f} s 뒤 다시" if again else "측정 커튼으로"))
            return None if again else False
        self._tries.pop((rc.LOAD, index), None)
        note = ""
        if holes is not None:
            if holes.ok:
                self.holes[index] = dict(phase_deg=holes.phase_deg, angles_deg=list(holes.angles_deg), method=holes.method)
                note = (f", 암나사 구멍 {len(holes.angles_deg)} 개 ({'허프 원 검출' if holes.method == 'hough' else '화소 방위'}), "
                        f"방위 {holes.phase_deg:.1f} 도 (모임 {holes.strength:.2f})")
            else:
                note = f", 암나사 구멍을 찾지 못함 ({holes.reason})"
        self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 오버팩 #{index} 입구 중심 추정 오차 {entry['error_mm']:.1f} mm "
                    f"(둘레 {est.coverage * 100.0:.0f} %, 반지름 {est.radius * 1000.0:.0f} mm, 잔차 {est.rms * 1000.0:.1f} mm){note}")
        return dict(xy=est.xy, source="camera", error_mm=entry["error_mm"])

    def add_view(self, name: str, prim_path: str, resolution) -> bool:
        """다른 카메라 prim (ARM #3 손목 카메라)도 같은 방식으로 필요할 때만 찍게 등록합니다."""
        if name in self._products:
            return True
        if not self.available:
            return False
        self._add(name, prim_path, resolution)
        return True

    def view_shot(self, name: str, time: float, index: int, noise: bool = True):
        """등록한 카메라의 한 장 (추정은 부르는 쪽이 함). 찍는 중이면 None, 안 나오면 False, 나오면 dict(rgb, depth).
        noise=False: 잡음은 부르는 쪽이 (dict 의 noise = (표준편차, 시드))."""
        if name not in self._products:
            return False
        shot = self._shot(name, time, index, noise)
        if shot is False:
            self._tries.pop((name, index), None)
        return shot

    def view_log(self, kind: str, index: int, time: float, record: Dict, truth, rgb, ok: bool):
        """부르는 쪽이 추정한 결과를 기록에 남깁니다. 못 썼을 때: 다시 찍을 것이면 True (retry_s 뒤)."""
        entry = self._log(kind, index, time, record, truth, rgb)
        if ok:
            self._tries.pop((kind, index), None)
            return entry, False
        return entry, self._again(kind, index, time)

    def lid(self, time: float, index: int, seat_z: float, truth=None):
        """받침에 쌓인 맨 위 덮개 (자리 면 높이 seat_z): 중심과 볼트 방위. 찍는 중이면 None, 못 쓰면 False."""
        if rc.LID not in self._products or self.seal is None:
            return False
        cfg, spec, seal = self.cfg, self.specs[rc.LID], self.seal
        key = (rc.LID, index)
        job = self._jobs.get(key)
        if job is not None and time - job["time"] > cfg.timeout + 5.0:     # 그만둔 뒤 남은 것
            self._jobs.pop(key, None)
            job = None
        if job is None:
            shot = self._shot(rc.LID, time, index, noise=False)
            if shot is None:
                return None
            if shot is False:
                self._log("lid", index, time, dict(ok=False, reason="영상이 나오지 않음"), truth, None)
                self._tries.pop(key, None)
                return False
            # 볼트 머리 검출 (깊이 -> 점 -> 허프 원, 60 ~ 70 ms) 은 스레드에서. 다음 프레임부터 끝났는지 봄
            self._jobs[key] = dict(time=time, rgb=shot["rgb"], job=Background(
                _estimate_lid, spec, shot["depth"], shot.get("noise"), spec.window(seal.lid_stand_xy, cfg.search_radius, seat_z + 0.1),
                seal.lid_stand_xy, seat_z, seal.dims, name="intake-lid-view"))
            return None
        if not job["job"].done():
            return None
        self._jobs.pop(key, None)
        est = job["job"].result()
        record = est.record()
        record["detect_ms"] = round(job["job"].seconds * 1000.0, 1)
        entry = self._log("lid", index, time, record, truth, job["rgb"])
        if not est.ok:
            again = self._again(rc.LID, index, time)
            self.notify(f"[intake] t={time:6.1f}s 상단 카메라: 오버팩 #{index} 의 덮개를 추정하지 못함 ({est.reason}) -> "
                        + (f"{cfg.retry:.1f} s 뒤 다시" if again else "PhysX 자세로"))
            return None if again else False
        self._tries.pop((rc.LID, index), None)
        return dict(phase_deg=est.phase_deg, angles_deg=list(est.angles_deg), method=est.method, xy=est.xy, points=est.points,
                    strength=est.strength, error_mm=entry["error_mm"])

    def close(self) -> None:
        self._jobs.clear()
        for name in list(self._products):
            view = self._shared(name)
            if view is not None:                        # 함께 쓰는 렌더 제품은 지우지 않고 놓기만
                view.release(self._owner(name))
                continue
            for annotator in (self._rgb[name], self._depth[name]):
                try:
                    annotator.detach()
                except Exception:
                    pass
            try:
                self._products[name].destroy()
            except Exception:
                pass
        self._products.clear()

    def summary(self) -> Dict:
        ok = [s for s in self.shots if s.get("ok")]
        errors = sorted(s["error_mm"] for s in ok if s.get("error_mm") is not None)
        return dict(shots=len(self.shots), ok=len(ok), failed=self.failures,
                    max_error_mm=errors[-1] if errors else None, median_error_mm=errors[len(errors) // 2] if errors else None,
                    out_dir=None if self.out_dir is None else str(self.out_dir), records=self.shots[-40:])
