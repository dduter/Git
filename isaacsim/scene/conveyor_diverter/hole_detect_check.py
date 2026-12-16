"""암나사 구멍 · 볼트 머리 인식 확인: 플랜지 오버팩 본체와 쌓아 둔 덮개만 놓고, 라인과 같은 높이 · 화각의 상단 카메라로 찍어
허프 원 검출(repack_camera.ring_features) 결과를 그림으로 남깁니다. 물리는 돌리지 않습니다 (렌더만).

    ~/isaacsim/python.sh isaacsim/scene/conveyor_diverter/hole_detect_check.py [--body-yaw -3.0] [--lid-yaw 10.0]

남기는 것 (scene/artifacts/conveyor_diverter/hole_detect_check/):
    body.png, lid.png   왼쪽부터 컬러 영상 + 찾은 원, 높이 영상 + 구멍(머리)으로 본 화소, 허프 변환에 넣은 평면도 + 찾은 원
    match.png           두 원의 중심을 겹쳐 놓고 본 구멍 · 볼트 방위와, 가장 가까운 구멍에 맞추는 가장 작은 회전각
    wrist.png           체결 정지 지점: ARM #3 손목 카메라(볼트 러너의 D455)가 덮개 위에서 찍은 한 장과 구한 볼트 좌표
                        (로봇은 관절을 움직이지 않고 통째로 옮겨 카메라 · 공구만 찍는 자세에 둡니다: 공구가 가리는 모양은 같음)
    result.json         검출값과 참값 (USD 에 놓은 회전각)
"""
from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--body-yaw", type=float, default=-3.0, help="본체 회전각 (도)")
parser.add_argument("--body-offset", type=float, nargs=2, default=(-0.030, -0.006), help="적재 지점에서 벗어난 거리 (m)")
parser.add_argument("--lid-yaw", type=float, default=None, help="덮개 회전각 (도). 기본: seal.yaml 의 lid_stage_yaw_deg")
parser.add_argument("--stop-yaw", type=float, default=4.0, help="체결 정지 지점에 선 오버팩의 회전각 (도)")
parser.add_argument("--stop-offset", type=float, nargs=2, default=(0.012, -0.008), help="정지 지점에서 벗어난 거리 (m)")
parser.add_argument("--gui", action="store_true")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": not args.gui, "width": 1280, "height": 720})

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdLux  # noqa: E402

SCENE_DIR = Path(__file__).resolve().parents[1]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))
from conveyor_diverter import lid_seal as ls  # noqa: E402
from conveyor_diverter import lid_seal_usd  # noqa: E402
from conveyor_diverter import repack_camera as rc  # noqa: E402

if str(SCENE_DIR.parent) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR.parent))
from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020  # noqa: E402

OUT = SCENE_DIR / "artifacts" / "conveyor_diverter" / "hole_detect_check"
LOAD_XY, BODY_BASE_Z = (11.95, 5.20), 0.40          # 적재 지점, 오버팩 밑면 (팔레트 윗면) 높이: 라인과 같음
GREEN, RED, BLUE, ORANGE, WHITE = (60, 220, 60), (60, 60, 235), (235, 140, 40), (40, 150, 245), (255, 255, 255)


def build(stage, seal, cfg, lid_yaw: float):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/World")
    dome = UsdLux.DomeLight.Define(stage, "/World/Dome")
    dome.CreateIntensityAttr(450.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(900.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(25.0, 15.0, 0.0))
    floor = UsdGeom.Cube.Define(stage, "/World/Floor")
    floor.CreateSizeAttr(1.0)
    floor.CreateDisplayColorAttr([Gf.Vec3f(0.35, 0.36, 0.38)])
    UsdGeom.Xformable(floor).AddTranslateOp().Set(Gf.Vec3d(11.0, 6.0, -0.01))
    UsdGeom.Xformable(floor).AddScaleOp().Set(Gf.Vec3f(8.0, 8.0, 0.02))
    here = Path(stage.GetRootLayer().realPath).parent
    body_xy = (LOAD_XY[0] + args.body_offset[0], LOAD_XY[1] + args.body_offset[1])
    pallet = UsdGeom.Cube.Define(stage, "/World/Pallet")
    pallet.CreateSizeAttr(1.0)
    pallet.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.33, 0.20)])
    UsdGeom.Xformable(pallet).AddTranslateOp().Set(Gf.Vec3d(body_xy[0], body_xy[1], BODY_BASE_Z / 2.0))
    UsdGeom.Xformable(pallet).AddScaleOp().Set(Gf.Vec3f(1.2, 1.2, BODY_BASE_Z))
    lid_seal_usd._visual_only(lid_seal_usd._reference(stage, "/World/Body", ls.BODY_USD, here, (body_xy[0], body_xy[1], BODY_BASE_Z),
                                                      yaw_deg=args.body_yaw))
    # 덮개 받침 기둥 + 쌓아 둔 덮개 (라인의 USD 를 만드는 것과 같은 함수)
    column = UsdGeom.Cylinder.Define(stage, "/World/LidColumn")
    column.CreateAxisAttr("Z")
    column.CreateRadiusAttr(seal.lid_rest_radius)
    column.CreateHeightAttr(seal.lid_stand_top_z)
    column.CreateDisplayColorAttr([Gf.Vec3f(0.25, 0.27, 0.30)])
    UsdGeom.Xformable(column).AddTranslateOp().Set(Gf.Vec3d(seal.lid_stand_xy[0], seal.lid_stand_xy[1], seal.lid_stand_top_z / 2.0))
    UsdGeom.Xform.Define(stage, seal.seal_path)
    lid_seal_usd._attach_lid_stack(stage, seal, here)
    for slot in range(seal.lid_stack_count):
        stage.GetPrimAtPath(lid_seal_usd.stack_slot_path(seal, slot)).GetAttribute("xformOp:rotateZ").Set(float(lid_yaw))
    cameras = {rc.LOAD: cfg.camera(rc.LOAD, LOAD_XY), rc.LID: cfg.camera(rc.LID, seal.lid_stand_xy)}
    for spec in cameras.values():
        root = UsdGeom.Xform.Define(stage, str(Path(spec.prim_path).parent))
        root.AddTranslateOp().Set(Gf.Vec3d(*spec.xyz))
        camera = UsdGeom.Camera.Define(stage, spec.prim_path)
        camera.CreateFocalLengthAttr(spec.focal_length_mm)
        camera.CreateHorizontalApertureAttr(spec.horizontal_aperture_mm)
        camera.CreateVerticalApertureAttr(spec.vertical_aperture_mm)
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 20.0))
    return cameras, body_xy


def build_stop(stage, seal):
    """체결 정지 지점: 덮개를 덮은 오버팩 (볼트는 덮개에 붙들린 높이) + 찍는 자세의 ARM #3 손목 카메라 · 공구."""
    here = Path(stage.GetRootLayer().realPath).parent
    nominal = seal.stop_xy(LOAD_XY, (1.0, 0.0))
    center = (nominal[0] + args.stop_offset[0], nominal[1] + args.stop_offset[1])
    seat = seal.seat_z(BODY_BASE_Z)
    lid_seal_usd._visual_only(lid_seal_usd._reference(stage, "/World/StopBody", ls.BODY_USD, here, (center[0], center[1], BODY_BASE_Z),
                                                      yaw_deg=args.stop_yaw))
    root = UsdGeom.Xform.Define(stage, "/World/StopLid")
    root.AddTranslateOp().Set(Gf.Vec3d(center[0], center[1], seat))
    root.AddRotateZOp().Set(float(args.stop_yaw))
    lid_seal_usd._visual_only(lid_seal_usd._reference(stage, "/World/StopLid/Lid", ls.LID_USD, here, (0.0, 0.0, 0.0)))
    for k, (bx, by) in enumerate(seal.dims["bolt_xy"]):
        lid_seal_usd._visual_only(lid_seal_usd._reference(stage, f"/World/StopLid/bolt_{k}", ls.BOLT_USD, here,
                                                          (float(bx), float(by), seal.kept_head_local_z), flip=True))
    pallet = UsdGeom.Cube.Define(stage, "/World/StopPallet")
    pallet.CreateSizeAttr(1.0)
    pallet.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.33, 0.20)])
    UsdGeom.Xformable(pallet).AddTranslateOp().Set(Gf.Vec3d(center[0], center[1], BODY_BASE_Z / 2.0))
    UsdGeom.Xformable(pallet).AddScaleOp().Set(Gf.Vec3f(1.2, 1.2, BODY_BASE_Z))
    # 로봇: 찍는 자세의 카메라 자리 = 받침 자리 + 정기구학(찍는 관절각). 관절은 0 인 채 로봇을 통째로 그 자리에 옮깁니다
    kin = p3020.Kinematics(tip="camera_color_optical_frame")
    base = np.array(seal.robot_base, dtype=float)
    q = kin.ik_down(np.array((nominal[0], nominal[1], seat + seal.look_height)) - base)
    pose = np.array(kin.fk(q), dtype=float)
    pose[:3, 3] += base
    move = pose @ np.linalg.inv(np.array(kin.fk({}), dtype=float))
    arm = stage.DefinePrim("/World/Arm3", "Xform")
    arm.GetReferences().AddReference(os.path.relpath(p3020.USD, here))
    UsdGeom.Xformable(arm).ClearXformOpOrder()
    UsdGeom.Xformable(arm).AddTransformOp().Set(Gf.Matrix4d(*move.T.flatten().tolist()))
    lid_seal_usd._visual_only(arm)
    name = str(p3020.tool_info()["camera"]["frames"]["camera_color_optical_frame"]["prim"]).split("/")[-1]
    camera = next(p for p in Usd.PrimRange(arm) if p.IsA(UsdGeom.Camera) and p.GetName() == name)
    usd = np.array(UsdGeom.Xformable(camera).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T    # USD 카메라: -z 가 보는 방향, +y 가 위
    optical = usd @ np.diag([1.0, -1.0, -1.0, 1.0])
    cam = UsdGeom.Camera(camera)
    fx = float(cam.GetFocalLengthAttr().Get()) / float(cam.GetHorizontalApertureAttr().Get()) * seal.look_resolution[0]
    return dict(path=str(camera.GetPath()), pose=pose, fx=fx, nominal=nominal, center=center, seat=seat,
                usd_vs_urdf=dict(position_mm=round(float(np.abs(optical[:3, 3] - pose[:3, 3]).max()) * 1000.0, 4),
                                 axes=round(float(np.abs(optical[:3, :3] - pose[:3, :3]).max()), 6)))


def wrist_panel(stop, shot, view, debug, truth_xy, size: int = 620):
    """손목 카메라 컬러 영상 + 구한 볼트 자리 (초록: 허프가 찾은 머리, 노랑: 가려져 볼트 원에서 낸 자리) | 허프 입력 평면도."""
    pose, fx = stop["pose"], stop["fx"]
    rgb = cv2.cvtColor(shot["rgb"], cv2.COLOR_RGB2BGR).copy()
    h, w = rgb.shape[:2]
    z = view.plane_z if view.plane_z is not None else stop["seat"]

    def pixel(xy, zz):
        p = pose[:3, :3].T @ (np.array([xy[0], xy[1], zz]) - pose[:3, 3])
        return int(round(p[0] / p[2] * fx + (w - 1) / 2.0)), int(round(p[1] / p[2] * fx + (h - 1) / 2.0))

    for b in view.bolts:
        cv2.circle(rgb, pixel(b["xy"], z + 0.03), 16, GREEN if b["seen_xy"] is not None else (40, 220, 240), 2, cv2.LINE_AA)
        cv2.putText(rgb, str(b["bolt"]), (pixel(b["xy"], z + 0.03)[0] + 18, pixel(b["xy"], z + 0.03)[1] + 5), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, WHITE, 2, cv2.LINE_AA)
    if view.center is not None:
        cv2.drawMarker(rgb, pixel(view.center, z), ORANGE, cv2.MARKER_CROSS, 18, 2)
    left = cv2.resize(rgb, (int(size * w / h), size), interpolation=cv2.INTER_AREA)
    plan = debug.get("image")
    plan = np.zeros((size, size), np.uint8) if plan is None else cv2.resize(plan, (size, size), interpolation=cv2.INTER_AREA)
    plan = cv2.cvtColor(plan, cv2.COLOR_GRAY2BGR)
    if debug.get("image") is not None:
        k = size / debug["image"].shape[0] / debug["res"]
        for x, y, r, keep in debug.get("circles", []):
            cv2.circle(plan, (int((x + debug["half"]) * k), int((debug["half"] - y) * k)), max(3, int(r * k)), GREEN if keep else RED, 2, cv2.LINE_AA)
    label(left, "ARM #3 wrist camera (D455 on the bolt runner): bolt positions from one shot")
    label(left, f"green = head found by Hough ({view.found}), yellow = hidden, taken from the fitted bolt circle", 1)
    label(plan, "plan view fed to cv2.HoughCircles")
    if view.ok:
        worst = max(math.hypot(b["xy"][0] - t[0], b["xy"][1] - t[1]) for b, t in zip(view.bolts, truth_xy)) * 1000.0
        label(plan, f"largest bolt position error {worst:.2f} mm", 1)
    else:
        label(plan, f"not found: {view.reason}", 1, RED)
    return np.hstack([left, plan])


def crop_box(spec, xy, z, half_m: float):
    u, v = spec.pixel((xy[0], xy[1], z))
    half = int(half_m / (spec.xyz[2] - z) * spec.fx)
    return int(u) - half, int(v) - half, 2 * half


def label(image, text: str, line: int = 0, color=WHITE):
    cv2.putText(image, text, (8, 22 + 22 * line), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(image, text, (8, 22 + 22 * line), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv2.LINE_AA)


def panels(spec, shot, est, debug, center, plane_z, title: str, truth_phase: float, count: int, size: int = 620):
    """컬러 + 찾은 원 | 높이 + 표시된 화소 | 허프 입력 평면도 + 찾은 원."""
    half_m = debug["radius"] + 0.07
    u0, v0, side = crop_box(spec, center, plane_z, half_m)
    scale = size / side

    def to_panel(x, y, z):
        u, v = spec.pixel((x, y, z))
        return int(round((u - u0) * scale)), int(round((v - v0) * scale))

    rgb = cv2.cvtColor(shot["rgb"], cv2.COLOR_RGB2BGR)[v0:v0 + side, u0:u0 + side]
    rgb = cv2.resize(rgb, (size, size), interpolation=cv2.INTER_CUBIC)
    depth = shot["depth"][v0:v0 + side, u0:u0 + side]
    height = np.clip((spec.xyz[2] - depth - (plane_z - 0.06)) / 0.14, 0.0, 1.0)
    height = cv2.applyColorMap((height * 255).astype(np.uint8), cv2.COLORMAP_VIRIDIS)
    height = cv2.resize(height, (size, size), interpolation=cv2.INTER_NEAREST)
    for x, y in debug["marked"]:
        cv2.circle(height, to_panel(x, y, plane_z), 2, (255, 255, 255), -1)
    circles = debug.get("circles", [])
    for x, y, r, keep in circles:
        for image in (rgb, height):
            cv2.circle(image, to_panel(center[0] + x, center[1] + y, plane_z), max(4, int(r / (spec.xyz[2] - plane_z) * spec.fx * scale) + 3),
                       GREEN if keep else RED, 2, cv2.LINE_AA)
    for image in (rgb, height):
        c = to_panel(center[0], center[1], plane_z)
        cv2.drawMarker(image, c, ORANGE, cv2.MARKER_CROSS, 16, 2)
        cv2.circle(image, c, int(debug["radius"] / (spec.xyz[2] - plane_z) * spec.fx * scale), ORANGE, 1, cv2.LINE_AA)
    plan = debug.get("image")
    if plan is None:
        plan = np.zeros((size, size), np.uint8)
        res_scale = 1.0
    else:
        res_scale = size / plan.shape[0]
        plan = cv2.resize(plan, (size, size), interpolation=cv2.INTER_AREA)
    plan = cv2.cvtColor(plan, cv2.COLOR_GRAY2BGR)
    if debug.get("image") is not None:
        half, res = debug["half"], debug["res"]
        for x, y, r, keep in circles:
            cv2.circle(plan, (int((x + half) / res * res_scale), int((half - y) / res * res_scale)), max(3, int(r / res * res_scale)),
                       GREEN if keep else RED, 2, cv2.LINE_AA)
        for sign in (-1.0, 1.0):
            cv2.circle(plan, (size // 2, size // 2), int((debug["radius"] + sign * debug["band"]) / res * res_scale), ORANGE, 1, cv2.LINE_AA)
    kept = sum(1 for c in circles if c[3])
    label(rgb, f"{title}: RGB + detected circles")
    label(rgb, f"found {kept}/{count} (green), rejected {len(circles) - kept} (red)", 1)
    label(height, "height from depth + marked pixels (white)")
    label(height, f"marked pixels {est.points}, method {est.method}", 1)
    label(plan, "plan view fed to cv2.HoughCircles (1 mm/px)")
    if est.phase_deg is not None:
        error = (est.phase_deg - truth_phase + 22.5) % 45.0 - 22.5
        label(plan, f"phase {est.phase_deg:.2f} deg, truth {truth_phase:.2f} (error {error:+.2f}), circle r {est.radius_mm or 0:.1f} mm", 1)
    else:
        label(plan, f"not found: {est.reason}", 1, RED)
    return np.hstack([rgb, height, plan])


def match_panel(holes, bolts, swing: float, match, size: int = 620):
    """두 원의 중심을 겹쳐 놓고: 왼쪽 = 옮기기만 했을 때 (J1 이 swing 만큼 돎), 오른쪽 = 손목을 match['wrist'] 만큼 더 돌린 뒤."""
    out = []
    for name, turn in (("after J1 swing only", 0.0), (f"wrist {match['wrist']:+.2f} deg more", match["wrist"])):
        image = np.full((size, size, 3), 28, np.uint8)
        c, r = (size // 2, size // 2), int(size * 0.36)
        cv2.circle(image, c, r, (90, 90, 90), 1, cv2.LINE_AA)
        for a in holes:
            p = (int(c[0] + r * math.cos(math.radians(a))), int(c[1] - r * math.sin(math.radians(a))))
            cv2.circle(image, p, 13, BLUE, 2, cv2.LINE_AA)
        for a in bolts:
            at = math.radians(a + swing + turn)
            p = (int(c[0] + r * math.cos(at)), int(c[1] - r * math.sin(at)))
            cv2.circle(image, p, 7, ORANGE, -1, cv2.LINE_AA)
        label(image, name)
        label(image, "blue ring = threaded hole (body), orange dot = bolt (lid)", 1)
        out.append(image)
    label(out[1], f"paired {match['pairs']} bolts, largest gap left {match['residual_deg']:.2f} deg", 2)
    return np.hstack(out)


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    seal, cfg = ls.load_seal(), rc.load_config()
    lid_yaw = seal.lid_stage_yaw_deg if args.lid_yaw is None else args.lid_yaw
    path = OUT / "scene.usda"
    stage = Usd.Stage.CreateNew(str(path))
    cameras, body_xy = build(stage, seal, cfg, lid_yaw)
    stop = build_stop(stage, seal) if seal.look else None
    stage.GetRootLayer().Save()
    omni.usd.get_context().open_stage(str(path))
    for _ in range(20):
        app.update()
    shots = {}
    views = {name: (spec.prim_path, spec.resolution) for name, spec in cameras.items()}
    if stop is not None:
        views["wrist"] = (stop["path"], seal.look_resolution)
    for name, (prim_path, resolution) in views.items():
        product = rep.create.render_product(prim_path, resolution)
        rgb, depth = rep.AnnotatorRegistry.get_annotator("rgb"), rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
        rgb.attach([product])
        depth.attach([product])
        shots[name] = (rgb, depth)
    for _ in range(40):                                 # 렌더 제품에 영상이 찰 때까지
        rep.orchestrator.step(rt_subframes=4, delta_time=0.0)
        app.update()
        if all(np.asarray(rgb.get_data()).ndim == 3 and np.asarray(depth.get_data()).ndim == 2 for rgb, depth in shots.values()):
            break
    rng = np.random.default_rng(7)
    data = {}
    for name, (rgb, depth) in shots.items():
        d = np.asarray(depth.get_data()).astype(np.float32)
        data[name] = dict(rgb=np.asarray(rgb.get_data())[:, :, :3].astype(np.uint8).copy(), depth_clean=d,
                          depth=d + rng.normal(0.0, cfg.depth_noise, d.shape).astype(np.float32))
    dims, count = seal.dims, seal.bolt_count
    result = dict(body_yaw_deg=args.body_yaw, lid_yaw_deg=lid_yaw, depth_noise_m=cfg.depth_noise)

    # 본체: 입구 원 -> 암나사 구멍
    spec, rim_z = cameras[rc.LOAD], BODY_BASE_Z + float(dims["seat_z"])
    points = spec.world_points(data[rc.LOAD]["depth"], spec.window(LOAD_XY, cfg.search_radius, rim_z + 0.1))
    mouth = rc.estimate_overpack(points, cfg, LOAD_XY, rim_z, float(dims["inner_radius"]))
    hole_truth = seal.bolt_phase_deg(math.radians(args.body_yaw))
    result["body"] = dict(mouth=mouth.record(), truth_xy=list(body_xy), truth_phase_deg=round(hole_truth, 2))
    holes = None
    if mouth.ok:
        debug = {}
        holes = rc.ring_features(points, mouth.xy, float(dims["bolt_circle_radius"]), count, eye=spec.xyz,
                                 pixel_m=(spec.xyz[2] - rim_z) / spec.fx, low=rc.HOLE_DROP_M, band=0.010,
                                 feature_radius=float(dims["lid"]["hole_radius"]), debug=debug)
        result["body"]["holes"] = holes.record()
        result["body"]["center_error_mm"] = round(math.hypot(mouth.xy[0] - body_xy[0], mouth.xy[1] - body_xy[1]) * 1000.0, 2)
        cv2.imwrite(str(OUT / "body.png"), panels(spec, data[rc.LOAD], holes, debug, mouth.xy, rim_z, "body (threaded holes)", hole_truth, count))
    # 덮개: 덮개 원 -> 볼트 머리
    spec, seat_z = cameras[rc.LID], seal.stack_lid_z(seal.lid_stack_count - 1)
    points = spec.world_points(data[rc.LID]["depth"], spec.window(seal.lid_stand_xy, cfg.search_radius, seat_z + 0.1))
    debug = {}
    lid = rc.estimate_lid(points, seal.lid_stand_xy, seat_z, float(dims["flange_radius"]), float(dims["bolt_circle_radius"]), count,
                          pixel_m=(spec.xyz[2] - seat_z) / spec.fx, head_radius=float(dims["bolt"]["across_flats"]) / 2.0, debug=debug)
    bolt_truth = seal.bolt_phase_deg(math.radians(lid_yaw))
    result["lid"] = dict(bolts=lid.record(), truth_xy=list(seal.lid_stand_xy), truth_phase_deg=round(bolt_truth, 2), seat_z=round(seat_z, 4))
    if lid.xy is not None and debug.get("marked") is not None:
        result["lid"]["center_error_mm"] = round(math.hypot(lid.xy[0] - seal.lid_stand_xy[0], lid.xy[1] - seal.lid_stand_xy[1]) * 1000.0, 2)
        cv2.imwrite(str(OUT / "lid.png"), panels(spec, data[rc.LID], lid, debug, lid.xy, seat_z + float(dims["lid"]["flange_thickness"]),
                                                 "lid (bolt heads)", bolt_truth, count))
    # 맞추기
    if holes is not None and holes.ok and lid.ok:
        swing = -90.0                                   # ARM #2 가 받침(J1 +90 도)에서 적재 지점(J1 0 도)으로
        match = ls.match_turn(holes.angles_deg, lid.angles_deg, swing, seal.bolt_step_deg)
        truth, _ = ls.lid_turn(hole_truth, bolt_truth, swing, seal.bolt_step_deg)
        result["match"] = dict(swing_deg=swing, wrist_deg=round(match["wrist"], 3), wrist_truth_deg=round(truth, 3), pairs=match["pairs"],
                               residual_deg=round(match["residual_deg"], 3),
                               bolt_miss_mm=round(abs(match["wrist"] - truth) * math.pi / 180.0 * float(dims["bolt_circle_radius"]) * 1000.0, 2))
        cv2.imwrite(str(OUT / "match.png"), match_panel(holes.angles_deg, lid.angles_deg, swing, match))
    # 체결 정지 지점: ARM #3 손목 카메라 한 장 -> 볼트 좌표 (lid_seal_runtime._serve_look 과 같은 계산)
    if stop is not None:
        debug = {}
        np.savez_compressed(OUT / "wrist_shot.npz", depth=data["wrist"]["depth"], pose=stop["pose"], fx=stop["fx"])   # 다시 계산해 볼 때
        points = rc.posed_points(data["wrist"]["depth"], stop["fx"], stop["pose"])
        view = rc.locate_bolts(points, stop["nominal"], stop["seat"], float(dims["flange_radius"]), float(dims["bolt_circle_radius"]),
                               count, seal.first_bolt_deg, pixel_m=seal.look_height / stop["fx"],
                               head_radius=float(dims["bolt"]["across_flats"]) / 2.0, min_found=seal.look_min_found, debug=debug)
        truth_xy = ls.bolt_world_xy(seal, stop["center"], math.radians(args.stop_yaw))
        result["wrist"] = dict(view=view.record(), truth_center=list(stop["center"]), truth_yaw_deg=args.stop_yaw,
                               camera_usd_vs_urdf=stop["usd_vs_urdf"], fx=round(stop["fx"], 2))
        if view.ok:
            result["wrist"].update(
                bolt_error_mm=round(max(math.hypot(b["xy"][0] - t[0], b["xy"][1] - t[1]) for b, t in zip(view.bolts, truth_xy)) * 1000.0, 2),
                center_error_mm=round(math.hypot(view.center[0] - stop["center"][0], view.center[1] - stop["center"][1]) * 1000.0, 2),
                plane_z_error_mm=round((view.plane_z - stop["seat"] - float(dims["lid"]["flange_thickness"])) * 1000.0, 2))
        cv2.imwrite(str(OUT / "wrist.png"), wrist_panel(stop, data["wrist"], view, debug, truth_xy))
    (OUT / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    print("[hole_detect_check] " + json.dumps(result, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:                                   # app.close() 가 프로세스를 끝내므로 먼저 찍습니다
        import traceback

        print("[hole_detect_check] 실패:\n" + traceback.format_exc(), flush=True)
    finally:
        app.close()
    sys.exit(code)
