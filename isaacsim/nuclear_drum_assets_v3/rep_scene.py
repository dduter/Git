"""
Replicator용 장면 무작위화 (순수 USD 코드 — Isaac Sim 없이도 테스트 가능)
replicator_drums.py 가 매 장면마다 randomize_frame() 을 불러서 장면을 바꿈.
"""
import math
import os
import random

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade

import drum_dent

# ── 무작위 범위 (필요하면 여기만 고치기) ──
CAM_DIST = (1.4, 3.0)          # 카메라 ~ 드럼 무리 중심 수평 거리 (m)
CAM_HEIGHT = (0.8, 2.5)        # 카메라 높이 (m)
CAM_FOCAL = 24.0               # mm (가로 화각 약 47° — 라벨 글자가 충분히 크게 찍히도록)
CAM_APERTURE = 20.955          # mm
LABEL_FACING = 60.0            # 라벨이 카메라 쪽 ±60° 안에 오게 (A 방식)
DRUM_SPACING = (0.72, 0.95)    # 드럼 사이 간격 (m)
DEPTH_JITTER = 0.25            # 앞뒤로 흩어지는 정도 (m)
MAX_DRUMS = 6
DENT_RATIO = 0.3               # 찌그러진 드럼 비율
LOW_RATIO = 0.5                # 저준위 라벨 비율
OVERPACK_CHANCE = 0.4          # 방해 물체: 320L 오버팩이 나올 확률
CLUTTER = 3                    # 방해 물체: 상자 최대 개수
FAR = (100.0, 100.0, -50.0)    # 안 쓰는 물체를 치워 두는 곳


def setup_stage(stage, asset_path):
    """바닥·조명·카메라·드럼 묶음을 한 번만 만들어 둠. 반환: 장면 정보 dict"""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    # 바닥 (색은 매 장면 바뀜)
    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.CreateSizeAttr(1.0)
    ground.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05))
    ground.AddScaleOp().Set(Gf.Vec3f(40, 40, 0.1))
    gmat = UsdShade.Material.Define(stage, "/World/Looks/Ground")
    gsh = UsdShade.Shader.Define(stage, "/World/Looks/Ground/PBR")
    gsh.CreateIdAttr("UsdPreviewSurface")
    gcol = gsh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f)
    gsh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    gmat.CreateSurfaceOutput().ConnectToSource(gsh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(ground.GetPrim()).Bind(gmat)

    # 조명
    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun_rot = sun.AddRotateXYZOp()

    # 카메라
    cam = UsdGeom.Camera.Define(stage, "/World/RepCamera")
    cam.CreateFocalLengthAttr(CAM_FOCAL)
    cam.CreateHorizontalApertureAttr(CAM_APERTURE)
    cam.CreateVerticalApertureAttr(CAM_APERTURE)          # 640x640 정사각형
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
    cam_op = cam.AddTransformOp()

    # 드럼 묶음 (매 장면 일부만 꺼내 씀)
    UsdGeom.Xform.Define(stage, "/World/Drums")
    drums = []
    for i in range(MAX_DRUMS):
        path = f"/World/Drums/Drum_{i:02d}"
        p = stage.DefinePrim(path)
        p.GetReferences().AddReference(asset_path)
        drums.append(path)

    # 방해 물체: 오버팩 1개 + 상자들 (semantic class 없음 → YOLO 정답에 안 들어감. 오버팩은 클래스가 달라 변환 때 빠짐)
    op = stage.DefinePrim("/World/Distractors/Overpack")
    op.GetReferences().AddReference(asset_path, "/Overpack320L")
    op.GetVariantSets().GetVariantSet("lid").SetVariantSelection("none")
    boxes = []
    for i in range(CLUTTER):
        b = UsdGeom.Cube.Define(stage, f"/World/Distractors/Box_{i}")
        b.CreateSizeAttr(1.0)
        t, r, s = b.AddTranslateOp(), b.AddRotateZOp(), b.AddScaleOp()
        b.CreateDisplayColorAttr()
        boxes.append((b, t, r, s))
    return dict(ground_color=gcol, dome=dome, sun=sun, sun_rot=sun_rot, cam=cam, cam_op=cam_op,
                drums=drums, overpack=op.GetPath().pathString, boxes=boxes)


def _hide(stage, path):
    p = stage.GetPrimAtPath(path)
    p.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*FAR))
    UsdGeom.Imageable(p).MakeInvisible()


def _yaw_quat(deg):
    h = math.radians(deg) / 2
    return Gf.Quatd(math.cos(h), 0, 0, math.sin(h))


def randomize_frame(stage, info, rng):
    """장면 하나를 무작위로 꾸밈. 반환: 이 장면의 정답·설정 기록(dict)"""
    # 카메라 위치: 무리 중심(원점)을 바라봄
    dist = rng.uniform(*CAM_DIST)
    height = rng.uniform(*CAM_HEIGHT)
    az = rng.uniform(0, 360)
    eye = Gf.Vec3d(dist * math.cos(math.radians(az)), dist * math.sin(math.radians(az)), height)
    target = Gf.Vec3d(rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(0.3, 0.55))
    info["cam_op"].Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())

    # 드럼 개수: 카메라 시야 폭에 맞춰 (보이는 폭 ≈ 2·tan(화각/2) × 거리)
    view_w = CAM_APERTURE / CAM_FOCAL * math.hypot(dist, height) * 0.85
    n_max = max(1, min(MAX_DRUMS, int(view_w / 0.8)))
    n = rng.randint(1, n_max)
    # 드럼은 카메라 시선에 수직인 줄에 놓고, 앞뒤로 조금 흩뜨림 (서로 많이 가리지 않게)
    fwd = Gf.Vec3d(target[0] - eye[0], target[1] - eye[1], 0).GetNormalized()
    side = Gf.Vec3d(-fwd[1], fwd[0], 0)
    gaps = [rng.uniform(*DRUM_SPACING) for _ in range(n - 1)]
    offs = [0.0]
    for g in gaps:
        offs.append(offs[-1] + g)
    shift = offs[-1] / 2
    n_low = round(n * LOW_RATIO + rng.uniform(-0.5, 0.5))
    low_ids = set(rng.sample(range(n), max(0, min(n, n_low))))
    dent_ids = set(i for i in range(n) if rng.random() < DENT_RATIO)

    record = dict(camera=dict(eye=list(eye), target=list(target), dist=dist, height=height), drums=[])
    for i, path in enumerate(info["drums"]):
        if i >= n:
            _hide(stage, path)
            drum_dent.reset_drum(stage, path)
            continue
        prim = stage.GetPrimAtPath(path)
        UsdGeom.Imageable(prim).MakeVisible()
        pos = side * (offs[i] - shift) + fwd * rng.uniform(-DEPTH_JITTER, DEPTH_JITTER)
        pos = Gf.Vec3d(pos[0], pos[1], 0.0)
        prim.GetAttribute("xformOp:translate").Set(pos)
        # 라벨(드럼 +X)이 카메라 방향 ±60° 안에 오도록 회전
        to_cam = math.degrees(math.atan2(eye[1] - pos[1], eye[0] - pos[0]))
        rel = rng.uniform(-LABEL_FACING, LABEL_FACING)
        prim.GetAttribute("xformOp:orient").Set(_yaw_quat(to_cam + rel))
        label = "low" if i in low_ids else "intermediate"
        drum_dent.set_label(stage, path, label)
        if i in dent_ids:
            drum_dent.dent_drum(stage, path, seed=rng.randrange(10 ** 9))
            defect = "dented"
        else:
            drum_dent.reset_drum(stage, path)
            defect = "none"
        record["drums"].append(dict(path=path, label=label, defect=defect, label_angle_to_camera=round(rel, 1),
                                    pos=[round(pos[0], 3), round(pos[1], 3)]))

    # 방해 물체: 드럼 줄 뒤쪽에
    if rng.random() < OVERPACK_CHANCE:
        p = stage.GetPrimAtPath(info["overpack"])
        UsdGeom.Imageable(p).MakeVisible()
        back = fwd * rng.uniform(1.0, 1.8) + side * rng.uniform(-1.2, 1.2)
        p.GetAttribute("xformOp:translate").Set(Gf.Vec3d(back[0], back[1], 0.0))
    else:
        _hide(stage, info["overpack"])
    for b, t, r, s in info["boxes"]:
        if rng.random() < 0.5:
            UsdGeom.Imageable(b).MakeVisible()
            back = fwd * rng.uniform(1.0, 2.5) + side * rng.uniform(-2.0, 2.0)
            sz = Gf.Vec3f(rng.uniform(0.2, 0.8), rng.uniform(0.2, 0.8), rng.uniform(0.2, 1.0))
            t.Set(Gf.Vec3d(back[0], back[1], sz[2] / 2)); r.Set(rng.uniform(0, 360)); s.Set(sz)
            g = rng.uniform(0.2, 0.75)
            b.GetDisplayColorAttr().Set([Gf.Vec3f(g * rng.uniform(0.85, 1.1), g, g * rng.uniform(0.85, 1.15))])
        else:
            t.Set(Gf.Vec3d(*FAR)); UsdGeom.Imageable(b).MakeInvisible()

    # 바닥 색, 조명
    gv = rng.uniform(0.25, 0.7)
    info["ground_color"].Set(Gf.Vec3f(gv * rng.uniform(0.9, 1.1), gv, gv * rng.uniform(0.85, 1.1)))
    info["dome"].GetIntensityAttr().Set(rng.uniform(300, 1200))
    warm = rng.uniform(-0.1, 0.1)
    info["dome"].GetColorAttr().Set(Gf.Vec3f(1 + warm, 1, 1 - warm))
    info["sun"].GetIntensityAttr().Set(rng.uniform(1000, 4000))
    info["sun_rot"].Set(Gf.Vec3f(rng.uniform(10, 70), 0, rng.uniform(0, 360)))
    return record
