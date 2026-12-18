#!/usr/bin/env python3
"""재생 버튼으로 도는 반입 라인 USD 를 만들고, (선택) 그 USD 를 열어 재생해 확인합니다.

    ~/isaacsim/python.sh isaacsim/scene/conveyor_diverter/build_intake_line.py --repack --seal --forklift --decon   # 전체 라인
    ~/isaacsim/python.sh isaacsim/scene/conveyor_diverter/build_intake_line.py --play-sec 75    # 검사 구간만 만들고 75 초 재생해 확인

보통은 intake_line.sh 가 부릅니다: 전체 라인은 facility/facility_intake_line.usd, 기준용 영상을 모으는 검사 구간만의 라인은
--out-usd facility/facility_intake_line_calibration.usd (기능 인자 없이). 직접 만들었으면 intake_line.sh 는 --rebuild 로 한 번
돌립니다 (intake_line.sh 는 자기가 만든 인자만 기억합니다).

만드는 USD: scene/facility/facility_intake_line.usd (기본, Git 제외). 내보낸 시설 USD(facility.usd)를 sublayer 로 깔고
  - 검사 카메라 D455 두 대 (intake_inspection)
  - 반입 라인: 본선 · 분기 벨트와 레일 충돌체, 광전 센서 세 개, 스윙 암 (/World/Facility/Conveyors/IntakeLine)
  - 그 prim 에 재생 스크립트 intake_line_behavior.py (omni.kit.scripting)
를 얹습니다. Isaac Sim 에서 이 USD 를 열고 재생을 누르면 드럼이 하나씩 벨트에 올라옵니다.

--play-sec 을 주면 창 없이 같은 일을 합니다: USD 를 열고, 재생하고, 드럼이 판정대로 나가는지 확인한 뒤 멈춰서
드럼이 치워지는지, 다시 재생하면 같은 드럼이 나오는지 봅니다. 결과는 scene/artifacts/conveyor_diverter/ 에 저장합니다.
  intake_line.json           드럼별 결과와 확인 결과
  intake_line.gif            라인을 위에서 본 영상
  intake_line_frames.jpg     그 영상에서 고른 장면
  intake_line_cameras.jpg    드럼이 검사 지점을 지날 때 두 D455 에 찍힌 장면
"""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

BEHAVIOR = FEATURE_DIR / "intake_line_behavior.py"
SCRIPTS_ATTR = "omni:scripting:scripts"
PHYSICS_HZ = 60


def parse_args():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--facility-usd", type=Path, default=SCENE_DIR / "facility" / "facility.usd",
                    help="내보낸 시설 USD (sim_runner.py --export-usd)")
    ap.add_argument("--out-usd", type=Path, default=SCENE_DIR / "facility" / "facility_intake_line.usd",
                    help="만들 USD 경로")
    ap.add_argument("--play-sec", type=float, default=0.0, help="만든 뒤 이만큼(시뮬레이션 초) 재생해 확인합니다. 0 이면 만들기만")
    ap.add_argument("--out", type=Path, default=SCENE_DIR / "artifacts" / "conveyor_diverter", help="확인 결과 저장 폴더")
    ap.add_argument("--fps", type=int, default=5, help="확인 영상의 초당 장면 수 (0 이면 영상 없음)")
    ap.add_argument("--gui", action="store_true", help="확인할 때 창을 띄웁니다")
    ap.add_argument("--repack", action="store_true",
                    help="재포장 라인: 우회 터널의 굽이 · 핫셀 받침까지 물리 벨트를 깝니다 (config/repack.yaml)")
    ap.add_argument("--seal", action="store_true",
                    help="덮개 · 볼트 체결 (--repack 과 함께): 플랜지 오버팩 · 덮개 · ARM #3 P3020, GPU PhysX "
                         "(config/seal.yaml)")
    ap.add_argument("--forklift", action="store_true",
                    help="팔레트 교체: Forklift C 와 적재 자리 · ARM #1 보충 스택의 4 방향 팔레트 (config/forklift.yaml)")
    ap.add_argument("--patrol", action="store_true",
                    help="순찰 Nova Carter 를 대기 자리에 둡니다 (nova_carter/intake_patrol.py, 재생 중 INTAKE_PATROL 로 주행 방식)")
    ap.add_argument("--decon", action="store_true",
                    help="제염 루프 (--repack 과 함께): 제염 드럼을 세척대로 보내 씻고 선량을 다시 재서 본선 · 우회 터널로 "
                         "(config/decon.yaml)")
    ap.add_argument("--cutaway-roof", action="store_true", help="시설 천장 표시만 임시로 숨김 (충돌체와 원본 에셋은 유지)")
    return ap.parse_args()


def build(facility_usd: Path, out_usd: Path, repack: bool = False, seal: bool = False, forklift: bool = False,
          decon: bool = False, patrol: bool = False, cutaway_roof: bool = False) -> Path:
    """_build 를 부르고, 도중에 실패하면 반쯤 쓴 USD 를 지웁니다 (남겨 두면 소스보다 새것이라 다음 실행이 빈 USD 를 엽니다)."""
    try:
        return _build(facility_usd, out_usd, repack=repack, seal=seal, forklift=forklift, decon=decon, patrol=patrol, cutaway_roof=cutaway_roof)
    except BaseException:
        Path(out_usd).unlink(missing_ok=True)
        raise


def _build(facility_usd: Path, out_usd: Path, repack: bool = False, seal: bool = False, forklift: bool = False,
           decon: bool = False, patrol: bool = False, cutaway_roof: bool = False) -> Path:
    """시설 USD 위에 카메라 · 반입 라인 · 재생 스크립트를 얹은 USD 를 씁니다. 참조는 모두 상대 경로입니다.

    forklift 면 Forklift C 와 적재 자리 · ARM #1 보충 스택의 4 방향 팔레트를 더합니다 (forklift_cell_usd.py, ARM #1 이 있어야 함).
    patrol 이면 순찰 Nova Carter 를 대기 자리에 둡니다 (nova_carter/intake_patrol.py).

    repack 이면 첫 분기 벨트를 굽이 모듈 입구에서 자르고, 굽이 · 굽이 뒤 벨트 · 핫셀 받침(bypass_tunnel_usd.py)을 더합니다.
    seal 이면 (repack 과 함께) 오버팩을 플랜지 볼트 체결형으로 바꾸고 덮개 · 볼트 · ARM #3 을 더합니다 (lid_seal_usd.py).
    decon 이면 (repack 과 함께) 제염 분기 벨트를 부스 입구에서 자르고 제염 루프(decon_loop_usd.py)를 더합니다. 본선 끝 구간 벨트와
    터널 동쪽 벨트에서는 합류 모듈 자리의 벨트 충돌체 · 레일을 비웁니다.
    """
    from dataclasses import replace

    from pxr import Gf, Sdf, Usd, UsdGeom

    from conveyor_diverter import diverter as dv
    from conveyor_diverter.diverter_usd import attach_line, set_physics_rate
    from conveyor_diverter.palletizer_usd import attach_palletizer
    from intake_inspection import gate_camera as gc
    from intake_inspection.gate_camera_usd import attach_gate_camera, attach_gate_structure, attach_inspection_lights

    facility_usd, out_usd = Path(facility_usd).resolve(), Path(out_usd).resolve()
    if not facility_usd.is_file():
        raise FileNotFoundError(
            f"시설 USD 가 없습니다: {facility_usd}\n"
            "  ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --only scene --headless "
            "--duration-sec 1 --export-usd isaacsim/scene/facility/facility.usd 로 내보내세요."
        )
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    if out_usd.exists():
        out_usd.unlink()
    stage = Usd.Stage.CreateNew(str(out_usd))
    root = stage.GetRootLayer()
    root.subLayerPaths.append(os.path.relpath(facility_usd, out_usd.parent))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    # 재생 속도와 기본 prim 은 시설 USD 를 따릅니다 (루트 레이어의 값만 쓰이므로 옮겨 적습니다).
    facility_layer = Sdf.Layer.FindOrOpen(str(facility_usd))
    root.timeCodesPerSecond = facility_layer.timeCodesPerSecond if facility_layer.HasTimeCodesPerSecond() else 60.0
    root.framesPerSecond = facility_layer.framesPerSecond if facility_layer.HasFramesPerSecond() else root.timeCodesPerSecond
    root.startTimeCode = 0.0
    root.endTimeCode = 1_000_000.0                               # 타임라인이 끝까지 가서 되감기지 않게 넉넉히
    if facility_layer.defaultPrim:
        root.defaultPrim = facility_layer.defaultPrim
    if cutaway_roof:
        roof = stage.GetPrimAtPath("/World/Facility/Roof")
        if roof and roof.IsValid():
            UsdGeom.Imageable(roof).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
        lighting = stage.GetPrimAtPath("/World/Facility/Lighting")
        if lighting and lighting.IsValid():
            for p in Usd.PrimRange(lighting):
                if p.GetName() in ("Housing", "Diffuser"):
                    UsdGeom.Imageable(p).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    attach_gate_structure(stage)                                 # 스캐너 게이트를 옮겨 세움 (시설의 게이트는 이 USD 에서만 끔)
    attach_inspection_lights(stage)                              # 첫 검출부 검사 조명 (gate_camera.yaml 의 lighting)
    for camera in gc.load_specs().values():
        attach_gate_camera(stage, camera)
    specs = dv.load_specs()
    if seal:                                                     # 오버팩 치수 (overpack_cell · drum_locator)를 플랜지형으로
        from conveyor_diverter import overpack_kind

        overpack_kind.select(overpack_kind.FLANGE.name)
    if repack:                                                   # 분기 벨트는 굽이 모듈 입구에서 끝 (그 뒤는 굽이)
        specs = tuple(replace(s, branch_overrun=0.0) if s.route == dv.BYPASS else s for s in specs)
    tunnel = decon_spec = None
    if repack:
        from conveyor_diverter import bypass_tunnel as bt

        tunnel = bt.load_tunnel(next(s for s in specs if s.route == dv.BYPASS))
    if decon:                                                    # 제염 루프: 본선 · 터널의 합류 모듈 자리를 비움
        if tunnel is None:
            raise RuntimeError("--decon 은 --repack 과 함께 씁니다 (불합격 드럼이 우회 터널로 감)")
        from conveyor_diverter import decon_loop as dl

        decon_spec = dl.load_decon(specs, tunnel)
        specs, tunnel = dl.with_merges(specs, tunnel, decon_spec)
    spec = specs[0]
    line_path = attach_line(stage, specs)
    set_physics_rate(stage, PHYSICS_HZ)
    cell = attach_palletizer(stage)                              # 본선 끝 ARM #1 + 그리퍼, 팔레트 충돌체 (설정에서 끄면 생략)
    if forklift:                                                 # 팔레트 교체: Forklift C, 4 방향 팔레트 (팔레트 충돌체 대신)
        if cell is None:
            raise RuntimeError("--forklift 는 ARM #1 팔레타이저(config/diverter.yaml 의 palletizer.enabled)가 있어야 합니다")
        from conveyor_diverter.forklift_cell_usd import attach_forklift_cell

        print(f"[intake_line] 팔레트 교체: {attach_forklift_cell(stage, out_usd)}", flush=True)
    if patrol:                                                   # 순찰 Nova Carter (재생 중 INTAKE_PATROL: 내장 순찰 · ROS 2)
        isaacsim_dir = str(SCENE_DIR.parent)
        if isaacsim_dir not in sys.path:
            sys.path.append(isaacsim_dir)
        from nova_carter.intake_patrol import attach_patrol

        print(f"[intake_line] 순찰: {attach_patrol(stage, out_usd)}", flush=True)
    if forklift:                                                 # vehicle=forklift_b 일 때만 청정·격리 모형 팔레트 · 순찰 라벨 끔 (기본 forklift_c 는 그대로)
        from conveyor_diverter.forklift_cell_usd import hide_storage_mockups

        hidden_mockups = hide_storage_mockups(stage)
        if hidden_mockups:
            print(f"[intake_line] 저장 구역 모형 끔: {hidden_mockups}", flush=True)
    if repack:
        from conveyor_diverter.bypass_tunnel_usd import attach_tunnel

        attach_tunnel(stage, tunnel)
        from conveyor_diverter.overpack_cell import load_cell
        from conveyor_diverter.overpack_cell_usd import attach_overpack_cell

        overpack_cell = load_cell()
        if overpack_cell.enabled:                               # ARM #2 · 오버팩 팔레트 레인 (설정에서 끄면 생략)
            attach_overpack_cell(stage, overpack_cell)
        # ARM #2 위치 측정 커튼 (config/repack.yaml 의 locator): 받침의 드럼 · 적재 지점의 오버팩 중심을 잽니다
        from conveyor_diverter.drum_locator import load_locators
        from conveyor_diverter.drum_locator_usd import attach_curtains, locator_root

        stand_locator, overpack_locator = load_locators(tunnel, overpack_cell if overpack_cell.enabled else None)
        if stand_locator is not None:
            attach_curtains(stage, locator_root(tunnel.prim_path), stand_locator)
        if overpack_locator is not None:
            attach_curtains(stage, locator_root(overpack_cell.cell_path), overpack_locator)
    if decon_spec is not None:
        from conveyor_diverter.decon_loop_usd import attach_decon

        print(f"[intake_line] 제염 루프: {attach_decon(stage, decon_spec)}", flush=True)
    if seal:
        from conveyor_diverter import lid_seal
        from conveyor_diverter.lid_seal_usd import attach_seal

        if not repack or not overpack_cell.enabled:
            raise RuntimeError("--seal 은 --repack 과 ARM #2 오버팩 셀(config/repack.yaml 의 cell.enabled)이 있어야 합니다")
        info = attach_seal(stage, overpack_cell, lid_seal.load_seal())
        print(f"[intake_line] 덮개 · 볼트 체결: {info}", flush=True)
        # 재포장 공간 상단 RGB-D 카메라 (config/repack_camera.yaml): 받침의 드럼 · 적재 지점의 오버팩을 위에서 봅니다
        from conveyor_diverter import repack_camera
        from conveyor_diverter.repack_camera_usd import attach_cameras

        camera_cfg = repack_camera.load_config()
        if camera_cfg.enabled:
            print(f"[intake_line] 재포장 상단 카메라: {attach_cameras(stage, camera_cfg, tunnel, overpack_cell)}", flush=True)

    # 재생 스크립트: 스키마 모듈 없이 쓸 수 있게 API 이름과 속성을 직접 적습니다 (omni.kit.scripting 의 OmniScriptingAPI).
    line = stage.GetPrimAtPath(line_path)
    line.AddAppliedSchema("OmniScriptingAPI")
    line.CreateAttribute(SCRIPTS_ATTR, Sdf.ValueTypeNames.AssetArray).Set(
        Sdf.AssetPathArray([Sdf.AssetPath(os.path.relpath(BEHAVIOR, out_usd.parent))]))
    line.SetDocumentation("반입 라인: 재생을 누르면 드럼이 하나씩 올라옵니다. 드럼 구성은 "
                          "intake_inspection/config/drum_mix.yaml, 벨트 · 센서 · 암은 conveyor_diverter/config/diverter.yaml")

    # 라인을 보기 좋은 자리의 카메라 (뷰포트의 카메라 목록에서 고를 수 있습니다)
    UsdGeom.Scope.Define(stage, f"{line_path}/Views")
    for name, eye_st, eye_z, target_st, target_z in (
        ("Line", (0.60, -3.10), 4.2, (-0.90, 0.10), 0.80),         # 입구 ~ 게이트 ~ 분기점
        ("Junction", (0.75, -2.30), 3.6, (-0.15, 0.30), 0.75),     # 첫 분기점 (암과 센서)
        # 두 분기점. 북쪽 벽(안쪽 면이 본선에서 3.35 m, 높이 6.5 m)과 지붕 보(6.26 m) 안쪽에 둡니다
        ("Junctions", (1.10, -3.05), 5.6, (0.85, 0.40), 0.70),
    ):
        camera = UsdGeom.Camera.Define(stage, f"{line_path}/Views/{name}")
        camera.GetFocalLengthAttr().Set(16.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(20.955 * 10.0 / 16.0)
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))
        eye, target = spec.world_xy(*eye_st), spec.world_xy(*target_st)
        UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(eye[0], eye[1], eye_z), Gf.Vec3d(target[0], target[1], target_z), Gf.Vec3d(0, 0, 1)).GetInverse())
    if cell is not None:                                         # 팔레타이저 셀 (픽업 지점 · ARM #1 · 두 팔레트)
        camera = UsdGeom.Camera.Define(stage, f"{line_path}/Views/Palletizer")
        camera.GetFocalLengthAttr().Set(16.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(20.955 * 10.0 / 16.0)
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))
        bx, by, _ = cell["base_xyz"]
        UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(bx - 4.6, by - 4.4, 4.2), Gf.Vec3d(bx - 0.4, by - 0.7, 1.1), Gf.Vec3d(0, 0, 1)).GetInverse())
    if decon_spec is not None:
        # 본선 합류 자리를 내려다보는 카메라 (부스 안은 불투명한 상자라 보이지 않음)
        mx, my = decon_spec.module("MainMerge").center
        camera = UsdGeom.Camera.Define(stage, f"{line_path}/Views/DeconMerge")
        camera.GetFocalLengthAttr().Set(16.0)
        camera.GetHorizontalApertureAttr().Set(20.955)
        camera.GetVerticalApertureAttr().Set(20.955 * 10.0 / 16.0)
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))
        UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(mx - 1.8, my - 4.2, 3.6), Gf.Vec3d(mx, my - 1.2, 0.8), Gf.Vec3d(0, 0, 1)).GetInverse())
    if tunnel is not None:
        # 터널 안에서 굽이를 돌아보는 카메라 (터널은 지붕이 있어 위에서 보이지 않음)와 핫셀 안을 내려다보는 카메라
        ex, ey = tunnel.world_xy(1.8)
        cx, cy = tunnel.corner_xy
        sx, sy = tunnel.stand_xy
        for name, eye, target in (("TunnelCorner", (ex, ey, 1.55), (cx, cy, 0.80)),
                                  ("HotCell", (sx - 0.85, sy - 1.70, 3.00), (sx + 2.30, sy + 1.10, 0.85))):
            camera = UsdGeom.Camera.Define(stage, f"{line_path}/Views/{name}")
            camera.GetFocalLengthAttr().Set(16.0)
            camera.GetHorizontalApertureAttr().Set(20.955)
            camera.GetVerticalApertureAttr().Set(20.955 * 10.0 / 16.0)
            camera.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 200.0))
            UsdGeom.Xformable(camera).AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
                Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())
    root.Save()
    return out_usd


def check(app, usd: Path, args) -> dict:
    """USD 를 열고 재생해 봅니다 (창에서 여는 것과 같은 경로: omni.kit.scripting 이 재생 스크립트를 부릅니다)."""
    import carb.settings
    import numpy as np
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import is_stage_loading
    from PIL import Image, ImageDraw

    from conveyor_diverter import diverter as dv
    from conveyor_diverter import line_runtime
    from intake_inspection import drum_mix, gate_camera as gc

    carb.settings.get_settings().set("/app/scripting/ignoreWarningDialog", True)     # 스크립트 실행 확인 창을 건너뜀
    enable_extension("isaacsim.sensors.physx")
    enable_extension("omni.kit.scripting")
    for _ in range(5):
        app.update()
    context = omni.usd.get_context()
    if not context.open_stage(str(usd)):
        raise RuntimeError(f"스테이지를 열지 못했습니다: {usd}")
    for _ in range(20):
        app.update()
    while is_stage_loading():
        app.update()
    stage = context.get_stage()
    specs, mix, cameras = dv.load_specs(), drum_mix.load_mix(), gc.load_specs()
    spec = specs[0]
    timeline = omni.timeline.get_timeline_interface()
    drums_root = f"{spec.prim_path}/Drums"
    checks, files = {}, []

    import omni.replicator.core as rep

    def product(path, resolution):
        annotator = rep.AnnotatorRegistry.get_annotator("rgb")
        annotator.attach([rep.create.render_product(path, resolution)])
        return annotator

    def grab(annotator):
        data = np.asarray(annotator.get_data())
        return data[:, :, :3].astype(np.uint8).copy() if data.ndim == 3 and data.size else None

    overview = product(f"{spec.prim_path}/Views/Junctions", (800, 500)) if args.fps > 0 else None
    d455 = {name: product(c.color_camera_path, (640, round(640 * c.resolution[1] / c.resolution[0]))) for name, c in cameras.items()} if args.fps > 0 else {}

    # ---- 재생 전: 드럼이 없어야 함 ---------------------------------------------------------------
    checks["no_drums_before_play"] = not stage.GetPrimAtPath(drums_root)
    checks["script_attached"] = bool(stage.GetPrimAtPath(spec.prim_path).GetAttribute(SCRIPTS_ATTR).Get())

    # ---- 재생 --------------------------------------------------------------------------------
    timeline.play()
    runtime = None
    for _ in range(600):
        app.update()
        if line_runtime.ACTIVE:
            runtime = line_runtime.ACTIVE[-1]
            break
    if runtime is None:
        raise RuntimeError("재생했는데 반입 라인 스크립트가 시작되지 않았습니다 (omni.kit.scripting 이 스크립트를 부르지 않음)")
    frames, shots, next_frame, frame_step = [], {}, 0.0, (1.0 / args.fps if args.fps > 0 else 0.0)
    stained_seen = False
    while runtime.time < args.play_sec:
        app.update()
        for drum in runtime.active:                              # 오염 드럼의 몸체 재질에 얼룩 그림이 붙었는지
            if drum["info"].contaminated and not stained_seen:
                texture = stage.GetPrimAtPath(f"{drum['path']}/Looks/Body/AlbedoTex").GetAttribute("inputs:file").Get()
                stained_seen = texture is not None and "stain" in str(texture.path)
        if overview is not None and runtime.time >= next_frame:
            next_frame += frame_step
            image = grab(overview)
            if image is not None:
                frames.append((round(runtime.time, 2), image))
        # 드럼이 각 카메라의 검사 지점을 지날 때 그 카메라 장면을 한 장씩 남깁니다.
        for name, annotator in d455.items():
            target = cameras[name].inspection_xy
            for drum in runtime.active:
                key = (name, drum["index"])
                if key not in shots and drum["xy"] is not None and abs(drum["xy"][0] - target[0]) < 0.03 and len(shots) < 24:
                    image = grab(annotator)
                    if image is not None:
                        shots[key] = (drum["info"], image)
    summary = runtime.summary()
    first_play = [dict(index=d["index"], label=d["info"].label, damage=d["info"].damage) for d in runtime.active]
    first_drum_usd = None
    drum1 = stage.GetPrimAtPath(f"{drums_root}/Drum_{summary['spawned']:04d}")
    if drum1:
        first_drum_usd = dict(serial=drum1.GetAttribute("drum:serial").Get(), grade=drum1.GetAttribute("drum:grade").Get(),
                              label=drum1.GetVariantSets().GetVariantSet("label").GetVariantSelection(),
                              damage=drum1.GetAttribute("drum:damage_kind").Get() if drum1.HasAttribute("drum:damage_kind") else None)

    # ---- 멈춤: 드럼이 치워지고 암이 닫혀야 함 -----------------------------------------------------
    timeline.stop()
    for _ in range(10):
        app.update()
    checks["drums_removed_on_stop"] = not stage.GetPrimAtPath(drums_root) and not line_runtime.ACTIVE
    checks["arm_closed_on_stop"] = all(
        abs(float(stage.GetPrimAtPath(f"{j.prim_path}/Arm").GetAttribute("xformOp:rotateZ").Get()) - j.arm_yaw_deg(0.0)) < 1e-6
        for j in specs)

    # ---- 다시 재생: 같은 시드라 같은 드럼이 처음부터 나와야 함 ------------------------------------------
    timeline.play()
    again = None
    for _ in range(600):
        app.update()
        if line_runtime.ACTIVE:
            again = line_runtime.ACTIVE[-1]
            break
    replay = []
    if again is not None:
        while again.time < mix.first_delay_sec + mix.interval_sec + 1.0:
            app.update()
        replay = [d["info"] for d in again.active] + []
        replay_usd = [stage.GetPrimAtPath(d["path"]).IsValid() for d in again.active]
        checks["replay_same_drums"] = replay == [mix.drum(i) for i in range(1, len(replay) + 1)] and len(replay) >= 2 and all(replay_usd)
    else:
        checks["replay_same_drums"] = False
    timeline.stop()
    for _ in range(10):
        app.update()
    checks["drums_removed_on_second_stop"] = not stage.GetPrimAtPath(drums_root)

    # ---- 판정 --------------------------------------------------------------------------------
    drums = summary["drums"]
    # 투입 간격은 본선 벨트가 돈 시간(feed_time_s)으로 셉니다: 끝 구간 정지로 본선이 선 동안에는 투입도 미뤄짐
    expected_spawned = min(int((summary["feed_time_s"] - mix.first_delay_sec) // mix.interval_sec) + 1, mix.count or 10 ** 9)
    checks["spawned_on_schedule"] = summary["spawned"] == expected_spawned and summary["held_spawns"] == 0
    checks["every_finished_drum_went_the_decided_way"] = bool(drums) and not summary["wrong"] and not summary["lost"]
    checks["drums_match_the_seeded_mix"] = all(
        (d["label"], d["damage"], d["dose_measured_msvh"]) ==
        (mix.drum(d["index"]).label, mix.drum(d["index"]).damage, mix.drum(d["index"]).dose_measured_msvh) for d in drums)
    def expected(d):
        if d["damage"] is not None:
            return dv.BYPASS
        if d["contaminated"]:
            return dv.DECON
        return dv.BYPASS if d["dose_measured_msvh"] > mix.dose_limit_msvh else dv.STRAIGHT

    checks["drums_match_the_seeded_mix"] = checks["drums_match_the_seeded_mix"] and all(
        d["contaminated"] == mix.drum(d["index"]).contaminated for d in drums)
    checks["decision_follows_damage_contamination_and_dose"] = all(d["route"] == expected(d) for d in drums)
    checks["all_routes_seen"] = summary["diverted"] > 0 and summary["straight"] > 0 and (
        summary["decon"] > 0 or len(specs) < 2 or not any(mix.drum(i).contaminated and not mix.drum(i).damaged
                                                          for i in range(1, summary["spawned"] + 1)))
    passes = summary["beam_passes"]
    first, last = passes[specs[0].name], passes[specs[-1].name]
    checks["beam_counts_consistent"] = (
        summary["measured"] - 1 <= first["entry"] <= summary["measured"]
        and first["branch_exit"] >= summary["diverted"] and last["main_exit"] >= summary["straight"]
        and first["main_exit"] + first["branch_exit"] <= first["entry"]
        and (len(specs) < 2 or (last["branch_exit"] >= summary["decon"] and first["main_exit"] - 1 <= last["entry"] <= first["main_exit"])))
    checks["stained_drum_seen_in_usd"] = stained_seen or not any(d["contaminated"] for d in drums)
    checks["no_spacing_violation"] = summary["spacing_violations"] == 0
    checks["drums_stay_upright_on_the_belt"] = summary["max_tilt_deg"] < 3.0 and summary["max_height_error_m"] < 0.01
    checks["belt_speed_constant"] = summary["max_speed_error_mps"] < 0.05
    end = summary["end_stop"]
    if end["enabled"]:
        straight = [d for d in drums if d["exit"] == dv.STRAIGHT]
        wait = specs[0].end_stop.takeaway_after
        # 본선으로 간 드럼은 모두 픽업 지점에 멈췄다가(오차 3 cm 안) 정한 시간 뒤에 치워졌고, 그때마다 끝 구간 벨트가 섰다 돌았는지
        checks["straight_drums_stop_at_the_pickup_point"] = bool(straight) and all(
            d.get("stopped_at") is not None and d["pickup_error_m"] < 0.03 for d in straight)
        arm = summary.get("palletizer") or {}
        if arm.get("enabled"):                                 # 로봇이 집어 감: 집은 드럼이 모두 팔레트 제자리에 놓였는지
            checks["arm_is_ready"] = bool(arm["ready"]) and not arm["failed"]
            checks["arm_grasps_every_drum"] = arm["picked"] > 0 and arm["grasp_failures"] == 0
            checks["arm_places_every_drum_on_its_slot"] = arm["placed"] == arm["picked"] and arm["dropped"] == 0
        else:
            checks["stopped_drums_wait_for_the_takeaway"] = all(
                wait - 0.05 <= d.get("waited_s", -1.0) <= wait + 0.5 for d in straight) if wait > 0.0 else True
        checks["outfeed_belt_stops_once_per_drum"] = len(straight) <= end["stops"] <= len(straight) + 1
    checks["no_runtime_errors"] = not summary["errors"]
    result = dict(result="PASS" if all(checks.values()) else "FAIL", usd=os.path.relpath(usd, SCENE_DIR),
                  play_sec=args.play_sec, checks=checks, belt_speed_mps=spec.belt_speed,
                  expected_share=mix.expected_share(), on_belt_at_end=first_play, last_spawned_drum_usd=first_drum_usd,
                  replay_first_drums=[d.describe() for d in replay], **summary)

    # ---- 그림 --------------------------------------------------------------------------------
    args.out.mkdir(parents=True, exist_ok=True)

    def labelled(image, text):
        picture = Image.fromarray(image)
        draw = ImageDraw.Draw(picture)
        draw.rectangle([0, 0, picture.width, 20], fill=(0, 0, 0))
        draw.text((6, 4), text, fill=(255, 255, 255))
        return picture

    if frames:
        pictures = [labelled(image, f"t = {t:5.1f} s") for t, image in frames]
        small = [p.resize((400, 250)).quantize(64) for p in pictures]
        small[0].save(args.out / "intake_line.gif", save_all=True, append_images=small[1:], duration=int(1000 / args.fps), loop=0)
        files.append("intake_line.gif")
        picks = [pictures[i] for i in np.linspace(0, len(pictures) - 1, 12).round().astype(int)]
        sheet = Image.new("RGB", (4 * 480, 3 * 300), (20, 20, 20))
        for k, picture in enumerate(picks):
            sheet.paste(picture.resize((480, 300)), ((k % 4) * 480, (k // 4) * 300))
        sheet.save(args.out / "intake_line_frames.jpg", quality=88)
        files.append("intake_line_frames.jpg")
    if shots:
        by_drum = {}
        for (name, index), (info, image) in shots.items():
            by_drum.setdefault(index, {})[name] = (info, image)
        rows = [index for index in sorted(by_drum) if len(by_drum[index]) == len(d455)][:6]
        if rows:
            sheet = Image.new("RGB", (len(d455) * 640, len(rows) * 400), (20, 20, 20))
            for r, index in enumerate(rows):
                for c, name in enumerate(d455):
                    info, image = by_drum[index][name]
                    # 그림 속 글자는 기본 글꼴로 쓰므로 영문으로 적습니다.
                    text = (f"{name} D455  #{info.index} {info.label} {info.mass_kg:.0f} kg  damage={info.damage or 'none'}  "
                            f"dose={info.dose_measured_msvh:.2f} mSv/h")
                    sheet.paste(labelled(image, text), (c * 640, r * 400))
            sheet.save(args.out / "intake_line_cameras.jpg", quality=88)
            files.append("intake_line_cameras.jpg")
    result["files"] = files + ["intake_line.json"]
    (args.out / "intake_line.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    return result


def main():
    args = parse_args()
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": not args.gui, "renderer": "RayTracedLighting"})
    code = 0
    try:
        usd = build(args.facility_usd, args.out_usd, repack=args.repack, seal=args.seal, forklift=args.forklift, decon=args.decon,
                    patrol=args.patrol, cutaway_roof=args.cutaway_roof)
        print(f"[intake_line] USD: {usd}", flush=True)
        if args.play_sec > 0.0:
            result = check(app, usd, args)
            brief = {k: v for k, v in result.items() if k not in ("drums",)}
            print("INTAKE_LINE_RESULT " + json.dumps(brief, ensure_ascii=False), flush=True)
            for drum in result["drums"]:
                print("INTAKE_LINE_DRUM " + json.dumps(drum, ensure_ascii=False), flush=True)
            code = 0 if result["result"] == "PASS" else 2
    except Exception:
        import traceback

        traceback.print_exc()
        code = 1
    finally:
        # 닫는 중에 멈추는 경우가 있어 바로 끝냅니다 (결과는 이미 다 썼습니다).
        sys.stdout.flush()
        os._exit(code)


if __name__ == "__main__":
    main()
