"""
드럼 씬 실행기 — 팀 통합용

[실행] Isaac Sim 설치 폴더에서:
    ./python.sh ~/Downloads/drum_assets/run_drum_scene.py
  옵션 예시:
    --count 12 --defect-ratio 0.25 --seed 3        드럼 개수, 불량 비율, 무작위 번호
    --scene /경로/team_scene.usd                    팀원의 씬을 열고 거기에 드럼 추가
    --save /경로/drum_scene.usd                     결과 씬을 파일로 저장 (화면으로 여는 팀원용)
    --headless                                      화면 없이 실행 (저장만 하고 끝낼 때)
    --origin 1.0 -2.0 0.0                           첫 드럼 위치 (m)

[다른 코드에서 쓰기] 팀 메인 코드에 아래만 넣으면 됨 (Isaac Sim이 켜진 뒤):
    from drum_dent import spawn_drums
    truth = spawn_drums(stage, "/경로/assets_drums_packs.usd", count=10, defect_ratio=0.3, seed=0)
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ASSET = os.path.join(HERE, "assets_drums_packs.usd")


def parse_args():
    p = argparse.ArgumentParser(description="방사성폐기물 드럼 씬 만들기")
    p.add_argument("--count", type=int, default=10, help="드럼 개수")
    p.add_argument("--defect-ratio", type=float, default=0.3, help="찌그러진 드럼 비율 (0~1)")
    p.add_argument("--low-ratio", type=float, default=0.5, help="저준위 라벨 비율 (0~1)")
    p.add_argument("--cols", type=int, default=5, help="한 줄에 놓을 드럼 수")
    p.add_argument("--spacing", type=float, default=0.9, help="드럼 간격 (m)")
    p.add_argument("--origin", type=float, nargs=3, default=[0.0, 0.0, 0.0], help="첫 드럼 위치 x y z (m)")
    p.add_argument("--seed", type=int, default=0, help="같은 숫자면 같은 배치·같은 불량")
    p.add_argument("--serial-start", type=int, default=2026000001, help="첫 드럼 일련번호 (숫자 10자리, 드럼마다 1씩 증가)")
    p.add_argument("--overpacks", type=int, default=1, help="320L 오버팩 개수 (0이면 안 놓음)")
    p.add_argument("--overpack-lid", default="side", choices=["none", "side", "on"],
                   help="오버팩 덮개: none(없음) / side(옆 바닥에 뒤집어 둠) / on(닫힘)")
    p.add_argument("--scene", default=None, help="열어서 드럼을 추가할 씬 파일 (없으면 새 씬)")
    p.add_argument("--save", default=None, help="결과 씬을 저장할 경로 (.usd)")
    p.add_argument("--headless", action="store_true", help="화면 없이 실행")
    return p.parse_args()


def setup_new_stage(stage):
    """새 씬일 때만: 바닥, 중력, 조명 추가 (순수 USD라 Isaac Sim 버전과 상관없이 동작)"""
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)

    ground = UsdGeom.Cube.Define(stage, "/World/Ground")
    ground.CreateSizeAttr(1.0)
    ground.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05))
    ground.AddScaleOp().Set(Gf.Vec3f(30, 30, 0.1))
    ground.CreateDisplayColorAttr([Gf.Vec3f(0.45, 0.45, 0.45)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())

    dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome.CreateIntensityAttr(800)
    sun = UsdLux.DistantLight.Define(stage, "/World/SunLight")
    sun.CreateIntensityAttr(2500)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(40, 0, 35))      # 비스듬한 조명 → 찌그러짐 그림자가 잘 보임


def build(stage, args, new_stage):
    """씬에 드럼 배치 + 정답 저장. Isaac Sim 없이도 테스트 가능하게 분리해 둠"""
    sys.path.insert(0, HERE)
    import drum_dent
    if new_stage:
        setup_new_stage(stage)
    truth = drum_dent.spawn_drums(
        stage, ASSET, parent="/World/Drums", count=args.count,
        defect_ratio=args.defect_ratio, low_ratio=args.low_ratio,
        cols=args.cols, spacing=args.spacing, origin=tuple(args.origin), seed=args.seed,
        serial_start=getattr(args, "serial_start", 2026000001))
    if getattr(args, "overpacks", 0) > 0:
        ox = args.origin[0] - 1.3                       # 드럼 줄의 왼쪽(-X)에 한 줄로
        drum_dent.spawn_overpacks(stage, ASSET, count=args.overpacks, lid=getattr(args, "overpack_lid", "side"),
                                  origin=(ox, args.origin[1], args.origin[2]))
        print(f"[drum_scene] 320L 오버팩 {args.overpacks}개 배치 (덮개: {getattr(args, 'overpack_lid', 'side')})")
    artifacts_dir = os.path.normpath(os.path.join(HERE, "..", "..", "artifacts"))
    os.makedirs(artifacts_dir, exist_ok=True)
    csv_path = os.path.join(artifacts_dir, "ground_truth.csv")
    drum_dent.save_truth_csv(truth, csv_path)
    n_bad = sum(t["defect"] == "dented" for t in truth)
    print(f"[drum_scene] 드럼 {len(truth)}개 배치 (정상 {len(truth) - n_bad} / 찌그러짐 {n_bad}) → 정답: {csv_path}")
    return truth


def export_portable(stage, out):
    """씬 저장. 에셋 경로를 '상대 경로'로 바꿔서 다른 컴퓨터에서도 열리게 함
    (저장한 씬과 drum_assets 폴더의 위치 관계만 유지하면 됨)"""
    from pxr import Sdf, UsdUtils
    src = stage.GetRootLayer()
    src_dir = os.path.dirname(src.realPath) if src.realPath else None
    out = os.path.abspath(out)
    out_dir = os.path.dirname(out)
    src.Export(out)
    layer = Sdf.Layer.FindOrOpen(out)

    def fix(path):
        if not path or "://" in path:
            return path
        if os.path.isabs(path):
            ab = path
        elif src_dir and path.startswith("."):
            ab = os.path.normpath(os.path.join(src_dir, path))
        else:
            return path
        rel = os.path.relpath(ab, out_dir)
        return rel if rel.startswith(".") else "./" + rel

    UsdUtils.ModifyAssetPaths(layer, fix)
    layer.Save()
    return out


def main():
    args = parse_args()
    if not os.path.exists(ASSET):
        sys.exit(f"에셋이 없음: {ASSET}")

    # Isaac Sim 켜기 (버전에 따라 위치가 달라서 둘 다 시도)
    try:
        from isaacsim import SimulationApp
    except ImportError:
        from omni.isaac.kit import SimulationApp
    app = SimulationApp({"headless": args.headless})

    import omni.timeline
    import omni.usd

    ctx = omni.usd.get_context()
    if args.scene:
        if not ctx.open_stage(os.path.abspath(args.scene)):
            app.close()
            sys.exit(f"씬을 열 수 없음: {args.scene}")
        new_stage = False
    else:
        ctx.new_stage()
        new_stage = True
    for _ in range(10):                       # 씬이 완전히 열릴 때까지 잠깐 기다림
        app.update()
    stage = ctx.get_stage()

    build(stage, args, new_stage)
    for _ in range(10):
        app.update()

    if args.save:
        out = export_portable(stage, args.save)
        print(f"[drum_scene] 씬 저장: {out}")

    if args.headless:
        app.close()
        return

    print("[drum_scene] 창을 닫으면 종료됩니다. 물리 시뮬레이션은 ▶ Play 버튼으로 시작하세요.")
    while app.is_running():
        app.update()
    app.close()


if __name__ == "__main__":
    main()
