"""
라벨 판독 시험용 사진 찍기 (Isaac Sim)

드럼을 한 줄로 놓고, 각 드럼 라벨을 여러 거리·각도에서 찍어 PNG로 저장합니다.
같은 폴더에 ground_truth.csv(= 시험용 DB)와 shots.csv(사진마다 어떤 드럼을 어떻게 찍었는지)도 저장합니다.

[실행] Isaac Sim 설치 폴더에서:
    ./python.sh ~/nuclear_drum_assets_v3/code/isaac_capture_labels.py --out ~/label_shots
  옵션:
    --count 4            드럼 개수 (기본 4)
    --dists 0.8 1.2 1.6 2.2   카메라 거리 (m)
    --angles 0 30 50     라벨을 비스듬히 보는 각도 (°)
    --res 1280 720       사진 크기
    --headless           화면 없이 찍기

[찍은 뒤] 일반 터미널에서:
    python3 check_label_shots.py ~/label_shots
"""
import argparse
import csv
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def find_asset(given):
    cands = [given] if given else [os.path.join(HERE, "assets_drums_packs.usd"),
                                   os.path.join(HERE, "..", "usd", "assets_drums_packs.usd")]
    for p in cands:
        if p and os.path.exists(os.path.expanduser(p)):
            return os.path.abspath(os.path.expanduser(p))
    sys.exit("에셋(assets_drums_packs.usd)을 못 찾음. --asset 으로 경로를 지정하세요.\n찾아본 곳: " + ", ".join(cands))


def parse_args():
    p = argparse.ArgumentParser(description="라벨 판독 시험용 사진 찍기")
    p.add_argument("--out", default="~/label_shots", help="사진 저장 폴더")
    p.add_argument("--asset", default=None, help="assets_drums_packs.usd 경로 (보통 자동으로 찾음)")
    p.add_argument("--count", type=int, default=4, help="드럼 개수")
    p.add_argument("--low-ratio", type=float, default=0.5, help="저준위 비율")
    p.add_argument("--defect-ratio", type=float, default=0.0, help="찌그러진 드럼 비율 (라벨 시험이라 기본 0)")
    p.add_argument("--serial-start", type=int, default=2026000001, help="첫 드럼 일련번호")
    p.add_argument("--spacing", type=float, default=1.3, help="드럼 간격 (m)")
    p.add_argument("--dists", type=float, nargs="+", default=[0.8, 1.2, 1.6, 2.2], help="카메라~라벨 거리 (m)")
    p.add_argument("--angles", type=float, nargs="+", default=[0, 30, 50], help="라벨을 비스듬히 보는 각도 (°)")
    p.add_argument("--cam-down", type=float, default=10.0, help="카메라가 내려다보는 각도 (°)")
    p.add_argument("--res", type=int, nargs=2, default=[1280, 720], help="사진 가로 세로 (px)")
    p.add_argument("--focal", type=float, default=24.0, help="렌즈 초점거리 (mm)")
    p.add_argument("--rt-subframes", type=int, default=8, help="한 장 찍을 때 렌더링 안정 횟수 (클수록 깨끗, 느림)")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--headless", action="store_true", help="화면 없이 실행")
    return p.parse_args()


def shot_plan(truth, args):
    """사진 목록: (파일 이름, 드럼 정보, 거리, 각도, 카메라 위치, 바라볼 점)"""
    LABEL_X = 0.2835            # 라벨은 드럼 +X 쪽 표면 (드럼은 돌리지 않고 놓음)
    LABEL_Z = 0.44              # 라벨 가운데 높이
    plan = []
    for k, t in enumerate(truth):
        target = (t["x"] + LABEL_X, t["y"], LABEL_Z)
        for d in args.dists:
            for j, a in enumerate(args.angles):
                sign = 1 if (k + j) % 2 == 0 else -1          # 왼쪽/오른쪽 번갈아
                az = math.radians(sign * a)
                el = math.radians(args.cam_down)
                eye = (target[0] + d * math.cos(el) * math.cos(az),
                       target[1] + d * math.cos(el) * math.sin(az),
                       target[2] + d * math.sin(el))
                name = f"shot_{k + 1:02d}_{d:.1f}m_{sign * a:+.0f}deg.png"
                plan.append(dict(file=name, drum=t["path"], serial=t["serial"], label=t["label"],
                                 dist_m=d, angle_deg=sign * a, eye=eye, target=target))
    # 마지막에 전체를 멀리서 한 장 (여러 드럼 동시에 찾기 시험)
    xs = [t["x"] for t in truth]
    ys = [t["y"] for t in truth]
    cx, cy = sum(xs) / len(xs), sum(ys) / len(ys)
    far = max(3.0, (max(ys) - min(ys)) * 1.4)
    plan.append(dict(file="shot_all_far.png", drum="", serial="", label="", dist_m=far, angle_deg=0,
                     eye=(cx + far, cy, 1.0), target=(cx, cy, 0.45)))
    return plan


def main():
    args = parse_args()
    asset = find_asset(args.asset)
    out_dir = os.path.abspath(os.path.expanduser(args.out))
    os.makedirs(out_dir, exist_ok=True)
    W, H = args.res

    try:
        from isaacsim import SimulationApp
    except ImportError:
        from omni.isaac.kit import SimulationApp
    app = SimulationApp({"headless": args.headless, "width": W, "height": H})

    import numpy as np
    import omni.replicator.core as rep
    import omni.usd
    from PIL import Image
    from pxr import Gf, UsdGeom

    sys.path.insert(0, HERE)
    import drum_dent
    from run_drum_scene import setup_new_stage

    ctx = omni.usd.get_context()
    ctx.new_stage()
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()
    setup_new_stage(stage)

    # 드럼을 y 방향 한 줄로 (라벨이 모두 +X 를 보게) → 카메라는 +X 쪽에서 찍음, 앞을 가리는 드럼 없음
    truth = drum_dent.spawn_drums(stage, asset, parent="/World/Drums", count=args.count,
                                  defect_ratio=args.defect_ratio, low_ratio=args.low_ratio,
                                  cols=args.count, spacing=args.spacing, origin=(0.0, 0.0, 0.0),
                                  seed=args.seed, serial_start=args.serial_start)
    drum_dent.save_truth_csv(truth, os.path.join(out_dir, "ground_truth.csv"))

    cam = UsdGeom.Camera.Define(stage, "/World/LabelCamera")
    cam.CreateFocalLengthAttr(args.focal)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateVerticalApertureAttr(20.955 * H / W)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100.0))
    cam_op = cam.AddTransformOp()

    for _ in range(60):                           # 에셋·라벨 그림 불러오는 시간
        app.update()

    rp = rep.create.render_product(cam.GetPath().pathString, (W, H))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([rp])

    plan = shot_plan(truth, args)
    # 워밍업 (첫 몇 장은 텍스처가 덜 올라올 수 있음)
    cam_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*plan[0]["eye"]), Gf.Vec3d(*plan[0]["target"]), Gf.Vec3d(0, 0, 1)).GetInverse())
    for _ in range(5):
        rep.orchestrator.step(rt_subframes=args.rt_subframes)

    for i, s in enumerate(plan):
        cam_op.Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*s["eye"]), Gf.Vec3d(*s["target"]), Gf.Vec3d(0, 0, 1)).GetInverse())
        rep.orchestrator.step(rt_subframes=args.rt_subframes)
        img = np.asarray(rgb.get_data())
        if img.size == 0:
            print(f"⚠ {s['file']}: 빈 그림 (한 번 더 시도)")
            rep.orchestrator.step(rt_subframes=args.rt_subframes)
            img = np.asarray(rgb.get_data())
        Image.fromarray(img[..., :3].astype(np.uint8)).save(os.path.join(out_dir, s["file"]))
        print(f"[capture] {i + 1}/{len(plan)} {s['file']}", flush=True)

    with open(os.path.join(out_dir, "shots.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["file", "drum", "serial", "label", "dist_m", "angle_deg"])
        w.writeheader()
        for s in plan:
            w.writerow({k: s[k] for k in w.fieldnames})

    rep.orchestrator.wait_until_complete()
    print(f"[capture] 완료: {out_dir}  (사진 {len(plan)}장 + ground_truth.csv + shots.csv)")
    print(f"[capture] 다음 (일반 터미널): python3 check_label_shots.py {out_dir}")
    app.close()


if __name__ == "__main__":
    main()
