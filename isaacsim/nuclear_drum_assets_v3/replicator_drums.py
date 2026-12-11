"""
[1단계] Replicator로 YOLO 학습 이미지 만들기  — 200L 드럼, 중준위/저준위

실행 (Isaac Sim 설치 폴더에서):
    ./python.sh ~/Downloads/drum_assets/replicator_drums.py
옵션:
    --frames 900        만들 장수 (기본 900)
    --out ~/drum_rep    저장 폴더 (기본: 이 폴더 안 rep_output)
    --seed 0            같은 숫자면 같은 장면들
    --headless          화면 없이 실행 (더 빠름)

결과 (out 폴더):
    rgb_0000.png ...                         사진 (640x640)
    bounding_box_2d_tight_0000.npy ...       정답 박스 (Replicator 형식)
    bounding_box_2d_tight_labels_0000.json   박스 번호 → 클래스 이름
    meta/frame_0000.json ...                 장면 기록 (드럼 라벨, 찌그러짐, 라벨 각도, 카메라)
다음 단계: python3 convert_to_yolo.py --src <out 폴더>
"""
import argparse
import json
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ASSET = os.path.join(HERE, "assets_drums_packs.usd")

ap = argparse.ArgumentParser()
ap.add_argument("--frames", type=int, default=900)
ap.add_argument("--out", default=os.path.join(HERE, "rep_output"))
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--res", type=int, default=640)
ap.add_argument("--rt-subframes", type=int, default=4, help="장면 바뀐 뒤 렌더링을 안정시키는 횟수 (클수록 깨끗, 느림)")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()

try:
    from isaacsim import SimulationApp
except ImportError:
    from omni.isaac.kit import SimulationApp
app = SimulationApp({"headless": args.headless, "width": args.res, "height": args.res})

import omni.replicator.core as rep
import omni.usd

sys.path.insert(0, HERE)
import rep_scene

out_dir = os.path.abspath(os.path.expanduser(args.out))
os.makedirs(os.path.join(out_dir, "meta"), exist_ok=True)

ctx = omni.usd.get_context()
ctx.new_stage()
for _ in range(10):
    app.update()
stage = ctx.get_stage()
info = rep_scene.setup_stage(stage, ASSET)
for _ in range(30):                              # 에셋·텍스처 불러오는 시간
    app.update()

rp = rep.create.render_product(info["cam"].GetPath().pathString, (args.res, args.res))
rng = random.Random(args.seed)

# 워밍업 (첫 몇 장은 텍스처가 덜 올라올 수 있어서 저장하지 않음)
for _ in range(5):
    rep_scene.randomize_frame(stage, info, rng)
    rep.orchestrator.step(rt_subframes=args.rt_subframes)

writer = rep.WriterRegistry.get("BasicWriter")
writer.initialize(output_dir=out_dir, rgb=True, bounding_box_2d_tight=True)
writer.attach([rp])

t0 = time.time()
for i in range(args.frames):
    record = rep_scene.randomize_frame(stage, info, rng)
    rep.orchestrator.step(rt_subframes=args.rt_subframes)
    with open(os.path.join(out_dir, "meta", f"frame_{i:04d}.json"), "w", encoding="utf-8") as f:
        json.dump(record, f, ensure_ascii=False)
    if (i + 1) % 50 == 0:
        el = time.time() - t0
        print(f"[replicator] {i + 1}/{args.frames}장  ({el / (i + 1):.2f}초/장, 남은 시간 약 {el / (i + 1) * (args.frames - i - 1) / 60:.1f}분)", flush=True)

rep.orchestrator.wait_until_complete()
writer.detach()
print(f"[replicator] 완료: {out_dir}")
print(f"[replicator] 다음: python3 {os.path.join(HERE, 'convert_to_yolo.py')} --src {out_dir}")
app.close()
