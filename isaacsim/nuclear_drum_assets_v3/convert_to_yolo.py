"""
[2단계] Replicator 결과 → YOLO 데이터셋으로 변환  (일반 파이썬으로 실행, Isaac Sim 필요 없음)

    python3 convert_to_yolo.py --src rep_output --dst yolo_dataset
    (필요한 것: pip install numpy pillow)

결과:
    yolo_dataset/images/train, images/val   사진 (8:2로 나눔)
    yolo_dataset/labels/train, labels/val   정답 (클래스 cx cy w h, 0~1 비율)
    yolo_dataset/data.yaml                  클래스: 0 drum_intermediate, 1 drum_low
오버팩(overpack_320l)처럼 학습 클래스가 아닌 것은 정답에서 뺌.
"""
import argparse
import glob
import json
import os
import random
import shutil

import numpy as np
from PIL import Image

CLASSES = ["drum_intermediate", "drum_low"]
MIN_BOX_PX = 8          # 이보다 작은 박스는 버림 (사진 가장자리에 살짝 걸친 경우 등)


def label_map(path):
    """bounding_box_2d_tight_labels_XXXX.json → {semanticId: 클래스 이름}"""
    raw = json.load(open(path, encoding="utf-8"))
    out = {}
    for k, v in raw.items():
        if isinstance(v, dict):
            name = v.get("class", "")
        else:
            name = str(v)
        out[int(k)] = [n.strip() for n in name.split(",")]
    return out


def convert(src, dst, val_ratio=0.2, seed=0):
    rgbs = sorted(glob.glob(os.path.join(src, "rgb_*.png")))
    if not rgbs:
        raise SystemExit(f"사진이 없음: {src}/rgb_*.png")
    frames = [os.path.basename(p)[len("rgb_"):-len(".png")] for p in rgbs]
    rng = random.Random(seed)
    order = frames[:]
    rng.shuffle(order)
    n_val = int(len(order) * val_ratio)
    split_of = {f: ("val" if i < n_val else "train") for i, f in enumerate(order)}
    for s in ("train", "val"):
        os.makedirs(os.path.join(dst, "images", s), exist_ok=True)
        os.makedirs(os.path.join(dst, "labels", s), exist_ok=True)

    counts = {s: [0] * len(CLASSES) for s in ("train", "val")}
    skipped = 0
    for f, rgb in zip(frames, rgbs):
        s = split_of[f]
        W, H = Image.open(rgb).size
        lines = []
        npy = os.path.join(src, f"bounding_box_2d_tight_{f}.npy")
        lab = os.path.join(src, f"bounding_box_2d_tight_labels_{f}.json")
        if os.path.exists(npy) and os.path.exists(lab):
            boxes = np.load(npy, allow_pickle=True)
            names = label_map(lab)
            for b in boxes:
                cls = next((CLASSES.index(n) for n in names.get(int(b["semanticId"]), []) if n in CLASSES), None)
                if cls is None:
                    continue
                x0, y0 = max(0.0, float(b["x_min"])), max(0.0, float(b["y_min"]))
                x1, y1 = min(float(W), float(b["x_max"]) + 1), min(float(H), float(b["y_max"]) + 1)
                if x1 - x0 < MIN_BOX_PX or y1 - y0 < MIN_BOX_PX:
                    skipped += 1
                    continue
                lines.append(f"{cls} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} {(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}")
                counts[s][cls] += 1
        name = f"frame_{f}"
        shutil.copy(rgb, os.path.join(dst, "images", s, name + ".png"))
        with open(os.path.join(dst, "labels", s, name + ".txt"), "w") as fo:
            fo.write("\n".join(lines) + ("\n" if lines else ""))

    with open(os.path.join(dst, "data.yaml"), "w") as fo:
        fo.write(f"path: {os.path.abspath(dst)}\ntrain: images/train\nval: images/val\nnames:\n")
        for i, c in enumerate(CLASSES):
            fo.write(f"  {i}: {c}\n")
    for s in ("train", "val"):
        n_img = sum(1 for f in frames if split_of[f] == s)
        print(f"{s}: 사진 {n_img}장, 중준위 드럼 {counts[s][0]}개, 저준위 드럼 {counts[s][1]}개")
    print(f"너무 작아서 뺀 박스: {skipped}개 → {os.path.abspath(dst)}/data.yaml")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default="rep_output")
    ap.add_argument("--dst", default="yolo_dataset")
    ap.add_argument("--val", type=float, default=0.2)
    a = ap.parse_args()
    convert(os.path.expanduser(a.src), os.path.expanduser(a.dst), a.val)
