"""Download the weights into models/weights and smoke-test the three detectors on the intact drum render.

    isaacsim/scene/intake_inspection/models.sh -m intake_inspection.models.load [--dinov3] [--out DIR]

Reference: the intact front render. "Normal" test: the same render, slightly shifted and darkened. "Defect" test: that
image with a crack drawn on it (and, for CFM, a 30 mm dent in a synthetic cylinder point map). This only shows that
each model loads, runs and reacts to a defect; it says nothing about detection performance on real damage.
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import torch

from . import CFM, AnomalyDINO, Backbone, SubspaceAD

SCENE = Path(__file__).resolve().parents[2]                    # isaacsim/scene
RENDER = SCENE / "assets/drum_200l/drum_200l_front.png"
CRACK = np.array([[520, 250], [545, 285], [538, 320], [575, 350], [600, 395], [592, 430]], np.int32)
DENT = (450, 880, 70)           # centre x, y and radius in pixels of the synthetic dent


def test_images():
    reference = cv2.cvtColor(cv2.imread(str(RENDER)), cv2.COLOR_BGR2RGB)
    shift = np.float32([[1, 0, 6], [0, 1, -4]])
    normal = cv2.warpAffine(reference, shift, reference.shape[1::-1], borderMode=cv2.BORDER_REPLICATE)
    normal = np.clip(normal.astype(np.float32) * 0.93, 0, 255).astype(np.uint8)
    defect = normal.copy()
    cv2.polylines(defect, [CRACK], False, (25, 20, 15), 4, cv2.LINE_AA)
    return reference, normal, defect


def cylinder(dent=0.0):
    """Point map (metres) of a 0.567 m drum seen from 1.5 m, aligned with the render; zeros outside the drum."""
    ys, xs = np.mgrid[0:1200, 0:1200].astype(np.float32)
    u = (xs - 600) / 312
    inside = (np.abs(u) < 0.98) & (ys > 130) & (ys < 1085)
    depth = 1.5 - 0.2835 * np.sqrt(np.clip(1 - u ** 2, 0, 1))
    depth += dent * np.exp(-((xs - DENT[0]) ** 2 + (ys - DENT[1]) ** 2) / (2 * (DENT[2] / 2) ** 2))
    xyz = np.stack([0.2835 * u, (ys - 607) / 955 * 0.88, depth], -1)
    return np.where(inside[..., None], xyz, 0).astype(np.float32)


def peak_distance(amap, target):
    y, x = np.unravel_index(int(np.argmax(amap)), amap.shape)
    return float(np.min(np.hypot(target[:, 0] - x, target[:, 1] - y)))


def report(name, normal, defect, target, seconds, out, image):
    ok = defect.score > normal.score
    print(f"{name:34s} normal {normal.score:8.4f}  defect {defect.score:8.4f}  "
          f"peak {peak_distance(defect.map, target):5.0f} px from the defect  {seconds * 1000:6.0f} ms/image  "
          f"{'OK' if ok else 'NOT SEPARATED'}")
    if out:
        heat = cv2.applyColorMap(np.uint8(255 * defect.map / max(float(defect.map.max()), 1e-12)), cv2.COLORMAP_JET)
        overlay = cv2.addWeighted(cv2.cvtColor(image, cv2.COLOR_RGB2BGR), 0.55, heat, 0.45, 0)
        cv2.imwrite(str(out / f"{name.replace(' ', '_').replace('/', '-')}.jpg"), overlay)
    return ok


def timed(fn, *args):
    fn(*args)                                   # warm-up
    torch.cuda.synchronize() if torch.cuda.is_available() else None
    start = time.perf_counter()
    result = fn(*args)
    torch.cuda.synchronize() if torch.cuda.is_available() else None
    return result, time.perf_counter() - start


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--dinov3", action="store_true", help="also run AnomalyDINO and SubspaceAD on DINOv3 backbones")
    parser.add_argument("--out", type=Path, help="write the defect anomaly-map overlays into this directory")
    args = parser.parse_args()
    if args.out:
        args.out.mkdir(parents=True, exist_ok=True)
    reference, normal, defect = test_images()
    results = []

    runs = [("AnomalyDINO", AnomalyDINO, "dinov2_vits14", {}), ("SubspaceAD", SubspaceAD, "dinov2_vitl14_reg", {})]
    if args.dinov3:
        runs += [("AnomalyDINO", AnomalyDINO, "dinov3_vits16", {}),
                 ("SubspaceAD", SubspaceAD, "dinov3_vitl16", {})]
    for label, cls, name, kwargs in runs:
        backbone = Backbone(name)
        model = cls(backbone, **kwargs).fit([reference])
        bad, seconds = timed(model.score, defect)
        results.append(report(f"{label} / {name}", model.score(normal), bad, CRACK, seconds, args.out, defect))
        del model, backbone
        torch.cuda.empty_cache()

    flat, dented = cylinder(), cylinder(dent=0.03)
    model = CFM()
    similarity = model.fit([(reference, flat)] * 4, epochs=40)
    bad, seconds = timed(model.score, defect, dented)
    target = np.vstack([CRACK, [DENT[:2]]])
    results.append(report("CFM / dino_vitb8 + Point-MAE", model.score(normal, flat), bad, target, seconds, args.out, defect))
    print(f"CFM mapping cosine similarity after 40 steps: 3D->2D {similarity[0]:.3f}, 2D->3D {similarity[1]:.3f}")
    raise SystemExit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
