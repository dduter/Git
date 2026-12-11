"""
[3단계] YOLOv8n 학습 + 평가  (일반 파이썬, GPU 사용)

    pip install ultralytics
    python3 train_yolo.py train --data yolo_dataset/data.yaml      # 학습 (GPU 0번)
    python3 train_yolo.py eval  --data yolo_dataset/data.yaml      # 정확도 계산 → results.json

GPU가 없으면 --device cpu (매우 느림).
"""
import argparse
import glob
import json
import os

from ultralytics import YOLO

ap = argparse.ArgumentParser()
ap.add_argument("mode", choices=["train", "eval"])
ap.add_argument("--data", default="yolo_dataset/data.yaml")
ap.add_argument("--epochs", type=int, default=60)
ap.add_argument("--imgsz", type=int, default=640)
ap.add_argument("--batch", type=int, default=16)
ap.add_argument("--device", default="0")
ap.add_argument("--weights", default="runs_drum/train/weights/best.pt")
ap.add_argument("--conf", type=float, default=0.25)
a = ap.parse_args()


def train():
    YOLO("yolov8n.pt").train(
        data=os.path.abspath(a.data), epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, device=a.device,
        project=os.path.abspath("runs_drum"), name="train", exist_ok=True, patience=15, seed=0,
        fliplr=0.0,        # 좌우 뒤집기 끔 (글자가 거울처럼 뒤집히면 실제와 달라짐)
        degrees=0.0)
    print("학습 완료 → runs_drum/train/weights/best.pt")


def iou(p, q):
    x0, y0, x1, y1 = max(p[0], q[0]), max(p[1], q[1]), min(p[2], q[2]), min(p[3], q[3])
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    u = (p[2] - p[0]) * (p[3] - p[1]) + (q[2] - q[0]) * (q[3] - q[1]) - inter
    return inter / u if u > 0 else 0


def evaluate():
    model = YOLO(a.weights)
    m = model.val(data=os.path.abspath(a.data), imgsz=a.imgsz, device=a.device, verbose=False)
    res = dict(mAP50=float(m.box.map50), mAP50_95=float(m.box.map),
               precision=float(m.box.mp), recall=float(m.box.mr))
    # 드럼 단위 정확도: 정답 드럼마다, 겹치는(IoU≥0.5) 검출 중 가장 확신 높은 것의 클래스가 맞았는지
    root = os.path.dirname(os.path.abspath(a.data))
    tot = ok = miss = extra = 0
    conf_mat = [[0, 0, 0], [0, 0, 0]]          # [정답][예측: 중준위, 저준위, 못찾음]
    for img in sorted(glob.glob(os.path.join(root, "images", "val", "*.png"))):
        from PIL import Image
        W, H = Image.open(img).size
        gts = []
        for line in open(img.replace(os.sep + "images" + os.sep, os.sep + "labels" + os.sep)[:-4] + ".txt"):
            c, cx, cy, w, h = map(float, line.split())
            gts.append((int(c), ((cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H)))
        r = model.predict(img, imgsz=a.imgsz, conf=a.conf, device=a.device, verbose=False, agnostic_nms=True)[0]
        preds = [(int(c), b, s) for c, b, s in zip(r.boxes.cls.tolist(), r.boxes.xyxy.tolist(), r.boxes.conf.tolist())]
        used = set()
        for gc, gb in gts:
            tot += 1
            cand = [(s, i) for i, (pc, pb, s) in enumerate(preds) if iou(gb, pb) >= 0.5]
            if not cand:
                miss += 1; conf_mat[gc][2] += 1
                continue
            _, i = max(cand)
            used.update(j for _, j in cand)
            conf_mat[gc][preds[i][0]] += 1
            ok += preds[i][0] == gc
        extra += len(preds) - len(used)
    res.update(drum_total=tot, drum_correct=ok, drum_accuracy=round(ok / tot, 4) if tot else 0,
               drum_missed=miss, extra_detections=extra,
               confusion={"정답 중준위 → [중준위, 저준위, 못찾음]": conf_mat[0],
                          "정답 저준위 → [중준위, 저준위, 못찾음]": conf_mat[1]})
    json.dump(res, open("results.json", "w"), indent=2, ensure_ascii=False)
    print(json.dumps(res, indent=2, ensure_ascii=False))


{"train": train, "eval": evaluate}[a.mode]()
