"""
isaac_capture_labels.py 로 찍은 사진을 label_reader 로 판독하고, 정답과 비교해 표로 보여줌

    python3 check_label_shots.py ~/label_shots
    python3 check_label_shots.py ~/label_shots --tex ../usd/textures     (기준 그림 폴더를 못 찾을 때)

결과: <사진폴더>/check/ 에 판정을 표시한 그림, 터미널에 거리 × 각도 표
필요: pip install opencv-python zxing-cpp numpy  (label_reader.py 가 같은 폴더에 있어야 함)
"""
import argparse
import csv
import os
import sys
from collections import defaultdict

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import label_reader as LR   # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", help="isaac_capture_labels.py 의 --out 폴더")
    ap.add_argument("--tex", default=LR.default_tex_dir(), help="textures 폴더 (라벨 기준 그림)")
    args = ap.parse_args()
    folder = os.path.abspath(os.path.expanduser(args.folder))

    T = LR.Templates(args.tex)
    db = LR.load_db(os.path.join(folder, "ground_truth.csv"))
    shots = list(csv.DictReader(open(os.path.join(folder, "shots.csv"), encoding="utf-8")))
    out = os.path.join(folder, "check")
    os.makedirs(out, exist_ok=True)

    table = defaultdict(list)
    wrong = []
    for s in shots:
        bgr = cv2.imread(os.path.join(folder, s["file"]))
        if bgr is None:
            print("⚠ 사진 없음:", s["file"])
            continue
        res = LR.read_labels(bgr, T, db)
        cv2.imwrite(os.path.join(out, s["file"]), LR.draw(bgr, res))
        if not s["serial"]:                                   # 전체를 멀리서 찍은 사진
            print(f"{s['file']}: 라벨 {len(res)}개 찾음 → " + ", ".join(f"{r['status']} {r['serial'] or ''}" for r in res))
            continue
        h, w = bgr.shape[:2]
        # 사진 가운데에 가장 가까운 라벨 = 찍으려던 드럼
        r = min(res, key=lambda r: (r["box"][0] + r["box"][2] / 2 - w / 2) ** 2 + (r["box"][1] + r["box"][3] / 2 - h / 2) ** 2) if res else None
        if r is None:
            sym = "-"
        elif r["status"] == "PASS" and r["serial"] == s["serial"]:
            sym = "O"
        elif r["status"] == "RETAKE":
            sym = "R"
        else:
            sym = "X"
            wrong.append((s["file"], r["status"], r["serial"], s["serial"], r["reason"]))
        table[(float(s["dist_m"]), abs(float(s["angle_deg"])))].append(sym)
        print(f"{s['file']}: {r['status'] if r else '못 찾음':<12} 번호={(r or {}).get('serial') or '-':<11} "
              f"정답={s['serial']} ({s['label']})  라벨 {r['label_px'] if r else 0:.0f}px")

    dists = sorted({k[0] for k in table})
    angles = sorted({k[1] for k in table})
    print("\n결과표 (O 맞게 통과, R 다시 찍기, - 못 찾음, X 틀림)  칸마다 드럼별 결과")
    print("거리 \\ 각도 " + "".join(f"{a:>8.0f}°" for a in angles))
    for d in dists:
        print(f"  {d:>4.1f} m    " + "".join(f"{''.join(table[(d, a)]):>9}" for a in angles))
    n = sum(len(v) for v in table.values())
    ok = sum(v.count("O") for v in table.values())
    print(f"\n맞게 통과 {ok}/{n},  틀림 {len(wrong)}")
    for x in wrong:
        print("  틀림:", x)
    print(f"판정 표시한 그림: {out}/")


if __name__ == "__main__":
    main()
