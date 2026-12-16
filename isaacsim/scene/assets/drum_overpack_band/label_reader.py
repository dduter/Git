"""
드럼 라벨 판독기 (OpenCV + zxing-cpp) — 명령줄 실행

  1) 라벨 찾기   : 사진에서 하얀 사각형(라벨 후보)을 찾음
  2) 펴서 확대   : 비스듬한 라벨을 정면에서 본 것처럼 펴고 크게 만듦 (원근 변환)
  3) 종류 확인   : 라벨 글자 부분을 미리 저장한 그림(중준위/저준위/재검출 필요)과 비교
  4) 번호 읽기   : 바코드(zxing-cpp) + 아래 숫자(숫자 그림과 비교)  → 일련번호
  5) DB 확인     : 일련번호로 DB를 찾아 라벨 종류와 같은지 → 통과 / 이상 / 재촬영

판독 코드는 저장소의 ros2_ws/src/drum_vision (drum_vision.label_reader) 로 옮겼습니다. 이 파일은 그것을 같은 이름으로 다시 내보내고
(import label_reader as LR 그대로), 명령줄 실행(main)과 기준 그림 폴더 찾기(default_tex_dir)만 둡니다.

실행 예:
  python3 label_reader.py 사진.png --db db.csv --tex ../usd/textures --out 결과폴더
  python3 label_reader.py 사진폴더/ --db db.csv
필요: pip install opencv-python zxing-cpp numpy
DB 파일: 'serial,label' 열이 있는 CSV (spawn_drums 가 만든 ground_truth.csv 그대로 써도 됨)
"""
import argparse
import glob
import json
import os
import sys
from pathlib import Path

_DRUM_VISION = Path(__file__).resolve().parents[4] / "ros2_ws" / "src" / "drum_vision"      # 저장소 안의 상대 위치
if _DRUM_VISION.is_dir() and str(_DRUM_VISION) not in sys.path:
    sys.path.insert(0, str(_DRUM_VISION))

import cv2  # noqa: E402

from drum_vision import label_reader as _reader  # noqa: E402
from drum_vision.label_reader import *  # noqa: E402,F401,F403

globals().update({k: v for k, v in vars(_reader).items() if not k.startswith("__")})     # _iou 등 밑줄 이름도 그대로


def default_tex_dir():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in (os.path.join(here, "..", "usd", "textures"), os.path.join(here, "textures"),
              os.path.join(here, "..", "drum200", "textures")):
        if os.path.isdir(p):
            return os.path.abspath(p)
    return "textures"


def main():
    ap = argparse.ArgumentParser(description="드럼 라벨 판독 (라벨 찾기 → 확대 → 바코드/번호 → DB 확인)")
    ap.add_argument("input", help="사진 파일 또는 사진 폴더")
    ap.add_argument("--db", required=True, help="DB CSV (serial,label 열)")
    ap.add_argument("--tex", default=default_tex_dir(), help="textures 폴더 (라벨 기준 그림)")
    ap.add_argument("--out", default="label_results", help="결과 그림·JSON 저장 폴더")
    ap.add_argument("--save-crops", action="store_true", help="펼친 라벨 그림도 저장")
    args = ap.parse_args()

    if zxingcpp is None:
        print("⚠ zxing-cpp 가 없어서 바코드는 읽지 않고 숫자만 읽습니다 (pip install zxing-cpp)")
    T = Templates(args.tex)
    db = load_db(args.db)
    files = sorted(glob.glob(os.path.join(args.input, "*.png")) + glob.glob(os.path.join(args.input, "*.jpg"))) \
        if os.path.isdir(args.input) else [args.input]
    os.makedirs(args.out, exist_ok=True)
    allres = {}
    for fp in files:
        bgr = cv2.imread(fp)
        if bgr is None:
            print("⚠ 못 읽음:", fp)
            continue
        res = read_labels(bgr, T, db)
        name = os.path.basename(fp)
        cv2.imwrite(os.path.join(args.out, name), draw(bgr, res))
        if args.save_crops:
            for i, r in enumerate(res):
                cv2.imwrite(os.path.join(args.out, f"{os.path.splitext(name)[0]}_label{i}.png"), r["_img"])
        for r in res:
            r.pop("_img")
            print(f"{name}: {r['status']:<13} 번호={r['serial'] or '-':<11} 종류={KIND_NAME[r['kind']]:<6} "
                  f"(라벨 {r['label_px']:.0f}px) {r['reason']}")
        if not res:
            print(f"{name}: 라벨 없음")
        allres[name] = res
    with open(os.path.join(args.out, "results.json"), "w", encoding="utf-8") as f:
        json.dump(allres, f, ensure_ascii=False, indent=1)
    print(f"→ 결과: {args.out}/ (표시한 그림 + results.json)")


if __name__ == "__main__":
    main()
