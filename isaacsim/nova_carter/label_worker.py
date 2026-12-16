"""라벨 판독 작업 프로세스 (시스템 python3 + OpenCV). 시뮬레이션 루프를 막지 않으려고 따로 돕니다.

표준 입력 한 줄 = {"id", "image", "db": {일련번호: 준위}} → 표준 출력 한 줄 = {"id", "results"}
판독기는 `scene/assets/drum_overpack_band/label_reader.py` 를 그대로 씁니다.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys

import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scene" / "assets" / "drum_overpack_band"))
import label_reader as LR  # noqa: E402

KEYS = ("status", "serial", "kind", "label_px", "reason")


def main() -> None:
    cv2.setNumThreads(2)
    templates = LR.Templates(LR.default_tex_dir())
    print(json.dumps({"ready": True, "barcode": LR.zxingcpp is not None}), flush=True)
    for line in sys.stdin:
        req = json.loads(line)
        try:
            bgr = cv2.imread(req["image"])
            found = LR.read_labels(bgr, templates, req["db"])
            reply = {"id": req["id"], "results": [{k: r[k] for k in KEYS} for r in found]}
        except Exception as exc:  # 판독 실패는 점검 결과로 돌려주고 계속 돕니다
            reply = {"id": req["id"], "results": [], "error": str(exc)}
        print(json.dumps(reply, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
