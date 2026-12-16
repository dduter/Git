#!/usr/bin/env python3
"""NVIDIA 공식 Forklift C 에셋 (Isaac Sim 5.1 에셋 서버) 을 isaacsim/forklift_c/usd/nvidia_forklift_c/ 에 받아 둡니다.

  python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py --dry-run   받을 파일과 크기만 보여 줌
  python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py             받음 (이미 같은 크기로 있으면 건너뜀)

forklift_c.usd (71 MB) + configuration/ + 텍스처 (UDIM 8 장 x 7 종) 로 모두 약 500 MB 입니다. Git 에는 올리지 않습니다
(.gitignore: isaacsim/forklift_c/usd/nvidia_*/). 받아 두지 않으면 goal_nav 실행이 에셋 서버에서 바로 읽습니다 (처음엔 느림).
NVIDIA 파일은 바이트 그대로 둡니다 (수정하지 않음). 표준 라이브러리만 씁니다.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

BUCKET = "https://omniverse-content-production.s3-us-west-2.amazonaws.com"
ROOT = "Assets/Isaac/5.1/"
PREFIX = ROOT + "Isaac/Robots/IsaacSim/ForkliftC/"
DEST = Path(__file__).resolve().parents[1] / "usd" / "nvidia_forklift_c"
NS = "{http://s3.amazonaws.com/doc/2006-03-01/}"


def list_keys(prefix: str):
    token = None
    while True:
        q = {"list-type": "2", "prefix": prefix, "max-keys": "1000"}
        if token:
            q["continuation-token"] = token
        with urllib.request.urlopen(f"{BUCKET}/?{urllib.parse.urlencode(q)}", timeout=60) as r:
            root = ET.fromstring(r.read())
        for c in root.iter(f"{NS}Contents"):
            key = c.find(f"{NS}Key").text
            size = int(c.find(f"{NS}Size").text)
            if "/.thumbs/" not in key and not key.endswith("/"):
                yield key, size
        if (root.findtext(f"{NS}IsTruncated") or "false") != "true":
            return
        token = root.findtext(f"{NS}NextContinuationToken")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args(argv)
    keys = list(list_keys(PREFIX))
    if not keys:
        print("에셋 서버에서 목록을 받지 못했습니다", file=sys.stderr)
        return 1
    total = sum(s for _, s in keys)
    print(f"{len(keys)} 개 파일, {total / 1e6:.0f} MB -> {DEST}")
    got = 0
    for key, size in keys:
        rel = key[len(ROOT):]
        local = DEST / rel
        if local.is_file() and local.stat().st_size == size:
            continue
        if args.dry_run:
            print(f"  {size / 1e6:8.1f} MB  {rel}")
            continue
        local.parent.mkdir(parents=True, exist_ok=True)
        tmp = local.with_name(local.name + ".part")
        url = f"{BUCKET}/{urllib.parse.quote(key)}"
        with urllib.request.urlopen(url, timeout=120) as r, open(tmp, "wb") as fh:
            while True:
                chunk = r.read(1 << 20)
                if not chunk:
                    break
                fh.write(chunk)
        if tmp.stat().st_size != size:
            tmp.unlink()
            print(f"크기가 다릅니다: {rel}", file=sys.stderr)
            return 1
        tmp.replace(local)
        got += size
        print(f"  받음 {size / 1e6:8.1f} MB  {rel}", flush=True)
    if not args.dry_run:
        print(f"끝: 새로 받은 것 {got / 1e6:.0f} MB. goal_nav 는 이제 {DEST / 'Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd'} 를 씁니다")
    return 0


if __name__ == "__main__":
    sys.exit(main())
