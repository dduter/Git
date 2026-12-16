#!/usr/bin/env python3
"""goal_nav (goal_nav.sh · run_cpu.py --serve) 에 목적지 명령을 보냄. 표준 라이브러리만 씁니다 (아무 python3).

  python3 isaacsim/forklift_c/goal_nav/send_goal.py load_a               바로 감 (가던 목표는 멈추고 바꿈, 줄은 그대로)
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --wait storage_a1    도착 · 실패까지 진행 상황을 보여 줌
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --queue home         지금 목표 뒤에 줄 세움
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --pose 30,15,0       자세로 (기준점 P x,y 와 포크 방향 도)
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --list               목적지 목록
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --status             지금 상태 (자세 · 목표 · 줄)
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --cancel cli-123     그 목표만 취소
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --stop               목표와 줄을 모두 지우고 섬 (--clear 는 줄만)
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --watch              진행 상황만 계속 봄 (Ctrl+C)
nc 로도 됩니다: echo load_a | nc -q1 127.0.0.1 47820  (한 줄 = 명령 하나, JSON 도 됨)
"""
from __future__ import annotations

import argparse
import json
import socket
import sys
import time

FINAL = ("arrived", "failed", "preempted", "cancelled")


def lines(sock):
    buf = b""
    while True:
        data = sock.recv(65536)
        if not data:
            return
        buf += data
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            if line.strip():
                yield json.loads(line.decode("utf-8"))


def show(msg: dict) -> str:
    if "event" in msg:
        ev = msg["event"]
        txt = f"[{msg.get('t', 0):8.2f} s] {msg.get('id')} {msg.get('goal')}: {ev}"
        if msg.get("reason"):
            txt += f" ({msg['reason']})"
        p = msg.get("plan") or {}
        if ev == "planned" and p:
            txt += f" - 경로 {p.get('length_m')} m, 방향 전환 {p.get('switches')}, 계획 {p.get('time_s')} s"
        r = msg.get("result") or {}
        if r:
            txt += f" - 주행 {r.get('time_s', 0):.1f} s, 옆 RMS {100 * (r.get('cte_rms_m') or 0):.1f} cm"
        pe = msg.get("pose_err") or {}
        if "lateral_m" in pe:
            txt += f", 끝 옆 {100 * pe['lateral_m']:+.1f} cm 앞뒤 {100 * pe['along_m']:+.1f} cm 방향 {pe['heading_deg']:+.2f} 도"
        return txt
    if msg.get("cmd") == "list" and msg.get("ok"):
        rows = [f"  {d['name']:<12s} {d['kind']:<6s} P ({d['final'][0]:6.2f}, {d['final'][1]:6.2f}) {d['final'][2]:6.1f} 도  {d.get('label', '')}"
                for d in msg.get("destinations", [])]
        return "목적지:\n" + "\n".join(rows)
    return json.dumps(msg, ensure_ascii=False)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("goal", nargs="?", help="목적지 이름")
    ap.add_argument("--queue", action="store_true", help="바로 가지 않고 줄 끝에")
    ap.add_argument("--pose", default="", help="목적지 대신 자세 x,y,도")
    ap.add_argument("--id", default="", help="명령 id (진행 상황에 붙음)")
    ap.add_argument("--wait", action="store_true", help="그 목표가 끝날 때까지 진행 상황을 보여 줌")
    g = ap.add_mutually_exclusive_group()
    for name in ("list", "status", "stop", "clear", "watch"):
        g.add_argument(f"--{name}", action="store_true")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=47820)
    ap.add_argument("--timeout", type=float, default=0.0, help="--wait 의 시간 상한 s (0 이면 없음)")
    g.add_argument("--cancel", default="", metavar="ID", help="그 id 의 목표만 취소")
    args = ap.parse_args(argv)

    if args.cancel:
        msg = {"cmd": "cancel", "id": args.cancel}
    elif args.list or args.status or args.stop or args.clear:
        msg = {"cmd": next(n for n in ("list", "status", "stop", "clear") if getattr(args, n))}
    elif args.watch:
        msg = None
    elif args.pose or args.goal:
        msg = {"cmd": "queue" if args.queue else "goto"}
        if args.pose:
            msg["pose"] = [float(v) for v in args.pose.split(",")]
        else:
            msg["goal"] = args.goal
        msg["id"] = args.id or f"cli-{int(time.time() * 1000) % 10_000_000}"
    else:
        ap.print_help()
        return 2
    try:
        sock = socket.create_connection((args.host, args.port), timeout=5.0)
    except OSError as e:
        print(f"{args.host}:{args.port} 에 붙지 못했습니다 ({e}). goal_nav.sh (또는 run_cpu.py --serve) 가 떠 있는지 보세요", file=sys.stderr)
        return 2
    sock.settimeout(None)
    if msg is not None:
        sock.sendall((json.dumps(msg, ensure_ascii=False) + "\n").encode("utf-8"))
    t0 = time.time()
    rc = 0
    try:
        for m in lines(sock):
            if "event" not in m:                      # 명령에 대한 답
                print(show(m))
                if not m.get("ok"):
                    return 1
                if not (args.wait or args.watch):
                    return 0
                continue
            if args.watch or (args.wait and m.get("id") == msg.get("id")):
                print(show(m), flush=True)
            if args.wait and m.get("id") == msg.get("id") and m.get("event") in FINAL:
                return 0 if m["event"] == "arrived" else 1
            if args.timeout and time.time() - t0 > args.timeout:
                print("시간 상한", file=sys.stderr)
                return 1
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
