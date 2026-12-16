"""OpenCV 지도 창: AMR 지도 위에 지게차 자세 · 방향, 목표, 경로, 자취를 실시간으로 그림 (forklift.sh 가 띄움).

run_isaac.py · run_cpu.py 가 이 스크립트를 자식 프로세스로 띄우고 표준 입력으로 JSON 줄을 보냅니다 (viewer_link.py).
Isaac Sim 파이썬의 OpenCV 는 창을 못 띄우는 빌드라서, 시스템 python3 (OpenCV + Qt) 로 따로 돕니다.

  q / Esc : 창 닫기 (시뮬레이션은 계속)
  s       : 지금 그림을 결과 폴더에 저장

그림 (좌표는 AMR 지도 = 시설 좌표, 1 m 격자, 5 m 마다 진한 선과 숫자)
  바탕     흰색 = 빈 곳, 짙은 회색 = AMR 지도 장애물, 빨강 = AMR 지도에 없는 장면 장애물 (팔레트 · 문 · 충돌체),
           베이지 = 차 폭 때문에 기준점 P 가 갈 수 없는 곳
  경로     파랑 = 전진, 주황 = 후진, 회색 점 = A* 노드
  목표     자홍 사각형 = pre_dock (포크 끝이 팔레트 앞), 자홍 원 + 화살표 = A* 목표 (approach), 자홍 상자 = 팔레트
  목적지   보라 화살표 + 이름 = 정해 둔 목적지의 마지막 자세 (forklift_c/goal_nav 가 "marks" 로 보냄), 점선 상자 = 팔레트 · 칸
  지게차   초록 사각형 = 차체 외곽, 화살표 = 포크 방향, 검은 점 = 기준점 P, 빈 원 = 조향 바퀴,
           하늘색 = 제어기 기준점 (Stanley: C, LQI: P) 과 그 경로 위 점, 청록 선 = 지나온 자취, 회색 사각형 = 출발 자세
  아래 글   path error at P = 기준점 P 의 경로 옆 오차 · 방향 오차 (지금 구간 안 가장 가까운 점 기준),
           <제어기> ctrl = 제어기가 보는 값 (Stanley: C 의 옆 오차, psi_e = C 경로 접선 - 진행 방향, 굽은 곳에서는 곡률 몫이 들어 있음.
           LQI: P 의 옆 오차, psi_e = 경로 진행 방향 - 진행 방향)
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import queue
import sys
import threading

import cv2
import numpy as np

WIN = "forklift_nav - AMR map"
PANEL_H = 126
FONT = cv2.FONT_HERSHEY_SIMPLEX
AA = cv2.LINE_AA
# BGR
C_FWD = (224, 125, 37)
C_REV = (48, 114, 244)
C_NODE = (120, 120, 120)
C_TRAIL = (148, 184, 0)
C_BODY = (60, 175, 40)
C_BODY_EDGE = (20, 110, 20)
C_GOAL = (190, 40, 200)
C_START = (95, 95, 95)
C_CTRL = (235, 190, 60)
C_TEXT = (30, 30, 30)
C_TEXT2 = (110, 110, 110)
C_MARK = (160, 70, 150)


class Viewer:
    def __init__(self):
        self.base = None
        self.trial_img = None
        self.trial = None
        self.state = None
        self.trail = []
        self.scale = 1.5
        self.res = 0.05
        self.origin = (0.0, 0.0)
        self.map_w = self.map_h = 0
        self.fp = {"front_m": 1.332, "rear_m": 1.699, "half_width_m": 0.565}
        self.L = 1.3915
        self.out_dir = None
        self.finished = False
        self.result = ""
        self.snaps = 0
        self.path_xy = np.zeros((0, 2))
        self.path_dir = np.zeros(0, int)
        self.path_seg = np.zeros(0, int)
        self.marks = []

    # ---- 좌표 ----
    def px(self, x: float, y: float):
        u = (x - self.origin[0]) / self.res * self.scale
        v = self.map_h - (y - self.origin[1]) / self.res * self.scale
        return int(round(u)), int(round(v))

    def body_poly(self, x, y, th):
        f, r, w = self.fp["front_m"], self.fp["rear_m"], self.fp["half_width_m"]
        c, s = math.cos(th), math.sin(th)
        return np.array([self.px(x + c * a - s * b, y + s * a + c * b) for a, b in ((f, w), (f, -w), (-r, -w), (-r, w))],
                        np.int32)

    def arrow(self, img, x, y, th, length, color, thick=2):
        cv2.arrowedLine(img, self.px(x, y), self.px(x + length * math.cos(th), y + length * math.sin(th)), color, thick, AA,
                        tipLength=0.22)

    # ---- 메시지 ----
    def handle(self, m: dict) -> None:
        kind = m.get("type")
        if kind == "scene":
            self.on_scene(m)
        elif kind == "trial":
            self.on_trial(m)
        elif kind == "state":
            self.state = m
            if self.base is not None:
                p = self.px(m["x"], m["y"])
                if not self.trail or abs(p[0] - self.trail[-1][0]) + abs(p[1] - self.trail[-1][1]) >= 1:
                    self.trail.append(p)
        elif kind == "end":
            self.result = str(m.get("text", ""))
            if m.get("save") and self.base is not None:
                cv2.imwrite(str(m["save"]), self.frame())
        elif kind == "marks":
            self.marks = list(m.get("items") or [])
            for img in (self.base, self.trial_img):
                if img is not None:
                    self.draw_marks(img)
        elif kind == "eof":
            self.finished = True

    def draw_marks(self, img) -> None:
        """정해 둔 목적지 (마지막 자세의 기준점 P · 포크 방향 · 이름, 팔레트 · 칸 가운데)."""
        for mk in self.marks:
            x, y, th = float(mk["x"]), float(mk["y"]), float(mk["th"])
            cv2.circle(img, self.px(x, y), 3, C_MARK, -1, AA)
            self.arrow(img, x, y, th, 1.0, C_MARK, 1)
            if mk.get("target"):
                tx, ty = mk["target"]
                h = 0.68
                for a, b in (((tx - h, ty - h), (tx + h, ty - h)), ((tx + h, ty - h), (tx + h, ty + h)),
                             ((tx + h, ty + h), (tx - h, ty + h)), ((tx - h, ty + h), (tx - h, ty - h))):
                    pa, pb = np.array(self.px(*a), float), np.array(self.px(*b), float)
                    for k in range(0, 10, 2):
                        cv2.line(img, tuple(int(v) for v in pa + (pb - pa) * k / 10), tuple(int(v) for v in pa + (pb - pa) * (k + 1) / 10),
                                 C_MARK, 1, AA)
            u, v = self.px(x, y)
            cv2.putText(img, str(mk.get("name", "")), (u + 5, v - 5), FONT, 0.36, C_MARK, 1, AA)

    def on_scene(self, m: dict) -> None:
        bg = np.load(m["background"])
        self.res = float(m["resolution"])
        self.origin = (float(m["origin"][0]), float(m["origin"][1]))
        self.scale = float(m.get("scale", 1.5))
        self.fp = dict(m.get("footprint", self.fp))
        self.L = float(m.get("wheelbase", self.L))
        self.out_dir = m.get("out_dir")
        h, w = bg.shape[:2]
        self.map_w, self.map_h = int(round(w * self.scale)), int(round(h * self.scale))
        img = cv2.resize(bg, (self.map_w, self.map_h), interpolation=cv2.INTER_NEAREST)
        x0, y0 = self.origin
        x1, y1 = x0 + w * self.res, y0 + h * self.res
        for gx in range(math.ceil(x0), math.floor(x1) + 1):
            u, _ = self.px(gx, y0)
            major = gx % 5 == 0
            cv2.line(img, (u, 0), (u, self.map_h - 1), (150, 150, 150) if major else (214, 214, 214), 1)
            if major:
                cv2.putText(img, str(gx), (u + 3, self.map_h - 5), FONT, 0.38, C_TEXT2, 1, AA)
        for gy in range(math.ceil(y0), math.floor(y1) + 1):
            _, v = self.px(x0, gy)
            major = gy % 5 == 0
            cv2.line(img, (0, v), (self.map_w - 1, v), (150, 150, 150) if major else (214, 214, 214), 1)
            if major:
                cv2.putText(img, str(gy), (3, v - 4), FONT, 0.38, C_TEXT2, 1, AA)
        canvas = np.full((self.map_h + PANEL_H, self.map_w, 3), 255, np.uint8)
        canvas[:self.map_h] = img
        cv2.line(canvas, (0, self.map_h), (self.map_w - 1, self.map_h), (180, 180, 180), 1)
        self.base = canvas
        self.trial_img = None
        if self.marks:
            self.draw_marks(self.base)

    def on_trial(self, m: dict) -> None:
        if self.base is None:
            return
        img = self.base.copy()
        pts = [p[:3] for p in (m.get("path") or [])]
        arr = np.array(m.get("path") or np.zeros((0, 4)), float).reshape(-1, 4)
        self.path_xy, self.path_dir, self.path_seg = arr[:, :2], arr[:, 2].astype(int), arr[:, 3].astype(int)
        run, cur = [], None
        for x, y, d in pts + [[None, None, None]]:
            if d != cur and run:
                cv2.polylines(img, [np.array(run, np.int32)], False, C_FWD if cur > 0 else C_REV, 2, AA)
                run = [run[-1]] if x is not None else []
            if x is None:
                break
            cur = d
            run.append(self.px(x, y))
        for x, y in m.get("nodes") or []:
            cv2.circle(img, self.px(x, y), 2, C_NODE, -1, AA)
        if m.get("pallet"):
            hx = 0.5 * float(m.get("pallet_size", 1.36))
            px_, py_ = m["pallet"]
            cv2.rectangle(img, self.px(px_ - hx, py_ + hx), self.px(px_ + hx, py_ - hx), C_GOAL, 2, AA)
        if m.get("pre_dock"):
            x, y, th = m["pre_dock"]
            cv2.polylines(img, [self.body_poly(x, y, th)], True, C_GOAL, 1, AA)
            self.arrow(img, x, y, th, self.fp["front_m"] + 0.3, C_GOAL, 1)
        if m.get("engaged"):
            x, y, _ = m["engaged"]
            cv2.drawMarker(img, self.px(x, y), C_GOAL, cv2.MARKER_TILTED_CROSS, 10, 2, AA)
        gx, gy, gth = m["goal"]
        cv2.circle(img, self.px(gx, gy), 6, C_GOAL, 2, AA)
        self.arrow(img, gx, gy, gth, 1.2, C_GOAL, 2)
        sx, sy, sth = m["start"]
        cv2.polylines(img, [self.body_poly(sx, sy, sth)], True, C_START, 1, AA)
        self.arrow(img, sx, sy, sth, self.fp["front_m"] + 0.3, C_START, 1)
        self.trial_img = img
        self.trial = m
        self.trail = []
        self.state = None
        self.result = ""

    def path_error(self, st):
        """기준점 P 의 경로 오차 (지금 구간 안 가장 가까운 점 기준): (옆 오차 m, 왼쪽 +), (방향 오차 rad)."""
        sel = np.flatnonzero(self.path_seg == int(st.get("seg", 0)))
        if sel.size < 2:
            return None
        d2 = np.sum((self.path_xy[sel] - (st["x"], st["y"])) ** 2, axis=1)
        k = int(np.argmin(d2))
        a, b = sel[max(0, k - 1)], sel[min(sel.size - 1, k + 1)]
        tx, ty = self.path_xy[b] - self.path_xy[a]
        yaw = math.atan2(ty, tx)
        ex, ey = st["x"] - self.path_xy[sel[k], 0], st["y"] - self.path_xy[sel[k], 1]
        lat = -ex * math.sin(yaw) + ey * math.cos(yaw)
        travel = st["th"] if self.path_dir[sel[k]] > 0 else st["th"] + math.pi
        return lat, math.atan2(math.sin(travel - yaw), math.cos(travel - yaw))

    # ---- 그리기 ----
    def frame(self) -> np.ndarray:
        img = (self.trial_img if self.trial_img is not None else self.base).copy()
        if len(self.trail) >= 2:
            cv2.polylines(img, [np.array(self.trail, np.int32)], False, C_TRAIL, 2, AA)
        st, tr = self.state, self.trial or {}
        if st:
            x, y, th = st["x"], st["y"], st["th"]
            poly = self.body_poly(x, y, th)
            ov = img.copy()
            cv2.fillPoly(ov, [poly], C_BODY, AA)
            cv2.addWeighted(ov, 0.35, img, 0.65, 0, img)
            cv2.polylines(img, [poly], True, C_BODY_EDGE, 2, AA)
            self.arrow(img, x, y, th, self.fp["front_m"] + 0.6, C_BODY_EDGE, 2)
            cv2.circle(img, self.px(x, y), 3, (0, 0, 0), -1, AA)
            cv2.circle(img, self.px(x - self.L * math.cos(th), y - self.L * math.sin(th)), 4, (0, 0, 0), 1, AA)
            if st.get("cx") is not None:
                c, t = self.px(st["cx"], st["cy"]), self.px(st["tx"], st["ty"])
                cv2.line(img, c, t, C_CTRL, 2, AA)
                cv2.circle(img, c, 4, C_CTRL, -1, AA)
                cv2.circle(img, t, 3, C_CTRL, 1, AA)
        # ---- 아래 글 ----
        y0 = self.map_h + 20
        lines = []
        name = tr.get("name", "-")
        if st:
            dirs = tr.get("seg_dirs") or []
            seg = int(st.get("seg", 0))
            dname = ("FWD" if dirs[seg] > 0 else "REV") if seg < len(dirs) else "?"
            lines.append(f"{name}   t {st['t']:6.1f} s   phase {st.get('phase', '-'):5s}   segment {seg + 1}/{len(dirs)} {dname}"
                         f"   |  {tr.get('info', '')}")
            lines.append(f"P  x {st['x']:6.2f}  y {st['y']:6.2f}  heading {math.degrees(st['th']):+7.1f} deg   |  "
                         f"v {st['v']:+.2f} m/s (ref {st.get('v_cmd', 0.0):+.2f})   steer {math.degrees(st['steer']):+6.1f} deg "
                         f"(cmd {math.degrees(st.get('steer_cmd', 0.0)):+6.1f})")
            tgt = tr.get("pre_dock") or tr.get("goal")
            if tgt:
                dist = math.hypot(tgt[0] - st["x"], tgt[1] - st["y"])
                dh = math.degrees(math.atan2(math.sin(st["th"] - tgt[2]), math.cos(st["th"] - tgt[2])))
                tgt_txt = f"to {'pre_dock' if tr.get('pre_dock') else 'goal'} {dist:5.2f} m, heading {dh:+6.1f} deg"
            else:
                tgt_txt = ""
            pe = self.path_error(st)
            pe_txt = f"path error at P  lateral {pe[0] * 100:+6.1f} cm  heading {math.degrees(pe[1]):+5.1f} deg" if pe else "path error at P  -"
            lines.append(f"{pe_txt}   |  {tr.get('controller', 'Stanley')} ctrl  cte {st.get('cte', 0.0) * 100:+6.1f} cm  psi_e {math.degrees(st.get('herr', 0.0)):+5.1f} deg"
                         f"   |  {tgt_txt}")
        else:
            lines.append(f"{name}   {tr.get('info', 'waiting for simulation ...')}")
            lines.append("")
            lines.append("")
        lines.append(self.result)
        tail = "   [simulation finished]  q: close" if self.finished else "   q: close  s: save"
        lines.append("map: dark=AMR obstacle  red=scene only  beige=keep-out  | path blue=fwd orange=rev | green=forklift "
                     f"magenta=goal cyan={tr.get('controller', 'Stanley')} ctrl point" + tail)
        for i, t in enumerate(lines):
            if i == 3:
                color = (30, 140, 30) if t.startswith("[done]") else (40, 40, 200)
            else:
                color = C_TEXT if i < 3 else C_TEXT2
            cv2.putText(img, t, (10, y0 + 22 * i), FONT, 0.47, color, 1, AA)
        return img

    def snapshot(self) -> None:
        if self.base is None:
            return
        out = Path(self.out_dir) if self.out_dir else Path.cwd()
        out.mkdir(parents=True, exist_ok=True)
        self.snaps += 1
        path = out / f"viewer_snapshot_{self.snaps:02d}.png"
        cv2.imwrite(str(path), self.frame())
        print(f"[map_viewer] 저장: {path}", flush=True)


def main() -> int:
    q: "queue.Queue[dict]" = queue.Queue()

    def reader():
        for line in sys.stdin:
            line = line.strip()
            if line:
                try:
                    q.put(json.loads(line))
                except json.JSONDecodeError:
                    pass
        q.put({"type": "eof"})

    threading.Thread(target=reader, daemon=True).start()
    v = Viewer()
    shown = False
    while True:
        while True:
            try:
                v.handle(q.get_nowait())
            except queue.Empty:
                break
        if v.base is not None:
            img = v.frame()
            if not shown:
                cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
                cv2.resizeWindow(WIN, img.shape[1], img.shape[0])
                shown = True
            cv2.imshow(WIN, img)
        key = cv2.waitKey(30) & 0xFF
        if key in (27, ord("q")):
            break
        if key == ord("s"):
            v.snapshot()
        if shown and cv2.getWindowProperty(WIN, cv2.WND_PROP_VISIBLE) < 1:
            break
        if not shown and v.finished:
            break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
