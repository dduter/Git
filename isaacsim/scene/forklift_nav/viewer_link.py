"""run_isaac.py · run_cpu.py -> map_viewer.py (OpenCV 지도 창) 연결.

지도 창을 자식 프로세스로 띄우고 표준 입력으로 JSON 줄을 보냅니다. 창을 닫거나 띄우지 못하면 조용히 꺼지고 시뮬레이션은 계속합니다.
창을 띄우는 파이썬은 FORKLIFT_NAV_VIEWER_PYTHON (forklift.sh 가 정함), 없으면 PATH 의 python3 입니다.
Isaac Sim 의 python.sh 가 넣은 PYTHONPATH · LD_LIBRARY_PATH 는 자식에게 넘기지 않습니다 (시스템 OpenCV · Qt 가 깨지지 않게).
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path
import shutil
import subprocess
from typing import Optional

import numpy as np

VIEWER = Path(__file__).resolve().parent / "map_viewer.py"


def background(amr, grid, fp) -> np.ndarray:
    """지도 창 바탕 (BGR, 행 0 = y 가 가장 큰 줄). 빈 곳 흰색, AMR 장애물 짙은 회색, 장면에만 있는 장애물 빨강, 차 폭 때문에 못 가는 곳 베이지."""
    img = np.full(grid.occ.shape + (3,), 255, np.uint8)
    keep = (grid.distance_field() < fp.half_width_eff) & ~grid.occ
    img[keep] = (190, 225, 240)
    img[grid.occ & ~amr.occ] = (70, 70, 235)
    img[amr.occ] = (70, 70, 70)
    return np.flipud(img).copy()


class ViewerLink:
    def __init__(self, enabled: bool = True, log=print):
        self.proc: Optional[subprocess.Popen] = None
        self.log = log
        if not enabled:
            return
        if os.environ.get("PYTEST_CURRENT_TEST"):
            return          # 테스트 중에는 창을 띄우지 않음
        if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            log("[forklift_nav] 화면(DISPLAY)이 없어 OpenCV 지도 창을 띄우지 않습니다")
            return
        exe = os.environ.get("FORKLIFT_NAV_VIEWER_PYTHON") or shutil.which("python3")
        if not exe:
            log("[forklift_nav] python3 를 찾지 못해 OpenCV 지도 창을 띄우지 않습니다")
            return
        env = dict(os.environ)
        for k in ("PYTHONPATH", "PYTHONHOME", "PYTHONEXE"):
            env.pop(k, None)
        if "FORKLIFT_NAV_VIEWER_LD_LIBRARY_PATH" in os.environ:
            ld = os.environ["FORKLIFT_NAV_VIEWER_LD_LIBRARY_PATH"]
            if ld:
                env["LD_LIBRARY_PATH"] = ld
            else:
                env.pop("LD_LIBRARY_PATH", None)
        elif "CARB_APP_PATH" in os.environ:          # Isaac Sim python.sh 로 바로 띄운 경우
            env.pop("LD_LIBRARY_PATH", None)
        try:
            self.proc = subprocess.Popen([exe, str(VIEWER)], stdin=subprocess.PIPE, env=env, text=True)
            log(f"[forklift_nav] OpenCV 지도 창: {exe} {VIEWER.name} (q 로 닫기, s 로 저장)")
        except OSError as e:
            log(f"[forklift_nav] OpenCV 지도 창을 띄우지 못했습니다: {e}")
            self.proc = None

    @property
    def active(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def send(self, msg: dict) -> bool:
        if not self.active:
            self.proc = None
            return False
        try:
            self.proc.stdin.write(json.dumps(msg, separators=(",", ":")) + "\n")
            self.proc.stdin.flush()
            return True
        except (BrokenPipeError, OSError, ValueError):
            self.proc = None
            return False

    def scene(self, amr, grid, fp, geom, out_dir: Path, scale: float = 1.5) -> None:
        if not self.active:
            return
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / "viewer_background.npy"
        np.save(path, background(amr, grid, fp))
        self.send({"type": "scene", "background": str(path), "origin": [float(v) for v in grid.origin],
                   "resolution": float(grid.resolution), "scale": float(scale),
                   "footprint": {"front_m": fp.front_m, "rear_m": fp.rear_m, "half_width_m": fp.half_width_m},
                   "wheelbase": float(geom.wheelbase_m), "out_dir": str(out_dir)})

    def trial(self, tag: str, prep: dict, pallet_size: float = 1.36, controller: str = "Stanley") -> None:
        if not self.active or prep.get("traj") is None:
            return
        traj, plan, dock = prep["traj"], prep["plan"], prep["dock"]
        idx = list(range(0, traj.n, 2))
        if idx[-1] != traj.n - 1:
            idx.append(traj.n - 1)
        pose = lambda p: [float(p[0]), float(p[1]), float(p[2])]  # noqa: E731
        self.send({
            "type": "trial", "name": tag,
            "path": [[round(float(traj.x[i]), 3), round(float(traj.y[i]), 3), int(traj.direction[i]), int(traj.segment[i])]
                     for i in idx],
            "nodes": [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in plan.poses],
            "start": pose(prep["start"]), "goal": pose(prep["goal"]),
            "pre_dock": pose(dock["pre_dock"]) if dock else None,
            "engaged": pose(dock["engaged"]) if dock and prep.get("insert") else None,
            "pallet": [float(v) for v in dock["pallet_xy"]] if dock else None, "pallet_size": float(pallet_size),
            "seg_dirs": [int(traj.direction[lo]) for lo, _ in traj.segment_ranges], "controller": str(controller),
            "info": f"plan {plan.length_m:.1f} m, {plan.n_switches} switch, {plan.expansions} nodes, {plan.time_s:.2f} s",
        })

    def state(self, t: float, st, cmd) -> None:
        if self.proc is None:
            return
        self.send({"type": "state", "t": round(float(t), 3), "x": float(st.x), "y": float(st.y), "th": float(st.heading),
                   "v": float(st.v), "steer": float(st.steer), "v_cmd": float(cmd.v_cmd), "steer_cmd": float(cmd.steer_cmd),
                   "phase": str(cmd.phase), "seg": int(cmd.segment), "cte": float(cmd.ctrl_cte),
                   "herr": float(cmd.ctrl_heading_err), "cx": float(cmd.ctrl_xy[0]), "cy": float(cmd.ctrl_xy[1]),
                   "tx": float(cmd.target_xy[0]), "ty": float(cmd.target_xy[1])})

    def end(self, save_path: Path, text: str) -> None:
        self.send({"type": "end", "save": str(save_path), "text": text})

    def close(self) -> None:
        """표준 입력을 닫음 (창은 남아 'finished' 를 보이고, q 로 닫을 때까지 떠 있음)."""
        if self.proc is not None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
        self.proc = None
