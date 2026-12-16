"""Isaac Sim 없이: AMR 지도 + 장면 장애물 격자에서 Hybrid A* 로 계획하고, 기구학 모델 위에서 조향 제어기 (Stanley · LQI) + 속도 PID 로 따라감.

  python3 isaacsim/scene/forklift_nav/run_cpu.py                         # 팔레트 A · B, 목표 A, 무작위 출발 1 번
  python3 isaacsim/scene/forklift_nav/run_cpu.py --trials 10 --seed 3    # 무작위 출발 10 번
  python3 isaacsim/scene/forklift_nav/run_cpu.py --pallets b --target b --insert
  python3 isaacsim/scene/forklift_nav/run_cpu.py --start 20,10,90 --goal 8,12,180
  python3 isaacsim/scene/forklift_nav/run_cpu.py --trials 10 --seed 1 --controllers stanley lqi   # 같은 출발 자세에서 둘을 비교

결과: isaacsim/scene/artifacts/forklift_nav/cpu_<시각>/ (trial_XX_plan.png · _speed.png · _map.png · .csv, summary.md · json)
제어기를 둘 이상 주면 파일 이름이 trial_XX_<제어기> 가 되고, summary.md 끝에 제어기별 평균 표가 붙습니다.
OpenCV 지도 창 (map_viewer.py) 에 AMR 지도 위 지게차 자세 · 방향 · 목표 · 경로를 그리며, 창이 있으면 viewer.cpu_speed 배속으로 돕니다.
기구학 모델에는 바퀴 미끄럼 (kinematic_model.wheel_slip, 명령 바퀴 속도의 몇 % 를 잃음) 을 넣어 속도 PID 가 메우는지 봅니다.
"""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

FEATURE_DIR = Path(__file__).resolve().parent
if str(FEATURE_DIR.parent) not in sys.path:
    sys.path.append(str(FEATURE_DIR.parent))

from forklift_nav import nav_task as nt  # noqa: E402  (isaacsim/ 도 sys.path 에 넣음)
from forklift_nav.speed_pid import SpeedPID, pid_from_config  # noqa: E402
from forklift_b.path_tracking.trackers import CONTROLLERS, make_tracker  # noqa: E402
from forklift_b.path_tracking.tracking_eval import SERIES, compute_errors, run_episode, summarize, write_run_csv  # noqa: E402
from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState  # noqa: E402


def add_common_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--config", type=Path, default=nt.CONFIG)
    ap.add_argument("--pallets", default="ab", help="장면에 둘 팔레트: ab · a · b · none (기본 ab)")
    ap.add_argument("--target", default="a", choices=sorted(nt.PALLET_KEYS), help="진입할 팔레트 자리 (기본 a)")
    ap.add_argument("--goal", default="", help="팔레트 대신 목표 자세 x,y,도 (기준점 P)")
    ap.add_argument("--start", default="", help="출발 자세 x,y,도 (없으면 무작위)")
    ap.add_argument("--seed", type=int, default=None, help="무작위 출발 자세의 시드 (없으면 매번 다름)")
    ap.add_argument("--trials", type=int, default=1, help="무작위 출발 횟수")
    ap.add_argument("--insert", action="store_true", help="pre_dock 뒤 포크를 팔레트 가운데까지 끼움")
    ap.add_argument("--controllers", nargs="+", choices=list(CONTROLLERS), default=None,
                    help="조향 제어기. 여럿이면 주행마다 같은 계획 · 출발 자세로 하나씩 (기본 config 의 tracking.controller, 없으면 stanley)")
    ap.add_argument("--smooth", action="store_true", help="곡률이 이어지는 5 차 (G2) 궤적으로 (config path_gen.continuity = g2)")
    ap.add_argument("--disturb", action="store_true",
                    help="(--cpu 만) 조향 지연 · 치우침 · 곡률 치우침 · 옆 미끄럼 · 측정 잡음을 넣은 모델 (path_tracking/disturbance.py)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-viewer", action="store_true", help="OpenCV 지도 창을 띄우지 않음")


class PidKinematicPlant:
    """기구학 모델 + 속도 PID. apply(v_ref, steer) 를 받으면 PID 로 바퀴 속도를 정하고, 미끄럼만큼 잃은 속도로 움직임."""

    def __init__(self, model: KinematicForklift, dt: float, pid: SpeedPID, slip: float = 0.0):
        self.model, self.dt, self.pid, self.slip = model, float(dt), pid, float(slip)
        self._cmd = (0.0, 0.0)
        self.rows = []
        self.truth = []
        self.t = 0.0

    def state(self) -> VehicleState:
        if hasattr(self.model, "true_state"):       # 외란 모델: 지표용 참값을 따로 기록 (제어기는 잡음 섞인 값)
            tr = self.model.true_state()
            self.truth.append((tr.x, tr.y, tr.heading))
        return self.model.state()

    def apply(self, v_ref: float, steer_cmd: float) -> None:
        st = self.model.state()
        wheel = self.pid.update(v_ref, st.v, st.steer, self.dt)
        self.rows.append((self.t, v_ref, st.v, wheel, self.pid.last["ff"], self.pid.last["p"], self.pid.last["i"], self.pid.last["d"]))
        self._cmd = (wheel * math.cos(st.steer) * (1.0 - self.slip), float(steer_cmd))

    def advance(self) -> None:
        self.model.step(self._cmd[0], self._cmd[1], self.dt)
        self.t += self.dt


def write_pid_csv(path: Path, rows) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["t", "v_ref", "v_meas", "wheel_cmd", "ff", "p", "i", "d"])
        for r in rows:
            w.writerow([f"{v:.5f}" for v in r])


def controller_names(args, cfg: dict) -> list:
    """--controllers, 없으면 config 의 tracking.controller (기본 stanley). 순서를 지키고 겹친 것은 뺌."""
    names = args.controllers or [str((cfg.get("tracking") or {}).get("controller", "stanley"))]
    out = []
    for n in names:
        if n not in CONTROLLERS:
            raise SystemExit(f"[forklift_nav] 모르는 제어기 {n!r}: {sorted(CONTROLLERS)}")
        if n not in out:
            out.append(n)
    return out


def apply_smooth(cfg: dict, args) -> dict:
    """--smooth 면 궤적을 G2 (곡률 연속) 로."""
    if getattr(args, "smooth", False):
        cfg = dict(cfg, path_gen=dict(cfg.get("path_gen") or {}, continuity="g2"))
    return cfg


def controller_label(name: str) -> str:
    """그림 · 지도 창 (OpenCV 글꼴이라 영문) 에 쓰는 이름."""
    base = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley", "lqi": "LQI", "mpc": "MPC"}
    if name.endswith("_dock"):
        return base.get(name[:-5], name[:-5]) + "+dock"
    return base.get(name, name)


def run_tag(base: str, ctrl: str, n_ctrl: int) -> str:
    return base if n_ctrl <= 1 else f"{base}_{ctrl}"


def report_trial(out_dir: Path, tag: str, prep: dict, log: dict, cfg: dict, *, label: str, pid_rows=None,
                 plots: bool = True, controller: str = "stanley") -> dict:
    """한 번 주행의 오차 · 요약 · 그림. 요약 행 (dict) 을 돌려줌."""
    from forklift_nav.nav_plot import plot_nav, plot_speed

    traj, geom, fp = prep["traj"], prep["geom"], prep["footprint"]
    ev = cfg.get("evaluation") or {}
    err = compute_errors(traj, log, geom)
    row = summarize(traj, log, err, geom, controller=f"{controller}+pid", settle_m=float(ev.get("settle_m", 3.0)),
                    cte_ok_m=float(ev.get("cte_ok_m", 0.10)), heading_ok_deg=float(ev.get("heading_ok_deg", 3.0)))
    plan = prep["plan"]
    i_pre = prep["marks"]["i_pre_dock"]
    seg_pre = int(traj.segment[i_pre])
    sel = np.flatnonzero(log["segment"] == seg_pre)
    row.update({
        "trial": tag,
        "start": [round(prep["start"][0], 2), round(prep["start"][1], 2), round(math.degrees(prep["start"][2]), 1)],
        "goal": [round(prep["goal"][0], 2), round(prep["goal"][1], 2), round(math.degrees(prep["goal"][2]), 1)],
        "plan_length_m": round(plan.length_m, 2),
        "plan_switches": plan.n_switches,
        "plan_expansions": plan.expansions,
        "plan_time_s": round(plan.time_s, 3),
        "plan_connected": bool(plan.connected),
        "clearance_min_m": round(prep["clearance_min_m"], 3),
        "path_continuity": prep.get("continuity", "g1"),
    })
    # 실제로 지나간 자세의 차체 외곽 여유 (격자 기준)
    from forklift_nav.occupancy import footprint_clearance

    upto = log["t"].size
    if prep["dock"] is not None and int(log["segment"][-1]) == seg_pre:
        # 진입 구간에서 pre_dock 를 지난 뒤 (끼우기) 는 팔레트에 닿는 것이 정상이라 뺌
        idx = err["idx"]
        upto = int(next((k for k in range(log["t"].size) if int(log["segment"][k]) == seg_pre and idx[k] > i_pre), upto))
    act = footprint_clearance(prep["grid"], fp, log["x"][:upto], log["y"][:upto], log["heading"][:upto])
    row["actual_clearance_min_m"] = round(float(act.min()), 3) if act.size else float("nan")
    if prep["dock"] is not None and sel.size:
        # pre_dock (포크 끝이 팔레트 앞 standoff) 에 가장 가까이 온 순간의 자세 오차. 끼우지 않으면 멈춘 자리
        pre = prep["dock"]["pre_dock"]
        d2 = (log["x"][sel] - pre[0]) ** 2 + (log["y"][sel] - pre[1]) ** 2
        kk = int(sel[int(d2.argmin())])
        c, s = math.cos(pre[2]), math.sin(pre[2])
        ex, ey = log["x"][kk] - pre[0], log["y"][kk] - pre[1]
        row["dock_lateral_err_m"] = round(-ex * s + ey * c, 4)
        row["dock_heading_err_deg"] = round(math.degrees(math.atan2(math.sin(log["heading"][kk] - pre[2]), math.cos(log["heading"][kk] - pre[2]))), 3)
        row["dock_fork_tip_gap_m"] = round(float((cfg.get("dock") or {}).get("standoff_m", 0.3)) - (ex * c + ey * s), 4)
    write_run_csv(out_dir / f"{tag}.csv", log, err)
    if pid_rows:
        write_pid_csv(out_dir / f"{tag}_pid.csv", pid_rows)
    if plots:
        title = (f"{label} · {controller_label(controller)} · {tag}: 계획 {plan.length_m:.1f} m (방향 전환 {plan.n_switches}), "
                 f"옆 오차 RMS {row['cte_rms_m'] * 100:.1f} cm, 차체 여유 최소 {row['actual_clearance_min_m'] * 100:.0f} cm")
        plot_nav(out_dir / f"{tag}_plan.png", prep["amr"], prep["grid"], plan, fp, traj=traj, log=log, dock=prep["dock"],
                 start=prep["start"], title=title, grid_res=prep["planner"].xy_res_m,
                 footprint_every_m=float((cfg.get("draw") or {}).get("footprint_every_m", 1.5)))
        plot_speed(out_dir / f"{tag}_speed.png", log, geom.steer_limit_rad, title=f"{label} · {tag}: 속도 PID · {controller_label(controller)} 조향")
    return row


def viewer_result(row: dict) -> str:
    """지도 창 아래 줄에 붙일 한 줄 결과 (OpenCV 글꼴이라 영문)."""
    if not row.get("completed"):
        return "[NOT COMPLETED]"
    txt = f"[done] cte rms {row['cte_rms_m'] * 100:.1f} cm max {row['cte_max_m'] * 100:.1f} cm"
    if "dock_lateral_err_m" in row:
        txt += f", dock lat {row['dock_lateral_err_m'] * 100:+.1f} cm head {row['dock_heading_err_deg']:+.2f} deg"
    return txt


SUMMARY_FIELDS = (
    ("trial", "주행"), ("controller", "제어기"), ("completed", "완주"), ("start", "출발 (x, y, 도)"), ("plan_length_m", "계획 m"),
    ("plan_switches", "방향 전환"), ("plan_time_s", "계획 s"), ("time_s", "주행 s"), ("cte_rms_m", "옆 RMS m"),
    ("cte_max_m", "옆 최대 m"), ("heading_rms_deg", "방향 RMS 도"), ("clearance_min_m", "계획 차체 여유 m"),
    ("actual_clearance_min_m", "실제 차체 여유 m"), ("dock_lateral_err_m", "진입 옆 오차 m"),
    ("dock_heading_err_deg", "진입 방향 오차 도"), ("dock_fork_tip_gap_m", "포크 끝 ~ 팔레트 m"), ("path_continuity", "궤적"),
)


def write_summary(out_dir: Path, rows, header: str) -> str:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(json.dumps(rows, ensure_ascii=False, indent=2, default=str), encoding="utf-8")
    lines = [header, "", "| " + " | ".join(h for _, h in SUMMARY_FIELDS) + " |", "|" + "---|" * len(SUMMARY_FIELDS)]
    for r in rows:
        cells = []
        for k, _ in SUMMARY_FIELDS:
            v = r.get(k, "")
            cells.append(f"{v:.3f}" if isinstance(v, float) else str(v))
        lines.append("| " + " | ".join(cells) + " |")
    ctrls = []
    for r in rows:
        if r.get("controller") and r["controller"] not in ctrls:
            ctrls.append(r["controller"])
    if len(ctrls) > 1:
        # 제어기별 평균 (완주한 주행만). 같은 계획 · 출발 자세에서 돌렸으므로 바로 비교할 수 있음
        keys = (("cte_rms_m", "옆 RMS m", "mean"), ("cte_max_m", "옆 최대 m", "max"), ("heading_rms_deg", "방향 RMS 도", "mean"),
                ("actual_clearance_min_m", "실제 차체 여유 m", "min"), ("dock_lateral_err_m", "진입 옆 |오차| m", "absmax"),
                ("dock_heading_err_deg", "진입 방향 |오차| 도", "absmax"), ("time_s", "주행 s", "mean"),
                ("steer_rate_rms_rad_s", "조향 속도 RMS", "mean"), ("step_ms_mean", "계산 ms", "mean"))
        lines += ["", "## 제어기별 (완주한 주행만, RMS 는 평균 · 최대는 최대 · 여유는 최소 · 진입 오차는 절댓값 최대)", "",
                  "| 제어기 | 완주 | " + " | ".join(h for _, h, _ in keys) + " |", "|" + "---|" * (len(keys) + 2)]
        for c in ctrls:
            mine = [r for r in rows if r.get("controller") == c]
            ok = [r for r in mine if r.get("completed")]
            cells = [c, f"{len(ok)}/{len(mine)}"]
            for k, _, how in keys:
                vals = [float(r[k]) for r in ok if isinstance(r.get(k), (int, float)) and not isinstance(r.get(k), bool)
                        and math.isfinite(float(r[k]))]
                if not vals:
                    cells.append("")
                    continue
                v = {"mean": float(np.mean(vals)), "max": max(vals), "min": min(vals), "absmax": max(abs(x) for x in vals)}[how]
                cells.append(f"{v:.3f}")
            lines.append("| " + " | ".join(cells) + " |")
    text = "\n".join(lines) + "\n"
    (out_dir / "summary.md").write_text(text, encoding="utf-8")
    return text


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--dt", type=float, default=1.0 / 60.0)
    args = ap.parse_args(argv)
    cfg = apply_smooth(nt.load_config(args.config), args)
    zones = nt.load_facility()
    pallets = nt.parse_pallets(args.pallets)
    goal = nt.parse_pose(args.goal)
    start = nt.parse_pose(args.start)
    out_dir = args.out or nt.ARTIFACTS / f"cpu_{datetime.now():%Y%m%d_%H%M%S}"
    vw = cfg.get("viewer") or {}
    from forklift_nav.viewer_link import ViewerLink

    viewer = ViewerLink(enabled=bool(vw.get("enabled", True)) and not args.no_viewer)
    every = max(1, int(round(1.0 / (args.dt * float(vw.get("rate_hz", 20))))))
    speed = float(vw.get("cpu_speed", 3.0))
    ctrls = controller_names(args, cfg)
    rows = []
    for k in range(max(1, args.trials)):
        tag = f"trial_{k:02d}"
        seed = None if args.seed is None else args.seed + k
        prep = nt.prepare(cfg, zones, pallets=pallets, target=args.target, goal=goal, start=start, seed=seed,
                          insert=args.insert, name=tag)
        if k == 0:
            viewer.scene(prep["amr"], prep["grid"], prep["footprint"], prep["geom"], out_dir, float(vw.get("scale", 1.5)))
        if prep["traj"] is None:
            for ctrl in ctrls:
                rows.append({"trial": tag, "controller": f"{ctrl}+pid", "completed": False,
                             "reason": prep["plan"].reason if prep["plan"] else "no plan"})
            continue
        for ctrl in ctrls:
            rows.append(drive_cpu(args, cfg, zones, prep, run_tag(tag, ctrl, len(ctrls)), ctrl, viewer, out_dir, every, speed))
    text = write_summary(out_dir, rows, f"# 지게차 단독 주행 (CPU 기구학, 제어기 {' · '.join(ctrls)}, 팔레트 {args.pallets}, "
                                        f"목표 {args.goal or args.target})")
    viewer.close()
    print(text)
    print(f"[forklift_nav] 결과: {out_dir}")
    return 0 if rows and all(r.get("completed") for r in rows) else 1


def drive_cpu(args, cfg, zones, prep, tag, ctrl, viewer, out_dir, every, speed) -> dict:
    """계획 하나를 제어기 하나로 기구학 모델 위에서 따라감. 요약 행을 돌려줌."""
    km = cfg.get("kinematic_model") or {}
    ev = cfg.get("evaluation") or {}
    viewer.trial(tag, prep, float(zones["pallet_zones"].get("pallet_size_m", [1.36])[0]), controller=controller_label(ctrl))
    traj, geom = prep["traj"], prep["geom"]
    s0 = prep["start"]
    if getattr(args, "disturb", False):
        from forklift_b.path_tracking.disturbance import DisturbedForklift, disturbance_settings

        # 바퀴 미끄럼은 PidKinematicPlant 가 이미 넣으므로 0
        model = DisturbedForklift(geom, VehicleState(s0[0], s0[1], s0[2], 0.0, 0.0), seed=int(tag.split("_")[1]) + 1000 * int(args.seed or 0),
                                  **disturbance_settings(cfg, wheel_slip=0.0))
    else:
        model = KinematicForklift(geom, VehicleState(s0[0], s0[1], s0[2], 0.0, 0.0),
                                  steer_tau_s=float(km.get("steer_time_constant_s", 0.08)),
                                  speed_tau_s=float(km.get("speed_time_constant_s", 0.25)))
    plant = PidKinematicPlant(model, args.dt, pid_from_config(cfg), slip=float(km.get("wheel_slip", 0.0)))
    tracker = make_tracker(ctrl, traj, geom, cfg)
    max_t = float(ev.get("timeout_factor", 3.0)) * traj.nominal_duration_s() + float(ev.get("timeout_extra_s", 30.0))
    t0 = time.time()

    def on_step(i, st, cmd, t0=t0):
        if viewer.proc is None or i % every:
            return
        viewer.state(i * args.dt, st, cmd)
        if speed > 0:
            lag = i * args.dt / speed - (time.time() - t0)
            if lag > 0:
                time.sleep(lag)

    log = run_episode(tracker, plant, args.dt, max_t, on_step=on_step)
    if plant.truth:
        tr = np.array(plant.truth[:log["t"].size])
        log["x"], log["y"], log["heading"] = tr[:, 0], tr[:, 1], tr[:, 2]
    row = report_trial(out_dir, tag, prep, log, cfg, label="CPU 기구학", pid_rows=plant.rows, plots=not args.no_plots,
                       controller=ctrl)
    row["wall_s"] = round(time.time() - t0, 2)
    viewer.end(out_dir / f"{tag}_map.png", viewer_result(row))
    print(f"  {tag} {controller_label(ctrl):8s} 완주={row['completed']!s:5s} 계획 {row['plan_length_m']:5.1f} m (전환 {row['plan_switches']}) "
          f"옆 RMS {row['cte_rms_m'] * 100:4.1f} cm 최대 {row['cte_max_m'] * 100:4.1f} cm  "
          f"차체 여유 계획 {row['clearance_min_m'] * 100:4.0f} / 실제 {row['actual_clearance_min_m'] * 100:4.0f} cm  "
          f"진입 옆 {row.get('dock_lateral_err_m', float('nan')) * 100:+.1f} cm 방향 {row.get('dock_heading_err_deg', float('nan')):+.2f} 도",
          flush=True)
    return row


if __name__ == "__main__":
    sys.exit(main())
