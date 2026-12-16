"""CPU 기구학 모델로 Pure Pursuit · Stanley 를 모든 경로에서 돌리고 평가합니다 (Isaac Sim 없이, 몇 초).

  python3 isaacsim/forklift_b/path_tracking/run_kinematic.py
  python3 isaacsim/forklift_b/path_tracking/run_kinematic.py --paths lane_change dock_kturn --controllers stanley

결과: isaacsim/forklift_b/artifacts/path_tracking/kinematic_<시각>/ (summary.md · csv · json, 주행별 CSV, plots/*.png)
"""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys

FEATURE_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FEATURE_DIR.parents[1]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.path_tracking.path_gen import trajectories_from_config  # noqa: E402
from forklift_b.path_tracking.trackers import CONTROLLERS, make_tracker  # noqa: E402
from forklift_b.path_tracking.tracking_eval import (  # noqa: E402
    KinematicPlant, aggregate, compute_errors, evaluation_settings, perturbed_start, plot_overview, plot_path,
    run_episode, summarize, write_run_csv, write_summary,
)
from forklift_b.path_tracking.vehicle_model import (  # noqa: E402
    DEFAULT_CONFIG, KinematicForklift, geometry_from_config, load_config,
)

ARTIFACTS = FEATURE_DIR.parent / "artifacts" / "path_tracking"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--paths", nargs="+", default=["all"], help="경로 이름 (기본 all)")
    ap.add_argument("--controllers", nargs="+", default=list(CONTROLLERS), choices=list(CONTROLLERS))
    ap.add_argument("--dt", type=float, default=1.0 / 60.0)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--no-plots", action="store_true")
    return ap.parse_args(argv)


def evaluate(cfg, geom, trajs, controllers, dt, out_dir: Path, plots: bool = True, quiet: bool = False):
    ev = evaluation_settings(cfg)
    km = cfg.get("kinematic_model") or {}
    rows = []
    for traj in trajs:
        runs = {}
        for ctrl in controllers:
            tracker = make_tracker(ctrl, traj, geom, cfg)
            start = perturbed_start(traj, ev["start_lateral_m"], ev["start_heading_deg"])
            model = KinematicForklift(geom, start, steer_tau_s=float(km.get("steer_time_constant_s", 0.08)),
                                      speed_tau_s=float(km.get("speed_time_constant_s", 0.25)))
            max_t = ev["timeout_factor"] * traj.nominal_duration_s() + ev["timeout_extra_s"]
            log = run_episode(tracker, KinematicPlant(model, dt), dt, max_t)
            err = compute_errors(traj, log, geom)
            row = summarize(traj, log, err, geom, controller=ctrl, settle_m=ev["settle_m"],
                            cte_ok_m=ev["cte_ok_m"], heading_ok_deg=ev["heading_ok_deg"])
            rows.append(row)
            runs[ctrl] = {"log": log, "err": err}
            if out_dir is not None:
                write_run_csv(out_dir / "runs" / f"{traj.name}__{ctrl}.csv", log, err)
            if not quiet:
                print(f"  {traj.name:12s} {ctrl:13s} 완주={row['completed']!s:5s} 옆 RMS {row['cte_rms_m']*100:5.1f} cm"
                      f"  최대 {row['cte_max_m']*100:5.1f} cm  방향 RMS {row['heading_rms_deg']:5.2f} 도"
                      f"  구간 끝 {row['seg_end_pos_err_max_m']*100:5.1f} cm / {row['seg_end_heading_err_max_deg']:5.2f} 도")
        if plots and out_dir is not None:
            plot_path(out_dir / "plots" / f"{traj.name}.png", traj, runs, geom, title_note="CPU 기구학 모델")
    return rows


def main(argv=None) -> int:
    args = parse_args(argv)
    cfg = load_config(args.config)
    geom = geometry_from_config(cfg)
    trajs = trajectories_from_config(cfg, geom.kappa_max, args.paths)
    out_dir = args.out or ARTIFACTS / f"kinematic_{datetime.now():%Y%m%d_%H%M%S}"
    print(f"[path_tracking] 축 거리 L = {geom.wheelbase_m:.3f} m, 최대 곡률 {geom.kappa_max:.3f} 1/m, 경로 {len(trajs)} 개")
    rows = evaluate(cfg, geom, trajs, args.controllers, args.dt, out_dir, plots=not args.no_plots)
    text = write_summary(out_dir, rows, header_note="# 경로 추종 평가 (CPU 기구학 모델)")
    agg = aggregate(rows)
    if not args.no_plots:
        plot_overview(out_dir / "plots" / "overview.png", rows, title_note="CPU 기구학 모델")
    print(text)
    for a in agg:
        print("  ", a)
    print(f"[path_tracking] 결과: {out_dir}")
    return 0 if all(r["completed"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
