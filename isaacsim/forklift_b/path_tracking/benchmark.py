"""경로 추종 방법 벤치마크 (CPU 기구학 모델, Isaac Sim 없이 몇 분).

  python3 isaacsim/forklift_b/path_tracking/benchmark.py                 # 전부 (정상 · 외란 두 조건)
  python3 isaacsim/forklift_b/path_tracking/benchmark.py --scenarios disturbed --methods lqi mpc lqi+ilc
  python3 isaacsim/forklift_b/path_tracking/benchmark.py --ilc-iters 10

방법 (--methods, 이름은 METHODS):
  제어기    pure_pursuit · stanley · stanley_i (Stanley + 옆 오차 적분, forklift_nav 설정) · lqi · mpc · mpc_nod (외란 추정 끔)
  도킹      stanley_dock · lqi_dock · mpc_dock (구간 끝 곧은 부분에서 극좌표 자세 제어)
  경로      stanley+g2 · lqi+g2 · mpc+g2 (곡률이 이어지는 5 차 Hermite 궤적)
  학습      stanley+ilc · lqi+ilc · mpc+ilc (같은 경로를 --ilc-iters 번 되풀이하며 앞먹임 학습, 마지막 회를 표에 씀)
조건 (--scenarios): nominal (조향 지연 0.08 s, 외란 없음) · disturbed (disturbance.py 의 기본값, 잡음 seed 고정)

결과: isaacsim/forklift_b/artifacts/path_tracking/benchmark_<시각>/ (summary.md · json, plots/*.png)
"""
from __future__ import annotations

import argparse
import copy
from datetime import datetime
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

FEATURE_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FEATURE_DIR.parents[1]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.path_tracking.disturbance import DisturbedForklift, disturbance_settings  # noqa: E402
from forklift_b.path_tracking.ilc import ilc_settings, ilc_update  # noqa: E402
from forklift_b.path_tracking.path_gen import trajectories_from_config  # noqa: E402
from forklift_b.path_tracking.trackers import make_tracker  # noqa: E402
from forklift_b.path_tracking.tracking_eval import (  # noqa: E402
    KinematicPlant, compute_errors, evaluation_settings, perturbed_start, run_episode, summarize, _pyplot, _style,
)
from forklift_b.path_tracking.vehicle_model import (  # noqa: E402
    DEFAULT_CONFIG, KinematicForklift, geometry_from_config, load_config,
)

ARTIFACTS = FEATURE_DIR.parent / "artifacts" / "path_tracking"

# 방법 이름 -> (제어기, 이득 덮어쓰기, 궤적 연속성, ILC)
METHODS = {
    "pure_pursuit": ("pure_pursuit", {}, "g1", False),
    "stanley": ("stanley", {}, "g1", False),
    "stanley_i": ("stanley", {"k_i_cte": 0.05, "i_cte_limit_rad": 0.10}, "g1", False),
    "lqi": ("lqi", {}, "g1", False),
    "mpc": ("mpc", {}, "g1", False),
    "mpc_nod": ("mpc", {"use_disturbance": 0.0}, "g1", False),
    "stanley_dock": ("stanley_dock", {}, "g1", False),
    "lqi_dock": ("lqi_dock", {}, "g1", False),
    "mpc_dock": ("mpc_dock", {}, "g1", False),
    "stanley+g2": ("stanley", {}, "g2", False),
    "lqi+g2": ("lqi", {}, "g2", False),
    "mpc+g2": ("mpc", {}, "g2", False),
    "stanley+ilc": ("stanley", {}, "g1", True),
    "lqi+ilc": ("lqi", {}, "g1", True),
    "mpc+ilc": ("mpc", {}, "g1", True),
}
BASE_COLOR = {"pure_pursuit": "#257de0", "stanley": "#f47230", "lqi": "#00b894", "mpc": "#f2a600"}
SCENARIOS = ("nominal", "disturbed")
SCENARIO_LABEL = {"nominal": "정상 조건", "disturbed": "외란 조건", "isaac": "Isaac Sim"}
METRICS = (
    ("cte_rms_m", "옆 RMS cm", 100.0, "mean"), ("cte_max_m", "옆 최대 cm", 100.0, "max"),
    ("heading_rms_deg", "방향 RMS 도", 1.0, "mean"), ("seg_end_lat_err_max_m", "구간 끝 옆 cm", 100.0, "max"),
    ("seg_end_heading_err_max_deg", "구간 끝 방향 도", 1.0, "max"), ("seg_end_along_err_max_m", "구간 끝 앞뒤 cm", 100.0, "max"),
    ("steer_rate_rms_rad_s", "조향 속도 RMS rad/s", 1.0, "mean"), ("step_ms_mean", "계산 ms (평균)", 1.0, "mean"),
    ("step_ms_p99", "계산 ms (p99)", 1.0, "max"),
)


def base_of(ctrl: str) -> str:
    return ctrl[:-5] if ctrl.endswith("_dock") else ctrl


def cfg_for(cfg: dict, method: str) -> dict:
    ctrl, gains, cont, _ = METHODS[method]
    c = copy.deepcopy(cfg)
    if gains:
        c.setdefault("controllers", {}).setdefault(base_of(ctrl), {}).update(gains)
    c.setdefault("path_gen", {})["continuity"] = cont
    return c


def make_model(scenario: str, geom, start, km: dict, dist: dict, seed: int):
    if scenario == "nominal":
        return KinematicForklift(geom, start, steer_tau_s=float(km.get("steer_time_constant_s", 0.08)),
                                 speed_tau_s=float(km.get("speed_time_constant_s", 0.25)))
    return DisturbedForklift(geom, start, seed=seed, **dist)


class TruthPlant(KinematicPlant):
    """제어기에는 잰 값 (잡음 포함) 을 주고, 지표용으로 같은 순간의 참값을 따로 기록."""

    def __init__(self, model, dt):
        super().__init__(model, dt)
        self.truth = []

    def state(self):
        tr = self.model.true_state() if hasattr(self.model, "true_state") else self.model.state()
        self.truth.append((tr.x, tr.y, tr.heading, tr.v, tr.steer))
        return self.model.state()


def run_one(cfg, geom, traj, method, scenario, dist, dt, seed, ff=None):
    ctrl = METHODS[method][0]
    ev = evaluation_settings(cfg)
    km = cfg.get("kinematic_model") or {}
    tracker = make_tracker(ctrl, traj, geom, cfg)
    tracker.ff = ff
    start = perturbed_start(traj, ev["start_lateral_m"], ev["start_heading_deg"])
    model = make_model(scenario, geom, start, km, dist, seed)
    max_t = ev["timeout_factor"] * traj.nominal_duration_s() + ev["timeout_extra_s"]
    plant = TruthPlant(model, dt)
    log = run_episode(tracker, plant, dt, max_t)
    # 지표는 참값으로 (run_episode 는 제어기가 본 잰 값을 기록함). 단계마다 state() 를 한 번 부르므로 길이가 같음
    tr = np.array(plant.truth[:log["t"].size])
    log["x"], log["y"], log["heading"] = tr[:, 0], tr[:, 1], tr[:, 2]
    err = compute_errors(traj, log, geom)
    row = summarize(traj, log, err, geom, controller=method, settle_m=ev["settle_m"], cte_ok_m=ev["cte_ok_m"],
                    heading_ok_deg=ev["heading_ok_deg"])
    row["scenario"] = scenario
    return row, log, err


def aggregate(rows, methods, scenario):
    out = []
    for m in methods:
        rs = [r for r in rows if r["method"] == m and r["scenario"] == scenario and r.get("final", True)]
        ok = [r for r in rs if r["completed"]]
        a = {"method": m, "completed": f"{len(ok)}/{len(rs)}"}
        for key, _, scale, how in METRICS:
            vals = [float(r[key]) for r in ok if r.get(key) is not None and np.isfinite(float(r[key]))]
            if not vals:
                a[key] = float("nan")
                continue
            a[key] = (float(np.mean(vals)) if how == "mean" else float(np.max(vals))) * scale
        out.append(a)
    return out


def table(aggs) -> str:
    head = "| 방법 | 완주 | " + " | ".join(lbl for _, lbl, _, _ in METRICS) + " |"
    lines = [head, "|" + "---|" * (len(METRICS) + 2)]
    for a in aggs:
        cells = [a["method"], a["completed"]]
        for key, _, _, _ in METRICS:
            v = a[key]
            cells.append("" if not np.isfinite(v) else (f"{v:.3f}" if "ms" in key or "rate" in key else f"{v:.2f}"))
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines)


def plot_bars(out_png: Path, aggs_by_scen, methods, key, label):
    plt = _pyplot()
    scen = list(aggs_by_scen)
    fig, axes = plt.subplots(1, len(scen), figsize=(5.2 * len(scen) + 1, 0.42 * len(methods) + 1.6), dpi=110, sharey=True)
    axes = np.atleast_1d(axes)
    for ax, sc in zip(axes, scen):
        aggs = {a["method"]: a for a in aggs_by_scen[sc]}
        y = np.arange(len(methods))[::-1]
        for yy, m in zip(y, methods):
            v = aggs[m][key] if m in aggs else float("nan")
            ctrl = base_of(METHODS[m][0])
            color = BASE_COLOR.get(ctrl, "#666666")
            hatch = "////" if "_dock" in METHODS[m][0] else ("...." if m.endswith("+g2") else ("xx" if m.endswith("+ilc") else None))
            if np.isfinite(v):
                ax.barh(yy, v, height=0.62, color=color, edgecolor="white" if hatch is None else "#ffffff", hatch=hatch, linewidth=0.8)
                ax.annotate(f"{v:.2f}", (v, yy), textcoords="offset points", xytext=(3, -3), fontsize=7.5, color="#666666")
        ax.set_yticks(y)
        ax.set_yticklabels(methods, fontsize=8)
        ax.set_title(SCENARIO_LABEL.get(sc, sc), fontsize=10, loc="left", color="#191919")
        ax.set_xlabel(label, fontsize=9)
        _style(ax)
    fig.suptitle(f"방법별 {label} (완주한 주행)  색 = 제어기, 빗금 = 도킹, 점 = G2 경로, 격자 = ILC", fontsize=10,
                 color="#191919", x=0.01, ha="left")
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)


def plot_ilc(out_png: Path, curves):
    """curves: {(scenario, method): [평균 옆 RMS cm per iteration]}"""
    if not curves:
        return
    plt = _pyplot()
    order = list(SCENARIOS) + ["isaac"]
    scen = sorted({k[0] for k in curves}, key=lambda s: order.index(s) if s in order else len(order))
    fig, axes = plt.subplots(1, len(scen), figsize=(5.5 * len(scen) + 1, 3.6), dpi=110, sharey=True)
    axes = np.atleast_1d(axes)
    for ax, sc in zip(axes, scen):
        for (s, m), vals in curves.items():
            if s != sc:
                continue
            color = BASE_COLOR.get(base_of(METHODS[m][0]), "#666666")
            it = np.arange(len(vals))
            ax.plot(it, vals, color=color, linewidth=2, marker="o", markersize=5, label=m)
        ax.set_xlabel("반복 (0 = 학습 전)", fontsize=9)
        ax.set_ylabel("옆 오차 RMS 평균 (cm)", fontsize=9)
        ax.set_title(SCENARIO_LABEL.get(sc, sc), fontsize=10, loc="left", color="#191919")
        ax.set_ylim(bottom=0)
        ax.legend(fontsize=8, frameon=False)
        _style(ax)
    fig.suptitle("ILC 반복에 따른 옆 오차 (경로 7 개 평균)", fontsize=11, color="#191919", x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--methods", nargs="+", default=list(METHODS), choices=list(METHODS))
    ap.add_argument("--scenarios", nargs="+", default=list(SCENARIOS), choices=list(SCENARIOS))
    ap.add_argument("--paths", nargs="+", default=["all"])
    ap.add_argument("--ilc-iters", type=int, default=8)
    ap.add_argument("--dt", type=float, default=1.0 / 60.0)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--no-plots", action="store_true")
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    geom = geometry_from_config(cfg)
    dist = disturbance_settings(cfg)
    ilc_cfg = ilc_settings(cfg)
    out_dir = args.out or ARTIFACTS / f"benchmark_{datetime.now():%Y%m%d_%H%M%S}"
    rows, curves = [], {}
    t_all = time.time()
    for scenario in args.scenarios:
        for method in args.methods:
            mcfg = cfg_for(cfg, method)
            trajs = trajectories_from_config(mcfg, geom.kappa_max, args.paths)
            iters = args.ilc_iters if METHODS[method][3] else 0
            per_iter = [[] for _ in range(iters + 1)]
            t0 = time.time()
            for p_i, traj in enumerate(trajs):
                ff = None
                for it in range(iters + 1):
                    seed = args.seed * 1000 + p_i * 17 + it
                    row, log, err = run_one(mcfg, geom, traj, method, scenario, dist, args.dt, seed, ff=ff)
                    row.update(method=method, ilc_iter=it, final=(it == iters))
                    rows.append(row)
                    per_iter[it].append(row["cte_rms_m"] * 100.0)
                    if iters:
                        ff = ilc_update(traj, log, err, ff, **ilc_cfg)
            if iters:
                curves[(scenario, method)] = [float(np.mean(v)) for v in per_iter]
            fin = [r for r in rows if r["method"] == method and r["scenario"] == scenario and r["final"]]
            print(f"  [{scenario:9s}] {method:13s} 완주 {sum(r['completed'] for r in fin)}/{len(fin)}  옆 RMS 평균 "
                  f"{np.mean([r['cte_rms_m'] for r in fin]) * 100:5.2f} cm  최대 {max(r['cte_max_m'] for r in fin) * 100:5.1f} cm  "
                  f"구간 끝 옆 {max(r['seg_end_lat_err_max_m'] for r in fin) * 100:4.1f} cm  "
                  f"계산 {np.mean([r['step_ms_mean'] for r in fin]):.3f} ms  ({time.time() - t0:.1f} s)", flush=True)
    aggs = {sc: aggregate(rows, args.methods, sc) for sc in args.scenarios}
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(json.dumps({"rows": rows, "aggregate": aggs, "ilc_curves": {f"{k[0]}/{k[1]}": v for k, v in curves.items()},
                                                      "disturbance": dist, "ilc": ilc_cfg},
                                                     ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    md = [f"# 경로 추종 방법 벤치마크 (CPU 기구학, {args.dt * 1000:.1f} ms 주기, 경로 {len(set(r['path'] for r in rows))} 개, "
          f"벽시계 {time.time() - t_all:.0f} s)", "",
          "옆 · 방향 지표는 정착 뒤 (처음 3 m 와 정지 · 조향 맞춤 시간 제외), 구간 끝 = 구간마다 멈춘 자리의 경로 끝 기준 옆 · 방향 · 앞뒤 오차의 최댓값.",
          f"외란 조건: {', '.join(f'{k} {v}' for k, v in dist.items())}. 지표는 참 위치 기준 (제어기는 잡음이 섞인 값을 봄).",
          f"ILC: 반복 {args.ilc_iters} 번, {ilc_cfg} (표는 마지막 반복)."]
    for sc in args.scenarios:
        md += ["", f"## {SCENARIO_LABEL[sc]}", "", table(aggs[sc])]
    if curves:
        md += ["", "## ILC 반복별 옆 RMS 평균 (cm)", "", "| 조건 | 방법 | " + " | ".join(str(i) for i in range(args.ilc_iters + 1)) + " |",
               "|" + "---|" * (args.ilc_iters + 3)]
        for (sc, m), v in curves.items():
            md.append(f"| {sc} | {m} | " + " | ".join(f"{x:.2f}" for x in v) + " |")
    text = "\n".join(md) + "\n"
    (out_dir / "summary.md").write_text(text, encoding="utf-8")
    if not args.no_plots:
        for key, label, _, _ in METRICS[:5] + METRICS[7:8]:
            plot_bars(out_dir / "plots" / f"{key}.png", aggs, args.methods, key, label)
        plot_ilc(out_dir / "plots" / "ilc.png", curves)
    print(text)
    print(f"[benchmark] 결과: {out_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
