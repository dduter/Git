"""추종 실행 루프와 평가: 한 번의 주행(episode) 기록 -> 오차 계산 -> 요약 지표 -> CSV · 표 · 그림.

CPU 기구학 모델(run_kinematic.py)과 Isaac Sim(run_isaac.py)이 같은 루프와 지표를 씁니다. plant 는
state() -> VehicleState, apply(v_cmd, steer_cmd), advance() 세 함수만 있으면 됩니다.

오차의 기준
  cte        : 기준점 P 의 옆 오차 (경로 진행 방향의 왼쪽 +, m). P 가 속한 구간 안에서 가장 가까운 표본 기준
  heading    : 지게차 방향 - 그 표본의 기준 지게차 방향 (도)
  fork_cte   : 포크 가운데의 옆 오차 (기준 포크 가운데 = 기준 P + 포크 거리 x 기준 방향)
  정착 뒤 지표 : 시작 오프셋에서 수렴하는 처음 settle_m 를 뺀 TRACK 구간
  구간 끝 오차 : 구간마다 멈춘 자리의 위치 · 방향 오차 (구간 끝 = 도킹 · 방향 전환 자세)
"""
from __future__ import annotations

import csv
import json
import math
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence

import numpy as np

from forklift_b.path_tracking.path_gen import Trajectory
from forklift_b.path_tracking.trackers import ALIGN, DONE, STOP, TRACK, PathTracker
from forklift_b.path_tracking.vehicle_model import ForkliftGeometry, KinematicForklift, VehicleState, wrap_pi

LOG_FIELDS = ("t", "x", "y", "heading", "v", "steer", "v_cmd", "steer_cmd", "steer_raw", "segment",
              "ctrl_x", "ctrl_y", "target_x", "target_y")


def perturbed_start(traj: Trajectory, lateral_m: float, heading_deg: float) -> VehicleState:
    """경로 시작 자세에서 진행 방향 왼쪽으로 lateral_m, 방향 +heading_deg 어긋난 정지 상태."""
    x0, y0, h0 = traj.start_pose()
    ty = float(traj.travel_yaw[0])
    return VehicleState(x0 - lateral_m * math.sin(ty), y0 + lateral_m * math.cos(ty),
                        wrap_pi(h0 + math.radians(heading_deg)), 0.0, 0.0)


class KinematicPlant:
    def __init__(self, model: KinematicForklift, dt: float):
        self.model, self.dt = model, float(dt)
        self._cmd = (0.0, 0.0)

    def state(self) -> VehicleState:
        return self.model.state()

    def apply(self, v_cmd: float, steer_cmd: float) -> None:
        self._cmd = (float(v_cmd), float(steer_cmd))

    def advance(self) -> None:
        self.model.step(self._cmd[0], self._cmd[1], self.dt)


def run_episode(tracker: PathTracker, plant, dt: float, max_time_s: float,
                on_step: Optional[Callable[[int, VehicleState, object], None]] = None) -> Dict:
    rows: List[tuple] = []
    phases: List[str] = []
    t = 0.0
    k = 0
    completed = False
    step_ms: List[float] = []
    while t <= max_time_s:
        st = plant.state()
        c0 = time.perf_counter()
        cmd = tracker.step(st, dt)
        step_ms.append((time.perf_counter() - c0) * 1e3)
        rows.append((t, st.x, st.y, st.heading, st.v, st.steer, cmd.v_cmd, cmd.steer_cmd, cmd.steer_raw, cmd.segment,
                     cmd.ctrl_xy[0], cmd.ctrl_xy[1], cmd.target_xy[0], cmd.target_xy[1]))
        phases.append(cmd.phase)
        if on_step is not None:
            on_step(k, st, cmd)
        if cmd.done:
            completed = True
            break
        plant.apply(cmd.v_cmd, cmd.steer_cmd)
        plant.advance()
        t += dt
        k += 1
    arr = np.array(rows, dtype=float)
    log = {f: arr[:, i] for i, f in enumerate(LOG_FIELDS)}
    log["segment"] = log["segment"].astype(int)
    log["phase"] = np.array(phases)
    log["completed"] = completed
    log["dt"] = float(dt)
    log["step_ms"] = np.array(step_ms)
    return log


def compute_errors(traj: Trajectory, log: Dict, geom: ForkliftGeometry) -> Dict[str, np.ndarray]:
    n = log["t"].size
    idx = np.zeros(n, dtype=int)
    hint_seg, hint = -1, 0
    for k in range(n):
        seg = int(log["segment"][k])
        lo, hi = traj.segment_ranges[seg]
        if seg != hint_seg:
            hint_seg = seg
            hint = lo
            a, b = lo, hi        # 구간이 바뀐 첫 표본은 구간 전체에서 찾음
        else:
            a, b = max(lo, hint - 40), min(hi, hint + 200)
        dx = traj.x[a:b + 1] - log["x"][k]
        dy = traj.y[a:b + 1] - log["y"][k]
        hint = a + int(np.argmin(dx * dx + dy * dy))
        idx[k] = hint
    c, s = np.cos(traj.travel_yaw[idx]), np.sin(traj.travel_yaw[idx])
    ex = log["x"] - traj.x[idx]
    ey = log["y"] - traj.y[idx]
    cte = -ex * s + ey * c
    along = ex * c + ey * s
    # 표본 간격(ds) 만큼 계단지지 않게 앞뒤 오프셋 x 곡률로 기준 방향을 보간
    heading_ref = traj.heading[idx] + traj.kappa[idx] * along
    heading_err = wrap_pi_arr(log["heading"] - heading_ref)
    d = geom.fork_ahead_of_ref_m
    fx = log["x"] + d * np.cos(log["heading"])
    fy = log["y"] + d * np.sin(log["heading"])
    frx = traj.x[idx] + d * np.cos(heading_ref)
    fry = traj.y[idx] + d * np.sin(heading_ref)
    fork_cte = -(fx - frx) * s + (fy - fry) * c
    return {"idx": idx, "s": traj.s[idx] + along, "cte": cte, "heading_err": heading_err, "fork_cte": fork_cte}


def wrap_pi_arr(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def _rms(a: np.ndarray) -> float:
    return float(np.sqrt(np.mean(a * a))) if a.size else float("nan")


def _max_abs(a: np.ndarray) -> float:
    return float(np.max(np.abs(a))) if a.size else float("nan")


def summarize(traj: Trajectory, log: Dict, err: Dict, geom: ForkliftGeometry, *, controller: str,
              settle_m: float = 3.0, cte_ok_m: float = 0.10, heading_ok_deg: float = 3.0) -> Dict:
    phase = log["phase"]
    track = phase == TRACK
    first_lo, _ = traj.segment_ranges[0]
    settled = track & ~((log["segment"] == 0) & (err["s"] < float(traj.s[first_lo]) + settle_m))
    hd = np.degrees(err["heading_err"])
    dt = log["dt"]
    steer_rate = np.diff(log["steer_cmd"]) / dt if log["t"].size > 1 else np.zeros(0)
    steer_rate = steer_rate[track[1:]] if steer_rate.size else steer_rate
    raw_sat = np.abs(log["steer_raw"][track]) >= geom.steer_limit_rad - 1e-6

    seg_end = []
    max_seg = int(log["segment"].max())
    last = len(traj.segment_ranges) - 1
    for k, (lo, hi) in enumerate(traj.segment_ranges):
        sel = np.nonzero(log["segment"] == k)[0]
        reached = k < max_seg or (k == last and bool(log["completed"]))
        if sel.size == 0 or not reached:
            continue
        j = int(sel[-1])
        pos = math.hypot(log["x"][j] - traj.x[hi], log["y"][j] - traj.y[hi])
        head = math.degrees(wrap_pi(float(log["heading"][j] - traj.heading[hi])))
        ct, stn = math.cos(float(traj.travel_yaw[hi])), math.sin(float(traj.travel_yaw[hi]))
        ex, ey = float(log["x"][j] - traj.x[hi]), float(log["y"][j] - traj.y[hi])
        seg_end.append({"segment": k, "pos_err_m": pos, "heading_err_deg": head,
                        "lat_err_m": -ex * stn + ey * ct, "along_err_m": ex * ct + ey * stn})

    elapsed = float(log["t"][-1])
    in_tol = (np.abs(err["cte"][settled]) <= cte_ok_m) & (np.abs(hd[settled]) <= heading_ok_deg)
    out = {
        "path": traj.name,
        "controller": controller,
        "completed": bool(log["completed"]),
        "length_m": round(traj.length, 2),
        "segments": len(traj.segment_ranges),
        "time_s": round(elapsed, 2),
        "nominal_time_s": round(traj.nominal_duration_s(), 2),
        "cte_rms_m": round(_rms(err["cte"][settled]), 4),
        "cte_max_m": round(_max_abs(err["cte"][settled]), 4),
        "heading_rms_deg": round(_rms(hd[settled]), 3),
        "heading_max_deg": round(_max_abs(hd[settled]), 3),
        "fork_cte_rms_m": round(_rms(err["fork_cte"][settled]), 4),
        "fork_cte_max_m": round(_max_abs(err["fork_cte"][settled]), 4),
        "in_tol_ratio": round(float(np.mean(in_tol)) if in_tol.size else float("nan"), 3),
        "cte_max_incl_start_m": round(_max_abs(err["cte"][track]), 4),
        "seg_end_pos_err_max_m": round(max((e["pos_err_m"] for e in seg_end), default=float("nan")), 4),
        "seg_end_heading_err_max_deg": round(max((abs(e["heading_err_deg"]) for e in seg_end), default=float("nan")), 3),
        "seg_end_lat_err_max_m": round(max((abs(e["lat_err_m"]) for e in seg_end), default=float("nan")), 4),
        "seg_end_along_err_max_m": round(max((abs(e["along_err_m"]) for e in seg_end), default=float("nan")), 4),
        "final_pos_err_m": round(seg_end[-1]["pos_err_m"], 4) if seg_end and log["completed"] else float("nan"),
        "final_heading_err_deg": round(seg_end[-1]["heading_err_deg"], 3) if seg_end and log["completed"] else float("nan"),
        "steer_rate_rms_rad_s": round(_rms(steer_rate), 4),
        "steer_saturation_ratio": round(float(np.mean(raw_sat)) if raw_sat.size else 0.0, 4),
        "step_ms_mean": round(float(np.mean(log["step_ms"])), 4) if log.get("step_ms") is not None and len(log["step_ms"]) else float("nan"),
        "step_ms_p99": round(float(np.percentile(log["step_ms"], 99)), 4) if log.get("step_ms") is not None and len(log["step_ms"]) else float("nan"),
        "segment_end_errors": seg_end,
    }
    return out


SUMMARY_COLUMNS = (
    ("path", "경로"), ("controller", "제어기"), ("completed", "완주"), ("length_m", "길이 m"), ("time_s", "시간 s"),
    ("cte_rms_m", "옆 오차 RMS m"), ("cte_max_m", "옆 오차 최대 m"), ("heading_rms_deg", "방향 오차 RMS 도"),
    ("heading_max_deg", "방향 오차 최대 도"), ("fork_cte_max_m", "포크 옆 오차 최대 m"), ("in_tol_ratio", "허용 안 비율"),
    ("seg_end_pos_err_max_m", "구간 끝 위치 오차 m"), ("seg_end_heading_err_max_deg", "구간 끝 방향 오차 도"),
    ("steer_rate_rms_rad_s", "조향 속도 RMS rad/s"), ("steer_saturation_ratio", "조향 포화 비율"),
)


def write_run_csv(path: Path, log: Dict, err: Dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(list(LOG_FIELDS) + ["phase", "s_proj", "cte", "heading_err_deg", "fork_cte"])
        for k in range(log["t"].size):
            w.writerow([f"{log[f][k]:.5f}" if f != "segment" else int(log[f][k]) for f in LOG_FIELDS]
                       + [log["phase"][k], f"{err['s'][k]:.4f}", f"{err['cte'][k]:.5f}",
                          f"{math.degrees(err['heading_err'][k]):.4f}", f"{err['fork_cte'][k]:.5f}"])


def write_summary(out_dir: Path, rows: Sequence[Dict], header_note: str = "") -> str:
    out_dir.mkdir(parents=True, exist_ok=True)
    with open(out_dir / "summary.json", "w", encoding="utf-8") as fh:
        json.dump(list(rows), fh, ensure_ascii=False, indent=2)
    keys = [k for k, _ in SUMMARY_COLUMNS]
    with open(out_dir / "summary.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(keys)
        for r in rows:
            w.writerow([r.get(k) for k in keys])
    lines = []
    if header_note:
        lines += [header_note, ""]
    lines.append("| " + " | ".join(label for _, label in SUMMARY_COLUMNS) + " |")
    lines.append("|" + "---|" * len(SUMMARY_COLUMNS))
    for r in rows:
        cells = []
        for k, _ in SUMMARY_COLUMNS:
            v = r.get(k)
            cells.append(("O" if v else "X") if isinstance(v, bool) else str(v))
        lines.append("| " + " | ".join(cells) + " |")
    lines.append("")
    lines.append("정착 뒤 지표 = 시작 오프셋 수렴 구간(처음 settle_m)과 정지 · 조향 맞춤 시간을 뺀 추종 구간.")
    text = "\n".join(lines) + "\n"
    (out_dir / "summary.md").write_text(text, encoding="utf-8")
    return text


def aggregate(rows: Sequence[Dict]) -> List[Dict]:
    """제어기별 평균 (완주한 것만)."""
    out = []
    for ctrl in sorted({r["controller"] for r in rows}):
        rs = [r for r in rows if r["controller"] == ctrl and r["completed"]]
        if not rs:
            out.append({"controller": ctrl, "completed": 0})
            continue
        out.append({
            "controller": ctrl,
            "completed": f"{len(rs)}/{sum(1 for r in rows if r['controller'] == ctrl)}",
            "cte_rms_m_mean": round(float(np.mean([r["cte_rms_m"] for r in rs])), 4),
            "cte_max_m_worst": round(float(np.max([r["cte_max_m"] for r in rs])), 4),
            "heading_rms_deg_mean": round(float(np.mean([r["heading_rms_deg"] for r in rs])), 3),
            "seg_end_pos_err_m_worst": round(float(np.nanmax([r["seg_end_pos_err_max_m"] for r in rs])), 4),
            "seg_end_heading_err_deg_worst": round(float(np.nanmax([r["seg_end_heading_err_max_deg"] for r in rs])), 3),
            "steer_rate_rms_mean": round(float(np.mean([r["steer_rate_rms_rad_s"] for r in rs])), 4),
        })
    return out


# ---- 그림 (matplotlib, 화면 없이) ----
_TEXT = "#191919"
_TEXT2 = "#666666"
_GRID = "#e6e6e6"
SERIES = {
    "pure_pursuit": ("#257de0", "Pure Pursuit"), "stanley": ("#f47230", "Stanley"), "lqi": ("#00b894", "LQI"),
    "mpc": ("#f2a600", "MPC"), "stanley_dock": ("#f47230", "Stanley+도킹"), "lqi_dock": ("#00b894", "LQI+도킹"),
    "mpc_dock": ("#f2a600", "MPC+도킹"),
}

def series_style(name: str):
    """(색, 이름, 선 모양). 색은 기준 제어기 (Pure Pursuit 파랑 · Stanley 주황 · LQI 청록 · MPC 노랑), 도킹 · G2 · ILC 는 같은 색의 점선."""
    if name in SERIES:
        color, label = SERIES[name]
    else:
        base = name.split("+")[0].replace("_dock", "").replace("_i", "").replace("_nod", "")
        color, _ = SERIES.get(base, ("#666666", name))
        label = name
    dashed = any(k in name for k in ("_dock", "+g2", "+ilc", "_i", "_nod"))
    return color, label, ((0, (5, 2)) if dashed else "-")

_KOREAN_FONTS = ("Noto Sans CJK KR", "Noto Sans CJK JP", "NanumGothic", "Noto Sans KR", "UnDotum")


def _pyplot():
    """화면 없는 matplotlib + 한글 글꼴 (있으면)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    names = {f.name for f in font_manager.fontManager.ttflist}
    for fam in _KOREAN_FONTS:
        if fam in names:
            plt.rcParams["font.family"] = fam
            break
    plt.rcParams["axes.unicode_minus"] = False
    return plt


def _style(ax):
    ax.grid(True, color=_GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    for sp in ("left", "bottom"):
        ax.spines[sp].set_color(_TEXT2)
    ax.tick_params(colors=_TEXT2, labelsize=8)
    ax.xaxis.label.set_color(_TEXT2)
    ax.yaxis.label.set_color(_TEXT2)
    ax.title.set_color(_TEXT)


def plot_path(out_png: Path, traj: Trajectory, runs: Dict[str, Dict], geom: ForkliftGeometry, title_note: str = "") -> None:
    plt = _pyplot()

    fig, axes = plt.subplots(2, 2, figsize=(13, 9), dpi=110)
    ax_xy, ax_cte, ax_hd, ax_st = axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]
    ax_xy.plot(traj.x, traj.y, color=_TEXT2, linestyle=(0, (4, 3)), linewidth=1.4, label="기준 경로 (P)")
    for wx, wy, wh in traj.waypoints:
        ax_xy.annotate("", xy=(wx + 0.9 * math.cos(wh), wy + 0.9 * math.sin(wh)), xytext=(wx, wy),
                       arrowprops=dict(arrowstyle="-|>", color=_TEXT2, lw=1.0))
    for ctrl, run in runs.items():
        color, label, ls = series_style(ctrl)
        log, err = run["log"], run["err"]
        ax_xy.plot(log["x"], log["y"], color=color, linewidth=1.6, label=label, linestyle=ls)
        tr = log["phase"] == TRACK
        ax_cte.plot(np.where(tr, err["s"], np.nan), np.where(tr, err["cte"] * 100.0, np.nan), color=color, linewidth=1.6, label=label, linestyle=ls)
        ax_hd.plot(np.where(tr, err["s"], np.nan), np.where(tr, np.degrees(err["heading_err"]), np.nan), color=color, linewidth=1.6, label=label, linestyle=ls)
        ax_st.plot(log["t"], np.degrees(log["steer_cmd"]), color=color, linewidth=1.6, label=label, linestyle=ls)
    sx, sy, sh = traj.start_pose()
    ax_xy.plot([sx], [sy], marker="o", markersize=8, color=_TEXT, markeredgecolor="white", markeredgewidth=2, linestyle="none")
    ax_xy.annotate("출발", (sx, sy), textcoords="offset points", xytext=(6, -12), fontsize=8, color=_TEXT2)
    gx, gy, _ = traj.goal_pose()
    ax_xy.plot([gx], [gy], marker="s", markersize=8, color=_TEXT, markeredgecolor="white", markeredgewidth=2, linestyle="none")
    ax_xy.annotate("끝", (gx, gy), textcoords="offset points", xytext=(6, 6), fontsize=8, color=_TEXT2)
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.set_xlabel("x (m)"); ax_xy.set_ylabel("y (m)")
    ax_xy.set_title("경로 (화살표 = 웨이포인트의 지게차 방향)", fontsize=10, loc="left")
    ax_xy.legend(fontsize=8, frameon=False, labelcolor=_TEXT)
    ax_cte.axhline(0.0, color=_TEXT2, linewidth=0.8)
    ax_cte.set_xlabel("경로 위치 s (m)"); ax_cte.set_ylabel("옆 오차 (cm, 왼쪽 +)")
    ax_cte.set_title("기준점 P 의 옆 오차 (추종 구간)", fontsize=10, loc="left")
    ax_cte.legend(fontsize=8, frameon=False, labelcolor=_TEXT)
    ax_hd.axhline(0.0, color=_TEXT2, linewidth=0.8)
    ax_hd.set_xlabel("경로 위치 s (m)"); ax_hd.set_ylabel("방향 오차 (도)")
    ax_hd.set_title("지게차 방향 오차 (추종 구간)", fontsize=10, loc="left")
    ax_hd.legend(fontsize=8, frameon=False, labelcolor=_TEXT)
    lim = math.degrees(geom.steer_limit_rad)
    for yv in (lim, -lim):
        ax_st.axhline(yv, color=_TEXT2, linewidth=0.8, linestyle=(0, (2, 2)))
    ax_st.annotate("조향 한계", (0, lim), textcoords="offset points", xytext=(2, 3), fontsize=8, color=_TEXT2)
    ax_st.set_xlabel("시간 (s)"); ax_st.set_ylabel("조향 명령 (도)")
    ax_st.set_title("조향 명령", fontsize=10, loc="left")
    ax_st.legend(fontsize=8, frameon=False, labelcolor=_TEXT)
    for ax in axes.flat:
        _style(ax)
    fig.suptitle(f"{traj.name}  ({traj.length:.1f} m, 구간 {len(traj.segment_ranges)}){'  ' + title_note if title_note else ''}",
                 fontsize=12, color=_TEXT, x=0.01, ha="left")
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)


def plot_overview(out_png: Path, rows: Sequence[Dict], title_note: str = "") -> None:
    plt = _pyplot()

    paths = list(dict.fromkeys(r["path"] for r in rows))
    ctrls = list(dict.fromkeys(r["controller"] for r in rows))
    metrics = (("cte_rms_m", 100.0, "옆 오차 RMS (cm)"), ("cte_max_m", 100.0, "옆 오차 최대 (cm)"),
               ("heading_rms_deg", 1.0, "방향 오차 RMS (도)"), ("seg_end_pos_err_max_m", 100.0, "구간 끝 위치 오차 (cm)"))
    fig, axes = plt.subplots(len(metrics), 1, figsize=(max(8, 1.3 * len(paths) + 3), 2.6 * len(metrics)), dpi=110, sharex=True)
    x = np.arange(len(paths))
    width = min(0.36, 0.8 / max(1, len(ctrls)))
    for ax, (key, scale, label) in zip(axes, metrics):
        for j, ctrl in enumerate(ctrls):
            color, name, ls = series_style(ctrl)
            vals = []
            for p in paths:
                r = next((r for r in rows if r["path"] == p and r["controller"] == ctrl), None)
                v = r.get(key) if r and r["completed"] else float("nan")
                vals.append(float(v) * scale if v is not None else float("nan"))
            pos = x + (j - (len(ctrls) - 1) / 2) * (width + 0.02)
            ax.bar(pos, vals, width=width, color=color, label=name, edgecolor="white", linewidth=1.0,
                   hatch=None if ls == "-" else "////")
            for px_, v in zip(pos, vals):
                if np.isfinite(v):
                    ax.annotate(f"{v:.1f}", (px_, v), textcoords="offset points", xytext=(0, 2), ha="center", fontsize=7, color=_TEXT2)
        ax.set_ylabel(label, fontsize=9)
        _style(ax)
    axes[0].legend(fontsize=8, frameon=False, labelcolor=_TEXT, ncol=len(ctrls), loc="upper left")
    axes[-1].set_xticks(x)
    axes[-1].set_xticklabels(paths, rotation=0, fontsize=8)
    fig.suptitle(f"경로별 비교 (완주한 주행, 정착 뒤){'  ' + title_note if title_note else ''}", fontsize=12, color=_TEXT, x=0.01, ha="left")
    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)


def evaluation_settings(cfg: Dict) -> Dict:
    ev = cfg.get("evaluation") or {}
    so = cfg.get("start_offset") or {}
    return {
        "settle_m": float(ev.get("settle_m", 3.0)),
        "cte_ok_m": float(ev.get("cte_ok_m", 0.10)),
        "heading_ok_deg": float(ev.get("heading_ok_deg", 3.0)),
        "timeout_factor": float(ev.get("timeout_factor", 3.0)),
        "timeout_extra_s": float(ev.get("timeout_extra_s", 20.0)),
        "start_lateral_m": float(so.get("lateral_m", 0.3)),
        "start_heading_deg": float(so.get("heading_deg", 5.0)),
    }
