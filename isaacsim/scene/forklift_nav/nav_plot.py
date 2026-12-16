"""지도 + 격자 + 계획 경로 + 차체 외곽 + 실제 자취 그림 (matplotlib, 화면 없이)."""
from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Optional

import numpy as np

from forklift_b.path_tracking.tracking_eval import _pyplot
from forklift_nav.occupancy import Footprint, OccupancyGrid

TEXT, TEXT2 = "#191919", "#666666"
C_FWD, C_REV, C_ACT = "#257de0", "#f47230", "#00b894"
C_WALL, C_ADDED, C_KEEP = (0.40, 0.40, 0.40), (0.925, 0.275, 0.278), (0.92, 0.92, 0.92)


def _background(amr: OccupancyGrid, grid: OccupancyGrid, keep_out_m: float) -> np.ndarray:
    img = np.ones(grid.occ.shape + (3,))
    clr = grid.distance_field()
    img[(clr < keep_out_m) & ~grid.occ] = C_KEEP
    img[amr.occ] = C_WALL
    img[grid.occ & ~amr.occ] = C_ADDED
    return img


def _footprint_patch(ax, fp: Footprint, pose, **kw):
    from matplotlib.patches import Polygon

    pts = fp.corners(pose[0], pose[1], pose[2], margin=0.0)
    ax.add_patch(Polygon(pts[:4], closed=True, fill=False, **kw))
    # 포크 쪽 표시 (앞 변 가운데 -> 방향)
    fx = pose[0] + fp.front_m * math.cos(pose[2])
    fy = pose[1] + fp.front_m * math.sin(pose[2])
    ax.plot([pose[0], fx], [pose[1], fy], color=kw.get("edgecolor", TEXT), linewidth=kw.get("linewidth", 1.0) * 0.8)


def plot_nav(out_png: Path, amr: OccupancyGrid, grid: OccupancyGrid, plan, fp: Footprint, *, traj=None, log=None,
             dock: Optional[Dict] = None, start=None, title: str = "", grid_res: float = 0.25, footprint_every_m: float = 1.5) -> None:
    plt = _pyplot()
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    fig, (ax_all, ax_z) = plt.subplots(1, 2, figsize=(17, 7.6), dpi=110, gridspec_kw={"width_ratios": [1.45, 1.0]})
    x0, y0, x1, y1 = grid.bounds
    img = _background(amr, grid, fp.half_width_eff)
    dense = plan.dense if plan is not None and plan.found else np.zeros((0, 4))
    for ax in (ax_all, ax_z):
        ax.imshow(img, origin="lower", extent=[x0, x1, y0, y1], interpolation="nearest")
        if dense.shape[0]:
            for d, col in ((1, C_FWD), (-1, C_REV)):
                m = dense[:, 3] == d
                if np.any(m):
                    xs = np.where(m, dense[:, 0], np.nan)
                    ys = np.where(m, dense[:, 1], np.nan)
                    ax.plot(xs, ys, color=col, linewidth=1.8)
        if traj is not None:
            lo, hi = traj.segment_ranges[-1]
            ax.plot(traj.x[lo:], traj.y[lo:], color=C_FWD, linewidth=1.8)
        if log is not None:
            ax.plot(log["x"], log["y"], color=C_ACT, linewidth=1.6)
        if start is not None:
            _footprint_patch(ax, fp, start, edgecolor=TEXT, linewidth=1.6)
        if dock is not None:
            _footprint_patch(ax, fp, dock["pre_dock"], edgecolor=TEXT, linewidth=1.2, linestyle=(0, (3, 2)))
            ax.plot([dock["pallet_xy"][0]], [dock["pallet_xy"][1]], marker="s", markersize=7, color=TEXT,
                    markeredgecolor="white", markeredgewidth=1.5, linestyle="none")
    # 확대: 계획 경로 둘레, 계획 격자 (xy_res) 와 1 m 격자, 차체 외곽
    pts = [dense[:, :2]] if dense.shape[0] else []
    if log is not None:
        pts.append(np.stack([log["x"], log["y"]], 1))
    if start is not None:
        pts.append(np.array([start[:2]]))
    if dock is not None:
        pts.append(np.array([dock["pallet_xy"]]))
    allp = np.concatenate(pts, 0) if pts else np.array([[x0, y0], [x1, y1]])
    zx0, zy0 = allp.min(0) - 3.0
    zx1, zy1 = allp.max(0) + 3.0
    span = max(zx1 - zx0, zy1 - zy0)
    cxm, cym = 0.5 * (zx0 + zx1), 0.5 * (zy0 + zy1)
    ax_z.set_xlim(cxm - span / 2, cxm + span / 2)
    ax_z.set_ylim(cym - span / 2, cym + span / 2)
    fine = grid_res if span <= 30 else 1.0
    for v in np.arange(math.floor((cxm - span / 2) / fine) * fine, cxm + span / 2, fine):
        ax_z.axvline(v, color="#d0d0d0" if abs(v - round(v)) > 1e-6 else "#a8a8a8", linewidth=0.3 if abs(v - round(v)) > 1e-6 else 0.6, zorder=0.5)
    for v in np.arange(math.floor((cym - span / 2) / fine) * fine, cym + span / 2, fine):
        ax_z.axhline(v, color="#d0d0d0" if abs(v - round(v)) > 1e-6 else "#a8a8a8", linewidth=0.3 if abs(v - round(v)) > 1e-6 else 0.6, zorder=0.5)
    if traj is not None:
        next_s = 0.0
        for i in range(traj.n):
            if traj.s[i] >= next_s:
                _footprint_patch(ax_z, fp, (traj.x[i], traj.y[i], traj.heading[i]), edgecolor=TEXT2, linewidth=0.6)
                next_s = traj.s[i] + footprint_every_m
    for v in np.arange(0, x1 + 1e-6, 1.0):
        ax_all.axvline(v, color="#c8c8c8", linewidth=0.3, zorder=0.5)
    for v in np.arange(0, y1 + 1e-6, 1.0):
        ax_all.axhline(v, color="#c8c8c8", linewidth=0.3, zorder=0.5)
    ax_all.add_patch(__import__("matplotlib.patches", fromlist=["Rectangle"]).Rectangle(
        (cxm - span / 2, cym - span / 2), span, span, fill=False, edgecolor=TEXT2, linewidth=0.8, linestyle=(0, (2, 2))))
    ax_all.set_xlim(x0, x1); ax_all.set_ylim(y0, y1)
    for ax in (ax_all, ax_z):
        ax.set_aspect("equal")
        ax.tick_params(colors=TEXT2, labelsize=8)
        ax.set_xlabel("x (m)", color=TEXT2); ax.set_ylabel("y (m)", color=TEXT2)
        for sp in ax.spines.values():
            sp.set_color("#c8c8c8")
    ax_all.set_title("AMR 지도 전체 (1 m 격자)", fontsize=10, loc="left", color=TEXT)
    ax_z.set_title(f"확대 ({'%.2f m' % fine} 격자 = 계획 격자, 회색 사각형 = 차체 외곽 {footprint_every_m:.1f} m 마다)", fontsize=10, loc="left", color=TEXT)
    handles = [Patch(color=C_WALL, label="AMR 지도 장애물"), Patch(color=C_ADDED, label="AMR 지도에 없는 장면 장애물"),
               Patch(color=C_KEEP, label="차 폭 때문에 지날 수 없는 곳"),
               Line2D([], [], color=C_FWD, lw=1.8, label="계획 (전진)"), Line2D([], [], color=C_REV, lw=1.8, label="계획 (후진)")]
    if log is not None:
        handles.append(Line2D([], [], color=C_ACT, lw=1.6, label="실제 P 자취"))
    handles.append(Line2D([], [], color=TEXT, lw=1.4, label="출발 차체 / 진입 자세(점선)"))
    ax_z.legend(handles=handles, fontsize=8, frameon=True, facecolor="white", edgecolor="#e6e6e6", loc="upper left", bbox_to_anchor=(1.01, 1.0))
    fig.suptitle(title, fontsize=12, color=TEXT, x=0.01, ha="left")
    fig.tight_layout()
    Path(out_png).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)


def plot_speed(out_png: Path, log: Dict, geom_limit_rad: float, title: str = "") -> None:
    plt = _pyplot()
    fig, (a, b) = plt.subplots(2, 1, figsize=(11, 6), dpi=110, sharex=True)
    a.plot(log["t"], log["v_cmd"], color="#666666", linewidth=1.4, linestyle=(0, (4, 3)), label="기준 속도")
    a.plot(log["t"], log["v"], color=C_FWD, linewidth=1.6, label="잰 속도 (P)")
    a.set_ylabel("속도 (m/s, 포크 쪽 +)")
    a.legend(fontsize=8, frameon=False)
    b.plot(log["t"], np.degrees(log["steer_cmd"]), color="#666666", linewidth=1.4, linestyle=(0, (4, 3)), label="조향 명령")
    b.plot(log["t"], np.degrees(log["steer"]), color=C_REV, linewidth=1.6, label="조향 관절")
    for yv in (math.degrees(geom_limit_rad), -math.degrees(geom_limit_rad)):
        b.axhline(yv, color="#9c9c9c", linewidth=0.8, linestyle=(0, (2, 2)))
    b.set_ylabel("조향 (도)"); b.set_xlabel("시간 (s)")
    b.legend(fontsize=8, frameon=False)
    for ax in (a, b):
        ax.grid(True, color="#e6e6e6", linewidth=0.8)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
    fig.suptitle(title, fontsize=11, x=0.01, ha="left")
    fig.tight_layout()
    Path(out_png).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, facecolor="white")
    plt.close(fig)
