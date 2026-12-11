#!/usr/bin/env python3
"""Generate clean & route 2D CAD floorplan PNGs from `isaacsim/scene/facility/config/facility_zones.yaml`."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.patches as patches
from matplotlib.lines import Line2D
import matplotlib.pyplot as plt
import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[1]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from facility.layout_spec import (
    FACILITY_DIR,
    compute_facility_walls,
    load_facility_config,
    validate_facility_layout,
)


def _configure_korean_font() -> None:
    loaded_name = None
    for cand in (
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
    ):
        if Path(cand).is_file():
            fm.fontManager.addfont(cand)
            if loaded_name is None:
                loaded_name = fm.FontProperties(fname=cand).get_name()
    if loaded_name:
        plt.rcParams["font.family"] = loaded_name
    plt.rcParams["axes.unicode_minus"] = False


def _draw_arrow_polyline(ax, pts, color: str, lw: float = 2.4, ls: str = "-", alpha: float = 0.92, zorder: int = 8, head_len: float = 0.45, segment_arrows: bool = True, end_arrow: bool = True) -> None:
    ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, linewidth=lw, linestyle=ls, alpha=alpha, zorder=zorder, solid_capstyle="round")
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dist = float(np.hypot(x1 - x0, y1 - y0))
        if dist < 0.30:
            continue
        is_last = i == len(pts) - 2
        dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
        if segment_arrows and dist >= 1.6 and not is_last:
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            ax.annotate("", xy=(mx + dx * 0.25, my + dy * 0.25), xytext=(mx - dx * 0.25, my - dy * 0.25),
                        arrowprops=dict(arrowstyle="-|>,head_length=0.55,head_width=0.32", color=color, lw=lw * 0.85, alpha=alpha), zorder=zorder + 1)
        if is_last and end_arrow:
            ax.annotate("", xy=(x1, y1), xytext=(x1 - dx * min(head_len, dist * 0.45), y1 - dy * min(head_len, dist * 0.45)),
                        arrowprops=dict(arrowstyle="-|>,head_length=0.65,head_width=0.38", color=color, lw=lw * 0.9, alpha=alpha), zorder=zorder + 1)


def _draw_floor_marking_pad(ax, cx: float, cy: float, w: float, h: float, label: str, edge: str, fill: str, text_col: str, muted: bool = False):
    ax.add_patch(patches.Rectangle((cx - w / 2 - 0.08, cy - h / 2 - 0.08), w + 0.16, h + 0.16, facecolor="none", edgecolor="#F59E0B", lw=1.45, ls="--", zorder=3))
    ax.add_patch(patches.Rectangle((cx - w / 2, cy - h / 2), w, h, facecolor=fill, edgecolor=edge, lw=1.4, alpha=0.72 if muted else 0.94, zorder=4))
    ax.text(cx, cy, label, ha="center", va="center", fontsize=6.8, fontweight="bold", color=text_col, zorder=6)


def _draw_base(ax, cfg: dict, metrics: dict, muted: bool = False) -> None:
    fac = cfg["facility"]
    b = fac["bounds_m"]
    x_min, x_max, y_min, y_max = float(b["x_min"]), float(b["x_max"]), float(b["y_min"]), float(b["y_max"])
    cx_central = float(fac["central_wall_x_m"])
    cy_div = float(fac["storage_divider_y_m"])

    enc = cfg["enclosures"]
    gates = cfg["gates"]
    conv = cfg["conveyors"]
    pz = cfg["pallet_zones"]
    pl = cfg["pallet_lanes"]
    cells = cfg["cells"]
    zones = cfg["storage_zones"]
    robots = cfg["robots"]

    bg_alpha = 0.55 if muted else 0.85
    ax.add_patch(patches.Rectangle((x_min, y_min), cx_central - x_min, y_max - y_min, facecolor="#F3F5F8", edgecolor="none", zorder=0))
    ax.add_patch(patches.Rectangle((cx_central, cy_div), x_max - cx_central, y_max - cy_div, facecolor="#EBF5EE", edgecolor="none", alpha=bg_alpha, zorder=0))
    ax.add_patch(patches.Rectangle((cx_central, y_min), x_max - cx_central, cy_div - y_min, facecolor="#FDF0EE", edgecolor="none", alpha=bg_alpha, zorder=0))

    for gx in range(int(x_min), int(x_max) + 1):
        ax.plot([gx, gx], [y_min, y_max], color="#CBD5E1", lw=0.45, alpha=0.55, zorder=1)
    for gy in range(int(y_min), int(y_max) + 1):
        ax.plot([x_min, x_max], [gy, gy], color="#CBD5E1", lw=0.45, alpha=0.55, zorder=1)

    db = enc["decon_booth"]["rect_xy"]
    hc = enc["overpack_hot_cell"]["rect_xy"]
    pa = enc["patrol_airlock"]["rect_xy"]
    ax.add_patch(patches.Rectangle((db[0], db[1]), db[2] - db[0], db[3] - db[1], facecolor="#DBEAFE", edgecolor="#2563EB", lw=1.4, alpha=0.65 if muted else 0.85, zorder=2))
    ax.add_patch(patches.Rectangle((hc[0], hc[1]), hc[2] - hc[0], hc[3] - hc[1], facecolor="#FEE2E2", edgecolor="#DC2626", lw=1.5, alpha=0.65 if muted else 0.85, zorder=2))
    ax.add_patch(patches.Rectangle((pa[0], pa[1]), pa[2] - pa[0], pa[3] - pa[1], facecolor="#FEF3C7", edgecolor="#D97706", lw=1.4, alpha=0.75, zorder=2))

    for rect, label, fc, ec in [
        (conv["intake_mainline"]["tunnel_rect_xy"], "반입 차폐 터널\n(Intake)", "#E2E8F0", "#475569"),
        (pl["south_overpack_lane"]["tunnel_rect_xy"], "남측 320L\n오버팩 공급", "#FEE2E2", "#B91C1C"),
    ]:
        ax.add_patch(patches.Rectangle((rect[0], rect[1]), rect[2] - rect[0], rect[3] - rect[1], facecolor=fc, edgecolor=ec, lw=1.2, ls="--", zorder=2))
        ax.text((rect[0] + rect[2]) / 2.0, (rect[1] + rect[3]) / 2.0, label, ha="center", va="center", fontsize=7.5, fontweight="bold", color=ec, zorder=6)

    belt_col = "#94A3B8" if muted else "#64748B"
    belt_fill = "#E2E8F0" if muted else "#CBD5E1"
    pickup_x = float(conv["intake_mainline"]["clean_pickup_xy"][0])
    ax.add_patch(patches.Rectangle((0.40, 14.11), pickup_x + 0.0, 0.88, facecolor=belt_fill, edgecolor=belt_col, lw=1.0, zorder=3))
    ax.add_patch(patches.Rectangle((2.71, 2.06), 0.88, 12.49, facecolor="#FECACA", edgecolor="#B91C1C", lw=1.0, ls="--", alpha=0.55 if muted else 0.78, zorder=3))
    ax.add_patch(patches.Rectangle((2.71, 2.06), 4.49, 0.88, facecolor="#FECACA", edgecolor="#B91C1C", lw=1.0, ls="--", alpha=0.55 if muted else 0.78, zorder=3))
    ax.add_patch(patches.Rectangle((4.65, 8.50), 0.80, 5.61, facecolor=belt_fill, edgecolor=belt_col, lw=0.9, zorder=3))
    ax.add_patch(patches.Rectangle((6.05, 8.50), 0.80, 5.61, facecolor="#CCFBF1", edgecolor="#0D9488", lw=0.9, zorder=3))
    ax.add_patch(patches.Rectangle((9.50, 0.40), 1.40, 4.10, facecolor="#FEF2F2", edgecolor="#F87171", lw=0.9, ls=":", zorder=2))
    ax.add_patch(patches.Rectangle((9.50, 3.10), 3.80, 1.40, facecolor="#FEF2F2", edgecolor="#F87171", lw=0.9, ls=":", zorder=2))

    sc_x, sc_y = conv["intake_mainline"]["scanner_xy"]
    ax.add_patch(patches.Rectangle((sc_x - 0.45, sc_y - 0.62), 0.90, 1.24, facecolor="#FDE68A", edgecolor="#B45309", lw=1.2, zorder=4))
    if not muted:
        ax.text(sc_x, sc_y + 0.95, "방사선·외관\n스캐너", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#92400E", zorder=7)
    for idx, txy in enumerate(enc["decon_booth"]["tanks_xy"], 1):
        ax.add_patch(patches.Circle(txy, 0.52, facecolor="#BAE6FD", edgecolor="#0369A1", lw=1.2, zorder=4))
        ax.text(txy[0], txy[1], f"T{idx}", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#0C4A6E", zorder=6)
    if not muted:
        ax.text(1.55, 4.35, "제염수 탱크\n(T1/T2)", ha="center", va="top", fontsize=7.0, color="#0369A1", zorder=6)

    pw, ph = [float(v) for v in pz["pallet_size_m"]]
    _draw_floor_marking_pad(ax, *pz["load_a"]["center_xy"], pw, ph, "Load A (7시)\n중준위 2×2\n바닥 마킹칸", "#1D4ED8", "#DBEAFE", "#1E3A8A", muted=muted)
    _draw_floor_marking_pad(ax, *pz["load_b"]["center_xy"], pw, ph, "Load B (5시)\n저준위 2×2\n바닥 마킹칸", "#1D4ED8", "#DBEAFE", "#1E3A8A", muted=muted)
    _draw_floor_marking_pad(ax, *pz["buffer_a"]["center_xy"], pw, ph, "임시 거치 A\n(직선 후진\n0.70m)", "#0F766E", "#CCFBF1", "#134E4A", muted=muted)
    _draw_floor_marking_pad(ax, *pz["buffer_b"]["center_xy"], pw, ph, "임시 거치 B\n(직선 후진\n0.70m)", "#0F766E", "#CCFBF1", "#134E4A", muted=muted)
    _draw_floor_marking_pad(ax, *pz["empty_pallet_stack"]["center_xy"], pw, ph, "빈 팔레트\n보충 스택\n(Empty)", "#B45309", "#FEF3C7", "#78350F", muted=muted)

    for (dx, dy), w, h, lbl, fc, ec in [
        (enc["overpack_hot_cell"]["overpack_load_xy"], 1.12, 1.12, "320L\nLoad", "#FECACA", "#991B1B"),
        (enc["overpack_hot_cell"]["sealed_exit_dock_xy"], 1.12, 1.12, "320L\nExit Dock", "#FCA5A5", "#991B1B"),
        (enc["overpack_hot_cell"]["lid_magazine_xy"], 0.90, 0.90, "Lid\nMag", "#FDE68A", "#92400E"),
    ]:
        ax.add_patch(patches.Rectangle((dx - w / 2, dy - h / 2), w, h, facecolor=fc, edgecolor=ec, lw=1.15, alpha=0.85 if muted else 0.95, zorder=4))
        ax.text(dx, dy, lbl, ha="center", va="center", fontsize=6.6, fontweight="bold", color=ec, zorder=6)

    tt = enc["decon_booth"]["turntable_xy"]
    ax.add_patch(patches.Circle(tt, 0.56, facecolor="#93C5FD", edgecolor="#1D4ED8", lw=1.2, zorder=4))
    ax.text(tt[0] + 0.10, tt[1] - 0.78, "턴테이블", ha="center", va="top", fontsize=7.0, fontweight="bold", color="#1E3A8A", zorder=6)

    zone_styles = {
        "A": ("Bay A (중준위)", "#BBF7D0", "#15803D", "#14532D"),
        "B": ("Bay B (저준위)", "#DCFCE7", "#16A34A", "#14532D"),
        "Q1": ("Q1 (1차 격리)", "#FECACA", "#DC2626", "#7F1D1D"),
        "Q2": ("Q2 (예비 격리)", "#FED7AA", "#EA580C", "#7C2D12"),
    }
    for zid, zspec in zones.items():
        title, fc, ec, tc = zone_styles[zid]
        slots = zspec["slots_xy"]
        sz = 1.28 if zid in ("A", "B") else 1.08
        xs, ys = [s[0] for s in slots], [s[1] for s in slots]
        pad = sz / 2.0 + 0.22
        ax.add_patch(patches.Rectangle((min(xs) - pad, min(ys) - pad), (max(xs) - min(xs)) + 2 * pad, (max(ys) - min(ys)) + 2 * pad, facecolor="none", edgecolor=ec, lw=1.1, ls="--", alpha=0.75, zorder=3))
        ax.text((min(xs) + max(xs)) / 2.0, max(ys) + pad + 0.12, title, ha="center", va="bottom", fontsize=8.0, fontweight="bold", color=tc, zorder=6)
        for idx, (sx, sy) in enumerate(slots, 1):
            ax.add_patch(patches.Rectangle((sx - sz / 2, sy - sz / 2), sz, sz, facecolor=fc, edgecolor=ec, lw=1.0, alpha=0.72 if muted else 0.92, zorder=4))
            ax.text(sx, sy, f"{zid}-{idx}", ha="center", va="center", fontsize=6.8, fontweight="bold", color=tc, zorder=6)

    # Exact walls from layout_spec.compute_facility_walls
    for wb in compute_facility_walls(cfg):
        if (wb.cz - wb.sz / 2.0) > 0.5:
            continue
        if wb.material == "glass_booth":
            fc, ec = "#38BDF8", "#0284C7"
        elif wb.material == "steel_carbon":
            fc, ec = "#475569", "#1E293B"
        else:
            fc, ec = "#334155", "#0F172A"
        ax.add_patch(patches.Rectangle((wb.cx - wb.sx / 2.0, wb.cy - wb.sy / 2.0), wb.sx, wb.sy, facecolor=fc, edgecolor=ec, lw=0.6, zorder=5))

    for gid, (col, lbl) in {
        "clean_auto_door": ("#10B981", "청정 자동문\n(ISO 13849+RPM)"),
        "quarantine_auto_door": ("#EF4444", "격리 자동문\n(3초 바퀴제염)"),
        "patrol_airlock_north": ("#F59E0B", ""),
        "patrol_airlock_south": ("#F59E0B", ""),
        "hotcell_exit_airlock": ("#DC2626", "핫셀 출구\n에어락"),
    }.items():
        g = gates[gid]
        gx, gy, w = float(g["center_xy"][0]), float(g["center_xy"][1]), float(g["width_m"])
        if g["axis"] == "y":
            ax.plot([gx, gx], [gy - w / 2, gy + w / 2], color=col, lw=4.5, solid_capstyle="butt", zorder=7)
        else:
            ax.plot([gx - w / 2, gx + w / 2], [gy, gy], color=col, lw=4.5, solid_capstyle="butt", zorder=7)
        if not muted and lbl:
            if gid == "clean_auto_door":
                ax.annotate(lbl, xy=(gx - 0.15, gy), xytext=(gx - 0.85, gy), ha="right", va="center", fontsize=7.2, fontweight="bold", color="#065F46", bbox=dict(boxstyle="round,pad=0.18", fc="#ECFDF5", ec=col, lw=0.8), arrowprops=dict(arrowstyle="->", color=col, lw=0.9), zorder=9)
            elif gid == "quarantine_auto_door":
                ax.annotate(lbl, xy=(gx - 0.15, gy), xytext=(gx - 0.85, gy + 1.55), ha="right", va="center", fontsize=7.2, fontweight="bold", color="#991B1B", bbox=dict(boxstyle="round,pad=0.18", fc="#FEF2F2", ec=col, lw=0.8), arrowprops=dict(arrowstyle="->", color=col, lw=0.9), zorder=9)
            elif gid == "hotcell_exit_airlock":
                ax.text(gx + 0.22, gy + 1.25, lbl, ha="left", va="bottom", fontsize=6.8, fontweight="bold", color="#991B1B", zorder=9)

    for sid in ("decon_intake_shutter", "decon_pass_shutter", "decon_fail_shutter", "bypass_entry_shutter"):
        s = gates[sid]
        sx, sy, sw = float(s["center_xy"][0]), float(s["center_xy"][1]), float(s["width_m"])
        if sid in ("decon_intake_shutter", "decon_pass_shutter"):
            ax.plot([sx - sw / 2, sx + sw / 2], [sy, sy], color="#F97316", lw=3.8, zorder=7)
        else:
            ax.plot([sx, sx], [sy - sw / 2, sy + sw / 2], color="#9333EA", lw=3.8, zorder=7)

    a1 = cells["kuka_1_sorter"]["base_xyz"]
    r1 = float(cells["kuka_1_sorter"]["reach_m"])
    la_xy, lb_xy = pz["load_a"]["center_xy"], pz["load_b"]["center_xy"]
    if not muted:
        ax.add_patch(patches.Circle((a1[0], a1[1]), r1, facecolor="none", edgecolor="#2563EB", lw=1.1, ls=":", alpha=0.75, zorder=4))
        ax.plot([a1[0], la_xy[0]], [a1[1], la_xy[1]], color="#2563EB", lw=0.9, ls="--", alpha=0.55, zorder=5)
        ax.plot([a1[0], lb_xy[0]], [a1[1], lb_xy[1]], color="#2563EB", lw=0.9, ls="--", alpha=0.55, zorder=5)
    ax.add_patch(patches.Circle((a1[0], a1[1]), 0.48, facecolor="#2563EB", edgecolor="#1E3A8A", lw=1.5, zorder=7))
    ax.text(a1[0], a1[1], "ARM\n#1", ha="center", va="center", fontsize=6.8, fontweight="bold", color="white", zorder=8)

    a2 = enc["overpack_hot_cell"]["arm2_base_xyz"]
    r2 = float(cells["kuka_2_overpack"]["reach_m"])
    if not muted:
        ax.add_patch(patches.Circle((a2[0], a2[1]), r2, facecolor="none", edgecolor="#DC2626", lw=1.0, ls=":", alpha=0.65, zorder=4))
    ax.add_patch(patches.Circle((a2[0], a2[1]), 0.48, facecolor="#DC2626", edgecolor="#7F1D1D", lw=1.5, zorder=7))
    ax.text(a2[0], a2[1], "ARM\n#2", ha="center", va="center", fontsize=6.8, fontweight="bold", color="white", zorder=8)

    ur = enc["decon_booth"]["ur10_base_xyz"]
    ax.add_patch(patches.Circle((ur[0], ur[1]), 0.36, facecolor="#0284C7", edgecolor="#0C4A6E", lw=1.3, zorder=7))
    ax.text(ur[0], ur[1] + 0.52, "Decon\nUR10", ha="center", va="bottom", fontsize=6.6, fontweight="bold", color="#0C4A6E", zorder=8)

    fl = robots["forklift_b"]["spawn_xyz"]
    ax.add_patch(patches.FancyBboxPatch((fl[0] - 0.65, fl[1] - 0.45), 1.30, 0.90, boxstyle="round,pad=0.08", facecolor="#F59E0B", edgecolor="#78350F", lw=1.5, zorder=7))
    ax.text(fl[0], fl[1], "Forklift B", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#111827", zorder=8)

    nc = robots["patrol_carter"]["home_safe_xy"]
    qs = robots["patrol_carter"]["q_safe_xy"]
    ax.add_patch(patches.Circle((nc[0], nc[1]), 0.42, facecolor="#06B6D4", edgecolor="#155E75", lw=1.5, zorder=7))
    ax.text(nc[0], nc[1], "NC", ha="center", va="center", fontsize=7.0, fontweight="bold", color="white", zorder=8)
    ax.text(nc[0] + 0.42, nc[1] + 0.72, f"HOME_SAFE\n({nc[0]:.2f}, {nc[1]:.2f})", ha="center", va="bottom", fontsize=6.5, fontweight="bold", color="#155E75", zorder=8)
    ax.add_patch(patches.Circle((qs[0], qs[1]), 0.34, facecolor="#FEF3C7", edgecolor="#B45309", lw=1.4, ls="--", zorder=7))
    ax.text(qs[0], qs[1] - 0.52, f"Q_SAFE\n({qs[0]:.2f}, {qs[1]:.2f})", ha="center", va="top", fontsize=6.5, fontweight="bold", color="#92400E", zorder=8)

    ax.text(24.05, 18.08, "청정 저장고 (Clean Storage · Bay A / B)", ha="center", va="bottom", fontsize=9.8, fontweight="bold", color="#14532D", bbox=dict(boxstyle="round,pad=0.20", fc="#ECFDF5", ec="#16A34A", lw=0.9), zorder=9)
    ax.text(22.65, 7.98, "격리 저장고 (Quarantine · 320L)", ha="center", va="top", fontsize=9.2, fontweight="bold", color="#7F1D1D", zorder=6)
    ax.text(5.55, 8.20, "음압 제염부스 (-25 Pa)", ha="center", va="top", fontsize=8.0, fontweight="bold", color="#1E40AF", zorder=6)
    ax.text(9.40, 7.35, "밀폐 오버팩 핫셀 (-40 Pa)", ha="center", va="top", fontsize=7.8, fontweight="bold", color="#991B1B", zorder=6)
    ax.text(enc["patrol_airlock"]["center_xy"][0], 8.40, "순찰\n에어락\n(3s제염)", ha="center", va="center", fontsize=6.6, fontweight="bold", color="#92400E", zorder=6)
    ax.text(9.0, 18.08, "인수 · 전수검사 · 제염 · 오버팩 작업홀 (West Hall · 18.6m)", ha="center", va="bottom", fontsize=9.6, fontweight="bold", color="#1E293B", bbox=dict(boxstyle="round,pad=0.20", fc="#F1F5F9", ec="#64748B", lw=0.9), zorder=9)

    for (px, py), tag, col in [
        (conv["intake_mainline"]["diverter_1_high_dose_xy"], "[1] 고선량/파손", "#DC2626"),
        (conv["intake_mainline"]["diverter_2_surface_decon_xy"], "[2] 표면오염", "#D97706"),
        (conv["intake_mainline"]["clean_pickup_xy"], "[3] Clean 픽업", "#2563EB"),
    ]:
        ax.plot(px, py, marker="o", markersize=6.5, color=col, markeredgecolor="white", markeredgewidth=1.0, zorder=8)
        ax.text(px, py + 0.68, tag, ha="center", va="bottom", fontsize=7.2, fontweight="bold", color=col, bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=col, lw=0.7, alpha=0.92), zorder=9)

    if not muted:
        ax.annotate("", xy=(10.70, 12.70), xytext=(6.90, 12.70), arrowprops=dict(arrowstyle="<->", color="#D97706", lw=1.15), zorder=8)
        ax.text(8.80, 12.90, f"Load A 서측 보충 공간 {metrics['load_a_west_clearance_m']:.2f}m", ha="center", va="bottom", fontsize=6.9, fontweight="bold", color="#92400E", bbox=dict(boxstyle="round,pad=0.14", fc="#FFFBEB", ec="#D97706", lw=0.7), zorder=9)
        ax.annotate("", xy=(18.35, 12.70), xytext=(14.30, 12.70), arrowprops=dict(arrowstyle="<->", color="#D97706", lw=1.15), zorder=8)
        ax.text(16.32, 12.90, f"Load B 동측 보충 {metrics['load_b_east_clearance_m']:.2f}m", ha="center", va="bottom", fontsize=6.9, fontweight="bold", color="#92400E", bbox=dict(boxstyle="round,pad=0.14", fc="#FFFBEB", ec="#D97706", lw=0.7), zorder=9)
        ax.annotate(
            f"최소 후진 임시 거치 (간격 {metrics['buffer_edge_gap_m']:.2f}m · ARM #1 스윙 외 {metrics['buffer_nearest_arm1_m']:.2f}m)\nLoad A 서측 / Load B 동측에서 막힘없이 빈 팔레트 투입",
            xy=(12.50, 10.70), xytext=(12.50, 8.75), ha="center", va="center", fontsize=6.9, fontweight="bold", color="#134E4A",
            bbox=dict(boxstyle="round,pad=0.20", fc="#F0FDFA", ec="#0F766E", lw=0.9), arrowprops=dict(arrowstyle="->", color="#0F766E", lw=0.9), zorder=10,
        )
        ax.annotate("", xy=(cx_central, 7.20), xytext=(11.55, 7.20), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.15), zorder=8)
        ax.text((cx_central + 11.55) / 2.0, 7.00, f"지게차 중앙 통로 {metrics['forklift_corridor_m']:.2f}m", ha="center", va="top", fontsize=7.4, fontweight="bold", color="#0F172A", bbox=dict(boxstyle="round,pad=0.16", fc="#FFFFFF", ec="#64748B", lw=0.7), zorder=9)
        ax.text(7.20, 4.15, "공유벽\nFAIL 직결", ha="center", va="center", fontsize=6.5, fontweight="bold", color="#6B21A8", bbox=dict(boxstyle="round,pad=0.14", fc="#FAF5FF", ec="#9333EA", lw=0.7), zorder=9)
        ax.annotate("", xy=(x_max, -1.95), xytext=(x_min, -1.95), arrowprops=dict(arrowstyle="<->", color="#334155", lw=1.2))
        ax.text(x_max / 2.0, -2.12, f"시설 전체 폭 {x_max:.2f} m (서측 작업홀 {cx_central:.2f} m + 동측 저장고 {x_max - cx_central:.2f} m)", ha="center", va="top", fontsize=8.5, fontweight="bold", color="#1E293B")
        ax.annotate("", xy=(x_max + 0.95, y_max), xytext=(x_max + 0.95, y_min), arrowprops=dict(arrowstyle="<->", color="#334155", lw=1.2))
        ax.text(x_max + 1.25, y_max / 2.0, f"전체 깊이 {y_max:.2f} m", ha="left", va="center", rotation=90, fontsize=8.5, fontweight="bold", color="#1E293B")

    ax.set_xlim(-2.2, x_max + 2.0)
    ax.set_ylim(-2.6, 19.3)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X 좌표 (m, /map 프레임)", fontsize=9.0, fontweight="bold", color="#334155")
    ax.set_ylabel("Y 좌표 (m, /map 프레임)", fontsize=9.0, fontweight="bold", color="#334155")
    ax.tick_params(labelsize=8, colors="#475569")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)


def render_clean(cfg: dict, metrics: dict, out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(18.2, 11.2), dpi=200)
    fig.patch.set_facecolor("white")
    _draw_base(ax, cfg, metrics, muted=False)
    ax.set_title("방사성 폐기물 시설 기본 평면도 (29.5m × 17.8m · Load A/B 7시·5시 & 0.70m 남쪽 임시 거치)", fontsize=14.0, fontweight="bold", color="#0F172A", pad=14)
    legend_handles = [
        patches.Patch(facecolor="#DBEAFE", edgecolor="#1D4ED8", label="Load A (7시) / Load B (5시) 바닥 마킹칸 (1.3×1.3m)"),
        patches.Patch(facecolor="#CCFBF1", edgecolor="#0F766E", label="임시 거치 A/B (Load 바로 남쪽 0.70m, ARM #1 스윙 외)"),
        patches.Patch(facecolor="#FEF3C7", edgecolor="#B45309", label="빈 팔레트 보충 스택 (청정 구역 북동 코너)"),
        patches.Patch(facecolor="#334155", edgecolor="#0F172A", label="콘크리트 차폐벽 (북측 벽 밀폐 · 터널 제거)"),
        Line2D([0], [0], color="#10B981", lw=4, label="청정 자동문 (ISO 13849 + RPM)"),
        Line2D([0], [0], color="#EF4444", lw=4, label="격리 자동문 (3초 바퀴제염) / 핫셀 출구 에어락"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#2563EB", markersize=9, label="ARM #1 (12.50, 14.55 · 리치 2.80m)"),
        Line2D([0], [0], marker="s", color="w", markerfacecolor="#F59E0B", markersize=9, label="단일 무인 지게차 (Forklift B)"),
    ]
    ax.legend(handles=legend_handles, loc="upper center", bbox_to_anchor=(0.5, -0.055), ncol=4, fontsize=8.0, frameon=True, facecolor="#F8FAFC", edgecolor="#CBD5E1")
    plt.tight_layout(rect=[0.0, 0.06, 1.0, 0.98])
    fig.savefig(out_path, dpi=200)
    plt.close(fig)


def render_routes(cfg: dict, metrics: dict, out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(18.2, 11.4), dpi=200)
    fig.patch.set_facecolor("white")
    _draw_base(ax, cfg, metrics, muted=True)

    conv = cfg["conveyors"]
    pl = cfg["pallet_lanes"]
    enc = cfg["enclosures"]
    robots = cfg["robots"]
    pickup_xy = tuple(conv["intake_mainline"]["clean_pickup_xy"])
    a1 = cfg["cells"]["kuka_1_sorter"]["base_xyz"]

    _draw_arrow_polyline(ax, [tuple(conv["intake_mainline"]["spawn_xy"]), tuple(conv["intake_mainline"]["diverter_1_high_dose_xy"])], color="#334155", lw=2.8, zorder=10)
    _draw_arrow_polyline(ax, [tuple(p) for p in conv["enclosed_bypass_tunnel"]["waypoints_xy"]] + [(10.20, 2.50), (10.20, 3.25)], color="#DC2626", lw=2.5, zorder=10)
    _draw_arrow_polyline(ax, [(10.76, 3.80), tuple(enc["overpack_hot_cell"]["sealed_exit_dock_xy"])], color="#DC2626", lw=2.5, zorder=10)
    _draw_arrow_polyline(ax, [tuple(conv["intake_mainline"]["diverter_1_high_dose_xy"])] + [tuple(p) for p in conv["decon_intake_branch"]["waypoints_xy"]], color="#EA580C", lw=2.4, zorder=10)
    _draw_arrow_polyline(ax, [tuple(p) for p in conv["decon_pass_return_branch"]["waypoints_xy"]], color="#0D9488", lw=2.4, zorder=10)
    _draw_arrow_polyline(ax, [tuple(p) for p in conv["decon_fail_direct_branch"]["waypoints_xy"]] + [(10.20, 5.60), (10.20, 4.38)], color="#9333EA", lw=2.6, zorder=11)
    _draw_arrow_polyline(ax, [tuple(conv["intake_mainline"]["diverter_2_surface_decon_xy"]), pickup_xy], color="#2563EB", lw=2.5, zorder=10)
    _draw_arrow_polyline(ax, [tuple(pl["south_overpack_lane"]["spawn_xy"]), tuple(pl["south_overpack_lane"]["load_xy"])], color="#B91C1C", lw=2.0, ls="--", zorder=10)

    _draw_arrow_polyline(ax, [pickup_xy, (a1[0] - 0.52, a1[1])], color="#2563EB", lw=2.3, ls="-", zorder=11, segment_arrows=False)
    _draw_arrow_polyline(ax, [(a1[0] - 0.28, a1[1] - 0.43), (11.65, 13.42)], color="#2563EB", lw=2.3, ls="-", zorder=11, segment_arrows=False)
    _draw_arrow_polyline(ax, [(a1[0] + 0.28, a1[1] - 0.43), (13.35, 13.42)], color="#2563EB", lw=2.3, ls="-", zorder=11, segment_arrows=False)

    # Step ①, ②, ③ Forklift 3-step exchange
    _draw_arrow_polyline(ax, [(11.40, 12.02), (11.40, 11.38)], color="#0D9488", lw=3.2, ls="-", zorder=13, segment_arrows=False, head_len=0.35)
    _draw_arrow_polyline(ax, [(13.60, 12.02), (13.60, 11.38)], color="#0D9488", lw=3.2, ls="-", zorder=13, segment_arrows=False, head_len=0.35)
    ax.text(12.50, 11.70, "① 직선 후진\n즉시 거치", ha="center", va="center", fontsize=6.7, fontweight="bold", color="#115E59", bbox=dict(boxstyle="round,pad=0.14", fc="#F0FDFA", ec="#0D9488", lw=0.85), zorder=14)

    _draw_arrow_polyline(ax, [(17.20, 15.50), (17.20, 12.70), (14.32, 12.70)], color="#D97706", lw=2.8, ls="--", zorder=12)
    _draw_arrow_polyline(ax, [(17.20, 12.70), (17.20, 8.95), (9.00, 8.95), (9.00, 12.70), (10.68, 12.70)], color="#D97706", lw=2.5, ls="--", zorder=12)
    ax.text(9.00, 10.85, "② Load A 서측 진입\n빈 팔레트 선(先)보충", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#92400E", bbox=dict(boxstyle="round,pad=0.16", fc="#FFFBEB", ec="#D97706", lw=0.85), zorder=14)
    ax.text(16.05, 13.15, "② Load B 동측\n빈 팔레트 선(先)보충", ha="center", va="bottom", fontsize=7.0, fontweight="bold", color="#92400E", bbox=dict(boxstyle="round,pad=0.16", fc="#FFFBEB", ec="#D97706", lw=0.85), zorder=14)

    _draw_arrow_polyline(ax, [(11.40, 10.00), (11.40, 9.40), (16.45, 9.40), (16.45, 13.80), (19.25, 13.80), (19.25, 12.15), (21.35, 12.15), (21.35, 12.88)], color="#16A34A", lw=3.0, ls=(0, (6, 2.5)), zorder=13)
    _draw_arrow_polyline(ax, [(13.60, 10.00), (13.60, 9.40), (16.45, 9.40)], color="#16A34A", lw=2.6, ls=(0, (6, 2.5)), zorder=13, end_arrow=False)
    _draw_arrow_polyline(ax, [(19.25, 12.15), (25.25, 12.15), (25.25, 12.88)], color="#16A34A", lw=2.6, ls=(0, (6, 2.5)), zorder=13)
    ax.text(15.60, 14.35, "③ 임시 거치 만재 팔레트\n→ 청정 자동문 → Bay A/B", ha="center", va="bottom", fontsize=7.1, fontweight="bold", color="#14532D", bbox=dict(boxstyle="round,pad=0.18", fc="#ECFDF5", ec="#16A34A", lw=0.9), zorder=14)

    _draw_arrow_polyline(ax, [(13.16, 3.80), (16.20, 4.10), (19.30, 4.10), (19.30, 2.95), (21.20, 2.95), (21.20, 3.60)], color="#B45309", lw=2.6, ls=(0, (6, 2.5)), zorder=11)
    _draw_arrow_polyline(ax, [(19.30, 2.95), (25.00, 2.95), (25.00, 3.60)], color="#B45309", lw=2.3, ls=(0, (6, 2.5)), zorder=11)
    ax.text(15.40, 2.35, "격리 물류 (320L 밀봉 · 3초 바퀴제염)", ha="center", va="top", fontsize=7.1, fontweight="bold", color="#78350F", bbox=dict(boxstyle="round,pad=0.16", fc="#FFFBEB", ec="#D97706", lw=0.8), zorder=13)

    patrol_wps = [tuple(p) for p in robots["patrol_carter"]["patrol_waypoints_xy"]]
    outbound = patrol_wps[:9]
    px_air = float(enc["patrol_airlock"]["center_xy"][0])
    ret_pts = [(px_air, 2.20), (px_air + 0.30, 5.70), (px_air + 0.30, 8.40), (px_air + 0.30, 11.10), (px_air + 0.30, 12.20)]
    _draw_arrow_polyline(ax, outbound, color="#0284C7", lw=2.6, ls="-.", zorder=12)
    _draw_arrow_polyline(ax, ret_pts, color="#0891B2", lw=2.2, ls=":", zorder=12)
    for (wx, wy), tag, (ox, oy) in [
        (outbound[0], "P0", (0.78, -0.10)),
        (outbound[1], "P1(Bay B)", (0.0, -0.58)),
        (outbound[2], "P2(Bay A)", (0.0, -0.58)),
        (outbound[4], "P3(에어락)", (-1.65, 0.0)),
        (outbound[6], "P4(Q2)", (0.0, -0.62)),
        (outbound[7], "P5(Q1)", (0.0, -0.62)),
    ]:
        ax.plot(wx, wy, marker="o", markersize=5.8, color="#0284C7", markeredgecolor="white", markeredgewidth=1.0, zorder=13)
        ax.text(wx + ox, wy + oy, tag, ha="center", va="center", fontsize=6.8, fontweight="bold", color="#0C4A6E", bbox=dict(boxstyle="round,pad=0.12", fc="#E0F2FE", ec="#0284C7", lw=0.7, alpha=0.95), zorder=14)
    ax.text(22.6, 9.48, "순찰로봇 (Nova Carter) 순찰 · ALARA 비상 대피\n청정 구역 → HOME_SAFE  |  격리 구역 → Q_SAFE", ha="center", va="center", fontsize=7.2, fontweight="bold", color="#0C4A6E", bbox=dict(boxstyle="round,pad=0.20", fc="#F0F9FF", ec="#0284C7", lw=0.8), zorder=13)

    ax.set_title("방사성 폐기물 시설 공정 · 물류 · 순찰 동선 평면도 (최소 후진 0.70m · 측면 보충 · 29.5m × 17.8m)", fontsize=13.8, fontweight="bold", color="#0F172A", pad=14)
    legend_handles = [
        Line2D([0], [0], color="#2563EB", lw=2.5, label="ARM #1 청정 적재 (픽업 → 7시 Load A / 5시 Load B)"),
        Line2D([0], [0], color="#0D9488", lw=3.2, label="지게차 ① 4드럼 만재 팔레트 → 바로 남쪽 0.70m 직선 후진 즉시 거치"),
        Line2D([0], [0], color="#D97706", lw=2.8, ls="--", label="지게차 ② 빈 팔레트 → Load A 서측 / Load B 동측으로 막힘없이 선(先)보충"),
        Line2D([0], [0], color="#16A34A", lw=3.0, ls=(0, (6, 2.5)), label="지게차 ③ 임시 거치 만재 팔레트 → 청정 자동문 → Bay A/B 최종 적재"),
        Line2D([0], [0], color="#DC2626", lw=2.5, label="[1] 고선량·파손 밀폐 우회 → 핫셀  /  [보라] 제염 FAIL 직결"),
        Line2D([0], [0], color="#EA580C", lw=2.4, label="[2] 표면오염 제염 진입  /  [청록] 제염 PASS 청정 복귀"),
        Line2D([0], [0], color="#B45309", lw=2.6, ls="--", label="지게차 격리 물류 (320L Exit → 3초 바퀴제염 → Q1/Q2)"),
        Line2D([0], [0], color="#0284C7", lw=2.6, ls="-.", label="순찰로봇 순찰/복귀 동선 (HOME_SAFE ↔ 에어락 3초 제염 ↔ Q_SAFE)"),
    ]
    ax.legend(handles=legend_handles, loc="upper center", bbox_to_anchor=(0.5, -0.055), ncol=2, fontsize=8.0, frameon=True, facecolor="#F8FAFC", edgecolor="#CBD5E1")
    plt.tight_layout(rect=[0.0, 0.09, 1.0, 0.98])
    fig.savefig(out_path, dpi=200)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render 29.5m x 17.8m staging floorplans")
    ap.add_argument("--out-dir", type=str, default=str(FACILITY_DIR), help="Output directory")
    args = ap.parse_args()
    _configure_korean_font()
    cfg = load_facility_config()
    metrics = validate_facility_layout(cfg)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    render_clean(cfg, metrics, out_dir / "facility_floorplan.png")
    render_routes(cfg, metrics, out_dir / "facility_floorplan_routes.png")
    print(f"Generated: {out_dir / 'facility_floorplan.png'}")
    print(f"Generated: {out_dir / 'facility_floorplan_routes.png'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
