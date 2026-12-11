#!/usr/bin/env python3
"""Generate clean 2D CAD floorplans (structure-only & full process/robot routes)
directly from `config/facility_zones.yaml` and `isaacpjt/facility/layout_spec.py`.

Outputs (default: `isaacpjt/facility/`):
  - `facility_floorplan.png`: Clean architectural, equipment, auto-door & robot layout
  - `facility_floorplan_routes.png`: Floorplan overlaid with 3-branch conveyor flows,
    pallet auto-supply/outfeed, Forklift logistics, and Nova Carter patrol/ALARA routes
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
from typing import Dict, List, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.font_manager as fm
import matplotlib.patches as patches
from matplotlib.lines import Line2D
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from isaacpjt.facility.layout_spec import (
    compute_facility_walls,
    load_facility_config,
    validate_facility_layout,
)


def _configure_korean_font() -> None:
    # Prefer Korean-capable CJK fonts; register system NotoSansCJK .ttc files first
    # because matplotlib's default font list skips .ttc collections or falls back to DejaVu Sans.
    ttc_candidates = [
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
        "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
        "/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf",
    ]
    loaded_name = None
    for cand in ttc_candidates:
        if Path(cand).is_file():
            fm.fontManager.addfont(cand)
            if loaded_name is None:
                loaded_name = fm.FontProperties(fname=cand).get_name()

    if loaded_name:
        plt.rcParams["font.family"] = loaded_name
    else:
        available = {f.name for f in fm.fontManager.ttflist}
        for name in ("Noto Sans CJK KR", "Noto Sans CJK JP", "NanumGothic", "Malgun Gothic"):
            if name in available:
                plt.rcParams["font.family"] = name
                break
    plt.rcParams["axes.unicode_minus"] = False


def _draw_arrow_polyline(
    ax,
    pts: Sequence[Tuple[float, float]],
    color: str,
    lw: float = 2.4,
    ls: str = "-",
    alpha: float = 0.92,
    zorder: int = 8,
    head_len: float = 0.45,
    segment_arrows: bool = True,
    end_arrow: bool = True,
) -> None:
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, alpha=alpha, zorder=zorder, solid_capstyle="round")

    # Add directional arrowheads along segments
    for i in range(len(pts) - 1):
        x0, y0 = pts[i]
        x1, y1 = pts[i + 1]
        dist = float(np.hypot(x1 - x0, y1 - y0))
        if dist < 0.35:
            continue
        is_last = i == len(pts) - 2
        if segment_arrows and dist >= 1.6 and not is_last:
            mx, my = (x0 + x1) / 2.0, (y0 + y1) / 2.0
            dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
            ax.annotate(
                "",
                xy=(mx + dx * 0.25, my + dy * 0.25),
                xytext=(mx - dx * 0.25, my - dy * 0.25),
                arrowprops=dict(arrowstyle="-|>,head_length=0.55,head_width=0.32", color=color, lw=lw * 0.85, alpha=alpha),
                zorder=zorder + 1,
            )
        if is_last and end_arrow:
            dx, dy = (x1 - x0) / dist, (y1 - y0) / dist
            ax.annotate(
                "",
                xy=(x1, y1),
                xytext=(x1 - dx * min(head_len, dist * 0.45), y1 - dy * min(head_len, dist * 0.45)),
                arrowprops=dict(arrowstyle="-|>,head_length=0.65,head_width=0.38", color=color, lw=lw * 0.9, alpha=alpha),
                zorder=zorder + 1,
            )


def _draw_base_facility(ax, cfg: Dict, metrics: Dict[str, float], muted: bool = False) -> None:
    """Draw exact architectural walls, enclosures, doors, conveyors, storage slots & robots."""
    fac = cfg["facility"]
    b = fac["bounds_m"]
    x_min, x_max = float(b["x_min"]), float(b["x_max"])
    y_min, y_max = float(b["y_min"]), float(b["y_max"])
    cx_central = float(fac["central_wall_x_m"])
    cy_div = float(fac["storage_divider_y_m"])

    enc = cfg["enclosures"]
    gates = cfg["gates"]
    conv = cfg["conveyors"]
    pl = cfg["pallet_lanes"]
    cells = cfg["cells"]
    zones = cfg["storage_zones"]
    robots = cfg["robots"]

    # 1. Zone floor fills
    bg_alpha = 0.55 if muted else 0.85
    # West reception & processing hall
    ax.add_patch(patches.Rectangle((x_min, y_min), cx_central - x_min, y_max - y_min, facecolor="#F3F5F8", edgecolor="none", zorder=0))
    # East Clean Storage (North)
    ax.add_patch(patches.Rectangle((cx_central, cy_div), x_max - cx_central, y_max - cy_div, facecolor="#EBF5EE", edgecolor="none", alpha=bg_alpha, zorder=0))
    # East Quarantine Storage (South)
    ax.add_patch(patches.Rectangle((cx_central, y_min), x_max - cx_central, cy_div - y_min, facecolor="#FDF0EE", edgecolor="none", alpha=bg_alpha, zorder=0))

    # Subtle 1m engineering grid inside building
    for gx in range(int(x_min), int(x_max) + 1):
        ax.plot([gx, gx], [y_min, y_max], color="#CBD5E1", lw=0.45, alpha=0.55, zorder=1)
    for gy in range(int(y_min), int(y_max) + 1):
        ax.plot([x_min, x_max], [gy, gy], color="#CBD5E1", lw=0.45, alpha=0.55, zorder=1)

    # 2. Enclosures (Decon Booth, Overpack Hot Cell, Patrol Airlock)
    db = enc["decon_booth"]["rect_xy"]
    ax.add_patch(patches.Rectangle((db[0], db[1]), db[2] - db[0], db[3] - db[1], facecolor="#DBEAFE", edgecolor="#2563EB", lw=1.4, alpha=0.65 if muted else 0.85, zorder=2))
    hc = enc["overpack_hot_cell"]["rect_xy"]
    ax.add_patch(patches.Rectangle((hc[0], hc[1]), hc[2] - hc[0], hc[3] - hc[1], facecolor="#FEE2E2", edgecolor="#DC2626", lw=1.5, alpha=0.65 if muted else 0.85, zorder=2))
    pa = enc["patrol_airlock"]["rect_xy"]
    ax.add_patch(patches.Rectangle((pa[0], pa[1]), pa[2] - pa[0], pa[3] - pa[1], facecolor="#FEF3C7", edgecolor="#D97706", lw=1.4, alpha=0.75, zorder=2))

    # Exterior supply / intake tunnels
    tunnels = [
        (conv["intake_mainline"]["tunnel_rect_xy"], "반입 차폐 터널\n(Intake)", "#E2E8F0", "#475569"),
        (pl["north_lane_a_short"]["tunnel_rect_xy"], "북측 A\n빈 팔레트", "#DBEAFE", "#2563EB"),
        (pl["north_lane_b"]["tunnel_rect_xy"], "북측 B\n빈 팔레트", "#DBEAFE", "#2563EB"),
        (pl["south_overpack_lane"]["tunnel_rect_xy"], "남측 320L\n오버팩 공급", "#FEE2E2", "#B91C1C"),
    ]
    for rect, label, fc, ec in tunnels:
        ax.add_patch(patches.Rectangle((rect[0], rect[1]), rect[2] - rect[0], rect[3] - rect[1], facecolor=fc, edgecolor=ec, lw=1.2, ls="--", zorder=2))
        ax.text((rect[0] + rect[2]) / 2.0, (rect[1] + rect[3]) / 2.0, label, ha="center", va="center", fontsize=7.5, fontweight="bold", color=ec, zorder=6)

    # 3. Conveyors & Pallet Rail footprints (structural)
    belt_col = "#94A3B8" if muted else "#64748B"
    belt_fill = "#E2E8F0" if muted else "#CBD5E1"
    # Mainline intake conveyor
    ax.add_patch(patches.Rectangle((0.40, 14.11), 8.65, 0.88, facecolor=belt_fill, edgecolor=belt_col, lw=1.0, zorder=3))
    # Enclosed bypass tunnel (shaded steel duct)
    ax.add_patch(patches.Rectangle((2.71, 2.06), 0.88, 12.49, facecolor="#FECACA", edgecolor="#B91C1C", lw=1.0, ls="--", alpha=0.55 if muted else 0.78, zorder=3))
    ax.add_patch(patches.Rectangle((2.71, 2.06), 4.49, 0.88, facecolor="#FECACA", edgecolor="#B91C1C", lw=1.0, ls="--", alpha=0.55 if muted else 0.78, zorder=3))
    # Decon intake & clean pass return conveyor lanes
    ax.add_patch(patches.Rectangle((4.65, 8.50), 0.80, 5.61, facecolor=belt_fill, edgecolor=belt_col, lw=0.9, zorder=3))
    ax.add_patch(patches.Rectangle((6.05, 8.50), 0.80, 5.61, facecolor="#CCFBF1", edgecolor="#0D9488", lw=0.9, zorder=3))
    # North Lane A + cross transfer + outfeed & Lane B rail footprints
    ax.add_patch(patches.Rectangle((9.85, 15.45), 5.60, 1.40, facecolor="#EFF6FF", edgecolor="#60A5FA", lw=0.9, ls=":", zorder=2))
    ax.add_patch(patches.Rectangle((11.75, 11.90), 1.40, 5.60, facecolor="#EFF6FF", edgecolor="#60A5FA", lw=0.9, ls=":", zorder=2))
    # South 320L supply + exit rail footprint
    ax.add_patch(patches.Rectangle((9.50, 0.40), 1.40, 4.10, facecolor="#FEF2F2", edgecolor="#F87171", lw=0.9, ls=":", zorder=2))
    ax.add_patch(patches.Rectangle((9.50, 3.10), 3.80, 1.40, facecolor="#FEF2F2", edgecolor="#F87171", lw=0.9, ls=":", zorder=2))

    # Scanner & Decon Tanks
    sc_x, sc_y = conv["intake_mainline"]["scanner_xy"]
    ax.add_patch(patches.Rectangle((sc_x - 0.45, sc_y - 0.62), 0.90, 1.24, facecolor="#FDE68A", edgecolor="#B45309", lw=1.2, zorder=4))
    if not muted:
        ax.text(sc_x, sc_y + 0.95, "방사선·외관\n스캐너", ha="center", va="bottom", fontsize=7.5, fontweight="bold", color="#92400E", zorder=7)

    for idx, txy in enumerate(enc["decon_booth"]["tanks_xy"], 1):
        ax.add_patch(patches.Circle(txy, 0.52, facecolor="#BAE6FD", edgecolor="#0369A1", lw=1.2, zorder=4))
        ax.text(txy[0], txy[1], f"T{idx}", ha="center", va="center", fontsize=7.5, fontweight="bold", color="#0C4A6E", zorder=6)
    if not muted:
        ax.text(1.55, 4.35, "제염수 탱크\n(T1/T2)", ha="center", va="top", fontsize=7.0, color="#0369A1", zorder=6)

    # Pallet dock squares (Load A, Bay A Outfeed, Load B, Bay B Outfeed, Overpack Load, Sealed Exit, Lid Mag)
    dock_specs = [
        (pl["north_lane_a_short"]["load_xy"], 1.30, 1.30, "Load A\n(2×2)", "#DBEAFE", "#1D4ED8"),
        (pl["north_lane_a_short"]["outfeed_xy"], 1.30, 1.30, "Bay A\nOutfeed", "#BFDBFE", "#1E40AF"),
        (pl["north_lane_b"]["load_xy"], 1.30, 1.30, "Load B\n(2×2)", "#DBEAFE", "#1D4ED8"),
        (pl["north_lane_b"]["outfeed_xy"], 1.30, 1.30, "Bay B\nOutfeed", "#BFDBFE", "#1E40AF"),
        (enc["overpack_hot_cell"]["overpack_load_xy"], 1.12, 1.12, "320L\nLoad", "#FECACA", "#991B1B"),
        (enc["overpack_hot_cell"]["sealed_exit_dock_xy"], 1.12, 1.12, "320L\nExit Dock", "#FCA5A5", "#991B1B"),
        (enc["overpack_hot_cell"]["lid_magazine_xy"], 0.90, 0.90, "Lid\nMag", "#FDE68A", "#92400E"),
    ]
    for (dx, dy), w, h, lbl, fc, ec in dock_specs:
        ax.add_patch(patches.Rectangle((dx - w / 2, dy - h / 2), w, h, facecolor=fc, edgecolor=ec, lw=1.15, alpha=0.85 if muted else 0.95, zorder=4))
        ax.text(dx, dy, lbl, ha="center", va="center", fontsize=6.6, fontweight="bold", color=ec, zorder=6)

    # Turntable inside Decon Booth
    tt = enc["decon_booth"]["turntable_xy"]
    ax.add_patch(patches.Circle(tt, 0.56, facecolor="#93C5FD", edgecolor="#1D4ED8", lw=1.2, zorder=4))
    ax.text(tt[0] + 0.10, tt[1] - 0.78, "턴테이블", ha="center", va="top", fontsize=7.0, fontweight="bold", color="#1E3A8A", zorder=6)

    # 4. Storage Bay Mockup Pallets (Bay A, Bay B, Q1, Q2)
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
        xs = [s[0] for s in slots]
        ys = [s[1] for s in slots]
        # Dashed bay frame
        pad = sz / 2.0 + 0.22
        ax.add_patch(patches.Rectangle((min(xs) - pad, min(ys) - pad), (max(xs) - min(xs)) + 2 * pad, (max(ys) - min(ys)) + 2 * pad, facecolor="none", edgecolor=ec, lw=1.1, ls="--", alpha=0.75, zorder=3))
        ax.text((min(xs) + max(xs)) / 2.0, max(ys) + pad + 0.12, title, ha="center", va="bottom", fontsize=8.0, fontweight="bold", color=tc, zorder=6)
        for idx, (sx, sy) in enumerate(slots, 1):
            ax.add_patch(patches.Rectangle((sx - sz / 2, sy - sz / 2), sz, sz, facecolor=fc, edgecolor=ec, lw=1.0, alpha=0.72 if muted else 0.92, zorder=4))
            ax.text(sx, sy, f"{zid}-{idx}", ha="center", va="center", fontsize=6.8, fontweight="bold", color=tc, zorder=6)

    # 5. All 42 Structural Walls from layout_spec.py (skip overhead lintels with z0 > 0.5)
    for wb in compute_facility_walls(cfg):
        z_bottom = wb.cz - wb.sz / 2.0
        if z_bottom > 0.5:
            continue
        if wb.material == "glass_booth":
            fc, ec = "#38BDF8", "#0284C7"
        elif wb.material == "steel_carbon":
            fc, ec = "#475569", "#1E293B"
        else:
            fc, ec = "#334155", "#0F172A"
        ax.add_patch(patches.Rectangle((wb.cx - wb.sx / 2.0, wb.cy - wb.sy / 2.0), wb.sx, wb.sy, facecolor=fc, edgecolor=ec, lw=0.6, zorder=5))

    # 6. Auto-Doors & Shutters
    door_colors = {
        "clean_auto_door": ("#10B981", "청정 자동문\n(ISO 13849+RPM)"),
        "quarantine_auto_door": ("#EF4444", "격리 자동문\n(3초 바퀴제염)"),
        "patrol_airlock_north": ("#F59E0B", "에어락 북문"),
        "patrol_airlock_south": ("#F59E0B", "에어락 남문"),
        "hotcell_exit_airlock": ("#DC2626", "핫셀 출구\n에어락"),
    }
    for gid, (col, lbl) in door_colors.items():
        g = gates[gid]
        gx, gy = float(g["center_xy"][0]), float(g["center_xy"][1])
        w = float(g["width_m"])
        if g["axis"] == "y":
            ax.plot([gx, gx], [gy - w / 2, gy + w / 2], color=col, lw=4.5, solid_capstyle="butt", zorder=7)
        else:
            ax.plot([gx - w / 2, gx + w / 2], [gy, gy], color=col, lw=4.5, solid_capstyle="butt", zorder=7)
        if not muted:
            if gid == "clean_auto_door":
                ax.annotate(
                    lbl, xy=(gx - 0.15, gy), xytext=(gx - 0.85, gy),
                    ha="right", va="center", fontsize=7.2, fontweight="bold", color="#065F46",
                    bbox=dict(boxstyle="round,pad=0.18", fc="#ECFDF5", ec=col, lw=0.8),
                    arrowprops=dict(arrowstyle="->", color=col, lw=0.9), zorder=9,
                )
            elif gid == "quarantine_auto_door":
                ax.annotate(
                    lbl, xy=(gx - 0.15, gy), xytext=(gx - 0.85, gy + 1.55),
                    ha="right", va="center", fontsize=7.2, fontweight="bold", color="#991B1B",
                    bbox=dict(boxstyle="round,pad=0.18", fc="#FEF2F2", ec=col, lw=0.8),
                    arrowprops=dict(arrowstyle="->", color=col, lw=0.9), zorder=9,
                )
            elif gid == "hotcell_exit_airlock":
                ax.text(gx + 0.22, gy + 1.25, lbl, ha="left", va="bottom", fontsize=6.8, fontweight="bold", color="#991B1B", zorder=9)

    # Shutters (compact orange/purple bars)
    for sid in ("decon_intake_shutter", "decon_pass_shutter", "decon_fail_shutter", "bypass_entry_shutter"):
        s = gates[sid]
        sx, sy = float(s["center_xy"][0]), float(s["center_xy"][1])
        sw = float(s["width_m"])
        if sid in ("decon_intake_shutter", "decon_pass_shutter"):
            ax.plot([sx - sw / 2, sx + sw / 2], [sy, sy], color="#F97316", lw=3.8, zorder=7)
        else:
            ax.plot([sx, sx], [sy - sw / 2, sy + sw / 2], color="#9333EA", lw=3.8, zorder=7)

    # 7. Robots (Fixed 5 robots total)
    # ARM #1 (Clean Palletizer)
    a1 = cells["kuka_1_sorter"]["base_xyz"]
    r1 = float(cells["kuka_1_sorter"]["reach_m"])
    if not muted:
        ax.add_patch(patches.Circle((a1[0], a1[1]), r1, facecolor="none", edgecolor="#2563EB", lw=1.0, ls=":", alpha=0.65, zorder=4))
    ax.add_patch(patches.Circle((a1[0], a1[1]), 0.48, facecolor="#2563EB", edgecolor="#1E3A8A", lw=1.5, zorder=7))
    ax.text(a1[0], a1[1], "ARM\n#1", ha="center", va="center", fontsize=6.8, fontweight="bold", color="white", zorder=8)

    # ARM #2 (Overpack Dedicated)
    a2 = enc["overpack_hot_cell"]["arm2_base_xyz"]
    r2 = float(cells["kuka_2_overpack"]["reach_m"])
    if not muted:
        ax.add_patch(patches.Circle((a2[0], a2[1]), r2, facecolor="none", edgecolor="#DC2626", lw=1.0, ls=":", alpha=0.65, zorder=4))
    ax.add_patch(patches.Circle((a2[0], a2[1]), 0.48, facecolor="#DC2626", edgecolor="#7F1D1D", lw=1.5, zorder=7))
    ax.text(a2[0], a2[1], "ARM\n#2", ha="center", va="center", fontsize=6.8, fontweight="bold", color="white", zorder=8)

    # Decon Arm (UR10)
    ur = enc["decon_booth"]["ur10_base_xyz"]
    ax.add_patch(patches.Circle((ur[0], ur[1]), 0.36, facecolor="#0284C7", edgecolor="#0C4A6E", lw=1.3, zorder=7))
    ax.text(ur[0], ur[1] + 0.52, "Decon\nUR10", ha="center", va="bottom", fontsize=6.6, fontweight="bold", color="#0C4A6E", zorder=8)

    # Forklift B
    fl = robots["forklift_b"]["spawn_xyz"]
    ax.add_patch(patches.FancyBboxPatch((fl[0] - 0.65, fl[1] - 0.45), 1.30, 0.90, boxstyle="round,pad=0.08", facecolor="#F59E0B", edgecolor="#78350F", lw=1.5, zorder=7))
    ax.text(fl[0], fl[1], "Forklift B", ha="center", va="center", fontsize=7.0, fontweight="bold", color="#111827", zorder=8)

    # Nova Carter @ HOME_SAFE & Q_SAFE marker
    nc = robots["patrol_carter"]["home_safe_xy"]
    qs = robots["patrol_carter"]["q_safe_xy"]
    ax.add_patch(patches.Circle((nc[0], nc[1]), 0.42, facecolor="#06B6D4", edgecolor="#155E75", lw=1.5, zorder=7))
    ax.text(nc[0], nc[1], "NC", ha="center", va="center", fontsize=7.0, fontweight="bold", color="white", zorder=8)
    ax.text(nc[0] + 0.42, nc[1] + 0.72, "HOME_SAFE\n(25.55, 12.20)", ha="center", va="bottom", fontsize=6.6, fontweight="bold", color="#155E75", zorder=8)

    ax.add_patch(patches.Circle((qs[0], qs[1]), 0.34, facecolor="#FEF3C7", edgecolor="#B45309", lw=1.4, ls="--", zorder=7))
    ax.text(qs[0], qs[1] - 0.52, "Q_SAFE\n(25.55, 2.20)", ha="center", va="top", fontsize=6.6, fontweight="bold", color="#92400E", zorder=8)

    # 8. Major Zone Banner Labels (positioned cleanly outside/above slot headers)
    ax.text(22.05, 18.08, "청정 저장고 (Clean Storage · Bay A / B)", ha="center", va="bottom", fontsize=9.8, fontweight="bold", color="#14532D", bbox=dict(boxstyle="round,pad=0.20", fc="#ECFDF5", ec="#16A34A", lw=0.9), zorder=9)
    ax.text(20.65, 7.98, "격리 저장고 (Quarantine · 320L)", ha="center", va="top", fontsize=9.2, fontweight="bold", color="#7F1D1D", zorder=6)
    ax.text(5.55, 8.20, "음압 제염부스 (-25 Pa)", ha="center", va="top", fontsize=8.0, fontweight="bold", color="#1E40AF", zorder=6)
    ax.text(9.40, 7.35, "밀폐 오버팩 핫셀 (-40 Pa)", ha="center", va="top", fontsize=7.8, fontweight="bold", color="#991B1B", zorder=6)
    ax.text(25.55, 8.40, "순찰\n에어락\n(3s제염)", ha="center", va="center", fontsize=6.6, fontweight="bold", color="#92400E", zorder=6)
    ax.text(4.8, 18.08, "인수 · 전수검사 · 제염 · 오버팩 작업홀 (West Hall)", ha="center", va="bottom", fontsize=9.6, fontweight="bold", color="#1E293B", bbox=dict(boxstyle="round,pad=0.20", fc="#F1F5F9", ec="#64748B", lw=0.9), zorder=9)

    # Diverter callouts on mainline
    d1 = conv["intake_mainline"]["diverter_1_high_dose_xy"]
    d2 = conv["intake_mainline"]["diverter_2_surface_decon_xy"]
    p3 = conv["intake_mainline"]["clean_pickup_xy"]
    for (px, py), tag, col in [
        (d1, "[1] 고선량/파손", "#DC2626"),
        (d2, "[2] 표면오염", "#D97706"),
        (p3, "[3] Clean 픽업", "#2563EB"),
    ]:
        ax.plot(px, py, marker="o", markersize=6.5, color=col, markeredgecolor="white", markeredgewidth=1.0, zorder=8)
        ax.text(px, py + 0.68, tag, ha="center", va="bottom", fontsize=7.2, fontweight="bold", color=col, bbox=dict(boxstyle="round,pad=0.14", fc="white", ec=col, lw=0.7, alpha=0.92), zorder=9)

    if not muted:
        # Key engineering dimension arrows (5.05m corridor, 27.5m x 17.8m outer)
        ax.annotate("", xy=(16.60, 8.15), xytext=(11.55, 8.15), arrowprops=dict(arrowstyle="<->", color="#0F172A", lw=1.2), zorder=8)
        ax.text(14.07, 8.35, f"지게차 중앙 통로 {metrics['forklift_corridor_m']:.2f}m", ha="center", va="bottom", fontsize=7.6, fontweight="bold", color="#0F172A", bbox=dict(boxstyle="round,pad=0.18", fc="#FFFFFF", ec="#64748B", lw=0.7), zorder=9)

        # Shared wall annotation
        ax.text(7.20, 4.15, "공유벽\nFAIL 직결", ha="center", va="center", fontsize=6.5, fontweight="bold", color="#6B21A8", bbox=dict(boxstyle="round,pad=0.14", fc="#FAF5FF", ec="#9333EA", lw=0.7), zorder=9)

        # Exterior dimensions
        ax.annotate("", xy=(27.5, -1.95), xytext=(0.0, -1.95), arrowprops=dict(arrowstyle="<->", color="#334155", lw=1.2))
        ax.text(13.75, -2.12, "시설 전체 폭 27.50 m (서측 작업홀 16.60 m + 동측 저장고 10.90 m)", ha="center", va="top", fontsize=8.5, fontweight="bold", color="#1E293B")
        ax.annotate("", xy=(28.45, 17.8), xytext=(28.45, 0.0), arrowprops=dict(arrowstyle="<->", color="#334155", lw=1.2))
        ax.text(28.75, 8.9, "전체 깊이 17.80 m", ha="left", va="center", rotation=90, fontsize=8.5, fontweight="bold", color="#1E293B")

    ax.set_xlim(-2.2, 29.5)
    ax.set_ylim(-2.6, 19.7)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("X 좌표 (m, /map 프레임)", fontsize=9.0, fontweight="bold", color="#334155")
    ax.set_ylabel("Y 좌표 (m, /map 프레임)", fontsize=9.0, fontweight="bold", color="#334155")
    ax.tick_params(labelsize=8, colors="#475569")
    for spine in ("top", "right"):
        ax.spines[spine].set_visible(False)


def render_clean_floorplan(cfg: Dict, metrics: Dict[str, float], out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(17.5, 11.2), dpi=200)
    fig.patch.set_facecolor("white")
    _draw_base_facility(ax, cfg, metrics, muted=False)

    ax.set_title(
        "방사성 폐기물 인수 · 제염 · 오버팩 · 저장 시설 기본 평면도 (27.5m × 17.8m)",
        fontsize=14.5,
        fontweight="bold",
        color="#0F172A",
        pad=14,
    )

    legend_handles = [
        patches.Patch(facecolor="#334155", edgecolor="#0F172A", label="콘크리트 차폐벽 (0.40m, 높이 4.2m)"),
        patches.Patch(facecolor="#DBEAFE", edgecolor="#2563EB", label="음압 제염부스 (-25 Pa, UR10)"),
        patches.Patch(facecolor="#FEE2E2", edgecolor="#DC2626", label="밀폐 320L 오버팩 핫셀 (-40 Pa, ARM #2)"),
        patches.Patch(facecolor="#FEF3C7", edgecolor="#D97706", label="순찰 이중 에어락 (동시개방 차단 + 3초 제염)"),
        Line2D([0], [0], color="#10B981", lw=4, label="청정 자동문 (ISO 13849 + RPM)"),
        Line2D([0], [0], color="#EF4444", lw=4, label="격리 자동문 (3초 바퀴제염) / 핫셀 출구 에어락"),
        Line2D([0], [0], color="#F97316", lw=3.5, label="음압 부스 북측 셔터 (반입 / 청정 PASS)"),
        Line2D([0], [0], color="#9333EA", lw=3.5, label="핫셀 공유벽 직결 셔터 (FAIL / 우회)"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#2563EB", markersize=9, label="ARM #1 (청정 2×2 팔레타이저, 리치 2.8m)"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#DC2626", markersize=9, label="ARM #2 (320L 오버팩·뚜껑 밀봉, 리치 2.8m)"),
        Line2D([0], [0], marker="s", color="w", markerfacecolor="#F59E0B", markersize=9, label="무인 지게차 (Forklift B, 1대)"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#06B6D4", markersize=9, label="순찰로봇 (Nova Carter · HOME_SAFE / Q_SAFE)"),
    ]
    ax.legend(
        handles=legend_handles,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.055),
        ncol=4,
        fontsize=8.0,
        frameon=True,
        facecolor="#F8FAFC",
        edgecolor="#CBD5E1",
    )

    spec_text = (
        f"Single Source of Truth: config/facility_zones.yaml\n"
        f"• 로봇 5대 고정 (ARM #1, ARM #2, Decon UR10, Forklift B, Nova Carter)\n"
        f"• ARM #1 리치 검증: Pickup {metrics['arm1_pickup_m']:.2f}m / Load A {metrics['arm1_load_a_m']:.2f}m / Load B {metrics['arm1_load_b_m']:.2f}m (< 2.80m)\n"
        f"• ARM #2 리치 검증: Overpack {metrics['arm2_overpack_m']:.2f}m / Lid {metrics['arm2_lid_m']:.2f}m / FAIL {metrics['arm2_fail_handoff_m']:.2f}m / Bypass {metrics['arm2_bypass_handoff_m']:.2f}m (< 2.80m)"
    )
    fig.text(0.015, 0.008, spec_text, fontsize=7.6, color="#475569", family=plt.rcParams["font.family"])

    plt.tight_layout(rect=[0.0, 0.08, 1.0, 0.98])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=200)
    plt.close(fig)


def render_routes_floorplan(cfg: Dict, metrics: Dict[str, float], out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(17.5, 11.4), dpi=200)
    fig.patch.set_facecolor("white")
    _draw_base_facility(ax, cfg, metrics, muted=True)

    conv = cfg["conveyors"]
    pl = cfg["pallet_lanes"]
    enc = cfg["enclosures"]
    robots = cfg["robots"]

    # ------------------------------------------------------------------
    # A. 3-Branch Radiation-Ordered Conveyor Routes (High -> Surface -> Clean)
    # ------------------------------------------------------------------
    # Mainline intake feed (dark slate)
    _draw_arrow_polyline(
        ax,
        [tuple(conv["intake_mainline"]["spawn_xy"]), tuple(conv["intake_mainline"]["diverter_1_high_dose_xy"])],
        color="#334155",
        lw=3.0,
        zorder=10,
    )
    # [1] High Dose (>2.0 mSv/h) / Damaged -> Enclosed Bypass Tunnel -> Hot Cell -> 320L Exit Dock (RED)
    bypass_pts = [tuple(p) for p in conv["enclosed_bypass_tunnel"]["waypoints_xy"]] + [
        (10.20, 2.50),
        (10.20, 3.25),
    ]
    _draw_arrow_polyline(ax, bypass_pts, color="#DC2626", lw=2.8, ls="-", zorder=11)
    # Hot cell sealed 320L exit outfeed (RED)
    _draw_arrow_polyline(
        ax,
        [(10.76, 3.80), tuple(enc["overpack_hot_cell"]["sealed_exit_dock_xy"])],
        color="#DC2626",
        lw=2.8,
        ls="-",
        zorder=11,
    )
    ax.text(1.75, 9.5, "[1] 고선량·파손\n밀폐 우회 터널\n(>2.0 mSv/h)", ha="center", va="center", fontsize=7.4, fontweight="bold", color="#991B1B", bbox=dict(boxstyle="round,pad=0.22", fc="#FEF2F2", ec="#DC2626", lw=0.9), zorder=13)

    # [2a] Surface Contamination (>4.0 Bq/cm^2) -> Decon Booth Intake (ORANGE)
    decon_in = [tuple(conv["intake_mainline"]["diverter_1_high_dose_xy"])] + [tuple(p) for p in conv["decon_intake_branch"]["waypoints_xy"]]
    _draw_arrow_polyline(ax, decon_in, color="#EA580C", lw=2.6, ls="-", zorder=11)
    ax.text(4.25, 11.4, "[2] 표면오염\n제염 진입\n(>4 Bq/cm²)", ha="center", va="center", fontsize=7.1, fontweight="bold", color="#9A3412", bbox=dict(boxstyle="round,pad=0.18", fc="#FFF7ED", ec="#EA580C", lw=0.8), zorder=13)

    # [2b] Decon PASS -> Clean Return to Mainline -> ARM #1 Pickup (TEAL)
    decon_pass = [tuple(p) for p in conv["decon_pass_return_branch"]["waypoints_xy"]]
    _draw_arrow_polyline(ax, decon_pass, color="#0D9488", lw=2.6, ls="-", zorder=11)
    ax.text(7.55, 11.4, "제염 PASS\n청정 복귀\n(원등급 유지)", ha="center", va="center", fontsize=7.1, fontweight="bold", color="#115E59", bbox=dict(boxstyle="round,pad=0.18", fc="#F0FDFA", ec="#0D9488", lw=0.8), zorder=13)

    # [2c] Decon FAIL -> Direct Shared-Wall Shutter -> Hot Cell (PURPLE)
    decon_fail = [tuple(p) for p in conv["decon_fail_direct_branch"]["waypoints_xy"]] + [
        (10.20, 5.60),
        (10.20, 4.38),
    ]
    _draw_arrow_polyline(ax, decon_fail, color="#9333EA", lw=2.9, ls="-", zorder=12)
    ax.annotate(
        "제염 FAIL 직결\n(대기노출 0%)",
        xy=(7.20, 5.60),
        xytext=(5.55, 4.35),
        ha="center",
        va="center",
        fontsize=6.9,
        fontweight="bold",
        color="#6B21A8",
        bbox=dict(boxstyle="round,pad=0.16", fc="#FAF5FF", ec="#9333EA", lw=0.8),
        arrowprops=dict(arrowstyle="->", color="#9333EA", lw=0.9),
        zorder=13,
    )

    # [3] Clean Direct -> Pickup -> ARM #1 -> Load A / Load B -> Outfeeds (BLUE)
    _draw_arrow_polyline(
        ax,
        [tuple(conv["intake_mainline"]["diverter_2_surface_decon_xy"]), tuple(conv["intake_mainline"]["clean_pickup_xy"])],
        color="#2563EB",
        lw=2.6,
        ls="-",
        zorder=10,
    )
    # North Lane A empty feed -> Load A -> Cross-Transfer -> Bay A Outfeed
    _draw_arrow_polyline(
        ax,
        [
            tuple(pl["north_lane_a_short"]["spawn_xy"]),
            tuple(pl["north_lane_a_short"]["load_xy"]),
            tuple(pl["north_lane_a_short"]["outfeed_xy"]),
        ],
        color="#2563EB",
        lw=2.2,
        ls="--",
        zorder=10,
    )
    # North Lane B empty feed -> Load B -> Bay B Outfeed
    _draw_arrow_polyline(
        ax,
        [
            tuple(pl["north_lane_b"]["spawn_xy"]),
            tuple(pl["north_lane_b"]["load_xy"]),
            tuple(pl["north_lane_b"]["outfeed_xy"]),
        ],
        color="#1D4ED8",
        lw=2.2,
        ls="--",
        zorder=10,
    )
    # South 320L empty overpack feed
    _draw_arrow_polyline(
        ax,
        [tuple(pl["south_overpack_lane"]["spawn_xy"]), tuple(pl["south_overpack_lane"]["load_xy"])],
        color="#B91C1C",
        lw=2.2,
        ls="--",
        zorder=10,
    )

    # ------------------------------------------------------------------
    # B. Forklift B Logistics Routes (Follows Clean/Quarantine Aisles — zero slot crossing!)
    # ------------------------------------------------------------------
    # Clean Forklift route: Bay A/B Outfeed -> Clean Auto-Door (16.60, 13.80) -> drop to Clean Aisle (y=12.15) -> Bay A & B
    fl_clean_a = [(14.75, 15.50), (14.75, 13.80), (17.25, 13.80), (17.25, 12.15), (19.35, 12.15), (19.35, 12.88)]
    fl_clean_b = [(13.10, 12.60), (14.75, 12.60), (14.75, 13.80), (17.25, 13.80), (17.25, 12.15), (23.25, 12.15), (23.25, 12.88)]
    _draw_arrow_polyline(ax, fl_clean_a, color="#16A34A", lw=2.8, ls=(0, (6, 2.5)), zorder=11)
    _draw_arrow_polyline(ax, fl_clean_b, color="#16A34A", lw=2.4, ls=(0, (6, 2.5)), zorder=11)
    ax.text(14.55, 11.45, "지게차 청정 물류\n(Bay A/B 적재)", ha="center", va="top", fontsize=7.3, fontweight="bold", color="#14532D", bbox=dict(boxstyle="round,pad=0.18", fc="#ECFDF5", ec="#16A34A", lw=0.8), zorder=13)

    # Quarantine Forklift route: Sealed 320L Exit Dock (12.60, 3.80) -> Quarantine Auto-Door (16.60, 4.10) -> Quarantine Aisle (y=2.95) -> Q1 & Q2
    fl_quar = [(13.16, 3.80), (14.80, 4.10), (17.30, 4.10), (17.30, 2.95), (19.20, 2.95), (19.20, 3.60)]
    fl_quar_q2 = [(17.30, 2.95), (23.00, 2.95), (23.00, 3.60)]
    _draw_arrow_polyline(ax, fl_quar, color="#B45309", lw=2.8, ls=(0, (6, 2.5)), zorder=11)
    _draw_arrow_polyline(ax, fl_quar_q2, color="#B45309", lw=2.4, ls=(0, (6, 2.5)), zorder=11)
    ax.text(14.10, 2.35, "지게차 격리 물류\n(320L 밀봉 · 3초 바퀴제염)", ha="center", va="top", fontsize=7.3, fontweight="bold", color="#78350F", bbox=dict(boxstyle="round,pad=0.18", fc="#FFFBEB", ec="#D97706", lw=0.8), zorder=13)

    # ------------------------------------------------------------------
    # C. Nova Carter Autonomous Patrol + Patrol Airlock + ALARA Retreat Route
    # ------------------------------------------------------------------
    patrol_wps = [tuple(p) for p in robots["patrol_carter"]["patrol_waypoints_xy"]]
    # Outbound leg: HOME_SAFE -> Bay B -> Bay A -> Airlock North -> Airlock Inside -> Airlock South -> Q2 -> Q1 -> Q_SAFE
    outbound = patrol_wps[:9]
    # Return leg (offset slightly +0.30 in X inside airlock so bidirectional arrows stay distinct)
    ret_pts = [
        (25.55, 2.20),
        (25.85, 5.70),
        (25.85, 8.40),
        (25.85, 11.10),
        (25.85, 12.20),
    ]
    _draw_arrow_polyline(ax, outbound, color="#0284C7", lw=2.8, ls="-.", zorder=12)
    _draw_arrow_polyline(ax, ret_pts, color="#0891B2", lw=2.4, ls=":", zorder=12)

    # Numbered patrol checkpoints (clean non-overlapping offsets)
    wp_labels = [
        (outbound[0], "P0", (0.78, -0.10)),
        (outbound[1], "P1(Bay B)", (0.0, -0.58)),
        (outbound[2], "P2(Bay A)", (0.0, -0.58)),
        (outbound[4], "P3(에어락)", (-1.65, 0.0)),
        (outbound[6], "P4(Q2)", (0.0, -0.62)),
        (outbound[7], "P5(Q1)", (0.0, -0.62)),
    ]
    for (wx, wy), tag, (ox, oy) in wp_labels:
        ax.plot(wx, wy, marker="o", markersize=6.0, color="#0284C7", markeredgecolor="white", markeredgewidth=1.0, zorder=13)
        ax.text(wx + ox, wy + oy, tag, ha="center", va="center", fontsize=6.9, fontweight="bold", color="#0C4A6E", bbox=dict(boxstyle="round,pad=0.12", fc="#E0F2FE", ec="#0284C7", lw=0.7, alpha=0.95), zorder=14)

    ax.text(20.6, 9.48, "순찰로봇 (Nova Carter) 순찰 · ALARA 비상 대피\n청정 구역 → HOME_SAFE  |  격리 구역 → Q_SAFE", ha="center", va="center", fontsize=7.3, fontweight="bold", color="#0C4A6E", bbox=dict(boxstyle="round,pad=0.22", fc="#F0F9FF", ec="#0284C7", lw=0.9), zorder=13)

    ax.set_title(
        "방사성 폐기물 시설 공정 · 물류 · 순찰 동선 평면도 (3분기 컨베이어 · 지게차 · 순찰 에어락)",
        fontsize=14.2,
        fontweight="bold",
        color="#0F172A",
        pad=14,
    )

    legend_handles = [
        Line2D([0], [0], color="#334155", lw=3.0, label="입고 메인라인 (전수검사 스캐너)"),
        Line2D([0], [0], color="#DC2626", lw=2.8, label="[1] 고선량(>2.0 mSv/h)·파손 밀폐 우회 → 320L 핫셀"),
        Line2D([0], [0], color="#EA580C", lw=2.6, label="[2] 표면오염(>4.0 Bq/cm²) → 음압 제염부스"),
        Line2D([0], [0], color="#0D9488", lw=2.6, label="제염 PASS 청정 복귀 (원등급 유지 → ARM #1)"),
        Line2D([0], [0], color="#9333EA", lw=2.9, label="제염 FAIL 공유벽 직결 → 320L 핫셀 (대기노출 0%)"),
        Line2D([0], [0], color="#2563EB", lw=2.6, label="[3] 정상 Clean 직행 및 북측 2×2 팔레트 공급/배출"),
        Line2D([0], [0], color="#16A34A", lw=2.8, ls="--", label="무인 지게차 청정 물류 (Bay A/B Outfeed → 저장고)"),
        Line2D([0], [0], color="#B45309", lw=2.8, ls="--", label="무인 지게차 격리 물류 (320L Exit → 3초 제염 → Q1/Q2)"),
        Line2D([0], [0], color="#0284C7", lw=2.8, ls="-.", label="순찰로봇 순찰 경로 (HOME_SAFE → B → A → 에어락 → Q2 → Q1)"),
        Line2D([0], [0], color="#0891B2", lw=2.4, ls=":", label="순찰로봇 복귀 경로 (격리실 → 에어락 3초 제염 → HOME_SAFE)"),
    ]
    ax.legend(
        handles=legend_handles,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.055),
        ncol=2,
        fontsize=8.1,
        frameon=True,
        facecolor="#F8FAFC",
        edgecolor="#CBD5E1",
    )

    plt.tight_layout(rect=[0.0, 0.11, 1.0, 0.98])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=200)
    plt.close(fig)


def main() -> int:
    ap = argparse.ArgumentParser(description="Render 2D CAD floorplan & routes PNGs from facility_zones.yaml")
    ap.add_argument("--out-dir", type=str, default=str(Path(__file__).resolve().parent), help="Output directory for PNGs")
    args = ap.parse_args()

    _configure_korean_font()
    cfg = load_facility_config()
    metrics = validate_facility_layout(cfg)
    out_dir = Path(args.out_dir)

    clean_png = out_dir / "facility_floorplan.png"
    routes_png = out_dir / "facility_floorplan_routes.png"
    render_clean_floorplan(cfg, metrics, clean_png)
    render_routes_floorplan(cfg, metrics, routes_png)
    print(f"Generated: {clean_png}")
    print(f"Generated: {routes_png}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
