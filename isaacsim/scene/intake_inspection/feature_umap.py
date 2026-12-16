"""feature_viz.py 가 저장한 패치 특징 (features.npz) 을 UMAP 으로 2 차원에 놓아 정상 · 비정상 특징 분포를 봅니다.

    <umap-learn 이 있는 python> isaacsim/scene/intake_inspection/feature_umap.py [feature_viz 출력 폴더]

umap-learn 은 모델용 venv(.venv-models) 에 없습니다. 그 venv 를 건드리지 않도록 따로 만든 venv 로 돌립니다:
    python3 -m venv /tmp/umapenv && /tmp/umapenv/bin/pip install umap-learn matplotlib
이 파일은 numpy · umap-learn · matplotlib 만 import 합니다 (intake_inspection 패키지 · torch 없이).

갈래(rgb = 색 영상, shape = 형상 채널) · 장면마다 기준 패치 일부와 드럼 패치 (드럼마다 기준과 가장 먼 상위 1 % + 임의 패치) 를
함께 UMAP (코사인 거리) 에 넣습니다. 출력 (같은 폴더):
  umap_<갈래>_<장면>.png   전체 (정상 · 오염만 · 파손) 와 종류별 패널. 종류별 패널의 점 색 = 가장 가까운 기준 패치까지 거리 / 임계값
  umap.json                점 좌표 · 드럼 · 종류 · 거리 비 (아티팩트 페이지용)
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

CLASS_KO = {"reference": "기준 정상", "normal": "정상 (기준 밖)", "contaminated": "오염만", "dents": "찌그러짐 여러 개",
            "dent_side": "포크 충돌", "crushed_top": "윗테 눌림", "buckled": "좌굴", "squashed": "옆 눌림"}
CHANNEL_KO = {"rgb": "색 영상 (RGB)", "shape": "형상 채널 (깊이 그림)"}
GROUP_COLOR = {"normal": "#257de0", "contaminated": "#f47230", "damaged": "#00b894"}
TEXT, MUTED, FAINT = "#191919", "#666666", "#d4d4d4"


def default_dir() -> Path:
    return Path(__file__).resolve().parents[1] / "artifacts" / "intake_inspection" / "feature_viz"


def group(cls: str) -> str:
    return "normal" if cls in ("reference", "normal") else "contaminated" if cls == "contaminated" else "damaged"


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("folder", type=Path, nargs="?", default=default_dir())
    ap.add_argument("--neighbors", type=int, default=30)
    ap.add_argument("--min-dist", type=float, default=0.15)
    ap.add_argument("--page-bank", type=int, default=3000, help="umap.json 에 넣는 기준 패치 점 수")
    args = ap.parse_args()

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import colormaps, font_manager
    from matplotlib.lines import Line2D
    import umap

    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"):
        if Path(path).is_file():
            font_manager.fontManager.addfont(path)
    plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "NanumGothic", "DejaVu Sans"], "axes.unicode_minus": False,
                         "font.size": 9, "axes.titlesize": 9, "figure.dpi": 110, "savefig.dpi": 130, "savefig.facecolor": "white"})
    data = np.load(args.folder / "features.npz")
    ids = data["drum_ids"].tolist()
    drum_class = dict(zip(ids, data["drum_class"].tolist()))
    drum_stain = dict(zip(ids, data["drum_contaminated"].tolist()))
    views = data["views"].tolist()
    classes = [c for c in data["classes"].tolist() if c != "reference" and c in drum_class.values()]
    page = dict(classes=classes, class_ko=CLASS_KO, views=views, keys={})
    for channel in ("rgb", "shape"):
        for view in views:
            p = f"{channel}__{view}__"
            bank, feats = data[p + "bank"].astype(np.float32), data[p + "feats"].astype(np.float32)
            thr = float(data[p + "threshold"])
            drum, dist, top = data[p + "drum"], data[p + "dist"], data[p + "top"]
            row, col = data[p + "row"], data[p + "col"]
            X = np.concatenate([bank, feats])
            reducer = umap.UMAP(n_neighbors=args.neighbors, min_dist=args.min_dist, metric="cosine", random_state=0)
            Y = reducer.fit_transform(X)
            yb, yd = Y[:len(bank)], Y[len(bank):]
            cls = np.array([drum_class[int(d)] for d in drum])
            both = np.array([drum_stain[int(d)] and group(drum_class[int(d)]) == "damaged" for d in drum])
            ratio = dist / thr

            panels = ["all"] + classes
            ncol = 4
            nrow = int(np.ceil(len(panels) / ncol))
            fig, axes = plt.subplots(nrow, ncol, figsize=(4.0 * ncol, 3.7 * nrow + 0.6), layout="constrained", squeeze=False)
            lim = np.percentile(Y, [0.5, 99.5], axis=0)
            pad = 0.06 * (lim[1] - lim[0])
            shown = None
            for k, name in enumerate(panels):
                ax = axes[k // ncol, k % ncol]
                ax.scatter(yb[:, 0], yb[:, 1], s=2, color=FAINT, linewidths=0, rasterized=True)
                if name == "all":
                    for g in ("normal", "contaminated", "damaged"):
                        sel = np.array([group(c) == g for c in cls]) & top
                        ax.scatter(yd[sel, 0], yd[sel, 1], s=7, color=GROUP_COLOR[g], linewidths=0, alpha=0.85, rasterized=True)
                    ax.set_title("전체: 회색 = 기준 패치, 색 = 드럼마다 가장 먼 상위 1 % 패치", color=TEXT)
                else:
                    sel = cls == name
                    order = np.argsort(ratio[sel])
                    pts, val = yd[sel][order], ratio[sel][order]
                    shown = ax.scatter(pts[:, 0], pts[:, 1], c=val, cmap="Oranges", vmin=0, vmax=2, s=8, linewidths=0.2,
                                       edgecolors="#999999", rasterized=True)
                    n_drums = len(set(drum[sel].tolist()))
                    n_over = int((val > 1).sum())
                    title = CLASS_KO[name] + (f" ({name})" if group(name) == "damaged" else "")
                    ax.set_title(f"{title}: 드럼 {n_drums} 개, 패치 {sel.sum()} 개 중 임계값 넘는 것 {n_over}", color=TEXT)
                ax.set_xlim(lim[0, 0] - pad[0], lim[1, 0] + pad[0])
                ax.set_ylim(lim[0, 1] - pad[1], lim[1, 1] + pad[1])
                ax.set_xticks([])
                ax.set_yticks([])
                for spine in ax.spines.values():
                    spine.set_color("#cccccc")
            for k in range(len(panels), nrow * ncol):
                axes[k // ncol, k % ncol].set_visible(False)
            handles = [Line2D([], [], marker="o", linestyle="", color=FAINT, label="기준 패치", markersize=5)]
            handles += [Line2D([], [], marker="o", linestyle="", color=GROUP_COLOR[g], label=t, markersize=5)
                        for g, t in (("normal", "정상 (기준 밖)"), ("contaminated", "오염만"), ("damaged", "파손"))]
            fig.legend(handles=handles, loc="outside upper left", ncol=4, frameon=False)
            if shown is not None:
                bar = fig.colorbar(shown, ax=axes.ravel().tolist(), shrink=0.6, aspect=25, pad=0.01)
                bar.set_label("가장 가까운 기준 패치까지 거리 / 임계값 (종류별 패널)")
                bar.ax.axhline(1.0, color=TEXT, linewidth=1)
            fig.suptitle(f"UMAP (코사인, 이웃 {args.neighbors}) · {CHANNEL_KO[channel]} · {view}: 기준 패치 {len(bank):,} 개 + "
                         f"드럼 패치 {len(feats):,} 개", color=TEXT, fontsize=11)
            fig.savefig(args.folder / f"umap_{channel}_{view}.png")
            plt.close(fig)

            keep = np.random.default_rng(0).permutation(len(bank))[:args.page_bank]
            page["keys"][f"{channel}__{view}"] = dict(
                channel=channel, view=view, threshold=thr,
                bank=np.round(yb[keep], 3).tolist(),
                drums=[[round(float(yd[n, 0]), 3), round(float(yd[n, 1]), 3), int(drum[n]), classes.index(cls[n]) if cls[n] in classes else -1,
                        round(float(ratio[n]), 3), int(bool(top[n])), int(row[n]), int(col[n]), int(bool(both[n]))] for n in range(len(yd))])
            print(f"{channel:5s} {view:13s} UMAP 점 {len(Y):,} 개", flush=True)
    page["drum_fields"] = ["x", "y", "drum", "class", "ratio", "top", "row", "col", "damaged_and_stained"]
    (args.folder / "umap.json").write_text(json.dumps(page, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")
    print(f"FEATURE_UMAP_DONE {args.folder}", flush=True)


if __name__ == "__main__":
    main()
