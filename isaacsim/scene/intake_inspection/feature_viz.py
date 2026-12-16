"""외형 검사의 표상 보기: AnomalyDINO 가 드럼 영상에서 뽑는 DINOv2 패치 특징을 그림으로 봅니다 (모델용 venv, matplotlib).

    isaacsim/scene/intake_inspection/models.sh -m intake_inspection.feature_viz

두 갈래를 장면(카메라 + 드럼 위치)마다 봅니다.
  rgb    색 영상 (RGB) 을 그대로 넣은 것. 실행 때의 외형 모델 (damage.models 의 anomalydino)
  shape  형상 채널: 깊이 영상을 회색 그림으로 바꿔 넣은 것 (contamination.shape_model, 파손과 겉면 오염을 가름)

기준(정상 드럼 패치 특징 모음)은 실행 때 쓰는 파일 (models/weights/inspection/) 을 그대로 읽고, 모은 영상
(artifacts/intake_inspection/calibration/) 의 드럼을 기준 정상 · 정상(기준 밖) · 오염만 · 파손 5 종으로 나눠
실행 때와 같은 방법(drum_vision.anomaly.anomalydino)으로 특징과 거리를 다시 계산합니다. 학습 · 기준 수정은 하지 않습니다.

출력 (artifacts/intake_inspection/feature_viz/, Git 제외):
  pipeline.png                    드럼 하나로 본 표상 뽑기 순서 (잘라 내기, 드럼 영역, 모델 입력 · 패치 격자, 특징, 거리)
  <갈래>_<장면>_bank.png          기준 패치 특징: 주성분 3 개를 RGB 로 칠한 기준 영상과 주성분 평면의 분포
  <갈래>_<장면>_classes.png       종류마다 대표 드럼 하나: 입력, 특징 (기준 주성분 색), 가장 가까운 기준 패치까지 거리
  <갈래>_<장면>_sheet_<종류>.jpg  그 종류의 모든 드럼: 입력 위에 거리
  scores.png                      드럼 점수 / 임계값 (종류별, 갈래 · 장면별)
  drums.png                       드럼 하나를 "기준과 가장 다른 패치들의 차이 벡터 평균" 으로 줄여 주성분 평면에 놓은 것
  similarity.png                  종류마다 평균 차이 벡터끼리의 코사인 유사도
  summary.json                    숫자 요약 (드럼마다 종류 · 점수 비 포함)
  features.npz                    UMAP 용 패치 특징: 장면 · 갈래마다 기준 패치 일부와 드럼마다 거리 상위 1 % + 임의 패치 (feature_umap.py 가 읽음)
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from . import inspection as ins
from .inspection_fit import load_captures

CHANNELS = ("rgb", "shape")
CHANNEL_KO = {"rgb": "색 영상 (RGB)", "shape": "형상 채널 (깊이 그림)"}
CLASSES = ("reference", "normal", "contaminated", "dents", "dent_side", "crushed_top", "buckled", "squashed")
CLASS_KO = {"reference": "기준 정상", "normal": "정상 (기준 밖)", "contaminated": "오염만", "dents": "찌그러짐 여러 개",
            "dent_side": "포크 충돌", "crushed_top": "윗테 눌림", "buckled": "좌굴", "squashed": "옆 눌림"}
GROUP_COLOR = {"normal": "#257de0", "contaminated": "#f47230", "damaged": "#00b894"}   # 범주 색 1 ~ 3 번
TEXT, MUTED, FAINT = "#191919", "#666666", "#c8c8c8"
TOP_FRACTION = 0.01          # AnomalyDINO 점수 = 패치 거리 상위 1 % 평균 (drum_vision.anomaly.anomalydino)
SCATTER_POINTS = 20000


def parse_args():
    default_out = ins.ARTIFACTS / ins.CALIBRATION_DIR.name.replace("calibration", "feature_viz", 1)
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", type=Path, default=ins.CALIBRATION_DIR, help="모은 영상 폴더 (intake_line.sh --calibrate)")
    ap.add_argument("--weights", type=Path, default=ins.WEIGHTS_DIR, help="기준 폴더 (inspection_fit 출력)")
    ap.add_argument("--out", type=Path, default=default_out, help="그림을 쓸 폴더")
    ap.add_argument("--bank-sample", type=int, default=60000, help="기준 주성분을 구할 때 뽑는 패치 수")
    ap.add_argument("--umap-bank", type=int, default=6000, help="features.npz 에 넣는 기준 패치 수 (UMAP 용, feature_umap.py)")
    ap.add_argument("--umap-patches", type=int, default=30, help="features.npz 에 드럼마다 넣는 임의 패치 수 (거리 상위 1 % 패치는 모두 넣음)")
    return ap.parse_args()


def group(cls: str) -> str:
    return "normal" if cls in ("reference", "normal") else "contaminated" if cls == "contaminated" else "damaged"


def label(cls: str) -> str:
    return f"{CLASS_KO[cls]}\n({cls})" if cls not in ("reference", "normal", "contaminated") else CLASS_KO[cls]


def crop(image, box):
    x0, y0, x1, y1 = box
    return image[y0:y1, x0:x1]


def representatives(info, rec, views):
    """종류마다 대표 드럼: 오염이 같이 있지 않은 드럼 중 점수 비(평균)가 가운데인 것. 기준 정상은 첫 드럼."""
    reps = {}
    for cls in CLASSES:
        members = [i for i, d in info.items() if d["cls"] == cls]
        if not members:
            continue
        if cls == "reference":
            reps[cls] = members[0]
            continue
        pool = [i for i in members if not info[i]["contaminated"] or not info[i]["damage"]] or members
        channel = "shape" if group(cls) == "damaged" else "rgb"
        value = {i: float(np.mean([rec[(channel, v)][i]["ratio"] for v in views])) for i in pool}
        ordered = sorted(pool, key=value.get)
        reps[cls] = ordered[len(ordered) // 2]
    return reps


def main():
    args = parse_args()
    import cv2
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import colormaps
    from matplotlib.colors import LinearSegmentedColormap
    from matplotlib.lines import Line2D
    from matplotlib.patches import Rectangle
    import torch
    import torch.nn.functional as F

    from drum_vision import depth_shape
    from drum_vision.anomaly.backbone import grid_mask
    from drum_vision.anomaly.bank import load_masks, read_rgb

    from .models import AnomalyDINO, Backbone      # 가중치 폴더(models/weights)를 알려 줌

    from matplotlib import font_manager

    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/truetype/nanum/NanumGothic.ttf"):
        if Path(path).is_file():                                 # 한글 글꼴 (없으면 한글이 네모로 나옴)
            font_manager.fontManager.addfont(path)
    plt.rcParams.update({
        "font.family": ["Noto Sans CJK JP", "NanumGothic", "DejaVu Sans"], "axes.unicode_minus": False,
        "font.size": 9, "axes.titlesize": 9, "axes.edgecolor": "#999999", "axes.labelcolor": TEXT,
        "xtick.color": MUTED, "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False,
        "figure.dpi": 110, "savefig.dpi": 130, "savefig.facecolor": "white"})
    dist_cmap = colormaps["Oranges"].copy()
    dist_cmap.set_bad("white")
    diverging = LinearSegmentedColormap.from_list("blue_gray_orange", ["#257de0", "#e6e6e6", "#f47230"])

    calib = json.loads((args.weights / "calibration.json").read_text(encoding="utf-8"))
    signature = hashlib.sha256((args.data / "captures.jsonl").read_bytes()).hexdigest()[:16]
    if calib.get("data_signature") != signature:
        print(f"경고: {args.weights.name} 의 기준은 다른 영상으로 만든 것입니다 ({calib.get('data')}). 기준 / 정상 구분이 맞지 않을 수 있습니다", flush=True)
    drums = load_captures(args.data)
    views = list(calib["views"])
    boxes = {v: tuple(calib["views"][v]["box"]) for v in views}
    train = set(calib["normal_train"])
    ids = [i for i in drums if all(v in drums[i] for v in views)]
    info = {}
    for i in ids:
        row = drums[i][views[0]]
        cls = "reference" if i in train else (row["damage"] or ("contaminated" if row.get("contaminated") else "normal"))
        info[i] = dict(cls=cls, contaminated=bool(row.get("contaminated")), damage=row["damage"])
    counts = {c: sum(d["cls"] == c for d in info.values()) for c in CLASSES}
    print("드럼 " + ", ".join(f"{c} {n}" for c, n in counts.items()), flush=True)

    masks = load_masks(args.weights)
    shape_cal = calib["shape"]["anomalydino"]
    shape_opt = shape_cal["options"]
    channel_mask = {}
    threshold = {}
    bank_path = {}
    for v in views:
        channel_mask[("rgb", v)] = masks[v]
        channel_mask[("shape", v)] = depth_shape.inner_mask(masks[v], float(shape_opt.get("edge_px", 0) or 0))
        threshold[("rgb", v)] = float(calib["models"]["anomalydino"]["views"][v]["threshold"])
        threshold[("shape", v)] = float(shape_cal["views"][v]["threshold"])
        bank_path[("rgb", v)] = args.weights / "anomalydino" / f"{v}.pt"
        bank_path[("shape", v)] = args.weights / "shape_anomalydino" / f"{v}.pt"

    def model_input(channel, view, i):
        row = drums[i][view]
        if channel == "rgb":
            return crop(read_rgb(row["rgb"]), boxes[view])
        lo, hi = shape_cal["views"][view]["depth_range"]                 # 깊이 영상은 찍을 때 이미 장면 영역으로 잘라 저장됨
        return depth_shape.depth_image(np.load(row["depth"]), lo, hi, float(shape_opt["blur_px"]))

    backbones = {}

    @torch.no_grad()
    def extract(backbone, resolution, layers, image, mask):
        """drum_vision.anomaly.AnomalyDINO._features 와 같은 계산: 패치 토큰 -> 마스크 패치만 -> L2 정규화."""
        x = backbone.preprocess(image, resolution)
        if layers is None:
            tokens = backbone.tokens(x)[0]
        else:
            stack = backbone.tokens(x, layers)[:, 0]
            tokens = stack[0] if len(stack) == 1 else F.normalize(stack.float(), dim=-1).mean(0)
        grid = tuple(int(g) for g in tokens.shape[:2])
        keep = grid_mask(mask, grid, tokens.device)
        feats = F.normalize(tokens.reshape(-1, tokens.shape[-1]).float()[keep], dim=-1)
        return feats, keep, grid, tuple(int(s) for s in x.shape[-2:])

    @torch.no_grad()
    def nearest(memory, feats, chunk=256):
        sims, index = [], []
        for part in feats.split(chunk):
            s, j = (part @ memory.T).max(dim=1)
            sims.append(s)
            index.append(j)
        return (1.0 - torch.cat(sims)).clamp_min(0.0), torch.cat(index)

    def overlay_tile(image, dist, meta, thr, height, text):
        h_img, w_img = image.shape[:2]
        gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY).astype(np.float32)
        base = np.repeat(gray[..., None], 3, -1)
        gw, gh = int(round(meta["insize"][1] * meta["scale"])), int(round(meta["insize"][0] * meta["scale"]))
        up = cv2.resize(np.nan_to_num(dist, nan=-1.0).astype(np.float32), (gw, gh), interpolation=cv2.INTER_NEAREST)
        canvas = np.full((h_img, w_img), -1.0, np.float32)
        canvas[:min(gh, h_img), :min(gw, w_img)] = up[:h_img, :w_img]
        level = np.clip(canvas / (2.0 * thr), 0.0, 1.0)
        color = colormaps["Oranges"](level)[..., :3] * 255.0
        alpha = np.where(canvas >= 0.0, 0.2 + 0.75 * level, 0.0)[..., None]
        out = np.clip(base * (1.0 - alpha) + color * alpha, 0, 255).astype(np.uint8)
        width = int(round(w_img * height / h_img))
        out = cv2.cvtColor(cv2.resize(out, (width, height), interpolation=cv2.INTER_AREA), cv2.COLOR_RGB2BGR)
        cv2.rectangle(out, (0, 0), (width, 18), (0, 0, 0), -1)
        cv2.putText(out, text, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
        return out

    args.out.mkdir(parents=True, exist_ok=True)
    rec, meta = {}, {}
    store = {}                                                   # features.npz 에 넣을 것
    for channel in CHANNELS:
        for view in views:
            key = (channel, view)
            state = torch.load(bank_path[key], map_location="cpu", weights_only=True)
            name, resolution, layers = state["backbone"], int(state["resolution"]), state["layers"]
            if name not in backbones:
                backbones[name] = Backbone(name)
            backbone = backbones[name]
            memory = state["memory"].to(backbone.device).float()
            del state
            # 기준 패치들의 주성분 (뽑은 일부로 계산)
            gen = torch.Generator().manual_seed(0)
            pick = torch.randperm(len(memory), generator=gen)[:args.bank_sample].to(memory.device)
            sample = memory[pick]
            center = sample.mean(0)
            _, sv, vh = torch.linalg.svd(sample - center, full_matrices=False)
            comps = vh[:3]
            var = ((sv ** 2) / (sv ** 2).sum()).cpu().numpy()
            proj = ((sample - center) @ comps.T).cpu().numpy()
            lo, hi = np.percentile(proj, 1, axis=0), np.percentile(proj, 99, axis=0)
            colors = np.clip((proj - lo) / (hi - lo), 0.0, 1.0)
            thr = threshold[key]
            mask = channel_mask[key]
            rec[key] = {}
            pick_gen = torch.Generator().manual_seed(1)
            parts = dict(feats=[], drum=[], dist=[], top=[], row=[], col=[])
            sheets = {c: [] for c in CLASSES}
            sanity = []
            kept = []
            for n, i in enumerate(ids):
                image = model_input(channel, view, i)
                feats, keep, grid, insize = extract(backbone, resolution, layers, image, mask)
                dist, idx = nearest(memory, feats)
                full = torch.zeros(grid[0] * grid[1], device=feats.device)
                full[keep] = dist
                top = int(full.numel() * TOP_FRACTION)
                ranked = torch.sort(full, descending=True).values
                score = float(ranked[:top].mean()) if top else float(ranked[0])
                order = torch.argsort(dist, descending=True)[:max(top, 1)]
                resid = (feats[order] - memory[idx[order]]).mean(0).cpu().numpy()
                keep_np = keep.cpu().numpy()
                pc = ((feats - center) @ comps.T).cpu().numpy()
                pca = np.full((grid[0] * grid[1], 3), np.nan, np.float32)
                pca[keep_np] = np.clip((pc - lo) / (hi - lo), 0.0, 1.0)
                dmap = np.full(grid[0] * grid[1], np.nan, np.float32)
                dmap[keep_np] = dist.cpu().numpy()
                rec[key][i] = dict(score=score, ratio=score / thr, pca=pca.reshape(*grid, 3), dist=dmap.reshape(grid),
                                   resid=resid, kept=int(keep_np.sum()), over=float((dist > thr).float().mean()))
                if info[i]["cls"] != "reference":                # 기준 드럼의 패치는 기준에 그대로 들어 있어 뺌
                    extra = torch.randperm(len(feats), generator=pick_gen)[:args.umap_patches].to(order.device)
                    chosen = torch.unique(torch.cat([order, extra]))
                    where = np.flatnonzero(keep_np)[chosen.cpu().numpy()]
                    parts["feats"].append(feats[chosen].half().cpu().numpy())
                    parts["drum"].append(np.full(len(chosen), i, np.int32))
                    parts["dist"].append(dist[chosen].cpu().numpy().astype(np.float32))
                    parts["top"].append(torch.isin(chosen, order).cpu().numpy())
                    parts["row"].append((where // grid[1]).astype(np.int16))
                    parts["col"].append((where % grid[1]).astype(np.int16))
                kept.append(int(keep_np.sum()))
                if n == 0:
                    meta[key] = dict(insize=insize, grid=grid, scale=min(image.shape[:2]) / resolution,
                                     crop=tuple(image.shape[:2]))
                if n < 3:                                        # 실행 때의 모델 점수와 같은지
                    model = AnomalyDINO(backbone, resolution=resolution, layers=layers)
                    model.memory = memory
                    sanity.append(abs(model.score(image, mask).score - score))
                cls = info[i]["cls"]
                tag = f"#{i} x{score / thr:.2f}" + (" +stain" if info[i]["contaminated"] and info[i]["damage"] else "")
                sheets[cls].append(overlay_tile(image, rec[key][i]["dist"], meta[key], thr, 240, tag))
            for cls, tiles in sheets.items():
                if not tiles:
                    continue
                width = max(t.shape[1] for t in tiles)
                tiles = [np.pad(t, ((0, 0), (0, width - t.shape[1]), (0, 0)), constant_values=255) for t in tiles]
                rows = []
                for k in range(0, len(tiles), 8):
                    row = tiles[k:k + 8]
                    row += [np.full_like(tiles[0], 255)] * (8 - len(row)) if len(tiles) > 8 else []
                    rows.append(np.hstack(row))
                cv2.imwrite(str(args.out / f"{channel}_{view}_sheet_{cls}.jpg"), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 85])
            refs = sorted(i for i in ids if info[i]["cls"] == "reference")
            ref_patches = sum(rec[key][i]["kept"] for i in refs)
            meta[key].update(bank_patches=int(len(memory)), dim=int(memory.shape[1]), backbone=name, resolution=resolution,
                             var=var[:3].tolist(), copies=round(len(memory) / max(ref_patches, 1), 2), kept_mean=float(np.mean(kept)),
                             threshold=thr, sanity_max_diff=float(max(sanity)), scatter=proj[:SCATTER_POINTS, :2],
                             scatter_color=colors[:SCATTER_POINTS])
            print(f"{channel:5s} {view:13s} 기준 패치 {len(memory):,} x {memory.shape[1]} ({name} @ {resolution}, 기준 드럼 패치의 "
                  f"{meta[key]['copies']:.1f} 배), 격자 {grid[0]}x{grid[1]}, 드럼 패치 평균 {np.mean(kept):.0f}, 주성분 1~3 "
                  f"{var[0]:.1%} {var[1]:.1%} {var[2]:.1%}, 점수 차이(실행 모델과) {max(sanity):.1e}", flush=True)
            prefix = f"{channel}__{view}__"
            store[prefix + "bank"] = memory[pick[:args.umap_bank]].half().cpu().numpy()
            for part, values in parts.items():
                store[prefix + part] = np.concatenate(values)
            store[prefix + "threshold"] = np.float32(thr)
            del memory, sample
            if torch.cuda.is_available():
                torch.cuda.empty_cache()

    reps = representatives(info, rec, views)
    classes = [c for c in CLASSES if c in reps]

    def extent(key):
        hh, ww = meta[key]["insize"]
        s = meta[key]["scale"]
        return [0, ww * s, hh * s, 0]

    def clean(ax):
        ax.set_xticks([])
        ax.set_yticks([])
        for spine in ax.spines.values():
            spine.set_visible(False)

    def outline(ax, key):
        ax.contour(channel_mask[key].astype(float), levels=[0.5], colors=[MUTED], linewidths=0.6)

    def pca_image(grid):
        return np.where(np.isnan(grid), 1.0, grid)

    # ---- 기준 패치 특징 ---------------------------------------------------------------------------------------
    for key in rec:
        channel, view = key
        m = meta[key]
        refs = sorted(i for i in ids if info[i]["cls"] == "reference")
        picks = [refs[k] for k in np.linspace(0, len(refs) - 1, 4).round().astype(int)]
        h, w = m["crop"]
        fig = plt.figure(figsize=(15.5, 2 * 2.6 * h / w + 1.0), layout="constrained")
        gs = fig.add_gridspec(2, 6)
        for c, i in enumerate(picks):
            ax = fig.add_subplot(gs[0, c])
            ax.imshow(model_input(channel, view, i))
            outline(ax, key)
            clean(ax)
            ax.set_title(f"기준 드럼 #{i}", color=TEXT)
            ax = fig.add_subplot(gs[1, c])
            ax.imshow(pca_image(rec[key][i]["pca"]), extent=extent(key), interpolation="nearest")
            ax.set_xlim(0, w)
            ax.set_ylim(h, 0)
            clean(ax)
            if c == 0:
                ax.set_ylabel("패치 특징\n(주성분 1~3 → RGB)", color=TEXT)
        ax = fig.add_subplot(gs[:, 4:])
        ax.scatter(m["scatter"][:, 0], m["scatter"][:, 1], c=m["scatter_color"], s=2, alpha=0.6, linewidths=0, rasterized=True)
        ax.set_xlabel(f"주성분 1 ({m['var'][0]:.1%})")
        ax.set_ylabel(f"주성분 2 ({m['var'][1]:.1%})")
        ax.set_title(f"기준 패치 {min(SCATTER_POINTS, m['bank_patches']):,} 개 (전체 {m['bank_patches']:,} 개, {m['dim']} 차원)\n"
                     "점 색 = 왼쪽 그림과 같은 주성분 색", color=TEXT)
        ax.grid(color="#eeeeee", linewidth=0.6)
        fig.suptitle(f"{CHANNEL_KO[channel]} · {view}: 기준 (정상 드럼 {len(refs)} 개, 상하좌우로 민 것 포함 {m['copies']:.0f} 벌) 의 "
                     f"DINOv2 패치 특징", color=TEXT, fontsize=11)
        fig.savefig(args.out / f"{channel}_{view}_bank.png")
        plt.close(fig)

    # ---- 종류마다 대표 드럼 ---------------------------------------------------------------------------------
    for key in rec:
        channel, view = key
        m = meta[key]
        thr = m["threshold"]
        h, w = m["crop"]
        fig, axes = plt.subplots(4, len(classes), figsize=(2.05 * len(classes) + 0.9, 4 * 2.05 * h / w + 1.3),
                                 layout="constrained", squeeze=False)
        image_dist = image_rel = None
        for c, cls in enumerate(classes):
            i = reps[cls]
            r = rec[key][i]
            axes[0, c].imshow(model_input(channel, view, i))
            outline(axes[0, c], key)
            axes[1, c].imshow(pca_image(r["pca"]), extent=extent(key), interpolation="nearest")
            image_dist = axes[2, c].imshow(r["dist"], extent=extent(key), cmap=dist_cmap, vmin=0.0, vmax=2.0 * thr,
                                           interpolation="nearest")
            outline(axes[2, c], key)
            peak = float(np.nanmax(r["dist"])) or 1.0
            image_rel = axes[3, c].imshow(r["dist"] / peak, extent=extent(key), cmap=dist_cmap, vmin=0.0, vmax=1.0,
                                          interpolation="nearest")
            outline(axes[3, c], key)
            axes[3, c].set_xlabel(f"임계값 넘는 패치 {r['over']:.0%}", color=MUTED, fontsize=8)
            for ax in axes[:, c]:
                ax.set_xlim(0, w)
                ax.set_ylim(h, 0)
                clean(ax)
            extra = " +오염" if info[i]["contaminated"] and info[i]["damage"] else ""
            axes[0, c].set_title(f"{label(cls)}\n#{i}{extra}  점수 {r['ratio']:.2f} x 임계값", color=TEXT, fontsize=8.5)
        axes[0, 0].set_ylabel("모델 입력", color=TEXT)
        axes[1, 0].set_ylabel("패치 특징\n(기준 주성분 → RGB)", color=TEXT)
        axes[2, 0].set_ylabel("가장 가까운 기준\n패치까지 거리", color=TEXT)
        axes[3, 0].set_ylabel("드럼 안에서 상대 거리\n(그 드럼 최댓값 = 1)", color=TEXT)
        bar = fig.colorbar(image_dist, ax=axes[2, :], shrink=0.9, aspect=12, pad=0.01)
        bar.set_label(f"코사인 거리 (임계값 {thr:.4f})", color=TEXT)
        bar.ax.axhline(thr, color=TEXT, linewidth=1)
        bar = fig.colorbar(image_rel, ax=axes[3, :], shrink=0.9, aspect=12, pad=0.01)
        bar.set_label("거리 / 그 드럼 최댓값", color=TEXT)
        fig.suptitle(f"{CHANNEL_KO[channel]} · {view}: 종류마다 대표 드럼 (오염이 같이 없는 드럼 중 점수가 가운데인 것)",
                     color=TEXT, fontsize=11)
        fig.savefig(args.out / f"{channel}_{view}_classes.png")
        plt.close(fig)

    # ---- 점수 / 임계값 ---------------------------------------------------------------------------------------
    scored = [c for c in CLASSES if c != "reference" and counts[c]]
    rng = np.random.default_rng(0)
    fig, axes = plt.subplots(len(CHANNELS), len(views), figsize=(6.6 * len(views), 4.2 * len(CHANNELS)), layout="constrained",
                             squeeze=False)
    summary = dict(data=str(args.data), weights=str(args.weights), counts=counts, representatives=reps, channels={})
    for r_, channel in enumerate(CHANNELS):
        for c_, view in enumerate(views):
            key = (channel, view)
            ax = axes[r_, c_]
            per = {}
            for x, cls in enumerate(scored):
                members = [i for i in ids if info[i]["cls"] == cls]
                ratios = np.array([rec[key][i]["ratio"] for i in members])
                jitter = rng.uniform(-0.2, 0.2, len(members))
                color = GROUP_COLOR[group(cls)]
                both = np.array([info[i]["contaminated"] and bool(info[i]["damage"]) for i in members])
                ax.scatter(x + jitter[~both], ratios[~both], s=22, color=color, linewidths=0, alpha=0.9, zorder=3)
                if both.any():
                    ax.scatter(x + jitter[both], ratios[both], s=24, facecolors="none", edgecolors=color, linewidths=1.2, zorder=3)
                over = int((ratios > 1.0).sum())
                ax.text(x, 1.02, f"{over}/{len(members)}", transform=ax.get_xaxis_transform(), ha="center", va="bottom",
                        color=TEXT, fontsize=8)
                per[cls] = dict(n=len(members), over=over, median_ratio=float(np.median(ratios)), min_ratio=float(ratios.min()),
                                max_ratio=float(ratios.max()),
                                median_over_patches=float(np.median([rec[key][i]["over"] for i in members])))
            ax.axhline(1.0, color=TEXT, linewidth=1, linestyle="--", zorder=2)
            ax.text(len(scored) - 0.5, 1.0, " 임계값", va="bottom", ha="right", color=TEXT, fontsize=8)
            ax.set_yscale("log")
            ax.set_xticks(range(len(scored)), [label(c) for c in scored], fontsize=8)
            ax.set_xlim(-0.6, len(scored) - 0.4)
            ax.set_ylabel("드럼 점수 / 임계값 (로그)")
            ax.set_title(f"{CHANNEL_KO[channel]} · {view}", color=TEXT, pad=16)
            ax.grid(axis="y", color="#eeeeee", linewidth=0.6)
            m = meta[key]
            summary["channels"].setdefault(channel, {})[view] = dict(
                threshold=m["threshold"], bank_patches=m["bank_patches"], dim=m["dim"], backbone=m["backbone"],
                resolution=m["resolution"], grid=list(m["grid"]), drum_patches_mean=round(m["kept_mean"], 1),
                bank_copies=m["copies"], pca_variance=[round(v, 4) for v in m["var"]], sanity_max_diff=m["sanity_max_diff"],
                classes=per)
    handles = [Line2D([], [], marker="o", linestyle="", color=GROUP_COLOR[g], label=t, markersize=6)
               for g, t in (("normal", "정상"), ("contaminated", "오염만"), ("damaged", "파손"))]
    handles.append(Line2D([], [], marker="o", linestyle="", markerfacecolor="none", markeredgecolor=GROUP_COLOR["damaged"],
                          label="파손 + 오염", markersize=6))
    fig.legend(handles=handles, loc="outside lower center", ncol=4, frameon=False)
    fig.suptitle("드럼 점수 (패치 거리 상위 1 % 평균) / 임계값. 위 숫자 = 임계값을 넘은 드럼 / 전체", color=TEXT, fontsize=11)
    fig.savefig(args.out / "scores.png")
    plt.close(fig)

    # ---- 드럼 단위 표상: 기준과 가장 다른 패치들의 차이 벡터 -----------------------------------------------------
    others = [i for i in ids if info[i]["cls"] != "reference"]
    panel = [c for c in CLASSES if c != "reference" and counts[c]]
    fig, axes = plt.subplots(len(CHANNELS), len(panel), figsize=(2.35 * len(panel), 2.5 * len(CHANNELS) + 0.8),
                             layout="constrained", squeeze=False)
    sims = {}
    for r_, channel in enumerate(CHANNELS):
        X = np.stack([np.concatenate([rec[(channel, v)][i]["resid"] for v in views]) for i in others])
        Xc = X - X.mean(0)
        _, sv, vt = np.linalg.svd(Xc, full_matrices=False)
        P = Xc @ vt[:2].T
        var = sv ** 2 / (sv ** 2).sum()
        pad = 0.08 * (P.max(0) - P.min(0))
        for c_, cls in enumerate(panel):
            ax = axes[r_, c_]
            ax.scatter(P[:, 0], P[:, 1], s=8, color=FAINT, linewidths=0)
            sel = np.array([info[i]["cls"] == cls for i in others])
            both = np.array([info[i]["contaminated"] and bool(info[i]["damage"]) for i in others])
            color = GROUP_COLOR[group(cls)]
            ax.scatter(P[sel & ~both, 0], P[sel & ~both, 1], s=20, color=color, linewidths=0, zorder=3)
            if (sel & both).any():
                ax.scatter(P[sel & both, 0], P[sel & both, 1], s=22, facecolors="none", edgecolors=color, linewidths=1.2, zorder=3)
            ax.set_xlim(P[:, 0].min() - pad[0], P[:, 0].max() + pad[0])
            ax.set_ylim(P[:, 1].min() - pad[1], P[:, 1].max() + pad[1])
            ax.set_xticks([])
            ax.set_yticks([])
            if r_ == 0:
                ax.set_title(label(cls), color=TEXT)
            if c_ == 0:
                ax.set_ylabel(f"{CHANNEL_KO[channel]}\n주성분 2 ({var[1]:.0%})", color=TEXT)
            if r_ == len(CHANNELS) - 1:
                ax.set_xlabel(f"주성분 1 ({var[0]:.0%})")
        means = np.stack([X[[info[i]["cls"] == c for i in others]].mean(0) for c in panel])
        unit = means / np.maximum(np.linalg.norm(means, axis=1, keepdims=True), 1e-12)
        sims[channel] = unit @ unit.T
    fig.suptitle("드럼 하나 = 장면마다 '기준과 가장 먼 패치(상위 1 %) 의 특징 - 가장 가까운 기준 패치 특징' 평균을 이어 붙인 벡터. "
                 "회색 = 다른 종류 드럼, 속 빈 점 = 파손 + 오염", color=TEXT, fontsize=10)
    fig.savefig(args.out / "drums.png")
    plt.close(fig)

    fig, axes = plt.subplots(1, len(CHANNELS), figsize=(6.2 * len(CHANNELS), 5.4), layout="constrained", squeeze=False)
    short = {c: CLASS_KO[c] if c in ("normal", "contaminated") else c for c in panel}
    short["normal"] = "정상"
    for c_, channel in enumerate(CHANNELS):
        ax = axes[0, c_]
        im = ax.imshow(sims[channel], cmap=diverging, vmin=-1, vmax=1)
        for a in range(len(panel)):
            for b in range(len(panel)):
                value = sims[channel][a, b]
                ax.text(b, a, f"{value:.2f}", ha="center", va="center", fontsize=8, color="white" if abs(value) > 0.7 else TEXT)
        ax.set_xticks(range(len(panel)), [short[c] for c in panel], rotation=35, ha="right")
        ax.set_yticks(range(len(panel)), [short[c] for c in panel])
        ax.set_title(CHANNEL_KO[channel], color=TEXT)
        for spine in ax.spines.values():
            spine.set_visible(False)
        summary.setdefault("class_similarity", {})[channel] = dict(classes=panel, matrix=np.round(sims[channel], 3).tolist())
    fig.colorbar(im, ax=axes[0, :], shrink=0.8, label="코사인 유사도")
    fig.suptitle("종류마다 평균 차이 벡터 (drums.png 의 벡터) 끼리의 코사인 유사도", color=TEXT, fontsize=11)
    fig.savefig(args.out / "similarity.png")
    plt.close(fig)

    # ---- 표상 뽑기 순서 (드럼 하나) -----------------------------------------------------------------------------
    view = views[0]
    both = [i for i in others if info[i]["contaminated"] and info[i]["damage"]]
    pool = both or [i for i in others if info[i]["damage"]]
    demo = max(pool, key=lambda i: min(rec[("rgb", view)][i]["ratio"], rec[("shape", view)][i]["ratio"]))
    row = drums[demo][view]
    full_rgb, depth_crop = read_rgb(row["rgb"]), np.load(row["depth"])
    x0, y0, x1, y1 = boxes[view]
    fig, axes = plt.subplots(2, 5, figsize=(19, 8.4), layout="constrained")
    lo_d, hi_d = shape_cal["views"][view]["depth_range"]
    for r_, channel in enumerate(CHANNELS):
        key = (channel, view)
        m = meta[key]
        h, w = m["crop"]
        hh, ww = m["insize"]
        image = model_input(channel, view, demo)
        r = rec[key][demo]
        ax = axes[r_, 0]
        if channel == "rgb":
            ax.imshow(full_rgb)
            ax.set_title(f"① 카메라 영상 {full_rgb.shape[1]}x{full_rgb.shape[0]} 에서\n장면 영역 {x1 - x0}x{y1 - y0} 을 잘라 냄", color=TEXT)
        else:
            valid = np.isfinite(depth_crop) & (depth_crop > 0)
            ax.imshow(np.where(valid, depth_crop, np.nan), cmap="Blues", vmin=np.percentile(depth_crop[valid], 1),
                      vmax=np.percentile(depth_crop[valid], 99))
            ax.set_title("① 같은 순간의 깊이 영상 (m, 진할수록 멂).\n찍을 때 같은 장면 영역만 잘라 저장함", color=TEXT)
        if channel == "rgb":
            ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="#f47230", linewidth=1.5))
        clean(ax)
        ax = axes[r_, 1]
        shown = image.astype(np.float32)
        shown = np.where(channel_mask[key][..., None], shown, shown * 0.3).astype(np.uint8)
        ax.imshow(shown)
        outline(ax, key)
        clean(ax)
        if channel == "rgb":
            ax.set_title("② 드럼 영역 (정상 드럼 깊이 - 빈 벨트 깊이 > 3 cm,\n12 px 넓힘) 밖은 점수에서 뺌", color=TEXT)
        else:
            ax.set_title(f"② 회색 그림: 깊이 {lo_d:.2f} ~ {hi_d:.2f} m 를 밝기 255 ~ 0 으로\n(가까울수록 밝게, 흐림 {shape_opt['blur_px']:g} px). "
                         f"윤곽선 {shape_opt.get('edge_px', 0)} px 띠는 뺌", color=TEXT)
        ax = axes[r_, 2]
        resized = cv2.resize(image, (int(round(w / m["scale"])), int(round(h / m["scale"]))), interpolation=cv2.INTER_AREA)[:hh, :ww]
        keep = ~np.isnan(r["dist"])
        dim = np.kron(keep, np.ones((14, 14), bool))[:resized.shape[0], :resized.shape[1]]
        ax.imshow(np.where(dim[..., None], resized, (resized * 0.3).astype(np.uint8)))
        for g in range(0, ww + 1, 14):
            ax.axvline(g - 0.5, color="white", linewidth=0.25, alpha=0.6)
        for g in range(0, hh + 1, 14):
            ax.axhline(g - 0.5, color="white", linewidth=0.25, alpha=0.6)
        clean(ax)
        ax.set_title(f"③ 짧은 변 {m['resolution']} px 로 줄임 → {ww}x{hh}, 14 px 패치 {m['grid'][1]}x{m['grid'][0]} 개.\n"
                     f"드럼 영역이 절반 넘는 패치 {r['kept']} 개만 씀", color=TEXT)
        ax = axes[r_, 3]
        ax.imshow(pca_image(r["pca"]), interpolation="nearest")
        clean(ax)
        ax.set_title(f"④ {m['backbone']} 마지막 블록 패치 토큰 {m['dim']} 차원,\nL2 정규화. 색 = 기준 주성분 1~3", color=TEXT)
        ax = axes[r_, 4]
        im = ax.imshow(r["dist"], cmap=dist_cmap, vmin=0, vmax=2 * m["threshold"], interpolation="nearest")
        clean(ax)
        ax.set_title(f"⑤ 기준 패치 {m['bank_patches']:,} 개 중 가장 가까운 것까지\n코사인 거리. 점수 = 상위 1 % 평균 = "
                     f"{r['score']:.4f} ({r['ratio']:.2f} x 임계값)", color=TEXT)
        fig.colorbar(im, ax=ax, shrink=0.8, label="코사인 거리")
        axes[r_, 0].set_ylabel(CHANNEL_KO[channel], color=TEXT, fontsize=11)
    fig.suptitle(f"표상 뽑기: 드럼 #{demo} ({info[demo]['damage']}{' + 오염' if info[demo]['contaminated'] else ''}), 장면 {view}",
                 color=TEXT, fontsize=12)
    fig.savefig(args.out / "pipeline.png")
    plt.close(fig)

    summary["pipeline_drum"] = demo
    summary["drums"] = [dict(drum=i, cls=info[i]["cls"], contaminated=info[i]["contaminated"],
                             ratio={f"{c}__{v}": round(rec[(c, v)][i]["ratio"], 4) for c in CHANNELS for v in views},
                             over={f"{c}__{v}": round(rec[(c, v)][i]["over"], 4) for c in CHANNELS for v in views}) for i in ids]
    store["drum_ids"] = np.array(ids, np.int32)
    store["drum_class"] = np.array([info[i]["cls"] for i in ids])
    store["drum_contaminated"] = np.array([info[i]["contaminated"] for i in ids])
    store["classes"] = np.array(CLASSES)
    store["views"] = np.array(views)
    np.savez_compressed(args.out / "features.npz", **store)
    (args.out / "summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=1, default=lambda o: o.tolist()
                                                      if hasattr(o, "tolist") else str(o)), encoding="utf-8")
    for channel in CHANNELS:
        for view in views:
            per = summary["channels"][channel][view]["classes"]
            print(f"{channel:5s} {view:13s} " + "  ".join(f"{c} {p['over']}/{p['n']} (중앙 {p['median_ratio']:.2f}, 넘는 패치 {p['median_over_patches']:.0%})"
                                                       for c, p in per.items()), flush=True)
    print("대표 드럼 " + ", ".join(f"{c} #{i}" for c, i in reps.items()) + f", 순서 그림 #{demo}", flush=True)
    print(f"FEATURE_VIZ_DONE {args.out}", flush=True)


if __name__ == "__main__":
    main()
