"""외형 검사 표상의 성질을 통제 실험으로 봅니다 (모델용 venv). feature_viz.py 의 다음 단계.

    isaacsim/scene/intake_inspection/models.sh -m intake_inspection.feature_probe

기준 · 임계값 파일은 바꾸지 않습니다. 실험용 기준 (층별, 잡음을 넣은 것, 법선 지도) 은 메모리에서만 만듭니다.
갈래: rgb = 색 영상, shape = 형상 채널 (깊이 -> 회색 그림, 실행 때와 같음), normals = 깊이 -> 표면 법선 지도 (비교용).

  E0 스펙트럼 · 잡음 바닥   기준 패치의 주성분 스펙트럼 (참여 비율), 패치 거리 분포 (정상 · 오염만 · 파손)
  E1 번지는 범위           기준 밖 정상 드럼에 국소 변화 (깊이: 가우스 찌그러짐, 색: 얼룩) 를 넣고, 패치 특징이 바뀐 양을
                           변화 중심에서의 거리별로 봄 (층 3 · 6 · 9 · 12). 그 층의 잡음 바닥 (정상 패치 거리 중앙값) 과 비교
  E2 방해 요인             드럼 깊이 오프셋 (mm), 영상 이동 (px), 밝기 배율에 대한 점수 / 임계값
  E3 검출 한계와 센서 잡음  찌그러짐 깊이를 바꿔 가며 점수 / 임계값. 잡음 없는 기준 · D455 잡음 (sensor_noise) 을 넣은 기준,
                           회색 그림 · 법선 지도. 실제 오염 · 파손 드럼도 각 조건으로 셈
  E4 층별 비교             층마다 기준 (기준 드럼 29 개, 이동 없음) 을 만들어 AUROC (정상 대 오염만, 정상 대 파손, 오염만 대 파손)
  E5 방향 정보             드럼 하나 = 거리 상위 1 % 패치의 (특징 - 가장 가까운 기준 패치) 평균. 이것으로 오염만 대 파손,
                           파손 종류를 선형 분류 (하나 빼고 교차 검증) 해서, 점수 크기만으로는 안 되는 구분이 방향에는 있는지 봄

출력: artifacts/intake_inspection/feature_probe/results.json, locality_example.png, encodings_example.png
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import time

import numpy as np

from . import gate_camera as gc
from . import inspection as ins
from . import sensor_noise as sn
from .inspection_fit import load_captures

LAYERS = (2, 5, 8, 11)                 # 0 부터 센 블록 (ViT-S/14 는 12 블록): 3 · 6 · 9 · 12 번째, 11 = 실행 때 쓰는 마지막 블록
LAST = 11
DENT_DEPTHS_MM = (0.0, 0.5, 1.0, 2.0, 3.0, 5.0, 10.0, 20.0)
OFFSETS_MM = (0.0, 0.5, 1.0, 2.0, 3.5, 5.0, 10.0)
SHIFTS_PX = (0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 16)
GAINS = (0.8, 0.9, 1.0, 1.1, 1.2)
DENT_SIGMA_M = 0.025                   # 찌그러짐 (가우스) 의 표준편차, 드럼 표면에서
LOCALITY_DENT_MM = 10.0
STAIN_STRENGTH = 0.6
STAIN_COLOR = np.array([70.0, 50.0, 32.0])
BINS = np.arange(0, 17)                # 변화 중심에서의 거리 (패치) 구간
RES = 448


def parse_args():
    default_out = ins.ARTIFACTS / ins.CALIBRATION_DIR.name.replace("calibration", "feature_probe", 1)
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", type=Path, default=ins.CALIBRATION_DIR)
    ap.add_argument("--weights", type=Path, default=ins.WEIGHTS_DIR)
    ap.add_argument("--out", type=Path, default=default_out)
    return ap.parse_args()


def rankdata(x):
    """평균 순위 (같은 값은 순위를 나눠 가짐), 1 부터."""
    x = np.asarray(x, float)
    order = np.argsort(x, kind="mergesort")
    ranks = np.empty(len(x))
    ranks[order] = np.arange(1, len(x) + 1)
    values, inverse = np.unique(x, return_inverse=True)
    sums = np.bincount(inverse, weights=ranks)
    counts = np.bincount(inverse)
    return (sums / counts)[inverse]


def auroc(neg, pos):
    """P(양성 점수 > 음성 점수) (같으면 1/2). Mann-Whitney U / (n_neg n_pos)."""
    neg, pos = np.asarray(neg, float), np.asarray(pos, float)
    if not len(neg) or not len(pos):
        return None
    ranks = rankdata(np.concatenate([neg, pos]))
    return float((ranks[len(neg):].sum() - len(pos) * (len(pos) + 1) / 2) / (len(neg) * len(pos)))


def spectrum(x):
    """주성분 고윳값 -> 참여 비율 (sum l)^2 / sum l^2, 분산 90 % 에 드는 성분 수, 앞 20 개의 비율."""
    import torch

    x = x[torch.randperm(len(x), generator=torch.Generator().manual_seed(0))[:40000].to(x.device)]
    sv = torch.linalg.svdvals(x - x.mean(0)).double()
    lam = (sv ** 2).cpu().numpy()
    ratio = lam / lam.sum()
    return dict(participation=float(lam.sum() ** 2 / (lam ** 2).sum()), dims90=int(np.searchsorted(np.cumsum(ratio), 0.9) + 1),
                ratios=[round(float(r), 5) for r in ratio[:20]])


def loo_probe(X, y, n_comp=12, lam=1.0):
    """하나 빼고 교차 검증한 로지스틱 회귀 (학습 쪽에서 표준화 -> 주성분 n_comp 개). 정확도, 확률, 혼동 행렬."""
    import torch
    import torch.nn.functional as F

    X, y = np.asarray(X, float), np.asarray(y, int)
    n, k = len(y), int(y.max()) + 1
    probs = np.zeros((n, k))
    for i in range(n):
        tr = np.arange(n) != i
        mu, sd = X[tr].mean(0), X[tr].std(0) + 1e-9
        xt, xi = (X[tr] - mu) / sd, (X[i] - mu) / sd
        _, _, vt = np.linalg.svd(xt, full_matrices=False)
        p = vt[:n_comp].T
        zt, zi = xt @ p, xi @ p
        s = zt.std(0) + 1e-9
        zt, zi = torch.tensor(zt / s), torch.tensor(zi / s)
        w = torch.zeros(zt.shape[1], k, dtype=torch.float64, requires_grad=True)
        b = torch.zeros(k, dtype=torch.float64, requires_grad=True)
        yt = torch.tensor(y[tr])
        opt = torch.optim.LBFGS([w, b], max_iter=300, line_search_fn="strong_wolfe")

        def closure():
            opt.zero_grad()
            loss = F.cross_entropy(zt @ w + b, yt) + lam / len(yt) * (w ** 2).sum()
            loss.backward()
            return loss

        opt.step(closure)
        with torch.no_grad():
            probs[i] = torch.softmax(zi @ w + b, -1).numpy()
    pred = probs.argmax(1)
    conf = np.zeros((k, k), int)
    for t, p_ in zip(y, pred):
        conf[t, p_] += 1
    return dict(accuracy=float((pred == y).mean()), majority=float(np.bincount(y).max() / n), confusion=conf.tolist(),
                auroc=auroc(probs[y == 0, 1], probs[y == 1, 1]) if k == 2 else None)


def main():
    args = parse_args()
    import cv2
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.colors import LogNorm
    import torch
    import torch.nn.functional as F

    from drum_vision import depth_shape
    from drum_vision.anomaly.backbone import grid_mask
    from drum_vision.anomaly.bank import load_masks, read_rgb

    from .models import Backbone

    start = time.time()
    for path in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",):
        if Path(path).is_file():
            font_manager.fontManager.addfont(path)
    plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "DejaVu Sans"], "axes.unicode_minus": False, "font.size": 9,
                         "figure.dpi": 110, "savefig.dpi": 130, "savefig.facecolor": "white"})
    args.out.mkdir(parents=True, exist_ok=True)
    calib = json.loads((args.weights / "calibration.json").read_text(encoding="utf-8"))
    plan = ins.load_plan()
    drums = load_captures(args.data)
    views = list(calib["views"])
    boxes = {v: tuple(calib["views"][v]["box"]) for v in views}
    train = sorted(calib["normal_train"])
    ids = [i for i in drums if all(v in drums[i] for v in views)]
    kind = {}
    for i in ids:
        row = drums[i][views[0]]
        kind[i] = "reference" if i in train else (row["damage"] or ("contaminated" if row.get("contaminated") else "normal"))
    stained = {i: bool(drums[i][views[0]].get("contaminated")) for i in ids}
    hold = [i for i in ids if kind[i] == "normal"]
    others = [i for i in ids if kind[i] != "reference"]
    contaminated = [i for i in others if kind[i] == "contaminated"]
    damaged = [i for i in others if kind[i] not in ("normal", "contaminated")]
    kinds = sorted({kind[i] for i in damaged})
    masks = load_masks(args.weights)
    shape_cal = calib["shape"]["anomalydino"]
    opt = shape_cal["options"]
    edge, blur, shape_shifts = float(opt.get("edge_px", 0) or 0), float(opt["blur_px"]), opt["shift_px"]
    rgb_shifts = plan.model_options.get("anomalydino", {}).get("shift_px", 0)
    inner = {v: depth_shape.inner_mask(masks[v], edge) for v in views}
    lo = {v: float(shape_cal["views"][v]["depth_range"][0]) for v in views}
    hi = {v: float(shape_cal["views"][v]["depth_range"][1]) for v in views}
    fx = {v: float(gc.intrinsics(plan.cameras[calib["views"][v]["camera"]])[0]) for v in views}
    sigma_px = {v: DENT_SIGMA_M * fx[v] / (0.5 * (lo[v] + hi[v])) for v in views}
    thr_prod = {("rgb", v): float(calib["models"]["anomalydino"]["views"][v]["threshold"]) for v in views}
    thr_prod.update({("shape", v): float(shape_cal["views"][v]["threshold"]) for v in views})
    print(f"드럼 {len(ids)}: 기준 {len(train)}, 정상 {len(hold)}, 오염만 {len(contaminated)}, 파손 {len(damaged)} {kinds}", flush=True)
    print("찌그러짐 표준편차 px " + ", ".join(f"{v} {sigma_px[v]:.1f} (fx {fx[v]:.0f})" for v in views), flush=True)

    rgb = {v: {i: read_rgb(drums[i][v]["rgb"])[boxes[v][1]:boxes[v][3], boxes[v][0]:boxes[v][2]] for i in ids} for v in views}
    dep = {v: {i: np.load(drums[i][v]["depth"]).astype(np.float32) for i in ids} for v in views}
    grids = {v: np.mgrid[0:masks[v].shape[0], 0:masks[v].shape[1]].astype(np.float32) for v in views}

    def gray(v, d):
        return depth_shape.depth_image(d, lo[v], hi[v], blur)

    def normal_img(v, d):
        z = np.nan_to_num(np.asarray(d, np.float32), nan=0.0, posinf=0.0, neginf=0.0)
        valid = ((z > 0) & (z < hi[v])).astype(np.float32)
        total, weight = cv2.GaussianBlur(z * valid, (0, 0), blur), cv2.GaussianBlur(valid, (0, 0), blur)
        ok = weight > 0.3
        zs = np.where(ok, total / np.maximum(weight, 1e-6), hi[v]).astype(np.float32)
        gx = cv2.Sobel(zs, cv2.CV_32F, 1, 0, ksize=3) / 8.0
        gy = cv2.Sobel(zs, cv2.CV_32F, 0, 1, ksize=3) / 8.0
        pix = zs / fx[v]
        n = np.stack([-gx / pix, -gy / pix, np.ones_like(zs)], -1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        out = np.uint8(np.round((n + 1.0) * 127.5))
        out[~(ok & (zs < hi[v]))] = 0
        return out

    def dent(v, d, center, delta_mm):
        if delta_mm == 0:
            return d
        yy, xx = grids[v]
        g = np.exp(-((xx - center[0]) ** 2 + (yy - center[1]) ** 2) / (2.0 * sigma_px[v] ** 2))
        valid = np.isfinite(d) & (d > 0)
        return np.where(valid & masks[v], d + 1e-3 * delta_mm * g, d).astype(np.float32)

    def offset(v, d, mm):
        valid = np.isfinite(d) & (d > 0)
        return np.where(valid & masks[v], d + 1e-3 * mm, d).astype(np.float32)

    def stain(v, im, center):
        yy, xx = grids[v]
        a = STAIN_STRENGTH * np.exp(-((xx - center[0]) ** 2 + (yy - center[1]) ** 2) / (2.0 * sigma_px[v] ** 2))
        return np.clip(im * (1 - a[..., None]) + STAIN_COLOR * a[..., None], 0, 255).astype(np.uint8)

    depth_noise, color_noise = sn.DepthNoise(), sn.ColorNoise()

    def noisy(v, d, seed):
        return sn.apply_depth(np.nan_to_num(d, nan=0.0, posinf=0.0, neginf=0.0), depth_noise, np.random.default_rng(seed), image_focal_px=fx[v])

    def centers(v):
        ys, xs = np.nonzero(inner[v])
        y0, y1 = np.percentile(ys, [5, 95])
        x0, x1 = np.percentile(xs, [5, 95])
        out = []
        for f in (0.35, 0.5, 0.65):
            want = np.array([x0 + f * (x1 - x0), y0 + f * (y1 - y0)])
            k = int(np.argmin((xs - want[0]) ** 2 + (ys - want[1]) ** 2))
            out.append((float(xs[k]), float(ys[k])))
        return out

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    bb = Backbone("dinov2_vits14")

    def chunks(seq, n=16):
        for k in range(0, len(seq), n):
            yield seq[k:k + n]

    @torch.no_grad()
    def tokens(images, layers):
        x = torch.cat([bb.preprocess(im, RES) for im in images])
        t = bb.tokens(x, list(layers))                           # L x B x h x w x D
        return F.normalize(t.float(), dim=-1).transpose(0, 1)    # B x L x h x w x D

    @torch.no_grad()
    def nearest(f, bank, chunk=256):
        ds, js = [], []
        for part in f.split(chunk):
            s, j = (part @ bank.T).max(1)
            ds.append(1.0 - s)
            js.append(j)
        return torch.cat(ds).clamp_min(0.0), torch.cat(js)

    def top_mean(dist, n_total):
        top = max(int(n_total * 0.01), 1)
        return float(torch.topk(dist, min(top, len(dist))).values.sum() / top)

    @torch.no_grad()
    def bank_of(images, mask, shifts, layer=LAST):
        imgs = list(images) + [depth_shape.shifted(im, dx, dy) for im in images for dx, dy in depth_shape.shape_shifts(shifts)]
        out = []
        for batch in chunks(imgs):
            t = tokens(batch, [layer])[:, 0]
            keep = grid_mask(mask, tuple(t.shape[1:3]), t.device)
            out.append(t.reshape(len(batch), -1, t.shape[-1])[:, keep].reshape(-1, t.shape[-1]))
        return torch.cat(out)

    @torch.no_grad()
    def score(images, mask, bank, layer=LAST, maps=False):
        res = []
        for batch in chunks(images):
            t = tokens(batch, [layer])[:, 0]
            h, w = t.shape[1:3]
            keep = grid_mask(mask, (h, w), t.device)
            for one in t:
                d, _ = nearest(one.reshape(-1, one.shape[-1])[keep], bank)
                s = top_mean(d, h * w)
                if maps:
                    m = torch.zeros(h * w, device=d.device)
                    m[keep] = d
                    res.append((s, m.reshape(h, w).cpu().numpy()))
                else:
                    res.append(s)
        return res

    def summary(ratios):
        r = np.asarray(ratios, float)
        return dict(median=float(np.median(r)), p10=float(np.percentile(r, 10)), p90=float(np.percentile(r, 90)),
                    detected=float((r > 1.0).mean()))

    results = dict(meta=dict(views=views, layers=[l + 1 for l in LAYERS], counts=dict(train=len(train), normal=len(hold), contaminated=len(contaminated),
                                                                                   damaged=len(damaged)),
                             kinds=kinds, dent_sigma_m=DENT_SIGMA_M, dent_sigma_px={v: sigma_px[v] for v in views}, fx=fx,
                             depth_range={v: [lo[v], hi[v]] for v in views}, sensor_noise=dict(
                                 depth_sigma_mm_at={f"{z:.1f}": float(depth_noise.sigma_m(z) * 1e3) for z in (0.6, 0.8, 1.0, 1.2)},
                                 color_shot_noise_at_white=color_noise.shot_noise_at_white)),
                   spectrum={}, distances={}, layers={}, locality={}, nuisance=dict(offsets={}, shifts={}, gains={}, color_noise={}),
                   detection={}, probes={})
    resid = {}                                                   # (channel, layer) -> view -> drum -> vector
    example = {}

    for v in views:
        cs = centers(v)
        for channel in ("rgb", "shape"):
            key = f"{channel}__{v}"
            mask = masks[v] if channel == "rgb" else inner[v]
            enc = (lambda i: rgb[v][i]) if channel == "rgb" else (lambda i: gray(v, dep[v][i]))
            inputs = {i: enc(i) for i in ids}
            state = torch.load(args.weights / ("anomalydino" if channel == "rgb" else "shape_anomalydino") / f"{v}.pt",
                               map_location=dev, weights_only=True)
            assert (state["backbone"], int(state["resolution"]), state["layers"]) == ("dinov2_vits14", RES, None)
            prod = state["memory"].float()
            del state
            thr = thr_prod[(channel, v)]
            t_key = time.time()

            # ---- E4 층별 + E0 거리 분포 (한 번에 모든 층 특징) ------------------------------------------
            feats, grid = {}, None
            for batch_ids in chunks(ids):
                t = tokens([inputs[i] for i in batch_ids], LAYERS)       # B x L x h x w x D
                grid = tuple(t.shape[2:4])
                keep = grid_mask(mask, grid, t.device)
                for b, i in enumerate(batch_ids):
                    feats[i] = t[b].reshape(len(LAYERS), -1, t.shape[-1])[:, keep].contiguous()
            n_total = grid[0] * grid[1]
            layer_info = {}
            for li, layer in enumerate(LAYERS):
                lb = torch.cat([feats[i][li] for i in train])
                sc, floor_d = {}, []
                for i in others:
                    d, j = nearest(feats[i][li], lb)
                    sc[i] = top_mean(d, n_total)
                    top = torch.topk(d, max(int(n_total * 0.01), 1)).indices
                    resid.setdefault((channel, layer), {}).setdefault(v, {})[i] = (feats[i][li][top] - lb[j[top]]).mean(0).cpu().numpy()
                    if kind[i] == "normal":
                        floor_d.append(d)
                floor = float(torch.cat(floor_d).median())
                layer_info[layer + 1] = dict(
                    floor=floor, spectrum=spectrum(lb),
                    auroc_normal_vs_contaminated=auroc([sc[i] for i in hold], [sc[i] for i in contaminated]),
                    auroc_normal_vs_damaged=auroc([sc[i] for i in hold], [sc[i] for i in damaged]),
                    auroc_contaminated_vs_damaged=auroc([sc[i] for i in contaminated], [sc[i] for i in damaged]),
                    auroc_by_kind={k: auroc([sc[i] for i in hold], [sc[i] for i in damaged if kind[i] == k]) for k in kinds})
            results["layers"][key] = layer_info
            # 실행 때 기준 (마지막 층, 이동 포함)
            li = LAYERS.index(LAST)
            groups = dict(normal=[], contaminated=[], damaged=[])
            prod_ratio = {}
            for i in others:
                d, j = nearest(feats[i][li], prod)
                prod_ratio[i] = top_mean(d, n_total) / thr
                top = torch.topk(d, max(int(n_total * 0.01), 1)).indices
                resid.setdefault((channel, "prod"), {}).setdefault(v, {})[i] = (feats[i][li][top] - prod[j[top]]).mean(0).cpu().numpy()
                g = "normal" if kind[i] == "normal" else "contaminated" if kind[i] == "contaminated" else "damaged"
                groups[g].append(d.cpu().numpy())
            qs = (1, 5, 25, 50, 75, 95, 99, 99.9)
            results["distances"][key] = dict(threshold=thr, quantiles=list(qs), groups={
                g: [float(x) for x in np.percentile(np.concatenate(a), qs)] for g, a in groups.items()})
            results["spectrum"][key] = dict(prod=spectrum(prod), bank_patches=int(len(prod)))
            results.setdefault("prod_counts", {})[key] = dict(
                normal_over=int(sum(prod_ratio[i] > 1 for i in hold)), contaminated_over=int(sum(prod_ratio[i] > 1 for i in contaminated)),
                damaged_over=int(sum(prod_ratio[i] > 1 for i in damaged)), ratios={str(i): round(prod_ratio[i], 4) for i in others})
            print(f"{key}: 실행 때 기준으로 넘음 정상 {results['prod_counts'][key]['normal_over']}/{len(hold)}, "
                  f"오염만 {results['prod_counts'][key]['contaminated_over']}/{len(contaminated)}, "
                  f"파손 {results['prod_counts'][key]['damaged_over']}/{len(damaged)}", flush=True)
            del feats
            print(f"{key}: 층별 · 거리 {time.time() - t_key:.0f} s, 잡음 바닥 " + ", ".join(
                f"L{l} {layer_info[l]['floor']:.2e}" for l in layer_info), flush=True)

            # ---- E1 번지는 범위 --------------------------------------------------------------------------
            floors = {l + 1: layer_info[l + 1]["floor"] for l in LAYERS}
            per_layer = {l + 1: ([], []) for l in LAYERS}
            prod_bins = dict(pert=[], clean=[], dist=[])
            scale = min(masks[v].shape) / RES
            patch_px = 14 * scale
            pairs = [(i, c) for i in hold for c in cs]
            for batch in chunks(pairs, 8):
                clean_imgs = [inputs[i] for i, _ in batch]
                pert_imgs = [stain(v, rgb[v][i], c) if channel == "rgb" else gray(v, dent(v, dep[v][i], c, LOCALITY_DENT_MM)) for i, c in batch]
                tc, tp = tokens(clean_imgs, LAYERS), tokens(pert_imgs, LAYERS)
                h, w = tc.shape[2:4]
                keep = grid_mask(mask, (h, w), tc.device)
                rr, cc = np.divmod(np.flatnonzero(keep.cpu().numpy()), w)
                for b, (i, c) in enumerate(batch):
                    dist_p = np.hypot((cc + 0.5) * patch_px - c[0], (rr + 0.5) * patch_px - c[1]) / patch_px
                    for li_, layer in enumerate(LAYERS):
                        fc = tc[b, li_].reshape(-1, tc.shape[-1])[keep]
                        fp = tp[b, li_].reshape(-1, tp.shape[-1])[keep]
                        per_layer[layer + 1][0].append(dist_p)
                        per_layer[layer + 1][1].append((1.0 - (fc * fp).sum(-1)).clamp_min(0).cpu().numpy())
                        if layer == LAST:
                            dp, _ = nearest(fp, prod)
                            dc, _ = nearest(fc, prod)
                            prod_bins["pert"].append((dp > thr).cpu().numpy())
                            prod_bins["clean"].append((dc > thr).cpu().numpy())
                            prod_bins["dist"].append(dist_p)
                    if v == views[0] and i == hold[0] and c == cs[1]:
                        example[channel] = dict(clean=clean_imgs[b], pert=pert_imgs[b], grid=(h, w), keep=keep.cpu().numpy(), center=c,
                                                change={layer + 1: (1.0 - (tc[b, li_] * tp[b, li_]).sum(-1)).clamp_min(0).cpu().numpy()
                                                        for li_, layer in enumerate(LAYERS)})
            loc = dict(floor=floors, layers={}, prod={})
            for layer, (dl, cl) in per_layer.items():
                d_all, c_all = np.concatenate(dl), np.concatenate(cl)
                med, p90, ratio_over = [], [], []
                for b in BINS:
                    sel = (d_all >= b) & (d_all < b + 1) if b < BINS[-1] else d_all >= b
                    med.append(float(np.median(c_all[sel])) if sel.any() else None)
                    p90.append(float(np.percentile(c_all[sel], 90)) if sel.any() else None)
                    ratio_over.append(float((c_all[sel] > floors[layer]).mean()) if sel.any() else None)
                loc["layers"][layer] = dict(median=med, p90=p90, over_floor=ratio_over)
            d_all = np.concatenate(prod_bins["dist"])
            pert, clean_ = np.concatenate(prod_bins["pert"]), np.concatenate(prod_bins["clean"])
            loc["prod"] = dict(pert=[float(pert[(d_all >= b) & ((d_all < b + 1) if b < BINS[-1] else True)].mean()) for b in BINS],
                               clean=[float(clean_[(d_all >= b) & ((d_all < b + 1) if b < BINS[-1] else True)].mean()) for b in BINS],
                               threshold=thr)
            loc["bins"] = BINS.tolist()
            loc["perturbation"] = "stain" if channel == "rgb" else f"dent {LOCALITY_DENT_MM:g} mm"
            results["locality"][key] = loc
            print(f"{key}: 번지는 범위 완료 ({time.time() - t_key:.0f} s)", flush=True)

            # ---- E2 방해 요인 (실행 때 기준) -------------------------------------------------------------
            hold_in = [inputs[i] for i in hold]
            shifts = {}
            for axis in ("dx", "dy"):
                rows = []
                for k in SHIFTS_PX:
                    moved = [depth_shape.shifted(im, k if axis == "dx" else 0, k if axis == "dy" else 0) for im in hold_in]
                    rows.append(summary(np.array(score(moved, mask, prod)) / thr))
                shifts[axis] = rows
            results["nuisance"]["shifts"][key] = dict(px=list(SHIFTS_PX), bank_shifts=shape_shifts if channel == "shape" else rgb_shifts, **shifts)
            if channel == "rgb":
                results["nuisance"]["gains"][v] = dict(gain=list(GAINS), rows=[
                    summary(np.array(score([np.clip(im.astype(np.float32) * g, 0, 255).astype(np.uint8) for im in hold_in], mask, prod)) / thr)
                    for g in GAINS])
                noisy_rgb = {i: sn.apply_color(rgb[v][i], color_noise, np.random.default_rng(5000 + i)) for i in others}
                r_noisy = {i: s / thr for i, s in zip(others, score([noisy_rgb[i] for i in others], mask, prod))}
                results["nuisance"]["color_noise"][v] = dict(
                    normal=summary([r_noisy[i] for i in hold]),
                    contaminated_over=int(sum(r_noisy[i] > 1 for i in contaminated)),
                    damaged_over=int(sum(r_noisy[i] > 1 for i in damaged)))
            else:
                results["nuisance"]["offsets"].setdefault(v, {})["gray"] = [
                    summary(np.array(score([gray(v, offset(v, dep[v][i], mm)) for i in hold], mask, prod)) / thr) for mm in OFFSETS_MM]
            print(f"{key}: 방해 요인 완료 ({time.time() - t_key:.0f} s)", flush=True)

            # ---- E3 검출 한계 (형상만) -------------------------------------------------------------------
            if channel == "shape":
                det = {}

                def sweep(bank, limit, encode, noise):
                    rows = []
                    for mm in DENT_DEPTHS_MM:
                        imgs = []
                        for i in hold:
                            for p, c in enumerate(cs):
                                d = dent(v, dep[v][i], c, mm)
                                if noise:
                                    d = noisy(v, d, 3000 + 10 * i + p)
                                imgs.append(encode(v, d))
                        rows.append(summary(np.array(score(imgs, mask, bank)) / limit))
                    return rows

                def real(bank, limit, encode, noise):
                    r = {}
                    for i, s in zip(others, score([encode(v, noisy(v, dep[v][i], 4000 + i) if noise else dep[v][i]) for i in others], mask, bank)):
                        r[i] = s / limit
                    return dict(normal=summary([r[i] for i in hold]), contaminated_over=int(sum(r[i] > 1 for i in contaminated)),
                                damaged_over=int(sum(r[i] > 1 for i in damaged)),
                                by_kind={k: [int(sum(r[i] > 1 for i in damaged if kind[i] == k)), int(sum(kind[i] == k for i in damaged))] for k in kinds},
                                auroc_normal_vs_damaged=auroc([r[i] for i in hold], [r[i] for i in damaged]),
                                auroc_normal_vs_contaminated=auroc([r[i] for i in hold], [r[i] for i in contaminated]))

                # A: 실행 때 기준 (회색 그림, 잡음 없음)
                det["gray_clean"] = dict(sweep=sweep(prod, thr, gray, False), real=real(prod, thr, gray, False), threshold=thr)
                det["gray_clean"]["noisy_data"] = real(prod, thr, gray, True)
                del prod
                torch.cuda.empty_cache()
                variants = (("gray_noisy", gray, True), ("normals_clean", normal_img, False), ("normals_noisy", normal_img, True))
                for name, encode, noise in variants:
                    tb = time.time()
                    bank = bank_of([encode(v, noisy(v, dep[v][i], 1000 + i) if noise else dep[v][i]) for i in train], mask, shape_shifts)
                    limit = ins.threshold(plan, score([encode(v, noisy(v, dep[v][i], 2000 + i) if noise else dep[v][i]) for i in hold], mask, bank))
                    det[name] = dict(sweep=sweep(bank, limit, encode, noise), real=real(bank, limit, encode, noise), threshold=float(limit),
                                     bank_patches=int(len(bank)))
                    if name == "normals_clean":
                        results["nuisance"]["offsets"][v]["normals"] = [
                            summary(np.array(score([normal_img(v, offset(v, dep[v][i], mm)) for i in hold], mask, bank)) / limit) for mm in OFFSETS_MM]
                    del bank
                    torch.cuda.empty_cache()
                    print(f"{key}: 검출 한계 {name} ({time.time() - tb:.0f} s), 임계값 {limit:.3g}", flush=True)
                for name, info in det.items():
                    found = [mm for mm, row in zip(DENT_DEPTHS_MM, info["sweep"]) if row["detected"] >= 0.9 and mm > 0]
                    info["limit_mm"] = found[0] if found else None
                results["detection"][v] = dict(depths_mm=list(DENT_DEPTHS_MM), **det)
                if v == views[0]:
                    i = hold[0]
                    example["encodings"] = dict(gray=gray(v, dep[v][i]), gray_noisy=gray(v, noisy(v, dep[v][i], 1)),
                                                normals=normal_img(v, dep[v][i]), normals_noisy=normal_img(v, noisy(v, dep[v][i], 1)),
                                                dent=normal_img(v, dent(v, dep[v][i], cs[1], 5.0)), gray_dent=gray(v, dent(v, dep[v][i], cs[1], 5.0)))
            else:
                del prod
                torch.cuda.empty_cache()
            print(f"{key}: 끝 ({time.time() - t_key:.0f} s)", flush=True)

    # ---- E5 방향 정보 (선형 분류) ----------------------------------------------------------------------
    pure = [i for i in damaged if not stained[i]]
    for (channel, layer), per_view in resid.items():
        name = f"{channel}__{'prod' if layer == 'prod' else f'L{layer + 1}'}"
        vec = {i: np.concatenate([per_view[v][i] for v in views]) for i in others}
        task1 = contaminated + pure
        res = dict(contaminated_vs_damaged=loo_probe([vec[i] for i in task1], [0] * len(contaminated) + [1] * len(pure)))
        res["damage_kind"] = loo_probe([vec[i] for i in damaged], [kinds.index(kind[i]) for i in damaged])
        res["damage_kind"]["labels"] = kinds
        res["normal_vs_contaminated"] = loo_probe([vec[i] for i in hold + contaminated], [0] * len(hold) + [1] * len(contaminated))
        results["probes"][name] = res
    # 점수 크기만으로 오염만 대 파손 (실행 때 기준의 장면별 점수 비 최댓값)
    print("선형 분류 " + ", ".join(f"{k} {v['contaminated_vs_damaged']['accuracy']:.2f}/{v['damage_kind']['accuracy']:.2f}" for k, v in results["probes"].items()), flush=True)

    # ---- 예시 그림 ---------------------------------------------------------------------------------------
    if example:
        fig, axes = plt.subplots(2, 6, figsize=(17, 6.4), layout="constrained")
        for r, channel in enumerate(("shape", "rgb")):
            ex = example.get(channel)
            if ex is None:
                continue
            h, w = ex["grid"]
            axes[r, 0].imshow(ex["clean"])
            axes[r, 1].imshow(ex["pert"])
            axes[r, 1].plot([ex["center"][0]], [ex["center"][1]], "+", color="#257de0", markersize=12, mew=2)
            axes[r, 0].set_title("원래 입력", fontsize=9)
            axes[r, 1].set_title("변화를 넣은 입력 (" + ("깊이 10 mm 찌그러짐" if channel == "shape" else "얼룩") + ")", fontsize=9)
            key = f"{channel}__{views[0]}"
            for k, layer in enumerate(LAYERS):
                ch = ex["change"][layer + 1].reshape(h, w) / results["locality"][key]["floor"][layer + 1]
                ch = np.where(ex["keep"].reshape(h, w), np.maximum(ch, 1e-2), np.nan)
                im = axes[r, 2 + k].imshow(ch, cmap="Oranges", norm=LogNorm(1e-2, 1e2), interpolation="nearest")
                axes[r, 2 + k].set_title(f"블록 {layer + 1}: 바뀐 양 / 잡음 바닥", fontsize=9)
            fig.colorbar(im, ax=axes[r, 2:], shrink=0.85, label="1 = 정상 드럼끼리의 차이 (그 층)")
            axes[r, 0].set_ylabel("형상 채널" if channel == "shape" else "색 영상", fontsize=11)
        for ax in axes.ravel():
            ax.set_xticks([])
            ax.set_yticks([])
        fig.suptitle(f"국소 변화 하나가 패치 특징을 바꾸는 범위 (드럼 #{hold[0]}, {views[0]})", fontsize=12)
        fig.savefig(args.out / "locality_example.png")
        plt.close(fig)
    if "encodings" in example:
        e = example["encodings"]
        fig, axes = plt.subplots(1, 6, figsize=(17, 3.6), layout="constrained")
        for ax, (img, title) in zip(axes, ((e["gray"], "회색 그림 (실행 때)"), (e["gray_noisy"], "회색 그림 + D455 잡음"), (e["gray_dent"], "회색 그림 + 5 mm 찌그러짐"),
                                           (e["normals"], "법선 지도"), (e["normals_noisy"], "법선 지도 + D455 잡음"), (e["dent"], "법선 지도 + 5 mm 찌그러짐"))):
            ax.imshow(img)
            ax.set_title(title, fontsize=9)
            ax.set_xticks([])
            ax.set_yticks([])
        fig.suptitle(f"깊이를 그림으로 바꾸는 두 방법 (드럼 #{hold[0]}, {views[0]})", fontsize=12)
        fig.savefig(args.out / "encodings_example.png")
        plt.close(fig)

    results["meta"]["seconds"] = round(time.time() - start, 1)
    (args.out / "results.json").write_text(json.dumps(results, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"FEATURE_PROBE_DONE {args.out} ({results['meta']['seconds']:.0f} s)", flush=True)


if __name__ == "__main__":
    main()
