"""PBR texturing of Z-up bodies of revolution (drums, overpacks, HIC body/lid).

The mesh's own profile drives the weathering: radius-vs-height on the shell gives crests
(rolling hoops, chimes, ring edges -> paint worn to bare steel, scratches) and crevices
(dirt, AO); height-vs-radius on the heads does the same for lids (ring tops, pressings).
"""
import math
import os

import numpy as np
import trimesh
from PIL import Image, ImageDraw, ImageFilter

import texgen as tg
import usdkit as uk

F32 = np.float32
BLACK_PAINT = tg.col((26, 26, 27))
INK = tg.col((17, 17, 17))


def _mask(shape, draw_fn, ss=2):
    h, w = shape
    img = Image.new("L", (w * ss, h * ss), 0)
    draw_fn(ImageDraw.Draw(img), ss)
    return np.asarray(img.resize((w, h), Image.LANCZOS), F32) / 255


def _stainless_base(L, rng, grain_stretch=(1, 40), rough=0.26):
    g = L.n(rng, 0.0002, 0.03, stretch=grain_stretch)
    L.albedo[:] = tg.STAINLESS * (1 + 0.03 * L.n(rng, 0.03, 0.4) + 0.015 * g)[..., None]
    L.rough[:] = rough + 0.05 * g + 0.04 * L.n(rng, 0.01, 0.2)
    L.metal[:] = 1.0
    L.height += 1.5e-6 * g


# ------------------------------------------------------------------ side
def side_layers(mesh, cls, H, D, spec, rng):
    sp = spec.get("side", {})
    W, Hp = sp.get("res", (4096, 2048))
    fc = mesh.triangles_center
    mid = cls["side"] & (np.abs(fc[:, 2] - H / 2) < 0.1 * H)
    r_shell = float(np.median(np.linalg.norm(fc[mid][:, :2], axis=1))) if mid.any() else D / 2
    circ = 2 * math.pi * r_shell
    L = tg.Layers(Hp, W, circ / W, H / Hp)
    V = mesh.vertices[np.unique(mesh.faces[cls["side"]])]
    r_rows = uk.radial_profile(V, Hp, H)[::-1]                    # row 0 = top
    crest, crev = tg.crest_and_crevice(r_rows, H / Hp, r_shell)
    z = ((1 - (np.arange(Hp) + 0.5) / Hp) * H).astype(F32)
    wear, dirt, rust = spec.get("wear", 0.5), spec.get("dirt", 0.5), spec.get("rust", 0.2)

    if sp.get("kind") == "stainless":
        _stainless_base(L, rng)
        L.scratches(rng, 60 * circ * H, len_m=(0.01, 0.1), angle=(0, 30), deep_frac=0, substrate=tg.STAINLESS)
        L.metal[:] = 1.0
        L.grime(rng, 0.5 * dirt, (0.25 * crev)[:, None], streak=0.0, darken=0.3)
        L.ao *= (1 - 0.3 * crev)[:, None]
        return L, r_shell, circ

    L.paint(rng, tg.col(spec["paint"]), rough=spec.get("paint_rough", 0.38),
            mottle=sp.get("mottle", 0.05), peel_um=sp.get("peel_um", 12.0))
    if sp.get("cast"):                                              # cast-iron body under the coating
        L.height += sp["cast"] * L.n(rng, 0.002, 0.03)
    for z0, z1, kind in sp.get("bands", []):
        m = np.broadcast_to(((z >= z0) & (z <= z1)).astype(F32)[:, None], (Hp, W))
        if kind == "black":
            L.mix(m, albedo=BLACK_PAINT * (1 + 0.06 * L.n(rng, 0.01, 0.2))[..., None], rough=0.44)
    sx, sy = 1 / L.px_u, 1 / L.px_v
    for u, zc, size, *style in sp.get("signs", []):
        cx, cy = u * W, (1 - zc / H) * Hp
        if (style or ["w003"])[0] == "trefoil":
            fn = lambda d, s: tg.trefoil(d, cx * s, cy * s, size / 10, sx * s, sy * s)   # noqa: E731
        else:
            fn = lambda d, s: tg.w003(d, cx * s, cy * s, size, sx * s, sy * s)       # noqa: E731
        L.ink(_mask((Hp, W), fn), INK, rough=0.42)
    for u, zc, w_m, h_m, lines in sp.get("labels", []):
        S, I = tg.warning_label((Hp, W), u * W, (1 - zc / H) * Hp, w_m, h_m, sx, sy, lines)
        L.sticker(S, I)
    if sp.get("weld_seam", True):
        L.weld_seam(0.0)
    floor = tg.smoothstep(0.12, 0.0, z)
    bias = crest + 0.35 * floor
    for z0, z1, kind in sp.get("bands", []):
        inband = (z >= z0) & (z <= z1)
        edge = np.maximum(tg.smoothstep(0.004, 0.0, np.abs(z - z0)), tg.smoothstep(0.004, 0.0, np.abs(z - min(z1, H))))
        bias = np.where(inband, 0.25 * crest + 0.7 * edge, bias)
    extra = sp.get("extra_wear")                  # (Hp, W) 0..1, e.g. paint cracked by deformation
    ex = 0.0 if extra is None else extra
    L.chips(rng, wear, bias[:, None] + 1.3 * ex, rust=rust)
    L.scratches(rng, 240 * wear * circ * H, row_weight=crest + 0.6 * floor + 0.12)
    if extra is not None:
        L.scratches(rng, 220, weight_map=extra, len_m=(0.01, 0.12), angle=(0, 35), deep_frac=0.35)
    L.dents(rng, int(2 + 6 * wear), rows=(0.15 * Hp, 0.95 * Hp))
    L.grime(rng, dirt, (0.9 * floor + 0.55 * crev + 0.12)[:, None] + 0.5 * ex, streak=0.55)
    L.ao *= (1 - 0.35 * crev)[:, None]
    return L, r_shell, circ


def interior_layers(mesh, cls, H, D, spec, rng):
    sp = spec.get("interior", {})
    W, Hp = sp.get("res", (2048, 1024))
    fc = mesh.triangles_center
    r_in = float(np.median(np.linalg.norm(fc[cls["interior"]][:, :2], axis=1)))
    circ = 2 * math.pi * r_in
    L = tg.Layers(Hp, W, circ / W, H / Hp)
    z = ((1 - (np.arange(Hp) + 0.5) / Hp) * H).astype(F32)
    L.paint(rng, tg.col(spec.get("paint", (128, 128, 128))), rough=spec.get("paint_rough", 0.38) + 0.06)
    floor = tg.smoothstep(0.15, 0.0, z)
    top_edge = tg.smoothstep(H - 0.03, H, z)
    L.chips(rng, 0.6 * spec.get("wear", 0.5), (0.6 * top_edge + 0.2 * floor)[:, None], rust=spec.get("rust", 0.2))
    L.scratches(rng, 120 * spec.get("wear", 0.5) * circ * H, row_weight=floor + 0.5 * top_edge + 0.2,
                angle=(90, 25))
    L.grime(rng, spec.get("dirt", 0.5), (0.7 * floor + 0.1)[:, None], streak=0.3)
    L.ao *= (1 - 0.45 * floor)[:, None]
    return L


# ------------------------------------------------------------------ heads (planar)
def _planar_grid(res, D):
    c = ((np.arange(res) + 0.5) / res - 0.5) * D
    X, Y = np.meshgrid(c, -c)
    return X.astype(F32), Y.astype(F32), np.hypot(X, Y).astype(F32)


def _raised(mesh, mask, R):
    """Faces in `mask` standing above the main head plane (bungs, bosses) and that plane's z."""
    fn, fc = mesh.face_normals, mesh.triangles_center
    fr = np.linalg.norm(fc[:, :2], axis=1)
    flat = mask & (np.abs(fn[:, 2]) > 0.95) & (fr < 0.85 * R)
    if not flat.any():
        return np.zeros(len(fc), bool), None
    zs = np.round(fc[flat, 2], 4)
    vals, inv = np.unique(zs, return_inverse=True)
    z0 = vals[np.bincount(inv, weights=mesh.area_faces[flat]).argmax()]
    P = mesh.vertices[mesh.faces]
    sgn = 1 if fn[flat, 2].mean() > 0 else -1
    off = sgn * (P[..., 2] - z0)
    raised = mask & (fr < 0.85 * R) & (off.max(1) > 0.0015)
    # keep compact bumps (bungs, bosses off the axis); drop rings of revolution (pressings),
    # whose faces surround the axis so their mean position sits near it
    idx = np.flatnonzero(raised)
    if len(idx):
        adj = mesh.face_adjacency
        adj = adj[raised[adj[:, 0]] & raised[adj[:, 1]]]
        keep = np.zeros(len(fc), bool)
        for comp in trimesh.graph.connected_components(adj, nodes=idx, min_len=1):
            comp = np.asarray(comp)
            w = mesh.area_faces[comp]
            centre = (fc[comp, :2] * w[:, None]).sum(0) / w.sum()
            if np.linalg.norm(centre) > 0.5 * np.median(fr[comp]):
                keep[comp] = True
        raised = keep
    return raised, z0


def head_layers(mesh, cls, which, H, D, spec, rng, r_shell):
    sp = spec.get(which, {})
    res = sp.get("res", 2048 if which == "top" else 1024)
    mask = cls[which]
    L = tg.Layers(res, res, D / res, D / res, wrap_u=False)
    X, Y, R = _planar_grid(res, D)
    raised, z0 = _raised(mesh, mask, D / 2)
    prof_faces = mask & ~raised
    sgn = 1.0 if which == "top" else -1.0
    zr = uk.height_profile(mesh.vertices[np.unique(mesh.faces[prof_faces])], 1024, D / 2) * sgn
    rb = (np.arange(1024) + 0.5) / 1024 * D / 2
    crest_r, crev_r = tg.crest_and_crevice(zr, D / 2 / 1024)
    crest, crev = np.interp(R, rb, crest_r).astype(F32), np.interp(R, rb, crev_r).astype(F32)
    wear, dirt, rust = spec.get("wear", 0.5), spec.get("dirt", 0.5), spec.get("rust", 0.2)
    px = D / res

    if sp.get("kind") == "stainless_turned":
        # lathe-turned face: concentric tool marks + fine noise
        ring = tg.noise((1, 8192), rng, 1.0, 40.0)[0]
        idx = np.clip((R / (D / 2) * 8191).astype(int), 0, 8191)
        g = ring[idx]
        L.albedo[:] = tg.STAINLESS * (1 + 0.03 * L.n(rng, 0.03, 0.4) + 0.012 * g)[..., None]
        L.rough[:] = 0.22 + 0.04 * g + 0.03 * L.n(rng, 0.01, 0.2)
        L.metal[:] = 1
        L.height += 2.0e-6 * g
        L.scratches(rng, 80 * D * D, len_m=(0.01, 0.12), angle=(0, 90), deep_frac=0, substrate=tg.STAINLESS)
        L.metal[:] = 1
        L.dust(rng, 0.5 * dirt, 0.25 + 0.8 * crev)
        L.ao *= 1 - 0.35 * crev
        return L

    L.paint(rng, tg.col(spec["paint"]), rough=spec.get("paint_rough", 0.38))
    r_black = sp.get("black_outside")
    if r_black:
        L.mix(tg.smoothstep(r_black - 0.0015, r_black + 0.0015, R),
              albedo=BLACK_PAINT * (1 + 0.06 * L.n(rng, 0.01, 0.2))[..., None], rough=0.44)
    if sp.get("symbol", 0) > 0:
        L.ink(_mask((res, res), lambda d, s: tg.trefoil(d, res / 2 * s, res / 2 * s, sp["symbol"] / 10,
                                                        s / px, s / px)), INK)
    if raised.any():                                   # bungs / bosses: galvanised plugs
        P = mesh.vertices[mesh.faces[raised]]
        ux = P[..., 0] / D + 0.5 if which == "top" else 0.5 - P[..., 0] / D
        tris = np.stack([ux * res, (0.5 - P[..., 1] / D) * res], -1)

        def draw(d, s):
            for t in tris:
                d.polygon([(x * s, y * s) for x, y in t], fill=255)
        m = _mask((res, res), draw)
        m = np.asarray(Image.fromarray((m * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(9)), F32) / 255
        spangle = tg.smoothstep(-0.4, 0.4, L.n(rng, 0.002, 0.012))
        L.mix(m, albedo=tg.ZINC * (0.88 + 0.12 * spangle)[..., None], rough=0.34 + 0.1 * spangle, metal=1.0)
    edge = tg.smoothstep(0.97 * D / 2, D / 2, R)
    bias = 0.45 * crest + 0.45 * edge
    if r_black:                                       # tough black ring coating: only its outer rim wears
        bias = np.where(R > r_black, 0.15 * crest + 0.6 * tg.smoothstep(D / 2 - 0.005, D / 2, R), bias)
    extra = sp.get("extra_wear")
    ex = 0.0 if extra is None else extra
    L.chips(rng, wear, bias + 1.3 * ex, rust=rust)
    L.scratches(rng, 150 * wear * D * D, len_m=(0.01, 0.18), angle=(0, 90))
    if extra is not None:
        L.scratches(rng, 120, weight_map=extra, len_m=(0.01, 0.1), angle=(0, 90), deep_frac=0.35)
    L.dents(rng, int(1 + 3 * wear), radius_m=(0.02, 0.08), depth_m=(0.0004, 0.0015))
    if which == "top":
        L.dust(rng, dirt, 0.25 + 0.9 * crev + 0.4 * ex)
    else:
        L.grime(rng, 1.0, 0.55 + 0.4 * edge, streak=0.0)
    L.ao *= 1 - 0.35 * crev
    return L


# ------------------------------------------------------------------ assemble
def texture_and_bind(stage, mesh, H, D, spec, tex_dir, usd_dir, looks, prefix, rng):
    """Generate textures per class and return subsets {name: (mask, material)}."""
    cls = uk.cyl_classify(mesh, H, D / 2)
    os.makedirs(tex_dir, exist_ok=True)
    subsets, info = {}, {}
    side, r_shell, circ = side_layers(mesh, cls, H, D, spec, rng)
    info["r_shell"], info["circ"] = r_shell, circ
    jobs = [("side", side, ("repeat", "clamp"))]
    if cls["interior"].any():
        jobs.append(("interior", interior_layers(mesh, cls, H, D, spec, rng), ("repeat", "clamp")))
    for which in ("top", "bottom"):
        if cls[which].any():
            jobs.append((which, head_layers(mesh, cls, which, H, D, spec, rng, r_shell), ("clamp", "clamp")))
    for name, L, wrap in jobs:
        tex = L.save(os.path.join(tex_dir, f"{prefix}_{name}"))
        mat = uk.pbr_material(stage, f"{looks}/M_{name.capitalize()}", tex, usd_dir, wrap)
        subsets[name] = (cls[name], mat)
    info["counts"] = {k: int(v.sum()) for k, v in cls.items()}
    return subsets, info
