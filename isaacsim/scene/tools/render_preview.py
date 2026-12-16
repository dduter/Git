"""PBR software renderer to check USD assets and scenes without Isaac Sim.

Reads composed USD (references, instances, GeomSubset material bindings), UsdPreviewSurface
inputs (diffuseColor / roughness / metallic / occlusion / normal, constant or UsdUVTexture with
channel outputs, colour space, wrap, scale/bias) and renders with GGX specular, tangent-space
normal maps, a shadow-mapped sun and a studio environment for ambient and reflections.

usage:
  python render_preview.py ASSET_OR_SCENE.usda OUT.png [--mode asset|scene] [--size 800] [--ss 2]
                           [--views "title:ex,ey,ez:tx,ty,tz:vfov;..."] [--clean]
"""
import argparse
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pxr import Usd, UsdGeom, UsdShade

F32 = np.float32
_IMG = {}


def srgb2lin(c):
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype(F32)


def normalize(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


# ------------------------------------------------------------------ materials
class Channel:
    def __init__(self, const=None, img=None, ch=None, cs="raw", wrap=("repeat", "repeat"), scale=None, bias=None):
        self.const, self.img, self.ch, self.cs, self.wrap = const, img, ch, cs, wrap
        self.scale, self.bias = scale, bias

    def sample(self, st):
        if self.img is None:
            c = np.atleast_1d(np.asarray(self.const, F32))
            return np.broadcast_to(c, (len(st), len(c)))
        img = self.img
        h, w = img.shape[:2]
        x = st[:, 0] * w - 0.5
        y = (1 - st[:, 1]) * h - 0.5
        x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
        fx, fy = (x - x0).astype(F32)[:, None], (y - y0).astype(F32)[:, None]

        def wi(i, n, mode):
            return i % n if mode == "repeat" else np.clip(i, 0, n - 1)
        xa, xb = wi(x0, w, self.wrap[0]), wi(x0 + 1, w, self.wrap[0])
        ya, yb = wi(y0, h, self.wrap[1]), wi(y0 + 1, h, self.wrap[1])
        chs = self.ch if self.ch is not None else slice(0, 3)
        def g(yy, xx):
            v = img[yy, xx][:, chs].astype(F32) / 255
            return v if v.ndim == 2 else v[:, None]
        v = (g(ya, xa) * (1 - fx) * (1 - fy) + g(ya, xb) * fx * (1 - fy) +
             g(yb, xa) * (1 - fx) * fy + g(yb, xb) * fx * fy)
        if self.cs == "sRGB":
            v = srgb2lin(v)
        if self.scale is not None:
            n = v.shape[1]
            v = v * np.asarray(self.scale, F32)[:n] + np.asarray(self.bias, F32)[:n]
        return v


def load_img(path):
    if path not in _IMG:
        _IMG[path] = np.asarray(Image.open(path).convert("RGB"))
    return _IMG[path]


def parse_material(mat):
    out = dict(albedo=Channel(const=(0.18, 0.18, 0.18)), rough=Channel(const=0.5), metal=Channel(const=0.0),
               ao=Channel(const=1.0), normal=None)
    if not mat:
        return out
    surf = mat.ComputeSurfaceSource()[0]
    if not surf:
        return out
    for name, key in (("diffuseColor", "albedo"), ("roughness", "rough"), ("metallic", "metal"),
                      ("occlusion", "ao"), ("normal", "normal")):
        inp = surf.GetInput(name)
        if not inp:
            continue
        if inp.HasConnectedSource():
            src, oname, _ = inp.GetConnectedSource()
            sh = UsdShade.Shader(src.GetPrim())
            fa = sh.GetInput("file").Get()
            path = fa.resolvedPath or fa.path

            def get(n, d):
                i = sh.GetInput(n)
                return i.Get() if i and i.Get() is not None else d
            ch = {"rgb": None, "r": 0, "g": 1, "b": 2}.get(oname)
            scale, bias = get("scale", None), get("bias", None)
            out[key] = Channel(img=load_img(path), ch=ch, cs=get("sourceColorSpace", "raw"),
                               wrap=(get("wrapS", "repeat"), get("wrapT", "repeat")),
                               scale=None if scale is None else tuple(scale),
                               bias=None if bias is None else tuple(bias))
        elif inp.Get() is not None and key != "normal":
            out[key] = Channel(const=np.asarray(inp.Get(), F32))
    return out


# ------------------------------------------------------------------ geometry
def gather(stage):
    Ps, Ns, STs, Ms, mats, cache = [], [], [], [], [], {}

    def mat_id(m):
        key = str(m.GetPath()) if m else ""
        if key not in cache:
            cache[key] = len(mats)
            mats.append(parse_material(m))
        return cache[key]

    for prim in Usd.PrimRange.Stage(stage, Usd.TraverseInstanceProxies()):
        if not prim.IsA(UsdGeom.Mesh):
            continue
        im = UsdGeom.Imageable(prim)
        if im.ComputeVisibility() == UsdGeom.Tokens.invisible or \
                im.ComputePurpose() not in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render):
            continue
        m = UsdGeom.Mesh(prim)
        xf = np.array(m.ComputeLocalToWorldTransform(Usd.TimeCode.Default()), np.float64)
        pts = np.array(m.GetPointsAttr().Get(), np.float64)
        counts = np.array(m.GetFaceVertexCountsAttr().Get())
        assert (counts == 3).all(), f"{prim.GetPath()}: triangles only"
        idx = np.array(m.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        with np.errstate(all="ignore"):
            P = (pts @ xf[:3, :3] + xf[3, :3])[idx]
            nrm = m.GetNormalsAttr().Get()
            if nrm is not None and len(nrm):
                N = np.array(nrm, np.float64)
                N = N.reshape(-1, 3, 3) if m.GetNormalsInterpolation() == UsdGeom.Tokens.faceVarying else N[idx]
                N = N @ np.linalg.inv(xf[:3, :3]).T
            else:
                N = np.repeat(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])[:, None], 3, 1)
        pv = UsdGeom.PrimvarsAPI(m).GetPrimvar("st")
        if pv and pv.HasValue():
            st = np.array(pv.ComputeFlattened(), np.float64)
            ST = st.reshape(-1, 3, 2) if pv.GetInterpolation() == UsdGeom.Tokens.faceVarying else st[idx]
        else:
            ST = np.zeros((len(idx), 3, 2))
        mid = np.full(len(idx), mat_id(UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]), np.int32)
        for sub in UsdGeom.Subset.GetAllGeomSubsets(m):
            fi = np.array(sub.GetIndicesAttr().Get(), int)
            mid[fi] = mat_id(UsdShade.MaterialBindingAPI(sub.GetPrim()).ComputeBoundMaterial()[0])
        assert np.isfinite(P).all()
        Ps.append(P); Ns.append(normalize(N)); STs.append(ST); Ms.append(mid)
    return (np.concatenate(Ps).astype(F32), np.concatenate(Ns).astype(F32),
            np.concatenate(STs).astype(F32), np.concatenate(Ms), mats)


def studio_floor(half, line=0.1):
    """Light floor with a 0.1 m grid (asset mode only)."""
    q = np.array([[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0]], F32)
    P = np.stack([q[[0, 1, 2]], q[[0, 2, 3]]])
    N = np.tile(np.array([0, 0, 1], F32), (2, 3, 1))
    ST = (P[..., :2] + half) / (2 * half)
    res = 2048
    g = np.full((res, res, 3), 225, np.uint8)
    step = res * line / (2 * half)
    for k in np.arange(0, res, step):
        g[int(k):int(k) + 2, :] = 185
        g[:, int(k):int(k) + 2] = 185
    m = dict(albedo=Channel(img=g, cs="sRGB", wrap=("clamp", "clamp")), rough=Channel(const=0.55),
             metal=Channel(const=0.0), ao=Channel(const=1.0), normal=None)
    return P, N, ST, m


# ------------------------------------------------------------------ raster
def raster(sx, sy, d, W, H, persp=True, cull=True):
    tid = np.full((H, W), -1, np.int32)
    zb = np.full((H, W), np.inf, F32)
    bb = np.zeros((H, W, 2), F32)
    area = (sx[:, 1] - sx[:, 0]) * (sy[:, 2] - sy[:, 0]) - (sx[:, 2] - sx[:, 0]) * (sy[:, 1] - sy[:, 0])
    keep = np.abs(area) > 1e-9
    if persp:
        keep &= d.min(1) > 0.02
    if cull:
        keep &= area < 0
    x0 = np.clip(np.floor(sx.min(1)), 0, W - 1).astype(int)
    x1 = np.clip(np.ceil(sx.max(1)), 0, W - 1).astype(int)
    y0 = np.clip(np.floor(sy.min(1)), 0, H - 1).astype(int)
    y1 = np.clip(np.ceil(sy.max(1)), 0, H - 1).astype(int)
    keep &= (sx.max(1) >= 0) & (sx.min(1) <= W) & (sy.max(1) >= 0) & (sy.min(1) <= H)
    for t in np.flatnonzero(keep):
        X, Y, Dd = sx[t], sy[t], d[t]
        gx, gy = np.meshgrid(np.arange(x0[t], x1[t] + 1, dtype=F32) + 0.5,
                             np.arange(y0[t], y1[t] + 1, dtype=F32) + 0.5)
        a = area[t]
        w0 = ((X[1] - gx) * (Y[2] - gy) - (X[2] - gx) * (Y[1] - gy)) / a
        w1 = ((X[2] - gx) * (Y[0] - gy) - (X[0] - gx) * (Y[2] - gy)) / a
        w2 = 1 - w0 - w1
        inside = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        if not inside.any():
            continue
        if persp:
            iz = w0 / Dd[0] + w1 / Dd[1] + w2 / Dd[2]
            z = 1 / iz
            b0, b1 = w0 / Dd[0] * z, w1 / Dd[1] * z
        else:
            z = w0 * Dd[0] + w1 * Dd[1] + w2 * Dd[2]
            b0, b1 = w0, w1
        ys, xs = slice(y0[t], y1[t] + 1), slice(x0[t], x1[t] + 1)
        zsub = zb[ys, xs]
        vis = inside & (z < zsub)
        if vis.any():
            zsub[vis] = z[vis]
            tid[ys, xs][vis] = t
            bsub = bb[ys, xs]
            bsub[..., 0][vis] = b0[vis]
            bsub[..., 1][vis] = b1[vis]
    return tid, bb, zb


# ------------------------------------------------------------------ lighting
SUN = normalize(np.array([0.55, -0.35, 0.76], F32))       # towards the sun
SUN_RGB = np.array([2.9, 2.8, 2.65], F32)


def env(d, rough):
    """Studio environment radiance along directions d, pre-blurred by roughness."""
    z = d[:, 2:3]
    zen, hor, gnd = np.array([1.05, 1.07, 1.12], F32), np.array([0.92, 0.92, 0.92], F32), np.array([0.42, 0.42, 0.41], F32)
    t = np.clip(z, 0, 1)
    sky = hor + (zen - hor) * np.sqrt(t)
    base = np.where(z > 0, sky, gnd + (hor - gnd) * np.clip(1 + z * 4, 0, 1))
    r2 = np.asarray(rough, F32).reshape(-1, 1) ** 2
    out = base.copy()
    for s, inten in ((normalize(np.array([0.3, -0.5, 0.8], F32)), 5.0),
                     (normalize(np.array([-0.6, 0.4, 0.6], F32)), 2.5)):
        c = d @ s
        width = 0.05 + 0.9 * r2[:, 0]
        out += inten * (1 - r2) * np.clip((c - (1 - width)) / width, 0, 1)[:, None] ** 2
    irr = hor * 0.5 + zen * 0.5 * np.clip(0.5 + 0.5 * z, 0, 1) + gnd * 0.5 * np.clip(0.5 - 0.5 * z, 0, 1)
    return out * (1 - r2) + irr * r2


def irradiance(n):
    z = n[:, 2:3]
    up, down = np.array([1.0, 1.0, 1.04], F32), np.array([0.45, 0.45, 0.44], F32)
    return down + (up - down) * (0.5 + 0.5 * z)


def light_space(P):
    f = -SUN
    r = normalize(np.cross(f, np.array([0, 0, 1], F32)))
    u = np.cross(r, f)
    return P @ r, P @ u, P @ f


# ------------------------------------------------------------------ render
def render(scene, eye, target, W, H, fov, shadow_res=3072):
    P, N, ST, MID, mats = scene
    eye, target = np.asarray(eye, F32), np.asarray(target, F32)
    f = normalize(target - eye)
    r = normalize(np.cross(f, np.array([0, 0, 1], F32)))
    u = np.cross(r, f)
    fpx = (H / 2) / math.tan(math.radians(fov) / 2)
    rel = P - eye
    d = rel @ f
    with np.errstate(all="ignore"):
        sx = W / 2 + fpx * (rel @ r) / d
        sy = H / 2 - fpx * (rel @ u) / d
    tid, bb, _ = raster(sx, sy, d, W, H)

    # shadow map (orthographic from the sun)
    lx, ly, ld = light_space(P)
    mnx, mxx, mny, mxy = lx.min(), lx.max(), ly.min(), ly.max()
    sc = shadow_res / max(mxx - mnx, mxy - mny)
    SW, SH = int((mxx - mnx) * sc) + 2, int((mxy - mny) * sc) + 2
    _, _, smap = raster((lx - mnx) * sc, (mxy - ly) * sc, ld, SW, SH, persp=False, cull=False)

    img = np.zeros((H, W, 3), F32)
    yy = np.linspace(0, 1, H, dtype=F32)[:, None, None]
    img[:] = (np.array([0.80, 0.81, 0.83], F32) * (1.08 - 0.25 * yy))
    mask = tid >= 0
    t = tid[mask]
    b = np.stack([bb[..., 0][mask], bb[..., 1][mask]], 1)
    b = np.concatenate([b, 1 - b.sum(1, keepdims=True)], 1)
    Pw = np.einsum("ki,kij->kj", b, P[t])
    Nw = normalize(np.einsum("ki,kij->kj", b, N[t]))
    st = np.einsum("ki,kij->kj", b, ST[t])
    alb, rough = np.zeros((len(t), 3), F32), np.zeros((len(t), 1), F32)
    metal, ao = np.zeros((len(t), 1), F32), np.ones((len(t), 1), F32)
    Nn = Nw.copy()
    mid = MID[t]
    for k in np.unique(mid):
        sel = mid == k
        m = mats[k]
        s = st[sel]
        alb[sel] = m["albedo"].sample(s)[:, :3]
        rough[sel] = m["rough"].sample(s)[:, :1]
        metal[sel] = m["metal"].sample(s)[:, :1]
        ao[sel] = m["ao"].sample(s)[:, :1]
        if m["normal"] is not None:
            tt = t[sel]
            e1, e2 = P[tt, 1] - P[tt, 0], P[tt, 2] - P[tt, 0]
            d1, d2 = ST[tt, 1] - ST[tt, 0], ST[tt, 2] - ST[tt, 0]
            det = d1[:, 0] * d2[:, 1] - d2[:, 0] * d1[:, 1]
            ok = np.abs(det) > 1e-12
            inv = np.where(ok, 1 / np.where(ok, det, 1), 0)[:, None]
            T = (e1 * d2[:, 1:2] - e2 * d1[:, 1:2]) * inv
            B = (e2 * d1[:, 0:1] - e1 * d2[:, 0:1]) * inv
            n0 = Nw[sel]
            T = normalize(T - n0 * (n0 * T).sum(1, keepdims=True))
            hand = np.sign((np.cross(n0, T) * B).sum(1, keepdims=True))
            hand[hand == 0] = 1
            Bn = np.cross(n0, T) * hand
            tn = m["normal"].sample(s)
            nn = normalize(T * tn[:, 0:1] + Bn * tn[:, 1:2] + n0 * tn[:, 2:3])
            Nn[sel] = np.where(ok[:, None], nn, n0)
    rough = np.clip(rough, 0.04, 1)
    V = normalize(eye - Pw)
    n = Nn
    NdV = np.clip((n * V).sum(1, keepdims=True), 1e-3, 1)
    L = SUN[None, :]
    NdL = np.clip((n * L).sum(1, keepdims=True), 0, 1)
    Hh = normalize(L + V)
    NdH = np.clip((n * Hh).sum(1, keepdims=True), 0, 1)
    VdH = np.clip((V * Hh).sum(1, keepdims=True), 0, 1)
    a2 = (rough * rough) ** 2
    Dg = a2 / (math.pi * (NdH * NdH * (a2 - 1) + 1) ** 2)
    kk = (rough + 1) ** 2 / 8
    G = NdV / (NdV * (1 - kk) + kk) * NdL / (NdL * (1 - kk) + kk)
    F0 = 0.04 * (1 - metal) + alb * metal
    F = F0 + (1 - F0) * (1 - VdH) ** 5
    spec = Dg * G * F / (4 * NdV * np.maximum(NdL, 1e-3))

    # shadows, 3x3 PCF with slope-scaled bias
    plx, ply, pld = light_space(Pw)
    px_, py_ = (plx - mnx) * sc, (mxy - ply) * sc
    bias = 0.004 + 0.012 * (1 - NdL[:, 0])
    lit = np.zeros(len(t), F32)
    for ox in (-1, 0, 1):
        for oy in (-1, 0, 1):
            xi = np.clip((px_ + ox).astype(int), 0, SW - 1)
            yi = np.clip((py_ + oy).astype(int), 0, SH - 1)
            lit += (pld - bias <= smap[yi, xi])
    sh = (lit / 9)[:, None]

    diffuse = (1 - F) * (1 - metal) * alb / math.pi
    direct = (diffuse + spec) * SUN_RGB * NdL * sh
    amb_d = alb * (1 - metal) * irradiance(n) * 0.62 * ao
    R = 2 * (n * V).sum(1, keepdims=True) * n - V
    Fr = F0 + (np.maximum(1 - rough, F0) - F0) * (1 - NdV) ** 5
    amb_s = env(normalize(R), rough[:, 0]) * Fr * ao * (0.55 + 0.45 * sh)
    col = direct + amb_d + amb_s
    img[mask] = col
    # filmic tone map (ACES fit) + sRGB
    x = img * 0.82
    x = np.clip((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0, 1)
    out = np.where(x <= 0.0031308, x * 12.92, 1.055 * x ** (1 / 2.4) - 0.055)
    assert np.isfinite(out).all(), "non-finite pixels"
    return (np.clip(out, 0, 1) * 255 + 0.5).astype(np.uint8)


def main():
    np.seterr(all="ignore")      # numpy+Accelerate on macOS raises spurious fp flags; outputs are checked
    ap = argparse.ArgumentParser()
    ap.add_argument("usd")
    ap.add_argument("out")
    ap.add_argument("--mode", default="asset", choices=["asset", "scene"])
    ap.add_argument("--size", type=int, default=800)
    ap.add_argument("--ss", type=int, default=2, help="supersampling")
    ap.add_argument("--views", default=None, help="semicolon list of 'title:ex,ey,ez:tx,ty,tz:fov'")
    ap.add_argument("--clean", action="store_true", help="image only, no titles/caption")
    a = ap.parse_args()

    stage = Usd.Stage.Open(a.usd)
    assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1.0
    P, N, ST, MID, mats = gather(stage)
    lo, hi = P.reshape(-1, 3).min(0), P.reshape(-1, 3).max(0)
    if a.mode == "asset":
        prim = stage.GetDefaultPrim()
        bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"]).ComputeWorldBound(prim)
        rng = bb.ComputeAlignedRange()
        lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
        fP, fN, fST, fm = studio_floor(max(2.0, 2.5 * float(np.max(hi - lo))))
        P = np.concatenate([P, fP]); N = np.concatenate([N, fN]); ST = np.concatenate([ST, fST])
        MID = np.concatenate([MID, np.full(len(fP), len(mats), np.int32)]); mats = mats + [fm]
    scene = (P, N, ST, MID, mats)

    S = a.size
    c = (lo + hi) / 2
    rad = 0.5 * float(np.linalg.norm(hi - lo))
    if a.views:
        views = []
        for v in a.views.split(";"):
            t_, e_, g_, fv = v.split(":")
            views.append((t_, [float(x) for x in e_.split(",")], [float(x) for x in g_.split(",")], float(fv)))
    else:
        fov = 28
        dist = rad / math.sin(math.radians(fov) / 2) * 1.02
        views = []
        for title, dvec in (("front 3/4 (+X)", (1.0, 0.35, 0.55)), ("rear 3/4 (-X)", (-0.8, -0.8, 0.6)),
                            ("top", (0.45, 0.15, 1.0))):
            dv = np.array(dvec) / np.linalg.norm(dvec)
            views.append((title, list(c + dv * dist), list(c), fov))
    panels = []
    for title, eye, tgt, fov in views:
        W = S if a.mode == "asset" else int(S * 16 / 9)
        im = render(scene, eye, tgt, W * a.ss, S * a.ss, fov)
        panels.append((title, Image.fromarray(im).resize((W, S), Image.LANCZOS)))
        print(f"  rendered {title}")

    if a.clean:
        out = Image.new("RGB", (sum(p.size[0] for _, p in panels), S))
        x = 0
        for _, p in panels:
            out.paste(p, (x, 0))
            x += p.size[0]
        out.save(a.out)
        print(f"wrote {a.out}")
        return
    tw = sum(p.size[0] for _, p in panels)
    out = Image.new("RGB", (tw, S + 56), (255, 255, 255))
    dr = ImageDraw.Draw(out)
    try:
        font = ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", 22)
    except OSError:
        font = ImageFont.load_default()
    x = 0
    for title, p in panels:
        out.paste(p, (x, 0))
        dr.text((x + 14, 12), title, fill=(30, 30, 30), font=font)
        x += p.size[0]
    ext = (hi - lo) * 1000
    dr.text((14, S + 16), f"{os.path.basename(a.usd)}   bbox {ext[0]:.0f} x {ext[1]:.0f} x {ext[2]:.0f} mm"
            f"   {len(P)} tris" + ("   floor grid 100 mm" if a.mode == "asset" else ""), fill=(30, 30, 30), font=font)
    out.save(a.out)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
