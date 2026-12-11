"""Procedural PBR texture synthesis (numpy + PIL).

Every material is built on a `Layers` stack holding linear albedo, roughness, metallic,
ambient occlusion and a height field in metres, and is written as three files:
  *_albedo.jpg  sRGB base colour
  *_orm.jpg     R = occlusion, G = roughness, B = metallic (linear)
  *_normal.jpg  tangent-space normal, OpenGL convention (+Y = +v)
Noise is synthesised in the Fourier domain, so it is seamless (periodic) on both axes:
cylinder textures close around the seam, tile textures repeat without edges.
"""
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.signal import lfilter

F32 = np.float32


# ------------------------------------------------------------------ colour
def srgb2lin(c):
    c = np.asarray(c, F32)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4).astype(F32)


def lin2srgb(c):
    c = np.clip(np.asarray(c, F32), 0, 1)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * c ** (1 / 2.4) - 0.055).astype(F32)


def col(rgb255):
    return srgb2lin(np.array(rgb255, F32) / 255)


STEEL_BARE = col((156, 157, 160))      # abraded mild steel (metallic)
STEEL_DARK = col((104, 105, 108))      # weathered steel in chip centres
STAINLESS = col((205, 206, 209))
ZINC = col((168, 171, 173))
PRIMER = col((112, 108, 102))
RUST = col((118, 58, 28))
RUST_DARK = col((70, 36, 20))
DIRT = col((92, 82, 66))
DUST = col((176, 170, 158))


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0, 1)
    return (t * t * (3 - 2 * t)).astype(F32)


# ------------------------------------------------------------------ noise
def noise(shape, rng, lo_px, hi_px, beta=1.0, stretch=(1.0, 1.0)):
    """Periodic band-limited noise, zero mean, unit std. Features between lo_px and hi_px wide.
    stretch=(sy, sx) > 1 elongates features along that axis (e.g. (10, 1) = vertical streaks)."""
    h, w = shape
    fy = (np.fft.fftfreq(h).astype(F32) * stretch[0])[:, None]
    fx = (np.fft.rfftfreq(w).astype(F32) * stretch[1])[None, :]
    f = np.sqrt(fx * fx + fy * fy)
    f[0, 0] = 1.0
    amp = f ** (-beta) * np.exp(-(f * lo_px) ** 2) * (1 - np.exp(-(f * hi_px) ** 2))
    amp[0, 0] = 0
    spec = (rng.standard_normal(amp.shape, dtype=F32) + 1j * rng.standard_normal(amp.shape, dtype=F32)) * amp
    n = np.fft.irfft2(spec.astype(np.complex64), s=(h, w)).astype(F32)
    return n / (n.std() + 1e-12)


# ------------------------------------------------------------------ decals (drawn on 'L' masks)
def trefoil(draw, cx, cy, R, sx, sy, fill=255):
    """ISO 361 trefoil: disc R, blades 1.5R..5R, 60 deg, one blade down. px centre, px/m scales."""
    def P(r, a):
        return (cx + r * math.cos(a) * sx, cy - r * math.sin(a) * sy)
    for c in (150, 270, 30):
        a = np.radians(np.linspace(c - 30, c + 30, 72))
        draw.polygon([P(5 * R, t) for t in a] + [P(1.5 * R, t) for t in a[::-1]], fill=fill)
    draw.ellipse((cx - R * sx, cy - R * sy, cx + R * sx, cy + R * sy), fill=fill)


def _rounded_triangle(cx, cy, side, rc, sx, sy, n=18):
    r_in = side / (2 * math.sqrt(3))
    dist = 2 * r_in - 2 * rc
    pts = []
    for a in (90, 210, 330):
        ax, ay = dist * math.cos(math.radians(a)), dist * math.sin(math.radians(a))
        for t in np.radians(np.linspace(a - 60, a + 60, n)):
            pts.append((cx + (ax + rc * math.cos(t)) * sx, cy - (ay + rc * math.sin(t)) * sy))
    return pts


def w003(draw, cx, cy, side, sx, sy, fill=255, field=0):
    """ISO 7010 W003 warning triangle (border + trefoil) with its bbox centred at (cx, cy) px."""
    t, rc = 0.06 * side, 0.07 * side
    cy = cy + (math.sqrt(3) / 4 - 1 / (2 * math.sqrt(3))) * side * sy      # bbox centre -> centroid
    draw.polygon(_rounded_triangle(cx, cy, side, rc, sx, sy), fill=fill)
    draw.polygon(_rounded_triangle(cx, cy, side - 2 * math.sqrt(3) * t, rc - t, sx, sy), fill=field)
    trefoil(draw, cx, cy, 0.85 * (side / (2 * math.sqrt(3)) - t) / 5, sx, sy, fill)


def _font(px):
    for path, idx in [("/System/Library/Fonts/Helvetica.ttc", 1),
                      ("/System/Library/Fonts/Supplemental/Arial Bold.ttf", 0)]:
        try:
            return ImageFont.truetype(path, max(int(px), 6), index=idx)
        except OSError:
            continue
    return ImageFont.load_default()


def warning_label(shape, cx, cy, w_m, h_m, sx, sy, lines=("RADIOACTIVE", "MATERIAL")):
    """Rectangular warning sticker. Returns (sticker_mask, ink_mask) float arrays in 0..1.
    Text is drawn isotropically and resampled, so anisotropic texel scales stay correct."""
    H, W = shape
    k = 4                                                      # local supersampling
    iso = max(sx, sy) * k                                      # px per metre in the local canvas
    lw, lh = int(w_m * iso), int(h_m * iso)
    stk = Image.new("L", (lw, lh), 0)
    ink = Image.new("L", (lw, lh), 0)
    ds, di = ImageDraw.Draw(stk), ImageDraw.Draw(ink)
    r = 0.012 * iso
    ds.rounded_rectangle((0, 0, lw - 1, lh - 1), radius=r, fill=255)
    b = 0.008 * iso
    di.rounded_rectangle((b, b, lw - 1 - b, lh - 1 - b), radius=r, outline=255, width=max(int(0.006 * iso), 1))
    side = 0.62 * w_m
    w003(di, lw / 2, 0.06 * iso + side * math.sqrt(3) / 4 * iso, side, iso, iso)
    y = 0.08 * iso + side * math.sqrt(3) / 2 * iso
    size = 0.034 * iso
    while size > 6 and max(di.textlength(t, font=_font(size)) for t in lines) > 0.86 * lw:
        size *= 0.94                                             # shrink to fit the sticker width
    fnt = _font(size)
    for text in lines:
        tw = di.textlength(text, font=fnt)
        di.text(((lw - tw) / 2, y), text, fill=255, font=fnt)
        y += 0.045 * iso
    y += 0.01 * iso
    small = _font(0.018 * iso)
    for field in ("CONTENTS", "ACTIVITY", "DATE"):
        di.text((0.03 * iso, y), field, fill=255, font=small)
        di.line((0.03 * iso + di.textlength(field, font=small) + 0.01 * iso, y + 0.016 * iso,
                 lw - 0.03 * iso, y + 0.016 * iso), fill=255, width=max(int(0.002 * iso), 1))
        y += 0.03 * iso
    tw, th = max(int(w_m * sx), 1), max(int(h_m * sy), 1)
    stk = np.asarray(stk.resize((tw, th), Image.LANCZOS), F32) / 255
    ink = np.asarray(ink.resize((tw, th), Image.LANCZOS), F32) / 255
    S, I = np.zeros(shape, F32), np.zeros(shape, F32)
    x0, y0 = int(round(cx - tw / 2)), int(round(cy - th / 2))
    xs, ys = np.arange(x0, x0 + tw) % W, np.clip(np.arange(y0, y0 + th), 0, H - 1)
    S[np.ix_(ys, xs)] = stk
    I[np.ix_(ys, xs)] = ink
    return S, I


# ------------------------------------------------------------------ layer stack
class Layers:
    def __init__(self, h, w, px_u, px_v, wrap_u=True):
        self.h, self.w, self.px_u, self.px_v, self.wrap_u = h, w, px_u, px_v, wrap_u
        self.albedo = np.zeros((h, w, 3), F32)
        self.rough = np.full((h, w), 0.5, F32)
        self.metal = np.zeros((h, w), F32)
        self.ao = np.ones((h, w), F32)
        self.height = np.zeros((h, w), F32)

    # helpers ----------------------------------------------------------
    def px(self, metres):
        return metres / (0.5 * (self.px_u + self.px_v))

    def n(self, rng, lo_m, hi_m, beta=1.0, stretch=(1.0, 1.0)):
        return noise((self.h, self.w), rng, self.px(lo_m), self.px(hi_m), beta, stretch)

    def rows(self, z_of_row):
        """Broadcast a per-row array to (h, 1)."""
        return np.asarray(z_of_row, F32)[:, None]

    def mix(self, m, albedo=None, rough=None, metal=None):
        m = np.clip(m, 0, 1).astype(F32)
        if albedo is not None:
            a = np.asarray(albedo, F32)
            self.albedo += (a - self.albedo) * m[..., None]
        if rough is not None:
            self.rough += (np.asarray(rough, F32) - self.rough) * m
        if metal is not None:
            self.metal += (np.asarray(metal, F32) - self.metal) * m

    # material layers ---------------------------------------------------
    def paint(self, rng, base, rough=0.38, mottle=0.05, peel_um=12.0):
        """Industrial enamel: low-frequency mottling, roughness variation, orange-peel height."""
        lo = self.n(rng, 0.02, 0.45)
        hue = self.n(rng, 0.05, 0.6)
        tint = np.stack([1 + 0.02 * hue, 1 - 0.01 * hue, 1 - 0.03 * hue], -1)
        self.albedo[:] = np.asarray(base, F32) * (1 + mottle * lo)[..., None] * tint
        self.rough[:] = rough + 0.035 * self.n(rng, 0.004, 0.08) + 0.03 * lo
        self.metal[:] = 0
        self.height += peel_um * 1e-6 * self.n(rng, 0.0006, 0.004)

    def chips(self, rng, amount, bias, substrate=STEEL_BARE, sub_rough=0.42, rust=0.2,
              paint_um=110.0, region=None):
        """Paint loss. bias (h,w)/(h,1) in 0..1 concentrates wear on crests and edges."""
        f = 0.6 * self.n(rng, 0.004, 0.06) + 0.22 * self.n(rng, 0.001, 0.008) + 0.08 * self.n(rng, 0.0004, 0.002)
        field = f + 2.2 * np.asarray(bias, F32)
        thr = 2.15 - 0.9 * amount          # bias=0 -> ~0.4 % random chips at amount 0.45
        chip = smoothstep(thr, thr + 0.04, field)
        rim = smoothstep(thr - 0.14, thr - 0.03, field) * (1 - chip)
        if region is not None:
            chip, rim = chip * region, rim * region
        self.mix(rim * 0.6, albedo=self.albedo * 0.62 + PRIMER * 0.38)
        steel = substrate + (STEEL_DARK - substrate) * smoothstep(-0.5, 1.5, self.n(rng, 0.002, 0.02))[..., None]
        self.mix(chip, albedo=steel, rough=sub_rough + 0.08 * self.n(rng, 0.001, 0.01), metal=1.0)
        self.height -= paint_um * 1e-6 * chip
        if rust > 0:
            rn = self.n(rng, 0.001, 0.02)
            rmask = chip * smoothstep(1.2 - 2.4 * rust, 1.6 - 2.4 * rust, rn)
            rcol = RUST + (RUST_DARK - RUST) * smoothstep(-1, 1.5, self.n(rng, 0.0008, 0.006))[..., None]
            self.mix(rmask, albedo=rcol, rough=0.88, metal=0.0)
            self.height += 40e-6 * rmask * (1 + 0.5 * self.n(rng, 0.0005, 0.003))
            self.streaks_from(rng, rmask * rust, RUST, length_m=0.06, strength=0.5)
        return chip

    def streaks_from(self, rng, src, color, length_m=0.06, strength=0.5):
        """Run-off stains flowing downward (towards larger row index) from a source mask."""
        a = math.exp(-1.0 / max(self.px(length_m), 1.0))
        s = lfilter([1.0 - a], [1.0, -a], src, axis=0).astype(F32)
        mod = smoothstep(-0.3, 1.2, self.n(rng, 0.001, 0.01, stretch=(14, 1)))
        s = np.clip(s * 3.0 * mod, 0, 1) * strength
        self.albedo *= (1 - 0.35 * s)[..., None]
        self.albedo += (np.asarray(color, F32) * 0.35 * s[..., None])
        self.rough += 0.15 * s

    def scratches(self, rng, count, row_weight=None, len_m=(0.015, 0.22), angle=(0.0, 18.0),
                  deep_frac=0.15, substrate=STEEL_BARE, weight_map=None):
        """row_weight (h,) or weight_map (h,w) bias where scratches start."""
        h, w = self.h, self.w
        light, deep = Image.new("L", (w, h), 0), Image.new("L", (w, h), 0)
        dl, dd = ImageDraw.Draw(light), ImageDraw.Draw(deep)
        p = cdf = None
        if row_weight is not None:
            p = np.asarray(row_weight, np.float64) + 1e-3
            p /= p.sum()
        if weight_map is not None:
            cdf = np.cumsum(np.asarray(weight_map, np.float64).ravel() + 1e-9)
            cdf /= cdf[-1]
        for _ in range(int(count)):
            if cdf is not None:
                i = int(np.searchsorted(cdf, rng.random()))
                y0, x0 = i // w, i % w + rng.uniform(0, 1)
            else:
                y0 = rng.choice(h, p=p) if p is not None else rng.integers(h)
                x0 = rng.uniform(0, w)
            L = math.exp(rng.uniform(math.log(len_m[0]), math.log(len_m[1])))
            ang = math.radians(rng.normal(angle[0], angle[1]) + (180 if rng.random() < 0.5 else 0))
            bend = rng.normal(0, 0.15)
            n = 8
            pts = []
            for i in range(n + 1):
                t = i / n
                a = ang + bend * (t - 0.5)
                pts.append((x0 + math.cos(a) * L * t / self.px_u, y0 - math.sin(a) * L * t / self.px_v))
            isdeep = rng.random() < deep_frac
            d = dd if isdeep else dl
            val = int(rng.uniform(90, 255))
            wid = 1 if rng.random() < 0.8 else 2
            for shift in ((-w, 0, w) if self.wrap_u else (0,)):
                d.line([(x + shift, y) for x, y in pts], fill=val, width=wid)
        ml = np.asarray(light, F32) / 255
        md = np.asarray(deep, F32) / 255
        lighter = np.clip(self.albedo * 1.25 + 0.03, 0, 1)
        self.mix(ml * 0.7, albedo=lighter, rough=0.62)
        self.mix(md, albedo=substrate, rough=0.35, metal=1.0)
        self.height -= (15e-6 * ml + 60e-6 * md)

    def dents(self, rng, n, radius_m=(0.03, 0.12), depth_m=(0.0006, 0.003), rows=None):
        h, w = self.h, self.w
        for _ in range(int(n)):
            cx = rng.uniform(0, w)
            cy = rng.uniform(*(rows if rows else (0, h)))
            r = rng.uniform(*radius_m)
            d = rng.uniform(*depth_m)
            su, sv = r / 2 / self.px_u, r / 2 / self.px_v
            xs = np.arange(int(cx - 3 * su), int(cx + 3 * su) + 1)
            ys = np.arange(max(int(cy - 3 * sv), 0), min(int(cy + 3 * sv) + 1, h))
            if len(ys) == 0:
                continue
            g = np.exp(-((xs[None, :] - cx) ** 2 / (2 * su * su) + (ys[:, None] - cy) ** 2 / (2 * sv * sv)))
            xi = xs % w if self.wrap_u else np.clip(xs, 0, w - 1)
            self.height[np.ix_(ys, xi)] -= (d * g).astype(F32)

    def grime(self, rng, amount, weight, color=DIRT, streak=0.5, darken=0.45):
        """Dirt where weight (h,w)/(h,1) is high, broken up by noise, plus vertical rain streaks."""
        n1 = self.n(rng, 0.003, 0.15)
        g = np.clip(np.asarray(weight, F32) * (0.75 + 0.45 * n1), 0, 1)
        if streak > 0:
            s = self.n(rng, 0.002, 0.05, stretch=(16, 1))
            g = np.maximum(g, streak * smoothstep(0.8, 2.6, s))
        g = (g * amount).astype(F32)
        self.albedo *= (1 - darken * g)[..., None]
        self.albedo += np.asarray(color, F32) * (0.5 * darken * g)[..., None]
        self.rough += 0.35 * g * (1 - self.rough)
        self.ao *= 1 - 0.15 * g

    def dust(self, rng, amount, weight, color=DUST):
        n1 = self.n(rng, 0.002, 0.08)
        g = np.clip(np.asarray(weight, F32) * (0.7 + 0.5 * n1), 0, 1) * amount
        self.mix(g * 0.55, albedo=color, rough=0.9)

    def weld_seam(self, col_px, width_m=0.006, height_m=0.0005):
        x = np.arange(self.w, dtype=F32)
        dx = np.abs(x - col_px)
        if self.wrap_u:
            dx = np.minimum(dx, self.w - dx)
        sig = width_m / 2 / self.px_u
        g = np.exp(-dx ** 2 / (2 * sig * sig))[None, :]
        ripple = 1 + 0.25 * np.sin(np.arange(self.h, dtype=F32) * self.px_v / 0.003 * 2 * math.pi)[:, None]
        self.height += (height_m * g * ripple).astype(F32)
        self.albedo *= (1 - 0.06 * g)[..., None]

    def ink(self, mask, color, rough=0.45):
        self.mix(mask, albedo=color, rough=rough, metal=0.0)

    def sticker(self, sticker_mask, ink_mask, paper=col((250, 204, 30)), ink=col((16, 16, 16)), t_m=150e-6):
        self.mix(sticker_mask, albedo=paper, rough=0.28, metal=0.0)
        self.mix(ink_mask * sticker_mask, albedo=ink, rough=0.32)
        self.height += t_m * sticker_mask

    # output -------------------------------------------------------------
    def normal_map(self, strength=1.0):
        hm = self.height * strength
        if self.wrap_u:
            dhdu = (np.roll(hm, -1, 1) - np.roll(hm, 1, 1)) / (2 * self.px_u)
        else:
            dhdu = np.gradient(hm, axis=1) / self.px_u
        dhdv = -np.gradient(hm, axis=0) / self.px_v            # row index grows as v decreases
        n = np.stack([-dhdu, -dhdv, np.ones_like(hm)], -1)
        n /= np.linalg.norm(n, axis=-1, keepdims=True)
        return n

    def save(self, prefix, quality=94):
        alb = (lin2srgb(np.clip(self.albedo, 0, 1)) * 255 + 0.5).astype(np.uint8)
        orm = np.stack([np.clip(self.ao, 0, 1), np.clip(self.rough, 0.02, 1), np.clip(self.metal, 0, 1)], -1)
        orm = (orm * 255 + 0.5).astype(np.uint8)
        nrm = ((self.normal_map() * 0.5 + 0.5) * 255 + 0.5).astype(np.uint8)
        os.makedirs(os.path.dirname(os.path.abspath(prefix)), exist_ok=True)
        out = {}
        for key, arr in (("albedo", alb), ("orm", orm), ("normal", nrm)):
            path = f"{prefix}_{key}.jpg"
            Image.fromarray(arr).save(path, quality=quality, subsampling=0)
            out[key] = path
        return out


# ------------------------------------------------------------------ profile helpers
def moving_avg(x, win):
    win = max(int(win), 1)
    k = np.ones(win, F32) / win
    pad = np.pad(x, (win, win), mode="edge")
    return np.convolve(pad, k, mode="same")[win:-win]


def crest_and_crevice(r, px, shell_r=None):
    """From a radius profile r[i] (metres, sampled every px metres) return
    crest (0..1, protruding beads/edges that rub) and crevice (0..1, concave pockets)."""
    r = np.asarray(r, F32)
    shell = np.median(r) if shell_r is None else shell_r
    loc = moving_avg(r, 0.06 / px)
    prot_local = np.clip((r - loc) / 0.003, 0, 1)
    rmax = r.max()
    prot_glob = np.clip((r - shell) / max(rmax - shell, 1e-4), 0, 1)
    crest = np.clip(0.6 * prot_local + 0.3 * prot_glob ** 2, 0, 1)
    crev = np.clip((moving_avg(r, 0.03 / px) - r) / 0.002, 0, 1)
    return crest.astype(F32), crev.astype(F32)


# ------------------------------------------------------------------ tileable materials
def concrete_tile(prefix, rng, tile_m=1.365, res=2048, base=(176, 173, 166), ties=((0.25, 0.25), (0.75, 0.25),
                                                                                  (0.25, 0.66), (0.75, 0.66))):
    """Cast concrete: mottling, aggregate speckle, bug holes, formwork seam fin at u=0, form-tie holes."""
    px = tile_m / res
    L = Layers(res, res, px, px)
    lo, mid, fine = L.n(rng, 0.05, 0.7), L.n(rng, 0.004, 0.05), L.n(rng, 0.0005, 0.003)
    warm = L.n(rng, 0.1, 0.8)
    b = col(base)
    L.albedo[:] = b * (1 + 0.09 * lo + 0.05 * mid + 0.035 * fine)[..., None] * \
        np.stack([1 + 0.015 * warm, np.ones_like(warm), 1 - 0.02 * warm], -1)
    sp1, sp2 = L.n(rng, 0.0006, 0.003), L.n(rng, 0.0006, 0.003)
    L.albedo *= (1 - 0.28 * smoothstep(2.0, 2.6, sp1))[..., None]
    L.albedo *= (1 + 0.15 * smoothstep(2.2, 2.8, sp2))[..., None]
    L.rough[:] = 0.86 + 0.05 * mid
    L.height += 0.35e-3 * mid + 0.12e-3 * fine + 0.6e-3 * lo
    # bug holes (surface voids)
    holes = Image.new("L", (res, res), 0)
    dh = ImageDraw.Draw(holes)
    for _ in range(int(260 * tile_m * tile_m)):
        x, y, r = rng.uniform(0, res), rng.uniform(0, res), rng.uniform(0.0008, 0.0045) / px
        for sx in (-res, 0, res):
            for sy in (-res, 0, res):
                dh.ellipse((x + sx - r, y + sy - r * rng.uniform(0.7, 1.0), x + sx + r, y + sy + r), fill=255)
    hm = np.asarray(holes, F32) / 255
    L.mix(hm, albedo=L.albedo * 0.45, rough=0.95)
    L.height -= 1.5e-3 * hm
    L.ao *= 1 - 0.5 * hm
    # formwork seam fin along u = 0 (vertical joint every tile_m)
    x = np.arange(res, dtype=F32)
    dx = np.minimum(x, res - x)
    fin = np.exp(-dx ** 2 / (2 * (0.0015 / px) ** 2))[None, :] * (0.8 + 0.4 * smoothstep(-1, 1, mid))
    L.height += 0.6e-3 * fin
    L.albedo *= (1 - 0.12 * fin)[..., None]
    # form-tie holes (sealed cones)
    tie = Image.new("L", (res, res), 0)
    dt = ImageDraw.Draw(tie)
    for u, v in ties:
        cx, cy, r = u * res, (1 - v) * res, 0.013 / px
        dt.ellipse((cx - r, cy - r, cx + r, cy + r), fill=255)
    tm = np.asarray(tie, F32) / 255
    L.mix(tm, albedo=col((92, 90, 86)), rough=0.8)
    L.height -= 8e-3 * tm
    L.ao *= 1 - 0.55 * tm
    # weathering: run-off from tie holes and random vertical stains
    L.streaks_from(rng, tm, col((110, 104, 96)), length_m=0.25, strength=0.6)
    st = L.n(rng, 0.004, 0.1, stretch=(12, 1))
    L.albedo *= (1 - 0.10 * smoothstep(0.8, 2.4, st))[..., None]
    return L.save(prefix)


def stainless_tile(prefix, rng, tile_m=0.25, res=1024, rough=0.24):
    """Brushed stainless (#4 finish): grain along u."""
    px = tile_m / res
    L = Layers(res, res, px, px)
    g = L.n(rng, 0.00015, 0.03, stretch=(1, 40))
    L.albedo[:] = STAINLESS * (1 + 0.025 * L.n(rng, 0.02, 0.2) + 0.02 * g)[..., None]
    L.rough[:] = rough + 0.05 * g + 0.03 * L.n(rng, 0.01, 0.1)
    L.metal[:] = 1
    L.height += 1.2e-6 * g
    L.scratches(rng, 40 * tile_m / 0.25, len_m=(0.01, 0.08), angle=(0, 60), deep_frac=0.0, substrate=STAINLESS)
    L.metal[:] = 1
    L.albedo[:] = np.maximum(L.albedo, STAINLESS * 0.85)
    return L.save(prefix)


def painted_dark_steel_tile(prefix, rng, tile_m=0.4, res=1024, base=(58, 60, 62)):
    """Dark painted cast steel (corner castings): scuffed edges, light rust."""
    px = tile_m / res
    L = Layers(res, res, px, px)
    L.paint(rng, col(base), rough=0.52, mottle=0.08, peel_um=25)
    L.height += 0.15e-3 * L.n(rng, 0.002, 0.02)                 # cast surface
    L.chips(rng, 0.45, 0.25 * smoothstep(0.5, 2.5, L.n(rng, 0.01, 0.1)), rust=0.45)
    L.grime(rng, 0.5, 0.4, streak=0.3)
    return L.save(prefix)


def floor_tile(prefix, rng, tile_m=1.0, res=2048, base=(214, 215, 214)):
    """Light epoxy-coated slab with 1 m saw-cut joints (studio-like floor of the reference sheet)."""
    px = tile_m / res
    L = Layers(res, res, px, px)
    lo, mid = L.n(rng, 0.05, 0.8), L.n(rng, 0.003, 0.04)
    L.albedo[:] = col(base) * (1 + 0.03 * lo + 0.012 * mid)[..., None]
    L.rough[:] = 0.42 + 0.06 * lo + 0.03 * mid
    L.height += 0.08e-3 * mid
    x = np.arange(res, dtype=F32)
    d = np.minimum(x, res - x)
    j = np.maximum(np.exp(-d ** 2 / (2 * (0.002 / px) ** 2))[None, :], np.exp(-d ** 2 / (2 * (0.002 / px) ** 2))[:, None])
    L.mix(j, albedo=col((150, 152, 154)), rough=0.8)
    L.height -= 1.0e-3 * j
    L.scratches(rng, 60, len_m=(0.05, 0.5), angle=(0, 90), deep_frac=0.0)
    return L.save(prefix)
