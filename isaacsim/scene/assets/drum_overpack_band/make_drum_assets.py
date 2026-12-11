"""
200L 방사성폐기물 드럼 에셋 생성기  →  assets_drums_packs.usd  +  textures/

근거: 「200L 방사성폐기물 드럼 Isaac Sim 에셋 제원서」(MRW-PD-21-01 Rev.4 제작도면 2 기반)
실행 (Isaac Sim 설치 폴더에서):  ./python.sh /경로/make_drum_assets.py
  또는 일반 파이썬:  pip install usd-core numpy pillow  후  python3 make_drum_assets.py
(usd 파일과 textures 폴더는 항상 같은 폴더에)

구조
  /Drum200L                  강체(Rigid Body) 하나 — 몸통·덮개·밴드·라벨이 모두 같이 움직임 (떨어지지 않음)
     /Visual/Shell           몸체 옆면 + 보강 링 3개 (찌그러짐이 적용되는 부분)
     /Visual/Bottom          바닥 이음부(Chime) + 바닥면
     /Visual/Top             밴드 + 덮개 (상세 C 단면 회전체)
     /Visual/Lug             밴드 볼트 체결부 (각도는 배치할 때 랜덤)
     /Label                  중준위 / 저준위 라벨
     /Collision/*            볼록 조각 6개 (몸체, 윗부분, 바닥 원판, 보강 링 원판 3)
  Variant  label: intermediate(중준위) / low(저준위)  — semantic class(drum_intermediate / drum_low)도 같이 바뀜
"""
import math
import os
import random

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

# ═════════════════════════════════════════
# 제원 (제원서 값, mm → m)
# ═════════════════════════════════════════
MM = 0.001
R_BODY = 567 / 2 * MM            # 몸체 외경 567
H_BODY = 877 * MM                # 몸체 높이 877
H_TOTAL = 884 * MM               # 덮개 포함 최상단 884
R_CHIME = 585 / 2 * MM           # 바닥 이음부 외경 585, 폭 21
H_CHIME = 21 * MM
R_RING = 583 / 2 * MM            # 보강 링 외경 583, 폭 34
RING_Z = [286 * MM, 591 * MM, 801 * MM]
RING_HALF = 17 * MM
# 윗부분 (상세 C 단면) — (반경, 높이)
Z_BAND_LOW = 856 * MM            # 밴드 아랫다리 끝 / 덮개 가운데 판 윗면
BAND_LOW = (286 * MM, 856 * MM)
BAND_APEX = (307.5 * MM, 869 * MM)   # 최대 외경 615
BAND_TOP = (283 * MM, 884 * MM)
GROOVE_TOP_Z = 879 * MM
COVER_PLATE_Z = 856 * MM

# 물리
MASS_DEFAULT = 240.0             # 에셋 기본값. 배치할 때 100~380 kg 랜덤 (drum_dent.spawn_drums)
MASS_RANGE = (100.0, 380.0)
COM = (0.0, 0.0, 0.44)           # 질량 중심 z = 0.44 m
FRICTION_STATIC, FRICTION_DYNAMIC, RESTITUTION = 0.6, 0.5, 0.1

# 외관
DRUM_SRGB = (209, 174, 67)       # #D1AE43 (실물 사진 중앙값)
METALLIC_BASE, ROUGH_BASE = 0.2, 0.5

# 라벨 (제원서: 위치·크기 미정 → 보강 링 #1과 #2 사이 빈 구간 303~574 mm에 배치)
LABEL_W, LABEL_H = 0.18, 0.12      # 180 x 120 mm (이전 240 x 160 에서 축소)
LABEL_CENTER_Z = 0.44
LABEL_FACE_DEG = 0.0             # +X 방향
LABEL_TEXT = {"intermediate": "중준위", "low": "저준위"}
DEFAULT_SERIAL = 2026000000         # 에셋 기본 라벨의 일련번호 (배치할 때 드럼마다 새 번호로 바뀜)
OP_STICKER_TEXT = "재검출 필요"      # 320L 오버팩 스티커 (200L 라벨과 같은 크기)
OP_LABEL_CENTER_Z = 0.47            # 오버팩 보강 링 #1(309)과 #2(639) 사이
LABEL_CLASS = {"intermediate": "drum_intermediate", "low": "drum_low"}
LABEL_HEADER = "방사성폐기물"
FONT_PATHS = [("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 1),
              ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 1),
              ("/usr/share/fonts/truetype/nanum/NanumGothicBold.ttf", 0),
              ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", 0)]

# 찌그러짐이 생길 수 있는 높이 (바닥 이음부 위 ~ 밴드 아래)
DENT_Z = (0.06, 0.82)

# ── 320L 오버팩 (「320L 오버팩 에셋 제원 (추정)」) ──
OP_R_BODY = 680 / 2 * MM         # 몸체 외경 680
OP_R_IN = 338.8 * MM             # 안쪽 반지름 (벽 1.2)
OP_H_BODY = 948 * MM             # 몸체 상단
OP_H_TOTAL = 955 * MM            # 덮개 포함 최상단
OP_R_RING = 696 / 2 * MM         # 보강 링 외경 696, 폭 34
OP_RING_Z = [309 * MM, 639 * MM, 866 * MM]
OP_R_CHIME = 698 / 2 * MM        # 바닥 이음부 외경 698, 폭 21
OP_R_COVER = 695 / 2 * MM        # 덮개 외경 695, 판 1.2 (윗면 955)
OP_COVER_T = 7 * MM              # 덮개 두께(테 포함) 948 → 955
OP_BAND = [(342.5 * MM, -21 * MM), (356.5 * MM, -8 * MM), (339.5 * MM, 7 * MM)]   # 덮개 바닥 기준 (200L 상세 C와 같은 모양)
OP_FLOOR_Z = 10 * MM             # 안쪽 바닥 높이 (1.2mm 판은 뚫릴 수 있어 콜라이더를 10mm로 → 겉모양도 맞춤)
OP_WALL_COL_T = 10 * MM          # 벽 콜라이더 두께 (안쪽 반지름 유지, 바깥으로 키움)
OP_MASS_BODY, OP_MASS_LID = 29.0, 6.0   # 공중량 35 kg = 몸통 29 + 덮개·밴드 6
OP_SRGB = (172, 176, 186)        # #ACB0BA 아연도금
OP_METALLIC, OP_ROUGH = 1.0, 0.35

# 품질
TEX_W, TEX_H = 2048, 1024
TOP_TEX = 1024
LABEL_TEX_W, LABEL_TEX_H = 1200, 800
AROUND = 128                     # 둘레 분할 (찌그러짐이 매끄럽게)
BODY_ROWS = 72
COLLIDER_SIDES = 32
SEED = 7

OUT_USD = "assets_drums_packs.usd"
HERE = os.path.dirname(os.path.abspath(__file__))
TEX_DIR = os.path.join(HERE, "textures")


# ═════════════════════════════════════════
# 1부. 텍스처
# ═════════════════════════════════════════
def blur(img, sigma):
    h, w = img.shape
    fy, fx = np.fft.fftfreq(h)[:, None], np.fft.fftfreq(w)[None, :]
    return np.real(np.fft.ifft2(np.fft.fft2(img) * np.exp(-2 * (math.pi * sigma) ** 2 * (fx ** 2 + fy ** 2))))


def noise(h, w, rng, sigmas=(64, 16, 4), weights=(0.6, 0.3, 0.1)):
    out = np.zeros((h, w))
    for s, wt in zip(sigmas, weights):
        n = blur(rng.standard_normal((h, w)), s)
        out += wt * (n - n.mean()) / (n.std() + 1e-9)
    return (out - out.min()) / (out.max() - out.min() + 1e-9)


def draw_disc(mask, cx, cy, r):
    h, w = mask.shape
    y0, y1 = max(0, int(cy - r - 2)), min(h, int(cy + r + 3))
    if y0 >= y1:
        return
    X, Y = np.meshgrid(np.arange(int(cx - r - 2), int(cx + r + 3)), np.arange(y0, y1))
    val = np.clip(r + 0.5 - np.hypot(X - cx, Y - cy), 0, 1)
    mask[Y, X % w] = np.maximum(mask[Y, X % w], val)


def normal_map(height, strength):
    dx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) / 2
    dy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) / 2
    n = np.stack([-dx * strength, dy * strength, np.ones_like(height)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return ((n * 0.5 + 0.5) * 255).astype(np.uint8)


def save(arr, name, mode):
    path = os.path.join(TEX_DIR, name)
    if mode == "N":
        Image.fromarray(arr, "RGB").save(path)
    else:
        Image.fromarray((np.clip(arr, 0, 1) * 255).astype(np.uint8), mode).save(path)


def painted_steel(h, w, rng_np, rng, wrap=True, srgb=DRUM_SRGB, metallic=METALLIC_BASE, roughness=ROUGH_BASE):
    """도장(또는 도금) 강판 + 긁힘 + (몸통이면) 바닥 쪽 때"""
    var = noise(h, w, rng_np)
    base = np.array(srgb) / 255.0                           # sRGB 값 그대로 (텍스처는 sRGB로 읽음)
    albedo = base * (0.92 + 0.10 * var[..., None])
    rough = roughness + 0.10 * (noise(h, w, rng_np, (32, 8), (0.7, 0.3)) - 0.5)
    metal = np.full((h, w), metallic)
    height = 0.3 * noise(h, w, rng_np, (8, 2), (0.6, 0.4))
    if wrap:
        v = np.linspace(1, 0, h)[:, None]
        d = np.clip((0.15 - v) / 0.15, 0, 1) * 0.30 * (0.6 + 0.4 * var)
        albedo = albedo * (1 - d[..., None]) + np.array([0.25, 0.20, 0.12]) * d[..., None]
        rough = rough + 0.2 * d
    scratch = np.zeros((h, w))
    for _ in range(40 if wrap else 12):
        x, y = rng.uniform(0, w), rng.uniform(0, h)
        if not wrap:
            x, y = rng.uniform(0.2 * w, 0.8 * w), rng.uniform(0.2 * h, 0.8 * h)
        ang = rng.uniform(-0.4, 0.4) + (0 if rng.random() < 0.7 else math.pi / 2)
        for i in range(int(rng.uniform(10, 60))):
            draw_disc(scratch, x + i * math.cos(ang), y + i * math.sin(ang), rng.uniform(0.6, 1.4))
    scratch = np.clip(scratch, 0, 1)
    albedo = albedo * (1 - scratch[..., None]) + np.array([0.55, 0.55, 0.57]) * scratch[..., None]
    rough = rough * (1 - scratch) + 0.35 * scratch
    metal = metal * (1 - scratch) + 1.0 * scratch
    return albedo, rough, metal, normal_map(height - 0.6 * scratch, 4.0)


def find_font():
    for path, idx in FONT_PATHS:
        if os.path.exists(path):
            return path, idx
    return None, None


def fit_font(draw, text, path, idx, max_w, max_h):
    size = int(max_h)
    while size > 8:
        f = ImageFont.truetype(path, size, index=idx)
        l, t, r_, b = draw.textbbox((0, 0), text, font=f)
        if r_ - l <= max_w and b - t <= max_h:
            return f
        size -= 2
    return ImageFont.truetype(path, 8, index=idx)


def draw_trefoil(d, cx, cy, r, color):
    d.ellipse([cx - r * 0.18, cy - r * 0.18, cx + r * 0.18, cy + r * 0.18], fill=color)
    for k in range(3):
        a0, a1 = math.radians(-120 + 120 * k), math.radians(-60 + 120 * k)
        pts = [(cx + r * math.cos(a0 + (a1 - a0) * i / 12), cy + r * math.sin(a0 + (a1 - a0) * i / 12)) for i in range(13)]
        pts += [(cx + r * 0.3 * math.cos(a0 + (a1 - a0) * i / 12), cy + r * 0.3 * math.sin(a0 + (a1 - a0) * i / 12))
                for i in range(12, -1, -1)]
        d.polygon(pts, fill=color)


def make_label_textures(rng_np):
    """라벨 바탕·숫자 그림 + 기본 라벨 + 오버팩 '재검출 필요' 스티커 (label_tex.py 사용)"""
    import sys
    sys.path.insert(0, HERE)
    import label_tex
    path, idx = find_font()
    if path is None:
        need = ["label_base_intermediate.png", "label_base_low.png", "label_digits.png", "op320_sticker_albedo.png"]
        if all(os.path.exists(os.path.join(TEX_DIR, n)) for n in need):
            print("⚠ 한글 글꼴이 없어서 기존 라벨 바탕 그림을 그대로 씀 (설치: sudo apt install fonts-noto-cjk)")
        else:
            raise SystemExit("한글 글꼴이 없음 → sudo apt install fonts-noto-cjk")
    else:
        label_tex.make_bases(TEX_DIR, path, idx)
        label_tex.make_text_sticker(os.path.join(TEX_DIR, "op320_sticker_albedo.png"), [(OP_STICKER_TEXT, 0.95)], path, idx)
    for k in LABEL_TEXT:
        label_tex.compose_label(k, DEFAULT_SERIAL, TEX_DIR).save(os.path.join(TEX_DIR, f"label_{k}_albedo.png"))


def make_textures():
    os.makedirs(TEX_DIR, exist_ok=True)
    rng, rng_np = random.Random(SEED), np.random.default_rng(SEED)
    jobs = {"drum200_body": (TEX_H, TEX_W, True, DRUM_SRGB, METALLIC_BASE, ROUGH_BASE),
            "drum200_top": (TOP_TEX, TOP_TEX, False, DRUM_SRGB, METALLIC_BASE, ROUGH_BASE),
            "op320_body": (TEX_H, TEX_W, True, OP_SRGB, OP_METALLIC, OP_ROUGH),
            "op320_lid": (TOP_TEX, TOP_TEX, False, OP_SRGB, OP_METALLIC, OP_ROUGH)}
    for name, (h, w, wrap, srgb, met, rou) in jobs.items():
        a, r, m, n = painted_steel(h, w, rng_np, rng, wrap, srgb, met, rou)
        save(a, f"{name}_albedo.png", "RGB"); save(r, f"{name}_roughness.png", "L")
        save(m, f"{name}_metallic.png", "L"); save(n, f"{name}_normal.png", "N")
    make_label_textures(rng_np)


# ═════════════════════════════════════════
# 2부. 메시 (회전체 · UV · 노멀)
# ═════════════════════════════════════════
class MeshBuilder:
    def __init__(self):
        self.p, self.n, self.uv, self.side = [], [], [], []
        self.counts, self.idx = [], []

    def _v(self, p, n, uv, side):
        self.p.append(p); self.n.append(n); self.uv.append(uv); self.side.append(side)
        return len(self.p) - 1

    def revolve(self, profile, uv="cyl", side=False, uv_r=None, around=AROUND, uv_h=None):
        """단면 (반경, 높이) 점들을 Z축으로 돌린 회전체 하나 (매끄럽게 이어짐).
        단면은 '바깥면이 오른쪽'이 되도록 아래→바깥→위→안쪽 순서로 줌."""
        prof = np.array(profile, float)
        seg = np.diff(prof, axis=0)
        segn = np.stack([seg[:, 1], -seg[:, 0]], 1)
        segn /= np.linalg.norm(segn, axis=1, keepdims=True)
        vn = np.zeros_like(prof)
        vn[:-1] += segn; vn[1:] += segn
        vn /= np.linalg.norm(vn, axis=1, keepdims=True)
        uv_r = uv_r or BAND_APEX[0]
        grid = []
        for i in range(around + 1):
            t = 2 * math.pi * i / around
            c, s = math.cos(t), math.sin(t)
            col = []
            for (r, z), (nr, nz) in zip(prof, vn):
                if uv == "cyl":
                    tc = (i / around, z / (uv_h or H_TOTAL))
                else:
                    tc = (0.5 + r * c / (2 * uv_r), 0.5 + r * s / (2 * uv_r))
                col.append(self._v((r * c, r * s, z), (nr * c, nr * s, nz), tc, side))
            grid.append(col)
        for i in range(around):
            for j in range(len(prof) - 1):
                self.counts.append(4)
                self.idx += [grid[i][j], grid[i + 1][j], grid[i + 1][j + 1], grid[i][j + 1]]

    def disc(self, r, z, up=True, uv_r=None, around=AROUND):
        uv_r = uv_r or BAND_APEX[0]
        nn = (0, 0, 1) if up else (0, 0, -1)
        c0 = self._v((0, 0, z), nn, (0.5, 0.5), False)
        ring = [self._v((r * math.cos(2 * math.pi * i / around), r * math.sin(2 * math.pi * i / around), z), nn,
                        (0.5 + r * math.cos(2 * math.pi * i / around) / (2 * uv_r),
                         0.5 + r * math.sin(2 * math.pi * i / around) / (2 * uv_r)), False)
                for i in range(around)]
        for i in range(around):
            a, b = ring[i], ring[(i + 1) % around]
            self.counts.append(3)
            self.idx += [c0, a, b] if up else [c0, b, a]

    def box(self, x0, x1, y0, y1, z0, z1):
        """작은 상자 (러그용)"""
        faces = [((1, 0, 0), [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)]),
                 ((-1, 0, 0), [(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)]),
                 ((0, 1, 0), [(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)]),
                 ((0, -1, 0), [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)]),
                 ((0, 0, 1), [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]),
                 ((0, 0, -1), [(x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0)])]
        for n, quad in faces:
            n = np.array(n, float); n /= np.linalg.norm(n)
            ids = [self._v(p, tuple(n), (0.5 + p[0], 0.5 + p[1]), False) for p in quad]
            self.counts.append(4); self.idx += ids

    def define(self, stage, path, with_shape=True):
        mesh = UsdGeom.Mesh.Define(stage, path)
        mesh.CreateFaceVertexCountsAttr(self.counts)
        mesh.CreateFaceVertexIndicesAttr(self.idx)
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateOrientationAttr(UsdGeom.Tokens.rightHanded)
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(self.uv)
        mesh.CreatePointsAttr(); mesh.CreateNormalsAttr(); mesh.CreateExtentAttr()
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        if with_shape:
            P = np.array(self.p, float)
            mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(P.astype(np.float32)))
            mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(np.array(self.n, np.float32)))
            mesh.GetExtentAttr().Set([Gf.Vec3f(*P.min(0)), Gf.Vec3f(*P.max(0))])
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim())
        return mesh


def ring_profile(zc):
    """보강 링 (상세 B): 폭 34, 바깥으로 8 둥글게 튀어나온 단면"""
    pts = []
    for k in range(13):
        t = k / 12
        z = zc - RING_HALF + 2 * RING_HALF * t
        bump = math.sin(math.pi * t) ** 0.7
        pts.append((R_BODY - 0.0005 + (R_RING - R_BODY + 0.0005) * bump, z))
    return pts


def label_patch(radius=None, center_z=None):
    mb = MeshBuilder()
    radius = radius or R_BODY
    center_z = LABEL_CENTER_Z if center_z is None else center_z
    rr = radius + 0.0008
    half = (LABEL_W / 2) / radius
    th0 = math.radians(LABEL_FACE_DEG) - half
    cols, rows = 32, 16
    g = []
    for i in range(cols + 1):
        t = th0 + 2 * half * i / cols
        c, s = math.cos(t), math.sin(t)
        g.append([mb._v((rr * c, rr * s, center_z - LABEL_H / 2 + LABEL_H * j / rows), (c, s, 0),
                        (i / cols, j / rows), False) for j in range(rows + 1)])
    for i in range(cols):
        for j in range(rows):
            mb.counts.append(4)
            mb.idx += [g[i][j], g[i + 1][j], g[i + 1][j + 1], g[i][j + 1]]
    return mb


# ═════════════════════════════════════════
# 3부. 재질
# ═════════════════════════════════════════
def pbr_material(stage, path, prefix, maps=True, roughness=0.75):
    mat = UsdShade.Material.Define(stage, path)
    surf = UsdShade.Shader.Define(stage, path + "/PBR")
    surf.CreateIdAttr("UsdPreviewSurface")
    rd = UsdShade.Shader.Define(stage, path + "/UV")
    rd.CreateIdAttr("UsdPrimvarReader_float2")
    rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    st = rd.CreateOutput("result", Sdf.ValueTypeNames.Float2)

    def tex(name, file, cs, out, typ):
        t = UsdShade.Shader.Define(stage, f"{path}/{name}")
        t.CreateIdAttr("UsdUVTexture")
        t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(f"./textures/{prefix}_{file}.png")
        t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st)
        t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(cs)
        t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        return t, t.CreateOutput(out, typ)

    _, c = tex("AlbedoTex", "albedo", "sRGB", "rgb", Sdf.ValueTypeNames.Float3)
    surf.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(c)
    if maps:
        _, r = tex("RoughnessTex", "roughness", "raw", "r", Sdf.ValueTypeNames.Float)
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(r)
        _, m = tex("MetallicTex", "metallic", "raw", "r", Sdf.ValueTypeNames.Float)
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).ConnectToSource(m)
        nt, n = tex("NormalTex", "normal", "raw", "rgb", Sdf.ValueTypeNames.Float3)
        nt.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
        nt.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
        surf.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(n)
    else:
        surf.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        surf.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), "surface")
    return mat


# ═════════════════════════════════════════
# 4부. 콜라이더 (볼록 조각 6개)
# ═════════════════════════════════════════
def convex_revolve(stage, path, profile):
    """단면을 COLLIDER_SIDES 각으로 돌린 닫힌 볼록 메시 + convexHull 근사"""
    n = COLLIDER_SIDES
    pts, counts, idx = [], [], []
    prof = [p for p in profile if p[0] > 1e-6]                 # 축 위의 점은 윗면/아랫면이 막음
    for i in range(n):
        t = 2 * math.pi * i / n
        for r, z in prof:
            pts.append((r * math.cos(t), r * math.sin(t), z))
    m = len(prof)
    for i in range(n):
        j = (i + 1) % n
        for k in range(m - 1):
            counts.append(4); idx += [i * m + k, j * m + k, j * m + k + 1, i * m + k + 1]
    counts.append(n); idx += [i * m for i in reversed(range(n))]            # 아랫면
    counts.append(n); idx += [i * m + m - 1 for i in range(n)]              # 윗면
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(idx)
    P = np.array(pts)
    mesh.CreateExtentAttr([Gf.Vec3f(*P.min(0)), Gf.Vec3f(*P.max(0))])
    mesh.CreateVisibilityAttr(UsdGeom.Tokens.invisible)          # 화면·카메라에는 안 보임 (물리 계산만)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    return mesh


# ═════════════════════════════════════════
# 5부. 조립
# ═════════════════════════════════════════
def build(stage, root_path="/Drum200L"):
    root = UsdGeom.Xform.Define(stage, root_path)
    root.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(0, 0, 0))
    root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1, 0, 0, 0))
    root.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1, 1, 1))
    rp = root.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(rp)
    mass = UsdPhysics.MassAPI.Apply(rp)
    mass.CreateMassAttr(MASS_DEFAULT)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*COM))                  # 관성(diagonalInertia)은 비워서 자동 계산

    looks = root_path + "/Looks"
    UsdGeom.Scope.Define(stage, looks)
    m_body = pbr_material(stage, looks + "/Body", "drum200_body")
    m_top = pbr_material(stage, looks + "/Top", "drum200_top")
    m_label = {k: pbr_material(stage, f"{looks}/Label_{k}", f"label_{k}", maps=False) for k in LABEL_TEXT}
    phys = UsdShade.Material.Define(stage, looks + "/DrumPhysics")
    pm = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
    pm.CreateStaticFrictionAttr(FRICTION_STATIC)
    pm.CreateDynamicFrictionAttr(FRICTION_DYNAMIC)
    pm.CreateRestitutionAttr(RESTITUTION)

    UsdGeom.Xform.Define(stage, root_path + "/Visual")
    # 몸체 옆면 + 보강 링 (찌그러짐 대상)
    shell = MeshBuilder()
    z0, z1 = H_CHIME - 0.002, Z_BAND_LOW + 0.002
    rows = [(R_BODY, z0 + (z1 - z0) * k / BODY_ROWS) for k in range(BODY_ROWS + 1)]
    shell.revolve(rows, side=True)
    for zc in RING_Z:
        shell.revolve(ring_profile(zc), side=True)
    shell_mesh = shell.define(stage, root_path + "/Visual/Shell")
    UsdShade.MaterialBindingAPI(shell_mesh.GetPrim()).Bind(m_body)

    # 바닥 이음부 + 바닥면
    bottom = MeshBuilder()
    bottom.revolve([(R_CHIME - 0.004, 0.0), (R_CHIME, 0.004), (R_CHIME, H_CHIME - 0.004), (R_BODY - 0.0005, H_CHIME)])
    bottom.disc(R_CHIME - 0.004, 0.0, up=False)
    bottom_mesh = bottom.define(stage, root_path + "/Visual/Bottom")
    UsdShade.MaterialBindingAPI(bottom_mesh.GetPrim()).Bind(m_body)

    # 윗부분: 밴드(V 단면) + 덮개 (상세 C)
    top = MeshBuilder()
    top.revolve([(R_BODY - 0.0005, Z_BAND_LOW), BAND_LOW], uv="plan")             # 밴드 아래 턱
    top.revolve([BAND_LOW, BAND_APEX], uv="plan")                                   # V 아랫다리
    top.revolve([BAND_APEX, BAND_TOP], uv="plan")                                   # V 윗다리
    top.revolve([BAND_TOP, (BAND_TOP[0] - 0.007, GROOVE_TOP_Z)], uv="plan")          # 밴드 안쪽 → 덮개 홈
    top.revolve([(BAND_TOP[0] - 0.007, GROOVE_TOP_Z), (0.262, GROOVE_TOP_Z)], uv="plan")
    top.revolve([(0.262, GROOVE_TOP_Z), (0.250, COVER_PLATE_Z)], uv="plan")          # 오목하게 내려감
    top.disc(0.250, COVER_PLATE_Z, up=True)                                          # 덮개 가운데 판
    top_mesh = top.define(stage, root_path + "/Visual/Top")
    UsdShade.MaterialBindingAPI(top_mesh.GetPrim()).Bind(m_top)

    # 러그 (밴드 볼트 체결부) — 각도는 배치할 때 랜덤
    lug_x = UsdGeom.Xform.Define(stage, root_path + "/Visual/Lug")
    lug_x.AddRotateZOp().Set(0.0)
    lug = MeshBuilder()
    lug.box(BAND_APEX[0] - 0.004, BAND_APEX[0] + 0.012, -0.018, 0.018, 0.858, 0.880)
    lug_mesh = lug.define(stage, root_path + "/Visual/Lug/Mesh")
    UsdShade.MaterialBindingAPI(lug_mesh.GetPrim()).Bind(m_top)

    # 라벨 (강체의 일부라서 드럼과 떨어지지 않음)
    lab = label_patch()
    lab_mesh = lab.define(stage, root_path + "/Label")

    # 콜라이더 6개
    UsdGeom.Xform.Define(stage, root_path + "/Collision")
    convex_revolve(stage, root_path + "/Collision/Body", [(0.2835, 0.0), (0.2835, 0.856)])
    convex_revolve(stage, root_path + "/Collision/Top",
                   [(0, 0.856), (0.286, 0.856), (0.3075, 0.869), (0.283, 0.884), (0, 0.884)])
    convex_revolve(stage, root_path + "/Collision/Chime", [(0.2925, 0.0), (0.2925, 0.021)])
    for k, zc in enumerate(RING_Z, 1):
        convex_revolve(stage, f"{root_path}/Collision/Ring{k}", [(0.2915, zc - RING_HALF), (0.2915, zc + RING_HALF)])
    for c in stage.GetPrimAtPath(root_path + "/Collision").GetChildren():
        UsdShade.MaterialBindingAPI.Apply(c).Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")

    # Variant: 라벨 (재질 + semantic class 라벨)
    vs = rp.GetVariantSets().AddVariantSet("label")
    for k in LABEL_TEXT:
        vs.AddVariant(k); vs.SetVariantSelection(k)
        with vs.GetVariantEditContext():
            UsdShade.MaterialBindingAPI(lab_mesh.GetPrim()).Bind(m_label[k])
            rp.AddAppliedSchema("SemanticsLabelsAPI:class")
            rp.CreateAttribute("semantics:labels:class", Sdf.ValueTypeNames.TokenArray).Set([LABEL_CLASS[k]])
    vs.SetVariantSelection("intermediate")

    # drum_dent.py 가 읽는 정보
    rp.SetCustomDataByKey("drum", {
        "radius": R_BODY, "height": H_TOTAL, "shell": "Visual/Shell",
        "dent_z_min": DENT_Z[0], "dent_z_max": DENT_Z[1],
        "label_face_deg": LABEL_FACE_DEG, "label_center_z": LABEL_CENTER_Z,
        "label_w": LABEL_W, "label_h": LABEL_H,
        "mass_min": MASS_RANGE[0], "mass_max": MASS_RANGE[1], "lug": "Visual/Lug",
    })
    return root


def op_ring_profile(zc):
    pts = []
    for k in range(13):
        t = k / 12
        bump = math.sin(math.pi * t) ** 0.7
        pts.append((OP_R_BODY - 0.0005 + (OP_R_RING - OP_R_BODY + 0.0005) * bump, zc - RING_HALF + 2 * RING_HALF * t))
    return pts


def wall_boxes(stage, path, r_in, thick, z0, z1, n=32):
    """속 빈 통의 벽 콜라이더: 얇은 상자 n개를 둘러 세움 (안쪽 반지름 r_in 유지)"""
    UsdGeom.Xform.Define(stage, path)
    r_mid = r_in + thick / 2
    seg_w = 2 * (r_in + thick) * math.tan(math.pi / n) * 1.05
    for i in range(n):
        t = 2 * math.pi * i / n
        cube = UsdGeom.Cube.Define(stage, f"{path}/Wall_{i:02d}")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(r_mid * math.cos(t), r_mid * math.sin(t), (z0 + z1) / 2))
        xf.AddRotateZOp().Set(math.degrees(t))
        xf.AddScaleOp().Set(Gf.Vec3f(thick, seg_w, z1 - z0))
        cube.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())


def build_overpack(stage, root_path="/Overpack320L"):
    """320L 오버팩: 속이 빈 은색 통 + 따로 움직이는 덮개(밴드 포함). 200L 드럼을 넣는 용도"""
    root = UsdGeom.Xform.Define(stage, root_path)
    root.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(0, 0, 0))
    root.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1, 0, 0, 0))
    root.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1, 1, 1))
    rp = root.GetPrim()
    rp.AddAppliedSchema("SemanticsLabelsAPI:class")
    rp.CreateAttribute("semantics:labels:class", Sdf.ValueTypeNames.TokenArray).Set(["overpack_320l"])

    looks = root_path + "/Looks"
    UsdGeom.Scope.Define(stage, looks)
    m_body = pbr_material(stage, looks + "/Body", "op320_body")
    m_lid = pbr_material(stage, looks + "/Lid", "op320_lid")
    phys = UsdShade.Material.Define(stage, looks + "/OverpackPhysics")
    pm = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
    pm.CreateStaticFrictionAttr(FRICTION_STATIC)
    pm.CreateDynamicFrictionAttr(FRICTION_DYNAMIC)
    pm.CreateRestitutionAttr(RESTITUTION)

    # ── 몸통 (강체) ──
    body = UsdGeom.Xform.Define(stage, root_path + "/Body")
    bp = body.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(bp)
    UsdPhysics.MassAPI.Apply(bp).CreateMassAttr(OP_MASS_BODY)      # 질량 중심·관성은 형상으로 자동 계산
    UsdGeom.Xform.Define(stage, root_path + "/Body/Visual")
    shell = MeshBuilder()
    H = OP_H_TOTAL
    rows = 72
    z0, z1 = H_CHIME - 0.002, OP_H_BODY - 0.010
    shell.revolve([(OP_R_BODY, z0 + (z1 - z0) * k / rows) for k in range(rows + 1)], uv_h=H)   # 바깥 벽
    for zc in OP_RING_Z:
        shell.revolve(op_ring_profile(zc), uv_h=H)                                          # 보강 링
    rim = [(OP_R_BODY, OP_H_BODY - 0.010)]                                                  # 윗 테두리(말린 테)
    for k in range(1, 10):
        a = math.pi * k / 9
        rim.append((OP_R_BODY + 0.004 * math.sin(a) + (OP_R_IN - OP_R_BODY) * (k / 9) ** 3,
                    OP_H_BODY - 0.005 - 0.005 * math.cos(a)))
    shell.revolve(rim, uv_h=H)
    shell.revolve([(OP_R_IN, OP_H_BODY - 0.0005), (OP_R_IN, OP_FLOOR_Z)], uv_h=H)              # 안쪽 벽
    shell.disc(OP_R_IN, OP_FLOOR_Z, up=True, uv_r=OP_R_BODY)                                 # 안쪽 바닥
    shell.revolve([(OP_R_CHIME - 0.004, 0.0), (OP_R_CHIME, 0.004), (OP_R_CHIME, H_CHIME - 0.004),
                   (OP_R_BODY - 0.0005, H_CHIME)], uv_h=H)                                    # 바닥 이음부
    shell.disc(OP_R_CHIME - 0.004, 0.0, up=False, uv_r=OP_R_BODY)                            # 바닥면
    shell_mesh = shell.define(stage, root_path + "/Body/Visual/Shell")
    UsdShade.MaterialBindingAPI(shell_mesh.GetPrim()).Bind(m_body)
    # '재검출 필요' 스티커 (몸통 강체의 일부 → 떨어지지 않음)
    m_sticker = pbr_material(stage, looks + "/Sticker", "op320_sticker", maps=False)
    st_mesh = label_patch(OP_R_BODY, OP_LABEL_CENTER_Z).define(stage, root_path + "/Body/Visual/Sticker")
    UsdShade.MaterialBindingAPI(st_mesh.GetPrim()).Bind(m_sticker)

    UsdGeom.Xform.Define(stage, root_path + "/Body/Collision")
    convex_revolve(stage, root_path + "/Body/Collision/Floor", [(OP_R_CHIME, 0.0), (OP_R_CHIME, OP_FLOOR_Z)])
    wall_boxes(stage, root_path + "/Body/Collision/Walls", OP_R_IN, OP_WALL_COL_T, OP_FLOOR_Z, OP_H_BODY)
    for c in Usd.PrimRange(stage.GetPrimAtPath(root_path + "/Body/Collision")):
        if c.HasAPI(UsdPhysics.CollisionAPI):
            UsdShade.MaterialBindingAPI.Apply(c).Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")

    # ── 덮개 + 밴드 (별도 강체) ── 기준점: 덮개 바닥면 중심
    lid = UsdGeom.Xform.Define(stage, root_path + "/Lid")
    lt = lid.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)          # 값은 Variant에서
    lo = lid.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    lid.AddScaleOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(1, 1, 1))
    lp = lid.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(lp)
    UsdPhysics.MassAPI.Apply(lp).CreateMassAttr(OP_MASS_LID)
    lm = MeshBuilder()
    lm.revolve([(OP_R_COVER, 0.0), (OP_R_COVER, OP_COVER_T)], uv="plan", uv_r=OP_BAND[1][0])   # 덮개 옆 테
    lm.disc(OP_R_COVER, OP_COVER_T, up=True, uv_r=OP_BAND[1][0])                               # 덮개 윗면
    lm.disc(OP_R_COVER, 0.0, up=False, uv_r=OP_BAND[1][0])                                     # 덮개 아랫면
    lm.revolve(OP_BAND, uv="plan", uv_r=OP_BAND[1][0])                                         # 밴드 V 단면
    lid_mesh = lm.define(stage, root_path + "/Lid/Visual")
    UsdShade.MaterialBindingAPI(lid_mesh.GetPrim()).Bind(m_lid)
    UsdGeom.Xform.Define(stage, root_path + "/Lid/Collision")
    convex_revolve(stage, root_path + "/Lid/Collision/Cover", [(OP_BAND[1][0], 0.0), (OP_BAND[1][0], OP_COVER_T)])
    UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(root_path + "/Lid/Collision/Cover")).Bind(
        phys, UsdShade.Tokens.weakerThanDescendants, "physics")

    # Variant: 덮개 상태 (기본: none = 뚜껑 연 상태, 덮개 없음)
    vs = rp.GetVariantSets().AddVariantSet("lid")
    poses = {
        "none": None,
        "side": ((-(OP_R_CHIME + OP_BAND[1][0] + 0.15), 0.0, OP_COVER_T + 0.001), Gf.Quatd(0, 1, 0, 0)),  # 뒤집어서 -X 쪽 옆 바닥에
        "on": ((0.0, 0.0, OP_H_BODY + 0.001), Gf.Quatd(1, 0, 0, 0)),                                  # 닫힘
    }
    for name, pose in poses.items():
        vs.AddVariant(name); vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            if pose is None:
                lp.SetActive(False)
            else:
                lt.Set(Gf.Vec3d(*pose[0]))
                lo.Set(pose[1])
    vs.SetVariantSelection("none")

    rp.SetCustomDataByKey("overpack", {"inner_radius": OP_R_IN, "floor_z": OP_FLOOR_Z, "body_height": OP_H_BODY,
                                       "outer_radius_max": OP_R_CHIME, "mass_body": OP_MASS_BODY, "mass_lid": OP_MASS_LID})
    return root


def write_wrapper(path, prim_name):
    """다른 에셋을 기본으로 보여 주는 작은 파일 (Isaac Sim에 드래그해서 바로 쓰기용)"""
    if os.path.exists(path):
        os.remove(path)
    st = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
    p = st.DefinePrim(f"/{prim_name}")
    p.GetReferences().AddReference(f"./{OUT_USD}", f"/{prim_name}")
    st.SetDefaultPrim(p)
    st.GetRootLayer().Save()


def main():
    print("텍스처 만드는 중...")
    make_textures()
    out = os.path.join(HERE, OUT_USD)
    if os.path.exists(out):
        os.remove(out)
    stage = Usd.Stage.CreateNew(out)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    drum = build(stage)
    build_overpack(stage)
    stage.SetDefaultPrim(drum.GetPrim())            # 이 파일을 드래그하면 200L 드럼이 들어감
    stage.GetRootLayer().Save()
    write_wrapper(os.path.join(HERE, "overpack_320L.usd"), "Overpack320L")   # 이 파일을 드래그하면 320L 오버팩
    print(f"저장 완료: {out}  (+ overpack_320L.usd)")


if __name__ == "__main__":
    main()
