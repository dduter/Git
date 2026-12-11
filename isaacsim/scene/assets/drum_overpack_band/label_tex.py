"""
드럼 라벨 그림 만들기: 중준위/저준위 글자 + Code128 바코드 + 일련번호

- 에셋을 만들 때(make_drum_assets.py): make_bases() 로 '바탕 그림'(머리글·표지·준위 글자)과
  '숫자 그림'(0~9, -)을 textures/ 에 저장해 둠 (이때만 한글 글꼴 필요)
- 드럼을 배치할 때(drum_dent.py): compose_label() 이 바탕 + 바코드 + 일련번호를 합쳐서
  드럼마다 다른 라벨 그림을 만듦 (글꼴 필요 없음 → Isaac Sim 컴퓨터에서도 그대로 동작)

일련번호: 숫자 10자리 (예: 2026000123). 바코드는 Code128(숫자 전용 C 모드)로 같은 번호를 담음.
라벨에는 읽기 쉽게 '2026-000123' 처럼 표시.
"""
import os

from PIL import Image, ImageDraw, ImageFont

LABEL_PX = (1440, 960)          # 라벨 그림 크기 (180 x 120 mm → 8 px/mm)
SERIAL_DIGITS = 10
LEVEL_TEXT = {"intermediate": "중준위", "low": "저준위"}
HEADER = "방사성폐기물"

# 화면 배치 (라벨 높이 대비 비율)
Y_HEADER = (0.04, 0.20)
Y_LEVEL = (0.21, 0.50)
Y_BARCODE = (0.53, 0.82)
Y_SERIAL = (0.83, 0.96)

# Code128 막대 폭 표 (값 0~106, 각 6개 = 막대/공백 번갈아, 정지 기호만 7개)
_C128 = ("212222 222122 222221 121223 121322 131222 122213 122312 132212 221213 221312 231212 112232 "
         "122132 122231 113222 123122 123221 223211 221132 221231 213212 223112 312131 311222 321122 "
         "321221 312212 322112 322211 212123 212321 232121 111323 131123 131321 112313 132113 132311 "
         "211313 231113 231311 112133 112331 132131 113123 113321 133121 313121 211331 231131 213113 "
         "213311 213131 311123 311321 331121 312113 312311 332111 314111 221411 431111 111224 111422 "
         "121124 121421 141122 141221 112214 112412 122114 122411 142112 142211 241211 221114 413111 "
         "241112 134111 111242 121142 121241 114212 124112 124211 411212 421112 421211 212141 214121 "
         "412121 111143 111341 131141 114113 114311 411113 411311 113141 114131 311141 411131 211412 "
         "211214 211232 2331112").split()
assert len(_C128) == 107 and all(sum(map(int, p)) == 11 for p in _C128[:106]) and sum(map(int, _C128[106])) == 13


def code128c(digits):
    """숫자 문자열(짝수 자리) → 막대/공백 폭 목록 (막대부터 시작)"""
    if not digits.isdigit() or len(digits) % 2:
        raise ValueError("Code128 C 모드는 짝수 자리 숫자만 가능")
    values = [105] + [int(digits[i:i + 2]) for i in range(0, len(digits), 2)]
    check = (values[0] + sum(i * v for i, v in enumerate(values[1:], 1))) % 103
    widths = []
    for v in values + [check, 106]:
        widths += [int(c) for c in _C128[v]]
    return widths


def format_serial(serial):
    s = str(serial).zfill(SERIAL_DIGITS)
    return f"{s[:4]}-{s[4:]}"


def _fit(draw, text, font_path, idx, max_w, max_h):
    size = int(max_h)
    while size > 8:
        f = ImageFont.truetype(font_path, size, index=idx)
        l, t, r, b = draw.textbbox((0, 0), text, font=f)
        if r - l <= max_w and b - t <= max_h:
            return f
        size -= 2
    return ImageFont.truetype(font_path, 8, index=idx)


def _trefoil(d, cx, cy, r, color):
    import math
    d.ellipse([cx - r * 0.18, cy - r * 0.18, cx + r * 0.18, cy + r * 0.18], fill=color)
    for k in range(3):
        a0, a1 = math.radians(-120 + 120 * k), math.radians(-60 + 120 * k)
        pts = [(cx + r * math.cos(a0 + (a1 - a0) * i / 12), cy + r * math.sin(a0 + (a1 - a0) * i / 12)) for i in range(13)]
        pts += [(cx + 0.3 * r * math.cos(a0 + (a1 - a0) * i / 12), cy + 0.3 * r * math.sin(a0 + (a1 - a0) * i / 12))
                for i in range(12, -1, -1)]
        d.polygon(pts, fill=color)


def make_bases(tex_dir, font_path, font_idx, paper_noise=None):
    """에셋 생성 때 한 번: 준위별 바탕 그림 + 숫자 그림 저장"""
    W, H = LABEL_PX
    black = (20, 20, 20)
    for level, text in LEVEL_TEXT.items():
        img = Image.new("RGB", (W, H), (240, 240, 236))
        if paper_noise is not None:
            img = Image.fromarray(paper_noise)
        d = ImageDraw.Draw(img)
        m = int(0.03 * H)
        d.rectangle([m, m, W - m, H - m], outline=black, width=int(0.010 * H))
        hy0, hy1 = int(Y_HEADER[0] * H), int(Y_HEADER[1] * H)
        _trefoil(d, int(0.10 * W), (hy0 + hy1) // 2, int(0.42 * (hy1 - hy0)), black)
        f = _fit(d, HEADER, font_path, font_idx, 0.70 * W, 0.75 * (hy1 - hy0))
        d.text((int(0.56 * W), (hy0 + hy1) // 2), HEADER, font=f, fill=black, anchor="mm")
        d.line([m, hy1, W - m, hy1], fill=black, width=int(0.006 * H))
        ly0, ly1 = int(Y_LEVEL[0] * H), int(Y_LEVEL[1] * H)
        f = _fit(d, text, font_path, font_idx, 0.80 * W, 0.92 * (ly1 - ly0))
        d.text((W // 2, (ly0 + ly1) // 2), text, font=f, fill=black, anchor="mm")
        img.save(os.path.join(tex_dir, f"label_base_{level}.png"))
    # 숫자 그림 (0~9, -) — 일련번호를 글꼴 없이 쓰기 위함
    sh = int((Y_SERIAL[1] - Y_SERIAL[0]) * H)
    probe = ImageDraw.Draw(Image.new("L", (10, 10)))
    f = _fit(probe, "0000-000000", font_path, font_idx, 0.62 * W, 0.9 * sh)
    glyphs = "0123456789-"
    gw = max(probe.textbbox((0, 0), g, font=f)[2] for g in glyphs) + 4
    strip = Image.new("L", (gw * len(glyphs), sh), 0)
    sd = ImageDraw.Draw(strip)
    for i, g in enumerate(glyphs):
        sd.text((i * gw + gw // 2, sh // 2), g, font=f, fill=255, anchor="mm")
    strip.save(os.path.join(tex_dir, "label_digits.png"))


def compose_label(level, serial, tex_dir):
    """준위 + 일련번호 → 라벨 그림 (PIL Image). 바탕/숫자 그림은 tex_dir 에서 읽음"""
    base = Image.open(os.path.join(tex_dir, f"label_base_{level}.png")).convert("RGB")
    W, H = base.size
    d = ImageDraw.Draw(base)
    digits = str(serial).zfill(SERIAL_DIGITS)
    # 바코드 (앞뒤로 10모듈 여백)
    widths = code128c(digits)
    modules = sum(widths) + 20
    mod = int(0.86 * W / modules)
    x = (W - modules * mod) // 2 + 10 * mod
    by0, by1 = int(Y_BARCODE[0] * H), int(Y_BARCODE[1] * H)
    for i, w in enumerate(widths):
        if i % 2 == 0:
            d.rectangle([x, by0, x + w * mod - 1, by1], fill=(10, 10, 10))
        x += w * mod
    # 일련번호 글자
    strip = Image.open(os.path.join(tex_dir, "label_digits.png")).convert("L")
    glyphs = "0123456789-"
    gw = strip.width // len(glyphs)
    text = format_serial(digits)
    tw = gw * len(text)
    sx = (W - tw) // 2
    sy = int(Y_SERIAL[0] * H)
    for i, ch in enumerate(text):
        g = strip.crop((glyphs.index(ch) * gw, 0, (glyphs.index(ch) + 1) * gw, strip.height))
        base.paste((15, 15, 15), (sx + i * gw, sy), g)
    return base


def make_text_sticker(path, lines, font_path, font_idx, size=LABEL_PX, border=True):
    """글자만 있는 스티커 (예: 320L 오버팩의 '재검출 필요')"""
    W, H = size
    img = Image.new("RGB", (W, H), (240, 240, 236))
    d = ImageDraw.Draw(img)
    black = (20, 20, 20)
    m = int(0.03 * H)
    if border:
        d.rectangle([m, m, W - m, H - m], outline=black, width=int(0.010 * H))
    n = len(lines)
    for i, (text, scale) in enumerate(lines):
        y0, y1 = int(H * (0.08 + 0.84 * i / n)), int(H * (0.08 + 0.84 * (i + 1) / n))
        f = _fit(d, text, font_path, font_idx, 0.86 * W, scale * (y1 - y0))
        d.text((W // 2, (y0 + y1) // 2), text, font=f, fill=black, anchor="mm")
    img.save(path)
