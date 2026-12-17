"""드럼 라벨 판독기 (OpenCV + zxing-cpp)

  1) 라벨 찾기   : 사진에서 하얀 사각형(라벨 후보)을 찾음
  2) 펴서 확대   : 비스듬한 라벨을 정면에서 본 것처럼 펴고 크게 만듦 (원근 변환)
  3) 종류 확인   : 라벨 글자 부분을 미리 저장한 그림(중준위/저준위/재검출 필요)과 비교
  4) 번호 읽기   : 바코드(zxing-cpp) + 아래 숫자(숫자 그림과 비교)  → 일련번호
  5) DB 확인     : 일련번호로 DB를 찾아 라벨 종류와 같은지 → 통과 / 이상 / 재촬영

    T = Templates(textures 폴더)      # 라벨 바탕 · 숫자 그림 (드럼 에셋 isaacsim/scene/assets/drum_overpack_band/textures)
    db = load_db(csv)                  # 'serial,label' 열
    results = read_labels(bgr, T, db)  # 사진 한 장 → 라벨 판독 결과 목록
    draw(bgr, results)                 # 결과를 그린 그림

원본은 isaacsim/scene/assets/drum_overpack_band/label_reader.py 였고, 그 파일은 이제 이것을 다시 내보내고
명령줄 실행(main)과 기준 그림 폴더 찾기(default_tex_dir)만 둡니다.
필요: opencv-python, numpy, (선택) zxing-cpp. DB 파일: 'serial,label' 열이 있는 CSV.
"""
import csv
import os

import cv2
import numpy as np

try:
    import zxingcpp
except ImportError:                 # 바코드 없이 숫자만으로도 동작은 하게
    zxingcpp = None

# ---------------------------------------------------------------- 설정값
LABEL_ASPECT = 1.5                  # 라벨 가로:세로 = 180:120 mm
WARP_W, WARP_H = 720, 480           # 펴서 확대한 라벨 크기 (4 px/mm)
MIN_AREA = 300                      # 이보다 작은 하얀 덩어리는 무시 (px²)
MIN_READ_PX = 150                   # 라벨 가로가 이보다 작으면 "가까이 가서 다시 찍기" 권장
KW, KH, KPAD = 240, 160, 24        # 종류 확인용으로 펼칠 때 크기 (여유 테두리 포함)
LABEL_MIN_SCORE = 0.55              # '라벨처럼 생김' 점수가 이보다 낮으면 라벨이 아님 (표지판 등)
KIND_MARGIN = 0.04                  # '중'과 '저' 점수 차이가 이보다 작으면 종류를 확신하지 않음
SERIAL_DIGITS = 10
DIGIT_MIN_MARGIN = 0.085            # 숫자 판독: 1등과 2등 점수 차이가 이보다 작으면 그 번호를 믿지 않음
Y_HEAD = (0.0, 0.52)                # 라벨에서 '방사성폐기물 / 중준위' 글자가 있는 높이 비율
Y_SERIAL = (0.81, 0.98)             # 일련번호 숫자가 있는 높이 비율
KIND_NAME = {"intermediate": "중준위", "low": "저준위", "recheck": "재검출 필요", "unknown": "판단 불가"}
STATUS_EN = {"PASS": "PASS", "MISMATCH": "MISMATCH", "UNREGISTERED": "UNREGISTERED",
             "RECHECK": "RECHECK", "RETAKE": "RETAKE", "CODE_CONFLICT": "CODE CONFLICT"}
STATUS_COLOR = {"PASS": (60, 200, 60), "MISMATCH": (0, 0, 255), "UNREGISTERED": (0, 0, 255),
                "CODE_CONFLICT": (0, 0, 255), "RECHECK": (0, 165, 255), "RETAKE": (255, 160, 0)}


# ---------------------------------------------------------------- 기준 그림 불러오기
class Templates:
    """textures 폴더의 라벨 바탕 그림·숫자 그림으로 비교용 기준을 만듦"""

    def __init__(self, tex_dir):
        def gray(name):
            p = os.path.join(tex_dir, name)
            im = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
            if im is None:
                raise FileNotFoundError(f"기준 그림이 없음: {p}  (--tex 로 textures 폴더를 지정하세요)")
            return cv2.resize(im, (KW, KH), interpolation=cv2.INTER_AREA)

        base = {k: gray(f"label_base_{k}.png") for k in ("intermediate", "low")}
        sticker = gray("op320_sticker_albedo.png")
        # (가) 라벨처럼 생겼는지: 위쪽 절반(삼각 표지 + '방사성폐기물' + 준위 글자 자리)
        head = (base["intermediate"].astype(np.float32) + base["low"]) / 2
        self.head = self._blur(head[int(0.06 * KH):int(0.50 * KH), int(0.04 * KW):int(0.96 * KW)])
        # (나) 중준위/저준위: 준위 글자의 첫 글자('중' / '저')만 비교
        self.first = {}
        for k, im in base.items():
            band = im[int(0.21 * KH):int(0.50 * KH)]
            ys, xs = np.nonzero(band < 128)
            x0, x1 = xs.min(), xs.max()
            w1 = (x1 - x0) // 3
            self.first[k] = self._blur(band[ys.min():ys.max() + 1, max(0, x0 - 4):x0 + w1 + 4])
        # (다) 320L 스티커: '재검출 필요' 글자
        ys, xs = np.nonzero(sticker[int(0.1 * KH):int(0.9 * KH), int(0.05 * KW):int(0.95 * KW)] < 128)
        y0, x0 = int(0.1 * KH), int(0.05 * KW)
        self.sticker = self._blur(sticker[y0 + ys.min() - 4:y0 + ys.max() + 5, x0 + xs.min() - 4:x0 + xs.max() + 5])

        strip = cv2.imread(os.path.join(tex_dir, "label_digits.png"), cv2.IMREAD_GRAYSCALE)
        if strip is None:
            raise FileNotFoundError("label_digits.png 가 없음")
        gw = strip.shape[1] // 11
        self.digits = []
        for i in range(10):
            g = strip[:, i * gw:(i + 1) * gw]
            ys, xs = np.nonzero(g > 100)
            self.digits.append(self._norm_glyph(g[ys.min():ys.max() + 1, xs.min():xs.max() + 1]))

    @staticmethod
    def _blur(img):
        return cv2.GaussianBlur(np.asarray(img, np.float32), (0, 0), 1.0)

    @staticmethod
    def _norm_glyph(g):
        g = cv2.resize(g, (24, 36), interpolation=cv2.INTER_AREA).astype(np.float32)
        g -= g.mean()
        return g / (np.linalg.norm(g) + 1e-6)


def match_best(img, tpl, fast=False):
    """tpl 을 가로·세로 크기를 조금씩 바꿔 가며 img 안에서 찾음 → 가장 닮은 점수 (-1 ~ 1)
    (라벨이 원통에 붙어 있어 가로로 눌려 보이거나, 테두리를 조금 어긋나게 찾아도 되게)"""
    best = -1.0
    for sx in ((0.8, 1.0) if fast else (0.75, 0.85, 0.95, 1.05)):
        for sy in ((1.0,) if fast else (0.9, 1.0, 1.1)):
            t = cv2.resize(tpl, None, fx=sx, fy=sy, interpolation=cv2.INTER_AREA)
            if t.shape[0] >= img.shape[0] or t.shape[1] >= img.shape[1]:
                continue
            best = max(best, float(cv2.matchTemplate(img, t, cv2.TM_CCOEFF_NORMED).max()))
    return best


def _ncc(a, b):
    """두 그림이 얼마나 닮았는지 (-1 ~ 1)"""
    a = a - a.mean()
    b = b - b.mean()
    return float((a * b).sum() / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-6))


# ---------------------------------------------------------------- 1) 라벨 후보 찾기
def find_candidates(bgr):
    """하얀(채도 낮고 밝은) 영역 + 밝기 경계로 사각형 후보를 찾음 → 꼭짓점 4개 목록"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    masks = []
    # (가) 하얀 영역: 노란 드럼 위 라벨용
    white = ((hsv[..., 1] < 60) & (hsv[..., 2] > 100)).astype(np.uint8) * 255
    masks.append(cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)))
    # (나) 밝기 경계: 은색 오버팩 위 스티커처럼 주변도 하얀 경우용
    edges = cv2.Canny(cv2.GaussianBlur(gray, (3, 3), 0), 40, 120)
    masks.append(cv2.dilate(edges, np.ones((3, 3), np.uint8)))

    quads = []
    for mi, m in enumerate(masks):
        mode = cv2.RETR_EXTERNAL if mi == 0 else cv2.RETR_LIST
        contours, _ = cv2.findContours(m, mode, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < MIN_AREA:
                continue
            rect = cv2.minAreaRect(c)
            (w, h) = rect[1]
            if w < 12 or h < 12:
                continue
            q = corner4(c, rect)
            qa = cv2.contourArea(q)
            fill = area / (qa + 1e-6)               # 윤곽이 꼭짓점 4개 도형을 얼마나 채우는지
            sides = [np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4)]
            ratio = max(sides) / (min(sides) + 1e-6)
            if not 0.75 <= fill <= 1.25 or ratio > 3.5 or not cv2.isContourConvex(q.reshape(-1, 1, 2)):
                continue                            # 사각형(평행사변형 포함)에 가깝고 너무 길쭉하지 않은 것만
            quads.append(q)
    return quads


def corner4(contour, rect):
    """윤곽선 → 꼭짓점 4개. 비스듬히 보여 평행사변형이 된 라벨도 모서리를 따라가게"""
    hull = cv2.convexHull(contour)
    peri = cv2.arcLength(hull, True)
    for eps in (0.02, 0.03, 0.04, 0.05, 0.06, 0.08):
        ap = cv2.approxPolyDP(hull, eps * peri, True)
        if len(ap) == 4:
            return ap.reshape(4, 2).astype(np.float32)
    return cv2.boxPoints(rect).astype(np.float32)


def refine_quad(bgr, quad):
    """찾은 사각형 주변을 조금 넓게 잘라, 그 안에서 '채도가 낮은(하얀) 부분'의 바깥 윤곽을 다시 찾음
    → 라벨 가장자리까지 정확히 (노란 드럼 위 라벨용. 은색 오버팩 스티커는 그대로 둠)"""
    x, y, w, h = cv2.boundingRect(quad.astype(np.int32))
    m = int(0.12 * max(w, h)) + 2
    H, W = bgr.shape[:2]
    x0, y0, x1, y1 = max(0, x - m), max(0, y - m), min(W, x + w + m), min(H, y + h + m)
    sat = cv2.cvtColor(bgr[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)[..., 1]
    if sat.size == 0 or np.percentile(sat, 90) < 80:          # 주변에 노란색이 별로 없음 → 그대로
        return quad, None
    t, low = cv2.threshold(sat, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    low = cv2.morphologyEx(low, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(low, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        return quad, None
    c = max(cs, key=cv2.contourArea)
    a0 = cv2.contourArea(quad.astype(np.float32))
    if not 0.6 * a0 <= cv2.contourArea(c) <= 1.8 * a0:
        return quad, None
    q = corner4(c, cv2.minAreaRect(c))
    off = np.array([x0, y0], np.float32)
    return q + off, c.reshape(-1, 2).astype(np.float32) + off


# 라벨이 붙은 원통: 반지름 283.5 mm, 라벨 가로 180 mm → 라벨 양 끝이 원통 중심에서 이루는 반각
LABEL_HALF_ANGLE = 0.09 / 0.2835


def unwrap_cylinder(gray, quad_ordered, contour):
    """원통에 휘어 붙은 라벨을 평평하게 펴기 (멀리서 본다고 보고 계산)

    원통 위 점 (각도 θ, 높이 z) 은 화면에서  C + A·cosθ + B·sinθ + D·z  에 찍힘.
    네 모서리와 위·아래 가장자리 가운데 점(가장자리가 현(弦)에서 가장 많이 휜 곳)으로 C, A, B, D 를 구하고
    펼친 그림의 각 칸이 화면 어디인지 계산해서 옮겨 그림 (cv2.remap).  실패하면 None."""
    if contour is None or len(contour) < 20:
        return None
    TL, TR, BR, BL = quad_ordered
    a, h = LABEL_HALF_ANGLE, 0.06
    sa, ca = np.sin(a), np.cos(a)
    M = (TL + TR + BR + BL) / 4                      # = C + A·cosα
    B = ((TR - TL) + (BR - BL)) / (4 * sa)
    D = ((TL - BL) + (TR - BR)) / (4 * h)

    def arc_mid(P, Q):
        """P→Q 가장자리의 윤곽점 중 현 PQ에서 가장 멀리 휜 점"""
        d = Q - P
        L = np.linalg.norm(d) + 1e-6
        t = (contour - P) @ d / L ** 2
        n = np.array([-d[1], d[0]]) / L
        dist = (contour - P) @ n
        other = (BL + BR) / 2 if P is TL else (TL + TR) / 2   # 반대쪽 가장자리 쪽으로 너무 들어간 점 제외
        near = np.abs(dist) < 0.25 * np.linalg.norm(other - (P + Q) / 2)
        sel = (t > 0.15) & (t < 0.85) & near
        if sel.sum() < 3:
            return None
        k = np.argmax(np.abs(dist[sel]))
        return contour[sel][k]

    mt, mb = arc_mid(TL, TR), arc_mid(BL, BR)
    if mt is None or mb is None:
        return None
    N = (mt + mb) / 2                                # = C + A
    A = (N - M) / (1 - ca)
    if np.linalg.norm(A) > 3 * np.linalg.norm(B):
        return None                                  # 계산이 이상함 → 그냥 평면으로 펴기
    C = M - A * ca
    u = np.linspace(-a, a, WARP_W, dtype=np.float32)
    v = np.linspace(h, -h, WARP_H, dtype=np.float32)
    th, zz = np.meshgrid(u, v)
    mx = C[0] + A[0] * np.cos(th) + B[0] * np.sin(th) + D[0] * zz
    my = C[1] + A[1] * np.cos(th) + B[1] * np.sin(th) + D[1] * zz
    return cv2.remap(gray, mx.astype(np.float32), my.astype(np.float32), cv2.INTER_CUBIC,
                     borderMode=cv2.BORDER_REPLICATE)


def _order(pts):
    """꼭짓점 순서: 왼쪽 위, 오른쪽 위, 오른쪽 아래, 왼쪽 아래"""
    s, d = pts.sum(1), np.diff(pts, axis=1).ravel()
    return np.array([pts[s.argmin()], pts[d.argmin()], pts[s.argmax()], pts[d.argmax()]], np.float32)


# ---------------------------------------------------------------- 2) 펴서 확대 + 3) 종류 확인
def warp(gray, quad, rot=0, size=(WARP_W, WARP_H), pad=0):
    """사각형을 정면 그림으로 펼침 (pad = 둘레 여유). rot=0~3 은 90°씩 돌린 경우 (쓰러진 드럼 대비)"""
    w, h = size
    q = np.roll(_order(quad), -rot, axis=0)
    dst = np.array([[pad, pad], [pad + w - 1, pad], [pad + w - 1, pad + h - 1], [pad, pad + h - 1]], np.float32)
    M = cv2.getPerspectiveTransform(q, dst)
    return cv2.warpPerspective(gray, M, (w + 2 * pad, h + 2 * pad), flags=cv2.INTER_CUBIC,
                               borderMode=cv2.BORDER_REPLICATE)


def classify_kind(gray, quad, rot, T, coarse=False):
    """→ (종류, 라벨 닮음 점수, 자세한 점수). 종류: intermediate / low / recheck / unknown
    coarse=True 면 '라벨처럼 생겼는지'만 빠르게 보고 중/저는 구분하지 않음"""
    img = Templates._blur(warp(gray, quad, rot, (KW, KH), KPAD))
    top = img[: KPAD + int(0.58 * KH)]
    head = match_best(top, T.head, coarse)
    stk = match_best(img, T.sticker, coarse)
    sc = {"label": round(head, 3), "sticker": round(stk, 3)}
    if stk > head:
        return "recheck", stk, sc
    if coarse:
        return "label", head, sc
    band = img[KPAD + int(0.15 * KH): KPAD + int(0.56 * KH)]
    si, sl = match_best(band, T.first["intermediate"]), match_best(band, T.first["low"])
    sc.update(first_int=round(si, 3), first_low=round(sl, 3))
    if abs(si - sl) < KIND_MARGIN:
        return "unknown", head, sc
    return ("intermediate" if si > sl else "low"), head, sc


# ---------------------------------------------------------------- 4) 번호 읽기
def barcode_bands(image):
    """휘거나 눌린 라벨의 바코드 높이별 띠를 독립적으로 읽습니다. 화소 수는 바꾸지 않습니다.

    평면/원통 보정 후에도 막대가 휘어 있으면 전체 높이 평균이 막대를 섞습니다.
    얇은 가로 띠를 반복해 막대의 한 단면을 복원하고 양옆 quiet zone을 보존합니다.
    """
    if image is None or image.size == 0:
        return
    h, w = image.shape[:2]
    for lo, hi in ((0.50, 0.84), (0.56, 0.78)):
        band = image[int(lo*h):int(hi*h)]
        if band.size:
            pad = max(12, w // 10)
            yield cv2.copyMakeBorder(band, 12, 12, pad, pad, cv2.BORDER_CONSTANT, value=255)
    for y in (0.58, 0.64, 0.70, 0.76):
        mid = int(y*h)
        strip = image[max(0, mid-2):min(h, mid+3)]
        if strip.size:
            profile = np.median(strip, axis=0).astype(np.uint8)
            band = np.tile(profile, (40, 1))
            yield cv2.copyMakeBorder(band, 10, 10, max(12,w//10), max(12,w//10), cv2.BORDER_CONSTANT, value=255)


def read_barcode(gray, quad, label_img, flat=None):
    """바코드 → 숫자 10자리 문자열 (못 읽으면 None). 원본 잘라낸 것 → 펼친 것 → 2배 확대 순서로 시도"""
    if zxingcpp is None:
        return None
    x, y, w, h = cv2.boundingRect(quad.astype(np.int32))
    pad = int(0.15 * max(w, h))
    crop = gray[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad]
    tries = [crop, flat, label_img]
    if crop.size:
        tries.append(cv2.resize(crop, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC))
    # 바코드 칸이 작을 때: 주변을 넓게 포함해서 2배·3배로 키우면 zxing 이 더 잘 읽음 (Isaac Sim 사진으로 확인)
    pad = int(0.8 * max(w, h))
    wide = gray[max(0, y - pad):y + h + pad, max(0, x - pad):x + w + pad]
    if wide.size:
        tries += [cv2.resize(wide, None, fx=f, fy=f, interpolation=cv2.INTER_CUBIC) for f in (2, 3)]
    for img in tries:
        if img is None or img.size == 0:
            continue
        for r in zxingcpp.read_barcodes(img, formats=zxingcpp.BarcodeFormat.Code128):
            t = r.text.strip()
            if t.isdigit() and len(t) == SERIAL_DIGITS:
                return t
    # 기존 경로가 실패한 경우에만 좁은 띠·국소 대비 보정으로 재시도합니다.
    clahe = None
    for source in (flat, label_img):
        for band in barcode_bands(source):
            if clahe is None:
                clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 2))
            for candidate in (band, clahe.apply(band)):
                for result in zxingcpp.read_barcodes(candidate, formats=zxingcpp.BarcodeFormat.Code128):
                    text = result.text.strip()
                    if text.isdigit() and len(text) == SERIAL_DIGITS:
                        return text
    return None


def read_digits(label_img, T):
    """펼친 라벨 아래쪽 숫자 → (10자리 문자열 또는 None, 가장 낮은 닮음 점수)

    라벨 번호는 'XXXX-XXXXXX' 11칸이 같은 간격으로 찍혀 있음.
    1) 아래쪽 넓은 띠에서 높이가 비슷한 글자 덩어리들이 한 줄로 놓인 곳을 찾고
    2) 그 줄의 왼쪽 끝~오른쪽 끝을 11칸으로 나눠 (흐려서 글자끼리 붙어 있어도 됨)
    3) 칸마다 숫자 그림 10개와 비교해 가장 닮은 숫자를 고름 (5번째 칸 '-' 은 건너뜀)"""
    y0 = int(0.66 * WARP_H)
    x_off = int(0.04 * WARP_W)
    strip = label_img[y0:, x_off:WARP_W - x_off]
    # 주변 밝기에 맞춰 흑백으로 (조명 때문에 라벨 한쪽이 어두워도 되게)
    bw = cv2.adaptiveThreshold(strip, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, cv2.THRESH_BINARY_INV,
                               int(0.2 * WARP_H) | 1, 12)
    n, _, stats, _ = cv2.connectedComponentsWithStats(bw)
    comps = [stats[i, :4] for i in range(1, n)
             if 0.035 * WARP_H <= stats[i, 3] <= 0.16 * WARP_H and stats[i, 2] <= 5 * stats[i, 3]]
    best = None
    for c in comps:
        cy, ch = c[1] + c[3] / 2, c[3]
        row = [d for d in comps if abs(d[3] - ch) <= 0.2 * ch and abs(d[1] + d[3] / 2 - cy) <= 0.3 * ch]
        if len(row) < 3:
            continue
        L = min(d[0] for d in row)
        R = max(d[0] + d[2] for d in row)
        h = float(np.median([d[3] for d in row]))
        if not 5.5 * h <= R - L <= 11.5 * h:          # 번호 한 줄 길이 ≈ 글자 높이의 8.8배
            continue
        if best is None or cy > best[0]:               # 조건 맞는 줄 중 가장 아래 줄
            best = (cy, L, R, h, row)
    if best is None:
        return None, 0.0
    cy, L, R, h, row = best
    top = int(min(d[1] for d in row))
    bot = int(max(d[1] + d[3] for d in row))
    # 흐려서 붙은 글자 덩어리는 글자 폭에 맞춰 똑같이 나눔 (예: '000' 이 한 덩어리 → 3칸)
    row = sorted(row, key=lambda d: d[0])
    singles = [d[2] for d in row if d[2] < 1.0 * d[3]]
    boxes = []
    if singles:
        ws, gap = float(np.median(singles)), 0.15 * h
        for x, y, w, hh in row:
            k = max(1, int(round((w + gap) / (ws + gap))))
            for j in range(k):
                boxes.append((int(x + j * w / k), y, int(np.ceil(w / k)), hh))
    if len(boxes) == SERIAL_DIGITS:
        cells = [bw[y:y + hh, x:x + w] for x, y, w, hh in boxes]
    else:
        # 흐려서 붙은 글자가 있으면 줄 길이를 11칸으로 나눔 (글꼴 기준: 줄 길이 = 10.8칸)
        pitch = (R - L) / 10.8
        cells = []
        for i in range(11):
            if i == 4:
                continue                                # '-'
            cx = L + 0.4 * pitch + i * pitch
            x0, x1 = int(round(cx - 0.45 * pitch)), int(round(cx + 0.45 * pitch))
            cells.append(bw[top:bot, max(0, x0):x1])
    out, conf = "", 1.0
    for cell in cells:
        ys, xs = np.nonzero(cell)
        if len(xs) < 5:
            return None, 0.0
        g = Templates._norm_glyph(cell[ys.min():ys.max() + 1, xs.min():xs.max() + 1])
        sims = sorted(((float((g * t).sum()), k) for k, t in enumerate(T.digits)), reverse=True)
        out += str(sims[0][1])
        conf = min(conf, sims[0][0] - sims[1][0])      # 1등과 2등 숫자의 점수 차이 (클수록 확실)
    return out, conf


# ---------------------------------------------------------------- 5) DB 확인
def load_db(path):
    """반입 목록 csv (serial, label) -> {일련번호: 라벨 종류}."""
    with open(path, encoding="utf-8") as f:
        return db_from_rows((row["serial"], row["label"]) for row in csv.DictReader(f))


def db_from_rows(rows):
    """(일련번호, 라벨 종류) 들 -> {일련번호 (SERIAL_DIGITS 자리): 라벨 종류}. ROS 2 로 받은 반입 목록에 씁니다."""
    return {str(serial).strip().zfill(SERIAL_DIGITS): str(label).strip() for serial, label in rows}


def decide(kind, barcode, digits, db, label_px):
    """판정 → (상태, 일련번호, 설명)"""
    if kind == "recheck":
        return "RECHECK", None, "오버팩 '재검출 필요' 스티커"
    if barcode and digits and barcode != digits:
        return "CODE_CONFLICT", barcode, f"바코드({barcode})와 숫자({digits})가 다름"
    serial = barcode or digits
    if serial is None:
        why = f"라벨이 작음 ({label_px:.0f}px) → 가까이 가서 다시 찍기" if label_px < MIN_READ_PX else "번호를 읽지 못함 → 다시 찍기"
        return "RETAKE", None, why
    if serial not in db:
        return "UNREGISTERED", serial, "DB에 없는 번호"
    if kind == "unknown":
        return "RETAKE", serial, "중준위/저준위 글자가 애매함 → 다시 찍기"
    if db[serial] != kind:
        return "MISMATCH", serial, f"DB={KIND_NAME.get(db[serial], db[serial])}, 라벨={KIND_NAME[kind]}"
    return "PASS", serial, f"{KIND_NAME[kind]} 확인"


# ---------------------------------------------------------------- 전체
def _iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    return inter / (aw * ah + bw * bh - inter + 1e-6)


def _center_in(a, b):
    """a 의 가운데가 b 안에 있거나, b 의 가운데가 a 안에 있으면 같은 라벨로 봄"""
    def inside(p, q):
        cx, cy = p[0] + p[2] / 2, p[1] + p[3] / 2
        return q[0] <= cx <= q[0] + q[2] and q[1] <= cy <= q[1] + q[3]
    return inside(a, b) or inside(b, a)


def read_labels(bgr, T, db):
    """사진 한 장 → 라벨 판독 결과 목록"""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    found = []
    cands = []
    for q in find_candidates(bgr):                 # 거의 같은 사각형이 여러 번 나오면 하나만
        b = cv2.boundingRect(q.astype(np.int32))
        if all(_iou(b, cv2.boundingRect(c.astype(np.int32))) < 0.95 for c in cands):
            cands.append(q)
    for quad in cands:
        # 라벨이 돌아가 있어도 되게 4방향 모두 빠르게 비교 → 가장 닮은 방향만 자세히
        rot = max(range(4), key=lambda r: classify_kind(gray, quad, r, T, coarse=True)[1])
        kind, score, sc = classify_kind(gray, quad, rot, T)
        if score < LABEL_MIN_SCORE:
            continue                               # 라벨처럼 안 생김 (표지판, 바닥 등)
        best = (kind, score, sc, rot)
        found.append(dict(quad=quad, kind=best[0], score=best[1], scores=best[2], rot=best[3],
                          img=warp(gray, quad, best[3]), box=cv2.boundingRect(quad.astype(np.int32))))
    # 같은 라벨이 여러 번 찾아졌으면 점수 가장 높은 것만
    found.sort(key=lambda f: -f["score"])
    keep = []
    for f in found:
        if all(_iou(f["box"], k["box"]) < 0.3 and not _center_in(f["box"], k["box"]) for k in keep):
            keep.append(f)

    results = []
    for f in keep:
        f["flat"] = None
        if f["kind"] != "recheck":
            rq, contour = refine_quad(bgr, f["quad"])
            if rq is not f["quad"]:
                # 다시 찾은 윤곽이 원래 사각형과 순서가 다를 수 있어 4방향 중 가장 닮은 방향을 다시 고름
                rot = max(range(4), key=lambda r: classify_kind(gray, rq, r, T, coarse=True)[1])
                f["quad"], f["rot"], f["img"] = rq, rot, warp(gray, rq, rot)
            f["flat"] = unwrap_cylinder(gray, np.roll(_order(f["quad"]), -f["rot"], axis=0), contour)
        q = np.roll(_order(f["quad"]), -f["rot"], axis=0)
        label_px = float(np.linalg.norm(q[1] - q[0]))          # 라벨 가로가 화면에서 몇 px인지
        barcode, digits, dscore = None, None, 0.0
        if f["kind"] != "recheck":
            barcode = read_barcode(gray, f["quad"], f["img"], f["flat"])
            # 원통을 편 그림 → 평면으로 편 그림 순서로 숫자 읽기 (확실한 쪽 사용)
            reads = []
            for img in (f["flat"], f["img"]):
                if img is None:
                    continue
                d, sc = read_digits(img, T)
                if d is not None and sc >= DIGIT_MIN_MARGIN:        # 숫자 모양이 애매하면 믿지 않음
                    reads.append((d, sc))
            # 두 가지로 편 그림(원통 펴기 / 평면 펴기) 모두에서 읽혔고, 둘이 같을 때만 믿음
            if len(reads) == 2 and reads[0][0] == reads[1][0]:
                digits, dscore = max(reads, key=lambda x: x[1])
        status, serial, why = decide(f["kind"], barcode, digits, db, label_px)
        results.append(dict(status=status, serial=serial, kind=f["kind"], kind_score=round(f["score"], 3),
                            scores=f["scores"],
                            barcode=barcode, digits=digits, label_px=round(label_px, 1), reason=why,
                            box=[int(v) for v in f["box"]], quad=[[round(float(a), 1), round(float(b), 1)] for a, b in q],
                            _img=f["flat"] if f["flat"] is not None else f["img"]))
    return results


def draw(bgr, results):
    out = bgr.copy()
    for r in results:
        c = STATUS_COLOR[r["status"]]
        cv2.polylines(out, [np.array(r["quad"], np.int32)], True, c, 2)
        x, y = r["box"][0], r["box"][1]
        txt = f"{STATUS_EN[r['status']]} {r['serial'] or ''}".strip()
        cv2.putText(out, txt, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(out, txt, (x, max(14, y - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 1)
    return out
