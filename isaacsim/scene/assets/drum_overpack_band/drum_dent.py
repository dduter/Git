"""
드럼 찌그러뜨리기 함수 모음  (Isaac Sim 안에서도, 일반 파이썬에서도 동작)

    from drum_dent import dent_drum, reset_drum, get_defect

    dent_drum(stage, "/World/Drum_01", seed=3)   # 무작위로 찌그러뜨림 (seed가 같으면 같은 모양)
    reset_drum(stage, "/World/Drum_01")          # 원래 정상 모양으로 되돌림
    get_defect(stage, "/World/Drum_01")          # "dented" 또는 "none"  (정답 기록)

드럼 경로는 assets_drums_packs.usd 를 씬에 넣었을 때 생긴 드럼의 맨 위 경로.
필요한 것: numpy, pxr(USD) — Isaac Sim 파이썬에는 둘 다 들어 있음.

원리: 드럼 몸체 옆면 메시(Visual/Shell)의 점들을 안쪽으로 밀어서 움푹 들어가게 함.
      원래 모양은 에셋 파일에 그대로 있고, 씬에서만 덮어쓰기 때문에 reset_drum으로 언제든 복구 가능.
"""

import math
import random

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

# ── 찌그러짐 기본 설정 (함수 인자로 바꿀 수도 있음) ──
DEFAULTS = dict(
    count=(1, 3),            # 찌그러짐 개수 범위
    depth=(0.02, 0.05),      # 깊이 범위 (m)
    radius=(0.05, 0.11),     # 크기(반지름) 범위 (m)
    face_deg=None,           # 찌그러짐이 모이는 방향(도). None이면 라벨이 붙은 방향
    spread_deg=60.0,         # 그 방향에서 좌우 범위 (±도). 180이면 드럼 전체 둘레
    height=None,             # 찌그러짐 중심 높이 범위 (m). None이면 에셋에 적힌 범위 (바닥 이음부 위 ~ 밴드 아래)
)

SHELL = "Visual/Shell"       # 에셋 customData 'shell' 이 있으면 그 값을 씀
DEFECT_ATTR = "drum:defect"          # 정답 기록: "dented" / "none"
SEED_ATTR = "drum:dent_seed"


# ─────────────────────────────────────────
# 내부 도우미
# ─────────────────────────────────────────
def _info(stage, drum_path):
    """에셋에 저장된 드럼 치수와 라벨 위치 읽기"""
    prim = stage.GetPrimAtPath(drum_path)
    if not prim.IsValid():
        raise ValueError(f"드럼을 찾을 수 없음: {drum_path}")
    data = prim.GetCustomDataByKey("drum")
    if not data:
        raise ValueError(f"{drum_path} 는 assets_drums_packs.usd 의 드럼이 아님 (customData 'drum' 없음)")
    shell = data.get("shell", SHELL)
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(f"{drum_path}/{shell}"))
    if not mesh:
        raise ValueError(f"몸통 메시가 없음: {drum_path}/{shell}")
    return prim, mesh, data


def _base_shape(mesh):
    """덮어쓴 값을 잠깐 무시하고 에셋 원래 모양(점, 노멀)을 읽음"""
    pts_attr, nrm_attr = mesh.GetPointsAttr(), mesh.GetNormalsAttr()
    stack = pts_attr.GetPropertyStack(Usd.TimeCode.Default())
    # 맨 약한 쪽(에셋 파일)의 값을 사용
    base_pts = None
    for spec in reversed(stack):
        if spec.default is not None:
            base_pts = np.array(spec.default, dtype=float)
            break
    base_nrm = None
    for spec in reversed(nrm_attr.GetPropertyStack(Usd.TimeCode.Default())):
        if spec.default is not None:
            base_nrm = np.array(spec.default, dtype=float)
            break
    if base_pts is None:
        base_pts = np.array(pts_attr.Get(), dtype=float)
    if base_nrm is None:
        base_nrm = np.array(nrm_attr.Get(), dtype=float)
    return base_pts, base_nrm


def random_dents(rng, data, opt):
    """찌그러짐 목록 만들기: (중심 각도, 중심 높이, 가로 반지름, 세로 반지름, 깊이). 라벨 위는 피함"""
    R, H = data["radius"], data["height"]
    lab_th = math.radians(data["label_face_deg"])
    lab_z, lab_w, lab_h = data["label_center_z"], data["label_w"], data["label_h"]
    face = lab_th if opt["face_deg"] is None else math.radians(opt["face_deg"])
    want = rng.randint(*opt["count"])
    dents, tries = [], 0
    while len(dents) < want and tries < 1000:
        tries += 1
        th = face + math.radians(rng.uniform(-opt["spread_deg"], opt["spread_deg"]))
        zr = opt["height"] or (data.get("dent_z_min", 0.1 * H), data.get("dent_z_max", 0.85 * H))
        z = rng.uniform(*zr)
        rad = rng.uniform(*opt["radius"])
        ru, rv = rad * rng.uniform(0.8, 1.3), rad * rng.uniform(0.7, 1.2)
        du = abs(math.remainder(th - lab_th, 2 * math.pi)) * R
        if du < lab_w / 2 + ru and abs(z - lab_z) < lab_h / 2 + rv:
            continue                                   # 라벨과 겹치면 다시 뽑기
        dents.append((th, z, ru, rv, rng.uniform(*opt["depth"])))
    return dents


def dent_field(theta, z, dents, R):
    out = np.zeros_like(z)
    for th, zc, ru, rv, depth in dents:
        du = np.remainder(theta - th + np.pi, 2 * np.pi) - np.pi
        q = (du * R / ru) ** 2 + ((z - zc) / rv) ** 2
        out = np.maximum(out, depth * np.clip(1 - q, 0, 1) ** 2)
    return out


def compute_normals(P, N_orig, counts, idx):
    """찌그러진 모양에 맞게 노멀(빛 반사 방향) 다시 계산"""
    counts = np.asarray(counts); idx = np.asarray(idx)
    acc = np.zeros_like(P)
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    for k in range(1, counts.max() - 1):                 # 다각형을 삼각형으로 나눠서 계산
        sel = counts > k + 1
        a = idx[starts[sel]]; b = idx[starts[sel] + k]; c = idx[starts[sel] + k + 1]
        fn = np.cross(P[b] - P[a], P[c] - P[a])
        for v in (a, b, c):
            np.add.at(acc, v, fn)
    # 같은 위치 + 원래 같은 방향인 점끼리 묶어서 매끄럽게 (이음새, 모서리 처리)
    key = np.concatenate([np.round(P, 5), np.round(N_orig, 2)], 1)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    summed = np.zeros((inv.max() + 1, 3))
    np.add.at(summed, inv, acc)
    n = summed[inv]
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)


def _set_shape(mesh, P, N):
    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(P.astype(np.float32)))
    mesh.GetNormalsAttr().Set(Vt.Vec3fArray.FromNumpy(N.astype(np.float32)))
    mesh.GetExtentAttr().Set([Gf.Vec3f(*P.min(0)), Gf.Vec3f(*P.max(0))])


def _record(prim, defect, seed):
    prim.CreateAttribute(DEFECT_ATTR, Sdf.ValueTypeNames.String, custom=True).Set(defect)
    prim.CreateAttribute(SEED_ATTR, Sdf.ValueTypeNames.Int, custom=True).Set(int(seed))


# ─────────────────────────────────────────
# 사용하는 함수
# ─────────────────────────────────────────
def dent_drum(stage, drum_path, seed=None, **options):
    """
    드럼을 무작위로 찌그러뜨림.
      seed     : 같은 숫자면 항상 같은 모양. None이면 매번 다름
      options  : DEFAULTS의 항목을 바꾸고 싶을 때 (예: depth=(0.03, 0.06))
    반환값: 찌그러짐 목록 [(각도rad, 높이m, 가로반지름, 세로반지름, 깊이), ...]
    """
    opt = dict(DEFAULTS); opt.update(options)
    if seed is None:
        seed = random.randrange(1_000_000)
    prim, mesh, data = _info(stage, drum_path)
    P, N = _base_shape(mesh)
    R = data["radius"]

    dents = random_dents(random.Random(seed), data, opt)
    th = np.arctan2(P[:, 1], P[:, 0])
    rad = np.hypot(P[:, 0], P[:, 1])
    side = rad >= R - 0.0015                             # 옆면(몸체+보강 링)만 찌그러뜨림
    d = dent_field(th, P[:, 2], dents, R) * side
    P2 = P.copy()
    P2[:, 0] -= d * np.cos(th)
    P2[:, 1] -= d * np.sin(th)
    N2 = compute_normals(P2, N, mesh.GetFaceVertexCountsAttr().Get(), mesh.GetFaceVertexIndicesAttr().Get())
    _set_shape(mesh, P2, N2)
    _record(prim, "dented", seed)
    return dents


def reset_drum(stage, drum_path):
    """덮어쓴 모양을 지워서 에셋 원래(정상) 모양으로 되돌림"""
    prim, mesh, _ = _info(stage, drum_path)
    layer = stage.GetEditTarget().GetLayer()
    for attr in (mesh.GetPointsAttr(), mesh.GetNormalsAttr(), mesh.GetExtentAttr()):
        spec = layer.GetAttributeAtPath(attr.GetPath())
        if spec is not None:
            spec.ClearDefaultValue()
    _record(prim, "none", -1)


def get_defect(stage, drum_path):
    """정답 기록 읽기: "dented" / "none" (기록이 없으면 "none")"""
    attr = stage.GetPrimAtPath(drum_path).GetAttribute(DEFECT_ATTR)
    return attr.Get() if attr and attr.HasValue() else "none"


def find_drum_root(stage, path):
    """선택한 부품(라벨, 몸통 등)에서 위로 올라가며 드럼 맨 위 경로를 찾음"""
    prim = stage.GetPrimAtPath(path)
    while prim and prim.IsValid() and not prim.IsPseudoRoot():
        if prim.GetCustomDataByKey("drum"):
            return prim.GetPath().pathString
        prim = prim.GetParent()
    return None


def set_label(stage, drum_path, label):
    """라벨 종류만 바꾸기: "intermediate"(중준위) / "low"(저준위). 일련번호는 에셋 기본값(2026-000000)"""
    stage.GetPrimAtPath(drum_path).GetVariantSets().GetVariantSet("label").SetVariantSelection(label)


SERIAL_ATTR = "drum:serial"


def _asset_dir(prim):
    """이 드럼이 불러온 assets_drums_packs.usd 가 있는 폴더"""
    import os
    for spec in prim.GetPrimStack():
        ident = spec.layer.realPath or spec.layer.identifier
        if ident.endswith("assets_drums_packs.usd"):
            return os.path.dirname(ident)
    return None


def apply_label(stage, drum_path, label, serial):
    """
    라벨 종류 + 드럼 고유 일련번호(숫자 10자리) 적용.
    일련번호와 같은 번호를 담은 Code128 바코드가 들어간 라벨 그림을 만들어 이 드럼에만 붙임.
    그림은 에셋 폴더의 generated_labels/ 에 저장됨 (같은 번호면 다시 만들지 않음).
    """
    import os
    import sys
    prim = stage.GetPrimAtPath(drum_path)
    set_label(stage, drum_path, label)
    adir = _asset_dir(prim)
    if adir is None:
        raise ValueError(f"{drum_path}: assets_drums_packs.usd 를 불러온 드럼이 아님")
    if adir not in sys.path:
        sys.path.insert(0, adir)
    import label_tex
    out_dir = os.path.join(adir, "generated_labels")
    os.makedirs(out_dir, exist_ok=True)
    serial = str(serial).zfill(label_tex.SERIAL_DIGITS)
    png = os.path.join(out_dir, f"label_{label}_{serial}.png")
    if not os.path.exists(png):
        label_tex.compose_label(label, serial, os.path.join(adir, "textures")).save(png)
    tex = stage.GetPrimAtPath(f"{drum_path}/Looks/Label_{label}/AlbedoTex")
    tex.GetAttribute("inputs:file").Set(Sdf.AssetPath(png))
    prim.CreateAttribute(SERIAL_ATTR, Sdf.ValueTypeNames.String, custom=True).Set(serial)
    return serial


def get_serial(stage, drum_path):
    attr = stage.GetPrimAtPath(drum_path).GetAttribute(SERIAL_ATTR)
    return attr.Get() if attr and attr.HasValue() else None


def randomize_drum(stage, drum_path, rng=None):
    """제원서의 랜덤 항목 적용: 질량 100~380 kg, 볼트 체결부(러그) 각도. 반환: (질량, 러그 각도)"""
    rng = rng or random.Random()
    prim, _, data = _info(stage, drum_path)
    mass = rng.uniform(data.get("mass_min", 100.0), data.get("mass_max", 380.0))
    prim.GetAttribute("physics:mass").Set(float(mass))
    lug_deg = rng.uniform(0, 360)
    lug = stage.GetPrimAtPath(f"{drum_path}/{data.get('lug', 'Visual/Lug')}")
    if lug and lug.GetAttribute("xformOp:rotateZ"):
        lug.GetAttribute("xformOp:rotateZ").Set(float(lug_deg))
    return mass, lug_deg


def spawn_drums(stage, asset_path, parent="/World/Drums", count=10, defect_ratio=0.3,
                low_ratio=0.5, cols=5, spacing=0.9, origin=(0.0, 0.0, 0.0), seed=0, serial_start=2026000001):
    """
    드럼 여러 개를 격자로 배치하고, 일부는 저준위 라벨로, 일부는 찌그러뜨림.
      defect_ratio : 찌그러진 드럼 비율 (0.3 = 30%)
      low_ratio    : 저준위 라벨 비율 (나머지는 중준위)
      seed         : 같은 숫자면 매번 같은 배치·같은 불량
    이미 parent 경로에 드럼이 있으면 지우고 새로 만듦.
    반환값: 정답 목록 [{"path", "label", "defect", "dent_seed", "x", "y"}, ...]
    """
    rng = random.Random(seed)
    if stage.GetPrimAtPath(parent):
        stage.RemovePrim(parent)
    if not stage.GetPrimAtPath(parent.rsplit("/", 1)[0] or "/"):
        UsdGeom.Xform.Define(stage, parent.rsplit("/", 1)[0])
    UsdGeom.Xform.Define(stage, parent)

    n_defect = round(count * defect_ratio)
    n_low = round(count * low_ratio)
    defect_ids = set(rng.sample(range(count), n_defect))
    low_ids = set(rng.sample(range(count), n_low))

    truth = []
    for i in range(count):
        path = f"{parent}/Drum_{i + 1:02d}"
        prim = stage.DefinePrim(path)
        prim.GetReferences().AddReference(asset_path)
        x = round(origin[0] + (i // cols) * spacing, 4)
        y = round(origin[1] + (i % cols) * spacing, 4)
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, y, origin[2] + 0.002))   # 바닥에 파묻히지 않게 2mm 띄움
        mass, lug = randomize_drum(stage, path, rng)
        label = "low" if i in low_ids else "intermediate"
        serial = apply_label(stage, path, label, serial_start + i)       # 드럼마다 다른 일련번호·바코드
        if i in defect_ids:
            dseed = rng.randrange(1_000_000)
            dent_drum(stage, path, seed=dseed)
            defect = "dented"
        else:
            dseed = -1
            _record(prim, "none", -1)
            defect = "none"
        truth.append(dict(path=path, serial=serial, label=label, defect=defect, dent_seed=dseed, x=x, y=y,
                          mass_kg=round(mass, 1), lug_deg=round(lug, 1)))
    return truth


def save_truth_csv(truth, csv_path):
    """정답 목록을 CSV로 저장 (나중에 YOLO 결과와 비교할 때 사용)"""
    import csv
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(truth[0].keys()))
        w.writeheader()
        w.writerows(truth)


def spawn_overpacks(stage, asset_path, parent="/World/Overpacks", count=1, lid="none",
                    origin=(-1.3, 0.0, 0.0), spacing=1.0):
    """
    320L 오버팩 배치 (assets_drums_packs.usd 안의 /Overpack320L).
      lid : "none"(뚜껑 연 상태, 덮개 없음) / "side"(덮개를 뒤집어 옆 바닥에) / "on"(닫힘)
    오버팩은 y 방향으로 spacing 간격 한 줄. 이미 parent에 있으면 지우고 새로 만듦.
    반환: 오버팩 경로 목록
    """
    if stage.GetPrimAtPath(parent):
        stage.RemovePrim(parent)
    if not stage.GetPrimAtPath(parent.rsplit("/", 1)[0] or "/"):
        UsdGeom.Xform.Define(stage, parent.rsplit("/", 1)[0])
    UsdGeom.Xform.Define(stage, parent)
    paths = []
    for i in range(count):
        path = f"{parent}/Overpack_{i + 1:02d}"
        prim = stage.DefinePrim(path)
        prim.GetReferences().AddReference(asset_path, "/Overpack320L")
        prim.GetAttribute("xformOp:translate").Set(
            Gf.Vec3d(origin[0], round(origin[1] + i * spacing, 4), origin[2] + 0.002))
        prim.GetVariantSets().GetVariantSet("lid").SetVariantSelection(lid)
        paths.append(path)
    return paths
