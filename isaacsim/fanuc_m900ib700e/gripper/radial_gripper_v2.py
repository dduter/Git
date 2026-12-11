"""200L 드럼 밴드 갈고리 그리퍼 생성기 v2 (산업용 형상) — 낮게 깔린 4갈래 캐리어 + 짧은 갈고리(죠).

실행 (저장소 루트에서): python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper_v2.py              # 검사 + 파일 생성
      python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper_v2.py --check-only # 검사 결과만 출력
출력: isaacsim/fanuc_m900ib700e/assets/radial_gripper_v2/{radial_gripper_v2.urdf, radial_gripper_v2.json, meshes/*.obj}

v1 (radial_gripper.py) 과의 차이 (PLAN_GRIPPER_OVERPACK320L.md §9):
- v1 은 허브 아래로 막대가 103 mm 매달려 굽힘이 컸다. v2 는 캐리어(4갈래 스파이더)를 드럼 윗면 바로 위(툴 z 0.125~0.150)에 두고
  레일 -> 입술 접촉 거리(막대 레버)를 약 60 mm 로 줄인다. 캐리어 반경 <= 오버팩 안 반지름 - 10 mm 라 오버팩 입구 안으로 같이 들어간다.
- 갈고리 형상 중 걸림 e 12 mm · 틈 c 2 mm 는 v2 에서 바꾼다 (v1 은 e 10 / c 3). 두께 t, 경사, 호 길이, 입술과 밴드 · 드럼 상수는 v1 의 RadialGripperSpec / 생성 코드를 그대로 쓴다 (import).
- 구동은 모터 1 + 자기 잠금 웜 + 베벨 + 갈고리별 TR16x4 나사 (질량으로만 반영, 형상은 시각용). 시뮬레이션은 v1 과 같이 prismatic 4개 독립.
- 겉모양은 모따기 · 필렛이 있는 OBJ 메시, 충돌은 단순 상자 · 원기둥.

좌표는 v1 과 같다: 원점 = 로봇 플랜지, +z = 드럼 쪽, 드럼 최상단(앉은 상태) tool z = drum_top (0.20), 갈고리 45°+90°k, 반경 방향 x 로 이동.
모든 설계 치수는 assumed (초기값). 검사를 통과하는 값으로 다듬는다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import payload_check as pc  # noqa: E402,F401
import radial_gripper as v1  # noqa: E402

HOOK_ANGLES = v1.HOOK_ANGLES
ROBOT_DIR = v1.ROBOT_DIR                  # isaacsim/fanuc_m900ib700e
OUT_DIR = ROBOT_DIR / "assets/radial_gripper_v2"
_combine, _point, _box_body, _solid, _moved, _rz = v1._combine, v1._point, v1._box_body, v1._solid, v1._moved, v1._rz


@dataclass(frozen=True)
class RadialGripperV2Spec(v1.RadialGripperSpec):
    # v1 필드 중 v2 에서 값이 바뀌는 것 (나머지 갈고리 · 드럼 · 오버팩 · 하중 값은 v1 그대로)
    engagement: float = 0.012          # m, 걸림 e 12 mm (v1 10). G4 옆 이동 4.23 mm (팀 드럼 에셋) -> 남은 걸림 >= 6 mm. 2026-12-11 결정, PLAN §9-6
    gap: float = 0.002                 # m, 틈 c 2 mm (v1 3). C3 e + t + 3c = 28 <= 31.3 mm. 2026-12-11 결정, PLAN §9-6
    adapter_radius: float = 0.125      # m, 어댑터 Ø0.25 (assumed)
    carriage_width: float = 0.16       # m, 캐리지 접선 폭 (assumed)
    carriage_len: float = 0.10         # m, 캐리지 반경 방향 길이: shank_inner - 0.10 ~ shank_inner (assumed)
    spare_mass: float = 6.0            # kg, 예비 (assumed)
    # ---- 어댑터 · 기둥 (Al 7075 관) ----
    column_od: float = 0.20            # m, 기둥 바깥 지름 (assumed)
    column_wall: float = 0.008         # m, 관 벽 두께 (assumed)
    column_z1: float = 0.125           # m, 기둥 윗끝 (z 0.020 ~ 0.125, assumed)
    column_flange_r: float = 0.108     # m, 기둥 양 끝 플랜지 반경 (visual, assumed)
    column_flange_t: float = 0.008     # m, 기둥 양 끝 플랜지 두께 (visual, assumed)
    # ---- 캐리어 (4갈래 스파이더, Al 7075 판) ----
    carrier_z0: float = 0.125          # m, 캐리어 플랜지 쪽 면 (assumed)
    carrier_z1: float = 0.150          # m, 캐리어 드럼 쪽 면, 두께 25 mm (assumed)
    carrier_disk_r: float = 0.12       # m, 중앙 원판 반경 (assumed)
    carrier_arm_width: float = 0.14    # m, 팔 폭 (assumed)
    carrier_r: float = 0.328           # m, 팔 끝 반경 (제약: <= overpack_inner_r - carrier_wall_margin)
    carrier_fillet: float = 0.02       # m, 모서리 필렛 (visual, assumed)
    carrier_chamfer: float = 0.004     # m, 플랜지 쪽 면 모따기 (visual, assumed)
    carrier_pocket_factor: float = 0.6  # 포켓 가공 후 남는 부피 비율 (assumed)
    carrier_wall_margin: float = 0.010  # m, 고정 캐리어 - 오버팩 안벽 (PLAN §9-2)
    # ---- 보강판 (기둥-캐리어 이음 T 단면, assumed) ----
    gussets_per_arm: int = 2           # 갈고리당 보강판 수 (assumed)
    gusset_t: float = 0.015            # m, 판 두께 (assumed)
    gusset_h: float = 0.07             # m, 판 높이: carrier_z0 - gusset_h ~ carrier_z0 (assumed)
    gusset_r1: float = 0.20            # m, 판의 팔 방향 끝 반경 (assumed)
    gusset_offset: float = 0.045       # m, 판 중심의 접선 오프셋 (2장이면 ±, assumed)
    # ---- 레일 · 블록 (갈고리마다 2줄) ----
    rail_z0: float = 0.150             # m, 캐리어 아래면 (assumed)
    rail_z1: float = 0.165             # m, (assumed) 레일 중심 z = 0.1575
    rail_spacing: float = 0.09         # m, 두 레일의 접선 간격 (assumed)
    rail_r0: float = 0.19              # m, 레일 시작 반경 (끝 = carrier_r) (assumed)
    rail_width: float = 0.015          # m, 레일 폭 (visual, assumed)
    rails_per_hook: int = 2            # 갈고리당 레일 수
    blocks_per_rail: int = 2           # 레일당 블록 수
    block_len: float = 0.020           # m, 블록 반경 방향 길이 (assumed)
    block_width: float = 0.034         # m, 블록 접선 폭 (visual, assumed)
    block_win_in: float = 0.09         # m, 블록 구간 안쪽 끝 = shank_inner - 0.09 (assumed)
    block_win_out: float = 0.03        # m, 블록 구간 바깥 끝 = shank_inner - 0.03 (assumed)
    block_C0_N: float = 11000.0        # N, 블록 정격 정하중 (size-15 급, assumed)
    block_min_safety: float = 3.0
    rail_group_mass: float = 1.2       # kg, 갈고리당 레일 + 블록 4개 합 (assumed)
    block_mass_fraction: float = 0.4   # 위 질량 중 블록(갈고리 쪽에서 움직임) 비율 (assumed)
    # ---- 갈고리 (죠): 캐리지 판 + 호 막대 + 교체 입술 ----
    jaw_z0: float = 0.165              # m, 캐리지 판 윗면 = 막대 시작 (assumed)
    carriage_t: float = 0.013          # m, 캐리지 판 두께 -> 아래면 0.178 (assumed)
    wear_insert_lip: bool = True       # 입술을 볼트 체결 교체 입술(별도 메시, 짙은 색)로 모델링 (visual)
    c6a_margin: float = 0.005          # m, 닫을 때 캐리지 아래면 - 드럼 윗면 추가 여유
    # ---- 구동 (질량만, assumed) ----
    screw_z: float = 0.157             # m, TR16x4 나사 축 높이 (레일 사이)
    screw_mass_each: float = 1.0       # kg, 갈고리마다 나사 (캐리어에 고정)
    screw_lead: float = 0.004          # m, TR16x4 리드
    screw_d2: float = 0.014            # m, 나사 유효 지름 (assumed)
    screw_mu: float = 0.15             # 나사 마찰 계수 (assumed)
    gearbox_mass: float = 3.0          # kg, 중앙 베벨 기어박스, 축 위 z 0.14
    gearbox_z: float = 0.14
    motor_mass: float = 8.0            # kg, 모터 + 자기 잠금 웜 감속기, 기둥 안 z 0.07
    motor_z: float = 0.07
    cover_mass: float = 4.0            # kg, 스테인리스 덮개 z 0.12
    cover_z: float = 0.12
    sensor_mass: float = 3.0           # kg, 센서 + 배선 (assumed z 0.14)
    sensor_z: float = 0.14
    spare_z: float = 0.10
    worm_lead_deg: float = 4.0         # 웜 리드각 (assumed)
    worm_mu: float = 0.1               # 웜 마찰 계수 -> 마찰각 atan(0.1) = 5.7° (assumed)
    # ---- 구조 검사 (assumed) ----
    carrier_yield_mpa: float = 500.0   # MPa, Al 7075 항복 (assumed)
    carrier_E_gpa: float = 71.0        # GPa, Al 7075 탄성계수
    carrier_min_safety: float = 3.0
    carrier_max_tip_deflection_mm: float = 0.5   # mm, 팔 끝 처짐 상한 (assumed)
    column_min_safety: float = 3.0
    column_moment_z0: float = 0.020    # m, 기둥 굽힘 모멘트 기준 높이 (요청값 z 0.020)
    flange_bolt_mass: float = 3.0      # kg, 기둥 플랜지 + 볼트 (assumed)
    flange_bolt_z: float = 0.07
    carrier_bolt_mass: float = 1.5     # kg, 캐리어 볼트 + 다웰 (assumed)
    carrier_bolt_z: float = 0.14

    @property
    def hub_bottom(self):
        """v1 코드(막대 높이, 레버)가 쓰는 '허브 아래면' = v2 에서는 막대가 시작되는 캐리지 윗면."""
        return self.jaw_z0

    @property
    def carriage_bottom(self):
        return self.jaw_z0 + self.carriage_t

    @property
    def rail_centre_z(self):
        return 0.5 * (self.rail_z0 + self.rail_z1)


# ---------- 메시 도우미 (OBJ, 미터, 삼각형) ----------
def _orient(V, F):
    V, F = np.asarray(V, float), np.asarray(F, int)
    vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6.0
    if vol < 0:
        F = F[:, [0, 2, 1]]
    return V, F


def loft(rings, wrap=False):
    """링(닫힌 다각형) 목록을 면으로 잇는다. wrap=False 면 양 끝을 평균점 부채꼴로 덮는다 (별모양 · 볼록 링 가정)."""
    rings = np.asarray(rings, float)
    n_l, n = rings.shape[:2]
    V = rings.reshape(-1, 3).tolist()
    F = []
    idx = lambda j, i: j * n + (i % n)  # noqa: E731
    for j in range(n_l if wrap else n_l - 1):
        j2 = (j + 1) % n_l
        for i in range(n):
            a, b, c, d = idx(j, i), idx(j, i + 1), idx(j2, i + 1), idx(j2, i)
            F += [(a, b, c), (a, c, d)]
    if not wrap:
        c0 = len(V)
        V.append(rings[0].mean(0).tolist())
        F += [(c0, idx(0, i + 1), idx(0, i)) for i in range(n)]
        c1 = len(V)
        V.append(rings[-1].mean(0).tolist())
        F += [(c1, idx(n_l - 1, i), idx(n_l - 1, i + 1)) for i in range(n)]
    return _orient(V, F)


def _dedupe(poly):
    out = [p for i, p in enumerate(poly) if i == 0 or np.hypot(*(np.asarray(p) - np.asarray(poly[i - 1]))) > 1e-9]
    if len(out) > 1 and np.hypot(*(np.asarray(out[0]) - np.asarray(out[-1]))) < 1e-9:
        out.pop()
    return np.array(out, float)


def extrude(poly, levels):
    """CCW 다각형을 z 로 밀어낸다. levels = [(z, inset)]: 그 높이에서 꼭짓점을 miter 로 inset 만큼 안쪽으로 (모따기)."""
    p = _dedupe(poly)
    e_next = np.roll(p, -1, 0) - p
    e_prev = p - np.roll(p, 1, 0)
    nrm = lambda e: np.c_[e[:, 1], -e[:, 0]] / np.linalg.norm(e, axis=1, keepdims=True)  # noqa: E731
    n1, n2 = nrm(e_prev), nrm(e_next)
    miter = (n1 + n2) / (1.0 + np.einsum("ij,ij->i", n1, n2))[:, None]
    return loft([np.c_[p - c * miter, np.full(len(p), z)] for z, c in levels])


def revolve(profile, phi0=0.0, phi1=2 * math.pi, steps=48, full=False):
    """(r, z) 단면을 z 축 둘레로 돌린다. full=True 면 한 바퀴(캡 없음)."""
    prof = _dedupe(profile)
    phis = np.linspace(phi0, phi1, steps, endpoint=False) if full else np.linspace(phi0, phi1, steps + 1)
    rings = [np.c_[prof[:, 0] * math.cos(f), prof[:, 0] * math.sin(f), prof[:, 1]] for f in phis]
    return loft(rings, wrap=full)


def chamfer_polygon(pts, cuts):
    """다각형 꼭짓점 i 를 cuts[i] (m) 만큼 두 이웃 쪽으로 잘라 모따기 (0 이면 유지)."""
    pts = np.asarray(pts, float)
    out = []
    n = len(pts)
    for i in range(n):
        if cuts[i] <= 0:
            out.append(pts[i])
            continue
        a, b, c = pts[i - 1], pts[i], pts[(i + 1) % n]
        out.append(b + (a - b) / np.linalg.norm(a - b) * cuts[i])
        out.append(b + (c - b) / np.linalg.norm(c - b) * cuts[i])
    return np.array(out)


def circle(r, n=48):
    t = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.c_[r * np.cos(t), r * np.sin(t)]


def cylinder(r, z0, z1, chamfer=0.0, n=48):
    lv = [(z0, chamfer), (z0 + chamfer, 0.0), (z1 - chamfer, 0.0), (z1, chamfer)] if chamfer > 0 else [(z0, 0.0), (z1, 0.0)]
    return extrude(circle(r, n), lv)


def box_mesh(lo, hi, chamfer=0.0):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    rect = [(lo[0], lo[1]), (hi[0], lo[1]), (hi[0], hi[1]), (lo[0], hi[1])]
    c = chamfer
    lv = [(lo[2], c), (lo[2] + c, 0.0), (hi[2] - c, 0.0), (hi[2], c)] if c > 0 else [(lo[2], 0.0), (hi[2], 0.0)]
    return extrude(rect, lv)


def xform(mesh, rot=None, t=(0.0, 0.0, 0.0)):
    V, F = mesh
    rot = np.eye(3) if rot is None else rot
    return np.asarray(V) @ rot.T + np.asarray(t, float), F


def merge(*meshes):
    Vs, Fs, off = [], [], 0
    for V, F in meshes:
        Vs.append(V)
        Fs.append(np.asarray(F) + off)
        off += len(V)
    return np.vstack(Vs), np.vstack(Fs)


def mesh_is_closed(mesh):
    """모든 방향 있는 모서리가 정확히 한 번, 그 반대 방향도 한 번 나오는지 (닫힌 다양체 + 방향 일관)."""
    _, F = mesh
    seen = {}
    for a, b, c in np.asarray(F).tolist():
        for e in ((a, b), (b, c), (c, a)):
            seen[e] = seen.get(e, 0) + 1
    return all(n == 1 and seen.get((e[1], e[0])) == 1 for e, n in seen.items())


def mesh_volume(mesh):
    V, F = mesh
    return float(np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum() / 6.0)


def write_obj(path, mesh, name):
    V, F = mesh
    lines = [f"# GENERATED by radial_gripper_v2.py ({name}), metres", f"o {name}"]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for x, y, z in V]
    lines += [f"f {a + 1} {b + 1} {c + 1}" for a, b, c in F]
    Path(path).write_text("\n".join(lines) + "\n", encoding="utf-8")


def _arc(c, rad, a0, a1, n, endpoint=False):
    d = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi          # 짧은 쪽으로 돈다
    t = np.linspace(0.0, 1.0, n + 1)
    t = t if endpoint else t[:-1]
    return [(c[0] + rad * math.cos(a0 + d * u), c[1] + rad * math.sin(a0 + d * u)) for u in t]


def carrier_outline(r_disk, width, r_end, rho, angles, n_fillet=6, n_outer=10, n_disk=3):
    """4갈래 스파이더 외곽선 (CCW). 팔 끝은 반경 r_end 의 호, 모든 꼭짓점에 필렛 rho. 최대 반경 = r_end."""
    h = 0.5 * width
    cin = math.sqrt((r_disk + rho) ** 2 - (h + rho) ** 2)         # 오목 필렛 중심 x
    cout = math.sqrt((r_end - rho) ** 2 - (h - rho) ** 2)         # 볼록 필렛 중심 x
    arm = []
    cl = (cin, -(h + rho))
    arm += _arc(cl, rho, math.atan2(-cl[1], -cl[0]), math.pi / 2, n_fillet, endpoint=True)
    cc = (cout, -(h - rho))
    arm += _arc(cc, rho, -math.pi / 2, math.atan2(cc[1], cc[0]), n_fillet)
    po = math.atan2(h - rho, cout)
    arm += _arc((0.0, 0.0), r_end, -po, po, n_outer)
    cu = (cout, h - rho)
    arm += _arc(cu, rho, math.atan2(cu[1], cu[0]), math.pi / 2, n_fillet, endpoint=True)
    cu2 = (cin, h + rho)
    arm += _arc(cu2, rho, -math.pi / 2, math.atan2(-cu2[1], -cu2[0]), n_fillet)
    th = math.atan2(cu2[1], cu2[0])
    th = math.atan2(cu2[1] * r_disk / (r_disk + rho), cu2[0] * r_disk / (r_disk + rho))
    arm += _arc((0.0, 0.0), r_disk, th, math.pi / 2 - th, n_disk)
    arm = np.array(arm)
    out = [arm @ _rz(a)[:2, :2].T for a in angles]
    return np.vstack(out)


def polygon_moments(poly):
    """원점 부채꼴 분해: (넓이, ∫x² dA, ∫y² dA). 원점에서 별모양인 다각형."""
    p = np.asarray(poly, float)
    q = np.roll(p, -1, 0)
    cr = p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]
    a = 0.5 * cr
    ix = a / 6.0 * (p[:, 0] ** 2 + p[:, 0] * q[:, 0] + q[:, 0] ** 2)
    iy = a / 6.0 * (p[:, 1] ** 2 + p[:, 1] * q[:, 1] + q[:, 1] ** 2)
    return float(a.sum()), float(ix.sum()), float(iy.sum())


def _cyl_body(density, r, z0, z1, ri=0.0):
    h = z1 - z0
    m = density * math.pi * (r * r - ri * ri) * h
    ixx = m / 12.0 * (3 * (r * r + ri * ri) + h * h)
    return {"mass": m, "com": np.array([0.0, 0.0, 0.5 * (z0 + z1)]), "inertia": np.diag([ixx, ixx, 0.5 * m * (r * r + ri * ri)])}


class RadialGripperV2(v1.RadialGripper):
    def __init__(self, spec: RadialGripperV2Spec | None = None, strict: bool = True):
        self.spec = spec or RadialGripperV2Spec()
        self.problems: list[str] = []
        self._hook_geometry()            # v1: 입술 · 막대 호 조각, q_release, q_open (막대는 jaw_z0 에서 시작)
        self._v2_geometry()
        self._mass_properties()
        self._check()
        if strict and self.problems:
            raise ValueError("RadialGripperV2Spec: " + "; ".join(self.problems))

    def _hook_geometry(self):
        super()._hook_geometry()
        # 2026-12-11 (PLAN §9-6): 해제 위치를 입술-밴드 여유와 막대-안벽 여유가 같아지는 q 로 잡는다 (G4d 에서 드럼이 갈고리 쪽으로
        # 남는 쏠림이 입술-밴드 여유보다 컸다). v1 은 그대로. 두 여유 모두 q 에 대해 (거의) 단조 -> 이분법. q_open 은 그대로.
        s = self.spec
        rad = lambda p: np.hypot(p[:, 0], p[:, 1])  # noqa: E731

        def clearances(q):   # (입술-밴드, 막대-안벽) 여유 (mm)
            return ((rad(self._segment_corners("lip", q)).min() - s.band_apex_r) * 1000,
                    (s.overpack_inner_r - rad(self._segment_corners("shank", q)).max()) * 1000)

        def diff(q):   # q 가 커질수록 커진다
            lip, shank = clearances(q)
            return lip - shank

        tol = 0.01   # mm
        lo, hi = self.q_release, self.q_open
        d_lo, d_hi = diff(lo), diff(hi)
        if abs(d_lo) <= tol:
            q = lo
        elif abs(d_hi) <= tol:
            q = hi
        elif d_lo < 0.0 < d_hi:
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if diff(mid) < 0.0 else (lo, mid)
            q = 0.5 * (lo + hi)
        else:
            q = None
        if q is not None and abs(diff(q)) <= tol:
            self.q_release = q
            return
        reason = "해 없음" if q is None else "수렴 실패"
        lip, shank = clearances(self.q_release if q is None else q)
        self.problems.append(f"풀 위치 균형 {reason}: 입술-밴드 {lip:.2f} / 막대-안벽 {shank:.2f} mm")

    # ---------- 형상 ----------
    def _v2_geometry(self):
        s = self.spec
        self.hook_dirs = HOOK_ANGLES
        self.carrier_poly = carrier_outline(s.carrier_disk_r, s.carrier_arm_width, s.carrier_r, s.carrier_fillet, HOOK_ANGLES)
        self.carrier_area, self.carrier_ixx_a, self.carrier_iyy_a = polygon_moments(self.carrier_poly)
        si = s.shank_inner
        self.carriage_box = ((si - s.carriage_len, -s.carriage_width / 2, s.jaw_z0), (si, s.carriage_width / 2, s.carriage_bottom))
        zb0 = s.rail_z0 + 0.003
        self.block_boxes = []
        for sy in (-1, 1):
            yc = sy * s.rail_spacing / 2
            for x0 in (si - s.block_win_in, si - s.block_win_out - s.block_len):
                self.block_boxes.append(((x0, yc - s.block_width / 2, zb0), (x0 + s.block_len, yc + s.block_width / 2, s.jaw_z0)))
        self.block_spacing = (s.block_win_in - s.block_win_out) - s.block_len
        self.rail_boxes = [((s.rail_r0, sy * s.rail_spacing / 2 - s.rail_width / 2, s.rail_z0),
                            (s.carrier_r, sy * s.rail_spacing / 2 + s.rail_width / 2, s.rail_z1)) for sy in (-1, 1)]
        self.arm_box_end = math.sqrt(max(s.carrier_r ** 2 - (s.carrier_arm_width / 2) ** 2, 0.0))   # 충돌 상자 끝 (모서리가 원 안)
        k = s.gussets_per_arm
        if k <= 0:
            self.gusset_offsets = []                        # 보강판 없음
        elif k == 1:
            self.gusset_offsets = [0.0]
        else:
            self.gusset_offsets = [(i / (k - 1) - 0.5) * 2.0 * s.gusset_offset for i in range(k)]  # 2장이면 ±gusset_offset
        if k > 0:
            # 리뷰 2026-12-11: 판 바깥면 (오프셋 + t/2) 이 기둥 원통 (r = column_od/2) 에 닿는 뿌리 x
            self.gusset_x_root = math.sqrt((0.5 * s.column_od) ** 2 - (s.gusset_offset + 0.5 * s.gusset_t) ** 2)

    def _gusset_plate(self):
        """갈고리 좌표계 (접선 중심 y=0)의 보강판 1장: (x, z) 단면 사다리꼴 (삼각형 + x_root~ro 띠), y 방향으로 gusset_t 두께."""
        s = self.spec
        ro, xr = 0.5 * s.column_od, self.gusset_x_root
        poly = [(xr, s.carrier_z0), (s.gusset_r1, s.carrier_z0), (ro, s.carrier_z0 - s.gusset_h), (xr, s.carrier_z0 - s.gusset_h)]
        V, F = extrude(np.array(poly), [(0.5 * s.gusset_t, 0.0), (-0.5 * s.gusset_t, 0.0)])  # V 열 = (x, z, extrude 축)
        return _orient(np.c_[V[:, 0], V[:, 2], V[:, 1]], F)                                 # (x, z, y) -> (x, y, z): 우변계

    def _gusset_plate_body(self):
        """갈고리 좌표계의 보강판 1장 관성: 점질량 아니라 질량 상당 상자 (팔 방향 x_root~r1, 두께 t, 높이 h) 의 자체 관성 + 평행축."""
        s = self.spec
        ro, xr = 0.5 * s.column_od, self.gusset_x_root
        a_tri, a_strip = 0.5 * (s.gusset_r1 - ro) * s.gusset_h, (ro - xr) * s.gusset_h     # 삼각형 + 원통까지 띠
        area = a_tri + a_strip
        m = area * s.gusset_t * s.density_adapter
        cx = (a_tri * (ro + (s.gusset_r1 - ro) / 3.0) + a_strip * 0.5 * (xr + ro)) / area  # 면적 가중 형심
        cz = (a_tri * (s.carrier_z0 - s.gusset_h / 3.0) + a_strip * (s.carrier_z0 - 0.5 * s.gusset_h)) / area
        plate = _box_body(m, (cx - 0.5 * (s.gusset_r1 - xr), -0.5 * s.gusset_t, cz - 0.5 * s.gusset_h),
                          (cx + 0.5 * (s.gusset_r1 - xr), 0.5 * s.gusset_t, cz + 0.5 * s.gusset_h))
        return plate                                                                       # 상자 형심 = 면적 가중 형심 (com 이미 정확)

    def _hook_body_v2(self):
        s = self.spec
        parts = [_solid(s.density_steel, *self.carriage_box)]
        m_blk = s.rail_group_mass * s.block_mass_fraction / len(self.block_boxes)
        parts += [_box_body(m_blk, lo, hi) for lo, hi in self.block_boxes]
        for name, c, size, rpy in self.segments:
            b = _box_body(s.density_steel * float(np.prod(size)), -0.5 * np.array(size), 0.5 * np.array(size))
            parts.append(_moved(b, _rz(rpy[2]) @ v1._ry(rpy[1]), np.asarray(c)))
        return _combine(*parts)

    # ---------- 질량 ----------
    def _mass_properties(self):
        s = self.spec
        zc = 0.5 * (s.carrier_z0 + s.carrier_z1)
        h = s.carrier_z1 - s.carrier_z0
        adapter = _cyl_body(s.density_adapter, s.adapter_radius, 0.0, s.adapter_height)
        ro = 0.5 * s.column_od
        column = _cyl_body(s.density_adapter, ro, s.adapter_height, s.column_z1, ri=ro - s.column_wall)
        rho_eff = s.density_adapter * s.carrier_pocket_factor
        m_car = rho_eff * self.carrier_area * h
        carrier = {"mass": m_car, "com": np.array([0.0, 0.0, zc]),
                   "inertia": np.diag([rho_eff * h * self.carrier_iyy_a + m_car * h * h / 12.0,
                                       rho_eff * h * self.carrier_ixx_a + m_car * h * h / 12.0,
                                       rho_eff * h * (self.carrier_ixx_a + self.carrier_iyy_a)])}
        r_rail = 0.5 * (s.rail_r0 + s.carrier_r)
        m_rail = s.rail_group_mass * (1.0 - s.block_mass_fraction)
        rails = [_point(m_rail, _rz(q) @ np.array([r_rail, 0.0, s.rail_centre_z])) for q in HOOK_ANGLES]
        screws = [_point(s.screw_mass_each, _rz(q) @ np.array([0.5 * (0.07 + 0.30), 0.0, s.screw_z])) for q in HOOK_ANGLES]
        gussets = [_moved(self._gusset_plate_body(), _rz(q), _rz(q) @ np.array([0.0, c, 0.0]))
                   for q in HOOK_ANGLES for c in self.gusset_offsets]   # 판마다 자체 관성 (질량 상당 상자) + 평행축, 형심 = 면적 가중
        self.parts = {"adapter": adapter, "column": column, "carrier": carrier, "rails_x4": _combine(*rails),
                      "screws_x4": _combine(*screws), "bevel_gearbox": _point(s.gearbox_mass, (0, 0, s.gearbox_z)),
                      "motor_worm": _point(s.motor_mass, (0, 0, s.motor_z)), "covers": _point(s.cover_mass, (0, 0, s.cover_z)),
                      "sensors": _point(s.sensor_mass, (0, 0, s.sensor_z)), "spare": _point(s.spare_mass, (0, 0, s.spare_z)),
                      "column_flanges_bolts": _point(s.flange_bolt_mass, (0, 0, s.flange_bolt_z)),
                      "carrier_bolts_dowels": _point(s.carrier_bolt_mass, (0, 0, s.carrier_bolt_z))}
        self.parts["gussets"] = _combine(*gussets) if gussets else {"mass": 0.0, "com": np.zeros(3), "inertia": np.zeros((3, 3))}
        self.body_inertial = _combine(*self.parts.values())
        self.hook_grip = self._hook_body_v2()
        self.total = _combine(self.body_inertial, *[_moved(self.hook_grip, _rz(q), np.zeros(3)) for q in HOOK_ANGLES])

    # ---------- 하중 · 레일 ----------
    def sizing(self):
        d = super().sizing()
        s = self.spec
        lever = d["contact_tool_z_m"] - s.rail_centre_z
        shank_x = self.shank_outer - s.shank_thickness / 2
        offset = abs(shank_x - d["contact_r_m"])
        f_out, f_v = d["hook_design_outward_N"], d["hook_design_load_N"]
        moment = f_out * lever + f_v * offset
        load = moment / self.block_spacing / s.rails_per_hook + f_v / (s.rails_per_hook * s.blocks_per_rail)
        d.update({"shank_lever_m": lever, "shank_contact_offset_m": offset, "rail_pitch_moment_Nm": moment,
                  "rail_block_spacing_m": self.block_spacing, "rail_block_load_N": load,
                  "rail_block_safety": s.block_C0_N / load})
        return d

    def structural(self):
        """캐리어 팔 (외팔보) 과 기둥 (축력 + 굽힘) 강도 · 처짐."""
        s = self.spec
        d = self.sizing()
        f_v, f_out = d["hook_design_load_N"], d["hook_design_outward_N"]
        r_load = s.shank_inner - 0.5 * (s.block_win_in + s.block_win_out)      # 블록 구간 반경 중심 (파지 위치, q = 0)
        arm = r_load - s.carrier_disk_r
        t = s.carrier_z1 - s.carrier_z0
        z_sec = s.carrier_arm_width * t * t / 6.0 * s.carrier_pocket_factor
        i_eff = s.carrier_arm_width * t ** 3 / 12.0 * s.carrier_pocket_factor
        sig = f_v * arm / z_sec
        defl = f_v * arm ** 3 / (3.0 * s.carrier_E_gpa * 1e9 * i_eff)
        ro = 0.5 * s.column_od
        ri = ro - s.column_wall
        area = math.pi * (ro * ro - ri * ri)
        i_col = math.pi / 4.0 * (ro ** 4 - ri ** 4)
        m_col = f_out * (d["contact_tool_z_m"] - s.column_moment_z0)
        sig_c = 4.0 * f_v / area + m_col * ro / i_col
        # 기둥-캐리어 이음 T 단면: 팔 판 (유효 폭 = 팔 폭 * 포켓 계수, z0~z1) + 보강판들 (합 폭 = 판 수 * 두께, z0-h~z0)
        m_joint = f_v * (r_load - ro)
        segs = [(s.carrier_arm_width * s.carrier_pocket_factor, t, s.carrier_z0, s.carrier_z1)]
        if s.gussets_per_arm > 0:
            segs.append((s.gussets_per_arm * s.gusset_t, s.gusset_h, s.carrier_z0 - s.gusset_h, s.carrier_z0))
        a_tot = sum(w * (hi - lo) for w, _, lo, hi in segs)
        z_na = sum(w * (hi - lo) * 0.5 * (hi + lo) for w, _, lo, hi in segs) / a_tot      # 중립축 = 면적 가중 형심
        i_t = sum(w * (hi - lo) ** 3 / 12.0 + w * (hi - lo) * (0.5 * (hi + lo) - z_na) ** 2 for w, _, lo, hi in segs)
        c_t = max(abs(z - z_na) for _, _, lo, hi in segs for z in (lo, hi))              # 중립축에서 가장 먼 겹면
        sig_t = m_joint * c_t / i_t
        # 판 끝이 하중점 이상이면 그 단면의 팔 판에는 굽힘이 없다
        tip_arm = r_load - s.gusset_r1
        sig_tip = f_v * tip_arm / z_sec if tip_arm > 0 else 0.0
        return {"carrier_arm_load_r_m": r_load, "carrier_arm_length_m": arm, "carrier_arm_root_moment_Nm": f_v * arm,
                "carrier_arm_stress_MPa": sig / 1e6, "carrier_arm_safety": s.carrier_yield_mpa * 1e6 / sig,
                "carrier_joint_moment_Nm": m_joint, "carrier_joint_stress_MPa": sig_t / 1e6,
                "carrier_joint_safety": s.carrier_yield_mpa * 1e6 / sig_t,
                "carrier_arm_stress_at_gusset_tip_MPa": sig_tip / 1e6,
                "carrier_arm_safety_at_gusset_tip": s.carrier_yield_mpa * 1e6 / sig_tip if tip_arm > 0 else math.inf,
                "gusset_free_edge_ratio": math.hypot(s.gusset_r1 - ro, s.gusset_h) / s.gusset_t,
                "gusset_free_edge_limit": 0.75 * math.sqrt(s.carrier_E_gpa * 1e3 / s.carrier_yield_mpa),
                "carrier_arm_tip_deflection_mm": defl * 1000.0, "column_moment_Nm": m_col, "column_axial_N": 4.0 * f_v,
                "column_stress_MPa": sig_c / 1e6, "column_safety": s.carrier_yield_mpa * 1e6 / sig_c}

    def worm(self):
        s = self.spec
        fric = math.degrees(math.atan(s.worm_mu))
        screw_lead = math.degrees(math.atan(s.screw_lead / (math.pi * s.screw_d2)))
        phi = math.atan(s.screw_mu)
        f_out = self.sizing()["hook_design_outward_N"]
        torque = f_out * 0.5 * s.screw_d2 * math.tan(math.radians(screw_lead) + phi)
        return {"worm_lead_deg": s.worm_lead_deg, "worm_friction_angle_deg": fric, "worm_self_locking": s.worm_lead_deg < fric,
                "screw_lead_angle_deg": screw_lead, "screw_friction_angle_deg": math.degrees(phi),
                "screw_torque_design_each_Nm": torque}

    def rail_window(self):
        s = self.spec
        lower, upper = -s.limit_margin, self.q_open + s.limit_margin
        si = s.shank_inner
        inner = (si - s.block_win_in + lower) - s.rail_r0                # 블록 안쪽 끝 - 레일 시작 (q = lower)
        outer = s.carrier_r - (si - s.block_win_out + upper)              # 레일 끝 - 블록 바깥 끝 (q = upper)
        return {"block_to_rail_start_mm": inner * 1000, "block_to_rail_end_mm": outer * 1000, "margin_mm": min(inner, outer) * 1000}

    # ---------- 여유 ----------
    @staticmethod
    def _box_xy(lo, hi, q=0.0):
        pts = np.array([(x, y) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])], float)
        pts[:, 0] += q
        return pts

    def release_radii(self):
        """해제 위치(q_release)에서 부품별 최대 반경 (m, 모서리 기준)."""
        q = self.q_release
        rad = lambda p: float(np.hypot(p[:, 0], p[:, 1]).max())  # noqa: E731
        return {"carrier": float(np.hypot(*self.carrier_poly.T).max()),
                "rails": max(rad(self._box_xy(lo, hi)) for lo, hi in self.rail_boxes),
                "carriage": rad(self._box_xy(*self.carriage_box, q)),
                "blocks": max(rad(self._box_xy(lo, hi, q)) for lo, hi in self.block_boxes),
                "shank": rad(self._segment_corners("shank", q)), "lip": rad(self._segment_corners("lip", q))}

    def clearances(self):
        c = super().clearances()
        for k in [k for k in c if k.startswith("C6_")]:
            del c[k]
        s = self.spec
        rr = self.release_radii()
        c["C6a_carriage_bottom_m"] = s.carriage_bottom
        c["C6a_limit_m"] = s.drum_top - (s.seat_drop + s.drum_top_tol + s.c6a_margin)
        c["C6b_carrier_to_wall_mm"] = (s.overpack_inner_r - rr["carrier"]) * 1000
        for k, v in rr.items():
            c[f"C6b_{k}_to_wall_release_mm"] = (s.overpack_inner_r - v) * 1000
        # C7 (옆 드럼) — 캐리지 모서리 (열림 위치) 도 본다
        so = self._box_xy(*self.carriage_box, self.q_open)
        c45, s45 = math.cos(math.pi / 4), math.sin(math.pi / 4)
        pts = np.c_[c45 * so[:, 0] - s45 * so[:, 1], s45 * so[:, 0] + c45 * so[:, 1]]
        p = s.pallet_pitch
        c["C7_carriage_diag_mm"] = (min(np.hypot(*(pts - np.array(n)).T).min() for n in ((p, 0.0), (0.0, p), (p, p))) - s.band_apex_r) * 1000
        return c

    # ---------- 검사 ----------
    def _check(self):
        s, p = self.spec, self.problems
        c, sz = self.clearances(), self.sizing()
        if s.band_apex_r - s.tip_grip < s.min_engagement - 1e-9:
            p.append(f"걸림 {1000 * (s.band_apex_r - s.tip_grip):.1f} mm < {1000 * s.min_engagement:.0f} mm (C2)")
        if s.tip_grip < s.band_tip_r:
            p.append("입술 끝이 밴드 아랫다리 끝보다 안쪽이다 — 몸체 쪽으로 너무 들어감")
        if c["C1_lip_to_body_mm"] < 1000 * s.min_body_gap - 1e-6:
            p.append(f"입술 끝-몸체 {c['C1_lip_to_body_mm']:.1f} mm < {1000 * s.min_body_gap:.0f} mm (C1)")
        if c["C3_shank_to_wall_release_mm"] < 1000 * s.gap - 1e-6:
            p.append(f"오버팩 안에서 풀 때 막대-안벽 {c['C3_shank_to_wall_release_mm']:.1f} mm < {1000 * s.gap:.0f} mm "
                     f"(C3: e + t + 3c = {c['C3_sum_e_t_3c_mm']:.1f} > {c['C3_annulus_mm']:.1f} mm)")
        if c["C3_lip_to_band_release_mm"] < 1000 * s.gap - 1e-6:
            p.append(f"해제 위치에서 입술이 밴드에서 {c['C3_lip_to_band_release_mm']:.1f} mm 만 벗어난다 (C3)")
        if c["C3_shank_to_band_grip_mm"] < 1000 * s.gap - 1e-6:
            p.append(f"파지 때 막대-밴드 {c['C3_shank_to_band_grip_mm']:.1f} mm < {1000 * s.gap:.0f} mm (C3)")
        if min(c["C7_diagonal_to_neighbor_band_mm"], c["C7_carriage_diag_mm"]) < 1000 * s.neighbor_clearance - 1e-6:
            p.append(f"팔레트: 열린 갈고리-옆 드럼 {min(c['C7_diagonal_to_neighbor_band_mm'], c['C7_carriage_diag_mm']):.0f} mm < "
                     f"{1000 * s.neighbor_clearance:.0f} mm (C7)")
        if c["C9_j6_margin_deg"] < s.min_lug_margin_deg - 1e-9:
            p.append(f"러그 회피 J6 여유 {c['C9_j6_margin_deg']:.1f}° < {s.min_lug_margin_deg}° (C9)")
        if s.seat_drop < s.drum_top_tol + 0.002:
            p.append("seat_drop 이 최상단 공차보다 작다 — 닫을 때 입술이 밴드에 걸릴 수 있다")
        if s.tip_grip < s.hoop_r and c["lip_lowest_zd_before_seat_m"] < s.hoop_top_z + 0.005:
            p.append("닫을 때 입술이 보강 링 #3 에 걸린다")
        if s.open_clearance < 0.010:
            p.append("열림 여유 < 10 mm")
        # C6'a: 닫는 동안 (seat_drop 만큼 더 낮을 때) 캐리지 아래면이 드럼 뚜껑 위
        if c["C6a_carriage_bottom_m"] > c["C6a_limit_m"] + 1e-9:
            p.append(f"C6'a 캐리지 아래면 {c['C6a_carriage_bottom_m']:.3f} m > {c['C6a_limit_m']:.3f} m — 닫을 때 드럼 뚜껑에 닿는다")
        # C6'b: 고정 캐리어 반경, 해제 위치의 모든 부품 반경
        if c["C6b_carrier_to_wall_mm"] < 1000 * s.carrier_wall_margin - 1e-6:
            p.append(f"C6'b 캐리어-오버팩 안벽 {c['C6b_carrier_to_wall_mm']:.1f} mm < {1000 * s.carrier_wall_margin:.0f} mm")
        for k, v in c.items():
            if k.startswith("C6b_") and k.endswith("_to_wall_release_mm") and v < 1000 * s.gap - 1e-6:
                p.append(f"C6'b 해제 위치에서 {k[4:-len('_to_wall_release_mm')]}-안벽 {v:.1f} mm < {1000 * s.gap:.0f} mm")
        # 강도 · 나사 · 질량 · 사용률
        if sz["min_safety_factor"] < s.min_safety_factor:
            p.append(f"강도 안전계수 {sz['min_safety_factor']:.2f} < {s.min_safety_factor}")
        if sz["band_safety_static"] < s.min_band_safety - 1e-9:
            p.append(f"밴드 굽힘 안전계수(정하중, 추정) {sz['band_safety_static']:.2f} < {s.min_band_safety}")
        if sz["screw_axial_N"] > s.screw_rating_N:
            p.append(f"나사 축력 {sz['screw_axial_N']:.0f} N > {s.screw_rating_N:.0f} N")
        if sz["rail_block_safety"] < s.block_min_safety - 1e-9:
            p.append(f"레일 블록 안전계수 {sz['rail_block_safety']:.2f} < {s.block_min_safety} (블록당 {sz['rail_block_load_N']:.0f} N)")
        rw = self.rail_window()
        if rw["margin_mm"] < 0:
            p.append(f"레일 구간: 블록이 레일 밖으로 나간다 (시작 쪽 {rw['block_to_rail_start_mm']:.1f} mm, 끝 쪽 {rw['block_to_rail_end_mm']:.1f} mm)")
        st = self.structural()
        if st["carrier_arm_safety"] < s.carrier_min_safety - 1e-9:
            p.append(f"캐리어 팔 안전계수 {st['carrier_arm_safety']:.2f} < {s.carrier_min_safety} (굽힘 {st['carrier_arm_stress_MPa']:.0f} MPa)")
        if st["carrier_arm_tip_deflection_mm"] > s.carrier_max_tip_deflection_mm + 1e-9:
            p.append(f"캐리어 팔 끝 처짐 {st['carrier_arm_tip_deflection_mm']:.2f} mm > {s.carrier_max_tip_deflection_mm} mm (캐리어 팔)")
        if st["column_safety"] < s.column_min_safety - 1e-9:
            p.append(f"기둥 안전계수 {st['column_safety']:.2f} < {s.column_min_safety} (조합 {st['column_stress_MPa']:.0f} MPa)")
        if s.gussets_per_arm > 0:
            if st["gusset_free_edge_ratio"] > st["gusset_free_edge_limit"] + 1e-9:
                p.append(f"보강판 자유 변 좌굴: 길이/두께 {st['gusset_free_edge_ratio']:.2f} > {st['gusset_free_edge_limit']:.2f}")
            if st["carrier_arm_safety_at_gusset_tip"] < s.carrier_min_safety - 1e-9:
                p.append(f"보강판 끝 팔 판 안전계수 {st['carrier_arm_safety_at_gusset_tip']:.2f} < {s.carrier_min_safety} "
                         f"(굽힘 {st['carrier_arm_stress_at_gusset_tip_MPa']:.1f} MPa)")
            if st["carrier_joint_safety"] < s.carrier_min_safety - 1e-9:
                p.append(f"보강판 기둥-캐리어 이음 안전계수 {st['carrier_joint_safety']:.2f} < {s.carrier_min_safety} "
                         f"(굽힘 {st['carrier_joint_stress_MPa']:.1f} MPa)")
        w = self.worm()
        if not w["worm_self_locking"]:
            p.append(f"웜 자기 잠금 실패: 리드각 {w['worm_lead_deg']}° >= 마찰각 {w['worm_friction_angle_deg']:.1f}°")
        if self.mass() > s.max_mass + 1e-9:
            p.append(f"그리퍼 질량 {self.mass():.1f} kg > {s.max_mass} kg")
        if s.drum_top > s.max_drum_top + 1e-9:
            p.append(f"플랜지 -> 드럼 윗면 {s.drum_top} m > {s.max_drum_top} m")
        u = self.robot_usage()
        if u["worst_pct"] > s.max_usage_pct:
            p.append(f"로봇 사용률 {u['worst']} {u['worst_pct']:.1f} % > {s.max_usage_pct} % (정격 {s.rated_mass} kg)")

    # ---------- 메시 ----------
    def meshes(self):
        """이름 -> (V, F). body_* 는 gripper_body(툴) 프레임, jaw_* 는 갈고리 링크 프레임 (원점 = 파지 입술 끝 반경)."""
        s = self.spec
        out = {}
        dowels = [xform(cylinder(0.005, -0.003, 0.0, 0.0006, 24), t=(x, 0.0, 0.0)) for x in (-0.05, 0.05)]
        out["adapter"] = merge(cylinder(s.adapter_radius, 0.0, s.adapter_height, 0.003, 64), *dowels)
        ro, ri, rf, tf = 0.5 * s.column_od, 0.5 * s.column_od - s.column_wall, s.column_flange_r, s.column_flange_t
        z0, z1, c = s.adapter_height, s.column_z1, 0.0015
        prof = [(ri, z0), (rf - c, z0), (rf, z0 + c), (rf, z0 + tf), (ro, z0 + tf), (ro, z1 - tf), (rf, z1 - tf),
                (rf, z1 - c), (rf - c, z1), (ri, z1)]
        out["column"] = revolve(prof, steps=64, full=True)
        cz, ch = s.carrier_chamfer, 0.001
        out["carrier"] = extrude(self.carrier_poly, [(s.carrier_z0, cz), (s.carrier_z0 + cz, 0.0), (s.carrier_z1 - ch, 0.0), (s.carrier_z1, ch)])
        out["rails"] = merge(*[xform(box_mesh(lo, hi, 0.001), _rz(q)) for q in HOOK_ANGLES for lo, hi in self.rail_boxes])
        out["screws"] = merge(*[xform(self._lay_x(0.07, 0.30, 0.007, s.screw_z), _rz(q)) for q in HOOK_ANGLES])
        if s.gussets_per_arm > 0:
            plate = self._gusset_plate()
            out["gussets"] = merge(*[xform(plate, _rz(q), _rz(q) @ np.array([0.0, c, 0.0]))
                                     for q in HOOK_ANGLES for c in self.gusset_offsets])
        o = np.array([s.tip_grip, 0.0, 0.0])
        out["jaw_carriage"] = xform(box_mesh(*self.carriage_box, 0.002), t=-o)
        out["jaw_blocks"] = xform(merge(*[box_mesh(lo, hi, 0.001) for lo, hi in self.block_boxes]), t=-o)
        half = 0.5 * self.arc_angle
        si, t = s.shank_inner, s.shank_thickness
        zl = self.lip_low_z
        shank = [(si, s.jaw_z0), (si + t, s.jaw_z0), (si + t, zl), (si, zl)]
        shank = chamfer_polygon(shank, [0.0, 0.0, 0.0015, 0.003])
        out["jaw_shank"] = xform(revolve(shank, -half, half, 24), t=-o)
        (x0, z0_), (x1, z1_) = self.lip_top
        n = np.array([math.sin(self.lip_pitch), math.cos(self.lip_pitch)])
        lip = np.array([(x0, z0_), (x1, z1_), (x1, z1_) + s.lip_thickness * n, (x0, z0_) + s.lip_thickness * n])
        lip = chamfer_polygon(lip, [0.002] * 4)
        out["jaw_lip"] = xform(revolve(lip, -half, half, 24), t=-o)
        return out

    @staticmethod
    def _lay_x(x0, x1, r, z):
        """x 축 방향 원기둥 (x0 ~ x1, 반경 r, 중심 높이 z)."""
        V, F = cylinder(r, x0, x1, 0.001, 24)
        rot = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])        # (x,y,z) -> (z, y, -x)
        V2 = np.asarray(V) @ rot.T
        V2 = np.c_[V2[:, 0], V2[:, 1], V2[:, 2] + z]
        return _orient(V2, F)

    # ---------- 출력 ----------
    def summary(self):
        sm = super().summary()
        s = self.spec
        r4 = lambda v: round(float(v), 4)  # noqa: E731
        sz, cl, rr = self.sizing(), self.clearances(), self.release_radii()
        sm["type"] = "200L 드럼 밴드 갈고리 그리퍼 v2 (산업용 형상: 4갈래 캐리어 + 레일 · 캐리지 + 호 막대 + 교체 입술)"
        sm["clearances"] = {k: r4(v) for k, v in cl.items()}
        sm["positions_lip_tip_radius_m"]["release_in_overpack"] = r4(s.tip_grip + self.q_release * math.cos(0.5 * self.arc_angle))   # 균형 잡은 q_release 기준
        sm["v2"] = {
            "shank_lever_m": r4(sz["shank_lever_m"]), "v1_shank_lever_m": 0.103,
            "carrier": {"radius_m": s.carrier_r, "max_vertex_radius_m": r4(rr["carrier"]), "area_m2": r4(self.carrier_area),
                        "thickness_m": r4(s.carrier_z1 - s.carrier_z0), "z_m": [s.carrier_z0, s.carrier_z1]},
            "carriage_bottom_tool_z_m": r4(s.carriage_bottom), "rail_centre_z_m": r4(s.rail_centre_z),
            "release_max_radius_m": {k: r4(v) for k, v in rr.items()},
            "rail_block": {"pitch_moment_Nm": r4(sz["rail_pitch_moment_Nm"]), "spacing_m": r4(self.block_spacing),
                           "load_each_N": r4(sz["rail_block_load_N"]), "C0_N": s.block_C0_N, "safety": r4(sz["rail_block_safety"])},
            "rail_window_mm": {k: r4(v) for k, v in self.rail_window().items()},
            "drive": {k: (r4(v) if not isinstance(v, bool) else v) for k, v in self.worm().items()},
            "meshes": ["adapter", "column", "carrier", "rails", "screws", "jaw_carriage", "jaw_blocks", "jaw_shank", "jaw_lip"],
        }
        for k in ("shank_lever_m", "shank_contact_offset_m", "rail_pitch_moment_Nm", "rail_block_spacing_m", "rail_block_load_N", "rail_block_safety"):
            sm["sizing"][k] = r4(sz[k])
        for k, v in self.structural().items():
            sm["sizing"][k] = r4(v)
        return sm

    def urdf(self, name="radial_gripper_v2"):
        s = self.spec
        out = ['<?xml version="1.0"?>', '<!-- GENERATED by gripper/radial_gripper_v2.py — do not edit -->',
               f'<robot name="{name}">']

        def inertial(b):
            i, c = b["inertia"], b["com"]
            return (f'    <inertial><origin xyz="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" rpy="0 0 0"/><mass value="{b["mass"]:.6f}"/>'
                    f'<inertia ixx="{max(i[0,0],1e-6):.6f}" ixy="{i[0,1]:.6f}" ixz="{i[0,2]:.6f}" iyy="{max(i[1,1],1e-6):.6f}" '
                    f'iyz="{i[1,2]:.6f}" izz="{max(i[2,2],1e-6):.6f}"/></inertial>')

        def vis(mesh, mat):
            return (f'    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="meshes/{mesh}.obj"/></geometry>'
                    f'<material name="{mat}"/></visual>')

        def col_box(center, size, rpy=(0.0, 0.0, 0.0)):
            return (f'    <collision><origin xyz="{center[0]:.6f} {center[1]:.6f} {center[2]:.6f}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>'
                    f'<geometry><box size="{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}"/></geometry></collision>')

        def col_cyl(r, z0, z1):
            return (f'    <collision><origin xyz="0 0 {0.5 * (z0 + z1):.6f}" rpy="0 0 0"/>'
                    f'<geometry><cylinder radius="{r:.6f}" length="{z1 - z0:.6f}"/></geometry></collision>')

        # 로봇 (FANUC M-900iB/700) USD 의 색과 동일: 노랑/검정/회색 + 교체 입술용 어두운 색
        for nm, rgba in (("fanuc_yellow", "1 1 0 1"), ("fanuc_black", "0 0 0 1"), ("fanuc_steel", "0.8 0.8 0.8 1"),
                         ("gripper_wear", "0.22 0.23 0.26 1")):
            out.append(f'  <material name="{nm}"><color rgba="{rgba}"/></material>')
        out.append('  <link name="gripper_body">')
        out.append(inertial(self.body_inertial))
        for m, mat in (("adapter", "fanuc_black"), ("column", "fanuc_yellow"), ("carrier", "fanuc_yellow"),
                       ("rails", "fanuc_steel"), ("screws", "fanuc_steel")):
            out.append(vis(m, mat))
        if s.gussets_per_arm > 0:
            out.append(vis("gussets", "fanuc_yellow"))     # 충돌은 단순 도형만 사용 (보강판은 얇음)
        out.append(col_cyl(s.adapter_radius, 0.0, s.adapter_height))
        out.append(col_cyl(0.5 * s.column_od, s.adapter_height, s.column_z1))
        out.append(col_cyl(s.carrier_disk_r, s.carrier_z0, s.carrier_z1))
        h = s.carrier_z1 - s.carrier_z0
        for q in HOOK_ANGLES:
            ctr = _rz(q) @ np.array([0.5 * self.arm_box_end, 0.0, 0.5 * (s.carrier_z0 + s.carrier_z1)])
            out.append(col_box(ctr, (self.arm_box_end, s.carrier_arm_width, h), (0.0, 0.0, q)))
        out.append('  </link>')
        o = np.array([s.tip_grip, 0.0, 0.0])
        hook_link = _moved(self.hook_grip, np.eye(3), -o)
        lo, hi = np.asarray(self.carriage_box[0]) - o, np.asarray(self.carriage_box[1]) - o
        for i, q in enumerate(HOOK_ANGLES):
            out.append(f'  <link name="hook_{i + 1}">')
            out.append(inertial(hook_link))
            for m, mat in (("jaw_carriage", "fanuc_yellow"), ("jaw_blocks", "fanuc_steel"), ("jaw_shank", "fanuc_black"),
                           ("jaw_lip", "gripper_wear")):
                out.append(vis(m, mat))
            out.append(col_box(0.5 * (lo + hi), hi - lo))
            for _, c, size, rpy in self.segments:
                out.append(col_box(np.asarray(c) - o, size, rpy))
            out.append('  </link>')
            j = _rz(q) @ o
            out.append(f'  <joint name="hook_{i + 1}_joint" type="prismatic"><parent link="gripper_body"/><child link="hook_{i + 1}"/>'
                       f'<origin xyz="{j[0]:.6f} {j[1]:.6f} {j[2]:.6f}" rpy="0 0 {q:.6f}"/><axis xyz="1 0 0"/>'
                       f'<limit lower="{-s.limit_margin:.6f}" upper="{self.q_open + s.limit_margin:.6f}" effort="{s.hook_force:.3f}" velocity="{s.hook_speed:.3f}"/></joint>')
        out.append('</robot>')
        return "\n".join(out) + "\n"

    def write(self, out_dir=OUT_DIR):
        out_dir = Path(out_dir)
        (out_dir / "meshes").mkdir(parents=True, exist_ok=True)
        for name, mesh in self.meshes().items():
            write_obj(out_dir / "meshes" / f"{name}.obj", mesh, name)
        (out_dir / "radial_gripper_v2.urdf").write_text(self.urdf(), encoding="utf-8")
        (out_dir / "radial_gripper_v2.json").write_text(json.dumps(self.summary(), indent=1, ensure_ascii=False), encoding="utf-8")
        return out_dir


def _report(g: RadialGripperV2):
    sm = g.summary()
    sz, cl, m, v2 = sm["sizing"], sm["clearances"], sm["mass_kg"], sm["v2"]
    print(f"상태: {sm['status']}")
    for pr in sm["problems"]:
        print("  -", pr)
    print(f"질량 {m['total']:.1f} kg (갈고리 {m['hook_each']:.2f} x 4), 무게중심 z {sm['com_tool0_m'][2]:.3f} m (v1 0.086), 최하단 {sm['length_from_flange_m']:.3f} m")
    print("  부품:", ", ".join(f"{k} {v:.1f}" for k, v in m.items() if k not in ("total", "hook_each")))
    pos = sm["positions_lip_tip_radius_m"]
    print(f"입술 끝 반경: 파지 {pos['grip']:.4f} / 오버팩 해제 {pos['release_in_overpack']:.4f} / 열림 {pos['open']:.4f} m "
          f"(관절 해제 {cl['stroke_release_mm']:.1f} / 열림 {cl['stroke_open_mm']:.1f} mm)")
    print(f"막대 레버 (입술 접촉 z {sz['contact_tool_z_m']:.4f} - 레일 중심 z {v2['rail_centre_z_m']:.4f}) = {1000 * v2['shank_lever_m']:.1f} mm (v1 103 mm), "
          f"막대 굽힘 {sz['stress_MPa']['shank_bending_tension']:.1f} MPa (v1 56.1), 최소 안전계수 {sz['min_safety_factor']:.1f}")
    print(f"갈고리당 설계 하중 {sz['hook_design_load_N']:.0f} N, 바깥 힘 {sz['hook_design_outward_N']:.0f} N, 밴드 굽힘(추정) 정하중 "
          f"{sz['band_bending_static_MPa']:.0f} MPa (안전계수 {sz['band_safety_static']:.2f})")
    rb = v2["rail_block"]
    print(f"레일 블록: 피치 모멘트 {rb['pitch_moment_Nm']:.1f} N·m, 블록 간격 {1000 * rb['spacing_m']:.0f} mm, 블록당 {rb['load_each_N']:.0f} N, "
          f"C0 {rb['C0_N'] / 1000:.0f} kN -> 안전계수 {rb['safety']:.2f}; 레일 구간 여유 {v2['rail_window_mm']['margin_mm']:.1f} mm "
          f"(시작 {v2['rail_window_mm']['block_to_rail_start_mm']:.1f} / 끝 {v2['rail_window_mm']['block_to_rail_end_mm']:.1f})")
    sz2 = sz
    print(f"캐리어 팔: 길이 {1000 * sz2['carrier_arm_length_m']:.0f} mm, 뿌리 모멘트 {sz2['carrier_arm_root_moment_Nm']:.0f} N·m, 굽힘 {sz2['carrier_arm_stress_MPa']:.1f} MPa "
          f"(안전계수 {sz2['carrier_arm_safety']:.2f}, 항복 {g.spec.carrier_yield_mpa:.0f}), 끝 처짐 {sz2['carrier_arm_tip_deflection_mm']:.3f} mm (<= {g.spec.carrier_max_tip_deflection_mm})")
    print(f"기둥: 축력 {sz2['column_axial_N']:.0f} N + 굽힘 {sz2['column_moment_Nm']:.0f} N·m -> 조합 {sz2['column_stress_MPa']:.1f} MPa (안전계수 {sz2['column_safety']:.2f})")
    d = v2["drive"]
    print(f"구동: 웜 리드각 {d['worm_lead_deg']}° < 마찰각 {d['worm_friction_angle_deg']:.1f}° (자기 잠금 {d['worm_self_locking']}), "
          f"나사 리드각 {d['screw_lead_angle_deg']:.1f}° (마찰각 {d['screw_friction_angle_deg']:.1f}°), 나사 토크(설계, 1개) {d['screw_torque_design_each_Nm']:.1f} N·m")
    print(f"C1 입술-몸체 {cl['C1_lip_to_body_mm']:.1f} mm | C3 해제 때 막대-안벽 {cl['C3_shank_to_wall_release_mm']:.1f} mm, 입술-밴드 {cl['C3_lip_to_band_release_mm']:.1f} mm | "
          f"C7 대각선 {cl['C7_diagonal_to_neighbor_band_mm']:.0f} (캐리지 {cl['C7_carriage_diag_mm']:.0f}) mm | C9 J6 여유 ±{cl['C9_j6_margin_deg']:.1f}°")
    print(f"C6'a 캐리지 아래면 {cl['C6a_carriage_bottom_m']:.3f} <= {cl['C6a_limit_m']:.3f} m | C6'b 캐리어 반경 {1000 * v2['carrier']['max_vertex_radius_m']:.1f} mm "
          f"(안벽까지 {cl['C6b_carrier_to_wall_mm']:.1f} mm), 해제 때 부품-안벽 mm: "
          + ", ".join(f"{k[4:-len('_to_wall_release_mm')]} {v:.1f}" for k, v in cl.items() if k.startswith("C6b_") and k.endswith("_to_wall_release_mm")))
    for k in ("robot_usage_rated", "robot_usage_design"):
        u = sm[k]
        print(f"로봇 사용률 @ {u['mass_kg']:.0f} kg: J4/J5 {u['m45']}%, J6 {u['m6']}%, 가반 {u['payload']}%, 관성 {u['i45']}% / {u['i6']}%")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--out", default=str(OUT_DIR))
    a = ap.parse_args()
    g = RadialGripperV2(strict=False)
    _report(g)
    if g.problems:
        sys.exit(1)
    if not a.check_only:
        print("written:", g.write(a.out))
