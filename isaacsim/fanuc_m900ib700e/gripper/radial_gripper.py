"""200L 드럼 밴드 갈고리 그리퍼 생성기 v1 — 설계값(RadialGripperSpec) -> 검사 -> URDF + 산정 JSON.

실행 (저장소 루트에서): python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper.py              # 검사 + 파일 생성
      python3 isaacsim/fanuc_m900ib700e/gripper/radial_gripper.py --check-only # 검사 결과만 출력
출력: isaacsim/fanuc_m900ib700e/assets/radial_gripper/radial_gripper.urdf, radial_gripper.json

개념 (PLAN_GRIPPER_OVERPACK320L.md v4 §2):
- 허브의 X자 레일 4개(툴 45°/135°/225°/315°, 팔레트 격자의 대각선)를 따라 갈고리 4개가 반경 방향으로 직선 이동한다.
- 갈고리 = 캐리지(허브 안) + 세로 막대 + 입술. 입술 윗면은 밴드 아랫면(V 단면 아랫다리, 약 31°)과 같은 경사라
  들어 올리면 경사면에 면으로 앉는다. 경사 때문에 갈고리가 바깥으로 밀리는 힘은 자기 잠금 나사가 받는다.
- 걸림은 얕게(10 mm) 한다: 200L 을 320L 오버팩에 넣은 뒤 밴드와 오버팩 안벽 사이(한쪽 31.3 mm) 안에서 풀려야 한다.
- 입술 · 막대는 밴드를 따라 휜 호 모양이다 (URDF 에서는 짧은 상자 n 개로 근사). 곧은 판이면 폭 120 mm 에서도 양 끝이
  원에서 약 6 mm 벗어나 가운데만 닿는다. 호 폭을 넓혀 밴드(2.0 mm 판) 굽힘 응력을 낮춘다 (band_bending 검사).
- 시뮬레이션: prismatic 관절 4개, 각각 같은 목표 위치. mimic 은 쓰지 않는다 (HANDOFF_ARM.md §8 T1).
  밴드는 시뮬레이션에서 강체라 밴드 강도는 이 생성기의 추정 검사로만 본다.

좌표: 링크 gripper_body = tool0 (원점 = 로봇 플랜지, +z = 플랜지에서 멀어지는 방향 = 드럼 쪽).
갈고리 관절 프레임은 z 축으로 45°+90°k 돌린 프레임이고 x 가 반경 바깥쪽이다. q = 0 이 파지, q > 0 이 열림.
드럼 높이 z_d (바닥 기준, 위로 +) 는 갈고리가 앉은 상태에서 tool z = drum_top + (drum_height - z_d) 이다.
드럼 치수: doc:200L 드럼 에셋 제원서 (MRW-PD-21-01 Rev.4 제작도면 2, 상세 C 는 축척 판독 ±3 mm).
설계 치수는 모두 초기값(assumed)이다. 검사를 통과하는 값으로 다듬는다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from xml.sax.saxutils import quoteattr

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import payload_check as pc  # noqa: E402

GRAVITY = 9.81
HOOK_ANGLES = tuple(math.radians(45.0 + 90.0 * k) for k in range(4))
ROBOT_DIR = Path(__file__).resolve().parents[1]   # isaacsim/fanuc_m900ib700e
OUT_DIR = ROBOT_DIR / "assets/radial_gripper"


@dataclass(frozen=True)
class RadialGripperSpec:
    robot: str = "m900ib700e"
    # ---- 작업물: 200L 드럼 (doc:200L 드럼 에셋 제원서) ----
    rated_mass: float = 380.0          # kg, 에셋 질량 상한 (100~380 균일 랜덤)
    design_mass: float = 400.0         # kg, 구조 설계 하중 (400 kg 초과는 들지 않는다)
    drum_height: float = 0.884         # m, 최상단
    drum_top_tol: float = 0.005        # m, 최상단 공차 ±5
    body_radius: float = 0.2835        # m, 몸체 567/2
    band_apex_r: float = 0.3075        # m, 밴드 V 꼭짓점 (외경 615)
    band_apex_z: float = 0.869         # m, 상세 C 축척
    band_tip_r: float = 0.286          # m, 밴드 아랫다리 끝 (상세 C 축척)
    band_tip_z: float = 0.856
    hoop_r: float = 0.2915             # m, 보강 링 #3 외경 583/2
    hoop_top_z: float = 0.818          # m, 보강 링 #3 윗면 (801 + 17)
    # ---- 320L 오버팩 (doc:320L 오버팩 에셋 제원 (추정)) ----
    overpack_inner_r: float = 0.3388   # m, 680/2 - 1.2
    overpack_top: float = 0.955        # m, 오버팩 최상단 (바닥 기준)
    overpack_floor: float = 0.0012     # m, 바닥판 두께 (200L 이 놓이는 높이)
    # ---- 팔레트 2x2 (assumed, 팔레트 크기 TODO) ----
    pallet_pitch: float = 0.625        # m, 드럼 중심 간격 (615 + 10)
    neighbor_clearance: float = 0.020  # m, 열린 갈고리 - 옆 드럼 밴드
    # ---- 하중 · 재료 ----
    design_accel: float = 5.0          # m/s^2 수직, 중력에 더함 (원래 위치 Newton_physics/code/quad_gripper.py:52, 이 저장소에는 없음)
    safety: float = 2.0                # 갈고리 분담 불균일 · 충격 (원래 위치 Newton_physics/code/quad_gripper.py:53, 이 저장소에는 없음)
    steel_yield_mpa: float = 690.0     # 막대 · 입술 (S690 급, assumed)
    min_safety_factor: float = 3.0
    screw_rating_N: float = 5000.0     # 자기 잠금 사다리꼴 나사 허용 축력 (assumed, 실물 TODO)
    # 밴드 (doc:200L 제원서 Section A-A 2.0t, 상세 C) — 추정 검사용
    band_thickness: float = 0.002      # m
    band_support_r: float = 0.292      # m, 아랫다리가 말린 테를 받치는 반경 (상세 C 축척, assumed)
    band_yield_mpa: float = 205.0      # SGI 강판 항복 하한 (assumed, 재질 등급 TODO)
    min_band_safety: float = 2.0       # 정하중(정격) 기준
    # ---- 예산 (PLAN v4 §1, §3 C5) ----
    max_mass: float = 90.0
    max_com_z: float = 0.10
    max_usage_pct: float = 80.0
    drum_top: float = 0.20             # m, 플랜지 -> 드럼 최상단 (갈고리가 앉은 상태, = TCP)
    max_drum_top: float = 0.20
    # ---- 갈고리 (PLAN v4 §2, §4-1) ----
    engagement: float = 0.010          # m, 밴드 꼭짓점에서 안쪽으로 (C2)
    min_engagement: float = 0.006
    min_body_gap: float = 0.005        # m, 입술 끝 - 몸체 벽 (C1)
    gap: float = 0.003                 # m, 틈 c: 막대-밴드, 해제 때 입술-밴드, 막대-오버팩 안벽 (C3)
    shank_thickness: float = 0.010     # m, 막대 반경 방향 두께 t
    hook_arc: float = 0.230            # m, 입술 호 길이 (접촉 반경 기준). 러그 회피 여유(C9)가 상한을 정한다
    hook_segments: int = 8             # URDF 근사 상자 수
    carriage_width: float = 0.120      # m, 캐리지 접선 방향 폭 (허브 안)
    lip_thickness: float = 0.015       # m, 입술 두께 (경사면에 수직)
    lip_inner_extra: float = 0.0       # m, 입술 끝을 접촉 시작점보다 더 안쪽으로
    seat_drop: float = 0.012           # m, 닫을 때 입술이 앉을 자리보다 낮은 거리 (공차 5 + 여유 7)
    open_clearance: float = 0.0175     # m, 열림 때 입술 끝 - 밴드 꼭짓점 (비전 위치 오차 ±10 mm, assumed)
    lug_half_angle_deg: float = 8.0    # 러그 반폭 (assumed, 돌출 TODO)
    min_lug_margin_deg: float = 15.0   # J6 각도 허용 하한
    hook_force: float = 2000.0         # N, prismatic effort
    hook_speed: float = 0.02           # m/s
    limit_margin: float = 0.002        # m, 관절 한계를 사용 범위(파지 0 ~ 열림)보다 넓힌 양. 목표가 한계와 같으면
                                       # Isaac 에서 갈고리가 한계에 끼었다 (2026-12-11 G3)
    # ---- 허브 (tool z: 플랜지부터) ----
    adapter_radius: float = 0.175
    adapter_height: float = 0.020
    hub_half: float = 0.10             # 중앙 블록 0.20 x 0.20
    hub_height: float = 0.095          # z 0.020 ~ 0.115 (C6)
    hub_arm_width: float = 0.10
    overpack_margin: float = 0.010     # m, 허브 아래면 - 오버팩 최상단
    carriage_len: float = 0.08         # m, 반경 방향
    carriage_height: float = 0.05
    # ---- 밀도 kg/m^3 ----
    density_adapter: float = 2810.0    # 알루미늄 7075
    density_hub: float = 1300.0        # 속이 빈 알루미늄 프레임의 유효값
    density_carriage: float = 2810.0
    density_steel: float = 7850.0
    # ---- 형상에 넣지 않은 질량 (kg) ----
    rail_mass_each: float = 1.5        # 리니어 레일 · 블록 (행정 40 mm)
    drive_mass_each: float = 4.0       # 나사 · 서보 · 감속기
    drive_radius: float = 0.20
    guide_mass_each: float = 1.0       # 센터링 가이드 (격자 축 방향)
    guide_radius: float = 0.30
    misc_mass: float = 5.0             # 엔코더 · 배선 · 볼트
    spare_mass: float = 8.0            # 예비 (허브 중심)

    # ---- 유도값 ----
    @property
    def slope(self):
        """밴드 아랫면 경사 (rad, 수평 기준)."""
        return math.atan2(self.band_apex_z - self.band_tip_z, self.band_apex_r - self.band_tip_r)

    def cone_z(self, r):
        """밴드 아랫면(원뿔)의 드럼 높이 z_d. 꼭짓점 바깥으로는 같은 경사로 연장."""
        return self.band_tip_z + (r - self.band_tip_r) * math.tan(self.slope)

    def tool_z(self, z_d):
        return self.drum_top + (self.drum_height - z_d)

    @property
    def tip_grip(self):
        return self.band_apex_r - self.engagement - self.lip_inner_extra

    @property
    def shank_inner(self):
        """파지 자세의 막대 안쪽 면 반경."""
        return self.band_apex_r + self.gap

    @property
    def tip_release(self):
        return self.band_apex_r + self.gap

    @property
    def tip_open(self):
        return self.band_apex_r + self.open_clearance

    @property
    def hub_bottom(self):
        return self.adapter_height + self.hub_height

    @property
    def hub_bottom_limit(self):
        """C6: 200L 이 오버팩 바닥에 놓였을 때 허브 아래면이 오버팩 최상단 + 여유보다 위."""
        rim_above_top = self.overpack_top - self.overpack_floor - self.drum_height
        return self.drum_top - rim_above_top - self.overpack_margin


# ---------- 질량 특성 도우미 ----------
def _box_body(mass, lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    a, b, c = hi - lo
    return {"mass": mass, "com": 0.5 * (lo + hi),
            "inertia": mass / 12.0 * np.diag([b * b + c * c, a * a + c * c, a * a + b * b])}


def _solid(density, lo, hi):
    return _box_body(density * float(np.prod(np.asarray(hi, float) - np.asarray(lo, float))), lo, hi)


def _point(mass, xyz):
    return {"mass": mass, "com": np.asarray(xyz, float), "inertia": np.zeros((3, 3))}


def _combine(*bodies):
    mass = sum(b["mass"] for b in bodies)
    com = sum(b["mass"] * b["com"] for b in bodies) / mass
    inertia = np.zeros((3, 3))
    for b in bodies:
        d = b["com"] - com
        inertia += b["inertia"] + b["mass"] * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return {"mass": mass, "com": com, "inertia": inertia}


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _moved(body, rot, offset):
    return {"mass": body["mass"], "com": rot @ body["com"] + offset, "inertia": rot @ body["inertia"] @ rot.T}


class RadialGripper:
    def __init__(self, spec: RadialGripperSpec | None = None, strict: bool = True):
        self.spec = s = spec or RadialGripperSpec()
        self._hook_geometry()
        self.problems: list[str] = []
        self._mass_properties()
        self._check()
        if strict and self.problems:
            raise ValueError("RadialGripperSpec: " + "; ".join(self.problems))

    # ---------- 형상 (툴 프레임에서 갈고리 1개, 반경 방향 = +x, 파지 · 앉은 자세) ----------
    def _hook_geometry(self):
        s = self.spec
        a = s.slope
        # 입술 윗면 단면: 입술 끝(tip_grip)에서 막대 안쪽 면(shank_inner)까지, 밴드 경사면 위
        x0, x1 = s.tip_grip, s.shank_inner
        z0, z1 = s.tool_z(s.cone_z(x0)), s.tool_z(s.cone_z(x1))
        self.lip_top = ((x0, z0), (x1, z1))
        self.lip_pitch = a
        lip_len = math.hypot(x1 - x0, z1 - z0)
        normal = np.array([math.sin(a), math.cos(a)])                  # (x, z): 윗면에서 입술 안쪽(드럼 아래쪽)
        top_mid = np.array([0.5 * (x0 + x1), 0.5 * (z0 + z1)])
        lip_c = top_mid + 0.5 * s.lip_thickness * normal
        self.lip_low_z = max(z0, z1) + s.lip_thickness / math.cos(a)
        t = s.shank_thickness
        self.shank_outer = x1 + t
        contact_r = 0.5 * (max(x0, s.band_tip_r) + min(x1, s.band_apex_r))
        self.arc_angle = s.hook_arc / contact_r                         # 호 전체 각 (rad)
        n = s.hook_segments
        dphi = self.arc_angle / n
        self.segments = []   # (이름, 중심 xyz, 크기 xyz, rpy) — 툴 프레임, 갈고리 방향 = +x
        for i in range(n):
            phi = -0.5 * self.arc_angle + (i + 0.5) * dphi
            R = _rz(phi)
            lip_w = 2 * x1 * math.tan(0.5 * dphi)                       # 막대 쪽 반경에서 틈 없이
            sh_w = 2 * (x1 + t) * math.tan(0.5 * dphi)
            self.segments.append(("lip", R @ np.array([lip_c[0], 0.0, lip_c[1]]), (lip_len, lip_w, s.lip_thickness), (0.0, a, phi)))
            sh_c = np.array([x1 + t / 2, 0.0, 0.5 * (s.hub_bottom + self.lip_low_z)])
            self.segments.append(("shank", R @ sh_c, (t, sh_w, self.lip_low_z - s.hub_bottom), (0.0, 0.0, phi)))
        cx = x1 + t / 2
        self.carriage_box = ((cx - s.carriage_len / 2, -s.carriage_width / 2, s.hub_bottom - s.carriage_height),
                             (cx + s.carriage_len / 2, s.carriage_width / 2, s.hub_bottom))
        # 호 끝 조각은 x 방향 이동량의 cos 만큼만 반경 방향으로 물러난다 -> 해제 · 열림 관절 이동량을 그만큼 늘린다
        edge = 0.5 * self.arc_angle
        self.q_release = (s.tip_release - s.tip_grip) / math.cos(edge)
        self.q_open = (s.tip_open - s.tip_grip) / math.cos(edge)

    def _segment_corners(self, kind, q=0.0):
        """조각 상자들의 xy 꼭짓점 (갈고리를 x 로 q 만큼 옮긴 상태)."""
        pts = []
        for name, c, size, rpy in self.segments:
            if name != kind:
                continue
            R = _rz(rpy[2]) @ _ry(rpy[1])
            for sx in (-0.5, 0.5):
                for sy in (-0.5, 0.0, 0.5):           # 0: 면의 가운데 (반경이 가장 작은 점)
                    for sz in (-0.5, 0.5):
                        pts.append(c + R @ (np.array(size) * np.array([sx, sy, sz])))
        p = np.array(pts)
        p[:, 0] += q
        return p

    def _hook_body(self):
        s = self.spec
        parts = [_solid(s.density_carriage, *self.carriage_box)]
        for name, c, size, rpy in self.segments:
            b = _box_body(s.density_steel * float(np.prod(size)), -0.5 * np.array(size), 0.5 * np.array(size))
            parts.append(_moved(b, _rz(rpy[2]) @ _ry(rpy[1]), np.asarray(c)))
        return _combine(*parts)

    # ---------- 질량 ----------
    def _mass_properties(self):
        s = self.spec
        r, h = s.adapter_radius, s.adapter_height
        adapter = {"mass": s.density_adapter * math.pi * r * r * h, "com": np.array([0.0, 0.0, h / 2])}
        adapter["inertia"] = adapter["mass"] * np.diag([(3 * r * r + h * h) / 12] * 2 + [r * r / 2])
        z0, z1 = s.adapter_height, s.hub_bottom
        self.hub_center_box = ((-s.hub_half, -s.hub_half, z0), (s.hub_half, s.hub_half, z1))
        arm_end = self.shank_outer + self.q_open + 0.02
        self.hub_arm_box = ((s.hub_half * 0.7, -s.hub_arm_width / 2, z0), (arm_end, s.hub_arm_width / 2, z1))
        hub = _combine(_solid(s.density_hub, *self.hub_center_box),
                       *[_moved(_solid(s.density_hub, *self.hub_arm_box), _rz(q), np.zeros(3)) for q in HOOK_ANGLES])
        zm = 0.5 * (z0 + z1)
        rails = [_point(s.rail_mass_each, _rz(q) @ np.array([0.5 * (s.hub_half + arm_end), 0.0, z1 - 0.01])) for q in HOOK_ANGLES]
        drives = [_point(s.drive_mass_each, _rz(q) @ np.array([s.drive_radius, 0.0, zm])) for q in HOOK_ANGLES]
        guides = [_point(s.guide_mass_each, _rz(q - math.pi / 4) @ np.array([s.guide_radius, 0.0, z1])) for q in HOOK_ANGLES]
        self.parts = {"adapter": adapter, "hub": hub, "rails_x4": _combine(*rails), "drives_x4": _combine(*drives),
                      "guides_x4": _combine(*guides), "misc": _point(s.misc_mass, (0.0, 0.0, zm)),
                      "spare": _point(s.spare_mass, (0.0, 0.0, zm))}
        self.body_inertial = _combine(*self.parts.values())
        self.hook_grip = self._hook_body()
        hooks = [_moved(self.hook_grip, _rz(q), np.zeros(3)) for q in HOOK_ANGLES]
        self.total = _combine(self.body_inertial, *hooks)

    def mass(self):
        return self.total["mass"]

    def gripper_body_for_check(self):
        t = self.total
        return pc.Body("gripper", t["mass"], float(t["com"][2]), float(np.hypot(*t["com"][:2])),
                       float(t["inertia"][0, 0]), float(t["inertia"][2, 2]))

    def robot_usage(self, mass=None):
        s = self.spec
        load = pc.overpack(s.rated_mass if mass is None else mass, s.drum_top, s.drum_height, s.band_apex_r)
        return pc.usage(pc.ROBOTS[s.robot], [self.gripper_body_for_check(), load])

    # ---------- 하중 · 강도 ----------
    def sizing(self):
        s = self.spec
        a = s.slope
        static = s.rated_mass * GRAVITY / 4.0
        f = s.design_mass * (GRAVITY + s.design_accel) / 4.0 * s.safety      # 갈고리당 설계 수직 하중
        outward = f * math.tan(a)                                           # 경사면이 바깥으로 미는 힘 (마찰 무시, 보수적)
        normal = f / math.cos(a)
        (x0, z0), (x1, z1) = self.lip_top
        contact_x = 0.5 * (max(x0, s.band_tip_r) + min(x1, s.band_apex_r))  # 입술이 밴드에 닿는 구간의 중앙
        contact_z = s.tool_z(s.cone_z(contact_x))
        t = s.shank_thickness
        w = s.hook_arc * self.shank_outer / contact_x                       # 막대 호 길이 (막대 반경)
        shank_x = self.shank_outer - t / 2
        shank_len = contact_z - s.hub_bottom
        m_shank = outward * shank_len + f * (shank_x - contact_x)
        lip_arm = (x1 - contact_x) / math.cos(a)
        stress = {
            "shank_bending_tension": 6 * m_shank / (w * t ** 2) + f / (w * t),
            "lip_root_bending": 6 * normal * lip_arm / (s.hook_arc * s.lip_thickness ** 2),
        }
        stress_mpa = {k: v / 1e6 for k, v in stress.items()}
        sf = {k: s.steel_yield_mpa / v for k, v in stress_mpa.items()}
        contact_len = (min(x1, s.band_apex_r) - max(x0, s.band_tip_r)) / math.cos(a)
        e_shank = 200e9 * w * t ** 3 / 12
        # 밴드 아랫다리 굽힘 (추정): 입술 접촉 중앙 ~ 말린 테 받침 사이 외팔보, 폭 = 입술 호 길이
        band_lever = max(contact_x - s.band_support_r, 0.0) / math.cos(a)
        def band_mpa(vertical):
            q = vertical / math.cos(a) / s.hook_arc
            return 6 * q * band_lever / s.band_thickness ** 2 / 1e6
        band_static = band_mpa(static)
        band_dynamic = band_mpa(s.rated_mass * (GRAVITY + s.design_accel) / 4.0)
        return {
            "slope_deg": math.degrees(a),
            "hook_static_load_N": static, "hook_static_outward_N": static * math.tan(a),
            "hook_design_load_N": f, "hook_design_outward_N": outward, "hook_design_normal_N": normal,
            "screw_axial_N": outward,
            "engagement_mm": (s.band_apex_r - s.tip_grip) * 1000,
            "contact_r_m": contact_x, "contact_tool_z_m": contact_z, "contact_length_mm": contact_len * 1000,
            "hook_arc_mm": s.hook_arc * 1000, "hook_arc_deg": math.degrees(self.arc_angle),
            "band_contact_fraction": 4 * s.hook_arc / (2 * math.pi * contact_x),
            "band_lever_mm": band_lever * 1000,
            "band_bending_static_MPa": band_static, "band_bending_accel_MPa": band_dynamic,
            "band_safety_static": s.band_yield_mpa / band_static if band_static else float("inf"),
            "band_safety_accel": s.band_yield_mpa / band_dynamic if band_dynamic else float("inf"),
            "shank_length_m": shank_len, "shank_tip_deflection_mm": outward * shank_len ** 3 / (3 * e_shank) * 1000,
            "stress_MPa": stress_mpa, "safety_factor": sf, "min_safety_factor": min(sf.values()),
        }

    def clearances(self):
        """C1 · C3 · C6 · C7 · C9 여유 (m, deg). 호 모양 조각의 꼭짓점으로 계산한다."""
        s = self.spec
        rad = lambda p: np.hypot(p[:, 0], p[:, 1])  # noqa: E731
        lip_grip = self._segment_corners("lip", 0.0)
        lip_rel = self._segment_corners("lip", self.q_release)
        sh_grip = self._segment_corners("shank", 0.0)
        sh_rel = self._segment_corners("shank", self.q_release)
        sh_open = self._segment_corners("shank", self.q_open)
        # C7: 열린 갈고리(45° 방향) 꼭짓점 -> 옆 드럼 축까지 거리 - 밴드 반경
        c45, s45 = math.cos(math.pi / 4), math.sin(math.pi / 4)
        pts = np.c_[c45 * sh_open[:, 0] - s45 * sh_open[:, 1], s45 * sh_open[:, 0] + c45 * sh_open[:, 1]]
        p = s.pallet_pitch
        diag = min(np.hypot(*(pts - np.array(n)).T).min() for n in ((p, 0.0), (0.0, p), (p, p))) - s.band_apex_r
        axis = p - rad(sh_open).max() - s.band_apex_r       # 갈고리를 격자 축 방향에 둔 경우
        hook_half_deg = math.degrees(np.abs(np.arctan2(sh_grip[:, 1], sh_grip[:, 0])).max())
        lip_low_zd = s.drum_height - (self.lip_low_z + s.seat_drop - s.drum_top)
        return {
            "C1_lip_to_body_mm": (rad(lip_grip).min() - s.body_radius) * 1000,
            "C3_sum_e_t_3c_mm": (s.engagement + s.shank_thickness + 3 * s.gap) * 1000,
            "C3_annulus_mm": (s.overpack_inner_r - s.band_apex_r) * 1000,
            "C3_lip_to_band_release_mm": (rad(lip_rel).min() - s.band_apex_r) * 1000,
            "C3_shank_to_wall_release_mm": (s.overpack_inner_r - rad(sh_rel).max()) * 1000,
            "C3_shank_to_wall_grip_mm": (s.overpack_inner_r - rad(sh_grip).max()) * 1000,
            "C3_shank_to_band_grip_mm": (rad(sh_grip).min() - s.band_apex_r) * 1000,
            "C6_hub_bottom_m": s.hub_bottom, "C6_hub_bottom_limit_m": s.hub_bottom_limit,
            "C7_diagonal_to_neighbor_band_mm": diag * 1000,
            "C7_if_on_grid_axis_mm": axis * 1000,
            "C9_j6_margin_deg": 45.0 - hook_half_deg - s.lug_half_angle_deg,
            "seat_drop_mm": s.seat_drop * 1000,
            "lip_lowest_zd_before_seat_m": lip_low_zd,
            "stroke_release_mm": self.q_release * 1000, "stroke_open_mm": self.q_open * 1000,
        }

    # ---------- 검사 ----------
    def _check(self):
        s, p = self.spec, self.problems
        c = self.clearances()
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
            p.append(f"파지 때 막대-밴드 {c['C3_shank_to_band_grip_mm']:.1f} mm < {1000 * s.gap:.0f} mm")
        if s.hub_bottom > s.hub_bottom_limit + 1e-9:
            p.append(f"허브 아래면 {s.hub_bottom:.3f} m > {s.hub_bottom_limit:.3f} m — 오버팩 입구에 닿는다 (C6)")
        if c["C7_diagonal_to_neighbor_band_mm"] < 1000 * s.neighbor_clearance - 1e-6:
            p.append(f"팔레트: 열린 갈고리-옆 드럼 {c['C7_diagonal_to_neighbor_band_mm']:.0f} mm < "
                     f"{1000 * s.neighbor_clearance:.0f} mm (C7)")
        if c["C9_j6_margin_deg"] < s.min_lug_margin_deg - 1e-9:
            p.append(f"러그 회피 J6 여유 {c['C9_j6_margin_deg']:.1f}° < {s.min_lug_margin_deg}° (C9)")
        if s.seat_drop < s.drum_top_tol + 0.002:
            p.append("seat_drop 이 최상단 공차보다 작다 — 닫을 때 입술이 밴드에 걸릴 수 있다")
        if s.tip_grip < s.hoop_r and c["lip_lowest_zd_before_seat_m"] < s.hoop_top_z + 0.005:
            p.append("닫을 때 입술이 보강 링 #3 에 걸린다")
        if s.open_clearance < 0.010:
            p.append("열림 여유 < 10 mm")
        sz = self.sizing()
        if sz["min_safety_factor"] < s.min_safety_factor:
            p.append(f"강도 안전계수 {sz['min_safety_factor']:.2f} < {s.min_safety_factor}")
        if sz["band_safety_static"] < s.min_band_safety - 1e-9:
            p.append(f"밴드 굽힘 안전계수(정하중, 추정) {sz['band_safety_static']:.2f} < {s.min_band_safety} "
                     f"— 입술 호를 넓히거나 갈고리를 늘릴 것")
        if sz["screw_axial_N"] > s.screw_rating_N:
            p.append(f"나사 축력 {sz['screw_axial_N']:.0f} N > {s.screw_rating_N:.0f} N")
        if self.mass() > s.max_mass + 1e-9:
            p.append(f"그리퍼 질량 {self.mass():.1f} kg > {s.max_mass} kg")
        if self.total["com"][2] > s.max_com_z + 1e-9:
            p.append(f"그리퍼 무게중심 {self.total['com'][2]:.3f} m > {s.max_com_z} m")
        if s.drum_top > s.max_drum_top + 1e-9:
            p.append(f"플랜지 -> 드럼 윗면 {s.drum_top} m > {s.max_drum_top} m")
        u = self.robot_usage()
        if u["worst_pct"] > s.max_usage_pct:
            p.append(f"로봇 사용률 {u['worst']} {u['worst_pct']:.1f} % > {s.max_usage_pct} % (정격 {s.rated_mass} kg)")

    # ---------- 출력 ----------
    def summary(self):
        s = self.spec
        r4 = lambda v: round(float(v), 4)  # noqa: E731
        u_rated, u_design = self.robot_usage(), self.robot_usage(s.design_mass)
        sz, cl = self.sizing(), self.clearances()
        return {
            "type": "200L 드럼 밴드 갈고리 그리퍼 v1 (반경 슬라이드 4개, 자기 잠금 나사)",
            "status": "ok" if not self.problems else "problems",
            "problems": self.problems,
            "spec": asdict(s),
            "mass_kg": {"total": r4(self.mass()), "hook_each": r4(self.hook_grip["mass"]),
                        **{k: r4(v["mass"]) for k, v in self.parts.items()}},
            "com_tool0_m": [r4(v) for v in self.total["com"]],
            "length_from_flange_m": r4(self.lip_low_z),
            "positions_lip_tip_radius_m": {"grip": r4(s.tip_grip), "release_in_overpack": r4(s.tip_release),
                                           "open": r4(s.tip_open)},
            "joint_targets_m": {"grip": 0.0, "release_in_overpack": r4(self.q_release), "open": r4(self.q_open)},
            "sizing": {k: (r4(v) if not isinstance(v, dict) else {kk: r4(vv) for kk, vv in v.items()}) for k, v in sz.items()},
            "clearances": {k: r4(v) for k, v in cl.items()},
            "robot_usage_rated": {"mass_kg": s.rated_mass, **{k: round(v, 1) for k, v in u_rated["pct"].items()}},
            "robot_usage_design": {"mass_kg": s.design_mass, **{k: round(v, 1) for k, v in u_design["pct"].items()}},
            "joints": {"type": "prismatic", "lower_m": -s.limit_margin, "upper_m": r4(self.q_open + s.limit_margin),
                       "effort_N": s.hook_force, "velocity_m_s": s.hook_speed},
        }

    def urdf(self, name="radial_gripper"):
        s = self.spec
        out = ['<?xml version="1.0"?>', '<!-- GENERATED by gripper/radial_gripper.py — do not edit -->',
               f'<robot name={quoteattr(name)}>']

        def inertial(b):
            i, c = b["inertia"], b["com"]
            return (f'    <inertial><origin xyz="{c[0]:.6f} {c[1]:.6f} {c[2]:.6f}" rpy="0 0 0"/><mass value="{b["mass"]:.6f}"/>'
                    f'<inertia ixx="{max(i[0,0],1e-6):.6f}" ixy="{i[0,1]:.6f}" ixz="{i[0,2]:.6f}" iyy="{max(i[1,1],1e-6):.6f}" '
                    f'iyz="{i[1,2]:.6f}" izz="{max(i[2,2],1e-6):.6f}"/></inertial>')

        def geom(center, size, rpy, mat):
            g = (f'<origin xyz="{center[0]:.6f} {center[1]:.6f} {center[2]:.6f}" rpy="{rpy[0]:.6f} {rpy[1]:.6f} {rpy[2]:.6f}"/>'
                 f'<geometry><box size="{size[0]:.6f} {size[1]:.6f} {size[2]:.6f}"/></geometry>')
            return f'    <visual>{g}<material name="{mat}"/></visual>\n    <collision>{g}</collision>'

        def box(lo, hi, yaw=0.0, mat="gripper_yellow", off=np.zeros(3)):
            lo, hi = np.asarray(lo, float), np.asarray(hi, float)
            return geom(_rz(yaw) @ (0.5 * (lo + hi)) + off, hi - lo, (0.0, 0.0, yaw), mat)

        out.append('  <material name="gripper_yellow"><color rgba="0.95 0.70 0.27 1"/></material>')
        out.append('  <material name="gripper_black"><color rgba="0.13 0.13 0.14 1"/></material>')
        out.append('  <link name="gripper_body">')
        out.append(inertial(self.body_inertial))
        r, h = s.adapter_radius, s.adapter_height
        cyl = f'<origin xyz="0 0 {h/2:.6f}" rpy="0 0 0"/><geometry><cylinder radius="{r:.6f}" length="{h:.6f}"/></geometry>'
        out.append(f'    <visual>{cyl}<material name="gripper_black"/></visual>\n    <collision>{cyl}</collision>')
        out.append(box(*self.hub_center_box))
        for q in HOOK_ANGLES:
            out.append(box(*self.hub_arm_box, yaw=q))
        out.append('  </link>')
        # 갈고리: 링크 원점 = 파지 자세의 입술 끝 반경, tool z 0 (관절 프레임)
        o = np.array([s.tip_grip, 0.0, 0.0])
        hook_link = _moved(self.hook_grip, np.eye(3), -o)
        for i, q in enumerate(HOOK_ANGLES):
            out.append(f'  <link name="hook_{i + 1}">')
            out.append(inertial(hook_link))
            out.append(box(*self.carriage_box, mat="gripper_black", off=-o))
            for _, c, size, rpy in self.segments:
                out.append(geom(np.asarray(c) - o, size, rpy, "gripper_black"))
            out.append('  </link>')
            j = _rz(q) @ o
            out.append(f'  <joint name="hook_{i + 1}_joint" type="prismatic"><parent link="gripper_body"/><child link="hook_{i + 1}"/>'
                       f'<origin xyz="{j[0]:.6f} {j[1]:.6f} {j[2]:.6f}" rpy="0 0 {q:.6f}"/><axis xyz="1 0 0"/>'
                       f'<limit lower="{-s.limit_margin:.6f}" upper="{self.q_open + s.limit_margin:.6f}" effort="{s.hook_force:.3f}" velocity="{s.hook_speed:.3f}"/></joint>')
        out.append('</robot>')
        return "\n".join(out) + "\n"

    def write(self, out_dir=OUT_DIR):
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / "radial_gripper.urdf").write_text(self.urdf(), encoding="utf-8")
        (out_dir / "radial_gripper.json").write_text(json.dumps(self.summary(), indent=1, ensure_ascii=False), encoding="utf-8")
        return out_dir


def _report(g: RadialGripper):
    sm = g.summary()
    sz, cl, m = sm["sizing"], sm["clearances"], sm["mass_kg"]
    print(f"상태: {sm['status']}")
    for pr in sm["problems"]:
        print("  -", pr)
    print(f"질량 {m['total']:.1f} kg (갈고리 {m['hook_each']:.2f} x 4), 무게중심 z {sm['com_tool0_m'][2]:.3f} m, "
          f"최하단 {sm['length_from_flange_m']:.3f} m")
    print("  부품:", ", ".join(f"{k} {v:.1f}" for k, v in m.items() if k not in ("total", "hook_each")))
    pos = sm["positions_lip_tip_radius_m"]
    print(f"입술 끝 반경: 파지 {pos['grip']:.4f} / 오버팩 해제 {pos['release_in_overpack']:.4f} / 열림 {pos['open']:.4f} m "
          f"(관절 해제 {cl['stroke_release_mm']:.1f} / 열림 {cl['stroke_open_mm']:.1f} mm)")
    print(f"입술 호 {sz['hook_arc_mm']:.0f} mm ({sz['hook_arc_deg']:.1f}°, 둘레의 {100 * sz['band_contact_fraction']:.0f} %), "
          f"밴드 굽힘(추정) 정하중 {sz['band_bending_static_MPa']:.0f} MPa (안전계수 {sz['band_safety_static']:.2f}), "
          f"가속 포함 {sz['band_bending_accel_MPa']:.0f} MPa ({sz['band_safety_accel']:.2f})")
    print(f"경사 {sz['slope_deg']:.1f}°, 걸림 {sz['engagement_mm']:.1f} mm, 접촉 길이 {sz['contact_length_mm']:.1f} mm")
    print(f"갈고리당 설계 하중 {sz['hook_design_load_N']:.0f} N, 바깥 힘 {sz['hook_design_outward_N']:.0f} N "
          f"(정하중 {sz['hook_static_load_N']:.0f} / {sz['hook_static_outward_N']:.0f} N)")
    print("  응력 MPa:", ", ".join(f"{k} {v:.1f}" for k, v in sz["stress_MPa"].items()),
          f"-> 최소 안전계수 {sz['min_safety_factor']:.1f}, 막대 처짐 {sz['shank_tip_deflection_mm']:.2f} mm")
    print(f"C1 입술-몸체 {cl['C1_lip_to_body_mm']:.1f} mm | C3 e+t+3c {cl['C3_sum_e_t_3c_mm']:.1f} <= {cl['C3_annulus_mm']:.1f} mm, "
          f"해제 때 막대-안벽 {cl['C3_shank_to_wall_release_mm']:.1f} mm | C6 허브 아래 {cl['C6_hub_bottom_m']:.3f} <= "
          f"{cl['C6_hub_bottom_limit_m']:.3f} m")
    print(f"C7 대각선 갈고리-옆 드럼 {cl['C7_diagonal_to_neighbor_band_mm']:.0f} mm (축 방향이면 {cl['C7_if_on_grid_axis_mm']:.0f} mm) | "
          f"C9 J6 여유 ±{cl['C9_j6_margin_deg']:.1f}°")
    for k in ("robot_usage_rated", "robot_usage_design"):
        u = sm[k]
        print(f"로봇 사용률 @ {u['mass_kg']:.0f} kg: J4/J5 {u['m45']}%, J6 {u['m6']}%, 가반 {u['payload']}%, 관성 {u['i45']}% / {u['i6']}%")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check-only", action="store_true")
    ap.add_argument("--out", default=str(OUT_DIR))
    a = ap.parse_args()
    g = RadialGripper(strict=False)
    _report(g)
    if g.problems:
        sys.exit(1)
    if not a.check_only:
        print("written:", g.write(a.out))
