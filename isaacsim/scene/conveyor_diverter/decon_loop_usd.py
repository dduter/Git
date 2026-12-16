"""제염 루프의 벨트 · 모듈 · 레일을 USD 스테이지에 만들고, 재생 중에 벨트 · 모듈 속도와 셔터를 씁니다 (Isaac Sim 파이썬에서만 import).

  attach_decon(stage, spec)                      벨트 · 모듈 · 레일 충돌체를 spec.prim_path 아래에 (보이지 않음, purpose = guide)
                                                 + 부스 안 · 불합격 벨트 그림, 불합격 벨트 개구부 · 셔터 (그림만)
  set_lane(stage, spec, name, factor)            벨트 하나를 정격의 factor 배로
  set_module(stage, spec, name, velocity)        모듈 하나의 표면 속도 (월드 xy, m/s)
  shutter_leaves(stage, spec) / set_shutter(...)  부스 입구 · 통과 · 불합격 셔터 (ShutterLeaf 를 올림)

모든 벨트 · 모듈은 PhysxSurfaceVelocityAPI 를 가진 kinematic 강체입니다 (diverter_usd.py 와 같은 방식). 그림은 시설
벨트(facility_builder 의 컨베이어)와 같은 판 · 벨트 · 레일 치수와 시설 재질을 씁니다. 시설 USD 는 고치지 않고, 끄거나
바꿀 시설 prim 은 이 USD 레이어에서만 끕니다.
"""
from __future__ import annotations

import math

from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

from .bypass_tunnel_usd import LINEAR_ATTR, _surface
from .decon_loop import EAST, FAIL_CHUTE, INTAKE, RETURN, TURN, WASH, DeconSpec
from .diverter_usd import _collider, _cube, _physics_material, _place

LOOKS = "/World/Facility/Looks"
# 시설 재질이 없을 때(시설을 다시 내보내 이름이 바뀜) 쓰는 색
FALLBACK = {"SteelCarbon": (0.20, 0.21, 0.23), "RubberDark": (0.10, 0.10, 0.11), "SteelStainless": (0.55, 0.57, 0.60),
            "SafetyAmber": (0.95, 0.62, 0.10), "ScannerYellow": (0.95, 0.85, 0.15), "DeconBlackBox": (0.22, 0.24, 0.27)}
BED_DEPTH, BELT_SKIN, RAIL_H, RAIL_T, LEG = 0.14, 0.03, 0.07, 0.045, 0.08     # facility_builder 의 컨베이어와 같음


def attach_decon(stage, spec: DeconSpec) -> str:
    """벨트(Lanes/*) · 모듈(Modules/*) · 레일(Rails/*) 을 만들고 시설의 불합격 직행 컨베이어 그림을 끕니다. 루프 prim 경로를 돌려줍니다."""
    root = spec.prim_path
    UsdGeom.Xform.Define(stage, root)
    UsdGeom.Scope.Define(stage, f"{root}/Looks")
    belt_material = _physics_material(stage, f"{root}/Looks/BeltPhysics", spec.friction_belt_static, spec.friction_belt_dynamic)
    guide_material = _physics_material(stage, f"{root}/Looks/GuidePhysics", spec.friction_guide, spec.friction_guide, "min")
    UsdGeom.Xform.Define(stage, f"{root}/Lanes")
    for lane in spec.lanes:
        if lane.length <= 1e-6:
            continue
        center, size, yaw = spec.lane_box(lane)
        body = UsdGeom.Xform.Define(stage, f"{root}/Lanes/{lane.name}").GetPrim()
        _place(body, center, yaw)
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        _surface(body, (spec.belt_speed, 0.0, 0.0), (0.0, 0.0, 0.0))          # 로컬 +x = 벨트 방향
        _collider(_cube(stage, f"{root}/Lanes/{lane.name}/Collider", (0.0, 0.0, 0.0), size, guide=True), belt_material)
    UsdGeom.Xform.Define(stage, f"{root}/Modules")
    for module in spec.modules:
        center, size, _ = spec.module_box(module)
        body = UsdGeom.Xform.Define(stage, f"{root}/Modules/{module.name}").GetPrim()
        _place(body, center, 0.0)                                              # 로컬 = 월드 방향
        UsdPhysics.RigidBodyAPI.Apply(body).CreateKinematicEnabledAttr(True)
        d = module.idle_dir
        _surface(body, (d[0] * spec.belt_speed, d[1] * spec.belt_speed, 0.0), (0.0, 0.0, 0.0))
        _collider(_cube(stage, f"{root}/Modules/{module.name}/Collider", (0.0, 0.0, 0.0), size, guide=True), belt_material)
    UsdGeom.Xform.Define(stage, f"{root}/Rails")
    for name, center, size, yaw in spec.rails():
        _collider(_cube(stage, f"{root}/Rails/{name}", center, size, yaw, guide=True), guide_material)
    deactivate_matching(stage, spec.deactivate)
    if spec.draw_booth or spec.draw_fail_chute:
        _draw_belts(stage, spec)
    if spec.fail_passage is not None:
        _open_fail_passage(stage, spec)
    return root


def deactivate_matching(stage, patterns) -> list:
    """시설 prim 을 이 레이어에서만 끕니다. 이름 끝이 * 이면 같은 부모 아래에서 그 이름으로 시작하는 prim 모두. 끈 경로를 돌려줍니다."""
    done = []
    for pattern in patterns:
        pattern = str(pattern)
        if pattern.endswith("*"):
            parent_path, prefix = pattern[:-1].rsplit("/", 1)
            parent = stage.GetPrimAtPath(parent_path)
            prims = [c for c in parent.GetChildren() if c.GetName().startswith(prefix)] if parent else []
        else:
            prim = stage.GetPrimAtPath(pattern)
            prims = [prim] if prim and prim.IsValid() else []        # 시설을 다시 내보내 이름이 바뀌었으면 넘어감
        for prim in prims:
            prim.SetActive(False)
            done.append(str(prim.GetPath()))
    return done


# ---------------------------------------------------------------------- 그림 (충돌 없음)
def _look(stage, name: str):
    prim = stage.GetPrimAtPath(f"{LOOKS}/{name}")
    return UsdShade.Material(prim) if prim and prim.IsA(UsdShade.Material) else None


def _box(stage, path, center, size, yaw_deg, look: str):
    """보이는 상자 (충돌 없음). 시설 재질 look 을 입히고, 없으면 그 색을 씁니다."""
    prim = _cube(stage, path, center, size, yaw_deg, color=FALLBACK.get(look))
    material = _look(stage, look)
    if material is not None:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)
    return prim


def _disc(stage, path, center, radius, height, look: str):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl.CreateAxisAttr("Z")
    cyl.CreateExtentAttr([Gf.Vec3f(-radius, -radius, -height / 2.0), Gf.Vec3f(radius, radius, height / 2.0)])
    UsdGeom.Xformable(cyl).AddTranslateOp().Set(Gf.Vec3d(*center))
    cyl.CreateDisplayColorAttr([Gf.Vec3f(*FALLBACK.get(look, (0.5, 0.5, 0.5)))])
    material = _look(stage, look)
    if material is not None:
        UsdShade.MaterialBindingAPI.Apply(cyl.GetPrim()).Bind(material)
    return cyl.GetPrim()


def _belt_piece(stage, path, spec: DeconSpec, lane, p0: float, p1: float, rails: bool = True, legs: bool = True) -> None:
    """벨트 lane 의 p0 ~ p1 구간을 시설 컨베이어 모양으로: 판(SteelCarbon) · 벨트(RubberDark) · 양쪽 레일 · 다리."""
    length = p1 - p0
    if length <= 0.02:
        return
    UsdGeom.Xform.Define(stage, path)
    bw, z = spec.belt_width, spec.belt_z
    mid = (p0 + p1) / 2.0
    x, y = lane.point(mid)
    yaw = lane.heading_deg
    _box(stage, f"{path}/Bed", (x, y, z - BELT_SKIN - BED_DEPTH / 2.0), (length, bw, BED_DEPTH), yaw, "SteelCarbon")
    _box(stage, f"{path}/Belt", (x, y, z - BELT_SKIN / 2.0), (length - 0.02, bw - 0.04, BELT_SKIN), yaw, "RubberDark")
    if rails:
        for side, q in (("L", bw / 2.0 - RAIL_T / 2.0 - 0.0025), ("R", -(bw / 2.0 - RAIL_T / 2.0 - 0.0025))):
            rx, ry = lane.point(mid, q)
            _box(stage, f"{path}/Rail{side}", (rx, ry, z + RAIL_H / 2.0), (length, RAIL_T, RAIL_H), yaw, "SteelStainless")
    if legs:
        leg_h = z - BELT_SKIN - BED_DEPTH
        ends = (p0 + 0.10, p1 - 0.10) if length > 0.5 else (mid,)
        for k, pk in enumerate(ends):
            for side, q in (("L", bw / 2.0 - 0.08), ("R", -(bw / 2.0 - 0.08))):
                lx, ly = lane.point(pk, q)
                _box(stage, f"{path}/Leg{side}_{k}", (lx, ly, leg_h / 2.0), (LEG, LEG, leg_h), yaw, "SteelCarbon")


def _module_piece(stage, path, spec: DeconSpec, module) -> None:
    """세척대 · 통과 모듈: 벨트 폭 정사각 판 + 벨트 면. 세척대는 돌림판과 위쪽 분사 링을 함께 그립니다."""
    UsdGeom.Xform.Define(stage, path)
    bw, z = spec.belt_width, spec.belt_z
    cx, cy = module.center
    _box(stage, f"{path}/Bed", (cx, cy, z - BELT_SKIN - BED_DEPTH / 2.0), (bw, bw, BED_DEPTH), 0.0, "SteelCarbon")
    leg_h = z - BELT_SKIN - BED_DEPTH
    _box(stage, f"{path}/Base", (cx, cy, leg_h / 2.0), (bw - 0.16, bw - 0.16, leg_h), 0.0, "SteelCarbon")
    if module.name == WASH:
        _box(stage, f"{path}/Deck", (cx, cy, z - BELT_SKIN / 2.0), (bw - 0.02, bw - 0.02, BELT_SKIN), 0.0, "SteelStainless")
        _disc(stage, f"{path}/Turntable", (cx, cy, z - 0.006), bw / 2.0 - 0.04, 0.012, "RubberDark")
        # 분사 링: 드럼(높이 ~0.9 m) 위에서 둘레로 도는 노즐 헤더, 부스 지붕에 매단 봉 두 개
        ring_r, ring_z, n = bw / 2.0 + 0.10, z + 1.05, 16
        seg = 2.0 * ring_r * math.tan(math.pi / n) + 0.01
        for k in range(n):
            a = 2.0 * math.pi * k / n
            _box(stage, f"{path}/SprayRing_{k:02d}", (cx + ring_r * math.cos(a), cy + ring_r * math.sin(a), ring_z),
                 (0.05, seg, 0.05), math.degrees(a), "SteelStainless")
            if k % 2 == 0:
                _box(stage, f"{path}/Nozzle_{k:02d}", (cx + (ring_r - 0.05) * math.cos(a), cy + (ring_r - 0.05) * math.sin(a),
                                                        ring_z - 0.04), (0.06, 0.025, 0.025), math.degrees(a), "ScannerYellow")
        hang = 3.10 - ring_z
        for k, a in enumerate((0.25 * math.pi, 1.25 * math.pi)):
            _box(stage, f"{path}/Hanger_{k}", (cx + ring_r * math.cos(a), cy + ring_r * math.sin(a), ring_z + hang / 2.0),
                 (0.04, 0.04, hang), 0.0, "SteelStainless")
    else:
        _box(stage, f"{path}/Belt", (cx, cy, z - BELT_SKIN / 2.0), (bw - 0.04, bw - 0.04, BELT_SKIN), 0.0, "RubberDark")
        for k in range(5):                                   # 팝업 롤러 줄 (벨트 면 위로 살짝)
            off = (k - 2) * (bw - 0.16) / 4.0
            _box(stage, f"{path}/Roller_{k}", (cx + off, cy, z - 0.004), (0.035, bw - 0.10, 0.012), 0.0, "SteelStainless")


def _draw_belts(stage, spec: DeconSpec) -> None:
    """부스 안 (시설 벨트 그림은 부스 북쪽 벽에서 끝남) 의 Intake · Return 끝, East, 세척대 · 통과 모듈, 불합격 벨트."""
    root = f"{spec.prim_path}/Visual"
    UsdGeom.Xform.Define(stage, root)
    north = spec.booth_north_y
    for lane in spec.lanes:
        if lane.length <= 1e-6:
            continue
        if lane.name == FAIL_CHUTE:
            if spec.draw_fail_chute:
                _belt_piece(stage, f"{root}/{lane.name}", spec, lane, 0.0, lane.length)
            continue
        if not spec.draw_booth:
            continue
        if lane.name == EAST:
            _belt_piece(stage, f"{root}/{lane.name}", spec, lane, 0.0, lane.length, legs=False)
        elif north is not None and lane.name in (INTAKE, RETURN):
            wall = lane.along((lane.start[0], north))
            p0, p1 = (max(0.0, wall), lane.length) if lane.name == INTAKE else (0.0, min(lane.length, wall))
            _belt_piece(stage, f"{root}/{lane.name}InBooth", spec, lane, p0, p1)
    if spec.draw_booth:
        for module in spec.modules:
            if module.name in (WASH, TURN):
                _module_piece(stage, f"{root}/{module.name}", spec, module)


def _world_box(stage, path):
    prim = stage.GetPrimAtPath(path)
    if not prim or not prim.IsActive():
        return None, None
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
    if box.IsEmpty():
        return None, None
    material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    return (tuple(box.GetMin()), tuple(box.GetMax())), (material if material else None)


def _solid(stage, path, lo, hi, material, tile_m: float) -> None:
    """lo ~ hi (월드 축 정렬) 의 벽 조각. 시설 벽과 같은 tri-planar UV 상자 (facility_builder._add_tiled_box)."""
    from facility.facility_builder import _add_tiled_box

    size = tuple(max(0.0, h - l) for l, h in zip(lo, hi))
    if min(size) <= 0.005:
        return
    center = tuple((l + h) / 2.0 for l, h in zip(lo, hi))
    _add_tiled_box(stage, path, center, size, material, tile_m=tile_m, collide=False)


def _cut_along_x(stage, src: str, dst: str, x0: float, x1: float, lintel_z=None, tile_m: float = 2.0) -> bool:
    """시설 prim src (x 로 긴 상자) 를 끄고 x0 ~ x1 을 비운 두 조각 (+ lintel_z 위 인방) 으로 다시 그립니다."""
    box, material = _world_box(stage, src)
    if box is None:
        return False
    (bx0, by0, bz0), (bx1, by1, bz1) = box
    stage.GetPrimAtPath(src).SetActive(False)
    name = src.rsplit("/", 1)[1]
    _solid(stage, f"{dst}/{name}_W", (bx0, by0, bz0), (min(bx1, x0), by1, bz1), material, tile_m)
    _solid(stage, f"{dst}/{name}_E", (max(bx0, x1), by0, bz0), (bx1, by1, bz1), material, tile_m)
    if lintel_z is not None:
        _solid(stage, f"{dst}/{name}_Lintel", (x0, by0, lintel_z), (x1, by1, bz1), material, tile_m)
    return True


def _shutter(stage, path, shutter) -> None:
    """부스 벽의 셔터 (x 로 걸친 것: 시설 facility_builder 의 decon_intake_shutter 와 같은 모양). ShutterLeaf 가 오르내림."""
    gx, gy = shutter.center
    w, h, t, zb = shutter.width, shutter.height, shutter.thickness, shutter.z_base
    UsdGeom.Xform.Define(stage, path)
    _box(stage, f"{path}/TrackW", (gx - w / 2.0 - 0.05, gy, zb + h / 2.0), (0.10, t + 0.08, h + 0.12), 0.0, "SteelCarbon")
    _box(stage, f"{path}/TrackE", (gx + w / 2.0 + 0.05, gy, zb + h / 2.0), (0.10, t + 0.08, h + 0.12), 0.0, "SteelCarbon")
    _box(stage, f"{path}/RollHood", (gx, gy, zb + h + 0.14), (w + 0.24, t + 0.18, 0.24), 0.0, "SteelCarbon")
    leaf = UsdGeom.Xform.Define(stage, f"{path}/ShutterLeaf")
    leaf.AddTranslateOp().Set(Gf.Vec3d(gx, gy, zb + h / 2.0))
    leaf_path = f"{path}/ShutterLeaf"
    _box(stage, f"{leaf_path}/Panel", (0.0, 0.0, 0.0), (w - 0.04, t, h), 0.0, "SteelCarbon")
    _box(stage, f"{leaf_path}/HazardBand", (0.0, 0.0, -h * 0.12), (w - 0.08, t + 0.012, 0.16), 0.0, "SafetyAmber")
    _box(stage, f"{leaf_path}/BottomSeal", (0.0, 0.0, -h / 2.0 + 0.03), (w - 0.032, t + 0.008, 0.06), 0.0, "ScannerYellow")


def _open_fail_passage(stage, spec: DeconSpec) -> None:
    """불합격 벨트가 지나는 부스 남쪽 벽 · 터널 북쪽 차폐벽 · 레일에 개구부를 내고, 벽 개구부에 셔터를 답니다."""
    fp = spec.fail_passage
    root = f"{spec.prim_path}/Visual/Passage"
    UsdGeom.Xform.Define(stage, root)
    x = spec.lane(FAIL_CHUTE).start[0]
    _cut_along_x(stage, fp.booth_wall, root, x - fp.half_width, x + fp.half_width, lintel_z=fp.lintel_z, tile_m=2.2)
    for path, half in fp.cuts:
        _cut_along_x(stage, path, root, x - half, x + half, tile_m=1.6)
    for shutter in spec.shutters:
        if shutter.lane == FAIL_CHUTE:
            _shutter(stage, shutter.prim_path, shutter)
    if fp.plug_beside:                               # 시설의 불합격 직행 개구부: 인방 아래 (셔터 판 밑) 를 같은 벽으로
        box, material = _world_box(stage, fp.plug_beside)
        if box is not None:
            (bx0, by0, _), (bx1, by1, _) = box
            _solid(stage, f"{root}/FailDirectPlug", (bx0, by0, 0.0), (bx1, by1, fp.plug_top_z), material, 1.8)


def set_lane(stage, spec: DeconSpec, name: str, factor: float) -> None:
    prim = stage.GetPrimAtPath(f"{spec.prim_path}/Lanes/{name}")
    if prim:
        prim.GetAttribute(LINEAR_ATTR).Set(Gf.Vec3f(float(spec.belt_speed * factor), 0.0, 0.0))


def set_module(stage, spec: DeconSpec, name: str, velocity) -> None:
    prim = stage.GetPrimAtPath(f"{spec.prim_path}/Modules/{name}")
    if prim:
        prim.GetAttribute(LINEAR_ATTR).Set(Gf.Vec3f(float(velocity[0]), float(velocity[1]), 0.0))


def shutter_leaves(stage, spec: DeconSpec):
    """{셔터 이름: (translate 속성, 닫힌 자리)} (시설 USD 에 없는 셔터는 뺌)."""
    out = {}
    for shutter in spec.shutters:
        leaf = stage.GetPrimAtPath(f"{shutter.prim_path}/ShutterLeaf")
        attr = leaf.GetAttribute("xformOp:translate") if leaf else None
        if attr and attr.Get() is not None:
            out[shutter.name] = (attr, attr.Get())
    return out


def set_shutter(attr, closed, height: float, opening: float) -> None:
    attr.Set(Gf.Vec3d(closed[0], closed[1], closed[2] + float(opening) * float(height)))
