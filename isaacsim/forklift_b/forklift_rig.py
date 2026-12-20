"""[한글 요약] 지게차 B(ABB Flexley Stack AMR F702 스펙) 물리 모델 + 4방향 팔레트 생성기
    - 지게차: NVIDIA ForkliftC 관절 모델, 4바퀴 애커만 조향, 포크 위치 구동
    - 팔레트: 1.36 x 1.36 m 강체, 드럼 2x2 (200L 표준 615 x 884 mm)
    - 이번 수정: 포크 충돌 두께 버그(음수) 수정 + 실제 호출, 타이어 마찰, 리프트 감쇠, 드럼 지름 615 mm

Isaac Sim 5.1 Articulation Rig & Zero-Jitter Realistic 4-Way Industrial Pallet Builder for Forklift B.

CPU import-safe at module import time (all `omni`, `pxr`, and `isaacsim.core` imports deferred).

Key Engineering & Safety Upgrades:
1. Zero-Jitter 2x2 Drum Pallets (`1.36m x 1.36m`, `55 kg` steel-reinforced hardwood KORAD pallet):
   - Single flat analytical `deck_collider` (`purpose=guide`) + `3x3` block colliders ONLY (zero protruding
     inner perimeter lips overlapping the `0.605m` 200L drum chimes!).
   - High PhysX TGS solver iterations (`24 pos / 8 vel`), tight `contactOffset = 0.004m`, clamped
     `maxDepenetrationVelocity = 0.5 m/s`, and clean sleep settling (`sleepThreshold = 0.005`) eliminate
     4-drum micro-bouncing / jittering.
2. Realistic Industrial 4-Way Wood/Steel Pallet Visual Mesh (`collide=False` visual planks):
   - 7 slatted hardwood top planks (`wood_albedo.jpg` matte UV texture when available) + 3 transverse
     bearer stringers + 9 (`3x3`) 4-way fork blocks + 3 bottom runners + 4 outer dark-steel corner chocks
     + side grade color ID plate.
3. Autonomous-Only Zero-RTX-Sensor Operation (Nuclear Safety & Fast FPS Policy):
   - Manual/remote keyboard & Twist teleop removed from Forklift B (emergency teleop is reserved strictly
     for Nova Carter patrol AMR).
   - Zero RTX LiDAR/Camera render products on Forklift B; driven by `ForkliftAutonomousPlanner` +
     `/forklift_b/odom` Zone-Lock right-of-way and `ForkliftSafetySupervisor` interlocks.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
import os
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

from .forklift_sensors import (
    ForkliftDockingCamera,
    attach_forklift_2d_lidar,
    create_forklift_docking_camera,
)
from .forklift_safety import (
    DEFAULT_FORKLIFT_PRIM_PATH,
    FORKLIFT_USD_REL_PATH,
    ForkliftAutonomousPlanner,
    ForkliftSafetyCommand,
    ForkliftSafetySpec,
    ForkliftSafetySupervisor,
    PalletTargetSpec,
    FORK_TOP_ABOVE_LIFT_ORIGIN_M,
    fork_center_xy,
    OVERPACK_POCKET_TOP_M,
    fork_heading_to_usd_yaw_deg,
    usd_yaw_to_fork_heading_rad,
)

# ---------------------------------------------------------------------------------------------- 리프트 충돌 형상
# 원본 메시(lift/SM_Forklift_OperatorCab_B01_01)를 실제 모양대로 나눈 볼록 조각 (lift 링크 좌표).
# 생성기: lift_collision/build_lift_collision.py. 묶음: fork_left · fork_right (포크), carriage (캐리지 · 등받이와 그 뒤),
# cab (포크 뿌리 위 운전석 틀 · 바닥판, 앞 끝은 차체 x -1.13 m).
LIFT_COLLISION_JSON = Path(__file__).resolve().parent / "assets" / "lift_collision" / "lift_collision.json"
LIFT_COLLISION_GROUPS = ("fork_left", "fork_right", "carriage", "cab")
# 시설 실행 · v5 반입 라인은 팔레트 가운데를 지게차 원점에서 FORK_CENTER_FROM_ORIGIN_M (1.44 m) 앞까지 넣습니다.
# 그러면 팔레트 뒤쪽 0.37 m 와 그 위 드럼이 운전석(cab) 자리와 겹쳐서, 기본값에서는 cab 을 뺍니다.
LIFT_COLLISION_DEFAULT_GROUPS = ("fork_left", "fork_right", "carriage")
# lift 링크 질량 (포크 · 캐리지 · 운전석 추정값). 정하지 않으면 PhysX 가 충돌 조각 부피에 밀도 1000 kg/m3 를 곱합니다.
LIFT_LINK_MASS_KG = 350.0
LIFT_SOURCE_MESH = "SM_Forklift_OperatorCab_B01_01"
# 예전 상자 (lift 링크가 차체에 대해 z 로 -90 도 돌아 있는 것을 빼먹어 지게차 왼쪽 옆으로 나가 있었음). 남아 있으면 끔
LEGACY_LIFT_SHAPES = ("TineLeft", "TineRight", "LiftCarriage")


def load_lift_collision(path: Optional[Path] = None) -> Dict:
    """lift_collision.json (볼록 조각 목록 · 요약)."""
    return json.loads(Path(path or LIFT_COLLISION_JSON).read_text(encoding="utf-8"))


def install_lift_collision_shapes(stage, prim_path: str = DEFAULT_FORKLIFT_PRIM_PATH,
                                  groups=LIFT_COLLISION_DEFAULT_GROUPS, *, data: Optional[Dict] = None,
                                  mass_kg: Optional[float] = LIFT_LINK_MASS_KG) -> List[str]:
    """Forklift B 리프트 링크의 충돌 형상을 실제 메시 모양의 볼록 조각으로 바꿉니다. 놓은 prim 경로를 돌려줍니다.

    원본의 통짜 convexDecomposition 충돌을 끄고, 예전 상자(TineLeft · TineRight · LiftCarriage)가 있으면 끈 뒤,
    <prim_path>/lift/CollisionHulls/<조각 이름> 에 convexHull 메시를 놓습니다 (purpose guide 라 보이지 않음).
    groups 에 없는 묶음의 조각은 끕니다. 지금 편집 대상 레이어에 씁니다 (세션 레이어로만 바꾸려면 Usd.EditContext).
    """
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    try:
        from pxr import PhysxSchema
    except ImportError:                                          # usd-core (Isaac Sim 밖 테스트)
        PhysxSchema = None
    groups = tuple(groups)
    unknown = sorted(set(groups) - set(LIFT_COLLISION_GROUPS))
    if unknown:
        raise ValueError(f"리프트 충돌 묶음 이름이 틀립니다: {unknown} (쓸 수 있는 것: {LIFT_COLLISION_GROUPS})")
    lift_path = f"{prim_path}/lift"
    combined = stage.GetPrimAtPath(f"{lift_path}/{LIFT_SOURCE_MESH}")
    if not combined or not combined.IsValid():
        return []
    # 원본의 통짜 볼록 분해는 포크 위 빈 곳까지 메워 팔레트 윗판 · 드럼에 닿습니다.
    UsdPhysics.CollisionAPI(combined).CreateCollisionEnabledAttr(False)
    for name in LEGACY_LIFT_SHAPES:
        legacy = stage.GetPrimAtPath(f"{lift_path}/{name}")
        if legacy and legacy.IsValid():
            legacy.SetActive(False)
    data = data or load_lift_collision()
    root = UsdGeom.Scope.Define(stage, f"{lift_path}/CollisionHulls").GetPath()
    made = []
    for hull in data["hulls"]:
        path = root.AppendChild(hull["name"])
        prim = stage.GetPrimAtPath(path)
        if hull["group"] not in groups:
            if prim and prim.IsValid():
                prim.SetActive(False)
            continue
        if prim and not prim.IsActive():
            prim.SetActive(True)
        mesh = UsdGeom.Mesh.Define(stage, path)
        pts = [Gf.Vec3f(*map(float, p)) for p in hull["points"]]
        mesh.CreatePointsAttr(Vt.Vec3fArray(pts))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(hull["faces"])))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray([int(i) for f in hull["faces"] for i in f]))
        lo = [min(p[k] for p in pts) for k in range(3)]
        hi = [max(p[k] for p in pts) for k in range(3)]
        mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*lo), Gf.Vec3f(*hi)]))
        mesh.CreatePurposeAttr(UsdGeom.Tokens.guide)
        prim = mesh.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
        UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        if PhysxSchema is not None:
            PhysxSchema.PhysxConvexHullCollisionAPI.Apply(prim).CreateHullVertexLimitAttr(64)
            contact = PhysxSchema.PhysxCollisionAPI.Apply(prim)
            contact.CreateContactOffsetAttr(0.004)
            contact.CreateRestOffsetAttr(0.0)
        made.append(str(path))
    if mass_kg:
        mass = UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath(lift_path))
        mass.CreateMassAttr(float(mass_kg))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, data["center_of_mass_lift_m"])))
    return made


DRUM_200L_RADIUS_M = 0.615 / 2.0   # 200L 드럼 외경 615 mm (팀 지정 규격)
DRUM_200L_HEIGHT_M = 0.884         # 200L 표준 드럼 높이 884 mm
TINE_THICK_M = 0.05                # 포크 날 두께 (2톤급 표준 40~50 mm)
TIRE_STATIC_FRICTION = 1.0         # 우레탄 타이어 vs 콘크리트 바닥
TIRE_DYNAMIC_FRICTION = 0.9


def bind_forklift_friction_usd(stage, prim_path: str, *, grip=(0.85, 0.75), tire=(TIRE_STATIC_FRICTION, TIRE_DYNAMIC_FRICTION),
                               material_root: str = "/World/Physics_Materials") -> Dict[str, int]:
    """[한글] ForkliftRig 가 생성할 때 입히는 마찰을 USD 만으로 (pxr, Isaac Sim 없이도 됨): 리프트 (포크) 미끄럼 방지 패드,
    바퀴 링크 타이어. 재생 전에 (재생용 USD 를 만들 때) 부른다. 바인딩 수를 돌려준다."""
    from pxr import Usd, UsdPhysics, UsdShade

    def material(name: str, static: float, dynamic: float):
        mat = UsdShade.Material.Define(stage, f"{material_root}/{name}")
        api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
        api.CreateStaticFrictionAttr(float(static))
        api.CreateDynamicFrictionAttr(float(dynamic))
        api.CreateRestitutionAttr(0.0)
        return mat

    grip_mat = material("forklift_grip_pad", *grip)
    tire_mat = material("forklift_tire", *tire)
    counts = {"lift": 0, "wheels": 0}
    lift = stage.GetPrimAtPath(f"{prim_path}/lift")
    if lift and lift.IsValid():
        UsdShade.MaterialBindingAPI.Apply(lift).Bind(grip_mat, UsdShade.Tokens.weakerThanDescendants, "physics")
        counts["lift"] = 1
    root = stage.GetPrimAtPath(prim_path)
    for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
        if p.HasAPI(UsdPhysics.RigidBodyAPI) and "wheel" in p.GetName().lower() and not p.IsInstanceProxy():
            UsdShade.MaterialBindingAPI.Apply(p).Bind(tire_mat, UsdShade.Tokens.weakerThanDescendants, "physics")
            counts["wheels"] += 1
    return counts


# [한글] 팔레트 겉모양용 재질(철판 상판, 모서리 강철, 등급 명판 색)을 만든다. 이미 있으면 다시 만들지 않고 재사용한다.
def _get_or_create_matte_pallet_materials(stage, wood_rgb, steel_rgb, tag_rgb, tag_key: str):
    from pxr import Gf, Sdf, UsdShade

    looks = "/World/Robots/PalletLooks"
    steel_deck_path = f"{looks}/IndustrialSteel"
    steel_path = f"{looks}/CornerSteel"
    tag_path = f"{looks}/GradeTag_{tag_key}"

    def _simple_mat(mpath: str, rgb: Tuple[float, float, float], metallic: float, roughness: float, tex_file: Optional[Path] = None):
        existing = stage.GetPrimAtPath(mpath)
        if existing and existing.IsValid():
            return UsdShade.Material(existing)
        mat = UsdShade.Material.Define(stage, mpath)
        sh = UsdShade.Shader.Define(stage, f"{mpath}/Shader")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
        if tex_file is not None and tex_file.is_file():
            st = UsdShade.Shader.Define(stage, f"{mpath}/PrimvarST")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
            alb = UsdShade.Shader.Define(stage, f"{mpath}/Albedo")
            alb.CreateIdAttr("UsdUVTexture")
            alb.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(tex_file.resolve())))
            alb.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
            alb.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
                alb.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            )
        else:
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        return mat

    steel_tex = Path(__file__).resolve().parents[1] / "scene" / "assets" / "steel_pallet" / "steel_checker_albedo.png"
    m_wood = _simple_mat(steel_deck_path, wood_rgb, metallic=0.78, roughness=0.38, tex_file=steel_tex)
    m_steel = _simple_mat(steel_path, steel_rgb, metallic=0.78, roughness=0.40)
    m_tag = _simple_mat(tag_path, tag_rgb, metallic=0.35, roughness=0.42)
    return m_wood, m_steel, m_tag


# [한글] 4방향(사방에서 포크 진입 가능) 강체 팔레트를 만든다.
#   - 충돌체: 평평한 윗판 1장(안 보임) + 다리 블록 9개(3x3) + 테두리 4개 → 포크는 블록 사이 틈으로 들어감
#   - 겉모양: 철판 상판, 보강대, 받침대(stringer), 바닥 러너, 모서리 쐐기, 등급 명판 (충돌 없음)
#   - 반환값: 윗판 윗면의 높이(m) → 드럼을 이 높이에 올린다
def build_4way_dynamic_pallet_usd(
    stage,
    prim_path: str,
    xy: Tuple[float, float],
    *,
    base_z_m: float = 0.0,
    size_xy_m: float = 1.36,
    pallet_mass_kg: float = 55.0,
    block_h_m: float = 0.094,
    stringer_h_m: float = 0.03,
    deck_h_m: float = 0.026,
    deck_rgb: Tuple[float, float, float] = (0.38, 0.42, 0.47),
    lip_rgb: Tuple[float, float, float] = (0.76, 0.24, 0.18),
    rim_h_m: float = 0.12,
    physics_mat_prim=None,
    rigid: bool = True,
    collide: bool = True,
) -> float:
    """Build a zero-jitter, realistic slatted 4-way industrial wood/steel rigid-body pallet on `stage`.

    - Analytical collision shapes (`deck_collider` + 9 `3x3` fork-channel blocks) have flat, tight
      `contactOffset=0.004m` surfaces with ZERO inner lip overlap against 200L drum chimes (`0.605m`).
    - Visual geometry (`collide=False`) renders 7 slatted hardwood top planks, 3 transverse stringers,
      9 blocks, 3 bottom skids, 4 dark-steel outer corner chocks, and a grade color ID plate.

    Returns the world Z height of the top deck surface (`base_z_m + block_h_m + stringer_h_m + deck_h_m`).
    """
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    try:
        from pxr import PhysxSchema
    except Exception:
        PhysxSchema = None

    total_sub_h = float(block_h_m + stringer_h_m)
    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.Xformable(root)
    xf.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), float(base_z_m)))
    # [한글] rigid=False: 물리 강체 없이 모양(과 선택한 충돌체)만 만든다 (벨트·보관·핫셀의 팔레트)
    if rigid:
        UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
        UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(pallet_mass_kg))
    if rigid and PhysxSchema is not None:
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
        prb.CreateSolverPositionIterationCountAttr(24)
        prb.CreateSolverVelocityIterationCountAttr(8)
        prb.CreateMaxDepenetrationVelocityAttr(0.5)
        prb.CreateSleepThresholdAttr(0.005)
        prb.CreateStabilizationThresholdAttr(0.002)

    tag_key = f"{int(lip_rgb[0]*100)}_{int(lip_rgb[1]*100)}"
    m_wood, m_steel, m_tag = _get_or_create_matte_pallet_materials(
        stage, deck_rgb, (0.18, 0.20, 0.23), lip_rgb, tag_key
    )

    all_collide = collide

    def _box(name: str, size: Tuple[float, float, float], pos: Tuple[float, float, float], mat, *, collide: bool, guide: bool = False):
        collide = collide and all_collide
        cube = UsdGeom.Cube.Define(stage, f"{prim_path}/{name}")
        cube.CreateSizeAttr(1.0)
        cxf = UsdGeom.Xformable(cube)
        cxf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cxf.AddScaleOp().Set(Gf.Vec3f(*size))
        if guide:
            UsdGeom.Imageable(cube.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
        elif mat is not None:
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
        if collide:
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            if PhysxSchema is not None:
                pc = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
                pc.CreateContactOffsetAttr(0.004)
                pc.CreateRestOffsetAttr(0.0)
        return cube

    # 1) Single flat analytical top-deck collider (zero plank-seam snag / zero perimeter lip chime overlap!)
    deck_z_center = total_sub_h + deck_h_m / 2.0
    _box("deck", (size_xy_m, size_xy_m, deck_h_m), (0.0, 0.0, deck_z_center), None, collide=True, guide=True)

    # 2) Solid welded steel top deck plate + 2 flush reinforcement ribs (`collide=False` visual; fewer prims than 7 slats)
    _box("steel_plate", (size_xy_m, size_xy_m, deck_h_m), (0.0, 0.0, deck_z_center), m_wood, collide=False)
    for r_idx, ry in enumerate((-size_xy_m * 0.24, size_xy_m * 0.24)):
        _box(f"deck_rib_{r_idx}", (size_xy_m - 0.04, 0.06, 0.008), (0.0, ry, total_sub_h + deck_h_m + 0.004), m_steel, collide=False)

    # 3) 3 steel C-channel stringers + 9 (3x3) steel box-section fork legs + 3 bottom skids
    post_w = 0.095
    edge = size_xy_m / 2.0 - post_w / 2.0 - 0.015
    coords_3 = (-edge, 0.0, edge)
    corner_idx = 0
    for ix, bx in enumerate(coords_3):
        _box(f"stringer_{ix}", (post_w, size_xy_m, stringer_h_m), (bx, 0.0, block_h_m + stringer_h_m / 2.0), m_steel, collide=False)
        _box(f"bottom_runner_{ix}", (post_w, size_xy_m, 0.014), (bx, 0.0, 0.007), m_steel, collide=False)
        for iy, by in enumerate(coords_3):
            is_corner = ix in (0, 2) and iy in (0, 2)
            bname = f"corner_block_{corner_idx}" if is_corner else f"mid_block_{ix}_{iy}"
            if is_corner:
                corner_idx += 1
            _box(bname, (post_w, post_w, block_h_m), (bx, by, block_h_m / 2.0), m_steel, collide=True)

    # 4) 4-sided raised steel retention rim (120mm) + outer corner chocks + grade ID plate
    rim_t = 0.022
    rim_zc = total_sub_h + deck_h_m + rim_h_m / 2.0
    _box("rim_north", (size_xy_m, rim_t, rim_h_m), (0.0, size_xy_m / 2.0 - rim_t / 2.0, rim_zc), m_tag, collide=True)
    _box("rim_south", (size_xy_m, rim_t, rim_h_m), (0.0, -size_xy_m / 2.0 + rim_t / 2.0, rim_zc), m_tag, collide=True)
    _box("rim_west", (rim_t, size_xy_m - 2.0 * rim_t, rim_h_m), (-size_xy_m / 2.0 + rim_t / 2.0, 0.0, rim_zc), m_tag, collide=True)
    _box("rim_east", (rim_t, size_xy_m - 2.0 * rim_t, rim_h_m), (size_xy_m / 2.0 - rim_t / 2.0, 0.0, rim_zc), m_tag, collide=True)

    chock_w = 0.045
    c_off = size_xy_m / 2.0 - chock_w / 2.0
    chock_z = total_sub_h + deck_h_m + rim_h_m / 2.0
    for side, (cx, cy) in (
        ("sw", (-c_off, -c_off)),
        ("nw", (-c_off, c_off)),
        ("se", (c_off, -c_off)),
        ("ne", (c_off, c_off)),
    ):
        _box(f"corner_chock_{side}", (chock_w, chock_w, rim_h_m), (cx, cy, chock_z), m_steel, collide=False)

    _box("grade_id_plate", (0.36, 0.010, stringer_h_m), (0.0, -size_xy_m / 2.0 - 0.005, block_h_m + stringer_h_m / 2.0), m_tag, collide=False)

    if physics_mat_prim is not None:
        UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(
            UsdShade.Material(physics_mat_prim),
            UsdShade.Tokens.weakerThanDescendants,
            "physics",
        )

    return float(base_z_m + total_sub_h + deck_h_m)


@dataclass
# [한글] 실행 중 팔레트 하나의 정보(규격·무게·위치)와 Isaac 강체 핸들을 묶어 둔 상자
class _RuntimePalletHandle:
    spec: PalletTargetSpec
    rigid_prim: object


# [한글] 지게차 B 본체 클래스. Isaac에 지게차·팔레트·드럼을 만들고,
#   자율 주행 계획(ForkliftAutonomousPlanner) → 안전 감시(ForkliftSafetySupervisor) → 바퀴·조향·포크 명령 순서로 매 프레임 구동한다.
#   키보드 조종과 무거운 센서(라이다·카메라)는 원자력 시설 정책상 넣지 않았다.
class ForkliftRig:
    """Autonomous-only Isaac Sim 5.1 controller for `ForkliftB` (zero RTX sensors, zero manual teleop)."""

    # [한글] 설정을 읽고 안전 감시기·주행 계획기를 만든 뒤, 지게차와 팔레트를 장면에 생성한다.
    def __init__(
        self,
        world,
        stage,
        facility_cfg: Dict,
        *,
        prim_path: str = DEFAULT_FORKLIFT_PRIM_PATH,
        spawn_dynamic_facility_pallets: bool = True,
        load_a_initial_drums: int = 3,
        load_b_initial_drums: int = 4,
        spawn_exit_dock_overpack: bool = True,
        stored_stack_slots: Optional[list] = None,
        spec: Optional[ForkliftSafetySpec] = None,
        log_dir=None,
        enable_sensors: bool = True,
        speed_scale: float = 1.0,
        ignore_amr: bool = False,
        attach_existing: bool = False,
        max_wheel_velocity_radps: float = 5.0,
    ):
        # [한글] attach_existing: 지게차 USD 를 새로 불러오지 않고 스테이지에 이미 있는 prim_path 에 붙는다 (World 없이도 됨).
        #        반입 라인 (conveyor_diverter/forklift_b_cell.py) 은 재생용 USD 를 만들 때 지게차를 놓고 마찰을 입혀 두고
        #        (bind_forklift_friction_usd), 재생 중에 이 모드로 관절만 잡는다. 팔레트 · 센서는 만들지 않는다.
        self.attach_existing = bool(attach_existing)
        # [한글] 애커먼 바퀴 회전 상한 (rad/s). 5 면 앞바퀴 0.325 m 로 직선이 약 1.4 m/s 에서 멈춤
        self.max_wheel_velocity_radps = float(max_wheel_velocity_radps)
        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.prim_path = prim_path
        # [한글] True 면 순찰로봇(AMR) 때문에 정지·감속하지 않는다. 피하는 일은 순찰로봇이 맡는다 (적재·하차가 먼저).
        self.ignore_amr = bool(ignore_amr)
        self._load_a_initial_drums = max(0, min(4, int(load_a_initial_drums)))
        # Live pipeline: both docks start EMPTY (ARM #1 fills them) and the exit dock waits for the real sealed overpack
        self._load_b_initial_drums = max(0, min(4, int(load_b_initial_drums)))
        self._spawn_exit_dock_overpack = bool(spawn_exit_dock_overpack)
        # [한글] 2층 적재 실험: 저장 칸에 미리 놓는 4드럼 팔레트 [(zone, slot)] — 고정(kinematic)된 1층
        self._stored_stack_slots = list(stored_stack_slots or [])
        import os
        _eff_speed_scale = float(speed_scale)
        if _eff_speed_scale == 1.0:
            try:
                _eff_speed_scale = max(0.25, min(float(os.environ.get("FORKLIFT_SPEED_SCALE", "2.5")), 4.0))
            except ValueError:
                _eff_speed_scale = 2.5
        self.spec = spec if spec is not None else ForkliftSafetySpec(speed_scale=_eff_speed_scale)
        self.supervisor = ForkliftSafetySupervisor(facility_cfg, spec=self.spec, log_dir=log_dir)
        self.auto_planner = ForkliftAutonomousPlanner(facility_cfg)
        self.auto_planner.speed_scale = self.spec.speed_scale

        self.forklift = None
        self.lift_link = None
        self.grip_material = None
        self.drive_idx: int = -1
        self.steer_idx: int = -1
        self.drive_indices = None
        self.steer_indices = None
        self.ackermann = None
        self.lift_idx: int = -1
        self.lift_upper_m: float = self.spec.mast_option_m
        self.pallets: List[_RuntimePalletHandle] = []
        self.enable_sensors: bool = bool(enable_sensors)
        self.lidar_path: Optional[str] = None
        self.docking_camera: Optional[ForkliftDockingCamera] = None
        self._dock_capture_active: bool = False

        if self.attach_existing:
            self._attach_articulation()
        else:
            self._spawn_articulation_and_pallets(spawn_dynamic_facility_pallets)

    # [한글] prim(과 그 아래 충돌체)에 미끄럼 방지 마찰 재질(0.85/0.75)을 입힌다.
    def _bind_friction(self, prim_path: str) -> None:
        from pxr import UsdShade

        prim = self.stage.GetPrimAtPath(prim_path)
        if prim and prim.IsValid() and self.grip_material is not None:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                UsdShade.Material(self.grip_material.prim),
                UsdShade.Tokens.weakerThanDescendants,
                "physics",
            )

    # [한글] 장면 설계용으로 놓아 둔 움직이지 않는 가짜 지게차·팔레트를 끈다 (진짜 물리 물체와 겹치지 않게).
    def _deactivate_overlapping_static_mockups(self) -> None:
        for static_path in (
            "/World/Facility/TeammateRobots/ForkliftMockup",
            "/World/Facility/TeammateRobots/ForkliftB",
            "/World/Facility/Pallets/ActiveLoadA",
            "/World/Facility/Pallets/ActiveLoadB",
            "/World/Facility/Pallets/SealedExitDockSample",
        ):
            prim = self.stage.GetPrimAtPath(static_path)
            if prim and prim.IsValid():
                prim.SetActive(False)

    # [한글] [추가] 바퀴 링크를 찾아 타이어 마찰 재질(1.0/0.9)을 입힌다.
    def _bind_tire_friction(self) -> None:
        """바퀴 링크에 타이어 마찰 재질을 입힌다 (기본 마찰 0.5로는 짐을 싣고 출발·정지할 때 바퀴가 헛돎)."""
        from pxr import Usd, UsdPhysics, UsdShade
        from isaacsim.core.api.materials import PhysicsMaterial

        tire = PhysicsMaterial(
            prim_path="/World/Physics_Materials/forklift_tire",
            static_friction=TIRE_STATIC_FRICTION, dynamic_friction=TIRE_DYNAMIC_FRICTION, restitution=0.0,
        )
        root = self.stage.GetPrimAtPath(self.prim_path)
        n = 0
        for p in Usd.PrimRange(root, Usd.TraverseInstanceProxies()):
            if p.HasAPI(UsdPhysics.RigidBodyAPI) and "wheel" in p.GetName().lower() and not p.IsInstanceProxy():
                UsdShade.MaterialBindingAPI.Apply(p).Bind(
                    UsdShade.Material(tire.prim), UsdShade.Tokens.weakerThanDescendants, "physics")
                n += 1
        print(f"[ForkliftRig] 타이어 마찰 {TIRE_STATIC_FRICTION}/{TIRE_DYNAMIC_FRICTION} 적용: 바퀴 링크 {n}개")

    # [한글] [수정] 포크 충돌을 실제 포크 모양으로 바꾼다.
    #   원본은 마스트+포크+운전석이 한 덩어리 충돌이라 포크 위 빈 공간까지 막혀 팔레트·드럼에 걸린다.
    #   → 원래 충돌을 모두 끄고, 포크 날 2개(두께 5 cm) + 캐리지 상자를 새로 넣는다.
    def _install_lift_collision_shapes(self) -> None:
        """리프트 링크 충돌 형상 (install_lift_collision_shapes). 묶음은 self.lift_collision_groups, 없으면 기본값 (cab 뺌)."""
        install_lift_collision_shapes(self.stage, self.prim_path,
                                      getattr(self, "lift_collision_groups", LIFT_COLLISION_DEFAULT_GROUPS))

    # [한글] 스테이지에 이미 있는 지게차에 붙는다 (재생 중, World 없이): 관절 · 리프트 링크만 잡는다.
    def _attach_articulation(self) -> None:
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim

        if not self.stage.GetPrimAtPath(self.prim_path):
            raise RuntimeError(f"지게차 prim 이 없습니다: {self.prim_path}")
        self.enable_sensors = False
        self.forklift = SingleArticulation(prim_path=self.prim_path, name="forklift_b")
        self.forklift.initialize()
        self.lift_link = SingleRigidPrim(prim_path=f"{self.prim_path}/lift", name="forklift_b_lift_link")
        self.lift_link.initialize()

    # [한글] 지게차 USD를 불러와 관절 물리 로봇으로 등록하고, 포크·타이어 마찰과 포크 충돌을 설치한 뒤 팔레트를 만든다.
    def _spawn_articulation_and_pallets(self, spawn_dynamic_facility_pallets: bool) -> None:
        import numpy as np
        from pxr import UsdGeom
        from isaacsim.core.api.materials import PhysicsMaterial
        from isaacsim.core.api.objects import DynamicCylinder
        from isaacsim.core.prims import SingleArticulation, SingleRigidPrim
        from isaacsim.core.utils.rotations import euler_angles_to_quat
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.storage.native import get_assets_root_path

        assets_root = get_assets_root_path()
        if not assets_root:
            raise RuntimeError("Omniverse assets_root unavailable; cannot load ForkliftB USD")

        self.grip_material = PhysicsMaterial(
            prim_path="/World/Physics_Materials/forklift_grip_pad",
            static_friction=self.spec.static_friction,
            dynamic_friction=self.spec.dynamic_friction,
            restitution=0.0,
        )

        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        spawn_xyz = list(fcfg.get("spawn_xyz", [19.20, 10.20, 0.0]))
        spawn_z = float(fcfg.get("spawn_z_m", spawn_xyz[2] if spawn_xyz[2] > 0.0 else 0.002))
        fork_heading_deg = float(fcfg.get("fork_heading_deg", 90.0))
        usd_yaw_deg = fork_heading_to_usd_yaw_deg(fork_heading_deg)

        UsdGeom.Xform.Define(self.stage, "/World/Robots")
        add_reference_to_stage(usd_path=f"{assets_root}{FORKLIFT_USD_REL_PATH}", prim_path=self.prim_path)
        self.forklift = self.world.scene.add(
            SingleArticulation(
                prim_path=self.prim_path,
                name="forklift_b",
                position=np.array([float(spawn_xyz[0]), float(spawn_xyz[1]), spawn_z]),
                orientation=euler_angles_to_quat(np.array([0.0, 0.0, usd_yaw_deg]), degrees=True),
            )
        )
        # Keep ForkliftC's factory mass, inertia, and separate fork colliders.
        # The old ForkliftB body override and analytic forks destabilized its single drive wheel.
        self._bind_friction(f"{self.prim_path}/lift")
        # [한글] 포크 충돌 교체(_install_lift_collision_shapes)는 호출하지 않는다.
        #   ForkliftC는 포크 앞방향이 +X이고 원래 좌우 포크 충돌이 따로 있다(조원 GUI 검증 완료).
        #   이 함수의 상자 좌표(x=-1.548)는 옛 ForkliftB(-X 방향) 기준이라 C에 쓰면 포크가 차체 뒤에 생긴다.
        self._bind_tire_friction()
        self.lift_link = self.world.scene.add(
            SingleRigidPrim(prim_path=f"{self.prim_path}/lift", name="forklift_b_lift_link")
        )

        if spawn_dynamic_facility_pallets:
            self._deactivate_overlapping_static_mockups()
            self._spawn_facility_dynamic_pallets(DynamicCylinder, SingleRigidPrim, np)

        if self.enable_sensors:
            self.lidar_path = attach_forklift_2d_lidar(self.stage, self.prim_path)
            cam_path = create_forklift_docking_camera(self.stage, self.prim_path)
            self.docking_camera = ForkliftDockingCamera(cam_path) if cam_path else None

    # [한글] 시설 배치표 위치에 팔레트 3개를 만든다.
    #   Load A: 등급 A 드럼, Load B: 등급 B 드럼(2x2), 출고 도크: 밀봉 320L 오버팩 1개
    def _spawn_facility_dynamic_pallets(self, DynamicCylinder, SingleRigidPrim, np) -> None:
        from pxr import UsdGeom

        UsdGeom.Xform.Define(self.stage, "/World/Robots/ForkliftPallets")
        pz = self.cfg.get("pallet_zones", {})
        p_size = float(pz.get("pallet_size_m", [1.36, 1.36])[0])
        la_xy = tuple(map(float, pz.get("load_a", {}).get("center_xy", [13.55, 14.40])))
        lb_xy = tuple(map(float, pz.get("load_b", {}).get("center_xy", [15.65, 14.40])))
        op_z = float(self.cfg.get("pallet_lanes", {}).get("pallet_surface_z_m", 0.25))
        ed_xy = tuple(
            map(
                float,
                self.cfg.get("enclosures", {})
                .get("overpack_hot_cell", {})
                .get("sealed_exit_dock_xy", [15.95, 5.20]),
            )
        )
        drum_band_dir = Path(__file__).resolve().parents[1] / "scene" / "assets" / "drum_overpack_band"

        half_p = 0.680 / 2.0
        all_slots_4 = ((-half_p, -half_p), (half_p, -half_p), (-half_p, half_p), (half_p, half_p))
        load_a_slots = all_slots_4[: self._load_a_initial_drums]
        load_b_slots_4 = all_slots_4[: self._load_b_initial_drums]

        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="LoadA_GradeA_2x2",
            prim_path="/World/Robots/ForkliftPallets/LoadA_GradeA_2x2",
            xy=la_xy,
            base_z_m=0.0,
            size_xy_m=p_size,
            kind="2x2_clean",
            grade="A",
            lip_rgb=(0.76, 0.24, 0.18),
            drum_offsets=load_a_slots,
            drum_radius=DRUM_200L_RADIUS_M,
            drum_height=DRUM_200L_HEIGHT_M,
            drum_mass_kg=180.0,
            drum_rgb=(0.82, 0.68, 0.26),
            drum_band_dir=drum_band_dir,
            drum_label_variant="intermediate",
        )

        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="LoadB_GradeB_2x2",
            prim_path="/World/Robots/ForkliftPallets/LoadB_GradeB_2x2",
            xy=lb_xy,
            base_z_m=0.0,
            size_xy_m=p_size,
            kind="2x2_clean",
            grade="B",
            lip_rgb=(0.82, 0.65, 0.14),
            drum_offsets=load_b_slots_4,
            drum_radius=DRUM_200L_RADIUS_M,
            drum_height=DRUM_200L_HEIGHT_M,
            drum_mass_kg=140.0,
            drum_rgb=(0.62, 0.66, 0.70),
            drum_band_dir=drum_band_dir,
            drum_label_variant="low",
        )

        if self._stored_stack_slots:
            for lp in ("LoadA_GradeA_2x2", "LoadB_GradeB_2x2"):
                self._add_bottom_plate(f"/World/Robots/ForkliftPallets/{lp}", p_size)
        for zone, slot in self._stored_stack_slots:
            slot_xy = tuple(map(float, self.cfg["storage_zones"][zone]["slots_xy"][int(slot)]))
            s_path = f"/World/Robots/ForkliftPallets/Stored_{zone}_{int(slot)}"
            n_before = len(self.pallets)
            self._create_loaded_pallet(
                DynamicCylinder, SingleRigidPrim, np,
                pallet_id=f"Stored_{zone}_{int(slot)}", prim_path=s_path, xy=slot_xy, base_z_m=0.0,
                size_xy_m=p_size, kind="2x2_clean", grade="A", lip_rgb=(0.45, 0.47, 0.50),
                drum_offsets=all_slots_4, drum_radius=DRUM_200L_RADIUS_M, drum_height=DRUM_200L_HEIGHT_M,
                drum_mass_kg=160.0, drum_rgb=(0.82, 0.68, 0.26), drum_band_dir=drum_band_dir,
                drum_label_variant="low",
            )
            # 1층은 지게차 대상이 아니다: 팔레트 목록에서 빼고, 팔레트·드럼을 고정해 위에 얹을 받침으로 둔다
            del self.pallets[n_before:]
            self._make_kinematic(s_path, *[f"{s_path}_Drum_{i}" for i in range(4)])

        if not self._spawn_exit_dock_overpack:
            return
        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="ExitDock_Overpack320L",
            prim_path="/World/Robots/ForkliftPallets/ExitDock_Overpack320L",
            xy=ed_xy,
            base_z_m=op_z,
            size_xy_m=1.14,
            kind="1x1_overpack",
            grade="OVERPACK",
            lip_rgb=(0.86, 0.60, 0.10),
            drum_offsets=((0.0, 0.0),),
            drum_radius=0.35,
            drum_height=0.955,
            drum_mass_kg=360.0,
            drum_rgb=(0.16, 0.38, 0.27),
            drum_band_dir=drum_band_dir,
            use_overpack_320l_usd=True,
        )

    # [한글] 팀원이 만든 드럼(또는 320L 오버팩) USD 에셋을 불러와 위치·크기·무게·안정화 설정을 한다.
    #   [추가] 일반 드럼은 크기를 재서 200L 표준 615 x 884 mm로 맞춘다. 에셋이 없으면 False를 돌려준다(→ 원기둥으로 대체).
    def _spawn_band_drum_or_overpack_usd(
        self,
        prim_path: str,
        xyz: Tuple[float, float, float],
        mass_kg: float,
        drum_band_dir,
        *,
        label_variant: str = "intermediate",
        use_overpack_320l: bool = False,
        serial: Optional[str] = None,
    ) -> bool:
        if drum_band_dir is None:
            return False
        usd_path = drum_band_dir / ("overpack_320L.usd" if use_overpack_320l else "assets_drums_packs.usd")
        if not usd_path.is_file():
            return False

        from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics
        from isaacsim.core.utils.stage import add_reference_to_stage

        add_reference_to_stage(str(usd_path), prim_path)
        prim = self.stage.GetPrimAtPath(prim_path)
        t_attr = prim.GetAttribute("xformOp:translate")
        o_attr = prim.GetAttribute("xformOp:orient")
        if t_attr and t_attr.IsValid():
            t_attr.Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
            if o_attr and o_attr.IsValid():
                o_attr.Set(Gf.Quatd(1.0, 0.0, 0.0, 0.0))
        else:
            api = UsdGeom.XformCommonAPI(prim)
            if not api.SetTranslate(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2]))):
                xf = UsdGeom.Xformable(prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(
                    Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2]))
                )

        if not use_overpack_320l:
            # 드럼 USD 에셋을 200L 표준(외경 615 mm, 높이 884 mm)에 맞게 크기 조정
            bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
            size = bbox.ComputeWorldBound(prim).ComputeAlignedRange().GetSize()
            if size[0] > 0.1 and size[2] > 0.1:
                sxy = (2.0 * DRUM_200L_RADIUS_M) / max(size[0], size[1])
                sz = DRUM_200L_HEIGHT_M / size[2]
                s_attr = prim.GetAttribute("xformOp:scale")
                if s_attr and s_attr.IsValid():
                    old = s_attr.Get()
                    s_attr.Set(Gf.Vec3f(old[0] * sxy, old[1] * sxy, old[2] * sz))
                else:
                    UsdGeom.Xformable(prim).AddScaleOp().Set(Gf.Vec3f(sxy, sxy, sz))
                print(f"[ForkliftRig] 드럼 크기 {size[0] * 1000:.0f}x{size[2] * 1000:.0f} mm → 615x884 mm (배율 {sxy:.3f}, {sz:.3f})")

        def _stabilize_rb(rb_prim, m_kg: float):
            UsdPhysics.MassAPI.Apply(rb_prim).CreateMassAttr(float(m_kg))
            prb = PhysxSchema.PhysxRigidBodyAPI.Apply(rb_prim)
            prb.CreateSolverPositionIterationCountAttr(24)
            prb.CreateSolverVelocityIterationCountAttr(8)
            prb.CreateMaxDepenetrationVelocityAttr(0.5)
            prb.CreateSleepThresholdAttr(0.005)
            prb.CreateStabilizationThresholdAttr(0.002)

        for cp in Usd.PrimRange(prim):
            if cp.HasAPI(UsdPhysics.CollisionAPI):
                pc = PhysxSchema.PhysxCollisionAPI.Apply(cp)
                pc.CreateContactOffsetAttr(0.004)
                pc.CreateRestOffsetAttr(0.0)

        if use_overpack_320l:
            try:
                vsets = prim.GetVariantSets()
                if vsets.HasVariantSet("lid"):
                    vsets.GetVariantSet("lid").SetVariantSelection("on")
            except Exception:
                pass
            rbs = [p for p in Usd.PrimRange(prim) if p.HasAPI(UsdPhysics.RigidBodyAPI)]
            body_p = next((p for p in rbs if p.GetName() == "Body"), rbs[0] if rbs else None)
            lid_p = next((p for p in rbs if p.GetName() == "Lid"), None)
            if body_p is not None:
                _stabilize_rb(body_p, float(mass_kg) * 0.92)
            if lid_p is not None and body_p is not None and lid_p.IsActive():
                _stabilize_rb(lid_p, float(mass_kg) * 0.08)
                xc = UsdGeom.XformCache()
                T_rel = xc.GetLocalToWorldTransform(lid_p) * xc.GetLocalToWorldTransform(body_p).GetInverse()
                fj = UsdPhysics.FixedJoint.Define(self.stage, f"{prim_path}_LidClampLock")
                fj.CreateBody0Rel().SetTargets([body_p.GetPath()])
                fj.CreateBody1Rel().SetTargets([lid_p.GetPath()])
                fj.CreateLocalPos0Attr(Gf.Vec3f(T_rel.ExtractTranslation()))
                fj.CreateLocalRot0Attr(Gf.Quatf(T_rel.ExtractRotationQuat()))
                fj.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0))
                fj.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        else:
            applied_serial = False
            if serial and drum_band_dir is not None:
                try:
                    if str(drum_band_dir) not in sys.path:
                        sys.path.insert(0, str(drum_band_dir))
                    import drum_dent

                    drum_dent.apply_label(self.stage, prim_path, label_variant, str(serial))
                    applied_serial = True
                except Exception:
                    applied_serial = False
            if not applied_serial:
                try:
                    vsets = prim.GetVariantSets()
                    if vsets.HasVariantSet("label"):
                        vsets.GetVariantSet("label").SetVariantSelection(label_variant)
                except Exception:
                    pass
            for p in Usd.PrimRange(prim):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    _stabilize_rb(p, float(mass_kg))

        self._bind_friction(prim_path)
        return True

    # [한글] 팔레트 1개 + 그 위 드럼들을 만들고, 안전 감시기가 쓸 팔레트 정보(무게·위치)를 등록한다.
    def _make_kinematic(self, *paths: str) -> None:
        from pxr import Usd, UsdPhysics

        for path in paths:
            root = self.stage.GetPrimAtPath(path)
            if not root.IsValid():
                continue
            for prim in Usd.PrimRange(root):
                if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)

    def _add_bottom_plate(self, pallet_path: str, size_xy_m: float) -> None:
        """[한글] 2층에 올릴 팔레트의 바닥판 충돌체(보이지 않음). 다리 9개는 아래층 드럼 사이로 빠지므로 필요하다."""
        from pxr import Gf, UsdGeom, UsdPhysics

        cube = UsdGeom.Cube.Define(self.stage, f"{pallet_path}/stack_bottom_plate")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube.GetPrim())
        xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.006))
        xf.AddScaleOp().Set(Gf.Vec3f(float(size_xy_m), float(size_xy_m), 0.012))
        UsdGeom.Imageable(cube.GetPrim()).CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())

    def _create_loaded_pallet(
        self,
        DynamicCylinder,
        SingleRigidPrim,
        np,
        *,
        pallet_id: str,
        prim_path: str,
        xy: Tuple[float, float],
        base_z_m: float,
        size_xy_m: float,
        kind: str,
        grade: str,
        lip_rgb: Tuple[float, float, float],
        drum_offsets: Tuple[Tuple[float, float], ...],
        drum_radius: float,
        drum_height: float,
        drum_mass_kg: float,
        drum_rgb: Tuple[float, float, float],
        drum_band_dir=None,
        drum_label_variant: str = "intermediate",
        use_overpack_320l_usd: bool = False,
    ) -> None:
        pallet_mass = 55.0 if size_xy_m >= 1.25 else 42.0
        if size_xy_m >= 1.25:
            # Use the same hook-window steel pallet as the ARM #1 supply belt and dock pallets.
            from scene.conveyor_diverter.steel_pallet_v2 import HEIGHT as STEEL_PALLET_H, build_steel_pallet

            build_steel_pallet(self.stage, prim_path, xy, base_z_m, mass=pallet_mass)
            deck_top_z = base_z_m + STEEL_PALLET_H
            # [한글] 아래 PalletTargetSpec 이 쓰는 값. 강철 팔레트 분기에서 정의하지 않아 지게차 생성이
            #        'block_height' 미정의 오류로 통째로 실패하고 있었다 (mockup_pallet_factory 와 같은 식)
            block_height = STEEL_PALLET_H - 0.03 - 0.026
            deck_height = 0.026
        else:
            block_height = OVERPACK_POCKET_TOP_M - 0.03
            deck_height = 0.026
            deck_top_z = build_4way_dynamic_pallet_usd(
                self.stage,
                prim_path,
                xy,
                base_z_m=base_z_m,
                size_xy_m=size_xy_m,
                pallet_mass_kg=pallet_mass,
                block_h_m=block_height,
                deck_h_m=deck_height,
                lip_rgb=lip_rgb,
                physics_mat_prim=self.grip_material.prim if self.grip_material is not None else None,
            )
        rigid = self.world.scene.add(SingleRigidPrim(prim_path=prim_path, name=f"rig_{pallet_id.lower()}"))
        serial_offset = 2026000901 if grade.upper() == "A" else 2026000911
        for idx, (dx, dy) in enumerate(drum_offsets):
            d_path = f"{prim_path}_Drum_{idx}"
            spawned_usd = self._spawn_band_drum_or_overpack_usd(
                d_path,
                (xy[0] + dx, xy[1] + dy, deck_top_z + 0.002),
                drum_mass_kg,
                drum_band_dir,
                label_variant=drum_label_variant,
                use_overpack_320l=use_overpack_320l_usd,
                serial=None if use_overpack_320l_usd else f"{serial_offset + idx:010d}",
            )
            if not spawned_usd:
                self.world.scene.add(
                    DynamicCylinder(
                        prim_path=d_path,
                        name=f"{pallet_id.lower()}_drum_{idx}",
                        position=np.array([xy[0] + dx, xy[1] + dy, deck_top_z + drum_height / 2.0 + 0.004]),
                        radius=drum_radius,
                        height=drum_height,
                        mass=drum_mass_kg,
                        color=np.array(drum_rgb),
                        physics_material=self.grip_material,
                    )
                )
        total_mass = pallet_mass + len(drum_offsets) * drum_mass_kg
        self.pallets.append(
            _RuntimePalletHandle(
                spec=PalletTargetSpec(
                    pallet_id=pallet_id,
                    prim_path=prim_path,
                    kind=kind,
                    grade=grade,
                    size_xy_m=size_xy_m,
                    total_mass_kg=total_mass,
                    base_z_m=base_z_m,
                    block_h_m=block_height,
                    deck_h_m=0.03 + deck_height,
                    world_xyz=(xy[0], xy[1], base_z_m),
                ),
                rigid_prim=rigid,
            )
        )

    # [한글] world.reset() 뒤에 한 번 호출. 관절 번호를 찾고, 포크·바퀴 힘과 감쇠를 설정하고,
    #   애커만 조향 제어기(앞바퀴 2개를 안쪽/바깥쪽 다른 각도로 꺾는 실제 차량 방식)를 만든다.
    def initialize_after_reset(self) -> None:
        import numpy as np
        from isaacsim.robot.wheeled_robots.controllers.ackermann_controller import AckermannController

        self.drive_indices = np.array([
            self.forklift.get_dof_index(name) for name in (
                "left_front_wheel_joint", "right_front_wheel_joint",
                "left_back_wheel_joint", "right_back_wheel_joint",
            )
        ])
        self.steer_indices = np.array([
            self.forklift.get_dof_index("left_rotator_joint"),
            self.forklift.get_dof_index("right_rotator_joint"),
        ])
        self.drive_idx = int(self.drive_indices[2])
        self.steer_idx = int(self.steer_indices[0])
        self.lift_idx = self.forklift.get_dof_index("lift_joint")
        view = self.forklift._articulation_view
        # 포크: 위치 구동, 최대 힘 = 정격 2,000 kg x 9.81 x 1.25 = 24,525 N
        view.set_max_efforts(np.array([[self.spec.lift_force_n]]), joint_indices=np.array([self.lift_idx]))
        # 감쇠 1e4 → 1e5: 2톤급 짐을 실은 포크가 스프링처럼 출렁이지 않게 (임계 감쇠 ≈ 2·√(kp·m) ≈ 9e4)
        view.set_gains(kps=np.array([[1.0e6]]), kds=np.array([[1.0e5]]), joint_indices=np.array([self.lift_idx]))
        # 바퀴 4개: 속도 구동 (강성 0, 감쇠 500 = 목표 회전속도를 따라감), 최대 토크 250 N·m
        view.set_gains(kps=np.array([[0.0] * 4]), kds=np.array([[500.0] * 4]), joint_indices=self.drive_indices)
        view.set_max_efforts(np.array([[250.0] * 4]), joint_indices=self.drive_indices)
        self.ackermann = AckermannController(
            name="forklift_b_ackermann",
            wheel_base=1.652,
            track_width=1.140,
            front_wheel_radius=0.325,
            back_wheel_radius=0.255,
            max_wheel_velocity=getattr(self, "max_wheel_velocity_radps", 5.0),
            invert_steering=True,
            max_wheel_rotation_angle=0.55,
            max_acceleration=0.50,
            max_steering_angle_velocity=1.50,
        )
        self.lift_lower_m = float(self.forklift.dof_properties["lower"][self.lift_idx])
        self.lift_upper_m = min(
            self.spec.mast_option_m,
            float(self.forklift.dof_properties["upper"][self.lift_idx]),
        )
        fork_h, fork_top_z = self._measure_fork_height()
        self.auto_planner.fork_top_at_zero_m = fork_top_z - fork_h
        self.auto_planner.lift_joint_lower_m = self.lift_lower_m
        print(
            f"[ForkliftRig] Forklift B fleet vehicle with NVIDIA ForkliftC physics ready at {self.prim_path} "
            f"(4-wheel Ackermann, zero RTX sensors, teleop disabled) | "
            f"Lift {self.spec.lift_force_n:.0f} N | Realistic 4-way pallets: {len(self.pallets)}"
        )

    # [한글] ROS2로 들어온 미션 명령(JSON 문자열)을 받아 주행 계획기에 넣는다.
    def handle_mission_json(self, payload: str) -> Dict:
        """Accept autonomous mission dispatch JSON on `/forklift_b/mission_cmd` (EXCHANGE_CLEAN_PALLET, REFILL_EMPTY_PALLET, DELIVER_SEALED_OVERPACK, TRANSPORT, CANCEL)."""
        try:
            data = json.loads(payload)
        except Exception as exc:
            return {"ok": False, "reason": f"JSON_ERROR:{exc}"}
        return self.auto_planner.enqueue_mission_dict(data)

    # [한글] 비상정지 켜기/끄기 (켜지면 바퀴 정지 + 포크 높이 고정)
    def set_estop(self, active: bool) -> None:
        xy, _ = self.get_world_xy_and_heading()
        self.supervisor.set_estop(active, xy)

    # [한글] 지게차 현재 위치(x, y)와 포크가 향한 방향(라디안)을 돌려준다.
    def get_world_xy_and_heading(self) -> Tuple[Tuple[float, float], float]:
        from isaacsim.core.utils.rotations import quat_to_euler_angles

        pos, quat = self.forklift.get_world_pose()
        eul_rad = quat_to_euler_angles(quat, degrees=False)
        fork_heading = usd_yaw_to_fork_heading_rad(float(eul_rad[2]))
        return ((float(pos[0]), float(pos[1])), fork_heading)

    # [한글] (리프트 관절 값, 포크 윗면의 실제 높이)를 돌려준다.
    def _measure_fork_height(self) -> Tuple[float, float]:
        joint_height = float(self.forklift.get_joint_positions()[self.lift_idx])
        lift_z = float(self.lift_link.get_world_pose()[0][2])
        return joint_height, lift_z + FORK_TOP_ABOVE_LIFT_ORIGIN_M

    # [한글] 기울기 · 충격 계산기 (처음 부를 때 만듦). 배속은 순찰 KG 수집기와 같은 FORKLIFT_SPEED_SCALE.
    def _ride_metrics(self):
        ride = getattr(self, "_ride", None)
        if ride is None:
            from .ride_metrics import RideMetrics
            try:
                scale = float(os.environ.get("FORKLIFT_SPEED_SCALE", "2.5"))
            except ValueError:
                scale = 2.5
            ride = self._ride = RideMetrics(speed_scale=scale)
        return ride

    # [한글] 매 물리 프레임마다 호출하는 메인 함수.
    #   ① 현재 상태 측정 → ② 주행 계획기가 원하는 속도·조향·포크 높이 계산
    #   → ③ 안전 감시기가 위험하면 막거나 줄임 → ④ 바퀴·조향·포크 관절에 명령 → ⑤ 상태(dict) 반환
    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        patrol_carter_xy: Optional[Tuple[float, float]] = None,
        frame_idx: int = 0,
        hold: bool = False,
    ) -> Tuple[ForkliftSafetyCommand, Dict]:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        # ① 현재 상태 측정 (물리 연결이 끊겼으면 리셋 후 재설정)
        vel = self.forklift.get_linear_velocity()
        if vel is None:
            if self.world is None:                      # [한글] World 없이 붙은 경우: 다시 잡기만 한다
                self._attach_articulation()
            else:
                self.world.reset()
            self.initialize_after_reset()
            vel = np.zeros(3)

        measured_speed = float(np.linalg.norm(vel[:2]))
        xy, fork_heading_rad = self.get_world_xy_and_heading()
        ride = self._ride_metrics()
        try:
            quat = self.forklift.get_world_pose()[1]
        except (TypeError, AttributeError, IndexError):          # [한글] 자세를 못 읽는 시험용 가짜 몸체: 기울기는 0 으로 둔다
            quat = None
        ride_now = ride.update(dt, quat, vel)
        fork_h, fork_top_z = self._measure_fork_height()
        # The lift prim frame sits at the chassis origin; the insertion sensor is at the forks.
        fork_xy = fork_center_xy(xy, fork_heading_rad)
        if not self.auto_planner.is_busy:
            self.auto_planner.fork_top_at_zero_m = fork_top_z - fork_h

        for h in self.pallets:
            ppos = h.rigid_prim.get_world_pose()[0]
            h.spec.world_xyz = (float(ppos[0]), float(ppos[1]), float(ppos[2]))

        docking_cam = getattr(self, "docking_camera", None)
        if docking_cam is not None:
            if not getattr(self, "_dock_capture_active", False) and self.auto_planner.should_request_dock_vision(xy):
                self._dock_capture_active = True
            if getattr(self, "_dock_capture_active", False):
                done, offset = docking_cam.step_capture(frame_idx)
                if done:
                    self._dock_capture_active = False
                    if offset is not None:
                        self.auto_planner.apply_dock_vision_offset(*offset)
                    # [한글] 팔레트를 못 찾아도(offset=None) 이 도킹 스텝에서는 다시 캡처하지 않는다.
                    #        안 그러면 매 프레임 캡처(GPU 읽기)가 반복돼 도킹·하역 중 배속이 ~1x로 떨어진다.
                    self.auto_planner.mark_dock_vision_attempted()

        # ② 주행 계획기: 지금 원하는 속도·조향·포크 높이
        req_lin, req_steer, req_lift_abs = self.auto_planner.compute_command(
            dt,
            xy,
            fork_heading_rad,
            cruise_speed_mps=self.spec.forward_loaded_max_mps,
            reverse_speed_mps=self.spec.reverse_max_mps,
            max_steer_rad=0.55,
            fork_top_z_m=fork_top_z,
            lift_inhibited=self.supervisor.estop_latched or getattr(door_ctrl, "estop_active", False),
            defer_clearance_timer=True,
        )

        mission = self.auto_planner.active_mission_name
        allowed_gate = None
        if mission.startswith("DELIVER_OVERPACK_TO_"):
            allowed_gate = "quarantine_auto_door"

        # ③ 안전 감시기: 하중표·삽입 확인·정지 상태 들기·속도 제한·비상정지 등을 적용
        cmd = self.supervisor.step_safety(
            dt=dt,
            forklift_xy=xy,
            fork_heading_rad=fork_heading_rad,
            measured_speed_mps=measured_speed,
            current_fork_height_m=fork_h,
            lift_link_xy=fork_xy,
            lift_joint_upper_m=self.lift_upper_m,
            requested_linear_mps=req_lin,
            requested_steer_rad=req_steer,
            measured_forward_speed_mps=float(vel[0]) * np.cos(fork_heading_rad) + float(vel[1]) * np.sin(fork_heading_rad),
            requested_lift_delta_m=0.0,
            requested_lift_abs_m=req_lift_abs,
            is_teleop_override=False,
            pallets=[h.spec for h in self.pallets],
            door_ctrl=door_ctrl,
            patrol_carter_xy=None if getattr(self, "ignore_amr", False) else patrol_carter_xy,
            allowed_gate=allowed_gate,
            lift_joint_lower_m=self.lift_lower_m,
            door_approach_linear_mps=self.auto_planner.blocked_approach_linear_mps,
        )
        if hold:
            # [한글] 바깥에서 세움 (반입 라인의 자동문이 덜 열림 · 비상 정지 등): 바퀴만 세우고 포크는 계획대로.
            #        감시기가 세운 것과 같게 다뤄 여유거리 · 진입 박힘 타이머가 오류를 내지 않게 한다.
            cmd = replace(cmd, target_linear_mps=0.0, speed_limit_mps=0.0, wheel_velocity_radps=0.0, protective_stop=True)
        if self.auto_planner.advance_clearance_timer(dt, supervisor_stopped=cmd.protective_stop):
            cmd = replace(
                cmd, target_linear_mps=0.0, speed_limit_mps=0.0,
                wheel_velocity_radps=0.0, steer_position_rad=0.0, protective_stop=True,
            )

        # ④ 애커만 제어기로 바퀴 4개 속도와 조향 2개 각도를 계산해 관절에 명령
        drive_action = self.ackermann.forward(np.array([
            cmd.steer_position_rad,
            1.50,
            cmd.target_linear_mps,
            0.0 if cmd.protective_stop else 0.50,
            dt,
        ]))
        self.forklift.apply_action(
            ArticulationAction(joint_positions=np.asarray(drive_action.joint_positions), joint_indices=self.steer_indices)
        )
        self.forklift.apply_action(
            ArticulationAction(
                joint_velocities=np.asarray(drive_action.joint_velocities),
                joint_indices=self.drive_indices,
            )
        )
        self.forklift.apply_action(
            ArticulationAction(joint_positions=np.array([cmd.lift_position_m]), joint_indices=np.array([self.lift_idx]))
        )

        if frame_idx % 30 == 0 and os.environ.get("FORKLIFT_DIAGNOSTICS") == "1":
            from isaacsim.core.utils.rotations import quat_to_euler_angles

            pose, quat = self.forklift.get_world_pose()
            roll, pitch, _ = quat_to_euler_angles(quat, degrees=True)
            joint_speed = float(self.forklift.get_joint_velocities()[self.drive_idx])
            print(
                f"[ForkliftMotion] frame={frame_idx} dt={dt:.3f} "
                f"xyz=({pose[0]:.3f},{pose[1]:.3f},{pose[2]:.3f}) "
                f"roll={roll:.2f} pitch={pitch:.2f} heading={np.degrees(fork_heading_rad):.1f} "
                f"speed={measured_speed:.3f} "
                f"target={cmd.target_linear_mps:.3f} wheel={drive_action.joint_velocities[2]:.3f} "
                f"actual_wheel={joint_speed:.3f} lift_z={fork_top_z - FORK_TOP_ABOVE_LIFT_ORIGIN_M:.3f} "
                f"steer={cmd.steer_position_rad:.3f} stop={cmd.protective_stop} "
                f"wp={self.auto_planner.queue[0].target_xy if self.auto_planner.queue else None} "
                f"phase={self.auto_planner._line_phase} dock_fault={self.auto_planner.dock_fault} "
                f"blocked={self.auto_planner._guard_blocked} leg={self.auto_planner._kturn_leg_len:.2f} gap={self.auto_planner.clearance_gap(self.get_world_xy_and_heading()[0], fork_heading_rad)[0]:.2f} "
                f"flags={','.join(cmd.active_safety_flags)}",
                flush=True,
            )

        # [한글] 임무 하나가 끝날 때 전진<->후진 전환 횟수와 실제 최소 여유거리를 한 줄로 남긴다 (K턴 줄이기·여유 확인용)
        sign = (cmd.target_linear_mps > 0.03) - (cmd.target_linear_mps < -0.03)
        if sign:
            if getattr(self, "_dir_sign", 0) and sign != self._dir_sign:
                self._dir_flips = getattr(self, "_dir_flips", 0) + 1
            self._dir_sign = sign
        if self.auto_planner.queue:
            gap, who = self.auto_planner.clearance_gap(xy, fork_heading_rad)
            cfg_ = self.auto_planner.cfg
            cwx = float(cfg_["facility"]["central_wall_x_m"])
            door_ys = [float(cfg_["gates"][g]["center_xy"][1]) for g in ("clean_auto_door", "quarantine_auto_door")]
            in_door_zone = abs(xy[0] - cwx) <= 3.0 and any(abs(xy[1] - dy) <= 2.5 for dy in door_ys)
            if gap < getattr(self, "_min_gap", (9.0, ""))[0]:
                self._min_gap = (gap, who)
            if in_door_zone and gap < getattr(self, "_min_door_gap", (9.0, ""))[0]:
                self._min_door_gap = (gap, who)
        name = self.auto_planner.active_mission_name
        if name != getattr(self, "_flip_mission", "IDLE"):
            if getattr(self, "_flip_mission", "IDLE") != "IDLE":     # 다음 임무로 바로 이어질 때도 이전 임무를 기록한다
                g, w = getattr(self, "_min_gap", (9.0, "-"))
                dg, dw = getattr(self, "_min_door_gap", (9.0, "-"))
                print(
                    f"[ForkliftRig] {self._flip_mission}: 전진<->후진 전환 {getattr(self, '_dir_flips', 0)}회, "
                    f"최소 여유 {g:.2f} m ({w}), 문 구간 최소 여유 {dg:.2f} m ({dw})",
                    flush=True,
                )
            self._dir_flips, self._dir_sign = 0, 0
            self._min_gap, self._min_door_gap = (9.0, ""), (9.0, "")
            self._flip_mission = name

        # [한글] 도킹 정렬 결과를 한 줄씩 남긴다 (재시도가 왜 났는지 확인용)
        _dal = self.auto_planner.dock_alignment_log
        _n_logged = getattr(self, "_dock_log_printed", 0)
        if len(_dal) > _n_logged:
            for _e in _dal[_n_logged:]:
                _why = _e.get('runin_retry')   # [한글] 진입 확인(commit: 포크가 닿기 전 옆·각도 오차) / 박힘(stall) 으로 뒤로 빠졌다 재진입
                _verdict = ('통과' if _e.get('aligned') else
                            (f"진입 전 재시도({'옆·각도 오차' if _why == 'commit' else '박힘'})" if _why else '재시도'))
                print(f"[ForkliftRig] 도킹 정렬 {_e.get('mission')} -> {_e.get('target')}: 각도 오차 {_e.get('heading_err_deg')} deg, "
                      f"옆 오차 {_e.get('lateral_m')} m, {_verdict} (재시도 {_e.get('retry')}회째)", flush=True)
            self._dock_log_printed = len(_dal)

        # ⑤ ROS2로 내보낼 상태 정보
        status = self.supervisor.get_status_dict(xy, fork_heading_rad, measured_speed, fork_h)
        status["mission"] = self.auto_planner.active_mission_name
        status["fork_top_z_m"] = round(fork_top_z, 4)
        status["tilt_deg"] = ride_now["tilt_deg"]        # [한글] 차체 기울기 · 충격: 순찰 KG 수집기가 읽어 이송 이력에 기록
        status["impact_g"] = ride_now["impact_g"]
        status["dock_fault"] = self.auto_planner.dock_fault
        if self.auto_planner.dock_alignment_log:
            status["last_dock_alignment"] = self.auto_planner.dock_alignment_log[-1]
        return (cmd, status)

    def close(self) -> None:
        self._dock_capture_active = False
        if self.docking_camera is not None:
            self.docking_camera.close()
