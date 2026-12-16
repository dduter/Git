"""Isaac Sim 5.1 Articulation Rig & Zero-Jitter Realistic 4-Way Industrial Pallet Builder for Forklift B.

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

from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

from .forklift_safety import (
    DEFAULT_FORKLIFT_PRIM_PATH,
    FORKLIFT_USD_REL_PATH,
    ForkliftAutonomousPlanner,
    ForkliftSafetyCommand,
    ForkliftSafetySpec,
    ForkliftSafetySupervisor,
    PalletTargetSpec,
    FORK_TOP_ABOVE_LIFT_ORIGIN_M,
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


def _get_or_create_matte_pallet_materials(stage, wood_rgb, steel_rgb, tag_rgb, tag_key: str):
    from pxr import Gf, Sdf, UsdShade

    looks = "/World/Robots/PalletLooks"
    wood_path = f"{looks}/IndustrialWood"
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

    wood_tex = Path(__file__).resolve().parents[1] / "scene" / "assets" / "wood_pallet" / "wood_albedo.jpg"
    m_wood = _simple_mat(wood_path, wood_rgb, metallic=0.0, roughness=0.90, tex_file=wood_tex)
    m_steel = _simple_mat(steel_path, steel_rgb, metallic=0.08, roughness=0.84)
    m_tag = _simple_mat(tag_path, tag_rgb, metallic=0.04, roughness=0.86)
    return m_wood, m_steel, m_tag


def build_4way_dynamic_pallet_usd(
    stage,
    prim_path: str,
    xy: Tuple[float, float],
    *,
    base_z_m: float = 0.0,
    size_xy_m: float = 1.36,
    pallet_mass_kg: float = 55.0,
    block_h_m: float = 0.25,
    stringer_h_m: float = 0.03,
    deck_h_m: float = 0.03,
    deck_rgb: Tuple[float, float, float] = (0.55, 0.38, 0.20),
    lip_rgb: Tuple[float, float, float] = (0.76, 0.24, 0.18),
    physics_mat_prim=None,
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
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(pallet_mass_kg))
    if PhysxSchema is not None:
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

    def _box(name: str, size: Tuple[float, float, float], pos: Tuple[float, float, float], mat, *, collide: bool, guide: bool = False):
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

    # 2) 7 realistic slatted hardwood top planks (`collide=False` visual mesh)
    n_slats = 7
    gap_m = 0.032
    slat_w = (size_xy_m - (n_slats - 1) * gap_m) / n_slats
    y_start = -size_xy_m / 2.0 + slat_w / 2.0
    for s_idx in range(n_slats):
        sy = y_start + s_idx * (slat_w + gap_m)
        _box(f"top_slat_{s_idx}", (size_xy_m, slat_w, deck_h_m), (0.0, sy, deck_z_center), m_wood, collide=False)

    # 3) 3 transverse bearer stringers + 9 (3x3) 4-way fork blocks + 3 thin bottom runners
    post_w = 0.13
    edge = size_xy_m / 2.0 - post_w / 2.0 - 0.01
    coords_3 = (-edge, 0.0, edge)
    corner_idx = 0
    for ix, bx in enumerate(coords_3):
        _box(f"stringer_{ix}", (post_w, size_xy_m, stringer_h_m), (bx, 0.0, block_h_m + stringer_h_m / 2.0), m_wood, collide=False)
        _box(f"bottom_runner_{ix}", (post_w, size_xy_m, 0.018), (bx, 0.0, 0.009), m_wood, collide=False)
        for iy, by in enumerate(coords_3):
            is_corner = ix in (0, 2) and iy in (0, 2)
            bname = f"corner_block_{corner_idx}" if is_corner else f"mid_block_{ix}_{iy}"
            if is_corner:
                corner_idx += 1
            _box(bname, (post_w, post_w, block_h_m), (bx, by, block_h_m / 2.0), m_wood, collide=True)

    # 4) 4 outer dark-steel corner chocks (`collide=False`, outside 0.605m drum chime!) + grade ID plate
    chock_w = 0.045
    c_off = size_xy_m / 2.0 - chock_w / 2.0
    chock_z = total_sub_h + deck_h_m + 0.016
    for side, (cx, cy) in (
        ("sw", (-c_off, -c_off)),
        ("nw", (-c_off, c_off)),
        ("se", (c_off, -c_off)),
        ("ne", (c_off, c_off)),
    ):
        _box(f"corner_chock_{side}", (chock_w, chock_w, 0.032), (cx, cy, chock_z), m_steel, collide=False)

    _box("grade_id_plate", (0.36, 0.010, stringer_h_m), (0.0, -size_xy_m / 2.0 - 0.005, block_h_m + stringer_h_m / 2.0), m_tag, collide=False)

    if physics_mat_prim is not None:
        UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(
            UsdShade.Material(physics_mat_prim),
            UsdShade.Tokens.weakerThanDescendants,
            "physics",
        )

    return float(base_z_m + total_sub_h + deck_h_m)


@dataclass
class _RuntimePalletHandle:
    spec: PalletTargetSpec
    rigid_prim: object


class ForkliftRig:
    """Autonomous-only Isaac Sim 5.1 controller for `ForkliftB` (zero RTX sensors, zero manual teleop)."""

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
        spec: Optional[ForkliftSafetySpec] = None,
        log_dir=None,
    ):
        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.prim_path = prim_path
        self._load_a_initial_drums = max(0, min(4, int(load_a_initial_drums)))
        # Live pipeline: both docks start EMPTY (ARM #1 fills them) and the exit dock waits for the real sealed overpack
        self._load_b_initial_drums = max(0, min(4, int(load_b_initial_drums)))
        self._spawn_exit_dock_overpack = bool(spawn_exit_dock_overpack)
        self.spec = spec if spec is not None else ForkliftSafetySpec()
        self.supervisor = ForkliftSafetySupervisor(facility_cfg, spec=self.spec, log_dir=log_dir)
        self.auto_planner = ForkliftAutonomousPlanner(facility_cfg)

        self.forklift = None
        self.lift_link = None
        self.grip_material = None
        self.drive_idx: int = -1
        self.steer_idx: int = -1
        self.lift_idx: int = -1
        self.lift_upper_m: float = self.spec.mast_option_m
        self.pallets: List[_RuntimePalletHandle] = []

        self._spawn_articulation_and_pallets(spawn_dynamic_facility_pallets)

    def _bind_friction(self, prim_path: str) -> None:
        from pxr import UsdShade

        prim = self.stage.GetPrimAtPath(prim_path)
        if prim and prim.IsValid() and self.grip_material is not None:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(
                UsdShade.Material(self.grip_material.prim),
                UsdShade.Tokens.weakerThanDescendants,
                "physics",
            )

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

    def _install_lift_collision_shapes(self) -> None:
        """리프트 링크 충돌 형상 (install_lift_collision_shapes). 묶음은 self.lift_collision_groups, 없으면 기본값 (cab 뺌)."""
        install_lift_collision_shapes(self.stage, self.prim_path,
                                      getattr(self, "lift_collision_groups", LIFT_COLLISION_DEFAULT_GROUPS))

    def _spawn_articulation_and_pallets(self, spawn_dynamic_facility_pallets: bool) -> None:
        import numpy as np
        from pxr import UsdGeom, UsdPhysics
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
        spawn_xyz = list(fcfg.get("spawn_xyz", [19.20, 10.20, 0.05]))
        spawn_z = float(fcfg.get("spawn_z_m", spawn_xyz[2] if spawn_xyz[2] > 0.01 else 0.05))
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
        body_prim = self.stage.GetPrimAtPath(f"{self.prim_path}/body")
        if body_prim and body_prim.IsValid():
            UsdPhysics.MassAPI.Apply(body_prim).CreateMassAttr(float(self.spec.body_mass_kg))
        self._install_lift_collision_shapes()
        self._bind_friction(f"{self.prim_path}/lift")
        self.lift_link = self.world.scene.add(
            SingleRigidPrim(prim_path=f"{self.prim_path}/lift", name="forklift_b_lift_link")
        )

        if spawn_dynamic_facility_pallets:
            self._deactivate_overlapping_static_mockups()
            self._spawn_facility_dynamic_pallets(DynamicCylinder, SingleRigidPrim, np)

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

        half_p = 0.625 / 2.0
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
            drum_radius=0.285,
            drum_height=0.884,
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
            drum_radius=0.285,
            drum_height=0.884,
            drum_mass_kg=140.0,
            drum_rgb=(0.62, 0.66, 0.70),
            drum_band_dir=drum_band_dir,
            drum_label_variant="low",
        )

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
        block_height = OVERPACK_POCKET_TOP_M - 0.03 if use_overpack_320l_usd else 0.25
        deck_height = 0.026 if use_overpack_320l_usd else 0.03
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

    def initialize_after_reset(self) -> None:
        import numpy as np

        self.drive_idx = self.forklift.get_dof_index("back_wheel_drive")
        self.steer_idx = self.forklift.get_dof_index("back_wheel_swivel")
        self.lift_idx = self.forklift.get_dof_index("lift_joint")
        view = self.forklift._articulation_view
        view.set_max_efforts(np.array([[self.spec.lift_force_n]]), joint_indices=np.array([self.lift_idx]))
        view.set_gains(kps=np.array([[1.0e6]]), kds=np.array([[1.0e4]]), joint_indices=np.array([self.lift_idx]))
        # ForkliftB USD ships with non-zero position stiffness (kp=5729.6) on `back_wheel_drive`,
        # which acts like a rubber-band spring stalling the wheel after ~8m of travel unless zeroed!
        view.set_gains(kps=np.array([[0.0]]), kds=np.array([[5.0e5]]), joint_indices=np.array([self.drive_idx]))
        self.lift_lower_m = float(self.forklift.dof_properties["lower"][self.lift_idx])
        self.lift_upper_m = min(
            self.spec.mast_option_m,
            float(self.forklift.dof_properties["upper"][self.lift_idx]),
        )
        print(
            f"[ForkliftRig] Autonomous ABB Flexley F702 ready at {self.prim_path} (zero RTX sensors, teleop disabled) | "
            f"Lift {self.spec.lift_force_n:.0f} N | Realistic 4-way pallets: {len(self.pallets)}"
        )

    def handle_mission_json(self, payload: str) -> Dict:
        """Accept autonomous mission dispatch JSON on `/forklift_b/mission_cmd` (EXCHANGE_CLEAN_PALLET, REFILL_EMPTY_PALLET, DELIVER_SEALED_OVERPACK, TRANSPORT, CANCEL)."""
        try:
            data = json.loads(payload)
        except Exception as exc:
            return {"ok": False, "reason": f"JSON_ERROR:{exc}"}
        return self.auto_planner.enqueue_mission_dict(data)

    def set_estop(self, active: bool) -> None:
        xy, _ = self.get_world_xy_and_heading()
        self.supervisor.set_estop(active, xy)

    def get_world_xy_and_heading(self) -> Tuple[Tuple[float, float], float]:
        from isaacsim.core.utils.rotations import quat_to_euler_angles

        pos, quat = self.forklift.get_world_pose()
        eul_rad = quat_to_euler_angles(quat, degrees=False)
        fork_heading = usd_yaw_to_fork_heading_rad(float(eul_rad[2]))
        return ((float(pos[0]), float(pos[1])), fork_heading)

    def step(
        self,
        dt: float,
        *,
        door_ctrl=None,
        patrol_carter_xy: Optional[Tuple[float, float]] = None,
        frame_idx: int = 0,
    ) -> Tuple[ForkliftSafetyCommand, Dict]:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        vel = self.forklift.get_linear_velocity()
        if vel is None:
            self.world.reset()
            self.initialize_after_reset()
            vel = np.zeros(3)

        measured_speed = float(np.linalg.norm(vel[:2]))
        xy, fork_heading_rad = self.get_world_xy_and_heading()
        fork_h = float(self.forklift.get_joint_positions()[self.lift_idx])
        lift_pos = self.lift_link.get_world_pose()[0]
        lift_xy = (float(lift_pos[0]), float(lift_pos[1]))
        fork_top_z = float(lift_pos[2]) + FORK_TOP_ABOVE_LIFT_ORIGIN_M
        if not self.auto_planner.is_busy:
            self.auto_planner.fork_top_at_zero_m = fork_top_z - fork_h

        for h in self.pallets:
            ppos = h.rigid_prim.get_world_pose()[0]
            h.spec.world_xyz = (float(ppos[0]), float(ppos[1]), float(ppos[2]))

        req_lin, req_steer, req_lift_abs = self.auto_planner.compute_command(
            dt,
            xy,
            fork_heading_rad,
            cruise_speed_mps=self.spec.forward_loaded_max_mps,
            reverse_speed_mps=self.spec.reverse_max_mps,
            max_steer_rad=0.82,
        )

        mission = self.auto_planner.active_mission_name
        allowed_gate = None
        if mission.startswith("DELIVER_OVERPACK_TO_"):
            allowed_gate = "quarantine_auto_door"

        cmd = self.supervisor.step_safety(
            dt=dt,
            forklift_xy=xy,
            fork_heading_rad=fork_heading_rad,
            measured_speed_mps=measured_speed,
            current_fork_height_m=fork_h,
            lift_link_xy=lift_xy,
            lift_joint_upper_m=self.lift_upper_m,
            requested_linear_mps=req_lin,
            requested_steer_rad=req_steer,
            requested_lift_delta_m=0.0,
            requested_lift_abs_m=req_lift_abs,
            is_teleop_override=False,
            pallets=[h.spec for h in self.pallets],
            door_ctrl=door_ctrl,
            patrol_carter_xy=patrol_carter_xy,
            allowed_gate=allowed_gate,
            lift_joint_lower_m=self.lift_lower_m,
        )

        self.forklift.apply_action(
            ArticulationAction(
                joint_positions=np.array([cmd.steer_position_rad, cmd.lift_position_m]),
                joint_indices=np.array([self.steer_idx, self.lift_idx]),
            )
        )
        self.forklift.apply_action(
            ArticulationAction(
                joint_velocities=np.array([cmd.wheel_velocity_radps]),
                joint_indices=np.array([self.drive_idx]),
            )
        )

        status = self.supervisor.get_status_dict(xy, fork_heading_rad, measured_speed, fork_h)
        status["mission"] = self.auto_planner.active_mission_name
        status["fork_top_z_m"] = round(fork_top_z, 4)
        status["dock_fault"] = self.auto_planner.dock_fault
        if self.auto_planner.dock_alignment_log:
            status["last_dock_alignment"] = self.auto_planner.dock_alignment_log[-1]
        return (cmd, status)
