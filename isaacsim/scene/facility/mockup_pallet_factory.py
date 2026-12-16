"""Mockup 2x2 4-Drum Pallet, 320L Shielded Overpack + 1x1 Pallet, and Lid Magazine Factory.

CPU import-safe (no top-level pxr imports). Designed so teammates can swap in their
final 4-drum pallet USD later by replacing a single path while keeping identical
KORAD dimensions (1.30m x 1.30m x 0.15m, 60mm retention lip, fork pockets).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


# KORAD heavy-duty steel 2x2 drum pallet dimensions (1.36m x 1.36m x 0.15m, 120mm perimeter retention rim)
DRUM_ASSET_USD = Path(__file__).resolve().parents[1] / "assets" / "drum_overpack_band" / "assets_drums_packs.usd"
# 재포장(볼트 체결) 오버팩: 반입 라인 ARM #2 · #3 가 만드는 것과 같은 플랜지형 (원점 = 본체 바닥 중심)
FLANGE_OVERPACK_DIR = Path(__file__).resolve().parents[1] / "assets" / "overpack_320l_flange"
FLANGE_OVERPACK_SEALED_USD = FLANGE_OVERPACK_DIR / "Overpack320L_FlangeClosed.usda"
FLANGE_OVERPACK_OPEN_USD = FLANGE_OVERPACK_DIR / "Overpack320L_FlangeBody.usda"
PALLET_2X2_SIZE = (1.36, 1.36, 0.15)
PALLET_RIM_H = 0.120
PALLET_2X2_SLOTS = (
    (-0.340, -0.340),
    (0.340, -0.340),
    (-0.340, 0.340),
    (0.340, 0.340),
)
PALLET_1X1_SIZE = (1.14, 1.14, 0.15)
DRUM_200L_RADIUS = 0.2925
DRUM_200L_HEIGHT = 0.884
PALLET_STACK_PITCH_Z = PALLET_2X2_SIZE[2] + DRUM_200L_HEIGHT  # 0.15 + 0.884 = 1.034 m (팔레트+드럼 1단 높이)
OVERPACK_320L_RADIUS = 0.3565
OVERPACK_320L_HEIGHT = 0.955
OVERPACK_LID_HEIGHT = 0.055


@dataclass
class MockupPalletState:
    pallet_id: str
    kind: str  # "2x2_clean" | "1x1_overpack"
    lane: str  # "A" | "B" | "OVERPACK"
    xy: Tuple[float, float]
    z: float = 0.25
    drums: List[str] = field(default_factory=list)
    lid_sealed: bool = False
    state: str = "SPAWNED"  # SPAWNED | LOADING | READY_OUTFEED | AT_OUTFEED | PICKED_UP

    @property
    def capacity(self) -> int:
        return 4 if self.kind == "2x2_clean" else 1

    @property
    def is_full(self) -> bool:
        return len(self.drums) >= self.capacity

    def add_drum(self, drum_id: str) -> Tuple[float, float]:
        if self.is_full:
            raise ValueError(f"Pallet {self.pallet_id} is already full ({self.capacity})")
        idx = len(self.drums)
        self.drums.append(drum_id)
        if self.kind == "2x2_clean":
            dx, dy = PALLET_2X2_SLOTS[idx]
            return (self.xy[0] + dx, self.xy[1] + dy)
        return self.xy

    def to_dict(self) -> Dict:
        return {
            "pallet_id": self.pallet_id,
            "kind": self.kind,
            "lane": self.lane,
            "xy": [round(self.xy[0], 3), round(self.xy[1], 3)],
            "z": round(self.z, 3),
            "drums": list(self.drums),
            "capacity": self.capacity,
            "is_full": self.is_full,
            "lid_sealed": self.lid_sealed,
            "state": self.state,
        }


@dataclass
class LidMagazineState:
    xy: Tuple[float, float]
    max_lids: int = 8
    remaining_lids: int = 8
    lid_mass_kg: float = 5.0

    def dispense_lid(self) -> bool:
        if self.remaining_lids <= 0:
            return False
        self.remaining_lids -= 1
        return True

    def restock(self, count: Optional[int] = None) -> int:
        self.remaining_lids = self.max_lids if count is None else min(self.max_lids, max(0, count))
        return self.remaining_lids

    def to_dict(self) -> Dict:
        return {
            "xy": [round(self.xy[0], 3), round(self.xy[1], 3)],
            "remaining_lids": self.remaining_lids,
            "max_lids": self.max_lids,
            "lid_mass_kg": self.lid_mass_kg,
        }


def _make_preview_material(
    stage,
    mat_path: str,
    rgb: Tuple[float, float, float],
    metallic: float = 0.1,
    roughness: float = 0.6,
    tex_file: Optional[Path] = None,
):
    from pxr import Gf, Sdf, UsdShade

    existing = stage.GetPrimAtPath(mat_path)
    if existing and existing.IsValid():
        return UsdShade.Material(existing)
    mat = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    if tex_file is not None and tex_file.is_file():
        st = UsdShade.Shader.Define(stage, f"{mat_path}/PrimvarST")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
        alb = UsdShade.Shader.Define(stage, f"{mat_path}/Albedo")
        alb.CreateIdAttr("UsdUVTexture")
        alb.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(tex_file.resolve())))
        alb.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        alb.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.CreateOutput("result", Sdf.ValueTypeNames.Float2))
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            alb.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        )
    else:
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def _bind_mat(prim, mat) -> None:
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI(prim).Bind(mat)


def _create_box(stage, path: str, pos: Tuple[float, float, float], size: Tuple[float, float, float], mat=None, collide: bool = False):
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.GetSizeAttr().Set(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat is not None:
        _bind_mat(cube.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _create_cylinder(stage, path: str, pos: Tuple[float, float, float], radius: float, height: float, mat=None, collide: bool = False):
    from pxr import Gf, UsdGeom, UsdPhysics

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.GetRadiusAttr().Set(float(radius))
    cyl.GetHeightAttr().Set(float(height))
    cyl.GetAxisAttr().Set("Z")
    xf = UsdGeom.Xformable(cyl)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if mat is not None:
        _bind_mat(cyl.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


def _add_asset_look(stage, path: str, asset_prim: str, pos: Tuple[float, float, float], yaw_deg: float, variants: dict):
    """팀 드럼 에셋(drum_overpack_band)의 겉모습만 가져옵니다. 강체 · 질량 · 충돌체는 끕니다."""
    from pxr import Gf, UsdGeom, UsdPhysics

    wrap = UsdGeom.Xform.Define(stage, path)
    wrap.AddTranslateOp().Set(Gf.Vec3d(*pos))
    wrap.AddRotateZOp().Set(float(yaw_deg))
    prim = stage.DefinePrim(f"{path}/Asset", "Xform")
    if not hasattr(prim, "GetVariantSets"):  # CPU 시험용 가짜 스테이지는 USD 참조 · variant 를 지원하지 않음
        return
    prim.GetReferences().AddReference(str(DRUM_ASSET_USD), asset_prim)
    for name, value in variants.items():
        prim.GetVariantSets().GetVariantSet(name).SetVariantSelection(value)
    parts = [prim] + [prim.GetChild(n) for n in ("Body", "Lid")]
    for part in parts:
        if not part or not part.IsValid():
            continue
        part.RemoveAPI(UsdPhysics.RigidBodyAPI)
        part.RemoveAPI(UsdPhysics.MassAPI)
        collision = part.GetChild("Collision")
        if collision and collision.IsValid():
            collision.SetActive(False)


def _strip_physics(prim) -> None:
    """참조한 에셋 아래의 강체 · 질량 · 충돌체 · 충돌 그룹을 끕니다 (모형 · PointInstancer 원형은 그림만).

    충돌 전용 prim (purpose = guide 인 충돌 메시, collision · threads 묶음, 충돌 그룹) 은 끄고, 강체 · 질량 API 는 지웁니다.
    """
    from pxr import Usd, UsdGeom, UsdPhysics

    it = iter(Usd.PrimRange(prim))
    for p in it:
        collider_only = p.HasAPI(UsdPhysics.CollisionAPI) and p.IsA(UsdGeom.Imageable) \
            and UsdGeom.Imageable(p).ComputePurpose() == UsdGeom.Tokens.guide
        if p.GetName() in ("collision", "Collision", "threads", "CollisionGroups") or p.IsA(UsdPhysics.CollisionGroup) \
                or p.IsA(UsdPhysics.Joint) or collider_only:
            p.SetActive(False)
            it.PruneChildren()
            continue
        for name in p.GetAppliedSchemas():
            if any(k in name for k in ("RigidBodyAPI", "MassAPI", "CollisionAPI", "ContactReportAPI")):
                p.RemoveAppliedSchema(name)


def _add_flange_overpack_look(stage, path: str, pos: Tuple[float, float, float], yaw_deg: float, sealed: bool):
    """재포장 오버팩(플랜지형) 겉모습: 덮개 · 볼트 8 개를 체결한 것 (sealed) 또는 본체만. 물리는 끕니다."""
    from pxr import Gf, UsdGeom

    wrap = UsdGeom.Xform.Define(stage, path)
    wrap.AddTranslateOp().Set(Gf.Vec3d(*pos))
    wrap.AddRotateZOp().Set(float(yaw_deg))
    prim = stage.DefinePrim(f"{path}/Asset", "Xform")
    if not hasattr(prim, "GetVariantSets"):  # CPU 시험용 가짜 스테이지는 USD 참조를 지원하지 않음
        return
    prim.GetReferences().AddReference(str(FLANGE_OVERPACK_SEALED_USD if sealed else FLANGE_OVERPACK_OPEN_USD))
    _strip_physics(prim)


def spawn_mockup_2x2_pallet(
    stage,
    prim_path: str,
    xyz: Tuple[float, float, float],
    grade_label: str = "A",
    num_drums: int = 0,
    collide: bool = False,
    *,
    use_storage_asset: bool = False,
):
    """Build a realistic slatted 4-way industrial hardwood + steel corner-bracket 2x2 pallet (background collide=False)."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*xyz))

    steel_tex = Path(__file__).resolve().parents[1] / "assets" / "steel_pallet" / "steel_checker_albedo.png"
    steel_deck_mat = _make_preview_material(stage, "/World/Facility/Looks/HeavySteelPallet", (0.38, 0.42, 0.47), 0.78, 0.38, tex_file=steel_tex)
    steel_mat = _make_preview_material(stage, "/World/Facility/Looks/QuarantinePallet", (0.18, 0.21, 0.25), 0.78, 0.40)
    rim_rgb = (0.78, 0.24, 0.18) if grade_label == "A" else (0.84, 0.66, 0.14)
    rim_mat = _make_preview_material(stage, f"/World/Facility/Looks/PalletRim_{grade_label}", rim_rgb, 0.35, 0.42)

    lx, ly, hz = PALLET_2X2_SIZE
    plank_h = 0.024
    str_h = 0.028
    blk_h = hz - plank_h - str_h

    if collide:
        _create_box(stage, f"{prim_path}/TopDeckCollider", (0.0, 0.0, hz - plank_h / 2.0), (lx, ly, plank_h), steel_deck_mat, collide=True)

    # Solid welded steel top deck plate + 2 steel channel ribs
    _create_box(stage, f"{prim_path}/SteelTopPlate", (0.0, 0.0, hz - plank_h / 2.0), (lx, ly, plank_h), steel_deck_mat, collide=False)
    for r_idx, ry in enumerate((-ly * 0.24, ly * 0.24)):
        _create_box(stage, f"{prim_path}/SteelRib_{r_idx}", (0.0, ry, hz + 0.004), (lx - 0.04, 0.06, 0.008), steel_mat, collide=False)

    # 3 steel C-channel stringers + 9 (3x3) steel box-section legs + 3 bottom skids
    edge_x = lx / 2.0 - 0.065
    edge_y = ly / 2.0 - 0.065
    for ix, bx in enumerate((-edge_x, 0.0, edge_x)):
        _create_box(stage, f"{prim_path}/Stringer_{ix}", (bx, 0.0, blk_h + str_h / 2.0), (0.095, ly, str_h), steel_mat, collide=False)
        _create_box(stage, f"{prim_path}/BottomSkid_{ix}", (bx, 0.0, 0.007), (0.095, ly, 0.014), steel_mat, collide=False)
        for iy, by in enumerate((-edge_y, 0.0, edge_y)):
            _create_box(stage, f"{prim_path}/Block_{ix}_{iy}", (bx, by, blk_h / 2.0 + 0.007), (0.095, 0.095, blk_h - 0.007), steel_mat, collide=False)

    # 4-sided raised steel retention rim (120mm) to prevent drum tipping
    rim_t = 0.022
    rim_zc = hz + PALLET_RIM_H / 2.0
    _create_box(stage, f"{prim_path}/RimNorth", (0.0, ly / 2.0 - rim_t / 2.0, rim_zc), (lx, rim_t, PALLET_RIM_H), rim_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimSouth", (0.0, -ly / 2.0 + rim_t / 2.0, rim_zc), (lx, rim_t, PALLET_RIM_H), rim_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimWest", (-lx / 2.0 + rim_t / 2.0, 0.0, rim_zc), (rim_t, ly - 2.0 * rim_t, PALLET_RIM_H), rim_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimEast", (lx / 2.0 - rim_t / 2.0, 0.0, rim_zc), (rim_t, ly - 2.0 * rim_t, PALLET_RIM_H), rim_mat, collide=collide)

    # 4 outer dark-steel corner brackets + side grade ID plate
    c_off = lx / 2.0 - 0.025
    for ci, (cx, cy) in enumerate(((-c_off, -c_off), (-c_off, c_off), (c_off, -c_off), (c_off, c_off))):
        _create_box(stage, f"{prim_path}/CornerBracket_{ci}", (cx, cy, hz + PALLET_RIM_H / 2.0), (0.05, 0.05, PALLET_RIM_H), steel_mat, collide=False)
    _create_box(stage, f"{prim_path}/GradePlate", (0.0, -ly / 2.0 - 0.004, blk_h + str_h / 2.0), (0.34, 0.010, str_h), rim_mat, collide=False)

    drum_count = min(4, max(0, int(num_drums)))
    if drum_count and not use_storage_asset:
        drum_mat = _make_preview_material(stage, f"/World/Facility/Looks/Drum_{grade_label}", (0.80, 0.67, 0.26), 0.08, 0.84)

    for i in range(drum_count):
        dx, dy = PALLET_2X2_SLOTS[i]
        if use_storage_asset:
            # 라벨(에셋의 +X)이 팔레트 바깥(남/북)을 향하게 돌립니다
            _add_asset_look(
                stage,
                f"{prim_path}/Drum_{i}",
                "/Drum200L",
                (dx, dy, hz),
                -90.0 if dy < 0 else 90.0,
                {"label": "intermediate" if grade_label == "A" else "low"},
            )
        else:
            _create_cylinder(
                stage,
                f"{prim_path}/Drum_{i}",
                (dx, dy, hz + DRUM_200L_HEIGHT / 2.0),
                DRUM_200L_RADIUS,
                DRUM_200L_HEIGHT,
                drum_mat,
                collide=False,
            )
            _create_cylinder(
                stage,
                f"{prim_path}/DrumBand_{i}",
                (dx, dy, hz + DRUM_200L_HEIGHT * 0.55),
                DRUM_200L_RADIUS + 0.005,
                0.14,
                rim_mat,
                collide=False,
            )
    return root


def spawn_overpack_320l_on_pallet(
    stage,
    prim_path: str,
    xyz: Tuple[float, float, float],
    lid_sealed: bool = False,
    collide: bool = False,
    *,
    use_storage_asset: bool = False,
):
    """Build a 320L shielded overpack mounted on a realistic 4-way steel-reinforced quarantine skid pallet."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*xyz))

    steel_tex = Path(__file__).resolve().parents[1] / "assets" / "steel_pallet" / "steel_checker_albedo.png"
    pallet_mat = _make_preview_material(stage, "/World/Facility/Looks/QuarantinePallet", (0.38, 0.42, 0.47), 0.78, 0.38, tex_file=steel_tex)
    frame_1x1_mat = _make_preview_material(stage, "/World/Facility/Looks/QuarantinePalletFrame", (0.18, 0.21, 0.25), 0.78, 0.40)
    rim_1x1_mat = _make_preview_material(stage, "/World/Facility/Looks/OverpackPalletRim", (0.86, 0.60, 0.10), 0.35, 0.42)

    lx, ly, hz = PALLET_1X1_SIZE
    plank_h = 0.026
    blk_h = hz - plank_h
    if collide:
        _create_box(stage, f"{prim_path}/PalletDeck", (0.0, 0.0, hz - plank_h / 2.0), (lx, ly, plank_h), pallet_mat, collide=True)
    _create_box(stage, f"{prim_path}/SteelTopPlate", (0.0, 0.0, hz - plank_h / 2.0), (lx, ly, plank_h), pallet_mat, collide=False)
    rim_t = 0.024
    rim_zc = hz + PALLET_RIM_H / 2.0
    _create_box(stage, f"{prim_path}/RimNorth", (0.0, ly / 2.0 - rim_t / 2.0, rim_zc), (lx, rim_t, PALLET_RIM_H), rim_1x1_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimSouth", (0.0, -ly / 2.0 + rim_t / 2.0, rim_zc), (lx, rim_t, PALLET_RIM_H), rim_1x1_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimWest", (-lx / 2.0 + rim_t / 2.0, 0.0, rim_zc), (rim_t, ly - 2.0 * rim_t, PALLET_RIM_H), rim_1x1_mat, collide=collide)
    _create_box(stage, f"{prim_path}/RimEast", (lx / 2.0 - rim_t / 2.0, 0.0, rim_zc), (rim_t, ly - 2.0 * rim_t, PALLET_RIM_H), rim_1x1_mat, collide=collide)
    edge = lx / 2.0 - 0.065
    for ix, bx in enumerate((-edge, 0.0, edge)):
        _create_box(stage, f"{prim_path}/BottomSkid_{ix}", (bx, 0.0, 0.007), (0.095, ly, 0.014), frame_1x1_mat, collide=False)
        for iy, by in enumerate((-edge, 0.0, edge)):
            _create_box(stage, f"{prim_path}/Block_{ix}_{iy}", (bx, by, blk_h / 2.0 + 0.007), (0.095, 0.095, blk_h - 0.007), frame_1x1_mat, collide=False)
    if use_storage_asset:
        # 재포장 저장고: 반입 라인이 만드는 것과 같은 플랜지 볼트 체결형 오버팩 (FLANGE_OVERPACK_*)
        _add_flange_overpack_look(stage, f"{prim_path}/Overpack", (0.0, 0.0, hz), 0.0, lid_sealed)
    else:
        body_mat = _make_preview_material(stage, "/World/Facility/Looks/Overpack320L", (0.16, 0.38, 0.27), 0.06, 0.86)
        hazard_mat = _make_preview_material(stage, "/World/Facility/Looks/OverpackHazardBand", (0.86, 0.60, 0.10), 0.02, 0.86)
        lid_mat = _make_preview_material(stage, "/World/Facility/Looks/OverpackLid", (0.24, 0.27, 0.30), 0.08, 0.86)
        _create_cylinder(
            stage,
            f"{prim_path}/OverpackBody",
            (0.0, 0.0, hz + OVERPACK_320L_HEIGHT / 2.0),
            OVERPACK_320L_RADIUS,
            OVERPACK_320L_HEIGHT,
            body_mat,
            collide=False,
        )
        _create_cylinder(
            stage,
            f"{prim_path}/HazardBand",
            (0.0, 0.0, hz + OVERPACK_320L_HEIGHT * 0.62),
            OVERPACK_320L_RADIUS + 0.006,
            0.15,
            hazard_mat,
            collide=False,
        )
        if lid_sealed:
            _create_cylinder(
                stage,
                f"{prim_path}/SealedLid",
                (0.0, 0.0, hz + OVERPACK_320L_HEIGHT + OVERPACK_LID_HEIGHT / 2.0),
                OVERPACK_320L_RADIUS + 0.015,
                OVERPACK_LID_HEIGHT,
                lid_mat,
                collide=False,
            )
    return root


def spawn_lid_magazine(
    stage,
    prim_path: str,
    xy: Tuple[float, float],
    count: int = 6,
):
    """Build the 320L Shielded Lid Magazine (5kg stacked lids) inside the Overpack Hot Cell."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(xy[0], xy[1], 0.0))

    rack_mat = _make_preview_material(stage, "/World/Facility/Looks/LidRack", (0.85, 0.62, 0.12), 0.35, 0.45)
    lid_mat = _make_preview_material(stage, "/World/Facility/Looks/OverpackLid", (0.22, 0.25, 0.28), 0.60, 0.35)

    # Pedestal + 4 vertical alignment guide posts
    _create_box(stage, f"{prim_path}/Base", (0.0, 0.0, 0.22), (0.95, 0.95, 0.44), rack_mat, collide=True)
    for idx, (px, py) in enumerate(((-0.42, -0.42), (0.42, -0.42), (-0.42, 0.42), (0.42, 0.42))):
        _create_box(stage, f"{prim_path}/Post_{idx}", (px, py, 0.85), (0.06, 0.06, 0.90), rack_mat)

    for i in range(max(0, int(count))):
        z = 0.44 + (i + 0.5) * (OVERPACK_LID_HEIGHT + 0.012)
        _create_cylinder(
            stage,
            f"{prim_path}/Lid_{i}",
            (0.0, 0.0, z),
            OVERPACK_320L_RADIUS + 0.015,
            OVERPACK_LID_HEIGHT,
            lid_mat,
        )
    return root


def spawn_200l_drum(
    stage,
    prim_path: str,
    xyz: Tuple[float, float, float],
    category: str = "CLEAN_MID",
    asset_usd_path: Optional[str] = None,
):
    """Spawn a lightweight 200L drum (color-coded by radiation route) for live conveyor tests."""
    from pxr import Gf, UsdGeom

    colors = {
        "HIGH_DOSE": (0.85, 0.16, 0.16),
        "SURFACE_CONTAM": (0.12, 0.68, 0.92),
        "DECON_FAIL": (0.95, 0.48, 0.10),
        "CLEAN_MID": (0.86, 0.30, 0.22),
        "CLEAN_LOW": (0.22, 0.78, 0.42),
    }
    rgb = colors.get(category, (0.72, 0.76, 0.80))
    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.Xformable(root)
    translate_op = xf.AddTranslateOp()
    translate_op.Set(Gf.Vec3d(*xyz))

    body_mat = _make_preview_material(stage, "/World/Facility/Looks/DrumSteel", (0.74, 0.77, 0.81), 0.55, 0.35)
    band_mat = _make_preview_material(stage, f"/World/Facility/Looks/DrumCat_{category}", rgb, 0.20, 0.45)

    _create_cylinder(stage, f"{prim_path}/Body", (0.0, 0.0, DRUM_200L_HEIGHT / 2.0), DRUM_200L_RADIUS, DRUM_200L_HEIGHT, body_mat)
    _create_cylinder(stage, f"{prim_path}/Band", (0.0, 0.0, DRUM_200L_HEIGHT * 0.55), DRUM_200L_RADIUS + 0.008, 0.20, band_mat)
    return root, translate_op
