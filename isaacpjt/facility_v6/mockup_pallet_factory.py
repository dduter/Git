"""Mockup 2x2 4-Drum Pallet, 320L Shielded Overpack + 1x1 Pallet, and Lid Magazine Factory.

CPU import-safe (no top-level pxr imports). Designed so teammates can swap in their
final 4-drum pallet USD later by replacing a single path while keeping identical
KORAD dimensions (1.30m x 1.30m x 0.15m, 60mm retention lip, fork pockets).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# KORAD standard dimensions (aligned with config/drum_specs.yaml)
PALLET_2X2_SIZE = (1.30, 1.30, 0.15)
PALLET_RIM_H = 0.06
PALLET_2X2_SLOTS = (
    (-0.32, 0.32),
    (0.32, 0.32),
    (-0.32, -0.32),
    (0.32, -0.32),
)
PALLET_1X1_SIZE = (1.10, 1.10, 0.15)
DRUM_200L_RADIUS = 0.300
DRUM_200L_HEIGHT = 0.884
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


def _make_preview_material(stage, mat_path: str, rgb: Tuple[float, float, float], metallic: float = 0.1, roughness: float = 0.6):
    from pxr import Gf, Sdf, UsdShade

    existing = stage.GetPrimAtPath(mat_path)
    if existing and existing.IsValid():
        return UsdShade.Material(existing)
    mat = UsdShade.Material.Define(stage, mat_path)
    shader = UsdShade.Shader.Define(stage, f"{mat_path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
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


def spawn_mockup_2x2_pallet(
    stage,
    prim_path: str,
    xyz: Tuple[float, float, float],
    grade_label: str = "A",
    num_drums: int = 0,
    collide: bool = True,
):
    """Build a lightweight KORAD 2x2 4-drum mockup pallet with fork pockets & retention rim."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*xyz))

    wood_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/MockupWoodPallet", (0.58, 0.39, 0.19), 0.05, 0.78)
    rim_rgb = (0.85, 0.25, 0.18) if grade_label == "A" else (0.90, 0.72, 0.12)
    rim_mat = _make_preview_material(stage, f"/World/FacilityV6/Looks/PalletRim_{grade_label}", rim_rgb, 0.2, 0.5)
    drum_mat = _make_preview_material(stage, f"/World/FacilityV6/Looks/Drum_{grade_label}", (0.72, 0.76, 0.80), 0.55, 0.35)

    lx, ly, hz = PALLET_2X2_SIZE
    # Top deck + 3 bottom runners forming realistic fork pockets
    _create_box(stage, f"{prim_path}/TopDeck", (0.0, 0.0, hz - 0.025), (lx, ly, 0.05), wood_mat, collide=collide)
    for idx, ry in enumerate((-0.52, 0.0, 0.52)):
        _create_box(stage, f"{prim_path}/Runner_{idx}", (0.0, ry, 0.05), (lx, 0.14, 0.10), wood_mat, collide=False)

    # 4-sided 60mm retention lip
    lip_z = hz + PALLET_RIM_H / 2.0
    _create_box(stage, f"{prim_path}/RimN", (0.0, ly / 2 - 0.02, lip_z), (lx, 0.04, PALLET_RIM_H), rim_mat)
    _create_box(stage, f"{prim_path}/RimS", (0.0, -ly / 2 + 0.02, lip_z), (lx, 0.04, PALLET_RIM_H), rim_mat)
    _create_box(stage, f"{prim_path}/RimE", (lx / 2 - 0.02, 0.0, lip_z), (0.04, ly, PALLET_RIM_H), rim_mat)
    _create_box(stage, f"{prim_path}/RimW", (-lx / 2 + 0.02, 0.0, lip_z), (0.04, ly, PALLET_RIM_H), rim_mat)

    for i in range(min(4, max(0, int(num_drums)))):
        dx, dy = PALLET_2X2_SLOTS[i]
        _create_cylinder(
            stage,
            f"{prim_path}/Drum_{i}",
            (dx, dy, hz + DRUM_200L_HEIGHT / 2.0),
            DRUM_200L_RADIUS,
            DRUM_200L_HEIGHT,
            drum_mat,
            collide=False,
        )
        # Grade color band around drum middle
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
    collide: bool = True,
):
    """Build a South-supplied 320L shielded overpack pre-mounted on a 1x1 quarantine pallet."""
    from pxr import Gf, UsdGeom

    root = UsdGeom.Xform.Define(stage, prim_path)
    UsdGeom.Xformable(root).AddTranslateOp().Set(Gf.Vec3d(*xyz))

    pallet_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/QuarantinePallet", (0.28, 0.30, 0.32), 0.35, 0.55)
    body_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/Overpack320L", (0.14, 0.42, 0.28), 0.45, 0.40)
    hazard_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/OverpackHazardBand", (0.95, 0.65, 0.10), 0.20, 0.45)
    lid_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/OverpackLid", (0.22, 0.25, 0.28), 0.60, 0.35)

    lx, ly, hz = PALLET_1X1_SIZE
    _create_box(stage, f"{prim_path}/PalletDeck", (0.0, 0.0, hz / 2.0), (lx, ly, hz), pallet_mat, collide=collide)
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

    rack_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/LidRack", (0.85, 0.62, 0.12), 0.35, 0.45)
    lid_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/OverpackLid", (0.22, 0.25, 0.28), 0.60, 0.35)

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

    body_mat = _make_preview_material(stage, "/World/FacilityV6/Looks/DrumSteel", (0.74, 0.77, 0.81), 0.55, 0.35)
    band_mat = _make_preview_material(stage, f"/World/FacilityV6/Looks/DrumCat_{category}", rgb, 0.20, 0.45)

    _create_cylinder(stage, f"{prim_path}/Body", (0.0, 0.0, DRUM_200L_HEIGHT / 2.0), DRUM_200L_RADIUS, DRUM_200L_HEIGHT, body_mat)
    _create_cylinder(stage, f"{prim_path}/Band", (0.0, 0.0, DRUM_200L_HEIGHT * 0.55), DRUM_200L_RADIUS + 0.008, 0.20, band_mat)
    return root, translate_op
