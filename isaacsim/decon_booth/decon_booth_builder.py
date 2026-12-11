"""Reusable Isaac Sim 5.1 Enclosed Glass Decon Booth USD Builder (Import-Safe on CPU).

Designed for clean integration into both standalone PoC 6 and Team Member 1's main_world.usd:
- Zero top-level Isaac Sim / pxr imports so CPU pytest and external modules can import safely.
- Builds every booth prim in LOCAL coordinates under a single root Xform
  (default: /World/Facility/DeconGlassBooth) so placing the entire cell at
  facility_zones.yaml's turntable_center_xyz ([-5.1, -3.6, 0.0]) is a single transform.
- Render-safe by default: lightweight cone spray needs zero GPU particle solver overhead;
  optional GPU PhysX particles/fluid modes auto-fallback to cone if unavailable.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml

_ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
if str(_ISAACSIM_ROOT) not in sys.path:
    sys.path.insert(0, str(_ISAACSIM_ROOT))

from decon_booth.decon_fsm import (  # noqa: E402
    DRUM_HEIGHT_M,
    DRUM_RADIUS_M,
    KORAD_SURFACE_LIMIT_BQ_CM2,
    DeconProcessFSM,
    DeconTelemetry,
)

DEFAULT_BOOTH_PRIM_PATH = "/World/Facility/DeconGlassBooth"
DEFAULT_UR10_LOCAL_BASE = (-1.15, 0.0, 0.42)
DEFAULT_DRUM_BASE_Z = 0.16
DEFAULT_DRAIN_Z = 0.06


def load_decon_booth_config(config_path: Optional[Path] = None) -> Dict:
    """Load cells.decon_booth geometry from isaacsim/config/facility_zones.yaml with safe defaults."""
    if config_path is None:
        config_path = _ISAACSIM_ROOT / "config" / "facility_zones.yaml"
    raw = {}
    if Path(config_path).is_file():
        with open(config_path, "r", encoding="utf-8") as fh:
            raw = yaml.safe_load(fh) or {}
    cell = raw.get("cells", {}).get("decon_booth", {})
    center = cell.get("turntable_center_xyz", [-5.1, -3.6, 0.0])
    ur10_base = cell.get("ur10_local_base_xyz", list(DEFAULT_UR10_LOCAL_BASE))
    return {
        "booth_prim_path": str(cell.get("booth_prim_path", DEFAULT_BOOTH_PRIM_PATH)),
        "booth_rect_xy": list(cell.get("booth_rect_xy", [-6.6, -5.4, -3.6, -1.8])),
        "turntable_center_xyz": (float(center[0]), float(center[1]), float(center[2])),
        "yaw_deg": float(cell.get("yaw_deg", 0.0)),
        "ur10_local_base_xyz": (float(ur10_base[0]), float(ur10_base[1]), float(ur10_base[2])),
        "north_intake_xy": tuple(cell.get("north_intake_xy", [-5.1, -2.05])),
        "east_exit_dock_xy": tuple(cell.get("east_exit_dock_xy", [-3.55, -3.6])),
        "overpack_handoff_xy": tuple(cell.get("overpack_handoff_xy", [-3.0, -3.6])),
        "default_spray_mode": str(cell.get("default_spray_mode", "cone")),
        "robot_type": str(cell.get("robot_type", "ur10")),
    }


def local_point_to_world(
    origin_xyz: Tuple[float, float, float],
    yaw_deg: float,
    local_xyz: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Transform a booth-local 3D point into facility world coordinates."""
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    lx, ly, lz = local_xyz
    wx = origin_xyz[0] + c * lx - s * ly
    wy = origin_xyz[1] + s * lx + c * ly
    wz = origin_xyz[2] + lz
    return (wx, wy, wz)


def local_dir_to_world(
    yaw_deg: float,
    local_dir: Tuple[float, float, float],
) -> Tuple[float, float, float]:
    """Rotate a booth-local 3D direction vector into facility world coordinates."""
    rad = math.radians(yaw_deg)
    c, s = math.cos(rad), math.sin(rad)
    dx, dy, dz = local_dir
    return (c * dx - s * dy, s * dx + c * dy, dz)


def solve_ur10_planar_6dof_ik(
    base_xyz: Tuple[float, float, float],
    target_pos: Tuple[float, float, float],
    target_dir: Tuple[float, float, float],
) -> np.ndarray:
    """Fast, singularity-safe analytical 6-DOF IK for UR10 facing +X toward the drum."""
    d1 = 0.1273
    a2 = 0.6120
    a3 = 0.5723
    tool_offset = 0.16

    bx, by, bz = base_xyz
    tx, ty, tz = target_pos
    dx, dy, dz = target_dir
    dnorm = max(1e-6, math.hypot(dx, dy, dz))
    dx, dy, dz = dx / dnorm, dy / dnorm, dz / dnorm

    wx = tx - dx * tool_offset
    wy = ty - dy * tool_offset
    wz = tz - dz * tool_offset

    rx = wx - bx
    ry = wy - by
    q0 = math.atan2(ry, rx)

    r = max(0.08, math.hypot(rx, ry))
    z = wz - (bz + d1)
    dist = math.hypot(r, z)
    max_reach = (a2 + a3) * 0.97
    if dist > max_reach:
        scale = max_reach / dist
        r *= scale
        z *= scale

    cos_q2 = max(-0.98, min(0.98, (r * r + z * z - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)))
    q2 = math.acos(cos_q2)
    k1 = a2 + a3 * math.cos(q2)
    k2 = a3 * math.sin(q2)
    alpha = math.atan2(z, r) + math.atan2(k2, k1)
    q1 = -alpha
    pitch_des = math.atan2(dz, max(1e-4, math.hypot(dx, dy)))
    q3 = -pitch_des - (q1 + q2)
    q4 = -math.pi / 2.0
    q5 = 0.0
    return np.array([q0, q1, q2, q3, q4, q5], dtype=np.float32)


def _create_material(stage, path: str, rgb: Tuple[float, float, float], roughness: float = 0.5, opacity: float = 1.0):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, f"{path}/Shader")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    shader.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(float(opacity))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat, shader


def _set_prim_pose(stage, prim_path: str, xyz: Tuple[float, float, float], yaw_deg: float = 0.0) -> None:
    """Safe Xform setter that works even on referenced USDs with matrix ops."""
    from pxr import Gf, UsdGeom

    prim = stage.GetPrimAtPath(prim_path)
    xform = UsdGeom.Xformable(prim)
    xform.ClearXformOpOrder()
    xform.AddTranslateOp().Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
    if abs(yaw_deg) > 1e-6:
        xform.AddRotateZOp().Set(float(yaw_deg))


def _find_physics_scene_path(stage):
    from pxr import Sdf, UsdPhysics

    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            return prim.GetPath()
    return Sdf.Path("/physicsScene")


def _bind_material(prim, mat) -> None:
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI(prim).Bind(mat)


def _add_box(stage, path: str, pos, size_xyz, mat=None, collider: bool = False):
    from pxr import Gf, UsdGeom, UsdPhysics

    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(cube.GetPrim())
    xf.SetTranslate(Gf.Vec3d(*pos))
    xf.SetScale(Gf.Vec3f(*size_xyz))
    if mat is not None:
        _bind_material(cube.GetPrim(), mat)
    if collider:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _add_cylinder(stage, path: str, pos, radius: float, height: float, mat=None, collider: bool = False):
    from pxr import Gf, UsdGeom, UsdPhysics

    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(float(radius))
    cyl.CreateHeightAttr(float(height))
    cyl.CreateAxisAttr("Z")
    xf = UsdGeom.XformCommonAPI(cyl.GetPrim())
    xf.SetTranslate(Gf.Vec3d(*pos))
    if mat is not None:
        _bind_material(cyl.GetPrim(), mat)
    if collider:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
    return cyl


class PhysXSprayPool:
    """Fixed-pool GPU PhysX Particle / Fluid Jet recycled from drain back to moving UR10 nozzle tip."""

    def __init__(
        self,
        stage,
        root_path: str,
        mode: str,
        count: int,
        drain_z: float,
        origin_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    ):
        self.stage = stage
        self.root_path = root_path
        self.mode = mode
        self.count = int(max(200, min(3000, count)))
        self.drain_z = float(drain_z)
        self.origin_xyz = origin_xyz
        self.enabled = False
        self._emit_cursor = 0
        self._instancer = None
        self._particle_mat_shader = None
        self._rng = np.random.default_rng(123)
        self._setup()

    def _setup(self) -> None:
        from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

        try:
            from omni.physx.scripts import particleUtils
        except Exception as exc:
            print(f"[WARN] omni.physx.scripts.particleUtils unavailable ({exc}); falling back to cone mode.")
            return

        ps_path = Sdf.Path(f"{self.root_path}/ParticleSystem")
        pmat_path = Sdf.Path(f"{self.root_path}/PBDMaterial")
        pset_path = Sdf.Path(f"{self.root_path}/SprayParticles")
        phys_scene_path = _find_physics_scene_path(self.stage)

        p_off = 0.022 if self.mode == "fluid" else 0.020
        r_off = p_off * 0.99
        f_off = 0.6 * p_off

        try:
            particleUtils.add_physx_particle_system(
                stage=self.stage,
                particle_system_path=ps_path,
                contact_offset=p_off,
                rest_offset=r_off,
                particle_contact_offset=p_off,
                solid_rest_offset=r_off,
                fluid_rest_offset=f_off,
                solver_position_iterations=4 if self.mode == "fluid" else 2,
                simulation_owner=phys_scene_path,
            )
            particleUtils.add_pbd_particle_material(
                self.stage,
                pmat_path,
                friction=0.05,
                damping=0.02,
                viscosity=0.008 if self.mode == "fluid" else 0.0,
                cohesion=0.012 if self.mode == "fluid" else 0.0,
                surface_tension=0.005 if self.mode == "fluid" else 0.0,
            )
            _bind_material(
                self.stage.GetPrimAtPath(ps_path),
                UsdShade.Material(self.stage.GetPrimAtPath(pmat_path)),
            )

            ox, oy, oz = self.origin_xyz
            park_pos = [Gf.Vec3f(ox, oy, oz - 2.0 - 0.01 * (i % 50)) for i in range(self.count)]
            zero_vel = [Gf.Vec3f(0.0, 0.0, 0.0) for _ in range(self.count)]
            particleUtils.add_physx_particleset_pointinstancer(
                stage=self.stage,
                path=pset_path,
                positions=Vt.Vec3fArray(park_pos),
                velocities=Vt.Vec3fArray(zero_vel),
                particle_system_path=ps_path,
                self_collision=(self.mode == "fluid"),
                fluid=(self.mode == "fluid"),
                particle_group=0,
                particle_mass=0.004,
                density=1000.0,
            )
        except Exception as exc:
            print(f"[WARN] PhysX GPU particle setup failed ({exc}); falling back to cone mode.")
            return

        proto_prim = self.stage.GetPrimAtPath(f"{pset_path}/particlePrototype0")
        if proto_prim and proto_prim.IsValid():
            UsdGeom.Sphere(proto_prim).CreateRadiusAttr(0.012 if self.mode == "particles" else 0.014)
            mat, shader = _create_material(
                self.stage, f"{self.root_path}/DropletMat", (0.55, 0.85, 1.0), roughness=0.15, opacity=0.72
            )
            _bind_material(proto_prim, mat)
            self._particle_mat_shader = shader

        if self.mode == "fluid":
            try:
                particleUtils.add_physx_particle_isosurface(
                    self.stage,
                    ps_path,
                    enabled=True,
                    max_vertices=65536,
                    max_triangles=131072,
                    grid_spacing=p_off * 1.15,
                    surface_distance=p_off * 1.1,
                )
                wmat, wsh = _create_material(
                    self.stage, f"{self.root_path}/WaterSurfaceMat", (0.45, 0.82, 0.98), roughness=0.08, opacity=0.68
                )
                _bind_material(self.stage.GetPrimAtPath(ps_path), wmat)
                self._particle_mat_shader = wsh
            except Exception as exc:
                print(f"[WARN] Isosurface API fallback ({exc}); continuing with GPU particle droplets.")

        self._instancer = UsdGeom.PointInstancer(self.stage.GetPrimAtPath(pset_path))
        self.enabled = True
        print(f"[DECON GPU FLUID] Initialized PhysX GPU mode='{self.mode}' (pool={self.count})")

    def set_color(self, rgb: Tuple[float, float, float]) -> None:
        if self._particle_mat_shader is not None:
            from pxr import Gf

            self._particle_mat_shader.GetInput("diffuseColor").Set(Gf.Vec3f(*rgb))

    def step_emit_and_recycle(
        self,
        nozzle_pos: np.ndarray,
        nozzle_dir: np.ndarray,
        spraying: bool,
        emit_per_step: int = 24,
        speed: float = 3.2,
    ) -> None:
        if not self.enabled or self._instancer is None:
            return
        from pxr import Vt

        pos_attr = self._instancer.GetPositionsAttr()
        vel_attr = self._instancer.GetVelocitiesAttr()
        pos_arr, vel_arr = pos_attr.Get(), vel_attr.Get()
        if pos_arr is None or vel_arr is None or len(pos_arr) == 0:
            return

        pos_np = np.array(pos_arr, dtype=np.float32)
        vel_np = np.array(vel_arr, dtype=np.float32)
        ox, oy, oz = self.origin_xyz
        world_drain_z = oz + self.drain_z

        fallen = pos_np[:, 2] < (world_drain_z - 0.05)
        if np.any(fallen):
            pos_np[fallen, 0] = ox
            pos_np[fallen, 1] = oy
            pos_np[fallen, 2] = oz - 2.2
            vel_np[fallen] = 0.0

        if spraying:
            n_emit = min(emit_per_step, self.count)
            idx = (np.arange(n_emit) + self._emit_cursor) % self.count
            self._emit_cursor = (self._emit_cursor + n_emit) % self.count
            jitter = self._rng.normal(0.0, 0.012, size=(n_emit, 3)).astype(np.float32)
            spread = self._rng.normal(0.0, 0.22, size=(n_emit, 3)).astype(np.float32)
            ndir = nozzle_dir.astype(np.float32)
            ndir /= max(1e-6, float(np.linalg.norm(ndir)))
            pos_np[idx] = nozzle_pos.astype(np.float32) + jitter
            vel_np[idx] = (ndir * speed) + spread
        else:
            above = pos_np[:, 2] > (oz - 1.0)
            if np.any(above) and not np.any(pos_np[:, 2] > world_drain_z + 0.05):
                pos_np[above, 2] = oz - 2.2
                vel_np[above] = 0.0

        pos_attr.Set(Vt.Vec3fArray.FromNumpy(pos_np))
        vel_attr.Set(Vt.Vec3fArray.FromNumpy(vel_np))


@dataclass
class DeconBoothHandles:
    root_path: str
    origin_xyz: Tuple[float, float, float]
    yaw_deg: float
    ur10_local_base: Tuple[float, float, float]
    drum_base_z: float
    drain_z: float
    spray_mode: str
    north_shutter_xf: object
    east_shutter_xf: object
    effluent_xf: object
    drum_root_xf: object
    nozzle_api: object
    cone_img: object
    sh_cone: object
    sh_lamp1: object
    sh_lamp2: object
    ur10_art: Optional[object] = None
    spray_pool: Optional[PhysXSprayPool] = None
    patch_apis: List = field(default_factory=list)
    patch_img: List = field(default_factory=list)
    patch_shaders: List = field(default_factory=list)


def build_decon_booth(
    stage,
    root_path: str = DEFAULT_BOOTH_PRIM_PATH,
    origin_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    yaw_deg: float = 0.0,
    robot_mode: str = "ur10",
    spray_mode: str = "cone",
    particle_count: int = 1200,
    world=None,
    fsm: Optional[DeconProcessFSM] = None,
    enable_spray_pool: bool = True,
) -> DeconBoothHandles:
    """Build the full enclosed glass Decon Booth under `root_path` in local coordinates."""
    from pxr import Gf, UsdGeom

    root_xform = UsdGeom.Xform.Define(stage, root_path)
    _set_prim_pose(stage, root_path, origin_xyz, yaw_deg)
    _ = root_xform

    mat_root = f"{root_path}/Mats"
    m_glass, _ = _create_material(stage, f"{mat_root}/Glass", (0.72, 0.85, 0.92), roughness=0.08, opacity=0.22)
    m_shutter, _ = _create_material(stage, f"{mat_root}/Shutter", (0.35, 0.52, 0.66), roughness=0.2, opacity=0.48)
    m_frame, _ = _create_material(stage, f"{mat_root}/Frame", (0.28, 0.30, 0.34), roughness=0.35)
    m_drain, _ = _create_material(stage, f"{mat_root}/Drain", (0.14, 0.16, 0.19), roughness=0.4)
    m_turn, _ = _create_material(stage, f"{mat_root}/Turntable", (0.30, 0.34, 0.40), roughness=0.45)
    m_drum, _ = _create_material(stage, f"{mat_root}/DrumSteel", (0.18, 0.25, 0.34), roughness=0.35)
    m_tank1, _ = _create_material(stage, f"{mat_root}/Tank1Chem", (0.20, 0.48, 0.72), roughness=0.35)
    m_tank2, _ = _create_material(stage, f"{mat_root}/Tank2Rinse", (0.18, 0.62, 0.68), roughness=0.35)
    m_pipe, _ = _create_material(stage, f"{mat_root}/Pipe", (0.45, 0.48, 0.52), roughness=0.3)
    m_nozzle, _ = _create_material(stage, f"{mat_root}/Nozzle", (0.75, 0.52, 0.12), roughness=0.25)
    m_effluent, _ = _create_material(stage, f"{mat_root}/Effluent", (0.25, 0.58, 0.72), roughness=0.1, opacity=0.65)
    m_lamp1, sh_lamp1 = _create_material(stage, f"{mat_root}/Lamp1", (0.2, 0.2, 0.2), roughness=0.2)
    m_lamp2, sh_lamp2 = _create_material(stage, f"{mat_root}/Lamp2", (0.2, 0.2, 0.2), roughness=0.2)
    m_cone, sh_cone = _create_material(stage, f"{mat_root}/SprayCone", (0.70, 0.90, 1.0), roughness=0.1, opacity=0.38)

    # 1. Enclosed Glass Booth Walls + Sliding Airlock Shutters (North & East)
    _add_box(stage, f"{root_path}/WestGlass", (-1.65, 0.0, 1.15), (0.04, 2.3, 2.3), m_glass)
    _add_box(stage, f"{root_path}/SouthGlass", (-0.30, -1.15, 1.15), (2.7, 0.04, 2.3), m_glass)
    north_shutter = _add_box(stage, f"{root_path}/NorthShutter", (0.0, 1.15, 0.80), (1.1, 0.05, 1.6), m_shutter)
    east_shutter = _add_box(stage, f"{root_path}/EastShutter", (1.05, 0.0, 0.80), (0.05, 1.1, 1.6), m_shutter)
    north_shutter_xf = UsdGeom.XformCommonAPI(north_shutter.GetPrim())
    east_shutter_xf = UsdGeom.XformCommonAPI(east_shutter.GetPrim())

    # North intake conveyor & East exit dock
    _add_box(stage, f"{root_path}/NorthConv", (0.0, 1.55, 0.08), (0.85, 0.9, 0.16), m_frame, collider=True)
    _add_box(stage, f"{root_path}/EastExitDock", (1.55, 0.0, 0.08), (1.1, 0.85, 0.16), m_frame, collider=True)

    # 2. Drain Sump Basin + Rising Effluent Plane
    drain_z = DEFAULT_DRAIN_Z
    _add_box(stage, f"{root_path}/DrainFloor", (0.0, 0.0, 0.02), (1.5, 1.5, 0.04), m_drain, collider=True)
    effluent_cube = _add_box(stage, f"{root_path}/DrainEffluent", (0.0, 0.0, 0.045), (1.42, 1.42, 0.01), m_effluent)
    effluent_xf = UsdGeom.XformCommonAPI(effluent_cube.GetPrim())

    # 3. Powered Roller Turntable + Moving Drum Root
    drum_base_z = DEFAULT_DRUM_BASE_Z
    _add_cylinder(stage, f"{root_path}/TurntablePlatter", (0.0, 0.0, 0.11), 0.44, 0.10, m_turn, collider=True)

    drum_root = UsdGeom.Xform.Define(stage, f"{root_path}/DrumRoot")
    drum_root_xf = UsdGeom.XformCommonAPI(drum_root.GetPrim())
    _add_cylinder(
        stage,
        f"{root_path}/DrumRoot/Drum200L",
        (0.0, 0.0, drum_base_z + DRUM_HEIGHT_M * 0.5),
        DRUM_RADIUS_M,
        DRUM_HEIGHT_M,
        m_drum,
        collider=True,
    )

    # 4. External Tank 1 (Chem) & Tank 2 (Rinse) + Y-Valve OUTSIDE West Glass Wall
    _add_cylinder(stage, f"{root_path}/Tank1_Chem", (-2.25, 0.45, 0.65), 0.30, 1.30, m_tank1)
    _add_cylinder(stage, f"{root_path}/Tank2_Rinse", (-2.25, -0.45, 0.65), 0.30, 1.30, m_tank2)
    _add_box(stage, f"{root_path}/YValve", (-1.85, 0.0, 0.48), (0.20, 0.36, 0.16), m_nozzle)
    _add_box(stage, f"{root_path}/FeedPipe", (-1.50, 0.0, 0.48), (0.65, 0.07, 0.07), m_pipe)
    _add_cylinder(stage, f"{root_path}/Tank1Lamp", (-2.25, 0.45, 1.38), 0.08, 0.12, m_lamp1)
    _add_cylinder(stage, f"{root_path}/Tank2Lamp", (-2.25, -0.45, 1.38), 0.08, 0.12, m_lamp2)

    # 5. UR10 6-DOF Spray Arm on Pedestal
    ur10_local_base = DEFAULT_UR10_LOCAL_BASE
    _add_cylinder(
        stage, f"{root_path}/UR10Pedestal", (ur10_local_base[0], ur10_local_base[1], 0.21), 0.14, 0.42, m_pipe
    )

    ur10_art = None
    if robot_mode == "ur10":
        try:
            from isaacsim.core.utils.stage import add_reference_to_stage
            from isaacsim.storage.native import get_assets_root_path

            assets_root = get_assets_root_path()
            if assets_root:
                ur10_usd = f"{assets_root}/Isaac/Robots/UniversalRobots/ur10/ur10.usd"
                ur10_path = f"{root_path}/UR10"
                add_reference_to_stage(ur10_usd, ur10_path)
                _set_prim_pose(stage, ur10_path, ur10_local_base, 0.0)
                if world is not None:
                    from isaacsim.core.prims import SingleArticulation

                    ur10_art = world.scene.add(SingleArticulation(prim_path=ur10_path, name="ur10_decon"))
                print(f"[UR10] Loaded official Isaac Sim UR10 at {ur10_path}")
        except Exception as exc:
            print(f"[WARN] Official UR10 USD load failed ({exc}); running nozzle TCP assembly only.")
            ur10_art = None

    # Multi-function toolhead (spray nozzle + air-knife + probe)
    nozzle_root = UsdGeom.Xform.Define(stage, f"{root_path}/NozzleTCP")
    nozzle_api = UsdGeom.XformCommonAPI(nozzle_root.GetPrim())
    _add_box(stage, f"{root_path}/NozzleTCP/GunBody", (-0.08, 0.0, 0.0), (0.16, 0.06, 0.06), m_nozzle)

    cone = UsdGeom.Cone.Define(stage, f"{root_path}/NozzleTCP/SprayCone")
    cone.CreateRadiusAttr(0.15)
    cone.CreateHeightAttr(0.32)
    cone.CreateAxisAttr("X")
    cone_api = UsdGeom.XformCommonAPI(cone.GetPrim())
    cone_api.SetTranslate(Gf.Vec3d(0.16, 0.0, 0.0))
    cone_api.SetRotate(Gf.Vec3f(0.0, 180.0, 0.0))
    _bind_material(cone.GetPrim(), m_cone)
    cone_img = UsdGeom.Imageable(cone.GetPrim())
    cone_img.MakeInvisible()

    # 6. 36 Contamination Patches (32 Side + 4 Top Lid)
    ref_fsm = fsm if fsm is not None else DeconProcessFSM(drum_center_xy=(0.0, 0.0), drum_base_z=drum_base_z)
    patch_apis: List = []
    patch_img: List = []
    patch_shaders: List = []
    for cell in ref_fsm.grid.cells:
        ang = cell.local_theta_rad
        is_stubborn = cell.floor_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2
        p_rgb = (0.82, 0.18, 0.10) if is_stubborn else (0.78, 0.52, 0.10)
        p_mat, p_sh = _create_material(
            stage, f"{mat_root}/Patch_{cell.index:02d}", p_rgb, roughness=0.85, opacity=0.92
        )
        box = UsdGeom.Cube.Define(stage, f"{root_path}/DrumRoot/Patch_{cell.index:02d}")
        box.CreateSizeAttr(1.0)
        b_api = UsdGeom.XformCommonAPI(box.GetPrim())
        if cell.is_top_lid:
            r_lid = DRUM_RADIUS_M * 0.52
            b_api.SetTranslate(
                Gf.Vec3d(r_lid * math.cos(ang), r_lid * math.sin(ang), drum_base_z + DRUM_HEIGHT_M + 0.01)
            )
            b_api.SetScale(Gf.Vec3f(0.16, 0.16, 0.014))
        else:
            b_api.SetTranslate(
                Gf.Vec3d(
                    (DRUM_RADIUS_M + 0.008) * math.cos(ang),
                    (DRUM_RADIUS_M + 0.008) * math.sin(ang),
                    drum_base_z + cell.local_z_m,
                )
            )
            b_api.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(ang)))
            b_api.SetScale(Gf.Vec3f(0.014, 0.18, 0.16))
        _bind_material(box.GetPrim(), p_mat)
        patch_apis.append(b_api)
        patch_img.append(UsdGeom.Imageable(box.GetPrim()))
        patch_shaders.append(p_sh)

    # 7. Optional GPU PhysX Spray Pool (world-positioned to match booth origin)
    spray_pool: Optional[PhysXSprayPool] = None
    if enable_spray_pool and spray_mode in ("fluid", "particles"):
        spray_pool = PhysXSprayPool(
            stage,
            f"{root_path}/PhysXSpray",
            spray_mode,
            particle_count,
            drain_z,
            origin_xyz=origin_xyz,
        )

    return DeconBoothHandles(
        root_path=root_path,
        origin_xyz=origin_xyz,
        yaw_deg=yaw_deg,
        ur10_local_base=ur10_local_base,
        drum_base_z=drum_base_z,
        drain_z=drain_z,
        spray_mode=spray_mode,
        north_shutter_xf=north_shutter_xf,
        east_shutter_xf=east_shutter_xf,
        effluent_xf=effluent_xf,
        drum_root_xf=drum_root_xf,
        nozzle_api=nozzle_api,
        cone_img=cone_img,
        sh_cone=sh_cone,
        sh_lamp1=sh_lamp1,
        sh_lamp2=sh_lamp2,
        ur10_art=ur10_art,
        spray_pool=spray_pool,
        patch_apis=patch_apis,
        patch_img=patch_img,
        patch_shaders=patch_shaders,
    )


def update_decon_booth_visuals(
    handles: DeconBoothHandles,
    tel: DeconTelemetry,
    fsm: DeconProcessFSM,
    des_pos: Tuple[float, float, float],
    des_dir: Tuple[float, float, float],
) -> None:
    """Apply one simulation step of FSM telemetry & IK pose to the USD booth handles."""
    from pxr import Gf

    pitch_deg = -math.degrees(math.atan2(des_dir[2], max(1e-4, math.hypot(des_dir[0], des_dir[1]))))
    handles.nozzle_api.SetTranslate(Gf.Vec3d(*des_pos))
    handles.nozzle_api.SetRotate(Gf.Vec3f(0.0, pitch_deg, 0.0))

    if handles.ur10_art is not None:
        from isaacsim.core.utils.types import ArticulationAction

        q_target = solve_ur10_planar_6dof_ik(handles.ur10_local_base, des_pos, des_dir)
        handles.ur10_art.apply_action(ArticulationAction(joint_positions=q_target))

    # Drum position & turntable rotation (local to booth root)
    handles.drum_root_xf.SetTranslate(Gf.Vec3d(tel.drum_world_xy[0], tel.drum_world_xy[1], 0.0))
    handles.drum_root_xf.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(tel.turntable_yaw_rad)))

    # Sliding glass airlock shutters
    handles.north_shutter_xf.SetTranslate(Gf.Vec3d(0.0, 1.15, 2.15 if tel.north_shutter_open else 0.80))
    handles.east_shutter_xf.SetTranslate(Gf.Vec3d(1.05, 0.0, 2.15 if tel.east_shutter_open else 0.80))

    # Tank lamps & effluent basin level
    handles.sh_lamp1.GetInput("diffuseColor").Set(
        Gf.Vec3f(0.15, 0.85, 1.0) if tel.tank1_chem_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
    )
    handles.sh_lamp2.GetInput("diffuseColor").Set(
        Gf.Vec3f(0.20, 1.0, 0.55) if tel.tank2_rinse_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
    )
    eff_h = min(0.09, 0.008 + tel.drain_effluent_l * 0.022)
    handles.effluent_xf.SetScale(Gf.Vec3f(1.42, 1.42, eff_h))
    handles.effluent_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.04 + eff_h * 0.5))

    # Spray visuals (render-safe cone fallback if GPU spray pool disabled)
    spraying = tel.tank1_chem_valve_open or tel.tank2_rinse_valve_open
    spray_rgb = (0.82, 0.92, 1.0) if tel.tank1_chem_valve_open else (0.35, 0.82, 1.0)
    use_cone_only = handles.spray_mode == "cone" or handles.spray_pool is None or not handles.spray_pool.enabled
    if use_cone_only:
        if spraying or tel.air_knife_active or tel.probe_scan_active:
            handles.cone_img.MakeVisible()
            col = (
                (0.95, 0.92, 0.70)
                if tel.air_knife_active
                else ((0.2, 0.95, 0.4) if tel.probe_scan_active else spray_rgb)
            )
            handles.sh_cone.GetInput("diffuseColor").Set(Gf.Vec3f(*col))
        else:
            handles.cone_img.MakeInvisible()
    else:
        if tel.air_knife_active or tel.probe_scan_active:
            handles.cone_img.MakeVisible()
        else:
            handles.cone_img.MakeInvisible()
        handles.spray_pool.set_color(spray_rgb)
        world_pos = local_point_to_world(handles.origin_xyz, handles.yaw_deg, des_pos)
        world_dir = local_dir_to_world(handles.yaw_deg, des_dir)
        handles.spray_pool.step_emit_and_recycle(
            np.array(world_pos, dtype=np.float32),
            np.array(world_dir, dtype=np.float32),
            spraying=spraying,
            emit_per_step=20 if handles.spray_mode == "particles" else 28,
        )

    # 36 contamination patches (re-appear cleanly when a new drum cycle starts)
    for cell in fsm.grid.cells:
        is_stubborn = cell.floor_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2
        p_rgb = (0.82, 0.18, 0.10) if is_stubborn else (0.78, 0.52, 0.10)
        handles.patch_shaders[cell.index].GetInput("diffuseColor").Set(Gf.Vec3f(*p_rgb))
        if cell.is_clean or tel.stage == "IDLE":
            handles.patch_img[cell.index].MakeInvisible()
        else:
            handles.patch_img[cell.index].MakeVisible()
            rem = max(0.25, 1.0 - 0.72 * cell.removal_ratio)
            if cell.is_top_lid:
                handles.patch_apis[cell.index].SetScale(Gf.Vec3f(0.16 * rem, 0.16 * rem, 0.014))
            else:
                handles.patch_apis[cell.index].SetScale(Gf.Vec3f(0.014, 0.18 * rem, 0.16 * rem))
