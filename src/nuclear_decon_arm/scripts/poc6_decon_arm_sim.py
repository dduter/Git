#!/usr/bin/env python3
"""PoC 6 — Enclosed Pass-Through Glass Decon Booth with UR10 6-DOF Spray Arm in Isaac Sim 5.1.

Features:
- Official Isaac Sim 5.1 built-in UR10 (1.30m reach, 10kg payload) driven by real 6-DOF IK
  for side 4-band raster spray, 45-deg overhead top-lid spray, air-knife drying, probe scan, & Spot Re-Spray!
- Powered Roller Turntable: LOADING (North shutter) -> 360-deg decon rotation -> 90-deg UNLOADING (East Exit Dock)
- Airlock Glass Shutters: North & East sliding glass shutters locked during spray, never open simultaneously
- 36 visual contamination patches (32 side + 4 top-lid) vanishing live ONLY where the 3D nozzle ray cleans them
- 3 switchable spray modes: --spray-mode fluid | particles | cone
- 3 scenarios: --scenario loose (PASS) | spot (adaptive 1x Spot Re-Spray -> PASS) | fixed (FAIL -> 320L Overpack)

Usage on GPU PC:
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode fluid --hold-after-done
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode particles --scenario spot --hold-after-done
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode cone --scenario fixed --hold-after-done
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time
import traceback
from typing import List, Optional, Tuple

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_decon_arm.decon_engine import (  # noqa: E402
    DRUM_HEIGHT_M,
    DRUM_RADIUS_M,
    KORAD_SURFACE_LIMIT_BQ_CM2,
    DeconProcessFSM,
)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="PoC 6: UR10 Enclosed Glass Decon Booth (Isaac Sim 5.1)")
    p.add_argument(
        "--spray-mode",
        choices=("fluid", "particles", "cone"),
        default="fluid",
        help="fluid (PhysX GPU Fluid + Isosurface), particles (PhysX GPU droplets), or cone (ultra-lightweight)",
    )
    p.add_argument(
        "--robot",
        choices=("ur10", "gantry"),
        default="ur10",
        help="ur10 (Isaac Sim official built-in UR10 6-DOF) or gantry (lightweight fallback)",
    )
    p.add_argument(
        "--scenario",
        choices=("loose", "spot", "fixed"),
        default="loose",
        help="loose (DECON_PASS), spot (triggers 1x adaptive SPOT_RESPRAY -> PASS), or fixed (DECON_FAIL_OVERPACK)",
    )
    p.add_argument("--chem-sec", type=float, default=8.0)
    p.add_argument("--rinse-sec", type=float, default=8.0)
    p.add_argument("--dry-sec", type=float, default=2.0)
    p.add_argument("--particle-count", type=int, default=1600)
    p.add_argument("--headless", action="store_true")
    p.add_argument("--hold-after-done", action="store_true")
    return p.parse_args()


def solve_ur10_planar_6dof_ik(
    base_xyz: Tuple[float, float, float],
    target_pos: Tuple[float, float, float],
    target_dir: Tuple[float, float, float],
) -> np.ndarray:
    """Fast, singularity-safe analytical 6-DOF IK for UR10 facing +X toward the drum."""
    # UR10 standard link dimensions (meters)
    d1 = 0.1273
    a2 = 0.6120
    a3 = 0.5723
    tool_offset = 0.16

    bx, by, bz = base_xyz
    tx, ty, tz = target_pos
    dx, dy, dz = target_dir
    dnorm = max(1e-6, math.hypot(dx, dy, dz))
    dx, dy, dz = dx / dnorm, dy / dnorm, dz / dnorm

    # Wrist center backed off along -target_dir from nozzle tip
    wx = tx - dx * tool_offset
    wy = ty - dy * tool_offset
    wz = tz - dz * tool_offset

    # Base pan angle (shoulder_pan_joint)
    rx = wx - bx
    ry = wy - by
    q0 = math.atan2(ry, rx)

    # Planar reach in vertical plane (r, z)
    r = max(0.08, math.hypot(rx, ry))
    z = wz - (bz + d1)
    dist = math.hypot(r, z)
    max_reach = (a2 + a3) * 0.97
    if dist > max_reach:
        scale = max_reach / dist
        r *= scale
        z *= scale
        dist = max_reach

    # Elbow-up 2-link analytical solution
    cos_q2 = max(-0.98, min(0.98, (r * r + z * z - a2 * a2 - a3 * a3) / (2.0 * a2 * a3)))
    q2 = math.acos(cos_q2)  # positive elbow bend
    k1 = a2 + a3 * math.cos(q2)
    k2 = a3 * math.sin(q2)
    # UR10 shoulder_lift_joint=0 points horizontally (+X in base frame), negative lifts UP
    alpha = math.atan2(z, r) + math.atan2(k2, k1)
    q1 = -alpha
    # Desired pitch angle of spray nozzle relative to horizontal (+X)
    pitch_des = math.atan2(dz, max(1e-4, math.hypot(dx, dy)))
    q3 = -pitch_des - (q1 + q2)
    q4 = -math.pi / 2.0  # wrist_2 aligned toward +X spray axis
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


def _set_prim_pose(stage, prim_path: str, xyz, yaw_deg: float = 0.0) -> None:
    """Safe Xform setter matching poc4_patrol_nav2_sim.py (works even on referenced USDs with matrix ops)."""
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

    def __init__(self, stage, root_path: str, mode: str, count: int, drain_z: float):
        self.stage = stage
        self.root_path = root_path
        self.mode = mode
        self.count = int(max(200, count))
        self.drain_z = float(drain_z)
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
            _bind_material(self.stage.GetPrimAtPath(ps_path), UsdShade.Material(self.stage.GetPrimAtPath(pmat_path)))

            park_pos = [Gf.Vec3f(0.0, 0.0, -2.0 - 0.01 * (i % 50)) for i in range(self.count)]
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
        self, nozzle_pos: np.ndarray, nozzle_dir: np.ndarray, spraying: bool, emit_per_step: int = 28, speed: float = 3.2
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

        fallen = pos_np[:, 2] < (self.drain_z - 0.05)
        if np.any(fallen):
            pos_np[fallen, :2] = 0.0
            pos_np[fallen, 2] = -2.2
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
            above = pos_np[:, 2] > -1.0
            if np.any(above) and not np.any(pos_np[:, 2] > self.drain_z + 0.05):
                pos_np[above, 2] = -2.2
                vel_np[above] = 0.0

        pos_attr.Set(Vt.Vec3fArray.FromNumpy(pos_np))
        vel_attr.Set(Vt.Vec3fArray.FromNumpy(vel_np))


def main() -> int:
    args = parse_args()

    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})

    try:
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.types import ArticulationAction
        from pxr import Gf, UsdGeom, UsdLux

        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)
        if args.spray_mode in ("fluid", "particles"):
            physx_ctx = world.get_physics_context()
            physx_ctx.enable_gpu_dynamics(True)
            physx_ctx.set_broadphase_type("GPU")
        stage = omni.usd.get_context().get_stage()
        UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(900.0)
        world.scene.add_default_ground_plane()

        # Materials
        m_glass, _ = _create_material(stage, "/World/Mats/Glass", (0.72, 0.85, 0.92), roughness=0.08, opacity=0.22)
        m_shutter, _ = _create_material(stage, "/World/Mats/Shutter", (0.35, 0.52, 0.66), roughness=0.2, opacity=0.48)
        m_frame, _ = _create_material(stage, "/World/Mats/Frame", (0.28, 0.30, 0.34), roughness=0.35)
        m_drain, _ = _create_material(stage, "/World/Mats/Drain", (0.14, 0.16, 0.19), roughness=0.4)
        m_turn, _ = _create_material(stage, "/World/Mats/Turntable", (0.30, 0.34, 0.40), roughness=0.45)
        m_drum, _ = _create_material(stage, "/World/Mats/DrumSteel", (0.18, 0.25, 0.34), roughness=0.35)
        m_tank1, _ = _create_material(stage, "/World/Mats/Tank1Chem", (0.20, 0.48, 0.72), roughness=0.35)
        m_tank2, _ = _create_material(stage, "/World/Mats/Tank2Rinse", (0.18, 0.62, 0.68), roughness=0.35)
        m_pipe, _ = _create_material(stage, "/World/Mats/Pipe", (0.45, 0.48, 0.52), roughness=0.3)
        m_nozzle, _ = _create_material(stage, "/World/Mats/Nozzle", (0.75, 0.52, 0.12), roughness=0.25)
        m_effluent, _ = _create_material(stage, "/World/Mats/Effluent", (0.25, 0.58, 0.72), roughness=0.1, opacity=0.65)
        m_lamp1, sh_lamp1 = _create_material(stage, "/World/Mats/Lamp1", (0.2, 0.2, 0.2), roughness=0.2)
        m_lamp2, sh_lamp2 = _create_material(stage, "/World/Mats/Lamp2", (0.2, 0.2, 0.2), roughness=0.2)
        m_cone, sh_cone = _create_material(stage, "/World/Mats/SprayCone", (0.70, 0.90, 1.0), roughness=0.1, opacity=0.38)

        # 1. Enclosed Glass Decon Booth Frame + Sliding Airlock Glass Shutters (North & East)
        _add_box(stage, "/World/DeconCell/WestGlass", (-1.65, 0.0, 1.15), (0.04, 2.3, 2.3), m_glass)
        _add_box(stage, "/World/DeconCell/SouthGlass", (-0.30, -1.15, 1.15), (2.7, 0.04, 2.3), m_glass)
        north_shutter = _add_box(stage, "/World/DeconCell/NorthShutter", (0.0, 1.15, 0.80), (1.1, 0.05, 1.6), m_shutter)
        east_shutter = _add_box(stage, "/World/DeconCell/EastShutter", (1.05, 0.0, 0.80), (0.05, 1.1, 1.6), m_shutter)
        north_shutter_xf = UsdGeom.XformCommonAPI(north_shutter.GetPrim())
        east_shutter_xf = UsdGeom.XformCommonAPI(east_shutter.GetPrim())

        # North intake & East Exit Dock conveyors
        _add_box(stage, "/World/DeconCell/NorthConv", (0.0, 1.55, 0.08), (0.85, 0.9, 0.16), m_frame, collider=True)
        _add_box(stage, "/World/DeconCell/EastExitDock", (1.55, 0.0, 0.08), (1.1, 0.85, 0.16), m_frame, collider=True)

        # 2. Drain Sump Basin + Rising Effluent Plane
        drain_z = 0.06
        _add_box(stage, "/World/DeconCell/DrainFloor", (0.0, 0.0, 0.02), (1.5, 1.5, 0.04), m_drain, collider=True)
        effluent_cube = _add_box(stage, "/World/DeconCell/DrainEffluent", (0.0, 0.0, 0.045), (1.42, 1.42, 0.01), m_effluent)
        effluent_xf = UsdGeom.XformCommonAPI(effluent_cube.GetPrim())

        # 3. Powered Roller Turntable + Moving Drum Root + 36 Contamination Patches (32 Side + 4 Top Lid)
        drum_base_z = 0.16
        _add_cylinder(stage, "/World/DeconCell/TurntablePlatter", (0.0, 0.0, 0.11), 0.44, 0.10, m_turn, collider=True)

        drum_root = UsdGeom.Xform.Define(stage, "/World/DeconCell/DrumRoot")
        drum_root_xf = UsdGeom.XformCommonAPI(drum_root.GetPrim())
        _add_cylinder(
            stage,
            "/World/DeconCell/DrumRoot/Drum200L",
            (0.0, 0.0, drum_base_z + DRUM_HEIGHT_M * 0.5),
            DRUM_RADIUS_M,
            DRUM_HEIGHT_M,
            m_drum,
            collider=True,
        )

        # 4. External Tank 1 (Chem) & Tank 2 (Rinse) + Y-Valve OUTSIDE West Glass Wall
        _add_cylinder(stage, "/World/DeconCell/Tank1_Chem", (-2.25, 0.45, 0.65), 0.30, 1.30, m_tank1)
        _add_cylinder(stage, "/World/DeconCell/Tank2_Rinse", (-2.25, -0.45, 0.65), 0.30, 1.30, m_tank2)
        _add_box(stage, "/World/DeconCell/YValve", (-1.85, 0.0, 0.48), (0.20, 0.36, 0.16), m_nozzle)
        _add_box(stage, "/World/DeconCell/FeedPipe", (-1.50, 0.0, 0.48), (0.65, 0.07, 0.07), m_pipe)
        _add_cylinder(stage, "/World/DeconCell/Tank1Lamp", (-2.25, 0.45, 1.38), 0.08, 0.12, m_lamp1)
        _add_cylinder(stage, "/World/DeconCell/Tank2Lamp", (-2.25, -0.45, 1.38), 0.08, 0.12, m_lamp2)

        # 5. UR10 6-DOF Spray Arm on Pedestal inside Booth (-1.15, 0.0, 0.42)
        ur10_base = (-1.15, 0.0, 0.42)
        _add_cylinder(stage, "/World/DeconCell/UR10Pedestal", (ur10_base[0], ur10_base[1], 0.21), 0.14, 0.42, m_pipe)

        ur10_art: Optional[SingleArticulation] = None
        if args.robot == "ur10":
            try:
                from isaacsim.core.utils.stage import add_reference_to_stage
                from isaacsim.storage.native import get_assets_root_path

                assets_root = get_assets_root_path()
                if assets_root:
                    ur10_usd = f"{assets_root}/Isaac/Robots/UniversalRobots/ur10/ur10.usd"
                    add_reference_to_stage(ur10_usd, "/World/DeconCell/UR10")
                    _set_prim_pose(stage, "/World/DeconCell/UR10", ur10_base, 0.0)
                    ur10_art = world.scene.add(SingleArticulation(prim_path="/World/DeconCell/UR10", name="ur10_decon"))
                    print(f"[UR10] Loaded official Isaac Sim UR10 from {ur10_usd}")
            except Exception as exc:
                print(f"[WARN] Official UR10 USD load failed ({exc}); running nozzle TCP assembly only.")
                ur10_art = None

        # Multi-function toolhead (spray nozzle + air-knife + probe) tracking FSM TCP
        nozzle_root = UsdGeom.Xform.Define(stage, "/World/DeconCell/NozzleTCP")
        nozzle_api = UsdGeom.XformCommonAPI(nozzle_root.GetPrim())
        _add_box(stage, "/World/DeconCell/NozzleTCP/GunBody", (-0.08, 0.0, 0.0), (0.16, 0.06, 0.06), m_nozzle)

        cone = UsdGeom.Cone.Define(stage, "/World/DeconCell/NozzleTCP/SprayCone")
        cone.CreateRadiusAttr(0.15)
        cone.CreateHeightAttr(0.32)
        cone.CreateAxisAttr("X")
        cone_api = UsdGeom.XformCommonAPI(cone.GetPrim())
        cone_api.SetTranslate(Gf.Vec3d(0.16, 0.0, 0.0))
        cone_api.SetRotate(Gf.Vec3f(0.0, 180.0, 0.0))
        _bind_material(cone.GetPrim(), m_cone)
        cone_img = UsdGeom.Imageable(cone.GetPrim())

        # 6. Instantiate 36-Cell FSM & 36 Visual Contamination Patches (32 Side + 4 Top Lid)
        fsm = DeconProcessFSM(
            drum_center_xy=(0.0, 0.0),
            drum_base_z=drum_base_z,
            standoff_dist_m=0.30,
            chem_duration_sec=args.chem_sec,
            rinse_duration_sec=args.rinse_sec,
            dry_duration_sec=args.dry_sec,
        )
        fsm.start(drum_id="DRUM_UR10_POC6", scenario=args.scenario, seed=42)

        patch_apis: List = []
        patch_img: List = []
        for cell in fsm.grid.cells:
            ang = cell.local_theta_rad
            is_stubborn = cell.floor_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2
            p_rgb = (0.82, 0.18, 0.10) if is_stubborn else (0.78, 0.52, 0.10)
            p_mat, _ = _create_material(stage, f"/World/Mats/Patch_{cell.index:02d}", p_rgb, roughness=0.85, opacity=0.92)
            box = UsdGeom.Cube.Define(stage, f"/World/DeconCell/DrumRoot/Patch_{cell.index:02d}")
            box.CreateSizeAttr(1.0)
            b_api = UsdGeom.XformCommonAPI(box.GetPrim())
            if cell.is_top_lid:
                r_lid = DRUM_RADIUS_M * 0.52
                b_api.SetTranslate(Gf.Vec3d(r_lid * math.cos(ang), r_lid * math.sin(ang), drum_base_z + DRUM_HEIGHT_M + 0.01))
                b_api.SetScale(Gf.Vec3f(0.16, 0.16, 0.014))
            else:
                b_api.SetTranslate(Gf.Vec3d((DRUM_RADIUS_M + 0.008) * math.cos(ang), (DRUM_RADIUS_M + 0.008) * math.sin(ang), drum_base_z + cell.local_z_m))
                b_api.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(ang)))
                b_api.SetScale(Gf.Vec3f(0.014, 0.18, 0.16))
            _bind_material(box.GetPrim(), p_mat)
            patch_apis.append(b_api)
            patch_img.append(UsdGeom.Imageable(box.GetPrim()))

        # 7. Optional Official GPU PhysX Particle / Fluid System
        spray_pool: Optional[PhysXSprayPool] = None
        if args.spray_mode in ("fluid", "particles"):
            spray_pool = PhysXSprayPool(stage, "/World/DeconCell/PhysXSpray", args.spray_mode, args.particle_count, drain_z)

        if not args.headless:
            try:
                from isaacsim.core.utils.viewports import set_camera_view

                set_camera_view(eye=np.array([-2.4, -2.9, 2.2]), target=np.array([-0.2, 0.1, 0.65]))
            except Exception:
                pass

        try:
            world.reset()
        except Exception as exc:
            print(f"[WARN] world.reset() failed with UR10 articulation ({exc}); detaching UR10 articulation and retrying.")
            if ur10_art is not None:
                try:
                    world.scene.remove_object("ur10_decon", registry_only=True)
                except Exception:
                    pass
                ur10_art = None
            world.reset()

        if ur10_art is not None:
            try:
                n_dof = ur10_art.num_dof
                if not n_dof or n_dof < 6:
                    print(f"[WARN] UR10 articulation has {n_dof} DOFs (<6); disabling joint drive.")
                    ur10_art = None
            except Exception as exc:
                print(f"[WARN] UR10 DOF query failed ({exc}); disabling joint drive.")
                ur10_art = None

        print(f"[PoC 6 UR10 START] mode={args.spray_mode} | robot={args.robot} | scenario={args.scenario}")
        t_start = time.monotonic()
        last_log_t = t_start
        frame_count = 0
        dt = 1.0 / 60.0

        while sim_app.is_running():
            des_pos, des_dir = fsm.compute_desired_nozzle_pose()
            pitch_deg = -math.degrees(math.atan2(des_dir[2], max(1e-4, math.hypot(des_dir[0], des_dir[1]))))
            nozzle_api.SetTranslate(Gf.Vec3d(*des_pos))
            nozzle_api.SetRotate(Gf.Vec3f(0.0, pitch_deg, 0.0))

            # Drive real UR10 6-DOF joints via analytical IK
            if ur10_art is not None:
                q_target = solve_ur10_planar_6dof_ik(ur10_base, des_pos, des_dir)
                ur10_art.apply_action(ArticulationAction(joint_positions=q_target))

            tel = fsm.step(dt, actual_nozzle_pos=des_pos, actual_nozzle_dir=des_dir)

            # Animate drum position (LOADING North->Center, UNLOADING Center->East) & 360/90-deg turntable rotation
            drum_root_xf.SetTranslate(Gf.Vec3d(tel.drum_world_xy[0], tel.drum_world_xy[1], 0.0))
            drum_root_xf.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(tel.turntable_yaw_rad)))

            # Animate Airlock Glass Shutters (slide up when open)
            north_shutter_xf.SetTranslate(Gf.Vec3d(0.0, 1.15, 2.15 if tel.north_shutter_open else 0.80))
            east_shutter_xf.SetTranslate(Gf.Vec3d(1.05, 0.0, 2.15 if tel.east_shutter_open else 0.80))

            # Update Tank Lamps & Drain Effluent Level
            sh_lamp1.GetInput("diffuseColor").Set(
                Gf.Vec3f(0.15, 0.85, 1.0) if tel.tank1_chem_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
            )
            sh_lamp2.GetInput("diffuseColor").Set(
                Gf.Vec3f(0.20, 1.0, 0.55) if tel.tank2_rinse_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
            )
            eff_h = min(0.09, 0.008 + tel.drain_effluent_l * 0.022)
            effluent_xf.SetScale(Gf.Vec3f(1.42, 1.42, eff_h))
            effluent_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.04 + eff_h * 0.5))

            # Update spray visuals
            spraying = tel.tank1_chem_valve_open or tel.tank2_rinse_valve_open
            spray_rgb = (0.82, 0.92, 1.0) if tel.tank1_chem_valve_open else (0.35, 0.82, 1.0)
            if args.spray_mode == "cone" or (spray_pool is not None and not spray_pool.enabled):
                if spraying or tel.air_knife_active or tel.probe_scan_active:
                    cone_img.MakeVisible()
                    col = (0.95, 0.92, 0.70) if tel.air_knife_active else ((0.2, 0.95, 0.4) if tel.probe_scan_active else spray_rgb)
                    sh_cone.GetInput("diffuseColor").Set(Gf.Vec3f(*col))
                else:
                    cone_img.MakeInvisible()
            else:
                cone_img.MakeVisible() if (tel.air_knife_active or tel.probe_scan_active) else cone_img.MakeInvisible()
                if spray_pool is not None:
                    spray_pool.set_color(spray_rgb)
                    spray_pool.step_emit_and_recycle(
                        np.array(des_pos, dtype=np.float32),
                        np.array(des_dir, dtype=np.float32),
                        spraying=spraying,
                        emit_per_step=24 if args.spray_mode == "particles" else 34,
                    )

            # Update all 36 contamination patches (32 side + 4 top-lid)
            for cell in fsm.grid.cells:
                if cell.is_clean:
                    patch_img[cell.index].MakeInvisible()
                else:
                    patch_img[cell.index].MakeVisible()
                    rem = max(0.25, 1.0 - cell.removal_ratio)
                    if cell.is_top_lid:
                        patch_apis[cell.index].SetScale(Gf.Vec3f(0.16 * rem, 0.16 * rem, 0.014))
                    else:
                        patch_apis[cell.index].SetScale(Gf.Vec3f(0.014, 0.18 * rem, 0.16 * rem))

            world.step(render=(not args.headless))
            frame_count += 1

            now = time.monotonic()
            if now - last_log_t >= 1.0:
                fps = frame_count / max(1e-6, now - t_start)
                print(
                    f"[t={tel.elapsed_sec:4.1f}s | {fps:5.1f} FPS] stage={tel.stage:12s} | "
                    f"clean={tel.clean_cells:2d}/{tel.total_cells} ({tel.coverage_pct:5.1f}%) | "
                    f"max={tel.max_bq_cm2:5.2f} Bq/cm2 | sump={tel.sump_level_pct:4.1f}%"
                )
                last_log_t = now

            if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK", "ABORTED"):
                avg_fps = frame_count / max(1e-6, time.monotonic() - t_start)
                print(
                    f"\n[PoC 6 UR10 RESULT] verdict={tel.verdict} | mode={args.spray_mode} | "
                    f"avg_fps={avg_fps:.1f} | clean={tel.clean_cells}/{tel.total_cells} | "
                    f"spot_resprays={tel.spot_respray_count} | max={tel.max_bq_cm2:.2f} Bq/cm^2\n  -> {tel.note}\n"
                )
                if args.headless or not args.hold_after_done:
                    break
                while sim_app.is_running():
                    world.step(render=True)
                break

        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        sim_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
