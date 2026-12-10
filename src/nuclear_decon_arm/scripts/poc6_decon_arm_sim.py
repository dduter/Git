#!/usr/bin/env python3
"""PoC 6 — Isolated 2-Tank Wet Spray Decontamination Cell in Isaac Sim 5.1.

Supports 3 switchable spray visual/physics modes so you can inspect visual quality & FPS on GPU PC:
  1. --spray-mode fluid     : Official PhysX GPU Particle Fluid + Fluid Isosurface mesh (highest visual quality)
  2. --spray-mode particles : Official PhysX GPU Particle System + PointInstancer droplets, Isosurface OFF (balanced)
  3. --spray-mode cone      : Ultra-lightweight translucent Cone spray beam (~0% GPU overhead, safest for full integration)

All 3 modes use the SAME physical 32-cell 3D nozzle ray/cone coverage engine (nuclear_decon_arm.decon_engine):
  - Contamination (Bq/cm^2) decreases ONLY where the real 3D nozzle ray physically strikes the rotating 200L drum.
  - 32 visual contamination patches around the drum shrink/disappear live as each cell drops <= 4.0 Bq/cm^2.
  - 2 tanks (Tank 1: Chemical/Foam, Tank 2: Pure Water Rinse) + manifold Y-valve + drain sump level indicator.

Usage on GPU PC:
  # 1) Full GPU Fluid (Isosurface ON) — inspect quality & FPS first
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode fluid

  # 2) Balanced GPU Particles (Isosurface OFF)
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode particles

  # 3) Lightweight Cone (for full multi-robot + Nav2 integration)
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode cone

  # Stubborn contamination scenario (fails verification -> routes to 320L overpack)
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode particles --scenario fixed
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import time
from typing import List, Optional, Tuple

import numpy as np

# Allow running directly without sourcing install/setup.bash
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
    p = argparse.ArgumentParser(description="PoC 6: Isolated 2-Tank Drum Decontamination Cell (Isaac Sim 5.1)")
    p.add_argument(
        "--spray-mode",
        choices=("fluid", "particles", "cone"),
        default="fluid",
        help="fluid (PhysX GPU Fluid + Isosurface), particles (PhysX GPU droplets), or cone (ultra-lightweight)",
    )
    p.add_argument(
        "--robot",
        choices=("m0609", "ur10", "gantry"),
        default="m0609",
        help="Nozzle manipulator model (m0609 local USD, ur10 Isaac built-in, or lightweight gantry)",
    )
    p.add_argument(
        "--scenario",
        choices=("loose", "fixed"),
        default="loose",
        help="loose (removable contamination -> DECON_PASS) or fixed (stubborn -> DECON_FAIL_OVERPACK)",
    )
    p.add_argument("--chem-sec", type=float, default=8.0, help="Tank 1 chemical/foam spray duration (s)")
    p.add_argument("--rinse-sec", type=float, default=8.0, help="Tank 2 pure water rinse duration (s)")
    p.add_argument("--dry-sec", type=float, default=2.0, help="Air-knife dry duration (s)")
    p.add_argument("--particle-count", type=int, default=1600, help="Fixed recycled particle pool size for GPU modes")
    p.add_argument("--headless", action="store_true", help="Run headless for automated FPS/coverage benchmarking")
    p.add_argument("--hold-after-done", action="store_true", help="Keep GUI window open after cycle completes")
    return p.parse_args()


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
    """Fixed-pool GPU PhysX Particle / Fluid Jet recycled from drain back to moving nozzle tip."""

    def __init__(self, stage, root_path: str, mode: str, count: int, drain_z: float):
        self.stage = stage
        self.root_path = root_path
        self.mode = mode  # "fluid" or "particles"
        self.count = int(max(200, count))
        self.drain_z = float(drain_z)
        self.active = False
        self.enabled = False
        self._emit_cursor = 0
        self._instancer = None
        self._particle_mat_shader = None
        self._rng = np.random.default_rng(123)
        self._setup()

    def _setup(self) -> None:
        from pxr import Gf, Sdf, UsdGeom, Vt

        try:
            from omni.physx.scripts import particleUtils
        except Exception as exc:
            print(f"[WARN] omni.physx.scripts.particleUtils unavailable ({exc}); falling back to cone mode.")
            return

        ps_path = Sdf.Path(f"{self.root_path}/ParticleSystem")
        pmat_path = Sdf.Path(f"{self.root_path}/PBDMaterial")
        pset_path = Sdf.Path(f"{self.root_path}/SprayParticles")

        particle_contact_offset = 0.022 if self.mode == "fluid" else 0.020
        rest_offset = particle_contact_offset * 0.99
        fluid_rest_offset = 0.6 * particle_contact_offset

        particleUtils.add_physx_particle_system(
            stage=self.stage,
            particle_system_path=ps_path,
            contact_offset=particle_contact_offset,
            rest_offset=rest_offset,
            particle_contact_offset=particle_contact_offset,
            solid_rest_offset=rest_offset,
            fluid_rest_offset=fluid_rest_offset,
            solver_position_iterations=4 if self.mode == "fluid" else 2,
            simulation_owner=Sdf.Path("/physicsScene"),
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
        _bind_material(self.stage.GetPrimAtPath(ps_path), self.stage.GetPrimAtPath(pmat_path))

        # Park all particles underground in hidden sump reservoir initially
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

        # Configure droplet sphere prototype radius & translucent cyan material
        proto_path = f"{pset_path}/particlePrototype0"
        proto_prim = self.stage.GetPrimAtPath(proto_path)
        if proto_prim and proto_prim.IsValid():
            sph = UsdGeom.Sphere(proto_prim)
            sph.CreateRadiusAttr(0.012 if self.mode == "particles" else 0.014)
            mat, shader = _create_material(
                self.stage, f"{self.root_path}/DropletMat", (0.55, 0.85, 1.0), roughness=0.15, opacity=0.72
            )
            _bind_material(proto_prim, mat)
            self._particle_mat_shader = shader

        # Official GPU Fluid Isosurface mesh ONLY when --spray-mode fluid
        if self.mode == "fluid":
            try:
                particleUtils.add_physx_particle_isosurface(
                    self.stage,
                    ps_path,
                    enabled=True,
                    max_vertices=65536,
                    max_triangles=131072,
                    grid_spacing=particle_contact_offset * 1.15,
                    surface_distance=particle_contact_offset * 1.1,
                )
                water_mat, water_shader = _create_material(
                    self.stage, f"{self.root_path}/WaterSurfaceMat", (0.45, 0.82, 0.98), roughness=0.08, opacity=0.68
                )
                _bind_material(self.stage.GetPrimAtPath(ps_path), water_mat)
                self._particle_mat_shader = water_shader
            except Exception as exc:
                print(f"[WARN] Isosurface API fallback ({exc}); continuing with GPU particle droplets.")

        self._instancer = UsdGeom.PointInstancer(self.stage.GetPrimAtPath(pset_path))
        self.enabled = True
        print(f"[DECON GPU FLUID] Initialized PhysX GPU mode='{self.mode}' (pool={self.count} recycled particles)")

    def set_color(self, rgb: Tuple[float, float, float]) -> None:
        if self._particle_mat_shader is not None:
            from pxr import Gf

            self._particle_mat_shader.GetInput("diffuseColor").Set(Gf.Vec3f(*rgb))

    def step_emit_and_recycle(
        self,
        nozzle_pos: np.ndarray,
        nozzle_dir: np.ndarray,
        spraying: bool,
        emit_per_step: int = 28,
        jet_speed_mps: float = 3.2,
    ) -> None:
        if not self.enabled or self._instancer is None:
            return
        from pxr import Gf, Vt

        pos_attr = self._instancer.GetPositionsAttr()
        vel_attr = self._instancer.GetVelocitiesAttr()
        pos_arr = pos_attr.Get()
        vel_arr = vel_attr.Get()
        if pos_arr is None or vel_arr is None or len(pos_arr) == 0:
            return

        pos_np = np.array(pos_arr, dtype=np.float32)
        vel_np = np.array(vel_arr, dtype=np.float32)

        # Recycle particles that fell into the drain sump back into underground holding pool
        fallen = pos_np[:, 2] < (self.drain_z - 0.05)
        if np.any(fallen):
            pos_np[fallen, 0] = 0.0
            pos_np[fallen, 1] = 0.0
            pos_np[fallen, 2] = -2.2
            vel_np[fallen] = 0.0

        if spraying:
            n_emit = min(emit_per_step, self.count)
            idx = (np.arange(n_emit) + self._emit_cursor) % self.count
            self._emit_cursor = (self._emit_cursor + n_emit) % self.count

            # Emit cone jet from nozzle tip with slight radial jitter
            jitter = self._rng.normal(0.0, 0.012, size=(n_emit, 3)).astype(np.float32)
            spread = self._rng.normal(0.0, 0.22, size=(n_emit, 3)).astype(np.float32)
            ndir = nozzle_dir.astype(np.float32)
            ndir = ndir / max(1e-6, float(np.linalg.norm(ndir)))
            pos_np[idx] = nozzle_pos.astype(np.float32) + jitter
            vel_np[idx] = (ndir * jet_speed_mps) + spread
        else:
            # Gradually park remaining particles when valves close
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
        from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics

        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)
        stage = omni.usd.get_context().get_stage()

        # Lighting & ground
        dome = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
        dome.CreateIntensityAttr(900.0)
        world.scene.add_default_ground_plane()

        # Materials
        m_wall, _ = _create_material(stage, "/World/Mats/Wall", (0.22, 0.24, 0.28), roughness=0.8)
        m_drain_metal, _ = _create_material(stage, "/World/Mats/DrainMetal", (0.14, 0.16, 0.19), roughness=0.4)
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

        # 1. Isolated Decon Chamber Walls (matching left-bottom sketch)
        _add_box(stage, "/World/DeconCell/BackWall", (0.0, 2.0, 1.4), (4.6, 0.16, 2.8), m_wall, collider=True)
        _add_box(stage, "/World/DeconCell/LeftWall", (-2.2, 0.0, 1.4), (0.16, 4.0, 2.8), m_wall, collider=True)
        _add_box(stage, "/World/DeconCell/RightWall", (2.2, 0.0, 1.4), (0.16, 4.0, 2.8), m_wall, collider=True)

        # 2. Central Drain Sump Basin (배수) + rising effluent water plane
        drain_z = 0.06
        _add_box(stage, "/World/DeconCell/DrainBasinFloor", (0.0, 0.0, 0.02), (1.5, 1.5, 0.04), m_drain_metal, collider=True)
        for name, p, s in (
            ("RimN", (0.0, 0.76, 0.09), (1.56, 0.06, 0.14)),
            ("RimS", (0.0, -0.76, 0.09), (1.56, 0.06, 0.14)),
            ("RimE", (0.76, 0.0, 0.09), (0.06, 1.56, 0.14)),
            ("RimW", (-0.76, 0.0, 0.09), (0.06, 1.56, 0.14)),
        ):
            _add_box(stage, f"/World/DeconCell/Drain{name}", p, s, m_drain_metal, collider=True)

        effluent_cube = _add_box(stage, "/World/DeconCell/DrainEffluent", (0.0, 0.0, 0.045), (1.42, 1.42, 0.01), m_effluent)
        effluent_xf = UsdGeom.XformCommonAPI(effluent_cube.GetPrim())

        # 3. Rotating Turntable + 200L Drum + 32 Visual Contamination Patches
        drum_base_z = 0.16
        turntable_xf_prim = UsdGeom.Xform.Define(stage, "/World/DeconCell/TurntableRoot")
        turntable_api = UsdGeom.XformCommonAPI(turntable_xf_prim.GetPrim())
        turntable_api.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.0))

        _add_cylinder(stage, "/World/DeconCell/TurntableRoot/Platter", (0.0, 0.0, 0.11), 0.42, 0.10, m_turn, collider=True)
        _add_cylinder(
            stage,
            "/World/DeconCell/TurntableRoot/Drum200L",
            (0.0, 0.0, drum_base_z + DRUM_HEIGHT_M * 0.5),
            DRUM_RADIUS_M,
            DRUM_HEIGHT_M,
            m_drum,
            collider=True,
        )

        # 4. 2 Tanks (Tank 1: Chemical/Foam, Tank 2: Pure Rinse) + Y-Valve Manifold + Indicator Lamps
        _add_cylinder(stage, "/World/DeconCell/Tank1_Chem", (-1.45, 1.15, 0.65), 0.34, 1.30, m_tank1)
        _add_cylinder(stage, "/World/DeconCell/Tank2_Rinse", (-0.55, 1.15, 0.65), 0.34, 1.30, m_tank2)
        _add_box(stage, "/World/DeconCell/ManifoldPipe", (-1.00, 0.80, 0.45), (0.95, 0.08, 0.08), m_pipe)
        _add_box(stage, "/World/DeconCell/YValve", (-1.00, 0.62, 0.45), (0.16, 0.36, 0.16), m_nozzle)
        _add_cylinder(stage, "/World/DeconCell/Tank1Lamp", (-1.45, 1.15, 1.38), 0.08, 0.12, m_lamp1)
        _add_cylinder(stage, "/World/DeconCell/Tank2Lamp", (-0.55, 1.15, 1.38), 0.08, 0.12, m_lamp2)

        # 5. Nozzle Manipulator Pedestal + Articulated Nozzle Assembly (tracks exact DeconProcessFSM TCP)
        arm_base_xy = (-1.12, 0.0)
        _add_cylinder(stage, "/World/DeconCell/ArmPedestal", (arm_base_xy[0], arm_base_xy[1], 0.35), 0.14, 0.70, m_pipe)

        # Optional reference USD robot arm (visual base mount)
        if args.robot == "m0609":
            m0609_usd = REPO_ROOT / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_d455.usd"
            if m0609_usd.is_file():
                arm_prim = stage.DefinePrim("/World/DeconCell/RobotArmVisual", "Xform")
                arm_prim.GetReferences().AddReference(str(m0609_usd))
                UsdGeom.XformCommonAPI(arm_prim).SetTranslate(Gf.Vec3d(arm_base_xy[0], arm_base_xy[1], 0.70))

        # Nozzle carriage + spray tip Xform (moves smoothly along vertical scan & faces +X toward drum)
        nozzle_root = UsdGeom.Xform.Define(stage, "/World/DeconCell/NozzleTCP")
        nozzle_api = UsdGeom.XformCommonAPI(nozzle_root.GetPrim())
        _add_box(stage, "/World/DeconCell/NozzleTCP/GunBody", (-0.08, 0.0, 0.0), (0.16, 0.06, 0.06), m_nozzle)

        # Lightweight Cone spray visual (shown in cone mode, or subtle core jet in particles mode)
        cone = UsdGeom.Cone.Define(stage, "/World/DeconCell/NozzleTCP/SprayCone")
        cone.CreateRadiusAttr(0.15)
        cone.CreateHeightAttr(0.32)
        cone.CreateAxisAttr("X")
        cone_api = UsdGeom.XformCommonAPI(cone.GetPrim())
        cone_api.SetTranslate(Gf.Vec3d(0.16, 0.0, 0.0))
        cone_api.SetRotate(Gf.Vec3f(0.0, 180.0, 0.0))
        _bind_material(cone.GetPrim(), m_cone)
        cone_img = UsdGeom.Imageable(cone.GetPrim())

        # 6. Instantiate 32-Cell Physics Engine & 32 Visual Contamination Patches on Drum
        fsm = DeconProcessFSM(
            drum_center_xy=(0.0, 0.0),
            drum_base_z=drum_base_z,
            standoff_dist_m=0.30,
            chem_duration_sec=args.chem_sec,
            rinse_duration_sec=args.rinse_sec,
            dry_duration_sec=args.dry_sec,
        )
        fsm.start(drum_id="DRUM_DECON_POC6", scenario=args.scenario, seed=42)

        patch_apis: List = []
        patch_shaders: List = []
        patch_img: List = []
        for cell in fsm.grid.cells:
            ang = cell.local_theta_rad
            px = (DRUM_RADIUS_M + 0.008) * math.cos(ang)
            py = (DRUM_RADIUS_M + 0.008) * math.sin(ang)
            pz = drum_base_z + cell.local_z_m
            p_mat, p_sh = _create_material(
                stage,
                f"/World/Mats/Patch_{cell.index:02d}",
                (0.76, 0.22, 0.10) if cell.floor_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2 else (0.78, 0.52, 0.10),
                roughness=0.85,
                opacity=0.92,
            )
            box = UsdGeom.Cube.Define(stage, f"/World/DeconCell/TurntableRoot/Patch_{cell.index:02d}")
            box.CreateSizeAttr(1.0)
            b_api = UsdGeom.XformCommonAPI(box.GetPrim())
            b_api.SetTranslate(Gf.Vec3d(px, py, pz))
            b_api.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(ang)))
            b_api.SetScale(Gf.Vec3f(0.014, 0.18, 0.16))
            _bind_material(box.GetPrim(), p_mat)
            patch_apis.append(b_api)
            patch_shaders.append(p_sh)
            patch_img.append(UsdGeom.Imageable(box.GetPrim()))

        # 7. Optional Official GPU PhysX Particle / Fluid System
        spray_pool: Optional[PhysXSprayPool] = None
        if args.spray_mode in ("fluid", "particles"):
            spray_pool = PhysXSprayPool(
                stage=stage,
                root_path="/World/DeconCell/PhysXSpray",
                mode=args.spray_mode,
                count=args.particle_count,
                drain_z=drain_z,
            )

        # Camera framing for GUI inspection
        if not args.headless:
            try:
                from isaacsim.core.utils.viewports import set_camera_view

                set_camera_view(eye=np.array([-2.2, -2.6, 2.0]), target=np.array([-0.2, 0.2, 0.65]))
            except Exception:
                pass

        world.reset()

        # Run full decontamination cycle & benchmark real FPS
        print(
            f"[PoC 6 START] spray_mode={args.spray_mode} | scenario={args.scenario} | "
            f"chem={args.chem_sec}s rinse={args.rinse_sec}s dry={args.dry_sec}s"
        )
        t_start = time.monotonic()
        last_log_t = t_start
        frame_count = 0
        dt = 1.0 / 60.0

        while sim_app.is_running():
            des_pos, des_dir = fsm.compute_desired_nozzle_pose()
            nozzle_api.SetTranslate(Gf.Vec3d(*des_pos))

            # Advance physical 32-cell coverage engine using real 3D nozzle pose
            tel = fsm.step(dt, actual_nozzle_pos=des_pos, actual_nozzle_dir=des_dir)

            # Rotate turntable + drum + 32 contamination patches together
            turntable_api.SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(tel.turntable_yaw_rad)))

            # Update Tank 1 / Tank 2 active valve indicator lamps
            sh_lamp1.GetInput("diffuseColor").Set(
                Gf.Vec3f(0.15, 0.85, 1.0) if tel.tank1_chem_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
            )
            sh_lamp2.GetInput("diffuseColor").Set(
                Gf.Vec3f(0.20, 1.0, 0.55) if tel.tank2_rinse_valve_open else Gf.Vec3f(0.18, 0.20, 0.22)
            )

            # Update drain sump rising effluent liquid level
            eff_h = min(0.09, 0.008 + tel.drain_effluent_l * 0.022)
            effluent_xf.SetScale(Gf.Vec3f(1.42, 1.42, eff_h))
            effluent_xf.SetTranslate(Gf.Vec3d(0.0, 0.0, 0.04 + eff_h * 0.5))

            # Update spray visuals (Cone vs GPU Particles vs GPU Fluid)
            spraying = tel.tank1_chem_valve_open or tel.tank2_rinse_valve_open
            spray_rgb = (0.82, 0.92, 1.0) if tel.tank1_chem_valve_open else (0.35, 0.82, 1.0)
            if args.spray_mode == "cone" or (spray_pool is not None and not spray_pool.enabled):
                if spraying or tel.air_knife_active:
                    cone_img.MakeVisible()
                    sh_cone.GetInput("diffuseColor").Set(
                        Gf.Vec3f(0.95, 0.92, 0.70) if tel.air_knife_active else Gf.Vec3f(*spray_rgb)
                    )
                else:
                    cone_img.MakeInvisible()
            else:
                cone_img.MakeVisible() if tel.air_knife_active else cone_img.MakeInvisible()
                if spray_pool is not None:
                    spray_pool.set_color(spray_rgb)
                    spray_pool.step_emit_and_recycle(
                        np.array(des_pos, dtype=np.float32),
                        np.array(des_dir, dtype=np.float32),
                        spraying=spraying,
                        emit_per_step=24 if args.spray_mode == "particles" else 34,
                    )

            # Update all 32 contamination patches (shrink & vanish ONLY where nozzle ray cleaned them!)
            for cell in fsm.grid.cells:
                if cell.is_clean:
                    patch_img[cell.index].MakeInvisible()
                else:
                    patch_img[cell.index].MakeVisible()
                    rem = max(0.25, 1.0 - cell.removal_ratio)
                    patch_apis[cell.index].SetScale(Gf.Vec3f(0.014, 0.18 * rem, 0.16 * rem))

            world.step(render=(not args.headless))
            frame_count += 1

            now = time.monotonic()
            if now - last_log_t >= 1.0:
                fps = frame_count / max(1e-6, now - t_start)
                print(
                    f"[t={tel.elapsed_sec:4.1f}s | {fps:5.1f} FPS] stage={tel.stage:12s} | "
                    f"clean={tel.clean_cells:2d}/{tel.total_cells} ({tel.coverage_pct:5.1f}%) | "
                    f"max={tel.max_bq_cm2:5.2f} Bq/cm2 | effluent={tel.drain_effluent_l:4.2f}L"
                )
                last_log_t = now

            if tel.stage in ("DECON_PASS", "DECON_FAIL_OVERPACK", "ABORTED"):
                avg_fps = frame_count / max(1e-6, time.monotonic() - t_start)
                print(
                    f"\n[PoC 6 RESULT] verdict={tel.verdict} | mode={args.spray_mode} | "
                    f"avg_fps={avg_fps:.1f} | clean={tel.clean_cells}/{tel.total_cells} | "
                    f"max={tel.max_bq_cm2:.2f} Bq/cm^2 (limit <= {KORAD_SURFACE_LIMIT_BQ_CM2:.1f}) | "
                    f"effluent={tel.drain_effluent_l:.2f} L\n  -> {tel.note}\n"
                )
                if args.headless or not args.hold_after_done:
                    break
                # Keep GUI open for visual inspection until window closed
                while sim_app.is_running():
                    world.step(render=True)
                break

        return 0
    finally:
        sim_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
