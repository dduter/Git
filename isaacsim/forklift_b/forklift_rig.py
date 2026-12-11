"""Isaac Sim 5.1 Articulation Rig & 4-Way Dynamic Pallet Builder for Forklift B.

CPU import-safe at module import time (all `omni`, `pxr`, `carb`, and `isaacsim.core`
imports are deferred inside functions/methods, matching `carter_usd_setup.py`).

Unifies the teammate's realistic non-cheating physics pickup (`ForkliftB/forklift_b.usd`,
ABB Flexley Stack AMR F702 mass/lift effort, high-friction pads, no fake FixedJoint)
with our `36.0m x 20.0m` nuclear waste facility:
- Upgrades 2-way stringer pallets to **ISO 6780 / KORAD 4-Way Corner-Block Dynamic Pallets**
  with 40 mm anti-roll retention lips (`1.30m x 1.30m` for Clean 2x2 Load A/B, `1.10m x 1.10m`
  for HotCell ExitDock 320L Overpack), allowing fork insertion from `+X, -X, +Y, or -Y`.
- Deactivates overlapping static mockup pallets at active pickup docks so PhysX never collides
  with static visual placeholders.
- Hybrid Input Arbiter: supports Keyboard Teleop (`UP/DOWN`, `LEFT/RIGHT`, `I/K`, `SPACE`, `E`)
  AND ROS 2 remote commands (`/forklift_b/cmd_vel`, `/forklift_b/lift_cmd`, `/forklift_b/estop`),
  with immediate manual keyboard override priority (ISO 3691-4 §4.4).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Dict, List, Optional, Tuple

from .forklift_safety import (
    DEFAULT_FORKLIFT_PRIM_PATH,
    FORKLIFT_USD_REL_PATH,
    ForkliftSafetyCommand,
    ForkliftSafetySpec,
    ForkliftSafetySupervisor,
    PalletTargetSpec,
    fork_heading_to_usd_yaw_deg,
    usd_yaw_to_fork_heading_rad,
)


def build_4way_dynamic_pallet_usd(
    stage,
    prim_path: str,
    xy: Tuple[float, float],
    *,
    base_z_m: float = 0.0,
    size_xy_m: float = 1.30,
    pallet_mass_kg: float = 28.0,
    block_h_m: float = 0.28,
    deck_h_m: float = 0.03,
    lip_h_m: float = 0.04,
    deck_rgb: Tuple[float, float, float] = (0.55, 0.38, 0.20),
    lip_rgb: Tuple[float, float, float] = (0.76, 0.24, 0.18),
    physics_mat_prim=None,
) -> float:
    """Build a rigid-body 4-way fork-entry pallet on `stage` (pure USD/UsdPhysics, mock-pxr testable).

    4 corner posts leave wide central fork tunnels open on all 4 sides (`+X, -X, +Y, -Y`),
    and 4 low perimeter retention lips prevent cylindrical radioactive drums from rolling off
    during braking without using fake joints.

    Returns the world Z height of the top deck surface (`base_z_m + block_h_m + deck_h_m`).
    """
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    root = UsdGeom.Xform.Define(stage, prim_path)
    xf = UsdGeom.Xformable(root)
    xf.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), float(base_z_m)))
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(pallet_mass_kg))

    def _part(name: str, size: Tuple[float, float, float], pos: Tuple[float, float, float], rgb):
        cube = UsdGeom.Cube.Define(stage, f"{prim_path}/{name}")
        cube.CreateSizeAttr(1.0)
        cxf = UsdGeom.Xformable(cube)
        cxf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cxf.AddScaleOp().Set(Gf.Vec3f(*size))
        cube.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        return cube

    # Top deck
    _part("deck", (size_xy_m, size_xy_m, deck_h_m), (0.0, 0.0, block_h_m + deck_h_m / 2.0), deck_rgb)

    # 4 corner blocks -> 4-way open fork channels along both X and Y!
    post_w = 0.14
    edge = size_xy_m / 2.0 - post_w / 2.0 - 0.01
    for idx, (bx, by) in enumerate(((-edge, -edge), (-edge, edge), (edge, -edge), (edge, edge))):
        _part(f"corner_block_{idx}", (post_w, post_w, block_h_m), (bx, by, block_h_m / 2.0), deck_rgb)

    # 4 perimeter anti-roll retention lips (KORAD drum pallet retention rim)
    lip_t = 0.035
    lip_z = block_h_m + deck_h_m + lip_h_m / 2.0
    lip_off = size_xy_m / 2.0 - lip_t / 2.0
    _part("lip_north", (size_xy_m, lip_t, lip_h_m), (0.0, lip_off, lip_z), lip_rgb)
    _part("lip_south", (size_xy_m, lip_t, lip_h_m), (0.0, -lip_off, lip_z), lip_rgb)
    _part("lip_east", (lip_t, size_xy_m - 2 * lip_t, lip_h_m), (lip_off, 0.0, lip_z), lip_rgb)
    _part("lip_west", (lip_t, size_xy_m - 2 * lip_t, lip_h_m), (-lip_off, 0.0, lip_z), lip_rgb)

    if physics_mat_prim is not None:
        UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(
            UsdShade.Material(physics_mat_prim),
            UsdShade.Tokens.weakerThanDescendants,
            "physics",
        )

    return float(base_z_m + block_h_m + deck_h_m)


@dataclass
class _RuntimePalletHandle:
    spec: PalletTargetSpec
    rigid_prim: object


class ForkliftRig:
    """Live Isaac Sim 5.1 controller for `ForkliftB` + dynamic pallets + hybrid keyboard/ROS 2 input."""

    def __init__(
        self,
        world,
        stage,
        facility_cfg: Dict,
        *,
        prim_path: str = DEFAULT_FORKLIFT_PRIM_PATH,
        enable_keyboard: bool = True,
        spawn_dynamic_facility_pallets: bool = True,
        spec: Optional[ForkliftSafetySpec] = None,
        log_dir=None,
    ):
        self.world = world
        self.stage = stage
        self.cfg = facility_cfg
        self.prim_path = prim_path
        self.spec = spec if spec is not None else ForkliftSafetySpec()
        self.supervisor = ForkliftSafetySupervisor(facility_cfg, spec=self.spec, log_dir=log_dir)

        self.forklift = None
        self.lift_link = None
        self.grip_material = None
        self.drive_idx: int = -1
        self.steer_idx: int = -1
        self.lift_idx: int = -1
        self.lift_upper_m: float = self.spec.mast_option_m
        self.pallets: List[_RuntimePalletHandle] = []

        # Keyboard & ROS 2 remote command buffers
        self._pressed = set()
        self._key_sub = None
        self._keyboard_enabled = bool(enable_keyboard)
        self._last_e_key_down = False
        self._ros_linear_mps: float = 0.0
        self._ros_steer_rad: float = 0.0
        self._ros_cmd_time: float = -999.0
        self._ros_lift_target_m: Optional[float] = None

        self._spawn_articulation_and_pallets(spawn_dynamic_facility_pallets)
        if self._keyboard_enabled:
            self._setup_keyboard()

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
        """Deactivate static visual placeholder Forklift & active dock pallets so PhysX doesn't collide."""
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
        spawn_xyz = list(fcfg.get("spawn_xyz", [16.60, 10.20, 0.05]))
        spawn_z = float(fcfg.get("spawn_z_m", spawn_xyz[2] if spawn_xyz[2] > 0.01 else 0.05))
        fork_heading_deg = float(fcfg.get("fork_heading_deg", 90.0))  # Default facing North (+Y) up corridor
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
        self._bind_friction(f"{self.prim_path}/lift")
        self.lift_link = self.world.scene.add(
            SingleRigidPrim(prim_path=f"{self.prim_path}/lift", name="forklift_b_lift_link")
        )

        if spawn_dynamic_facility_pallets:
            self._deactivate_overlapping_static_mockups()
            self._spawn_facility_dynamic_pallets(DynamicCylinder, SingleRigidPrim, np)

    def _spawn_facility_dynamic_pallets(self, DynamicCylinder, SingleRigidPrim, np) -> None:
        from pathlib import Path
        from pxr import UsdGeom

        UsdGeom.Xform.Define(self.stage, "/World/Robots/ForkliftPallets")
        pz = self.cfg.get("pallet_zones", {})
        la_xy = tuple(map(float, pz.get("load_a", {}).get("center_xy", [11.60, 13.70])))
        lb_xy = tuple(map(float, pz.get("load_b", {}).get("center_xy", [13.80, 13.70])))
        op_z = float(self.cfg.get("pallet_lanes", {}).get("pallet_surface_z_m", 0.25))
        ed_xy = tuple(
            map(
                float,
                self.cfg.get("enclosures", {})
                .get("overpack_hot_cell", {})
                .get("sealed_exit_dock_xy", [12.90, 4.80]),
            )
        )
        drum_band_dir = Path(__file__).resolve().parents[1] / "scene" / "assets" / "drum_overpack_band"

        # 0.625m pitch matching radial_gripper.json C7 (+35.0 mm diagonal hook clearance)
        # Load A leaves Slot 3 (+0.3125, +0.3125) open so ARM #1 can live-place the 4th 200L band drum!
        half_p = 0.625 / 2.0
        load_a_slots_3 = ((-half_p, -half_p), (half_p, -half_p), (-half_p, half_p))
        load_b_slots_4 = ((-half_p, -half_p), (half_p, -half_p), (-half_p, half_p), (half_p, half_p))

        # 1) Load A (1.30m x 1.30m, 3 pre-staged Grade A intermediate-level 200L band drums + 1 open slot for ARM #1)
        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="LoadA_GradeA_2x2",
            prim_path="/World/Robots/ForkliftPallets/LoadA_GradeA_2x2",
            xy=la_xy,
            base_z_m=0.0,
            size_xy_m=1.30,
            kind="2x2_clean",
            grade="A",
            lip_rgb=(0.76, 0.24, 0.18),
            drum_offsets=load_a_slots_3,
            drum_radius=0.285,
            drum_height=0.884,
            drum_mass_kg=180.0,
            drum_rgb=(0.82, 0.68, 0.26),
            drum_band_dir=drum_band_dir,
            drum_label_variant="intermediate",
        )

        # 2) Load B (1.30m x 1.30m, full 2x2 Grade B low-level 200L band drums = 4 x 140 kg + 28 kg = 588 kg)
        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="LoadB_GradeB_2x2",
            prim_path="/World/Robots/ForkliftPallets/LoadB_GradeB_2x2",
            xy=lb_xy,
            base_z_m=0.0,
            size_xy_m=1.30,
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

        # 3) HotCell ExitDock (1.10m x 1.10m on Z=0.25m roller bed, 1x Sealed 320L Overpack USD = 360 kg + 25 kg = 385 kg)
        self._create_loaded_pallet(
            DynamicCylinder,
            SingleRigidPrim,
            np,
            pallet_id="ExitDock_Overpack320L",
            prim_path="/World/Robots/ForkliftPallets/ExitDock_Overpack320L",
            xy=ed_xy,
            base_z_m=op_z,
            size_xy_m=1.10,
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
        api = UsdGeom.XformCommonAPI(prim)
        if not api.SetTranslate(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2]))):
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))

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
                UsdPhysics.MassAPI.Apply(body_p).CreateMassAttr(float(mass_kg) * 0.92)
                PhysxSchema.PhysxRigidBodyAPI.Apply(body_p).CreateSleepThresholdAttr(0.0)
            if lid_p is not None and body_p is not None and lid_p.IsActive():
                UsdPhysics.MassAPI.Apply(lid_p).CreateMassAttr(float(mass_kg) * 0.08)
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
            try:
                vsets = prim.GetVariantSets()
                if vsets.HasVariantSet("label"):
                    vsets.GetVariantSet("label").SetVariantSelection(label_variant)
            except Exception:
                pass
            for p in Usd.PrimRange(prim):
                if p.HasAPI(UsdPhysics.RigidBodyAPI):
                    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass_kg))
                    PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateSleepThresholdAttr(0.0)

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
        pallet_mass = 28.0 if size_xy_m >= 1.25 else 25.0
        deck_top_z = build_4way_dynamic_pallet_usd(
            self.stage,
            prim_path,
            xy,
            base_z_m=base_z_m,
            size_xy_m=size_xy_m,
            pallet_mass_kg=pallet_mass,
            lip_rgb=lip_rgb,
            physics_mat_prim=self.grip_material.prim if self.grip_material is not None else None,
        )
        rigid = self.world.scene.add(SingleRigidPrim(prim_path=prim_path, name=f"rig_{pallet_id.lower()}"))
        for idx, (dx, dy) in enumerate(drum_offsets):
            d_path = f"{prim_path}_Drum_{idx}"
            spawned_usd = self._spawn_band_drum_or_overpack_usd(
                d_path,
                (xy[0] + dx, xy[1] + dy, deck_top_z + 0.002),
                drum_mass_kg,
                drum_band_dir,
                label_variant=drum_label_variant,
                use_overpack_320l=use_overpack_320l_usd,
            )
            if not spawned_usd:
                self.world.scene.add(
                    DynamicCylinder(
                        prim_path=d_path,
                        name=f"{pallet_id.lower()}_drum_{idx}",
                        position=np.array([xy[0] + dx, xy[1] + dy, deck_top_z + drum_height / 2.0 + 0.006]),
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
                    world_xyz=(xy[0], xy[1], base_z_m),
                ),
                rigid_prim=rigid,
            )
        )

    def initialize_after_reset(self) -> None:
        """Bind joint indices and apply ABB Flexley F702 hydraulic lift gains & effort (call after `world.reset()`)."""
        import numpy as np

        self.drive_idx = self.forklift.get_dof_index("back_wheel_drive")
        self.steer_idx = self.forklift.get_dof_index("back_wheel_swivel")
        self.lift_idx = self.forklift.get_dof_index("lift_joint")
        view = self.forklift._articulation_view
        view.set_max_efforts(np.array([[self.spec.lift_force_n]]), joint_indices=np.array([self.lift_idx]))
        view.set_gains(kps=np.array([[1.0e6]]), kds=np.array([[1.0e4]]), joint_indices=np.array([self.lift_idx]))
        self.lift_upper_m = min(
            self.spec.mast_option_m,
            float(self.forklift.dof_properties["upper"][self.lift_idx]),
        )
        print(
            f"[ForkliftRig] ABB Flexley F702 ready at {self.prim_path} | "
            f"Lift {self.spec.lift_force_n:.0f} N (max {self.lift_upper_m:.2f} m) | "
            f"Dynamic 4-way pallets: {len(self.pallets)}"
        )

    def _setup_keyboard(self) -> None:
        try:
            import carb
            import omni.appwindow

            app_win = omni.appwindow.get_default_app_window()
            if app_win is None:
                self._keyboard_enabled = False
                return
            keyboard = app_win.get_keyboard()
            if keyboard is None:
                self._keyboard_enabled = False
                return

            def _on_key(event, *args):
                if event.type in (carb.input.KeyboardEventType.KEY_PRESS, carb.input.KeyboardEventType.KEY_REPEAT):
                    self._pressed.add(event.input)
                elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
                    self._pressed.discard(event.input)
                return True

            input_iface = carb.input.acquire_input_interface()
            self._key_sub = input_iface.subscribe_to_keyboard_events(keyboard, _on_key)
            print(
                "[ForkliftRig] Keyboard Teleop active: UP/DOWN=전진/후진, LEFT/RIGHT=조향, "
                "I/K=포크 상/하, SPACE=정지, E=비상정지(E-Stop) 토글"
            )
        except Exception as exc:
            print(f"[ForkliftRig] Keyboard input unavailable ({exc}); ROS 2 command mode only.")
            self._keyboard_enabled = False

    def set_ros_cmd_vel(self, linear_x_mps: float, angular_z_radps: float, now_monotonic: Optional[float] = None) -> None:
        """Accept ROS 2 `/forklift_b/cmd_vel` (`geometry_msgs/Twist`) command."""
        self._ros_linear_mps = float(linear_x_mps)
        # Map Twist angular.z to rear steering swivel angle
        self._ros_steer_rad = max(-self.spec.steer_max_rad, min(self.spec.steer_max_rad, float(angular_z_radps)))
        self._ros_cmd_time = time.monotonic() if now_monotonic is None else float(now_monotonic)

    def set_ros_lift_target(self, target_height_m: float) -> None:
        """Accept ROS 2 `/forklift_b/lift_cmd` (`std_msgs/Float32`) target fork height in meters."""
        self._ros_lift_target_m = max(0.0, min(self.lift_upper_m, float(target_height_m)))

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
        """Execute 1 physics control step with full ISO 3691-4 / F702 / 3-Stage Decon safety enforcement."""
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        vel = self.forklift.get_linear_velocity()
        if vel is None:
            print("[ForkliftRig] Physics handle lost after Stop/Play; re-initializing articulation...")
            self.world.reset()
            self.initialize_after_reset()
            vel = np.zeros(3)

        measured_speed = float(np.linalg.norm(vel[:2]))
        xy, fork_heading_rad = self.get_world_xy_and_heading()
        fork_h = float(self.forklift.get_joint_positions()[self.lift_idx])
        lift_pos = self.lift_link.get_world_pose()[0]
        lift_xy = (float(lift_pos[0]), float(lift_pos[1]))

        for h in self.pallets:
            ppos = h.rigid_prim.get_world_pose()[0]
            h.spec.world_xyz = (float(ppos[0]), float(ppos[1]), float(ppos[2]))

        # Hybrid Input Arbiter (Keyboard Manual Override > Fresh ROS 2 Command > Failsafe Stop)
        req_lin = 0.0
        req_steer = 0.0
        req_lift_delta = 0.0
        req_lift_abs: Optional[float] = None
        is_teleop = False

        if self._keyboard_enabled:
            import carb

            K = carb.input.KeyboardInput
            e_down = K.E in self._pressed
            if e_down and not self._last_e_key_down:
                self.supervisor.set_estop(not self.supervisor.estop_latched, xy)
                state_txt = "ON (래칭 정지)" if self.supervisor.estop_latched else "OFF (해제)"
                print(f"[ForkliftRig][SAFETY] Software E-Stop -> {state_txt}")
            self._last_e_key_down = e_down

            any_key = bool({K.UP, K.DOWN, K.LEFT, K.RIGHT, K.I, K.K, K.SPACE} & self._pressed)
            if any_key:
                is_teleop = True
                self._ros_lift_target_m = None
                if K.SPACE in self._pressed:
                    req_lin = 0.0
                elif K.UP in self._pressed:
                    req_lin = self.spec.forward_teleop_max_mps
                elif K.DOWN in self._pressed:
                    req_lin = -self.spec.reverse_max_mps
                if K.LEFT in self._pressed:
                    req_steer = self.spec.steer_max_rad
                elif K.RIGHT in self._pressed:
                    req_steer = -self.spec.steer_max_rad
                if K.I in self._pressed:
                    req_lift_delta = self.spec.lift_rate_mps * dt
                elif K.K in self._pressed:
                    req_lift_delta = -self.spec.lift_rate_mps * dt

        if not is_teleop:
            now_m = time.monotonic()
            if (now_m - self._ros_cmd_time) <= self.spec.ros_cmd_timeout_sec:
                req_lin = self._ros_linear_mps
                req_steer = self._ros_steer_rad
            else:
                req_lin = 0.0
                req_steer = 0.0
            req_lift_abs = self._ros_lift_target_m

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
            requested_lift_delta_m=req_lift_delta,
            requested_lift_abs_m=req_lift_abs,
            is_teleop_override=is_teleop,
            pallets=[h.spec for h in self.pallets],
            door_ctrl=door_ctrl,
            patrol_carter_xy=patrol_carter_xy,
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
        if frame_idx > 0 and frame_idx % 60 == 0 and (is_teleop or cmd.lift_rejected_reason or cmd.protective_stop):
            eng = self.supervisor.last_engagement
            ins_txt = "삽입OK" if eng.inserted else "삽입부족"
            contamin_txt = "오염(제염필수)" if self.supervisor.contaminated_wheels else "청정"
            extra = f" | 거부:{cmd.lift_rejected_reason}" if cmd.lift_rejected_reason else ""
            if cmd.active_safety_flags:
                extra += f" | 안전:{','.join(cmd.active_safety_flags)}"
            print(
                f"[ForkliftB] 위치({xy[0]:.2f},{xy[1]:.2f}) | 속도 {measured_speed:.2f}/{cmd.speed_limit_mps:.2f} m/s | "
                f"포크 {fork_h:.2f}m | {eng.nearest_pallet_id} 거리 {eng.insert_dist_m:.2f}m({ins_txt}, {eng.payload_kg:.0f}kg) | "
                f"바퀴:{contamin_txt}{extra}"
            )
        return (cmd, status)
