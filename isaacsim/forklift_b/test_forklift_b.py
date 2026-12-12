"""CPU Unit Tests for Forklift B (ABB Flexley Stack AMR F702) Physics, Safety & 3-Stage Wheel Decon.

Verifies without GPU / Isaac Sim / ROS 2:
1. ForkliftB local `-X` fork-forward coordinate frame conversions (`FORKLIFT_YAW_DEG = 90` -> `-Y` South).
2. ABB Flexley F702 manufacturer residual capacity table, 24,525 N lift effort, fork insertion sensor,
   and ISO 3691-4 stationary lift interlock.
3. ISO 3691-4 dynamic speed & stability clamps (loaded 0.50 m/s + cornering steer clamp, raised-mast
   0.15 / 0.05 m/s creep, Nova Carter AMR warning & protective stop, hydraulic E-Stop load hold).
4. ISO 10218-2 robot arm workcell handoff locks (`Load A/B` -> `ARM #1`, `ExitDock` -> `ARM #2`).
5. ISO 13849-1 PLd auto-door proximity + KORAD cross-contamination block on `CleanAutoDoor`
   + mandatory 60s 3-Stage Wheel Decon hold & release on `QuarantineAutoDoor`.
6. Mock-`pxr` 4-way corner-block dynamic pallet USD builder & `spawn_forklift_placeholder=False` non-collision.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
import types

import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[1]
SCENE_DIR = ISAACSIM_DIR / "scene"
for _p in (ISAACSIM_DIR, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.facility_builder import build_facility_scene  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from forklift_b import (  # noqa: E402
    ForkliftAutonomousPlanner,
    ForkliftSafetySpec,
    ForkliftSafetySupervisor,
    PalletTargetSpec,
    fork_heading_to_usd_yaw_deg,
    usd_yaw_to_fork_heading_rad,
)
from forklift_b.forklift_rig import build_4way_dynamic_pallet_usd  # noqa: E402


def test_forklift_coordinate_frame_conventions():
    # Teammate's original verify case: FORKLIFT_YAW_DEG = +90.0 points forks South (-Y = -90 deg)
    assert fork_heading_to_usd_yaw_deg(-90.0) == pytest.approx(90.0, abs=1e-6)
    assert math.degrees(usd_yaw_to_fork_heading_rad(math.radians(90.0))) == pytest.approx(-90.0, abs=1e-6)

    # Facility corridor home pose: forks facing North (+90 deg) -> usd_yaw = -90.0 deg
    assert fork_heading_to_usd_yaw_deg(90.0) == pytest.approx(-90.0, abs=1e-6)
    assert math.degrees(usd_yaw_to_fork_heading_rad(math.radians(-90.0))) == pytest.approx(90.0, abs=1e-6)

    # Round-trip across all cardinal & diagonal headings
    for deg in (-180.0, -135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0):
        usd_yaw = fork_heading_to_usd_yaw_deg(deg)
        recovered = math.degrees(usd_yaw_to_fork_heading_rad(math.radians(usd_yaw)))
        assert math.cos(math.radians(recovered - deg)) == pytest.approx(1.0, abs=1e-6)


def test_f702_capacity_curve_insertion_and_stationary_lift_interlocks(tmp_path):
    cfg = load_facility_config()
    sup = ForkliftSafetySupervisor(cfg, log_dir=tmp_path)
    assert sup.spec.lift_force_n == pytest.approx(2000.0 * 9.81 * 1.25, rel=1e-6)
    assert sup.spec.allowed_load_kg(1.5) == 2000.0
    assert sup.spec.allowed_load_kg(5.2) == 1183.0
    assert sup.spec.allowed_load_kg(7.5) == 564.0
    assert sup.spec.allowed_load_kg(9.0) == 0.0

    pallet = PalletTargetSpec(
        pallet_id="LoadA_GradeA_2x2",
        prim_path="/World/Robots/ForkliftPallets/LoadA_GradeA_2x2",
        kind="2x2_clean",
        grade="A",
        size_xy_m=1.30,
        total_mass_kg=748.0,
        base_z_m=0.0,
        world_xyz=(11.60, 13.70, 0.0),
    )

    # 1. Incomplete fork insertion (distance 1.15m > 0.78m) -> lift UP rejected!
    cmd_short = sup.step_safety(
        dt=0.1,
        forklift_xy=(10.2, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=(10.45, 13.70),  # 1.15m from pallet center
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.05,
        pallets=[pallet],
    )
    assert cmd_short.lift_position_m == 0.0
    assert "FORK_INSERTION_INCOMPLETE" in cmd_short.lift_rejected_reason
    assert "FORK_INSERTION_BLOCKED" in cmd_short.active_safety_flags

    # 2. Inserted (0.45m <= 0.78m) BUT rolling at 0.25 m/s -> ISO 3691-4 stationary lift interlock rejects pickup!
    cmd_moving = sup.step_safety(
        dt=0.1,
        forklift_xy=(11.0, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.25,
        current_fork_height_m=0.0,
        lift_link_xy=(11.15, 13.70),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.25,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.05,
        pallets=[pallet],
    )
    assert cmd_moving.lift_position_m == 0.0
    assert "MOVING_LIFT_PROHIBITED" in cmd_moving.lift_rejected_reason

    # 3. Inserted AND stationary -> lift succeeds!
    cmd_ok = sup.step_safety(
        dt=0.1,
        forklift_xy=(11.0, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=(11.15, 13.70),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.18,
        pallets=[pallet],
    )
    assert cmd_ok.lift_rejected_reason == ""
    assert cmd_ok.lift_position_m == pytest.approx(0.18, abs=1e-4)

    # 4. Overloaded pallet (2,150 kg > 2,000 kg rated) -> rejected!
    heavy_pallet = PalletTargetSpec(
        pallet_id="OverloadPallet",
        prim_path="/World/Overload",
        kind="2x2_clean",
        grade="A",
        size_xy_m=1.30,
        total_mass_kg=2150.0,
        base_z_m=0.0,
        world_xyz=(11.60, 13.70, 0.05),
    )
    cmd_ov = sup.step_safety(
        dt=0.1,
        forklift_xy=(11.0, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.18,
        lift_link_xy=(11.15, 13.70),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.10,
        pallets=[heavy_pallet],
    )
    assert "OVERLOAD" in cmd_ov.lift_rejected_reason
    assert "F702_RESIDUAL_CAPACITY_REJECTED" in cmd_ov.active_safety_flags
    assert (tmp_path / "forklift_audit.jsonl").is_file()


def test_iso3691_speed_envelopes_mast_creep_amr_laser_stop_and_estop():
    cfg = load_facility_config()
    sup = ForkliftSafetySupervisor(cfg)
    carried_pallet = PalletTargetSpec(
        pallet_id="LoadB_GradeB_2x2",
        prim_path="/World/Robots/ForkliftPallets/LoadB_GradeB_2x2",
        kind="2x2_clean",
        grade="B",
        size_xy_m=1.30,
        total_mass_kg=588.0,
        base_z_m=0.0,
        world_xyz=(16.60, 10.20, 0.12),  # Lifted 12 cm off floor in corridor
    )

    # 1. Carrying 588 kg radioactive batch in open corridor: autonomous 1.0 m/s request clamped to 0.50 m/s
    #    and steering clamped from 0.60 -> 0.35 rad when speed > 0.25 m/s
    sup.lift_target_m = 0.20
    cmd_loaded = sup.step_safety(
        dt=0.1,
        forklift_xy=(16.60, 9.50),
        fork_heading_rad=math.pi / 2.0,
        measured_speed_mps=0.35,
        current_fork_height_m=0.20,
        lift_link_xy=(16.60, 10.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=1.00,
        requested_steer_rad=0.60,
        requested_lift_delta_m=0.0,
        is_teleop_override=False,
        pallets=[carried_pallet],
    )
    assert cmd_loaded.speed_limit_mps == pytest.approx(0.50, abs=1e-4)
    assert cmd_loaded.target_linear_mps == pytest.approx(0.50, abs=1e-4)
    assert cmd_loaded.steer_position_rad == pytest.approx(0.35, abs=1e-4)

    # 2. Raised mast (0.60 m > 0.35 m) -> creep speed <= 0.15 m/s
    sup.lift_target_m = 0.60
    cmd_creep = sup.step_safety(
        dt=0.1,
        forklift_xy=(16.60, 9.50),
        fork_heading_rad=math.pi / 2.0,
        measured_speed_mps=0.10,
        current_fork_height_m=0.60,
        lift_link_xy=(16.60, 10.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.50,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
    )
    assert cmd_creep.speed_limit_mps == pytest.approx(0.15, abs=1e-4)
    assert "RAISED_MAST_CREEP_0.15MPS" in cmd_creep.active_safety_flags

    # 3. High mast (1.50 m > 1.20 m) -> high-lift creep <= 0.05 m/s
    sup.lift_target_m = 1.50
    cmd_high = sup.step_safety(
        dt=0.1,
        forklift_xy=(16.60, 9.50),
        fork_heading_rad=math.pi / 2.0,
        measured_speed_mps=0.02,
        current_fork_height_m=1.50,
        lift_link_xy=(16.60, 10.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.50,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
    )
    assert cmd_high.speed_limit_mps == pytest.approx(0.05, abs=1e-4)
    assert "HIGH_MAST_CREEP_0.05MPS" in cmd_high.active_safety_flags

    # 4. Nova Carter AMR within 1.20 m (<= 1.45 m protective field) -> immediate protective stop!
    sup.lift_target_m = 0.18
    cmd_amr = sup.step_safety(
        dt=0.1,
        forklift_xy=(24.0, 12.35),
        fork_heading_rad=0.0,
        measured_speed_mps=0.30,
        current_fork_height_m=0.18,
        lift_link_xy=(24.4, 12.35),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.50,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        patrol_carter_xy=(25.10, 12.35),
    )
    assert cmd_amr.protective_stop is True
    assert cmd_amr.wheel_velocity_radps == 0.0
    assert "ISO3691_AMR_PROTECTIVE_STOP" in cmd_amr.active_safety_flags

    # 5. Global E-Stop: wheel brake = 0.0 AND hydraulic mast holds at 0.18 m (never drops load!)
    sup.set_estop(True, (24.0, 12.35))
    cmd_estop = sup.step_safety(
        dt=0.1,
        forklift_xy=(24.0, 12.35),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.18,
        lift_link_xy=(24.4, 12.35),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.50,
        requested_steer_rad=0.3,
        requested_lift_delta_m=-0.10,
    )
    assert cmd_estop.protective_stop is True
    assert cmd_estop.wheel_velocity_radps == 0.0
    assert cmd_estop.lift_position_m == pytest.approx(0.18, abs=1e-4)


def test_auto_door_cross_contamination_block_and_3stage_wheel_decon_cycle():
    cfg = load_facility_config()
    door_ctrl = AutoDoorController(cfg, decon_time_scale=15.0)  # 60s spec -> 4.0s demo dwell
    sup = ForkliftSafetySupervisor(cfg)

    # 1. ISO 10218-2 Workcell Handoff Lock at Load A (13.55, 14.40) & ExitDock (15.95, 5.20)
    sup.step_safety(
        dt=0.1,
        forklift_xy=(14.10, 14.40),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=(13.70, 14.40),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert sup.handoff_interlock_arm1 is True
    assert sup.handoff_interlock_arm2 is False

    # 2. Clean Forklift B approaches CleanAutoDoor (23.00, 13.00) -> opens automatically
    sup.step_safety(
        dt=0.1,
        forklift_xy=(20.60, 13.00),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.18,
        lift_link_xy=(21.00, 13.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    door_ctrl.step(2.5)
    assert door_ctrl.doors["clean_auto_door"].is_open

    # Clears past X=27.5 -> CleanAutoDoor auto-closes
    sup.step_safety(
        dt=0.1,
        forklift_xy=(27.50, 13.00),
        fork_heading_rad=0.0,
        measured_speed_mps=0.30,
        current_fork_height_m=0.18,
        lift_link_xy=(27.90, 13.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.30,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    door_ctrl.step(2.5)
    assert door_ctrl.doors["clean_auto_door"].is_closed

    # 3. Forklift B enters Quarantine Storage Q1 (25.72, 2.50) -> wheels latched CONTAMINATED!
    sup.step_safety(
        dt=0.1,
        forklift_xy=(25.72, 2.50),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(26.10, 2.50),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert sup.contaminated_wheels is True

    # 4. Attempting to exit via CleanAutoDoor (24.70, 13.00) while contaminated -> HARD BLOCKED!
    cmd_blocked = sup.step_safety(
        dt=0.1,
        forklift_xy=(24.70, 13.00),
        fork_heading_rad=math.pi,  # Driving West toward CleanAutoDoor
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(24.30, 13.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert door_ctrl.doors["clean_auto_door"].target_open is False
    assert cmd_blocked.protective_stop is True
    assert "CONTAMINATED_CLEAN_DOOR_BLOCKED" in cmd_blocked.active_safety_flags

    # 5. Proper exit via QuarantineAutoDoor East Decon Pad (24.50, 3.00):
    #    Triggers 3-Stage Wheel Decon (WASH -> AIR_DRY -> RPM_VERIFY -> PASS) and holds vehicle stationary!
    cmd_decon = sup.step_safety(
        dt=0.1,
        forklift_xy=(24.50, 3.00),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.15,
        lift_link_xy=(24.10, 3.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    q_door = door_ctrl.doors["quarantine_auto_door"]
    assert cmd_decon.protective_stop is True
    assert sup.decon_hold_active is True
    assert q_door.decon_substage == "WASH"

    # Advance 4.1s (> 4.0s @ 15x = 60s plant spec) + 2.5s door slide open
    for _ in range(14):
        door_ctrl.step(0.5)
    assert q_door.is_open and q_door.decon_completed_pass is True

    # Now drive West out of Quarantine into West Corridor (21.20, 3.00) -> wheel contamination CLEARED!
    cmd_cleared = sup.step_safety(
        dt=0.1,
        forklift_xy=(21.20, 3.00),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.25,
        current_fork_height_m=0.15,
        lift_link_xy=(20.80, 3.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert sup.contaminated_wheels is False
    assert cmd_cleared.protective_stop is False


def test_4way_dynamic_pallet_usd_and_no_forklift_placeholder_overlap(monkeypatch):
    class _Attr:
        def __init__(self, val=None):
            self.val = val

        def Set(self, v):
            self.val = v
            return True

        def Get(self):
            return self.val

        def ConnectToSource(self, *_a):
            return True

        def SetTargets(self, targets):
            self.val = list(targets)
            return True

    class _Prim:
        def __init__(self, path: str, type_name: str = "Xform"):
            self.path = path
            self.type_name = type_name

        def GetPath(self):
            return self.path

        def GetPrim(self):
            return self

        def IsValid(self):
            return True

        def IsA(self, cls):
            return getattr(cls, "__name__", "") == self.type_name

        def HasAPI(self, _cls):
            return False

        def RemoveAPI(self, _cls):
            return None

        def GetReferences(self):
            return types.SimpleNamespace(AddReference=lambda *_a, **_kw: True)

    class _Stage:
        def __init__(self):
            self.prims = {}

        def DefinePrim(self, path: str, type_name: str = "Xform"):
            p = _Prim(str(path), type_name)
            self.prims[str(path)] = p
            return p

        def GetPrimAtPath(self, path: str):
            return self.prims.get(str(path)) or type("_Invalid", (), {"IsValid": lambda self: False})()

        def Traverse(self):
            return list(self.prims.values())

    class _Wrapper:
        def __init__(self, prim: _Prim):
            self._prim = prim
            self._inputs = {}

        def GetPrim(self):
            return self._prim

        def __getattr__(self, name: str):
            if name.startswith("Create") or name.startswith("Get"):
                return lambda *a, **_kw: _Attr(a[0] if a else None)
            if name.startswith("Add"):
                return lambda *_a, **_kw: _Attr()
            if name.startswith("Set") or name in ("ClearXformOpOrder", "Bind"):
                return lambda *_a, **_kw: None
            raise AttributeError(name)

    def _define_cls(tname: str):
        class _C(_Wrapper):
            __name__ = tname

            @classmethod
            def Define(cls, stg: _Stage, path: str):
                return cls(stg.DefinePrim(path, tname))

            @classmethod
            def Apply(cls, prim):
                return cls(prim if isinstance(prim, _Prim) else prim.GetPrim())

        return _C

    class _Shader(_Wrapper):
        @classmethod
        def Define(cls, stg: _Stage, path: str):
            return cls(stg.DefinePrim(path, "Shader"))

        def CreateInput(self, name: str, _vtype):
            a = _Attr()
            self._inputs[name] = a
            return a

        def GetInput(self, name: str):
            return self._inputs[name]

        def CreateOutput(self, *_a):
            return _Attr()

        def ConnectableAPI(self):
            return self

    class _Mat4:
        def SetLookAt(self, *_a):
            return self

        def GetInverse(self):
            return self

    pxr = types.ModuleType("pxr")
    pxr.Gf = types.SimpleNamespace(
        Vec2f=lambda *a: a,
        Vec3f=lambda *a: a,
        Vec3d=lambda *a: a,
        Vec4f=lambda *a: a,
        Quatf=lambda *a: a,
        Rotation=lambda axis, ang: types.SimpleNamespace(GetQuat=lambda: (axis, ang)),
        Matrix4d=_Mat4,
    )
    pxr.Sdf = types.SimpleNamespace(
        Path=str,
        AssetPath=str,
        ValueTypeNames=types.SimpleNamespace(
            Color3f="Color3f",
            Float="Float",
            Float2="Float2",
            Float3="Float3",
            Float4="Float4",
            Int="Int",
            String="String",
            Token="Token",
            Asset="Asset",
            Normal3f="Normal3f",
            TexCoord2fArray="TexCoord2fArray",
        ),
    )
    pxr.Vt = types.SimpleNamespace(IntArray=list, Vec2fArray=list, Vec3fArray=list)
    pxr.UsdGeom = types.SimpleNamespace(
        Tokens=types.SimpleNamespace(z="Z", guide="guide", none="none", rightHanded="rightHanded", faceVarying="faceVarying"),
        SetStageUpAxis=lambda *_a: None,
        SetStageMetersPerUnit=lambda *_a: None,
        Xform=_define_cls("Xform"),
        Scope=_define_cls("Scope"),
        Cube=_define_cls("Cube"),
        Cylinder=_define_cls("Cylinder"),
        Sphere=_define_cls("Sphere"),
        Mesh=_define_cls("Mesh"),
        Camera=_define_cls("Camera"),
        PointInstancer=_define_cls("PointInstancer"),
        Xformable=lambda obj: obj if isinstance(obj, _Wrapper) else _Wrapper(obj),
        Imageable=lambda obj: obj if isinstance(obj, _Wrapper) else _Wrapper(obj),
        PrimvarsAPI=lambda _obj: types.SimpleNamespace(CreatePrimvar=lambda *_a: _Attr()),
    )
    pxr.UsdPhysics = types.SimpleNamespace(
        Tokens=types.SimpleNamespace(boundingCube="boundingCube", convexHull="convexHull"),
        Scene=_define_cls("PhysicsScene"),
        CollisionAPI=_define_cls("CollisionAPI"),
        MeshCollisionAPI=_define_cls("MeshCollisionAPI"),
        RigidBodyAPI=_define_cls("RigidBodyAPI"),
        MassAPI=_define_cls("MassAPI"),
        Joint=_define_cls("Joint"),
        ArticulationRootAPI=_define_cls("ArticulationRootAPI"),
    )
    pxr.UsdShade = types.SimpleNamespace(
        Tokens=types.SimpleNamespace(weakerThanDescendants="weakerThanDescendants"),
        Material=_define_cls("Material"),
        Shader=_Shader,
        MaterialBindingAPI=_define_cls("MaterialBindingAPI"),
    )
    pxr.UsdLux = types.SimpleNamespace(
        DomeLight=_define_cls("DomeLight"),
        DistantLight=_define_cls("DistantLight"),
    )
    monkeypatch.setitem(sys.modules, "pxr", pxr)

    stage = _Stage()
    build_facility_scene(stage, include_teammate_robots=True, spawn_forklift_placeholder=False)
    assert "/World/Facility/TeammateRobots/ForkliftMockup" not in stage.prims

    deck_z = build_4way_dynamic_pallet_usd(stage, "/World/Robots/ForkliftPallets/LoadA", (13.55, 14.40), size_xy_m=1.36)
    assert deck_z == pytest.approx(0.31, abs=1e-6)
    assert "/World/Robots/ForkliftPallets/LoadA/deck" in stage.prims
    for idx in range(7):
        assert f"/World/Robots/ForkliftPallets/LoadA/top_slat_{idx}" in stage.prims
    for idx in range(4):
        assert f"/World/Robots/ForkliftPallets/LoadA/corner_block_{idx}" in stage.prims
    for side in ("sw", "nw", "se", "ne"):
        assert f"/World/Robots/ForkliftPallets/LoadA/corner_chock_{side}" in stage.prims
    # Old inner perimeter retention lips that overlapped 200L drum chimes MUST NOT exist
    for side in ("north", "south", "east", "west"):
        assert f"/World/Robots/ForkliftPallets/LoadA/lip_{side}" not in stage.prims


def test_autonomous_zero_sensor_forklift_planner_and_no_manual_teleop():
    # Per nuclear waste transport policy, manual/remote teleop is strictly prohibited on heavy drum carriers
    assert not (Path(__file__).resolve().parent / "forklift_teleop.py").exists()

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    assert not planner.is_busy

    steps_clean = planner.plan_corridor_to_bay_mission("B", 0)
    assert len(steps_clean) >= 5 and planner.is_busy
    lin, steer, lift_abs = planner.compute_command(0.1, (19.20, 10.20), math.pi / 2.0)
    assert lin > 0.0 and abs(steer) <= 0.55 and lift_abs == pytest.approx(0.18)

    steps_quar = planner.plan_corridor_to_bay_mission("Q1", 0)
    assert any(abs(s.target_xy[0] - 24.50) < 0.01 and abs(s.target_xy[1] - 3.00) < 0.01 for s in steps_quar)
    planner.cancel()
    assert not planner.is_busy


def test_forklift_communication_mission_queue_exchange_refill_and_overpack():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)

    r1 = planner.enqueue_mission_dict({"action": "EXCHANGE_CLEAN_PALLET", "dock": "LOAD_A", "target_zone": "A", "target_slot": 1})
    assert r1["ok"] is True and r1["status"] == "STARTED"
    assert "EXCHANGE_LOAD_A_TO_BAY_A_SLOT_1" in planner.active_mission_name

    # Second command while busy MUST queue cleanly in FIFO
    r2 = planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "source_dock": "EXIT_DOCK", "target_zone": "Q2", "target_slot": 2})
    assert r2["ok"] is True and r2["status"] == "QUEUED" and r2["queued"] == 1

    # Verify exact 3-step event sequence on EXCHANGE_CLEAN_PALLET (Buffer -> Empty Stack Refill FIRST -> Storage Bay)
    ev_names = [s.on_arrive_event for s in planner.queue if s.on_arrive_event]
    assert ev_names == [
        "PICK_DOCK_PALLET",
        "DROP_AT_BUFFER",
        "PICK_EMPTY_STACK",
        "REFILL_DOCK_EMPTY",
        "PICK_BUFFER_PALLET",
        "DROP_AT_STORAGE",
    ]

    # Step through completion of mission 1 -> verify mission 2 starts automatically from FIFO queue!
    while planner.queue and "EXCHANGE_LOAD_A" in planner.active_mission_name:
        target = planner.queue[0].target_xy
        planner.compute_command(0.6, target, 0.0)
    fired = [e["event"] for e in planner.pop_events()]
    assert "REFILL_DOCK_EMPTY" in fired and "DROP_AT_STORAGE" in fired
    assert "DELIVER_OVERPACK_TO_Q2_SLOT_2" in planner.active_mission_name

    # Hardware-verified kingpin polarity (`back_wheel_swivel` axis = -Z in ForkliftB USD):
    # Target to the LEFT (+Y when facing +X, yaw_err > 0) uses positive swivel in forward drive, negative in reverse.
    planner.cancel()
    planner.queue = [planner._refill_empty_substeps("B")[0]]  # (19.85, 16.25)
    lin_f, steer_f, _ = planner.compute_command(0.1, (18.0, 15.0), 0.0)
    assert lin_f > 0.0 and steer_f > 0.0
    planner.queue[0].reverse = True
    lin_r, steer_r, _ = planner.compute_command(0.1, (18.0, 15.0), math.pi)
    assert lin_r < 0.0 and steer_r < 0.0

