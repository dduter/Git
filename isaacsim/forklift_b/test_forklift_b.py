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
from forklift_b.forklift_safety import FORK_CENTER_FROM_ORIGIN_M, ForkliftWaypointStep  # noqa: E402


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

    # 1. ISO 10218-2 Workcell Handoff Lock at Load A & ExitDock (15.95, 5.20)
    #    Load A 는 시설 설정에서 읽음 (2026-12-16 북쪽 4 m 확장 맵에서 (13.60, 22.45))
    la_x, la_y = map(float, cfg["pallet_zones"]["load_a"]["center_xy"])
    sup.step_safety(
        dt=0.1,
        forklift_xy=(la_x + 0.50, la_y),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=(la_x + 0.10, la_y),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert sup.handoff_interlock_arm1 is True
    assert sup.handoff_interlock_arm2 is False

    # 2. Clean Forklift B approaches CleanAutoDoor (27.60, 15.60) -> opens automatically
    sup.step_safety(
        dt=0.1,
        forklift_xy=(25.20, 15.60),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.18,
        lift_link_xy=(25.60, 15.60),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    door_ctrl.step(2.5)
    assert door_ctrl.doors["clean_auto_door"].is_open

    # Clears past X=32.1 -> CleanAutoDoor auto-closes
    sup.step_safety(
        dt=0.1,
        forklift_xy=(32.10, 15.60),
        fork_heading_rad=0.0,
        measured_speed_mps=0.30,
        current_fork_height_m=0.18,
        lift_link_xy=(32.50, 15.60),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.30,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    door_ctrl.step(2.5)
    assert door_ctrl.doors["clean_auto_door"].is_closed

    # 3. Forklift B enters Quarantine Storage Q1 (30.51, 3.00) -> wheels latched CONTAMINATED!
    sup.step_safety(
        dt=0.1,
        forklift_xy=(30.51, 3.00),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(30.90, 3.00),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.0,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert sup.contaminated_wheels is True

    # 4. Attempting to exit via CleanAutoDoor (29.30, 15.60) while contaminated -> HARD BLOCKED!
    cmd_blocked = sup.step_safety(
        dt=0.1,
        forklift_xy=(29.30, 15.60),
        fork_heading_rad=math.pi,  # Driving West toward CleanAutoDoor
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(28.90, 15.60),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert door_ctrl.doors["clean_auto_door"].target_open is False
    assert cmd_blocked.protective_stop is True
    assert "CONTAMINATED_CLEAN_DOOR_BLOCKED" in cmd_blocked.active_safety_flags

    # 5. Proper exit via QuarantineAutoDoor East Decon Pad (29.10, 3.60):
    #    Triggers 3-Stage Wheel Decon (WASH -> AIR_DRY -> RPM_VERIFY -> PASS) and holds vehicle stationary!
    cmd_decon = sup.step_safety(
        dt=0.1,
        forklift_xy=(29.10, 3.60),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.15,
        lift_link_xy=(28.70, 3.60),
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

    # Now drive West out of Quarantine into West Corridor (25.80, 3.60) -> wheel contamination CLEARED!
    cmd_cleared = sup.step_safety(
        dt=0.1,
        forklift_xy=(25.80, 3.60),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.25,
        current_fork_height_m=0.15,
        lift_link_xy=(25.40, 3.60),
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

        def SetInstanceable(self, _enabled):
            return True

        def GetReferences(self):
            return types.SimpleNamespace(
                AddReference=lambda *_a, **_kw: True,
                AddInternalReference=lambda _path: True,
            )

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
        RectLight=_define_cls("RectLight"),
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


def _kinematic_run(planner, start=(19.20, 10.20), heading=math.pi / 2.0, t_max=900.0):
    """Rear-steer bicycle model (forward +steer -> CCW, reverse -steer -> CCW, L = 1.4 m) with actuator lag."""
    x, y, h, v, d, t, dt = start[0], start[1], heading, 0.0, 0.0, 0.0, 0.05
    events = []
    while planner.is_busy and t < t_max:
        lin, st, _ = planner.compute_command(dt, (x, y), h, cruise_speed_mps=0.5, reverse_speed_mps=0.3, max_steer_rad=0.82)
        v += (lin - v) * min(1.0, dt / 0.25)
        d += (st - d) * min(1.0, dt / 0.15)
        h += v * math.tan(d) / 1.4 * dt
        x += v * math.cos(h) * dt
        y += v * math.sin(h) * dt
        t += dt
        events += planner.pop_events()
    return events, t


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
    assert any(abs(s.target_xy[0] - 29.10) < 0.01 and abs(s.target_xy[1] - 3.60) < 0.01 for s in steps_quar)
    planner.cancel()
    assert not planner.is_busy


def test_square_on_pallet_pocket_docking_geometry():
    """Forks must enter the pallet pocket along its axis: stop point = pallet - 1.44 m * u, run-in line on the axis."""
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    lb = tuple(cfg["pallet_zones"]["load_b"]["center_xy"])
    steps = planner._dock_steps(lb, 180.0, mode="PICK", event="PICK_DOCK_PALLET", meta={"grade": "B"})
    pre, run_in, lift, extract = steps
    assert run_in.line_origin_xy == pre.target_xy and run_in.dock_heading_deg == 180.0
    assert run_in.target_xy == pytest.approx((lb[0] + FORK_CENTER_FROM_ORIGIN_M, lb[1]))
    assert abs(pre.target_xy[1] - lb[1]) < 1e-9 and abs(run_in.target_xy[1] - lb[1]) < 1e-9, "run-in must lie on the pocket axis"
    assert lift.stationary and lift.on_arrive_event == "PICK_DOCK_PALLET" and lift.fork_height_m > run_in.fork_height_m
    assert extract.reverse and extract.line_origin_xy == run_in.target_xy
    drop = planner._dock_steps(lb, 180.0, mode="DROP", event="REFILL_DOCK_EMPTY")
    assert drop[2].stationary and drop[2].event_at_end and drop[2].fork_height_m < drop[1].fork_height_m


def test_forklift_communication_mission_queue_exchange_refill_and_overpack():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    r1 = planner.enqueue_mission_dict({"action": "EXCHANGE_CLEAN_PALLET", "dock": "LOAD_B", "target_zone": "B", "target_slot": 0})
    assert r1["ok"] is True and r1["status"] == "STARTED"
    assert "EXCHANGE_LOAD_B_TO_BAY_B_SLOT_0" in planner.active_mission_name
    r2 = planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "source_dock": "EXIT_DOCK", "target_zone": "Q1", "target_slot": 0})
    assert r2["ok"] is True and r2["status"] == "QUEUED" and r2["queued"] == 1
    ev_names = [s.on_arrive_event for s in planner.queue if s.on_arrive_event]
    assert ev_names == ["PICK_DOCK_PALLET", "DROP_AT_STORAGE"]

    events, _ = _kinematic_run(planner, t_max=1400.0)
    names = [e["event"] for e in events]
    assert names == ev_names + ["PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE"]
    for e in events:
        assert e.get("dock_aligned") is True, e
        assert abs(e["dock_heading_err_deg"]) <= 3.0 and abs(e["dock_lateral_m"]) <= 0.05
    assert planner.completed_missions[-2:] == ["EXCHANGE_LOAD_B_TO_BAY_B_SLOT_0", "DELIVER_OVERPACK_TO_Q1_SLOT_0"]
    final_by_dock = {(rec["mission"], rec["target"]): rec for rec in planner.dock_alignment_log}
    assert all(rec["aligned"] and rec["retry"] <= 1 for rec in final_by_dock.values())


def test_misaligned_arrival_backs_out_and_retries():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    lb = tuple(cfg["pallet_zones"]["load_b"]["center_xy"])
    planner.queue = planner._dock_steps(lb, 180.0, mode="PICK", event="PICK_DOCK_PALLET")[1:]
    stop = planner.queue[0].target_xy
    # Arrive at the stop point but rotated 10 deg -> must NOT emit the pick event, must insert back-out + retry
    planner.compute_command(0.05, stop, math.radians(170.0))
    assert planner.queue[0].reverse and planner.queue[1].dock_heading_deg == 180.0
    assert planner.pop_events() == [] and planner.dock_alignment_log[-1]["aligned"] is False


def test_rear_wheel_kingpin_polarity():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner.queue = [ForkliftWaypointStep((19.85, 16.25), fork_height_m=0.12)]
    lin_f, steer_f, _ = planner.compute_command(0.1, (18.0, 15.0), 0.0)
    assert lin_f > 0.0 and steer_f > 0.0
    planner.queue[0].reverse = True
    lin_r, steer_r, _ = planner.compute_command(0.1, (18.0, 15.0), math.pi)
    assert lin_r < 0.0 and steer_r < 0.0


def test_overpack_jobs_take_priority_without_interrupting_the_active_load():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.enqueue_mission_dict({"action": "EXCHANGE_CLEAN_PALLET", "dock": "LOAD_A"})
    active = list(planner.queue)
    planner.enqueue_mission_dict({"action": "EXCHANGE_CLEAN_PALLET", "dock": "LOAD_B"})
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_slot": 2})
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_slot": 3})
    assert planner.queue == active
    assert [job.get("target_slot") for job in planner.pending_missions] == [2, 3, None]


def test_overpack_backtracks_south_and_cannot_request_clean_door():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner.plan_deliver_sealed_overpack_mission()
    x, y = cfg["robots"]["forklift_b"]["home_xy"]
    assert planner.queue[0].reverse and planner.queue[0].target_xy[1] < y
    assert planner.compute_command(0.05, (x, y), math.pi / 2)[0] < 0

    doors = AutoDoorController(cfg)
    safety = ForkliftSafetySupervisor(cfg)
    hold, flags = safety.update_door_and_zone_interlocks(
        (26.1, 15.6), 0.0, 0.3, doors, allowed_gate="quarantine_auto_door"
    )
    assert hold and "WRONG_STORAGE_DOOR_APPROACH" in flags
    assert not doors.doors["clean_auto_door"].target_open
    hold, flags = safety.update_door_and_zone_interlocks(
        (26.1, 3.6), 0.0, 0.3, doors, allowed_gate="quarantine_auto_door"
    )
    assert hold and "WAIT_QUARANTINE_DOOR_OPENING" in flags
    assert doors.doors["quarantine_auto_door"].target_open


def test_overpack_departure_from_north_facing_home_aligns_at_exit_dock():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.plan_deliver_sealed_overpack_mission()
    events, _ = _kinematic_run(planner)
    assert [event["event"] for event in events] == ["PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE"]
    assert all(event["dock_aligned"] for event in events)
    assert planner.dock_alignment_log[-1]["aligned"]


def test_overpack_height_is_relative_to_physical_fork_top():
    from forklift_b.forklift_safety import OVERPACK_POCKET_TOP_M

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner.fork_top_at_zero_m = 0.239
    steps = planner.plan_deliver_sealed_overpack_mission()
    pickup = next(i for i, step in enumerate(steps) if step.on_arrive_event == "PICK_EXIT_OVERPACK")
    drop = next(step for step in steps if step.on_arrive_event == "DROP_AT_QUARANTINE")
    pocket_z = cfg["pallet_lanes"]["pallet_surface_z_m"] + OVERPACK_POCKET_TOP_M
    assert steps[pickup - 1].fork_height_m + planner.fork_top_at_zero_m == pytest.approx(pocket_z - 0.035)
    assert steps[pickup].fork_height_m + planner.fork_top_at_zero_m == pytest.approx(pocket_z + 0.065)
    assert drop.fork_height_m + planner.fork_top_at_zero_m == pytest.approx(OVERPACK_POCKET_TOP_M)


def test_overpack_docking_exhausted_retries_blocks_lift_and_event():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    steps = planner.plan_deliver_sealed_overpack_mission()
    pickup = next(i for i, step in enumerate(steps) if step.on_arrive_event == "PICK_EXIT_OVERPACK")
    planner.queue = steps[pickup - 1:]
    planner._dock_retries = 2
    step = planner.queue[0]
    for _ in range(40):
        linear, _, lift = planner.compute_command(0.1, step.target_xy, math.radians(160))
        assert linear == 0.0 and lift == step.fork_height_m
    assert "DOCK_ALIGNMENT_FAILED" in planner.dock_fault
    assert planner.pop_events() == []
