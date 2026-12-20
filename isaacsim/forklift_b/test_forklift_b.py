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
from unittest.mock import Mock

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
from forklift_b.forklift_rig import ForkliftRig, build_4way_dynamic_pallet_usd  # noqa: E402
from forklift_b.forklift_safety import FORK_CENTER_FROM_ORIGIN_M, ForkliftWaypointStep  # noqa: E402


def test_forklift_coordinate_frame_conventions():
    # ForkliftC's forks point along local +X, so USD yaw equals fork heading.
    assert fork_heading_to_usd_yaw_deg(-90.0) == pytest.approx(-90.0, abs=1e-6)
    assert math.degrees(usd_yaw_to_fork_heading_rad(math.radians(-90.0))) == pytest.approx(-90.0, abs=1e-6)

    assert fork_heading_to_usd_yaw_deg(90.0) == pytest.approx(90.0, abs=1e-6)
    assert math.degrees(usd_yaw_to_fork_heading_rad(math.radians(90.0))) == pytest.approx(90.0, abs=1e-6)

    # Round-trip across all cardinal & diagonal headings
    for deg in (-180.0, -135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0):
        usd_yaw = fork_heading_to_usd_yaw_deg(deg)
        recovered = math.degrees(usd_yaw_to_fork_heading_rad(math.radians(usd_yaw)))
        assert math.cos(math.radians(recovered - deg)) == pytest.approx(1.0, abs=1e-6)


def test_wheel_drive_reversal_is_rate_limited_and_cannot_wind_up(tmp_path):
    sup = ForkliftSafetySupervisor(load_facility_config(), log_dir=tmp_path)

    def drive(requested, measured=0.0):
        return sup.step_safety(
            dt=1.0 / 60.0,
            forklift_xy=(19.2, 10.2),
            fork_heading_rad=math.pi / 2,
            measured_speed_mps=abs(measured),
            measured_forward_speed_mps=measured,
            current_fork_height_m=0.0,
            lift_link_xy=(19.2, 10.7),
            lift_joint_upper_m=4.0,
            requested_linear_mps=requested,
            requested_steer_rad=0.0,
            requested_lift_delta_m=0.0,
        )

    for _ in range(120):
        forward = drive(0.34)
    assert -6.0 < forward.wheel_velocity_radps < -3.0

    previous = forward.wheel_velocity_radps
    reverse = drive(-0.28, measured=0.34)
    assert reverse.wheel_velocity_radps < 0.0
    assert reverse.wheel_velocity_radps - previous <= sup.spec.wheel_decel_max_radps2 / 60.0 + 1e-4
    for _ in range(120):
        reverse = drive(-0.28)
    assert 1.0 < reverse.wheel_velocity_radps < 5.0

    for _ in range(300):
        blocked = drive(0.34, measured=0.0)
    assert abs(blocked.wheel_velocity_radps) < 6.0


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

    # 1. The fork centre is still 1.15 m short of the pallet centre.
    cmd_short = sup.step_safety(
        dt=0.1,
        forklift_xy=(10.45 - FORK_CENTER_FROM_ORIGIN_M, 13.70),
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

    # 2. The forks are inserted, but the stationary lift interlock rejects pickup while rolling.
    cmd_moving = sup.step_safety(
        dt=0.1,
        forklift_xy=(11.44 - FORK_CENTER_FROM_ORIGIN_M, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.25,
        current_fork_height_m=0.0,
        lift_link_xy=(11.44, 13.70),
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
        forklift_xy=(11.44 - FORK_CENTER_FROM_ORIGIN_M, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=(11.44, 13.70),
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
        forklift_xy=(11.44 - FORK_CENTER_FROM_ORIGIN_M, 13.70),
        fork_heading_rad=0.0,
        measured_speed_mps=0.0,
        current_fork_height_m=0.18,
        lift_link_xy=(11.44, 13.70),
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
    #    and steering clamped from 0.60 -> 0.34 rad at 1.4 m/s (lateral acceleration v^2 tan(steer) / L <= 0.5 m/s^2)
    sup.lift_target_m = 0.20
    cmd_loaded = sup.step_safety(
        dt=0.1,
        forklift_xy=(16.60, 10.20 - FORK_CENTER_FROM_ORIGIN_M),
        fork_heading_rad=math.pi / 2.0,
        measured_speed_mps=1.40,
        current_fork_height_m=0.20,
        lift_link_xy=(16.60, 10.20),
        lift_joint_upper_m=4.0,
        requested_linear_mps=1.00,
        requested_steer_rad=0.60,
        requested_lift_delta_m=0.0,
        is_teleop_override=False,
        pallets=[carried_pallet],
    )
    assert cmd_loaded.speed_limit_mps == pytest.approx(0.50, abs=1e-4)
    assert cmd_loaded.target_linear_mps == pytest.approx(0.50, abs=1e-4)
    expected_cap = math.atan(sup.spec.loaded_corner_wheelbase_m * sup.spec.loaded_lateral_accel_max_mps2 / 1.40 ** 2)
    assert expected_cap == pytest.approx(0.34, abs=0.01)
    assert cmd_loaded.steer_position_rad == pytest.approx(expected_cap, abs=1e-4)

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
    # [한글] 좌표는 설정에서 읽는다 (1.2배 확대 + 북쪽 4 m 확장 지도)
    cx = float(cfg["facility"]["central_wall_x_m"])
    cy_clean = float(cfg["gates"]["clean_auto_door"]["center_xy"][1])
    cy_q = float(cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
    la = tuple(map(float, cfg["pallet_zones"]["load_a"]["center_xy"]))

    # 1. ISO 10218-2 Workcell Handoff Lock at Load A (13.55, 14.40) & ExitDock (15.95, 5.20)
    sup.step_safety(
        dt=0.1,
        forklift_xy=(la[0], la[1] - 1.45),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.0,
        lift_link_xy=la,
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
        forklift_xy=(cx - 3.0, cy_clean),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.18,
        lift_link_xy=(cx - 2.6, cy_clean),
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
        forklift_xy=(cx + 6.0, cy_clean),
        fork_heading_rad=0.0,
        measured_speed_mps=0.30,
        current_fork_height_m=0.18,
        lift_link_xy=(cx + 6.4, cy_clean),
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
        forklift_xy=(cx + 3.3, cy_q - 0.6),
        fork_heading_rad=0.0,
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(cx + 3.7, cy_q - 0.6),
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
        forklift_xy=(cx + 1.7, cy_clean),
        fork_heading_rad=math.pi,  # Driving West toward CleanAutoDoor
        measured_speed_mps=0.20,
        current_fork_height_m=0.15,
        lift_link_xy=(cx + 1.3, cy_clean),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    assert door_ctrl.doors["clean_auto_door"].target_open is False
    assert cmd_blocked.protective_stop is True
    assert "CONTAMINATED_CLEAN_DOOR_BLOCKED" in cmd_blocked.active_safety_flags

    # 5. Proper exit via QuarantineAutoDoor (wheel decon dwell is 0.0s in main config; waits for shielded door to slide open)
    cmd_decon = sup.step_safety(
        dt=0.1,
        forklift_xy=(cx + 1.5, cy_q),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.0,
        current_fork_height_m=0.15,
        lift_link_xy=(cx + 1.1, cy_q),
        lift_joint_upper_m=4.0,
        requested_linear_mps=0.40,
        requested_steer_rad=0.0,
        requested_lift_delta_m=0.0,
        door_ctrl=door_ctrl,
    )
    q_door = door_ctrl.doors["quarantine_auto_door"]
    assert cmd_decon.protective_stop is True
    assert sup.decon_hold_active is False
    assert q_door.decon_dwell_sec == 0.0
    assert q_door.target_open is True

    # Advance 2.5s for door slide open (no decon dwell)
    for _ in range(6):
        door_ctrl.step(0.5)
    assert q_door.is_open

    # Now drive West out of Quarantine into West Corridor (21.20, 3.00) -> wheel contamination CLEARED!
    cmd_cleared = sup.step_safety(
        dt=0.1,
        forklift_xy=(cx - 1.8, cy_q),
        fork_heading_rad=math.pi,
        measured_speed_mps=0.25,
        current_fork_height_m=0.15,
        lift_link_xy=(cx - 2.2, cy_q),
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
        RectLight=_define_cls("RectLight"),
    )
    monkeypatch.setitem(sys.modules, "pxr", pxr)

    stage = _Stage()
    build_facility_scene(stage, include_teammate_robots=True, spawn_forklift_placeholder=False)
    assert "/World/Facility/TeammateRobots/ForkliftMockup" not in stage.prims

    deck_z = build_4way_dynamic_pallet_usd(stage, "/World/Robots/ForkliftPallets/LoadA", (13.55, 14.40), size_xy_m=1.36)
    assert deck_z == pytest.approx(0.15, abs=1e-6)
    assert "/World/Robots/ForkliftPallets/LoadA/deck" in stage.prims
    assert "/World/Robots/ForkliftPallets/LoadA/steel_plate" in stage.prims
    for idx in range(2):
        assert f"/World/Robots/ForkliftPallets/LoadA/deck_rib_{idx}" in stage.prims
    for side in ("north", "south", "east", "west"):
        assert f"/World/Robots/ForkliftPallets/LoadA/rim_{side}" in stage.prims
    for idx in range(4):
        assert f"/World/Robots/ForkliftPallets/LoadA/corner_block_{idx}" in stage.prims
    for side in ("sw", "nw", "se", "ne"):
        assert f"/World/Robots/ForkliftPallets/LoadA/corner_chock_{side}" in stage.prims
    # Old inner perimeter retention lips that overlapped 200L drum chimes MUST NOT exist
    for side in ("north", "south", "east", "west"):
        assert f"/World/Robots/ForkliftPallets/LoadA/lip_{side}" not in stage.prims


# [한글] 기구학 시험의 차량 모델: 최대 조향 0.55 rad 에서 Isaac 실측 전진 호 반경(ARC_RADIUS_MEASURED_M = 2.26 m)이 나오는 축간거리.
#        1.652 m(이론 반경 2.69 m)로 시험하면 실제 지게차보다 크게 돌아 계획과 다른 경로를 검사하게 된다.
from forklift_b.forklift_safety import ARC_RADIUS_MEASURED_M  # noqa: E402

KIN_WHEELBASE_M = ARC_RADIUS_MEASURED_M * math.tan(0.55)


def _kinematic_run(planner, start=None, heading=None, t_max=900.0, *, check_quarantine_entry=False, lane_offset_m=0.0):
    """ForkliftC rear-steer bicycle model with the configured home pose and wheelbase."""
    fcfg = planner.cfg["robots"]["forklift_b"]
    if start is None:
        start = tuple(fcfg["home_xy"])
    if heading is None:
        heading = math.radians(fcfg["fork_heading_deg"])
    x, y, h, v, d, t, dt = start[0], start[1], heading, 0.0, 0.0, 0.0, 0.05
    events = []
    gate_x, gate_y = planner.cfg["gates"]["quarantine_auto_door"]["center_xy"]
    quarantine_entries = 0
    while planner.is_busy and t < t_max:
        lin, st, _ = planner.compute_command(dt, (x, y), h, cruise_speed_mps=0.5, reverse_speed_mps=0.3, max_steer_rad=0.55)
        v += (lin - v) * min(1.0, dt / 0.25)
        d += (st - d) * min(1.0, dt / 0.15)
        h += v * math.tan(d) / KIN_WHEELBASE_M * dt
        next_x = x + v * math.cos(h) * dt
        if check_quarantine_entry and x < gate_x <= next_x:
            assert abs(y - (gate_y + lane_offset_m)) < 0.15   # [한글] 오버팩 임무의 통과선은 문 중심보다 북쪽 0.2 m
            assert lin > 0.0 and math.cos(h) > math.cos(math.radians(5.0))
            quarantine_entries += 1
        x = next_x
        y += v * math.sin(h) * dt
        t += dt
        events += planner.pop_events()
        if check_quarantine_entry and x > gate_x:
            # Outer walls sit inside the facility bounds, so the south face is at y = thickness.
            south_face = float(planner.cfg["facility"]["shielding_wall_thickness_m"])
            assert y - 1.87 * abs(math.sin(h)) - 0.69 * abs(math.cos(h)) > south_face
    if check_quarantine_entry:
        assert quarantine_entries == 1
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
    pad = cfg["robots"]["forklift_b"]["decon_east_pad_xy"]                    # [한글] 격리문 동쪽 바퀴 제염 패드
    assert any(abs(s.target_xy[0] - pad[0]) < 0.01 and abs(s.target_xy[1] - pad[1]) < 0.01 for s in steps_quar)
    planner.cancel()
    assert not planner.is_busy


@pytest.mark.parametrize("through_post", [True, False])
def test_quarantine_portal_rejects_a_route_through_a_bollard(through_post):
    from facility.layout_spec import storage_door_bollards

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    bx, by = dict(storage_door_bollards(cfg, "quarantine_auto_door"))["EN"]
    entry_y = cfg["gates"]["quarantine_auto_door"]["center_xy"][1]
    start_x = bx + 2.02
    y = by if through_post else entry_y
    planner.queue = [ForkliftWaypointStep((bx - 1.0, y), reverse=True)]
    linear, _, _ = planner.compute_command(0.05, (start_x, y), 0.0)
    if through_post:
        assert linear == 0.0
    else:
        assert linear < 0.0


@pytest.mark.parametrize("bay", ["Q1", "Q2"])
def test_quarantine_inspection_finishes_through_the_portal(bay):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.plan_corridor_to_bay_mission(bay)
    _kinematic_run(planner, check_quarantine_entry=True)
    assert planner.completed_missions == [f"TRANSPORT_{bay}_0"]


def test_portal_guard_rejects_motion_into_the_wall_jamb_and_allows_escape():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner._carrying_overpack = True
    cx = float(cfg["facility"]["central_wall_x_m"])
    cy = float(cfg["gates"]["quarantine_auto_door"]["center_xy"][1])

    # Posts are clear here, but the front-right corner is near or already inside the south jamb.
    assert not planner._clears_quarantine_obstacles((cx - 2.8, cy - 0.8), 0.0, 0.3, 0.0)
    assert not planner._clears_quarantine_obstacles((cx - 2.6, cy - 0.8), 0.0, 0.3, 0.0)
    assert planner._clears_quarantine_obstacles((cx - 2.6, cy - 0.8), 0.0, -0.3, 0.0)
    assert planner._clears_quarantine_obstacles((cx - 2.6, cy), 0.0, 0.3, 0.0)


def test_portal_guard_allows_escape_from_bollard_margin():
    from facility.layout_spec import STORAGE_BOLLARD_RADIUS_M, storage_door_bollards
    from forklift_b.forklift_safety import FORKLIFT_FRONT_OVERHANG_M, PORTAL_MARGIN_M

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    bx, by = dict(storage_door_bollards(cfg, "quarantine_auto_door"))["WN"]
    xy = (bx - FORKLIFT_FRONT_OVERHANG_M - STORAGE_BOLLARD_RADIUS_M - PORTAL_MARGIN_M / 2, by)
    assert not planner._clears_quarantine_obstacles(xy, 0.0, 0.3, 0.0)
    assert planner._clears_quarantine_obstacles(xy, 0.0, -0.3, 0.0)


@pytest.mark.parametrize("excursion", [0.0, 0.22])
def test_alternating_blocked_legs_without_net_progress_raise_the_clearance_fault(monkeypatch, excursion):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.queue = [ForkliftWaypointStep((26.4, 5.5), line_origin_xy=(26.4, 3.5))]
    calls = []
    # Every other check fails, as when each direction only looks clear after reversing into the other.
    monkeypatch.setattr(planner, "_clears_quarantine_obstacles",
                        lambda *a: calls.append(a) or len(calls) % 2 == 0)

    for i in range(80):
        planner.compute_command(0.05, (26.4 + excursion * (i % 2), 3.0), 0.0)

    assert planner.dock_fault == "QUARANTINE_CLEARANCE_BLOCKED"


def test_clear_path_after_guard_contact_does_not_raise_a_clearance_fault(monkeypatch):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.queue = [ForkliftWaypointStep((28.0, 3.0))]
    obstacle = Mock(return_value=False)
    monkeypatch.setattr(planner, "_clears_quarantine_obstacles", obstacle)
    assert planner.compute_command(0.1, (26.0, 3.0), 0.0)[0] == 0.0
    obstacle.return_value = True
    for _ in range(40):
        assert planner.compute_command(0.1, (26.0, 3.0), 0.0)[0] > 0.0
    assert not planner.dock_fault


def test_kturn_cannot_reuse_the_same_clear_pose_as_progress(monkeypatch):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.queue = [ForkliftWaypointStep((26.4, 5.5), line_origin_xy=(26.4, 3.5))]
    monkeypatch.setattr(planner, "_clears_quarantine_obstacles",
                        lambda xy, heading, linear, steer: heading > 0.0)
    for _ in range(40):
        planner.compute_command(0.1, (26.4, 3.0), 0.0)
        planner.compute_command(0.1, (26.62, 3.0), math.radians(10.0))

    assert planner.dock_fault == "QUARANTINE_CLEARANCE_BLOCKED"


def test_overpack_turn_rejects_motion_into_the_south_wall():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.plan_deliver_sealed_overpack_mission()
    planner._carrying_overpack = True
    xy = (25.319, 2.406)
    heading = math.radians(136.6)

    assert not planner._clears_quarantine_obstacles(xy, heading, -0.28, 0.55)
    assert planner._clears_quarantine_obstacles(xy, heading, 0.34, -0.55)


@pytest.mark.parametrize("bay", ["Q1", "Q2"])
def test_quarantine_inspection_checks_south_wall(bay):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.plan_corridor_to_bay_mission(bay)
    xy = (28.0, 2.80)
    assert planner._clears_quarantine_obstacles(xy, math.pi / 2, 0.30, 0.0)
    assert not planner._clears_quarantine_obstacles(xy, math.pi / 2, -0.30, 0.0)


def test_insertion_sensor_accepts_overpack_at_the_dock_stop_point():
    """The sensor measures from the fork centre, not the chassis origin (1.46 m short of the pallet)."""
    from forklift_b.forklift_safety import OVERPACK_DOCK_STANDOFF_M, fork_center_xy

    pallet = PalletTargetSpec(
        pallet_id="exit", prim_path="/exit", kind="1x1_overpack", grade="OVERPACK", size_xy_m=1.14,
        total_mass_kg=750.0, base_z_m=0.25, world_xyz=(15.65, 5.20, 0.25),
    )
    supervisor = ForkliftSafetySupervisor(load_facility_config())
    origin = (15.65 + OVERPACK_DOCK_STANDOFF_M, 5.20)

    engaged = supervisor.evaluate_pallet_engagement(fork_center_xy(origin, math.pi), 0.24, [pallet])
    assert engaged.inserted and engaged.insert_dist_m == pytest.approx(0.02, abs=1e-3)   # 포크를 거의 끝까지 넣는다


@pytest.mark.parametrize("size, shortfall, lateral", [(1.14, 0.74, 0.75), (1.36, 0.84, 0.835)])
def test_insertion_sensor_rejects_shallow_and_lateral_passes(size, shortfall, lateral):
    from forklift_b.forklift_safety import fork_center_xy

    pallet = PalletTargetSpec("load", "/load", "", "", size, 750.0, world_xyz=(5.0, 5.0, 0.0))
    supervisor = ForkliftSafetySupervisor(load_facility_config())
    for dx, dy in ((-shortfall, 0.0), (0.0, lateral)):
        origin = (5.0 - FORK_CENTER_FROM_ORIGIN_M + dx, 5.0 + dy)
        engaged = supervisor.evaluate_pallet_engagement(fork_center_xy(origin, 0.0), 0.40, [pallet])
        assert not engaged.inserted
        assert not engaged.carrying_load
        assert engaged.payload_kg == 0.0


def test_square_on_pallet_pocket_docking_geometry():
    """Forks must enter the pallet pocket along its axis: stop point = pallet - 1.44 m * u, run-in line on the axis."""
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    lb = tuple(cfg["pallet_zones"]["load_b"]["center_xy"])
    steps = planner._dock_steps(lb, 180.0, mode="PICK", event="PICK_DOCK_PALLET", meta={"grade": "B"})
    pre, run_in, lift, extract = steps
    assert run_in.line_origin_xy == pre.target_xy and run_in.dock_heading_deg == 180.0
    from forklift_b.forklift_safety import LOAD_PICK_STANDOFF_M
    assert run_in.target_xy == pytest.approx((lb[0] + LOAD_PICK_STANDOFF_M, lb[1]))   # Load 팔레트(1.36 m)는 1.49 m
    assert abs(pre.target_xy[1] - lb[1]) < 1e-9 and abs(run_in.target_xy[1] - lb[1]) < 1e-9, "run-in must lie on the pocket axis"
    assert lift.stationary and lift.on_arrive_event == "PICK_DOCK_PALLET" and lift.fork_height_m > run_in.fork_height_m
    assert extract.reverse and extract.line_origin_xy == run_in.target_xy
    drop = planner._dock_steps(lb, 180.0, mode="DROP", event="REFILL_DOCK_EMPTY")
    assert drop[2].stationary and drop[2].event_at_end and drop[2].fork_height_m < drop[1].fork_height_m


def test_forklift_communication_mission_queue_direct_and_overpack():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    r1 = planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": "LOAD_B", "target_zone": "B", "target_slot": 0})
    assert r1["ok"] is True and r1["status"] == "STARTED"
    assert "DIRECT_LOAD_B_TO_BAY_B_SLOT_0" in planner.active_mission_name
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
    assert planner.completed_missions[-2:] == ["DIRECT_LOAD_B_TO_BAY_B_SLOT_0", "DELIVER_OVERPACK_TO_Q1_SLOT_0"]
    assert all(rec["aligned"] or (rec["mission"] == "DELIVER_OVERPACK_TO_Q1_SLOT_0" and rec["retry"] < 2)
               for rec in planner.dock_alignment_log)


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


def test_runin_offset_before_fork_contact_backs_out_and_retries():
    """K턴 정렬 뒤 진입선에서 45 cm 벗어난 채 포크가 팔레트에 닿기 전 -> 들어가지 않고 선을 따라 더 뒤로 빠졌다 다시 진입."""
    from forklift_b.forklift_safety import DOCK_RUNIN_BACKOUT_EXTRA_M, DOCK_RUNIN_STALL_SEC
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    la = tuple(cfg["pallet_zones"]["load_a"]["center_xy"])
    planner.queue = planner._dock_steps(la, 90.0, mode="PICK", event="PICK_DOCK_PALLET")[1:]
    run_in = planner.queue[0]
    stop, pre = run_in.target_xy, run_in.line_origin_xy
    planner.compute_command(0.05, (stop[0] - 0.45, stop[1] - 1.5), math.radians(90.0))
    assert planner.queue[0].reverse and planner.queue[1].dock_heading_deg == 90.0
    assert planner.queue[0].target_xy == pytest.approx((pre[0], pre[1] - DOCK_RUNIN_BACKOUT_EXTRA_M))
    assert planner.dock_alignment_log[-1]["runin_retry"] == "commit" and planner.pop_events() == []

    # 정렬된 채 들어가다 박혀 움직이지 못하면 (바퀴만 돔) 빠졌다가 다시 진입
    planner = ForkliftAutonomousPlanner(cfg)
    planner.queue = planner._dock_steps(la, 90.0, mode="PICK", event="PICK_DOCK_PALLET")[1:]
    planner._clears_quarantine_obstacles = lambda *a, **k: True   # 팔레트 앞 클리어런스 정지는 따로 검사
    stuck = (stop[0], stop[1] - 1.0)
    for _ in range(int(DOCK_RUNIN_STALL_SEC / 0.5) + 2):
        planner.compute_command(0.5, stuck, math.radians(90.0))
    assert planner.queue[0].reverse and planner.dock_alignment_log[-1]["runin_retry"] == "stall"


def test_loaded_arc_keeps_full_steer_at_corner_speed():
    """적재 호(문 앞 코너, Load 후진 호): 6배속에서도 LOADED_CORNER_SPEED_MPS 로 달리고, 감시기는 그 속도에서 최대 조향을 허용한다."""
    from forklift_b.forklift_safety import LOADED_CORNER_SPEED_MPS
    cfg = load_facility_config()
    sup = ForkliftSafetySupervisor(cfg)
    carried = PalletTargetSpec(
        pallet_id="LoadA_GradeA_2x2", prim_path="/World/Robots/ForkliftPallets/LoadA_GradeA_2x2", kind="2x2_clean",
        grade="A", size_xy_m=1.30, total_mass_kg=588.0, base_z_m=0.0, world_xyz=(16.60, 10.20, 0.12),
    )
    sup.lift_target_m = 0.20
    for _ in range(5):
        cmd = sup.step_safety(
            dt=0.1, forklift_xy=(16.60, 10.20 - FORK_CENTER_FROM_ORIGIN_M), fork_heading_rad=math.pi / 2.0,
            measured_speed_mps=LOADED_CORNER_SPEED_MPS + 0.25,   # 속도가 튀어도 (0.95 m/s) 최대 조향 유지
            current_fork_height_m=0.20, lift_link_xy=(16.60, 10.20), lift_joint_upper_m=4.0,
            requested_linear_mps=LOADED_CORNER_SPEED_MPS, requested_steer_rad=0.55, requested_lift_delta_m=0.0,
            is_teleop_override=False, pallets=[carried],
        )
    assert cmd.steer_position_rad == pytest.approx(0.55, abs=1e-4)

    planner = ForkliftAutonomousPlanner(cfg)
    planner.speed_scale = 6.0
    planner._carrying_pallet = True
    planner._clears_quarantine_obstacles = lambda *a, **k: True
    planner.queue = [ForkliftWaypointStep((13.6, 18.46), fork_height_m=0.18, reverse=True, turn_to_heading_deg=0.0)]
    lin, steer, _ = planner.compute_command(0.05, (13.6, 18.46), math.radians(90.0), cruise_speed_mps=0.5, reverse_speed_mps=0.3)
    assert lin == pytest.approx(-LOADED_CORNER_SPEED_MPS) and abs(steer) == pytest.approx(0.55)


@pytest.mark.parametrize("zone,slot", [("A", 2), ("B", 3)])
def test_front_row_stack_runs_in_straight_without_retry(zone, slot):
    """앞줄 2층: Isaac 처럼 회전 중심 축이 원점보다 0.26 m 앞인 차량(호가 바깥·앞에서 끝남)으로도
    들어올림 지점까지 재시도 없이 곧게 들어간다 (칸 축을 따라 먼저 후진해 직선을 늘림).
    후진 단계가 없으면 이 모델에서 진입 확인 재시도가 두 번 난다 (Isaac 2026-12-16: -9.1 deg/-0.22 m, -6.0 deg/-0.09 m)."""
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    res = planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": f"LOAD_{zone}", "target_zone": zone,
                                        "target_slot": slot, "stack": True})
    assert res["ok"]
    fcfg = cfg["robots"]["forklift_b"]
    lead = 0.26
    h = math.radians(fcfg["fork_heading_deg"])
    ax, ay = fcfg["home_xy"][0] + lead * math.cos(h), fcfg["home_xy"][1] + lead * math.sin(h)
    v = d = t = 0.0
    dt = 0.05
    events = []
    while planner.is_busy and t < 900.0 and not planner.dock_fault:
        origin = (ax - lead * math.cos(h), ay - lead * math.sin(h))
        lin, st, _ = planner.compute_command(dt, origin, h, cruise_speed_mps=0.5, reverse_speed_mps=0.3, max_steer_rad=0.55)
        v += (lin - v) * min(1.0, dt / 0.25)
        d += (st - d) * min(1.0, dt / 0.15)
        h += v * math.tan(d) / KIN_WHEELBASE_M * dt
        ax += v * math.cos(h) * dt
        ay += v * math.sin(h) * dt
        t += dt
        events += planner.pop_events()
    assert planner.dock_fault == ""
    drops = [e for e in events if e["event"] == "DROP_AT_STORAGE"]
    assert len(drops) == 1 and drops[0]["stack"] is True and drops[0]["slot_index"] == slot
    assert not any(r.get("runin_retry") or not r.get("aligned", True) for r in planner.dock_alignment_log), planner.dock_alignment_log


def test_rear_wheel_kingpin_polarity():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner.queue = [ForkliftWaypointStep((19.85, 16.25), fork_height_m=0.12)]
    lin_f, steer_f, _ = planner.compute_command(0.1, (18.0, 15.0), 0.0)
    assert lin_f > 0.0 and steer_f > 0.0
    planner.queue[0].reverse = True
    lin_r, steer_r, _ = planner.compute_command(0.1, (18.0, 15.0), math.pi)
    assert lin_r < 0.0 and steer_r < 0.0


def test_load_pallet_jobs_preempt_an_overpack_that_is_not_yet_picked_up():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_slot": 1})
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_slot": 2})
    res = planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": "LOAD_A"})
    planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": "LOAD_B"})
    assert res["status"] == "PREEMPTED_OVERPACK" and planner.active_mission_name.startswith("DIRECT_LOAD_A")
    assert [job.get("dock", job.get("target_slot")) for job in planner.pending_missions] == ["LOAD_B", 1, 2]


def test_overpack_already_lifted_is_not_preempted():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_slot": 1})
    pick = next(i for i, s in enumerate(planner.queue) if s.on_arrive_event == "PICK_EXIT_OVERPACK")
    planner.queue = planner.queue[pick:]
    res = planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": "LOAD_A"})
    assert res["status"] == "QUEUED" and planner.active_mission_name.startswith("DELIVER_OVERPACK")


def test_overpack_backtracks_south_and_cannot_request_clean_door():
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    planner.plan_deliver_sealed_overpack_mission()
    x, y = cfg["robots"]["forklift_b"]["home_xy"]
    # [한글] 북향 대기 위치에서 전진 오른쪽 호(북 -> 동)로 출발한다 (예전: 후진으로 남쪽 접근점)
    assert not planner.queue[0].reverse and planner.queue[0].turn_to_heading_deg == 0.0
    lin, steer, _ = planner.compute_command(0.05, (x, y), math.pi / 2)
    assert lin > 0 and steer < 0
    cx = float(cfg["facility"]["central_wall_x_m"])
    cy_clean = float(cfg["gates"]["clean_auto_door"]["center_xy"][1])
    cy_q = float(cfg["gates"]["quarantine_auto_door"]["center_xy"][1])

    doors = AutoDoorController(cfg)
    safety = ForkliftSafetySupervisor(cfg)
    hold, flags = safety.update_door_and_zone_interlocks(
        (cx - 1.5, cy_clean), 0.0, 0.3, doors, allowed_gate="quarantine_auto_door"
    )
    assert hold and "WRONG_STORAGE_DOOR_APPROACH" in flags
    assert not doors.doors["clean_auto_door"].target_open
    hold, flags = safety.update_door_and_zone_interlocks(
        (cx - 1.5, cy_q), 0.0, 0.3, doors, allowed_gate="quarantine_auto_door"
    )
    assert hold and "WAIT_QUARANTINE_DOOR_OPENING" in flags
    assert doors.doors["quarantine_auto_door"].target_open


@pytest.mark.parametrize(("bay", "slot"), [("Q1", 0), ("Q1", 1), ("Q2", 0), ("Q2", 1)])
def test_overpack_delivery_enters_quarantine_forward_and_returns(bay, slot):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.plan_deliver_sealed_overpack_mission(bay, slot)
    events, _ = _kinematic_run(planner, check_quarantine_entry=True, lane_offset_m=0.20)
    assert [event["event"] for event in events] == ["PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE"]
    assert all(event["dock_aligned"] for event in events)
    assert planner.completed_missions == [f"DELIVER_OVERPACK_TO_{bay}_SLOT_{slot}"]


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
    # 바닥(격리 칸)에 내려놓을 때 포크 윗면이 팔레트 구멍 윗면보다 아래로 내려가야 팔레트가 포크에서 빠진다
    assert drop.fork_height_m + planner.fork_top_at_zero_m == pytest.approx(OVERPACK_POCKET_TOP_M - 0.04)


@pytest.fixture
def cpu_forklift_rig(monkeypatch):
    from forklift_b.forklift_safety import FORK_TOP_ABOVE_LIFT_ORIGIN_M

    controller_path = "isaacsim.robot.wheeled_robots.controllers.ackermann_controller"
    drive_action = types.SimpleNamespace(joint_positions=(0.0, 0.0), joint_velocities=(0.0,) * 4)
    monkeypatch.setitem(sys.modules, controller_path, types.SimpleNamespace(
        AckermannController=Mock(return_value=Mock(forward=Mock(return_value=drive_action))),
    ))
    monkeypatch.setitem(sys.modules, "isaacsim.core.utils.types", types.SimpleNamespace(ArticulationAction=Mock()))
    monkeypatch.delenv("FORKLIFT_DIAGNOSTICS", raising=False)
    cfg = load_facility_config()
    rig = ForkliftRig.__new__(ForkliftRig)
    rig.prim_path = "/Forklift"
    rig.spec = ForkliftSafetySpec()
    rig.auto_planner = ForkliftAutonomousPlanner(cfg)
    rig.supervisor = ForkliftSafetySupervisor(cfg)
    rig.pallets = []
    rig.get_world_xy_and_heading = Mock(return_value=((20.0, 3.0), 0.0))
    rig.forklift = Mock()
    rig.forklift.get_dof_index.side_effect = range(7)
    rig.forklift.get_joint_positions.return_value = (0.0,) * 6 + (0.03,)
    rig.forklift.get_linear_velocity.return_value = (0.0, 0.0, 0.0)
    rig.forklift.dof_properties = {"lower": (0.0,) * 6 + (0.03,), "upper": (4.0,) * 7}
    rig.lift_link = Mock()
    rig.lift_link.get_world_pose.return_value = ((0.0, 0.0, 0.269 - FORK_TOP_ABOVE_LIFT_ORIGIN_M), None)
    rig.initialize_after_reset()
    return rig


_CX = float(load_facility_config()["facility"]["central_wall_x_m"])
_QY = float(load_facility_config()["gates"]["quarantine_auto_door"]["center_xy"][1])


@pytest.mark.parametrize("stop, xy, target_x", [            # [한글] 격리문(중앙벽 x, 문 y) 기준 상대 위치
    ("WAIT_QUARANTINE_DOOR_OPENING", (_CX - 1.5, _QY), _CX + 3.0),
    ("WHEEL_DECON_HOLD", (_CX + 1.5, _QY), _CX - 4.0),
    ("ISO3691_AMR_PROTECTIVE_STOP", (_CX + 3.0, _QY), _CX + 7.0),
    ("GLOBAL_ESTOP_ACTIVE", (_CX + 3.0, _QY), _CX + 7.0),
])
def test_clearance_timer_excludes_supervisor_stops(cpu_forklift_rig, monkeypatch, stop, xy, target_x):
    rig = cpu_forklift_rig
    planner = rig.auto_planner
    planner.queue = [ForkliftWaypointStep((target_x, xy[1]), reverse=target_x < xy[0])]
    rig.get_world_xy_and_heading.return_value = (xy, 0.0)
    obstacle = Mock(return_value=False)
    monkeypatch.setattr(planner, "_clears_quarantine_obstacles", obstacle)
    rig.step(0.1)
    assert planner._guard_stall_sec == pytest.approx(0.1)

    doors = AutoDoorController(planner.cfg) if "DOOR" in stop or "DECON" in stop or "ESTOP" in stop else None
    if stop == "GLOBAL_ESTOP_ACTIVE":
        doors.estop_active = True
    elif stop == "WHEEL_DECON_HOLD":
        doors.doors["quarantine_auto_door"].decon_dwell_sec = 4.0
    amr = (xy[0] + 0.5, xy[1]) if stop == "ISO3691_AMR_PROTECTIVE_STOP" else None
    for i in range(40):
        obstacle.return_value = i >= 5
        cmd, _ = rig.step(0.1, door_ctrl=doors, patrol_carter_xy=amr)
        assert cmd.protective_stop
        assert any(flag.startswith(stop) for flag in cmd.active_safety_flags)
    assert planner._guard_stall_sec == pytest.approx(0.1)
    assert not planner.dock_fault


def test_first_dispatch_uses_calibrated_lift_and_drop_can_reach_joint_floor(cpu_forklift_rig):
    from forklift_b.forklift_safety import OVERPACK_POCKET_TOP_M

    rig = cpu_forklift_rig
    planner = rig.auto_planner
    assert rig.handle_mission_json('{"action":"DELIVER_SEALED_OVERPACK","target_zone":"Q1"}')["ok"]
    assert planner.fork_top_at_zero_m == pytest.approx(0.239)
    pickup = next(i for i, step in enumerate(planner.queue) if step.on_arrive_event == "PICK_EXIT_OVERPACK")
    pocket_top = planner.cfg["pallet_lanes"]["pallet_surface_z_m"] + OVERPACK_POCKET_TOP_M
    assert planner.queue[pickup - 1].fork_height_m == pytest.approx(pocket_top - 0.239 - 0.035)
    drop = next(i for i, step in enumerate(planner.queue) if step.on_arrive_event == "DROP_AT_QUARANTINE")
    planner.queue = planner.queue[drop:]
    step = planner.queue[0]
    assert step.fork_height_m == pytest.approx(rig.lift_lower_m)
    rig.get_world_xy_and_heading.return_value = (step.target_xy, math.pi / 2.0)
    rig.step(2.7)
    assert [event["event"] for event in planner.pop_events()] == ["DROP_AT_QUARANTINE"]
    assert not planner.dock_fault


def test_estop_pauses_overpack_lift_timeout_and_resumes(cpu_forklift_rig):
    rig = cpu_forklift_rig
    planner = rig.auto_planner
    steps = planner.plan_deliver_sealed_overpack_mission()
    pick = next(i for i, step in enumerate(steps) if step.on_arrive_event == "PICK_EXIT_OVERPACK")
    step = steps[pick]
    planner.queue = steps[pick:]
    rig.get_world_xy_and_heading.return_value = (step.target_xy, math.pi)
    rig.step(1.0)
    doors = AutoDoorController(planner.cfg)
    doors.estop_active = True
    cmd, _ = rig.step(6.0, door_ctrl=doors)
    assert cmd.lift_rejected_reason == "GLOBAL_ESTOP_HYDRAULIC_LOCK"
    assert planner.queue[0] is step and planner.pop_events() == []
    assert not planner.dock_fault

    doors.estop_active = False
    rig.set_estop(False)
    rig.step(1.0, door_ctrl=doors)
    assert planner.queue[0] is step and not planner.dock_fault
    from forklift_b.forklift_safety import FORK_TOP_ABOVE_LIFT_ORIGIN_M

    lift_z = planner.fork_top_at_zero_m + step.fork_height_m - FORK_TOP_ABOVE_LIFT_ORIGIN_M
    rig.lift_link.get_world_pose.return_value = ((0.0, 0.0, lift_z), None)
    rig.step(1.0, door_ctrl=doors)
    assert planner.queue[0] is steps[pick + 1]
    assert [event["event"] for event in planner.pop_events()] == ["PICK_EXIT_OVERPACK"]


@pytest.mark.parametrize("event, height_error", [("PICK_EXIT_OVERPACK", -0.05), ("DROP_AT_QUARANTINE", 0.05)])
def test_overpack_stays_at_dock_until_measured_fork_height_is_reached(event, height_error):
    planner = ForkliftAutonomousPlanner(load_facility_config())
    steps = planner.plan_deliver_sealed_overpack_mission()
    index = next(i for i, step in enumerate(steps) if step.on_arrive_event == event)
    step = steps[index]
    planner.queue = steps[index:]
    target_top_z = planner.fork_top_at_zero_m + step.fork_height_m

    for _ in range(40):
        linear, _, _ = planner.compute_command(0.1, step.target_xy, 0.0, fork_top_z_m=target_top_z + height_error)
        assert linear == 0.0
    assert planner.queue[0] is step
    assert planner.pop_events() == []

    planner.compute_command(0.1, step.target_xy, 0.0, fork_top_z_m=target_top_z)
    assert planner.queue[0] is steps[index + 1]
    assert [e["event"] for e in planner.pop_events()] == [event]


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


def test_forklift_c_storage_runin_keeps_rear_tail_clear_of_walls():
    """ForkliftC's 1.87 m rear overhang must stay clear of the divider / outer wall at all storage slots."""
    from forklift_b.forklift_safety import FORKLIFT_REAR_OVERHANG_M, OVERPACK_DOCK_STANDOFF_M

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    fac = cfg["facility"]
    clean_wall_y = float(fac["storage_divider_y_m"]) + float(fac["storage_divider_thickness_m"]) / 2.0
    quar_wall_y = float(fac["bounds_m"]["y_min"]) + float(fac["shielding_wall_thickness_m"])

    for zone in ("A", "B", "Q1", "Q2"):
        standoff = OVERPACK_DOCK_STANDOFF_M if zone in ("Q1", "Q2") else FORK_CENTER_FROM_ORIGIN_M
        wall_y = quar_wall_y if zone in ("Q1", "Q2") else clean_wall_y
        for idx, slot in enumerate(cfg["storage_zones"][zone]["slots_xy"]):
            slot_xy = tuple(slot)
            stage_len, pre_align = planner._storage_dock_runin(zone, slot_xy, standoff)
            stop, stage = planner.dock_points(slot_xy, 90.0, stage_len, standoff)
            pre_y = stage[1] - pre_align
            tail_y = pre_y - FORKLIFT_REAR_OVERHANG_M
            assert tail_y >= wall_y + 0.25, f"{zone}[{idx}]: tail_y={tail_y:.3f} < wall={wall_y:.3f}+0.25"
            assert stop[1] - pre_y >= 1.10, f"{zone}[{idx}]: run-in too short ({stop[1] - pre_y:.3f}m)"


def test_estimate_pallet_dock_offset_from_rgb():
    import numpy as np
    from forklift_b.forklift_sensors import estimate_pallet_dock_offset_from_rgb

    dark = np.zeros((240, 320, 3), dtype=np.uint8)
    assert estimate_pallet_dock_offset_from_rgb(dark) is None

    centered = np.zeros((240, 320, 3), dtype=np.uint8)
    centered[120:200, 110:210] = (170, 130, 80)  # wood pallet centered horizontally
    dx, dy, dyaw = estimate_pallet_dock_offset_from_rgb(centered)
    assert dx == 0.0
    assert abs(dy) < 0.015
    assert abs(dyaw) < 0.01

    shifted_right = np.zeros((240, 320, 3), dtype=np.uint8)
    shifted_right[120:200, 190:260] = (170, 130, 80)  # pallet shifted right -> negative Y
    _, dy_r, dyaw_r = estimate_pallet_dock_offset_from_rgb(shifted_right)
    assert -0.08 <= dy_r < -0.02
    assert -0.04 <= dyaw_r < 0.0


def test_planner_dock_vision_offset_updates_runin_and_paired_steps():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    # 고정 위치 2x2 팔레트·저장 칸 도킹은 카메라 보정을 쓰지 않는다 (카메라 보정은 오버팩 출고 도크만)
    direct = planner.plan_direct_pallet_to_storage_mission(grade="A", target_zone="A", slot_index=0)
    assert all(not s.vision_correct for s in direct if s.dock_heading_deg is not None and s.line_origin_xy is not None)
    steps = planner._dock_steps((15.55, 5.20), 90.0, mode="PICK", event="PICK_EXIT_OVERPACK")
    runin_idx = next(
        i for i, s in enumerate(steps)
        if s.line_origin_xy is not None and not s.reverse and not s.stationary and s.dock_heading_deg is not None
    )
    planner.queue = steps[runin_idx:]
    runin_step = planner.queue[0]
    old_stop = runin_step.target_xy

    # Too far away -> should not trigger yet
    far_xy = (old_stop[0], old_stop[1] - 3.0)
    assert not planner.should_request_dock_vision(far_xy, trigger_dist_m=1.60)

    near_xy = (old_stop[0], old_stop[1] - 1.10)
    assert planner.should_request_dock_vision(near_xy, trigger_dist_m=1.60)

    assert planner.apply_dock_vision_offset(0.0, 0.04, 0.01, max_offset_m=0.08, max_yaw_rad=0.04)
    assert not planner.should_request_dock_vision(near_xy, trigger_dist_m=1.60)
    assert not planner.apply_dock_vision_offset(0.0, 0.02, 0.0)

    new_stop = planner.queue[0].target_xy
    assert new_stop != old_stop
    assert math.dist(old_stop, new_stop) == pytest.approx(0.04, abs=1e-6)
    assert planner.queue[1].target_xy == new_stop
    assert planner.queue[2].line_origin_xy == new_stop


def test_forklift_uses_forward_in_wide_corridor_and_reverse_only_when_needed():
    planner = ForkliftAutonomousPlanner(load_facility_config())

    overpack_steps = planner.plan_deliver_sealed_overpack_mission("Q1", 0)
    # [한글] 출고 도크 접근은 전진 호 3개(동 -> 남 -> 서)로 시작한다: 집기 전에는 후진이 없다
    pick_i = next(i for i, step in enumerate(overpack_steps) if step.on_arrive_event == "PICK_EXIT_OVERPACK")
    assert [step.reverse for step in overpack_steps[:pick_i]] == [False] * pick_i
    assert [step.turn_to_heading_deg for step in overpack_steps[:3] if step.turn_to_heading_deg is not None] == [0.0, -90.0]
    # 집은 뒤: 직선 후진 -> 후진 호(남향) -> 전진, 하차 뒤에는 들어온 길을 그대로 후진한다
    assert overpack_steps[pick_i + 1].reverse is True and overpack_steps[pick_i + 2].turn_to_heading_deg == -90.0
    drop_i = next(i for i, step in enumerate(overpack_steps) if step.on_arrive_event == "DROP_AT_QUARANTINE")
    assert overpack_steps[drop_i + 1].reverse is True

    quar_steps = planner.plan_corridor_to_bay_mission("Q1", 0)
    # Initial south backtrack from north-facing home is reverse; portal entry is forward; tight internal exit is reverse
    assert quar_steps[0].reverse is True
    assert quar_steps[1].reverse is False
    assert quar_steps[2].reverse is True


def _intake_storage_slots(cfg, zone):
    """[한글] 반입 라인 지게차 칸(conveyor_diverter/forklift_cell.storage_slots)이 고르는 청정 저장 칸: 모형 팔레트가 없는 앞줄 구획."""
    from conveyor_diverter.forklift_cell import storage_slots

    return storage_slots(cfg, zone)


@pytest.mark.parametrize("zone,slot,stack", [
    ("A", 0, False), ("A", 1, False), ("B", 0, False), ("B", 1, False),
    ("A", 0, True), ("A", 1, True), ("B", 0, True), ("B", 1, True),
])
def test_direct_load_b_mission_exits_storage_slot_without_kturn(zone, slot, stack):
    """[한글] 직행 미션(Load B -> 저장 칸): 들어온 길을 그대로 후진해 나온다 (직선 후진 -> 후진 호 -> 문 통과선 후진 ->
    후진 호 -> 대기 위치). 하차 뒤 전진<->후진 전환이 없고, 대기 위치에는 북향으로 선다. 임무 전체 전환은 3번 이하."""
    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    slot_xy = tuple(_intake_storage_slots(cfg, zone)[slot])
    res = planner.enqueue_mission_dict({"action": "DIRECT_TO_STORAGE", "dock": "LOAD_B", "target_zone": zone, "target_slot": slot,
                                        "slot_xy": list(slot_xy), "stack": stack})
    assert res["ok"]
    drop_i = next(i for i, s in enumerate(planner.queue) if s.on_arrive_event == "DROP_AT_STORAGE")
    exit_steps = planner.queue[drop_i + 1:]
    if stack:                                                                  # 2 층: 포크를 뺀 뒤 그 자리에서 포크를 내리는 단계
        exit_steps = exit_steps[2:]
    swings_east = planner._exit_swings_east(slot_xy)
    if swings_east:
        # [한글] 직선 후진 -> 후진 호로 서향 -> 문 통과선 직선 전진 -> 오른쪽 호로 북향 -> 대기 위치까지 후진
        assert [s.reverse for s in exit_steps] == [True, True, False, False, True]
        assert [s.turn_to_heading_deg for s in exit_steps if s.turn_to_heading_deg is not None] == [180.0, 90.0]
    else:
        assert [s.reverse for s in exit_steps] == [True] * 5                  # 하차 뒤는 전부 후진 (들어온 길 그대로)
        assert [s.turn_to_heading_deg for s in exit_steps if s.turn_to_heading_deg is not None] == [0.0, 90.0]

    fcfg = cfg["robots"]["forklift_b"]
    x, y = map(float, fcfg["home_xy"])
    h = math.radians(float(fcfg["fork_heading_deg"]))
    v = d = t = 0.0
    dt = 0.05
    flips, sign = 0, 0
    events = []
    divider_face = float(cfg["facility"]["storage_divider_y_m"]) + float(cfg["facility"]["storage_divider_thickness_m"]) / 2.0
    central_east = float(cfg["facility"]["central_wall_x_m"]) + float(cfg["facility"]["central_wall_thickness_m"]) / 2.0
    min_divider_gap = math.inf
    exit_flips = None
    while planner.is_busy and t < 600.0:
        lin, st, _ = planner.compute_command(dt, (x, y), h, cruise_speed_mps=0.5, reverse_speed_mps=0.3, max_steer_rad=0.55)
        v += (lin - v) * min(1.0, dt / 0.25)
        d += (st - d) * min(1.0, dt / 0.15)
        h += v * math.tan(d) / KIN_WHEELBASE_M * dt
        x += v * math.cos(h) * dt
        y += v * math.sin(h) * dt
        t += dt
        s = (lin > 0) - (lin < 0)
        if s and s != sign:
            flips += 1
            sign = s
        new_events = [e["event"] for e in planner.pop_events()]
        if "DROP_AT_STORAGE" in new_events:
            exit_flips = flips
        events += new_events
        if x > central_east:
            c, sn = math.cos(h), math.sin(h)
            for a in (-1.87, 1.87):
                for b in (-0.69, 0.69):
                    min_divider_gap = min(min_divider_gap, y + a * sn + b * c - divider_face)
    assert not planner.is_busy, f"mission did not finish (t={t:.0f}s)"
    assert events == ["PICK_DOCK_PALLET", "DROP_AT_STORAGE"]
    docks = [e for e in planner.dock_alignment_log if "heading_err_deg" in e]
    # 팔레트 도킹은 1.5 deg 이내여야 함: 넘으면 물러나 다시 진입할 수 있다 (마지막 시도는 정렬)
    assert docks and docks[-1]["aligned"] and all(e["retry"] <= 1 for e in docks)
    assert min_divider_gap > 0.30
    extra = 2 if stack else 0                                                  # 2 층: 진입 전 곧게 후진해 직선을 늘리는 앞줄 칸
    if swings_east:
        assert exit_flips is not None and flips - exit_flips == 3              # 후진 -> 전진(문 통과) -> 후진(대기 위치)
        assert flips - 1 <= 5 + extra
    else:
        assert exit_flips is not None and flips - exit_flips == 1              # 하차 뒤 전환은 빼내려 후진을 시작하는 1번뿐
        assert flips - 1 <= 3 + extra                                         # 첫 전진을 빼고 전환 3번 이하
    assert abs(math.degrees(_wrap_pi_test(h)) - 90.0) < 5.0                    # 대기 위치에 북향으로 선다
    assert math.dist((x, y), tuple(fcfg["home_xy"])) < 0.5


def _wrap_pi_test(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------------------------------------- 여유거리 검사
def test_clearance_map_sees_walls_posts_pallets_arm_base_and_roller_bed():
    from forklift_b.forklift_clearance import CLEARANCE_MIN_M, ClearanceMap
    from forklift_b.forklift_safety import FORKLIFT_FRONT_OVERHANG_M, FORKLIFT_HALF_WIDTH_M, FORKLIFT_REAR_OVERHANG_M

    cfg = load_facility_config()
    cmap = ClearanceMap(cfg, rear_m=FORKLIFT_REAR_OVERHANG_M, half_width_m=FORKLIFT_HALF_WIDTH_M)
    front = FORKLIFT_FRONT_OVERHANG_M
    assert cmap.gap((20.0, 8.0), 0.0, front)[0] > 1.0                                  # 홀 한가운데는 넉넉하다
    assert cmap.gap((20.0, 1.0), math.pi / 2, front)[1].startswith("SouthWall")         # 남쪽 벽
    cx, dy = cfg["facility"]["central_wall_x_m"], cfg["gates"]["clean_auto_door"]["center_xy"][1]
    assert cmap.gap((cx - 0.5, dy + 2.0), 0.0, front)[1].startswith("CentralWall")      # 중앙벽
    arm1 = cfg["cells"]["kuka_1_sorter"]["base_xyz"]
    assert any(name == "ARM1_Pedestal" for name, _, _ in cmap.circles)
    assert cmap.gap((arm1[0], arm1[1] - 1.0), math.pi / 2, front, exempt={("load", "A"), ("load", "B")})[0] < 0.0   # 받침대와 겹침
    assert {"EmptyPalletStack", "PalletSupplyBelt", "IntakeMainline"} <= {name for name, _ in cmap.boxes}
    from forklift_b.forklift_safety import OVERPACK_DOCK_STANDOFF_M

    ex, ey = cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]
    assert cmap.gap((ex + OVERPACK_DOCK_STANDOFF_M, ey), math.pi, front)[0] > CLEARANCE_MIN_M   # 도크 정지 위치는 베드와 떨어져 있다
    lb = cfg["pallet_zones"]["load_b"]["center_xy"]
    assert cmap.gap((lb[0], lb[1] - 2.0), math.pi / 2, front)[0] < 0.0                  # Load B 팔레트와 겹침
    assert cmap.gap((lb[0], lb[1] - 2.0), math.pi / 2, front, exempt={("load", "B")})[0] > 0.0   # 임무 대상이면 제외
    cmap.set_pallet(("slot", "A", 0), (30.51, 21.02), 1.36, "Stored")
    assert cmap.gap((30.51, 19.5), math.pi / 2, front)[1] == "Stored"                   # 이미 놓은 저장 팔레트


def test_alignment_leg_is_as_long_as_the_free_space_allows():
    planner = ForkliftAutonomousPlanner(load_facility_config())
    open_floor = planner._leg_length((20.0, 8.0), math.pi / 2, 1, 1.0)
    assert open_floor == pytest.approx(1.80)                                            # 열린 곳은 최대 길이
    near_wall = planner._leg_length((20.0, 2.6), -math.pi / 2, 1, 1.0)                 # 남쪽 벽을 향해 전진
    assert 0.30 <= near_wall < open_floor


@pytest.mark.parametrize("action,zone,slot,dock", [
    ("DIRECT_TO_STORAGE", "A", 0, "LOAD_B"), ("DIRECT_TO_STORAGE", "B", 0, "LOAD_A"),
    ("DELIVER_SEALED_OVERPACK", "Q1", 1, None), ("DELIVER_SEALED_OVERPACK", "Q2", 1, None),
])
def test_missions_keep_clearance_and_do_not_block(action, zone, slot, dock):
    from forklift_b.forklift_clearance import CLEARANCE_MIN_M

    cfg = load_facility_config()
    planner = ForkliftAutonomousPlanner(cfg)
    cmd = {"action": action, "target_zone": zone, "target_slot": slot}
    if dock:
        cmd["dock"] = dock
    planner.enqueue_mission_dict(cmd)
    x, y = cfg["robots"]["forklift_b"]["home_xy"]
    h, v, d, t, dt = math.radians(90.0), 0.0, 0.0, 0.0, 0.05
    worst = math.inf
    while planner.is_busy and t < 600.0:
        lin, st, _ = planner.compute_command(dt, (x, y), h, cruise_speed_mps=0.5, reverse_speed_mps=0.3, max_steer_rad=0.55)
        v += (lin - v) * min(1.0, dt / 0.25)
        d += (st - d) * min(1.0, dt / 0.15)
        h += v * math.tan(d) / KIN_WHEELBASE_M * dt
        x += v * math.cos(h) * dt
        y += v * math.sin(h) * dt
        t += dt
        planner.pop_events()
        assert not planner.dock_fault, planner.dock_fault
        worst = min(worst, planner.clearance_gap((x, y), h)[0])
    assert not planner.is_busy
    assert worst >= CLEARANCE_MIN_M, f"minimum clearance {worst:.2f} m"


def test_overpack_turn_after_load_a_and_b():
    """[한글] Load A, B 를 한 번씩 옮긴 뒤에는 출구 도크 오버팩 한 번이 Load 보다 먼저다 (그 전에는 Load 우선)."""
    cfg = load_facility_config()
    load_a = {"action": "DIRECT_TO_STORAGE", "dock": "LOAD_A", "target_zone": "A", "target_slot": 1}
    overpack = {"action": "DELIVER_SEALED_OVERPACK", "source_dock": "EXIT_DOCK", "target_zone": "Q1", "target_slot": 0}

    planner = ForkliftAutonomousPlanner(cfg)
    assert not planner.overpack_turn
    assert planner.enqueue_mission_dict(overpack)["status"] == "STARTED"
    assert planner.enqueue_mission_dict(load_a)["status"] == "PREEMPTED_OVERPACK"   # 기존: Load 가 오버팩을 미룬다

    planner = ForkliftAutonomousPlanner(cfg)
    planner._loads_since_overpack = {"A", "B"}
    assert planner.overpack_turn
    assert planner.enqueue_mission_dict(overpack)["status"] == "STARTED"
    assert planner.enqueue_mission_dict(load_a)["status"] == "QUEUED"               # 오버팩 차례: 미루지 않는다

    planner = ForkliftAutonomousPlanner(cfg)
    planner._loads_since_overpack = {"A", "B"}
    planner.pending_missions = [dict(load_a), dict(overpack)]
    assert planner._next_pending()["action"] == "DELIVER_SEALED_OVERPACK"
    planner._emit(ForkliftWaypointStep((0.0, 0.0), on_arrive_event="PICK_EXIT_OVERPACK"))
    assert not planner.overpack_turn                                                 # 오버팩을 실으면 다시 Load 우선


@pytest.mark.parametrize("slot_xy", [(33.2, 6.2), (40.4, 6.2)])
def test_front_row_quarantine_drop_never_drives_back_into_the_drop(slot_xy):
    """격리 앞줄: K턴으로 내려놓을 자리 앞에서 북향, 내려놓은 뒤에는 그 자리보다 북쪽으로 가지 않는다
    (예전: 호 끝 y 6.06 으로 '후진' 해 방금 놓은 오버팩을 뚫고 지나감, 2026-12-17)."""
    from forklift_b.forklift_safety import OVERPACK_DOCK_STANDOFF_M

    planner = ForkliftAutonomousPlanner(load_facility_config())
    planner.enqueue_mission_dict({"action": "DELIVER_SEALED_OVERPACK", "target_zone": "Q1", "target_slot": 4, "slot_xy": list(slot_xy)})
    steps = planner.queue
    drop = next(i for i, s in enumerate(steps) if s.on_arrive_event == "DROP_AT_QUARANTINE")
    stop_y = slot_xy[1] - OVERPACK_DOCK_STANDOFF_M
    assert steps[drop].target_xy[1] == pytest.approx(stop_y, abs=0.02)
    before = [s for s in steps[:drop] if s.turn_to_heading_deg is not None][-1]
    assert before.turn_to_heading_deg == 90.0                            # 마지막 호가 북향으로 끝남
    after = steps[drop + 1:]
    door = next(i for i, s in enumerate(after) if s.reverse and s.line_origin_xy is not None)
    assert all(s.target_xy[1] <= stop_y + 0.01 for s in after[:door + 1])


def test_ride_metrics_flat_ride_stays_below_limits():
    """평지 정속 주행은 기울기 0, 충격 0 에 가깝다 (허용 8 도 · 2 g)."""
    from forklift_b.ride_metrics import RideMetrics

    ride = RideMetrics(speed_scale=1.0)
    out = {}
    for _ in range(60):
        out = ride.update(1 / 60, (1.0, 0.0, 0.0, 0.0), (0.8, 0.0, 0.0))
    assert out["tilt_deg"] == pytest.approx(0.0, abs=0.01)
    assert out["impact_g"] < 0.05


def test_ride_metrics_tilt_and_impact_spike_are_reported_then_released():
    """12 도 기울기와 속도 급변(부딪힘) 은 최대값으로 붙들렸다가 hold_s 뒤 풀린다."""
    from forklift_b.ride_metrics import RideMetrics, tilt_deg_from_quat

    half = math.radians(12.0) / 2.0
    tilted = (math.cos(half), math.sin(half), 0.0, 0.0)               # x 축 12 도 롤
    assert tilt_deg_from_quat(tilted) == pytest.approx(12.0, abs=0.01)

    ride = RideMetrics(speed_scale=1.0, hold_s=1.0)
    for _ in range(30):
        ride.update(1 / 60, (1.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    for _ in range(6):                                                # 0.1 초 안에 1 m/s -> 0 (약 1 g 이상)
        spike = ride.update(1 / 60, tilted, (0.0, 0.0, 0.0))
    assert spike["tilt_deg"] == pytest.approx(12.0, abs=0.01)
    assert spike["impact_g"] > 0.9
    for _ in range(90):
        after = ride.update(1 / 60, (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert after["tilt_deg"] == pytest.approx(0.0, abs=0.01) and after["impact_g"] < 0.05


def test_ride_metrics_speed_scale_normalizes_acceleration():
    """배속 2.5 의 같은 속도 변화는 실제 시간 기준으로 6.25 배 작게 환산된다."""
    from forklift_b.ride_metrics import RideMetrics

    def spike(scale):
        ride = RideMetrics(speed_scale=scale)
        for _ in range(30):
            ride.update(1 / 60, None, (2.0, 0.0, 0.0))
        for _ in range(6):
            out = ride.update(1 / 60, None, (0.0, 0.0, 0.0))
        return out["impact_g"]

    assert spike(1.0) / spike(2.5) == pytest.approx(6.25, rel=0.02)
