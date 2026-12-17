"""팔레타이저의 설정 · 자리 장부 · 등급 고르기 (Isaac Sim 없이)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))
sys.path.insert(0, str(SCENE_DIR.parent))

from conveyor_diverter import diverter as dv  # noqa: E402
from conveyor_diverter import palletizer as pz  # noqa: E402


def test_spec_follows_the_facility():
    spec = pz.load_spec()
    assert spec.enabled and set(spec.pallets) == set(pz.GRADES)
    facility = yaml.safe_load(pz.FACILITY_CONFIG.read_text(encoding="utf-8"))
    # 로봇이 집는 자리 = 끝 구간 정지가 드럼을 세우는 자리 (시설 설정의 픽업 지점)
    line = dv.load_specs()[0]
    stop = line.world_xy(line.end_stop.stop_center, 0.0)
    assert stop == pytest.approx(facility["cells"]["kuka_1_sorter"]["pickup_xy"], abs=0.01)
    assert spec.deck_top_z == pytest.approx(0.16) and spec.deck_size[2] <= spec.deck_top_z
    assert pz.load_spec(enabled=False).enabled is False


def test_spec_rejects_bad_values(tmp_path):
    cfg = yaml.safe_load(pz.CONFIG.read_text(encoding="utf-8"))
    for key, value in (("max_attempts", 0), ("min_lift_m", 0.0), ("deck_top_z_m", 0.05),
                       ("place_precise_tolerance_m", 0.0), ("place_precise_tolerance_m", 0.09)):
        bad = dict(cfg, palletizer=dict(cfg["palletizer"], **{key: value}))
        path = tmp_path / f"{key}.yaml"
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        with pytest.raises(ValueError):
            pz.load_spec(path)
    bad = dict(cfg, palletizer=dict(cfg["palletizer"], pallets={"A": "/World/A"}))
    path = tmp_path / "pallets.yaml"
    path.write_text(yaml.safe_dump(bad), encoding="utf-8")
    with pytest.raises(ValueError):
        pz.load_spec(path)


def test_precise_place_tolerance_is_15_mm_and_inside_the_drum_gap():
    """정밀 놓기 기준 ±15 mm (2026-12-17 결정): 옆 드럼과의 틈 (자리 간격 - 드럼 지름) 의 절반보다 작아야
    이웃한 두 드럼이 서로 쪽으로 기준만큼 어긋나도 닿지 않는다. 놓친 것으로 보는 place_tolerance 보다는 작다."""
    spec = pz.load_spec()
    assert spec.place_precise_tolerance == pytest.approx(0.015)
    assert spec.place_precise_tolerance < spec.place_tolerance
    containers = yaml.safe_load((SCENE_DIR / "facility" / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))["containers"]
    offsets = containers["pallet"]["slot_offsets_2x2_m"]
    pitch = abs(offsets[1][0] - offsets[0][0])
    diameter = containers["drum_200l"]["outer_diameter_m"]
    assert 2.0 * spec.place_precise_tolerance < pitch - diameter


def test_every_slot_is_reachable_with_the_heaviest_drum():
    from fanuc_m900ib700e import facility_arm_controller as fac
    from intake_inspection import drum_mix

    spec, line = pz.load_spec(), dv.load_specs()[0]
    planner = fac.DualFanucSafetyPlanner(yaml.safe_load(pz.FACILITY_CONFIG.read_text(encoding="utf-8")))
    heaviest = max(high for _, high in drum_mix.load_mix().mass_kg.values())
    assert heaviest <= planner.rated_drum_mass_kg
    for grade in pz.GRADES:
        assert sorted(planner.ordered_pallet_slots_far_to_near(grade)) == list(range(pz.SLOTS))
        for slot in range(pz.SLOTS):
            plan = planner.plan_arm1_palletize(grade, slot, drum_mass_kg=heaviest, pallet_surface_z_m=spec.deck_top_z,
                                               pickup_surface_z_m=line.belt_z, transfer_sec=spec.transfer)
            names = [segment.name for segment in plan.segments]
            assert names[0] == "APPROACH_PICK" and names[-1] == "RETURN_STANDBY" and "TEST_LIFT_VERIFY" in names
            assert set(pz.CARRY_PHASES) >= {n for n in names[names.index("TEST_LIFT_ASCENT"):names.index("RELEASE_HOOKS")]}


def test_pallet_book_fills_in_order_and_exchanges():
    book = pz.PalletBook({"A": (0, 1, 2, 3), "B": (1, 0, 3, 2)})
    assert book.next_slot("B") == 1
    for index, slot in enumerate((1, 0, 3, 2), start=10):
        assert book.next_slot("B") == slot and not book.full("B")
        book.place("B", slot, index)
    assert book.full("B") and book.next_slot("B") is None and book.next_slot("A") == 0
    with pytest.raises(ValueError):
        book.place("B", 1, 99)
    assert book.clear("B") == [10, 11, 12, 13] and book.exchanges == {"A": 0, "B": 1} and book.next_slot("B") == 1
    with pytest.raises(ValueError):
        pz.PalletBook({"A": (0, 1, 2), "B": (0, 1, 2, 3)})


def test_grade_comes_from_the_label_reading_when_there_is_one():
    info = SimpleNamespace(grade="A")
    assert pz.grade_of(info, None) == "A"
    assert pz.grade_of(info, dict(label=dict(kind="intermediate"))) == "B"
    assert pz.grade_of(info, dict(label=dict(kind="low"))) == "A"
    assert pz.grade_of(info, dict(label=dict(kind="unknown"))) == "A"       # 못 읽었으면 드럼에 정해 둔 등급
    assert pz.grade_of(info, dict(label=None)) == "A"


def test_attach_palletizer_applies_arm1_mount_yaw(tmp_path, monkeypatch):
    from types import ModuleType

    from conveyor_diverter import palletizer_usd as pzu
    from fanuc_m900ib700e import facility_arm_controller as fac

    events = []
    yaw_calls = []

    class _Noop:
        def __getattr__(self, _name):
            return lambda *a, **kw: self

    class _Path:
        def __init__(self, text):
            self.pathString = text

    class _Prim:
        def __init__(self, path, is_root=False):
            self._path = _Path(path)
            self._is_root = is_root

        def GetReferences(self):
            return _Noop()

        def HasAPI(self, _api):
            return self._is_root

        def RemoveAPI(self, _api):
            pass

        def GetPath(self):
            return self._path

        def GetPrim(self):
            return self

        def __getattr__(self, _name):
            return lambda *a, **kw: self

    class _Mat:
        def ExtractTranslation(self):
            return (1.0, 2.0, 3.0)

        def ExtractRotationQuat(self):
            return (1.0, 0.0, 0.0, 0.0)

        def GetInverse(self):
            return self

        def __mul__(self, _other):
            return self

    class _Stage:
        def __init__(self):
            self.placeholder = _Prim("/World/Facility/TeammateRobots/ARM1_CleanSorter")
            self.placeholder_active = True

            def _set_active(val):
                self.placeholder_active = bool(val)

            self.placeholder.SetActive = _set_active
            self.placeholder.IsValid = lambda: True

        def GetRootLayer(self):
            return SimpleNamespace(realPath=str(tmp_path / "line.usda"))

        def DefinePrim(self, path, _kind):
            return _Prim(path, is_root=(path == spec.robot_path))

        def GetPrimAtPath(self, path):
            if path == "/World/Facility/TeammateRobots/ARM1_CleanSorter":
                return self.placeholder
            return None

    spec = pz.load_spec()
    robot_usd = tmp_path / "robot.usd"
    gripper_usd = tmp_path / "gripper.usd"
    robot_usd.write_text("", encoding="utf-8")
    gripper_usd.write_text("", encoding="utf-8")

    fake_pxr = ModuleType("pxr")
    fake_pxr.Gf = SimpleNamespace(
        Vec3d=lambda *a: a[0] if len(a) == 1 else a,
        Vec3f=lambda *a: a[0] if len(a) == 1 else a,
        Quatd=lambda *a: a[0] if len(a) == 1 else a,
        Quatf=lambda *a: a[0] if len(a) == 1 else a,
        Rotation=lambda *_a: SimpleNamespace(GetQuat=lambda: (1.0, 0.0, 0.0, 0.0)),
    )
    fake_pxr.Usd = SimpleNamespace(PrimRange=lambda prim: [prim])
    fake_pxr.UsdGeom = SimpleNamespace(
        XformCommonAPI=lambda _p: SimpleNamespace(SetTranslate=lambda _v: True),
        Xformable=lambda _p: _Noop(),
        XformOp=SimpleNamespace(PrecisionDouble="double"),
        XformCache=lambda: SimpleNamespace(GetLocalToWorldTransform=lambda _p: _Mat()),
        Scope=SimpleNamespace(Define=lambda _s, path: _Prim(path)),
        Cube=SimpleNamespace(Define=lambda _s, path: _Prim(path)),
    )
    fake_pxr.UsdPhysics = SimpleNamespace(
        ArticulationRootAPI=object(),
        RigidBodyAPI=object(),
        FixedJoint=SimpleNamespace(Define=lambda _s, path: (events.append("mount_joint"), _Noop())[1]),
        DriveAPI=SimpleNamespace(Apply=lambda _p, _t: _Noop()),
        CollisionAPI=SimpleNamespace(Apply=lambda _p: None),
    )
    fake_pxr.PhysxSchema = SimpleNamespace(
        PhysxArticulationAPI=SimpleNamespace(Apply=lambda _p: _Noop()),
    )
    fake_grig = ModuleType("gripper_rig")
    fake_grig.fanuc_asset = SimpleNamespace(select=lambda _args: [SimpleNamespace(LOCAL_USD=robot_usd)])
    fake_grig.GRIPPER_USD = gripper_usd
    fake_grig.HOOKS = ()
    fake_grig.HOOK_KP = 1.0
    fake_grig.HOOK_KD = 0.1
    fake_grig.SPEC = {"joints": {"effort_N": 100.0}}
    fake_grig._shift_world_anchored_joints = lambda _s, _rp, _b: events.append("shift_joints")
    fake_grig._find = lambda _s, root, name, _api=None: _Prim(f"{root}/{name}")

    def _record_yaw(stage, robot_path, gripper_path, base_xyz, yaw_deg):
        events.append("apply_yaw")
        yaw_calls.append((stage, robot_path, gripper_path, base_xyz, yaw_deg))

    monkeypatch.setitem(sys.modules, "pxr", fake_pxr)
    monkeypatch.setitem(sys.modules, "gripper_rig", fake_grig)
    monkeypatch.setattr(fac, "_apply_arm1_mount_yaw", _record_yaw)
    monkeypatch.setattr(fac, "sync_gripper_colors_to_fanuc_arm", lambda *_a: events.append("sync_colors"))

    stage = _Stage()
    result = pzu.attach_palletizer(stage, spec=spec)

    planner = fac.DualFanucSafetyPlanner(yaml.safe_load(pz.FACILITY_CONFIG.read_text(encoding="utf-8")))
    assert planner.arm1_yaw_deg == pytest.approx(-105.0)
    assert len(yaw_calls) == 1
    assert yaw_calls[0] == (
        stage,
        spec.robot_path,
        spec.gripper_path,
        tuple(float(v) for v in planner.arm1_base_xyz),
        planner.arm1_yaw_deg,
    )
    assert events == ["shift_joints", "mount_joint", "apply_yaw", "sync_colors"]
    assert result["base_xyz"] == tuple(float(v) for v in planner.arm1_base_xyz)
    assert stage.placeholder_active is False
    assert result["hidden_placeholders"] == ["/World/Facility/TeammateRobots/ARM1_CleanSorter"]


def test_arm1_standby_invariant_under_pickup_perturbation_and_zero_frame1_jump():
    import numpy as np
    from fanuc_m900ib700e import facility_arm_controller as fac

    spec, line = pz.load_spec(), dv.load_specs()[0]
    planner = fac.DualFanucSafetyPlanner(yaml.safe_load(pz.FACILITY_CONFIG.read_text(encoding="utf-8")))
    nominal_standby = planner.arm1_standby_joints()

    # Perturb clean_pickup_xy as Palletizer._begin does when a drum settles off-center
    x0, y0 = planner.nominal_clean_pickup_xy
    planner.clean_pickup_xy = (x0 + 0.04, y0 - 0.03)
    perturbed_standby = planner.arm1_standby_joints()
    assert np.allclose(perturbed_standby, nominal_standby, atol=1e-9)

    plan_1 = planner.plan_arm1_palletize(
        "A", 0, drum_mass_kg=240.0,
        pallet_surface_z_m=spec.deck_top_z, pickup_surface_z_m=line.belt_z, transfer_sec=spec.transfer,
    )
    assert plan_1.segments[0].name == "APPROACH_PICK"
    assert plan_1.segments[-1].name == "RETURN_STANDBY"
    # Frame-1 delta_q against APPROACH_PICK start == 0
    assert np.max(np.abs(plan_1.segments[0].joints_deg[0] - nominal_standby)) == pytest.approx(0.0, abs=1e-9)
    assert np.max(np.abs(plan_1.segments[-1].joints_deg[-1] - nominal_standby)) == pytest.approx(0.0, abs=1e-9)

    # Consecutive drum at a different settled XY still shares exact standby start/end
    planner.clean_pickup_xy = (x0 - 0.03, y0 + 0.025)
    plan_2 = planner.plan_arm1_palletize(
        "B", 0, drum_mass_kg=240.0,
        pallet_surface_z_m=spec.deck_top_z, pickup_surface_z_m=line.belt_z, transfer_sec=spec.transfer,
    )
    assert np.max(np.abs(plan_2.segments[0].joints_deg[0] - plan_1.segments[-1].joints_deg[-1])) == pytest.approx(
        0.0, abs=1e-9
    )


def test_palletizer_initializes_at_arm1_standby_without_frame1_spike(monkeypatch):
    import math
    from types import ModuleType
    import numpy as np
    from fanuc_m900ib700e import facility_arm_controller as fac

    spec, line = pz.load_spec(), dv.load_specs()[0]

    class _Path:
        def __init__(self, text):
            self.pathString = text

    class _Prim:
        def __init__(self, path, is_root=False):
            self._path = _Path(path)
            self._is_root = is_root

        def HasAPI(self, _api):
            return self._is_root

        def GetPath(self):
            return self._path

    from conveyor_diverter import forklift_cell as fc

    no_cell = {fc.load_spec().forklift_path, fc.load_spec().pallets_path}       # 지게차 교체 셀이 없는 라인 (INTAKE_FORKLIFT=off)

    class _Stage:
        def GetPrimAtPath(self, path):
            return None if path in no_cell else _Prim(path, is_root=True)

    fake_pxr = ModuleType("pxr")
    fake_pxr.Usd = SimpleNamespace(PrimRange=lambda prim: [prim])
    fake_pxr.UsdPhysics = SimpleNamespace(ArticulationRootAPI=object())

    dof_names = list(fac.ARM_JOINT_NAMES) + list(fac.HOOK_JOINT_NAMES)
    applied_actions = []
    set_positions_calls = []

    class _FakeAction:
        def __init__(self, joint_positions, joint_velocities):
            self.joint_positions = np.array(joint_positions, dtype=float)
            self.joint_velocities = np.array(joint_velocities, dtype=float)

    class _FakeController:
        def get_gains(self):
            return np.zeros(len(dof_names), dtype=float), np.zeros(len(dof_names), dtype=float)

        def set_gains(self, kp, kd):
            self.kp, self.kd = kp, kd

        def apply_action(self, action):
            applied_actions.append(action)

    class _FakeArticulation:
        def __init__(self, prim_path, name):
            self.prim_path = prim_path
            self.name = name
            self.dof_names = list(dof_names)
            self._ctrl = _FakeController()

        def initialize(self):
            pass

        def get_articulation_controller(self):
            return self._ctrl

        def set_joint_positions(self, pos):
            set_positions_calls.append(np.array(pos, dtype=float))

    class _FakeModel:
        @staticmethod
        def full_positions(names, q_rad_map):
            return [float(q_rad_map.get(n, 0.0)) for n in names]

    fake_grig = ModuleType("gripper_rig")
    fake_grig.fanuc_asset = SimpleNamespace(select=lambda _args: [_FakeModel()])

    fake_isaac = ModuleType("isaacsim")
    fake_core = ModuleType("isaacsim.core")
    fake_prims = ModuleType("isaacsim.core.prims")
    fake_prims.SingleArticulation = _FakeArticulation
    fake_utils = ModuleType("isaacsim.core.utils")
    fake_types = ModuleType("isaacsim.core.utils.types")
    fake_types.ArticulationAction = _FakeAction

    monkeypatch.setitem(sys.modules, "pxr", fake_pxr)
    monkeypatch.setitem(sys.modules, "gripper_rig", fake_grig)
    monkeypatch.setitem(sys.modules, "isaacsim", fake_isaac)
    monkeypatch.setitem(sys.modules, "isaacsim.core", fake_core)
    monkeypatch.setitem(sys.modules, "isaacsim.core.prims", fake_prims)
    monkeypatch.setitem(sys.modules, "isaacsim.core.utils", fake_utils)
    monkeypatch.setitem(sys.modules, "isaacsim.core.utils.types", fake_types)

    palletizer = pz.Palletizer(_Stage(), line, notify=lambda _msg: None, pose=lambda _path: None, spec=spec)
    standby_deg = palletizer.planner.arm1_standby_joints()
    assert np.allclose(palletizer.executor.current_q_deg, standby_deg, atol=1e-9)

    palletizer._initialize()
    expected_full = np.array(
        [math.radians(float(v)) for v in standby_deg]
        + [float(palletizer.executor.current_hook_m)] * len(fac.HOOK_JOINT_NAMES),
        dtype=float,
    )
    assert len(set_positions_calls) == 1
    assert np.allclose(set_positions_calls[0], expected_full, atol=1e-9)
    assert len(applied_actions) == 1
    assert np.allclose(applied_actions[0].joint_positions, expected_full, atol=1e-9)
    assert np.allclose(applied_actions[0].joint_velocities, np.zeros_like(expected_full), atol=1e-12)
    assert np.allclose(palletizer._handle["previous"], expected_full, atol=1e-9)

    # First physics step after starting a drum plan must not jump from q=0
    plan = palletizer.planner.plan_arm1_palletize(
        "A", 0, drum_mass_kg=240.0,
        pallet_surface_z_m=spec.deck_top_z, pickup_surface_z_m=line.belt_z, transfer_sec=spec.transfer,
    )
    palletizer.executor.start_plan(plan)
    dt = 1.0 / 60.0
    palletizer.physics_step(dt)
    first_step_vel = applied_actions[-1].joint_velocities[:6]
    # Smoothstep derivative near t=0 is tiny (<< 5 rad/s, vs ~103 rad/s bug before fix)
    assert float(np.max(np.abs(first_step_vel))) < 1.0



def test_refill_rejects_failed_physical_pick_without_teleport():
    """The refill must stop when the pallet does not rise with the hooks."""
    pal = pz.Palletizer.__new__(pz.Palletizer)
    pal.refill = dict(pallet='/World/Pallet', grade='A', stack_top_z=0.75,
                      pallet_height=0.15, lift_checked=False)
    pal.pose = lambda _path: ((16.3, 24.15, 0.60), (0.0, 0.0, 0.0, 1.0))
    pal.executor = SimpleNamespace(current_phase='TEST_LIFT_VERIFY', seg_elapsed=0.25,
                                   active_plan=object(), aborted_reason='')
    pal.notify = lambda _msg: None
    pal.errors = []
    pal.failed = None
    pal._watch_refill(1.0)
    assert pal.failed and '시험 들기 실패' in pal.failed
    assert pal.executor.active_plan is None
    assert pal.refill is not None


def test_refill_rejects_missing_pose():
    pal = pz.Palletizer.__new__(pz.Palletizer)
    pal.refill = dict(pallet='/World/Pallet', grade='B')
    pal.pose = lambda _path: None
    pal.executor = SimpleNamespace(active_plan=object(), aborted_reason='')
    pal.notify = lambda _msg: None
    pal.errors = []
    pal.failed = None
    pal._watch_refill(1.0)
    assert '자세를 읽지 못함' in pal.failed
    assert pal.executor.active_plan is None


def _planner():
    from fanuc_m900ib700e import facility_arm_controller as fac

    cfg = yaml.safe_load((SCENE_DIR / "facility" / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    return fac, fac.DualFanucSafetyPlanner(cfg)


@pytest.mark.parametrize("label_deg", [-180.0, -100.0, -30.0, 0.0, 45.0, 90.0, 170.0])
def test_label_faces_out_of_the_pallet(label_deg):
    """[한글] 북쪽 두 자리(2, 3) = 라벨 북(+90 도), 남쪽 두 자리(0, 1) = 남(-90 도). 놓을 때 공구는 격자 정렬(90 도 단위)."""
    fac, planner = _planner()
    for slot, target in ((0, -90.0), (1, -90.0), (2, 90.0), (3, 90.0)):
        tool_yaw, turn = planner.label_outward_turn(slot, label_deg)
        assert -180.0 <= turn < 180.0
        assert (label_deg + turn - target) % 360.0 == pytest.approx(0.0, abs=1e-9)
        place_yaw = planner.tool_yaw(tool_yaw) + turn
        assert (place_yaw - fac.GRID_ALIGNED_TOOL_YAW_DEG) % 90.0 == pytest.approx(0.0, abs=1e-9) or \
            (place_yaw - fac.GRID_ALIGNED_TOOL_YAW_DEG) % 90.0 == pytest.approx(90.0, abs=1e-9)


def test_label_world_deg_from_physx_quaternion():
    import math

    for yaw in (-150.0, -20.0, 0.0, 75.0, 179.0):
        h = math.radians(yaw) / 2.0
        quat = (0.0, 0.0, math.sin(h), math.cos(h))             # (qx, qy, qz, qw)
        assert pz.label_world_deg(quat) == pytest.approx(yaw)
        assert (pz.label_world_deg(quat, 30.0) - yaw - 30.0 + 180.0) % 360.0 - 180.0 == pytest.approx(0.0, abs=1e-9)


def test_label_turn_plans_stay_feasible_and_short():
    """[한글] 라벨을 돌려도 모든 자리 · 라벨 각에서 궤적이 풀리고, 늘어나는 시간은 드럼 회전 속도 상한만큼이다."""
    _, planner = _planner()
    planner.clean_pickup_xy = planner.nominal_clean_pickup_xy
    base = planner.plan_arm1_palletize("A", 0, drum_mass_kg=220.0).total_duration_sec
    for grade in "AB":
        for slot in range(4):
            for label in range(-180, 180, 45):
                tool_yaw, turn = planner.label_outward_turn(slot, float(label))
                plan = planner.plan_arm1_palletize(grade, slot, drum_mass_kg=220.0, tool_yaw_deg=tool_yaw, place_turn_deg=turn)
                # 시간은 드럼 회전 속도 상한(LOAD_SPIN_PEAK_DEG_S)이 정함: 최대 180 도 회전 = 선회 약 11 s 이상
                assert base - 0.5 <= plan.total_duration_sec < base + 1.5 * 180.0 / 25.0 * 2.0


def test_label_turn_keeps_load_spin_and_wrist_slow():
    """[한글] 드럼이 공중에서 도는 속도(J1 + J6) <= LOAD_SPIN_PEAK, 손목 J6 <= J6_PEAK, 손목은 360 도 단위 중 가장 적게 돎."""
    import numpy as np

    fac, planner = _planner()
    planner.clean_pickup_xy = planner.nominal_clean_pickup_xy
    for grade in "AB":
        for slot in range(4):
            tool_yaw, turn = planner.label_outward_turn(slot, 90.0)          # 드럼은 라벨이 북쪽인 채로 옴 (drum_mix.yaml)
            plan = planner.plan_arm1_palletize(grade, slot, drum_mass_kg=220.0, tool_yaw_deg=tool_yaw, place_turn_deg=turn)
            for seg in plan.segments:
                if not seg.name.startswith("SWING"):
                    continue
                dt = np.diff(seg.times_sec)
                spin = np.abs(np.diff(seg.joints_deg[:, 0] + seg.joints_deg[:, 5]) / dt)
                wrist = np.abs(np.diff(seg.joints_deg[:, 5]) / dt)
                assert spin.max() <= fac.LOAD_SPIN_PEAK_DEG_S + 0.5
                assert wrist.max() <= fac.J6_PEAK_DEG_S + 0.5
            swing = [s for s in plan.segments if s.name.startswith("SWING")]
            assert abs(swing[-1].joints_deg[-1][5] - swing[0].joints_deg[0][5]) <= 180.0 + 1e-6


def test_pallet_refill_line_speed_scale_shortens_only_free_moves():
    _, planner = _planner()
    kw = dict(stack_top_z_m=0.872, pallet_top_tcp_m=0.189, transfer_sec=10.0)
    slow = planner.plan_arm1_pallet_refill("A", (16.30, 24.15), **kw)
    fast = planner.plan_arm1_pallet_refill("A", (16.30, 24.15), line_speed_scale=1.6, **kw)
    seg = lambda plan: {s.name: s.duration_sec for s in plan.segments}  # noqa: E731
    s, f = seg(slow), seg(fast)
    assert fast.total_duration_sec < slow.total_duration_sec - 5.0     # 빈 공구 이동은 기본으로도 빨라져 차이가 줄었음
    assert f["TEST_LIFT_ASCENT"] == pytest.approx(s["TEST_LIFT_ASCENT"])          # 시험 들기는 그대로
    assert f["RETREAT_VERTICAL"] < s["RETREAT_VERTICAL"]


def test_loaded_swing_respects_g13_j1_peak_for_both_arms():
    """[한글] 드럼을 든 선회의 J1 최고 속도 <= J1_LOADED_PEAK_DEG_S (G13 PASS 45 도/s), ARM #1 · ARM #2 모두.
    작은 각은 고정 4 s 보다 빨라지고, 접촉 직전 0.05 m/s 구간과 드럼을 든 상하 속도는 그대로다."""
    import numpy as np

    fac, planner = _planner()
    planner.clean_pickup_xy = planner.nominal_clean_pickup_xy

    def peak_j1(plan):
        return max(np.abs(np.diff(s.joints_deg[:, 0]) / np.diff(s.times_sec)).max()
                   for s in plan.segments if s.name.startswith("SWING"))

    for grade in "AB":
        for slot in range(4):
            plan = planner.plan_arm1_palletize(grade, slot, drum_mass_kg=220.0, transfer_sec=1.5)
            assert peak_j1(plan) <= fac.J1_LOADED_PEAK_DEG_S + 0.5
    near = planner.plan_arm1_palletize("A", 2, drum_mass_kg=220.0, transfer_sec=1.5)
    assert sum(s.duration_sec for s in near.segments if s.name.startswith("SWING")) < 4.0     # 43 도: 4 s 보다 빠름
    arm2 = planner.plan_arm2_overpack("BYPASS", drum_mass_kg=260.0, transfer_sec=4.5)
    assert peak_j1(arm2) <= fac.J1_LOADED_PEAK_DEG_S + 0.5                                  # 162 도: 예전 약 54 도/s


def test_empty_tool_lines_faster_but_contact_zone_unchanged():
    import numpy as np

    fac, planner = _planner()
    planner.clean_pickup_xy = planner.nominal_clean_pickup_xy
    plan = planner.plan_arm1_palletize("A", 2, drum_mass_kg=220.0, transfer_sec=1.5)
    seg = {s.name: s for s in plan.segments}

    def tcp_speed(s):
        xyz = np.array([planner.tool_world_xyz("arm_1", q) for q in s.joints_deg])
        return np.linalg.norm(np.diff(xyz, axis=0), axis=1) / np.diff(s.times_sec)

    retreat = tcp_speed(seg["RETREAT_VERTICAL"])
    assert retreat.max() <= fac.EMPTY_LINE_SPEED_MAX_MPS + 0.02 and retreat.max() > 0.17      # 예전 0.16 m/s
    pick = tcp_speed(seg["DESCEND_PICK"])
    assert pick.min() <= 0.055                                                               # 접촉 직전 0.05 m/s 유지
    carry = tcp_speed(seg["ASCEND_PICK_CLEAR"])
    assert carry.max() <= 0.16 + 0.02                                                        # 드럼을 든 구간은 그대로


def test_label_spin_shared_with_vertical_moves():
    """[한글] 라벨 회전을 들고 올라가기 · 내려가기에도 나눠 실어도, 든 구간의 공중 회전 <= 상한, 공구 끝 위치는 그대로,
    접촉 0.30 m 아래에서는 돌지 않고, 남쪽 자리 시간이 선회만으로 돌릴 때(약 38 s)보다 짧다."""
    import numpy as np

    fac, planner = _planner()
    planner.clean_pickup_xy = planner.nominal_clean_pickup_xy
    tool_yaw, turn = planner.label_outward_turn(0, 90.0)
    plan = planner.plan_arm1_palletize("A", 0, drum_mass_kg=220.0, tool_yaw_deg=tool_yaw, place_turn_deg=turn, transfer_sec=1.5)
    seg = {s.name: s for s in plan.segments}
    for name in ("ASCEND_PICK_CLEAR", "DESCEND_PLACE_ZERO_DROP") + tuple(n for n in seg if n.startswith("SWING")):
        s = seg[name]
        spin = np.abs(np.diff(s.joints_deg[:, 0] + s.joints_deg[:, 5]) / np.diff(s.times_sec))
        assert spin.max() <= fac.LOAD_SPIN_PEAK_DEG_S + 0.5, name
    xy = np.array([planner.tool_world_xyz("arm_1", q)[:2] for q in seg["ASCEND_PICK_CLEAR"].joints_deg])
    assert np.ptp(xy, axis=0).max() < 1e-3
    d = seg["DESCEND_PLACE_ZERO_DROP"]
    z = np.array([planner.tool_world_xyz("arm_1", q)[2] for q in d.joints_deg])
    low = z < z.min() + 0.25
    assert np.ptp(d.joints_deg[low, 5]) < 1e-6                                 # 놓기 직전에는 돌지 않음
    assert abs(seg["RETREAT_VERTICAL"].joints_deg[-1, 5] - seg["RETREAT_VERTICAL"].joints_deg[0, 5]) < 0.5   # IK 의 작은 J6 변화만 (예전엔 -72 도 되돌림)
    assert plan.total_duration_sec < 33.0


def test_arm2_uses_arm1_swing_settings():
    """[한글] ARM #2 도 ARM #1 과 같은 선회 시간 하한 (1.5 s, 실제는 회전각 / 45 도/s) 을 쓰고, 덮개를 돌려 놓을 때
    회전을 들고 올라가기 · 놓으러 내려가기에도 나눠 싣는다: 든 구간 공중 회전 <= 상한, 공구 끝 위치 그대로,
    접촉 근처에서는 돌지 않음, 덮개 180 도 회전이 선회만으로 돌릴 때 (약 52 s) 보다 짧다."""
    import numpy as np
    from conveyor_diverter import lid_seal, overpack_cell

    fac, planner = _planner()
    assert overpack_cell.load_cell().transfer == pytest.approx(pz.load_spec().transfer)
    assert lid_seal.load_seal().lid_transfer == pytest.approx(pz.load_spec().transfer)
    for turn in (0.0, 90.0, 180.0):
        plan = planner.plan_arm2_lid_place(stand_collar_top_z_m=1.10, seated_collar_top_z_m=1.40, lid_mass_kg=6.0,
                                           transfer_sec=1.5, place_turn_deg=turn)
        seg = {s.name: s for s in plan.segments}
        for name in ("ASCEND_PICK_CLEAR", "DESCEND_PLACE_ZERO_DROP") + tuple(n for n in seg if n.startswith("SWING")):
            s = seg[name]
            spin = np.abs(np.diff(s.joints_deg[:, 0] + s.joints_deg[:, 5]) / np.diff(s.times_sec))
            assert spin.max() <= fac.LOAD_SPIN_PEAK_DEG_S + 0.5, (turn, name)
            j1 = np.abs(np.diff(s.joints_deg[:, 0]) / np.diff(s.times_sec))
            assert j1.max() <= fac.J1_LOADED_PEAK_DEG_S + 0.5, (turn, name)
        xy = np.array([planner.tool_world_xyz("arm_2", q)[:2] for q in seg["ASCEND_PICK_CLEAR"].joints_deg])
        assert np.ptp(xy, axis=0).max() < 1e-3, turn
        d = seg["DESCEND_PLACE_ZERO_DROP"]
        z = np.array([planner.tool_world_xyz("arm_2", q)[2] for q in d.joints_deg])
        low = z < z.min() + 0.25
        assert np.ptp(d.joints_deg[low, 5]) < 1e-6, turn                      # 덮기 직전에는 돌지 않음
        if turn == 180.0:
            assert plan.total_duration_sec < 46.0
    over = planner.plan_arm2_overpack("BYPASS", drum_mass_kg=360.0, transfer_sec=1.5)
    assert over.total_duration_sec == pytest.approx(
        planner.plan_arm2_overpack("BYPASS", drum_mass_kg=360.0, transfer_sec=4.5).total_duration_sec, abs=0.05)
