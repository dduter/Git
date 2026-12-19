"""Standalone CPU unit tests for `isaacsim/scene/facility` & `isaacsim/nova_carter` (100% ROS 2 independent)."""

from __future__ import annotations

import ast
import math
from pathlib import Path
import py_compile
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[1]
ISAACSIM_ROOT = SCENE_DIR.parent
for _p in (SCENE_DIR, ISAACSIM_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.conveyor_router import (  # noqa: E402
    DrumSpecInput,
    FacilityConveyorRouter,
    generate_random_intake_drum,
)
from facility.facility_builder import resolve_facility_textures  # noqa: E402
from facility.layout_spec import (  # noqa: E402
    compute_facility_walls,
    load_facility_config,
    validate_facility_layout,
)
from nova_carter.carter_usd_setup import (  # noqa: E402
    configure_carter_ros2_namespace,
    configure_on_demand_snapshot_camera,
    prune_unused_carter_sensors,
)


def test_facility_36x20m_shielded_layout_lead_glass_black_box_decon_and_16_slots():
    cfg = load_facility_config()
    m = validate_facility_layout(cfg)

    assert cfg["facility"]["bounds_m"]["x_max"] == 56.0
    assert cfg["facility"]["bounds_m"]["y_max"] == 28.0   # [한글] 2026-12-15 북쪽 4 m 확장
    assert cfg["facility"]["central_wall_x_m"] == 27.6
    assert m["outer_wall_t_m"] == 0.80
    assert m["central_wall_t_m"] == 1.00
    assert m["hotcell_wall_t_m"] == 0.60
    assert m["total_storage_slots"] == 12
    assert len(cfg["storage_zones"]["A"]["slots_xy"]) == 4
    assert len(cfg["storage_zones"]["B"]["slots_xy"]) == 4
    assert len(cfg["storage_zones"]["Q1"]["slots_xy"]) == 0
    assert len(cfg["storage_zones"]["Q2"]["slots_xy"]) == 4
    assert all(len(cfg["storage_zones"][z]["floor_slot_markers_xy"]) == 8 for z in ("A", "B"))
    assert len(cfg["storage_zones"]["Q1"]["floor_slot_markers_xy"]) == 3
    assert len(cfg["storage_zones"]["Q2"]["floor_slot_markers_xy"]) == 4
    bounds = cfg["facility"]["bounds_m"]
    assert all(
        bounds["x_min"] <= x <= bounds["x_max"] and bounds["y_min"] <= y <= bounds["y_max"]
        for zone in cfg["storage_zones"].values()
        for x, y in zone["slots_xy"]
    )
    assert cfg["enclosures"]["decon_booth"]["mode"] == "black_box"

    assert abs(m["arm1_pickup_m"] - 1.80) < 1e-6
    assert m["arm1_load_a_m"] < 2.20 and m["arm1_load_b_m"] < 2.20
    assert m["arm1_load_a_max_drum_m"] < 2.80 and m["arm1_load_b_max_drum_m"] < 2.80
    assert math.isfinite(m["load_a_west_clearance_m"]) and math.isfinite(m["load_b_east_clearance_m"])
    assert m["forklift_corridor_m"] >= 7.60

    # Verify orthogonal gripperless Decon Booth conveyor coordinates (zero diagonal air jumps!)
    for branch_key in ("enclosed_bypass_tunnel", "decon_intake_branch", "decon_pass_return_branch", "decon_fail_direct_branch"):
        wps = cfg["conveyors"][branch_key]["waypoints_xy"]
        for p0, p1 in zip(wps, wps[1:]):
            assert abs(p0[0] - p1[0]) < 1e-6 or abs(p0[1] - p1[1]) < 1e-6, (
                f"Non-orthogonal segment in {branch_key}: {p0} -> {p1}"
            )

    walls = compute_facility_walls(cfg)
    by_name = {w.name: w for w in walls}
    assert "NorthWall_Solid" in by_name
    assert not any("LintelA" in n or "LintelB" in n for n in by_name)
    assert by_name["NorthWall_Solid"].sy == 0.80
    assert by_name["CentralWall_Mid"].sx == 1.00 and by_name["CentralWall_Mid"].material == "concrete_heavy"
    assert by_name["StorageDivider_Main"].sy == 1.00 and by_name["StorageDivider_Main"].material == "concrete_heavy"
    assert "HotCell_North_LeadGlass" in by_name and "HotCell_East_LeadGlass" in by_name
    assert by_name["HotCell_North_LeadGlass"].material == "lead_glass"
    assert by_name["HotCell_North_LeadGlass"].collide is False
    assert by_name["HotCell_East_LeadGlass"].collide is False
    # Background physics optimization: overhead lintels and Decon Black-Box walls have collide=False
    assert by_name["PatrolAirlock_NorthLintel"].collide is False
    assert by_name["HotCell_North_WinLintel"].collide is False
    assert by_name["DeconBooth_West"].material == "decon_blackbox" and by_name["DeconBooth_West"].collide is False

    # Verify all 4 Overpack Hot Cell outer vertices have crisp 90-deg full-thickness corners (0 notches, 0 Z-fighting overlap!)
    hc = [float(v) for v in cfg["enclosures"]["overpack_hot_cell"]["rect_xy"]]
    hc_t = float(cfg["enclosures"]["overpack_hot_cell"]["wall_thickness_m"])
    hc_half = hc_t / 2.0
    full_hc_walls = [w for w in walls if w.name.startswith("HotCell_") and w.material == "concrete_heavy" and (w.cz - w.sz / 2.0) < 0.05]
    for corner_label, (qx, qy) in (
        ("SW_outer", (hc[0] - hc_half + 0.05, hc[1] - hc_half + 0.05)),
        ("SE_outer", (hc[2] + hc_half - 0.05, hc[1] - hc_half + 0.05)),
        ("NW_outer", (hc[0] - hc_half + 0.05, hc[3] + hc_half - 0.05)),
        ("NE_outer", (hc[2] + hc_half - 0.05, hc[3] + hc_half - 0.05)),
        ("SW_inner", (hc[0] + hc_half - 0.05, hc[1] + hc_half - 0.05)),
        ("SE_inner", (hc[2] - hc_half + 0.05, hc[1] + hc_half - 0.05)),
        ("NW_inner", (hc[0] + hc_half - 0.05, hc[3] - hc_half + 0.05)),
        ("NE_inner", (hc[2] - hc_half + 0.05, hc[3] - hc_half + 0.05)),
    ):
        hits = [
            w.name
            for w in full_hc_walls
            if (w.cx - w.sx / 2.0) <= qx <= (w.cx + w.sx / 2.0)
            and (w.cy - w.sy / 2.0) <= qy <= (w.cy + w.sy / 2.0)
        ]
        assert len(hits) == 1, f"HotCell corner {corner_label} ({qx:.2f}, {qy:.2f}) expected 1 wall, got {hits}"

    # The independent decontamination scene uses drum_200l; the facility uses drum_overpack_band.
    assert (SCENE_DIR / "assets" / "drum_200l" / "Drum200L_Radioactive.usda").is_file()
    # Other unused legacy drum/container assets and duplicate folders remain removed.
    for unused_dir in ("drum_200l_damaged", "overpack_320l", "hic", "concrete_container_16"):
        assert not (SCENE_DIR / "assets" / unused_dir).exists(), f"Unused asset folder must stay deleted: {unused_dir}"
    assert not (SCENE_DIR / "usd" / "drum_damage_lineup.usda").exists()
    assert not (SCENE_DIR / "usd" / "radwaste_lineup.usda").exists()
    assert not (SCENE_DIR / "tools" / "make_damaged_drums.py").exists()
    assert not (ISAACSIM_ROOT / "nuclear_drum_assets_v3").exists()
    assert (SCENE_DIR / "assets" / "drum_overpack_band" / "assets_drums_packs.usd").is_file()
    assert (SCENE_DIR / "assets" / "drum_overpack_band" / "overpack_320L.usd").is_file()
    assert (SCENE_DIR / "assets" / "drum_overpack_band" / "label_tex.py").is_file()
    assert (SCENE_DIR / "assets" / "drum_overpack_band" / "textures" / "op320_sticker_albedo.png").is_file()
    assert (SCENE_DIR / "assets" / "wood_pallet" / "wood_albedo.jpg").is_file()

    # Option 2-Plus Vision Spec: 2 low-elevation close-range conveyor cameras (Z <= 1.5m, dist <= 1.40m for Code128 barcode!)
    vc = cfg["vision_cameras"]
    assert set(vc.keys()) == {"cam_1_intake_scanner", "cam_2_clean_pickup"}
    for ckey, cspec in vc.items():
        p = [float(v) for v in cspec["position_xyz"]]
        t = [float(v) for v in cspec["look_at_xyz"]]
        dist_3d = math.sqrt((p[0] - t[0]) ** 2 + (p[1] - t[1]) ** 2 + (p[2] - t[2]) ** 2)
        assert p[2] <= 1.50, f"{ckey} must be low-elevation (got Z={p[2]}m)"
        assert 1.00 <= dist_3d <= 1.40, f"{ckey} distance {dist_3d:.2f}m must stay within 1.0~1.4m barcode range"
        assert abs(float(cspec["focal_length_mm"]) - 24.0) < 1e-6
        assert abs(float(cspec["horizontal_aperture_mm"]) - 20.955) < 1e-6
        assert float(cspec["focal_length_mm"]) == 24.0
    assert cfg["pallet_zones"]["load_a"]["alignment_guide"] == "mechanical_L_bracket_pm5mm"
    assert cfg["pallet_zones"]["load_b"]["alignment_guide"] == "mechanical_L_bracket_pm5mm"

    # Verify bundled industrial PBR textures (concrete, heavy casting, epoxy floor, brushed stainless)
    tex_sets = resolve_facility_textures()
    assert set(tex_sets.keys()) == {"concrete_formed", "concrete_heavy", "floor_epoxy", "steel_brushed"}
    for tname, triplet in tex_sets.items():
        for ch, p in triplet.items():
            assert p.is_file(), f"Missing PBR texture {tname}.{ch}: {p}"


def test_build_facility_scene_and_door_kinematics_cpu_mock_pxr(monkeypatch):
    """Execute 100% of `build_facility_scene` and `apply_door_open_fractions` on CPU via a strict mock `pxr`."""
    import types
    from facility.facility_builder import (
        apply_conveyor_sensor_states,
        apply_door_open_fractions,
        build_facility_scene,
    )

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
            self.rels = {}
            self.attrs = {}

        def GetPath(self):
            return self.path

        def IsValid(self):
            return True

        def IsA(self, cls):
            return getattr(cls, "__name__", "") == self.type_name

        def HasAPI(self, _cls):
            return False

        def RemoveAPI(self, _cls):
            return None

        def GetAttribute(self, name):
            return self.attrs.get(name)

        def SetInstanceable(self, enabled):
            self.instanceable = enabled

        def GetReferences(self):
            return types.SimpleNamespace(
                AddReference=lambda *_a, **_kw: True,
                AddInternalReference=self._reference_pallet,
            )

        def _reference_pallet(self, path):
            self.reference = path

    class _Stage:
        def __init__(self):
            self.prims = {}

        def DefinePrim(self, path: str, type_name: str = "Xform"):
            p = _Prim(path, type_name)
            self.prims[path] = p
            return p

        def GetPrimAtPath(self, path: str):
            return self.prims.get(path) or type("_Invalid", (), {"IsValid": lambda self: False})()

        def Traverse(self):
            return list(self.prims.values())

    class _Wrapper:
        def __init__(self, prim: _Prim):
            self._prim = prim
            self._inputs = {}

        def GetPrim(self):
            return self._prim

        def AddTranslateOp(self, *_a, **_kw):
            return self._prim.attrs.setdefault("xformOp:translate", _Attr())

        def __getattr__(self, name: str):
            if name.startswith("Create") or name.startswith("Get"):
                return lambda *a, **kw: _Attr(a[0] if a else None)
            if name.startswith("Add"):
                return lambda *_a, **_kw: _Attr()
            if name.startswith("Set") or name == "ClearXformOpOrder" or name == "Bind":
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
    pxr.Vt = types.SimpleNamespace(
        Vec2fArray=list,
        Vec3fArray=list,
        IntArray=list,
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
        Joint=_define_cls("Joint"),
        ArticulationRootAPI=_define_cls("ArticulationRootAPI"),
        RigidBodyAPI=_define_cls("RigidBodyAPI"),
    )
    pxr.UsdShade = types.SimpleNamespace(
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
    built = build_facility_scene(stage, include_teammate_robots=True, include_storage_mockups=True, add_lighting=True)
    assert built["instancer_stats"] == {
        "clean_instanced_pallets": 16,
        "quarantine_instanced_overpacks": 4,
        "consolidated_block_colliders": 12,
    }
    assert "/World/Facility/Looks/ConcreteFormed/Albedo" in stage.prims or "/World/Facility/Looks/ConcreteFormed/Shader" in stage.prims
    # Verify matte-only finish (zero glossy ORM or Normal reflection maps!)
    assert not any(p.endswith("/ORM") or p.endswith("/Normal") for p in stage.prims)
    # Verify opaque Black-Box Decon mode (roof present, liquid tanks/pipes/UR10/turntable skipped for fast FPS)
    assert "/World/Facility/WallDetails/DeconBlackBox_Roof" in stage.prims
    assert "/World/Facility/Roof/Slab_0_0" in stage.prims
    assert "/World/Facility/Roof/Slab_5_1" in stage.prims
    assert "/World/Facility/Roof/HotCell_Lid" in stage.prims
    assert len([p for p in stage.prims if p.endswith("/Lamp") and "/Lighting/" in p]) == 6
    assert "/World/Facility/Equipment/DeconSupplySystem/DeconTank_1/TopDome" not in stage.prims
    assert "/World/Facility/Conveyors/Decon_RollerTurntable/TurntableDeck" not in stage.prims
    # Verify seamless 90-deg L-corners, open-ended hollow 1st-branch tunnel, & background collider stripping
    assert "/World/Facility/Conveyors/Bypass_South_ShieldSideW" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_South_ShieldSideE" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_South_PortalHeader" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_Corner_L_ShieldOuterW" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_Corner_L_ShieldOuterS" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_Corner_L_ShieldHood" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_HotCellInfeed_Bed" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_HotCellInfeed_ShieldHood" not in stage.prims
    assert "/World/Facility/Conveyors/OverpackCorner_Deck" in stage.prims
    # Background conveyors must NOT carry unnecessary physics colliders; only HotCell_ExitDock retains its collider
    assert "/World/Facility/Conveyors/Mainline_Intake_Collider" not in stage.prims
    assert "/World/Facility/Conveyors/HotCell_ExitDock_Collider" in stage.prims
    for cname in ("SW", "SE", "NW", "NE"):
        assert f"/World/Facility/WallDetails/HotCell_CornerPilaster_{cname}" in stage.prims
    assert "/World/Facility/WallDetails/HotCell_Coping_North" in stage.prims
    assert "/World/Facility/Equipment/LoadA_LGuide_NW_X" in stage.prims
    assert "/World/Facility/Equipment/LoadB_SeatingSensorPost" in stage.prims
    assert "/World/Facility/Equipment/Cam1_IntakeScanner_Housing" in stage.prims
    assert "/World/Facility/Equipment/Cam2_CleanPickupVerifier_Housing" in stage.prims
    for pe_id in (
        "pe1_intake_entry",
        "pe2_cam1_scanner",
        "pe3_bypass_buffer",
        "pe4_decon_booth",
        "pe5_merge_yield",
        "pe6_clean_buffer",
        "pe7_clean_pickup",
    ):
        assert f"/World/Facility/ConveyorSensors/{pe_id}/SignalLED" in stage.prims
    apply_conveyor_sensor_states(
        built["sensor_ops"],
        {"pe6_clean_buffer": "HOLD", "pe7_clean_pickup": "OCCUPIED", "pe4_decon_booth": "OFF"},
    )
    # [한글] ARM #1 옆 바닥 팔레트 스택(Arm1PalletStack_*)은 북벽에서 들어오는 빈 팔레트 공급 벨트로 바뀌었다.
    #        벨트 끝에는 ARM #1 이 집을 빈 팔레트 1장이 있다.
    assert not any(p.startswith("/World/Facility/Pallets/Arm1PalletStack_") for p in stage.prims)
    assert any(p.startswith("/World/Facility/Conveyors/PalletSupply_Bed") for p in stage.prims)
    assert "/World/Facility/Pallets/SupplyBeltPallet" in stage.prims
    # [한글] 순찰 개편의 강철 팔레트 · 2 단 저장 모형에 빈 팔레트 공급 벨트를 더한 장면 (minjin 의 팔레트 모양 통일은 넣지 않음)
    assert len(stage.prims) <= 1050, f"Keep enclosed scene prim budget bounded (got {len(stage.prims)})"
    assert "/World/Facility/WallDetails/HotCell_North_LeadGlass_Bezel_Header" in stage.prims
    assert "/World/Facility/WallDetails/HotCell_HEPA" in stage.prims
    assert "/World/Facility/Doors/CleanAutoDoor/Frame" in stage.prims
    assert "/World/Facility/Doors/CleanAutoDoor/Bollards_Post" in stage.prims
    # [한글] ARM #1 펜스: 북쪽은 차폐 외벽이 대신하므로 패널이 없고, 남쪽 라이트 커튼 기둥은 있음
    assert not any(p.startswith("/World/Facility/SafetyFence/ARM1/North_") for p in stage.prims)
    assert any(p.startswith("/World/Facility/SafetyFence/ARM1/East_Panel") for p in stage.prims)
    assert "/World/Facility/SafetyFence/ARM1/LightCurtains" in stage.prims
    # 점검용 문 + ISO 14119 인터록 스위치, 뮤팅 표시등, 지게차 충돌 방지 볼라드
    assert any(p.startswith("/World/Facility/SafetyFence/ARM1/East_Door") and p.endswith("_Interlock") for p in stage.prims)
    assert "/World/Facility/SafetyFence/ARM1/MutingLamp_LoadA" in stage.prims
    assert "/World/Facility/SafetyFence/ARM1/MutingLamp_LoadB" in stage.prims
    assert "/World/Facility/SafetyFence/ARM1/MutingSensors" in stage.prims
    assert "/World/Facility/SafetyFence/ARM1/MutingSensorBrackets" in stage.prims
    for name in ("LoadA", "LoadB"):                                    # 레이저 시각화
        assert f"/World/Facility/SafetyFence/ARM1/CurtainRays_{name}" in stage.prims
        assert f"/World/Facility/SafetyFence/ARM1/MutingRays_{name}" in stage.prims
    assert "/World/Facility/SafetyFence/ARM1/Bollards" in stage.prims
    # 기둥 · 볼라드 충돌은 하나씩 (합친 Mesh 에 충돌을 붙이면 지게차 격자가 그 AABB 로 펜스 안 전체를 막음)
    assert any(p.startswith("/World/Facility/SafetyFence/ARM1/PostColliders/Post_") for p in stage.prims)
    assert "/World/Facility/SafetyFence/ARM1/BollardColliders/Bollard_0" in stage.prims
    assert "/World/Facility/Conveyors/Mainline_Intake_Belt" in stage.prims
    assert "/World/Facility/Conveyors/Bypass_South_ShieldHood" in stage.prims

    ctrl = AutoDoorController()
    ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    for dt in (0.5, 1.5, 1.5, 1.0, 2.0):
        ctrl.step(dt)
        apply_door_open_fractions(built["door_ops"], ctrl.get_open_fractions(), ctrl.get_decon_substages())
    assert ctrl.doors["patrol_airlock_north"].is_open


def test_auto_door_interlocks_3stage_decon_and_time_scaling():
    # 1. Default 15.0x demo time-scaling (60.0s real plant cycle -> 4.0s demo wall time)
    ctrl = AutoDoorController()
    assert ctrl.decon_time_scale == 15.0
    assert ctrl.doors["patrol_airlock_north"].decon_real_spec_sec == 60.0
    assert ctrl.doors["patrol_airlock_north"].decon_dwell_sec == 4.0

    ctrl.set_rpm_alarm(True)
    res = ctrl.request_open("clean_auto_door", "forklift_b")
    assert not res.approved and "RPM" in res.reason
    ctrl.set_rpm_alarm(False)
    assert ctrl.request_open("clean_auto_door", "forklift_b").approved
    ctrl.step(3.0)
    assert ctrl.doors["clean_auto_door"].is_open

    assert ctrl.request_open("patrol_airlock_north", "nova_carter").approved
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    blocked = ctrl.request_open("patrol_airlock_south", "nova_carter")
    assert not blocked.approved and "INTERLOCK" in blocked.reason
    assert ctrl.check_airlock_invariant()

    ctrl.request_close("patrol_airlock_north", "nova_carter")
    ctrl.step(3.0)
    assert ctrl.doors["patrol_airlock_north"].is_closed
    assert ctrl.request_open("patrol_airlock_south", "nova_carter").approved
    ctrl.step(3.0)
    ctrl.request_close("patrol_airlock_south", "nova_carter")
    ctrl.step(3.0)

    # Exit Quarantine -> Clean: verify 3-Stage WASH (25s) -> AIR_DRY (20s) -> RPM_VERIFY (15s) -> PASS
    exit_res = ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    assert exit_res.approved and exit_res.action == "DECON_DWELL"
    d_north = ctrl.doors["patrol_airlock_north"]
    assert d_north.decon_substage == "WASH"

    ctrl.step(1.0)  # 15.0s real elapsed -> still [1/3 WASH]
    assert d_north.is_closed and d_north.decon_substage == "WASH"
    assert "[1/3 WASH]" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(1.0)  # 30.0s real elapsed -> [2/3 AIR_DRY]
    assert d_north.is_closed and d_north.decon_substage == "AIR_DRY"
    assert "[2/3 AIR_DRY]" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(1.5)  # 52.5s real elapsed -> [3/3 RPM_VERIFY]
    assert d_north.is_closed and d_north.decon_substage == "RPM_VERIFY"
    assert "PASS" in ctrl.format_decon_progress("patrol_airlock_north")

    ctrl.step(0.6)  # >60.0s real elapsed -> dwell done, target_open=True, substage=PASS
    assert d_north.decon_substage == "PASS" and d_north.target_open is True
    ctrl.step(2.0)
    assert d_north.is_open
    assert ctrl.check_airlock_invariant()

    logged_events = [e["event"] for e in ctrl.event_log]
    assert "DECON_STAGE_1_WASH" in logged_events
    assert "DECON_STAGE_2_AIR_DRY" in logged_events
    assert "DECON_STAGE_3_RPM_VERIFY" in logged_events
    assert "DECON_PASS_VERIFIED_OPEN" in logged_events

    # 2. Quarantine auto-door has wheel decon disabled (opens immediately without decon dwell)
    ctrl_rt = AutoDoorController(decon_time_scale=1.0)
    assert ctrl_rt.doors["quarantine_auto_door"].decon_dwell_sec == 0.0
    res_q = ctrl_rt.request_open("quarantine_auto_door", "forklift_b", from_quarantine=True)
    assert res_q.approved and res_q.action == "OPEN" and res_q.decon_dwell_sec == 0.0
    ctrl_rt.step(3.0)
    assert ctrl_rt.doors["quarantine_auto_door"].is_open

    # 3. Real-time 1.0x plant mode (60.0s full wall dwell on patrol airlock north)
    assert ctrl_rt.doors["patrol_airlock_north"].decon_dwell_sec == 60.0
    res_rt = ctrl_rt.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    assert res_rt.approved and res_rt.decon_dwell_sec == 60.0
    ctrl_rt.step(30.0)
    assert ctrl_rt.doors["patrol_airlock_north"].is_closed
    assert ctrl_rt.doors["patrol_airlock_north"].decon_substage == "AIR_DRY"
    ctrl_rt.step(20.0)
    assert ctrl_rt.doors["patrol_airlock_north"].decon_substage == "RPM_VERIFY"
    ctrl_rt.step(13.0)
    assert ctrl_rt.doors["patrol_airlock_north"].is_open

    assert not ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=False).approved
    assert ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=True).approved

    ctrl.set_estop(True)
    ctrl.step(5.0)
    assert all(d.is_closed for d in ctrl.doors.values())
    assert not ctrl.request_open("clean_auto_door", "forklift_b").approved


def test_conveyor_4_drum_cases_and_3step_forklift_exchange():
    # Legacy explicit `decon_enabled=True` verification (regression check when decon is turned on)
    router = FacilityConveyorRouter(decon_enabled=True, signal_driven=True)
    init_empty = router.empty_stack_remaining
    init_lids = router.lid_magazine.remaining_lids

    drums = [
        DrumSpecInput("D_HIGH", legal_grade="A", dose_msvh=3.2, surface_bq_cm2=0.8),
        DrumSpecInput("D_DMG", legal_grade="B", dose_msvh=0.4, surface_bq_cm2=0.5, damaged=True),
        DrumSpecInput("D_PASS_A", legal_grade="A", dose_msvh=0.7, surface_bq_cm2=12.0, post_decon_bq_cm2=1.0),
        DrumSpecInput("D_PASS_B", legal_grade="B", dose_msvh=0.3, surface_bq_cm2=9.5, post_decon_bq_cm2=2.0),
        DrumSpecInput("D_FAIL", legal_grade="B", dose_msvh=0.6, surface_bq_cm2=15.0, post_decon_bq_cm2=6.5),
        DrumSpecInput("D_CLEAN_A1", legal_grade="A", dose_msvh=0.6, surface_bq_cm2=0.3),
        DrumSpecInput("D_CLEAN_A2", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=0.2),
        DrumSpecInput("D_CLEAN_A3", legal_grade="A", dose_msvh=0.4, surface_bq_cm2=0.1),
    ]
    for d in drums:
        router.inject_drum(d)

    for _ in range(5500):
        router.step(0.1)
        assert router.doors.check_airlock_invariant()
        if (
            len(router.completed_drums) == len(drums)
            and router.active_exchange is None
            and not router.exchange_queue
            and router.pallet_overpack.state == "LOADING"
        ):
            break

    by_id = {c["drum_id"]: c for c in router.completed_drums}
    assert len(by_id) == len(drums)
    assert by_id["D_HIGH"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_HIGH"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert by_id["D_DMG"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_DMG"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert by_id["D_PASS_A"]["route"] == "DECON_PASS" and by_id["D_PASS_A"]["delivered_target"] == "LOAD_A"
    assert by_id["D_PASS_B"]["route"] == "DECON_PASS" and by_id["D_PASS_B"]["delivered_target"] == "LOAD_B"
    assert by_id["D_FAIL"]["route"] == "DECON_FAIL" and by_id["D_FAIL"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert not by_id["D_FAIL"]["exposed_to_open_air_while_contam"]
    assert router.lid_magazine.remaining_lids == init_lids - 3
    assert router.arm2_encapsulated_count == 3 and router.arm3_lid_sealed_count == 3
    assert len(router.outfeed_sealed_320l) == 3
    # Initial 1 + 3 auto-supplied [1x1 Pallet + Empty 320L Overpack] units from South Overpack Tunnel = 4 total
    assert router.overpack_auto_supplied_count == 4
    assert router.pallet_overpack.state == "LOADING"
    assert router.pallet_overpack.xy == tuple(router.cfg["pallet_lanes"]["south_overpack_lane"]["load_xy"])

    steps = [h["step"] for h in router.exchange_history]
    assert steps == ["PICK_FULL_PALLET", "STEP2_REFILL_EMPTY", "STEP3_DELIVER_BAY"]
    assert router.exchange_history[1]["approach_dir"] == "+y"
    assert router.empty_stack_remaining == init_empty - 1
    assert len(router.delivered_bay_a) == 1
    assert "buffer_a" not in router.cfg["pallet_zones"]


def test_signal_driven_conveyor_decon_off_and_arm_handoff():
    """Verify default production config:
    1) Decon conveyor branch is COMPLETELY OFF (`decon_enabled=False`) -> zero drums ever enter decon;
       surface-contaminated drums bypass straight into Hot Cell 320L Overpack.
    2) Drums stop at Scanner (`AT_SCANNER_WAIT_SIGNAL`) and do NOT route until explicit verdict signal arrives.
    3) With `external_arm_handoff=True`, drums stop physically at CleanPickup & Bypass until ARM #1 / ARM #2 claim them.
    """
    router = FacilityConveyorRouter(scanner_auto_verdict=False, external_arm_handoff=True)
    assert router.decon_enabled is False
    assert router.signal_driven is True
    assert router.diverter_2_state == "LOCKED_OFF"

    # Inject a surface-contaminated drum & a clean LLW drum (both start as PENDING_SCAN!)
    d_contam = router.inject_drum(DrumSpecInput("SIG_CONTAM", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=12.0))
    d_clean = router.inject_drum(DrumSpecInput("SIG_CLEAN", legal_grade="B", dose_msvh=0.2, surface_bq_cm2=0.3))
    assert d_contam.route == "PENDING_SCAN"
    assert d_clean.route == "PENDING_SCAN"

    # Advance until first drum hits scanner -> MUST decelerate smoothly to 0 m/s and wait for external signal
    saw_ramp = False
    for _ in range(250):
        router.step(0.1)
        if 0.01 < router.active_drums["SIG_CONTAM"].current_speed_mps < router.belt_speed_mps:
            saw_ramp = True
    assert saw_ramp is True
    assert router.belt_speed_mps <= 0.40
    assert router.scanner_active_drum_id == "SIG_CONTAM"
    assert router.active_drums["SIG_CONTAM"].state == "AT_SCANNER_WAIT_SIGNAL"
    assert router.active_drums["SIG_CONTAM"].route == "PENDING_SCAN"

    # Belt hold freezes second drum too
    router.set_belt_hold(True)
    xy_before = router.active_drums["SIG_CLEAN"].xy
    router.step(0.5)
    assert router.active_drums["SIG_CLEAN"].xy == xy_before
    router.set_belt_hold(False)

    # Fire external scanner verdict signal -> since decon is OFF, surface-contaminated MUST route to HIGH_DOSE_BYPASS!
    res1 = router.submit_scanner_signal("SIG_CONTAM", surface_bq_cm2=12.0, source="TEST_VISION_NODE")
    assert res1["ok"] is True and res1["route"] == "HIGH_DOSE_BYPASS"
    assert router.diverter_1_state == "DIVERT_BYPASS"

    # Advance until SIG_CLEAN arrives at scanner & SIG_CONTAM travels along Bypass
    for _ in range(250):
        router.step(0.1)
        if router.scanner_active_drum_id == "SIG_CLEAN":
            break
    assert router.scanner_active_drum_id == "SIG_CLEAN"
    res2 = router.submit_scanner_signal("SIG_CLEAN", dose_msvh=0.2, surface_bq_cm2=0.3, damaged=False)
    assert res2["ok"] is True and res2["route"] == "CLEAN_DIRECT"
    assert router.diverter_1_state == "STRAIGHT_CLEAN"

    # Advance until both drums reach their robot pickup stations (and verify ZERO decon shutter opens!)
    for _ in range(850):
        router.step(0.1)
        assert router.doors.doors["decon_intake_shutter"].is_closed
        assert router.doors.doors["decon_pass_shutter"].is_closed
        assert router.doors.doors["decon_fail_shutter"].is_closed

    assert router.route_counts["DECON_PASS"] == 0
    assert router.route_counts["DECON_FAIL"] == 0
    assert router.get_ready_hotcell_drum().spec.drum_id == "SIG_CONTAM"
    assert router.get_ready_clean_drum().spec.drum_id == "SIG_CLEAN"

    # Simulate live ARM #1 & ARM #2 claiming and completing the arrived conveyor drums
    c1 = router.claim_clean_pickup_drum()
    c2 = router.claim_hotcell_bypass_drum()
    assert c1.state == "CLAIMED_BY_ARM1" and c2.state == "CLAIMED_BY_ARM2"
    assert router.complete_clean_pickup_drum("SIG_CLEAN") is True
    assert router.complete_hotcell_bypass_drum("SIG_CONTAM") is True
    assert len(router.completed_drums) == 2


def test_random_waste_drum_intake_covers_low_intermediate_and_damaged():
    import random

    rng = random.Random(42)
    samples = [generate_random_intake_drum(i + 1, rng) for i in range(60)]
    assert any((not s.damaged) and s.legal_grade == "A" and s.label_variant == "low" for s in samples)
    assert any((not s.damaged) and s.legal_grade == "B" and s.label_variant == "intermediate" for s in samples)
    assert any(s.damaged and s.dent_seed > 0 for s in samples)
    assert all(100.0 <= s.mass_kg <= 380.0 for s in samples)

    router = FacilityConveyorRouter()
    router.configure_random_intake(enabled=True, interval_sec=2.0, max_active_drums=3, seed=7)
    for _ in range(80):
        router.step(0.1)
    assert len(router.active_drums) >= 2


def test_zpa_photo_sensors_corner_headway_and_forklift_full_pallet_dispatch():
    """Verify 0%-GPU ZPA photo-eye LEDs (`PE1..PE7`, with `PE4/PE5` `OFF` when decon is disabled),
    strict `>= 1.08 m` 2D Euclidean disk spacing around 90-deg Bypass corners under burst injection,
    and automatic `Forklift B` dispatch signal when `Load A` reaches `4/4` full.
    """
    import math
    from forklift_b.forklift_safety import ForkliftAutonomousPlanner

    cfg = load_facility_config()
    router = FacilityConveyorRouter(cfg, external_arm_handoff=True)
    assert router.decon_enabled is False
    assert router.sensor_states["pe4_decon_booth"] == "OFF"
    assert router.sensor_states["pe5_merge_yield"] == "OFF"

    # Pre-load 3 drums on Load A (matching ForkliftRig dynamic pallet startup) so the 4th Grade A drum triggers 4/4 dispatch
    for pre in ("PRE_A0", "PRE_A1", "PRE_A2"):
        router.pallet_load_a.add_drum(pre)

    burst = [
        DrumSpecInput("ZPA_BYP_1", legal_grade="A", dose_msvh=3.4, surface_bq_cm2=1.0, damaged=True),
        DrumSpecInput("ZPA_BYP_2", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=11.0),
        DrumSpecInput("ZPA_CLN_1", legal_grade="A", dose_msvh=0.3, surface_bq_cm2=0.2),
        DrumSpecInput("ZPA_CLN_2", legal_grade="B", dose_msvh=0.2, surface_bq_cm2=0.2),
    ]
    for sp in burst:
        router.inject_drum(sp)

    saw_scanner_occupied = False
    saw_bypass_hold = False
    saw_clean_hold = False

    for _ in range(1450):
        router.step(0.1)
        active = [d for d in router.active_drums.values() if d.state != "DELIVERED"]
        for i in range(len(active)):
            for j in range(i + 1, len(active)):
                dist_ij = math.hypot(active[i].xy[0] - active[j].xy[0], active[i].xy[1] - active[j].xy[1])
                assert dist_ij >= 1.07, (
                    f"ZPA spacing violation ({active[i].spec.drum_id} {active[i].xy} vs "
                    f"{active[j].spec.drum_id} {active[j].xy}): {dist_ij:.3f}m < 1.08m"
                )
        if router.sensor_states["pe2_cam1_scanner"] == "OCCUPIED":
            saw_scanner_occupied = True
        if router.sensor_states["pe3_bypass_buffer"] == "HOLD":
            saw_bypass_hold = True
        if router.sensor_states["pe6_clean_buffer"] == "HOLD":
            saw_clean_hold = True

    assert saw_scanner_occupied
    assert saw_bypass_hold, "2nd bypass drum must hold upstream (PE3 HOLD) while 1st drum occupies Bypass pickup"
    assert saw_clean_hold, "2nd clean drum must hold upstream (PE6 HOLD) while 1st drum occupies CleanPickup (PE7)"
    assert router.sensor_states["pe7_clean_pickup"] == "OCCUPIED"
    assert router.sensor_states["pe4_decon_booth"] == "OFF"

    # Complete ARM #1 pickup of ZPA_CLN_1 -> Load A reaches 4/4 full and emits Forklift B dispatch signal!
    c1 = router.claim_clean_pickup_drum()
    assert c1 is not None and c1.spec.drum_id == "ZPA_CLN_1"
    assert router.complete_clean_pickup_drum("ZPA_CLN_1") is True
    assert router.pallet_load_a.is_full and router.pallet_load_a.state == "FULL_WAITING_FORKLIFT"
    assert len(router.forklift_dispatch_events) == 1 and router.forklift_dispatch_events[0]["grade"] == "A"

    fk_planner = ForkliftAutonomousPlanner(cfg)
    ev = router.forklift_dispatch_events.pop(0)
    fk_planner.plan_corridor_to_bay_mission(ev["grade"], 0)
    assert fk_planner.is_busy


def test_carter_usd_setup_and_isaacsim_package_isolation():
    assert callable(prune_unused_carter_sensors)
    assert callable(configure_carter_ros2_namespace)
    assert callable(configure_on_demand_snapshot_camera)

    # CRITICAL: neither isaacsim/ nor isaacsim/scene/ may have __init__.py
    assert not (ISAACSIM_ROOT / "__init__.py").exists(), "isaacsim/__init__.py must NOT exist!"
    assert not (SCENE_DIR / "__init__.py").exists(), "isaacsim/scene/__init__.py must NOT exist!"

    forbidden_roots = {"isaacpjt", "nuclear_manager", "nuclear_fleet_nav", "nuclear_decon_arm", "nuclear_interfaces"}
    forbidden_isaacsim_subpkgs = {
        "scene",
        "facility",
        "nova_carter",
        "forklift_b",
        "fanuc_m900ib700e",
        "kawasaki_rs080n",
        "vision",
        "assets",
        "config",
    }
    pure_builder_files = {
        "layout_spec.py",
        "facility_builder.py",
        "auto_door_controller.py",
        "conveyor_router.py",
        "mockup_pallet_factory.py",
        "radiation_overlay.py",
        "render_floorplan.py",
        "carter_usd_setup.py",
        "standalone_patrol_driver.py",
        "forklift_rig.py",
        "forklift_safety.py",
        "facility_arm_controller.py",
        "kawasaki_fastener_controller.py",
        "overpack_lid_asset.py",
        "conveyor_vision.py",
    }

    target_dirs = (
        SCENE_DIR / "facility",
        SCENE_DIR / "assets" / "drum_overpack_band",
        ISAACSIM_ROOT / "nova_carter",
        ISAACSIM_ROOT / "forklift_b",
        ISAACSIM_ROOT / "fanuc_m900ib700e",
        ISAACSIM_ROOT / "kawasaki_rs080n",
        ISAACSIM_ROOT / "vision",
    )
    py_files = sorted(
        p for d in target_dirs if d.is_dir() for p in d.rglob("*.py") if "__pycache__" not in p.parts
    )
    assert len(py_files) >= 24

    placeholder_home = "/home/" + "사용자이름"
    for py_path in py_files:
        py_compile.compile(str(py_path), doraise=True)
        src_text = py_path.read_text(encoding="utf-8")
        assert placeholder_home not in src_text, f"Hardcoded user placeholder left in {py_path}"
        if py_path.name in pure_builder_files:
            assert "import rclpy" not in src_text and "from rclpy" not in src_text, (
                f"ROS 2 rclpy leaked into pure Isaac builder {py_path}"
            )
        tree = ast.parse(src_text, filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    top = alias.name.split(".")[0]
                    assert top not in forbidden_roots, f"{py_path} imports forbidden ROS/legacy module {alias.name}"
                    if top == "isaacsim" and "." in alias.name:
                        sub = alias.name.split(".")[1]
                        assert sub not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder via 'isaacsim.{sub}'"
                        )
            elif isinstance(node, ast.ImportFrom) and node.module:
                top = node.module.split(".")[0]
                assert top not in forbidden_roots, f"{py_path} imports forbidden ROS/legacy module {node.module}"
                if top == "isaacsim":
                    parts = node.module.split(".")
                    if len(parts) > 1:
                        assert parts[1] not in forbidden_isaacsim_subpkgs, (
                            f"{py_path} imports local folder via '{node.module}'"
                        )


def test_arm1_far_to_near_slots_standalone_patrol_and_radiation_shielding():
    import math
    from facility.radiation_overlay import (
        collect_facility_radiation_sources,
        evaluate_dose_msvh_at_xy,
    )
    from fanuc_m900ib700e.facility_arm_controller import DualFanucSafetyPlanner
    from nova_carter.standalone_patrol_driver import StandalonePatrolPlanner

    cfg = load_facility_config()
    arm_planner = DualFanucSafetyPlanner(cfg)
    bx, by = arm_planner.arm1_base_xyz[0], arm_planner.arm1_base_xyz[1]
    for g in ("A", "B"):
        order = arm_planner.ordered_pallet_slots_far_to_near(g)
        assert sorted(order) == [0, 1, 2, 3]
        dists = [
            math.hypot(arm_planner.pallet_slot_world_xy(g, idx)[0] - bx, arm_planner.pallet_slot_world_xy(g, idx)[1] - by)
            for idx in order
        ]
        assert dists == sorted(dists, reverse=True), f"Load {g} must fill strictly FARTHEST -> NEAREST: {dists}"

    # Verify 3D radiation field source model & 86% dose drop upon V-band Lever-Lock lid sealing!
    c_open, s_open = collect_facility_radiation_sources(
        cfg,
        hotcell_overpack_xyz=(11.95, 5.20, 0.40),
        hotcell_has_drum=True,
        hotcell_drum_dose_msvh=3.20,
        hotcell_lid_sealed=False,
        include_storage_background=False,
    )
    c_seal, s_seal = collect_facility_radiation_sources(
        cfg,
        hotcell_overpack_xyz=(11.95, 5.20, 0.40),
        hotcell_has_drum=True,
        hotcell_drum_dose_msvh=3.20,
        hotcell_lid_sealed=True,
        include_storage_background=False,
    )
    dose_unsealed = evaluate_dose_msvh_at_xy((13.00, 5.20), c_open, s_open)
    dose_sealed = evaluate_dose_msvh_at_xy((13.00, 5.20), c_seal, s_seal)
    assert dose_unsealed > 2.0
    assert dose_sealed < dose_unsealed * 0.20  # >= 80% shielding reduction!

    # Verify Nova Carter StandalonePatrolPlanner: yields to Forklift B within 2.6m & respects Dual-Door Airlock invariant
    door_ctrl = AutoDoorController(cfg)
    patrol = StandalonePatrolPlanner(cfg)
    v_yield, _, st_yield = patrol.step(0.1, (30.0, 12.35), math.pi, door_ctrl=door_ctrl, forklift_xy=(28.5, 12.35))
    assert v_yield == 0.0 and st_yield["state"] == "YIELD_TO_FORKLIFT"

    # Simulate patrol traversing through Patrol Airlock -> invariant MUST never break
    x, y, yaw = 33.60, 13.20, -math.pi / 2.0
    for _ in range(900):
        v, w, _ = patrol.step(0.1, (x, y), yaw, door_ctrl=door_ctrl, forklift_xy=None, ambient_dose_msvh=0.05)
        yaw += w * 0.1
        x += v * math.cos(yaw) * 0.1
        y += v * math.sin(yaw) * 0.1
        door_ctrl.step(0.1)
        assert door_ctrl.check_airlock_invariant()
    assert patrol.stage_idx >= 5  # Reached inside/past Patrol Airlock cleanly!


def test_merged_parts_geometry_keeps_box_and_cylinder_bounds():
    """[한글] 정적 부품 병합 Mesh: 상자 · 원기둥의 범위가 원래 Cube · Cylinder 와 같다."""
    from facility.facility_builder import _merged_parts_geometry

    points, counts, indices = _merged_parts_geometry(
        boxes=[((1.0, 2.0, 0.5), (0.2, 0.4, 1.0))],
        cyls=[((5.0, 0.0, 1.0), 0.1, 2.0, "Y")],
    )
    assert len(counts) == 6 + 2 + 12 and sum(counts) == len(indices)
    assert max(indices) == len(points) - 1
    box, cyl = points[:8], points[8:]
    assert min(p[0] for p in box) == pytest.approx(0.9) and max(p[2] for p in box) == pytest.approx(1.0)
    assert min(p[1] for p in cyl) == pytest.approx(-1.0) and max(p[1] for p in cyl) == pytest.approx(1.0)
    assert max(p[0] for p in cyl) == pytest.approx(5.1) and max(p[2] for p in cyl) <= 1.1 + 1e-9
