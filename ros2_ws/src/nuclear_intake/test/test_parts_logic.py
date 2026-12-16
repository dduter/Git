"""cams · arm1 · repack 부분의 판단 로직 (rclpy 없이): 카메라 판정 합치기, Cam2 윗면 맞추기, 팔레트 장부, 터널 · 레인,
ARM #1 · ARM #2 노드의 작업 판단, 라인 배치의 부분 읽기, 게이트에서 카메라 판정 기다리기."""
from pathlib import Path
import json
import math
import sys

import numpy as np
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_intake.logic.arms import Arm1Logic, Arm2Logic  # noqa: E402
from nuclear_intake.logic.conveyor import ConveyorLogic  # noqa: E402
from nuclear_intake.logic.lane import HOLD, IN, OUT, LaneLogic, LaneSpec  # noqa: E402
from nuclear_intake.logic.layout import parse_layout  # noqa: E402
from nuclear_intake.logic.pallets import PalletBook  # noqa: E402
from nuclear_intake.logic.pickup import check_pickup  # noqa: E402
from nuclear_intake.logic.tunnel import TunnelLogic, TunnelSpec  # noqa: E402
from nuclear_intake.logic.verdicts import combine  # noqa: E402

DT = 1.0 / 120.0
BEAMS = ("entry", "main_exit", "branch_exit")

TUNNEL = dict(belt_z=0.0, half_width=0.4, seam_u=0.0, end_u=10.0, stand_u=8.0, stop_lead=0.05, hold_u=5.0,
              occupied_radius=0.35, drum_rim_radius=0.3, shutter_u=7.0, shutter_open_before=0.4, shutter_close_after=0.4,
              shutter_speed=0.5, shutter_height=1.0, stop_time_s=0.3, start_time_s=0.5, restart_delay_s=0.5,
              beam_debounce_s=0.03, stand_beam=False, takeaway_after_s=30.0)
LANE = dict(lane_half=0.6, pallet_half=0.5, lead=0.05, hold_gap=0.2, exit_b=5.0, dock_restart_delay_s=0.5, door_b=3.0,
            door_open_before=0.3, door_close_after=0.3, door_speed=0.5, door_width=1.6, stop_time_s=0.3, start_time_s=0.5,
            seal_stand_in_s=2.0, dock_dwell_s=5.0, settle_s=0.5, max_attempts=2, drop_release="auto", drop_height_m=0.15)
LOCATOR = dict(stand=dict(max_attempts=2, retry_s=1.0, nominal_xy=[0.0, 0.0], max_offset_m=0.05),
               overpack=dict(max_attempts=2, retry_s=1.0, nominal_xy=[5.0, 0.0], max_offset_m=0.05))


def _layout(parts=("line", "cams", "arm1", "repack"), pickup=True):
    data = dict(
        version=1, line_path="/World/IntakeLine", belt_speed_mps=0.32, beam_debounce_s=0.03, belts=["Main", "Outfeed"],
        junctions=[dict(name="Bypass", route="divert", beams=list(BEAMS), arm_open_deg=40.0, arm_swing_time_s=0.8)],
        routes=["straight", "divert"],
        end_stop=dict(junction="Bypass", end_beam="end", entry_junction="Bypass", entry_beam="main_exit",
                      stop_time_s=0.3, start_time_s=0.5, restart_delay_s=0.5, entry_guard_m=0.2),
        feed=dict(interval_s=4.0, count=3, first_delay_s=1.0),
        routing=dict(dose_limit_msvh=2.0, on_no_result="divert", label_divert_on=["MISMATCH"]),
        parts=list(parts),
        cameras=dict(gate_wait_s=1.0, vote="any", shape_enabled=True, cameras=["cam1", "entrance"],
                     images=dict(cam1=dict(rgb="/intake/cam1/rgb", depth="/intake/cam1/depth"),
                                 entrance=dict(rgb="/intake/entrance/rgb", depth="/intake/entrance/depth")),
                     manifest_topic="/intake/sim/manifest", inspection=dict(views=[], models=["anomalydino"]),
                     shots=[dict(name="gate_115", kind="damage", camera="cam1", upstream=1.15),
                            dict(name="label_085", kind="label", camera="cam1", upstream=0.85),
                            dict(name="ent_120", kind="damage", camera="entrance", upstream=1.2)],
                     pickup=dict(camera="cam2", radius_m=0.3, max_offset_m=0.02, max_height_error_m=0.035, max_tilt_deg=3.0,
                                 focal_ratio=1.0, expected_z=0.9, camera_z=2.05) if pickup else None),
        arm1=dict(grades=["A", "B"], order={"A": [3, 2, 1, 0], "B": [3, 2, 1, 0]}, slots=4, settle_s=0.5, max_attempts=2,
                  exchange_after_s=3.0, grade_of_label={"MLW": "A", "LLW": "B"}),
        repack=dict(tunnel=TUNNEL, lane=LANE, locator=LOCATOR),
    )
    return parse_layout(json.dumps(data))


def _beams(**blocked):
    names = BEAMS + ("end",)
    return {"Bypass": {b: bool(blocked.get(b, False)) for b in names}}


# ---------------------------------------------------------------------- 카메라 판정
def _verdict(camera, views, flags, shape=None, label=None, ok=True, missing=()):
    return dict(camera=camera, server_ok=ok, views=list(views), appearance_flags=list(flags),
                shape_flags=list(shape or [False] * len(views)), shape_used=shape is not None, missing=list(missing),
                label_status=label, label_kind="MLW" if label else "", label_serial="")


def test_combine_shape_splits_damage_from_stain():
    stain = combine([_verdict("cam1", ["a"], [True], shape=[False]), _verdict("entrance", ["b"], [False], shape=[False])],
                    ["a", "b"], True)
    assert stain["damaged"] is False and stain["contaminated"] is True and stain["stain_hits"] == ["a"]
    dent = combine([_verdict("cam1", ["a"], [True], shape=[True])], ["a"], True)
    assert dent["damaged"] is True and dent["hits"] == ["a"]


def test_combine_missing_view_is_never_normal():
    judged = combine([_verdict("cam1", ["a"], [False])], ["a", "b"], False)
    assert judged["damaged"] is None and judged["missing"] == ["b"]


def test_combine_picks_best_label():
    judged = combine([_verdict("cam1", ["a"], [False], label="RETAKE"), _verdict("entrance", ["b"], [False], label="PASS")],
                     ["a", "b"], False)
    assert judged["label"]["status"] == "PASS"


# ---------------------------------------------------------------------- Cam2
def _top_depth(dx=0.0, dy=0.0, top_z=0.9, camera_z=2.05, size=256, radius=0.3):
    """아래를 보는 카메라 (focal_ratio 1) 앞의 원판 윗면 깊이 영상."""
    rows, cols = np.indices((size, size))
    depth = np.full((size, size), camera_z - 0.0, dtype=float)         # 바닥 (z = 0)
    d_top = camera_z - top_z
    x = (cols + 0.5 - size / 2) * d_top / size
    y = (size / 2 - rows - 0.5) * d_top / size
    depth[np.hypot(x - dx, y - dy) <= radius] = d_top
    return depth


def test_check_pickup_finds_offset_top():
    spec = dict(radius_m=0.3, max_offset_m=0.02, max_height_error_m=0.035, max_tilt_deg=3.0, focal_ratio=1.0)
    good = check_pickup(_top_depth(), spec, (1.0, 2.0), 2.05, 0.9)
    assert good["measured"] and good["ok"] and abs(good["x"] - 1.0) < 0.01 and abs(good["y"] - 2.0) < 0.01
    off = check_pickup(_top_depth(dx=0.05), spec, (1.0, 2.0), 2.05, 0.9)
    assert off["measured"] and not off["ok"] and abs(off["x"] - 1.05) < 0.01


def test_check_pickup_without_top():
    spec = dict(radius_m=0.3, max_offset_m=0.02, max_height_error_m=0.035, max_tilt_deg=3.0, focal_ratio=1.0)
    assert not check_pickup(np.full((64, 64), 2.05), spec, (0.0, 0.0), 2.05, 0.9)["measured"]


# ---------------------------------------------------------------------- 팔레트 장부
def test_pallet_book_skips_reserved_and_placed():
    book = PalletBook({"A": (3, 2, 1, 0)}, 4)
    assert book.next_slot("A") == 3
    book.reserve("A", 3, 10)
    assert book.next_slot("A") == 2
    book.place("A", 3, 10)
    book.release("A", 3)
    assert book.next_slot("A") == 2
    for slot, index in ((2, 11), (1, 12), (0, 13)):
        book.place("A", slot, index)
    assert book.full("A") and book.next_slot("A") is None
    assert sorted(book.clear("A")) == [10, 11, 12, 13] and book.next_slot("A") == 3


# ---------------------------------------------------------------------- 터널 · 레인
def test_tunnel_stops_stand_and_holds_queue():
    logic = TunnelLogic(TunnelSpec.from_layout(TUNNEL))
    t = 0.0
    for _ in range(60):
        t += DT
        factors = logic.update(t, DT, [[7.98, 0.0, 0.0, 0.02], [6.0, 0.0, 0.0, 2.0]])
    assert logic.stand_stop and factors["Stand"] == 0.0
    assert logic.hold and factors["East"] == 0.0
    for _ in range(200):                                    # 받침 드럼을 가져감 -> restart_delay 뒤 다시 돎
        t += DT
        factors = logic.update(t, DT, [])
    assert not logic.stand_stop and factors["Stand"] == 1.0


def test_tunnel_shutter_opens_for_drum():
    logic = TunnelLogic(TunnelSpec.from_layout(TUNNEL))
    t = 0.0
    for _ in range(300):
        t += DT
        logic.update(t, DT, [[7.0, 0.0, 0.0, 1.0]])
    assert logic.shutter == 1.0


def test_lane_holds_then_ships_and_accepts_next():
    logic = LaneLogic(LaneSpec.from_layout(LANE), start_holding_at=0.0)
    assert logic.mode == HOLD and logic.can_ship and logic.ship()
    t, b = 0.0, 0.0
    logic.update(t, DT, [[0.0, b]])
    assert logic.mode == OUT
    while logic.mode == OUT and t < 30.0:
        t += DT
        b += 0.3 * DT * logic.factor["Transfer"]
        logic.update(t, DT, [[0.0, b]])
    assert logic.mode == IN and logic.ships == 1


# ---------------------------------------------------------------------- ARM #1
def _arm1():
    logic = Arm1Logic(_layout().arm1)
    logic.on_state(dict(t=1.0, ready=True, failed=None, busy=False, phase="", estop=False))
    return logic


def test_arm1_retries_then_stand_in():
    logic = _arm1()
    gid = logic.submit(dict(drum_index=5, grade="A", pick_xy=[1.0, 2.0]))
    job = logic.step()[0]
    assert job["op"] == "palletize" and job["slot"] == 3 and job["pick_xy"] == [1.0, 2.0]
    logic.on_event(dict(job=job["job"], op="palletize", index=5, t=2.0, outcome="not_grasped"))
    job = logic.step()[0]
    assert job["op"] == "palletize" and logic.goals[gid]["attempts"] == 2
    logic.on_event(dict(job=job["job"], op="palletize", index=5, t=3.0, outcome="not_grasped"))
    job = logic.step()[0]
    assert job["op"] == "stand_in"
    logic.on_event(dict(job=job["job"], op="stand_in", index=5, t=3.1, outcome="stand_in"))
    assert logic.result(gid)["outcome"] == "stand_in" and logic.book.next_slot("A") == 3


def test_arm1_waits_for_busy_robot_and_exchanges_full_pallet():
    logic = _arm1()
    for i in range(4):
        gid = logic.submit(dict(drum_index=i, grade="B"))
        job = logic.step()[0]
        logic.on_event(dict(job=job["job"], op="palletize", index=i, t=2.0 + i, outcome="placed", grade="B", slot=job["slot"]))
        assert logic.result(gid)["outcome"] == "placed"
    assert logic.book.full("B") and "B" in logic.exchange_at
    gid = logic.submit(dict(drum_index=9, grade="B"))
    assert logic.step() == []                               # 팔레트가 차서 기다림
    logic.on_state(dict(t=10.0))
    jobs = logic.step()
    assert [j["op"] for j in jobs] == ["exchange"] and jobs[0]["indices"] == [0, 1, 2, 3]
    logic.on_event(dict(job=jobs[0]["job"], op="exchange", t=10.1, outcome="exchanged", grade="B"))
    job = logic.step()[0]
    assert job["op"] == "palletize" and job["slot"] == 3 and logic.goals[gid]["result"] is None
    logic.on_state(dict(t=11.0, busy=True))
    assert logic.step() == []


def test_arm1_plan_failure_goes_to_stand_in():
    logic = _arm1()
    gid = logic.submit(dict(drum_index=2, grade="A"))
    job = logic.step()[0]
    logic.on_event(dict(job=job["job"], op="palletize", index=2, t=2.0, outcome="plan_failed", detail="IK"))
    assert logic.step()[0]["op"] == "stand_in" and logic.goals[gid]["state"] == "stand_in"


# ---------------------------------------------------------------------- ARM #2
def _arm2():
    logic = Arm2Logic(_layout().repack)
    logic.on_state(dict(t=0.0, ready=True, failed=None, busy=False, phase="", estop=False))
    logic.on_unit(dict(event="at_load", unit=1, t=0.0, drum=None))
    return logic


def test_arm2_locates_overpack_and_drum_then_packs():
    logic = _arm2()
    logic.on_state(dict(t=1.0))
    job = logic.step()[0]
    assert job["op"] == "locate_overpack" and job["unit"] == 1
    logic.on_event(dict(job=job["job"], op="locate_overpack", unit=1, t=1.0, outcome="measured", ok=True, xy=[5.0, 0.0]))
    gid = logic.submit(dict(drum_index=7))
    logic.on_state(dict(t=2.0))
    job = logic.step()[0]
    assert job["op"] == "locate_drum"
    logic.on_event(dict(job=job["job"], op="locate_drum", index=7, t=2.0, outcome="measured", ok=True, xy=[0.0, 0.01]))
    job = logic.step()[0]
    assert job["op"] == "pack" and job["drop"] is None and job["unit"] == 1
    assert logic.ready_unit() is None                        # 넣는 중인 오버팩은 다른 목표가 잡지 않음
    logic.on_event(dict(job=job["job"], op="pack", index=7, unit=1, t=5.0, outcome="placed"))
    assert logic.result(gid)["outcome"] == "placed" and logic.result(gid)["unit"] == 1


def test_arm2_unverified_drum_drops_from_above_and_stand_in_after_misses():
    logic = _arm2()
    logic.on_state(dict(t=1.0))
    job = logic.step()[0]
    logic.on_event(dict(job=job["job"], op="locate_overpack", unit=1, t=1.0, outcome="measured", ok=True, xy=[5.0, 0.0]))
    gid = logic.submit(dict(drum_index=3))
    for t in (2.0, 3.0):                                     # 두 번 검증 실패 -> 맞춘 값 (명목 자리 근처)
        logic.on_state(dict(t=t))
        job = logic.step()[0]
        assert job["op"] == "locate_drum"
        logic.on_event(dict(job=job["job"], op="locate_drum", index=3, t=t, outcome="measured", ok=False, xy=[0.01, 0.0],
                            physx_xy=[0.0, 0.0], reason="rms"))
    job = logic.step()[0]
    assert job["op"] == "pack" and job["pick_source"] == "locator_unverified" and job["drop"]
    logic.on_event(dict(job=job["job"], op="pack", index=3, unit=1, t=4.0, outcome="not_placed"))
    job = logic.step()[0]
    assert job["op"] == "stand_in_pack" and job["unit"] == 1
    logic.on_event(dict(job=job["job"], op="stand_in_pack", index=3, unit=1, t=4.5, outcome="stand_in_packed"))
    assert logic.result(gid)["outcome"] == "stand_in_packed"


# ---------------------------------------------------------------------- 라인 배치 · conveyor
def test_layout_reads_only_given_parts():
    full = _layout()
    assert full.cameras.views() == ("gate_115", "ent_120") and full.arm1.grades == ("A", "B")
    assert full.repack.tunnel.stand_u == 8.0 and full.repack.lane.exit_b == 5.0
    line_only = _layout(parts=("line",))
    assert line_only.cameras is None and line_only.arm1 is None and line_only.repack is None


def _tick(logic, t, seq, **beams):
    return logic.tick(seq, t, _beams(**beams))


def test_gate_waits_for_camera_verdicts_and_holds_main():
    logic = ConveyorLogic(_layout(parts=("line", "cams")))
    _tick(logic, 0.0, 0)
    logic.fed(dict(index=1, t=0.0, serial="S1", grade="A"))
    assert logic.gate(dict(index=1, t=0.1, dose_measured_msvh=0.5, source="cameras",
                           preset=dict(damaged=False, contaminated=False))) is None
    cmd = _tick(logic, 0.6, 1)
    assert cmd["belts"]["Main"] < 1.0                        # 판정을 기다리는 동안 본선이 섬
    logic.verdict(dict(_verdict("cam1", ["gate_115"], [True], shape=[True]), drum_index=1, stage="gate"))
    logic.verdict(dict(_verdict("entrance", ["ent_120"], [False], shape=[False]), drum_index=1, stage="gate"))
    _tick(logic, 0.61, 2)
    decided = logic.take_decided()
    assert [(route, d["index"]) for route, _, d in decided] == [("divert", 1)]
    assert decided[0][2]["verdict_source"] == "cameras"


def test_gate_record_carries_camera_judgement_for_monitor():
    logic = ConveyorLogic(_layout(parts=("line", "cams")))
    _tick(logic, 0.0, 0)
    logic.fed(dict(index=1, t=0.0, serial="S1", grade="A"))
    logic.gate(dict(index=1, t=0.1, dose_measured_msvh=0.5, source="cameras", preset=dict(damaged=False, contaminated=False)))
    logic.verdict(dict(_verdict("cam1", ["gate_115"], [True], shape=[False], label="PASS"), drum_index=1, stage="gate"))
    logic.verdict(dict(_verdict("entrance", ["ent_120"], [False], shape=[False]), drum_index=1, stage="gate"))
    _tick(logic, 0.61, 1)
    (route, reasons, drum), = logic.take_decided()
    record = logic.gate_record(route, reasons, drum)
    assert record["index"] == 1 and record["route"] == route and record["reasons"] == list(reasons)
    assert record["gate_source"] == "cameras" and record["source"] == "cameras"
    assert record["damaged"] is False and record["contaminated"] is True and record["stain_hits"] == ["gate_115"]
    assert record["label_status"] == "PASS" and record["dose_measured_msvh"] == 0.5
    assert record["dose_limit_msvh"] == logic.layout.routing.dose_limit_msvh
    json.dumps(record)                                       # conveyor 노드가 그대로 JSON 으로 냄


def test_cameras_layout_needs_image_topics_and_the_inspection_spec():
    layout = _layout(parts=("line", "cams"))
    cams = layout.cameras
    assert cams.images["cam1"]["rgb"] == "/intake/cam1/rgb" and cams.manifest_topic == "/intake/sim/manifest"
    assert cams.inspection["models"] == ["anomalydino"]
    base = json.loads(json.dumps(dict(cameras=dict(gate_wait_s=1.0, vote="any", shape_enabled=True, cameras=["cam1"],
                                                   images=dict(cam1=dict(rgb="/intake/cam1/rgb")),
                                                   manifest_topic="/m", inspection=dict(), shots=[]))))
    from nuclear_intake.logic.layout import _cameras
    assert _cameras(base["cameras"]).images == {"cam1": {"rgb": "/intake/cam1/rgb"}}
    no_rgb = dict(base["cameras"], images=dict(cam1=dict(depth="/d")))
    with pytest.raises(ValueError, match="rgb"):
        _cameras(no_rgb)
    no_spec = dict(base["cameras"]); no_spec.pop("inspection")
    with pytest.raises(ValueError, match="inspection"):
        _cameras(no_spec)


def test_gate_timeout_without_server_uses_preset():
    logic = ConveyorLogic(_layout(parts=("line", "cams")))
    _tick(logic, 0.0, 0)
    logic.gate(dict(index=2, t=0.0, dose_measured_msvh=0.5, source="cameras", preset=dict(damaged=False, contaminated=False)))
    _tick(logic, 1.01, 1)
    (route, _, drum), = logic.take_decided()
    assert route == "straight" and drum["verdict_source"] == "preset" and logic.gate_timeouts == 1


def test_pickup_requests_cam2_then_sends_arm1_goal():
    logic = ConveyorLogic(_layout(parts=("line", "cams", "arm1")))
    _tick(logic, 0.0, 0)
    logic.fed(dict(index=4, t=0.0, serial="S4", grade="B"))
    logic.at_pickup(dict(index=4, t=1.0, error_m=0.002))
    _tick(logic, 1.6, 1)
    (request,) = logic.take_cam2_requests()
    assert request["drum"] == 4
    logic.verdict(dict(drum_index=4, camera="cam2", stage="pickup", pickup_measured=True, pickup_ok=True, pickup_x=1.0,
                       pickup_y=2.0, detail=""))
    _tick(logic, 1.7, 2)
    (goal,) = logic.take_arm1_goals()
    assert goal["drum_index"] == 4 and goal["grade"] == "B" and goal["pick_xy"] == [1.0, 2.0]


def test_estop_ramps_every_belt_down():
    logic = ConveyorLogic(_layout())
    logic.set_mode(estop=True)
    for i in range(1, 100):
        cmd = logic.tick(i, i * DT, _beams(), tunnel=dict(drums=[], stand_beam=None, mouth_busy=False),
                         lane=dict(pallets=[]))
    assert cmd["estop"] and all(v == 0.0 for v in cmd["belts"].values())
    assert all(v == 0.0 for v in cmd["tunnel"]["belts"].values()) and all(v == 0.0 for v in cmd["lane"]["belts"].values())


def test_filled_unit_ships_after_seal_stand_in():
    logic = ConveyorLogic(_layout())
    logic.unit_event(dict(event="filled", unit=1, t=0.0, drum=7))
    modes = []
    for i in range(1, int(3.0 / DT)):
        cmd = logic.tick(i, i * DT, _beams(), tunnel=dict(drums=[], stand_beam=None, mouth_busy=False),
                         lane=dict(pallets=[[0.0, 0.0]]))
        modes.append(cmd["lane"]["mode"])
    assert modes[0] == "hold" and "out" in modes
    assert math.isclose(modes.index("out") * DT, 2.0, abs_tol=0.05)
