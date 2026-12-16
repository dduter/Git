"""덮개 · 볼트 체결이 있는 재포장 (repack) 을 ROS 2 가 맡을 때의 판단 (rclpy 없이): 체결 정지 지점에 세우고 풀기, 덮개를 덮은 오버팩
내보내기, ARM #2 의 덮개 (다시 덮기 · 대역), 상단 카메라 값으로 위에서 놓기."""
from pathlib import Path
import json
import sys

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_intake.logic.arms import LEAN_DROP_REASON, Arm2Logic, drum_blocks_lid  # noqa: E402
from nuclear_intake.logic.conveyor import ConveyorLogic  # noqa: E402
from nuclear_intake.logic.lane import LaneLogic, LaneSpec  # noqa: E402
from nuclear_intake.logic.layout import parse_layout  # noqa: E402

import test_parts_logic as base  # noqa: E402

DT = base.DT
# 문은 팔레트 앞면이 door_open_before 앞에 와야 열립니다. 실제 설정(repack.yaml 1.4 m)처럼 정지 지점의 팔레트가 그 안에 들도록 둡니다
LANE = dict(base.LANE, seal_b=2.0, seal_clear=0.15, door_open_before=1.4)
DRUM_BLOCK = dict(skirt_tip_below_seat_m=0.05, pan_below_seat_m=0.026, skirt_clear_radius_m=0.32, band_radius_m=0.29)
LID = dict(max_attempts=2, regrasp_tilt_deg=10.0, settle_s=1.0, give_up_s=300.0, drum_block=DRUM_BLOCK)


def _layout():
    raw = dict(
        version=1, line_path="/World/IntakeLine", belt_speed_mps=0.32, beam_debounce_s=0.03, belts=["Main", "Outfeed"],
        junctions=[dict(name="Bypass", route="divert", beams=list(base.BEAMS), arm_open_deg=40.0, arm_swing_time_s=0.8)],
        routes=["straight", "divert"],
        end_stop=dict(junction="Bypass", end_beam="end", entry_junction="Bypass", entry_beam="main_exit",
                      stop_time_s=0.3, start_time_s=0.5, restart_delay_s=0.5, entry_guard_m=0.2),
        feed=dict(interval_s=4.0, count=3, first_delay_s=1.0),
        routing=dict(dose_limit_msvh=2.0, on_no_result="divert", label_divert_on=["MISMATCH"]),
        parts=["line", "repack"],
        repack=dict(tunnel=base.TUNNEL, lane=LANE, locator=base.LOCATOR, lid=LID, camera=True),
    )
    return parse_layout(json.dumps(raw))


def test_layout_reads_seal_stop_and_lid():
    rp = _layout().repack
    assert rp.lane.seal_b == 2.0 and rp.lid["max_attempts"] == 2 and rp.camera


def test_lane_holds_pallet_at_seal_stop_until_released():
    logic = LaneLogic(LaneSpec.from_layout(LANE), start_holding_at=None)
    t, b = 0.0, 1.0
    for _ in range(int(8.0 / DT)):                           # 출구 벨트 위 팔레트가 정지 지점까지
        t += DT
        logic.update(t, DT, [[0.0, b]])
        b += 0.3 * DT * logic.factor["LaneExit"]
    assert logic.seal_stop and logic.seal_hold and logic.factor["LaneExit"] == 0.0 and logic.door == 0.0
    assert abs(b - 2.0) < 0.1
    logic.seal_release()
    for _ in range(int(6.0 / DT)):                           # 풀리면 문이 다 열린 뒤 벨트가 돎
        t += DT
        logic.update(t, DT, [[0.0, b]])
        b += 0.3 * DT * logic.factor["LaneExit"]
    assert not logic.seal_hold and b > 2.2


def test_released_pallet_does_not_wait_for_a_door_it_is_far_from():
    """정지 지점이 문에서 멀면 (door_open_before 밖) 풀린 뒤 바로 가고, 문은 다가갈 때 열림 (기다리면 서로 기다려 멈춤)."""
    spec = LaneSpec.from_layout(dict(LANE, door_b=4.6))           # 2.0 + 0.5 < 4.6 - 1.4
    logic = LaneLogic(spec, start_holding_at=None)
    t, b = 0.0, 1.0
    for _ in range(int(8.0 / DT)):
        t += DT
        logic.update(t, DT, [[0.0, b]])
        b += 0.3 * DT * logic.factor["LaneExit"]
    assert logic.seal_hold and abs(b - 2.0) < 0.1
    logic.seal_release()
    t += DT
    logic.update(t, DT, [[0.0, b]])
    assert not logic.seal_stop and logic.door == 0.0              # 문을 기다리지 않음
    opened = 0.0
    for _ in range(int(12.0 / DT)):
        t += DT
        logic.update(t, DT, [[0.0, b]])
        b += 0.3 * DT * logic.factor["LaneExit"]
        opened = max(opened, logic.door)
    assert b > 4.6 and opened == 1.0                               # 문을 지나 도크 쪽으로, 문은 다가갈 때 열림


def test_conveyor_ships_on_lid_on_and_releases_on_seal_released():
    logic = ConveyorLogic(_layout())
    logic.unit_event(dict(event="filled", unit=1, t=0.0, drum=7))
    tick = lambda i, pallets: logic.tick(i, i * DT, base._beams(), tunnel=dict(drums=[], stand_beam=None, mouth_busy=False),  # noqa: E731
                                         lane=dict(pallets=pallets))
    for i in range(1, int(3.0 / DT)):                        # 덮개 전에는 seal_stand_in 이 지나도 내보내지 않음
        cmd = tick(i, [[0.0, 0.0]])
    assert cmd["lane"]["mode"] == "hold" and cmd["lane"]["seal_hold"] is False
    logic.unit_event(dict(event="lid_on", unit=1, t=3.0, lid_by="arm_2"))
    cmd = tick(int(3.0 / DT) + 1, [[0.0, 0.0]])
    assert cmd["lane"]["mode"] == "out"
    logic.lane.update(10.0, DT, [[0.0, 2.0]])                # 정지 지점에 섬
    assert logic.lane.seal_hold
    logic.seal_event(dict(event="released", unit=1, t=11.0))
    assert not logic.lane.seal_hold


def _arm2():
    logic = Arm2Logic(_layout().repack)
    logic.on_state(dict(t=0.0, ready=True, failed=None, busy=False, phase="", estop=False))
    logic.on_unit(dict(event="at_load", unit=1, t=0.0, drum=None))
    return logic


def test_camera_values_choose_drop_and_go_back_in_pack():
    logic = _arm2()
    logic.on_state(dict(t=1.0))
    job = logic.step()[0]
    logic.on_event(dict(job=job["job"], op="locate_overpack", unit=1, t=1.0, outcome="measured", ok=True, xy=[5.0, 0.0],
                        source="camera"))
    logic.submit(dict(drum_index=4))
    logic.on_state(dict(t=2.0))
    job = logic.step()[0]
    camera = dict(leaning=True, tight=False, hooks_on_damage=0.0, place_shift=[0.002, 0.0], pick_lower=0.04, tool_yaw_deg=15.0)
    logic.on_event(dict(job=job["job"], op="locate_drum", index=4, t=2.0, outcome="measured", ok=True, xy=[0.0, 0.0],
                        source="camera", camera=camera))
    job = logic.step()[0]
    assert job["op"] == "pack" and job["drop"] == LEAN_DROP_REASON and job["camera"] == camera


def test_lid_ready_sends_lid_then_retry_then_stand_in():
    logic = _arm2()
    logic.on_unit(dict(event="filled", unit=1, t=5.0, drum=4))
    logic.on_unit(dict(event="lid_ready", unit=1, t=6.0, attempts=0))
    logic.on_state(dict(t=6.0))
    (job,) = [j for j in logic.step() if j["op"] == "lid"]
    logic.on_event(dict(job=job["job"], op="lid", unit=1, t=6.1, outcome="started", attempt=1))
    logic.on_event(dict(job=job["job"], op="lid", unit=1, t=20.0, outcome="lid_checked", ok=False, attempts=1, tilt_deg=3.0,
                        detail="덮개 중심 9 mm"))
    assert logic.units[1]["lid"] == "retry" and not [j for j in logic.step() if j["op"].startswith("lid")]
    logic.on_unit(dict(event="lid_ready", unit=1, t=21.0, attempts=1))
    logic.on_state(dict(t=21.0))
    (job,) = [j for j in logic.step() if j["op"] == "lid"]
    logic.on_event(dict(job=job["job"], op="lid", unit=1, t=35.0, outcome="lid_checked", ok=False, attempts=2, tilt_deg=3.0,
                        detail="덮개 중심 9 mm"))
    (job,) = [j for j in logic.step() if j["op"] == "lid_stand_in"]
    assert "2 번" in job["why"]
    logic.on_event(dict(job=job["job"], op="lid_stand_in", unit=1, t=35.1, outcome="stand_in"))
    logic.on_unit(dict(event="lid_on", unit=1, t=36.0, lid_by="stand_in"))
    assert logic.units[1]["lid"] == "on" and logic.units[1]["lid_by"] == "stand_in"


def test_lid_goes_to_stand_in_when_arm2_failed():
    logic = _arm2()
    logic.on_unit(dict(event="filled", unit=1, t=5.0, drum=4))
    logic.on_state(dict(t=6.0, failed="articulation"))
    logic.on_unit(dict(event="lid_ready", unit=1, t=6.0, attempts=0))
    (job,) = [j for j in logic.step() if j["op"].startswith("lid")]
    assert job["op"] == "lid_stand_in" and "ARM #2" in job["why"]


def test_arm2_recovers_lost_at_load_from_state_snapshot():
    logic = Arm2Logic(_layout().repack)                      # 재생 직후 첫 오버팩의 at_load 를 받지 못함
    logic.on_state(dict(t=1.6, ready=True, failed=None, busy=False, phase="", estop=False,
                        units=[dict(unit=1, state="at_load", drum=None), dict(unit=2, state="infeed", drum=None)]))
    assert logic.units[1]["state"] == "at_load" and logic.units_recovered == 1
    logic.on_state(dict(t=3.0))
    (job,) = [j for j in logic.step() if j["op"] == "locate_overpack"]
    assert job["unit"] == 1
    logic.on_state(dict(t=3.2, units=[dict(unit=1, state="infeed", drum=None)]))    # 늦게 온 목록은 되돌리지 않음
    assert logic.units[1]["state"] == "at_load"


def test_drum_blocks_lid_rule():
    assert drum_blocks_lid(dict(top_below_seat_m=0.06, offset_m=0.2, tilt_deg=0.0), DRUM_BLOCK) is None     # 스커트 끝보다 낮음
    assert "덮개 판" in drum_blocks_lid(dict(top_below_seat_m=0.01, offset_m=0.0, tilt_deg=4.0, rise_mm=150.0), DRUM_BLOCK)
    assert "스커트" in drum_blocks_lid(dict(top_below_seat_m=0.03, offset_m=0.05, tilt_deg=1.0), DRUM_BLOCK)
    assert drum_blocks_lid(dict(top_below_seat_m=0.03, offset_m=0.01, tilt_deg=0.0), DRUM_BLOCK) is None


def test_blocked_drum_is_straightened_once_before_lid():
    logic = _arm2()
    logic.on_unit(dict(event="filled", unit=1, t=5.0, drum=4))
    logic.on_unit(dict(event="lid_ready", unit=1, t=6.0, attempts=0,
                       drum=4, drum_view=dict(top_below_seat_m=0.01, offset_m=0.0, tilt_deg=4.0, rise_mm=150.0)))
    logic.on_state(dict(t=6.0))
    (job,) = [j for j in logic.step() if j["op"] in ("lid", "straighten")]
    assert job["op"] == "straighten" and "덮개 판" in job["why"]
    logic.on_event(dict(job=job["job"], op="straighten", unit=1, t=6.1, outcome="straightened", detail=job["why"]))
    logic.on_unit(dict(event="lid_ready", unit=1, t=7.0, attempts=0, straightened=job["why"],
                       drum=4, drum_view=dict(top_below_seat_m=0.01, offset_m=0.0, tilt_deg=4.0)))    # 세운 뒤에는 다시 세우지 않음
    logic.on_state(dict(t=7.0))
    (job,) = [j for j in logic.step() if j["op"] in ("lid", "straighten")]
    assert job["op"] == "lid"


def test_lid_stage_gives_up_before_isaac_safety_net():
    logic = _arm2()
    logic.on_state(dict(t=5.0))
    logic.on_unit(dict(event="filled", unit=1, t=5.0, drum=4))
    logic.on_state(dict(t=5.0 + 300.0 - 31.0))
    assert not [j for j in logic.step() if j["op"] == "lid_give_up"]
    logic.on_state(dict(t=5.0 + 300.0 - 29.0, busy=True))
    (job,) = [j for j in logic.step() if j["op"] == "lid_give_up"]
    logic.on_event(dict(job=job["job"], op="lid_give_up", unit=1, t=277.0, outcome="rejected", detail="ARM #2 가 덮개를 옮기는 중"))
    assert logic.units[1]["gave_up"] is False
    logic.on_state(dict(t=290.0))
    (job,) = [j for j in logic.step() if j["op"] == "lid_give_up"]
    logic.on_event(dict(job=job["job"], op="lid_give_up", unit=1, t=290.0, outcome="gave_up", detail=job["why"]))
    assert logic.units[1]["lid"] == "gone"
