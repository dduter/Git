"""분기 장치의 형상, 빔 통과 판정, 암 제어 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests
"""
import math
from pathlib import Path
import sys

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter import diverter as dv  # noqa: E402

DT = 1.0 / 120.0
# [한글] 본선 컨베이어 y (facility_zones.yaml 의 intake_mainline). 시설을 북쪽으로 4 m 늘리며 20 -> 24 가 되었다.
MAIN_Y = float(yaml.safe_load(dv.FACILITY_CONFIG.read_text(encoding="utf-8"))["conveyors"]["intake_mainline"]["spawn_xy"][1])


def _feed_interval() -> float:
    """반입 라인의 기본 투입 간격 (intake_inspection/config/drum_mix.yaml)."""
    from intake_inspection import drum_mix

    return drum_mix.load_mix().interval_sec


@pytest.fixture(scope="module")
def spec():
    return dv.load_spec()


@pytest.fixture(scope="module")
def specs():
    return dv.load_specs()


# ---------------------------------------------------------------------------------------- 형상
def test_junction_and_directions_come_from_the_facility_config(spec):
    fac = yaml.safe_load(dv.FACILITY_CONFIG.read_text(encoding="utf-8"))["conveyors"]
    assert spec.junction_xy == tuple(float(v) for v in fac["intake_mainline"]["diverter_1_high_dose_xy"])
    assert (spec.belt_z, spec.belt_width, spec.belt_speed) == (fac["surface_z_m"], fac["belt_width_m"], fac["speed_mps"])
    assert spec.main_dir == (1.0, 0.0) and spec.branch_dir == (0.0, -1.0)      # 본선은 +X, 우회 터널은 남쪽
    assert spec.world_xy(0.0, 0.0) == spec.junction_xy
    s, t = spec.junction_st(spec.world_xy(0.7, -0.2))
    assert abs(s - 0.7) < 1e-12 and abs(t + 0.2) < 1e-12


def test_module_is_pure_python():
    text = (dv.FEATURE_DIR / "diverter.py").read_text(encoding="utf-8")
    assert "import pxr" not in text and "from pxr" not in text and "import omni" not in text and "isaacsim." not in text


def test_rails_coincide_with_the_facility_rails(spec):
    # facility_builder.py: 레일 중심은 벨트 가장자리에서 0.025 m 안쪽, 두께 0.045 m -> 안쪽 면은 축에서 0.3925 m
    assert abs(spec.rail_inner - 0.3925) < 1e-9
    rails = {box.name: box for box in spec.rails()}
    assert abs(rails["MainFar"].center[1] - (MAIN_Y + 0.415)) < 1e-9
    assert abs(rails["BranchDown"].center[0] - (3.35 + 0.415)) < 1e-9
    # 본선의 분기 쪽 레일은 분기 입구(벨트 폭)만큼 비어 있음
    up, down = rails["MainNearUp"], rails["MainNearDown"]
    assert abs((up.center[0] + up.size[0] / 2) - (3.35 - 0.44)) < 1e-9
    assert abs((down.center[0] - down.size[0] / 2) - (3.35 + 0.44)) < 1e-9
    # 통로에 드럼이 들어감
    assert spec.rail_inner - spec.drum_rim_radius > 0.05


def test_line_runs_from_the_spawn_point_to_the_pickup_point_and_to_the_first_bypass_corner(spec):
    conveyors = yaml.safe_load(dv.FACILITY_CONFIG.read_text(encoding="utf-8"))["conveyors"]
    mainline = conveyors["intake_mainline"]
    assert spec.spawn_xy == pytest.approx(tuple(mainline["spawn_xy"]))
    assert spec.world_xy(spec.downstream, 0.0) == pytest.approx(tuple(mainline["clean_pickup_xy"]))
    assert spec.scanner_xy == pytest.approx(tuple(mainline["scanner_xy"])) and spec.scanner_s < 0.0
    corner = conveyors["enclosed_bypass_tunnel"]["waypoints_xy"][1]
    # 분기 벨트 끝 = 굽이 모듈(벨트 폭 x 벨트 폭)의 입구
    end = spec.world_xy(0.0, spec.half_width + spec.branch_length)
    assert end == pytest.approx((corner[0], corner[1] + spec.half_width))


def test_belts_cover_the_line_and_move_the_right_way(spec):
    belts = spec.belts()
    main, v_main = belts["Main"]
    outfeed, v_outfeed = belts["Outfeed"]
    branch, v_branch = belts["Branch"]
    assert abs(main.center[2] + main.size[2] / 2 - spec.belt_z) < 1e-9          # 윗면이 벨트 높이
    assert v_main == v_outfeed == (spec.belt_speed, 0.0) and v_branch == (0.0, -spec.belt_speed)
    # 본선: 투입 위치보다 드럼 반지름 넘게 상류에서 시작해 픽업 받침대 끝까지. 마지막 분기점 뒤부터는 끝 구간 벨트가 이어받음
    x0, seam = main.center[0] - main.size[0] / 2, main.center[0] + main.size[0] / 2
    assert seam == pytest.approx(outfeed.center[0] - outfeed.size[0] / 2) and main.size[1:] == outfeed.size[1:]
    x1 = outfeed.center[0] + outfeed.size[0] / 2
    assert x0 < spec.spawn_xy[0] - spec.drum_rim_radius - 0.1
    assert x1 == pytest.approx(12.80 + 0.41)                                    # facility_builder.py 의 픽업 받침대 끝 13.21
    assert x1 > spec.world_xy(spec.downstream, 0.0)[0] + spec.drum_rim_radius
    # 분기 벨트는 본선 가장자리에서 시작해 굽이 모듈 가운데까지
    assert abs(branch.center[1] + branch.size[1] / 2 - (MAIN_Y - 0.44)) < 1e-9
    assert branch.center[1] - branch.size[1] / 2 == pytest.approx(4.00)
    # 본선 레일은 픽업 지점 0.70 m 앞에서 끝남 (로봇이 집는 자리를 비워 둠)
    rails = {box.name: box for box in spec.rails()}
    for name in ("MainFar", "MainNearDown_1"):                                  # _1 = 둘째 분기 입구 하류의 레일
        assert rails[name].center[0] + rails[name].size[0] / 2 == pytest.approx(12.80 - 0.70)
    assert rails["MainFar"].center[0] - rails["MainFar"].size[0] / 2 == pytest.approx(x0)


def test_closed_arm_blocks_the_branch_mouth_and_stays_out_of_the_lane(spec):
    (ps, pt), (ts, tt) = spec.arm_pivot_st, spec.arm_tip_st(0.0)
    assert pt == tt == spec.rail_center                                        # 레일 자리에 나란히
    assert ts < -spec.half_width < spec.half_width - 0.05 < ps                 # 분기 입구 전체를 덮음
    for s in (-1.0, -0.4, 0.0, 0.4):                                           # 직진하는 드럼과 닿지 않음
        assert spec.arm_clearance(0.0, (s, 0.0)) > 0.08
    assert spec.arm_bottom > spec.rail_height + 0.01                           # 레일 위로 지나감
    assert spec.arm_bottom + spec.arm_height < 0.269                           # 드럼 아래 보강 링보다 아래


def test_open_arm_spans_the_main_line_and_leaves_room_into_the_branch(spec):
    tip_s, tip_t = spec.arm_tip_st(spec.arm_open_deg)
    assert -spec.rail_inner < tip_t < -spec.rail_inner + 0.06                  # 반대편 레일에 거의 닿음
    assert spec.arm_throat() > spec.throat_needed + 0.05                       # 드럼이 끼지 않음
    assert spec.arm_throat(45.0) < spec.throat_needed                          # 45 도였다면 끼었음 (실제로 겪은 일)
    # 본선 축을 따라온 드럼은 암에 닿기 전까지 자유롭고, 암을 지나쳐 갈 수 없음
    assert spec.arm_clearance(spec.arm_open_deg, (-0.6, 0.0)) > 0.0
    assert spec.arm_clearance(spec.arm_open_deg, (0.2, 0.0)) < 0.0


def test_too_shallow_arm_angle_is_rejected(tmp_path):
    cfg = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
    cfg["diverter"]["arm"]["open_angle_deg"] = 45.0
    cfg["diverter"]["arm"]["length_m"] = 1.11
    path = tmp_path / "diverter.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError, match="낍니다"):
        dv.load_spec(path)


def test_beams_cross_the_lanes_outside_the_rails(spec):
    beams = spec.beams()
    assert set(beams) == {"entry", "main_exit", "branch_exit", dv.END_BEAM}
    for name, beam in beams.items():
        height = spec.end_stop.beam_height if name == dv.END_BEAM else spec.beam_height
        assert beam.emitter[2] == beam.receiver[2] == spec.belt_z + height
        assert abs(beam.length - 2 * (spec.rail_center + spec.rail_thickness / 2 + spec.beam_post_offset)) < 1e-9
    assert spec.arm_bottom + spec.arm_height < spec.beam_height < spec.drum_height      # 암 위, 드럼 몸통 안
    entry, main_exit, branch_exit = beams["entry"], beams["main_exit"], beams["branch_exit"]
    assert entry.emitter[0] == entry.receiver[0] < spec.junction_xy[0] < main_exit.emitter[0]
    assert branch_exit.emitter[1] == branch_exit.receiver[1] < spec.junction_xy[1] - spec.half_width
    # 입구 빔은 닫힌 암 끝보다 상류, 판정 지점(스캐너 2.05)을 지난 드럼이 닿는 곳
    assert spec.scanner_xy[0] + spec.drum_body_radius < entry.emitter[0] < spec.world_xy(*spec.arm_tip_st(0.0))[0]
    # 옮겨 세운 게이트(intake_inspection/config/gate_camera.yaml 의 gate_structure)의 두 기둥 사이를 지남
    from intake_inspection import gate_camera as gc

    gate = gc.load_gate_structure()
    assert max(abs(entry.emitter[1] - gate.center_xy[1]), abs(entry.receiver[1] - gate.center_xy[1])) + 0.03 < gate.post_inner
    # 분기하는 드럼(중심이 s <= 0.11 까지만 감)은 본선 출구 빔에 닿지 않음
    assert not spec.beam_blocked_by(main_exit, spec.world_xy(0.11, 0.3))


def test_beam_blocked_by_geometry(spec):
    entry = spec.beams()["entry"]
    x = entry.emitter[0]
    assert spec.beam_blocked_by(entry, (x, MAIN_Y))
    assert spec.beam_blocked_by(entry, (x - spec.drum_body_radius + 0.01, MAIN_Y))
    assert not spec.beam_blocked_by(entry, (x - spec.drum_body_radius - 0.01, MAIN_Y))


def test_exit_route_is_the_end_of_each_belt(spec):
    assert spec.exit_route(spec.world_xy(0.0, 0.0)) is None
    assert spec.exit_route(spec.world_xy(spec.downstream - 0.01, 0.0)) is None
    assert spec.exit_route(spec.world_xy(spec.downstream, 0.0)) == dv.STRAIGHT
    assert spec.exit_route(spec.world_xy(0.0, spec.half_width + spec.branch_length - 0.01)) is None
    assert spec.exit_route(spec.world_xy(0.1, spec.half_width + spec.branch_length)) == dv.DIVERT
    assert spec.exit_route(spec.spawn_xy) is None


def test_past_junction_needs_the_drum_to_clear_the_exit_beam(spec):
    assert spec.past_junction(spec.world_xy(-2.0, 0.0)) is None
    assert spec.past_junction(spec.world_xy(0.70, 0.0)) is None                 # 본선 출구 빔 위
    assert spec.past_junction(spec.world_xy(0.70 + spec.drum_body_radius + 0.56, 0.0)) == dv.STRAIGHT
    assert spec.past_junction(spec.world_xy(0.05, spec.half_width + 1.25)) is None
    assert spec.past_junction(spec.world_xy(0.05, spec.half_width + 1.25 + spec.drum_body_radius + 0.56)) == dv.DIVERT


def test_on_line_tells_a_drum_on_the_belts_from_one_that_left_them(spec):
    for st in ((-spec.upstream, 0.0), (-1.0, 0.05), (5.0, -0.05), (spec.downstream, 0.0),      # 본선
               (-0.2, 0.3), (0.08, 0.5),                                                          # 분기 입구에서 꺾는 중
               (0.10, 3.0), (-0.05, spec.half_width + spec.branch_length)):                      # 분기 벨트
        assert spec.on_line(spec.world_xy(*st)), st
    for st in ((-1.0, 0.9), (5.0, -0.9), (5.0, 1.0), (0.9, 3.0), (-0.9, 6.0), (spec.downstream + 1.5, 0.0)):
        assert not spec.on_line(spec.world_xy(*st)), st


def test_broken_line_config_is_rejected(tmp_path):
    cfg = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
    cfg["diverter"]["line"]["main_end_key"] = "spawn_xy"                         # 끝이 분기점보다 상류
    path = tmp_path / "diverter.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError):
        dv.load_spec(path)


# ---------------------------------------------------------------------------------------- 통과 판정
def test_beam_gate_counts_one_pass_per_drum():
    gate = dv.BeamGate("entry")
    events = [gate.update(t * 0.1, blocked) for t, blocked in enumerate([0, 0, 1, 1, 1, 0, 0, 1, 0])]
    assert events == [None, None, "blocked", None, None, "cleared", None, "blocked", "cleared"]
    assert gate.passed == 2 and not gate.occupied
    assert gate.passes[0] == pytest.approx((0.2, 0.5))


def test_beam_gate_ignores_flicker_shorter_than_debounce():
    gate = dv.BeamGate("entry", debounce=0.03)
    t = 0.0
    seen = []
    # 0.1 s 비어 있음 -> 한 스텝 깜빡임 -> 0.5 s 가려짐 (중간에 한 스텝 끊김) -> 비어 있음
    pattern = [0] * 12 + [1] + [0] * 12 + [1] * 30 + [0] + [1] * 30 + [0] * 12
    for blocked in pattern:
        event = gate.update(t, bool(blocked))
        if event:
            seen.append((event, round(t, 4)))
        t += DT
    assert [e for e, _ in seen] == ["blocked", "cleared"]
    assert gate.passed == 1
    start, end = gate.passes[0]
    assert start == pytest.approx(25 * DT) and end == pytest.approx(86 * DT)   # 기록은 실제로 바뀐 시각
    assert seen[0][1] - start == pytest.approx(0.03, abs=DT)                   # 알림은 debounce 만큼 늦음


# ---------------------------------------------------------------------------------------- 둘째 분기 (제염)
def test_line_has_the_bypass_junction_then_the_decon_junction(specs, spec):
    fac = yaml.safe_load(dv.FACILITY_CONFIG.read_text(encoding="utf-8"))["conveyors"]
    bypass, decon = specs
    assert bypass == spec and (bypass.name, bypass.route, bypass.owns_main) == ("Bypass", dv.BYPASS, True)
    assert (decon.name, decon.route, decon.owns_main) == ("Decon", dv.DECON, False)
    assert decon.junction_xy == tuple(float(v) for v in fac["intake_mainline"]["diverter_2_surface_decon_xy"])
    assert decon.main_dir == bypass.main_dir and decon.branch_dir == bypass.branch_dir       # 같은 쪽(남쪽)으로 갈라짐
    assert decon.prim_path == bypass.prim_path + "/Decon" and decon.line_prim_path == bypass.prim_path
    assert decon.spawn_xy == pytest.approx(bypass.spawn_xy)
    assert decon.world_xy(decon.downstream, 0.0) == pytest.approx(bypass.world_xy(bypass.downstream, 0.0))
    # 암 · 레일 · 마찰 값은 첫 분기와 같음
    assert (decon.arm_length, decon.arm_open_deg, decon.rail_inner) == (bypass.arm_length, bypass.arm_open_deg, bypass.rail_inner)


def test_decon_junction_adds_only_its_branch_and_opens_the_main_rail(specs):
    bypass, decon = specs
    assert list(decon.belts()) == ["Branch"] and sorted(b.name for b in decon.rails()) == ["BranchDown", "BranchUp"]
    # 제염 분기 벨트는 본선 가장자리에서 부스 입구 셔터(y = 9.20)까지, 드럼을 넘기는 끝은 그보다 0.44 m 앞
    branch = decon.belts()["Branch"][0]
    assert branch.center[1] + branch.size[1] / 2 == pytest.approx(MAIN_Y - 0.44)
    assert branch.center[1] - branch.size[1] / 2 == pytest.approx(9.20)
    assert decon.belts()["Branch"][1] == pytest.approx((0.0, -decon.belt_speed))
    end = decon.world_xy(0.0, decon.half_width + decon.branch_length)
    assert end[1] - decon.drum_rim_radius > 9.20 + 0.05 + 0.05                   # 드럼이 셔터(두께 0.10)에 닿기 전에 끝남
    # 본선의 분기 쪽 레일은 둘째 분기 입구(x = 5.10 ± 0.44)에서 끊김
    rails = {box.name: box for box in bypass.rails()}
    first, second = rails["MainNearDown"], rails["MainNearDown_1"]
    assert first.center[0] - first.size[0] / 2 == pytest.approx(3.35 + 0.44)
    assert first.center[0] + first.size[0] / 2 == pytest.approx(5.10 - 0.44)
    assert second.center[0] - second.size[0] / 2 == pytest.approx(5.10 + 0.44)
    assert rails["MainFar"].size[0] > 13.0                                       # 반대편 레일은 끊기지 않음


def test_junctions_do_not_interfere(specs):
    bypass, decon = specs
    gap = bypass.junction_st(decon.junction_xy)[0]
    gates1 = {name: at for name, _, at in bypass.beam_gates}
    gates2 = {name: at for name, _, at in decon.beam_gates}
    # 첫 분기의 본선 출구 빔이 둘째 분기의 입구 빔보다 상류: 그 사이에 경로가 넘어감
    assert gates1["main_exit"] + 0.10 <= gap + gates2["entry"]
    # 닫힌 둘째 암의 끝은 첫 분기 입구보다 하류, 첫 분기의 출구 빔을 가리지 않는 높이
    assert gap + decon.arm_tip_st(0.0)[0] > bypass.half_width + 0.10
    assert decon.arm_bottom + decon.arm_height < decon.beam_height
    # 입구 빔에 닿은 뒤 암이 다 돌 때까지 드럼은 암 끝(본선 축 기준 가장 상류 지점)에 닿지 못함
    reach = decon.arm_tip_st(decon.arm_open_deg)[0] - decon.drum_body_radius
    travel = decon.belt_speed * (decon.arm_swing_time + decon.beam_debounce)
    assert gates2["entry"] - decon.drum_body_radius + travel < reach
    assert decon.arm_throat() > decon.throat_needed + 0.05
    for spec in specs:
        assert _feed_interval() * spec.belt_speed > dv.min_spacing_m(spec)


def test_line_exit_names_the_branch_the_drum_left_by(specs):
    bypass, decon = specs
    assert dv.line_exit(specs, bypass.spawn_xy) is None
    assert dv.line_exit(specs, decon.world_xy(0.0, 0.0)) is None
    assert dv.line_exit(specs, bypass.world_xy(0.05, bypass.half_width + bypass.branch_length)) == dv.BYPASS
    assert dv.line_exit(specs, decon.world_xy(0.05, decon.half_width + decon.branch_length - 0.01)) is None
    assert dv.line_exit(specs, decon.world_xy(0.05, decon.half_width + decon.branch_length)) == dv.DECON
    assert dv.line_exit(specs, bypass.world_xy(bypass.downstream, 0.0)) == dv.STRAIGHT
    # 우회 벨트는 제염 벨트보다 길다: 우회 벨트 위에서 제염 벨트 끝과 같은 거리를 지나도 아직 나간 것이 아님
    assert bypass.branch_length > decon.branch_length + 1.0
    assert dv.line_exit(specs, bypass.world_xy(0.05, decon.half_width + decon.branch_length + 0.5)) is None
    assert decon.exit_route(bypass.world_xy(0.05, bypass.half_width + bypass.branch_length)) is None
    assert dv.line_contains(specs, decon.world_xy(0.0, 3.0)) and not bypass.on_line(decon.world_xy(0.0, 3.0))
    assert not dv.line_contains(specs, bypass.world_xy(0.9, 3.0))                # 두 분기 벨트 사이의 바닥


def test_config_without_the_decon_block_is_a_single_junction_line(tmp_path, spec):
    cfg = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
    cfg.pop("decon_diverter")
    path = tmp_path / "diverter.yaml"
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    only = dv.load_specs(path)
    assert len(only) == 1 and only[0].near_rail_gaps == () and [b.name for b in only[0].rails()][2] == "MainNearDown"
    cfg = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
    cfg["decon_diverter"]["beams"]["gates"]["entry"]["at_m"] = -1.10           # 첫 분기의 본선 출구 빔보다 상류
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    with pytest.raises(ValueError, match="입구 빔"):
        dv.load_specs(path)


# ---------------------------------------------------------------------------------------- 암 제어
def run_drum(controller, t, exit_beam, travel=3.0):
    """드럼 하나가 입구 빔 -> 출구 빔을 지나는 센서 값을 흘려 넣습니다. 끝난 시각을 돌려줍니다."""
    def feed(duration, **blocked):
        nonlocal t
        for _ in range(int(round(duration / DT))):
            controller.update(t, DT, blocked)
            t += DT
    feed(0.2)
    feed(0.87, entry=True)
    feed(travel)
    feed(0.87, **{exit_beam: True})
    feed(1.2)
    return t


def test_controller_opens_for_divert_and_closes_after_the_drum_left(spec):
    c = dv.DiverterController(spec)
    c.request(dv.DIVERT)
    t = 0.0
    for _ in range(40):                                                         # 드럼이 오기 전에는 닫혀 있음
        c.update(t, DT, {})
        t += DT
    assert c.angle == 0.0
    for _ in range(int(1.0 / DT)):
        c.update(t, DT, {"entry": True})
        t += DT
    assert c.angle == pytest.approx(spec.arm_open_deg)                          # 입구 빔이 가려지면 열림
    assert c.in_junction[0].route == dv.DIVERT
    for name in ({}, {"branch_exit": True}, {}):
        for _ in range(int(1.0 / DT)):
            c.update(t, DT, name)
            t += DT
    assert c.angle == 0.0 and not c.in_junction                                 # 지나가면 닫힘
    record = c.done[0]
    assert record.ok and record.exited_via == dv.DIVERT and record.arm_ready is True


def test_controller_handles_a_mixed_sequence(spec):
    c = dv.DiverterController(spec)
    routes = [dv.DIVERT, dv.STRAIGHT, dv.STRAIGHT, dv.DIVERT]
    for route in routes:
        c.request(route)
    t = 0.0
    for route in routes:
        t = run_drum(c, t, dv.EXIT_BEAM[route])
    summary = c.summary()
    assert [d["route"] for d in summary["drums"]] == routes
    assert all(d["ok"] and d["arm_ready"] for d in summary["drums"])
    assert summary["passed"] == {"entry": 4, "main_exit": 2, "branch_exit": 2}
    assert summary["spacing_violations"] == 0 and c.angle == 0.0


def test_arm_moves_at_the_configured_rate(spec):
    c = dv.DiverterController(spec)
    c.request(dv.DIVERT)
    angles = [c.update(k * DT, DT, {"entry": True}) for k in range(int(2.0 / DT))]
    steps = [b - a for a, b in zip(angles, angles[1:])]
    assert max(steps) == pytest.approx(spec.arm_open_deg / spec.arm_swing_time * DT)
    moving = sum(1 for s in steps if s > 1e-9) + 1
    assert moving * DT == pytest.approx(spec.arm_swing_time, abs=3 * DT)


def test_drum_without_a_request_goes_straight_and_is_flagged(spec):
    c = dv.DiverterController(spec)
    run_drum(c, 0.0, "main_exit")
    assert c.done[0].route == dv.STRAIGHT and c.done[0].routed is False and c.done[0].ok


def test_wrong_exit_is_reported(spec):
    c = dv.DiverterController(spec)
    c.request(dv.DIVERT)
    run_drum(c, 0.0, "main_exit")                                               # 분기하라고 했는데 본선으로 나감
    assert c.done[0].exited_via == dv.STRAIGHT and not c.done[0].ok


def test_drums_too_close_are_flagged_and_the_arm_does_not_hit_the_first(spec):
    c = dv.DiverterController(spec)
    c.request(dv.DIVERT)
    c.request(dv.STRAIGHT)
    t = 0.0
    for blocked in ({"entry": True}, {}, {"entry": True}):                      # 앞 드럼이 나가기 전에 뒤 드럼이 들어옴
        for _ in range(int(0.9 / DT)):
            c.update(t, DT, blocked)
            t += DT
    assert c.spacing_violations == 1
    assert c.target == spec.arm_open_deg                                        # 앞 드럼(분기)을 위해 열린 채로 둠
    with pytest.raises(ValueError):
        c.request("left")


def test_min_spacing_is_longer_than_the_junction(spec):
    need = dv.min_spacing_m(spec)
    assert 3.0 < need < 4.5
    # 반입 라인의 기본 투입 간격(drum_mix.yaml 의 interval_sec)은 이보다 넓음. 벨트 속도(facility_zones.yaml)가 바뀌면 여기서 걸립니다
    assert _feed_interval() * spec.belt_speed > need + 0.3
    sys.path.insert(0, str(SCENE_DIR)) if str(SCENE_DIR) not in sys.path else None
    from intake_inspection import drum_mix

    assert drum_mix.load_mix().interval_sec * spec.belt_speed > need


# ---------------------------------------------------------------------------------------- 라인 제어 (분기점 둘)
class LineFeed:
    """드럼이 라인을 지나며 내는 센서 값을 LineController 에 흘려 넣습니다."""

    def __init__(self, specs):
        self.line = dv.LineController(specs)
        self.t = 0.0
        self.angles = {}

    def feed(self, duration, junction=None, beam=None):
        blocked = {junction: {beam: True}} if junction else {}
        for _ in range(int(round(duration / DT))):
            self.angles = self.line.update(self.t, DT, blocked)
            self.t += DT

    def drum(self, route):
        """route 대로 실제 지나가는 드럼 하나 (빔이 가려지는 순서는 실제 배치와 같음)."""
        self.feed(0.2)
        self.feed(0.87, "Bypass", "entry")
        self.feed(0.6)
        if route == dv.BYPASS:
            self.feed(0.87, "Bypass", "branch_exit")
        else:
            self.feed(0.3, "Bypass", "main_exit")                # 첫 분기의 본선 출구 빔이 먼저 가려지고
            self.feed(0.87, "Decon", "entry")                    # 그 뒤 둘째 분기의 입구 빔
            self.feed(0.6)
            self.feed(0.87, "Decon", "branch_exit" if route == dv.DECON else "main_exit")
        self.feed(1.2)


def test_line_controller_routes_each_drum_at_the_right_junction(specs):
    feed = LineFeed(specs)
    line = feed.line
    routes = [dv.DECON, dv.BYPASS, dv.STRAIGHT, dv.DECON, dv.STRAIGHT, dv.BYPASS]
    seen = []
    for route in routes:
        index = line.request(route)
        feed.feed(0.2)
        feed.feed(0.87, "Bypass", "entry")
        seen.append((index, feed.angles["Bypass"] > 0.0))                       # 첫 암은 우회 드럼에만 열림
        feed.feed(0.6)
        if route == dv.BYPASS:
            feed.feed(0.87, "Bypass", "branch_exit")
            assert feed.angles["Decon"] == 0.0
        else:
            feed.feed(0.3, "Bypass", "main_exit")
            feed.feed(0.87, "Decon", "entry")
            assert (feed.angles["Decon"] == pytest.approx(specs[1].arm_open_deg)) == (route == dv.DECON)
            feed.feed(0.6)
            feed.feed(0.87, "Decon", "branch_exit" if route == dv.DECON else "main_exit")
        feed.feed(1.2)
    assert seen == [(k + 1, route == dv.BYPASS) for k, route in enumerate(routes)]
    assert [(d.index, d.route, d.exited_via) for d in line.done] == [(k + 1, r, r) for k, r in enumerate(routes)]
    assert all(d.ok and d.arm_ready and d.routed for d in line.done)
    summary = line.summary()
    assert summary["passed"]["Bypass"] == {"entry": 6, "main_exit": 4, "branch_exit": 2}
    assert summary["passed"]["Decon"] == {"entry": 4, "main_exit": 2, "branch_exit": 2}   # 우회한 드럼은 둘째 분기에 오지 않음
    assert summary["spacing_violations"] == 0 and summary["arm_angle_deg"] == {"Bypass": 0.0, "Decon": 0.0}
    with pytest.raises(ValueError):
        line.request("left")


def test_drum_that_missed_the_bypass_does_not_shift_the_decon_queue(specs):
    feed = LineFeed(specs)
    line = feed.line
    for route in (dv.BYPASS, dv.DECON, dv.STRAIGHT):
        line.request(route)
    # 첫 드럼: 우회하라고 했는데 본선으로 계속 감 -> 둘째 분기에서는 열리지 않고 본선 끝으로
    feed.feed(0.87, "Bypass", "entry")
    feed.feed(0.6)
    feed.feed(0.3, "Bypass", "main_exit")
    feed.feed(0.87, "Decon", "entry")
    assert feed.angles["Decon"] == 0.0
    feed.feed(0.6)
    feed.feed(0.87, "Decon", "main_exit")
    feed.feed(1.2)
    feed.drum(dv.DECON)
    feed.drum(dv.STRAIGHT)
    assert [(d.route, d.exited_via, d.ok) for d in line.done] == [
        (dv.BYPASS, dv.STRAIGHT, False), (dv.DECON, dv.DECON, True), (dv.STRAIGHT, dv.STRAIGHT, True)]


def test_line_controller_with_one_junction_and_unannounced_drums(spec, specs):
    feed = LineFeed([spec])
    feed.line.request(dv.BYPASS)
    feed.feed(0.87, "Bypass", "entry")
    feed.feed(0.6)
    feed.feed(0.87, "Bypass", "branch_exit")
    feed.feed(1.2)
    assert [(d.route, d.exited_via) for d in feed.line.done] == [(dv.BYPASS, dv.BYPASS)]
    with pytest.raises(ValueError):
        feed.line.request(dv.DECON)                                             # 분기점이 하나뿐인 라인에는 없는 경로
    feed = LineFeed(specs)                                                      # 경로 요청 없이 들어온 드럼은 본선으로
    feed.drum(dv.STRAIGHT)
    record = feed.line.done[0]
    assert (record.route, record.exited_via, record.routed) == (dv.STRAIGHT, dv.STRAIGHT, False)


def test_behavior_script_and_runtime_follow_the_repo_rules():
    behavior = (dv.FEATURE_DIR / "intake_line_behavior.py").read_text(encoding="utf-8")
    runtime = (dv.FEATURE_DIR / "line_runtime.py").read_text(encoding="utf-8")
    build = (dv.FEATURE_DIR / "build_intake_line.py").read_text(encoding="utf-8")
    assert "BehaviorScript" in behavior and "on_play" in behavior and "on_stop" in behavior
    for text in (behavior, runtime, build):
        assert "isaacsim.scene" not in text and "nuclear_" not in text         # AGENTS.md: import 규칙
        assert "/home/" not in text                                             # 절대 경로 없음
    assert "os.path.relpath" in build and "os.path.relpath" in runtime          # USD 참조는 상대 경로


def test_line_controller_with_the_real_beam_layout(specs):
    """드럼 중심을 벨트 속도로 움직여 실제 빔 위치로 가림 여부를 만들어 넣습니다 (분기하는 드럼은 분기점에서 꺾는다고 봄)."""
    line = dv.LineController(specs)
    bypass, decon = specs
    routes = [dv.DECON, dv.BYPASS, dv.STRAIGHT, dv.DECON, dv.BYPASS, dv.STRAIGHT, dv.DECON]
    interval, speed = _feed_interval(), bypass.belt_speed
    start = bypass.spawn_xy

    def position(route, travelled):
        turn = {dv.BYPASS: bypass, dv.DECON: decon}.get(route)
        if turn is None or travelled <= turn.junction_xy[0] - start[0]:
            return (start[0] + travelled, start[1])
        return (turn.junction_xy[0], start[1] - (travelled - (turn.junction_xy[0] - start[0])))

    t, requested = 0.0, 0
    while t < len(routes) * interval + 40.0:
        on_line = []
        for k, route in enumerate(routes):
            travelled = (t - k * interval) * speed
            if travelled < 0.0:
                continue
            xy = position(route, travelled)
            if dv.line_exit(specs, xy) is None:
                on_line.append(xy)
            if requested == k and travelled >= bypass.upstream + bypass.scanner_s:     # 스캐너 게이트에서 경로가 정해짐
                line.request(route)
                requested += 1
        blocked = {spec.name: {name: any(spec.beam_blocked_by(beam, xy) for xy in on_line) for name, beam in spec.beams().items()}
                   for spec in specs}
        line.update(t, DT, blocked)
        t += DT
    assert [(d.route, d.exited_via, d.arm_ready) for d in line.done] == [(r, r, True) for r in routes]
    assert line.summary()["passed"] == {"Bypass": {"entry": 7, "main_exit": 5, "branch_exit": 2},
                                        "Decon": {"entry": 5, "main_exit": 2, "branch_exit": 3}}
    assert line.spacing_violations == 0


# ---------------------------------------------------------------------------------------- 끝 구간 정지
def test_end_stop_splits_the_main_belt_after_the_last_junction(specs):
    first, last = specs
    end = first.end_stop
    assert last.end_stop is None                                               # 본선은 첫 분기점이 가짐
    # 끝 구간 벨트는 마지막 분기점의 본선 출구 빔에서 시작: 두 분기 입구와 암은 모두 본선 벨트 위
    exit_beam = last.beams()["main_exit"]
    assert first.world_xy(end.seam, 0.0)[0] == pytest.approx(exit_beam.emitter[0]) == pytest.approx(5.80)
    assert (end.entry_junction, end.entry_beam) == ("Decon", "main_exit")
    assert end.seam > first.junction_st(last.junction_xy)[0] + last.arm_pivot_st[0] + 0.2
    # 제염에서 돌아오는 합류점(6.35)은 끝 구간 벨트 위
    assert first.world_xy(end.seam, 0.0)[0] < 6.35 - first.half_width
    # 끝 빔: 드럼 중심이 픽업 지점에 멈추도록 드럼 앞쪽보다 '멈추는 거리'만큼 앞에. 기둥은 낮게, 벨트 밖에
    beam = first.beams()[dv.END_BEAM]
    assert end.stop_center == pytest.approx(first.downstream + 0.01)   # stop_offset_m: 멈춤판에 붙임
    assert first.world_xy(end.stop_center - 0.01, 0.0) == pytest.approx((12.80, MAIN_Y))
    assert beam.emitter[0] == pytest.approx(12.81 + first.drum_body_radius - dv.stop_distance_m(first, end.stop_time))
    assert 12.80 < beam.emitter[0] < 12.80 + first.drum_body_radius
    assert beam.emitter[2] - first.belt_z < 0.269 and beam.emitter[2] - first.belt_z > first.rail_height + 0.05
    assert abs(beam.emitter[1] - MAIN_Y) > first.half_width and abs(beam.receiver[1] - MAIN_Y) > first.half_width
    # 벨트가 서는 감속은 드럼이 미끄러지지도(마찰 0.75 g) 기울지도(반지름 / 무게중심 높이 = 0.66 g) 않는 범위
    assert first.belt_speed / end.stop_time < 0.3 * 9.81


def test_end_stop_can_be_turned_off_and_is_validated(tmp_path):
    cfg = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
    cfg["diverter"]["end_stop"]["enabled"] = False
    path = tmp_path / "off.yaml"
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    first = dv.load_specs(path)[0]
    assert first.end_stop is None and set(first.belts()) == {"Main", "Branch"} and dv.END_BEAM not in first.beams()
    main = first.belts()["Main"][0]
    assert main.center[0] + main.size[0] / 2 == pytest.approx(13.21)
    with pytest.raises(ValueError):
        dv.OutfeedController(first)
    # 분기점이 하나뿐이면 그 분기점의 본선 출구 빔에서 끝 구간이 시작
    cfg["diverter"]["end_stop"]["enabled"] = True
    del cfg["decon_diverter"]
    path.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    only = dv.load_specs(path)[0]
    assert only.end_stop.entry_junction == "Bypass" and only.world_xy(only.end_stop.seam, 0.0)[0] == pytest.approx(3.35 + 0.70)
    for key, value in (("stop_time_s", 0.05), ("entry_guard_m", 0.05), ("stop_offset_m", 0.30)):
        bad = yaml.safe_load(dv.CONFIG.read_text(encoding="utf-8"))
        bad["diverter"]["end_stop"][key] = value
        path.write_text(yaml.safe_dump(bad), encoding="utf-8")
        with pytest.raises(ValueError, match="end_stop"):
            dv.load_specs(path)


def _run_outfeed(first, arrivals, takeaway, until=None, dt=1.0 / 120.0):
    """본선 축만 보는 1 차원 모의: 드럼은 중심 밑의 벨트 속도로 갑니다 (감속이 작아 미끄러지지 않는 경우).

    arrivals: 드럼 중심이 끝 구간 입구 2 m 앞을 지나는 시각들. 돌려주는 값: (제어기, 드럼별 기록, 최소 간격)
    """
    end, radius, v = first.end_stop, first.drum_body_radius, first.belt_speed
    control = dv.OutfeedController(first)
    drums, records, pending = [], [], sorted(arrivals)
    t, main, outfeed, min_gap, feed = 0.0, 1.0, 1.0, float("inf"), 0.0
    until = until if until is not None else pending[-1] + 60.0 + len(pending) * ((takeaway or 0.0) + 15.0)
    empty_at = None
    while t < until and (empty_at is None or t < empty_at + 3.0):               # 다 집어 간 뒤 벨트가 다시 돌 때까지
        empty_at = None if (pending or drums) else (empty_at if empty_at is not None else t)
        t += dt
        feed += dt * main
        while pending and feed >= pending[0]:                   # 투입은 본선 벨트가 돈 시간으로
            drums.append(dict(s=end.seam - 2.0, arrived=pending.pop(0), stopped=None))
        for drum in drums:
            drum["s"] += v * dt * (outfeed if drum["s"] >= end.seam else main)
        ordered = sorted(d["s"] for d in drums)
        for a, b in zip(ordered, ordered[1:]):
            min_gap = min(min_gap, b - a - 2.0 * radius)
        end_blocked = any(abs(d["s"] - end.beam_s) < radius for d in drums)
        entry_blocked = any(abs(d["s"] - end.seam) < radius for d in drums)
        outfeed, main = control.update(t, dt, end_blocked, entry_blocked)
        for drum in list(drums):
            if drum["stopped"] is None and control.holding_since is not None and abs(drum["s"] - end.stop_center) < radius:
                drum["stopped"] = t
            if drum["stopped"] is not None and takeaway is not None and t - drum["stopped"] >= takeaway:
                records.append(dict(drum, taken=t))
                drums.remove(drum)
        assert all(d["s"] < end.stop_center + 0.03 for d in drums)              # 멈출 자리를 지나치지 않음
    return control, records, min_gap, drums


def test_outfeed_stops_the_drum_at_the_pickup_point_and_restarts(specs):
    first = specs[0]
    end = first.end_stop
    control, records, _, left = _run_outfeed(first, [1.0], takeaway=4.0)
    assert len(records) == 1 and not left
    drum = records[0]
    assert abs(drum["s"] - end.stop_center) < 0.01                             # 드럼 중심이 픽업 지점에 멈춤
    assert control.stops == 1 and control.end.passed == 1 and control.main_holds == 0
    stopped_at, restarted_at = control.log[0]
    assert restarted_at - drum["taken"] == pytest.approx(end.restart_delay + first.beam_debounce, abs=0.03)
    assert control.outfeed == 1.0 and control.main == 1.0 and control.holding_since is None
    # 집어 가지 않으면 계속 서 있음
    control, records, _, left = _run_outfeed(first, [1.0], takeaway=None, until=60.0)
    assert not records and len(left) == 1 and control.outfeed == 0.0 and control.holding_since is not None
    assert abs(left[0]["s"] - end.stop_center) < 0.01


@pytest.mark.parametrize("takeaway", [0.5, 2.0, 4.0, 9.0, 25.0])
@pytest.mark.parametrize("spacing", [0.85, 1.9, 2.6, 4.2])                    # 드럼 중심 간격 (m). 드럼 지름은 0.57 m
def test_outfeed_never_pushes_drums_together(specs, takeaway, spacing):
    first = specs[0]
    interval = spacing / first.belt_speed
    end, radius = first.end_stop, first.drum_body_radius
    arrivals = [1.0 + k * interval for k in range(9)]
    control, records, min_gap, left = _run_outfeed(first, arrivals, takeaway)
    assert len(records) == 9 and not left                                       # 모두 픽업 지점까지 와서 집혀 감
    assert all(abs(r["s"] - end.stop_center) < 0.01 for r in records)
    assert min_gap > 0.05                                                       # 드럼끼리 닿지 않음
    assert control.stops == 9
    if takeaway >= 9.0:                                                         # 느리게 집어 가면 본선도 섰다 감
        assert control.main_holds > 0 and control.main_held_s > 1.0


def test_outfeed_holds_the_main_belt_only_when_a_drum_is_at_the_seam(specs):
    first = specs[0]
    control = dv.OutfeedController(first)
    dt, t = 1.0 / 120.0, 0.0

    def run(seconds, end_blocked, entry_blocked):
        nonlocal t
        for _ in range(int(round(seconds / dt))):
            t += dt
            out = control.update(t, dt, end_blocked, entry_blocked)
        return out

    assert run(1.0, False, False) == (1.0, 1.0)
    assert run(1.0, False, True) == (1.0, 1.0)                                  # 끝 구간이 돌면 입구 빔은 상관없음
    run(1.0, False, False)
    outfeed, main = run(1.0, True, False)                                       # 끝에 드럼: 끝 구간만 섬
    assert outfeed == 0.0 and main == 1.0 and control.main_holds == 0
    outfeed, main = run(1.0, True, True)                                        # 다음 드럼이 입구에 닿음: 본선도 섬
    assert (outfeed, main) == (0.0, 0.0) and control.main_holds == 1
    outfeed, main = run(0.3, False, True)                                       # 집어 감: restart_delay 동안은 그대로
    assert (outfeed, main) == (0.0, 0.0)
    outfeed, main = run(1.0, False, True)
    assert (outfeed, main) == (1.0, 1.0)
    # 드럼이 입구 빔을 막 벗어난 직후(끝 구간 벨트가 entry_guard 만큼 가기 전)에 끝 구간이 서면 본선도 함께 섬
    run(0.2, False, False)
    outfeed, main = run(1.0, True, False)
    assert (outfeed, main) == (0.0, 0.0) and control.main_holds == 2
    # 깜빡임(debounce 보다 짧게 가려짐)으로는 서지 않음
    control = dv.OutfeedController(first)
    t = 0.0
    run(1.0, False, False)
    assert run(0.02, True, False) == (1.0, 1.0) and run(0.5, False, False) == (1.0, 1.0) and control.stops == 0
