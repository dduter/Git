"""덮개 · 볼트 체결: 설정 · 높이 · 볼트 자리 · 토크 감지 정지 · ARM #3 도달 범위 · 체결 정지 지점 · 나사 관절.
Isaac Sim 없이 돕니다."""
from __future__ import annotations

import math
from pathlib import Path
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
ISAACSIM_DIR = SCENE_DIR.parent
for path in (SCENE_DIR, ISAACSIM_DIR):
    if str(path) not in sys.path:
        sys.path.append(str(path))                  # isaacsim/ 은 뒤에 (Isaac Sim 의 isaacsim 패키지를 가리지 않게)

from conveyor_diverter import drum_locator as dl  # noqa: E402
from conveyor_diverter import lid_seal as ls  # noqa: E402
from conveyor_diverter import overpack_cell as oc  # noqa: E402
from conveyor_diverter import overpack_kind  # noqa: E402


@pytest.fixture
def flange():
    overpack_kind.select("flange")
    yield overpack_kind.FLANGE
    overpack_kind.select("band")


def test_overpack_kind_switches_the_dimensions(flange):
    cell = oc.load_cell()
    assert (oc.OVERPACK_FLOOR_M, oc.OVERPACK_INNER_RADIUS_M, oc.OVERPACK_BODY_HEIGHT_M) == (0.013, 0.347, 0.955)
    assert dl.OVERPACK_OUTER_RADIUS_M == flange.locator_radius
    assert cell.floor_z == pytest.approx(cell.overpack_base_z + 0.013)
    assert cell.rim_z == pytest.approx(cell.overpack_base_z + 0.955)
    overpack_kind.select(None)                      # 속성이 없는 USD (덮개 없는 라인) = 밴드형
    assert (oc.OVERPACK_FLOOR_M, oc.OVERPACK_INNER_RADIUS_M, oc.OVERPACK_BODY_HEIGHT_M) == (0.010, 0.3388, 0.948)
    assert dl.OVERPACK_OUTER_RADIUS_M == overpack_kind.BAND.locator_radius
    with pytest.raises(ValueError):
        overpack_kind.select("crate")


def test_flange_kind_matches_the_asset(flange):
    dims = ls.load_seal().dims
    assert flange.floor == pytest.approx(dims["floor_z"])
    assert flange.inner_radius == pytest.approx(dims["inner_radius"])
    assert flange.body_height == pytest.approx(dims["seat_z"])
    # 벽 충돌체는 안쪽 반지름 + 12 mm 의 32 각기둥: 면 중심과 꼭짓점 사이
    face = dims["inner_radius"] + 0.012
    assert face < flange.locator_radius < face / math.cos(math.pi / 32)


def test_heights(flange):
    spec, cell = ls.load_seal(), oc.load_cell()
    body_z = cell.overpack_base_z
    assert spec.seat_z(body_z) == pytest.approx(cell.rim_z)
    assert spec.lid_mass <= 40.0                                        # ARM #2 덮개 계획의 한계
    assert spec.stand_lid_z == pytest.approx(spec.lid_stand_top_z + 0.022)
    # 받침에서: 스커트 끝 · 볼트 끝은 받침 기둥 밖에서 받침 윗면 아래로 내려갈 수 있어야 함
    assert spec.lid_rest_radius < spec.dims["lid"]["skirt"]["tip_radius"] - 0.006 - 0.01
    assert spec.lid_rest_radius < spec.dims["bolt_circle_radius"] - 0.02
    # 소켓: 머리 위에서 멈춤 < 칼라 위로 건너감, 다 조인 높이는 체결된 머리보다 아래 (소켓이 머리를 덮음)
    assert spec.loose_head_z(body_z) < spec.approach_z(body_z) <= spec.transit_z(body_z)
    assert spec.transit_z(body_z) >= spec.seat_z(body_z) + spec.collar_top + 0.02
    assert spec.work_z(body_z, 0.009) < spec.seated_head_z(body_z) < spec.loose_head_z(body_z)
    # 덮개가 내려앉을 때 볼트 끝이 먼저 암나사에 닿고 (실린 볼트 끝이 자리 아래), 다 덮이면 머리가 덮개에서 떠 있음
    assert spec.dims["lid"]["carried_bolt"]["tip_below_seat"] > 0.0
    assert spec.loose_head_z(body_z) > spec.seat_z(body_z) + spec.dims["lid"]["carried_bolt"]["origin_local_z"]


def test_drop_release_fits_the_flange_overpack(flange):
    """ARM #2 의 위에서 놓기 (repack.yaml 의 cell.drop_release): 플랜지 오버팩에서도 갈고리 립은 테두리 위, 드럼 절반 이상은 안."""
    cell = oc.load_cell()
    assert cell.drop_release in oc.DROP_MODES
    assert cell.hook_rim_clearance > 0.02
    assert cell.hook_rim_clearance == pytest.approx(0.013 + cell.drop_height + oc.HOOK_LIP_LOWEST_M - 0.955)
    assert cell.floor_z + cell.drop_height + 0.5 * oc.DRUM_HEIGHT_M < cell.rim_z


def test_drum_blocks_lid(flange):
    spec, cell = ls.load_seal(), oc.load_cell()
    body_z, floor, height = cell.overpack_base_z, oc.OVERPACK_FLOOR_M, oc.DRUM_HEIGHT_M
    blocks = lambda lift, offset, tilt: spec.drum_blocks_lid(body_z, floor, height, body_z + floor + lift, offset, tilt)  # noqa: E731
    wall = oc.OVERPACK_INNER_RADIUS_M - spec.dims["lid"]["grapple"]["band_apex_radius"]      # 벽에 닿을 때까지
    assert blocks(0.0, 0.0, 0.0) is None                              # 바닥에 바로 선 드럼
    assert blocks(0.0, wall, 0.0) is None                             # 벽에 붙어 서도 스커트 끝보다 낮음
    assert blocks(0.0, 0.01, 3.0) is None                             # 조금 기울어도 스커트 안이면 덮임
    assert "스커트" in blocks(0.0, wall, 3.0)                         # 벽에 기대 기울면 윗 테두리가 스커트에 걸림
    assert "판" in blocks(0.04, 0.0, 0.0)                             # 바닥에서 40 mm 떠 있음 (무엇에 얹힘)
    assert "판" in blocks(cell.drop_height, 0.0, 0.0)                 # 놓는 높이에 그대로 걸려 있음


def test_bolt_world_xy_follows_the_body(flange):
    spec = ls.load_seal()
    still = ls.bolt_world_xy(spec, (0.0, 0.0), 0.0)
    assert still == [pytest.approx(tuple(xy)) for xy in spec.dims["bolt_xy"]]
    turned = ls.bolt_world_xy(spec, (11.95, 5.20), math.radians(90.0))
    for (x, y), (tx, ty) in zip(spec.dims["bolt_xy"], turned):
        assert (tx, ty) == pytest.approx((11.95 - y, 5.20 + x))
    assert ls.yaw_of((0.0, 0.0, math.sin(0.2), math.cos(0.2))) == pytest.approx(0.4)


def _stop(spec, seat_slide=0.035, hz=120.0):
    calls = []
    stop = ls.TorqueStop(spec, hz, seat_slide, lambda rpm, torque: calls.append((rpm, torque)))
    stop.start(0)
    return stop, calls


def test_torque_stop_slows_near_the_seat_and_cuts_on_torque(flange):
    spec = ls.load_seal()
    stop, calls = _stop(spec)
    free, slow = spec.rpm * math.pi / 30.0, spec.slow_rpm * math.pi / 30.0
    step = 0
    for step in range(1, 60):                                          # 빠르게 돌며 내려감 (머리가 자리 위 10 mm)
        assert not stop.update(step, free * 0.95, 0.025)
    assert stop.mode == "fast" and calls == [(spec.rpm, spec.torque)]
    assert not stop.update(step + 1, free * 0.95, 0.035 - 0.0005)      # 자리 위 0.5 mm: 느리게
    assert stop.mode == "slow" and calls[-1] == (spec.slow_rpm, spec.torque)
    assert not stop.update(step + 2, slow * 0.1, 0.035 - 0.0002)       # 토크 0.9 x: 한 번으로는 끄지 않음
    assert stop.update(step + 3, slow * 0.1, 0.035 - 0.0002)
    assert stop.by == "torque" and stop.torque == pytest.approx(0.9 * spec.torque)


def test_torque_stop_retries_one_jam_then_stops(flange):
    spec = ls.load_seal()
    stop, calls = _stop(spec)
    free, slow = spec.rpm * math.pi / 30.0, spec.slow_rpm * math.pi / 30.0
    far = 0.020                                                        # 머리가 자리 위 15 mm
    step = 1
    assert not stop.update(step, free * 0.9, far)                      # 돌기 시작
    step += 1
    assert not stop.update(step, free * 0.2, far)                      # 토크 0.8 x: 느리게
    assert stop.mode == "slow"
    for _ in range(2):
        step += 1
        assert not stop.update(step, 0.0, far)                         # 느린 속도에서도 막힘: 끼인 것 -> 한 번은 다시 빠르게
    assert stop.mode == "fast" and stop.jams == 1 and calls[-1] == (spec.rpm, spec.torque)
    step += 1
    assert not stop.update(step, free * 0.9, far)
    step += 1
    assert not stop.update(step, free * 0.2, far)
    step += 1
    assert not stop.update(step, 0.0, far)
    step += 1
    assert stop.update(step, 0.0, far) and stop.by == "torque"         # 두 번째는 끔


def test_torque_stop_cuts_below_the_seat(flange):
    spec = ls.load_seal()
    stop, _ = _stop(spec)
    free = spec.rpm * math.pi / 30.0
    assert not stop.update(1, free, 0.035)                             # 자리에 닿음: 느리게
    assert stop.update(2, spec.slow_rpm * math.pi / 30.0, 0.035 + spec.depth_stop + 0.0001)
    assert stop.by == "depth"


def test_arm3_reaches_every_bolt_and_the_park_pose(flange):
    np = pytest.importorskip("numpy")
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020

    spec, cell = ls.load_seal(), oc.load_cell()
    kin, base = p3020.Kinematics(), np.array(spec.robot_base)
    body_z = cell.overpack_base_z
    pocket = p3020.tool_info()["socket"]["pocket_depth"]
    park = kin.ik_down(np.array(spec.park_xyz()) - base)
    assert set(park) >= set(p3020.ARM)
    stop = spec.stop_xy(cell.load_xy, cell.out_dir)                    # 출구 벨트의 체결 정지 지점
    for yaw_deg in (-5.0, 0.0, 5.0):                                   # 팔레트가 조금 돌아서 서도
        for dx, dy in ((0.0, 0.0), (0.05, -0.03), (-0.05, 0.03)):      # 정지 지점에서 조금 벗어나 서도
            center = (stop[0] + dx, stop[1] + dy)
            for x, y in ls.bolt_world_xy(spec, center, math.radians(yaw_deg)):
                seed = None
                for z in (spec.transit_z(body_z), spec.approach_z(body_z), spec.work_z(body_z, pocket)):
                    seed = kin.ik_down(np.array((x, y, z)) - base, seed=seed)       # 닿지 않으면 ValueError


def test_arm3_swings_clear_of_the_hot_cell_walls(flange):
    """쉬는 자세 <-> 카메라 자세 · 볼트 위로 도는 길이 핫셀 벽 안쪽 면에서 wall_margin 을 지킴. 벽에 닿는 길이면 계획기가 비켜 감."""
    np = pytest.importorskip("numpy")
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020

    spec, cell = ls.load_seal(), oc.load_cell()
    kin, cam, base = p3020.Kinematics(), p3020.Kinematics(tip="camera_color_optical_frame"), np.array(spec.robot_base)
    body_z = cell.overpack_base_z
    stop = spec.stop_xy(cell.load_xy, cell.out_dir)
    park = kin.ik_down(np.array(spec.park_xyz()) - base)
    goals = [cam.ik_down(np.array((stop[0], stop[1], spec.seat_z(body_z) + spec.look_height)) - base)]
    goals += [kin.ik_down(np.array((x, y, spec.transit_z(body_z))) - base) for x, y in ls.bolt_world_xy(spec, stop, 0.0)]
    args = (spec.wall_inner, spec.wall_margin, spec.tuck_radius, spec.park_tcp_z)
    for goal in goals:
        for a, b in ((park, goal), (goal, park)):
            route, gap, how = ls.plan_swing(kin, base, a, b, *args)
            assert gap >= spec.wall_margin and how == "direct"           # 쉬는 자세가 일하는 쪽이라 관절 보간 그대로
    # 예전 쉬는 자세 (북쪽 0.75 m)는 관절 보간이 동쪽 벽을 넘지만, 계획기가 벽을 비켜 가는 길을 고름.
    # 벽은 핫셀을 넓히기 전 (동쪽 벽 안쪽 면 x 14.20) 으로 둡니다: 지금 핫셀 (x 15.50) 에서는 그 길도 벽에 닿지 않음
    narrow = (spec.wall_inner[0], spec.wall_inner[1], 14.20, spec.wall_inner[3])
    old = kin.ik_down(np.array((spec.robot_base[0], spec.robot_base[1] + 0.75, 1.60)) - base)
    assert ls.path_clearance(kin, base, goals[1], old, spec.wall_inner) >= spec.wall_margin
    assert ls.path_clearance(kin, base, goals[1], old, narrow) < spec.wall_margin
    route, gap, how = ls.plan_swing(kin, base, goals[1], old, narrow, *args[1:])
    assert gap >= spec.wall_margin and how != "direct"


def test_arm3_stands_on_the_designated_spot():
    yaml = pytest.importorskip("yaml")
    spec, cell = ls.load_seal(), oc.load_cell()
    zones = yaml.safe_load((SCENE_DIR / "facility" / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    designated = _find(zones, "arm3_base_xyz")
    assert spec.robot_base[:2] == pytest.approx(tuple(designated[:2]))  # 시설의 지정 자리 (높이는 올림대)
    assert spec.robot_base[2] >= designated[2] and spec.pedestal_from_z == pytest.approx(designated[2])
    # 정지 지점은 출구 벨트 위: 이송대를 벗어났고 (다음 오버팩을 받음) 문 앞
    assert spec.stop_b - cell.pallet_half > cell.lane_half + 0.05
    assert spec.stop_b + cell.pallet_half < cell.door_b


def _find(tree, key):
    if isinstance(tree, dict):
        if key in tree:
            return tree[key]
        tree = list(tree.values())
    for item in tree if isinstance(tree, list) else []:
        found = _find(item, key)
        if found is not None:
            return found
    return None


def _run_lane(cell, lane, release_after=None, seconds=40.0, dt=1.0 / 120.0):
    """팔레트 하나를 적재 지점에서 내보내 벨트 속도대로 옮깁니다. (기록, 끝 위치) 를 돌려줍니다."""
    lane.start_holding(0.0)
    b, t, log = 0.0, 0.0, dict(stopped=None, released=None, door_while_held=0.0, can_ship_while_held=False)
    while t < seconds:
        if t > 0.5 and lane.ships == 0 and lane.can_ship:
            lane.ship()
        xy = (cell.load_xy[0] + b * cell.out_dir[0], cell.load_xy[1] + b * cell.out_dir[1])
        f = lane.update(t, dt, [xy])
        on_transfer = b <= cell.lane_half
        belt = (f[oc.TRANSFER] if lane.mode == oc.OUT else 0.0) if on_transfer else f[oc.LANE_EXIT]
        b, t = b + belt * cell.lane_speed * dt, t + dt
        if lane.seal_since is not None:
            if log["stopped"] is None:
                log["stopped"] = (t, b)
            log["door_while_held"] = max(log["door_while_held"], lane.door)
            log["can_ship_while_held"] = log["can_ship_while_held"] or lane.can_ship
            if release_after is not None and log["released"] is None and t - log["stopped"][0] >= release_after:
                lane.seal_release()
                log["released"] = (t, lane.door)
        if lane.dock_since is not None and b > cell.exit_b - 0.5:
            break
    return log, b


def test_lane_holds_the_pallet_at_the_seal_stop_until_released():
    cell, spec = oc.load_cell(), ls.load_seal()
    lane = oc.PalletLaneController(cell)
    lane.seal_b, lane.seal_clear = spec.stop_b, spec.stop_clear
    log, b = _run_lane(cell, lane, release_after=None, seconds=20.0)
    assert log["stopped"] is not None and abs(log["stopped"][1] - spec.stop_b) < 0.03      # 정지 지점에 섬
    assert abs(b - spec.stop_b) < 0.03 and lane.seal_stop                                  # 보내기 전에는 그대로
    assert log["door_while_held"] == 0.0 and not log["can_ship_while_held"]               # 문은 닫힌 채, 다음 팔레트는 대기
    assert lane.mode == oc.IN                                                              # 이송대는 다음 오버팩을 받음

    lane = oc.PalletLaneController(cell)
    lane.seal_b, lane.seal_clear = spec.stop_b, spec.stop_clear
    log, b = _run_lane(cell, lane, release_after=3.0)
    assert log["released"] is not None and lane.seal_stops == 1
    assert abs(b - cell.exit_b) < 0.2 and lane.dock_stop                                   # 보낸 뒤 도크까지 감
    assert not lane.seal_stop and lane.seal_since is None


def test_released_pallet_waits_for_the_door_only_when_the_stop_is_in_front_of_it():
    """풀린 팔레트: 정지 지점이 문 앞(door_open_before 안)이면 문이 다 열린 뒤, 멀면 바로 감. 어느 쪽이든 도크까지 감
    (멀 때도 문을 기다리면 문은 팔레트가 다가오기를, 벨트는 문이 열리기를 기다려 멈춤)."""
    import dataclasses

    cell, spec = oc.load_cell(), ls.load_seal()
    far = spec.stop_b + cell.pallet_half < cell.door_b - cell.door_open_before
    at = 2.55                                                           # 넓히기 전 핫셀의 문 (x 14.50)
    near = dataclasses.replace(cell, door_xy=(cell.load_xy[0] + at * cell.out_dir[0], cell.load_xy[1] + at * cell.out_dir[1]))
    assert far and spec.stop_b + near.pallet_half >= near.door_b - near.door_open_before
    for c, waits in ((cell, False), (near, True)):
        lane = oc.PalletLaneController(c)
        lane.seal_b, lane.seal_clear = spec.stop_b, spec.stop_clear
        lane.start_holding(0.0)
        b, t, dt, released, moved_door = 0.0, 0.0, 1.0 / 120.0, None, None
        while t < 40.0 and not (lane.dock_since is not None and b > c.exit_b - 0.5):
            if t > 0.5 and lane.ships == 0 and lane.can_ship:
                lane.ship()
            xy = (c.load_xy[0] + b * c.out_dir[0], c.load_xy[1] + b * c.out_dir[1])
            f = lane.update(t, dt, [xy])
            belt = (f[oc.TRANSFER] if lane.mode == oc.OUT else 0.0) if b <= c.lane_half else f[oc.LANE_EXIT]
            if released is None and lane.seal_since is not None and t - lane.seal_since >= 3.0:
                lane.seal_release()
                released = t
            if released is not None and moved_door is None and belt > 0.0:
                moved_door = lane.door                                  # 풀린 뒤 벨트가 다시 돌기 시작할 때 문
            b, t = b + belt * c.lane_speed * dt, t + dt
        assert released is not None and abs(b - c.exit_b) < 0.2 and lane.dock_stop
        assert (moved_door >= 1.0 - 1e-6) if waits else (moved_door == 0.0)


def test_lane_without_a_seal_stop_is_unchanged():
    cell = oc.load_cell()
    lane = oc.PalletLaneController(cell)                                                   # 덮개 없는 라인: seal_b 없음
    log, b = _run_lane(cell, lane)
    assert log["stopped"] is None and lane.seal_stops == 0 and abs(b - cell.exit_b) < 0.2


def test_screw_coupling_turns_into_travel_and_torque():
    from flange_closure import screw_joint as sj

    spec = ls.load_seal()
    travel = float(spec.dims["bolt"]["travel"])
    c = sj.ScrewCoupling(2, spec.pitch, travel=travel)
    c.reset([0.3, -1.0])
    yaw, x = 0.3, 0.0
    for _ in range(200):                                                # 볼트 0 을 위에서 보아 시계 방향으로 2 바퀴 (걸리는 것 없음)
        yaw -= 2.0 * math.pi * 2.0 / 200
        target = c.update([math.atan2(math.sin(yaw), math.cos(yaw)), -1.0], [x, 0.0])[0]
        x = target                                                      # 다음 스텝에 목표까지 내려감
    assert c.turns[0] == pytest.approx(2.0, abs=1e-6) and c.turns[1] == 0.0
    assert c.target(0) == pytest.approx(-2.0 * spec.pitch) and c.target(1) == 0.0
    assert c.force[0] == 0.0 and c.torque[0] == pytest.approx(sj.RUN_TORQUE_NM)      # 한 스텝 늦게 따라가는 것은 하중이 아님
    seat = -travel
    for _ in range(400):                                                # 자리에 닿은 뒤에도 계속 돌림: 머리는 자리에서 멈춤
        yaw -= 2.0 * math.pi * 3.0 / 400
        target = c.update([math.atan2(math.sin(yaw), math.cos(yaw)), -1.0], [x, 0.0])[0]
        x = max(seat, target)
    assert c.force[0] > 0.0
    assert c.torque[0] == pytest.approx(sj.RUN_TORQUE_NM + sj.NUT_FACTOR * sj.DIAMETER_M * c.force[0])
    # 정지 토크에서의 체결력: T = K D F
    assert sj.NUT_FACTOR * sj.DIAMETER_M * sj.MAX_FORCE > spec.torque
    assert c.target(0) >= -(travel + sj.OVERTRAVEL_M) - 1e-12           # 목표는 자리 아래 OVERTRAVEL 에서 멈춤


def test_drive_pins_stand_inside_the_socket_flats():
    np = pytest.importorskip("numpy")
    from doosan_p3020.bolt_runner import p3020_bolt_runner as p3020

    tool, spec = p3020.tool_info(), ls.load_seal()
    pins = np.array(p3020.drive_pins(tool))
    assert len(pins) == 12
    head_half = float(spec.dims["bolt"]["across_flats"]) / 2.0
    socket_half = tool["socket"]["across_flats"] / 2.0
    for k in range(6):                                                  # 핀 겉면은 소켓 면보다 안쪽, 볼트 머리 면보다 바깥
        a = math.radians(30 + 60 * k)
        reach = pins[2 * k:2 * k + 2, :2] @ np.array([math.cos(a), math.sin(a)]) - p3020.DRIVE_PIN_RADIUS_M
        assert np.all(reach < socket_half) and np.all(reach > head_half)


def test_torque_stop_cuts_after_too_many_spindle_turns(flange):
    # 소켓이 머리에 덜 씌워지면 슬라이드가 그대로라 깊이를 못 보고 토크도 오르지 않음: 회전 수로 끔 (48 바퀴 돈 일)
    spec = ls.load_seal()
    hz = 120.0
    stop, _ = _stop(spec, hz=hz)
    free = spec.rpm * math.pi / 30.0
    limit = spec.stop_turns * spec.seat_turns
    assert spec.seat_turns == pytest.approx(spec.dims["bolt"]["travel"] / spec.pitch)
    steps_to_limit = int(math.ceil(limit * 2.0 * math.pi / (free * 0.99) * hz))
    for step in range(1, steps_to_limit):
        assert not stop.update(step, free * 0.99, 0.020)                # 자리 위 15 mm 에 머문 슬라이드
    assert stop.update(steps_to_limit, free * 0.99, 0.020) and stop.by == "turns"
    assert stop.turned == pytest.approx(limit, abs=0.05)
    stop.start(steps_to_limit + 1)                                      # 다시 조이면 처음부터 셈
    assert stop.turned == 0.0 and stop.by is None


def test_bolt_seated_accepts_bolts_driven_to_the_bottom(flange):
    spec = ls.load_seal()
    assert ls.bolt_seated(spec, 0.0)
    assert ls.bolt_seated(spec, spec.seated_within)
    assert not ls.bolt_seated(spec, spec.seated_within + 0.0005)          # 덜 들어감
    assert ls.bolt_seated(spec, -0.0042)                                  # 나사 관절 바닥 (체결 높이 4 mm 아래): 다 들어감
    assert not ls.bolt_seated(spec, -spec.seated_below - 0.0005)
    assert not ls.bolt_seated(spec, None)
