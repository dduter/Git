"""오버팩 팔레트 레인 (ARM #2 셀) 형상과 벨트 제어 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests
"""
from pathlib import Path
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter import overpack_cell as oc  # noqa: E402

DT = 1.0 / 120.0


@pytest.fixture(scope="module")
def cell():
    return oc.load_cell()


def _belt_under(cell, xy):
    a, b = cell.ab(xy)
    h = cell.lane_half
    if abs(b) <= h and a < -h:
        return oc.LANE_IN
    if abs(a) <= h and abs(b) <= h:
        return oc.TRANSFER
    if abs(a) <= h and h < b <= cell.exit_end_b:
        return oc.LANE_EXIT
    return None


def _run(cell, lane, pallets, t, seconds, ship_at=None):
    """팔레트 중심이 놓인 벨트의 속도로 팔레트를 옮기는 간단한 모형."""
    door_max = 0.0
    for _ in range(int(seconds / DT)):
        if ship_at is not None and t >= ship_at and lane.can_ship:
            lane.ship()
            ship_at = None
        lane.update(t, DT, pallets)
        door_max = max(door_max, lane.door)
        for i, xy in enumerate(pallets):
            belt = _belt_under(cell, xy)
            if belt is None:
                continue
            d = {oc.LANE_IN: cell.in_dir, oc.TRANSFER: lane.transfer_direction(), oc.LANE_EXIT: cell.out_dir}[belt]
            v = cell.lane_speed * lane.factor[belt]
            pallets[i] = (xy[0] + d[0] * v * DT, xy[1] + d[1] * v * DT)
        t += DT
    return t, door_max


def test_lane_geometry(cell):
    belts = cell.lane_belts()
    assert set(belts) == set(oc.LANE_BELTS)
    transfer, _ = belts[oc.TRANSFER]
    assert transfer.center[:2] == pytest.approx(cell.load_xy)
    for box, _ in belts.values():
        assert box.center[2] + box.size[2] / 2.0 == pytest.approx(cell.lane_z)
    # 안내 레일은 팔레트보다 넓고 레인 폭 안에 있습니다
    assert cell.pallet_half < cell.guide_offset < cell.lane_half
    assert cell.floor_z == pytest.approx(cell.lane_z + cell.pallet_size[2] + oc.OVERPACK_FLOOR_M)


def test_incoming_pallet_waits_then_takes_load(cell):
    lane = oc.PalletLaneController(cell)
    lane.start_holding(0.0)
    pallets = [tuple(cell.load_xy), tuple(cell.spawn_xy)]
    t, _ = _run(cell, lane, pallets, 0.0, 25.0)
    a_wait, _ = cell.ab(pallets[1])
    assert lane.mode == oc.HOLD and lane.factor[oc.LANE_IN] == 0.0
    # 기다리는 팔레트 앞면은 이송대에서 hold_gap 앞에 섭니다
    assert a_wait + cell.pallet_half == pytest.approx(-cell.lane_half - cell.hold_gap, abs=0.03)
    t, door_max = _run(cell, lane, pallets, t, 40.0, ship_at=t)
    a_new, b_new = cell.ab(pallets[1])
    assert lane.ships == 1 and lane.arrivals == 2 and lane.mode == oc.HOLD
    assert abs(a_new) < 0.03 and abs(b_new) < 0.03          # 다음 빈 오버팩이 적재 지점에 섬
    _, b_out = cell.ab(pallets[0])
    assert b_out == pytest.approx(cell.exit_b, abs=0.05)     # 나간 팔레트는 출구 도크에 섬
    assert lane.dock_stop and door_max == pytest.approx(1.0)


def test_cannot_ship_while_dock_occupied(cell):
    lane = oc.PalletLaneController(cell)
    lane.start_holding(0.0)
    lane.dock_stop = True
    assert not lane.can_ship
    lane.dock_stop = False
    assert lane.can_ship and lane.ship()


def test_drop_release_keeps_hooks_above_rim_and_drum_inside(cell):
    """위에서 놓을 때 갈고리 립은 오버팩 테두리 위, 드럼 밑면은 테두리 아래 (드럼 절반 이상이 안)."""
    assert cell.drop_release in oc.DROP_MODES
    assert cell.hook_rim_clearance > 0.02
    assert cell.floor_z + cell.drop_height + 0.5 * oc.DRUM_HEIGHT_M < cell.rim_z


def test_drop_release_height_is_validated(tmp_path):
    import yaml

    cfg = yaml.safe_load(oc.CONFIG.read_text(encoding="utf-8"))
    for key, value in (("drop_release_height_m", 0.60), ("drop_release_height_m", 0.0), ("drop_release", "sometimes")):
        bad = yaml.safe_load(oc.CONFIG.read_text(encoding="utf-8"))
        bad["cell"][key] = value
        path = tmp_path / "repack.yaml"
        path.write_text(yaml.safe_dump(bad, allow_unicode=True), encoding="utf-8")
        with pytest.raises(ValueError):
            oc.load_cell(path)
    assert cfg["cell"]["drop_release"] == "auto"


def test_overpack_cell_deactivates_arm2_placeholder(cell):
    assert "/World/Facility/TeammateRobots/ARM2_Overpack" in cell.deactivate
