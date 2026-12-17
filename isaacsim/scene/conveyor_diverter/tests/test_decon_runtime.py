"""제염 구동 경계: 정지 중 구동 정지와 제염 타이머 정지 (USD 쓰기만 대역)."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

SCENE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE))
from conveyor_diverter import decon_loop as dl, diverter as dv, bypass_tunnel as bt


def test_decon_hold_stops_belts_and_preserves_wash_clock(monkeypatch):
    writes = []
    monkeypatch.setitem(sys.modules, 'conveyor_diverter.decon_loop_usd', SimpleNamespace(
        set_lane=lambda *a: writes.append(('lane', a[-1])),
        set_module=lambda *a: writes.append(('module', a[-1])),
        set_shutter=lambda *a: None, shutter_leaves=lambda *a: {}))
    monkeypatch.setitem(sys.modules, 'conveyor_diverter.diverter_usd', SimpleNamespace(
        set_belt_speed=lambda *a: writes.append(('branch', a[-1]))))
    loader = importlib.util.spec_from_file_location('conveyor_diverter._decon_test', SCENE/'conveyor_diverter/decon_runtime.py')
    module = importlib.util.module_from_spec(loader)
    loader.loader.exec_module(module)
    specs = dv.load_specs()
    spec = dl.load_decon(specs, bt.load_tunnel(specs[0]))
    cell = module.DeconCell(SimpleNamespace(GetPrimAtPath=lambda path: True), spec, specs[1], seed=7,
        dose_limit_msvh=2.0, noise_sigma_ratio=0.0, notify=lambda text: None, pose=lambda path: None)
    # 실제 구동기에 전달되는 값과 제어기에 전달되는 시간의 정지/재개를 검사합니다.
    controller = SimpleNamespace(lane_factor={'Intake': 1.0}, velocities=lambda: {'Wash': (.4, 0.)},
                                 branch_factor=1.0, shutter={}, update=Mock())
    cell.controller = controller
    cell.physics_step(10., 1., hold=True)
    assert writes == [('lane', 0.), ('module', (0., 0.)), ('branch', 0.)]
    controller.update.assert_not_called()
    cell.physics_step(11., 1., hold=False)
    assert controller.update.call_args.args[:2] == (10., 1.)
    assert writes[-3:] == [('lane', 1.), ('module', (.4, 0.)), ('branch', 1.)]
