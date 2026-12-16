"""검사 모니터의 적재 · 재포장 탭으로 보내는 것 (monitor_taps.StageTaps): 실행부의 기록 -> 단계 · 판단 근거 · 사진 (Isaac Sim 없이)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter.monitor_taps import StageTaps  # noqa: E402


class _Monitor:
    def __init__(self):
        self.steps, self.photos = [], []

    def step(self, drum, stage, step, **fields):
        self.steps.append(dict(fields, drum=drum, stage=stage, step=step))

    def photo(self, drum, stage, name, rgb, **fields):
        self.photos.append(dict(fields, drum=drum, stage=stage, name=name, shape=np.shape(rgb)))


class _Sealer:                       # 볼트 허용치 상수가 없는 모듈의 덮개 셀
    def __init__(self):
        self.spec = SimpleNamespace(bolt_count=8, seated_within=0.0005, lid_seat_tolerance=0.003, look_min_found=4)
        self.records = []


def _palletizer():
    spec = SimpleNamespace(min_lift=0.02, place_tolerance=0.03, deck_top_z=0.31)
    return SimpleNamespace(spec=spec, job=None, records=[], attempts={7: 1}, book=SimpleNamespace(exchanges={"A": 0, "B": 0}),
                           cell=None)


def _drum(index, grade, kind):
    return dict(index=index, info=SimpleNamespace(grade=grade), verdict=dict(label=dict(kind=kind)))


def test_pallet_grade_place_and_stand_in_exchange():
    monitor, pz = _Monitor(), _palletizer()
    taps = StageTaps(monitor, palletizer=pz)
    taps.update(1.0, [_drum(7, "B", "intermediate")])          # 투입 정보는 B 지만 라벨은 중준위 -> A
    pz.job = dict(index=7, grade="A", slot=2, mass_kg=250.0)
    taps.update(2.0)
    taps.update(3.0)                                            # 같은 작업은 한 번만
    grade = [s for s in monitor.steps if s["step"] == "grade"]
    assert len(grade) == 1 and grade[0]["ok"] is True and grade[0]["stage_status"] == "picking"
    assert grade[0]["checks"][0]["value"] == "중준위" and "Load A" in grade[0]["summary"]
    pz.job = None
    pz.records.append(dict(index=7, grade="A", slot=2, attempt=1, lift_m=0.05, grasped=True, max_carry_tilt_deg=1.2, placed=True,
                           place_error_m=0.004, place_height_error_m=0.002, place_tilt_deg=0.5, started_at=10.0, finished_at=30.0))
    taps.update(30.0)
    placed = monitor.steps[-1]
    assert placed["step"] == "palletize" and placed["stage_status"] == "placed" and placed["ok"] is True
    assert all(c["ok"] in (True, None) for c in placed["checks"])
    assert placed["yard"]["occupancy"] == {"A": {"2": 7}, "B": {}}
    pz.book.exchanges["A"] = 1                                  # 대역이 팔레트째 내보냄
    taps.update(40.0)
    gone = monitor.steps[-1]
    assert gone["step"] == "exchange" and gone["stage_status"] == "stored" and gone["yard"]["occupancy"]["A"] == {}
    assert not taps.errors


def test_pallet_not_grasped_is_outside_the_lift_limit():
    monitor, pz = _Monitor(), _palletizer()
    taps = StageTaps(monitor, palletizer=pz)
    pz.records.append(dict(index=7, grade="B", slot=0, attempt=1, lift_m=0.003, grasped=False, max_carry_tilt_deg=0.0,
                           placed=False, place_error_m=None, place_height_error_m=None, place_tilt_deg=None,
                           started_at=1.0, finished_at=9.0))
    taps.update(9.0)
    step = monitor.steps[-1]
    assert step["stage_status"] == "not_grasped" and step["ok"] is False
    assert step["checks"][0]["name"] == "시험 들기" and step["checks"][0]["ok"] is False
    assert step["yard"]["occupancy"]["B"] == {}


def test_repack_unit_shots_wait_for_their_drum():
    monitor = _Monitor()
    eye = SimpleNamespace(on_shot=None, cfg=SimpleNamespace(min_margin=0.01))
    sealer = _Sealer()
    cell = SimpleNamespace(units=[], records=[], sealer=sealer, eye=eye,
                           cell=SimpleNamespace(place_tolerance=0.02, place_height_tolerance=0.02, min_lift=0.02),
                           oc=SimpleNamespace(OVERPACK_INNER_RADIUS_M=0.34))
    taps = StageTaps(monitor, repack=SimpleNamespace(cell=cell))
    assert eye.on_shot == taps._on_shot
    rgb = np.zeros((6, 8, 3), np.uint8)
    eye.on_shot(dict(kind="overpack", index=3, t=5.0, ok=True, coverage=0.9, radius_mm=340.0, rms_mm=0.8, error_mm=1.2,
                     holes=dict(ok=True, method="hough", found=8, phase_deg=11.2, strength=0.95)), rgb)
    taps.update(5.0)
    assert monitor.steps == [] and monitor.photos == []          # 오버팩 #3 에 아직 드럼이 없음
    eye.on_shot(dict(kind="stand", index=9, t=6.0, ok=True, coverage=0.8, radius_mm=290.0, rms_mm=1.0, tilt_deg=4.0,
                     tilt_dir_deg=30.0, bad_sectors_deg=[40.0, 50.0], tool_yaw_deg=25.0, hooks_on_damage=0.0, short_mm=-12.0,
                     lower_m=0.015, footprint_radius_mm=300.0, margin_mm=25.0, tight=False, shift_mm=8.0, leaning=True,
                     shifted=False, error_mm=2.0), rgb)
    cell.records.append(dict(index=9, unit=3, grasped=True, placed=True, place_error_m=0.01, place_height_error_m=0.0,
                             place_tilt_deg=1.0, place_precise=True, pick_source="camera", overpack_source="camera", lift_m=0.05,
                             attempt=1))
    taps.update(20.0)
    steps = {s["step"]: s for s in monitor.steps}
    assert set(steps) == {"stand", "pack", "overpack"} and all(s["drum"] == 9 for s in monitor.steps)
    assert steps["stand"]["ok"] is True and "공구 +25 도" in steps["stand"]["summary"]
    assert steps["pack"]["stage_status"] == "packed" and steps["overpack"]["checks"][2]["value"] == "8 개 (허프 원 검출)"
    assert sorted(p["name"] for p in monitor.photos) == ["overpack", "stand"] and all(p["drum"] == 9 for p in monitor.photos)
    sealer.records.append(dict(unit=3, drum=9, lid_by="arm_2", lid_attempts=1, lid_out_of_tolerance=False,
                               lid_errors_mm=dict(lid_xy=1.0, lid_z=0.5, bolt_xy=0.8, bolt_z=0.2), bolts_seated=8, sealed=True,
                               problem=None, bolt_view=dict(source="camera"),
                               bolts=[dict(bolt=k, seated=True, stopped_by="torque", torque_nm=55.0, seconds=3.2,
                                           head_error_mm=0.1) for k in range(8)]))
    taps.update(80.0)
    lid, bolts = monitor.steps[-2], monitor.steps[-1]
    assert lid["step"] == "lid" and lid["ok"] is True and lid["checks"][2]["ok"] is True       # 덮개 중심 1 mm <= 3 mm
    assert bolts["step"] == "bolts" and bolts["stage_status"] == "sealed" and len(bolts["data"]["bolts"]) == 8
    assert bolts["data"]["seated_within_mm"] == pytest.approx(0.5)
    taps.close()
    assert eye.on_shot is None and not taps.errors
