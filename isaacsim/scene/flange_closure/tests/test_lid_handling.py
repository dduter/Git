"""The flange lid as a robot handles it: grapple collar against the drum gripper, centring skirt, carried bolts.

Reads the generated numbers only (flange_closure.json, radial_gripper.json): no pxr, no Isaac Sim.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[3]
CLOSURE = ISAACSIM_DIR / 'scene' / 'assets' / 'overpack_320l_flange' / 'flange_closure.json'
GRIPPER = ISAACSIM_DIR / 'fanuc_m900ib700e' / 'assets' / 'radial_gripper' / 'radial_gripper.json'

DRUM_HEIGHT = 0.884                 # 200 L drum, and its tolerance (drum_specs.yaml, radial_gripper.py)
DRUM_TOP_TOL = 0.005
ARM2_LID_LIMIT_KG = 40.0            # facility_arm_controller.plan_arm2_lid_place


@pytest.fixture(scope='module')
def closure():
    return json.loads(CLOSURE.read_text())


@pytest.fixture(scope='module')
def gripper():
    if not GRIPPER.is_file():
        pytest.skip('radial gripper JSON not generated')
    return json.loads(GRIPPER.read_text())


def test_collar_is_the_top_of_a_200l_drum(closure, gripper):
    g, spec = closure['lid']['grapple'], gripper['spec']
    assert g['band_apex_radius'] == pytest.approx(spec['band_apex_r'])
    assert g['band_tip_radius'] == pytest.approx(spec['band_tip_r'])
    assert g['neck_radius'] == pytest.approx(spec['body_radius'])
    assert g['top_local_z'] - g['band_apex_local_z'] == pytest.approx(spec['drum_height'] - spec['band_apex_z'])
    assert g['top_local_z'] - g['band_tip_local_z'] == pytest.approx(spec['drum_height'] - spec['band_tip_z'])


def test_hooks_clear_the_lid_flange_and_the_bolt_heads(closure, gripper):
    lid, spec = closure['lid'], gripper['spec']
    # lowest point of a hook before it seats, below the top of what it grips
    reach = spec['drum_height'] - gripper['clearances']['lip_lowest_zd_before_seat_m']
    assert lid['grapple']['top_local_z'] - reach >= lid['flange_thickness'] + 0.008
    # outer face of an open hook against the inner corners of the bolt heads (the hooks may stand at any angle)
    open_outer = (gripper['positions_lip_tip_radius_m']['open'] + spec['engagement'] + spec['gap']
                  + spec['shank_thickness'])
    heads_inner = closure['bolt_circle_radius'] - closure['bolt']['across_flats'] / math.sqrt(3)
    assert heads_inner - open_outer >= 0.010


def test_skirt_centres_the_lid_before_a_carried_bolt_touches(closure):
    lid, skirt = closure['lid'], closure['lid']['skirt']
    assert 0.0005 <= closure['inner_radius'] - skirt['radius'] <= 0.002
    assert skirt['radial_play'] == pytest.approx(closure['inner_radius'] - skirt['radius'])
    assert skirt['full_radius_below_seat'] >= lid['carried_bolt']['tip_below_seat'] + 0.003
    assert skirt['radius'] - skirt['tip_radius'] >= 0.010              # what the taper catches
    # a drum standing in the overpack stays below the skirt
    drum_top = closure['floor_z'] + DRUM_HEIGHT + DRUM_TOP_TOL
    assert closure['seat_z'] - skirt['tip_below_seat'] - drum_top >= 0.005


def test_carried_bolt_hangs_by_its_head(closure):
    lid, bolt = closure['lid'], closure['bolt']
    carried = lid['carried_bolt']
    assert carried['origin_local_z'] == pytest.approx(lid['flange_thickness'] + bolt['head_height'])
    assert closure['seat_z'] + carried['origin_local_z'] == pytest.approx(bolt['seated_origin_z'])
    assert carried['tip_below_seat'] == pytest.approx(bolt['thread_length'] + bolt['pilot_length'] - lid['flange_thickness'])


def test_lid_with_bolts_is_within_the_arm2_lid_limit_and_stacks(closure):
    lid = closure['lid']
    assert lid['mass_kg'] + closure['bolt_count'] * closure['bolt']['simulation_mass_kg'] <= ARM2_LID_LIMIT_KG
    # stacked pan-on-collar: the upper lid's bolts and skirt stay above the lower lid's flange and bolt heads
    lower_head_top = lid['carried_bolt']['origin_local_z']
    assert lid['stack_pitch'] - lid['carried_bolt']['tip_below_seat'] > lower_head_top
    assert lid['stack_pitch'] - lid['skirt']['tip_below_seat'] > lid['grapple']['band_apex_local_z'] - 0.02
