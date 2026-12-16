"""CPU tests of the coarse thread meshes (numpy only; the stage test needs pxr and is skipped without it)."""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]                 # isaacsim/scene
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from flange_closure import coarse_thread as ct  # noqa: E402

PILOT_R, HOLE_R = 6.3e-3, 8.75e-3                               # build_flange_bolt_overpack.py: pilot point, lid hole


def radius(pts):
    return np.hypot(pts[:, 0], pts[:, 1])


def test_both_meshes_are_closed_solids():
    (mp, mt), (fp, ft) = ct.build()
    for pts, tris in ((mp, mt), (fp, ft)):
        closed, volume = ct.is_closed(pts, tris)
        assert closed and volume > 0
    assert len(mp) < 4000 and len(fp) < 2500                    # the Factory meshes have 22,395 and 13,089 points


def test_thread_fits_the_parts_around_it():
    (mp, _), (fp, _) = ct.build()
    assert radius(mp).max() == pytest.approx(ct.CREST_MM * ct.MM)
    assert radius(mp).max() < HOLE_R                            # the bolt still passes the lid hole
    bore = radius(fp)[radius(fp) < 0.010]
    assert bore.min() > PILOT_R + 0.3e-3                        # the pilot point enters the flange thread freely
    assert bore.min() == pytest.approx((ct.CREST_MM - ct.DEPTH_MM + ct.CLEAR_RADIAL_MM) * ct.MM)
    assert radius(fp).max() == pytest.approx(ct.RING_OUTER_MM * ct.MM)
    assert (fp[:, 2].min(), fp[:, 2].max()) == pytest.approx((0.010, 0.023))    # the Factory nut's 13 mm of thread
    assert (mp[:, 2].min(), mp[:, 2].max()) == pytest.approx((0.0105, 0.035))


def test_bolt_and_flange_thread_do_not_overlap_when_in_phase():
    pitch, root, crest = ct.PITCH_MM * ct.MM, (ct.CREST_MM - ct.DEPTH_MM) * ct.MM, ct.CREST_MM * ct.MM
    s = np.linspace(0, pitch, 400, endpoint=False)
    bolt = ct.profile(s, pitch, root, crest, thin=ct.CLEAR_AXIAL_MM * ct.MM)
    bore = ct.profile(s, pitch, root, crest) + ct.CLEAR_RADIAL_MM * ct.MM
    assert (bore - bolt).min() == pytest.approx(ct.CLEAR_RADIAL_MM * ct.MM)
    # half a pitch out of phase the teeth would collide: that is what carries the clamp load
    assert (bore - np.roll(bolt, 200)).min() < -0.5e-3


def test_thread_is_right_handed_with_the_given_pitch():
    pitch, root, crest = 4e-3, 6.74e-3, 7.84e-3
    crest_z = lambda theta: theta / (2 * np.pi) * pitch         # the crest climbs one pitch a turn
    for theta in (0.0, np.pi / 2, np.pi):
        assert ct.profile(crest_z(theta) - pitch * theta / (2 * np.pi), pitch, root, crest) == pytest.approx(crest)
    with pytest.raises(ValueError):
        ct.profile(0.0, 1e-3, root, crest)                      # a 1 mm pitch has no room for a 1.1 mm deep tooth


def test_apply_overrides_the_thread_meshes_on_the_stage_only():
    pytest.importorskip('pxr')
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.CreateInMemory()
    bolts = ['/W/bolts/bolt_0/factory_bolt_loose', '/W/bolts/bolt_1/factory_bolt_loose']
    for b in bolts:
        m = UsdGeom.Mesh.Define(stage, f'{b}/collisions')
        m.CreatePointsAttr([(0, 0, 0)] * 5)
        m.CreateNormalsAttr([(0, 0, 1)] * 5)
    UsdGeom.Mesh.Define(stage, '/W/body/threads/thread_0/thread').CreatePointsAttr([(0, 0, 0)] * 3)
    out = ct.apply(stage, bolts, '/W/body/threads')
    assert out['pitch'] == pytest.approx(0.004) and out['bolts'] == 2 and out['flange_threads'] == 1
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath(bolts[1] + '/collisions'))
    assert len(mesh.GetPointsAttr().Get()) == out['bolt_points']
    assert mesh.GetNormalsAttr().Get() is None
    assert len(UsdGeom.Mesh(stage.GetPrimAtPath('/W/body/threads/thread_0/thread')).GetPointsAttr().Get()) == \
        out['flange_thread_points']
    with pytest.raises(ValueError):
        ct.apply(stage, ['/W/nowhere'], '/W/body/threads')
