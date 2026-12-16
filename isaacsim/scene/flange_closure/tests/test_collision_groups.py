"""CPU tests of the flange closure's collision groups (needs pxr: usd-core or Isaac Sim's Python)."""
from __future__ import annotations

from pathlib import Path
import sys

import pytest

pytest.importorskip('pxr')
from pxr import Sdf, Usd, UsdPhysics  # noqa: E402

SCENE_DIR = Path(__file__).resolve().parents[2]                 # isaacsim/scene
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from flange_closure import collision_groups as cg  # noqa: E402

ASSET = SCENE_DIR / 'assets' / 'overpack_320l_flange'


def targets(stage, path, rel):
    return [str(p) for p in stage.GetPrimAtPath(path).GetRelationship(rel).GetTargets()]


def test_groups_keep_the_thread_meshes_to_themselves():
    stage = Usd.Stage.CreateInMemory()
    bolts = ['/W/bolts/bolt_0/factory_bolt_loose', '/W/bolts/bolt_1/factory_bolt_loose']
    cg.thread_collision_groups(stage, '/W/Groups', bolts, '/W/body/threads', '/W/lid', ['/W/body/collision', '/W/Floor'])
    for name in cg.GROUPS:
        assert stage.GetPrimAtPath(f'/W/Groups/{name}').IsA(UsdPhysics.CollisionGroup)
    assert targets(stage, '/W/Groups/ThreadMale', 'collection:colliders:includes') == [b + '/collisions' for b in bolts]
    assert targets(stage, '/W/Groups/ThreadFemale', 'collection:colliders:includes') == ['/W/body/threads']
    assert targets(stage, '/W/Groups/Lid', 'collection:colliders:includes') == ['/W/lid']
    other = targets(stage, '/W/Groups/Other', 'collection:colliders:includes')
    assert set(other) == {'/W/body/collision', '/W/Floor'} | {f'{b}/{c}' for b in bolts for c in cg.CONVEX}
    assert all('pilot' not in p for p in other)                 # the pilot point collides with everything
    assert targets(stage, '/W/Groups/ThreadMale', 'physics:filteredGroups') == ['/W/Groups/Other', '/W/Groups/Lid']
    # the lid keeps resting on the flange thread tops: only `Other` is filtered against the flange threads
    assert targets(stage, '/W/Groups/ThreadFemale', 'physics:filteredGroups') == ['/W/Groups/Other']
    assert not stage.GetPrimAtPath('/W/Groups/Lid').GetRelationship('physics:filteredGroups').GetTargets()

    cg.add_to_other(stage, '/W/Groups', ['/W/Robot'])
    assert '/W/Robot' in targets(stage, '/W/Groups/Other', 'collection:colliders:includes')


def test_bolt_asset_has_the_convex_colliders():
    layer = Sdf.Layer.FindOrOpen(str(ASSET / 'M16_Bolt.usda'))
    body = '/M16_Bolt/factory_bolt_loose'
    for name in cg.CONVEX + ('pilot_collision',):
        spec = layer.GetPrimAtPath(f'{body}/{name}')
        assert spec is not None and spec.typeName == 'Mesh', name
        assert spec.attributes['physics:approximation'].default == 'convexHull'
    assert layer.GetPrimAtPath(body).attributes['physics:mass'].default == pytest.approx(0.5)


@pytest.mark.parametrize('name', ['Overpack320L_FlangeReady', 'Overpack320L_FlangeClosed'])
def test_assemblies_carry_the_groups(name):
    layer = Sdf.Layer.FindOrOpen(str(ASSET / f'{name}.usda'))
    scope = f'/{name}/CollisionGroups'
    male = layer.GetPrimAtPath(f'{scope}/ThreadMale')
    assert len(male.relationships['collection:colliders:includes'].targetPathList.explicitItems) == 8
    assert [str(p) for p in male.relationships['physics:filteredGroups'].targetPathList.explicitItems] == [
        f'{scope}/Other', f'{scope}/Lid']
    lid = layer.GetPrimAtPath(f'{scope}/Lid').relationships['collection:colliders:includes']
    assert [str(p) for p in lid.targetPathList.explicitItems] == [f'/{name}/lid']
    for path in (f'/{name}/body', f'/{name}/lid', f'/{name}/bolts/bolt_0'):
        refs = layer.GetPrimAtPath(path).referenceList.prependedItems
        assert refs and not Path(refs[0].assetPath).is_absolute() and (ASSET / refs[0].assetPath).is_file()
