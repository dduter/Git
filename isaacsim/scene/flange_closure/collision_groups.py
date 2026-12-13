"""Collision groups of the flange-bolted 320 L overpack (isaacsim/scene/assets/overpack_320l_flange).

Every M16 bolt carries four colliders:
  collisions        the Factory SDF mesh (22,395 points): only there to mesh with the flange thread
  head_collision    convex hex head: what the socket turns and what clamps the lid
  shank_collision   convex cylinder: keeps the bolt in the lid hole
  pilot_collision   convex pilot point: centres the bolt in the flange thread
The groups keep the two SDF thread meshes to themselves, the way NVIDIA's Franka nut-and-bolt demo
(omni.physx.demos) does it:
  ThreadMale    bolt SDF meshes        collide with the flange threads (and the pilots), nothing else
  ThreadFemale  flange thread SDFs     collide with the bolt SDF meshes, the pilots and the lid
  Lid           the lid                collides with everything but the bolt SDF meshes
  Other         drum, heads, shanks and whatever else may touch a bolt (robot, floor, gripper)
The pilot is in no group, so it collides with everything.
The lid keeps resting on the top faces of the flange threads, right beside every bolt. Without that support
it sank 0.03 mm further into the flange under the clamp load, the bolts crept for longer before they stalled,
and one bolt of eight then would not come loose again at 1.5 x the tightening torque
(doosan_p3020/sim/flange_bolt_check.py --driver joint).

Measured (Isaac Sim 5.1, 240 Hz, P3020 driving two bolts, three runs each): 14.2 -> 10.8 ms per physics step.
A collider that may touch a bolt and is left out of `Other` still works: it then meets the SDF mesh as well as
the convex head. (Step time was the same with a socket resting on a bolt; not measured while tightening.)
"""
from __future__ import annotations

from pxr import Usd, UsdGeom, UsdPhysics

THREAD_MESH = 'collisions'
CONVEX = ('head_collision', 'shank_collision')
GROUPS = ('ThreadMale', 'ThreadFemale', 'Lid', 'Other')


def thread_collision_groups(stage, scope, bolt_bodies, threads, lid, others):
    """Define the four groups under `scope`.

    bolt_bodies: rigid body prim path of every bolt (.../factory_bolt_loose)
    threads:     prim that holds the flange thread colliders (<body>/threads)
    lid:         the lid prim
    others:      prims whose colliders may touch a bolt: <body>/collision, robot, floor (subtrees count)
    """
    scope = str(scope)
    UsdGeom.Scope.Define(stage, scope)
    members = dict(ThreadMale=[f'{b}/{THREAD_MESH}' for b in map(str, bolt_bodies)],
                   ThreadFemale=[str(threads)], Lid=[str(lid)],
                   Other=[str(p) for p in others] + [f'{b}/{c}' for b in map(str, bolt_bodies) for c in CONVEX])
    groups = {}
    for name in GROUPS:
        groups[name] = UsdPhysics.CollisionGroup.Define(stage, f'{scope}/{name}')
        Usd.CollectionAPI.Apply(groups[name].GetPrim(), 'colliders').CreateIncludesRel().SetTargets(members[name])
    groups['ThreadMale'].CreateFilteredGroupsRel().SetTargets([f'{scope}/Other', f'{scope}/Lid'])
    groups['ThreadFemale'].CreateFilteredGroupsRel().SetTargets([f'{scope}/Other'])
    return groups


def add_to_other(stage, scope, paths):
    """Put more colliders (a robot, a floor) into the `Other` group of an assembly that already has its groups."""
    rel = Usd.CollectionAPI(stage.GetPrimAtPath(f'{scope}/Other'), 'colliders').GetIncludesRel()
    for p in paths:
        rel.AddTarget(str(p))
