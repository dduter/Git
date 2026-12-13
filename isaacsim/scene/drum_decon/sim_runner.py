#!/usr/bin/env python3
"""200 L drum: surface contamination washed off by the robot's spray nozzle.

Run it through the launcher of the robot that owns the cell, e.g.
bash isaacsim/doosan_h2515/sim/drum_decon.sh                              GUI, one wash cycle
bash isaacsim/doosan_h2515/sim/drum_decon.sh --headless --validate        checks + full cycle + report
bash isaacsim/doosan_h2515/sim/drum_decon.sh --headless --seconds 120 --preview --tag mid

--config is the cell's YAML (robot, mount, nozzle, drum, contamination, trajectory); every path in it is
relative to isaacsim/. nozzle_scene.build writes the wash station scene (drain basin, robot cell, nozzle,
water system); in the session layer the drum is placed on the grate. The robot washes the lid and the
side (rings) along a trajectory planned with Lula (IK with a roll search about the spray axis,
time-stamped cubic spline).

Contamination lives on the drum's side and top UV maps (config contamination.*); the spray removes it
with C <- max(0, C - k I dt), where I comes from a texel-gather raycast of the nozzle cone (Warp, GPU).
The drum's own albedo textures show C * Dirty + (1 - C) * Clean. The same maps are the radiation source
a fixed monitor (runtime.radiation_sensor) measures.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

SCENE_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/scene
ISAACSIM_DIR = SCENE_DIR.parent                                 # config paths are relative to this
ARTIFACTS = SCENE_DIR / 'artifacts' / 'drum_decon'
sys.path.insert(0, str(SCENE_DIR))                              # drum_decon.…, runtime.…

RUNTIME_NOZZLE_KEYS = ('spray_velocity', 'spray_angle', 'emission_rate', 'particle_lifetime')


# ------------------------------------------------------------------ scene

def setup_scene(stage, cfg):
    """Session-layer edits: no target box, the drum on the grate, a camera."""
    from pxr import Gf, Sdf, UsdGeom
    drum_cfg = cfg['drum']
    for path in drum_cfg.get('deactivate', []):
        prim = stage.GetPrimAtPath(path)
        if prim:
            prim.SetActive(False)
    asset = ISAACSIM_DIR / drum_cfg['asset']
    if not asset.exists():
        raise FileNotFoundError(asset)
    drum = UsdGeom.Xform.Define(stage, drum_cfg['prim'])
    drum.GetPrim().GetReferences().AddReference(str(asset))   # session layer only, never saved
    drum.AddTranslateOp().Set(Gf.Vec3d(*drum_cfg['position']))
    mass = drum.GetPrim().GetAttribute('physics:mass')
    if not mass:
        raise RuntimeError(f"{drum_cfg['prim']}: the drum asset has no physics:mass")
    mass.Set(float(drum_cfg['mass_kg']))
    camera_cfg = cfg['camera']
    camera = UsdGeom.Camera.Define(stage, camera_cfg['path'])
    camera.CreateFocalLengthAttr(float(camera_cfg['focal_length']))
    camera.CreateClippingRangeAttr(Gf.Vec2f(.02, 200.))
    camera.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(
        Gf.Vec3d(*camera_cfg['eye']), Gf.Vec3d(*camera_cfg['target']), Gf.Vec3d(0, 0, 1)).GetInverse())
    return str(asset)


def drum_world_position(stage, path):
    from pxr import UsdGeom
    import numpy as np
    matrix = UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(path))
    return np.array(matrix.ExtractTranslation(), dtype=float)


# ------------------------------------------------------------------ trajectory

def robot_cell(cfg):
    """The robot cell of this config: base position from the workspace study (config workspace.chosen:
    distance from the drum axis, base height) and the nozzle mount.
    Returns (cell for nozzle_scene.build, nozzle_spray keys)."""
    scene = cfg['scene']
    from drum_decon.wash_trajectory import cell_base
    chosen = cfg['workspace']['chosen']
    base = cell_base(cfg, chosen)
    home = dict(zip(cfg['robot']['joints'], cfg['robot'].get('home_deg', [])))
    cell = dict(output=scene['output'], asset=scene['robot']['asset'], yaw_deg=scene['robot'].get('yaw_deg', 0.),
                mount=scene['robot'].get('mount', 'floor'), position=[float(v) for v in base[:3, 3]],
                pedestal=scene.get('pedestal'), booth=scene.get('booth'), home=home)
    # Same frame as doosan_h2515/drum_wash/wash_workspace.nozzle_tool: spray axis x, mount_angle_deg from the flange axis (z).
    nozzle = dict(end_effector_link=scene['robot']['end_effector_link'], mount_translation=[0., 0., 0.],
                  mount_rotation_xyz_deg=[0., chosen['mount_angle_deg'] - 90., 0.],
                  nozzle_length=chosen['nozzle_length'], nozzle_shape=scene.get('nozzle_shape', 'tube'))
    return cell, nozzle


def plan_wash(stage, cfg, replan=False, log=print):
    """Chain from USD -> Lula robot -> ring arcs -> passes -> trajectory.
    The joint configurations and knot times are cached under scene/artifacts/drum_decon/plans."""
    import numpy as np
    from drum_decon.lula_robot import LulaArm, LulaJointTrajectory, RollPlanner
    from drum_decon.wash_trajectory import (Capsule, DrumWashSpec, JointTrajectory, cell_obstacles, chain_from_usd,
                                         limit_joints,
                                         drum_wash_passes)
    robot = cfg['robot']
    chain = limit_joints(chain_from_usd(stage, robot['joints'], robot['tool'], robot['tool_axis']),
                         robot.get('planning_limits_deg'))
    joint_names = [joint.name for joint in chain.joints]
    link_names = ['base_link'] + [f'{name}_link' for name in joint_names]
    arm = LulaArm(chain, joint_names, link_names, acceleration_limits=robot['acceleration_limits'])
    drum = cfg['drum']
    center = np.asarray(drum['position'], dtype=float)
    trajectory_cfg = {k: v for k, v in cfg['trajectory'].items() if k != 'planner'}
    spec = DrumWashSpec(center=tuple(center), radius=drum['body_radius'], height=drum['height'],
                        robot_xy=tuple(chain.base[:2, 3]), **trajectory_cfg)
    capsules = [Capsule.from_config(item) for item in robot['capsules']]
    cylinders = cell_obstacles(cfg, chain.base)     # drum, and the pedestal or the booth walls and ceiling
    planner = RollPlanner(arm, capsules, cylinders, robot['floor_z'], **cfg['trajectory']['planner'])
    q_home = np.radians(robot.get('home_deg', [0.] * chain.dof))
    key_source = json.dumps(dict(trajectory=cfg['trajectory'], robot=robot, drum=drum,
                                 cell=[cfg.get('scene'), (cfg.get('workspace') or {}).get('column')],
                                 chain=[np.round(chain.base, 6).tolist(), np.round(chain.tool, 6).tolist()] +
                                       [[np.round(j.parent_from_joint, 6).tolist(), np.round(j.child_from_joint, 6).tolist(),
                                         j.axis.tolist(), j.lower, j.upper, j.max_velocity] for j in chain.joints],
                                 version=5), sort_keys=True)
    key = hashlib.sha1(key_source.encode()).hexdigest()[:12]
    cache = ARTIFACTS / 'plans' / f'plan_{key}.npz'
    started = time.perf_counter()
    if cache.exists() and not replan:
        data = np.load(cache, allow_pickle=False)
        report = json.loads(str(data['report']))
        base = JointTrajectory(data['times'], data['q'], data['spray'], [str(x) for x in data['labels']], report)
        lula_trajectory, times = arm.time_stamped(base.q, base.times)
        if lula_trajectory is None:
            raise RuntimeError('Cached plan no longer passes the Lula spline check; run with --replan')
        trajectory = LulaJointTrajectory(base, lula_trajectory, times)
        report['cache'] = str(cache.relative_to(ISAACSIM_DIR))
        log('DECON_PLAN cached', cache.name, f'{time.perf_counter() - started:.1f}s')
    else:
        arcs = planner.probe_ring_arcs(spec, q_home)
        passes = drum_wash_passes(spec, arcs)
        trajectory = planner.plan(passes, q_home, spec, velocity_fraction=robot['velocity_fraction'])
        report = trajectory.report
        def arc_report(arc):
            if arc is None:
                return None
            if isinstance(arc, dict):       # split_front: one arc per side
                return {('left' if side > 0 else 'right'): None if a is None else [round(a[0], 1), round(a[1], 1)]
                        for side, a in arc.items()}
            return [round(arc[0], 1), round(arc[1], 1)]
        report['ring_arcs_deg'] = {f'{h:.3f}': arc_report(a) for h, a in arcs.items()}
        report['planning_seconds'] = round(time.perf_counter() - started, 2)
        if report.get('spline') != 'lula cubic':
            log('DECON_PLAN failed', json.dumps({k: report[k] for k in (
                'points', 'failure_count', 'failure_kinds', 'transits', 'min_clearance_m', 'max_joint_step_deg')}))
            raise RuntimeError(f"Lula could not interpolate the plan: {report.get('spline')}")
        cache.parent.mkdir(parents=True, exist_ok=True)
        np.savez(cache, q=trajectory.q, times=trajectory.times, spray=trajectory.spray,
                 labels=np.array(trajectory.labels), report=json.dumps(report))
        log('DECON_PLAN planned', json.dumps({k: report[k] for k in (
            'points', 'failure_count', 'failure_kinds', 'min_clearance_m', 'duration_s', 'spray_seconds',
            'planning_seconds')}))
    return trajectory, dict(chain=chain, arm=arm, spec=spec, capsules=capsules, cylinders=cylinders,
                            planner=planner, joint_names=joint_names)


class JointCommander:
    """Joint position + velocity targets for J1..J6: the articulation (tensor
    API) when available, otherwise the USD DriveAPI attributes (degrees)."""

    def __init__(self, stage, world, articulation_path, joint_paths):
        import numpy as np
        self.np = np
        self.mode = None
        self.names = [p.rstrip('/').split('/')[-1] for p in joint_paths]
        try:
            from isaacsim.core.prims import SingleArticulation
            from isaacsim.core.utils.types import ArticulationAction
            self.ArticulationAction = ArticulationAction
            self.robot = SingleArticulation(prim_path=articulation_path, name='decon_robot')
            self.robot.initialize()
            self.indices = np.array([self.robot.get_dof_index(name) for name in self.names])
            self.mode = 'articulation'
        except Exception as error:   # noqa: BLE001 - fall back to USD drives, reported
            from pxr import UsdPhysics
            self.error = repr(error)
            self.drives = [UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(p), 'angular') for p in joint_paths]
            self.joints = [UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(p)) for p in joint_paths]
            self.mode = 'usd_drive'

    def command(self, q, qd):
        np = self.np
        if self.mode == 'articulation':
            self.robot.apply_action(self.ArticulationAction(joint_positions=np.asarray(q, dtype=np.float32),
                                                            joint_velocities=np.asarray(qd, dtype=np.float32),
                                                            joint_indices=self.indices))
            return
        for drive, angle, speed in zip(self.drives, np.degrees(q), np.degrees(qd)):
            drive.GetTargetPositionAttr().Set(float(angle))
            drive.GetTargetVelocityAttr().Set(float(speed))

    def place(self, q):
        """Teleport the joints to q at rest (articulation mode only)."""
        if self.mode != 'articulation':
            raise RuntimeError('--start needs the articulation commander')
        q = self.np.asarray(q, dtype=self.np.float32)
        self.robot.set_joint_positions(q, joint_indices=self.indices)
        self.robot.set_joint_velocities(self.np.zeros_like(q), joint_indices=self.indices)
        self.command(q, self.np.zeros_like(q))

    def measured(self):
        if self.mode == 'articulation':
            return self.np.asarray(self.robot.get_joint_positions(joint_indices=self.indices), dtype=float)
        return None


# ------------------------------------------------------------------ validation

def coverage_checks(manager, name, spray_cfg, cfg):
    """Numerical checks of the coverage geometry on the real drum mesh."""
    import numpy as np
    from drum_decon.spray_coverage import NumpyBackend, SprayState, cone_candidates, segment_hits_triangles, to_local
    obj = manager.objects[name]
    params = manager.params
    world = obj.world_from_local()
    rotation, origin = world[:3, :3], world[:3, 3]
    drum = cfg['drum']
    radius, height = drum['body_radius'], drum['height']
    checks = {}

    def spray_from_local(position, direction):
        return SprayState(rotation @ position + origin, rotation @ direction, spray_cfg['spray_angle'],
                          spray_cfg['spray_velocity'], True, spray_cfg['nozzle_radius'])

    poses = {
        'side_normal': (np.array([0., radius + .35, height * .5]), np.array([0., -1., 0.])),
        'side_tilted': (np.array([.25, radius + .30, height * .7]), np.array([-.5, -1., -.25])),
        'top_down': (np.array([.05, 0., height + .35]), np.array([0., 0., -1.])),
        'top_oblique': (np.array([.45, 0., height + .30]), np.array([-1., 0., -.8])),
        'rim_grazing': (np.array([0., radius + .5, height + .12]), np.array([0., -1., -.12])),
    }
    # 1) Warp (GPU BVH) vs brute-force NumPy on a texel subsample.
    stride = 23
    sub = np.arange(0, len(obj.positions), stride)
    triangles = obj.mesh.points[obj.mesh.triangles]
    agreement = {}
    for key, (position, direction) in poses.items():
        spray = spray_from_local(position, direction / np.linalg.norm(direction))
        local = to_local(spray, world, compensate_gravity=params.gravity_compensation)
        warp_hits = obj.backend.query(local, params)
        warp_set = set(np.intersect1d(warp_hits.index, sub).tolist())
        candidates = cone_candidates(obj.positions[sub], obj.normals[sub], local, params.d_max, params.cos_max_incidence)
        blocked = segment_hits_triangles(local.origin, obj.positions[sub][candidates.index], triangles,
                                         params.visibility_tolerance, chunk=48)
        numpy_set = set(sub[candidates.index[~blocked]].tolist())
        union = warp_set | numpy_set
        agreement[key] = dict(warp=len(warp_set), numpy=len(numpy_set), occluded=int(blocked.sum()),
                              iou=round(len(warp_set & numpy_set) / len(union), 4) if union else 1.)
    checks['warp_vs_numpy'] = agreement
    checks['warp_vs_numpy_ok'] = all(v['iou'] >= .98 for v in agreement.values())
    # 2) Footprint radius on the side at d_ref: r_nozzle + s tan(half angle).
    position, direction = poses['side_normal']
    spray = spray_from_local(position, direction)
    local = to_local(spray, world, compensate_gravity=False)
    hits = obj.backend.query(local, params)
    v = obj.positions[hits.index] - local.origin
    s = v @ local.axis
    rho = np.linalg.norm(v - s[:, None] * local.axis, axis=1)
    expected = local.radius + s * local.tan_half
    texel = max(a.stats['mean_texel_size_mm'] for a in obj.atlases.values()) / 1000.
    checks['footprint'] = dict(hits=int(len(hits.index)), max_radius_m=round(float(rho.max()), 4),
                               expected_at_max_m=round(float(expected[np.argmax(rho)]), 4),
                               max_radial_fraction=round(float((rho / expected).max()), 4),
                               texel_m=round(texel, 5))
    checks['footprint_ok'] = bool(len(hits.index) and (rho / expected).max() < 1. and
                                  rho.max() > expected[np.argmax(rho)] - 3 * texel)
    # 3) Occlusion: a plate between the nozzle and the drum shadows the texels behind it.
    import warp as wp
    # 4 x 4 cm plate 0.2 m in front of the nozzle; the cone is ~7.6 cm wide there,
    # so part of the footprint is shadowed and part is not.
    half = .02
    plate = np.array([[-half, radius + .15, height * .5 - half], [half, radius + .15, height * .5 - half],
                      [half, radius + .15, height * .5 + half], [-half, radius + .15, height * .5 + half]], np.float32)
    plate_mesh = wp.Mesh(points=wp.array(plate, dtype=wp.vec3, device=manager.device),
                         indices=wp.array(np.array([0, 1, 2, 0, 2, 3], np.int32), dtype=int, device=manager.device))
    obj.backend.set_occluders([(plate_mesh, np.eye(4))])
    shadowed = obj.backend.query(local, params)
    obj.backend.set_occluders([])
    p = obj.positions[hits.index]
    ray = p - local.origin
    t = (radius + .15 - local.origin[1]) / ray[:, 1]
    cross = local.origin + ray * t[:, None]
    edge = np.maximum(np.abs(cross[:, 0]), np.abs(cross[:, 2] - height * .5))
    behind = edge < half - .002           # clearly inside the plate's shadow
    beside = edge > half + .002           # clearly outside it (rays along the plate edge are not judged)
    kept = set(shadowed.index.tolist())
    still = [i for i in hits.index[behind] if i in kept]
    lost = [i for i in hits.index[beside] if i not in kept]
    checks['occlusion'] = dict(hits_without_plate=int(len(hits.index)), hits_with_plate=int(len(shadowed.index)),
                               texels_behind_plate=int(behind.sum()), behind_still_hit=len(still),
                               beside_plate=int(beside.sum()), beside_lost=len(lost))
    checks['occlusion_ok'] = bool(behind.any() and beside.any()) and not still and not lost
    # 4) Duplicate rays cannot add: each texel appears at most once per update.
    checks['unique_texels_ok'] = bool(len(np.unique(hits.index)) == len(hits.index))
    return checks


def water_regions(controller, manager, name, drum_cfg, slow=.3):
    """Where the PhysX water is now: particle counts over the lid, beside the
    wall and elsewhere, and how many of the lid particles are (nearly) at rest."""
    import numpy as np
    positions, velocities = controller._read()
    if not len(positions):
        return dict(lid=0, lid_resting=0, wall=0, elsewhere=0)
    world = manager.objects[name].world_from_local()
    rotation, origin = world[:3, :3], world[:3, 3]
    p = (np.asarray(positions, float) - origin) @ rotation
    speed = np.linalg.norm(np.asarray(velocities, float), axis=1)
    radius, height = drum_cfg['body_radius'], drum_cfg['height']
    r = np.hypot(p[:, 0], p[:, 1])
    lid = (r < radius + .03) & (p[:, 2] > height - .05) & (p[:, 2] < height + .08)
    wall = ~lid & (r < radius + .06) & (p[:, 2] > 0) & (p[:, 2] <= height)
    out = dict(lid=int(lid.sum()), lid_resting=int((lid & (speed < slow)).sum()), wall=int(wall.sum()),
               elsewhere=int((~lid & ~wall).sum()))
    if lid.any():
        out['lid_height_mm'] = [round(float(x) * 1000, 1) for x in np.percentile(p[lid, 2] - height, (5, 50, 95))]
        out['lid_speed'] = [round(float(x), 2) for x in np.percentile(speed[lid], (50, 95))]
        out['lid_radius'] = [round(float(x), 3) for x in np.percentile(r[lid], (5, 50, 95))]
    return out


def impact_agreement(controller, manager, name, drum_cfg, band=.03, incoming_speed=2., angle_bin_deg=3.,
                     length_bin=.02):
    """PhysX water vs the raycast footprint, now: particles about to hit the
    drum (within `band` of the side or lid, moving into it faster than
    incoming_speed) and the texels of the last coverage update, binned on the
    surface (side: angle x height, lid: x x y). Returns None if either is empty."""
    import numpy as np
    obj = manager.objects[name]
    if obj.hits is None or not len(obj.hits.index):
        return None
    positions, velocities = controller._read()
    if not len(positions):
        return None
    world = obj.world_from_local()
    rotation, origin = world[:3, :3], world[:3, 3]
    p = (np.asarray(positions, float) - origin) @ rotation
    v = np.asarray(velocities, float) @ rotation
    radius, height = drum_cfg['body_radius'], drum_cfg['height']
    r = np.hypot(p[:, 0], p[:, 1])
    radial = (p[:, 0] * v[:, 0] + p[:, 1] * v[:, 1]) / np.maximum(r, 1e-9)
    side = (np.abs(r - radius) < band) & (p[:, 2] > 0) & (p[:, 2] < height) & (radial < -incoming_speed)
    top = (np.abs(p[:, 2] - height) < band) & (r < radius) & (v[:, 2] < -incoming_speed)

    def bins(points, on_side):
        if on_side:
            angle = np.degrees(np.arctan2(points[:, 1], points[:, 0]))
            return set(zip(np.floor(angle / angle_bin_deg).astype(int), np.floor(points[:, 2] / length_bin).astype(int)))
        return set(zip(np.floor(points[:, 0] / length_bin).astype(int), np.floor(points[:, 1] / length_bin).astype(int)))

    texels = obj.positions[obj.hits.index]
    texel_side = np.abs(np.hypot(texels[:, 0], texels[:, 1]) - radius) < .02
    texel_top = texels[:, 2] > height - .02
    predicted = {('side',) + b for b in bins(texels[texel_side], True)} | {('top',) + b for b in bins(texels[texel_top], False)}
    observed = {('side',) + b for b in bins(p[side], True)} | {('top',) + b for b in bins(p[top], False)}
    if not predicted or not observed:
        return None
    inside = 0
    for key, points, on_side in (('side', p[side], True), ('top', p[top], False)):
        if len(points):
            if on_side:
                a = np.floor(np.degrees(np.arctan2(points[:, 1], points[:, 0])) / angle_bin_deg).astype(int)
                b = np.floor(points[:, 2] / length_bin).astype(int)
            else:
                a = np.floor(points[:, 0] / length_bin).astype(int)
                b = np.floor(points[:, 1] / length_bin).astype(int)
            inside += sum((key, int(x), int(y)) in predicted for x, y in zip(a, b))
    count = int(side.sum() + top.sum())
    return dict(particles=count, iou=len(predicted & observed) / len(predicted | observed),
                particles_in_footprint=inside / count if count else None,
                observed_bins=len(observed), predicted_bins=len(predicted))


# ------------------------------------------------------------------ main

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, required=True, help='Cell config, e.g. doosan_h2515/drum_wash/config/*.yaml')
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--validate', action='store_true', help='Coverage checks, then a full wash cycle with assertions')
    parser.add_argument('--seconds', type=float, default=0., help='Simulated seconds (default: one wash cycle + 3 s)')
    parser.add_argument('--loop', action='store_true', help='GUI: repeat the wash cycle (contamination is not reset)')
    parser.add_argument('--replan', action='store_true', help='Ignore the cached trajectory')
    parser.add_argument('--mode', choices=('blend', 'classes'), help='Override render.mode')
    parser.add_argument('--preview', action='store_true', help='Save camera images before and after washing')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--tag', default='', help='Prefix for the image, map and texture file names')
    parser.add_argument('--ui', action='store_true', help='Build the control window in headless mode too (smoke test)')
    parser.add_argument('--profile', action='store_true', help='Split the step time (command/physics/nozzle) in the report')
    parser.add_argument('--start', type=float, default=0., help='Start the trajectory at this time (robot placed there)')
    # A/B diagnostics, session layer / runtime only
    parser.add_argument('--water-material', action='append', default=[], metavar='KEY=VALUE',
                        help='Diagnostic: session override of a physxPBDMaterial attribute of the water, e.g. friction=0')
    parser.add_argument('--drum-static', action=argparse.BooleanOptionalAction,
                        help='Override drum.static: the drum as a static collider (same collision shape)')
    parser.add_argument('--freeze-robot', action='store_true', help='Diagnostic: send no joint commands')
    parser.add_argument('--nozzle-override', action='append', default=[], metavar='KEY=VALUE',
                        help=f'Override a runtime nozzle setting {RUNTIME_NOZZLE_KEYS} (repeatable)')
    parser.add_argument('--no-water', action='store_true',
                        help='Diagnostic: no PBD particles (the spray flag and the decontamination model still run)')
    args, kit_args = parser.parse_known_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds must be finite and nonnegative')
    sys.argv = [sys.argv[0]] + kit_args
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless, 'width': 1280, 'height': 900,
                         'extra_args': ['--/app/audio/enabled=false']})
    settings_backup = {}
    try:
        import carb
        import numpy as np
        import yaml
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension('isaacsim.robot_motion.lula')
        app.update()
        from drum_decon.contamination_manager import ContaminationManager
        from drum_decon.contamination_model import Classifier, DeconParams
        from drum_decon.contamination_emission import EmissionParams, SurfaceEmitter
        from drum_decon.contamination_render import ContaminationRenderer
        from runtime.radiation_sensor import DetectorConfig, GeigerCounter
        from runtime.radiation_sources import SurveyMeterPrim, prim_position
        from drum_decon.nozzle_controller import NozzleController
        from drum_decon.nozzle_scene import build
        from drum_decon.spray_coverage import spray_state_from_controller

        cfg = yaml.safe_load(args.config.read_text())
        if args.mode:
            cfg['render']['mode'] = args.mode
        nozzle_cfg = yaml.safe_load((ISAACSIM_DIR / cfg['nozzle_config']).read_text())
        overrides = dict(cfg.get('nozzle_overrides') or {})
        for item in args.nozzle_override:
            key, _, value = item.partition('=')
            overrides[key] = float(value)
        unknown = set(overrides) - set(RUNTIME_NOZZLE_KEYS)
        if unknown:
            raise ValueError(f'nozzle_overrides only takes runtime keys {RUNTIME_NOZZLE_KEYS}, got {sorted(unknown)}')
        cell, nozzle_mount = robot_cell(cfg)
        nozzle_cfg.update(nozzle_mount)
        scene, metadata = build(ISAACSIM_DIR, nozzle_cfg, cell)
        nozzle_cfg.update(overrides)
        settings = carb.settings.get_settings()
        writeback_paths = ('/physics/updateToUsd', '/physics/updateParticlesToUsd', '/physics/updateVelocitiesToUsd')
        for path in writeback_paths:
            settings_backup[path] = settings.get(path)
            settings.set_bool(path, True)
        context = omni.usd.get_context()
        context.open_stage(str(scene))
        while context.get_stage_loading_status()[2] > 0:
            app.update()
        stage = context.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        setup_scene(stage, cfg)
        drum_static = cfg['drum'].get('static', False) if args.drum_static is None else args.drum_static
        if drum_static:
            from pxr import UsdPhysics
            UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath(cfg['drum']['prim'])).CreateRigidBodyEnabledAttr(False)
        water_material = {}
        for item in args.water_material:
            key, _, value = item.partition('=')
            attr = stage.GetPrimAtPath('/World/ParticleSystem/WaterMaterial').GetAttribute(f'physxPBDMaterial:{key}')
            if not attr:
                raise ValueError(f'the water material has no physxPBDMaterial:{key}')
            water_material[key] = [attr.Get(), float(value)]
            attr.Set(float(value))
        for _ in range(3):
            app.update()

        trajectory, kinematics = plan_wash(stage, cfg, replan=args.replan, log=lambda *a: print(*a, flush=True))
        plan_report = trajectory.report

        world = World(physics_dt=1 / nozzle_cfg['physics_hz'], rendering_dt=1 / nozzle_cfg['render_hz'],
                      stage_units_in_meters=1., physics_prim_path='/World/PhysicsScene', backend='numpy', device='cpu')
        physics = world.get_physics_context()
        physics.enable_fabric(False)
        physics.enable_gpu_dynamics(True)
        physics.set_broadphase_type('GPU')
        world.reset()
        world.stop()
        stage.SetEditTarget(stage.GetSessionLayer())
        controller = NozzleController(stage, metadata['emitter_path'], nozzle_cfg, metadata['drain_bounds'])
        world.play()
        for path in writeback_paths:
            settings.set_bool(path, True)
        world.step(render=False)
        commander = JointCommander(stage, world, cfg['robot']['articulation'], cfg['robot']['joints'])
        print('DECON_COMMANDER', commander.mode, getattr(commander, 'error', ''), flush=True)
        controller.profile_enabled = args.profile
        first = trajectory.sample(args.start)[0]
        if args.start > 0 or (commander.mode == 'articulation' and np.abs(first).max() > 1e-6):
            commander.place(first)      # a home pose other than all zeros: start there, not at the USD rest pose
            world.step(render=False)

        decon = cfg['contamination']
        classifier = Classifier.from_config(decon.get('classes'))
        manager = ContaminationManager(DeconParams.from_config(decon.get('params')), classifier,
                                       backend=decon.get('backend', 'auto'), stage=stage,
                                       spray_source=lambda: spray_state_from_controller(controller))
        drum_cfg = cfg['drum']
        resolution = {k: tuple(v) for k, v in decon['resolution'].items()}
        wrap = {k: tuple(v) for k, v in (decon.get('wrap') or {}).items()}
        started = time.perf_counter()
        name = manager.register_object(drum_cfg['prim'], drum_cfg['mesh'], decon['subsets'], resolution, wrap,
                                       name='drum')
        manager.initialize_contamination(decon['initial'])
        backend_name = type(manager.objects[name].backend).__name__
        print('DECON_MAPS', backend_name, f'{time.perf_counter() - started:.1f}s',
              json.dumps({s: a.stats for s, a in manager.objects[name].atlases.items()}), flush=True)
        render_cfg = cfg['render']
        renderer = ContaminationRenderer(
            stage, name, {s: f"{drum_cfg['mesh']}/{s}" for s in decon['subsets']},
            display={k: tuple(v) for k, v in render_cfg['display'].items()}, wrap=wrap,
            dirty=render_cfg.get('dirty'), mode=render_cfg.get('mode', 'blend'))
        manager.add_renderer(name, renderer)
        manager.update_material(force=True)

        # The contamination maps are the radiation source; a fixed monitor measures them.
        radiation_cfg = cfg['radiation']
        emitter = SurfaceEmitter(manager.objects[name], EmissionParams.from_config(radiation_cfg.get('emission')))
        detector_cfg = dict(radiation_cfg['detector'])
        meter = SurveyMeterPrim(stage, detector_cfg.pop('prim'), detector_cfg.pop('position'))
        detector = GeigerCounter(DetectorConfig.from_mapping(detector_cfg), seed=radiation_cfg.get('seed'))
        arm = stage.GetPrimAtPath(cfg['robot']['articulation']).GetParent()
        from pxr import UsdPhysics as _UsdPhysics
        link_paths = [str(p.GetPath()) for p in arm.GetChildren() if p.HasAPI(_UsdPhysics.RigidBodyAPI)]
        link_paths.append(cfg['robot']['tool'])
        radiation = dict(contamination_usv_h=0., min_link_distance_m=math.inf, readings=[])
        print('DECON_RADIATION', json.dumps(dict(sources=len(emitter.weight), monitor=meter.path,
                                                 usv_h_per_m2=round(emitter.params.usv_h_per_m2, 3),
                                                 alarm_usv_h=detector.config.alarm_usv_h)), flush=True)

        checks = {}
        if args.validate:
            checks['coverage'] = coverage_checks(manager, name, nozzle_cfg, cfg)
            print('DECON_COVERAGE_CHECKS', json.dumps(checks['coverage']), flush=True)

        render_camera = cfg['camera']['path']
        annotator = product = None
        if not args.headless:
            from omni.kit.viewport.utility import get_active_viewport
            viewport = get_active_viewport()
            if viewport is not None:
                viewport.set_active_camera(render_camera)
        artifacts = ARTIFACTS
        artifacts.mkdir(parents=True, exist_ok=True)

        def capture(file_name, frames=8):
            nonlocal annotator, product
            import omni.replicator.core as rep
            from PIL import Image
            if product is None:
                product = rep.create.render_product(render_camera, (1280, 900))
                annotator = rep.AnnotatorRegistry.get_annotator('rgb')
                annotator.attach([product])
            for _ in range(frames):
                world.render()
            pixels = annotator.get_data()
            if pixels is None or not pixels.size:
                raise RuntimeError('Preview missing pixels')
            Image.fromarray(pixels[:, :, :3].astype(np.uint8)).save(artifacts / file_name)
            return str((artifacts / file_name).relative_to(ISAACSIM_DIR))

        images = {}
        prefix = f'{args.tag}_' if args.tag else ''
        if args.preview:
            images['before'] = capture(f'{prefix}before.png', 30)

        ui_state = {}
        state = dict(running=True, t=float(args.start))
        if not args.headless or args.ui:
            import omni.ui as ui
            window = ui.Window('Drum decontamination', width=430, height=350)

            def reset_all():
                manager.reset()
                detector.reset()
                state['t'] = 0.
                manager.update_material(force=True)

            def toggle_mode():
                renderer.set_mode('classes' if renderer.mode == 'blend' else 'blend')
                manager.update_material(force=True)

            with window.frame:
                with ui.VStack(spacing=6):
                    ui.Label('200 L drum | side + lid | Lula wash trajectory')
                    with ui.HStack():
                        ui.Button('Pause / Resume', clicked_fn=lambda: state.update(running=not state['running']))
                        ui.Button('Reset contamination', clicked_fn=reset_all)
                        ui.Button('Blend / Classes', clicked_fn=toggle_mode)
                    ui_state['phase'] = ui.Label('')
                    ui_state['rate'] = ui.Label('')
                    ui_state['classes'] = ui.Label('', word_wrap=True)
                    ui_state['radiation'] = ui.Label('Radiation monitor: waiting for the first reading', word_wrap=True)
                    ui_state['perf'] = ui.Label('')

        dt = 1 / nozzle_cfg['physics_hz']
        postprocess = bool(nozzle_cfg.get('smoothing') or nozzle_cfg.get('isosurface'))
        render_every = max(1, round(nozzle_cfg['physics_hz'] / nozzle_cfg['render_hz']))
        coverage_every = max(1, round(nozzle_cfg['physics_hz'] / decon['coverage_hz']))
        texture_every = max(1, round(nozzle_cfg['physics_hz'] / render_cfg['texture_hz']))
        radiation_every = max(1, round(nozzle_cfg['physics_hz'] / radiation_cfg['update_hz']))
        total_seconds = args.seconds or (trajectory.duration + 3.)
        drum_start = drum_world_position(stage, drum_cfg['prim'])
        timings = {key: [0., 0] for key in ('command', 'physics', 'nozzle', 'render', 'coverage', 'decon', 'texture',
                                            'radiation')}
        tracking = dict(max_joint_error_deg=np.zeros(len(cfg['robot']['joints'])), max_emitter_error_m=0.,
                        samples=0)
        chain = kinematics['chain']
        tick, since_coverage = 0, 0
        last_label, samples, impacts = None, [], []
        started = last_print = time.perf_counter()

        def lap(key, stamp):
            now = time.perf_counter()
            timings[key][0] += now - stamp
            timings[key][1] += 1
            return now

        def timed(key, fn, *a):
            stamp = time.perf_counter()
            result = fn(*a)
            timings[key][0] += time.perf_counter() - stamp
            timings[key][1] += 1
            return result

        def measure_radiation(interval):
            emitter.refresh()
            probe = meter.position()
            radiation['contamination_usv_h'] = float(emitter.dose_rate([probe])[0])
            radiation['min_link_distance_m'] = min(radiation['min_link_distance_m'], min(
                float(np.linalg.norm(prim_position(stage, path) - probe)) for path in link_paths))
            reading = detector.step(interval, radiation['contamination_usv_h'])
            if reading:
                meter.show(reading)
                radiation['readings'].append(dict(
                    sim_seconds=round(tick * dt, 2), dose_rate_usv_h=round(reading.dose_rate_usv_h, 2),
                    cps=round(reading.cps, 2), counts=reading.counts, alarm=reading.alarm,
                    true_dose_rate_usv_h=round(reading.true_dose_rate_usv_h, 4)))

        while app.is_running():
            if (args.headless or args.seconds > 0) and tick * dt >= total_seconds:
                break
            if not world.is_playing() or not state['running']:
                app.update()
                continue
            if state['t'] > trajectory.duration and args.loop and not args.headless:
                state['t'] = 0.
            stamp = time.perf_counter()
            q, qd, spray_on, label = trajectory.sample(state['t'])
            if state['t'] > trajectory.duration:
                qd = np.zeros_like(qd)
                spray_on = False
            if not args.freeze_robot:
                commander.command(q, qd)
            if spray_on != controller.spray_enabled:
                (controller.start_spray if spray_on else controller.stop_spray)()
            render = (not args.headless) and tick % render_every == 0
            stamp = lap('command', stamp)
            world.step(render=False)
            stamp = lap('physics', stamp)
            if postprocess:   # particle smoothing/isosurface author in Kit updates (as nozzle_spray.advance)
                world.render()
                stamp = lap('render', stamp)
            if not args.no_water:
                controller.update(dt)
                stamp = lap('nozzle', stamp)
            if render and not postprocess:
                world.render()
                lap('render', stamp)
            tick += 1
            since_coverage += 1
            state['t'] += dt
            if since_coverage >= coverage_every:
                timed('coverage', manager.update_spray_coverage)
                timed('decon', manager.apply_decontamination, since_coverage * dt)
                since_coverage = 0
                measured = commander.measured()
                if measured is not None and state['t'] <= trajectory.duration:
                    error = np.degrees(np.abs(measured - q))
                    tracking['max_joint_error_deg'] = np.maximum(tracking['max_joint_error_deg'], error)
                    position, _ = controller.get_emitter_pose()
                    planned, _ = chain.tool_pose(q)
                    tracking['max_emitter_error_m'] = max(tracking['max_emitter_error_m'],
                                                          float(np.linalg.norm(np.asarray(position) - planned)))
                    tracking['samples'] += 1
            if tick % texture_every == 0:
                timed('texture', manager.update_material)
            if tick % radiation_every == 0:
                timed('radiation', measure_radiation, radiation_every * dt)
            if args.validate and spray_on and tick % nozzle_cfg['physics_hz'] == 0:
                impact = impact_agreement(controller, manager, name, drum_cfg)
                if impact is not None:
                    impacts.append(dict(impact, sim_seconds=round(tick * dt, 2), phase=label))
            if label != last_label:
                print('DECON_PHASE', f'{state["t"]:.2f}s', label, flush=True)
                last_label = label
            now = time.perf_counter()
            if now - last_print >= (2. if args.headless else .5):
                rate = manager.get_decontamination_rate(name)
                classes = manager.get_contamination_class(name)
                sample = dict(sim_seconds=round(tick * dt, 2), wall_seconds=round(now - started, 1),
                              phase=label, rate_pct=None if rate is None else round(rate, 2),
                              hits=manager.stats['hits_last'], particles=controller.active_count)
                shown = detector.reading
                if shown is not None:
                    sample.update(dose_rate_usv_h=round(shown.dose_rate_usv_h, 2), alarm=shown.alarm)
                if args.profile and not args.no_water:
                    sample['water'] = water_regions(controller, manager, name, drum_cfg)
                samples.append(sample)
                if args.headless:
                    print('DECON_PROGRESS', json.dumps(sample), flush=True)
                if ui_state:
                    ui_state['phase'].text = (f't {state["t"]:.1f} / {trajectory.duration:.0f} s | {label} | spray '
                                              f'{"ON" if controller.spray_enabled else "OFF"}')
                    ui_state['rate'].text = f'Decontamination rate {rate:.1f} %' if rate is not None else 'No contamination'
                    ui_state['classes'].text = ' | '.join(f'{k} {v:.3f} m2' for k, v in classes.items())
                    if shown is not None:
                        ui_state['radiation'].text = (
                            f'Radiation monitor: {shown.dose_rate_usv_h:.2f} uSv/h | {shown.cps:.1f} cps | '
                            f'{"ALARM: contaminated" if shown.alarm else "normal"} '
                            f'(alarm at {detector.config.alarm_usv_h:g} uSv/h)')
                    ui_state['perf'].text = f'simulation {tick * dt / (now - started):.2f}x real time | hits {manager.stats["hits_last"]}'
                last_print = now
        elapsed = time.perf_counter() - started
        if ui_state and args.headless:          # --ui smoke test: exercise the buttons once
            toggle_mode()
            toggle_mode()
            ui_state['smoke'] = manager.get_decontamination_rate(name)
        manager.update_material(force=True)
        drum_end = drum_world_position(stage, drum_cfg['prim'])
        displacement = float(np.linalg.norm(drum_end - drum_start))
        if args.preview:
            images['after'] = capture(f'{prefix}after.png', 30)
            renderer.set_mode('classes')
            manager.update_material(force=True)
            images['after_classes'] = capture(f'{prefix}after_classes.png', 20)
            renderer.set_mode(render_cfg.get('mode', 'blend'))
            manager.update_material(force=True)
        images['textures'] = [str(Path(p).relative_to(ISAACSIM_DIR)) for p in renderer.save(artifacts, f'{prefix}texture')]
        maps = {}
        from PIL import Image
        for subset in decon['subsets']:
            for when, initial in (('initial', True), ('final', False)):
                image = manager.get_contamination_map(name, subset, initial=initial, outside=0.)
                path = artifacts / f'{prefix}map_{subset}_{when}.png'
                Image.fromarray((np.clip(image, 0, 1) * 255).astype(np.uint8)).save(path)
                maps[f'{subset}_{when}'] = str(path.relative_to(ISAACSIM_DIR))
        np.savez_compressed(artifacts / f'{prefix}maps.npz', **{
            f'{subset}_{when}': manager.get_contamination_map(name, subset, initial=initial).astype(np.float32)
            for subset in decon['subsets'] for when, initial in (('initial', True), ('final', False))})
        metrics = manager.metrics()
        tracking['max_joint_error_deg'] = np.round(tracking['max_joint_error_deg'], 3).tolist()
        tracking['max_emitter_error_m'] = round(tracking['max_emitter_error_m'], 4)
        timing = {k: dict(total_s=round(v[0], 3), calls=v[1], mean_ms=round(1000 * v[0] / max(v[1], 1), 3))
                  for k, v in timings.items()}
        if args.validate:
            rate = metrics[name]['decontamination_rate_pct']
            checks['run'] = dict(
                drum_displacement_m=round(displacement, 5), drum_displacement_ok=displacement < .005,
                plan_failures=plan_report['failure_count'], plan_ok=plan_report['failure_count'] == 0,
                decontamination_rate_pct=rate, rate_ok=rate is not None and rate >= 90.,
                contaminated_area_sprayed=[metrics[name]['subsets'][s]['sprayed_contaminated_fraction']
                                           for s in decon['subsets']],
                tracking_ok=tracking['samples'] == 0 or tracking['max_emitter_error_m'] < .05,
                water_vs_raycast=dict(samples=len(impacts),
                                      mean_iou=round(float(np.mean([i['iou'] for i in impacts])), 3) if impacts else None,
                                      mean_particles_in_footprint=round(float(np.mean(
                                          [i['particles_in_footprint'] for i in impacts])), 3) if impacts else None))
            alarm_level = detector.config.alarm_usv_h
            early = [r for r in radiation['readings'] if r['sim_seconds'] <= 15.]
            last = radiation['readings'][-1] if radiation['readings'] else None
            checks['run'].update(
                radiation_alarm_while_contaminated_ok=any(r['alarm'] for r in early),
                radiation_clear_after_wash_ok=bool(last and not last['alarm'] and
                                                   last['true_dose_rate_usv_h'] < alarm_level))
            checks['ok'] = bool(checks['coverage']['warp_vs_numpy_ok'] and checks['coverage']['footprint_ok'] and
                                checks['coverage']['occlusion_ok'] and checks['coverage']['unique_texels_ok'] and
                                all(v for k, v in checks['run'].items() if k.endswith('_ok')))
        report = dict(config=str(args.config), checks=checks, metrics=metrics, plan=plan_report,
                      trajectory_duration_s=round(trajectory.duration, 2), simulated_seconds=round(tick * dt, 2),
                      wall_seconds=round(elapsed, 1), realtime_ratio=round(tick * dt / max(elapsed, 1e-9), 3),
                      drum_displacement_m=round(displacement, 5), tracking=tracking, commander=commander.mode,
                      coverage_backend=backend_name, timings=timing, manager_stats=manager.stats,
                      renderer_uploads=renderer.uploads, images=images, maps=maps, samples=samples,
                      water_impacts=impacts, start_s=args.start,
                      radiation=dict(emission=dict(radiation_cfg.get('emission') or {},
                                                   usv_h_per_m2=round(emitter.params.usv_h_per_m2, 4),
                                                   sources=len(emitter.weight)),
                                     monitor=dict(prim=meter.path, position=meter.position().round(4).tolist(),
                                                  alarm_usv_h=detector.config.alarm_usv_h,
                                                  background_usv_h=detector.config.background_usv_h,
                                                  min_link_distance_m=round(radiation['min_link_distance_m'], 3)),
                                     contamination_usv_h_at_end=round(radiation['contamination_usv_h'], 4),
                                     alarm_readings=sum(r['alarm'] for r in radiation['readings']),
                                     last_alarm_s=max((r['sim_seconds'] for r in radiation['readings'] if r['alarm']),
                                                      default=None),
                                     readings=radiation['readings']),
                      diagnostics=dict(drum_static=drum_static, no_water=args.no_water,
                                       freeze_robot=args.freeze_robot, nozzle_overrides=overrides,
                                       water_material=water_material),
                      nozzle_profile_ms={k: round(1000 * v[0] / max(v[1], 1), 3) if isinstance(v, (list, tuple)) else v
                                         for k, v in controller.timings.items()} if args.profile else None,
                      nozzle_stats=dict(controller.stats))
        output = args.report or artifacts / ('validation.json' if args.validate else 'last_run.json')
        output.write_text(json.dumps(report, indent=2, default=float) + '\n')
        print('DECON_RESULT', json.dumps(dict(rate_pct=metrics[name]['decontamination_rate_pct'],
                                              classes=manager.get_contamination_class(name),
                                              displacement_m=round(displacement, 5), checks_ok=checks.get('ok'),
                                              dose_rate_usv_h=detector.reading.dose_rate_usv_h if detector.reading else None,
                                              alarm=detector.reading.alarm if detector.reading else None,
                                              report=str(output))), flush=True)
        if args.validate and not checks['ok']:
            raise AssertionError('drum_decon validation failed: ' + json.dumps(checks, default=float))
    except BaseException:
        import traceback
        traceback.print_exc()
        import omni.kit.app
        omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        if 'product' in locals() and product is not None:
            product.destroy()
        if 'world' in locals():
            world.stop()
        if settings_backup:
            import carb
            for path, value in settings_backup.items():
                if value is not None:
                    carb.settings.get_settings().set(path, value)
                else:
                    carb.settings.get_settings().destroy_item(path)
        app.close()


if __name__ == '__main__':
    main()
