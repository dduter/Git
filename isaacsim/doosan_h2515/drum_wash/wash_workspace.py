#!/usr/bin/env python3
"""Where should a fixed arm stand to wash a drum that is not turned?

PYTHONPATH=~/isaacsim/exts/isaacsim.robot_motion.lula/pip_prebundle ~/isaacsim/python.sh \
    isaacsim/doosan_h2515/drum_wash/wash_workspace.py --plan

No simulator: the chain comes from the robot URDF and every candidate is judged by the planner the wash
itself uses (lula_robot.RollPlanner: Lula IK, roll search, capsule clearance). A candidate is a base
position on the line from the drum to the robot side (distance, base height = pedestal top), a nozzle
mount (angle from the flange axis, length) and the spraying rules (where oblique spraying starts, the
sideways swing in front of the robot). Its score is the washed fraction of the drum side (continuous ring arcs) and of the lid passes.
--coarse scans the grid with fewer rings and points; without it the listed candidates are planned in full.
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import numpy as np

ROBOT_DIR = Path(__file__).resolve().parents[1]                 # isaacsim/doosan_h2515
ISAACSIM_DIR = ROBOT_DIR.parent                                 # config paths are relative to this
sys.path.insert(0, str(ISAACSIM_DIR / 'scene'))                 # drum_decon.…

COARSE = dict(ring_step=.20, angular_step_deg=6., max_point_spacing=.05, top_line_spacing=.12,
              top_point_spacing=.05, transit_step=.06)


def nozzle_tool(mount_angle_deg, length, offset=0.):
    """Emitter frame in the flange link (z out of the flange): the spray axis is tool x, tilted
    mount_angle_deg from the flange axis toward flange x."""
    from drum_decon.wash_trajectory import axis_angle, transform
    rotation = axis_angle((0, 1, 0), math.radians(mount_angle_deg - 90.))
    return transform(rotation, rotation @ np.array([length + .01, 0., 0.]) + np.array([0., 0., offset]))


def arc_segments(arc):
    if arc is None:
        return []
    return [a for a in arc.values() if a is not None] if isinstance(arc, dict) else [arc]


def covered_degrees(arc):
    """Angle of the ring covered by its arc(s); two arcs may overlap in front and behind."""
    covered = np.zeros(3600, dtype=bool)
    for lo, hi in arc_segments(arc):
        index = np.arange(int(round(lo * 10)), int(round(hi * 10))) % 3600
        covered[index] = True
    return covered.sum() / 10.


def arc_report(arc):
    segments = [[round(lo, 1), round(hi, 1)] for lo, hi in arc_segments(arc)]
    return None if not segments else segments[0] if not isinstance(arc, dict) else segments


def setup(cfg, candidate, coarse=False):
    """Chain, planner and wash specification of one candidate."""
    from drum_decon.lula_robot import LulaArm, RollPlanner
    from drum_decon.wash_trajectory import (Capsule, DrumWashSpec, cell_base, cell_obstacles, chain_from_urdf,
                                         limit_joints)
    robot, drum = cfg['robot'], cfg['drum']
    center = np.asarray(drum['position'], dtype=float)
    base = cell_base(cfg, candidate)
    base_xy = base[:2, 3]
    names = [path.rstrip('/').split('/')[-1] for path in robot['joints']]
    chain = chain_from_urdf(ISAACSIM_DIR / cfg['workspace']['urdf'], names, base,
                            nozzle_tool(candidate['mount_angle_deg'], candidate['nozzle_length']), [1., 0., 0.])
    chain = limit_joints(chain, robot.get('planning_limits_deg'))
    arm = LulaArm(chain, names, ['base_link'] + [f'{n}_body' for n in names],
                  acceleration_limits=robot['acceleration_limits'])
    trajectory = {k: v for k, v in cfg['trajectory'].items() if k != 'planner'}
    trajectory.update(normal_arc_deg=candidate['normal_arc_deg'], front_arc_deg=candidate['front'][0],
                      front_approach_deg=candidate['front'][1], split_front=candidate['front'][0] > 0)
    trajectory.update(candidate.get('trajectory') or {})       # study only: other wash rules to compare
    planner_cfg = dict(cfg['trajectory']['planner'])
    if coarse:
        trajectory.update(COARSE)
        planner_cfg.update(roll_step_deg=20., max_joint_step_deg=[12, 12, 12, 30, 24, 40])
    spec = DrumWashSpec(center=tuple(center), radius=drum['body_radius'], height=drum['height'],
                        robot_xy=tuple(base_xy), **trajectory)
    capsules = [Capsule.from_config(item) for item in robot['capsules']]
    planner = RollPlanner(arm, capsules, cell_obstacles(cfg, base), robot['floor_z'], **planner_cfg)
    q_home = np.radians(robot.get('home_deg', [0.] * chain.dof))
    return planner, spec, q_home


def plan(cfg, candidate):
    """The whole wash for one candidate, as scene/drum_decon/sim_runner.py plans it."""
    from drum_decon.wash_trajectory import drum_wash_passes
    planner, spec, q_home = setup(cfg, candidate)
    arcs = planner.probe_ring_arcs(spec, q_home)
    trajectory = planner.plan(drum_wash_passes(spec, arcs), q_home, spec,
                              velocity_fraction=cfg['robot']['velocity_fraction'])
    report = trajectory.report
    report['arcs_deg'] = {f'{h:.3f}': arc_report(a) for h, a in arcs.items()}
    report.pop('roll_lanes_deg', None)
    return report


def evaluate(job):
    cfg, candidate, coarse = job
    from drum_decon.wash_trajectory import rim_pass, top_pass
    started = time.perf_counter()
    drum = cfg['drum']
    planner, spec, q_home = setup(cfg, candidate, coarse)
    arcs = planner.probe_ring_arcs(spec, q_home)
    spans = [covered_degrees(a) for a in arcs.values()]
    lid = {}
    for name, points in (('top', top_pass(spec)), ('rim', rim_pass(spec))):
        _, _, failures = planner.follow(points, q_home, 'nearest')
        held = sum(f['action'] == 'hold' for f in failures)
        lid[name] = dict(points=len(points), unreachable=held, breaks=len(failures) - held)
    lid_points = sum(v['points'] for v in lid.values())
    result = dict(candidate, side=round(float(np.mean(spans)) / 360., 4),
                  lid=round(1. - sum(v['unreachable'] for v in lid.values()) / lid_points, 4),
                  lid_breaks=sum(v['breaks'] for v in lid.values()),
                  arcs_deg={f'{h:.3f}': arc_report(a) for h, a in arcs.items()},
                  seconds=round(time.perf_counter() - started, 1))
    # Area weights: side 2 pi r h, lid pi r^2.
    side_area = 2 * math.pi * drum['body_radius'] * drum['height']
    lid_area = math.pi * drum['body_radius'] ** 2
    result['score'] = round((result['side'] * side_area + result['lid'] * lid_area) / (side_area + lid_area), 4)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--config', type=Path, default=ROBOT_DIR / 'drum_wash/config/drum_decon_ceiling.yaml')
    parser.add_argument('--coarse', action='store_true', help='Scan the grid of the config with a coarse path')
    parser.add_argument('--candidate', action='append', default=[], metavar='JSON',
                        help='Plan this candidate in full (repeatable); default: workspace.chosen of the config')
    parser.add_argument('--processes', type=int, default=20)
    parser.add_argument('--limit', type=int, help='Only the first N grid candidates (smoke test)')
    parser.add_argument('--out', type=Path, default=ROBOT_DIR / 'artifacts/workspace.json')
    parser.add_argument('--plan', action='store_true', help='Plan the whole wash for the chosen candidate')
    args = parser.parse_args()
    import yaml
    cfg = yaml.safe_load(args.config.read_text())
    if args.plan:
        candidate = json.loads(args.candidate[0]) if args.candidate else cfg['workspace']['chosen']
        print(json.dumps(plan(cfg, candidate), indent=1))
        return
    if args.coarse:
        grid = cfg['workspace']['grid']
        keys = list(grid)
        candidates = [dict(zip(keys, values)) for values in itertools.product(*(grid[k] for k in keys))]
        candidates = candidates[:args.limit]
    else:
        candidates = [json.loads(c) for c in args.candidate] or [cfg['workspace']['chosen']]
    started = time.perf_counter()
    with Pool(min(args.processes, len(candidates))) as pool:
        results = pool.map(evaluate, [(cfg, c, args.coarse) for c in candidates], chunksize=1)
    results.sort(key=lambda r: (-r['score'], r['base_z']))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(config=str(args.config), coarse=args.coarse, results=results), indent=1) + '\n')
    print(f'{len(results)} candidates in {time.perf_counter() - started:.0f} s -> {args.out}')
    for r in results[:15]:
        print(json.dumps({k: r[k] for k in r if k != 'arcs_deg'}))


if __name__ == '__main__':
    main()
