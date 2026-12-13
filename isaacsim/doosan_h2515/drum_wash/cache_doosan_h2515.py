#!/usr/bin/env python3
"""Cache Doosan Robotics' official H2515 description (URDF, xacro, meshes) from doosan-robot2, unmodified.

python3 isaacsim/doosan_h2515/drum_wash/cache_doosan_h2515.py

Source: https://github.com/DoosanRobotics/doosan-robot2 (branch jazzy, pinned commit below), package
dsr_description2, Apache-2.0. Files land in ../assets/doosan_robot2/ with the same relative paths, so
`package://dsr_description2/...` maps onto ../assets/doosan_robot2/dsr_description2/...
Only what the import and the offline planner use is kept (white URDF, visual and collision meshes); the
blue variant and Doosan's own USD are left out. Same commit as doosan_p3020/bolt_runner/cache_doosan_p3020.py. Only the standard library is used; any python3 will do.
"""
import hashlib
import json
from pathlib import Path
import urllib.request

FOLDER = Path(__file__).resolve().parents[1] / 'assets' / 'doosan_robot2'
REPO, COMMIT = 'DoosanRobotics/doosan-robot2', '8a17c43590f30ed21b229fa9beb0047e66def641'
RAW = f'https://raw.githubusercontent.com/{REPO}/{COMMIT}/'
MESHES = ['0_0', '1_0', '2_0', '2_1', '2_2', '3_0', '4_0', '4_1', '5_0', '6_0']
FILES = ['LICENSE',
         'dsr_description2/package.xml',
         'dsr_description2/urdf/h2515.white.urdf',
         'dsr_description2/xacro/h2515.urdf.xacro',
         'dsr_description2/xacro/macro.h2515.white.xacro',
         'dsr_description2/config/macro.gazebo.xacro',
         'dsr_description2/config/macro.transmission.xacro',
         'dsr_description2/config/macro.materials.xacro',
         'dsr_description2/ros2_control/h2515.ros2_control.xacro',
         ] + [f'dsr_description2/meshes/h2515_{kind}/H2515_{m}.dae'
              for kind in ('white', 'collision') for m in MESHES]


def main():
    sums = {}
    for rel in FILES:
        out = FOLDER / rel
        if not out.is_file():
            out.parent.mkdir(parents=True, exist_ok=True)
            with urllib.request.urlopen(RAW + rel, timeout=120) as r:
                out.write_bytes(r.read())
            print('cached', rel, flush=True)
        sums[rel] = hashlib.sha256(out.read_bytes()).hexdigest()
    meta = dict(publisher='Doosan Robotics', package='dsr_description2', license='Apache-2.0',
                source=f'https://github.com/{REPO}', commit=COMMIT, files=sums)
    (FOLDER / 'SOURCE.json').write_text(json.dumps(meta, indent=1) + '\n')
    print(f'Doosan H2515 description cached: {len(sums)} files in {FOLDER}')


if __name__ == '__main__':
    main()
