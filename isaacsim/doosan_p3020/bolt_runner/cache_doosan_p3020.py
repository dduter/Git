#!/usr/bin/env python3
"""Cache Doosan Robotics' official P3020 description (URDF, xacro, meshes) from doosan-robot2, unmodified.

python3 isaacsim/doosan_p3020/bolt_runner/cache_doosan_p3020.py

Source: https://github.com/DoosanRobotics/doosan-robot2 (branch jazzy, pinned commit below), package
dsr_description2, Apache-2.0. Files land in ../assets/doosan_robot2/ with the same relative paths, so
`package://dsr_description2/...` maps onto assets/doosan_robot2/dsr_description2/...
The files are committed with their LICENSE; this script records where they came from (SOURCE.json holds the
commit and a SHA-256 of every file) and fetches whatever is missing.
Only the standard library is used; any python3 will do.
"""
import hashlib
import json
from pathlib import Path
import urllib.request

FOLDER = Path(__file__).resolve().parents[1] / 'assets' / 'doosan_robot2'
REPO, COMMIT = 'DoosanRobotics/doosan-robot2', '8a17c43590f30ed21b229fa9beb0047e66def641'
RAW = f'https://raw.githubusercontent.com/{REPO}/{COMMIT}/'
MESHES = ['0_1', '1_1', '1_2', '1_3', '1_4', '1_5', '2_1', '2_2', '2_3', '2_4', '2_5', '2_6', '2_7', '2_8',
          '3_1', '3_2', '3_3', '3_4', '5_1', '5_2', '5_3', '6_1']
FILES = ['LICENSE',
         'dsr_description2/package.xml',
         'dsr_description2/urdf/p3020.urdf',
         'dsr_description2/xacro/p3020.urdf.xacro',
         'dsr_description2/xacro/macro.p3020.white.xacro',
         'dsr_description2/config/macro.gazebo.p3020.xacro',
         'dsr_description2/config/macro.transmission.xacro',
         'dsr_description2/config/macro.materials.xacro',
         'dsr_description2/ros2_control/p3020.ros2_control.xacro',
         ] + [f'dsr_description2/meshes/p3020/P3020_{m}.STL' for m in MESHES]


def main():
    sums = {}
    for rel in FILES:
        out = FOLDER / rel
        if not out.is_file():
            out.parent.mkdir(parents=True, exist_ok=True)
            with urllib.request.urlopen(RAW + rel, timeout=60) as r:
                out.write_bytes(r.read())
            print('cached', rel, flush=True)
        sums[rel] = hashlib.sha256(out.read_bytes()).hexdigest()
    meta = dict(publisher='Doosan Robotics', package='dsr_description2', license='Apache-2.0',
                source=f'https://github.com/{REPO}', commit=COMMIT, files=sums)
    (FOLDER / 'SOURCE.json').write_text(json.dumps(meta, indent=1) + '\n')
    print(f'Doosan P3020 description cached: {len(sums)} files in {FOLDER}')


if __name__ == '__main__':
    main()
