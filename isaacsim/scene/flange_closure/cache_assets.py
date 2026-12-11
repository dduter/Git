#!/usr/bin/env python3
"""Cache the NVIDIA assets the flange-bolted overpack and the P3020 wrist camera refer to (not kept in Git).

~/isaacsim/python.sh isaacsim/scene/flange_closure/cache_assets.py

  assets/props/nvidia_factory/     Isaac Lab Factory M16 bolt and nut: the SDF thread colliders of
                                   assets/overpack_320l_flange/ (bolt and threaded hole)
  assets/sensors/nvidia_realsense/ Intel RealSense D455, the payload on the wrist of
                                   ../../doosan_p3020/usd/p3020_bolt_runner/P3020_BoltRunner.usd
The download itself is facility/cache_facility_assets.py with this list: files are kept byte for byte,
existing files are reused.
"""
from pathlib import Path
import sys

SCENE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCENE))
ASSETS = [
    ('5.1', 'assets/props/nvidia_factory', 'Isaac/IsaacLab/Factory/factory_bolt_m16.usd'),
    ('5.1', 'assets/props/nvidia_factory', 'Isaac/IsaacLab/Factory/factory_nut_m16.usd'),
    ('5.1', 'assets/sensors/nvidia_realsense', 'Isaac/Sensors/Intel/RealSense/rsd455.usd'),
]


if __name__ == '__main__':
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    failed = False
    try:
        from facility import cache_facility_assets as facility_cache
        facility_cache.ASSETS = ASSETS
        facility_cache.cache_assets()
    except BaseException:
        import traceback
        traceback.print_exc()
        failed = True
    if failed:
        import os
        os._exit(1)                                   # app.close() would end the process with status 0
    app.close()
