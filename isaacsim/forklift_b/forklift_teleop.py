#!/usr/bin/env python3
"""Forklift B (ABB Flexley Stack AMR F702) Teleop & Safety Runner.

Supports two execution modes:
1. Default Integrated 36.0m x 20.0m Shielded Facility Mode:
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/forklift_b/forklift_teleop.py --no-ros2

2. Quick Minimal Physics Bench (`--minimal-bench`, 1 pallet + 1 drum flat-ground test):
   env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
     ~/isaacsim/python.sh isaacsim/forklift_b/forklift_teleop.py --minimal-bench
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys


ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
SCENE_DIR = ISAACSIM_ROOT / "scene"
for _p in (ISAACSIM_ROOT, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="ABB Flexley Stack AMR F702 Forklift B Facility & Bench Teleop")
    ap.add_argument("--minimal-bench", action="store_true", help="Run flat-ground 1-pallet test bench instead of full facility")
    ap.add_argument("--headless", action="store_true", help="Run headless")
    ap.add_argument("--no-carter", action="store_true", help="Skip spawning Nova Carter in facility mode")
    ap.add_argument("--decon-time-scale", type=float, default=15.0, help="3-stage 60s wheel decon time scale (15.0 = 4.0s demo)")
    ap.add_argument("--enable-ros2", action="store_true", default=True, help="Enable ROS 2 /forklift_b/* bridge when available")
    ap.add_argument("--no-ros2", action="store_true", help="Run pure Isaac Sim standalone without ROS 2")
    ap.add_argument("--duration-sec", type=float, default=0.0, help="Optional auto-exit duration in seconds")
    return ap.parse_args()


def _run_minimal_bench(args: argparse.Namespace) -> int:
    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": bool(args.headless)})
    import numpy as np
    import omni.usd
    from pxr import UsdLux
    from isaacsim.core.api import World
    from isaacsim.core.api.objects import DynamicCylinder
    from isaacsim.core.prims import SingleRigidPrim

    from facility.layout_spec import load_facility_config
    from forklift_b.forklift_rig import ForkliftRig, _RuntimePalletHandle, build_4way_dynamic_pallet_usd
    from forklift_b.forklift_safety import PalletTargetSpec

    cfg = load_facility_config()
    cfg["robots"]["forklift_b"]["spawn_xyz"] = [2.5, 4.0, 0.05]
    cfg["robots"]["forklift_b"]["fork_heading_deg"] = -90.0  # Forks pointing South (-Y) toward (2.5, 1.0)

    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()
    UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(1000.0)

    rig = ForkliftRig(
        world,
        stage,
        cfg,
        enable_keyboard=not args.headless,
        spawn_dynamic_facility_pallets=False,
    )
    pallet_xy = (2.5, 1.0)
    deck_z = build_4way_dynamic_pallet_usd(
        stage,
        "/World/BenchPallet_01",
        pallet_xy,
        size_xy_m=1.30,
        pallet_mass_kg=28.0,
        physics_mat_prim=rig.grip_material.prim,
    )
    p_rigid = world.scene.add(SingleRigidPrim(prim_path="/World/BenchPallet_01", name="bench_pallet"))
    drum_mass = 240.0
    world.scene.add(
        DynamicCylinder(
            prim_path="/World/BenchDrum_00",
            name="bench_drum_00",
            position=np.array([pallet_xy[0], pallet_xy[1], deck_z + 0.44 + 0.006]),
            radius=0.29,
            height=0.88,
            mass=drum_mass,
            color=np.array([0.85, 0.68, 0.18]),
            physics_material=rig.grip_material,
        )
    )
    rig.pallets.append(
        _RuntimePalletHandle(
            spec=PalletTargetSpec(
                pallet_id="BenchPallet_01",
                prim_path="/World/BenchPallet_01",
                kind="2x2_clean",
                grade="A",
                size_xy_m=1.30,
                total_mass_kg=28.0 + drum_mass,
                base_z_m=0.0,
                world_xyz=(pallet_xy[0], pallet_xy[1], 0.0),
            ),
            rigid_prim=p_rigid,
        )
    )

    world.reset()
    rig.initialize_after_reset()

    frame = 0
    try:
        while sim_app.is_running():
            world.step(render=True)
            if not world.is_playing():
                continue
            frame += 1
            rig.step(1.0 / 60.0, frame_idx=frame)
    finally:
        sim_app.close()
    return 0


def main() -> int:
    args = parse_args()
    if args.minimal_bench:
        return _run_minimal_bench(args)

    # Delegate full facility execution directly to `sim_runner.py` with Forklift B active
    from facility import sim_runner

    forwarded = []
    if args.headless:
        forwarded.append("--headless")
    if args.no_carter:
        forwarded.append("--no-carter")
    if args.no_ros2:
        forwarded.append("--no-ros2")
    elif args.enable_ros2:
        forwarded.append("--enable-ros2")
    forwarded.extend(["--decon-time-scale", str(args.decon_time_scale)])
    if args.duration_sec > 0.0:
        forwarded.extend(["--duration-sec", str(args.duration_sec)])

    sys.argv = [sys.argv[0], *forwarded]
    return sim_runner.main()


if __name__ == "__main__":
    raise SystemExit(main())
