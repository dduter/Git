#!/usr/bin/env python3
"""Export reusable Enclosed Glass Decon Booth USD asset to isaacpjt/decon_booth/decon_booth.usd.

Run on GPU PC (Isaac Sim 5.1):
  isaac_python isaacpjt/decon_booth/export_decon_booth_usd.py
  isaac_python isaacpjt/decon_booth/export_decon_booth_usd.py --facility-pose

Note: Intentionally does NOT author a PhysicsScene prim so Team Member 1 can safely
      `Add Reference` into main_world.usd without PhysicsScene duplication!
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parents[2]
for p in (REPO_ROOT, REPO_ROOT / "src" / "nuclear_decon_arm"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from isaacpjt.decon_booth.decon_booth_builder import (  # noqa: E402
    build_decon_booth,
    load_decon_booth_config,
)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Export reusable Decon Booth USD (without PhysicsScene)")
    p.add_argument(
        "--output",
        type=str,
        default=str(REPO_ROOT / "isaacpjt" / "decon_booth" / "decon_booth.usd"),
        help="Destination USD path inside project isaacpjt/",
    )
    p.add_argument("--robot", choices=("ur10", "gantry"), default="ur10")
    p.add_argument(
        "--facility-pose",
        action="store_true",
        help="Place booth at facility_zones.yaml turntable_center_xyz instead of (0,0,0)",
    )
    return p.parse_args()


def main() -> int:
    args = parse_args()
    cfg = load_decon_booth_config()
    origin_xyz = cfg["turntable_center_xyz"] if args.facility_pose else (0.0, 0.0, 0.0)
    yaw_deg = cfg["yaw_deg"] if args.facility_pose else 0.0

    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": True})
    try:
        import omni.usd
        from pxr import UsdGeom

        omni.usd.get_context().new_stage()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.Xform.Define(stage, "/World")
        UsdGeom.Xform.Define(stage, "/World/Facility")

        build_decon_booth(
            stage=stage,
            root_path=cfg["booth_prim_path"],
            origin_xyz=origin_xyz,
            yaw_deg=yaw_deg,
            robot_mode=args.robot,
            spray_mode="cone",
            world=None,
            enable_spray_pool=False,
        )

        out_path = Path(args.output)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        stage.SetDefaultPrim(stage.GetPrimAtPath(cfg["booth_prim_path"]))
        stage.GetRootLayer().Export(str(out_path))
        print(f"[EXPORT OK] Saved Decon Booth USD (no PhysicsScene) -> {out_path} (origin={origin_xyz})")
        return 0
    finally:
        sim_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
