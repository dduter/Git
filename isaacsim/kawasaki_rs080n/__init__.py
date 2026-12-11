"""Kawasaki RS080N (`ARM #3`) 320L Overpack Lid Placement & Modular Fastening Package.

CPU import-safe package (zero top-level `SimulationApp`, `omni`, `pxr`, or `rclpy` imports;
100% decoupled from `src/` ROS 2 packages).
"""

from .kawasaki_lid_controller import (
    DEFAULT_ARM3_PRIM_PATH,
    FASTENING_MODES,
    KAWASAKI_JOINT_NAMES,
    KAWASAKI_USD_REL_PATH,
    KawasakiLidExecutor,
    KawasakiLidPlanner,
    KawasakiLidTrajectoryPlan,
    fk_rs080n,
    ik_down_rs080n,
    load_rs080n_chain,
)

__all__ = [
    "DEFAULT_ARM3_PRIM_PATH",
    "FASTENING_MODES",
    "KAWASAKI_JOINT_NAMES",
    "KAWASAKI_USD_REL_PATH",
    "KawasakiLidExecutor",
    "KawasakiLidPlanner",
    "KawasakiLidTrajectoryPlan",
    "fk_rs080n",
    "ik_down_rs080n",
    "load_rs080n_chain",
]
