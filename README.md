# Archived Prototypes (from rokey_project_b1_pjt3)

## 1. Forklift B Autonomous Logistics Archive
Archived from commit `5e1f5dd` (2026-12-09).
- `config/nav2_forklift.yaml`: ROS 2 Jazzy Nav2 Ackermann (`SmacPlannerHybrid` + `RegulatedPurePursuitController` + `SpeedLimit`)
- `src/nuclear_fleet_nav/nuclear_fleet_nav/forklift_planner.py`: 2-lane isolation, `0.5 m/s` loaded speed limit, Gate Zone Lock, 3.0s Quarantine decon checkpoint
- `src/nuclear_fleet_nav/nuclear_fleet_nav/forklift_node.py`: `/forklift_b/transport` (`ForkliftTransport.action`) server
- `src/nuclear_fleet_nav/launch/forklift_nav2.launch.py`: Mock / Nav2 launch file
- `src/nuclear_fleet_nav/scripts/poc5_forklift_transport_sim.py`: Isaac Sim 5.1 standalone testbed
- `src/nuclear_fleet_nav/test/test_forklift_transport.py`: Unit tests (4 passed)
- `forklift_b_5e1f5dd.patch`: Original git patch (including `setup.py` entry point)

## 2. KUKA KR210 Overpack Seal Archive (`nuclear_arm_control`)
Archived on 2026-12-09 (reassigned to another teammate in `rokey_project_b1_pjt3`).
- `src/nuclear_arm_control/nuclear_arm_control/dls_ik.py`: PhysX real-time Jacobian DLS Cartesian velocity IK
- `src/nuclear_arm_control/nuclear_arm_control/overpack_planner.py`: 19-waypoint zero-drop (`0.05 m/s`) 320L overpack seating & 5kg lid seal planner + overload/interlock guard
- `src/nuclear_arm_control/scripts/poc1_kuka_overpack.py`, `poc3_kuka2_overpack_seal.py`: Isaac Sim 5.1 standalone KUKA KR210 #2 testbeds (verified 150kg & 180kg, `drum_Z=0.622m`, `radial_err=0.5mm`, `lid_Z=1.155m`, 0 collisions)
- `src/nuclear_arm_control/test/test_overpack_and_ik.py`: Unit tests (5 passed)
- `scene/cell_overpack_kuka2_poc.usd`: Exported PoC3 USD scene
