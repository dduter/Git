# Forklift B Autonomous Logistics Archive (from rokey_project_b1_pjt3)

Archived from commit `5e1f5dd` (2026-12-09).

## Contents
- `config/nav2_forklift.yaml`: ROS 2 Jazzy Nav2 Ackermann (`SmacPlannerHybrid` + `RegulatedPurePursuitController` + `SpeedLimit`)
- `src/nuclear_fleet_nav/nuclear_fleet_nav/forklift_planner.py`: 2-lane isolation, `0.5 m/s` loaded speed limit, Gate Zone Lock, 3.0s Quarantine decon checkpoint
- `src/nuclear_fleet_nav/nuclear_fleet_nav/forklift_node.py`: `/forklift_b/transport` (`ForkliftTransport.action`) server
- `src/nuclear_fleet_nav/launch/forklift_nav2.launch.py`: Mock / Nav2 launch file
- `src/nuclear_fleet_nav/scripts/poc5_forklift_transport_sim.py`: Isaac Sim 5.1 standalone testbed
- `src/nuclear_fleet_nav/test/test_forklift_transport.py`: Unit tests (4 passed)
- `forklift_b_5e1f5dd.patch`: Original git patch (including `setup.py` entry point)
