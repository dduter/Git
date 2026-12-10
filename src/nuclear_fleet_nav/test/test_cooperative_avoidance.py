"""Unit tests for ultra-lightweight V2V/V2I Cooperative Collision Avoidance."""

from pathlib import Path
import struct

from nuclear_fleet_nav.cooperative_avoidance import (
    CooperativeAvoidanceEngine,
    pack_xyz_pointcloud2_bytes,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
ZONES_YAML = REPO_ROOT / "config" / "facility_zones.yaml"


def test_forklift_v2v_envelope_guards_forward_forks_and_prediction():
    eng = CooperativeAvoidanceEngine.from_yaml(ZONES_YAML)
    eng.update_self_pose(1.0, 2.2, 0.0)
    # Forklift at (4.0, 2.2) facing -X toward patrol robot, loaded, moving at -0.5 m/s
    eng.update_forklift(x=4.0, y=2.2, yaw=3.14159265, vx=-0.5, vy=0.0, loaded=True, now_sec=10.0)

    pts = eng.build_virtual_obstacle_points(now_sec=10.2)
    assert len(pts) >= 16
    xs = [p[0] for p in pts]
    # Forward fork-tine guard (+1.35m along -X) reaches x ~= 2.65m and velocity prediction reaches ~2.70m
    assert min(xs) <= 2.75
    adv = eng.compute_advisory(now_sec=10.2)
    assert adv["mode"] == "V2V_FORKLIFT_YIELD"
    assert adv["recommended_max_mps"] <= 0.30

    # Stale forklift beacon (>3.0s TTL) auto-clears so no phantom obstacles linger
    pts_after = eng.build_virtual_obstacle_points(now_sec=15.0)
    assert pts_after == []


def test_v2i_closed_gate_and_drum_360_ring_and_self_clearance():
    eng = CooperativeAvoidanceEngine.from_yaml(ZONES_YAML)
    eng.update_self_pose(2.0, 2.2, 0.0)

    # Close clean_gate via V2I central_rpm_gate alias -> virtual wall at x=0.0 across y=[0.9, 3.5]
    eng.update_gate_states({"central_rpm_gate": "CLOSED"})
    # Register a fallen drum at (3.0, 2.2) and another right next to self to test self-clearance guard
    eng.register_drum("FALLEN_01", 3.0, 2.2, now_sec=1.0, ttl_sec=30.0)
    eng.register_drum("NEAR_SELF", 2.0, 2.2, now_sec=1.0, radius_m=0.20, ttl_sec=30.0)

    pts = eng.build_virtual_obstacle_points(now_sec=1.5)
    # Closed gate barrier points near x=0.0
    gate_pts = [p for p in pts if abs(p[0] - 0.0) < 0.05]
    assert len(gate_pts) >= 10
    # Drum safety ring points around (3.0, 2.2)
    drum_pts = [p for p in pts if ((p[0] - 3.0) ** 2 + (p[1] - 2.2) ** 2) ** 0.5 <= 0.45]
    assert len(drum_pts) == 12
    # Self-clearance guard prevents trapping robot inside its own 0.42m footprint
    for x, y, _ in pts:
        assert ((x - 2.0) ** 2 + (y - 2.2) ** 2) ** 0.5 >= eng.self_clear_radius_m - 1e-6

    adv = eng.compute_advisory(now_sec=1.5)
    assert "clean_gate" in adv["closed_gates"]
    assert adv["mode"] == "DRUM_PROXIMITY_CAUTION"
    assert adv["recommended_max_mps"] <= 0.35

    # PointCloud2 byte packing round-trip check
    buf = pack_xyz_pointcloud2_bytes(pts[:3])
    assert len(buf) == 36
    x0, y0, z0 = struct.unpack_from("<fff", buf, 0)
    assert abs(x0 - pts[0][0]) < 1e-5 and abs(y0 - pts[0][1]) < 1e-5 and abs(z0 - pts[0][2]) < 1e-5


def test_blind_corner_caution_and_imminent_forklift_stop():
    eng = CooperativeAvoidanceEngine.from_yaml(ZONES_YAML)
    # Near east cross-aisle south blind corner (8.8, -2.5)
    eng.update_self_pose(8.0, -2.5, 0.0)
    adv = eng.compute_advisory(now_sec=5.0)
    assert adv["mode"] == "BLIND_CORNER_CAUTION"
    assert adv["blind_corner"] == "east_corner_south"
    assert adv["recommended_max_mps"] <= 0.45

    # Imminent loaded forklift within 1.4m -> immediate 0.0 m/s stop advisory
    eng.update_forklift(x=6.8, y=-2.5, yaw=0.0, vx=0.4, vy=0.0, loaded=True, now_sec=5.0)
    adv2 = eng.compute_advisory(now_sec=5.1)
    assert adv2["mode"] == "V2V_FORKLIFT_STOP"
    assert adv2["recommended_max_mps"] == 0.0
