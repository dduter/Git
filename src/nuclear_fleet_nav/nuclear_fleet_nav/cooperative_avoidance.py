"""Ultra-lightweight V2V/V2I Cooperative Collision Avoidance Engine for Nova Carter.

Replaces heavy Visual SLAM with <1 KB/s V2V/V2I beacons fused into Nav2 Costmaps
via compact 3D PointCloud2 virtual obstacles (`/nova_carter/virtual_obstacles`):
1. V2V Forklift B Envelope: body footprint + low forward fork-tine guard (+1.35m along yaw,
   catching 5~15cm forks that pass beneath Nova Carter's 2D LiDAR) + 1.5s velocity prediction.
2. V2I Facility Wall / Closed Gate Barriers: marks closed shielding gates as virtual walls
   and warns of blind-corner approaches (<2.0m).
3. 360-deg Drum / Fallen-Drum Rings: marks known/fallen 200L drums (radius 0.30m + 0.12m margin)
   so rear/side drums outside forward 2D LiDAR FOV are never clipped during turns.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import struct
from typing import Dict, List, Optional, Tuple

import yaml

POINT_Z_M = 0.35  # Squarely inside Nav2 obstacle_layer [0.0, 2.0]m height band


@dataclass
class ForkliftBeacon:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float
    loaded: bool
    stamp_sec: float


@dataclass
class DrumBeacon:
    drum_id: str
    x: float
    y: float
    radius_m: float
    stamp_sec: float
    ttl_sec: float


@dataclass
class GateBarrier:
    name: str
    center_xy: Tuple[float, float]
    width_m: float
    axis: str  # "y" (vertical doorway across X wall) or "x" (horizontal doorway across Y wall)
    closed: bool = False


def pack_xyz_pointcloud2_bytes(points_xyz: List[Tuple[float, float, float]]) -> bytes:
    """Pack [(x, y, z), ...] into little-endian float32 XYZ PointCloud2 buffer."""
    if not points_xyz:
        return b""
    buf = bytearray(len(points_xyz) * 12)
    offset = 0
    for x, y, z in points_xyz:
        struct.pack_into("<fff", buf, offset, float(x), float(y), float(z))
        offset += 12
    return bytes(buf)


def _ring_points(
    cx: float, cy: float, radius: float, n_pts: int = 12, z: float = POINT_Z_M
) -> List[Tuple[float, float, float]]:
    pts: List[Tuple[float, float, float]] = []
    for i in range(n_pts):
        ang = (2.0 * math.pi * i) / n_pts
        pts.append((cx + radius * math.cos(ang), cy + radius * math.sin(ang), z))
    return pts


def _oriented_box_perimeter(
    cx: float,
    cy: float,
    yaw: float,
    x_min_local: float,
    x_max_local: float,
    half_width: float,
    step: float = 0.22,
    z: float = POINT_Z_M,
) -> List[Tuple[float, float, float]]:
    """Generate perimeter points of an oriented rectangle in map coordinates."""
    c, s = math.cos(yaw), math.sin(yaw)

    def to_world(lx: float, ly: float) -> Tuple[float, float, float]:
        return (cx + c * lx - s * ly, cy + s * lx + c * ly, z)

    pts: List[Tuple[float, float, float]] = []
    n_x = max(2, int(math.ceil((x_max_local - x_min_local) / step)) + 1)
    n_y = max(2, int(math.ceil((2.0 * half_width) / step)) + 1)

    for i in range(n_x):
        lx = x_min_local + (x_max_local - x_min_local) * (i / (n_x - 1))
        pts.append(to_world(lx, -half_width))
        pts.append(to_world(lx, half_width))
    for j in range(1, n_y - 1):
        ly = -half_width + (2.0 * half_width) * (j / (n_y - 1))
        pts.append(to_world(x_min_local, ly))
        pts.append(to_world(x_max_local, ly))
    return pts


class CooperativeAvoidanceEngine:
    """Deterministic V2V/V2I virtual-obstacle and advisory generator."""

    def __init__(
        self,
        facility_zones: Optional[Dict] = None,
        forklift_ttl_sec: float = 3.0,
        self_clear_radius_m: float = 0.42,
        drum_safety_radius_m: float = 0.42,
        fork_guard_length_m: float = 1.35,
        prediction_horizon_sec: float = 1.5,
        blind_corner_radius_m: float = 2.0,
    ) -> None:
        self.facility_zones = facility_zones or {}
        self.forklift_ttl_sec = float(forklift_ttl_sec)
        self.self_clear_radius_m = float(self_clear_radius_m)
        self.drum_safety_radius_m = float(drum_safety_radius_m)
        self.fork_guard_length_m = float(fork_guard_length_m)
        self.prediction_horizon_sec = float(prediction_horizon_sec)
        self.blind_corner_radius_m = float(blind_corner_radius_m)

        self.self_pose: Optional[Tuple[float, float, float]] = None  # (x, y, yaw)
        self.forklift: Optional[ForkliftBeacon] = None
        self.drums: Dict[str, DrumBeacon] = {}
        self.gates: Dict[str, GateBarrier] = {}
        self.blind_corners_xy: List[Tuple[str, float, float]] = []

        self._init_from_facility_zones()

    @classmethod
    def from_yaml(cls, config_path: Path, **kwargs) -> "CooperativeAvoidanceEngine":
        data = {}
        if Path(config_path).is_file():
            with open(config_path, "r", encoding="utf-8") as fh:
                data = yaml.safe_load(fh) or {}
        return cls(facility_zones=data, **kwargs)

    def _init_from_facility_zones(self) -> None:
        gates_cfg = self.facility_zones.get("gates", {})
        for gname, ginfo in gates_cfg.items():
            cxy = ginfo.get("center_xy")
            if cxy and len(cxy) >= 2:
                width = float(ginfo.get("width_m", 2.4))
                self.gates[gname] = GateBarrier(
                    name=gname,
                    center_xy=(float(cxy[0]), float(cxy[1])),
                    width_m=width,
                    axis="y",
                    closed=False,
                )
                self.blind_corners_xy.append((f"{gname}_corner", float(cxy[0]), float(cxy[1])))

        # Add east cross-aisle T-junction blind corners
        cross = self.facility_zones.get("lanes", {}).get("cross_aisle_east", {})
        cx = float(cross.get("x_center_m", 8.8))
        yr = cross.get("y_range_m", [-2.5, 2.2])
        if len(yr) >= 2:
            self.blind_corners_xy.append(("east_corner_south", cx, float(yr[0])))
            self.blind_corners_xy.append(("east_corner_north", cx, float(yr[1])))

    def update_self_pose(self, x: float, y: float, yaw: float) -> None:
        self.self_pose = (float(x), float(y), float(yaw))

    def update_forklift(
        self,
        x: float,
        y: float,
        yaw: float,
        vx: float = 0.0,
        vy: float = 0.0,
        loaded: bool = False,
        now_sec: float = 0.0,
    ) -> None:
        self.forklift = ForkliftBeacon(
            x=float(x),
            y=float(y),
            yaw=float(yaw),
            vx=float(vx),
            vy=float(vy),
            loaded=bool(loaded),
            stamp_sec=float(now_sec),
        )

    def update_gate_states(self, gate_cmd_dict: Dict[str, str]) -> None:
        """Apply V2I automated gate command states (CLOSED -> virtual wall barrier)."""
        alias_map = {
            "central_rpm_gate": "clean_gate",
            "clean_gate": "clean_gate",
            "isolation_gate": "quarantine_gate",
            "quarantine_gate": "quarantine_gate",
        }
        for key, state in gate_cmd_dict.items():
            target = alias_map.get(str(key), str(key))
            if target in self.gates:
                self.gates[target].closed = str(state).strip().upper() == "CLOSED"

    def register_drum(
        self,
        drum_id: str,
        x: float,
        y: float,
        now_sec: float,
        radius_m: Optional[float] = None,
        ttl_sec: float = 60.0,
    ) -> None:
        if not drum_id:
            return
        self.drums[drum_id] = DrumBeacon(
            drum_id=str(drum_id),
            x=float(x),
            y=float(y),
            radius_m=float(self.drum_safety_radius_m if radius_m is None else radius_m),
            stamp_sec=float(now_sec),
            ttl_sec=float(ttl_sec),
        )

    def clear_drum(self, drum_id: str) -> None:
        self.drums.pop(drum_id, None)

    def prune_expired(self, now_sec: float) -> None:
        if self.forklift is not None and (now_sec - self.forklift.stamp_sec) > self.forklift_ttl_sec:
            self.forklift = None
        expired = [
            did for did, d in self.drums.items() if d.ttl_sec > 0.0 and (now_sec - d.stamp_sec) > d.ttl_sec
        ]
        for did in expired:
            del self.drums[did]

    def build_virtual_obstacle_points(self, now_sec: float) -> List[Tuple[float, float, float]]:
        """Generate compact XYZ points in /map frame for Nav2 obstacle_layer."""
        self.prune_expired(now_sec)
        raw_pts: List[Tuple[float, float, float]] = []

        # 1. V2V Forklift B body + forward low fork-tine guard + velocity prediction
        if self.forklift is not None:
            fk = self.forklift
            # Body + forward fork tines (covers -0.65m rear to +fork_guard_length_m front)
            raw_pts.extend(
                _oriented_box_perimeter(
                    fk.x,
                    fk.y,
                    fk.yaw,
                    x_min_local=-0.65,
                    x_max_local=self.fork_guard_length_m,
                    half_width=0.58 if fk.loaded else 0.48,
                    step=0.25,
                )
            )
            speed = math.hypot(fk.vx, fk.vy)
            if speed >= 0.10:
                px = fk.x + fk.vx * self.prediction_horizon_sec
                py = fk.y + fk.vy * self.prediction_horizon_sec
                raw_pts.extend(_ring_points(px, py, radius=0.55, n_pts=8))

        # 2. V2I Closed Shielding Gates -> virtual wall line across doorway
        for gate in self.gates.values():
            if not gate.closed:
                continue
            gx, gy = gate.center_xy
            half_w = gate.width_m * 0.5
            n_pts = max(4, int(math.ceil(gate.width_m / 0.18)) + 1)
            for i in range(n_pts):
                offset = -half_w + gate.width_m * (i / (n_pts - 1))
                if gate.axis == "y":
                    raw_pts.append((gx, gy + offset, POINT_Z_M))
                else:
                    raw_pts.append((gx + offset, gy, POINT_Z_M))

        # 3. 360-deg Drum / Fallen Drum Safety Rings
        for d in self.drums.values():
            raw_pts.extend(_ring_points(d.x, d.y, radius=d.radius_m, n_pts=12))

        # Never drop points directly inside Nova Carter's own footprint (prevents self-trap)
        if self.self_pose is None:
            return raw_pts
        sx, sy, _ = self.self_pose
        clear_sq = self.self_clear_radius_m * self.self_clear_radius_m
        return [p for p in raw_pts if (p[0] - sx) ** 2 + (p[1] - sy) ** 2 >= clear_sq]

    def compute_advisory(self, now_sec: float) -> Dict:
        """Compute lightweight V2V/V2I speed & proximity advisory (JSON-serializable)."""
        self.prune_expired(now_sec)
        advisory = {
            "mode": "NORMAL",
            "recommended_max_mps": 1.10,
            "forklift_dist_m": None,
            "nearest_drum_dist_m": None,
            "blind_corner": "",
            "closed_gates": sorted(g.name for g in self.gates.values() if g.closed),
            "active_drums": len(self.drums),
            "forklift_tracked": self.forklift is not None,
        }
        if self.self_pose is None:
            return advisory

        sx, sy, _ = self.self_pose
        rec_speed = 1.10
        mode = "NORMAL"

        # Blind corner slowdown
        for cname, cx, cy in self.blind_corners_xy:
            dist = math.hypot(cx - sx, cy - sy)
            if dist <= self.blind_corner_radius_m:
                advisory["blind_corner"] = cname
                rec_speed = min(rec_speed, 0.45)
                if mode == "NORMAL":
                    mode = "BLIND_CORNER_CAUTION"

        # Drum proximity cushion (slows near drums so DWB never clips)
        if self.drums:
            min_d = min(math.hypot(d.x - sx, d.y - sy) for d in self.drums.values())
            advisory["nearest_drum_dist_m"] = round(min_d, 2)
            if min_d <= 1.25:
                rec_speed = min(rec_speed, 0.35)
                mode = "DRUM_PROXIMITY_CAUTION"

        # Forklift V2V priority avoidance (Loaded Forklift > Empty Forklift > Patrol)
        if self.forklift is not None:
            fk = self.forklift
            fdist = math.hypot(fk.x - sx, fk.y - sy)
            advisory["forklift_dist_m"] = round(fdist, 2)
            stop_dist = 1.50 if fk.loaded else 1.20
            caution_dist = 3.50 if fk.loaded else 2.80
            if fdist <= stop_dist:
                rec_speed = 0.0
                mode = "V2V_FORKLIFT_STOP"
            elif fdist <= caution_dist:
                rec_speed = min(rec_speed, 0.30 if fk.loaded else 0.40)
                mode = "V2V_FORKLIFT_YIELD"

        advisory["mode"] = mode
        advisory["recommended_max_mps"] = round(rec_speed, 2)
        return advisory
