"""Deterministic industrial safety guard & interlock enforcement (Safety-by-Design).

Enforces:
1. Clean / Quarantine cross-contamination block (FAIL drums NEVER enter CLEAN lane or Bay A/B/C).
2. Grade purity on Clean 2x2 pallets (prohibit mixing A/B/C grades on the same pallet).
3. Shielded gate single-occupancy Zone Lock (max 1 robot per gate).
4. ISO 10218 handoff interlock (KUKA arm paused while Forklift occupies dock ROI).
5. Forklift loaded speed clamping (1.0 m/s empty -> 0.5 m/s loaded >= 50 kg, single-layer 2x2 only).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

CLEAN_ZONES = {"A", "B", "C"}
QUARANTINE_ZONES = {"Q1", "Q2"}


@dataclass(frozen=True)
class GuardCheckResult:
    approved: bool
    reason: str


class SafetyGuard:
    """Deterministic safety verification layer sitting between planning and actuation."""

    def __init__(self, drum_specs: dict):
        safety = drum_specs["safety_rules"]
        self.forklift_empty_max_mps: float = float(safety["forklift_empty_max_mps"])
        self.forklift_loaded_max_mps: float = float(safety["forklift_loaded_max_mps"])
        self.overload_stop_kg: float = float(drum_specs["containers"]["drum_200l"]["overload_stop_kg"])
        self.handoff_interlock_enabled: bool = bool(safety.get("handoff_interlock_enabled", True))
        self.no_grade_mixing_on_pallet: bool = bool(safety.get("no_grade_mixing_on_pallet", True))

        # Gate Zone Locks: gate_name -> holder robot_id (or None)
        self._gate_locks: dict[str, Optional[str]] = {
            "clean_gate": None,
            "quarantine_gate": None,
        }
        # Dock occupancy for KUKA handoff interlock: dock_name -> occupying robot_id (or None)
        self._dock_occupant: dict[str, Optional[str]] = {
            "clean_pallet_dock_A": None,
            "clean_pallet_dock_B": None,
            "clean_pallet_dock_C": None,
            "overpack_pallet_dock": None,
        }

    def validate_pallet_grade_purity(self, pallet_grade: str, drum_grade: str) -> GuardCheckResult:
        """Prohibit mixing different radiation grades (A/B/C) on the same 2x2 pallet."""
        if not self.no_grade_mixing_on_pallet:
            return GuardCheckResult(True, "GRADE_MIXING_CHECK_DISABLED")
        if pallet_grade not in CLEAN_ZONES or drum_grade not in CLEAN_ZONES:
            return GuardCheckResult(False, f"INVALID_PALLET_OR_DRUM_GRADE: {pallet_grade}/{drum_grade}")
        if pallet_grade != drum_grade:
            return GuardCheckResult(
                False,
                f"GRADE_MIXING_BLOCKED: drum grade {drum_grade} cannot load onto grade {pallet_grade} pallet",
            )
        return GuardCheckResult(True, "PALLET_GRADE_PURITY_OK")

    def validate_sort_decision(
        self,
        result: str,
        target_lane: str,
        target_zone: str,
        measured_weight_kg: float,
    ) -> GuardCheckResult:
        """Verify sort routing obeys Clean/Quarantine isolation and overload stop rules."""
        if measured_weight_kg > self.overload_stop_kg:
            if result != "SAFETY_STOP":
                return GuardCheckResult(False, f"OVERLOAD_VIOLATION: {measured_weight_kg:.1f}kg > {self.overload_stop_kg:.1f}kg")
            return GuardCheckResult(True, "OVERLOAD_SAFETY_STOP_APPROVED")

        if result == "SAFETY_STOP":
            return GuardCheckResult(True, "SAFETY_STOP_APPROVED")

        if result == "FAIL":
            if target_lane == "CLEAN" or target_zone in CLEAN_ZONES:
                return GuardCheckResult(
                    False,
                    f"CROSS_CONTAMINATION_BLOCKED: FAIL drum routed to {target_lane}/{target_zone}",
                )
            if target_lane == "QUARANTINE" and target_zone not in QUARANTINE_ZONES:
                return GuardCheckResult(False, f"INVALID_QUARANTINE_ZONE: {target_zone}")
            return GuardCheckResult(True, "QUARANTINE_ROUTE_APPROVED")

        if result in ("PASS", "RECLASSIFIED_PASS"):
            if target_lane == "CLEAN" and target_zone not in CLEAN_ZONES:
                return GuardCheckResult(False, f"INVALID_CLEAN_ZONE: {target_zone}")
            if target_lane == "QUARANTINE":
                return GuardCheckResult(False, "PASS_DRUM_IN_QUARANTINE_LANE")
            return GuardCheckResult(True, "CLEAN_ROUTE_APPROVED")

        return GuardCheckResult(False, f"UNKNOWN_RESULT: {result}")

    def acquire_gate_lock(self, gate_name: str, robot_id: str) -> GuardCheckResult:
        """Allow at most 1 robot inside a shielded gate at any time."""
        if gate_name not in self._gate_locks:
            return GuardCheckResult(False, f"UNKNOWN_GATE: {gate_name}")
        holder = self._gate_locks[gate_name]
        if holder is None or holder == robot_id:
            self._gate_locks[gate_name] = robot_id
            return GuardCheckResult(True, f"GATE_LOCK_ACQUIRED:{gate_name}:{robot_id}")
        return GuardCheckResult(False, f"GATE_OCCUPIED:{gate_name}:held_by_{holder}")

    def release_gate_lock(self, gate_name: str, robot_id: str) -> bool:
        if self._gate_locks.get(gate_name) == robot_id:
            self._gate_locks[gate_name] = None
            return True
        return False

    def set_dock_occupant(self, dock_name: str, robot_id: Optional[str]) -> None:
        if dock_name in self._dock_occupant:
            self._dock_occupant[dock_name] = robot_id

    def can_kuka_move(self, dock_name: str) -> GuardCheckResult:
        """ISO 10218 handoff interlock: block KUKA motion while Forklift is inside dock ROI."""
        if not self.handoff_interlock_enabled:
            return GuardCheckResult(True, "INTERLOCK_DISABLED")
        occupant = self._dock_occupant.get(dock_name)
        if occupant is not None:
            return GuardCheckResult(False, f"HANDOFF_INTERLOCK_ACTIVE:{dock_name}:occupied_by_{occupant}")
        return GuardCheckResult(True, "DOCK_CLEAR")

    def compute_forklift_speed_limit(self, payload_mass_kg: float) -> float:
        """Enforce loaded speed limit (0.5 m/s) for heavy drums (>= 50 kg, including ~745 kg 4-drum pallet)."""
        if payload_mass_kg >= 50.0:
            return self.forklift_loaded_max_mps
        return self.forklift_empty_max_mps
