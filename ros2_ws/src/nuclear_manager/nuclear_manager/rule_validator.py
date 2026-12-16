"""Deterministic full-inspection evaluation, 2x2 Clean batching, immediate Quarantine dispatch, and interlocks.

Handles normal & deterministic exception rules with zero LLM latency or hallucination:
- Exterior defect check (YOLO class != drum_normal)
- Weight range check (105~180kg valid for KUKA KR210 + ~30kg clamp, >180kg SAFETY_STOP -> KR500/crane reroute)
- Legal grade classification (NSSC Notice No. 2025-11, Cs-137 Bq/g via AprilTag manifest DB: C=0.1~10, B=10~1.11e6, A>=1.11e6 Bq/g; falls back to dose range when apriltag_id/activity is omitted)
- Independent surface dose shielding check (conservative ALARA trigger = general non-exclusive transport legal limit <= 2.0 mSv/h; KORAD WAC-SIL exclusive-use limit is 10.0 mSv/h; >2.0 mSv/h such as high-dose ILW filter -> FAIL 320L shielded overpack)
- Label-vs-manifest/measured mismatch (bidirectional, when physically normal & <= 2.0 mSv/h): reclassify by authoritative grade (RECLASSIFIED_PASS -> Bay A/B/C) + audit warning instead of wasting 320L overpack
- Clean drums (PASS): staged on grade-dedicated 2x2 pallets (A/B/C); Forklift dispatches on 4th drum (75% fewer trips)
- Quarantine drums (FAIL): NEVER delayed for batching; immediately dispatched 1-by-1 to Q1 (or Q2 spillover)
- Facility-wide full-capacity Safety Interlock
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from nuclear_manager.safety_guard import SafetyGuard


@dataclass
class InspectionInput:
    drum_id: str
    defect_class: str
    label_grade: str
    measured_weight_kg: float
    measured_dose_msvh: float
    apriltag_id: Optional[int] = None
    activity_bq_per_g: Optional[float] = None
    surface_bq_cm2: float = 0.0


@dataclass
class EvaluationOutput:
    drum_id: str
    result: str               # "PASS", "RECLASSIFIED_PASS", "DECON_REQUIRED", "FAIL", "SAFETY_STOP"
    fail_reasons: List[str] = field(default_factory=list)
    dose_grade: str = "OUT_OF_RANGE"
    target_lane: str = "HOLD"
    target_zone: str = "NONE"
    pallet_slot_index: int = -1       # 0..3 on 2x2 pallet (0 for overpack)
    target_slot_index: int = -1       # Bay slot index once dispatched, else -1 while buffering
    dispatch_forklift_now: bool = False
    batch_drum_ids: List[str] = field(default_factory=list)
    safety_guard_approved: bool = False
    decision_note: str = ""


class RuleValidator:
    """Deterministic inspection, 2x2 pallet batching, and slot-routing engine."""

    def __init__(self, drum_specs: dict, facility_zones: dict, guard: SafetyGuard):
        self.drum_specs = drum_specs
        self.facility_zones = facility_zones
        self.guard = guard

        d200 = drum_specs["containers"]["drum_200l"]
        self.weight_min_kg, self.weight_max_kg = map(float, d200["valid_mass_range_kg"])
        self.overload_stop_kg = float(d200["overload_stop_kg"])
        self.grades = drum_specs["radiation_grades"]
        self.manifest_db = drum_specs.get("waste_manifest_db", {})
        self.clearance_limit_bq_g: float = float(
            drum_specs.get("radiation_policy", {}).get("clearance_limit_bq_g", 0.1)
        )
        self.korad_dose_limit_msvh: float = float(
            drum_specs.get("radiation_policy", {}).get("korad_surface_dose_limit_msvh", 2.0)
        )
        self.surface_limit_bq_cm2: float = float(
            drum_specs.get("decon_booth", {}).get("surface_limit_bq_cm2", 4.0)
        )
        self.clean_batch_size: int = int(drum_specs["safety_rules"].get("clean_batch_size", 4))

        # Grade-dedicated 2x2 Clean pallet staging buffers (no grade mixing)
        self.clean_pallet_buffers: Dict[str, List[str]] = {"A": [], "B": [], "C": []}

        # Storage bay pallet slots: zone_id -> list[Optional[batch_label]]
        self.zone_slots: Dict[str, List[Optional[str]]] = {}
        for zone_id, zcfg in facility_zones["storage_zones"].items():
            cap = len(zcfg.get("floor_slot_markers_xy") or zcfg["slots_xy"])
            self.zone_slots[zone_id] = [None] * cap

        self.intake_interlock_active: bool = False

    def lookup_manifest_activity_bq_g(self, apriltag_id: int) -> Optional[float]:
        """Look up generator-submitted Cs-137 activity concentration (Bq/g) by AprilTag ID."""
        records = self.manifest_db.get("records", {})
        rec = records.get(apriltag_id)
        if rec is None:
            rec = records.get(str(apriltag_id))
        if rec is not None and "activity_bq_g" in rec:
            return float(rec["activity_bq_g"])

        defaults = self.manifest_db.get("default_activity_bq_g_by_grade", {})
        for grade in ("A", "B", "C"):
            id_range = self.grades[grade].get("apriltag_id_range")
            if id_range and int(id_range[0]) <= apriltag_id <= int(id_range[1]):
                if grade in defaults:
                    return float(defaults[grade])
        return None

    def classify_activity_grade(self, activity_bq_g: float) -> str:
        """Classify ILW(A)/LLW(B)/VLLW(C) strictly per NSSC Notice No. 2025-11 Cs-137 Bq/g."""
        if activity_bq_g < 0.0:
            return "OUT_OF_RANGE"
        if activity_bq_g < self.clearance_limit_bq_g:
            return "CLEARANCE"
        for grade in ("A", "B", "C"):
            g = self.grades[grade]
            lo = g.get("activity_bq_g_min")
            hi = g.get("activity_bq_g_max")
            if lo is None:
                continue
            lo_f = float(lo)
            if hi is None:
                if activity_bq_g >= lo_f:
                    return grade
            elif lo_f <= activity_bq_g < float(hi):
                return grade
        return "OUT_OF_RANGE"

    def classify_dose_grade(self, dose_msvh: float) -> str:
        """Fallback surface dose rate (mSv/h) grade mapping when manifest/activity is unavailable."""
        for grade in ("A", "B", "C"):
            g = self.grades[grade]
            if float(g["dose_msvh_min"]) <= dose_msvh <= float(g["dose_msvh_max"]):
                return grade
        return "OUT_OF_RANGE"

    def resolve_authoritative_grade(self, inp: InspectionInput) -> Tuple[str, str]:
        """Resolve authoritative grade: NSSC 2025-11 Bq/g (direct or AprilTag DB) -> fallback dose."""
        if inp.activity_bq_per_g is not None:
            return self.classify_activity_grade(inp.activity_bq_per_g), "ACTIVITY_DIRECT"
        if inp.apriltag_id is not None and inp.apriltag_id >= 0:
            activity = self.lookup_manifest_activity_bq_g(inp.apriltag_id)
            if activity is None:
                return "MANIFEST_NOT_FOUND", "APRILTAG_DB"
            return self.classify_activity_grade(activity), "APRILTAG_DB"
        return self.classify_dose_grade(inp.measured_dose_msvh), "DOSE_FALLBACK"

    def find_available_slot(self, lane: str, requested_grade: str) -> Tuple[Optional[str], int]:
        """Return (zone_id, slot_index) or (None, -1) if full."""
        if lane == "CLEAN":
            candidates = [requested_grade] if requested_grade in ("A", "B", "C") else []
        elif lane == "QUARANTINE":
            candidates = ["Q1", "Q2"]
        else:
            candidates = []

        for zone_id in candidates:
            slots = self.zone_slots.get(zone_id, [])
            for idx, occupant in enumerate(slots):
                if occupant is None:
                    return zone_id, idx
        return None, -1

    def reserve_slot(self, zone_id: str, slot_index: int, batch_tag: str) -> bool:
        if zone_id not in self.zone_slots:
            return False
        if not (0 <= slot_index < len(self.zone_slots[zone_id])):
            return False
        if self.zone_slots[zone_id][slot_index] is not None:
            return False
        self.zone_slots[zone_id][slot_index] = batch_tag
        self._refresh_global_interlock()
        return True

    def _refresh_global_interlock(self) -> None:
        all_full = all(all(s is not None for s in slots) for slots in self.zone_slots.values())
        if all_full:
            self.intake_interlock_active = True

    def evaluate(self, inp: InspectionInput, reserve: bool = True) -> EvaluationOutput:
        """Run deterministic full inspection + 2x2 Clean batching + SafetyGuard verification."""
        dose_grade, grade_source = self.resolve_authoritative_grade(inp)

        # 1. Hard overload safety stop
        if inp.measured_weight_kg > self.overload_stop_kg:
            self.intake_interlock_active = True
            check = self.guard.validate_sort_decision("SAFETY_STOP", "HOLD", "NONE", inp.measured_weight_kg)
            return EvaluationOutput(
                drum_id=inp.drum_id,
                result="SAFETY_STOP",
                fail_reasons=["OVERLOAD"],
                dose_grade=dose_grade,
                target_lane="HOLD",
                target_zone="NONE",
                safety_guard_approved=check.approved,
                decision_note=f"Overload {inp.measured_weight_kg:.1f}kg > {self.overload_stop_kg:.1f}kg",
            )

        # 2. Collect hard non-conformance reasons (requiring 320L overpack Quarantine — NEVER water-spray damaged/high-dose drums)
        reasons: List[str] = []
        warnings: List[str] = []
        needs_decon = (inp.defect_class == "drum_contaminated") or (
            inp.defect_class == "drum_normal" and float(inp.surface_bq_cm2) > self.surface_limit_bq_cm2
        )
        if inp.defect_class not in ("drum_normal", "drum_contaminated"):
            reasons.append(f"DEFECT:{inp.defect_class}")
        if inp.measured_weight_kg < self.weight_min_kg or inp.measured_weight_kg > self.weight_max_kg:
            reasons.append("WEIGHT_OOR")
        if inp.label_grade not in ("A", "B", "C"):
            reasons.append("LABEL_ERR")
        if inp.measured_dose_msvh < 0.0:
            reasons.append("DOSE_OOR")
        elif inp.measured_dose_msvh > self.korad_dose_limit_msvh:
            reasons.append("DOSE_EXCEEDS_2MSVH_LIMIT")

        if dose_grade == "MANIFEST_NOT_FOUND":
            reasons.append("MANIFEST_NOT_FOUND")
        elif dose_grade == "CLEARANCE":
            reasons.append("ACTIVITY_BELOW_CLEARANCE")
        elif dose_grade == "OUT_OF_RANGE":
            if "DOSE_EXCEEDS_2MSVH_LIMIT" not in reasons and "DOSE_OOR" not in reasons:
                reasons.append("DOSE_OOR")
        elif (
            "DOSE_EXCEEDS_2MSVH_LIMIT" not in reasons
            and inp.label_grade in ("A", "B", "C")
            and inp.label_grade != dose_grade
        ):
            # Authoritative grade (NSSC 2025-11 Bq/g DB or fallback dose) bidirectional reclassification
            warnings.append(f"LABEL_MISMATCH_RECLASSIFIED:{inp.label_grade}->{dose_grade}")

        # 2b. Surface contamination only (intact shell & <= 2.0 mSv/h) -> route via Diverter #2 to Enclosed Glass Decon Booth
        if len(reasons) == 0 and needs_decon:
            return EvaluationOutput(
                drum_id=inp.drum_id,
                result="DECON_REQUIRED",
                fail_reasons=["SURFACE_CONTAMINATED"] + warnings,
                dose_grade=dose_grade,
                target_lane="DECON_BOOTH",
                target_zone="DECON_BOOTH",
                pallet_slot_index=-1,
                target_slot_index=-1,
                dispatch_forklift_now=False,
                safety_guard_approved=True,
                decision_note=(
                    f"Intact shell & <= {self.korad_dose_limit_msvh:.1f} mSv/h with exterior surface contamination "
                    f"({inp.surface_bq_cm2:.1f} Bq/cm^2) -> route to Enclosed Glass Decon Booth "
                    f"(PASS <= {self.surface_limit_bq_cm2:.1f} -> Bay {dose_grade}, FAIL -> 320L Overpack)"
                ),
            )

        # 3. PASS / RECLASSIFIED_PASS -> stage onto measured dose_grade 2x2 Clean pallet
        if len(reasons) == 0:
            pass_result = "RECLASSIFIED_PASS" if warnings else "PASS"
            lane = "CLEAN"
            zone, bay_slot_idx = self.find_available_slot("CLEAN", dose_grade)
            if zone is None:
                return EvaluationOutput(
                    drum_id=inp.drum_id,
                    result=pass_result,
                    fail_reasons=warnings,
                    dose_grade=dose_grade,
                    target_lane="HOLD",
                    target_zone="NONE",
                    safety_guard_approved=True,
                    decision_note=f"Bay {dose_grade} full; holding normal intake.",
                )

            purity = self.guard.validate_pallet_grade_purity(zone, dose_grade)
            check = self.guard.validate_sort_decision(pass_result, lane, zone, inp.measured_weight_kg)
            if not (purity.approved and check.approved):
                return EvaluationOutput(
                    drum_id=inp.drum_id,
                    result="SAFETY_STOP",
                    fail_reasons=warnings + ["SAFETY_GUARD_REJECTED"],
                    dose_grade=dose_grade,
                    target_lane="HOLD",
                    target_zone="NONE",
                    safety_guard_approved=False,
                    decision_note=f"{purity.reason} | {check.reason}",
                )

            buf = self.clean_pallet_buffers[zone]
            pallet_slot = len(buf)
            if reserve:
                buf.append(inp.drum_id)

            reclass_prefix = f"[Reclassified {inp.label_grade}->{dose_grade}] " if warnings else ""
            if len(buf) >= self.clean_batch_size:
                batch_ids = list(buf)
                if reserve:
                    self.reserve_slot(zone, bay_slot_idx, ",".join(batch_ids))
                    self.clean_pallet_buffers[zone] = []
                return EvaluationOutput(
                    drum_id=inp.drum_id,
                    result=pass_result,
                    fail_reasons=warnings,
                    dose_grade=dose_grade,
                    target_lane=lane,
                    target_zone=zone,
                    pallet_slot_index=pallet_slot,
                    target_slot_index=bay_slot_idx,
                    dispatch_forklift_now=True,
                    batch_drum_ids=batch_ids,
                    safety_guard_approved=True,
                    decision_note=(
                        f"{reclass_prefix}2x2 pallet {zone} full ({len(batch_ids)} drums) "
                        f"-> dispatch Forklift to {zone}[{bay_slot_idx}]"
                    ),
                )

            return EvaluationOutput(
                drum_id=inp.drum_id,
                result=pass_result,
                fail_reasons=warnings,
                dose_grade=dose_grade,
                target_lane=lane,
                target_zone=zone,
                pallet_slot_index=pallet_slot,
                target_slot_index=-1,
                dispatch_forklift_now=False,
                batch_drum_ids=list(buf),
                safety_guard_approved=True,
                decision_note=(
                    f"{reclass_prefix}Staged on Clean pallet {zone} slot {pallet_slot} "
                    f"({len(buf)}/{self.clean_batch_size})"
                ),
            )

        # 4. FAIL -> immediate 1-drum overpack & Quarantine dispatch (Q1 primary, Q2 backup)
        lane = "QUARANTINE"
        zone, bay_slot_idx = self.find_available_slot("QUARANTINE", "Q")
        if zone is None:
            self.intake_interlock_active = True
            return EvaluationOutput(
                drum_id=inp.drum_id,
                result="SAFETY_STOP",
                fail_reasons=reasons + ["QUARANTINE_FULL"],
                dose_grade=dose_grade,
                target_lane="HOLD",
                target_zone="NONE",
                safety_guard_approved=True,
                decision_note="Q1 & Q2 both full; intake safety interlock activated.",
            )

        check = self.guard.validate_sort_decision("FAIL", lane, zone, inp.measured_weight_kg)
        if check.approved and reserve:
            self.reserve_slot(zone, bay_slot_idx, inp.drum_id)
        return EvaluationOutput(
            drum_id=inp.drum_id,
            result="FAIL",
            fail_reasons=reasons,
            dose_grade=dose_grade,
            target_lane=lane,
            target_zone=zone,
            pallet_slot_index=0,
            target_slot_index=bay_slot_idx,
            dispatch_forklift_now=True,
            batch_drum_ids=[inp.drum_id],
            safety_guard_approved=check.approved,
            decision_note=f"Immediate Quarantine dispatch -> {zone}[{bay_slot_idx}]",
        )
