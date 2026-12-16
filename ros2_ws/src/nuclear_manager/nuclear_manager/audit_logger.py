"""KORAD-style drum lifecycle audit trail (JSONL + CSV) & ALARA dose-saved calculator."""

from __future__ import annotations

import csv
import json
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional

from nuclear_manager.rule_validator import EvaluationOutput, InspectionInput


class AuditLogger:
    """Appends immutable per-drum inspection records and tracks ALARA dose avoided."""

    # Conservative manual exposure duration per task (hours) for ALARA comparison
    MANUAL_INSPECT_HOURS = 0.05   # ~3 min manual close-up visual/label check
    MANUAL_REPACK_HOURS = 0.25    # ~15 min manual overpack/repackaging exposure

    def __init__(self, log_dir: Path):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.jsonl_path = self.log_dir / "drum_audit_log.jsonl"
        self.csv_path = self.log_dir / "drum_audit_log.csv"
        self.total_human_dose_saved_msv: float = 0.0

        if not self.csv_path.exists():
            with self.csv_path.open("w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                writer.writerow([
                    "timestamp_utc",
                    "drum_id",
                    "defect_class",
                    "label_grade",
                    "dose_grade",
                    "measured_weight_kg",
                    "measured_dose_msvh",
                    "result",
                    "fail_reasons",
                    "target_lane",
                    "target_zone",
                    "target_slot_index",
                    "human_dose_saved_msv",
                ])

    def record(self, inp: InspectionInput, out: EvaluationOutput) -> float:
        """Log inspection decision and return estimated manual human dose avoided (mSv)."""
        hours = self.MANUAL_INSPECT_HOURS + (self.MANUAL_REPACK_HOURS if out.result == "FAIL" else 0.0)
        dose_saved_msv = round(max(0.0, inp.measured_dose_msvh) * hours, 5)
        self.total_human_dose_saved_msv = round(self.total_human_dose_saved_msv + dose_saved_msv, 5)

        ts = datetime.now(timezone.utc).isoformat()
        entry = {
            "timestamp_utc": ts,
            "drum_id": inp.drum_id,
            "defect_class": inp.defect_class,
            "label_grade": inp.label_grade,
            "dose_grade": out.dose_grade,
            "measured_weight_kg": inp.measured_weight_kg,
            "measured_dose_msvh": inp.measured_dose_msvh,
            "result": out.result,
            "fail_reasons": out.fail_reasons,
            "target_lane": out.target_lane,
            "target_zone": out.target_zone,
            "target_slot_index": out.target_slot_index,
            "safety_guard_approved": out.safety_guard_approved,
            "human_dose_saved_msv": dose_saved_msv,
            "decision_note": out.decision_note,
        }

        with self.jsonl_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")

        with self.csv_path.open("a", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                ts,
                inp.drum_id,
                inp.defect_class,
                inp.label_grade,
                out.dose_grade,
                inp.measured_weight_kg,
                inp.measured_dose_msvh,
                out.result,
                "|".join(out.fail_reasons),
                out.target_lane,
                out.target_zone,
                out.target_slot_index,
                dose_saved_msv,
            ])

        return dose_saved_msv
