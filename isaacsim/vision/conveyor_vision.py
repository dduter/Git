"""Pluggable Conveyor Scanner Vision Pipeline (`fake` | `ros2`).

Bridges `Cam1_IntakeScanner` (overhead RGB camera at `scanner_xy = [2.20, 15.85]`) + radiation portal
sensors into `FacilityConveyorRouter.submit_scanner_signal(...)` and `DrumInspection`-compatible payloads.

Backends
--------
- ``fake`` (default): Zero-GPU structured fake-signal generator that emits realistic `ConveyorVisionVerdict`
  records (drum kind class, confidence, defect class, radiation/surface telemetry) whenever a drum halts at
  `PE2_CAM1_SCANNER` (`AT_SCANNER_WAIT_SIGNAL`). Ready to swap to `ros2` via a single CLI flag.
- ``ros2``: Passive external mode — waits for teammate's ROS 2 vision node on `/facility/scanner/verdict`
  (or `/vision/drum_inspection`) without generating local decisions.

The YOLO backend (`best.pt` + ultralytics) was removed in rokey_b1: on the intake line the drum kind comes from the
OpenCV label reader (`ros2_ws/src/drum_vision`).

Pure-Python & CPU import-safe: `pxr` and `rclpy` are NEVER imported at module level.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

VALID_BACKENDS = ("fake", "ros2")


def _dose_to_grade(dose_msvh: float) -> str:
    d = float(dose_msvh)
    if d > 2.0:
        return "OUT_OF_RANGE"
    if d >= 0.5:
        return "B"
    return "A"


@dataclass
class ConveyorVisionVerdict:
    drum_id: str
    legal_grade: str                     # "A" (LLW / drum_low) | "B" (ILW / drum_intermediate)
    kind_class: str                      # "drum_intermediate" | "drum_low"
    kind_confidence: float               # 0.0..1.0
    damaged: bool
    defect_class: str                    # "drum_normal" | "drum_dented_corroded" | "drum_leaking" | "drum_label_damaged"
    defect_confidence: float
    surface_bq_cm2: float
    dose_msvh: float
    source: str                          # "VISION_FAKE_SIGNAL" | "VISION_ROS2_EXTERNAL"
    bbox_xyxy: Optional[Tuple[float, float, float, float]] = None
    inference_ms: float = 0.0

    def to_scanner_signal_dict(self) -> Dict[str, Any]:
        """Return kwargs directly consumable by `FacilityConveyorRouter.submit_scanner_signal(...)`."""
        return {
            "drum_id": self.drum_id,
            "legal_grade": self.legal_grade,
            "dose_msvh": round(float(self.dose_msvh), 3),
            "surface_bq_cm2": round(float(self.surface_bq_cm2), 3),
            "damaged": bool(self.damaged),
            "source": self.source,
        }

    def to_drum_inspection_dict(
        self,
        *,
        pose_xy: Tuple[float, float] = (2.20, 20.00),
        pose_z: float = 0.72,
        mass_kg: float = 240.0,
        apriltag_id: int = -1,
    ) -> Dict[str, Any]:
        """Return a dict matching every field of `nuclear_interfaces/msg/DrumInspection.msg`."""
        return {
            "drum_id": self.drum_id,
            "defect_class": self.defect_class,
            "defect_confidence": round(float(self.defect_confidence), 4),
            "label_grade": self.legal_grade,
            "apriltag_id": int(apriltag_id),
            "measured_weight_kg": round(float(mass_kg), 2),
            "measured_dose_msvh": round(float(self.dose_msvh), 3),
            "dose_grade": _dose_to_grade(self.dose_msvh),
            "pose_world": {
                "x": round(float(pose_xy[0]), 3),
                "y": round(float(pose_xy[1]), 3),
                "z": round(float(pose_z), 3),
            },
            "yaw_rad": 0.0,
            "kind_class": self.kind_class,
            "kind_confidence": round(float(self.kind_confidence), 4),
            "source": self.source,
            "inference_ms": round(float(self.inference_ms), 2),
        }


class ConveyorVisionPipeline:
    """Signal-driven Conveyor Intake Vision Pipeline (`fake` default, `ros2` plug-and-play)."""

    def __init__(self, backend: str = "fake"):
        b = str(backend).strip().lower()
        if b not in VALID_BACKENDS:
            raise ValueError(f"Unsupported vision backend {backend!r}; expected one of {VALID_BACKENDS}")
        self.backend: str = b
        self.inspected_count: int = 0
        self.history: List[Dict[str, Any]] = []

    @property
    def requires_camera_frame(self) -> bool:
        return False                     # fake 는 드럼 사양에서, ros2 는 외부 노드에서 판정 (카메라 영상을 읽지 않음)

    @staticmethod
    def _deterministic_conf(drum_id: str, lo: float = 0.91, hi: float = 0.98) -> float:
        digest = hashlib.sha1(drum_id.encode("utf-8")).digest()
        frac = int.from_bytes(digest[:2], "big") / 65535.0
        return round(lo + (hi - lo) * frac, 4)

    def _inspect_fake(self, drum_spec: Any) -> ConveyorVisionVerdict:
        drum_id = str(getattr(drum_spec, "drum_id", "UNKNOWN"))
        grade = "B" if str(getattr(drum_spec, "legal_grade", "A")).upper() == "B" else "A"
        damaged = bool(getattr(drum_spec, "damaged", False))
        dose = float(getattr(drum_spec, "dose_msvh", 0.5))
        surface = float(getattr(drum_spec, "surface_bq_cm2", 0.3))
        kind_cls = "drum_low" if grade == "A" else "drum_intermediate"
        defect_cls = "drum_dented_corroded" if damaged else "drum_normal"
        conf = self._deterministic_conf(drum_id)
        return ConveyorVisionVerdict(
            drum_id=drum_id,
            legal_grade=grade,
            kind_class=kind_cls,
            kind_confidence=conf,
            damaged=damaged,
            defect_class=defect_cls,
            defect_confidence=round(conf - 0.015, 4) if damaged else conf,
            surface_bq_cm2=surface,
            dose_msvh=dose,
            source="VISION_FAKE_SIGNAL",
            bbox_xyxy=(210.0, 120.0, 430.0, 360.0),
            inference_ms=0.2,
        )

    def inspect_drum(
        self,
        drum_spec: Any,
        *,
        rgb_image: Optional[np.ndarray] = None,
    ) -> Optional[ConveyorVisionVerdict]:
        """Inspect a drum halted at `Cam1_IntakeScanner`. Returns `None` in passive `ros2` mode."""
        if self.backend == "ros2":
            return None
        verdict = self._inspect_fake(drum_spec)
        self.inspected_count += 1
        self.history.append(verdict.to_drum_inspection_dict(mass_kg=float(getattr(drum_spec, "mass_kg", 240.0))))
        return verdict

    @staticmethod
    def parse_external_verdict(payload: Dict[str, Any]) -> Dict[str, Any]:
        """Normalize either `/facility/scanner/verdict` JSON or a `DrumInspection`-shaped dict."""
        grade = payload.get("legal_grade") or payload.get("label_grade")
        if grade is not None:
            grade = str(grade).upper()
            if grade not in ("A", "B"):
                grade = None
        defect_cls = str(payload.get("defect_class", "")).strip().lower()
        damaged = payload.get("damaged")
        if damaged is None and defect_cls:
            damaged = defect_cls not in ("", "drum_normal", "normal", "ok")
        dose = payload.get("dose_msvh", payload.get("measured_dose_msvh"))
        surface = payload.get("surface_bq_cm2")
        return {
            "drum_id": payload.get("drum_id"),
            "legal_grade": grade,
            "dose_msvh": float(dose) if dose is not None else None,
            "surface_bq_cm2": float(surface) if surface is not None else None,
            "damaged": bool(damaged) if damaged is not None else None,
            "source": str(payload.get("source", "VISION_ROS2_EXTERNAL")),
        }

    def get_status_dict(self) -> Dict[str, Any]:
        return {
            "backend": self.backend,
            "inspected_count": self.inspected_count,
            "last_verdict": self.history[-1] if self.history else None,
        }
