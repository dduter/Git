"""Pluggable Conveyor Scanner Vision Pipeline (`fake` | `yolo` | `ros2`).

Bridges `Cam1_IntakeScanner` (overhead RGB camera at `scanner_xy = [2.20, 15.85]`) + radiation portal
sensors into `FacilityConveyorRouter.submit_scanner_signal(...)` and `DrumInspection`-compatible payloads.

Backends
--------
- ``fake`` (default): Zero-GPU structured fake-signal generator that emits realistic `ConveyorVisionVerdict`
  records (YOLO class label, confidence, defect class, radiation/surface telemetry) whenever a drum halts at
  `PE2_CAM1_SCANNER` (`AT_SCANNER_WAIT_SIGNAL`). Ready to swap to `yolo` or `ros2` via a single CLI flag.
- ``yolo``: Loads teammate's YOLOv8n weights (`isaacsim/vision/models/best.pt`, classes
  `{0: 'drum_intermediate', 1: 'drum_low'}`) lazily via `ultralytics.YOLO`, runs inference on the live
  `Cam1_IntakeScanner` RGB frame, and fuses optical classification with radiation/surface portal readings.
- ``ros2``: Passive external mode — waits for teammate's ROS 2 vision node on `/facility/scanner/verdict`
  (or `/vision/drum_inspection`) without generating local decisions.

Pure-Python & CPU import-safe: `ultralytics`, `pxr`, and `rclpy` are NEVER imported at module level.
"""

from __future__ import annotations

from dataclasses import dataclass
import hashlib
from pathlib import Path
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

VISION_DIR = Path(__file__).resolve().parent
DEFAULT_YOLO_MODEL_PATH = VISION_DIR / "models" / "best.pt"
VALID_BACKENDS = ("fake", "yolo", "opencv", "ros2")


def map_yolo_class_to_grade_and_defect(class_name: str) -> Tuple[Optional[str], Optional[str], bool]:
    """Map a YOLO detection class label to `(legal_grade, defect_class, is_damaged)`.

    Supports teammate's current 2-class `best.pt` (`drum_intermediate`, `drum_low`) as well as
    forward-compatible defect classes if later retrained (`drum_dented`, `drum_corroded`, `drum_leaking`, etc.).
    """
    c = str(class_name or "").strip().lower()
    if any(k in c for k in ("leak", "spill")):
        return (None, "drum_leaking", True)
    if any(k in c for k in ("dent", "corrod", "damag", "rust", "crush", "deform")):
        return (None, "drum_dented_corroded", True)
    if "label" in c and ("damag" in c or "miss" in c or "blur" in c):
        return (None, "drum_label_damaged", True)
    if any(k in c for k in ("intermediate", "ilw", "grade_a", "mid", "medium")):
        return ("A", "drum_normal", False)
    if any(k in c for k in ("low", "llw", "grade_b")):
        return ("B", "drum_normal", False)
    return (None, None, False)


def _dose_to_grade(dose_msvh: float) -> str:
    d = float(dose_msvh)
    if d > 2.0:
        return "OUT_OF_RANGE"
    if d >= 0.5:
        return "A"
    return "B"


@dataclass
class ConveyorVisionVerdict:
    drum_id: str
    legal_grade: str                     # "A" (ILW / drum_intermediate) | "B" (LLW / drum_low)
    yolo_class: str                      # "drum_intermediate" | "drum_low" | defect / fallback label
    yolo_confidence: float               # 0.0..1.0
    damaged: bool
    defect_class: str                    # "drum_normal" | "drum_dented_corroded" | "drum_leaking" | "drum_label_damaged"
    defect_confidence: float
    surface_bq_cm2: float
    dose_msvh: float
    source: str                          # "VISION_FAKE_SIGNAL" | "VISION_YOLO_BEST_PT" | "VISION_ROS2_EXTERNAL"
    bbox_xyxy: Optional[Tuple[float, float, float, float]] = None
    inference_ms: float = 0.0
    label_status: Optional[str] = None   # PASS | MISMATCH | UNREGISTERED | CODE_CONFLICT | RECHECK | RETAKE
    label_serial: Optional[str] = None
    label_kind: Optional[str] = None     # intermediate | low | recheck | unknown
    label_reason: str = ""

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
        pose_xy: Tuple[float, float] = (2.20, 15.85),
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
            "yolo_class": self.yolo_class,
            "yolo_confidence": round(float(self.yolo_confidence), 4),
            "source": self.source,
            "inference_ms": round(float(self.inference_ms), 2),
        }


class ConveyorVisionPipeline:
    """Signal-driven Conveyor Intake Vision Pipeline (`fake` default, `yolo` & `ros2` plug-and-play)."""

    def __init__(
        self,
        backend: str = "fake",
        *,
        model_path: Optional[Path] = None,
        conf_threshold: float = 0.25,
        imgsz: int = 640,
        model_loader: Optional[Callable[[Path], Any]] = None,
    ):
        b = str(backend).strip().lower()
        if b not in VALID_BACKENDS:
            raise ValueError(f"Unsupported vision backend {backend!r}; expected one of {VALID_BACKENDS}")
        self.backend: str = b
        self.model_path: Path = Path(model_path) if model_path is not None else DEFAULT_YOLO_MODEL_PATH
        self.conf_threshold: float = float(conf_threshold)
        self.imgsz: int = int(imgsz)
        self._model_loader = model_loader
        self._model: Any = None
        self._model_names: Dict[int, str] = {0: "drum_intermediate", 1: "drum_low"}
        self._label_templates: Any = None
        self.inspected_count: int = 0
        self.history: List[Dict[str, Any]] = []

    @property
    def requires_camera_frame(self) -> bool:
        return self.backend in ("yolo", "opencv")

    def _ensure_label_templates(self) -> Any:
        if self._label_templates is not None:
            return self._label_templates
        from .label_reader import Templates

        tex_dir = VISION_DIR / "textures"
        if not tex_dir.is_dir():
            tex_dir = VISION_DIR.parent / "scene" / "assets" / "drum_overpack_band" / "textures"
        self._label_templates = Templates(str(tex_dir))
        return self._label_templates

    def _run_label_reader(
        self, rgb_image: np.ndarray, label_db: Optional[Dict[str, str]] = None
    ) -> Optional[Dict[str, Any]]:
        from .label_reader import read_labels

        templates = self._ensure_label_templates()
        bgr = np.ascontiguousarray(rgb_image[:, :, :3][:, :, ::-1])
        results = read_labels(bgr, templates, label_db or {})
        if not results:
            return None
        return max(results, key=lambda r: (float(r.get("kind_score", 0.0)), float(r.get("label_px", 0.0))))

    def _ensure_yolo_model(self) -> Any:
        if self._model is not None:
            return self._model
        if self._model_loader is not None:
            self._model = self._model_loader(self.model_path)
        else:
            if not self.model_path.is_file():
                raise FileNotFoundError(f"YOLO model weights not found: {self.model_path}")
            try:
                from ultralytics import YOLO
            except ImportError as exc:
                raise RuntimeError(
                    "ultralytics is required for `--vision-backend yolo` "
                    "(use `--vision-backend fake` or `--vision-backend ros2` without ultralytics)"
                ) from exc
            self._model = YOLO(str(self.model_path))
        names = getattr(self._model, "names", None)
        if isinstance(names, dict) and names:
            self._model_names = {int(k): str(v) for k, v in names.items()}
        elif isinstance(names, (list, tuple)) and names:
            self._model_names = {i: str(v) for i, v in enumerate(names)}
        return self._model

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
        yolo_cls = "drum_intermediate" if grade == "A" else "drum_low"
        defect_cls = "drum_dented_corroded" if damaged else "drum_normal"
        conf = self._deterministic_conf(drum_id)
        return ConveyorVisionVerdict(
            drum_id=drum_id,
            legal_grade=grade,
            yolo_class=yolo_cls,
            yolo_confidence=conf,
            damaged=damaged,
            defect_class=defect_cls,
            defect_confidence=round(conf - 0.015, 4) if damaged else conf,
            surface_bq_cm2=surface,
            dose_msvh=dose,
            source="VISION_FAKE_SIGNAL",
            bbox_xyxy=(210.0, 120.0, 430.0, 360.0),
            inference_ms=0.2,
        )

    def _inspect_yolo(self, drum_spec: Any, rgb_image: Optional[np.ndarray]) -> ConveyorVisionVerdict:
        drum_id = str(getattr(drum_spec, "drum_id", "UNKNOWN"))
        spec_grade = "B" if str(getattr(drum_spec, "legal_grade", "A")).upper() == "B" else "A"
        spec_damaged = bool(getattr(drum_spec, "damaged", False))
        dose = float(getattr(drum_spec, "dose_msvh", 0.5))
        surface = float(getattr(drum_spec, "surface_bq_cm2", 0.3))

        if rgb_image is None or getattr(rgb_image, "size", 0) == 0:
            raise ValueError("YOLO vision backend requires a non-empty HxWx3 RGB numpy image")

        model = self._ensure_yolo_model()
        t0 = time.monotonic()
        results = model.predict(rgb_image, imgsz=self.imgsz, conf=self.conf_threshold, verbose=False)
        elapsed_ms = (time.monotonic() - t0) * 1000.0

        best_grade: Optional[str] = None
        best_grade_conf: float = 0.0
        best_grade_cls: str = ""
        best_bbox: Optional[Tuple[float, float, float, float]] = None

        detected_defect_cls: Optional[str] = None
        detected_defect_conf: float = 0.0
        detected_damaged: bool = False

        if results:
            r0 = results[0]
            boxes = getattr(r0, "boxes", None)
            names = getattr(r0, "names", None) or self._model_names
            if boxes is not None and len(boxes) > 0:
                confs = np.asarray(boxes.conf.cpu() if hasattr(boxes.conf, "cpu") else boxes.conf, dtype=float).ravel()
                clss = np.asarray(boxes.cls.cpu() if hasattr(boxes.cls, "cpu") else boxes.cls, dtype=int).ravel()
                xyxys = np.asarray(boxes.xyxy.cpu() if hasattr(boxes.xyxy, "cpu") else boxes.xyxy, dtype=float).reshape(-1, 4)
                for idx in range(len(confs)):
                    conf_i = float(confs[idx])
                    cls_id = int(clss[idx])
                    cls_name = str(names.get(cls_id, f"class_{cls_id}") if isinstance(names, dict) else names[cls_id])
                    mapped_grade, mapped_defect, is_dmg = map_yolo_class_to_grade_and_defect(cls_name)
                    if is_dmg and conf_i > detected_defect_conf:
                        detected_damaged = True
                        detected_defect_cls = mapped_defect or "drum_dented_corroded"
                        detected_defect_conf = conf_i
                    if mapped_grade is not None and conf_i > best_grade_conf:
                        best_grade = mapped_grade
                        best_grade_conf = conf_i
                        best_grade_cls = cls_name
                        best_bbox = tuple(round(float(v), 1) for v in xyxys[idx])

        final_grade = best_grade if best_grade is not None else spec_grade
        final_cls = best_grade_cls if best_grade is not None else "no_detection_fallback"
        final_conf = best_grade_conf if best_grade is not None else 0.0
        # Fuse optical defect detection with auxiliary exterior sensor / geometry state
        final_damaged = bool(detected_damaged or spec_damaged)
        if detected_damaged and detected_defect_cls:
            final_defect_cls = detected_defect_cls
            final_defect_conf = detected_defect_conf
        elif spec_damaged:
            final_defect_cls = "drum_dented_corroded"
            final_defect_conf = 0.90
        else:
            final_defect_cls = "drum_normal"
            final_defect_conf = final_conf

        return ConveyorVisionVerdict(
            drum_id=drum_id,
            legal_grade=final_grade,
            yolo_class=final_cls,
            yolo_confidence=round(float(final_conf), 4),
            damaged=final_damaged,
            defect_class=final_defect_cls,
            defect_confidence=round(float(final_defect_conf), 4),
            surface_bq_cm2=surface,
            dose_msvh=dose,
            source="VISION_YOLO_BEST_PT",
            bbox_xyxy=best_bbox,
            inference_ms=round(elapsed_ms, 2),
        )

    def _inspect_opencv(
        self,
        drum_spec: Any,
        rgb_image: Optional[np.ndarray],
        label_db: Optional[Dict[str, str]] = None,
    ) -> ConveyorVisionVerdict:
        drum_id = str(getattr(drum_spec, "drum_id", "UNKNOWN"))
        spec_grade = "B" if str(getattr(drum_spec, "legal_grade", "A")).upper() == "B" else "A"
        spec_damaged = bool(getattr(drum_spec, "damaged", False))
        dose = float(getattr(drum_spec, "dose_msvh", 0.5))
        surface = float(getattr(drum_spec, "surface_bq_cm2", 0.3))

        if rgb_image is None or getattr(rgb_image, "size", 0) == 0:
            raise ValueError("OpenCV vision backend requires a non-empty HxWx3 RGB numpy image")

        t0 = time.monotonic()
        res = self._run_label_reader(rgb_image, label_db=label_db)
        elapsed_ms = (time.monotonic() - t0) * 1000.0

        if res is None:
            return ConveyorVisionVerdict(
                drum_id=drum_id,
                legal_grade=spec_grade,
                yolo_class="no_label_detected",
                yolo_confidence=0.0,
                damaged=spec_damaged,
                defect_class="drum_dented_corroded" if spec_damaged else "drum_normal",
                defect_confidence=0.90 if spec_damaged else 0.0,
                surface_bq_cm2=surface,
                dose_msvh=dose,
                source="VISION_OPENCV_LABEL_READER",
                inference_ms=round(elapsed_ms, 2),
                label_status="RETAKE",
                label_reason="라벨 미검출",
            )

        status = str(res["status"])
        kind = str(res.get("kind") or "unknown")
        score = float(res.get("kind_score", 0.0))
        serial = res.get("serial")
        reason = str(res.get("reason", ""))
        bx, by, bw, bh = res.get("box", [0, 0, 0, 0])
        bbox = (float(bx), float(by), float(bx + bw), float(by + bh))

        if kind == "low":
            grade = "B"
            cls_name = "drum_low"
        elif kind == "intermediate":
            grade = "A"
            cls_name = "drum_intermediate"
        else:
            grade = spec_grade
            cls_name = "drum_recheck" if kind == "recheck" else "drum_label_unknown"

        label_bad = status in ("MISMATCH", "UNREGISTERED", "CODE_CONFLICT", "RECHECK")
        final_damaged = bool(spec_damaged or label_bad)
        defect_cls = "drum_label_damaged" if label_bad else ("drum_dented_corroded" if spec_damaged else "drum_normal")
        return ConveyorVisionVerdict(
            drum_id=drum_id,
            legal_grade=grade,
            yolo_class=cls_name,
            yolo_confidence=round(score, 4),
            damaged=final_damaged,
            defect_class=defect_cls,
            defect_confidence=round(score if label_bad else (0.90 if spec_damaged else score), 4),
            surface_bq_cm2=surface,
            dose_msvh=dose,
            source="VISION_OPENCV_LABEL_READER",
            bbox_xyxy=bbox,
            inference_ms=round(elapsed_ms, 2),
            label_status=status,
            label_serial=serial,
            label_kind=kind,
            label_reason=reason,
        )

    def inspect_drum(
        self,
        drum_spec: Any,
        *,
        rgb_image: Optional[np.ndarray] = None,
        label_db: Optional[Dict[str, str]] = None,
    ) -> Optional[ConveyorVisionVerdict]:
        """Inspect a drum halted at `Cam1_IntakeScanner`. Returns `None` in passive `ros2` mode."""
        if self.backend == "ros2":
            return None
        if self.backend == "fake":
            verdict = self._inspect_fake(drum_spec)
        elif self.backend == "opencv":
            verdict = self._inspect_opencv(drum_spec, rgb_image, label_db=label_db)
        else:
            verdict = self._inspect_yolo(drum_spec, rgb_image)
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
            "model_path": str(self.model_path),
            "model_exists": self.model_path.is_file(),
            "model_loaded": self._model is not None,
            "class_names": dict(self._model_names),
            "inspected_count": self.inspected_count,
            "last_verdict": self.history[-1] if self.history else None,
        }
