"""CV drum-label & radiation compliance inspector for Nova Carter storage patrol."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np


BAND_COLOR_TO_GRADE = {
    "red": "A",     # intermediate_level (ILW)
    "yellow": "B",  # low_level (LLW)
    "green": "C",   # very_low_level (VLLW)
}

GRADE_NAME_TO_CODE = {
    "intermediate_level": "A",
    "low_level": "B",
    "very_low_level": "C",
}


@dataclass(frozen=True)
class StorageInspectionResult:
    zone_id: str
    detected_grade: Optional[str]
    detected_band_color: Optional[str]
    misaligned: bool
    dose_msvh: float
    alert_type: str
    severity: str
    alarm_active: bool
    recommended_action: str
    summary: str


def _load_rgb_image(image_source: Any) -> Optional[np.ndarray]:
    """Load an RGB uint8 numpy array from a numpy array or file path."""
    if image_source is None:
        return None
    if isinstance(image_source, np.ndarray):
        if image_source.ndim == 3 and image_source.shape[2] >= 3:
            return image_source[..., :3]
        return None

    path = Path(str(image_source))
    if not path.is_file():
        return None

    try:
        import cv2  # type: ignore

        bgr = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if bgr is not None and bgr.ndim == 3:
            return bgr[:, :, ::-1]
    except Exception:
        pass

    try:
        from PIL import Image  # type: ignore

        with Image.open(path) as im:
            return np.asarray(im.convert("RGB"))
    except Exception:
        return None


def _check_mask_tilt_misaligned(mask: np.ndarray, *, max_tilt_deg: float = 15.0) -> bool:
    """Return True if the detected label region is tilted beyond `max_tilt_deg`."""
    ys, xs = np.nonzero(mask)
    if xs.size < 40:
        return False
    coords = np.column_stack((xs.astype(np.float64), ys.astype(np.float64)))
    coords -= coords.mean(axis=0)
    cov = np.cov(coords, rowvar=False)
    if cov.shape != (2, 2):
        return False
    eigvals, eigvecs = np.linalg.eigh(cov)
    # Only judge tilt when the label band is elongated (aspect ratio >= 2.0)
    if eigvals[0] <= 1e-6 or (eigvals[1] / eigvals[0]) < 4.0:
        return False
    major = eigvecs[:, 1]
    angle_deg = abs(math.degrees(math.atan2(major[1], major[0])))
    if angle_deg > 90.0:
        angle_deg = 180.0 - angle_deg
    return angle_deg > float(max_tilt_deg)


def detect_drum_label_from_image(
    image_source: Any,
    *,
    min_pixels: int = 30,
) -> Tuple[Optional[str], Optional[str], bool]:
    """Detect drum grade label (`A`/`B`/`C`), band color, and tilt misalignment from RGB image."""
    rgb = _load_rgb_image(image_source)
    if rgb is None or rgb.shape[0] < 16 or rgb.shape[1] < 16:
        return None, None, False

    arr = rgb.astype(np.float32)
    r, g, b = arr[..., 0], arr[..., 1], arr[..., 2]

    red_mask = (r > 130.0) & (r > g * 1.45) & (r > b * 1.45)
    yellow_mask = (r > 130.0) & (g > 120.0) & (b < 95.0) & (np.abs(r - g) < 70.0)
    green_mask = (g > 110.0) & (g > r * 1.30) & (g > b * 1.25)

    counts = {
        "red": int(red_mask.sum()),
        "yellow": int(yellow_mask.sum()),
        "green": int(green_mask.sum()),
    }
    best_color = max(counts, key=counts.get)
    if counts[best_color] < int(min_pixels):
        return None, None, False

    best_mask = {"red": red_mask, "yellow": yellow_mask, "green": green_mask}[best_color]
    misaligned = _check_mask_tilt_misaligned(best_mask)
    return BAND_COLOR_TO_GRADE[best_color], best_color, misaligned


def evaluate_storage_compliance(
    zone_id: str,
    *,
    detected_grade: Optional[str],
    detected_band_color: Optional[str],
    misaligned: bool,
    dose_msvh: float,
    facility_zones: Dict,
    drum_specs: Dict,
) -> StorageInspectionResult:
    """Evaluate CV drum-label + measured radiation dose against storage zone policy."""
    z_clean = str(zone_id).strip().upper()
    dose = float(dose_msvh)
    policy = drum_specs.get("radiation_policy", {})
    quarantine_limit = float(policy.get("korad_surface_dose_limit_msvh", 2.0))

    zone_cfg = facility_zones.get("storage_zones", {}).get(z_clean, {})
    zone_grade_name = str(zone_cfg.get("grade", "")).lower()
    expected_grade = GRADE_NAME_TO_CODE.get(zone_grade_name)
    is_quarantine_zone = "quarantine" in zone_grade_name or z_clean.startswith("Q")

    # 1. Surface dose exceeds KORAD non-exclusive limit in a clean bay -> Quarantine relocation
    if not is_quarantine_zone and dose > quarantine_limit:
        return StorageInspectionResult(
            zone_id=z_clean,
            detected_grade=detected_grade,
            detected_band_color=detected_band_color,
            misaligned=misaligned,
            dose_msvh=dose,
            alert_type="QUARANTINE_TRANSFER_REQUIRED",
            severity="HIGH",
            alarm_active=True,
            recommended_action="RELOCATE_TO_QUARANTINE",
            summary=(
                f"Bay {z_clean}: dose {dose:.2f} mSv/h > {quarantine_limit:.1f} mSv/h "
                f"(label={detected_band_color or 'unknown'}) -> 320L overpack & Quarantine transfer required"
            ),
        )

    # 2. Drum tilt / stacking misalignment detected by CV
    if misaligned:
        return StorageInspectionResult(
            zone_id=z_clean,
            detected_grade=detected_grade,
            detected_band_color=detected_band_color,
            misaligned=True,
            dose_msvh=dose,
            alert_type="MISALIGNED_LOAD",
            severity="HIGH",
            alarm_active=True,
            recommended_action="CHECK_LOAD_ALIGNMENT",
            summary=(
                f"Bay {z_clean}: tilted/misaligned drum label ({detected_band_color or 'unknown'}) "
                f"at {dose:.2f} mSv/h -> inspect pallet stacking"
            ),
        )

    # 3. Grade mismatch between CV label (or dose range) and assigned storage bay
    if expected_grade is not None and detected_grade is not None and detected_grade != expected_grade:
        if detected_grade == "A":
            action = "RELOCATE_TO_BAY_A"
            sev = "HIGH"
        elif detected_grade == "B":
            action = "RELOCATE_TO_BAY_B"
            sev = "MEDIUM"
        else:
            action = "RELOCATE_TO_BAY_C"
            sev = "LOW"
        return StorageInspectionResult(
            zone_id=z_clean,
            detected_grade=detected_grade,
            detected_band_color=detected_band_color,
            misaligned=False,
            dose_msvh=dose,
            alert_type="GRADE_MISMATCH",
            severity=sev,
            alarm_active=True,
            recommended_action=action,
            summary=(
                f"Bay {z_clean} (expected {expected_grade}): detected grade {detected_grade} "
                f"({detected_band_color} label, {dose:.2f} mSv/h) -> {action}"
            ),
        )

    # Fallback: dose in Bay B (low_level) already matches ILW (>= 0.5 mSv/h) even if label unreadable
    grades_cfg = drum_specs.get("radiation_grades", {})
    ilw_min = float(grades_cfg.get("A", {}).get("dose_msvh_min", 0.5))
    if expected_grade == "B" and dose >= ilw_min:
        return StorageInspectionResult(
            zone_id=z_clean,
            detected_grade=detected_grade,
            detected_band_color=detected_band_color,
            misaligned=False,
            dose_msvh=dose,
            alert_type="GRADE_MISMATCH",
            severity="HIGH",
            alarm_active=True,
            recommended_action="RELOCATE_TO_BAY_A",
            summary=f"Bay {z_clean} (low_level): dose {dose:.2f} mSv/h >= {ilw_min:.2f} mSv/h -> RELOCATE_TO_BAY_A",
        )

    return StorageInspectionResult(
        zone_id=z_clean,
        detected_grade=detected_grade,
        detected_band_color=detected_band_color,
        misaligned=False,
        dose_msvh=dose,
        alert_type="",
        severity="LOW",
        alarm_active=False,
        recommended_action="",
        summary=f"Bay {z_clean}: storage OK (grade={detected_grade or 'unverified'}, dose={dose:.2f} mSv/h)",
    )


def inspect_storage_snapshot(
    image_source: Any,
    zone_id: str,
    dose_msvh: float,
    facility_zones: Dict,
    drum_specs: Dict,
) -> StorageInspectionResult:
    """Run CV drum-label inspection on a snapshot and evaluate storage compliance."""
    grade, color, misaligned = detect_drum_label_from_image(image_source)
    return evaluate_storage_compliance(
        zone_id,
        detected_grade=grade,
        detected_band_color=color,
        misaligned=misaligned,
        dose_msvh=dose_msvh,
        facility_zones=facility_zones,
        drum_specs=drum_specs,
    )
