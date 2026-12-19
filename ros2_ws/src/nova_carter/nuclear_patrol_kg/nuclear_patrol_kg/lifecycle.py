"""다중 공정(반입 DB · 지게차 이송 · 순찰 KG) 생애주기 교차 분석 및 모순 검출 엔진.

`nuclear_fleet_nav` 를 수정하지 않고 독립 모듈로 동작합니다 (순수 Python + sqlite3).
- 입력: `drums.db` (`drums`, `inspections`, `pallets`, `overpacks`, 선택 `drum_history`) + `patrol_log_dir`
  (`snapshots/pallet_inspection/inspections.jsonl`, `patrol_kg_decisions.jsonl`, `patrol_kg.sqlite`).
- 4대 생애주기 모순 규칙:
  1. `DOSE_DRIFT` / `GRADE_MISMATCH`: 반입 시점 선량(`drums.radrate`) ↔ 순찰 회차별 실측 선량 대조
     (보관 중 선량 급증 추세 및 저준위/중준위 구역 한도 이탈 조기 탐지).
  2. `LOCATION_MISMATCH` / `IN_PROGRESS_MOVE`: 반입·지게차 DB 배치 ↔ 순찰 관측 팔레트 대조 및
     미완료 이송(`location=None` / 지연)과 실제 위치 모순 분리, 재점검(`RECHECK → RESOLVED`) 해소 추적.
  3. `LABEL_DEGRADATION`: 반입 검사 `PASS` ↔ 순찰 `CODE_CONFLICT`·미판독·다중 재촬영 대조로
     이송·보관 중 라벨 훼손/가림 원인 분리.
  4. `SLOT_RECURRING_DEFECT`: 동일 구역/촬영면에서 드럼이 바뀌거나 여러 회차에 걸쳐 반복 실패·재촬영이
     누적되면 개별 드럼이 아닌 시설·조명·정렬 결함으로 구역 단위 집계.
- 출력: 드럼별·구역별 원장, 모순 목록, 정량 검증 지표(`metrics`), Cytoscape.js 그래프 요소(`graph_elements`).
"""

from __future__ import annotations

from collections import defaultdict
import json
from pathlib import Path
import re
import sqlite3
from typing import Any, Dict, Iterable, List, Optional, Tuple

_SLOT_RE = re.compile(r"^([A-Z]\d?)-(\d+)(?:-(\d+))?$")

GRADE_LIMIT_MSVH = {
    "low": 0.50,
    "low_level": 0.50,
    "intermediate": 2.00,
    "intermediate_level": 2.00,
    "high": 2.00,
}

DOSE_DRIFT_HIGH_DELTA = 0.35
DOSE_DRIFT_HIGH_RATIO = 1.80
DOSE_DRIFT_WARN_DELTA = 0.20
DOSE_TREND_MIN_DELTA = 0.05
DOSE_RISING_TREND_DELTA = 0.12
DOSE_RISING_TREND_RATIO = 1.35


def compute_dose_trend(
    intake_dose_msvh: Optional[float],
    series_obs: List[Dict[str, Any]],
    *,
    include_intake: bool = True,
) -> Dict[str, Any]:
    """반입 선량과 순찰 회차별 실측 선량 시계열로부터 추세 지표를 계산합니다."""
    points: List[float] = []
    if include_intake and intake_dose_msvh is not None:
        points.append(float(intake_dose_msvh))
    for o in series_obs:
        val = o.get("dose_msvh")
        if val is not None:
            points.append(float(val))

    if not points:
        return {
            "sample_count": 0,
            "direction": "INSUFFICIENT",
            "baseline_msvh": None,
            "latest_msvh": None,
            "peak_msvh": None,
            "delta_msvh": None,
            "ratio": None,
            "slope_msvh_per_step": None,
            "monotonic_rising": False,
        }

    baseline = round(points[0], 3)
    latest = round(points[-1], 3)
    peak = round(max(points), 3)
    if len(points) < 2:
        return {
            "sample_count": 1,
            "direction": "INSUFFICIENT",
            "baseline_msvh": baseline,
            "latest_msvh": latest,
            "peak_msvh": peak,
            "delta_msvh": 0.0,
            "ratio": 1.0 if baseline > 0 else None,
            "slope_msvh_per_step": 0.0,
            "monotonic_rising": False,
        }

    delta = round(latest - baseline, 3)
    ratio = round(latest / baseline, 2) if baseline > 0 else None
    n = len(points)
    mean_x = (n - 1) / 2.0
    mean_y = sum(points) / n
    denom = sum((i - mean_x) ** 2 for i in range(n))
    slope = round(
        sum((i - mean_x) * (y - mean_y) for i, y in enumerate(points)) / denom,
        4,
    ) if denom > 0 else 0.0
    monotonic_rising = bool(
        n >= 3
        and all(points[i] >= points[i - 1] for i in range(1, n))
        and points[-1] > points[0]
    )
    if delta >= DOSE_TREND_MIN_DELTA or slope >= 0.03:
        direction = "RISING"
    elif delta <= -DOSE_TREND_MIN_DELTA or slope <= -0.03:
        direction = "FALLING"
    else:
        direction = "STABLE"

    return {
        "sample_count": n,
        "direction": direction,
        "baseline_msvh": baseline,
        "latest_msvh": latest,
        "peak_msvh": peak,
        "delta_msvh": delta,
        "ratio": ratio,
        "slope_msvh_per_step": slope,
        "monotonic_rising": monotonic_rising,
    }


def normalize_location_id(raw: Optional[str]) -> Optional[str]:
    """`A-1`, `A-1-2`, `Q1-1`, `A1`, `Q2_1` 등을 표준 위치/팔레트 ID(`A1`, `Q1_1`)로 정규화합니다."""
    if not raw:
        return None
    text = str(raw).strip().upper()
    if not text:
        return None
    m = _SLOT_RE.match(text)
    if m:
        zone, slot = m.group(1), m.group(2)
        return f"{zone}_{slot}" if zone.startswith("Q") else f"{zone}{slot}"
    return text


def extract_zone(loc_or_view: Optional[str]) -> Optional[str]:
    """`A1_FRONT`, `A-1`, `Q2_1`, `B1` 등에서 구역 ID(`A`, `B`, `Q1`, `Q2`)를 추출합니다."""
    if not loc_or_view:
        return None
    text = str(loc_or_view).strip().upper()
    if not text:
        return None
    for prefix in ("Q1", "Q2"):
        if text.startswith(prefix):
            return prefix
    if text[0] in ("A", "B"):
        return text[0]
    return None


def _read_jsonl(path: Path) -> List[Dict[str, Any]]:
    if not path.is_file():
        return []
    rows: List[Dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            text = line.strip()
            if not text:
                continue
            try:
                item = json.loads(text)
                if isinstance(item, dict):
                    rows.append(item)
            except json.JSONDecodeError:
                continue
    return rows


def load_drums_db_snapshot(db_path: Optional[Path | str]) -> Dict[str, Any]:
    """`drums.db` 에서 드럼·검사·팔레트·오버팩·`drum_history` 스냅샷을 안전하게 읽습니다."""
    empty: Dict[str, Any] = {
        "available": False,
        "drums": {},
        "inspections": defaultdict(list),
        "history": defaultdict(list),
    }
    if db_path is None:
        return empty
    path = Path(db_path)
    if not path.is_file() or path.stat().st_size == 0:
        return empty

    con = sqlite3.connect(path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        tables = {
            row[0]
            for row in con.execute("SELECT name FROM sqlite_master WHERE type='table'")
        }
        if not {"drums", "pallets", "overpacks", "inspections"}.issubset(tables):
            return empty

        drums: Dict[str, Dict[str, Any]] = {}
        for r in con.execute(
            """
            SELECT d.serial, d.level, d.date, d.radrate, d.pallet, d.overpack,
                   p.location AS pallet_location, p.time AS pallet_time,
                   o.location AS overpack_location, o.time AS overpack_time, o.reason AS overpack_reason
            FROM drums d
            LEFT JOIN pallets p ON d.pallet = p.pallet
            LEFT JOIN overpacks o ON d.overpack = o.overpack
            ORDER BY d.serial
            """
        ):
            ser = str(r["serial"])
            if r["pallet"] is not None:
                raw_loc = r["pallet_location"]
                container = f"팔레트 {r['pallet']}"
                container_kind = "pallet"
                container_time = r["pallet_time"] or r["date"]
            elif r["overpack"] is not None:
                raw_loc = r["overpack_location"]
                container = f"오버팩 {r['overpack']}"
                container_kind = "overpack"
                container_time = r["overpack_time"] or r["date"]
            else:
                raw_loc = None
                container = "미처리"
                container_kind = "none"
                container_time = r["date"]
            drums[ser] = {
                "serial": ser,
                "level": r["level"],
                "date": r["date"],
                "radrate_msvh": float(r["radrate"]) if r["radrate"] is not None else None,
                "pallet": r["pallet"],
                "overpack": r["overpack"],
                "overpack_reason": r["overpack_reason"],
                "container": container,
                "container_kind": container_kind,
                "db_location": raw_loc,
                "normalized_location": normalize_location_id(raw_loc),
                "zone": extract_zone(raw_loc),
                "container_time": container_time,
                "move_in_progress": bool((r["pallet"] is not None or r["overpack"] is not None) and not raw_loc),
            }

        inspections: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
        for r in con.execute(
            "SELECT id, time, serial, level, result, defect, route FROM inspections ORDER BY id ASC"
        ):
            ser = str(r["serial"] or "").strip()
            if ser:
                inspections[ser].append(dict(r))

        history: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
        if "drum_history" in tables:
            for r in con.execute(
                """
                SELECT id, occurred_at, serial, stage, source, level, location,
                       container, dose_msvh, label_status, defect, route, detail_json
                FROM drum_history
                ORDER BY occurred_at ASC, id ASC
                """
            ):
                item = dict(r)
                try:
                    item["detail"] = json.loads(item.pop("detail_json") or "{}")
                except Exception:
                    item["detail"] = {}
                history[str(item["serial"])].append(item)
        else:
            # drum_history 미생성 구형 DB 도 기본 타임라인 구성
            for ser, d in drums.items():
                for insp in inspections.get(ser, ()):
                    history[ser].append(
                        {
                            "occurred_at": insp.get("time") or d.get("date") or "",
                            "serial": ser,
                            "stage": "INTAKE_GATED",
                            "source": "drums_db",
                            "level": insp.get("level") or d.get("level"),
                            "location": None,
                            "container": None,
                            "dose_msvh": d.get("radrate_msvh"),
                            "label_status": insp.get("result"),
                            "defect": insp.get("defect"),
                            "route": insp.get("route"),
                            "detail": {},
                        }
                    )
                if d["container_kind"] != "none":
                    history[ser].append(
                        {
                            "occurred_at": d.get("container_time") or d.get("date") or "",
                            "serial": ser,
                            "stage": "STORAGE_STORED" if d["db_location"] else (
                                "OVERPACKED" if d["container_kind"] == "overpack" else "PALLETIZED"
                            ),
                            "source": "drums_db",
                            "level": d.get("level"),
                            "location": d.get("db_location"),
                            "container": d.get("container"),
                            "dose_msvh": d.get("radrate_msvh"),
                            "label_status": None,
                            "defect": d.get("overpack_reason"),
                            "route": None,
                            "detail": {},
                        }
                    )
        return {
            "available": True,
            "drums": drums,
            "inspections": inspections,
            "history": history,
        }
    finally:
        con.close()


def _extract_patrol_observations(patrol_log_dir: Optional[Path | str]) -> Dict[str, Any]:
    """순찰 로그(`inspections.jsonl`, `patrol_kg_decisions.jsonl`, `patrol_kg.sqlite`)를 통합 파싱합니다."""
    empty = {
        "available": False,
        "inspections": [],
        "decisions": [],
        "kg_runs": [],
        "drum_observations": defaultdict(list),
        "viewpoint_events": defaultdict(list),
    }
    if patrol_log_dir is None:
        return empty
    base = Path(patrol_log_dir)
    if not base.exists():
        return empty

    insp_path = base / "snapshots" / "pallet_inspection" / "inspections.jsonl"
    dec_path = base / "patrol_kg_decisions.jsonl"
    inspections = _read_jsonl(insp_path)
    decisions = _read_jsonl(dec_path)

    drum_obs: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    view_events: Dict[str, List[Dict[str, Any]]] = defaultdict(list)

    # 1) inspections.jsonl 기반 상세 관측 (선량, localized_drum, label reads, photos, retakes)
    for idx, ev in enumerate(inspections):
        vid = str(ev.get("viewpoint") or ev.get("vid") or "")
        zone = str(ev.get("zone") or extract_zone(vid) or "")
        pallet = vid.split("_", 1)[0] if "_" in vid else vid
        run_id = str(ev.get("run") or f"INSPECT_{idx + 1}")
        ts = ev.get("timestamp_utc") or ev.get("timestamp") or f"seq/{idx + 1}"
        photos = [str(p) for p in (ev.get("photos") or []) if p]
        status = str(ev.get("status") or "UNKNOWN")
        problems = [str(p) for p in (ev.get("problems") or [])]
        dose = ev.get("dose") if isinstance(ev.get("dose"), dict) else {}
        localized = dose.get("localized_drum") if isinstance(dose.get("localized_drum"), dict) else None
        results = [r for r in (ev.get("results") or []) if isinstance(r, dict)]
        missing = [str(s) for s in (ev.get("missing") or []) if s]
        docking = ev.get("docking") if isinstance(ev.get("docking"), dict) else {}
        revisited = bool(ev.get("revisited"))

        retake_count = sum(1 for r in results if r.get("status") == "RETAKE")
        conflict_serials = {
            str(r["serial"]) for r in results
            if r.get("serial") and r.get("status") in ("CODE_CONFLICT", "MISMATCH", "UNREGISTERED")
        }
        pass_reads_by_serial: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
        for r in results:
            if r.get("serial") and r.get("status") == "PASS":
                pass_reads_by_serial[str(r["serial"])].append(r)

        view_events[vid].append(
            {
                "index": idx + 1,
                "run": run_id,
                "timestamp": ts,
                "viewpoint": vid,
                "zone": zone,
                "pallet": pallet,
                "status": status,
                "expected": int(ev.get("expected") or 0),
                "confirmed": int(ev.get("confirmed") or 0),
                "missing": missing,
                "problems": problems,
                "photo_count": len(photos),
                "photos": photos,
                "retake_count": retake_count,
                "revisited": revisited,
                "docking_ok": docking.get("ok") is not False,
                "surface_dose_msvh": dose.get("estimated_surface_dose_msvh"),
                "zone_limit_msvh": dose.get("zone_limit_msvh"),
                "alert_type": dose.get("alert_type") or "",
                "localized_serial": str(localized["serial"]) if localized and localized.get("serial") else None,
                "localized_dose_msvh": localized.get("estimated_surface_dose_msvh") if localized else None,
            }
        )

        # 관측된 드럼별 기록
        involved = set(pass_reads_by_serial.keys()) | set(missing) | conflict_serials
        if localized and localized.get("serial"):
            involved.add(str(localized["serial"]))
        for ser in sorted(involved):
            reads = pass_reads_by_serial.get(ser, [])
            is_localized = bool(localized and str(localized.get("serial")) == ser)
            # 드럼 단위 추정 선량: localized_drum 우선, 아니면 해당 단/면 추정 표면선량
            drum_dose = None
            dose_basis = None
            if is_localized and localized.get("estimated_surface_dose_msvh") is not None:
                drum_dose = float(localized["estimated_surface_dose_msvh"])
                dose_basis = "localized_drum"
            elif dose.get("estimated_surface_dose_msvh") is not None:
                drum_dose = float(dose["estimated_surface_dose_msvh"])
                dose_basis = "view_surface"

            label_px_vals = [float(r["label_px"]) for r in reads if r.get("label_px") is not None]
            drum_obs[ser].append(
                {
                    "seq": idx + 1,
                    "run": run_id,
                    "timestamp": ts,
                    "viewpoint": vid,
                    "zone": zone,
                    "pallet": pallet,
                    "inspection_status": status,
                    "read_ok": ser in pass_reads_by_serial,
                    "missing": ser in missing,
                    "code_conflict": ser in conflict_serials,
                    "retake_count": retake_count,
                    "revisited": revisited,
                    "label_px_max": round(max(label_px_vals), 1) if label_px_vals else None,
                    "dose_msvh": round(drum_dose, 3) if drum_dose is not None else None,
                    "dose_basis": dose_basis,
                    "zone_limit_msvh": dose.get("zone_limit_msvh"),
                    "dose_alert": dose.get("alert_type") if (is_localized or not localized) else "",
                    "problems": problems,
                    "photos": photos,
                }
            )

    # 2) patrol_kg_decisions.jsonl 기반 판단 이력 병합 (RECHECK_NEEDED, LOCATION_MISMATCH, HOLD, NORMAL 등)
    verdicts_by_serial: Dict[str, List[Dict[str, Any]]] = defaultdict(list)
    kg_runs: List[str] = []
    for rec in decisions:
        if rec.get("event") != "VERDICT":
            continue
        ser = str(rec.get("serial") or "").strip()
        if not ser:
            continue
        run_name = str(rec.get("run") or "")
        if run_name and run_name not in kg_runs:
            kg_runs.append(run_name)
        verdicts_by_serial[ser].append(rec)

    return {
        "available": bool(inspections or decisions),
        "inspections": inspections,
        "decisions": decisions,
        "verdicts_by_serial": verdicts_by_serial,
        "kg_runs": kg_runs,
        "drum_observations": drum_obs,
        "viewpoint_events": view_events,
    }


def load_archive_snapshot(
    archive_db_path: Optional[Path | str],
    fallback_db_path: Optional[Path | str] = None,
) -> Dict[str, Any]:
    """독립 아카이브 SQLite(`lifecycle_archive.sqlite`)에서 전 공정 `drum_history` 와 `process_telemetry` 를 읽습니다."""
    out: Dict[str, Any] = {
        "available": False,
        "history": defaultdict(list),
        "telemetry": defaultdict(list),
    }
    candidates: List[Path] = []
    for raw in (archive_db_path, fallback_db_path):
        if raw:
            p = Path(raw)
            if p.is_file() and p.stat().st_size > 0 and p not in candidates:
                candidates.append(p)
    if not candidates:
        return out

    seen_hist_keys: set[Tuple[str, str, str]] = set()
    for path in candidates:
        con = sqlite3.connect(path, timeout=5)
        con.row_factory = sqlite3.Row
        try:
            tables = {
                r[0]
                for r in con.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()
            }
            if "process_telemetry" in tables:
                out["available"] = True
                tcols = {
                    r[1]
                    for r in con.execute("PRAGMA table_info(process_telemetry)").fetchall()
                }
                gt_select = "ground_truth_cause" if "ground_truth_cause" in tcols else "NULL AS ground_truth_cause"
                rows = con.execute(
                    f"""
                    SELECT id, run_id, occurred_at, serial, stage, robot_id,
                           metric_name, metric_value, unit, threshold_min, threshold_max,
                           anomaly_flag, {gt_select}, detail_json
                    FROM process_telemetry
                    ORDER BY occurred_at ASC, id ASC
                    """
                ).fetchall()
                for r in rows:
                    ser = str(r["serial"] or "").strip()
                    if not ser:
                        continue
                    try:
                        detail = json.loads(r["detail_json"] or "{}")
                    except Exception:
                        detail = {}
                    gt_cause = str(r["ground_truth_cause"] or detail.get("ground_truth_cause") or "").strip() or None
                    out["telemetry"][ser].append(
                        {
                            "run_id": r["run_id"],
                            "occurred_at": r["occurred_at"],
                            "stage": r["stage"],
                            "robot_id": r["robot_id"],
                            "metric_name": r["metric_name"],
                            "metric_value": float(r["metric_value"]),
                            "unit": r["unit"] or "",
                            "threshold_min": r["threshold_min"],
                            "threshold_max": r["threshold_max"],
                            "anomaly": bool(r["anomaly_flag"]),
                            "ground_truth_cause": gt_cause,
                            "detail": detail,
                        }
                    )
            if "drum_history" in tables and path != fallback_db_path:
                out["available"] = True
                rows = con.execute(
                    """
                    SELECT id, occurred_at, serial, stage, source, level, location,
                           container, dose_msvh, label_status, defect, route, detail_json
                    FROM drum_history
                    ORDER BY occurred_at ASC, id ASC
                    """
                ).fetchall()
                for r in rows:
                    ser = str(r["serial"] or "").strip()
                    if not ser:
                        continue
                    dedup_key = (ser, str(r["occurred_at"] or ""), str(r["stage"] or ""))
                    if dedup_key in seen_hist_keys:
                        continue
                    seen_hist_keys.add(dedup_key)
                    item = dict(r)
                    try:
                        item["detail"] = json.loads(item.pop("detail_json") or "{}")
                    except Exception:
                        item["detail"] = {}
                    out["history"][ser].append(item)
        finally:
            con.close()
    return out


# 역추적을 시작시키는 감지 알람 단계 (일반 작업 로그는 트리거가 아님)
DETECTION_TRIGGER_STAGES = (
    "FIXED_SENSOR_ALARM",
    "FIXED_CAMERA_ALARM",
    "ROBOT_COLLISION",
    "ROBOT_STALL",
    "ROBOT_ALARM",
    "DETECTION_ALARM",
)

# 알람 없이도 원인 확률이 이 값 이상이면 "의심 후보"로만 따로 표시합니다 (경고·조치 등급·알람 목록에는 넣지 않음).
SUSPECT_MIN_PROB = 0.90
# 장비 상태 전파로 오른 확률의 의심 기준 (증거가 아니라 이웃 드럼 정황이므로 별도 기준·표시)
CONTEXT_SUSPECT_MIN_PROB = 0.85

# 공정/센서별 표준 임계값 테이블 (telemetry_collector 와 lifecycle 역추적이 동일 기준을 공유)
METRIC_THRESHOLDS: Dict[str, Dict[str, Any]] = {
    "intake_dose_msvh_low": {"unit": "mSv/h", "min": None, "max": 0.50},
    "intake_dose_msvh_mid": {"unit": "mSv/h", "min": None, "max": 2.00},
    "travel_speed_mps": {"unit": "m/s", "min": None, "max": 1.20},
    "max_tilt_deg": {"unit": "deg", "min": None, "max": 8.0},
    "impact_g": {"unit": "g", "min": None, "max": 2.0},
    "fork_shock_g": {"unit": "g", "min": None, "max": 2.0},
    "grip_force_n": {"unit": "N", "min": None, "max": 600.0},
    "bolt_torque_nm": {"unit": "Nm", "min": 35.0, "max": 55.0},
    "lid_gap_mm": {"unit": "mm", "min": None, "max": 0.8},
    "residual_bq_cm2": {"unit": "Bq/cm2", "min": None, "max": 4.0},
    "temp_c": {"unit": "C", "min": None, "max": 45.0},
    "voc_ppm": {"unit": "ppm", "min": None, "max": 10.0},
    "dent_score": {"unit": "", "min": None, "max": 0.5},
    "corrosion_score": {"unit": "", "min": None, "max": 0.5},
}

# 공정/센서별 선언적 인과 매핑 규칙 (새 공정·센서는 이 테이블에 추가하거나, 미등록이어도 범용 폴백으로 자동 처리)
PROCESS_CAUSAL_RULES: List[Dict[str, Any]] = [
    {
        "root_cause": "TRANSIT_IMPACT_DAMAGE",
        "action_tier": "OVERPACK_ISOLATE",
        "stage_tokens": ("TRANSIT", "FORKLIFT", "STORAGE_TRANSIT"),
        "robot_tokens": ("FORKLIFT",),
        "metrics": ("travel_speed_mps", "max_tilt_deg", "impact_g", "fork_shock_g", "vibration_g"),
        "description": "이송 공정 중 속도·기울기·충격 기준 이탈로 드럼 외관 찌그러짐 또는 차폐 저하가 발생했을 가능성이 높습니다.",
        "actions": [
            "단순 구역 재배치를 보류하고 격리 구역(Q1/Q2)으로 이동",
            "드럼 외관(하부·측면) 찌그러짐 및 밀봉 정밀 점검 후 320L 오버팩 재포장",
            "선량 2.0 mSv/h 이상 또는 누설 확인 시 폐기/재처리 절차 개시",
        ],
    },
    {
        "root_cause": "ARM_HANDLING_DAMAGE",
        "action_tier": "OVERPACK_ISOLATE",
        "stage_tokens": ("PALLETIZED", "OVERPACKED", "HANDLING", "ARM"),
        "robot_tokens": ("ARM1", "ARM2", "FANUC"),
        "metrics": ("grip_force_n", "grip_pressure_kpa", "drop_detected", "arm_impact_g"),
        "description": "로봇암 파지·적재 공정 이상으로 드럼 변형 또는 국부 손상이 발생했을 가능성이 높습니다.",
        "actions": [
            "해당 드럼 격리 및 외관·밀봉 상태 정밀 검사",
            "로봇암 그리퍼 파지력·정렬 오프셋 캘리브레이션 점검",
        ],
    },
    {
        "root_cause": "SEAL_FASTENING_DEFECT",
        "action_tier": "OVERPACK_ISOLATE",
        "stage_tokens": ("SEAL", "BOLT", "FASTEN"),
        "robot_tokens": ("ARM3", "DOOSAN"),
        "metrics": ("bolt_torque_nm", "seal_ok", "lid_gap_mm", "bolt_count_ok"),
        "description": "볼트 체결·밀봉 공정 기준 이탈로 기밀이 부족해 보관 중 선량 상승·누설이 진행됐을 가능성이 높습니다.",
        "actions": [
            "ARM #3 볼트 체결 토크 재검증 및 오버팩 재밀봉 수행",
            "재밀봉 후 순찰 로봇 근접 재측정(RECHECK)으로 선량 안정화 확인",
        ],
    },
    {
        "root_cause": "DECON_INSUFFICIENT",
        "action_tier": "OVERPACK_ISOLATE",
        "stage_tokens": ("DECON", "WASH"),
        "robot_tokens": ("DECON", "AIRLOCK"),
        "metrics": ("residual_bq_cm2", "wash_pressure_bar", "decon_pass"),
        "description": "제염 공정 기준 미달로 표면 오염이 잔류한 상태로 보관소에 반입됐을 가능성이 높습니다.",
        "actions": [
            "해당 드럼 재제염(DECON) 회송 및 표면 오염도 재측정",
            "제염실 세척 압력·RPM 검증 센서 점검",
        ],
    },
    {
        "root_cause": "INTAKE_DEFECT_PASS_THROUGH",
        "action_tier": "OVERPACK_ISOLATE",
        "stage_tokens": ("INTAKE", "CONVEYOR", "ENTRANCE"),
        "robot_tokens": ("INTAKE", "CONVEYOR", "CAM"),
        "metrics": ("dent_score", "corrosion_score", "surface_bq_cm2", "conveyor_impact_g"),
        "description": "반입·컨베이어 단계에서 외관·오염 이상 징후가 있었으나 정상 라인으로 통과했을 가능성이 높습니다.",
        "actions": [
            "해당 드럼 격리 및 반입 비전·게이트 판정 임계치 재검증",
            "필요 시 320L 오버팩 재포장 또는 폐기 검토",
        ],
    },
    {
        "root_cause": "CONTAINMENT_DEGRADATION",
        "action_tier": "DISPOSE_REVIEW",
        "stage_tokens": ("PATROL", "STORAGE"),
        "robot_tokens": ("NOVA_CARTER", "PATROL", "STORAGE_SENSOR"),
        "metrics": ("temp_c", "voc_ppm", "moisture_pct", "surface_bq_cm2"),
        "description": "보관 중 환경·누설 센서 이상과 선량 변화가 동반되어 내부 부식 또는 밀봉 열화가 진행 중일 가능성이 높습니다.",
        "actions": [
            "즉시 격리(Q1/Q2) 및 표면 오염·가스 누설 정밀 검사",
            "재포장 불가 판정 시 폐기/재처리 절차 전환",
        ],
    },
]


def infer_ground_truth_cause(stage: str, robot_id: str, metric_name: str) -> str:
    """이상 텔레메트리의 공정·장비·지표로부터 표준 원인 코드(`ground_truth_cause`)를 추론합니다."""
    rule = _match_causal_rule({"stage": stage, "robot_id": robot_id, "metric_name": metric_name})
    if rule is not None:
        return str(rule["root_cause"])
    stage_tag = re.sub(r"[^A-Z0-9_]+", "_", str(stage or "UNKNOWN").upper()).strip("_") or "UNKNOWN"
    return f"PROCESS_ANOMALY:{stage_tag}"


def _match_causal_rule(anom: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    stage_u = str(anom.get("stage") or "").upper()
    robot_u = str(anom.get("robot_id") or "").upper()
    metric = str(anom.get("metric_name") or "").strip()
    for rule in PROCESS_CAUSAL_RULES:
        if metric in rule["metrics"]:
            return rule
    for rule in PROCESS_CAUSAL_RULES:
        if any(tok in robot_u for tok in rule["robot_tokens"]) or any(
            tok in stage_u for tok in rule["stage_tokens"]
        ):
            return rule
    return None


def _anomaly_exceed_ratio(anom: Dict[str, Any]) -> float:
    val = float(anom.get("metric_value", 0.0))
    tmax = anom.get("threshold_max")
    tmin = anom.get("threshold_min")
    if tmax is not None and float(tmax) > 0 and val > float(tmax):
        return round(val / float(tmax), 2)
    if tmin is not None and float(tmin) > 0 and val < float(tmin):
        return round(float(tmin) / max(val, 1e-6), 2)
    return 1.0


def build_causal_chain(
    *,
    serial: str,
    intake_dose: Optional[float],
    grade_limit: Optional[float],
    telemetry_list: List[Dict[str, Any]],
    dose_trend: Dict[str, Any],
    contradictions: List[Dict[str, Any]],
    history_events: Optional[List[Dict[str, Any]]] = None,
    instrumented_stage_set: Optional[set] = None,
    use_bayes: bool = True,
    causal_model: Optional[Any] = None,
    equipment_context: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    """전 공정 텔레메트리 이상치와 생애주기 모순을 일반화된 규칙 + 범용 폴백으로 연결합니다.

    원인 선택은 확률 모델(`causal_bayes`, `use_bayes=True`)이 하고, 규칙표는 원인별 설명·조치 문구와 폴백으로 씁니다.
    규칙표만 쓴 결과는 `rule_root_cause` 로 항상 같이 남깁니다 (비교·검증용). 공정 순서 검사(`process_sequence`)는
    `history_events` 가 있을 때만 하고, 결과는 `sequence_findings` 로 나옵니다.
    """
    anomalies = [t for t in telemetry_list if t.get("anomaly")]
    codes = {str(c.get("code") or "") for c in contradictions}
    has_high_contra = any(str(c.get("severity") or "") == "HIGH" for c in contradictions)
    has_dose_issue = bool(codes & {"DOSE_DRIFT", "GRADE_MISMATCH", "DOSE_RISING_TREND"})

    # 1) 선행 공정 텔레메트리 이상치를 규칙표 또는 범용 PROCESS_ANOMALY 로 매핑
    matched_rules: List[Tuple[Dict[str, Any], List[Dict[str, Any]]]] = []
    unmatched_anoms: List[Dict[str, Any]] = []
    by_rule_name: Dict[str, Tuple[Dict[str, Any], List[Dict[str, Any]]]] = {}
    for anom in anomalies:
        rule = _match_causal_rule(anom)
        if rule is not None:
            key = rule["root_cause"]
            if key not in by_rule_name:
                by_rule_name[key] = (rule, [])
            by_rule_name[key][1].append(anom)
        else:
            unmatched_anoms.append(anom)
    matched_rules = list(by_rule_name.values())

    root_cause = "NORMAL"
    action_tier = "MONITOR"
    hypothesis = "특이 공정 이상 없음."
    recommended_actions: List[str] = []

    # 역추적 트리거: 일반 작업 로그(속도·토크 등)만으로는 사전 알람을 띄우지 않습니다.
    # 반드시 1) 순찰 로봇 감지(contradictions), 2) 벽면 고정 센서/카메라 알람(FIXED_SENSOR_ALARM / FIXED_CAMERA_ALARM),
    # 3) 로봇 충돌·갑작스러운 정지(ROBOT_COLLISION / ROBOT_STALL) 중 하나가 발생했을 때만 과거 전 공정 로그를 역추적합니다.
    _TRIGGER_STAGES = DETECTION_TRIGGER_STAGES
    detection_triggers: List[str] = [str(c.get("code") or "PATROL_ALARM") for c in contradictions]
    for t in anomalies:
        st = str(t.get("stage") or "").upper()
        if st in _TRIGGER_STAGES:
            detection_triggers.append(f"{st}:{t.get('robot_id') or 'sensor'}")

    # 선행 공정 증거(precursors)는 알람 트리거 자체와 분리된 과거 작업 로그만 사용
    precursor_anoms = [
        t for t in anomalies
        if str(t.get("stage") or "").upper() not in _TRIGGER_STAGES
    ]
    from .causal_bayes import evidence_from_telemetry, rank_causes
    from .process_sequence import check_sequence
    from .waste_acceptance import evaluate_wac

    seq_events = [
        {"stage": t.get("stage"), "occurred_at": t.get("occurred_at")}
        for t in telemetry_list
        if str(t.get("stage") or "").upper() not in _TRIGGER_STAGES
    ] + list(history_events or [])
    seq = check_sequence(seq_events, instrumented=instrumented_stage_set)
    dose_flag: Optional[bool] = has_dose_issue if dose_trend.get("latest_msvh") is not None else None
    bayes_evidence = evidence_from_telemetry(
        [t for t in telemetry_list if str(t.get("stage") or "").upper() not in _TRIGGER_STAGES],
        dose_rise=dose_flag,
        sequence_codes=seq["codes"],
        seq_observed=seq["observed"],
    )
    # 장비 상태 전파: 같은 장비를 거친 이웃 드럼의 이상으로 원인 사전확률을 조정 (equipment_context.equipment_priors 결과)
    cause_prior = (equipment_context or {}).get("prior") or None
    bayes_base = rank_causes(bayes_evidence, causal_model) if use_bayes else None
    bayes = rank_causes(bayes_evidence, causal_model, prior=cause_prior) if (use_bayes and cause_prior) else bayes_base
    wac = evaluate_wac(
        dose_msvh=dose_trend.get("latest_msvh") if dose_trend.get("latest_msvh") is not None else intake_dose,
        telemetry=telemetry_list,
        contradiction_codes=codes,
    )
    extras: Dict[str, Any] = {
        "candidates": (bayes or {}).get("candidates", []),
        "p_no_fault": (bayes or {}).get("p_no_fault"),
        "confidence": ((bayes or {}).get("candidates") or [{}])[0].get("probability"),
        "confidence_level": (
            None if not bayes else
            "HIGH" if bayes["candidates"][0]["probability"] >= 0.80 else
            "MEDIUM" if bayes["candidates"][0]["probability"] >= 0.50 else "LOW"
        ),
        "sequence_findings": seq["findings"],
        "wac": wac,
    }
    # 감지 트리거가 없는 드럼 중 증거가 매우 강한 것: 경고가 아니라 참고용 의심 후보 (root_cause / action_tier 는 바꾸지 않음)
    top = (bayes or {}).get("candidates", [{}])[0] if bayes else {}
    real_evidence = any(v for k, v in bayes_evidence.items() if k != "dose_rise")
    top_p = float(top.get("probability") or 0.0)
    by_evidence = bool(not detection_triggers and bayes and real_evidence and top_p >= SUSPECT_MIN_PROB)
    # 증거가 약해도(기록 누락 등) 같은 장비를 거친 이웃 드럼의 이상으로 확률이 오른 경우: 장비 영향 의심
    by_context = bool(
        not detection_triggers and bayes and cause_prior and not by_evidence
        and top.get("cause") in cause_prior and top_p >= CONTEXT_SUSPECT_MIN_PROB
    )
    extras["unalarmed_suspect"] = by_evidence or by_context
    extras["suspect_basis"] = "EVIDENCE" if by_evidence else ("EQUIPMENT_CONTEXT" if by_context else None)
    extras["suspect_cause"] = top.get("cause") if extras["unalarmed_suspect"] else None
    extras["suspect_probability"] = top.get("probability") if extras["unalarmed_suspect"] else None
    extras["equipment_degraded"] = (equipment_context or {}).get("degraded") or {}
    actual_causes = list(
        dict.fromkeys(
            str(t.get("ground_truth_cause") or "").strip()
            for t in telemetry_list
            if str(t.get("ground_truth_cause") or "").strip()
        )
    )
    if actual_causes:
        ground_truth_cause = actual_causes[0] if len(actual_causes) == 1 else ", ".join(actual_causes)
        ground_truth_match: Optional[bool] = root_cause in actual_causes
        ground_truth_status = "MATCHED" if ground_truth_match else "MISMATCH"
    else:
        ground_truth_cause = "NO_RECORDED_PRECURSOR"
        ground_truth_match = None
        ground_truth_status = "NO_GROUND_TRUTH"

    if not detection_triggers:
        return {
            "serial": serial,
            "triggered_by_patrol": False,
            "detection_triggers": [],
            "root_cause": root_cause,
            "ground_truth_cause": "NORMAL" if root_cause == "NORMAL" and not actual_causes else ground_truth_cause,
            "ground_truth_match": ground_truth_match,
            "ground_truth_status": "NORMAL" if root_cause == "NORMAL" and not actual_causes else ground_truth_status,
            "action_tier": action_tier,
            "hypothesis": hypothesis,
            "precursors": precursor_anoms[:8],
            "recommended_actions": recommended_actions,
            "rule_root_cause": "NORMAL",
            **extras,
        }

    # 선행 공정 증거만 규칙 매핑 대상으로 재집계
    by_rule_name = {}
    unmatched_anoms = []
    for anom in precursor_anoms:
        rule = _match_causal_rule(anom)
        if rule is not None:
            key = rule["root_cause"]
            if key not in by_rule_name:
                by_rule_name[key] = (rule, [])
            by_rule_name[key][1].append(anom)
        else:
            unmatched_anoms.append(anom)
    matched_rules = list(by_rule_name.values())
    trigger_label = ", ".join(dict.fromkeys(detection_triggers[:3]))

    rule_root_cause = max(matched_rules, key=lambda kv: len(kv[1]))[0]["root_cause"] if matched_rules else None
    rules_by_cause = {r["root_cause"]: r for r in PROCESS_CAUSAL_RULES}
    bayes_top = (bayes or {}).get("candidates", [{}])[0] if bayes else {}
    # 확률이 낮아도 1순위를 씁니다 (규칙표의 "먼저 걸린 규칙"은 순서만으로 고르는 임의 선택). 확신 정도는 confidence_level 로 따로 표시합니다.
    bayes_rule = rules_by_cause.get(bayes_top.get("cause")) if bayes_top else None
    # 지표 이상이 하나도 규칙에 안 걸려도 공정 순서 결함이 뚜렷하면 확률 모델의 원인을 씁니다.
    if bayes_rule is not None and not matched_rules and seq["codes"] and bayes_top["probability"] >= 0.50:
        matched_rules = [(bayes_rule, list(precursor_anoms))]

    if matched_rules:
        primary_rule, primary_anoms = max(matched_rules, key=lambda kv: len(kv[1]))
        if bayes_rule is not None:
            primary_rule = bayes_rule
        root_cause = primary_rule["root_cause"]
        action_tier = primary_rule["action_tier"]
        max_ratio = max((_anomaly_exceed_ratio(a) for a in precursor_anoms), default=1.0)
        if (dose_trend.get("latest_msvh") or 0.0) >= 2.0 or (
            has_dose_issue and (len(matched_rules) >= 2 or max_ratio >= 2.0)
        ):
            action_tier = "DISPOSE_REVIEW"

        metric_desc = ", ".join(
            f"{a['stage']}/{a['robot_id']}/{a['metric_name']}={a['metric_value']}{a['unit']}"
            for a in precursor_anoms[:5]
        )
        hypothesis = f"감지 트리거({trigger_label}) 이후 전 공정 로그 역추적({metric_desc}) — {primary_rule['description']}"
        recommended_actions = list(primary_rule["actions"])
    elif unmatched_anoms:
        first = unmatched_anoms[0]
        stage_tag = re.sub(r"[^A-Z0-9_]+", "_", str(first.get("stage") or "UNKNOWN").upper()).strip("_") or "UNKNOWN"
        root_cause = f"PROCESS_ANOMALY:{stage_tag}"
        max_ratio = max(_anomaly_exceed_ratio(a) for a in unmatched_anoms)
        if (dose_trend.get("latest_msvh") or 0.0) >= 2.0 or (has_high_contra and max_ratio >= 1.5):
            action_tier = "DISPOSE_REVIEW"
        elif has_dose_issue or has_high_contra:
            action_tier = "OVERPACK_ISOLATE"
        else:
            action_tier = "RECHECK"
        metric_desc = ", ".join(
            f"{a['stage']}/{a['robot_id']}/{a['metric_name']}={a['metric_value']}{a['unit']}"
            for a in unmatched_anoms[:5]
        )
        hypothesis = (
            f"감지 트리거({trigger_label}) 이후 역추적 결과, {first.get('stage')} 공정({first.get('robot_id')})의 "
            f"기준 이탈({metric_desc})이 선행 원인으로 작용해 현재 이상으로 이어졌을 가능성이 있습니다."
        )
        recommended_actions = [
            f"{first.get('stage')} 공정 장비({first.get('robot_id')}) 로그 및 대상 드럼 상태 정밀 점검",
            "격리(Q1/Q2) 후 외관·밀봉 재검증 및 필요 시 오버팩 재포장/폐기 검토"
            if action_tier in ("OVERPACK_ISOLATE", "DISPOSE_REVIEW")
            else "순찰 로봇 근접 재확인(RECHECK)으로 추세 추적",
        ]
    elif "GRADE_MISMATCH" in codes and intake_dose is not None and grade_limit is not None and intake_dose >= grade_limit:
        root_cause = "INITIAL_MISPLACEMENT"
        action_tier = "RELOCATE"
        hypothesis = (
            f"반입/등록 시점부터 선량({intake_dose:.2f} mSv/h)이 구역 한도({grade_limit:.2f} mSv/h)를 초과해 "
            f"초기 등급 분류 또는 구역 오배치로 판단됩니다."
        )
        recommended_actions = [
            "지게차로 중준위 Bay B 구역으로 재배치(RELOCATE_TO_BAY_B)",
            "반입 게이트 선량 분류 로직 및 라벨 등급 대조 검증",
        ]
    elif "DOSE_DRIFT" in codes or "DOSE_RISING_TREND" in codes:
        root_cause = "UNEXPLAINED_DOSE_RISE"
        action_tier = "OVERPACK_ISOLATE"
        hypothesis = (
            "반입 대비 보관 중 선량이 상승하고 있으나 선행 공정 텔레메트리 이상은 기록되지 않아 "
            "현장 밀봉 점검 및 인접 드럼 차폐 영향 확인이 필요합니다."
        )
        recommended_actions = [
            "차기 순찰 집중 추적 및 밀봉·외관 상태 현장 점검",
            "상승 지속 시 격리 구역(Q1/Q2) 이동 및 오버팩 재포장 검토",
        ]
    elif "LABEL_DEGRADATION" in codes:
        root_cause = "LABEL_DEGRADATION"
        action_tier = "RECHECK"
        hypothesis = "이송·보관 과정에서 라벨 가림 또는 훼손이 발생한 것으로 판단됩니다."
        recommended_actions = ["Nova Carter 근접 재출동(RECHECK) 또는 현장 라벨 재부착"]
    else:
        root_cause = "UNEXPLAINED_DETECTION_ALARM"
        action_tier = "RECHECK"
        hypothesis = f"감지 트리거({trigger_label})가 발생했으나 선행 작업 텔레메트리 이상은 확인되지 않아 현장 점검이 필요합니다."
        recommended_actions = ["순찰 로봇 근접 확인(RECHECK) 및 해당 구역 감지기 점검"]

    if actual_causes:
        ground_truth_match = root_cause in actual_causes
        ground_truth_status = "MATCHED" if ground_truth_match else "MISMATCH"
    else:
        ground_truth_cause = "NO_RECORDED_PRECURSOR"
        ground_truth_match = None
        ground_truth_status = "NO_GROUND_TRUTH"

    if extras.get("confidence_level") == "LOW" and root_cause not in ("NORMAL",):
        hypothesis += (
            f" (확신 낮음: 1순위 확률 {float(extras['confidence'] or 0):.0%}, 원인 없음 {float(extras['p_no_fault'] or 0):.0%} — "
            "단일 지표 이상이거나 오탐일 수 있어 현장 확인 필요)"
        )

    return {
        "serial": serial,
        "triggered_by_patrol": bool(contradictions),
        "detection_triggers": detection_triggers,
        "root_cause": root_cause,
        "ground_truth_cause": ground_truth_cause,
        "ground_truth_match": ground_truth_match,
        "ground_truth_status": ground_truth_status,
        "action_tier": action_tier,
        "hypothesis": hypothesis,
        "precursors": precursor_anoms[:8],
        "recommended_actions": recommended_actions,
        "rule_root_cause": rule_root_cause or root_cause,
        **extras,
    }


def analyze_equipment_health(
    patrol: Dict[str, Any],
    archive_snap: Dict[str, Any],
) -> List[Dict[str, Any]]:
    """순찰·전 공정 텔레메트리에서 로봇·카메라·도킹·인프라 자체의 반복 고장을 일반화해 추적합니다."""
    findings: List[Dict[str, Any]] = []
    view_events = patrol.get("viewpoint_events") or {}

    # 1) 카메라 미촬영 (도킹은 정상인데 서로 다른 2개 이상 뷰포인트에서 사진 0장)
    cam_zero_views: List[str] = []
    dock_fail_views: List[str] = []
    blocked_views: List[str] = []
    for vid, events in sorted(view_events.items()):
        for ev in events:
            probs = [str(p) for p in (ev.get("problems") or ())]
            is_blocked = any("LANE_BLOCKED" in p for p in probs)
            if is_blocked:
                blocked_views.append(vid)
                continue
            if not ev.get("docking_ok", True):
                dock_fail_views.append(vid)
            elif int(ev.get("photo_count", 0)) == 0:
                cam_zero_views.append(vid)

    uniq_cam = sorted(set(cam_zero_views))
    if len(uniq_cam) >= 2:
        findings.append(
            {
                "id": "CAMERA_MALFUNCTION:mast_camera",
                "code": "CAMERA_MALFUNCTION",
                "target_type": "SENSOR",
                "target_id": "nova_carter/mast_camera",
                "severity": "HIGH",
                "summary": f"도킹 정상 상태에서 {len(uniq_cam)}개 구역({', '.join(uniq_cam[:4])}) 연속 사진 0장 -> 마스트 카메라 고장·트리거 점검 필요",
                "recommended_action": "INSPECT_CAMERA_HARDWARE (카메라 드라이버·노출·트리거 서비스 점검)",
            }
        )

    if len(dock_fail_views) >= 2:
        uniq_dock = sorted(set(dock_fail_views))
        findings.append(
            {
                "id": "DOCKING_ALIGNMENT_DRIFT:nova_carter",
                "code": "DOCKING_ALIGNMENT_DRIFT",
                "target_type": "ROBOT",
                "target_id": "nova_carter/docking",
                "severity": "MEDIUM",
                "summary": f"도킹 정렬 실패 {len(dock_fail_views)}회 누적({', '.join(uniq_dock[:4])}) -> LiDAR·정차 오프셋 보정 필요",
                "recommended_action": "CALIBRATE_DOCKING_OFFSET (도킹 목표 거리·오프셋 파라미터 점검)",
            }
        )

    uniq_blocked = sorted(set(blocked_views))
    if len(uniq_blocked) >= 2:
        findings.append(
            {
                "id": "NAVIGATION_CORRIDOR_BLOCKED:facility_nav",
                "code": "NAVIGATION_CORRIDOR_BLOCKED",
                "target_type": "INFRA",
                "target_id": "facility/corridor",
                "severity": "HIGH",
                "summary": f"{len(uniq_blocked)}개 구역({', '.join(uniq_blocked[:4])}) 연속 접근 실패(LANE_BLOCKED) -> 통로 장애물·에어록·Nav2 점검 필요",
                "recommended_action": "CLEAR_CORRIDOR_OBSTACLE (통로 장애물·에어록 셔터 및 Nav2 비용지도 점검)",
            }
        )

    # 2) 전 공정 텔레메트리에서 특정 로봇/장비가 서로 다른 2개 이상 드럼에 걸쳐 반복 이상을 일으킨 경우
    anoms_by_robot: Dict[str, List[Tuple[str, Dict[str, Any]]]] = defaultdict(list)
    for ser, tlist in (archive_snap.get("telemetry") or {}).items():
        for t in tlist:
            # 감지 알람 행은 장비 이상이 아니라 역추적 트리거이므로 장비 열화 집계에서 제외
            if t.get("anomaly") and str(t.get("stage") or "").upper() not in DETECTION_TRIGGER_STAGES:
                anoms_by_robot[str(t.get("robot_id") or "unknown")].append((ser, t))

    for robot_id, pairs in sorted(anoms_by_robot.items()):
        distinct_drums = sorted({s for s, _ in pairs})
        if len(distinct_drums) >= 2:
            metrics_u = sorted({str(t.get("metric_name") or "") for _, t in pairs})
            findings.append(
                {
                    "id": f"EQUIPMENT_DEGRADATION:{robot_id}",
                    "code": "EQUIPMENT_DEGRADATION",
                    "target_type": "ROBOT",
                    "target_id": robot_id,
                    "severity": "HIGH",
                    "summary": (
                        f"장비 `{robot_id}` 에서 {len(distinct_drums)}개 드럼({', '.join(distinct_drums[:3])})에 걸쳐 "
                        f"반복 이상({', '.join(metrics_u[:3])}) 발생 -> 드럼 개별 문제가 아닌 장비 캘리브레이션·하드웨어 점검 필요"
                    ),
                    "recommended_action": f"INSPECT_EQUIPMENT ({robot_id} 제어기·센서 캘리브레이션 및 구동부 점검)",
                }
            )

    return findings


def analyze_lifecycle(
    *,
    db_path: Optional[Path | str] = None,
    patrol_log_dir: Optional[Path | str] = None,
    archive_db_path: Optional[Path | str] = None,
    use_equipment_context: bool = True,
) -> Dict[str, Any]:
    """`drums.db` · `lifecycle_archive.sqlite` · `patrol_log_dir` 를 교차 분석해 생애주기 모순·인과 사슬·지표를 산출합니다."""
    db_snap = load_drums_db_snapshot(db_path)
    resolved_archive = archive_db_path
    if resolved_archive is None and patrol_log_dir is not None:
        cand = Path(patrol_log_dir) / "lifecycle_archive.sqlite"
        if cand.is_file():
            resolved_archive = cand
    archive_snap = load_archive_snapshot(resolved_archive, fallback_db_path=db_path)
    patrol = _extract_patrol_observations(patrol_log_dir)

    all_serials = sorted(
        set(db_snap["drums"].keys())
        | set(archive_snap["history"].keys())
        | set(archive_snap["telemetry"].keys())
        | set(patrol["drum_observations"].keys())
        | set(patrol.get("verdicts_by_serial", {}).keys())
    )

    contradictions: List[Dict[str, Any]] = []
    drum_ledgers: Dict[str, Dict[str, Any]] = {}
    recheck_opened = 0
    recheck_resolved = 0
    unverified_to_resolved = 0
    in_progress_holds = 0

    # 계측되는 공정 단계(이력·텔레메트리에 한 번이라도 남은 단계)만 순서 검사의 "누락" 판정 대상으로 삼습니다.
    from .process_sequence import instrumented_stages

    instrumented_set = instrumented_stages(
        {
            **{k: list(v) for k, v in (archive_snap.get("history") or {}).items()},
            **{f"T:{k}": list(v) for k, v in archive_snap["telemetry"].items()},
        }
    )

    from .equipment_context import equipment_priors

    equipment_ctx = equipment_priors(archive_snap["telemetry"]) if use_equipment_context else {}

    for ser in all_serials:
        db_info = db_snap["drums"].get(ser)
        db_insp = list(db_snap["inspections"].get(ser, ()))
        db_hist = list(db_snap["history"].get(ser, ())) + list(archive_snap["history"].get(ser, ()))
        telemetry_list = list(archive_snap["telemetry"].get(ser, ()))
        obs_list = list(patrol["drum_observations"].get(ser, ()))
        verdict_list = list(patrol.get("verdicts_by_serial", {}).get(ser, ()))
        drum_contradictions: List[Dict[str, Any]] = []

        # ----- 1) 선량 추세 모순 (DOSE_DRIFT) & 구역 등급 이탈 (GRADE_MISMATCH) -----
        intake_dose = db_info["radrate_msvh"] if db_info else None
        if intake_dose is None:
            for h in db_hist:
                if h.get("dose_msvh") is not None:
                    intake_dose = float(h["dose_msvh"])
                    break
        if intake_dose is None:
            for t in telemetry_list:
                if t.get("metric_name") in ("intake_dose_msvh", "radrate_msvh"):
                    intake_dose = float(t["metric_value"])
                    break
        level = (db_info.get("level") if db_info else None) or None
        if level is None:
            for h in db_hist:
                if h.get("level"):
                    level = str(h["level"])
                    break
        grade_limit = GRADE_LIMIT_MSVH.get(str(level or "").lower())

        localized_obs = [o for o in obs_list if o.get("dose_basis") == "localized_drum" and o.get("dose_msvh") is not None]
        series_obs = localized_obs if localized_obs else [o for o in obs_list if o.get("dose_msvh") is not None]
        dose_series = [
            {
                "seq": o["seq"],
                "run": o["run"],
                "timestamp": o["timestamp"],
                "viewpoint": o["viewpoint"],
                "dose_msvh": o["dose_msvh"],
                "basis": o["dose_basis"],
            }
            for o in series_obs
        ]
        can_attribute_to_drum = bool(localized_obs) or (
            bool(series_obs)
            and all(
                not any(
                    ve.get("localized_serial") and ve.get("localized_serial") != ser
                    for ve in patrol["viewpoint_events"].get(o["viewpoint"], ())
                    if ve["index"] == o["seq"]
                )
                for o in series_obs
            )
        )
        dose_trend = compute_dose_trend(
            intake_dose,
            series_obs if can_attribute_to_drum else [],
            include_intake=True,
        )

        # 1-a) 반입/기준 선량 vs 순찰 측정 선량 급증 (DOSE_DRIFT)
        if intake_dose is not None and series_obs:
            peak_obs = max(series_obs, key=lambda o: float(o["dose_msvh"]))
            peak_dose = float(peak_obs["dose_msvh"])
            delta = round(peak_dose - float(intake_dose), 3)
            ratio = round(peak_dose / max(float(intake_dose), 0.05), 2)
            # 동일 면 전체 표면선량이 다른 드럼의 핫스팟에 끌려 올라간 경우를 막기 위해,
            # localized_drum 이거나, 해당 면에 localized 가 없을 때만 드럼 단위 drift 로 판정
            can_attribute_to_drum = (
                peak_obs["dose_basis"] == "localized_drum"
                or all(
                    not any(
                        ve.get("localized_serial") and ve.get("localized_serial") != ser
                        for ve in patrol["viewpoint_events"].get(peak_obs["viewpoint"], ())
                        if ve["index"] == peak_obs["seq"]
                    )
                    for _ in (0,)
                )
            )
            if can_attribute_to_drum and (
                (delta >= DOSE_DRIFT_HIGH_DELTA and ratio >= DOSE_DRIFT_HIGH_RATIO)
                or (grade_limit is not None and float(intake_dose) < grade_limit <= peak_dose and delta >= 0.15)
            ):
                item = {
                    "id": f"DOSE_DRIFT:{ser}:{peak_obs['viewpoint']}",
                    "code": "DOSE_DRIFT",
                    "severity": "HIGH",
                    "serial": ser,
                    "viewpoint": peak_obs["viewpoint"],
                    "zone": peak_obs["zone"],
                    "summary": (
                        f"반입 기준선량 {intake_dose:.2f} mSv/h → 순찰 실측 {peak_dose:.2f} mSv/h "
                        f"(+{delta:.2f} mSv/h, {ratio:.1f}배 급증)"
                    ),
                    "intake_dose_msvh": intake_dose,
                    "patrol_dose_msvh": peak_dose,
                    "delta_msvh": delta,
                    "ratio": ratio,
                    "evidence_seq": peak_obs["seq"],
                    "photos": peak_obs["photos"][:2],
                    "recommended_action": "격리 또는 중준위 구역 재배치 및 밀봉 상태 정밀 점검",
                }
                drum_contradictions.append(item)
                contradictions.append(item)
            elif can_attribute_to_drum and len(series_obs) >= 2:
                # 순찰 회차 간 상승 추세 체크
                first_p = float(series_obs[0]["dose_msvh"])
                last_p = float(series_obs[-1]["dose_msvh"])
                run_delta = round(last_p - first_p, 3)
                if run_delta >= DOSE_DRIFT_WARN_DELTA:
                    item = {
                        "id": f"DOSE_TREND:{ser}:{series_obs[-1]['viewpoint']}",
                        "code": "DOSE_DRIFT",
                        "severity": "MEDIUM",
                        "serial": ser,
                        "viewpoint": series_obs[-1]["viewpoint"],
                        "zone": series_obs[-1]["zone"],
                        "summary": (
                            f"순찰 회차 누적 선량 상승: {first_p:.2f} → {last_p:.2f} mSv/h "
                            f"(+{run_delta:.2f} mSv/h)"
                        ),
                        "intake_dose_msvh": intake_dose,
                        "patrol_dose_msvh": last_p,
                        "delta_msvh": run_delta,
                        "evidence_seq": series_obs[-1]["seq"],
                        "photos": series_obs[-1]["photos"][:2],
                        "recommended_action": "차기 순찰 집중 추적 및 인접 드럼 차폐 확인",
                    }
                    drum_contradictions.append(item)
                    contradictions.append(item)

        # 1-b) 저준위 구역 등급 한도 초과 (GRADE_MISMATCH — 예: 2026100011 1.25 mSv/h in Bay A)
        hot_obs = [
            o for o in localized_obs
            if o.get("dose_alert") == "GRADE_MISMATCH"
            or (
                o.get("zone_limit_msvh") is not None
                and float(o["dose_msvh"]) >= float(o["zone_limit_msvh"])
            )
        ]
        if hot_obs and not any(c["code"] == "DOSE_DRIFT" for c in drum_contradictions):
            h = hot_obs[-1]
            zlim = float(h.get("zone_limit_msvh") or grade_limit or 0.50)
            item = {
                "id": f"GRADE_MISMATCH:{ser}:{h['viewpoint']}",
                "code": "GRADE_MISMATCH",
                "severity": "HIGH",
                "serial": ser,
                "viewpoint": h["viewpoint"],
                "zone": h["zone"],
                "summary": (
                    f"{h['viewpoint']} (구역 {h['zone']} 한도 {zlim:.2f} mSv/h)에서 "
                    f"단일 드럼 추정 표면선량 {h['dose_msvh']:.2f} mSv/h 검출"
                ),
                "intake_dose_msvh": intake_dose,
                "patrol_dose_msvh": h["dose_msvh"],
                "zone_limit_msvh": zlim,
                "evidence_seq": h["seq"],
                "photos": h["photos"][:2],
                "recommended_action": "RELOCATE_TO_BAY_B (중준위 B 구역 재배치 및 반입 선량 재검증)",
            }
            drum_contradictions.append(item)
            contradictions.append(item)

        # 1-c) 시계열 선량 상승 추세 조기 경보 (DOSE_RISING_TREND)
        if (
            can_attribute_to_drum
            and not any(c["code"] in ("DOSE_DRIFT", "GRADE_MISMATCH") for c in drum_contradictions)
            and dose_trend["sample_count"] >= 2
            and dose_trend["direction"] == "RISING"
            and (
                (
                    (dose_trend["delta_msvh"] or 0.0) >= DOSE_RISING_TREND_DELTA
                    and (dose_trend["ratio"] or 1.0) >= DOSE_RISING_TREND_RATIO
                )
                or dose_trend["monotonic_rising"]
            )
        ):
            last_s = series_obs[-1]
            item = {
                "id": f"DOSE_RISING_TREND:{ser}:{last_s['viewpoint']}",
                "code": "DOSE_RISING_TREND",
                "severity": "MEDIUM",
                "serial": ser,
                "viewpoint": last_s["viewpoint"],
                "zone": last_s["zone"],
                "summary": (
                    f"시계열 선량 상승 추세 감지: {dose_trend['baseline_msvh']:.2f} → "
                    f"{dose_trend['latest_msvh']:.2f} mSv/h "
                    f"(+{dose_trend['delta_msvh']:.2f} mSv/h, {dose_trend['sample_count']}회 관측)"
                ),
                "intake_dose_msvh": intake_dose,
                "patrol_dose_msvh": dose_trend["latest_msvh"],
                "delta_msvh": dose_trend["delta_msvh"],
                "ratio": dose_trend["ratio"],
                "slope_msvh_per_step": dose_trend["slope_msvh_per_step"],
                "evidence_seq": last_s["seq"],
                "photos": last_s["photos"][:2],
                "recommended_action": "차기 순찰 시 선량 변화 추적 및 밀봉·차폐 상태 사전 점검",
            }
            drum_contradictions.append(item)
            contradictions.append(item)

        # ----- 2) 위치 모순 (LOCATION_MISMATCH) vs 이송 중 지연(IN_PROGRESS_MOVE) & RECHECK 해소 -----
        verdict_statuses = [str(v.get("status") or "") for v in verdict_list]
        if "RECHECK_NEEDED" in verdict_statuses:
            recheck_opened += 1
            last_recheck_idx = max(i for i, st in enumerate(verdict_statuses) if st == "RECHECK_NEEDED")
            if any(st == "NORMAL" for st in verdict_statuses[last_recheck_idx + 1 :]):
                recheck_resolved += 1
                unverified_to_resolved += 1

        loc_mismatch_verdicts = [v for v in verdict_list if v.get("status") == "LOCATION_MISMATCH"]
        if loc_mismatch_verdicts:
            v = loc_mismatch_verdicts[-1]
            if db_info and db_info["move_in_progress"]:
                in_progress_holds += 1
                item = {
                    "id": f"IN_PROGRESS_MOVE:{ser}:{v.get('viewpoint')}",
                    "code": "IN_PROGRESS_MOVE",
                    "severity": "MEDIUM",
                    "serial": ser,
                    "viewpoint": v.get("viewpoint"),
                    "zone": extract_zone(v.get("viewpoint")),
                    "summary": (
                        f"순찰 관측({v.get('viewpoint')})과 배치표 불일치이나 DB 컨테이너({db_info['container']})가 "
                        f"보관소 이송 완료 전 상태라 보류(HOLD) 처리"
                    ),
                    "db_location": db_info["db_location"],
                    "observed_viewpoint": v.get("viewpoint"),
                    "recommended_action": "지게차 이송 완료 토픽 반영 후 재확인",
                }
            else:
                item = {
                    "id": f"LOCATION_MISMATCH:{ser}:{v.get('viewpoint')}",
                    "code": "LOCATION_MISMATCH",
                    "severity": "HIGH",
                    "serial": ser,
                    "viewpoint": v.get("viewpoint"),
                    "zone": extract_zone(v.get("viewpoint")),
                    "summary": (
                        f"DB 등록 위치({db_info['db_location'] if db_info else '미등록'})와 달리 "
                        f"순찰 {v.get('viewpoint')} 에서 관측됨 ({v.get('reason') or '이동 기록 없음'})"
                    ),
                    "db_location": db_info["db_location"] if db_info else None,
                    "observed_viewpoint": v.get("viewpoint"),
                    "recommended_action": "지게차 이동 누락 여부 확인 및 슬롯 장부 정합성 점검",
                }
            drum_contradictions.append(item)
            contradictions.append(item)
        elif db_info and obs_list:
            # DB 구역(A/B/Q1/Q2)과 순찰 실관측 구역이 다르면(이송 기록 없이 구역 이탈) 교차 모순 검출
            confirmed_obs = [o for o in obs_list if o["read_ok"]]
            if confirmed_obs and db_info["zone"]:
                latest_obs = confirmed_obs[-1]
                if latest_obs["zone"] and latest_obs["zone"] != db_info["zone"]:
                    item = {
                        "id": f"CROSS_ZONE_MISMATCH:{ser}:{latest_obs['viewpoint']}",
                        "code": "LOCATION_MISMATCH",
                        "severity": "HIGH",
                        "serial": ser,
                        "viewpoint": latest_obs["viewpoint"],
                        "zone": latest_obs["zone"],
                        "summary": (
                            f"drums.db 구역({db_info['db_location']})과 순찰 실관측 구역({latest_obs['viewpoint']})이 불일치"
                        ),
                        "db_location": db_info["db_location"],
                        "observed_viewpoint": latest_obs["viewpoint"],
                        "evidence_seq": latest_obs["seq"],
                        "photos": latest_obs["photos"][:2],
                        "recommended_action": "반입 DB 장부와 실제 적재 구역 교차 확인 필요",
                    }
                    drum_contradictions.append(item)
                    contradictions.append(item)

        # ----- 3) 라벨 훼손·가림 분리 (LABEL_DEGRADATION) -----
        intake_passed = any(str(i.get("result") or "") == "PASS" for i in db_insp)
        # 접근 실패(LANE_BLOCKED 등)로 사진을 찍지 못한 기록(photos=[])은 라벨 판독 실패로 보지 않습니다.
        obs_with_photos = [o for o in obs_list if o.get("photos")]
        patrol_label_fail = [o for o in obs_with_photos if o["code_conflict"] or o["missing"]]
        patrol_recovered = bool(obs_with_photos and obs_with_photos[-1]["read_ok"])
        if patrol_label_fail and not patrol_recovered:
            last_fail = patrol_label_fail[-1]
            cause = (
                "반입 검사 PASS 이후 이송·보관 중 라벨 훼손 또는 가림 의심"
                if intake_passed
                else "순찰 라벨 미확인/충돌 상태 미해소 (재출동 필요)"
            )
            item = {
                "id": f"LABEL_DEGRADATION:{ser}:{last_fail['viewpoint']}",
                "code": "LABEL_DEGRADATION",
                "severity": "HIGH" if last_fail["code_conflict"] else "MEDIUM",
                "serial": ser,
                "viewpoint": last_fail["viewpoint"],
                "zone": last_fail["zone"],
                "summary": f"{last_fail['viewpoint']} 에서 라벨 판독 실패 ({cause})",
                "intake_passed": intake_passed,
                "evidence_seq": last_fail["seq"],
                "photos": last_fail["photos"][:2],
                "recommended_action": "Nova Carter 근접 재출동(RECHECK) 또는 현장 라벨 재부착",
            }
            drum_contradictions.append(item)
            contradictions.append(item)

        # 드럼별 통합 타임라인 구성 (DB 이력 + 순찰 관측)
        timeline: List[Dict[str, Any]] = []
        for h in db_hist:
            timeline.append(
                {
                    "timestamp": h.get("occurred_at") or "",
                    "phase": "INTAKE_DB",
                    "stage": h.get("stage") or "",
                    "location": h.get("location"),
                    "container": h.get("container"),
                    "dose_msvh": h.get("dose_msvh"),
                    "label_status": h.get("label_status"),
                    "defect": h.get("defect"),
                    "route": h.get("route"),
                }
            )
        for o in obs_list:
            timeline.append(
                {
                    "timestamp": str(o.get("timestamp") or ""),
                    "phase": "PATROL",
                    "stage": "PATROL_CONFIRMED" if o["read_ok"] else (
                        "PATROL_CONFLICT" if o["code_conflict"] else "PATROL_MISSING"
                    ),
                    "location": o.get("viewpoint"),
                    "container": o.get("pallet"),
                    "dose_msvh": o.get("dose_msvh"),
                    "label_status": "PASS" if o["read_ok"] else "MISSING",
                    "defect": o.get("dose_alert") or None,
                    "route": None,
                    "photos": o.get("photos") or [],
                }
            )

        # 대표 사진 (최대 4장)
        photos_dedup: List[str] = []
        for o in obs_list:
            for p in o.get("photos") or []:
                if p not in photos_dedup:
                    photos_dedup.append(p)

        final_status = "ALARM" if any(c["severity"] == "HIGH" for c in drum_contradictions) else (
            "WARN" if drum_contradictions else (
                "CONFIRMED" if any(o["read_ok"] for o in obs_list) else (
                    "STORED" if db_info and db_info["db_location"] else "IN_LINE"
                )
            )
        )

        causal_chain = build_causal_chain(
            serial=ser,
            intake_dose=intake_dose,
            grade_limit=grade_limit,
            telemetry_list=telemetry_list,
            dose_trend=dose_trend,
            contradictions=drum_contradictions,
            history_events=list((archive_snap.get("history") or {}).get(ser, ())),
            instrumented_stage_set=instrumented_set,
            equipment_context=equipment_ctx.get(ser),
        )

        drum_ledgers[ser] = {
            "serial": ser,
            "level": level,
            "status": final_status,
            "db_location": db_info["db_location"] if db_info else None,
            "db_container": db_info["container"] if db_info else None,
            "zone": (db_info["zone"] if db_info and db_info["zone"] else (obs_list[-1]["zone"] if obs_list else None)),
            "intake_dose_msvh": intake_dose,
            "patrol_dose_msvh": dose_series[-1]["dose_msvh"] if dose_series else None,
            "dose_series": dose_series,
            "dose_trend": dose_trend,
            "telemetry": telemetry_list,
            "causal_chain": causal_chain,
            "intake_inspections": db_insp,
            "patrol_observations": obs_list,
            "verdicts": verdict_list,
            "contradictions": drum_contradictions,
            "timeline": timeline,
            "photos": photos_dedup[:4],
        }

    # ----- 4) 구역·슬롯 반복 결함 집계 (SLOT_RECURRING_DEFECT) -----
    zone_ledgers: Dict[str, Dict[str, Any]] = {}
    for vid, events in sorted(patrol["viewpoint_events"].items()):
        zone_id = extract_zone(vid) or "UNKNOWN"
        pallet_id = vid.split("_", 1)[0] if "_" in vid else vid
        failed_events = [e for e in events if e["missing"] or e["retake_count"] > 0 or not e["docking_ok"]]
        affected_drums = sorted({s for e in events for s in e["missing"]})
        total_retakes = sum(e["retake_count"] for e in events)
        zone_contradictions: List[Dict[str, Any]] = []
        # 단회 순찰에서의 일시적 재촬영 오탐을 막기 위해 최소 2회 이상 실패 누적을 필수로 요구합니다.
        if len(failed_events) >= 2 and (len(affected_drums) >= 2 or total_retakes >= 4):
            item = {
                "id": f"SLOT_RECURRING_DEFECT:{vid}",
                "code": "SLOT_RECURRING_DEFECT",
                "severity": "MEDIUM",
                "serial": None,
                "viewpoint": vid,
                "zone": zone_id,
                "summary": (
                    f"{vid} 에서 반복 재촬영/미판독 누적 "
                    f"(결함 회차 {len(failed_events)}회, 미확인 드럼 {len(affected_drums)}종, 재촬영 {total_retakes}회) "
                    f"→ 개별 드럼이 아닌 슬롯 조명·도킹 정렬·가림 점검 권장"
                ),
                "affected_drums": affected_drums,
                "failed_event_count": len(failed_events),
                "total_retakes": total_retakes,
                "recommended_action": "해당 촬영면 조명·정차 오프셋·장애물 가림 점검",
            }
            zone_contradictions.append(item)
            contradictions.append(item)

        zone_drums = sorted(
            ser for ser, d in drum_ledgers.items()
            if any(o["viewpoint"] == vid for o in d["patrol_observations"])
        )
        zone_ledgers[vid] = {
            "key": vid,
            "zone": zone_id,
            "pallet": pallet_id,
            "inspection_count": len(events),
            "total_retakes": total_retakes,
            "drums": zone_drums,
            "events": events,
            "contradictions": zone_contradictions,
        }

    # DB 보관소 전용 구역(Q1, Q2 등 순찰 면이 없는 구역)도 zone_ledgers 에 포함
    for zone_id in ("A", "B", "Q1", "Q2"):
        z_drums = sorted(ser for ser, d in drum_ledgers.items() if d.get("zone") == zone_id)
        if z_drums and zone_id not in zone_ledgers:
            z_contras = [c for c in contradictions if c.get("zone") == zone_id]
            zone_ledgers[zone_id] = {
                "key": zone_id,
                "zone": zone_id,
                "pallet": zone_id,
                "inspection_count": sum(
                    v["inspection_count"] for k, v in zone_ledgers.items()
                    if v.get("zone") == zone_id and k != zone_id
                ),
                "total_retakes": sum(
                    v["total_retakes"] for k, v in zone_ledgers.items()
                    if v.get("zone") == zone_id and k != zone_id
                ),
                "drums": z_drums,
                "events": [],
                "contradictions": z_contras,
            }

    # Cytoscape.js 그래프 요소 생성 (Zone -> Pallet/View -> Drum -> Contradiction)
    graph_elements = build_cytoscape_elements(drum_ledgers, zone_ledgers, contradictions)

    by_code: Dict[str, int] = defaultdict(int)
    for c in contradictions:
        by_code[str(c["code"])] += 1

    causal_chains = [
        d.get("causal_chain") or {}
        for d in drum_ledgers.values()
        if (d.get("causal_chain") or {}).get("root_cause") not in (None, "", "NORMAL")
    ]
    gt_labeled = sum(1 for cc in causal_chains if cc.get("ground_truth_status") in ("MATCHED", "MISMATCH"))
    gt_matched = sum(1 for cc in causal_chains if cc.get("ground_truth_status") == "MATCHED")
    gt_unlabeled = sum(1 for cc in causal_chains if cc.get("ground_truth_status") == "NO_GROUND_TRUTH")

    metrics = {
        "total_drums": len(drum_ledgers),
        "patrolled_drums": sum(1 for d in drum_ledgers.values() if d["patrol_observations"]),
        "total_contradictions": len(contradictions),
        "high_severity_count": sum(1 for c in contradictions if c["severity"] == "HIGH"),
        "by_code": dict(by_code),
        "recheck_opened": recheck_opened,
        "recheck_resolved": recheck_resolved,
        "recheck_resolution_rate": round(recheck_resolved / recheck_opened, 3) if recheck_opened else None,
        "in_progress_holds": in_progress_holds,
        "unverified_to_resolved": unverified_to_resolved,
        "rising_dose_drums": sum(
            1 for d in drum_ledgers.values()
            if (d.get("dose_trend") or {}).get("direction") == "RISING"
        ),
        "causal_findings_count": len(causal_chains),
        "unalarmed_suspects_count": sum(
            1 for d in drum_ledgers.values() if (d.get("causal_chain") or {}).get("unalarmed_suspect")
        ),
        "ground_truth_labeled": gt_labeled,
        "ground_truth_matched": gt_matched,
        "ground_truth_unlabeled": gt_unlabeled,
        "ground_truth_accuracy": round(gt_matched / gt_labeled, 3) if gt_labeled else None,
    }

    equipment_findings = analyze_equipment_health(patrol, archive_snap)

    return {
        "ok": True,
        "db_available": db_snap["available"],
        "patrol_available": patrol["available"],
        "drums": drum_ledgers,
        "zones": zone_ledgers,
        "contradictions": contradictions,
        "equipment_findings": equipment_findings,
        "metrics": metrics,
        "graph_elements": graph_elements,
    }


def evaluate_disposal_candidates(
    drum_ledgers: Dict[str, Dict[str, Any]],
    *,
    elapsed_by_serial: Dict[str, float],
    retention_sec: float = 300.0,
    remediate_sec: Optional[float] = None,
    allow_clean_clearance: bool = True,
    pallet_drums_map: Optional[Dict[str, Sequence[str]]] = None,
    already_disposed: Optional[set[str]] = None,
) -> Dict[str, Any]:
    """사전 처리 전환(`REMEDIATED`) 대상 및 보관 경과·폐기 조건 충족 드럼·빈 팔레트 목록을 계산합니다."""
    disposed_set = set(already_disposed or ())
    rem_sec = float(remediate_sec) if remediate_sec is not None else float(retention_sec) * 0.5
    remediable_drums: List[Dict[str, Any]] = []
    disposable_drums: List[Dict[str, Any]] = []

    for ser, ledger in sorted(drum_ledgers.items()):
        if ser in disposed_set or ledger.get("status") == "DISPOSED":
            continue
        elapsed = float(elapsed_by_serial.get(ser, 0.0))

        cc = ledger.get("causal_chain") or {}
        action_tier = str(cc.get("action_tier") or "")
        contras = ledger.get("contradictions") or []
        latest_dose = ledger.get("patrol_dose_msvh")
        if latest_dose is None:
            latest_dose = ledger.get("intake_dose_msvh")
        level = str(ledger.get("level") or "").upper()

        if action_tier in ("OVERPACK_ISOLATE", "RECHECK", "RELOCATE") and elapsed >= rem_sec:
            remediable_drums.append(
                {
                    "serial": ser,
                    "completed_action": action_tier,
                    "elapsed_sec": round(elapsed, 2),
                    "location": ledger.get("db_location"),
                    "container": ledger.get("db_container"),
                }
            )
            continue

        if elapsed < float(retention_sec):
            continue

        reason: Optional[str] = None
        if action_tier == "DISPOSE_REVIEW":
            reason = "DISPOSE_REVIEW_CONFIRMED"
        elif (
            allow_clean_clearance
            and not contras
            and level in ("LOW", "")
            and (latest_dose is None or float(latest_dose) <= 0.50)
        ):
            reason = "RETENTION_CLEARANCE"

        if reason:
            disposable_drums.append(
                {
                    "serial": ser,
                    "reason": reason,
                    "elapsed_sec": round(elapsed, 2),
                    "location": ledger.get("db_location"),
                    "container": ledger.get("db_container"),
                }
            )
            disposed_set.add(ser)

    disposable_pallets: List[str] = []
    for pid, members in sorted((pallet_drums_map or {}).items()):
        member_list = [str(m).strip() for m in members if str(m).strip()]
        if member_list and all(m in disposed_set for m in member_list):
            disposable_pallets.append(pid)

    return {
        "remediable_drums": remediable_drums,
        "disposable_drums": disposable_drums,
        "disposable_pallets": disposable_pallets,
    }


def build_cytoscape_elements(
    drum_ledgers: Dict[str, Dict[str, Any]],
    zone_ledgers: Dict[str, Dict[str, Any]],
    contradictions: List[Dict[str, Any]],
) -> Dict[str, List[Dict[str, Any]]]:
    """Cytoscape.js 에서 바로 렌더링할 수 있는 `nodes` / `edges` 목록을 생성합니다."""
    nodes: Dict[str, Dict[str, Any]] = {}
    edges: List[Dict[str, Any]] = []
    seen_edges: set[Tuple[str, str, str]] = set()

    def add_node(node_id: str, label: str, kind: str, **extra: Any) -> None:
        if node_id not in nodes:
            nodes[node_id] = {"data": {"id": node_id, "label": label, "kind": kind, **extra}}

    def add_edge(src: str, dst: str, rel: str, **extra: Any) -> None:
        key = (src, dst, rel)
        if key in seen_edges:
            return
        seen_edges.add(key)
        edges.append(
            {
                "data": {
                    "id": f"e:{src}:{rel}:{dst}",
                    "source": src,
                    "target": dst,
                    "rel": rel,
                    **extra,
                }
            }
        )

    # 구역 & 촬영면 노드
    for zkey, z in zone_ledgers.items():
        zone_id = z["zone"]
        z_node = f"zone:{zone_id}"
        add_node(
            z_node,
            f"구역 {zone_id}",
            "zone",
            wiki_kind="zone",
            wiki_key=zone_id,
            status="WARN" if z["contradictions"] else "OK",
        )
        if zkey != zone_id:
            v_node = f"view:{zkey}"
            add_node(
                v_node,
                zkey,
                "viewpoint",
                wiki_kind="zone",
                wiki_key=zkey,
                status="WARN" if z["contradictions"] else "OK",
            )
            add_edge(v_node, z_node, "inZone")

    # 드럼 노드 & 위치/관측 간선
    for ser, d in drum_ledgers.items():
        d_node = f"drum:{ser}"
        add_node(
            d_node,
            ser,
            "drum",
            wiki_kind="drum",
            wiki_key=ser,
            level=d.get("level") or "",
            status=d["status"],
            dose_msvh=d.get("patrol_dose_msvh") if d.get("patrol_dose_msvh") is not None else d.get("intake_dose_msvh"),
        )
        if d.get("zone"):
            z_node = f"zone:{d['zone']}"
            add_node(z_node, f"구역 {d['zone']}", "zone", wiki_kind="zone", wiki_key=d["zone"], status="OK")
            add_edge(d_node, z_node, "storedIn")
        for o in d.get("patrol_observations") or ():
            vid = o.get("viewpoint")
            if vid:
                v_node = f"view:{vid}"
                add_node(v_node, vid, "viewpoint", wiki_kind="zone", wiki_key=vid, status="OK")
                add_edge(d_node, v_node, "observedAt", ok=bool(o.get("read_ok")))

    # 모순/사건 노드
    for c in contradictions:
        c_node = f"incident:{c['id']}"
        add_node(
            c_node,
            f"{c['code']}",
            "incident",
            severity=c["severity"],
            code=c["code"],
            summary=c["summary"],
            wiki_kind="drum" if c.get("serial") else "zone",
            wiki_key=c["serial"] if c.get("serial") else (c.get("viewpoint") or c.get("zone") or ""),
        )
        if c.get("serial"):
            add_edge(f"drum:{c['serial']}", c_node, "hasContradiction", severity=c["severity"])
        if c.get("viewpoint") and f"view:{c['viewpoint']}" in nodes:
            add_edge(c_node, f"view:{c['viewpoint']}", "atViewpoint", severity=c["severity"])
        elif c.get("zone") and f"zone:{c['zone']}" in nodes:
            add_edge(c_node, f"zone:{c['zone']}", "inZone", severity=c["severity"])

    return {"nodes": list(nodes.values()), "edges": edges}
