"""전 공정(반입·ARM·지게차·순찰) 텔레메트리를 독립 `lifecycle_archive.sqlite` 에 수집하는 ROS 2 노드.

- `main` 의 기존 ROS 2 통신 노드(`nuclear_intake`, `nuclear_fleet_nav`, `nuclear_dashboard` 등)를
  수정하지 않고 읽기 전용으로 구독해 `lifecycle_archive.sqlite` (`drum_history` + `process_telemetry`)에 적재합니다.
- `injection_mode`:
  - `hybrid` (기본): 결정론적 시연 프리셋(5개 공정 유형) + 나머지 드럼 정상 범위 랜덤 노이즈
  - `random`: 등록 드럼 중 무작위 비율(`anomaly_rate`)에 6대 공정 이상을 랜덤 주입
  - `off`: 실측 ROS 2 토픽 값만 기록
"""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import json
import math
from pathlib import Path
import random
import re
import sqlite3
from typing import Any, Dict, Iterable, List, Optional, Sequence

from .fault_injection import DRUM_GAP_SEC, STAGE_SEQUENCE, STEP_SEC, baseline_rows, generate_drum, generate_line
from .lifecycle import METRIC_THRESHOLDS, infer_ground_truth_cause

# 순수 Python 코어는 rclpy 없이도 테스트/오프라인 시딩 가능
TELEMETRY_SCHEMA_SQL = """
CREATE TABLE IF NOT EXISTS drum_history (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    occurred_at TEXT NOT NULL,
    serial TEXT NOT NULL,
    stage TEXT NOT NULL,
    source TEXT NOT NULL,
    level TEXT,
    location TEXT,
    container TEXT,
    dose_msvh REAL,
    label_status TEXT,
    defect TEXT,
    route TEXT,
    detail_json TEXT NOT NULL DEFAULT '{}',
    event_key TEXT UNIQUE,
    run_id TEXT NOT NULL DEFAULT 'default',
    robot_id TEXT
);
CREATE TABLE IF NOT EXISTS process_telemetry (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    run_id TEXT NOT NULL DEFAULT 'default',
    occurred_at TEXT NOT NULL,
    serial TEXT NOT NULL,
    stage TEXT NOT NULL,
    robot_id TEXT NOT NULL,
    metric_name TEXT NOT NULL,
    metric_value REAL NOT NULL,
    unit TEXT NOT NULL DEFAULT '',
    threshold_min REAL,
    threshold_max REAL,
    anomaly_flag INTEGER NOT NULL DEFAULT 0,
    ground_truth_cause TEXT,
    detail_json TEXT NOT NULL DEFAULT '{}'
);
CREATE INDEX IF NOT EXISTS idx_telemetry_serial_time ON process_telemetry(serial, occurred_at, id);
CREATE INDEX IF NOT EXISTS idx_telemetry_run_serial ON process_telemetry(run_id, serial);
CREATE INDEX IF NOT EXISTS idx_telemetry_anomaly ON process_telemetry(anomaly_flag, serial);
"""

HYBRID_PRESETS: List[Dict[str, Any]] = [
    {
        "serial": "2026100002",
        "ground_truth_cause": "TRANSIT_IMPACT_DAMAGE",
        "events": [
            ("INTAKE_GATED", "intake_gate", "intake_dose_msvh", 0.24, "mSv/h", None, 0.50),
            ("STORAGE_TRANSIT", "forklift_b", "travel_speed_mps", 1.82, "m/s", None, 1.20),
            ("STORAGE_TRANSIT", "forklift_b", "max_tilt_deg", 11.8, "deg", None, 8.0),
            ("STORAGE_TRANSIT", "forklift_b", "impact_g", 2.7, "g", None, 2.0),
        ],
    },
    {
        "serial": "2026101001",
        "ground_truth_cause": "SEAL_FASTENING_DEFECT",
        "events": [
            ("INTAKE_GATED", "intake_gate", "intake_dose_msvh", 0.26, "mSv/h", None, 0.50),
            ("SEALED", "arm3_doosan", "bolt_torque_nm", 24.0, "Nm", 35.0, 55.0),
            ("SEALED", "arm3_doosan", "lid_gap_mm", 2.4, "mm", None, 0.8),
        ],
    },
    {
        "serial": "2026200003",
        "ground_truth_cause": "ARM_HANDLING_DAMAGE",
        "events": [
            ("INTAKE_GATED", "intake_gate", "intake_dose_msvh", 1.05, "mSv/h", None, 2.00),
            ("PALLETIZED", "arm1_fanuc", "grip_force_n", 860.0, "N", None, 600.0),
        ],
    },
    {
        "serial": "2026201000",
        "ground_truth_cause": "CONTAINMENT_DEGRADATION",
        "events": [
            ("INTAKE_GATED", "intake_gate", "intake_dose_msvh", 1.10, "mSv/h", None, 2.00),
            ("PATROL_CONFIRMED", "nova_carter", "temp_c", 52.3, "C", None, 45.0),
            ("PATROL_CONFIRMED", "nova_carter", "voc_ppm", 18.5, "ppm", None, 10.0),
        ],
    },
    {
        "serial": "2026100011",
        "ground_truth_cause": "INTAKE_DEFECT_PASS_THROUGH",
        "events": [
            ("INTAKE_GATED", "intake_gate", "intake_dose_msvh", 1.25, "mSv/h", None, 0.50),
        ],
    },
]

RANDOM_ANOMALY_TEMPLATES: List[Dict[str, Any]] = [
    {
        "ground_truth_cause": "TRANSIT_IMPACT_DAMAGE",
        "events": [
            ("STORAGE_TRANSIT", "forklift_b", "travel_speed_mps", (1.45, 2.10), "m/s", None, 1.20),
            ("STORAGE_TRANSIT", "forklift_b", "max_tilt_deg", (9.0, 14.5), "deg", None, 8.0),
            ("STORAGE_TRANSIT", "forklift_b", "impact_g", (2.2, 3.5), "g", None, 2.0),
        ],
    },
    {
        "ground_truth_cause": "SEAL_FASTENING_DEFECT",
        "events": [
            ("SEALED", "arm3_doosan", "bolt_torque_nm", (18.0, 31.0), "Nm", 35.0, 55.0),
            ("SEALED", "arm3_doosan", "lid_gap_mm", (1.2, 3.0), "mm", None, 0.8),
        ],
    },
    {
        "ground_truth_cause": "ARM_HANDLING_DAMAGE",
        "events": [
            ("PALLETIZED", "arm1_fanuc", "grip_force_n", (680.0, 960.0), "N", None, 600.0),
        ],
    },
    {
        "ground_truth_cause": "DECON_INSUFFICIENT",
        "events": [
            ("DECON_DONE", "decon_booth", "residual_bq_cm2", (4.5, 9.2), "Bq/cm2", None, 4.0),
        ],
    },
    {
        "ground_truth_cause": "CONTAINMENT_DEGRADATION",
        "events": [
            ("PATROL_CONFIRMED", "nova_carter", "temp_c", (47.0, 62.0), "C", None, 45.0),
            ("PATROL_CONFIRMED", "nova_carter", "voc_ppm", (12.0, 28.0), "ppm", None, 10.0),
        ],
    },
]


class TelemetryArchiveCollector:
    """독립 `lifecycle_archive.sqlite` 에 전 공정 텔레메트리를 기록·시딩하는 순수 Python 코어."""

    def __init__(
        self,
        archive_db_path: Path | str,
        *,
        run_id: Optional[str] = None,
        injection_mode: str = "hybrid",
        anomaly_rate: float = 0.10,
        seed: Optional[int] = None,
        multi_fault_prob: float = 0.25,
        decoy_prob: float = 0.04,
        seq_fault_prob: float = 0.30,
        alarm_prob: float = 0.0,
        episode_prob: float = 0.0,
        miss_prob: float = 0.0,
        drums_db_path: Optional[Path | str] = None,
    ) -> None:
        self.archive_db_path = Path(archive_db_path)
        # 반입 이력(매니저가 쓰는 drums.db). 실제 이벤트의 드럼 번호(#N)·오버팩 번호를 시리얼로 바꾸는 데만 읽습니다.
        self.drums_db_path = Path(drums_db_path) if drums_db_path else None
        self._unit_to_index: Dict[int, int] = {}
        self.archive_db_path.parent.mkdir(parents=True, exist_ok=True)
        self.run_id = run_id or datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        self.injection_mode = str(injection_mode or "hybrid").strip().lower()
        self.anomaly_rate = max(0.0, min(float(anomaly_rate), 1.0))
        self.multi_fault_prob = max(0.0, min(float(multi_fault_prob), 1.0))
        self.decoy_prob = max(0.0, min(float(decoy_prob), 1.0))
        self.seq_fault_prob = max(0.0, min(float(seq_fault_prob), 1.0))
        # 고장 드럼을 고정 센서가 감지해 역추적을 시작시킬 확률. 0 이면 알람을 넣지 않음 (순찰·실제 센서가 트리거)
        self.alarm_prob = max(0.0, min(float(alarm_prob), 1.0))
        # 0 보다 크면 random 모드가 드럼을 시리얼 순서대로(반입 순서) 시각을 벌려 만들고, 장비마다 이 확률로 열화 구간이 시작돼
        # 그 장비를 거친 연속 드럼에 같은 원인이 몰립니다 (장비 상태 전파 시험용). 0 이면 이전처럼 드럼마다 독립.
        self.episode_prob = max(0.0, min(float(episode_prob), 1.0))
        self.miss_prob = max(0.0, min(float(miss_prob), 1.0))  # 측정 기록이 빠질 확률 (episode_prob > 0 일 때만 적용)
        self.rng = random.Random(seed)
        self._init_db()

    def _init_db(self) -> None:
        con = sqlite3.connect(self.archive_db_path, timeout=5)
        try:
            con.execute("PRAGMA busy_timeout = 5000")
            try:
                con.execute("PRAGMA journal_mode = WAL")
            except sqlite3.OperationalError:
                pass
            con.executescript(TELEMETRY_SCHEMA_SQL)
            cols = {r[1] for r in con.execute("PRAGMA table_info(process_telemetry)").fetchall()}
            if "ground_truth_cause" not in cols:
                con.execute("ALTER TABLE process_telemetry ADD COLUMN ground_truth_cause TEXT")
            con.execute("CREATE INDEX IF NOT EXISTS idx_telemetry_ground_truth ON process_telemetry(ground_truth_cause, serial)")
            con.commit()
        finally:
            con.close()

    def record(
        self,
        *,
        serial: str,
        stage: str,
        robot_id: str,
        metric_name: str,
        metric_value: float,
        unit: str = "",
        threshold_min: Optional[float] = None,
        threshold_max: Optional[float] = None,
        occurred_at: Optional[str] = None,
        ground_truth_cause: Optional[str] = None,
        detail: Optional[Dict[str, Any]] = None,
        infer_ground_truth: bool = True,
    ) -> None:
        val = float(metric_value)
        is_anom = (
            (threshold_min is not None and val < float(threshold_min))
            or (threshold_max is not None and val > float(threshold_max))
        )
        gt = (
            str(ground_truth_cause).strip()
            if ground_truth_cause
            else (infer_ground_truth_cause(stage, robot_id, metric_name) if is_anom and infer_ground_truth else None)
        )
        ts = occurred_at or datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
        con = sqlite3.connect(self.archive_db_path, timeout=5)
        try:
            con.execute(
                """
                INSERT INTO process_telemetry(
                    run_id, occurred_at, serial, stage, robot_id,
                    metric_name, metric_value, unit, threshold_min, threshold_max,
                    anomaly_flag, ground_truth_cause, detail_json
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                (
                    self.run_id,
                    ts,
                    str(serial).strip(),
                    str(stage).strip().upper(),
                    str(robot_id).strip(),
                    str(metric_name).strip(),
                    round(val, 4),
                    str(unit or ""),
                    threshold_min,
                    threshold_max,
                    1 if is_anom else 0,
                    gt,
                    json.dumps(detail or {}, ensure_ascii=False),
                ),
            )
            con.commit()
        finally:
            con.close()

    def seed_facility_baseline(self, serials: Sequence[str]) -> int:
        """확장 보관소 드럼 목록에 대해 선택된 모드(`hybrid`/`random`/`off`)로 전 공정 베이스라인을 적재합니다.

        모든 드럼은 반입→제염→적재→밀봉→이송→보관 순서의 완전한 공정 기록(단계별 시각 포함)을 갖습니다.
        `random` 모드는 `fault_injection.generate_drum` 으로 부분 관측·공유 증상·오탐·복합 고장·순서 결함을 섞어 넣습니다.
        """
        if self.injection_mode == "off":
            return 0
        serial_list = sorted({str(s).strip() for s in serials if str(s).strip()})
        if not serial_list:
            return 0

        preset_map = {p["serial"]: p for p in HYBRID_PRESETS}
        now = datetime.now(timezone.utc).replace(tzinfo=None, microsecond=0)
        # 드럼마다 처리 시각을 `DRUM_GAP_SEC` 씩 벌립니다 (시리얼 순서 = 처리 순서, 마지막 드럼이 지금 끝남).
        # 같은 시각으로 넣으면 장비 상태 전파가 '앞뒤 이웃' 을 시리얼 순서로 임의로 고르게 됩니다.
        first_t0 = now - timedelta(seconds=DRUM_GAP_SEC * len(serial_list) + STEP_SEC * len(STAGE_SEQUENCE))
        t0_by_serial = {ser: first_t0 + timedelta(seconds=DRUM_GAP_SEC * i) for i, ser in enumerate(serial_list)}
        rows: List[tuple] = []
        mode_tag = {"hybrid": "hybrid_preset", "random": "random_injected"}.get(self.injection_mode, self.injection_mode)

        line_by_serial: Dict[str, Dict[str, Any]] = {}
        if self.injection_mode == "random" and self.episode_prob > 0.0:
            def _dose_kwargs(s: str) -> Dict[str, Any]:
                low = s.startswith("20261")
                return {"intake_range": (0.18, 0.34) if low else (0.85, 1.35), "intake_max": 0.50 if low else 2.00}

            line_by_serial = {sc["serial"]: sc for sc in generate_line(
                self.rng, len(serial_list), first_t0, serials=serial_list, drum_kwargs=_dose_kwargs,
                base_fault_prob=self.anomaly_rate, episode_prob=self.episode_prob, miss_prob=self.miss_prob,
                decoy_prob=self.decoy_prob, seq_fault_prob=self.seq_fault_prob, alarm_prob=self.alarm_prob,
            )}

        for ser in serial_list:
            t0 = t0_by_serial[ser]
            is_low = ser.startswith("20261")
            intake_range = (0.18, 0.34) if is_low else (0.85, 1.35)
            intake_max = 0.50 if is_low else 2.00
            if ser in line_by_serial:
                drum_rows = line_by_serial[ser]["rows"]
            elif self.injection_mode == "random":
                scen = generate_drum(
                    self.rng, ser, t0, intake_range=intake_range, intake_max=intake_max,
                    fault_prob=self.anomaly_rate, multi_prob=self.multi_fault_prob,
                    decoy_prob=self.decoy_prob, seq_fault_prob=self.seq_fault_prob, alarm_prob=self.alarm_prob,
                )
                drum_rows = scen["rows"]
            else:
                drum_rows = baseline_rows(self.rng, t0, intake_range=intake_range, intake_max=intake_max)
                preset = preset_map.get(ser) if self.injection_mode == "hybrid" else None
                if preset:
                    preset_gt = str(preset.get("ground_truth_cause") or "").strip() or None
                    by_key = {(r["stage"], r["metric_name"]): r for r in drum_rows}
                    for stage, robot_id, mname, mval, unit, tmin, tmax in preset["events"]:
                        is_anom = bool((tmin is not None and mval < tmin) or (tmax is not None and mval > tmax))
                        row = by_key.get((stage, mname))
                        if row is None:
                            idx = list(STAGE_SEQUENCE).index(stage) if stage in STAGE_SEQUENCE else 0
                            row = {"occurred_at": (t0 + timedelta(seconds=STEP_SEC * idx)).strftime("%Y-%m-%d %H:%M:%S"),
                                   "stage": stage, "robot_id": robot_id, "metric_name": mname}
                            drum_rows.append(row)
                        row.update({"robot_id": robot_id, "metric_value": float(mval), "unit": unit,
                                    "threshold_min": tmin, "threshold_max": tmax, "anomaly": is_anom,
                                    "ground_truth_cause": preset_gt if is_anom else None})
            for r in drum_rows:
                rows.append((
                    self.run_id, r["occurred_at"], ser, r["stage"], r["robot_id"], r["metric_name"],
                    round(float(r["metric_value"]), 4), r["unit"], r["threshold_min"], r["threshold_max"],
                    1 if r["anomaly"] else 0, r["ground_truth_cause"],
                    json.dumps({"mode": mode_tag}, ensure_ascii=False),
                ))

        con = sqlite3.connect(self.archive_db_path, timeout=5)
        try:
            con.executemany(
                """
                INSERT INTO process_telemetry(
                    run_id, occurred_at, serial, stage, robot_id,
                    metric_name, metric_value, unit, threshold_min, threshold_max,
                    anomaly_flag, ground_truth_cause, detail_json
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
                """,
                rows,
            )
            con.commit()
        finally:
            con.close()
        return len(rows)

    def _record_metric(
        self,
        *,
        serial: str,
        stage: str,
        robot_id: str,
        metric_name: str,
        metric_value: float,
        threshold_key: Optional[str] = None,
        detail: Optional[Dict[str, Any]] = None,
    ) -> bool:
        """공용 임계값 테이블(`METRIC_THRESHOLDS`) 기준으로 실측 텔레메트리를 기록합니다."""
        spec = METRIC_THRESHOLDS.get(threshold_key or metric_name) or {}
        tmin = spec.get("min")
        tmax = spec.get("max")
        unit = str(spec.get("unit") or "")
        val = float(metric_value)
        is_anom = (
            (tmin is not None and val < float(tmin))
            or (tmax is not None and val > float(tmax))
        )
        self.record(
            serial=serial,
            stage=stage,
            robot_id=robot_id,
            metric_name=metric_name,
            metric_value=val,
            unit=unit,
            threshold_min=tmin,
            threshold_max=tmax,
            detail=detail,
        )
        return is_anom

    def ingest_forklift_state(
        self,
        data: Dict[str, Any],
        *,
        active_serial: str,
        speed_scale: float = 2.5,
    ) -> str:
        """`/forklift_b/state` JSON 에서 활성 드럼 시리얼을 추적하고 속도·기울기·충격 이상을 기록합니다."""
        resolved_serial = active_serial
        for key in ("serial", "drum_serial", "target_serial", "target"):
            raw = str(data.get(key) or "")
            m = re.search(r"(2026\d{6})", raw)
            if m:
                resolved_serial = m.group(1)
                break

        detail = {
            "mode": "ros2_live",
            "mission": data.get("mission"),
            "zone_id": data.get("zone_id"),
        }
        speed = data.get("speed_mps")
        if speed is not None:
            eff_speed = abs(float(speed)) / max(0.25, float(speed_scale))
            if eff_speed > float(METRIC_THRESHOLDS["travel_speed_mps"]["max"]):
                self._record_metric(
                    serial=resolved_serial,
                    stage="STORAGE_TRANSIT",
                    robot_id="forklift_b",
                    metric_name="travel_speed_mps",
                    metric_value=eff_speed,
                    detail=detail,
                )
        for mkey, dkey in (("max_tilt_deg", "tilt_deg"), ("max_tilt_deg", "max_tilt_deg"), ("impact_g", "impact_g"), ("fork_shock_g", "fork_shock_g")):
            raw_v = data.get(dkey)
            if raw_v is not None:
                tmax = METRIC_THRESHOLDS[mkey]["max"]
                if float(raw_v) > float(tmax):
                    self._record_metric(
                        serial=resolved_serial,
                        stage="STORAGE_TRANSIT",
                        robot_id="forklift_b",
                        metric_name=mkey,
                        metric_value=float(raw_v),
                        detail=detail,
                    )
        return resolved_serial

    def ingest_arm_state(
        self,
        arm_id: str,
        data: Dict[str, Any],
        *,
        active_serial: str,
    ) -> Optional[str]:
        """`/arm_1/state`, `/arm_2/state`, `/arm_3/state` 중단·오류 이벤트를 기록합니다."""
        reason = str(data.get("aborted_reason") or data.get("paused_reason") or "").strip()
        if not reason:
            return None
        target = str(data.get("target") or "")
        m = re.search(r"(2026\d{6})", target)
        serial = m.group(1) if m else active_serial
        arm_norm = str(arm_id or "arm1").strip().lower()
        if "3" in arm_norm:
            stage, robot_id, mname, gt = "SEALED", "arm3_doosan", "bolt_torque_nm", "SEAL_FASTENING_DEFECT"
            val, unit, tmin, tmax = 0.0, "Nm", 35.0, 55.0
        else:
            stage, robot_id, mname, gt = "PALLETIZED", f"{arm_norm}_fanuc", "arm_impact_g", "ARM_HANDLING_DAMAGE"
            val, unit, tmin, tmax = 2.5, "g", None, 2.0
        self.record(
            serial=serial,
            stage=stage,
            robot_id=robot_id,
            metric_name=mname,
            metric_value=val,
            unit=unit,
            threshold_min=tmin,
            threshold_max=tmax,
            ground_truth_cause=gt,
            detail={"mode": "ros2_live", "reason": reason, "phase": data.get("phase")},
        )
        return reason

    # ── 실제 시뮬 이벤트 (/intake/sim/arm1/events, /intake/sim/arm3/events) ──
    # 지표와 임계값은 시뮬이 스스로 쓰는 판정 기준을 그대로 옮긴 것입니다 (palletizer.py · seal.yaml). 시뮬에는 충격(g) · 체결 토크
    # (정지 토크가 0.05~0.07 N·m 로 거의 일정) 같은 값이 없어서, 있는 값(놓기 오차 · 기울기 · 볼트 머리 높이 오차)만 씁니다.

    def _lookup_serial(self, sql: str, arg: Any) -> Optional[str]:
        if self.drums_db_path is None or not self.drums_db_path.is_file():
            return None
        try:
            con = sqlite3.connect(f"file:{self.drums_db_path}?mode=ro", uri=True, timeout=2)
            try:
                row = con.execute(sql, (arg,)).fetchone()
            finally:
                con.close()
        except sqlite3.Error:
            return None
        return str(row[0]) if row and row[0] else None

    def serial_for_drum_index(self, index: Any) -> Optional[str]:
        """반입 드럼 번호(#N) → 시리얼. 가장 최근에 그 번호로 게이트를 통과한 드럼."""
        try:
            n = int(index)
        except (TypeError, ValueError):
            return None
        return self._lookup_serial(
            "SELECT serial FROM drum_history WHERE stage='INTAKE_GATED' AND json_extract(detail_json,'$.drum_index')=? "
            "ORDER BY id DESC LIMIT 1", n)

    def note_arm2_event(self, event: Dict[str, Any]) -> None:
        """ARM #2 포장 이벤트(op=pack, unit=오버팩 번호, index=드럼 번호)에서 오버팩 번호 → 드럼 번호를 익힙니다.
        매니저의 오버팩 번호(drum_history.container)는 시뮬의 번호와 다르므로(저장 시딩이 1, 2 를 쓰고 있음) 쓰지 않습니다."""
        if str(event.get("op") or "") != "pack" or event.get("unit") is None or event.get("index") is None:
            return
        try:
            self._unit_to_index[int(event["unit"])] = int(event["index"])
        except (TypeError, ValueError):
            return

    def serial_for_overpack(self, unit: Any) -> Optional[str]:
        """시뮬 오버팩 번호 → 그 안의 드럼 시리얼 (ARM #2 포장 이벤트로 익힌 드럼 번호를 이력에서 시리얼로)."""
        try:
            index = self._unit_to_index.get(int(unit))
        except (TypeError, ValueError):
            return None
        return None if index is None else self.serial_for_drum_index(index)

    def ingest_arm1_event(self, event: Dict[str, Any]) -> bool:
        """ARM #1 `palletize` 결과(placed/dropped)를 기록합니다: 놓지 못해 치운 것, 놓은 드럼의 기울기(시뮬 기준 3 도)."""
        if str(event.get("op") or "") != "palletize" or str(event.get("outcome") or "") not in ("placed", "dropped"):
            return False
        ser = self.serial_for_drum_index(event.get("index"))
        if not ser:
            return False
        detail = {"mode": "ros2_live", "job": event.get("job"), "grade": event.get("grade"), "slot": event.get("slot")}
        self.record(serial=ser, stage="PALLETIZED", robot_id="arm1_fanuc", metric_name="palletize_dropped",
                    metric_value=1.0 if event.get("outcome") == "dropped" else 0.0, unit="", threshold_max=0.5, detail=detail,
                    infer_ground_truth=False)
        tilt = (event.get("record") or {}).get("place_tilt_deg")
        if tilt is not None:
            self.record(serial=ser, stage="PALLETIZED", robot_id="arm1_fanuc", metric_name="place_tilt_deg",
                        metric_value=float(tilt), unit="deg", threshold_max=3.0, detail=detail, infer_ground_truth=False)
        return True

    def ingest_arm3_event(self, event: Dict[str, Any]) -> bool:
        """ARM #3 볼트 하나가 끝났을 때(bolt_done) 머리 높이 오차를 기록합니다. 시뮬의 체결 판정은 -6 ~ +2 mm."""
        if str(event.get("outcome") or "") != "bolt_done":
            return False
        rec = event.get("record") or {}
        err = rec.get("head_error_mm")
        if err is None:
            return False
        ser = self.serial_for_overpack(event.get("unit"))
        if not ser:
            return False
        self.record(serial=ser, stage="SEALED", robot_id="arm3_doosan", metric_name="bolt_head_error_mm",
                    metric_value=float(err), unit="mm", threshold_min=-6.0, threshold_max=2.0,
                    detail={"mode": "ros2_live", "bolt": event.get("bolt"), "unit": event.get("unit"),
                            "stopped_by": rec.get("stopped_by"), "seated": event.get("seated")},
                    infer_ground_truth=False)
        return True

    def ingest_arm3_status(self, data: Dict[str, Any]) -> bool:
        """`/intake/arm3/status` JSON 에서 체결 토크·뚜껑 간격 실측치를 기록합니다."""
        ser = str(data.get("serial") or "").strip()
        if not ser:
            return False
        recorded = False
        detail = {"mode": "ros2_live"}
        if data.get("bolt_torque_nm") is not None:
            self._record_metric(
                serial=ser,
                stage="SEALED",
                robot_id="arm3_doosan",
                metric_name="bolt_torque_nm",
                metric_value=float(data["bolt_torque_nm"]),
                detail=detail,
            )
            recorded = True
        if data.get("lid_gap_mm") is not None:
            self._record_metric(
                serial=ser,
                stage="SEALED",
                robot_id="arm3_doosan",
                metric_name="lid_gap_mm",
                metric_value=float(data["lid_gap_mm"]),
                detail=detail,
            )
            recorded = True
        return recorded

    def ingest_cam_verdict(self, camera: str, data: Dict[str, Any]) -> bool:
        """`/intake/cam1|cam2/verdict` 에서 반입 선량·외관 결함 판정을 기록합니다."""
        ser = str(data.get("serial") or "").strip()
        if not ser:
            return False
        detail = {"mode": "ros2_live", "camera": camera, "defect": data.get("defect")}
        recorded = False
        if data.get("dose_msvh") is not None:
            tkey = "intake_dose_msvh_low" if ser.startswith("20261") else "intake_dose_msvh_mid"
            self._record_metric(
                serial=ser,
                stage="INTAKE_GATED",
                robot_id=f"intake_{camera}",
                metric_name="intake_dose_msvh",
                metric_value=float(data["dose_msvh"]),
                threshold_key=tkey,
                detail=detail,
            )
            recorded = True
        for mname in ("dent_score", "corrosion_score"):
            if data.get(mname) is not None:
                self._record_metric(
                    serial=ser,
                    stage="INTAKE_GATED",
                    robot_id=f"intake_{camera}",
                    metric_name=mname,
                    metric_value=float(data[mname]),
                    detail=detail,
                )
                recorded = True
        return recorded


def _extract_serials_from_zones(zones_file: Optional[Path]) -> List[str]:
    """`facility_zones.yaml` 의 `storage_zones` 에서 예상 드럼 일련번호 목록을 추출합니다."""
    if zones_file is None or not zones_file.is_file():
        return []
    try:
        import yaml
        from nuclear_fleet_nav.pallet_inspection import build_viewpoints

        zones = yaml.safe_load(zones_file.read_text(encoding="utf-8"))
        out: set[str] = set()
        for view in build_viewpoints(zones):
            for drum in view.drums:
                out.add(str(drum.serial))
        return sorted(out)
    except Exception:
        return []


def main(args=None) -> int:
    """ROS 2 전 공정 텔레메트리 수집 노드 엔트리포인트 (`main` 노드 비침범 구독)."""
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class TelemetryCollectorNode(Node):
        def __init__(self) -> None:
            super().__init__("telemetry_collector")
            self.declare_parameter("log_dir", "logs")
            self.declare_parameter("injection_mode", "hybrid")
            self.declare_parameter("anomaly_rate", 0.10)
            self.declare_parameter("alarm_prob", 0.0)
            self.declare_parameter("episode_prob", 0.0)
            self.declare_parameter("miss_prob", 0.0)
            self.declare_parameter("drums_db", "")
            self.declare_parameter("zones_file", "")

            log_dir = Path(str(self.get_parameter("log_dir").value)).expanduser()
            log_dir.mkdir(parents=True, exist_ok=True)
            mode = str(self.get_parameter("injection_mode").value)
            rate = float(self.get_parameter("anomaly_rate").value)
            zones_raw = str(self.get_parameter("zones_file").value).strip()

            self.collector = TelemetryArchiveCollector(
                log_dir / "lifecycle_archive.sqlite",
                injection_mode=mode,
                anomaly_rate=rate,
                alarm_prob=float(self.get_parameter("alarm_prob").value),
                episode_prob=float(self.get_parameter("episode_prob").value),
                miss_prob=float(self.get_parameter("miss_prob").value),
                drums_db_path=str(self.get_parameter("drums_db").value).strip() or None,
            )
            self._active_forklift_serial = "2026100002"
            self._last_fork_speed = 0.0
            self._last_arm_reasons: Dict[str, str] = {}

            # 카탈로그 드럼 목록 기반 초기 베이스라인 적재
            zones_path = Path(zones_raw) if zones_raw else None
            if zones_path is None or not zones_path.is_file():
                for cand in (
                    Path(__file__).resolve().parents[4] / "nuclear_fleet_nav" / "config" / "facility_zones.yaml",
                    Path.cwd() / "isaacsim" / "scene" / "facility" / "config" / "facility_zones.yaml",
                ):
                    if cand.is_file():
                        zones_path = cand
                        break
            serials = _extract_serials_from_zones(zones_path)
            seeded = self.collector.seed_facility_baseline(serials)

            # main 의 기존 ROS 2 토픽을 읽기 전용으로 구독 (main 코드 무수정)
            self.create_subscription(Odometry, "/forklift_b/odom", self._on_forklift_odom, 10)
            self.create_subscription(Odometry, "/forklift/odom", self._on_forklift_odom, 10)
            self.create_subscription(String, "/forklift_b/state", self._on_forklift_state, 10)
            for arm_topic, arm_id in (("/arm_1/state", "arm_1"), ("/arm_2/state", "arm_2"), ("/arm_3/state", "arm_3")):
                self.create_subscription(
                    String,
                    arm_topic,
                    lambda m, aid=arm_id: self._on_arm_state(aid, m),
                    10,
                )
            self.create_subscription(String, "/intake/arm3/status", self._on_arm3_status, 10)
            # 실제 시뮬이 내보내는 팔 이벤트 (드럼 번호 · 오버팩 번호는 drums_db 의 반입 이력으로 시리얼로 바꿈)
            self.create_subscription(String, "/intake/sim/arm1/events", self._on_arm1_event, 50)
            self.create_subscription(String, "/intake/sim/arm2/events", self._on_arm2_event, 50)
            self.create_subscription(String, "/intake/sim/arm3/events", self._on_arm3_event, 50)
            try:
                from nuclear_interfaces.msg import DrumVerdict

                for cam in ("cam1", "cam2"):
                    self.create_subscription(
                        DrumVerdict,
                        f"/intake/{cam}/verdict",
                        lambda m, c=cam: self._on_cam_verdict(c, m),
                        10,
                    )
            except ImportError:
                pass
            self.get_logger().info(
                f"[TELEMETRY] lifecycle_archive.sqlite 준비: {self.collector.archive_db_path} "
                f"| mode={mode} | seeded={seeded} rows ({len(serials)} drums)"
            )

        def _forklift_scale(self) -> float:
            import os
            try:
                return max(0.25, min(float(os.environ.get("FORKLIFT_SPEED_SCALE", "2.5")), 4.0))
            except ValueError:
                return 2.5

        def _on_forklift_odom(self, msg: Odometry) -> None:
            scale = self._forklift_scale()
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            # 시뮬레이션 배속(FORKLIFT_SPEED_SCALE)을 정규화한 실제 환산 속도 기준으로 기록
            effective_speed = math.hypot(vx, vy) / scale
            speed_max = float(METRIC_THRESHOLDS["travel_speed_mps"]["max"])
            if effective_speed > speed_max and abs(effective_speed - self._last_fork_speed) > 0.05:
                self.collector._record_metric(
                    serial=self._active_forklift_serial,
                    stage="STORAGE_TRANSIT",
                    robot_id="forklift_b",
                    metric_name="travel_speed_mps",
                    metric_value=effective_speed,
                    detail={"mode": "ros2_live"},
                )
            self._last_fork_speed = effective_speed

        def _on_forklift_state(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if isinstance(data, dict):
                self._active_forklift_serial = self.collector.ingest_forklift_state(
                    data,
                    active_serial=self._active_forklift_serial,
                    speed_scale=self._forklift_scale(),
                )

        def _on_arm_state(self, arm_id: str, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if not isinstance(data, dict):
                return
            reason = str(data.get("aborted_reason") or data.get("paused_reason") or "").strip()
            if not reason:
                self._last_arm_reasons.pop(arm_id, None)
                return
            if self._last_arm_reasons.get(arm_id) != reason:
                self.collector.ingest_arm_state(
                    arm_id,
                    data,
                    active_serial=self._active_forklift_serial,
                )
                self._last_arm_reasons[arm_id] = reason

        def _on_arm1_event(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if isinstance(data, dict):
                self.collector.ingest_arm1_event(data)

        def _on_arm2_event(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if isinstance(data, dict):
                self.collector.note_arm2_event(data)

        def _on_arm3_event(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if isinstance(data, dict):
                self.collector.ingest_arm3_event(data)

        def _on_arm3_status(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            if isinstance(data, dict):
                self.collector.ingest_arm3_status(data)

        def _on_cam_verdict(self, camera: str, msg: Any) -> None:
            payload = {
                "serial": getattr(msg, "serial", ""),
                "dose_msvh": getattr(msg, "dose_msvh", None),
                "defect": getattr(msg, "defect", None),
                "dent_score": getattr(msg, "dent_score", None),
                "corrosion_score": getattr(msg, "corrosion_score", None),
            }
            self.collector.ingest_cam_verdict(camera, payload)

    rclpy.init(args=args)
    node = TelemetryCollectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
