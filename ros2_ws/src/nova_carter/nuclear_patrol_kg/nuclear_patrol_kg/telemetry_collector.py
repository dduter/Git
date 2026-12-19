"""전 공정(반입·ARM·지게차·순찰) 텔레메트리를 독립 `lifecycle_archive.sqlite` 에 수집하는 ROS 2 노드.

- `main` 의 기존 ROS 2 통신 노드(`nuclear_intake`, `nuclear_fleet_nav`, `nuclear_dashboard` 등)를
  수정하지 않고 읽기 전용으로 구독해 `lifecycle_archive.sqlite` (`drum_history` + `process_telemetry`)에 적재합니다.
- `injection_mode`:
  - `hybrid` (기본): 결정론적 시연 프리셋(5개 공정 유형) + 나머지 드럼 정상 범위 랜덤 노이즈
  - `random`: 등록 드럼 중 무작위 비율(`anomaly_rate`)에 6대 공정 이상을 랜덤 주입
  - `off`: 실측 ROS 2 토픽 값만 기록
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import random
import sqlite3
from typing import Any, Dict, Iterable, List, Optional, Sequence

from .lifecycle import infer_ground_truth_cause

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
    ) -> None:
        self.archive_db_path = Path(archive_db_path)
        self.archive_db_path.parent.mkdir(parents=True, exist_ok=True)
        self.run_id = run_id or datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        self.injection_mode = str(injection_mode or "hybrid").strip().lower()
        self.anomaly_rate = max(0.0, min(float(anomaly_rate), 0.5))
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
    ) -> None:
        val = float(metric_value)
        is_anom = (
            (threshold_min is not None and val < float(threshold_min))
            or (threshold_max is not None and val > float(threshold_max))
        )
        gt = (
            str(ground_truth_cause).strip()
            if ground_truth_cause
            else (infer_ground_truth_cause(stage, robot_id, metric_name) if is_anom else None)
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
        """확장 보관소 드럼 목록에 대해 선택된 모드(`hybrid`/`random`/`off`)로 전 공정 베이스라인을 적재합니다."""
        if self.injection_mode == "off":
            return 0
        serial_list = sorted({str(s).strip() for s in serials if str(s).strip()})
        if not serial_list:
            return 0

        preset_map = {p["serial"]: p for p in HYBRID_PRESETS}
        injected_count = 0
        ts_base = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")

        con = sqlite3.connect(self.archive_db_path, timeout=5)
        try:
            rows: List[tuple] = []
            for ser in serial_list:
                # 1) 기본 정상 노이즈 텔레메트리 (반입·ARM·지게차)
                is_low = ser.startswith("20261")
                nom_dose = round(self.rng.uniform(0.18, 0.34) if is_low else self.rng.uniform(0.85, 1.35), 3)
                dose_max = 0.50 if is_low else 2.00

                if self.injection_mode == "hybrid" and ser in preset_map:
                    preset = preset_map[ser]
                    preset_gt = str(preset.get("ground_truth_cause") or "").strip() or None
                    for stage, robot_id, mname, mval, unit, tmin, tmax in preset["events"]:
                        is_anom = int(
                            (tmin is not None and mval < tmin) or (tmax is not None and mval > tmax)
                        )
                        rows.append((
                            self.run_id, ts_base, ser, stage, robot_id,
                            mname, round(float(mval), 4), unit, tmin, tmax, is_anom,
                            preset_gt if is_anom else None,
                            json.dumps({"mode": "hybrid_preset"}, ensure_ascii=False),
                        ))
                        injected_count += 1
                    continue

                # 정상 베이스라인
                rows.append((
                    self.run_id, ts_base, ser, "INTAKE_GATED", "intake_gate",
                    "intake_dose_msvh", nom_dose, "mSv/h", None, dose_max, 0, None,
                    json.dumps({"mode": self.injection_mode}, ensure_ascii=False),
                ))
                rows.append((
                    self.run_id, ts_base, ser, "STORAGE_TRANSIT", "forklift_b",
                    "travel_speed_mps", round(self.rng.uniform(0.65, 1.05), 3), "m/s", None, 1.20, 0, None,
                    json.dumps({"mode": self.injection_mode}, ensure_ascii=False),
                ))
                rows.append((
                    self.run_id, ts_base, ser, "SEALED", "arm3_doosan",
                    "bolt_torque_nm", round(self.rng.uniform(40.0, 50.0), 2), "Nm", 35.0, 55.0, 0, None,
                    json.dumps({"mode": self.injection_mode}, ensure_ascii=False),
                ))
                injected_count += 3

                # random 모드일 때 일정 확률로 5대 공정 이상 중 하나를 무작위 주입
                if self.injection_mode == "random" and self.rng.random() < self.anomaly_rate:
                    tmpl = self.rng.choice(RANDOM_ANOMALY_TEMPLATES)
                    tmpl_gt = str(tmpl.get("ground_truth_cause") or "").strip() or None
                    for stage, robot_id, mname, (lo, hi), unit, tmin, tmax in tmpl["events"]:
                        mval = round(self.rng.uniform(lo, hi), 3)
                        is_anom = int(
                            (tmin is not None and mval < tmin) or (tmax is not None and mval > tmax)
                        )
                        rows.append((
                            self.run_id, ts_base, ser, stage, robot_id,
                            mname, mval, unit, tmin, tmax, is_anom,
                            tmpl_gt if is_anom else None,
                            json.dumps({"mode": "random_injected"}, ensure_ascii=False),
                        ))
                        injected_count += 1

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
        return injected_count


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
            )
            self._active_forklift_serial = "2026100002"
            self._last_fork_speed = 0.0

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
            self.create_subscription(Odometry, "/forklift/odom", self._on_forklift_odom, 10)
            self.create_subscription(String, "/intake/arm3/status", self._on_arm3_status, 10)
            self.get_logger().info(
                f"[TELEMETRY] lifecycle_archive.sqlite 준비: {self.collector.archive_db_path} "
                f"| mode={mode} | seeded={seeded} rows ({len(serials)} drums)"
            )

        def _on_forklift_odom(self, msg: Odometry) -> None:
            import os
            try:
                scale = max(0.25, min(float(os.environ.get("FORKLIFT_SPEED_SCALE", "2.5")), 4.0))
            except ValueError:
                scale = 2.5
            vx = float(msg.twist.twist.linear.x)
            vy = float(msg.twist.twist.linear.y)
            # 시뮬레이션 배속(FORKLIFT_SPEED_SCALE)을 정규화한 실제 환산 속도 기준으로 기록
            effective_speed = math.hypot(vx, vy) / scale
            if effective_speed > 1.20 and abs(effective_speed - self._last_fork_speed) > 0.05:
                self.collector.record(
                    serial=self._active_forklift_serial,
                    stage="STORAGE_TRANSIT",
                    robot_id="forklift_b",
                    metric_name="travel_speed_mps",
                    metric_value=effective_speed,
                    unit="m/s",
                    threshold_max=1.20,
                )
            self._last_fork_speed = effective_speed

        def _on_arm3_status(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:
                return
            ser = str(data.get("serial") or "").strip()
            torque = data.get("bolt_torque_nm")
            if ser and torque is not None:
                self.collector.record(
                    serial=ser,
                    stage="SEALED",
                    robot_id="arm3_doosan",
                    metric_name="bolt_torque_nm",
                    metric_value=float(torque),
                    unit="Nm",
                    threshold_min=35.0,
                    threshold_max=55.0,
                )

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
