"""`/patrol/reasoner`: 순찰 중 판단기를 돌리고, 필요하면 매니저에 기존 RECHECK 명령을 보내는 ROS 2 노드."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import sqlite3

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from . import graph
from .catalog import load_catalog
from .engine import connect
from .history import compare, describe
from .live import CATALOG, LiveJudge
from .wiki_compiler import AsyncWikiCompiler


def _resolve_db_path(db_param: str, log_dir: Path) -> Path | None:
    """`db_path` 파라미터 -> `NUCLEAR_DRUMS_DB` -> `log_dir/drums.db` -> `cwd/drums.db` 순으로 찾습니다."""
    raw = db_param or os.environ.get("NUCLEAR_DRUMS_DB", "").strip()
    if raw:
        return Path(raw).expanduser()
    for cand in (log_dir / "drums.db", Path.cwd() / "drums.db"):
        if cand.is_file():
            return cand
    return None


def _default_fleet_config_dir() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("nuclear_fleet_nav")) / "config"
        if (share_cfg / "facility_zones.yaml").is_file():
            return share_cfg
    except Exception:
        pass
    for parent in Path(__file__).resolve().parents:
        cand = parent / "nuclear_fleet_nav" / "config"
        if (cand / "facility_zones.yaml").is_file():
            return cand
        cand2 = parent / "ros2_ws" / "src" / "nuclear_fleet_nav" / "config"
        if (cand2 / "facility_zones.yaml").is_file():
            return cand2
    return None


def _resolve_catalog(zones_param: str, specs_param: str):
    cfg_dir = _default_fleet_config_dir()
    zones_path = Path(zones_param).expanduser() if zones_param else (cfg_dir / "facility_zones.yaml" if cfg_dir else None)
    specs_path = Path(specs_param).expanduser() if specs_param else (cfg_dir / "drum_specs.yaml" if cfg_dir else None)
    if zones_path and specs_path and zones_path.is_file() and specs_path.is_file():
        return load_catalog(zones_path, specs_path), zones_path, specs_path
    return CATALOG, zones_path, specs_path


class ReasonerNode(Node):
    def __init__(self):
        super().__init__("reasoner", namespace="/patrol")
        self.declare_parameter("log_dir", "logs")
        self.declare_parameter("zones_file", "")
        self.declare_parameter("specs_file", "")
        self.declare_parameter("db_path", "")
        self.declare_parameter("auto_wiki", True)
        self.declare_parameter("wiki_use_llm", False)
        log_dir = Path(str(self.get_parameter("log_dir").value))
        log_dir.mkdir(parents=True, exist_ok=True)
        self.decisions = log_dir / "patrol_kg_decisions.jsonl"
        self.auto_wiki = bool(self.get_parameter("auto_wiki").value)
        db_path = _resolve_db_path(str(self.get_parameter("db_path").value).strip(), log_dir)
        tag = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%f")
        self.wiki_compiler = AsyncWikiCompiler(
            patrol_log_dir=log_dir,
            db_path=db_path,
            use_llm=bool(self.get_parameter("wiki_use_llm").value),
            run_id=tag,
            archive_fts_db=log_dir.parent / "wiki_archive_fts.sqlite",
            on_done=self._on_wiki_done,
            on_error=self._on_wiki_error,
        )
        catalog, zones_path, specs_path = _resolve_catalog(
            str(self.get_parameter("zones_file").value).strip(),
            str(self.get_parameter("specs_file").value).strip(),
        )
        self.judge = LiveJudge(
            log_dir / "snapshots" / "pallet_inspection" / "inspections.jsonl",
            connect(log_dir / "patrol_kg.sqlite"),
            tag,
            catalog=catalog,
        )
        self.judge.db.execute(
            """
            CREATE TABLE IF NOT EXISTS archive_runs (
                id INTEGER PRIMARY KEY AUTOINCREMENT,
                run_id TEXT NOT NULL,
                lap INTEGER,
                timestamp_utc TEXT NOT NULL,
                mission_id TEXT,
                mission_state TEXT,
                total_drums INTEGER,
                total_contradictions INTEGER,
                rising_dose_drums INTEGER,
                wiki_dir TEXT
            )
            """
        )
        self.judge.db.commit()
        row = self.judge.db.execute("SELECT COALESCE(MAX(lap), 0) FROM archive_runs").fetchone()
        self._lap_offset = int(row[0]) if row and row[0] is not None else 0
        self.cmd_pub = self.create_publisher(String, "/patrol/manager/command", 10)
        self.alarms_pub = self.create_publisher(
            String, "~/alarms", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.published_alarms = {}
        self.create_subscription(String, "/patrol/navigator/status", self._on_navigator, 5)
        self.create_subscription(String, "/patrol/manager/status", self._on_manager, 5)
        self.create_timer(0.5, lambda: self._report(self.judge.poll()))
        cat_desc = f"{zones_path.name} ({len(catalog.get('views', {}))} views)" if zones_path and not catalog.get("snapshot_only") else "snapshot_only"
        self.get_logger().info(
            f"[KG] 실시간 판단기 준비: {self.judge.path} | catalog={cat_desc} | auto_wiki={self.auto_wiki}"
        )

    def _on_wiki_done(self, res):
        m = res.get("metrics") or {}
        self._log(
            event="WIKI_COMPILED",
            mode=res.get("mode"),
            output_dir=res.get("output_dir"),
            run_id=res.get("run_id"),
            lap=res.get("lap"),
            contradictions=m.get("total_contradictions", 0),
            rising_dose_drums=m.get("rising_dose_drums", 0),
            llm_used=res.get("llm_used", 0),
            reason=res.get("trigger_reason", ""),
        )
        try:
            with sqlite3.connect(self.decisions.parent / "patrol_kg.sqlite", timeout=5) as con:
                con.execute(
                    """
                    INSERT INTO archive_runs(
                        run_id, lap, timestamp_utc, mission_id, mission_state,
                        total_drums, total_contradictions, rising_dose_drums, wiki_dir
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        str(res.get("run_id") or self.judge.run),
                        res.get("lap"),
                        str(res.get("timestamp_utc") or datetime.now(timezone.utc).isoformat()),
                        str(res.get("trigger_reason") or ""),
                        "WIKI_COMPILED",
                        int(m.get("total_drums", 0)),
                        int(m.get("total_contradictions", 0)),
                        int(m.get("rising_dose_drums", 0)),
                        str(res.get("output_dir") or ""),
                    ),
                )
                con.commit()
        except Exception as exc:
            self.get_logger().warn(f"[KG] archive_runs 기록 실패: {exc}")
        for sf in res.get("suspect_findings") or []:  # 알람 없는 의심 후보: 경고(warn)가 아니라 기록과 정보 로그만
            self._log(event="SUSPECT_FINDING", **sf)
            self.get_logger().info(
                f"[KG] 의심 후보(알람 없음): {sf.get('serial')} -> {sf.get('suspect_cause')} {float(sf.get('suspect_probability') or 0):.0%} ({'장비 경향' if sf.get('suspect_basis') == 'EQUIPMENT_CONTEXT' else '자체 기록'})"
            )
        causal_findings = res.get("causal_findings") or []
        for cf in causal_findings:
            self._log(event="CAUSAL_FINDING", **cf)
            self.get_logger().warn(
                f"[KG] 역추적 원인 도출: {cf.get('serial')} -> {cf.get('root_cause')} ({cf.get('action_tier')})"
            )
        eq_findings = res.get("equipment_findings") or []
        for ef in eq_findings:
            self._log(event="EQUIPMENT_FINDING", **ef)
            self.get_logger().warn(
                f"[KG] 장비/인프라 이상 추적: {ef.get('target_id')} -> {ef.get('code')}"
            )
        self.get_logger().info(
            f"[KG] 위키 자동 갱신 완료 ({res.get('mode')}): 모순 {m.get('total_contradictions', 0)}건, 역추적 {len(causal_findings)}건, 장비 {len(eq_findings)}건 -> {res.get('output_dir')}"
        )

    def _on_wiki_error(self, exc):
        self._log(event="WIKI_COMPILED", ok=False, error=f"{type(exc).__name__}: {exc}")
        self.get_logger().warn(f"[KG] 위키 자동 갱신 실패 (순찰 판단은 계속 유지): {exc}")

    def _log(self, **entry):
        entry = {"timestamp_utc": datetime.now(timezone.utc).isoformat(), "run": self.judge.run, **entry}
        with self.decisions.open("a", encoding="utf-8") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")

    def _publish_alarms(self):
        if self.judge.alarms == self.published_alarms:
            return
        for view, alarm in self.judge.alarms.items():
            if alarm == self.published_alarms.get(view):
                continue
            self._log(event="ALARM_" + alarm["state"], viewpoint=view, **alarm)
            if alarm["state"] == "RESOLVED":
                self.get_logger().info(f"[KG] {view} 경보 해제: 재점검 OK (못 읽었던 드럼 {alarm['missing']})")
        self.published_alarms = dict(self.judge.alarms)
        self.alarms_pub.publish(String(data=json.dumps(self.published_alarms, ensure_ascii=False)))

    def _report(self, verdicts):
        self._publish_alarms()
        for v in verdicts:
            self._log(event="VERDICT", **v)
            text = f"[KG] {v.get('viewpoint', '-')} {v.get('serial') or '-'} {v['status']} ({v['reason']})"
            # rclpy 로거는 같은 호출 위치에서 severity 를 바꾸면 예외를 내므로 줄을 나눕니다.
            if v["status"] == "NORMAL":
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)

    def _on_navigator(self, msg):
        data = json.loads(msg.data)
        before = len(self.judge.done)
        self._report(self.judge.on_navigator(data.get("mission_id"), data.get("mission_state")))
        if len(self.judge.done) > before:
            pending = self.judge.pending()
            self._log(event="MISSION_END", mission=data.get("mission_id"),
                      state=data.get("mission_state"), recheck_needed=pending)
            self.get_logger().info(f"[KG] {data.get('mission_id')} {data.get('mission_state')}: 재확인 필요 {pending or '없음'}")
            self._check_graph()
            if data.get("mission_state") == "SUCCEEDED" and self.judge.run:
                history = compare(self.judge.db, self.judge.run)
                self._log(event="HISTORY", **history)
                for change in history["changes"]:
                    self.get_logger().warn(f"[KG] 지난 순찰 대비: {describe(change)}")
                if history["compared"] and not history["changes"]:
                    self.get_logger().info("[KG] 지난 순찰 대비: 변화 없음")
            if self.auto_wiki:
                self.wiki_compiler.trigger(
                    reason=str(data.get("mission_id") or "mission_end"),
                    lap=self._lap_offset + len(self.judge.done),
                )

    def _check_graph(self):
        """지식그래프를 갱신하고 이번 회차의 안전 검사 결과를 남깁니다. 실패해도 판정 · 재확인은 계속 돕니다."""
        if not self.judge.run:
            return
        try:
            graph.sync(self.judge.db)
            found = graph.check(self.judge.db, self.judge.run)
        except Exception as exc:
            self._log(event="GRAPH_CHECK", ok=False, error=f"{type(exc).__name__}: {exc}")
            self.get_logger().error(f"[KG] 안전 검사를 돌리지 못했습니다: {exc}")
            return
        self._log(event="GRAPH_CHECK", ok=True, findings=found)
        for item in found:
            self.get_logger().warn(f"[KG] 안전 검사 [{item['severity']}] {item['check']}: {item['detail']}")
        if not found:
            self.get_logger().info("[KG] 안전 검사: 문제 없음")

    def _on_manager(self, msg):
        views = self.judge.on_manager(json.loads(msg.data))
        if views:
            command = {"action": "RECHECK", "target_viewpoints": views, "source": "PATROL_KG"}
            self.cmd_pub.publish(String(data=json.dumps(command)))
            self._log(event="RECHECK_REQUESTED", target_viewpoints=views)
            self.get_logger().warn(f"[KG] 매니저에 재확인 요청: {views}")


def main(args=None):
    rclpy.init(args=args)
    node = ReasonerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if hasattr(node, "wiki_compiler"):
            node.wiki_compiler.wait(timeout=3.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
