"""드럼 DB(`drums.db`) + 순찰 지식그래프(`nuclear_patrol_kg`) 통합 Flask 웹 서버.

`origin/namhj`의 `web_server.py`(포트 5000, `/api/drums`, `/api/inspections`)를 그대로 유지하면서
순찰 KG 경보·이력·드럼별 판정 근거·사진·이동 이력·Q&A API를 추가했습니다.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sqlite3
import threading
from typing import Any, Callable, Optional

from flask import Flask, Response, jsonify, request, send_from_directory

from .db_node import check_schema_ready, default_db_path
from .patrol_bridge import PatrolBridge, extract_db_moves
from .wiki_routes import register_wiki_routes

STATIC_DIR = Path(__file__).resolve().parent / "static"


def default_patrol_log_dir() -> Path:
    env = os.environ.get("PATROL_LOG_DIR", "").strip()
    if env:
        return Path(env).expanduser()
    return Path.cwd() / "logs"


def _query_db(db_path: Path, sql: str) -> list[dict[str, Any]]:
    con = sqlite3.connect(db_path, timeout=5)
    con.row_factory = sqlite3.Row
    try:
        return [dict(row) for row in con.execute(sql)]
    finally:
        con.close()


def _db_not_ready_response(db_path: Path, missing: list[str]):
    return (
        jsonify(
            {
                "ok": False,
                "error": "DB_NOT_INITIALIZED",
                "db_path": str(db_path),
                "missing": missing,
                "message": (
                    "drums.db가 schema.sql로 초기화되지 않았습니다. "
                    "팀원 원본 schema.sql 적용 후 `sqlite3 drums.db < schema.sql`로 생성하세요."
                ),
            }
        ),
        503,
    )


def create_app(
    db_path: Path | str | None = None,
    patrol_log_dir: Path | str | None = None,
    bridge: Optional[PatrolBridge] = None,
) -> Flask:
    resolved_db = Path(db_path) if db_path is not None else default_db_path()
    resolved_log_dir = Path(patrol_log_dir) if patrol_log_dir is not None else default_patrol_log_dir()
    patrol_bridge = bridge or PatrolBridge(resolved_log_dir, db_path=resolved_db)

    app = Flask(__name__)
    app.json.ensure_ascii = False
    app.config["DRUMS_DB_PATH"] = resolved_db
    app.config["PATROL_BRIDGE"] = patrol_bridge

    @app.route("/")
    def home():
        return send_from_directory(str(STATIC_DIR), "dashboard.html")

    @app.route("/api/drums")
    def api_drums():
        ready, missing = check_schema_ready(resolved_db)
        if not ready:
            return _db_not_ready_response(resolved_db, missing)
        return jsonify(_query_db(resolved_db, "SELECT * FROM drum_location"))

    @app.route("/api/inspections")
    def api_inspections():
        ready, missing = check_schema_ready(resolved_db)
        if not ready:
            return _db_not_ready_response(resolved_db, missing)
        return jsonify(_query_db(resolved_db, "SELECT * FROM inspections ORDER BY id DESC LIMIT 50"))

    @app.route("/api/patrol/summary")
    def api_patrol_summary():
        return jsonify(patrol_bridge.summary())

    @app.route("/api/patrol/drum/<serial>")
    def api_patrol_drum(serial: str):
        return jsonify(patrol_bridge.drum_detail(serial))

    @app.route("/api/patrol/photo/<token>")
    def api_patrol_photo(token: str):
        data = patrol_bridge.resolve_photo(token)
        if data is None:
            return jsonify({"ok": False, "message": "사진을 찾을 수 없습니다"}), 404
        return Response(data, mimetype="image/png")

    @app.route("/api/patrol/moves")
    def api_patrol_moves():
        ready, missing = check_schema_ready(resolved_db)
        serial = request.args.get("serial") or None
        moves = extract_db_moves(resolved_db, serial=serial) if ready else []
        return jsonify(
            {
                "ok": True,
                "db_ready": ready,
                "missing": missing,
                "moves": moves,
            }
        )

    @app.route("/api/patrol/ask", methods=["POST"])
    def api_patrol_ask():
        body = request.get_json(silent=True) or {}
        code, payload = patrol_bridge.ask(body.get("question", ""))
        return jsonify(payload), code

    register_wiki_routes(app, resolved_db, patrol_bridge)

    return app


def _start_ros_alarm_listener(bridge: PatrolBridge) -> Optional[Callable]:
    """ROS 2 환경이 있으면 `/patrol/reasoner/alarms` 구독 스레드를 띄웁니다."""
    try:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
    except ImportError:
        return None

    stop_event = threading.Event()

    def _run():
        try:
            if not rclpy.ok():
                rclpy.init()
            node = Node("dashboard_patrol_listener")
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, "/patrol/reasoner/alarms", lambda m: bridge.update_alarms(m.data), qos)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            try:
                while not stop_event.is_set() and rclpy.ok():
                    executor.spin_once(timeout_sec=0.2)
            finally:
                executor.remove_node(node)
                executor.shutdown()
                node.destroy_node()
                if rclpy.ok():
                    rclpy.try_shutdown()
        except Exception:
            return

    thread = threading.Thread(target=_run, name="dashboard-ros-alarms", daemon=True)
    thread.start()

    def _stop():
        stop_event.set()
        thread.join(timeout=2.0)

    return _stop


def main(argv: Optional[list[str]] = None) -> None:
    parser = argparse.ArgumentParser(description="드럼 DB · 순찰 KG 통합 웹 대시보드 서버")
    parser.add_argument("--db", type=Path, default=default_db_path(), help="drums.db 경로")
    parser.add_argument("--patrol-log-dir", type=Path, default=default_patrol_log_dir(), help="순찰 log_dir 경로")
    parser.add_argument("--host", default="0.0.0.0", help="바인드 호스트 (기본 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5000, help="포트 (기본 5000)")
    parser.add_argument("--no-ros", action="store_true", help="ROS 2 `/patrol/reasoner/alarms` 구독을 끔")
    args, _ = parser.parse_known_args(argv)

    bridge = PatrolBridge(args.patrol_log_dir, db_path=args.db)
    stop_ros = None if args.no_ros else _start_ros_alarm_listener(bridge)
    app = create_app(db_path=args.db, patrol_log_dir=args.patrol_log_dir, bridge=bridge)
    try:
        app.run(host=args.host, port=args.port, use_reloader=False)
    finally:
        if stop_ros is not None:
            stop_ros()


if __name__ == "__main__":
    main()
