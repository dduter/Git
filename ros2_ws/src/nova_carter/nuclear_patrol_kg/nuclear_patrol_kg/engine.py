"""단일 순찰 회차의 이벤트를 도착 순서로 적용하는 SQLite 판정기."""
import json
import math
import sqlite3


def encoded(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def connect(path):
    db = sqlite3.connect(path)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA foreign_keys = ON")
    db.executescript("""
        CREATE TABLE IF NOT EXISTS runs (
            run TEXT PRIMARY KEY, settings TEXT NOT NULL, route_index INTEGER NOT NULL DEFAULT 0);
        CREATE TABLE IF NOT EXISTS visibility (
            run TEXT REFERENCES runs, viewpoint TEXT, zone TEXT, pallet TEXT, side TEXT,
            serial TEXT, tier INTEGER, PRIMARY KEY(run,viewpoint,serial));
        CREATE INDEX IF NOT EXISTS registered_drums ON visibility(run,serial);
        CREATE TABLE IF NOT EXISTS events (
            seq INTEGER PRIMARY KEY, run TEXT REFERENCES runs, id TEXT, payload TEXT NOT NULL,
            UNIQUE(run,id));
        CREATE TABLE IF NOT EXISTS drum_events (
            seq INTEGER PRIMARY KEY REFERENCES events, serial TEXT, pallet TEXT, occurred REAL);
        CREATE INDEX IF NOT EXISTS move_history ON drum_events(serial,occurred);
        CREATE TABLE IF NOT EXISTS verdicts (
            seq INTEGER REFERENCES events, serial TEXT, status TEXT, result TEXT,
            PRIMARY KEY(seq,serial));
        CREATE TABLE IF NOT EXISTS recheck_queue (
            run TEXT REFERENCES runs, serial TEXT, seq INTEGER REFERENCES events, next_view TEXT,
            PRIMARY KEY(run,serial));
    """)
    return db


def start_run(db, run, catalog, route, max_age):
    if not math.isfinite(max_age) or max_age <= 0:
        raise ValueError("이동 이력 유효 시간은 양수여야 합니다")
    settings = encoded([catalog, route, max_age])
    with db:
        new = db.execute("INSERT OR IGNORE INTO runs(run,settings) VALUES (?,?)", (run, settings))
        if new.rowcount:
            db.executemany("INSERT INTO visibility VALUES (?,?,?,?,?,?,?)", (
                (run, vid, view["zone"], view["pallet"], view["side"], serial, tier)
                for vid, view in catalog["views"].items() for serial, tier in view["drums"].items()
            ))
        if db.execute("SELECT settings FROM runs WHERE run=?", (run,)).fetchone()[0] != settings:
            raise ValueError("같은 회차의 설정이 변경되었습니다. 새 run ID를 사용하세요")


def timestamp(value):
    if value is None:
        return None
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("timestamp는 같은 시계 기준의 유한 초 값이어야 합니다")
    return value


def record(db, run, event_id, event, catalog, route, max_age):
    """기록과 큐 변경은 원자적으로 처리하며 동일 이벤트 재수집은 건너뜁니다."""
    payload = encoded(event)
    with db:
        db.execute("BEGIN IMMEDIATE")
        old = db.execute("SELECT payload FROM events WHERE run=? AND id=?", (run, event_id)).fetchone()
        if old:
            if old[0] != payload:
                raise ValueError(f"기존 이벤트 내용이 변경되었습니다: {event_id}")
            return []
        seq = db.execute("INSERT INTO events(run,id,payload) VALUES (?,?,?)",
                         (run, event_id, payload)).lastrowid
        at = timestamp(event.get("timestamp"))
        views = catalog["views"]
        if event.get("type") == "move":
            serial, pallet = event["serial"], event["pallet"]
            if not isinstance(serial, str) or not serial or not isinstance(pallet, str) or not pallet or at is None:
                raise ValueError("이동 이벤트에 serial, pallet, timestamp가 필요합니다")
            db.execute("INSERT INTO drum_events VALUES (?,?,?,?)", (seq, serial, pallet, at))
            return []
        if event.get("type", "inspection") != "inspection":
            raise ValueError("지원하지 않는 이벤트 형식입니다")
        vid = event["viewpoint"]
        snapshot = event.get("manifest_snapshot")
        if snapshot is not None:
            if snapshot["version"] != 1 or vid not in snapshot["views"]:
                raise ValueError("지원하지 않는 배치표 버전 또는 촬영 면입니다")
            views = snapshot["views"]
        elif catalog.get("snapshot_only"):
            raise ValueError("배치표가 없는 기존 로그에는 --zones와 --specs가 필요합니다")
        elif any(v not in views for v in route):
            raise ValueError("순찰 순서에 설정에 없는 촬영 면이 있습니다")
        view = views.get(vid)
        reads = event["results"]
        seen = {str(r["serial"]) for r in reads if r.get("status") == "PASS" and r.get("serial")}
        expected = set(view["drums"]) if view else set()
        conflicts = {str(r["serial"]) for r in reads if r.get("serial") and
                     r.get("status") in ("MISMATCH", "UNREGISTERED", "CODE_CONFLICT")}
        # 재촬영에서 같은 ID 가 PASS 로 확인된 바코드·숫자 충돌은 해소된 것으로 봅니다.
        code_conflicts = {str(r["serial"]) for r in reads if r.get("status") == "CODE_CONFLICT"} & expected
        conflicts -= (code_conflicts & seen)
        # 한 장에서만 나와 오인식으로 처리된 미등록 번호(transient_reads)는 판정하지 않습니다.
        conflicts -= {p.split(" ", 1)[1] for p in event.get("transient_reads", ()) if " " in p}
        pending = set(event.get("missing", []))
        # 동적 매니페스트나 과거 배치로 생성된 파일에서 YAML 기대값이 달라질 수 있습니다.
        mismatch = (view is None or event.get("expected", len(expected)) != len(expected)
                    or ("missing" in event and pending != expected - seen))
        cursor = db.execute("SELECT route_index FROM runs WHERE run=?", (run,)).fetchone()[0]
        if vid in route[cursor:]:
            cursor = route.index(vid, cursor) + 1
            db.execute("UPDATE runs SET route_index=? WHERE run=?", (cursor, run))
        reports = []
        serials = (seen | pending if mismatch else expected | seen) | conflicts
        for serial in sorted(serials or {""}):
            evidence = [event_id]
            next_view = None
            status = "HOLD"
            age = None
            weight = None
            reason = "촬영 면 또는 등록 배치를 확인해야 합니다"
            if not mismatch and serial:
                move = None
                move_issue = None
                rows = db.execute("""
                    SELECT m.pallet,m.occurred,e.id,e.payload FROM drum_events m JOIN events e USING(seq)
                    WHERE e.run=? AND m.serial=? AND (? IS NULL OR m.occurred<=?)
                    ORDER BY m.occurred DESC,m.seq DESC
                """, (run, serial, at, at)).fetchall()
                if rows:
                    latest_t = rows[0]["occurred"]
                    latest_rows = [r for r in rows if r["occurred"] == latest_t]
                    if len({r["pallet"] for r in latest_rows}) > 1:
                        evidence.extend(r["id"] for r in latest_rows)
                        move_issue = "같은 시각의 이동 이력이 서로 충돌해 확인이 필요합니다"
                    else:
                        move = rows[0]
                        evidence.append(move["id"])
                        move_payload = json.loads(move["payload"])
                        move_status = str(move_payload.get("status", "COMPLETED")).upper()
                        recorded_at = timestamp(move_payload.get("recorded_at"))
                        if at is not None:
                            age = at - move["occurred"]
                            weight = max(0.0, 1.0 - age / max_age)
                        if move_status in ("PENDING", "IN_PROGRESS"):
                            move_issue = "이동이 완료되지 않아 확인이 필요합니다"
                        elif recorded_at is not None and at is not None and recorded_at > at:
                            move_issue = "이동 기록이 촬영 이후 늦게 반영되어 확인이 필요합니다"
                        elif at is None or age >= max_age:
                            move_issue = "이동과 촬영의 시간 관계 또는 최신 위치를 확인해야 합니다"
                if event.get("docking", {}).get("ok") is False:
                    reason = "도킹 실패로 관측을 확인할 수 없습니다"
                elif serial in view.get("inferred_serials", ()):
                    reason = "매니페스트에 등록 ID가 없어 기본값으로 생성된 항목입니다"
                elif serial in code_conflicts and serial in conflicts:
                    status, reason = "RECHECK_NEEDED", "바코드와 인쇄 숫자가 끝까지 다르게 읽혀 다시 확인해야 합니다"
                elif serial in conflicts:
                    reason = "라벨 판독 결과가 충돌해 ID를 확인해야 합니다"
                elif move_issue is not None:
                    reason = move_issue
                elif serial in seen:
                    home = {v["pallet"] for v in views.values()
                            if serial in v["drums"] and serial not in v.get("inferred_serials", ())}
                    if move:
                        home = {move["pallet"]}
                    if home:
                        matches = view["pallet"] in home
                        status = "NORMAL" if matches else "LOCATION_MISMATCH"
                        if move:
                            reason = "이동 완료 기록과 관측 팔레트가 일치합니다" if matches else "이동 기록과 다른 팔레트에서 ID 확인"
                        else:
                            reason = "등록 팔레트에서 ID 확인" if matches else "다른 팔레트에서 ID 확인"
                    else:
                        reason = "판독된 ID의 등록 위치가 없습니다"
                elif move and move["pallet"] != view["pallet"]:
                    reason = "이동 기록이 있어 목적지의 관측이 필요합니다"
                else:
                    status, reason = "RECHECK_NEEDED", "예상 드럼 ID 미확인"
                if status == "RECHECK_NEEDED":
                    next_view = next((v for v in route[cursor:] if v in views and (
                        serial in views[v]["drums"] or (
                            catalog["views"].get(v, {}).get("pallet") == view["pallet"] == views[v]["pallet"]
                            and serial in catalog["views"][v].get("also_visible", ())
                        )
                    )), None)
            result = dict(serial=serial or None, viewpoint=vid, status=status, reason=reason,
                          next_view=next_view, evidence_ids=evidence, move_age_s=age, move_recency=weight,
                          manifest_source=snapshot["source"] if snapshot else "replay_config",
                          inspection_status=event.get("status"), problems=event.get("problems", []))
            db.execute("INSERT INTO verdicts VALUES (?,?,?,?)", (seq, serial, status, encoded(result)))
            if serial and status != "RECHECK_NEEDED":
                db.execute("DELETE FROM recheck_queue WHERE run=? AND serial=?", (run, serial))
            elif serial and status == "RECHECK_NEEDED":
                db.execute("INSERT OR REPLACE INTO recheck_queue VALUES (?,?,?,?)",
                           (run, serial, seq, next_view))
            reports.append(result)
        return reports
