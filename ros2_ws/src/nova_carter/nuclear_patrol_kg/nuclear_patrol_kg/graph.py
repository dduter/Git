"""점검 기록을 온톨로지(`ontology.yaml`)에 맞는 nodes/edges 로 만들고, 안전 검사와 조회를 제공합니다 (ROS 비의존).

원본은 `engine` 의 events 테이블이고 그래프는 파생물입니다. 언제든 지우고 같은 내용으로 다시 만들 수 있습니다.
- 온톨로지에 맞지 않는 점검 1건은 통째로 넣지 않고 사유를 `kg_ingested` 에 남깁니다 (일부만 들어가지 않음).
- 모든 edge 는 근거 점검(`seq`)과 순찰 회차(`run`)를 가집니다.
- 확인하지 못한 것은 정상으로 치지 않습니다.
"""
import argparse
import json
from pathlib import Path
import sys

import yaml

from .engine import connect
from .history import sightings, usable_inspection

ONTOLOGY = yaml.safe_load((Path(__file__).resolve().parent / "ontology.yaml").read_text(encoding="utf-8"))
TYPES = {"str": str, "int": int, "float": (int, float), "bool": bool}

SCHEMA = """
    CREATE TABLE IF NOT EXISTS nodes (
        id TEXT PRIMARY KEY, class TEXT NOT NULL, props TEXT NOT NULL);
    CREATE TABLE IF NOT EXISTS edges (
        src TEXT NOT NULL REFERENCES nodes, rel TEXT NOT NULL, dst TEXT NOT NULL REFERENCES nodes,
        run TEXT NOT NULL REFERENCES runs, seq INTEGER NOT NULL REFERENCES events, props TEXT NOT NULL,
        UNIQUE(src, rel, dst, seq, props));
    CREATE INDEX IF NOT EXISTS edges_out ON edges(src, rel);
    CREATE INDEX IF NOT EXISTS edges_in ON edges(dst, rel);
    CREATE INDEX IF NOT EXISTS edges_run ON edges(run, rel);
    CREATE TABLE IF NOT EXISTS kg_ingested (
        seq INTEGER PRIMARY KEY REFERENCES events, status TEXT NOT NULL, reason TEXT NOT NULL);
"""


def _dump(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, allow_nan=False)


def _check_props(kind, name, spec, props):
    expected = spec.get("props") or {}
    if set(props) != set(expected):
        raise ValueError(f"{kind} {name} 의 속성이 온톨로지와 다릅니다: {sorted(props)} != {sorted(expected)}")
    for key, type_name in expected.items():
        value = props[key]
        if not isinstance(value, TYPES[type_name]) or (isinstance(value, bool) and type_name != "bool"):
            raise ValueError(f"{kind} {name}.{key} 는 {type_name} 이어야 합니다: {value!r}")


class Writer:
    """온톨로지 검사를 거쳐서만 nodes/edges 에 씁니다."""

    def __init__(self, db, run, seq):
        self.db, self.run, self.seq = db, run, seq

    def node(self, cls, key, **props):
        spec = ONTOLOGY["classes"].get(cls)
        if spec is None:
            raise ValueError(f"온톨로지에 없는 클래스: {cls}")
        if not key:
            raise ValueError(f"{cls} 의 식별자가 비어 있습니다")
        _check_props("클래스", cls, spec, props)
        node_id = f"{cls}:{key}"
        self.db.execute("INSERT OR IGNORE INTO nodes VALUES (?,?,?)", (node_id, cls, _dump(props)))
        return node_id

    def edge(self, src, rel, dst, **props):
        spec = ONTOLOGY["relations"].get(rel)
        if spec is None:
            raise ValueError(f"온톨로지에 없는 관계: {rel}")
        ends = (src.split(":", 1)[0], dst.split(":", 1)[0])
        if ends != (spec["domain"], spec["range"]):
            raise ValueError(f"{rel} 는 {spec['domain']} → {spec['range']} 만 허용됩니다: {ends[0]} → {ends[1]}")
        _check_props("관계", rel, spec, props)
        self.db.execute("INSERT OR IGNORE INTO edges VALUES (?,?,?,?,?,?)",
                        (src, rel, dst, self.run, self.seq, _dump(props)))


def _add_inspection(w, event):
    snapshot = event["manifest_snapshot"]["views"]
    vid = event["viewpoint"]
    if vid not in snapshot:
        raise ValueError(f"배치표에 없는 촬영 면: {vid}")
    view = snapshot[vid]

    # 배치표는 점검한 면만이 아니라 전체를 넣습니다 (이중 등록은 다른 면과 비교해야 보임)
    for face, spec in snapshot.items():
        pallet = w.node("Pallet", spec["pallet"], name=spec["pallet"])
        w.edge(pallet, "locatedIn", w.node("Zone", spec["zone"], name=spec["zone"]))
        w.edge(w.node("Viewpoint", face, name=face), "faceOf", pallet)
        inferred = set(spec.get("inferred_serials") or ())
        for serial, tier in spec["drums"].items():
            if serial not in inferred:
                w.edge(w.node("Drum", serial, serial=serial), "registeredAt", pallet, viewpoint=face, tier=tier)
    viewpoint = w.node("Viewpoint", vid, name=vid)

    photos = list(event.get("photos") or [])
    docking = event.get("docking") or {}
    insp = w.node("Inspection", f"{w.seq}", status=event["status"], expected=event["expected"],
                  confirmed=event["confirmed"], photos=len(photos), docking_ok=docking.get("ok") is not False)
    w.edge(insp, "partOf", w.node("PatrolRun", w.run, name=w.run))
    w.edge(insp, "inspects", viewpoint)
    for path in photos:
        w.edge(insp, "evidencedBy", w.node("Photo", str(path), path=str(path)))
    for serial in sorted({str(r["serial"]) for r in event["results"] if r.get("serial") and r.get("status") == "PASS"}):
        w.edge(insp, "read", w.node("Drum", serial, serial=serial))
    for serial in event.get("missing") or ():
        w.edge(insp, "notRead", w.node("Drum", str(serial), serial=str(serial)))
    if photos:
        for serial, at in sightings(event).items():
            basis = "registered" if serial in view["drums"] else "wrong_place"
            w.edge(w.node("Drum", serial, serial=serial), "observedAt", w.node("Pallet", at, name=at),
                   viewpoint=vid, basis=basis)

    dose = event.get("dose")
    if dose:
        measured = w.node("DoseMeasurement", f"{w.seq}", ok=dose["ok"], ambient_msvh=dose["ambient_dose_msvh"],
                          surface_msvh=dose["estimated_surface_dose_msvh"], zone_limit_msvh=dose["zone_limit_msvh"])
        w.edge(insp, "measured", measured)

    for n, raw in enumerate(dict.fromkeys(event.get("problems") or ())):
        parts = str(raw).split()
        code = parts[0] if parts else "EMPTY"
        finding = w.node("Finding", f"{w.seq}/{n}", code=code, raw=str(raw))
        w.edge(insp, "raised", finding)
        spec = ONTOLOGY["findings"].get(code) or {}
        if spec.get("drum") and len(parts) > 1 and parts[1] != "None":
            w.edge(finding, "concerns", w.node("Drum", parts[1], serial=parts[1]))
        suspect = (dose or {}).get("localized_drum")
        if spec.get("category") == "radiation" and suspect and suspect.get("serial"):
            serial = str(suspect["serial"])
            w.edge(finding, "suspects", w.node("Drum", serial, serial=serial),
                   confidence=float(suspect.get("confidence") or 0.0))


def sync(db):
    """아직 그래프에 반영하지 않은 점검 기록을 반영합니다. 새로 처리한 건수를 돌려줍니다."""
    db.executescript(SCHEMA)
    rows = db.execute("SELECT seq, run, payload FROM events "
                      "WHERE seq NOT IN (SELECT seq FROM kg_ingested) ORDER BY seq").fetchall()
    for seq, run, payload in rows:
        event = json.loads(payload)
        with db:
            db.execute("BEGIN IMMEDIATE")
            status, reason = "OK", ""
            if event.get("type", "inspection") != "inspection":
                status, reason = "SKIPPED", "점검 기록이 아님"
            elif not event.get("manifest_snapshot"):
                status, reason = "SKIPPED", "배치표가 없는 과거 기록"
            else:
                db.execute("SAVEPOINT one_event")
                try:
                    _add_inspection(Writer(db, run, seq), event)
                except (ValueError, KeyError, TypeError, AttributeError) as exc:
                    db.execute("ROLLBACK TO one_event")
                    status, reason = "REJECTED", f"{type(exc).__name__}: {exc}"
                db.execute("RELEASE one_event")
            db.execute("INSERT INTO kg_ingested VALUES (?,?,?)", (seq, status, reason))
    return len(rows)


def rebuild(db):
    db.executescript("DROP TABLE IF EXISTS edges; DROP TABLE IF EXISTS nodes; DROP TABLE IF EXISTS kg_ingested;")
    return sync(db)


def check(db, run):
    """한 순찰 회차의 안전 검사 결과. [{check, severity, detail, seq}]"""
    out = []

    def flag(name, detail, seq):
        out.append({"check": name, "severity": ONTOLOGY["checks"][name]["severity"], "detail": detail, "seq": seq})

    for seq, reason in db.execute("SELECT k.seq, k.reason FROM kg_ingested k JOIN events e USING(seq) "
                                  "WHERE e.run=? AND k.status='REJECTED' ORDER BY k.seq", (run,)):
        flag("INGEST_REJECTED", reason, seq)

    def edges(rel):
        return db.execute("SELECT src, dst, seq, props FROM edges WHERE run=? AND rel=? ORDER BY seq, src, dst",
                          (run, rel)).fetchall()

    def props(node_id):
        return json.loads(db.execute("SELECT props FROM nodes WHERE id=?", (node_id,)).fetchone()[0])

    def name(node_id):
        return node_id.split(":", 1)[1]

    seen_at, registered, misplaced = {}, {}, {}
    for drum, pallet, seq, raw in edges("observedAt"):
        seen_at.setdefault(drum, {}).setdefault(name(pallet), seq)
        where = json.loads(raw)
        if where["basis"] == "wrong_place":
            misplaced.setdefault((drum, name(pallet)), (where["viewpoint"], seq))
    for (drum, pallet), (view, seq) in misplaced.items():
        homes = sorted({name(d) for (d,) in db.execute(
            "SELECT dst FROM edges WHERE run=? AND seq=? AND src=? AND rel='registeredAt'", (run, seq, drum))})
        flag("DRUM_MISPLACED", f"{name(drum)}: 등록 {', '.join(homes) or '없음'} → {pallet} 에서 확인 ({view})", seq)
    reported = set()
    for insp, finding, seq, _ in edges("raised"):
        f = props(finding)
        spec = ONTOLOGY["findings"].get(f["code"])
        if spec and spec["severity"] == "HIGH" and f["code"] != "WRONG_PLACE" and f["raw"] not in reported:
            reported.add(f["raw"])
            flag("OPEN_FINDING", f"{f['raw']} ({spec['description']})", seq)
    for drum, pallets in seen_at.items():
        if len(pallets) > 1:
            flag("DUPLICATE_SIGHTING", f"{name(drum)}: {', '.join(sorted(pallets))}", max(pallets.values()))
    for drum, pallet, seq, _ in edges("registeredAt"):
        registered.setdefault((drum, seq), set()).add(name(pallet))
    duplicated = {}
    for (drum, seq), pallets in registered.items():
        if len(pallets) > 1:
            duplicated.setdefault(drum, (pallets, seq))
    for drum, (pallets, seq) in duplicated.items():
        flag("DUPLICATE_REGISTRATION", f"{name(drum)}: {', '.join(sorted(pallets))}", seq)

    unread, findings, dose_ok = {}, {}, {}
    for insp, drum, _, _ in edges("notRead"):
        unread.setdefault(insp, []).append(name(drum))
    for insp, finding, _, _ in edges("raised"):
        findings.setdefault(insp, []).append(props(finding))
    for insp, dose, _, _ in edges("measured"):
        dose_ok[insp] = props(dose)["ok"]
    views = {insp: name(dst) for insp, dst, _, _ in edges("inspects")}
    for insp, _, seq, _ in edges("partOf"):
        p, view = props(insp), views.get(insp, "?")
        missing, found = unread.get(insp, []), findings.get(insp, [])
        for f in found:
            if f["code"] not in ONTOLOGY["findings"]:
                flag("UNKNOWN_FINDING", f"{view}: {f['raw']}", seq)
        if p["confirmed"] + len(missing) != p["expected"]:
            flag("COUNT_MISMATCH", f"{view}: 확인 {p['confirmed']} + 못 읽음 {len(missing)} != 기대 {p['expected']}", seq)
        if p["status"] == "OK":
            if not p["photos"]:
                flag("OK_WITHOUT_PHOTO", view, seq)
            if missing:
                flag("OK_WITH_UNREAD", f"{view}: {', '.join(sorted(missing))}", seq)
            if found:
                flag("OK_WITH_FINDING", f"{view}: {'; '.join(f['raw'] for f in found)}", seq)
            if not p["docking_ok"]:
                flag("OK_WITH_DOCK_FAILURE", view, seq)
            if dose_ok.get(insp) is False:
                flag("OK_WITH_DOSE_OVER", view, seq)
        elif not found and not missing and dose_ok.get(insp) is not False:
            flag("ALARM_WITHOUT_REASON", view, seq)

    inspected = {}
    for insp, view in views.items():
        inspection = props(insp)
        if inspection["photos"] and inspection["docking_ok"]:
            inspected[insp] = view
    pending = {}
    for drum, _, seq, raw in edges("registeredAt"):
        view = json.loads(raw)["viewpoint"]
        if drum not in seen_at and inspected.get(f"Inspection:{seq}") == view:
            pending[drum] = (view, seq)
    for drum, (view, seq) in sorted(pending.items()):
        flag("UNVERIFIED_DRUM", f"{name(drum)} ({view})", seq)
    return out


def _inspection_evidence(db, run, drum, serial):
    rows = db.execute("""
        SELECT e.seq, e.id, e.payload, v.result
        FROM events e JOIN kg_ingested k USING(seq)
        LEFT JOIN verdicts v ON v.seq=e.seq AND v.serial=?
        WHERE e.run=? AND k.status='OK' AND EXISTS (
            SELECT 1 FROM edges r WHERE r.seq=e.seq AND (r.src=? OR r.dst=?)
        ) ORDER BY e.seq
    """, (serial, run, drum, drum))
    evidence = []
    for seq, event_id, payload, verdict in rows:
        event = json.loads(payload)
        face = event["viewpoint"]
        snapshot = event["manifest_snapshot"]
        registration = [
            {"pallet": view["pallet"], "viewpoint": vid, "tier": view["drums"][serial]}
            for vid, view in sorted(snapshot["views"].items())
            if serial in view["drums"] and serial not in (view.get("inferred_serials") or ())
        ]
        observed = sightings(event).get(serial)
        reads = [r for r in event["results"] if str(r.get("serial")) == serial]
        problems = [p for p in event.get("problems") or () if p.split()[1:2] == [serial]]
        expected_here = any(r["viewpoint"] == face for r in registration)
        duplicate = len({r["pallet"] for r in registration}) > 1
        if not (expected_here or observed or reads or problems or duplicate):
            continue
        if duplicate:
            reason = "DUPLICATE_REGISTRATION"
        elif not usable_inspection(event):
            reason = "DOCK_FAILED" if (event.get("docking") or {}).get("ok") is False else "NO_PHOTO"
        elif observed:
            reason = "REGISTERED_VIEW" if expected_here else "WRONG_PLACE"
        else:
            reason = "UNREAD" if serial in (event.get("missing") or ()) else "NO_LOCATION_EVIDENCE"
        evidence.append(dict(seq=seq, event_id=event_id, viewpoint=face, registration=registration,
                             manifest_source=snapshot.get("source"), manifest_revision=snapshot.get("revision"),
                             observed=observed, reason=reason, docking=event.get("docking"),
                             photos=event.get("photos") or [], reads=reads, problems=problems,
                             verdict=json.loads(verdict) if verdict else None))
    return evidence


def drum_report(db, serial):
    """드럼 1개의 순찰별 이력.

    상태: CONFIRMED(등록 자리에서 사진으로 확인) / ALERT(이상 · 다른 자리) / UNVERIFIED(그 면을 봤는데 확인 못 함) /
    NOT_INSPECTED(그 순찰에서 등록 면을 보지 않음).
    """
    drum = f"Drum:{serial}"
    runs = [r for (r,) in db.execute(
        "SELECT run FROM edges WHERE src=? OR dst=? GROUP BY run ORDER BY MIN(seq)", (drum, drum))]
    history = []
    for run in runs:
        rows = db.execute("SELECT dst, props FROM edges WHERE run=? AND src=? AND rel='registeredAt'", (run, drum)).fetchall()
        registered = sorted({r[0].split(":", 1)[1] for r in rows})
        faces = {"Viewpoint:" + json.loads(r[1])["viewpoint"] for r in rows}
        evidence = _inspection_evidence(db, run, drum, serial)
        seen = db.execute("SELECT dst, seq, props FROM edges WHERE run=? AND src=? AND rel='observedAt' ORDER BY seq",
                          (run, drum)).fetchall()
        findings = [json.loads(p)["raw"] for (p,) in db.execute(
            "SELECT DISTINCT n.props FROM edges e JOIN nodes n ON n.id=e.src "
            "WHERE e.run=? AND e.dst=? AND e.rel IN ('concerns','suspects')", (run, drum))]
        photos = sorted({p.split(":", 1)[1] for (p,) in db.execute(
            "SELECT ph.dst FROM edges ph WHERE ph.run=? AND ph.rel='evidencedBy' AND ph.seq IN "
            "(SELECT seq FROM edges WHERE run=? AND (src=? OR dst=?) AND rel IN (?,?,?))",
            (run, run, drum, drum, *(("observedAt",) * 3 if seen else ("read", "notRead", "notRead"))))})
        observed = sorted({s[0].split(":", 1)[1] for s in seen})
        duplicate = any(e["reason"] == "DUPLICATE_REGISTRATION" for e in evidence)
        if findings or duplicate or len(observed) > 1 or (observed and registered and observed != registered):
            state = "ALERT"
        elif observed and observed == registered:
            state = "CONFIRMED"
        elif faces and not any("Viewpoint:" + e["viewpoint"] in faces and
                              e["reason"] not in ("DOCK_FAILED", "NO_PHOTO") for e in evidence):
            state = "NOT_INSPECTED"
        else:
            state = "UNVERIFIED"
        history.append({"run": run, "state": state, "registered": registered, "observed": observed,
                        "findings": sorted(findings), "photos": photos, "evidence": evidence})
    return history


def main(argv=None):
    parser = argparse.ArgumentParser(description="순찰 지식그래프 조회 (읽기 · 재구성)")
    parser.add_argument("log_dir", type=Path, help="patrol_kg.sqlite 가 있는 순찰 log_dir")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check", help="순찰 회차별 안전 검사")
    sub.add_parser("rebuild", help="점검 기록에서 그래프를 처음부터 다시 만듭니다")
    drum = sub.add_parser("drum", help="드럼 1개의 이력")
    drum.add_argument("serial")
    drum.add_argument("--json", action="store_true", help="점검별 근거와 함께 JSON으로 출력")
    args = parser.parse_args(argv)
    path = args.log_dir / "patrol_kg.sqlite"
    if not path.is_file():
        parser.exit(2, f"지식그래프 DB 가 없습니다: {path}\n")
    db = connect(path)
    rebuild(db) if args.command == "rebuild" else sync(db)
    if args.command == "drum":
        history = drum_report(db, args.serial)
        if args.json:
            print(json.dumps(history, ensure_ascii=False, indent=2))
            return
        if not history:
            print(f"{args.serial}: 기록 없음")
        for h in history:
            print(f"{h['run']}  {h['state']}  등록 {', '.join(h['registered']) or '-'}  관측 {', '.join(h['observed']) or '-'}")
            for f in h["findings"]:
                print(f"    이상: {f}")
            for e in h["evidence"]:
                locations = ", ".join(f"{r['viewpoint']} {r['tier']}단" for r in e["registration"])
                print(f"    점검 #{e['seq']} ({e['event_id']}) {e['viewpoint']}  "
                      f"등록 {locations or '-'}  관측 {e['observed'] or '-'}  {e['reason']}")
                if e["verdict"]:
                    print(f"      판정: {e['verdict']['status']} · {e['verdict']['reason']}")
                for p in e["photos"]:
                    print(f"      점검 사진: {p}")
        return
    counts = dict(db.execute("SELECT status, COUNT(*) FROM kg_ingested GROUP BY status"))
    n = db.execute("SELECT COUNT(*) FROM nodes").fetchone()[0]
    e = db.execute("SELECT COUNT(*) FROM edges").fetchone()[0]
    print(f"점검 {counts.get('OK', 0)}건 반영 (건너뜀 {counts.get('SKIPPED', 0)}, 거부 {counts.get('REJECTED', 0)}) · nodes {n} · edges {e}")
    if args.command == "check":
        for (run,) in db.execute("SELECT DISTINCT run FROM events ORDER BY seq").fetchall():
            found = check(db, run)
            print(f"\n{run}: " + ("문제 없음" if not found else f"{len(found)}건"))
            for item in found:
                print(f"  [{item['severity']}] {item['check']}  {item['detail']}  (점검 #{item['seq']})")


if __name__ == "__main__":
    sys.exit(main())
