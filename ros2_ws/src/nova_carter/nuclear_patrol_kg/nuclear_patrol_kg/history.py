"""이번 순찰 회차를 이전 회차들과 비교합니다 (ROS 비의존, 읽기 전용).

드럼의 자리는 두 경우에만 인정합니다: 그 촬영 면의 배치표에 등록된 드럼을 읽었거나, 순찰이 `WRONG_PLACE` 로 판정한 드럼.
배경에 비친 옆 팔레트 드럼은 자리로 치지 않습니다.
"""
import json
from pathlib import Path


def usable_inspection(event):
    return bool(event.get("photos") and event.get("viewpoint") and
                (event.get("docking") or {}).get("ok") is not False)


def sightings(event):
    """점검 1건에서 {드럼 ID: 팔레트}."""
    view = ((event.get("manifest_snapshot") or {}).get("views") or {}).get(event.get("viewpoint"))
    if not view or not usable_inspection(event):
        return {}
    wrong = {p.split(" ", 1)[1] for p in event.get("problems") or () if p.startswith("WRONG_PLACE ")}
    home = set(view["drums"]) - set(view.get("inferred_serials") or ())
    read = {str(r["serial"]) for r in event.get("results") or () if r.get("serial") and r.get("status") == "PASS"}
    return {serial: view["pallet"] for serial in read & (home | wrong)}


def duplicate_registrations(event):
    registered = {}
    for view in ((event.get("manifest_snapshot") or {}).get("views") or {}).values():
        for serial in view["drums"].keys() - set(view.get("inferred_serials") or ()):
            registered.setdefault(serial, set()).add(view["pallet"])
    return {serial for serial, pallets in registered.items() if len(pallets) > 1}


def compare(db, run):
    """{"compared": 이전 기록 유무, "changes": [...]}. 변화 종류: MOVED, NOT_SEEN, NEW."""
    first = db.execute("SELECT MIN(seq) FROM events WHERE run=?", (run,)).fetchone()[0]
    if first is None:
        return {"compared": False, "changes": []}
    before, seen_views = {}, set()
    for (payload,) in db.execute("SELECT payload FROM events WHERE run!=? AND seq<? ORDER BY seq", (run, first)):
        event = json.loads(payload)
        found = sightings(event)
        duplicates = duplicate_registrations(event)
        if usable_inspection(event):
            seen_views.add(event["viewpoint"])
        for serial, pallet in found.items():
            if serial not in duplicates:
                before[serial] = (pallet, event["viewpoint"])
    if not seen_views:
        return {"compared": False, "changes": []}
    now, inspected, ambiguous = {}, set(), set()
    for (payload,) in db.execute("SELECT payload FROM events WHERE run=? ORDER BY seq", (run,)):
        event = json.loads(payload)
        if usable_inspection(event):
            inspected.add(event["viewpoint"])
        ambiguous.update(duplicate_registrations(event))
        for serial, pallet in sightings(event).items():
            if serial in now and now[serial][0] != pallet:
                ambiguous.add(serial)
            now[serial] = (pallet, event["viewpoint"])
    changes = []
    for serial, (pallet, view) in sorted(now.items()):
        if serial in ambiguous:
            continue
        if serial in before:
            if before[serial][0] != pallet:
                changes.append({"kind": "MOVED", "serial": serial, "from": before[serial][0], "to": pallet,
                                "viewpoint": view})
        elif view in seen_views:
            changes.append({"kind": "NEW", "serial": serial, "to": pallet, "viewpoint": view})
    for serial, (pallet, view) in sorted(before.items()):
        if serial not in now and serial not in ambiguous and view in inspected:
            changes.append({"kind": "NOT_SEEN", "serial": serial, "from": pallet, "viewpoint": view})
    return {"compared": True, "changes": changes}


def describe(change):
    serial = change["serial"]
    if change["kind"] == "MOVED":
        return f"{serial}: 지난 순찰에는 {change['from']}, 이번에는 {change['to']} ({change['viewpoint']})"
    if change["kind"] == "NEW":
        return f"{serial}: 지난 순찰까지 없던 드럼이 {change['to']} 에서 읽힘 ({change['viewpoint']})"
    return f"{serial}: 지난 순찰에는 {change['from']} 에서 읽혔는데 이번에는 안 읽힘 ({change['viewpoint']})"


def latest(decisions_path):
    """판정 로그에 남은 마지막 비교 결과를 문장 목록으로. 비교한 적이 없으면 None."""
    path, last = Path(decisions_path), None
    if not path.is_file():
        return None
    with path.open(encoding="utf-8") as f:
        for line in f:
            if '"HISTORY"' not in line:
                continue
            try:
                entry = json.loads(line)
            except ValueError:
                continue
            if entry.get("event") == "HISTORY" and entry.get("compared"):
                last = entry
    return None if last is None else [describe(c) for c in last.get("changes") or ()]
