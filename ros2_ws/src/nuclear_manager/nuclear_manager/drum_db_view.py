"""관제 화면(8090)의 '드럼 DB 현황'에 실제 드럼 DB(drums.db)를 겹칩니다.

facility_zones.yaml 로 만든 사전 적재 목록(시작 때부터 저장 구역에 놓인 드럼)이 바탕이고, nuclear_dashboard 의 db_node 가
기록하는 drums.db(사전 적재분 시드 + 반입 라인에서 실시간으로 들어온 드럼)를 읽기 전용으로 열어 덮어씁니다.

- 같은 일련번호: DB 의 선량 · 팔레트 번호로 바꿈 (source = "db")
- 격리 오버팩: yaml 의 자리 이름(Q2_1)과 DB 오버팩 위치(Q2-1)가 같으면 DB 의 드럼 일련번호로 바꿈
- 바탕에 없는 드럼(반입 라인에서 새로 들어옴): 위치(A-2 등)가 있으면 그 자리, 없으면 '적재 대기' / '오버팩 대기'
DB 파일이 없거나 읽지 못하면 바탕 목록을 그대로 돌려줍니다 (예전 동작).

rclpy 없이 import 되는 순수 파이썬입니다 (sqlite3 만 씀).
"""
from __future__ import annotations

import sqlite3
from pathlib import Path
from typing import Dict, List, Optional, Tuple

GRADE_OF_LEVEL = {"low": "A", "intermediate": "B"}   # drum_specs.yaml: A = 저준위, B = 중준위
QUERY = """
SELECT d.serial, d.level, d.date, d.radrate, d.pallet, d.overpack,
       p.location AS pallet_location, o.location AS overpack_location, o.reason AS overpack_reason
FROM drums d
LEFT JOIN pallets p ON d.pallet = p.pallet
LEFT JOIN overpacks o ON d.overpack = o.overpack
"""

_cache: Dict[str, Tuple[float, int, List[Dict]]] = {}


def read_drum_rows(path: Optional[Path]) -> Optional[List[Dict]]:
    """drums.db 의 드럼 행 (파일 mtime · 크기가 같으면 이전 결과). 없거나 못 읽으면 None."""
    if not path:
        return None
    path = Path(path)
    try:
        st = path.stat()
    except OSError:
        return None
    key = str(path)
    hit = _cache.get(key)
    if hit is not None and hit[0] == st.st_mtime and hit[1] == st.st_size:
        return hit[2]
    try:
        con = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=0.5)
        try:
            con.row_factory = sqlite3.Row
            rows = [dict(r) for r in con.execute(QUERY)]
            has_insp = con.execute(
                "SELECT 1 FROM sqlite_master WHERE type='table' AND name='inspections'"
            ).fetchone()
            if has_insp:
                route_by_serial = {}
                for ir in con.execute(
                    "SELECT serial, route FROM inspections WHERE serial IS NOT NULL ORDER BY id ASC"
                ):
                    route_by_serial[str(ir["serial"])] = ir["route"]
                for row in rows:
                    row["route"] = route_by_serial.get(str(row["serial"]))
        finally:
            con.close()
    except sqlite3.Error:
        return hit[2] if hit is not None else None    # 쓰는 중이라 잠겼으면 이전 결과
    _cache[key] = (st.st_mtime, st.st_size, rows)
    return rows


def _split_location(location: Optional[str]) -> Tuple[str, str]:
    """'A-2' -> ('A', 'A-2'). 없으면 ('', '')."""
    loc = str(location or "").strip()
    if not loc:
        return "", ""
    return loc.split("-", 1)[0].upper(), loc


def merge_drum_db(base: List[Dict], db_path: Optional[Path], grade_meta: Dict[str, Tuple]) -> List[Dict]:
    """바탕 목록(base, yaml 사전 적재분)에 drums.db 를 겹친 새 목록. grade_meta: 구역 -> (표시 이름, _, 선량 상한, 하한)."""
    rows = read_drum_rows(db_path)
    if rows is None:
        return base
    out = [dict(d, source="yaml") for d in base]
    by_serial = {str(d["serial"]): d for d in out}
    by_slot_q = {str(d.get("slot_id")): d for d in out if str(d.get("zone", "")).startswith("Q")}

    def meta(zone: str):
        label, _, hi, lo = grade_meta.get(zone, (zone, "", 2.0, 0.0))
        return label, float(hi), float(lo)

    max_clean_dose = max((float(v[2]) for k, v in grade_meta.items() if k in ("A", "B")), default=2.0)

    for r in rows:
        serial = str(r["serial"])
        dose = r.get("radrate")
        rec = by_serial.get(serial)
        q_zone, q_slot = _split_location(r.get("overpack_location"))
        if rec is None and r.get("overpack") is not None and q_slot in by_slot_q:
            rec = by_slot_q.pop(q_slot)                  # 사전 적재 오버팩 (yaml 이름 Q2_1 = DB 위치 Q2-1)
            by_serial.pop(str(rec["serial"]), None)
            rec["serial"] = serial
            by_serial[serial] = rec
        if rec is not None:
            if dose is not None:
                rec["nominal_dose_msvh"] = round(float(dose), 3)
            if r.get("pallet"):
                rec["pallet_serial"] = str(r["pallet"])
            elif r.get("overpack") is not None:
                rec["pallet_serial"] = f"OVP-2026{int(r['overpack']):03d}"
            if r.get("date"):
                rec["intake_date"] = str(r["date"])
            rec["level"] = r.get("level")
            rec["source"] = "db"
            continue
        # 반입 라인에서 새로 들어온 드럼
        route = str(r.get("route") or "").strip().lower()
        if r.get("overpack") is not None:
            if q_slot == "폐기 완료":
                zone, slot = "Q", "폐기 완료"
            else:
                zone, slot = (q_zone, q_slot) if q_slot else ("Q", "오버팩 대기")
            container, pallet = "320L_OVERPACK", f"OVP-2026{int(r['overpack']):03d}"
        else:
            zone, slot = _split_location(r.get("pallet_location"))
            if slot == "폐기 완료":
                zone = GRADE_OF_LEVEL.get(str(r.get("level")), "A")
                container, pallet = "200L_DRUM", str(r.get("pallet") or "-")
            elif not zone:
                is_divert = route == "divert" or (dose is not None and float(dose) > max_clean_dose)
                if is_divert:
                    zone, slot = "Q", "오버팩 대기"
                    container, pallet = "320L_OVERPACK", "-"
                elif route == "decon":
                    zone, slot = GRADE_OF_LEVEL.get(str(r.get("level")), "A"), "제염 대기"
                    container, pallet = "200L_DRUM", str(r.get("pallet") or "-")
                else:
                    zone = GRADE_OF_LEVEL.get(str(r.get("level")), "A")
                    has_pallet = bool(r.get("pallet"))
                    slot = "적재 대기" if has_pallet else "벨트 이송 중"
                    container, pallet = "200L_DRUM", str(r.get("pallet") or "-")
            else:
                container, pallet = "200L_DRUM", str(r.get("pallet") or "-")
        label, hi, lo = meta(zone if zone in grade_meta else GRADE_OF_LEVEL.get(str(r.get("level")), zone))
        rec = {
            "serial": serial,
            "pallet_serial": pallet,
            "zone": zone,
            "slot_id": slot,
            "pallet_slot_index": -1,
            "tier": 1,
            "container_type": container,
            "grade": zone,
            "grade_label": label,
            "nominal_dose_msvh": round(float(dose), 3) if dose is not None else None,
            "dose_limit_msvh": hi,
            "dose_min_msvh": lo,
            "xy": None,
            "level": r.get("level"),
            "intake_date": str(r["date"]) if r.get("date") else None,
            "source": "db_live",
        }
        out.append(rec)
        by_serial[serial] = rec
    return out
