"""팔레트별 점검의 순수 로직: 점검 위치, 있어야 할 드럼, 라벨 · 방사선량 판정.

`isaacsim/nova_carter/pallet_inspection.py` 와 `ros2_ws/src/nuclear_fleet_nav/nuclear_fleet_nav/pallet_inspection.py` 는
같은 내용입니다 (함께 고칩니다. `test/test_pallet_docking.py` 가 두 벌이 같은지 확인합니다).
`pxr` / `omni` / `rclpy` 를 import 하지 않습니다.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import re
import time
from typing import Callable, Dict, List, Mapping, Optional, Protocol, Sequence, Set, Tuple

# 팔레트 위 드럼 중심 오프셋 (scene/facility/mockup_pallet_factory.py 의 PALLET_2X2_SLOTS 와 같은 값)
DRUM_OFFSET_M = 0.340
DRUM_RADIUS_M = 0.2835        # 라벨이 붙는 몸통 반지름 (drum_overpack_band 에셋)
# 드럼 라벨 · 점선원 중심 높이 (바닥 기준) 및 2단 적재 높이 증분 (팔레트 0.150 m + 드럼 0.884 m)
LABEL_Z_M = 0.60
TIER_HEIGHT_M = 1.034

# 노바 전방 왼쪽 카메라: chassis_link 기준 앞 0.10 m, 왼쪽 0.075 m, 높이 0.346 m (150° 어안)
CAMERA_FORWARD_M = 0.10
# 카메라와 라벨 사이의 수평 거리 (통로별 적정 정차 거리: 지게차 적재 공간을 남기면서 150° 어안 카메라로 두 드럼 라벨 판독)
FRONT_VIEW_DIST_M = 0.72
MID_VIEW_DIST_M = 0.56
MID_N_VIEW_DIST_M = 0.66  # 남향 정차 시 전방 충돌 감시 영역에 여유를 둡니다.
REAR_VIEW_DIST_M = 0.62

# 보관 구역 방사선 선원 · 거리 보정 상수 (`scene/facility/radiation_overlay.py` 와 동일)
STORAGE_DRUM_SURFACE_R_M = 0.30
STORAGE_OVERPACK_SURFACE_R_M = 0.36
STORAGE_SENSOR_Z_M = 0.55
STORAGE_UPPER_SENSOR_Z_M = 1.58
STORAGE_BG_DOSE_MSVH = 0.02
STORAGE_MIN_RADIUS_M = 0.35
_DEFAULT_ZONE_DRUM_DOSES = {
    "A": (0.20, 0.24, 0.28, 0.32),
    "B": (0.90, 1.05, 1.15, 1.30),
    "Q1": (0.48, 0.52),
    "Q2": (0.46, 0.50),
}


@dataclass(frozen=True)
class Drum:
    serial: str          # 10 자리
    level: str           # "intermediate" / "low"
    xyz: Tuple[float, float, float]   # 라벨 중심 (세계 좌표)
    face_yaw: float      # 라벨이 바라보는 방향 (rad)
    radius: float        # 라벨이 붙는 원통 반지름
    center_xyz: Tuple[float, float, float] = (0.0, 0.0, LABEL_Z_M)
    surface_dose_msvh: float = 0.0
    tier: int = 1        # 적재 단수 (1: 하단, 2: 상단)


@dataclass(frozen=True)
class Viewpoint:
    vid: str             # 예: "A1_FRONT"
    zone: str
    side: str            # "FRONT" (통로 쪽) / "REAR" (뒤쪽 점검 통로)
    stand_xy: Tuple[float, float]
    look_at: Tuple[float, float]
    drums: Tuple[Drum, ...]
    slot_index: int = 0
    baseline_dose_msvh: Optional[float] = None

    @property
    def tiers(self) -> Tuple[int, ...]:
        return tuple(sorted({d.tier for d in self.drums})) or (1,)


def slot_tier_count(zcfg: Dict, slot_index: int) -> int:
    """슬롯의 적재 단수(기본 1단). `slot_tiers` 가 있으면 해당 슬롯 값을 반환합니다."""
    tiers = zcfg.get("slot_tiers") or ()
    if slot_index < len(tiers):
        return max(1, int(tiers[slot_index]))
    return 1


def _segment_intersects_aabb(
    ax: float, ay: float, bx: float, by: float, wx0: float, wy0: float, wx1: float, wy1: float
) -> bool:
    dx, dy = bx - ax, by - ay
    tmin, tmax = 0.0, 1.0
    for p, q in ((-dx, ax - wx0), (dx, wx1 - ax), (-dy, ay - wy0), (dy, wy1 - ay)):
        if abs(p) < 1e-12:
            if q < 0.0:
                return False
        else:
            t = q / p
            if p < 0.0:
                if t > tmax:
                    return False
                if t > tmin:
                    tmin = t
            else:
                if t < tmin:
                    return False
                if t < tmax:
                    tmax = t
    return tmin <= tmax


def _storage_shielding_walls(cfg: Dict) -> Tuple[Tuple[float, float, float, float, float], ...]:
    fac = cfg.get("facility", {})
    bounds = fac.get("bounds_m", {})
    y_min = float(bounds.get("y_min", 0.0))
    y_max = float(bounds.get("y_max", 20.0))
    x_max = float(bounds.get("x_max", 36.0))
    cx = float(fac.get("central_wall_x_m", 23.0))
    ct = float(fac.get("central_wall_thickness_m", 1.0))
    sy = float(fac.get("storage_divider_y_m", 9.6))
    st = float(fac.get("storage_divider_thickness_m", 1.0))
    return (
        (cx - 0.5 * ct, y_min, cx + 0.5 * ct, y_max, 0.03),
        (cx + 0.5 * ct, sy - 0.5 * st, x_max, sy + 0.5 * st, 0.03),
    )


def _wall_attenuation(
    px: float, py: float, sx: float, sy: float, walls: Sequence[Tuple[float, float, float, float, float]]
) -> float:
    att = 1.0
    for wx0, wy0, wx1, wy1, trans in walls:
        if _segment_intersects_aabb(px, py, sx, sy, wx0, wy0, wx1, wy1):
            att *= trans
    return att


def row_split_y(slots: Sequence[Tuple[float, float]]) -> float:
    """앞줄과 뒷줄을 가르는 y. 한 줄 배치면 모두 앞줄로 봅니다."""
    low, high = min(y for _, y in slots), max(y for _, y in slots)
    return high + 1.0 if high - low < 0.5 else (low + high) / 2.0


def storage_radiation_sources(cfg: Dict, *, apply_overrides: bool = True) -> List[Dict]:
    """보관 구역(A·B 200L 드럼 32개 + Q1·Q2 320L 차폐 오버팩 4기)의 개별 점선원 목록."""
    zones = cfg.get("storage_zones", {})
    sources: List[Dict] = []
    for z_index, zone in enumerate(("A", "B"), start=1):
        zcfg = zones.get(zone, {})
        slots = [tuple(map(float, s)) for s in zcfg.get("slots_xy", [])]
        if not slots:
            continue
        row_split = row_split_y(slots)
        nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES[zone]))
        overrides = {str(k): float(v) for k, v in (zcfg.get("drum_dose_overrides_msvh") or {}).items()} if apply_overrides else {}
        for i, (px, py) in enumerate(slots):
            tiers = slot_tier_count(zcfg, i)
            sign = -1.0 if py < row_split else 1.0
            offsets = (
                (-DRUM_OFFSET_M, sign * DRUM_OFFSET_M),
                (DRUM_OFFSET_M, sign * DRUM_OFFSET_M),
                (-DRUM_OFFSET_M, -sign * DRUM_OFFSET_M),
                (DRUM_OFFSET_M, -sign * DRUM_OFFSET_M),
            )
            for tier in range(1, tiers + 1):
                z_m = LABEL_Z_M + (tier - 1) * TIER_HEIGHT_M
                for k, (dx, dy) in enumerate(offsets):
                    serial = f"2026{z_index}{i:02d}{(tier - 1) * 10 + k:03d}"
                    surf_dose = overrides.get(serial, nominals[(i + k + tier - 1) % len(nominals)])
                    if surf_dose > 0.0:
                        sources.append({
                            "zone": zone,
                            "slot_index": i,
                            "tier": tier,
                            "drum_index": k,
                            "serial": serial,
                            "xyz": (px + dx, py + dy, z_m),
                            "surface_radius_m": STORAGE_DRUM_SURFACE_R_M,
                            "surface_dose_msvh": float(surf_dose),
                            "strength": float(surf_dose) * (STORAGE_DRUM_SURFACE_R_M ** 2),
                        })
    for zone in ("Q1", "Q2"):
        zcfg = zones.get(zone, {})
        slots = [tuple(map(float, s)) for s in zcfg.get("slots_xy", [])]
        if not slots:
            continue
        nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES[zone]))
        overrides = {str(k): float(v) for k, v in (zcfg.get("drum_dose_overrides_msvh") or {}).items()} if apply_overrides else {}
        for i, (px, py) in enumerate(slots):
            serial = f"{zone}_{i + 1}"
            surf_dose = overrides.get(serial, nominals[i % len(nominals)])
            if surf_dose > 0.0:
                sources.append({
                    "zone": zone,
                    "slot_index": i,
                    "drum_index": 0,
                    "serial": serial,
                    "xyz": (px, py, LABEL_Z_M),
                    "surface_radius_m": STORAGE_OVERPACK_SURFACE_R_M,
                    "surface_dose_msvh": float(surf_dose),
                    "strength": float(surf_dose) * (STORAGE_OVERPACK_SURFACE_R_M ** 2),
                })
    return sources


@dataclass(frozen=True)
class SlotRecord:
    """YAML 또는 외부 DB에서 오는 팔레트 적재 단위 정보 (추후 DB 연동 시 이 스키마만 채우면 됩니다)."""

    zone: str
    slot_index: int
    xy: Tuple[float, float]
    tiers: int = 1
    expected_serials: Optional[Tuple[str, ...]] = None
    baseline_dose_msvh: Optional[float] = None


class SlotManifestProvider(Protocol):
    """저장 구역 적재 목록 공급자 (YAML → 추후 DB/ROS 2 서비스 교체용 인터페이스)."""

    def occupied_slots(self, zones: Sequence[str] = ("A", "B")) -> List[SlotRecord]: ...

    def empty_markers(self, zones: Sequence[str] = ("A", "B", "Q1", "Q2")) -> List[Tuple[str, Tuple[float, float]]]: ...


class YamlSlotManifestProvider:
    """`facility_zones*.yaml` 기반 기본 적재 목록 공급자."""

    def __init__(self, cfg: Dict):
        self.cfg = cfg

    def occupied_slots(self, zones: Sequence[str] = ("A", "B")) -> List[SlotRecord]:
        out: List[SlotRecord] = []
        sz = self.cfg.get("storage_zones", {})
        for zone in zones:
            zcfg = sz.get(zone, {})
            for idx, sxy in enumerate(zcfg.get("slots_xy", [])):
                out.append(
                    SlotRecord(
                        zone=zone,
                        slot_index=idx,
                        xy=(float(sxy[0]), float(sxy[1])),
                        tiers=slot_tier_count(zcfg, idx),
                    )
                )
        return out

    def empty_markers(self, zones: Sequence[str] = ("A", "B", "Q1", "Q2")) -> List[Tuple[str, Tuple[float, float]]]:
        return empty_slot_markers(self.cfg, zones=zones)


def empty_slot_markers(cfg: Dict, zones: Sequence[str] = ("A", "B", "Q1", "Q2")) -> List[Tuple[str, Tuple[float, float]]]:
    """바닥 구획선(`floor_slot_markers_xy`) 중 DB/YAML상 비어 있는 슬롯 `(zone, xy)` 목록."""
    out: List[Tuple[str, Tuple[float, float]]] = []
    sz = cfg.get("storage_zones", {})
    for zone in zones:
        zcfg = sz.get(zone, {})
        occ = [(float(s[0]), float(s[1])) for s in zcfg.get("slots_xy", [])]
        for mxy in zcfg.get("floor_slot_markers_xy") or ():
            mx, my = float(mxy[0]), float(mxy[1])
            if not any(math.hypot(mx - ox, my - oy) < 0.35 for ox, oy in occ):
                out.append((zone, (mx, my)))
    return out


def _zone_candidate_slots_xy(zcfg: Dict) -> List[Tuple[float, float]]:
    """구역 내 물리 슬롯 후보 좌표(`slots_xy` 우선 인덱스 유지 후 `floor_slot_markers_xy` 병합)."""
    coords: List[Tuple[float, float]] = []
    for raw in (*(zcfg.get("slots_xy") or ()), *(zcfg.get("floor_slot_markers_xy") or ())):
        xy = (float(raw[0]), float(raw[1]))
        if not any(math.hypot(xy[0] - ex, xy[1] - ey) < 0.35 for ex, ey in coords):
            coords.append(xy)
    return coords


def _split_serial_tokens(raw_value) -> Optional[Tuple[str, ...]]:
    if raw_value is None:
        return None
    if isinstance(raw_value, (list, tuple)):
        tokens = [str(x).strip() for x in raw_value if str(x).strip()]
        return tuple(tokens) if tokens else None
    text = str(raw_value).strip()
    if not text:
        return None
    tokens = [tok.strip() for tok in re.split(r"[,+;|\s]+", text) if tok.strip()]
    return tuple(tokens) if tokens else None


class ManagerSlotManifestProvider:
    """`nuclear_manager` 실시간 상태(`/manager/slot_manifest` 또는 `/manager/status_json`) 기반 적재 목록 공급자."""

    def __init__(self, cfg: Dict):
        self.cfg = cfg
        self._records: Dict[str, List[SlotRecord]] = {z: [] for z in cfg.get("storage_zones", {})}
        self.revision: int = 0
        self.has_received_update: bool = False

    def _resolve_slot_xy(self, zone: str, slot_index: int, explicit_xy=None) -> Optional[Tuple[float, float]]:
        if isinstance(explicit_xy, (list, tuple)) and len(explicit_xy) >= 2:
            return (float(explicit_xy[0]), float(explicit_xy[1]))
        zcfg = self.cfg.get("storage_zones", {}).get(zone, {})
        slots_xy = zcfg.get("slots_xy") or ()
        if 0 <= slot_index < len(slots_xy):
            return (float(slots_xy[slot_index][0]), float(slots_xy[slot_index][1]))
        markers_xy = zcfg.get("floor_slot_markers_xy") or ()
        if 0 <= slot_index < len(markers_xy):
            return (float(markers_xy[slot_index][0]), float(markers_xy[slot_index][1]))
        candidates = _zone_candidate_slots_xy(zcfg)
        if 0 <= slot_index < len(candidates):
            return candidates[slot_index]
        return None

    def update_from_manifest_json(self, payload: Dict) -> bool:
        """`/manager/slot_manifest` JSON(`{"slots": [...]}` 또는 `{"zones": {"A": [...]}}`)을 반영합니다."""
        if not isinstance(payload, dict):
            return False
        sz = self.cfg.get("storage_zones", {})
        next_records: Dict[str, Dict[int, SlotRecord]] = {z: {} for z in sz}
        raw_items: List[Dict] = []
        if isinstance(payload.get("slots"), list):
            raw_items.extend(x for x in payload["slots"] if isinstance(x, dict))
        if isinstance(payload.get("zones"), dict):
            for zone_key, entries in payload["zones"].items():
                if not isinstance(entries, list):
                    continue
                for idx, item in enumerate(entries):
                    if isinstance(item, dict):
                        merged = {"zone": zone_key, "slot_index": item.get("slot_index", idx), **item}
                        raw_items.append(merged)
                    elif item:
                        raw_items.append({"zone": zone_key, "slot_index": idx, "expected_serials": item, "occupied": True})
        if not raw_items and "slots" not in payload and "zones" not in payload:
            return False

        for item in raw_items:
            zone = str(item.get("zone", "")).strip().upper()
            if zone not in sz:
                continue
            slot_idx = int(item.get("slot_index", 0))
            if not bool(item.get("occupied", True)):
                continue
            xy = self._resolve_slot_xy(zone, slot_idx, item.get("xy"))
            if xy is None:
                continue
            serials = _split_serial_tokens(item.get("expected_serials", item.get("drum_ids")))
            zcfg = sz[zone]
            raw_tiers = item.get("tiers")
            if raw_tiers is not None:
                tiers = max(1, int(raw_tiers))
            elif serials and len(serials) > 4:
                tiers = max(1, math.ceil(len(serials) / 4))
            else:
                tiers = slot_tier_count(zcfg, slot_idx)
            raw_base = item.get("baseline_dose_msvh")
            base_dose = float(raw_base) if raw_base is not None else None
            next_records[zone][slot_idx] = SlotRecord(
                zone=zone,
                slot_index=slot_idx,
                xy=xy,
                tiers=tiers,
                expected_serials=serials,
                baseline_dose_msvh=base_dose,
            )

        normalized = {z: [ by_idx[k] for k in sorted(by_idx) ] for z, by_idx in next_records.items()}
        changed = (not self.has_received_update) or (normalized != self._records)
        self._records = normalized
        self.has_received_update = True
        if changed:
            self.revision += 1
        return changed

    def update_from_manager_status_json(self, snapshot: Dict) -> bool:
        """기존 `nuclear_manager`의 `/manager/status_json` 내 `zones.<Z>.slots` 배열에서 적재 현황을 동기화합니다."""
        if not isinstance(snapshot, dict):
            return False
        zones_block = snapshot.get("zones")
        if not isinstance(zones_block, dict):
            return False
        sz = self.cfg.get("storage_zones", {})
        next_records: Dict[str, List[SlotRecord]] = {z: [] for z in sz}
        saw_known_zone = False
        for zone, zinfo in zones_block.items():
            z_up = str(zone).strip().upper()
            if z_up not in sz or not isinstance(zinfo, dict):
                continue
            raw_slots = zinfo.get("slots")
            if not isinstance(raw_slots, list):
                continue
            saw_known_zone = True
            zcfg = sz[z_up]
            for idx, entry in enumerate(raw_slots):
                if isinstance(entry, dict):
                    if not bool(entry.get("occupied", True)):
                        continue
                    serials = _split_serial_tokens(entry.get("expected_serials", entry.get("drum_ids")))
                    raw_tiers = entry.get("tiers")
                    raw_base = entry.get("baseline_dose_msvh")
                    explicit_xy = entry.get("xy")
                else:
                    serials = _split_serial_tokens(entry)
                    if not serials:
                        continue
                    raw_tiers = None
                    raw_base = None
                    explicit_xy = None
                xy = self._resolve_slot_xy(z_up, idx, explicit_xy)
                if xy is None:
                    continue
                if raw_tiers is not None:
                    tiers = max(1, int(raw_tiers))
                elif serials and len(serials) > 4:
                    tiers = max(1, math.ceil(len(serials) / 4))
                else:
                    tiers = slot_tier_count(zcfg, idx)
                base_dose = float(raw_base) if raw_base is not None else None
                next_records[z_up].append(
                    SlotRecord(
                        zone=z_up,
                        slot_index=idx,
                        xy=xy,
                        tiers=tiers,
                        expected_serials=serials,
                        baseline_dose_msvh=base_dose,
                    )
                )
        if not saw_known_zone:
            return False
        changed = (not self.has_received_update) or (next_records != self._records)
        self._records = next_records
        self.has_received_update = True
        if changed:
            self.revision += 1
        return changed

    def occupied_slots(self, zones: Sequence[str] = ("A", "B")) -> List[SlotRecord]:
        out: List[SlotRecord] = []
        for zone in zones:
            out.extend(self._records.get(zone, ()))
        return out

    def empty_markers(self, zones: Sequence[str] = ("A", "B", "Q1", "Q2")) -> List[Tuple[str, Tuple[float, float]]]:
        out: List[Tuple[str, Tuple[float, float]]] = []
        sz = self.cfg.get("storage_zones", {})
        for zone in zones:
            zcfg = sz.get(zone, {})
            occ = [rec.xy for rec in self._records.get(zone, ())]
            for mx, my in _zone_candidate_slots_xy(zcfg):
                if not any(math.hypot(mx - ox, my - oy) < 0.35 for ox, oy in occ):
                    out.append((zone, (mx, my)))
        return out


_TARGET_VIEWPOINT_RE = re.compile(r"^([AB])(\d+)_(FRONT|REAR|MID_N|MID_S)$", re.IGNORECASE)
_TARGET_PALLET_RE = re.compile(r"^([AB])(?::(\d+)|(\d+))$", re.IGNORECASE)
_TARGET_Q_SLOT_RE = re.compile(r"^(Q[12])(?:[:_]\d+)?$", re.IGNORECASE)


def parse_patrol_targets(
    raw_targets: Sequence[str],
    default_zones: Sequence[str] = ("B", "A", "Q2", "Q1"),
) -> Tuple[List[str], Optional[Set[str]]]:
    """`PatrolZone.target_zones` 또는 매니저 명령에서 대상 구역 순서와 세부 촬영면 필터를 분리합니다.

    - 일반 구역(`["B", "A", "Q2", "Q1"]`) -> `(["B", "A", "Q2", "Q1"], None)`
    - 특정 촬영면(`["B1_FRONT"]`) -> `(["B"], {"B1_FRONT"})`
    - 특정 팔레트(`["A2"]` 또는 0-기반 `["A:1"]`) -> `(["A"], {"A2_FRONT", "A2_MID_N", "A2_MID_S", "A2_REAR"})`
    """
    if not raw_targets:
        return list(default_zones), None

    zones: List[str] = []
    view_filter: Set[str] = set()
    full_zones: Set[str] = set()

    def _add_zone(z: str) -> None:
        if z not in zones:
            zones.append(z)

    for raw in raw_targets:
        tok = str(raw or "").strip().upper()
        if not tok:
            continue
        if tok in ("A", "B", "Q1", "Q2"):
            _add_zone(tok)
            full_zones.add(tok)
            continue
        m_vp = _TARGET_VIEWPOINT_RE.match(tok)
        if m_vp:
            z, num_s, side = m_vp.group(1), m_vp.group(2), m_vp.group(3)
            _add_zone(z)
            view_filter.add(f"{z}{int(num_s)}_{side}")
            continue
        m_pal = _TARGET_PALLET_RE.match(tok)
        if m_pal:
            z = m_pal.group(1)
            slot_1based = (int(m_pal.group(2)) + 1) if m_pal.group(2) is not None else int(m_pal.group(3))
            _add_zone(z)
            for side in ("FRONT", "MID_N", "MID_S", "REAR"):
                view_filter.add(f"{z}{slot_1based}_{side}")
            continue
        m_q = _TARGET_Q_SLOT_RE.match(tok)
        if m_q:
            qz = m_q.group(1)
            _add_zone(qz)
            full_zones.add(qz)
            continue
        _add_zone(tok)

    # 구역 전체 점검("A")과 세부 면("A1_FRONT")이 함께 들어온 경우 해당 구역은 전체 점검으로 유지합니다.
    if view_filter:
        view_filter = {vid for vid in view_filter if vid[0] not in full_zones}
    return (zones or list(default_zones)), (view_filter or None)


def _scan_points_in_box(
    scan_points, pose_map: Tuple[float, float, float], target_xy: Tuple[float, float], half_box_m: float = 0.55
) -> int:
    """2D LiDAR 로컬 점군을 `/map` 좌표로 옮겨 `target_xy` 구획 안의 점 개수를 셉니다."""
    if scan_points is None or len(scan_points) == 0:
        return 0
    px, py, yaw = float(pose_map[0]), float(pose_map[1]), float(pose_map[2])
    tx, ty = float(target_xy[0]), float(target_xy[1])
    c, s = math.cos(yaw), math.sin(yaw)
    count = 0
    for pt in scan_points:
        mx = px + float(pt[0]) * c - float(pt[1]) * s
        my = py + float(pt[0]) * s + float(pt[1]) * c
        if abs(mx - tx) <= half_box_m and abs(my - ty) <= half_box_m:
            count += 1
    return count


def detect_unregistered_slots(
    scan_points,
    pose_map: Optional[Tuple[float, float, float]],
    empty_markers: Sequence[Tuple[str, Tuple[float, float]]],
    *,
    max_range_m: float = 3.5,
    half_box_m: float = 0.55,
    min_points: int = 8,
) -> List[Tuple[str, Tuple[float, float], int]]:
    """DB상 빈 구획(`empty_markers`) 중 2D LiDAR에 미등록 적재물이 포착된 자리를 반환합니다."""
    if pose_map is None or scan_points is None or len(scan_points) == 0:
        return []
    px, py, _ = pose_map
    hits: List[Tuple[str, Tuple[float, float], int]] = []
    for zone, mxy in empty_markers:
        if math.hypot(mxy[0] - px, mxy[1] - py) > max_range_m:
            continue
        cnt = _scan_points_in_box(scan_points, pose_map, mxy, half_box_m=half_box_m)
        if cnt >= min_points:
            hits.append((zone, mxy, cnt))
    return hits


def is_slot_empty_in_scan(
    scan_points,
    pose_map: Optional[Tuple[float, float, float]],
    slot_xy: Tuple[float, float],
    *,
    half_box_m: float = 0.92,
    max_points: int = 3,
) -> bool:
    """도킹 실패 시 해당 구획이 실제로 비어 있는지(팔레트 유실/미적재) 2D LiDAR 점군으로 확인합니다."""
    if pose_map is None or scan_points is None or len(scan_points) == 0:
        return False
    return _scan_points_in_box(scan_points, pose_map, slot_xy, half_box_m=half_box_m) <= max_points


def build_viewpoints(cfg: Dict, manifest: Optional[SlotManifestProvider] = None) -> List[Viewpoint]:
    """설정의 보관 슬롯(또는 `SlotManifestProvider`)에서 점검 위치와 '그 자리에 있어야 할 드럼' 목록을 만듭니다."""
    zones = cfg["storage_zones"]
    by_zone: Dict[str, List[SlotRecord]] = {}
    if manifest is not None:
        for rec in manifest.occupied_slots(("A", "B")):
            by_zone.setdefault(rec.zone, []).append(rec)
    out: List[Viewpoint] = []
    for z_index, zone in enumerate(("A", "B"), start=1):
        zcfg = zones[zone]
        if manifest is not None:
            recs = by_zone.get(zone, [])
            slots = [r.xy for r in recs]
        else:
            recs = []
            slots = [tuple(map(float, s)) for s in zcfg["slots_xy"]]
        if not slots:
            continue
        layout_slots = [tuple(map(float, s)) for s in zcfg.get("slots_xy", [])] or slots
        # 좌표가 조금씩 어긋나도 앞줄·뒷줄이 갈리도록 두 줄의 중간선으로 나눕니다
        row_split = row_split_y(layout_slots)
        level = "low" if zone == "A" else "intermediate"
        nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES[zone]))
        overrides = {str(k): float(v) for k, v in (zcfg.get("drum_dose_overrides_msvh") or {}).items()}
        single_row = row_split > max(y for _, y in layout_slots)
        for i, (px, py) in enumerate(slots):
            rec = recs[i] if i < len(recs) else None
            slot_idx = int(rec.slot_index) if rec is not None else i
            tiers = int(rec.tiers) if rec is not None else slot_tier_count(zcfg, slot_idx)
            rec_serials = rec.expected_serials if rec is not None else None
            baseline_dose = rec.baseline_dose_msvh if rec is not None else None
            is_front_row = py < row_split
            outer_side = "FRONT" if is_front_row else "REAR"
            outer_sign = -1.0 if is_front_row else 1.0
            inner_side = "REAR" if single_row else ("MID_N" if is_front_row else "MID_S")
            inner_sign = -outer_sign
            for side, sign, k_base in ((outer_side, outer_sign, 0), (inner_side, inner_sign, 2)):
                drum_y = py + sign * DRUM_OFFSET_M
                surface_y = drum_y + sign * DRUM_RADIUS_M
                if side == "MID_N":
                    dist = MID_N_VIEW_DIST_M
                elif side == "MID_S":
                    dist = MID_VIEW_DIST_M
                elif side == "FRONT":
                    dist = FRONT_VIEW_DIST_M
                else:
                    dist = REAR_VIEW_DIST_M
                stand = (px, surface_y + sign * (dist + CAMERA_FORWARD_M))
                face_drums: List[Drum] = []
                for tier in range(1, tiers + 1):
                    for k_off, dx in enumerate((-DRUM_OFFSET_M, DRUM_OFFSET_M)):
                        default_serial = f"2026{z_index}{slot_idx:02d}{(tier - 1) * 10 + k_base + k_off:03d}"
                        flat_idx = (tier - 1) * 4 + k_base + k_off
                        serial = (
                            str(rec_serials[flat_idx])
                            if rec_serials is not None and flat_idx < len(rec_serials) and str(rec_serials[flat_idx]).strip()
                            else default_serial
                        )
                        face_drums.append(
                            Drum(
                                serial=serial,
                                level=level,
                                xyz=(px + dx, surface_y, LABEL_Z_M + (tier - 1) * TIER_HEIGHT_M),
                                face_yaw=sign * math.pi / 2.0,
                                radius=DRUM_RADIUS_M,
                                center_xyz=(px + dx, drum_y, LABEL_Z_M + (tier - 1) * TIER_HEIGHT_M),
                                surface_dose_msvh=overrides.get(
                                    serial,
                                    overrides.get(
                                        default_serial,
                                        nominals[(slot_idx + k_base + k_off + tier - 1) % len(nominals)],
                                    ),
                                ),
                                tier=tier,
                            )
                        )
                out.append(
                    Viewpoint(
                        f"{zone}{slot_idx + 1}_{side}",
                        zone,
                        side,
                        stand,
                        (px, drum_y),
                        tuple(face_drums),
                        slot_index=slot_idx,
                        baseline_dose_msvh=baseline_dose,
                    )
                )
    return out


def database(viewpoints: Sequence[Viewpoint]) -> Dict[str, str]:
    """label_reader 가 쓰는 {일련번호: 준위} DB."""
    return {d.serial: d.level for v in viewpoints for d in v.drums}


def _policy_thresholds(drum_specs: Optional[Dict]) -> Tuple[float, float]:
    specs = drum_specs or {}
    quarantine_limit = float(specs.get("radiation_policy", {}).get("korad_surface_dose_limit_msvh", 2.0))
    ilw_min = float(specs.get("radiation_grades", {}).get("B", {}).get("dose_msvh_min", 0.5))
    return quarantine_limit, ilw_min


MAX_NEIGHBOR_DOSE_MSVH = 50.0


def _bounded_dose(value: float) -> float:
    return min(MAX_NEIGHBOR_DOSE_MSVH, max(0.0, float(value)))


class DoseReconciler:
    """여러 정차 위치의 선량 측정을 함께 풀어 드럼별 표면 선량을 추정합니다.

    정차 위치마다 전면 드럼 선량을 역산할 때 이웃 드럼을 '정상 공칭'으로 가정하면, 이웃에 이상 드럼이 있을 때 정차 위치가 멀수록
    오차가 커집니다. 이미 측정한 다른 정차 위치의 추정값을 이웃 값으로 쓰고, 값이 더 바뀌지 않을 때까지 정차 위치들을 돌며 갱신
    (Gauss-Seidel) 합니다. 정차 위치당 가장 최근 측정 하나만 보관하고, `ttl_sec` 가 지난 것은 버립니다
    (드럼이 옮겨졌을 수 있음). 순서대로 한 번 지나가는 동안 아직 가지 않은 정차 위치의 이상은 알 수 없으므로 그 이전 보고는
    바뀌지 않지만, 보관된 추정값은 계속 갱신됩니다. 그래서 `record_report` 로 보고한 값을 적어 두고, 새 측정이 들어올 때
    `revisions` 가 이미 보고한 정차 위치를 다시 계산해 크게 달라진 것만 알려 줍니다 (수정 보고).
    """

    def __init__(self, *, ttl_sec: float = 3600.0, max_sweeps: int = 40, tol_msvh: float = 0.002,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.ttl_sec = float(ttl_sec)
        self.max_sweeps = int(max_sweeps)
        self.tol_msvh = float(tol_msvh)
        self._clock = clock
        self._entries: Dict[str, Dict] = {}
        self._estimates: Dict[str, float] = {}

    def reset(self) -> None:
        self._entries.clear()
        self._estimates.clear()

    def add(self, viewpoint: Viewpoint, ambient_dose_msvh: float, *, upper_dose_msvh: Optional[float] = None,
            sensor_xy: Optional[Tuple[float, float]] = None, mid_dist_m: Optional[float] = None) -> None:
        self._entries[viewpoint.vid] = {
            "view": viewpoint, "t": self._clock(), "ambient": float(ambient_dose_msvh),
            "upper": None if upper_dose_msvh is None else float(upper_dose_msvh),
            "xy": None if sensor_xy is None else (float(sensor_xy[0]), float(sensor_xy[1])),
            "mid": None if mid_dist_m is None else float(mid_dist_m),
            "reported": None,
        }

    def record_report(self, vid: str, dose_check: Dict) -> None:
        """정차 위치 `vid` 에 대해 실제로 보고한 선량 판정을 적어 둡니다 (이후 수정 보고의 비교 기준)."""
        entry = self._entries.get(vid)
        if entry is not None:
            entry["reported"] = {
                "estimated_surface_dose_msvh": float(dose_check["estimated_surface_dose_msvh"]),
                "ok": bool(dose_check["ok"]),
                "alert_type": str(dose_check.get("alert_type") or ""),
            }

    def revisions(self, cfg: Dict, drum_specs: Optional[Dict] = None, *, exclude: Optional[str] = None,
                  min_abs_msvh: float = 0.30, min_rel: float = 0.50) -> List[Dict]:
        """이미 보고한 정차 위치를 지금까지의 모든 측정으로 다시 계산해, 판정이 뒤집혔거나 추정 표면 선량이
        `max(min_abs_msvh, min_rel × 보고값)` 이상 달라진 것만 돌려줍니다. 돌려준 것은 새 값을 보고한 것으로 적어 두어 같은 수정이 반복되지 않습니다."""
        out: List[Dict] = []
        for vid, e in self._entries.items():
            prev = e.get("reported")
            if vid == exclude or prev is None:
                continue
            dc = estimate_viewpoint_dose(
                e["view"], e["ambient"], cfg, drum_specs, sensor_xy=e["xy"], mid_dist_m=e["mid"],
                upper_dose_msvh=e["upper"], baseline_dose_msvh=getattr(e["view"], "baseline_dose_msvh", None),
                neighbor_doses_msvh=self._estimates,
            )
            new_est = float(dc["estimated_surface_dose_msvh"])
            old_est = float(prev["estimated_surface_dose_msvh"])
            flipped = bool(dc["ok"]) != bool(prev["ok"])
            if flipped or abs(new_est - old_est) >= max(float(min_abs_msvh), float(min_rel) * max(old_est, 0.05)):
                out.append({"viewpoint": vid, "view": e["view"], "previous": dict(prev), "revised": dc})
                self.record_report(vid, dc)
        return out

    def resolve(self, cfg: Dict, drum_specs: Optional[Dict] = None) -> Dict[str, float]:
        now = self._clock()
        for vid in [v for v, e in self._entries.items() if now - e["t"] > self.ttl_sec]:
            for d in self._entries.pop(vid)["view"].drums:
                self._estimates.pop(d.serial, None)
        for _ in range(self.max_sweeps):
            change = 0.0
            for e in self._entries.values():
                res = estimate_viewpoint_dose(
                    e["view"], e["ambient"], cfg, drum_specs, sensor_xy=e["xy"], mid_dist_m=e["mid"],
                    upper_dose_msvh=e["upper"], neighbor_doses_msvh=self._estimates,
                )
                for ser, val in res["drum_estimates_msvh"].items():
                    change = max(change, abs(val - self._estimates.get(ser, val)))
                    self._estimates[ser] = _bounded_dose(val)
            if change < self.tol_msvh:
                break
        return dict(self._estimates)

    def neighbor_doses(self) -> Dict[str, float]:
        return dict(self._estimates)


def estimate_viewpoint_dose(
    viewpoint: Viewpoint,
    ambient_dose_msvh: float,
    cfg: Dict,
    drum_specs: Optional[Dict] = None,
    *,
    sensor_xy: Optional[Tuple[float, float]] = None,
    mid_dist_m: Optional[float] = None,
    upper_dose_msvh: Optional[float] = None,
    baseline_dose_msvh: Optional[float] = None,
    drift_threshold_msvh: float = 0.35,
    background_msvh: float = STORAGE_BG_DOSE_MSVH,
    neighbor_doses_msvh: Optional[Mapping[str, float]] = None,
) -> Dict:
    """정차 위치의 주변 선량(mSv/h)에서 거리 제곱 법칙과 주변 정상 배경을 보정해 팔레트 전면 드럼 표면 선량을 추정합니다.

    상단 마스트 선량(`upper_dose_msvh`, z=1.58 m)이 함께 주어지면 2단 적재 면의 1층·2층 표면 선량을 2×2 역산으로 분리 추정합니다.
    시연용 이상 드럼 설정(`drum_dose_overrides_msvh`)은 참조하지 않고 오직 측정된 주변 선량과 기하 거리만 씁니다.

    전면 밖 드럼(이웃)의 기여는 기본적으로 정상 공칭 선량으로 가정해 뺍니다. 이웃에 이상 드럼이 있으면 이 가정이 틀려 정차 위치가
    멀수록 오차가 커지므로, 다른 정차 위치 측정에서 얻은 이웃 드럼 추정 선량 `neighbor_doses_msvh` ({시리얼: mSv/h}) 가 있으면
    공칭 대신 그 값을 씁니다 (`DoseReconciler` 가 만듭니다). 주지 않으면 이전과 같습니다.
    """
    sign = -1.0 if viewpoint.stand_xy[1] < viewpoint.look_at[1] else 1.0
    if sensor_xy is not None:
        px, py = float(sensor_xy[0]), float(sensor_xy[1])
    elif mid_dist_m is not None and float(mid_dist_m) > 0.1:
        px, py = float(viewpoint.look_at[0]), float(viewpoint.look_at[1] + sign * float(mid_dist_m))
    else:
        px, py = float(viewpoint.stand_xy[0]), float(viewpoint.stand_xy[1])

    pz = STORAGE_SENSOR_Z_M
    pz_hi = STORAGE_UPPER_SENSOR_Z_M
    walls = _storage_shielding_walls(cfg)
    nominal_sources = storage_radiation_sources(cfg, apply_overrides=False)
    front_tiers = {d.serial: d.tier for d in viewpoint.drums}
    min_r2 = STORAGE_MIN_RADIUS_M ** 2
    neighbors = neighbor_doses_msvh or {}

    others_ambient = float(background_msvh)
    expected_ambient = float(background_msvh)
    front_gain = 0.0
    others_upper = float(background_msvh)
    g_ll = g_lh = g_hl = g_hh = 0.0
    for src in nominal_sources:
        sx, sy, sz = src["xyz"]
        r2 = max((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2, min_r2)
        att = _wall_attenuation(px, py, sx, sy, walls)
        contrib = (src["strength"] * att) / r2
        expected_ambient += contrib
        r2_hi = max((px - sx) ** 2 + (py - sy) ** 2 + (pz_hi - sz) ** 2, min_r2)
        tier = front_tiers.get(src["serial"])
        strength = src["strength"]
        if tier is None and src["serial"] in neighbors:
            strength = _bounded_dose(neighbors[src["serial"]]) * (src["surface_radius_m"] ** 2)
        contrib = (strength * att) / r2
        contrib_hi = (strength * att) / r2_hi
        if tier is not None:
            g_lo = ((src["surface_radius_m"] ** 2) * att) / r2
            g_hi = ((src["surface_radius_m"] ** 2) * att) / r2_hi
            front_gain += g_lo
            if tier == 1:
                g_ll += g_lo
                g_hl += g_hi
            else:
                g_lh += g_lo
                g_hh += g_hi
        else:
            others_ambient += contrib
            others_upper += contrib_hi

    # LiDAR 도킹 거리(mid_dist_m)가 있으면 전면 드럼(1·2단 포함)과의 실제 거리로 게인을 한 번 더 정밀화합니다.
    if sensor_xy is None and mid_dist_m is not None and float(mid_dist_m) > 0.1:
        front_gain = sum(
            (STORAGE_DRUM_SURFACE_R_M ** 2)
            / max(float(mid_dist_m) ** 2 + DRUM_OFFSET_M ** 2 + (d.center_xyz[2] - pz) ** 2, min_r2)
            for d in viewpoint.drums
        )

    meas = max(0.0, float(ambient_dose_msvh))
    net_front = max(0.0, meas - others_ambient)
    est_surface = net_front / max(1e-6, front_gain)
    tier_doses: Dict[int, float] = {}
    drum_estimates: Optional[Dict[str, float]] = None
    if upper_dose_msvh is not None and len(viewpoint.tiers) >= 2:
        meas_hi = max(0.0, float(upper_dose_msvh))
        net_hi = max(0.0, meas_hi - others_upper)
        det = g_ll * g_hh - g_lh * g_hl
        if abs(det) > 1e-8:
            d_t1 = max(0.0, (net_front * g_hh - net_hi * g_lh) / det)
            d_t2 = max(0.0, (g_ll * net_hi - g_hl * net_front) / det)
            tier_doses = {1: round(d_t1, 3), 2: round(d_t2, 3)}
            est_surface = max(d_t1, d_t2)
            drum_estimates = {d.serial: (d_t1 if d.tier == 1 else d_t2) for d in viewpoint.drums}
    zcfg = cfg.get("storage_zones", {}).get(viewpoint.zone, {})
    noms = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or _DEFAULT_ZONE_DRUM_DOSES.get(viewpoint.zone, (0.5,))))
    zone_nom = sum(noms) / max(1, len(noms))
    est_peak = max(est_surface, 2.0 * est_surface - zone_nom)

    quarantine_limit, ilw_min = _policy_thresholds(drum_specs)
    zone_limit = quarantine_limit if viewpoint.zone == "B" else ilw_min

    if est_surface > quarantine_limit:
        ok = False
        alert_type = "QUARANTINE_TRANSFER_REQUIRED"
        severity = "HIGH"
        action = "RELOCATE_TO_QUARANTINE"
        summary = (
            f"{viewpoint.vid} (Bay {viewpoint.zone}): 추정 표면 선량 {est_surface:.2f} mSv/h "
            f"(단일 드럼 최대 {est_peak:.2f} mSv/h, 주변 {meas:.3f} mSv/h) > 청정 한도 {quarantine_limit:.2f} mSv/h "
            f"-> 320L 오버팩 밀봉 및 격리 이송 필요 ({action})"
        )
    elif viewpoint.zone == "A" and est_surface >= ilw_min:
        ok = False
        alert_type = "GRADE_MISMATCH"
        severity = "HIGH"
        action = "RELOCATE_TO_BAY_B"
        summary = (
            f"{viewpoint.vid} (Bay A 저준위): 추정 표면 선량 {est_surface:.2f} mSv/h "
            f"(단일 드럼 최대 {est_peak:.2f} mSv/h, 주변 {meas:.3f} mSv/h) >= 저준위 상한 {ilw_min:.2f} mSv/h "
            f"-> 중준위 B 구역 재배치 필요 ({action})"
        )
    elif baseline_dose_msvh is not None and (est_surface - float(baseline_dose_msvh)) >= float(drift_threshold_msvh):
        ok = False
        alert_type = "DOSE_DRIFT"
        severity = "MEDIUM"
        action = "INSPECT_SHIELDING_CHANGE"
        summary = (
            f"{viewpoint.vid} (Bay {viewpoint.zone}): 적재 기준({float(baseline_dose_msvh):.2f} mSv/h) 대비 "
            f"표면 선량 {est_surface:.2f} mSv/h 급증 (+{est_surface - float(baseline_dose_msvh):.2f} mSv/h)"
        )
    else:
        ok = True
        alert_type = ""
        severity = "LOW"
        action = ""
        summary = (
            f"{viewpoint.vid} (Bay {viewpoint.zone}): 선량 정상 (추정 표면 {est_surface:.2f} mSv/h <= "
            f"{zone_limit:.2f} mSv/h, 주변 {meas:.3f} mSv/h)"
        )

    out = {
        "ok": ok,
        "ambient_dose_msvh": round(meas, 4),
        "expected_ambient_msvh": round(expected_ambient, 4),
        "estimated_surface_dose_msvh": round(est_surface, 3),
        "estimated_peak_drum_msvh": round(est_peak, 3),
        "zone_limit_msvh": round(zone_limit, 2),
        "quarantine_limit_msvh": round(quarantine_limit, 2),
        "sensor_xy": [round(px, 3), round(py, 3)],
        "alert_type": alert_type,
        "severity": severity,
        "recommended_action": action,
        "summary": summary,
        "drum_estimates_msvh": {
            ser: round(float(v), 4)
            for ser, v in (drum_estimates or {d.serial: est_surface for d in viewpoint.drums}).items()
        },
        "neighbor_corrected": bool(neighbors),
    }
    if upper_dose_msvh is not None:
        out["upper_dose_msvh"] = round(max(0.0, float(upper_dose_msvh)), 4)
    if tier_doses:
        out["tier_surface_doses_msvh"] = tier_doses
    return out


def localize_hot_drum(
    viewpoint: Viewpoint,
    samples: Sequence[Tuple[Tuple[float, float], float, Optional[float]]],
    cfg: Dict,
    drum_specs: Optional[Dict] = None,
    *,
    background_msvh: float = STORAGE_BG_DOSE_MSVH,
    neighbor_doses_msvh: Optional[Mapping[str, float]] = None,
) -> Optional[Dict]:
    """좌·우 오프셋 + 상·하 2채널 선량 샘플로 전면 드럼(1·2단) 중 단일 이상 드럼 1개를 특정합니다.

    `samples` 는 `((x, y), lower_dose_msvh, upper_dose_msvh)` 목록입니다.
    각 후보 드럼 1개만 정상 기준 대비 초과 선량을 가진다고 가정해 비음수 최소제곱(NNLS) 잔차가 가장 작은 드럼을 고릅니다.
    """
    if not samples or not viewpoint.drums:
        return None
    walls = _storage_shielding_walls(cfg)
    nominal_sources = storage_radiation_sources(cfg, apply_overrides=False)
    nom_by_serial = {s["serial"]: s for s in nominal_sources}
    min_r2 = STORAGE_MIN_RADIUS_M ** 2
    neighbors = neighbor_doses_msvh or {}
    front_serials = {d.serial for d in viewpoint.drums}

    channels: List[Tuple[float, float, float, float]] = []
    for xy, low_d, high_d in samples:
        px, py = float(xy[0]), float(xy[1])
        channels.append((px, py, STORAGE_SENSOR_Z_M, max(0.0, float(low_d))))
        if high_d is not None:
            channels.append((px, py, STORAGE_UPPER_SENSOR_Z_M, max(0.0, float(high_d))))

    residuals: List[float] = []
    for px, py, pz, meas in channels:
        exp_nom = float(background_msvh)
        for src in nominal_sources:
            sx, sy, sz = src["xyz"]
            r2 = max((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2, min_r2)
            att = _wall_attenuation(px, py, sx, sy, walls)
            strength = src["strength"]
            if src["serial"] not in front_serials and src["serial"] in neighbors:
                strength = _bounded_dose(neighbors[src["serial"]]) * (src["surface_radius_m"] ** 2)
            exp_nom += (strength * att) / r2
        residuals.append(meas - exp_nom)

    ranked = []
    for drum in viewpoint.drums:
        src = nom_by_serial.get(drum.serial)
        sx, sy, sz = src["xyz"] if src is not None else drum.center_xyz
        r_surf = src["surface_radius_m"] if src is not None else STORAGE_DRUM_SURFACE_R_M
        nom_dose = src["surface_dose_msvh"] if src is not None else drum.surface_dose_msvh
        gains: List[float] = []
        for px, py, pz, _ in channels:
            r2 = max((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2, min_r2)
            att = _wall_attenuation(px, py, sx, sy, walls)
            gains.append(((r_surf ** 2) * att) / r2)
        denom = sum(g * g for g in gains)
        delta = max(0.0, sum(g * r for g, r in zip(gains, residuals)) / max(1e-12, denom))
        sse = sum((r - g * delta) ** 2 for g, r in zip(gains, residuals))
        ranked.append({
            "serial": drum.serial,
            "tier": int(drum.tier),
            "estimated_surface_dose_msvh": round(float(nom_dose + delta), 3),
            "excess_dose_msvh": round(float(delta), 3),
            "residual_sse": round(float(sse), 8),
        })

    ranked.sort(key=lambda item: item["residual_sse"])
    best = ranked[0]
    conf = 1.0
    if len(ranked) > 1 and ranked[1]["residual_sse"] > 1e-12:
        conf = max(0.0, min(1.0, 1.0 - best["residual_sse"] / ranked[1]["residual_sse"]))
    return {
        "serial": best["serial"],
        "tier": best["tier"],
        "estimated_surface_dose_msvh": best["estimated_surface_dose_msvh"],
        "residual_sse": best["residual_sse"],
        "confidence": round(conf, 3),
        "sample_count": len(samples),
        "candidates": ranked,
    }


def estimate_quarantine_zone_dose(
    zone: str,
    ambient_dose_msvh: float,
    cfg: Dict,
    drum_specs: Optional[Dict] = None,
    *,
    sensor_xy: Optional[Tuple[float, float]] = None,
    background_msvh: float = STORAGE_BG_DOSE_MSVH,
) -> Dict:
    """격리 구역(Q1 · Q2) 순찰 지점에서 320L 오버팩 외부 차폐 표면 선량이 기준(<= 2.0 mSv/h) 이내인지 확인합니다."""
    z_clean = str(zone).strip().upper()
    zcfg = cfg.get("storage_zones", {}).get(z_clean, {})
    entry = tuple(map(float, zcfg.get("entry_xy", (30.0, 2.5))))
    px, py = (float(sensor_xy[0]), float(sensor_xy[1])) if sensor_xy is not None else entry
    pz = STORAGE_SENSOR_Z_M
    walls = _storage_shielding_walls(cfg)
    nominal_sources = storage_radiation_sources(cfg, apply_overrides=False)
    min_r2 = STORAGE_MIN_RADIUS_M ** 2

    others_ambient = float(background_msvh)
    expected_ambient = float(background_msvh)
    zone_gain = 0.0
    for src in nominal_sources:
        sx, sy, sz = src["xyz"]
        r2 = max((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2, min_r2)
        att = _wall_attenuation(px, py, sx, sy, walls)
        contrib = (src["strength"] * att) / r2
        expected_ambient += contrib
        if src["zone"] == z_clean:
            zone_gain += ((src["surface_radius_m"] ** 2) * att) / r2
        else:
            others_ambient += contrib

    meas = max(0.0, float(ambient_dose_msvh))
    net_zone = max(0.0, meas - others_ambient)
    if zone_gain <= 1e-5:
        # Q1 등 초기 slots_xy 가 비어 있고 지게차가 동적 적재하는 구역: 바닥 구획선 기준으로 오버팩 감쇠 이득을 계산
        for mxy in zcfg.get("floor_slot_markers_xy") or ():
            sx, sy, sz = float(mxy[0]), float(mxy[1]), 0.80
            r2 = max((px - sx) ** 2 + (py - sy) ** 2 + (pz - sz) ** 2, min_r2)
            att = _wall_attenuation(px, py, sx, sy, walls)
            zone_gain += ((0.38 ** 2) * att) / r2
    est_surface = (net_zone / zone_gain) if zone_gain > 1e-5 else net_zone
    quarantine_limit, _ = _policy_thresholds(drum_specs)

    if est_surface > quarantine_limit:
        ok = False
        alert_type = "QUARANTINE_OVERPACK_HIGH_DOSE"
        severity = "HIGH"
        action = "CHECK_OVERPACK_SHIELDING"
        summary = (
            f"{z_clean}: 320L 오버팩 추정 외부 표면 선량 {est_surface:.2f} mSv/h (주변 {meas:.3f} mSv/h) "
            f"> 차폐 한도 {quarantine_limit:.2f} mSv/h -> 차폐 뚜껑 · V-밴드 밀봉 점검 필요 ({action})"
        )
    else:
        ok = True
        alert_type = ""
        severity = "LOW"
        action = ""
        summary = (
            f"{z_clean}: 320L 오버팩 차폐 정상 (추정 외부 표면 {est_surface:.2f} mSv/h <= "
            f"{quarantine_limit:.2f} mSv/h, 주변 {meas:.3f} mSv/h)"
        )

    return {
        "zone": z_clean,
        "ok": ok,
        "ambient_dose_msvh": round(meas, 4),
        "expected_ambient_msvh": round(expected_ambient, 4),
        "estimated_surface_dose_msvh": round(est_surface, 3),
        "zone_limit_msvh": round(quarantine_limit, 2),
        "sensor_xy": [round(px, 3), round(py, 3)],
        "alert_type": alert_type,
        "severity": severity,
        "recommended_action": action,
        "summary": summary,
    }


def apply_dose_check(report: Dict, dose_check: Optional[Dict]) -> Dict:
    """라벨 판정 결과 `report` 에 방사선량 적합성 판정 `dose_check` 를 합칩니다."""
    if dose_check is None:
        return report
    report["dose"] = dose_check
    if not dose_check.get("ok", True):
        report["status"] = "ALARM"
        problem = f"{dose_check['alert_type']} {dose_check['estimated_surface_dose_msvh']:.2f}mSv/h->{dose_check['recommended_action']}"
        if problem not in report["problems"]:
            report["problems"].append(problem)
    return report


def evaluate(viewpoint: Viewpoint, results: Sequence[Dict], *, dose_check: Optional[Dict] = None) -> Dict:
    """판독 결과를 '있어야 할 드럼' 과 비교하고 (선택) 방사선량 판정까지 반영합니다.

    status: OK / ALARM(틀린 라벨·미등록·다른 자리 드럼·구역 선량 초과) / RECHECK_NEEDED(덜 보이거나 번호를 못 읽음)

    - 등록 드럼의 바코드와 인쇄 숫자가 다르게 읽힌 `CODE_CONFLICT` 는 숫자/바코드 단발 오인식일 수 있으므로
      먼저 재촬영(`RECHECK_NEEDED`)하고, 다른 촬영에서 해당 등록 드럼이 `PASS` 로 확인되면 해소합니다.
    - 촬영 번호(`photo`)가 붙은 `UNREGISTERED` · `MISMATCH` · 비등록 `CODE_CONFLICT` 는 서로 다른 2장 이상에서
      반복 검출될 때 즉시 `ALARM` 으로 확정합니다. 1장에서만 나온 단발 오인식은 미확인 등록 드럼이 남아 있는 동안
      재촬영을 계속하고, 모든 등록 드럼이 `PASS` 로 확인되면 `transient_reads` 에만 기록해 오경보를 막습니다.
    """
    expected = {d.serial for d in viewpoint.drums}
    seen: Set[str] = set()
    problems: List[str] = []
    conflicts: List[str] = []
    doubtful: Dict[str, Set[int]] = {}
    doubtful_digits: Dict[str, Set[str]] = {}

    for r in results:
        status, serial = r.get("status"), r.get("serial")
        if status == "PASS" and serial in expected:
            seen.add(str(serial))
        elif status == "PASS":
            msg = f"WRONG_PLACE {serial}"
            if msg not in problems:
                problems.append(msg)
        elif status == "CODE_CONFLICT" and serial in expected:
            conflicts.append(str(serial))
        elif status in ("MISMATCH", "UNREGISTERED", "CODE_CONFLICT") and "photo" in r:
            key = f"{status} {serial}"
            doubtful.setdefault(key, set()).add(int(r["photo"]))
            digits = r.get("digits")
            if digits:
                doubtful_digits.setdefault(key, set()).add(str(digits))
        elif status in ("MISMATCH", "UNREGISTERED", "CODE_CONFLICT"):
            msg = f"{status} {serial}"
            if msg not in problems:
                problems.append(msg)

    missing = sorted(expected - seen)
    for key, photos in doubtful.items():
        # 비등록 바코드 오인식(CODE_CONFLICT)이라도 인쇄 숫자가 이미 PASS 확인된 등록 드럼이고 1장뿐이면 단발 노이즈로 분류
        linked_digits = doubtful_digits.get(key, set())
        if len(photos) >= 2 and not (key.startswith("CODE_CONFLICT ") and linked_digits and linked_digits <= seen):
            if key not in problems:
                problems.append(key)

    status = "ALARM" if problems else ("RECHECK_NEEDED" if missing else "OK")
    for s in dict.fromkeys(conflicts):
        if s not in seen:
            msg = f"CODE_CONFLICT {s}"
            if msg not in problems:
                problems.append(msg)

    single = [
        key for key, photos in doubtful.items()
        if key not in problems and (len(photos) < 2 or (key.startswith("CODE_CONFLICT ") and doubtful_digits.get(key, set()) <= seen))
    ]
    if missing:
        for key in single:
            if key not in problems:
                problems.append(key)

    report: Dict = {
        "viewpoint": viewpoint.vid,
        "zone": viewpoint.zone,
        "status": status,
        "expected": len(viewpoint.drums),
        "confirmed": len(viewpoint.drums) - len(missing),
        "missing": missing,
        "problems": problems,
    }
    if single and not missing:
        report["transient_reads"] = list(single)
    return apply_dose_check(report, dose_check)
