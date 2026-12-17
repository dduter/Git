"""팔레트 교체: 꽉 찬 팔레트는 Forklift C 가 저장 구역으로, 빈 팔레트는 ARM #1 이 보충 스택에서 적재 자리로.

시설 설계 (facility/pallet_layout.py 의 개정 7)를 반입 라인에 잇습니다.
  1. ARM #1 이 적재 자리(Load A/B)의 팔레트 4 자리를 채움 (palletizer.py)
  2. exchange_after_s 뒤 Forklift C 에 교체 임무: 적재 자리 팔레트 앞에 서서 (목적지 주행) 포크를 밑에 넣고 드럼째 들어
     (PICK_DOCK_PALLET) 청정 자동문을 지나 저장 칸(storage_slots)에 내려놓고 (DROP_AT_STORAGE) 포크를 빼서 대기 자리로.
     칸이 다 차면 처음 칸부터 다시 쓰며, 교체 명령을 낼 때 그 칸의 이전 팔레트를 치웁니다 (반출 대역, storage_clear).
     ROS 2 제어 (INTAKE_CONTROL 에 forklift) 면 저장 칸 고르기와 보충 시점은 nuclear_manager 가 정합니다: 이 셀은 교체 · 보충을
     forklift/request 로 청하고, manager 가 보낸 임무 (forklift/mission) 를 받으면 그 칸으로 장부를 맞춥니다 (forklift_drive.py)
  3. 팔레트가 떠난 적재 자리에는 ARM #1 이 보충 스택(arm1_pallet_stack)의 맨 위 빈 팔레트를 옮겨 놓음
     (facility_arm_controller.plan_arm1_pallet_refill). 지게차가 ARM #1 작업 범위를 벗어난 뒤에 시작합니다
  4. 새 팔레트가 서면 그 등급의 자리 장부를 비움 (ROS 2 제어면 arm1 노드에 exchanged 를 알림)
  5. 보충 스택이 비면 빈 팔레트 묶음(restock_count 장)이 빈 팔레트 패드(empty_pallet_stack.dispense_xy)에 나오고 Forklift C 가
     들어 보충 스택에 내려놓음 (PICK_EMPTY_STACK -> DROP_AT_ARM1_STACK)

지게차는 forklift_c/goal_nav 를 씁니다: 목적지마다 Hybrid A* (scene/forklift_nav) + 조향 제어기 (forklift_b/path_tracking 의
MPC) + 속도 PID. 포크 넣기 · 들기 · 내리기 · 빼기는 forklift_c/goal_nav/pallet_ops.py 의 임무 단계입니다. 계획 격자는 AMR 지도 +
장면 충돌체 + 지금 놓인 팔레트 (적재 자리 · 저장 칸 · 보충 스택 · 빈 팔레트 패드, 팔레트가 옮겨질 때마다 다시 그림) 입니다.
청정 자동문은 지게차가 가까이 오면 열고 (다 열리기 전에는 문 앞에서 기다림) 멀어지면 닫습니다 (문짝 충돌체는 USD 에서 끔).
지게차가 적재 자리나 ARM #1 작업 범위(2.55 m) 안에 있으면 ARM #1 은 그 자리에서 멈춥니다 (ISO 10218-2, sim_runner 와 같은 규칙).
팔레트 묶음(팔레트 + 드럼)은 키네마틱으로 포크를 따라 옮깁니다 (드럼은 집어 든 순간의 자세를 팔레트 기준으로 고정).

load_spec, load_facility, stack_base_z, storage_slots, slot_count, nav_config, home_pose, Missions 는 Isaac Sim 없이 씁니다.
ForkliftCell 은 재생 중에 Palletizer 가 만듭니다.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
from typing import Callable, Dict, List, Optional, Tuple

import yaml

from . import rigid_park as park
from .perf_probe import SECTIONS

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "forklift.yaml"
FACILITY_CONFIG = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"
GRADES = ("A", "B")
DOOR_GATES = ("clean_auto_door", "quarantine_auto_door")   # 교체 · 오버팩 경로에 있는 문 (지게차가 가까이 오면 엶)
OVERPACK_ZONE = "Q1"                                     # 봉인된 오버팩을 내려놓는 격리 저장 구역 (storage_zones)


@dataclass(frozen=True)
class PalletDims:
    block_h: float
    stringer_h: float
    deck_h: float
    size: float
    mass_kg: float

    @property
    def height(self) -> float:
        return self.block_h + self.stringer_h + self.deck_h


@dataclass(frozen=True)
class ForkliftCellSpec:
    forklift_path: str
    pallets_path: str
    usd_cache: str
    hide: Tuple[str, ...]
    hide_prefix: Tuple[str, ...]
    pallet: PalletDims
    pallet_top_tcp: float          # ARM #1 이 팔레트를 들 때 팔레트 윗면이 TCP 아래 이만큼 (m)
    refill_transfer: float         # ARM #1 넘기기 시간 (s)
    refill_clear: float            # 지게차가 ARM #1 범위를 벗어나 있어야 하는 시간 (s)
    restock: bool
    restock_count: int
    storage_clear: bool
    step_dt_max: float
    usd_url: str = ""                                 # 사본이 없을 때 참조할 NVIDIA 에셋 서버 주소
    nav: Dict = field(default_factory=dict)           # forklift.nav: goal_nav 설정 덮어쓰기 · 대기 자리 · 문 · 인터록
    handling: Dict = field(default_factory=dict)      # forklift.handling: 포크 넣기 · 들기 (pallet_ops.ForkHandling)
    refill_line_speed: float = 1.0  # ARM #1 빈 팔레트 보충의 상하 직선 이동 속도 배율 (접촉 구간 · 시험 들기는 그대로)
    entry_gate: Dict = field(default_factory=dict)    # forklift.entry_gate: 출입 요청 -> ARM #1 안전 자세 -> 진입 허가 (entry_gate.py)
    vehicle: str = "forklift_c"     # 지게차 제어: forklift_c (기본, goal_nav) | forklift_b (forklift_b 계획기 · 감독기, forklift_b_cell.py)


def load_spec(config_path: Optional[Path] = None) -> ForkliftCellSpec:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["forklift"]
    p = cfg["pallet"]
    spec = ForkliftCellSpec(
        forklift_path=str(cfg["forklift_path"]), pallets_path=str(cfg["pallets_path"]), usd_cache=str(cfg["usd_cache"]),
        hide=tuple(str(v) for v in cfg.get("hide") or ()), hide_prefix=tuple(str(v) for v in cfg.get("hide_prefix") or ()),
        pallet=PalletDims(block_h=float(p["block_h_m"]), stringer_h=float(p["stringer_h_m"]), deck_h=float(p["deck_h_m"]),
                          size=float(p["size_m"]), mass_kg=float(p["mass_kg"])),
        pallet_top_tcp=float(cfg["pallet_top_tcp_m"]), refill_transfer=float(cfg["refill_transfer_s"]),
        refill_clear=float(cfg["refill_clear_s"]),
        refill_line_speed=float(cfg.get("refill_line_speed_scale", 1.0)), restock=bool(cfg.get("restock", True)),
        restock_count=int(cfg.get("restock_count", 5)), storage_clear=bool(cfg.get("storage_clear", True)),
        step_dt_max=float(cfg.get("step_dt_max_s", 0.10)),
        usd_url=str(cfg.get("usd_url") or ""), nav=dict(cfg.get("nav") or {}), handling=dict(cfg.get("handling") or {}),
        entry_gate=dict(cfg.get("entry_gate") or {}),
        vehicle=str(os.environ.get("INTAKE_FORKLIFT_VEHICLE") or cfg.get("vehicle", "forklift_c")).lower())
    if spec.vehicle not in ("forklift_b", "forklift_c"):
        raise ValueError(f"forklift.vehicle 은 forklift_b 또는 forklift_c: {spec.vehicle!r}")
    for path in (spec.forklift_path, spec.pallets_path, *spec.hide):
        if not path.startswith("/") or "//" in path:
            raise ValueError(f"forklift: prim 경로가 아닙니다: {path!r}")
    if spec.pallet.height <= 0.0 or spec.pallet_top_tcp <= 0.0 or spec.restock_count < 1 or spec.step_dt_max <= 0.0:
        raise ValueError("forklift: 팔레트 높이 · pallet_top_tcp_m · step_dt_max_s 는 양수, restock_count >= 1")
    return spec


def load_facility() -> Dict:
    return yaml.safe_load(FACILITY_CONFIG.read_text(encoding="utf-8"))


def stack_base_z(stack_zone: Dict, spec: ForkliftCellSpec, level: int) -> float:
    """보충 스택의 level 번째 (아래부터 0) 팔레트 밑면 높이."""
    return float(stack_zone.get("floor_z_m", 0.0)) + level * spec.pallet.height


def storage_slot_specs(cfg: Dict, grade: str, levels: int = 2) -> List[Dict]:
    """지게차가 꽉 찬 팔레트를 내려놓을 저장 칸 메타 목록 (뒷줄 -> 앞줄 순, 초기 적재만 제외하고 모든 빈 구획 사용).

    각 항목: {"xy": (x, y), "pre_tiers": 초기 적재 층 수, "zone": grade, "location": f"{grade}-{marker_idx+1}"}.
    바닥 구획선(floor_slot_markers_xy)이 없으면 slots_xy 그대로 (pre_tiers=0).
    """
    zone = cfg["storage_zones"][grade]
    entry = tuple(float(v) for v in zone["entry_xy"])
    slots = [tuple(float(v) for v in s) for s in zone.get("slots_xy") or []]
    slot_tiers = list(zone.get("slot_tiers") or ())
    markers = [tuple(float(v) for v in m) for m in zone.get("floor_slot_markers_xy") or []]
    max_lv = max(1, int(levels))
    if not markers:
        pts = slots or [entry]
        return [dict(xy=pt, pre_tiers=0, zone=str(grade), location=f"{grade}-{i + 1}") for i, pt in enumerate(pts)]
    # 각 구획의 초기 적재 층 수 계산
    annotated = []
    for idx, m in enumerate(markers):
        pre = 0
        for s_idx, s in enumerate(slots):
            if math.hypot(m[0] - s[0], m[1] - s[1]) <= 0.5:
                pre = max(1, int(slot_tiers[s_idx])) if s_idx < len(slot_tiers) else 1
                break
        annotated.append(dict(xy=m, pre_tiers=pre, zone=str(grade), location=f"{grade}-{idx + 1}",
                              dist=abs(m[1] - entry[1])))
    # 같은 열에서 통로 쪽(앞줄)에 초기 적재 모형이 서 있으면 그 뒤(뒷줄)는 진입 불가
    by_col: Dict[float, List[Dict]] = {}
    for item in annotated:
        by_col.setdefault(round(item["xy"][0], 2), []).append(item)
    usable = []
    for _, col in sorted(by_col.items()):
        col_front_to_back = sorted(col, key=lambda it: it["dist"])
        blocked_behind = False
        for it in col_front_to_back:
            if not blocked_behind and it["pre_tiers"] < max_lv:
                usable.append(it)
            if it["pre_tiers"] > 0:
                blocked_behind = True
    # 뒷줄을 먼저 채워 앞줄이 뒷줄 진입을 막지 않도록 정렬 (-dist, +x)
    usable.sort(key=lambda it: (-round(it["dist"], 2), it["xy"][0]))
    if usable:
        return [dict(xy=it["xy"], pre_tiers=it["pre_tiers"], zone=it["zone"], location=it["location"]) for it in usable]
    pts = slots or [entry]
    return [dict(xy=pt, pre_tiers=0, zone=str(grade), location=f"{grade}-{i + 1}") for i, pt in enumerate(pts)]


def storage_slots(cfg: Dict, grade: str, levels: int = 2) -> List[Tuple[float, float]]:
    """지게차가 꽉 찬 팔레트를 내려놓을 저장 칸 좌표 목록 (뒷줄 -> 앞줄 순)."""
    return [item["xy"] for item in storage_slot_specs(cfg, grade, levels=levels)]


def preoccupied_levels(cfg: Dict, grade: str, levels: int = 2) -> List[Tuple[int, int]]:
    """storage_slots 기준 초기 시설 적재로 이미 차 있어 건드리지 않아야 하는 (칸, 층) 목록."""
    out: List[Tuple[int, int]] = []
    for idx, item in enumerate(storage_slot_specs(cfg, grade, levels=levels)):
        for lv in range(int(item["pre_tiers"])):
            out.append((idx, lv))
    return out


def overpack_slot_specs(spec: "ForkliftCellSpec", cfg: Dict) -> List[Dict]:
    """봉인된 오버팩을 내려놓을 격리 저장 칸 메타 목록 (뒷줄 -> 앞줄 순, 초기 적재 Q2-1/Q2-2 제외 6칸).

    각 항목: {"xy": (x, y), "zone": "Q1"|"Q2", "location": "Q1-1".., "fork": "+y"|"50"}.
    """
    ov = spec.nav.get("overpack") or {}
    back_fork = str(ov.get("storage_fork", "+y"))
    front_fork = str(ov.get("front_storage_fork", "50"))
    explicit = ov.get("slots_xy")
    if explicit:
        out = []
        for idx, raw in enumerate(explicit):
            xy = (float(raw[0]), float(raw[1]))
            z, loc = storage_zone_and_location(cfg, OVERPACK_ZONE, xy, idx)
            fork = front_fork if xy[1] < 7.6 else back_fork
            out.append(dict(xy=xy, zone=z, location=loc, fork=fork))
        return out
    zones_cfg = cfg.get("storage_zones") or {}
    zone_names = [str(z).upper() for z in (ov.get("zones") or [OVERPACK_ZONE, "Q2"]) if str(z).upper() in zones_cfg]
    if not zone_names:
        zone_names = [OVERPACK_ZONE]
    items: List[Dict] = []
    for zname in zone_names:
        zcfg = zones_cfg[zname]
        entry = tuple(float(v) for v in zcfg["entry_xy"])
        pre_slots = [tuple(float(v) for v in s) for s in zcfg.get("slots_xy") or []]
        markers = [tuple(float(v) for v in m) for m in zcfg.get("floor_slot_markers_xy") or []]
        if not markers:
            continue
        ys = [m[1] for m in markers]
        mid_y = (min(ys) + max(ys)) / 2.0 if (max(ys) - min(ys)) > 0.5 else min(ys) - 1.0
        for idx, m in enumerate(markers):
            if any(math.hypot(m[0] - s[0], m[1] - s[1]) <= 0.5 for s in pre_slots):
                continue
            fork = front_fork if m[1] < mid_y else back_fork
            items.append(dict(xy=m, zone=zname, location=f"{zname}-{idx + 1}", fork=fork,
                              dist=abs(m[1] - entry[1])))
    items.sort(key=lambda it: (-round(it["dist"], 2), it["xy"][0]))
    if items:
        return [dict(xy=it["xy"], zone=it["zone"], location=it["location"], fork=it["fork"]) for it in items]
    return [dict(xy=xy, zone=OVERPACK_ZONE, location=f"{OVERPACK_ZONE}-{i + 1}", fork=back_fork)
            for i, xy in enumerate(storage_slots(cfg, OVERPACK_ZONE, levels=1))]


def overpack_slots(spec: "ForkliftCellSpec", cfg: Dict) -> List[Tuple[float, float]]:
    """봉인된 오버팩을 내려놓을 격리 저장 칸 좌표 목록 (forklift_b 는 nav.forklift_b.overpack_slots_xy 우선)."""
    if getattr(spec, "vehicle", None) == "forklift_b":
        b_slots = (spec.nav.get("forklift_b") or {}).get("overpack_slots_xy")
        if b_slots:
            return [(float(x), float(y)) for x, y in b_slots]
    return [item["xy"] for item in overpack_slot_specs(spec, cfg)]


def storage_slots_b(cfg: Dict, grade: str) -> List[Tuple[float, float]]:
    """Forklift B 저장 칸: 바닥 구획선 모두. 뒷줄 (통로 entry_xy 에서 먼 줄) 서 -> 동, 그다음 앞줄 서 -> 동."""
    zone = cfg["storage_zones"][grade]
    markers = [tuple(float(v) for v in m) for m in zone.get("floor_slot_markers_xy") or []]
    if not markers:
        return storage_slots(cfg, grade)
    entry_y = float(zone["entry_xy"][1])
    rows: Dict[float, List[Tuple[float, float]]] = {}
    for m in markers:
        rows.setdefault(round(abs(m[1] - entry_y), 1), []).append(m)
    out: List[Tuple[float, float]] = []
    for _, row in sorted(rows.items(), reverse=True):
        out += sorted(row, key=lambda m: m[0])
    return out


def slot_blockers(slots: List[Tuple[float, float]], entry_y: float, slot: int) -> List[int]:
    """slot 으로 들어가는 길을 막는 칸: 같은 열 (x 0.5 m 안) 에서 통로 쪽에 있는 칸."""
    sx, sy = slots[slot]
    return [j for j, (x, y) in enumerate(slots)
            if j != slot and abs(x - sx) < 0.5 and abs(y - entry_y) < abs(sy - entry_y) - 0.5]


def quarantine_label(cfg: Dict, xy) -> Optional[str]:
    """격리 칸 자리 xy 를 사람이 부르는 이름으로: 그 자리가 든 구역 (Q1 · Q2) 의 바닥 구획 번호."""
    for zone in ("Q1", "Q2"):
        for i, m in enumerate((cfg.get("storage_zones") or {}).get(zone, {}).get("floor_slot_markers_xy") or []):
            if math.hypot(float(m[0]) - float(xy[0]), float(m[1]) - float(xy[1])) < 0.3:
                return f"{zone} 칸 {i}"
    return None


def fill_order_b(spec: "ForkliftCellSpec", n_slots: int, levels: int) -> List[Tuple[int, int]]:
    """Forklift B 저장 차례 (칸, 층): nav.forklift_b.storage_fill_order 중 칸 · 층 수 안의 것."""
    raw = ((spec.nav.get("forklift_b") or {}).get("storage_fill_order")) or []
    order = [(int(s), int(lv)) for s, lv in raw if 0 <= int(s) < n_slots and 0 <= int(lv) < levels]
    return order or [(s, lv) for lv in range(levels) for s in range(n_slots)]


def choose_in_order(order: List[Tuple[int, int]], occupied, cursor: int) -> Tuple[int, Tuple[int, int]]:
    """order 에서 cursor 부터 처음 빈 (칸, 층) 과 그 차례 번호. 2 층은 그 칸 바닥이 찼을 때만."""
    taken = {(int(s), int(lv)) for s, lv in occupied}
    n = len(order)
    for k in range(n):
        i = (int(cursor) + k) % n
        slot, level = order[i]
        if (slot, level) in taken or (level > 0 and (slot, level - 1) not in taken):
            continue
        return i, (slot, level)
    i = int(cursor) % n
    return i, order[i]


def overpack_slot_fork(spec: "ForkliftCellSpec", cfg: Dict, slot_xy: Tuple[float, float]) -> str:
    """격리 저장 칸 좌표에 맞는 포크 진입 방향 (북쪽 가로라인 +y)."""
    x, y = float(slot_xy[0]), float(slot_xy[1])
    for item in overpack_slot_specs(spec, cfg):
        if math.hypot(item["xy"][0] - x, item["xy"][1] - y) <= 0.5:
            return str(item["fork"])
    ov = spec.nav.get("overpack") or {}
    return str(ov.get("storage_fork", "+y"))


def stack_levels(spec: "ForkliftCellSpec") -> int:
    """저장 칸 한 곳에 쌓는 층 수 (nav.storage_stack.levels, 없으면 1)."""
    return max(1, int((spec.nav.get("storage_stack") or {}).get("levels", 1)))


def upper_heights(spec: "ForkliftCellSpec", handling) -> Dict[str, float]:
    """2 층 적재 높이: rest_z (2 층 팔레트 밑면), approach_lift (들어갈 때 리프트), place_lift (내려놓은 뒤 리프트), standoff."""
    st = spec.nav.get("storage_stack") or {}
    rest = float(spec.pallet.height) + float(st.get("drum_height_m", 0.884))
    contact = float(handling.lift_contact_m)
    return dict(rest_z=rest, approach_lift=rest + contact + float(st.get("clearance_m", 0.12)), place_lift=rest,
                standoff=float(st.get("standoff_m", 1.80)))


def choose_position(n_slots: int, levels: int, occupied, cursor: int, fixed=(), fifo=()) -> Tuple[int, int]:
    """저장 순서 (칸 0 바닥 -> 칸 0 2 층 -> 칸 1 바닥 ...) 에서 빈 (칸, 층).

    fixed: 초기 시설 적재로 고정된 (칸, 층) — 절대 덮어쓰거나 비우지 않음.
    fifo: 지게차가 적재한 (칸, 층) 을 오래된 순으로 나열. 빈 자리가 없을 때 가장 오래된 자리를 고릅니다.
    occupied: (칸, 층) 들. 2 층은 그 칸 바닥이 찼거나 바로 앞 차례 (바닥) 일 때만 고릅니다."""
    levels = max(1, int(levels))
    total = max(1, int(n_slots)) * levels
    fixed_set = {(int(s), int(lv)) for s, lv in (fixed or ())}
    taken = {(int(s), int(lv)) for s, lv in (occupied or ())} | fixed_set
    use_canonical = bool(fixed_set or fifo)
    start = 0 if use_canonical else int(cursor)
    for k in range(total):
        p = (start + k) % total
        slot, level = divmod(p, levels)
        if (slot, level) in taken:
            continue
        if level > 0 and (slot, level - 1) not in taken and (use_canonical or k > 0):
            continue
        return slot, level
    # 빈 자리가 모두 찼음 -> 초기 적재(fixed) 제외 가장 오래된 적재 칸(fifo)부터 재사용
    for item in (fifo or ()):
        pos = (int(item[0]), int(item[1]))
        if 0 <= pos[0] < int(n_slots) and 0 <= pos[1] < levels and pos not in fixed_set:
            return pos
    for k in range(total):
        pos = divmod((int(cursor) + k) % total, levels)
        if pos not in fixed_set:
            return pos
    return divmod(int(cursor) % total, levels)


def fork_vector(fork) -> Tuple[float, float]:
    """포크 방향 ("+x", "-y" 또는 도) 의 단위 벡터."""
    named = {"+x": (1.0, 0.0), "-x": (-1.0, 0.0), "+y": (0.0, 1.0), "-y": (0.0, -1.0)}
    if str(fork) in named:
        return named[str(fork)]
    a = math.radians(float(fork))
    return math.cos(a), math.sin(a)


def slot_count(cfg: Dict, grade: str, levels: int = 2) -> int:
    return len(storage_slots(cfg, grade, levels=levels))


def storage_zone_and_location(cfg: Dict, zone: str, xy: Tuple[float, float], fallback_slot: int,
                              tol_m: float = 0.55) -> Tuple[str, str]:
    """저장 구역 바닥 구획(floor_slot_markers_xy) 번호 기준 (실제 구역, 위치 이름) (예: ('A','A-3'), ('Q2','Q2-3'))."""
    zones = cfg.get("storage_zones") or {}
    z_in = str(zone).upper()
    search = [z_in]
    if z_in.startswith("Q"):
        search.extend(z for z in sorted(zones) if str(z).upper().startswith("Q") and str(z).upper() != z_in)
    x, y = float(xy[0]), float(xy[1])
    best: Optional[Tuple[float, str, int]] = None
    for zname in search:
        zcfg = zones.get(zname) or {}
        markers = zcfg.get("floor_slot_markers_xy") or zcfg.get("slots_xy") or []
        for idx, pt in enumerate(markers):
            d = math.hypot(x - float(pt[0]), y - float(pt[1]))
            if d <= float(tol_m) and (best is None or d < best[0]):
                best = (d, zname, idx)
    if best is not None:
        _, zname, idx = best
        return zname, f"{zname}-{idx + 1}"
    return z_in, f"{z_in}-{int(fallback_slot) + 1}"


def storage_location_name(cfg: Dict, zone: str, xy: Tuple[float, float], fallback_slot: int, tol_m: float = 0.55) -> str:
    """저장 구역 바닥 구획(floor_slot_markers_xy) 번호 기준 위치 이름 (예: A-3, B-3, Q1-1, Q2-3)."""
    return storage_zone_and_location(cfg, zone, xy, fallback_slot, tol_m=tol_m)[1]


def drop_config(cfg: Dict, levels: int = 2) -> Dict:
    """지게차 계획기에 넘길 시설 설정: 청정 저장 구역 (A, B) 의 slots_xy 를 storage_slots 로 바꾼 사본 (시설 USD 는 그대로)."""
    zones = dict(cfg["storage_zones"])
    for grade in GRADES:
        if grade in zones:
            zones[grade] = dict(zones[grade], slots_xy=[list(s) for s in storage_slots(cfg, grade, levels=levels)])
    return dict(cfg, storage_zones=zones)


def present(stage, spec: Optional[ForkliftCellSpec] = None) -> bool:
    """이 스테이지에 팔레트 교체 셀(build_intake_line.py --forklift)이 있는지."""
    spec = spec or load_spec()
    return bool(stage.GetPrimAtPath(spec.forklift_path)) and bool(stage.GetPrimAtPath(spec.pallets_path))


def _yaw_quat(yaw_deg: float):
    from pxr import Gf

    half = math.radians(float(yaw_deg)) / 2.0
    return Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half))


class _Mover:
    """prim 하나를 키네마틱으로 옮기는 손잡이 (팔레트는 translate + rotateZ, 드럼은 translate + orient)."""

    def __init__(self, stage, path: str):
        from pxr import Gf, Sdf, Usd, UsdPhysics

        self.stage, self.path = stage, path
        prim = stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"옮길 prim 이 없습니다: {path}")
        self.prim = prim
        self.translate = prim.GetAttribute("xformOp:translate")
        self.rotate_z = prim.GetAttribute("xformOp:rotateZ")
        self.orient = prim.GetAttribute("xformOp:orient")
        self._quatd = bool(self.orient) and self.orient.GetTypeName() == Sdf.ValueTypeNames.Quatd
        self._gf = Gf
        self._usd, self._physics = Usd, UsdPhysics

    def freeze(self, deck: bool = False) -> None:
        """키네마틱으로 두고 충돌을 끕니다 (deck 이면 이름이 deck 인 윗면만 켬)."""
        for sub in self._usd.PrimRange(self.prim):
            if sub.HasAPI(self._physics.RigidBodyAPI):
                self._physics.RigidBodyAPI(sub).CreateKinematicEnabledAttr(True)
            if sub.HasAPI(self._physics.CollisionAPI):
                self._physics.CollisionAPI(sub).CreateCollisionEnabledAttr(bool(deck and (sub.GetName() == "deck" or sub.GetName().startswith("Deck_"))))

    def set(self, xyz, yaw_deg: float, base_rotation=None, base_yaw_deg: float = 0.0) -> None:
        Gf = self._gf
        self.translate.Set(Gf.Vec3d(float(xyz[0]), float(xyz[1]), float(xyz[2])))
        if self.rotate_z:
            self.rotate_z.Set(float(yaw_deg))
        elif self.orient:
            q = _yaw_quat(float(yaw_deg) - base_yaw_deg)
            if base_rotation is not None:
                q = q * base_rotation
            self.orient.Set(q if self._quatd else Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*q.GetImaginary())))

    def get(self) -> Tuple[Tuple[float, float, float], float]:
        t = self.translate.Get()
        return (float(t[0]), float(t[1]), float(t[2])), float(self.rotate_z.Get()) if self.rotate_z else 0.0


def _sys_path() -> None:
    for path in (ISAACSIM_DIR, SCENE_DIR):
        if str(path) not in sys.path:
            sys.path.append(str(path))


def nav_config(spec: ForkliftCellSpec, zones: Dict) -> Dict:
    """Forklift C 주행 설정: forklift_c/goal_nav/config/goal_nav.yaml 에 forklift.nav 를 덮어쓴 것 (문 · 정적 장애물 포함)."""
    _sys_path()
    from forklift_c.goal_nav import nav_config as nc

    cfg = nc.load_config()
    nav = spec.nav
    scene = dict(cfg.get("scene") or {}, open_doors=list(nav.get("open_doors", list(DOOR_GATES))))
    extra = dict(cfg.get("extra_obstacles") or {}, pallet_stacks=list(nav.get("pallet_stacks", ["empty_pallet_stack"])))
    cfg = dict(cfg, scene=scene, extra_obstacles=extra)
    for key in ("planner", "dock", "goal", "speed", "tracking", "forklift_c"):
        if nav.get(key):
            cfg[key] = dict(cfg.get(key) or {}, **nav[key])
    return nc.with_doors(cfg, zones)


def amr_clear_rects(spec: ForkliftCellSpec, zones: Dict) -> List[Tuple[float, float, float, float]]:
    """AMR 지도에는 있지만 이 라인이 끈 것 (forklift.nav.amr_clear 의 conveyors 이름): 지게차 격자에서 비울 사각형.

    pallet_supply 는 nuclear_fleet_nav/map_generator.py 와 같은 식 (벨트 폭, 끝에서 0.72 m 더) 에 지도 칸 하나 (pad_m) 를 더합니다
    (지도 생성기가 칸 경계를 바깥으로 올림)."""
    pad = float(spec.nav.get("amr_clear_pad_m", 0.06))
    out = []
    conv = zones.get("conveyors") or {}
    for name in spec.nav.get("amr_clear") or []:
        c = conv.get(str(name))
        if not c:
            continue
        (x0, y0), (_, y1) = c["waypoints_xy"][0], c["waypoints_xy"][-1]
        half = float(c.get("belt_width_m", 1.50)) / 2.0
        out.append((float(x0) - half - pad, min(float(y0), float(y1)) - 0.72 - pad, float(x0) + half + pad,
                    max(float(y0), float(y1)) + pad))
    return out


def home_pose(spec: ForkliftCellSpec, zones: Dict) -> Tuple[float, float, float]:
    """대기 자리 (기준점 P x, y, 포크 방향 도): forklift.nav.home, 없으면 robots.forklift_b 의 home_xy · fork_heading_deg."""
    if spec.nav.get("home"):
        x, y, deg = (float(v) for v in spec.nav["home"])
        return x, y, deg
    fk = zones["robots"]["forklift_b"]
    return float(fk["home_xy"][0]), float(fk["home_xy"][1]), float(fk.get("fork_heading_deg", 90.0))


class Missions:
    """Isaac Sim 없이: 목적지 (Destination) 와 임무 단계 (pallet_ops.Step) 를 만듭니다."""

    def __init__(self, spec: ForkliftCellSpec, zones: Dict, cfg: Optional[Dict] = None):
        _sys_path()
        from forklift_c.goal_nav import pallet_ops as po
        from forklift_c.goal_nav.destinations import pose_destination
        from forklift_c.goal_nav.forklift_c_model import spec_from_config
        from forklift_nav import nav_task as nt

        self.po, self.spec, self.zones = po, spec, zones
        self.cfg = cfg or nav_config(spec, zones)
        self.model = spec_from_config(self.cfg)
        self.handling = po.handling_from_config(spec.handling)
        self.ref_ahead = self.model.ref_ahead_of_origin_m
        self.fp = nt.footprint_from_config(self.cfg)
        self.size = float(spec.pallet.size)
        self.fp_loaded = po.loaded_footprint(self.fp, self.handling, self.ref_ahead, self.size)
        hx, hy, hdeg = home_pose(spec, zones)
        self.home = pose_destination((hx, hy, hdeg), "home")
        pz = zones["pallet_zones"]
        self.dock_dir = {g: str(pz[f"load_{g.lower()}"].get("refill_approach_dir", "+y")) for g in GRADES}
        self.stack_dir = str(pz["arm1_pallet_stack"].get("refill_approach_dir", "-x"))
        em = pz["empty_pallet_stack"]
        self.dispense_xy = tuple(float(v) for v in em.get("dispense_xy", em["center_xy"]))
        self.stack_xy = tuple(float(v) for v in pz["arm1_pallet_stack"]["center_xy"])

    def pickup(self, name: str, xy, fork: str):
        return self.po.pickup_destination(name, xy, fork, self.cfg, self.zones, self.fp.front_m)

    def drop(self, name: str, xy, fork: str, **extra):
        return self.po.drop_destination(name, xy, fork, self.cfg, self.zones, self.handling, self.ref_ahead, **extra)

    def _door_steps(self, gate_id: str, *, returning: bool, loaded: bool):
        """문 양쪽에서 통과 방향으로 정렬하고, 문 구간은 곧게 통과합니다 (P 기준)."""
        from forklift_c.goal_nav.destinations import Destination

        door = self.spec.nav.get("door") or {}
        distance = float(door.get("align_distance_m", 3.2))
        if distance <= 0.0:
            raise ValueError("nav.door.align_distance_m 은 양수여야 합니다")
        gate = self.zones["gates"][gate_id]
        x, y = map(float, gate["center_xy"])
        # axis는 문 폭 방향입니다. 통과는 그 수직 방향이며 저장 구역은 +쪽입니다.
        nx, ny = (1.0, 0.0) if gate["axis"] == "y" else (0.0, 1.0)
        sign = -1.0 if returning else 1.0
        nx, ny = sign * nx, sign * ny
        heading = math.atan2(ny, nx)
        entry = (x - distance * nx, y - distance * ny, heading)
        exit = (x + distance * nx, y + distance * ny, heading)
        direction = "return" if returning else "out"
        before = Destination(f"{gate_id}_{direction}_align", "park", entry, None, None)
        after = Destination(f"{gate_id}_{direction}_clear", "park", exit, entry, None)
        return [self.po.Step(self.po.GOTO, dest=before, loaded=loaded, label=f"{gate_id} 앞 정렬"),
                self.po.Step(self.po.GOTO, dest=after, loaded=loaded, label=f"{gate_id} 직선 통과")]

    def _with_door(self, steps, gate_id: str):
        """짐을 싣고 저장 칸으로 갈 때와 빈 차로 복귀할 때 각각 문 목표점을 넣습니다."""
        out = []
        for step in steps:
            if step.kind == self.po.GOTO and step.loaded:
                out.extend(self._door_steps(gate_id, returning=False, loaded=True))
            elif step.kind == self.po.GOTO and step.dest == self.home:
                out.extend(self._door_steps(gate_id, returning=True, loaded=False))
            out.append(step)
        return out

    def exchange(self, grade: str, dock_xy, slot: int, slot_xy, level: int = 0):
        """적재 자리 grade 의 팔레트를 저장 칸 slot (slot_xy) 의 level 층 (0 바닥, 1 = 2 층) 으로."""
        po = self.po
        fork = str(self.spec.nav.get("storage_fork", "+y"))
        payload = dict(grade=grade, zone=grade, slot_index=int(slot), level=int(level))
        if level <= 0:
            steps = po.exchange_steps(self.pickup(f"load_{grade.lower()}", dock_xy, self.dock_dir[grade]),
                                      self.drop(f"storage_{grade.lower()}{slot + 1}", slot_xy, fork),
                                      self.home, self.handling, self.size, pick_event="PICK_DOCK_PALLET", drop_event="DROP_AT_STORAGE",
                                      pick_payload=dict(grade=grade), drop_payload=payload,
                                      exit_m=float(self.spec.nav.get("load_dock_exit_m", 0.0)))
            return self._with_door(steps, "clean_auto_door")
        return self._with_door(self._upper_steps(grade, dock_xy, slot, slot_xy, fork, payload), "clean_auto_door")

    def _upper_steps(self, grade: str, dock_xy, slot: int, slot_xy, fork: str, payload: Dict):
        """2 층: 칸 앞 (standoff_m) 에 서서 리프트를 올리고 (STACK_OVER) 곧게 들어가 아래 팔레트 드럼 위에 내려놓고 뺌.

        들어가고 빼는 구간은 CREEP (격자를 보지 않음): 실은 팔레트는 아래 드럼보다 clearance_m 위로 지나갑니다."""
        po, h = self.po, upper_heights(self.spec, self.handling)
        pick = self.pickup(f"load_{grade.lower()}", dock_xy, self.dock_dir[grade])
        ux, uy = fork_vector(fork)
        stand_xy = (float(slot_xy[0]) - ux * h["standoff"], float(slot_xy[1]) - uy * h["standoff"])
        stand = self.drop(f"storage_{grade.lower()}{slot + 1}_upper", stand_xy, fork)
        exit_m = float(self.spec.nav.get("load_dock_exit_m", 0.0))
        steps = [
            po.Step(po.GOTO, dest=pick, label=f"{pick.name} 로"),
            po.Step(po.CREEP, target_xy=pick.target_xy, label="포크 넣기"),
            po.Step(po.EMIT, event="PICK_DOCK_PALLET", payload=dict(grade=grade)),
            po.Step(po.LIFT, height=self.handling.carry_lift_m, label="들기"),
        ]
        if exit_m > 0.0:
            steps.append(po.Step(po.CREEP, distance=-exit_m, loaded=True, label="적재 자리에서 곧게 후진"))
        return steps + [
            po.Step(po.GOTO, dest=stand, loaded=True, label=f"{stand.name} 로"),
            po.Step(po.LIFT, height=h["approach_lift"], label="2 층 높이로 들기"),
            po.Step(po.EMIT, event="STACK_OVER", payload=dict(payload, rest_z=h["rest_z"])),
            po.Step(po.CREEP, target_xy=(float(slot_xy[0]), float(slot_xy[1])), loaded=True, label="2 층 위로 들어가기"),
            po.Step(po.LIFT, height=h["place_lift"], label="2 층에 내려놓기"),
            po.Step(po.EMIT, event="DROP_AT_STORAGE", payload=dict(payload, drop_xy=[float(slot_xy[0]), float(slot_xy[1])])),
            po.Step(po.CREEP, distance=-self.handling.retreat_m(self.size), label="포크 빼기"),
            po.Step(po.LIFT, height=0.0, label="포크 내리기"),
            po.Step(po.GOTO, dest=self.home, label=f"{self.home.name} 로"),
        ]

    def overpack(self, dock_xy, slot: int, slot_xy, zone: str = OVERPACK_ZONE, storage_fork: Optional[str] = None):
        """오버팩 셀 출구 도크 (롤러 위, 높이 pallet_surface_z_m) 의 봉인된 오버팩 팔레트를 격리 저장 칸 slot (slot_xy) 으로.

        도크 앞에 서면 OVERPACK_READY 를 알립니다 (부른 쪽이 오버팩 묶음을 kinematic · 충돌 끔으로, 레인 끝 막음판의 충돌을 끔).
        포크를 팔레트 입구 높이 (nav.overpack.entry_lift_m) 로 올려 곧게 넣고, 들고, 곧게 후진한 뒤 저장 칸으로."""
        po = self.po
        ov = self.spec.nav.get("overpack") or {}
        pick = self.pickup("overpack_exit", dock_xy, str(ov.get("fork", "-x")))
        run_in = ov.get("storage_run_in_m")
        s_fork = str(storage_fork) if storage_fork is not None else overpack_slot_fork(self.spec, self.zones, slot_xy)
        drop = self.drop(f"storage_{zone.lower()}{slot + 1}", slot_xy, s_fork,
                         **({} if run_in is None else dict(run_in_m=float(run_in))))
        payload = dict(grade="Q", zone=zone, slot_index=int(slot))
        steps = [
            po.Step(po.GOTO, dest=pick, label=f"{pick.name} 로"),
            po.Step(po.EMIT, event="OVERPACK_READY", payload=dict(payload)),
            po.Step(po.LIFT, height=float(ov.get("entry_lift_m", 0.19)), label="포크를 팔레트 입구 높이로"),
            po.Step(po.CREEP, target_xy=pick.target_xy, label="포크 넣기"),
            po.Step(po.EMIT, event="PICK_OVERPACK", payload=dict(payload)),
            po.Step(po.LIFT, height=float(ov.get("carry_lift_m", 0.35)), label="들기"),
            po.Step(po.CREEP, distance=-float(ov.get("dock_exit_m", 1.5)), loaded=True, label="출구 도크에서 곧게 후진"),
            po.Step(po.GOTO, dest=drop, loaded=True, label=f"{drop.name} 로"),
            po.Step(po.LIFT, height=0.0, label="내리기"),
            po.Step(po.EMIT, event="DROP_OVERPACK", payload=dict(payload, drop_xy=list(drop.target_xy))),
            po.Step(po.CREEP, distance=-self.handling.retreat_m(self.size), label="포크 빼기"),
            po.Step(po.GOTO, dest=self.home, label=f"{self.home.name} 로"),
        ]
        return self._with_door(steps, "quarantine_auto_door")

    def restock(self):
        """빈 팔레트 패드에 묶음을 내놓고 (첫 단계 알림) 그 묶음을 보충 스택으로."""
        po = self.po
        run_in = self.spec.nav.get("arm1_stack_run_in_m")
        extra = {} if run_in is None else dict(run_in_m=float(run_in))
        steps = po.exchange_steps(self.pickup("empty_pad", self.dispense_xy, str(self.spec.nav.get("empty_pad_fork", "+y"))),
                                  self.drop("arm1_stack", self.stack_xy, self.stack_dir, **extra), self.home, self.handling,
                                  self.size, pick_event="PICK_EMPTY_STACK", drop_event="DROP_AT_ARM1_STACK",
                                  pick_payload=dict(grade="S", dispense_xy=list(self.dispense_xy)))
        return [po.Step(po.EMIT, event="DISPENSE_EMPTY_STACK", payload=dict(xy=list(self.dispense_xy)))] + steps

    def body_distance(self, origin, carried: bool, xy) -> float:
        """차체 (+ 실은 팔레트) 사각형에서 점 xy 까지의 거리 (안이면 0). origin = USD 원점 (x, y, 방향 rad)."""
        ox, oy, th = origin
        c, s = math.cos(th), math.sin(th)
        front = max(self.model.body_front_x_m, self.handling.hold_x_m + 0.5 * self.size if carried else -1e9)
        rear, half = self.model.body_rear_x_m, max(self.model.body_half_width_m, 0.5 * self.size if carried else 0.0)
        px, py = float(xy[0]), float(xy[1])
        lx, ly = (px - ox) * c + (py - oy) * s, -(px - ox) * s + (py - oy) * c
        return math.hypot(max(rear - lx, 0.0, lx - front), max(-half - ly, 0.0, ly - half))

    def interlock(self, origin, carried: bool, arm1_xy, docks: Dict[str, Tuple[float, float]], arm_reach_m: float,
                  dock_m: float) -> Dict[str, bool]:
        """ARM #1 인터록 (ISO 10218-2): 차체 (+ 실은 팔레트) 사각형에서 ARM #1 베이스 · 적재 자리 가운데까지의 거리."""
        def dist(px, py):
            return self.body_distance(origin, carried, (px, py))

        out = {f"handoff_interlock_load_{g.lower()}": dist(*xy) <= dock_m for g, xy in docks.items()}
        out["handoff_interlock_arm1_swing"] = dist(*arm1_xy) <= arm_reach_m
        out["handoff_interlock_arm1"] = any(out.values())
        return out


def stage_boxes(stage, spec: ForkliftCellSpec, zones: Dict, cfg: Dict) -> List[Tuple[float, float, float, float]]:
    """이 USD 의 충돌체 상자 (x0, y0, x1, y1): 지게차 · 팔레트 · 바닥 · nav.stage_skip · 열어 두는 문은 뺌 (Isaac Sim 에서만)."""
    _sys_path()
    from forklift_nav.stage_map import collider_boxes

    sc = cfg.get("scene") or {}
    skip = [spec.forklift_path, spec.pallets_path, "/World/defaultGroundPlane"] + list(spec.nav.get("stage_skip") or [])
    end_stop = (spec.nav.get("overpack") or {}).get("end_stop")
    if end_stop:                                                # 지게차가 오버팩을 집는 동안 충돌을 끄는 레인 끝 막음판
        skip.append(str(end_stop))
    for gate_id in spec.nav.get("open_doors", list(DOOR_GATES)):
        g = zones["gates"].get(gate_id) or {}
        if g.get("prim_path"):
            skip.append(str(g["prim_path"]))
    return [tuple(b) for _, b in collider_boxes(stage, sc.get("stage_z_range_m", [0.06, 2.6]), skip)]


class _ForkliftC:
    """재생 중의 Forklift C: 관절 구동 (isaac_plant) + 주행 계산 (forklift_drive: 여기서 ForkliftDriver, ROS 2 면 RemoteDriver)."""

    def __init__(self, stage, spec: ForkliftCellSpec, zones: Dict, dt: float, log, link=None, cmd_timeout_s: float = 0.5):
        _sys_path()
        from forklift_c.goal_nav.isaac_plant import ForkliftCPlant

        from .forklift_drive import ForkliftDriver, RemoteDriver

        self.missions = Missions(spec, zones)                   # 인터록 · 포크 기하 (계산 노드와 같은 설정)
        self.plant = ForkliftCPlant(spec.forklift_path, self.missions.cfg)
        boxes = stage_boxes(stage, spec, zones, self.missions.cfg)
        self.remote = link is not None
        if self.remote:
            self.driver = RemoteDriver(link, boxes, dt=dt, cmd_timeout_s=cmd_timeout_s, forklift_path=spec.forklift_path, log=log)
        else:
            self.driver = ForkliftDriver(spec, zones, boxes, dt=dt, log=log)
        self.n_boxes, self.added = self.driver.n_boxes, self.driver.added

    def close(self) -> None:
        self.driver.close()


class ForkliftCell:
    """재생 중의 팔레트 교체. Palletizer 가 프레임마다 update 를 부르고, ARM #1 보충은 next_refill / take_pallet / refilled 로 합니다."""

    def __init__(self, stage, *, notify: Callable[[str], None], pose: Callable, spec: Optional[ForkliftCellSpec] = None):
        if str(ISAACSIM_DIR) not in sys.path:
            sys.path.append(str(ISAACSIM_DIR))
        self.stage, self.notify, self.pose = stage, notify, pose
        self.spec = spec or load_spec()
        self.cfg = load_facility()
        zones = self.cfg["pallet_zones"]
        root = stage.GetPrimAtPath(self.spec.pallets_path)
        top = root.GetAttribute("intake:deckTopZ") if root else None
        self.dock_xy = {g: tuple(float(v) for v in zones[f"load_{g.lower()}"]["center_xy"]) for g in GRADES}
        self.dock_floor = {g: float(zones[f"load_{g.lower()}"].get("floor_z_m", 0.0)) for g in GRADES}
        self.deck_top_z = float(top.Get()) if top and top.Get() is not None else self.dock_floor["A"] + self.spec.pallet.height
        self.stack_zone = zones["arm1_pallet_stack"]
        self.stack_xy = tuple(float(v) for v in self.stack_zone["center_xy"])
        self.arm1_xy = tuple(float(v) for v in self.cfg["cells"]["kuka_1_sorter"]["base_xyz"][:2])
        supply_cfg = self.cfg.get("conveyors", {}).get("pallet_supply", {})
        self.supply_waypoints = [tuple(float(v) for v in p) for p in supply_cfg.get("waypoints_xy", ())]
        self.supply_z = float(supply_cfg.get("surface_z_m", 0.55)) + 0.012
        self.supply_speed = 0.45
        self._supply_feed: Optional[Dict] = None
        self._supply_seq = 0
        self.docks: Dict[str, Optional[Dict]] = {}
        self._initial: Dict[str, Tuple] = {}                    # 닫을 때 되돌릴 팔레트 자세와 윗면 충돌
        for g in GRADES:
            path = f"{self.spec.pallets_path}/Load{g}"
            self.docks[g] = dict(pallet=path, xy=self.dock_xy[g], z=self.dock_floor[g], yaw=0.0, items=[], grade=g)
            self._remember(path, deck=True)
        self.stack: List[str] = []                              # 아래부터
        level = 0
        while stage.GetPrimAtPath(f"{self.spec.pallets_path}/Stack_{level:02d}"):
            path = f"{self.spec.pallets_path}/Stack_{level:02d}"
            self.stack.append(path)
            self._remember(path, deck=False)
            level += 1
        self.storage: Dict[Tuple[str, int, int], Dict] = {}     # (구역, 칸, 층 0 바닥 / 1 = 2 층) -> 묶음
        self.cleared_storage: List[Dict] = []                   # 만재 교체(FIFO)로 반출·폐기 처리된 묶음 장부 (DB 폐기 완료 반영용)
        self._place_seq = 0                                     # 오래된 적재 순(FIFO) 추적을 위한 단조 증가 번호
        self.reserved: set = set()                              # 정해졌지만 아직 내려놓지 않은 (구역, 칸, 층)
        self.serial_of: Optional[Callable[[str], Optional[str]]] = None   # 드럼 경로 -> 일련번호 (line_runtime 이 넣음)
        self._storage_sent: Optional[Tuple[str, float]] = None  # 마지막으로 보낸 저장 칸 장부 (내용, 시각)
        self.slot_cursor = {g: 0 for g in GRADES}               # 저장 순서 (칸 · 층) 의 다음 차례 (choose_position)
        self.carried: Optional[Dict] = None                     # 포크 위의 묶음
        self.requests: List[Dict] = []                          # 지게차가 준비되기 전의 교체 요청
        self.pending: Dict[str, Dict] = {}                      # 등급 -> 진행 중인 교체 (작업 번호, 드럼 번호, 저장 칸)
        self.waiting_refill: List[str] = []                     # 팔레트가 떠나 빈 팔레트를 기다리는 적재 자리
        self.need_restock = False
        self._restock_asked = False                             # ROS 2: 보충을 manager 에게 청했고 임무를 기다림
        self.dispensed: List[Dict] = []                         # 빈 팔레트 패드에 나와 지게차를 기다리는 묶음
        self.others: Dict[str, Tuple[float, float]] = {}        # 같은 곳을 다니는 다른 로봇 (순찰 Nova Carter) 의 xy
        self._grid_dirty = True
        self._obstacles: Tuple[int, List] = (0, [])             # (판 번호, 지금 놓인 팔레트 사각형)
        self._mission_seq = 0
        self._link = None                                       # ROS 2 제어 (forklift): 주행 계산은 forklift_node.py
        self._storage_link = None                               # Forklift B + ROS 2 제어: 주행은 Isaac Sim 안, 저장 칸 장부만 보냄
        self._storage_run = ""
        self.vehicle_name = "Forklift B" if self.spec.vehicle == "forklift_b" else "Forklift C"
        self._cmd_timeout = 0.5
        self._drive_status: Dict = {}
        self._restock_seq = 0
        self._made: List[str] = []                              # 재생 중에 만든 팔레트 (닫을 때 지움)
        # ARM #1 지게차 출입구의 뮤팅 라이트 커튼 (facility/safety_fence.py): 뮤팅 없이 가려지면 ARM #1 보호정지
        from facility.safety_fence import build_muting_curtains

        fence_cfg = (self.cfg.get("cells", {}).get("kuka_1_sorter", {}) or {}).get("safety_fence")
        self.curtains = build_muting_curtains(fence_cfg)
        self.curtain_trips = 0
        # 출입 연동 (entry_gate.py): 출입구 앞에서 요청 -> ARM #1 이 하던 일을 마치고 대기 자세 -> 진입 허가. 팔레타이저가
        # 프레임마다 arm_ready (작업 없음 · 팔이 서 있음) 를 넣고 gate.arm_hold 를 읽어 새 작업을 미룹니다.
        from .entry_gate import EntryGate, GateSpec

        self.gate = EntryGate(fence_cfg, GateSpec.from_cfg(self.spec.entry_gate))
        self.arm_ready = True
        # 시험: INTAKE_CURTAIN_TEST=<커튼 이름>:<초>[:<선회 시작 뒤 초>] (예 LoadA:4:0.8) 면 ARM #1 이 드럼을 들고 선회할 때 한 번, 사람 크기 상자가
        # 그 커튼 선 가운데를 그 시간 동안 가립니다 (뮤팅 없이 -> 보호정지 -> ARM #1 제어 정지). 기본은 꺼짐
        self.arm_phase = ""
        self._intrusion: Optional[Dict] = None
        self._intrusion_read = False
        self._curtains_clear_since: Optional[float] = None       # 두 커튼이 모두 빈 때부터
        self._hidden: List[str] = []                            # 대역이 반출해 숨긴 팔레트 (닫을 때 되살림)
        self.rig = None
        self.failed: Optional[str] = None
        self._init_tries = 0
        self.door_ops: Dict[str, Dict] = {}
        self.status: Dict = {}
        self._last_t: Optional[float] = None
        self._control_dt = float(self.spec.nav.get("control_dt_s", 1.0 / 30.0))   # 조향 제어기 · 속도 PID 주기
        self._control_acc = 0.0
        self._phase = "idle"
        self._clear_since: Optional[float] = None
        self.estop = False
        self._estop_sent = False
        self._fault_told = ""
        self.records: List[Dict] = []
        self.errors: List[str] = []
        self.exchanges = {g: 0 for g in GRADES}
        self.refills = {g: 0 for g in GRADES}
        self.restocks = 0
        self.storage_cleared = 0
        self.stand_in_refills = 0
        # 재포장 셀 출구 도크의 봉인된 오버팩 (repack_runtime 이 request_overpack 으로 맡김): 도크에 선 차례대로
        self.overpacks: List[Dict] = []                         # 지게차를 기다리는 오버팩 (job)
        self._overpack_asks: List[Dict] = []                    # 아직 임무로 청하지 않은 것
        self._full_waits: List[str] = []                        # forklift_b: 저장 구역이 다 차서 칸을 기다리는 교체 (등급)
        self.overpacks_stored = 0
        self._end_stop_off = False                              # 레인 끝 막음판의 충돌을 끈 상태

    # ------------------------------------------------------------------ 준비
    def _remember(self, path: str, deck: bool) -> None:
        mover = _Mover(self.stage, path)
        self._initial[path] = (*mover.get(), deck)

    def set_remote(self, link, cmd_timeout_s: float = 0.5) -> None:
        """ROS 2 제어 (INTAKE_CONTROL 에 forklift): 주행 계산을 ROS 2 노드 forklift_node.py 에 맡깁니다 (준비 전에 부름)."""
        if self.rig is not None:
            raise RuntimeError("지게차가 이미 준비된 뒤에는 주행 계산 자리를 바꾸지 못합니다")
        if self.spec.vehicle == "forklift_b":
            import uuid

            self._storage_link, self._storage_run = link, uuid.uuid4().hex[:12]
            self.notify("[intake] Forklift B: 주행 · 임무는 Isaac Sim 안에서 정하고, ROS 2 로는 저장 칸 장부 (forklift/storage) 만 보냅니다")
            return
        self._link, self._cmd_timeout = link, float(cmd_timeout_s)

    def _initialize(self) -> None:
        if self.spec.vehicle == "forklift_b":
            from .forklift_b_cell import _ForkliftB

            self.rig = _ForkliftB(self.stage, self.spec, self.cfg, self, self.notify)
            self._control_dt = 0.0                              # forklift_b 제어는 프레임마다 (sim_runner 와 같음)
        else:
            self.rig = _ForkliftC(self.stage, self.spec, self.cfg, self._control_dt, self.notify, link=self._link,
                                  cmd_timeout_s=self._cmd_timeout)
        door = self.spec.nav.get("door") or {}
        for gate_id in self.spec.nav.get("open_doors", list(DOOR_GATES)):
            g = self.cfg["gates"].get(gate_id)
            if not g or str(g.get("axis")) != "y":
                continue
            north = self.stage.GetPrimAtPath(f"{g['prim_path']}/LeafNorth")
            south = self.stage.GetPrimAtPath(f"{g['prim_path']}/LeafSouth")
            if not north or not south:
                continue
            self.door_ops[gate_id] = dict(center=(float(g["center_xy"][0]), float(g["center_xy"][1]), float(g["height_m"]) / 2.0),
                                          half_w=float(g["width_m"]) / 2.0, north=north.GetAttribute("xformOp:translate"),
                                          south=south.GetAttribute("xformOp:translate"), fraction=0.0,
                                          speed=float(door.get("slide_speed_mps", g.get("slide_speed_mps", 0.6))))
        self._grid_dirty = True
        r = self.rig
        where = "ROS 2 노드 forklift_node.py" if r.remote else "Isaac Sim 안"
        self.notify(f"[intake] 팔레트 교체 준비: {self.vehicle_name} ({self.spec.forklift_path}), 주행 계산 {where}, 보충 스택 {len(self.stack)} 장, "
                    f"문 {sorted(self.door_ops) or '없음'}, 격자 장면 충돌체 {r.n_boxes} 개 "
                    f"({', '.join(f'{k} {v}' for k, v in r.added.items())})")

    def _apply_doors(self, fractions: Dict[str, float]) -> None:
        """문짝 자리를 USD 에 씁니다. 열린 정도가 그대로면 쓰지 않습니다: 문짝은 충돌체라 쓸 때마다 PhysX · Fabric 이 바뀐 것으로
        받는데, 전에는 지게차가 멀리 서 있어도 프레임마다 같은 값을 다시 썼습니다 (2026-12-16)."""
        from pxr import Gf

        for gate_id, info in self.door_ops.items():
            f = max(0.0, min(1.0, float(fractions.get(gate_id, 0.0))))
            if info.get("applied") is not None and abs(info["applied"] - f) < 1e-6:
                continue
            info["applied"] = f
            gx, gy, gz = info["center"]
            hw = info["half_w"]
            shift = f * (hw - 0.08)                             # facility_builder.apply_door_open_fractions 와 같음
            info["north"].Set(Gf.Vec3d(gx, gy + hw / 2.0 + shift, gz))
            info["south"].Set(Gf.Vec3d(gx, gy - hw / 2.0 - shift, gz))

    def _doors_step(self, dt: float) -> bool:
        """지게차가 가까이 오면 문을 열고, 멀어지면 닫음. 다 열리지 않은 문 바로 앞이면 True (지게차를 세움)."""
        door = self.spec.nav.get("door") or {}
        open_r, hold_r = float(door.get("open_radius_m", 7.0)), float(door.get("hold_radius_m", 3.2))
        go = float(door.get("open_fraction_go", 0.95))
        ox, oy, _ = self.rig.plant.origin
        hold = False
        for info in self.door_ops.values():
            gx, gy, _ = info["center"]
            d = math.hypot(ox - gx, oy - gy)
            target = 1.0 if d <= open_r else 0.0
            step = info["speed"] * dt / max(0.2, info["half_w"])
            info["fraction"] = min(target, info["fraction"] + step) if target > info["fraction"] else max(target, info["fraction"] - step)
            if d <= hold_r and info["fraction"] < go:
                hold = True
        self._apply_doors({gate_id: info["fraction"] for gate_id, info in self.door_ops.items()})
        return hold

    # ------------------------------------------------------------------ 격자 (지금 놓인 팔레트)
    def _obstacle_rects(self) -> List[Tuple[float, float, float, float]]:
        margin = float(self.spec.nav.get("pallet_margin_m", 0.05))
        h_std = 0.5 * self.spec.pallet.size + margin
        h_ovp = 0.5 * float((self.spec.nav.get("overpack") or {}).get("pallet_size_m", 1.14)) + margin
        out = []
        for bundle in list(self.docks.values()) + list(self.storage.values()) + list(self.dispensed or []):
            if bundle is not None and bundle is not self.carried:
                x, y = bundle["xy"]
                h = h_ovp if bundle.get("rigid") else h_std
                out.append((x - h, y - h, x + h, y + h))
        if self.stack:
            out.append((self.stack_xy[0] - h_std, self.stack_xy[1] - h_std, self.stack_xy[0] + h_std, self.stack_xy[1] + h_std))
        return out

    def _refresh_obstacles(self) -> None:
        """팔레트가 옮겨졌으면 판 번호를 올려 주행 계산에 넘김 (격자는 계산 쪽이 계획 중이 아닐 때 다시 그림)."""
        if self._grid_dirty:
            self._obstacles = (self._obstacles[0] + 1, self._obstacle_rects())
            self._grid_dirty = False
        self.rig.driver.set_obstacles(*self._obstacles)
        self.rig.driver.set_others(self.others)

    def set_other_robots(self, robots: Dict[str, Optional[Tuple[float, float]]]) -> None:
        """다른 로봇의 지금 자리 (반입 라인이 프레임마다): 주행 계산이 격자에 넣고, 경로 앞을 막으면 지게차를 세웁니다."""
        self.others = {k: (float(v[0]), float(v[1])) for k, v in robots.items() if v is not None}

    def forklift_busy(self) -> bool:
        """지게차가 임무 중인가 (지금 · 기다리는 임무가 있음). 순찰 로봇이 에어락으로 비켜 서는 데 씀."""
        if self.rig is None or self.failed is not None:
            return False
        return bool(self.rig.driver.mission_names())

    def forklift_xy(self) -> Optional[Tuple[float, float]]:
        """지게차 USD 원점 xy (재생 중, 준비 뒤). 순찰 로봇이 길을 비키는 데 씀."""
        if self.rig is None:
            return None
        ox, oy, _ = self.rig.plant.origin
        return ox, oy

    # ------------------------------------------------------------------ 요청
    def request_exchange(self, grade: str, drum_paths: List[str], indices: List[int], job: Optional[str] = None) -> Dict:
        """적재 자리 grade 의 꽉 찬 팔레트를 저장 칸으로 보냅니다. 보낼 저장 칸을 돌려줍니다 (ROS 2 제어면 slot 은 None:
        nuclear_manager 가 정해 임무로 알림)."""
        dock = self.docks[grade]
        if dock is not None:
            dock["drums"] = list(drum_paths)
        if self._link is not None:
            self.pending[grade] = dict(job=job, indices=list(indices), slot=None, requested_at=self._last_t)
            self.requests.append(dict(grade=grade, indices=list(indices), job=job))
            self.notify(f"[intake] 팔레트 교체: Load {grade} (드럼 {sorted(indices)}) -> nuclear_manager 에게 Forklift C 임무를 청함")
            return dict(zone=grade, slot=None, by="nuclear_manager")
        levels = stack_levels(self.spec)
        if self.spec.vehicle == "forklift_b":
            order = fill_order_b(self.spec, len(self._slots(grade)), levels)
            if self._zone_full(grade):
                self.pending[grade] = dict(job=job, indices=list(indices), slot=None, level=None, requested_at=self._last_t)
                if grade not in self._full_waits:
                    self._full_waits.append(grade)
                self.notify(f"[intake] 팔레트 교체: 저장 구역 {grade} 의 {len(order)} 자리가 모두 찼습니다 -> Load {grade} 팔레트 "
                            f"(드럼 {sorted(indices)}) 는 적재 자리에서 기다립니다")
                return dict(zone=grade, slot=None, level=None, by="full")
            idx, (slot, level) = choose_in_order(order, self.occupied_levels(grade), self.slot_cursor[grade])
            self.slot_cursor[grade] = idx + 1
        else:
            fixed = preoccupied_levels(self.cfg, grade, levels=levels)
            slot, level = choose_position(slot_count(self.cfg, grade, levels=levels), levels, self.occupied_levels(grade),
                                          self.slot_cursor[grade], fixed=fixed, fifo=self.fifo_levels(grade))
            self.slot_cursor[grade] = slot * levels + level + 1
        self._assign_slot(grade, slot, level)
        self.pending[grade] = dict(job=job, indices=list(indices), slot=slot, level=level, requested_at=self._last_t)
        self.requests.append(dict(grade=grade, slot=slot, level=level))
        self.notify(f"[intake] 팔레트 교체: Load {grade} (드럼 {sorted(indices)}) -> {self.vehicle_name}, 저장 구역 {grade} 칸 {slot}"
                    f"{' 2 층' if level else ''}")
        return dict(zone=grade, slot=slot, level=level)

    def _zone_full(self, grade: str) -> bool:
        """forklift_b: 저장 구역의 모든 (칸, 층) 이 놓였거나 정해짐."""
        order = fill_order_b(self.spec, len(self._slots(grade)), stack_levels(self.spec))
        taken = {(int(s), int(lv)) for s, lv in self.occupied_levels(grade)}
        return all((int(s), int(lv)) in taken for s, lv in order)

    def _retry_full_waits(self) -> None:
        """forklift_b: 다 차서 기다리던 교체 자리가 비었으면 이제 칸을 정해 임무로 보낸다."""
        for grade in list(self._full_waits):
            if self._zone_full(grade):
                continue
            self._full_waits.remove(grade)
            order = fill_order_b(self.spec, len(self._slots(grade)), stack_levels(self.spec))
            idx, (slot, level) = choose_in_order(order, self.occupied_levels(grade), self.slot_cursor[grade])
            self.slot_cursor[grade] = idx + 1
            self._assign_slot(grade, slot, level)
            job = self.pending.setdefault(grade, {})
            job.update(slot=slot, level=level)
            self.requests.append(dict(grade=grade, slot=slot, level=level))
            self.notify(f"[intake] 팔레트 교체: 저장 구역 {grade} 칸 {slot}{' 2 층' if level else ''} 이 비어 Load {grade} 팔레트를 보냅니다")

    def occupied_levels(self, zone: str) -> List[Tuple[int, int]]:
        """구역의 찬 (칸, 층): 초기 시설 적재(forklift_c) + 지게차가 놓은 것 + 정해져 지게차가 가져가는 중인 것."""
        occ = {(s, lv) for z, s, lv in list(self.storage) + list(self.reserved) if z == zone}
        if zone in GRADES and self.spec.vehicle != "forklift_b":
            occ |= set(preoccupied_levels(self.cfg, zone, levels=stack_levels(self.spec)))
        return sorted(occ)

    def fifo_levels(self, zone: str) -> List[Tuple[int, int]]:
        """초기 적재 제외, 지게차가 직접 적재한 (칸, 층) 을 오래된 순으로 돌려줍니다."""
        items = [((s, lv), int(b.get("placed_seq", 0))) for (z, s, lv), b in self.storage.items() if z == zone]
        items.sort(key=lambda kv: kv[1])
        return [pos for pos, _ in items]

    def _front_blocker_slots(self, zone: str, slot: int) -> List[int]:
        """뒷줄 칸(slot) 에 다시 진입할 때 같은 열 통로 쪽에 서서 진입을 막는 앞줄 칸 인덱스 목록."""
        if zone in GRADES:
            slots = storage_slots(self.cfg, zone, levels=stack_levels(self.spec))
            entry_y = float(self.cfg["storage_zones"][zone]["entry_xy"][1])
        else:
            slots = overpack_slots(self.spec, self.cfg)
            entry_y = float(self.cfg["storage_zones"][OVERPACK_ZONE]["entry_xy"][1])
        if not 0 <= slot < len(slots):
            return []
        tx, ty = slots[slot]
        t_dist = abs(ty - entry_y)
        return [i for i, (ox, oy) in enumerate(slots)
                if i != slot and abs(ox - tx) < 0.5 and abs(oy - entry_y) < t_dist - 0.5]

    def _assign_slot(self, grade: str, slot: int, level: int = 0) -> None:
        """교체 팔레트를 내려놓을 칸 · 층이 정해짐: 그 자리의 이전 팔레트를 지게차가 가기 전에 치웁니다 (부딪히지 않게).
        바닥을 다시 쓰면 그 위 2 층도 치우고, 뒷줄 칸을 다시 쓸 때 같은 열 앞줄의 지게차 적재 팔레트도 함께 치웁니다."""
        self.reserved.add((grade, slot, level))
        clear_targets = [(slot, lv) for lv in sorted({lv for z, s, lv in self.storage if z == grade and s == slot and lv >= level}, reverse=True)]
        for blocker in self._front_blocker_slots(grade, slot):
            for lv in sorted({lv for z, s, lv in self.storage if z == grade and s == blocker}, reverse=True):
                clear_targets.append((blocker, lv))
        for tgt_slot, lv in clear_targets:
            old = self.storage.get((grade, tgt_slot, lv))
            if old is None or not self.spec.storage_clear:
                continue
            del self.storage[(grade, tgt_slot, lv)]
            self._record_cleared(grade, tgt_slot, lv, old)
            self._stow_bundle(old)
            self.storage_cleared += 1
            self._grid_dirty = True
            self.notify(f"[intake] 저장 구역 {grade} 칸 {tgt_slot}{' 2 층' if lv else ''} 의 이전 팔레트를 치웠습니다 (폐기 완료 처리)")

    def _q_label(self, slot: int, zone: str = OVERPACK_ZONE) -> str:
        """격리 칸 번호 -> 'Q2 칸 1' 같은 이름."""
        slots = overpack_slots(self.spec, self.cfg)
        label = quarantine_label(self.cfg, slots[slot]) if 0 <= slot < len(slots) else None
        return label or f"{zone} 칸 {slot}"

    def _slots(self, grade: str) -> List[Tuple[float, float]]:
        """이 차종의 저장 칸 자리 (forklift_b: 구획 4 칸 뒷줄부터, forklift_c: storage_slots)."""
        if self.spec.vehicle == "forklift_b" and grade in GRADES:
            return storage_slots_b(self.cfg, grade)
        return storage_slots(self.cfg, grade, levels=stack_levels(self.spec))

    def _dispatch(self) -> None:
        driver = self.rig.driver
        if self.rig.remote:                                     # ROS 2: 임무는 nuclear_manager 가 정함 (청하기만)
            while self.requests:
                req = self.requests.pop(0)
                grade = req["grade"]                            # 사실만 알림: 적재 자리 · 저장 칸 목록 · 지금 찬 칸
                lv = stack_levels(self.spec)
                occ_lv = self.occupied_levels(grade)
                fixed_lv = preoccupied_levels(self.cfg, grade, levels=lv)
                fifo_lv = self.fifo_levels(grade)
                driver.request("exchange", self._last_t or 0.0, grade=grade, indices=req["indices"], job=req["job"],
                               dock_xy=list(self.dock_xy[grade]), slots=[list(xy) for xy in storage_slots(self.cfg, grade, levels=lv)],
                               occupied=sorted({s for s, l in occ_lv if l == 0}),
                               levels=lv, occupied_levels=[list(p) for p in occ_lv],
                               fixed=[list(p) for p in fixed_lv], fifo=[list(p) for p in fifo_lv])
            while self._overpack_asks:
                job = self._overpack_asks.pop(0)
                slots = overpack_slots(self.spec, self.cfg)
                fifo_slots = [s for s, _ in self.fifo_levels(OVERPACK_ZONE)]
                job["request"] = driver.request("overpack", self._last_t or 0.0, unit=job["index"], drum=job.get("drum_index"),
                                                dock_xy=list(job["dock_xy"]), zone=OVERPACK_ZONE, slots=[list(xy) for xy in slots],
                                                occupied=sorted(s for s, _ in self.occupied_levels(OVERPACK_ZONE)),
                                                fifo=fifo_slots)
                self.notify(f"[intake] 오버팩 #{job['index']} (드럼 #{job.get('drum_index')}) 출구 도크 -> nuclear_manager 에게 "
                            f"Forklift C 임무를 청함 (격리 저장 {OVERPACK_ZONE})")
            if self.need_restock:
                self.need_restock, self._restock_asked = False, True
                driver.request("restock", self._last_t or 0.0, count=self.spec.restock_count)
                self.notify(f"[intake] 보충 스택이 비었습니다 -> nuclear_manager 에게 Forklift C 보충 임무를 청함 "
                            f"(빈 팔레트 {self.spec.restock_count} 장)")
            return
        if self._full_waits:
            self._retry_full_waits()
        while self.requests:
            req = self.requests.pop(0)
            grade, slot, level = req["grade"], int(req["slot"]), int(req.get("level", 0))
            slot_xy = self._slots(grade)[slot]
            self._mission_seq += 1
            driver.add(dict(kind="exchange", grade=grade, slot=slot, level=level, slot_xy=list(slot_xy),
                            dock_xy=list(self.dock_xy[grade]), id=f"EXCHANGE_{grade}-{self._mission_seq}"))
        while self._overpack_asks:
            job = self._overpack_asks[0]
            slots = overpack_slots(self.spec, self.cfg)
            if self.spec.vehicle == "forklift_b":
                taken = {s for s, _ in self.occupied_levels(OVERPACK_ZONE)}
                slot = next((i for i in range(len(slots)) if i not in taken), None)
                if slot is None:
                    if not job.get("full_noted"):
                        job["full_noted"] = True
                        self.notify(f"[intake] 격리 저장 {len(slots)} 칸이 모두 찼습니다 -> 오버팩 #{job['index']} "
                                    f"(드럼 #{job.get('drum_index')}) 은 출구 도크에서 기다립니다")
                    break
            else:
                occ = sorted(s for s, _ in self.occupied_levels(OVERPACK_ZONE))
                fifo = self.fifo_levels(OVERPACK_ZONE)
                slot, _ = choose_position(len(slots), 1, [(s, 0) for s in occ],
                                          self.slot_cursor.get(OVERPACK_ZONE, 0), fifo=fifo)
                self.slot_cursor[OVERPACK_ZONE] = slot + 1
            self._overpack_asks.pop(0)
            self._assign_slot(OVERPACK_ZONE, slot)
            job["slot"] = slot
            self._mission_seq += 1
            driver.add(dict(kind="overpack", slot=slot, slot_xy=list(slots[slot]), dock_xy=list(job["dock_xy"]),
                            zone=OVERPACK_ZONE, id=f"OVERPACK-{self._mission_seq}"))
            self.notify(f"[intake] 오버팩 #{job['index']} (드럼 #{job.get('drum_index')}) 출구 도크 -> {self.vehicle_name}, "
                        f"격리 저장 {self._q_label(slot) if self.spec.vehicle == 'forklift_b' else f'{OVERPACK_ZONE} 칸 {slot}'}")
        if self.need_restock and not driver.busy and self.carried is None:
            self.need_restock = False
            self._mission_seq += 1
            driver.add(dict(kind="restock", id=f"RESTOCK-{self._mission_seq}"))
            self.notify(f"[intake] 보충 스택이 비었습니다 -> {self.vehicle_name} 가 빈 팔레트 {self.spec.restock_count} 장을 가져옵니다")

    def _on_mission(self, mission: Dict, time: float) -> None:
        """nuclear_manager 가 정한 임무 (ROS 2): 교체면 그 저장 칸으로 장부를 맞춤, 보충이면 기다림을 끝냄."""
        kind = mission.get("kind")
        if kind == "exchange":
            grade, slot, level = str(mission["grade"]).upper(), int(mission["slot"]), int(mission.get("level", 0))
            n = slot_count(self.cfg, grade, levels=stack_levels(self.spec))
            if not 0 <= slot < n:
                self.errors.append(f"manager 가 고른 저장 칸 {grade} {slot} 이 시설에 없음 (칸 {n} 개)")
            if not 0 <= level < stack_levels(self.spec):
                self.errors.append(f"manager 가 고른 층 {level} 이 설정 (storage_stack.levels {stack_levels(self.spec)}) 밖")
            self._assign_slot(grade, slot, level)
            if grade in self.pending:
                self.pending[grade].update(slot=slot, level=level)
            self.notify(f"[intake] t={time:6.1f}s nuclear_manager: Load {grade} 팔레트 -> 저장 구역 {grade} 칸 {slot}"
                        f"{' 2 층' if level else ''} ({mission.get('id')})")
        elif kind == "restock":
            self._restock_asked = False
            self.notify(f"[intake] t={time:6.1f}s nuclear_manager: Forklift C 보충 ({mission.get('id')})")
        elif kind == "overpack":
            slot = int(mission["slot"])
            self._assign_slot(OVERPACK_ZONE, slot)
            job = next((j for j in self.overpacks if j.get("slot") is None), None)
            if job is not None:
                job["slot"] = slot
            self.notify(f"[intake] t={time:6.1f}s nuclear_manager: 오버팩 -> 격리 저장 {OVERPACK_ZONE} 칸 {slot} "
                        f"({mission.get('id')})")

    # ------------------------------------------------------------------ 프레임
    def update(self, time: float, steps: int) -> None:
        self._step_supply_feed(time)
        if self.failed is not None:
            self._stand_in(time)
            return
        if self.rig is None:
            if steps < 5:
                return
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.failed = f"Forklift C 를 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: Forklift C 를 쓰지 못합니다 ({exc!r}). 팔레트 교체는 대역이 합니다")
                return
        dt = 0.0 if self._last_t is None else max(0.0, min(self.spec.step_dt_max, time - self._last_t))
        self._last_t = time
        self._dispatch()
        if dt <= 0.0:
            return
        rig = self.rig
        S = SECTIONS                                            # 단계별 시간 (성능 줄의 arm1>forklift>…): 가끔 30 ~ 100 ms 튀는 곳 찾기
        with S.timed("arm1>forklift>state"):
            st = rig.plant.state()
        with S.timed("arm1>forklift>doors"):
            hold = self._doors_step(dt) or self.estop
        hold = self._step_gate(time) or hold                    # 출입 허가 전에는 출입구 앞에서 멈춤
        events: List[Dict] = []
        self._control_acc += dt
        if self._control_acc + 1e-6 >= self._control_dt:          # 제어는 control_dt 마다 (관절 목표는 그 사이 그대로)
            step_dt, self._control_acc = self._control_acc, 0.0
            with S.timed("arm1>forklift>drive"):
                self._refresh_obstacles()
                extra = dict(obstacles=self._obstacles, others=self.others) if rig.remote else {}
                out = rig.driver.step(st, rig.plant.origin, rig.plant.lift_q, self.carried is not None, time, step_dt, hold, **extra)
            with S.timed("arm1>forklift>apply"):
                rig.plant.apply(out.v, out.steer, out.lift, step_dt)
            self._phase, self._drive_status, events = out.phase, dict(out.status), out.events
            for note in out.notes:
                self.notify(f"[intake] {note}")
            for mission in out.missions:
                try:
                    self._on_mission(mission, time)
                except Exception as exc:
                    self.errors.append(f"manager 임무 {mission.get('id')}: {exc!r}")
        if self.carried is not None:
            with S.timed("arm1>forklift>carry"):
                self._follow_forks()
        for event in events:
            try:
                self._on_event(event, time)
            except Exception as exc:
                self.errors.append(f"지게차 이벤트 {event.get('event')}: {exc!r}")
        self.status = dict(rig.missions.interlock(rig.plant.origin, self.carried is not None, self.arm1_xy, self.dock_xy,
                                                  float((self.spec.nav.get("interlock") or {}).get("arm1_reach_m", 2.55)),
                                                  float((self.spec.nav.get("interlock") or {}).get("dock_m", 1.0))),
                           phase=self._phase, lift_m=round(rig.plant.lift_q, 3), entry=self.gate.state, **self._drive_status)
        if self.status.get("handoff_interlock_arm1"):
            self._clear_since = None
        elif self._clear_since is None:
            self._clear_since = time
        self._step_curtains(time)
        if rig.remote or self._storage_link is not None:
            self._publish_storage(time)

    # ------------------------------------------------------------------ 저장 칸 장부 (순찰 점검 목록)
    def _bundle_manifest_entry(self, zone: str, slot: int, level: int, b: Dict) -> Dict:
        x, y = b["xy"]
        yaw = math.radians(float(b.get("yaw", 0.0)))
        c, s = math.cos(yaw), math.sin(yaw)
        drums = []
        if b.get("rigid"):
            drum_path = b.get("drum")
            serial = self.serial_of(drum_path) if (drum_path and self.serial_of is not None) else None
            if serial:
                drums.append(dict(serial=str(serial), dx=0.0, dy=0.0))
        else:
            for item in b.get("items") or []:
                if "dx" not in item or "path" not in item:
                    continue
                rx, ry = item["dx"] * c - item["dy"] * s, item["dx"] * s + item["dy"] * c
                serial = self.serial_of(item["path"]) if self.serial_of is not None else None
                drums.append(dict(serial=str(serial or ""), dx=round(rx, 3), dy=round(ry, 3)))
        real_zone, loc = storage_zone_and_location(self.cfg, str(zone), (float(x), float(y)), int(slot))
        return dict(zone=real_zone, slot=int(slot), location=loc, level=int(level),
                    xy=[round(float(x), 3), round(float(y), 3)],
                    z=round(float(b.get("z", 0.0)), 3), kind="overpack" if b.get("rigid") else "pallet", drums=drums)

    def _record_cleared(self, zone: str, slot: int, level: int, b: Dict) -> None:
        """만재로 치운(반출) 팔레트·오버팩의 드럼 일련번호를 기록해 DB 가 '폐기 완료' 로 갱신할 수 있게 합니다."""
        entry = self._bundle_manifest_entry(zone, slot, level, b)
        serials = tuple(sorted(d["serial"] for d in entry["drums"] if d.get("serial")))
        if not serials:
            return
        if any(tuple(sorted(d["serial"] for d in prev["drums"] if d.get("serial"))) == serials for prev in self.cleared_storage):
            return
        self.cleared_storage.append(dict(zone=entry["zone"], location=entry["location"], kind=entry["kind"],
                                         status="폐기 완료", drums=entry["drums"]))
        if len(self.cleared_storage) > 200:
            self.cleared_storage = self.cleared_storage[-200:]

    def storage_manifest(self) -> Dict:
        """지게차가 저장 구역에 놓은 것: 구역 · 칸 (storage_slots / overpack_slots 의 번호) · 층 · xy · 드럼.

        드럼은 일련번호와 팔레트 가운데 기준 세계 축 자리 (dx, dy). nuclear_manager 가 순찰 로봇의 점검 목록으로 바꿉니다."""
        pallets = [self._bundle_manifest_entry(zone, slot, level, b) for (zone, slot, level), b in sorted(self.storage.items())]
        out = dict(pallets=pallets)
        if self.cleared_storage:
            out["cleared"] = list(self.cleared_storage)
        return out

    def _publish_storage(self, time: float) -> None:
        """장부가 바뀌었거나 STORAGE_RESEND_S 가 지났으면 forklift/storage 로 (latched)."""
        from .forklift_drive import STORAGE_RESEND_S

        manifest = self.storage_manifest()
        text = json.dumps(manifest, sort_keys=True)
        last = self._storage_sent
        if last is not None and last[0] == text and time - last[1] < STORAGE_RESEND_S:
            return
        try:
            if self._storage_link is not None:
                from .forklift_drive import plain

                self._storage_link.publish("forklift/storage", plain(dict(manifest, run=self._storage_run, t=round(float(time), 3))))
            else:
                self.rig.driver.publish_storage(time, manifest)
        except Exception as exc:
            self.errors.append(f"저장 칸 장부를 보내지 못함: {exc!r}")
        self._storage_sent = (text, time)

    def _stand_in(self, time: float) -> None:
        """지게차를 못 쓸 때: 교체 요청을 바로 처리 (팔레트 위 드럼을 지우고 적재 자리를 비움)."""
        self.requests.clear()
        self._full_waits.clear()
        if self.carried is not None:                            # 들고 있던 묶음은 반출한 것으로
            bundle, self.carried = self.carried, None
            self._stow_bundle(bundle)
            if bundle.get("job") is not None:
                bundle["job"]["picked_at"] = bundle["job"].get("picked_at") or time
        for job in self.overpacks:                              # 도크에서 기다리던 오버팩은 재포장 셀이 예전처럼 (대역)
            job["failed"] = self.failed or "지게차를 쓰지 못함"
            if job.get("bundle") is not None:
                job["bundle"]["job"] = None
        self.overpacks, self._overpack_asks = [], []
        self.reserved.clear()
        self._end_stop(True)
        for grade, job in list(self.pending.items()):
            dock = self.docks.get(grade)
            if dock is None or grade in self.waiting_refill:
                continue
            self._stow(dock.get("drums") or [])
            dock["drums"] = []
            self._hide(dock["pallet"])                          # 꽉 찬 팔레트도 반출한 것으로 (닫을 때 되살림)
            self.docks[grade] = None
            self._grid_dirty = True
            self.waiting_refill.append(grade)
            self.notify(f"[intake] t={time:6.1f}s 팔레트 교체 (대역): Load {grade} 의 드럼 {job['indices']} 반출")

    def _follow_forks(self) -> None:
        """실은 묶음을 포크에 붙여 옮김: 집어 든 순간의 지게차 기준 자세 + 리프트 높이."""
        ox, oy, th = self.rig.plant.origin
        bundle = self.carried
        c, s = math.cos(th), math.sin(th)
        rx, ry = bundle["rel"]
        x, y = ox + rx * c - ry * s, oy + rx * s + ry * c
        h = self.rig.missions.handling
        lift = self.rig.plant.lift_q
        if bundle.get("rigid") and bundle.get("exact"):         # forklift_b: 포크 윗면 그대로 따라감
            z = max(0.0, bundle["floor"] + lift - bundle["contact"])
            self._move(bundle, (x, y, z), math.degrees(th) + bundle["rel_yaw"])
            return
        if bundle.get("rigid"):                                 # 오버팩: 롤러 위에서 든 높이 -> 들고 다닐 높이 -> 바닥
            carry = float((self.spec.nav.get("overpack") or {}).get("carry_lift_m", 0.35))
            if not bundle.get("lifted"):
                z = bundle["floor"] + max(0.0, lift - bundle["contact"])
                if lift >= carry - h.lift_tol_m:
                    bundle["lifted"], bundle["z_carry"] = True, z
            else:                                               # 리프트 0 에서 바닥에 닿게 (리프트 높이에 비례)
                z = bundle["z_carry"] * max(0.0, min(1.0, lift / max(carry, 1e-3)))
            self._move(bundle, (x, y, z), math.degrees(th) + bundle["rel_yaw"])
            return
        z = bundle["floor"] + max(0.0, lift - h.lift_contact_m)
        if "rest" in bundle:                                    # 2 층: 아래 드럼 위 (rest) 에 얹히면 리프트를 더 내려도 그대로
            z = max(z, float(bundle["rest"]))
        self._move(bundle, (x, y, z), math.degrees(th) + bundle["rel_yaw"])

    def _attach(self, bundle: Dict) -> None:
        """묶음을 지금 지게차 기준 자세로 포크에 붙임."""
        ox, oy, th = self.rig.plant.origin
        c, s = math.cos(th), math.sin(th)
        dx, dy = bundle["xy"][0] - ox, bundle["xy"][1] - oy
        bundle["rel"] = (dx * c + dy * s, -dx * s + dy * c)
        bundle["rel_yaw"] = bundle["yaw"] - math.degrees(th)
        bundle["floor"] = bundle.get("z", 0.0)
        self.carried = bundle
        self._grid_dirty = True

    def _place(self, bundle: Dict, target_xy) -> Tuple[float, float]:
        """내려놓은 묶음을 바닥에: 목표 칸에서 snap_m 안이면 칸 가운데로, 방향은 90 도 단위로 맞춤."""
        x, y = bundle["xy"]
        if bundle.get("rigid") and bundle.get("exact"):
            self._move(bundle, (x, y, bundle["floor"]), bundle["yaw"])
            self._grid_dirty = True
            return x, y
        snap = float(self.spec.nav.get("snap_m", 0.25))
        if target_xy is not None and math.hypot(x - target_xy[0], y - target_xy[1]) <= snap:
            x, y = float(target_xy[0]), float(target_xy[1])
        yaw = 90.0 * round(bundle["yaw"] / 90.0)
        self._move(bundle, (x, y, bundle["floor"]), yaw)
        self._grid_dirty = True
        return x, y

    def _move(self, bundle: Dict, xyz, yaw_deg: float) -> None:
        bundle["xy"], bundle["z"], bundle["yaw"] = (float(xyz[0]), float(xyz[1])), float(xyz[2]), float(yaw_deg)
        if bundle.get("rigid"):
            self._move_rigid(bundle)
            return
        if "mover" not in bundle:
            bundle["mover"] = _Mover(self.stage, bundle["pallet"])
        bundle["mover"].set(xyz, yaw_deg)
        c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
        for item in bundle["items"]:
            rx, ry = item["dx"] * c - item["dy"] * s, item["dx"] * s + item["dy"] * c
            item["mover"].set((xyz[0] + rx, xyz[1] + ry, xyz[2] + item["dz"]), yaw_deg, item.get("rotation"), item.get("yaw0", 0.0))

    def _take_load(self, bundle: Dict) -> None:
        """포크가 들기 직전: 팔레트 위 드럼의 실제 자세를 팔레트 기준으로 적어 두고 키네마틱으로 바꿉니다."""
        from pxr import Gf

        bundle["mover"] = _Mover(self.stage, bundle["pallet"])
        bundle["mover"].freeze(deck=False)
        cx, cy = bundle["xy"]
        c, s = math.cos(math.radians(bundle["yaw"])), math.sin(math.radians(bundle["yaw"]))
        items = []
        for path in bundle.get("drums") or []:
            pose = self.pose(path)
            if pose is None:
                self.errors.append(f"지게차가 들 드럼의 자세를 읽지 못함: {path}")
                continue
            (x, y, z), (qx, qy, qz, qw) = pose
            mover = _Mover(self.stage, path)
            mover.freeze()
            rotation = Gf.Quatd(float(qw), float(qx), float(qy), float(qz))
            mover.set((x, y, z), bundle["yaw"], rotation, bundle["yaw"])
            items.append(dict(mover=mover, path=path, rotation=rotation, yaw0=bundle["yaw"],
                              dx=(x - cx) * c + (y - cy) * s, dy=-(x - cx) * s + (y - cy) * c, dz=float(z) - bundle["z"]))
        bundle["items"] = items

    def _on_event(self, event: Dict, time: float) -> None:
        name, grade = event["event"], str(event.get("grade", "A")).upper()
        if name in ("OVERPACK_READY", "PICK_OVERPACK", "DROP_OVERPACK"):
            self._on_overpack_event(name, event, time)
            return
        if name == "PICK_DOCK_PALLET":
            bundle = self.docks.get(grade)
            if bundle is None:
                self.errors.append(f"Load {grade} 에 들 팔레트가 없음")
                return
            self._take_load(bundle)
            self._attach(bundle)
            self.docks[grade] = None
            self.waiting_refill.append(grade)
            job = self.pending.get(grade, {})
            self.records.append(dict(event="picked", grade=grade, t=round(time, 3), indices=job.get("indices")))
            self.notify(f"[intake] t={time:6.1f}s Forklift C: Load {grade} 팔레트를 드럼 {len(bundle['items'])} 개째 들었습니다 "
                        f"-> 저장 구역 {grade}")
        elif name == "DROP_AT_STORAGE":
            bundle, self.carried = self.carried, None
            if bundle is None:
                return
            zone, slot = str(event.get("zone", grade)), int(event.get("slot_index", 0))
            level = int(event.get("level", 0))
            self.reserved.discard((zone, slot, level))
            old = self.storage.pop((zone, slot, level), None)
            if old is not None and self.spec.storage_clear:
                self._record_cleared(zone, slot, level, old)
                self._stow_bundle(old)
                self.storage_cleared += 1
                self.notify(f"[intake] t={time:6.1f}s 저장 구역 {zone} 칸 {slot} 의 이전 팔레트를 치웠습니다 (폐기 완료 처리)")
            below = self.storage.get((zone, slot, level - 1)) if level > 0 else None
            pre_below = (slot, level - 1) in preoccupied_levels(self.cfg, zone, levels=stack_levels(self.spec)) if level > 0 else False
            if level > 0:
                if below is None and not pre_below:             # 아래 팔레트가 없음 (대역이 치움 등): 바닥에 내려놓은 것으로
                    self.errors.append(f"저장 구역 {zone} 칸 {slot} 2 층: 아래 팔레트가 없어 바닥에 놓음")
                    level, bundle["floor"] = 0, 0.0
                elif below is not None:
                    bundle["floor"] = float(below.get("z", 0.0)) + float(bundle.get("rest", bundle["floor"]))
                else:
                    # 초기 시설 모형 팔레트(0.01 + 0.15 m) 위 2 층: 드럼 최상단 높이에 맞춤
                    drum_h = float((self.spec.nav.get("storage_stack") or {}).get("drum_height_m", 0.884))
                    bundle["floor"] = 0.01 + 0.15 + drum_h
            bundle.pop("rest", None)
            target = below["xy"] if below is not None else event.get("drop_xy")
            x, y = self._place(bundle, target)
            self._place_seq += 1
            bundle["placed_seq"] = self._place_seq
            self.storage[(zone, slot, level)] = bundle
            self.exchanges[bundle["grade"]] += 1
            job = self.pending.get(bundle["grade"], {})
            self.records.append(dict(event="stored", grade=bundle["grade"], zone=zone, slot=slot, level=level, t=round(time, 3),
                                     indices=job.get("indices"), xy=[round(x, 3), round(y, 3)], z=round(bundle["z"], 3)))
            self.notify(f"[intake] t={time:6.1f}s Forklift C: 꽉 찬 팔레트를 저장 구역 {zone} 칸 {slot}{' 2 층' if level else ''} "
                        f"에 내려놓았습니다")
        elif name == "STACK_OVER":                                # 2 층에 들어가기 전: 실은 팔레트가 아래 드럼 위 rest_z 아래로는 내려가지 않음
            if self.carried is not None:
                self.carried["rest"] = float(event.get("rest_z", 0.0))
        elif name == "DISPENSE_EMPTY_STACK":
            self.dispensed = [self._make_restock(tuple(float(v) for v in event["xy"]))]
            self._grid_dirty = True
            self.notify(f"[intake] t={time:6.1f}s 빈 팔레트 {self.spec.restock_count} 장이 빈 팔레트 패드에 나왔습니다")
        elif name == "PICK_EMPTY_STACK":
            if not self.dispensed:
                self.errors.append("빈 팔레트 패드에 들 묶음이 없음")
                return
            bundle = self.dispensed.pop(0)
            self._attach(bundle)
            self.notify(f"[intake] t={time:6.1f}s Forklift C: 빈 팔레트 {1 + len(bundle['items'])} 장을 들었습니다 -> 보충 스택")
        elif name == "DROP_AT_ARM1_STACK":
            bundle, self.carried = self.carried, None
            if bundle is None:
                return
            bundle["floor"] = float(self.stack_zone.get("floor_z_m", 0.0))
            self._place(bundle, self.stack_xy)
            self.stack = [bundle["pallet"], *[item["path"] for item in bundle["items"]]]
            self.restocks += 1
            self.notify(f"[intake] t={time:6.1f}s Forklift C: 보충 스택에 빈 팔레트 {len(self.stack)} 장을 내려놓았습니다")
        elif name == "MISSION_DONE":
            self.notify(f"[intake] t={time:6.1f}s Forklift C: {event.get('mission')} 끝")
        elif name == "MISSION_FAILED":
            self._end_stop(True)
            self.failed = f"{event.get('mission')} 실패 ({event.get('step')}): {event.get('reason')}"
            self.errors.append(self.failed)
            self.notify(f"[intake] t={time:6.1f}s 경고: Forklift C {self.failed} -> 팔레트 교체는 대역이 합니다")
            self.rig.driver.abort(time, "다른 임무 실패")

    def _make_restock(self, xy) -> Dict:
        from .forklift_cell_usd import build_pallet

        self._restock_seq += 1
        paths = []
        for k in range(self.spec.restock_count):
            path = f"{self.spec.pallets_path}/Restock_{self._restock_seq:03d}_{k}"
            build_pallet(self.stage, path, xy, k * self.spec.pallet.height, self.spec, "S", deck=False)
            self._made.append(path)
            paths.append(path)
        bundle = dict(pallet=paths[0], xy=(float(xy[0]), float(xy[1])), z=0.0, yaw=0.0, floor=0.0, grade="S",
                      mover=_Mover(self.stage, paths[0]))
        bundle["items"] = [dict(mover=_Mover(self.stage, p), path=p, dx=0.0, dy=0.0, dz=k * self.spec.pallet.height)
                           for k, p in enumerate(paths[1:], start=1)]
        return bundle

    # ------------------------------------------------------------------ 오버팩 (재포장 셀 출구 도크 -> 격리 저장)
    def takes_overpacks(self) -> bool:
        """출구 도크의 봉인된 오버팩을 지게차가 가져가는지 (설정 nav.overpack 이 있고 지게차가 실패하지 않음)."""
        return self.failed is None and bool(self.spec.nav.get("overpack"))

    def request_overpack(self, job: Dict) -> None:
        """출구 도크에 선 오버팩을 지게차에 맡깁니다 (repack_runtime). job: index, drum_index, path (오버팩 묶음 prim),
        pallet, drum (드럼 prim 또는 None), dock_xy. 지게차가 들면 job["picked_at"], 내려놓으면 job["stored"] = [구역, 칸],
        지게차를 못 쓰게 되면 job["failed"] (부른 쪽이 예전처럼 대역으로 치움)."""
        job.setdefault("slot", None)
        self.overpacks.append(job)
        self._overpack_asks.append(job)

    def _on_overpack_event(self, name: str, event: Dict, time: float) -> None:
        zone, slot = str(event.get("zone", OVERPACK_ZONE)), int(event.get("slot_index", 0))
        if name == "OVERPACK_READY":                            # 도크 앞에 섬: 묶음을 굳히고 레인 끝 막음판의 충돌을 끔
            job = next((j for j in self.overpacks if j.get("bundle") is None), None)
            if job is None:
                self.errors.append("출구 도크에 들 오버팩이 없음")
                return
            job["bundle"] = self._rigid_bundle(job)
            self._end_stop(False)
            self.notify(f"[intake] t={time:6.1f}s Forklift C: 출구 도크 앞 -> 오버팩 #{job['index']} 을 포크에 맞춰 고정 "
                        f"(강체 {len(job['bundle']['items'])} 개 kinematic)")
        elif name == "PICK_OVERPACK":
            job = next((j for j in self.overpacks if j.get("bundle") is not None), None)
            if job is None:
                self.errors.append("출구 도크에서 들 오버팩 묶음이 없음")
                return
            bundle = job["bundle"]
            self._attach(bundle)
            bundle["contact"] = float(event.get("contact_lift", self.rig.plant.lift_q))
            bundle["exact"] = "contact_lift" in event
            self.overpacks.remove(job)
            job["picked_at"] = round(time, 3)
            self.records.append(dict(event="overpack_picked", unit=job["index"], drum=job.get("drum_index"), t=round(time, 3)))
            self.notify(f"[intake] t={time:6.1f}s {self.vehicle_name}: 오버팩 #{job['index']} (드럼 #{job.get('drum_index')}) 을 들었습니다 "
                        f"-> 격리 저장 {self._q_label(slot, zone) if self.spec.vehicle == 'forklift_b' else f'{zone} 칸 {slot}'}")
        elif name == "DROP_OVERPACK":
            bundle, self.carried = self.carried, None
            if bundle is None:
                return
            self.reserved.discard((zone, slot, 0))
            old = self.storage.pop((zone, slot, 0), None)
            if old is not None and self.spec.storage_clear:
                self._record_cleared(zone, slot, 0, old)
                self._stow_bundle(old)
                self.storage_cleared += 1
                self.notify(f"[intake] t={time:6.1f}s 격리 저장 {zone} 칸 {slot} 의 이전 오버팩을 치웠습니다 (폐기 완료 처리)")
            bundle["floor"] = 0.0
            x, y = self._place(bundle, event.get("drop_xy"))
            self._place_seq += 1
            bundle["placed_seq"] = self._place_seq
            self.storage[(zone, slot, 0)] = bundle
            self.overpacks_stored += 1
            self._end_stop(True)
            job = bundle.get("job")
            if job is not None:
                job["stored"] = [zone, slot]
            self.records.append(dict(event="overpack_stored", unit=job and job["index"], zone=zone, slot=slot, t=round(time, 3),
                                     xy=[round(x, 3), round(y, 3)]))
            self.notify(f"[intake] t={time:6.1f}s Forklift C: 오버팩을 격리 저장 {zone} 칸 {slot} 에 내려놓았습니다")

    def _rigid_bundle(self, job: Dict) -> Dict:
        """오버팩 묶음 (팔레트 · 몸체 · 덮개 · 볼트 · 드럼) 의 강체를 지금 PhysX 자세 그대로 kinematic · 충돌 끔으로 굳히고,
        팔레트 기준 상대 자세를 적어 둡니다 (포크를 따라 옮길 때 write_pose 로 세계 자세를 씀)."""
        from pxr import Gf, Usd, UsdPhysics

        roots = [job["path"]] + ([job["drum"]] if job.get("drum") else [])
        bodies = []
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for root_path in roots:
                root = self.stage.GetPrimAtPath(root_path)
                if not root:
                    continue
                for prim in Usd.PrimRange(root):
                    if prim.HasAPI(UsdPhysics.CollisionAPI):
                        UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                    if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
                        bodies.append(prim)
        base = self.pose(job["pallet"])
        if base is None:
            raise RuntimeError(f"오버팩 팔레트 자세를 읽지 못함: {job['pallet']}")
        (bx, by, bz), (qx, qy, qz, qw) = base
        yaw0 = math.degrees(math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))
        items = []
        for prim in bodies:
            pose = self.pose(prim.GetPath().pathString)
            if pose is None:
                continue
            (x, y, z), (px, py, pz, pw) = pose
            q0 = Gf.Quatd(float(pw), float(px), float(py), float(pz))
            park.write_pose(self.stage, prim, (x, y, z), (pw, px, py, pz))   # kinematic 의 목표 = 지금 자세
            items.append(dict(prim=prim, path=prim.GetPath().pathString, dx=x - bx, dy=y - by, dz=z - bz, q0=q0))
        return dict(rigid=True, job=job, pallet=job["pallet"], path=job["path"], drum=job.get("drum"), grade="Q",
                    xy=(float(bx), float(by)), z=float(bz), yaw=float(yaw0), yaw0=float(yaw0), items=items)

    def _move_rigid(self, bundle: Dict) -> None:
        from pxr import Gf, Usd, UsdGeom

        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        d = math.radians(bundle["yaw"] - bundle["yaw0"])
        c, s = math.cos(d), math.sin(d)
        turn = Gf.Quatd(math.cos(d / 2.0), 0.0, 0.0, math.sin(d / 2.0))
        x0, y0 = bundle["xy"]
        for item in bundle["items"]:
            q = turn * item["q0"]
            xyz = (x0 + item["dx"] * c - item["dy"] * s, y0 + item["dx"] * s + item["dy"] * c, bundle["z"] + item["dz"])
            park.write_pose(self.stage, item["prim"], xyz, (q.GetReal(), *q.GetImaginary()), cache=cache)

    def _stow_bundle(self, bundle: Dict) -> None:
        """반출 대역: 묶음을 바닥 아래로 (오버팩 묶음이면 묶음 prim 과 드럼 전체)."""
        if bundle.get("rigid"):
            park.stow(self.stage, bundle["path"])
            if bundle.get("drum"):
                park.stow(self.stage, bundle["drum"])
            return
        self._stow([item["path"] for item in bundle.get("items", [])], pallet=bundle["pallet"])

    def _end_stop(self, enabled: bool) -> None:
        """오버팩 레인 끝 막음판 (z 0.25 ~ 0.40, 포크 높이) 의 충돌: 지게차가 포크를 넣고 빼는 동안 끔."""
        path = (self.spec.nav.get("overpack") or {}).get("end_stop")
        if not path or self._end_stop_off == (not enabled):
            return
        from pxr import Usd, UsdPhysics

        prim = self.stage.GetPrimAtPath(str(path))
        if not prim:
            return
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for sub in Usd.PrimRange(prim):
                if sub.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(sub).CreateCollisionEnabledAttr(bool(enabled))
        self._end_stop_off = not enabled

    # ------------------------------------------------------------------ ARM #1 보충
    @property
    def curtain_stop(self) -> bool:
        """ARM #1 정지: 지게차 출입구 라이트 커튼 A · B 중 하나라도 무언가를 감지함 (뮤팅 중 · 보호정지)."""
        return any(c.state != "clear" for c in self.curtains)

    @property
    def protective_stop(self) -> bool:
        """뮤팅 라이트 커튼이 보호정지 중인가 (리셋 전까지 ARM #1 정지)."""
        return any(c.state == "tripped" for c in self.curtains)

    def _footprint(self):
        """지게차 차체 (+ 실은 팔레트) 바닥 사각형과 (원점 x, y, 방향, 앞 길이). 지게차가 없으면 (None, None)."""
        if self.rig is None:
            return None, None
        from facility.safety_fence import rect_footprint

        ox, oy, heading = self.rig.plant.origin                 # USD 원점 (몸체 x 0), 포크 쪽 +X
        model, half = self.rig.missions.model, self.rig.missions.model.body_half_width_m
        front = model.body_front_x_m
        if self.carried is not None:                            # 실은 팔레트 앞 가장자리까지
            front = max(front, self.rig.missions.handling.hold_x_m + 0.5 * self.spec.pallet.size)
            half = max(half, 0.5 * self.spec.pallet.size)
        return rect_footprint((ox, oy), heading, front, -model.body_rear_x_m, half), (ox, oy, heading, front)

    def _step_gate(self, time: float) -> bool:
        """출입 연동 한 프레임: 상태가 바뀌면 알리고, 지게차를 세워야 하면 True."""
        shape, _ = self._footprint()
        change = self.gate.update(time, shape, self.arm_ready)
        if change is not None:
            state = change["state"]
            if state == "requested":
                self.notify(f"[intake] t={time:6.1f}s 출입 연동: Forklift C 가 ARM #1 출입구 앞 -> 출입 요청 "
                            f"(ARM #1 은 하던 일을 마치고 대기 자세로, 새 작업 미룸)")
            elif state == "granted":
                self.notify(f"[intake] t={time:6.1f}s 출입 연동: ARM #1 대기 자세 -> 진입 허가 (기다림 {change['wait_s']:.1f} s)")
            elif change.get("reason") == "cleared":
                self.notify(f"[intake] t={time:6.1f}s 출입 연동: Forklift C 가 출입구 앞을 벗어남 -> ARM #1 작업 재개")
            else:
                self.notify(f"[intake] t={time:6.1f}s 출입 연동: Forklift C 가 허가 전에 떠남 -> 요청 취소")
        return self.gate.hold_forklift

    @property
    def entry_hold(self) -> bool:
        """ARM #1 이 새 작업을 미룰지 (출입 요청 · 허가 중). 지게차를 못 쓰면 (대역) 연동하지 않음."""
        return self.failed is None and self.gate.arm_hold

    def _intrusion_cfg(self) -> Optional[Dict]:
        raw = os.environ.get("INTAKE_CURTAIN_TEST", "").strip()
        if not raw:
            return None
        name, _, rest = raw.partition(":")
        sec, _, delay = rest.partition(":")
        curtain = next((c for c in self.curtains if c.name == name), None)
        if curtain is None:
            self.errors.append(f"INTAKE_CURTAIN_TEST: 커튼 {name!r} 이 없음 ({[c.name for c in self.curtains]})")
            return None
        (ax, ay), (bx, by) = curtain.beam(0.0)
        half = 0.5 * min(curtain.spec.sensor_offsets_m) * 0.8      # 뮤팅 센서에는 닿지 않게 (커튼만 가림)
        cx, cy = 0.5 * (ax + bx), 0.5 * (ay + by)
        return dict(curtain=name, sec=float(sec or 4.0), delay=float(delay or 0.0), xy=(cx, cy), half=half, start=None,
                    swing_at=None, done=False)

    def _intruder(self, time: float) -> List:
        """시험 침입 상자 (켜져 있으면 바닥 사각형 하나). 드럼을 든 선회가 처음 시작할 때 sec 초 동안."""
        if not self._intrusion_read:
            self._intrusion_read, self._intrusion = True, self._intrusion_cfg()
        job = self._intrusion
        if job is None or job["done"]:
            return []
        if job["start"] is None:
            if job["swing_at"] is None:
                if not self.arm_phase.startswith("SWING_TRANSFER"):
                    return []
                job["swing_at"] = time
            if time - job["swing_at"] < job["delay"]:              # 선회 시작에서 delay 초 뒤 (선회 한가운데 등)
                return []
            job["start"] = time
            self.notify(f"[intake] t={time:6.1f}s 시험: 드럼 이송 중 라이트 커튼 {job['curtain']} 에 침입 상자 ({job['sec']:g} s)")
            self._show_intruder(job, True)
        if time - job["start"] > job["sec"]:
            job["done"] = True
            self._show_intruder(job, False)
            self.notify(f"[intake] t={time:6.1f}s 시험: 침입 상자가 커튼 {job['curtain']} 에서 빠짐")
            return []
        (cx, cy), h = job["xy"], job["half"]
        return [[(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h)]]

    def _show_intruder(self, job: Dict, on: bool) -> None:
        try:
            from pxr import Gf, Usd, UsdGeom

            path = "/World/CurtainTestIntruder"
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                if not self.stage.GetPrimAtPath(path):
                    cube = UsdGeom.Cube.Define(self.stage, path)
                    cube.GetSizeAttr().Set(1.0)
                    cube.CreateDisplayColorAttr([Gf.Vec3f(0.9, 0.1, 0.1)])
                    xf = UsdGeom.Xformable(cube)
                    xf.AddTranslateOp().Set(Gf.Vec3d(job["xy"][0], job["xy"][1], 0.85))
                    xf.AddScaleOp().Set(Gf.Vec3f(2 * job["half"], 2 * job["half"], 1.7))
                    self._made.append(path)
                img = UsdGeom.Imageable(self.stage.GetPrimAtPath(path))
                img.MakeVisible() if on else img.MakeInvisible()
        except Exception as exc:
            self.errors.append(f"시험 침입 상자 표시: {exc!r}")

    def _step_curtains(self, time: float) -> None:
        """지게차 차체 바닥 사각형으로 출입구 커튼 · 뮤팅 센서를 판정하고, 상태가 바뀌면 알리고 표시등을 바꿉니다."""
        if not self.curtains or self.rig is None:
            return
        shape, (ox, oy, heading, front) = self._footprint()
        self._trace(time, ox, oy, heading, front)
        shapes = [shape, *self._intruder(time)]

        for curtain in self.curtains:
            before = curtain.state
            after = curtain.update(time, shapes)
            if after == before:
                continue
            if after == "muted":
                self.notify(f"[intake] t={time:6.1f}s 라이트 커튼 {curtain.name}: 뮤팅 시작 (지게차 통과, 표시등 켬)")
            elif after == "tripped":
                self.curtain_trips += 1
                self.errors.append(f"라이트 커튼 {curtain.name} 보호정지: {curtain.trip_reason}")
                self.notify(f"[intake] t={time:6.1f}s 경고: 라이트 커튼 {curtain.name} 보호정지 ({curtain.trip_reason}) -> ARM #1 정지")
            elif before == "tripped":
                self.notify(f"[intake] t={time:6.1f}s 라이트 커튼 {curtain.name}: 리셋 -> ARM #1 재개")
            else:
                self.notify(f"[intake] t={time:6.1f}s 라이트 커튼 {curtain.name}: 뮤팅 끝 (표시등 끔)")
            self._set_lamp(curtain.name, after == "muted")
        if self.curtain_stop:
            self._curtains_clear_since = None
        elif self._curtains_clear_since is None:
            self._curtains_clear_since = time

    def _trace(self, time: float, x: float, y: float, heading: float, front: float) -> None:
        """INTAKE_FORKLIFT_TRACK=<csv 경로> 면 지게차 자세를 0.1 s 마다 적습니다 (실제 경로로 여유거리를 다시 보려고)."""
        path = os.environ.get("INTAKE_FORKLIFT_TRACK")
        if not path or time - getattr(self, "_traced_at", -1e9) < 0.1:
            return
        self._traced_at = time
        new = not getattr(self, "_trace_open", False)
        with open(path, "w" if new else "a", encoding="utf-8") as fh:
            if new:
                fh.write("t,x,y,heading_rad,front_m,mission\n")
            fh.write(f"{time:.2f},{x:.4f},{y:.4f},{heading:.5f},{front:.3f},{self._phase}\n")
        self._trace_open = True

    def _set_lamp(self, name: str, on: bool) -> None:
        from pxr import Usd, UsdGeom

        prim = self.stage.GetPrimAtPath(f"/World/Facility/SafetyFence/ARM1/MutingLamp_{name}")
        if not prim:
            return
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            img = UsdGeom.Imageable(prim)
            img.MakeVisible() if on else img.MakeInvisible()

    def arm_lock(self, grade: Optional[str]) -> bool:
        """ARM #1 을 멈출지 (ISO 10218-2): 라이트 커튼 보호정지, 지게차가 ARM #1 작업 범위 안이거나 그 등급 적재 자리 가까이에 있음."""
        if self.protective_stop:
            return True
        st = self.status
        if not st:
            return False
        if st.get("handoff_interlock_arm1_swing"):
            return True
        return bool(grade in GRADES and st.get(f"handoff_interlock_load_{grade.lower()}"))

    def next_refill(self, time: float) -> Optional[Dict]:
        """ARM #1 이 지금 옮길 빈 팔레트 (없으면 None): 팔레트가 떠난 적재 자리가 있고, 스택에 팔레트가 있고, 지게차가 비켜 있음."""
        if not self.waiting_refill:
            return None
        if not self.stack:
            if self.spec.restock and self.carried is None and self.failed is None and not self._restocking():
                self.need_restock = True
            elif not self.spec.restock and self._supply_feed is None and len(self.supply_waypoints) < 2:
                self._stand_in_stack(time)                      # 공급 컨베이어가 없는 시설: 대역이 채움
            return None
        grade = self.waiting_refill[0]
        if self.curtains:                                       # 두 커튼이 모두 빈 뒤 refill_clear 만큼 지나서
            free = self._curtains_clear_since
            if self.failed is None and (free is None or time - free < self.spec.refill_clear):
                return None
        elif self.failed is None and (self._clear_since is None or time - self._clear_since < self.spec.refill_clear):
            return None
        level = len(self.stack) - 1
        return dict(grade=grade, pallet=self.stack[-1], stack_xy=self.stack_xy,
                    stack_top_z=float(self.stack_zone.get("floor_z_m", 0.0)) + (level + 1) * self.spec.pallet.height,
                    dock_floor=self.dock_floor[grade], pallet_height=self.spec.pallet.height,
                    pallet_top_tcp=self.spec.pallet_top_tcp, mass_kg=self.spec.pallet.mass_kg,
                    transfer_s=self.spec.refill_transfer, line_speed_scale=self.spec.refill_line_speed)

    def _restocking(self) -> bool:
        return self.need_restock or self._restock_asked or bool(self.dispensed) or (
            self.rig is not None and "RESTOCK_ARM1_PALLET_STACK" in self.rig.driver.mission_names())

    def _stand_in_stack(self, time: float) -> None:
        """보충 스택을 대역이 채움 (지게차 보충을 끈 설정이거나 지게차를 못 쓸 때)."""
        from .forklift_cell_usd import build_pallet

        self._restock_seq += 1
        for k in range(self.spec.restock_count):
            path = f"{self.spec.pallets_path}/Restock_{self._restock_seq:03d}_{k}"
            build_pallet(self.stage, path, self.stack_xy, stack_base_z(self.stack_zone, self.spec, k), self.spec, "S", deck=False)
            self._made.append(path)
            self.stack.append(path)
        self._grid_dirty = True
        self.notify(f"[intake] t={time:6.1f}s 보충 스택을 대역이 채웠습니다 ({len(self.stack)} 장)")

    def _start_supply_feed(self, time: float) -> None:
        """빈 컨베이어 입구에서 구멍형 팔레트 한 장을 만들어 픽업 끝까지 전진시킵니다."""
        if self._supply_feed is not None or len(self.supply_waypoints) < 2:
            return
        from .forklift_cell_usd import build_pallet

        self._supply_seq += 1
        path = f"{self.spec.pallets_path}/Supply_{self._supply_seq:03d}"
        start, end = self.supply_waypoints[0], self.supply_waypoints[-1]
        build_pallet(self.stage, path, start, self.supply_z, self.spec, "S", deck=False)
        self._made.append(path)
        self._supply_feed = dict(path=path, start=start, end=end, started=float(time))

    def _step_supply_feed(self, time: float) -> None:
        feed = self._supply_feed
        if feed is None:
            return
        from .forklift_cell_usd import _kinematic

        sx, sy = feed["start"]
        ex, ey = feed["end"]
        length = math.hypot(ex - sx, ey - sy)
        fraction = min(1.0, max(0.0, (float(time) - feed["started"]) * self.supply_speed / max(length, 1e-9)))
        x, y = sx + (ex - sx) * fraction, sy + (ey - sy) * fraction
        mover = _Mover(self.stage, feed["path"])
        mover.set((x, y, self.supply_z), 0.0)
        if fraction >= 1.0:
            _kinematic(self.stage, feed["path"], deck=False)
            self.stack.append(feed["path"])
            self._remember(feed["path"], deck=False)
            self._supply_feed = None
            self.notify(f"[intake] 공급 컨베이어가 새 v2 팔레트를 ARM #1 픽업 위치에 보냈습니다 ({feed['path']})")

    def take_pallet(self, request: Dict) -> None:
        """최상단 팔레트만 동적 강체로 전환해 갈고리 접촉으로 집는다."""
        from pxr import Usd, UsdPhysics

        path = request["pallet"]
        if not self.stack or self.stack[-1] != path:
            raise RuntimeError(f"보충 스택 최상단 팔레트가 아닙니다: {path}")
        if len(self.stack) > 1:
            _Mover(self.stage, self.stack[-2]).freeze(deck=True)
        prim = self.stage.GetPrimAtPath(path)
        if not prim or not prim.IsValid():
            raise RuntimeError(f"팔레트가 없습니다: {path}")
        for sub in Usd.PrimRange(prim):
            if sub.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(sub).CreateCollisionEnabledAttr(True)
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(False)
        self.stack.pop()
        # 새 팔레트는 ARM #1 이 이 팔레트를 Load 자리에 내려놓은 뒤(refilled)에 공급합니다 (픽업 자리 겹침 방지).

    def refilled(self, grade: str, path: str, time: float, by: str = "arm1") -> Dict:
        """물리로 내려놓은 위치를 보존하고 새 적재 자리로 등록한다."""
        pose = self.pose(path)
        if pose is None:
            raise RuntimeError(f"팔레트 물리 자세를 읽지 못함: {path}")
        xyz = tuple(float(v) for v in pose[0])
        mover = _Mover(self.stage, path)
        mover.freeze(deck=True)
        self.docks[grade] = dict(pallet=path, xy=xyz[:2], z=xyz[2], yaw=0.0, items=[], grade=grade)
        if not self.stack:
            self._start_supply_feed(time)
        self._grid_dirty = True
        if grade in self.waiting_refill:
            self.waiting_refill.remove(grade)
        self.refills[grade] += 1
        if by != "arm1":
            self.stand_in_refills += 1
        job = self.pending.pop(grade, {})
        self.records.append(dict(event="refilled", grade=grade, t=round(time, 3), by=by, pallet=path,
                                 indices=job.get("indices")))
        if not self.stack and self.spec.restock and self.failed is None:
            self.need_restock = True
        return job

    # ------------------------------------------------------------------ 정리
    def _hide(self, path: str) -> None:
        from pxr import UsdGeom

        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            return
        _Mover(self.stage, path).freeze(deck=False)
        UsdGeom.Imageable(prim).MakeInvisible()
        self._hidden.append(path)

    def _stow(self, drums: List[str], pallet: Optional[str] = None) -> None:
        """반출한 드럼 (과 팔레트) 을 지우지 않고 바닥 아래로 (rigid_park: 재생 중에 prim 을 지우면 로봇들의 물리 뷰가 버려짐).
        드럼은 닫을 때 라인이 지우고, 팔레트는 닫을 때 처음 자리로 되돌리거나 (_initial) 지웁니다 (_made)."""
        for path in drums:
            park.stow(self.stage, path)
        if pallet is not None and self.stage.GetPrimAtPath(pallet):
            mover = _Mover(self.stage, pallet)
            mover.freeze(deck=False)
            (x, y, _), yaw = mover.get()
            mover.set((x, y, park.PARK_Z), yaw)

    def _remove(self, paths: List[str]) -> None:
        """닫을 때만 (재생 중에 만든 팔레트를 지움)."""
        from pxr import Usd

        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for path in paths:
                if self.stage.GetPrimAtPath(path):
                    self.stage.RemovePrim(path)

    def close(self) -> None:
        """팔레트를 처음 자리로, 문을 닫힌 자리로 되돌리고 재생 중에 만든 팔레트를 지웁니다 (드럼은 라인이 지움)."""
        try:
            from pxr import UsdGeom

            for path in self._hidden:
                prim = self.stage.GetPrimAtPath(path)
                if prim:
                    UsdGeom.Imageable(prim).MakeVisible()
            self._hidden = []
            self._remove(self._made)
            for path, (xyz, yaw, deck) in self._initial.items():
                if self.stage.GetPrimAtPath(path):
                    mover = _Mover(self.stage, path)
                    mover.set(xyz, yaw)
                    mover.freeze(deck=deck)
            if self.door_ops:
                self._apply_doors({gate_id: 0.0 for gate_id in self.door_ops})
            if self.rig is not None:
                self.rig.close()
        except Exception as exc:
            self.errors.append(f"팔레트 교체 닫기: {exc!r}")

    def summary(self) -> Dict:
        drive = dict(mission=None, completed_missions=[], failed_missions=[]) if self.rig is None else self.rig.driver.summary()
        return dict(enabled=True, ready=self.rig is not None, failed=self.failed, forklift=self.vehicle_name,
                    drive="ros" if self._link is not None else "local", **drive,
                    exchanges=dict(self.exchanges), refills=dict(self.refills), stand_in_refills=self.stand_in_refills,
                    restocks=self.restocks, storage_cleared=self.storage_cleared, stack_left=len(self.stack),
                    overpacks_stored=self.overpacks_stored, overpacks_waiting=len(self.overpacks),
                    waiting_refill=list(self.waiting_refill), storage={f"{z}{s}{'-2F' if lv else ''}": len(b["items"]) for (z, s, lv), b in self.storage.items()},
                    curtains={c.name: c.state for c in self.curtains}, curtain_trips=self.curtain_trips,
                    entry_gate=self.gate.summary(),
                    curtain_events=[e for c in self.curtains for e in c.events],
                    records=self.records, errors=self.errors)
