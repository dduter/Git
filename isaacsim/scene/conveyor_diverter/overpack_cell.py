"""ARM #2 오버팩 셀: 설정, 오버팩 팔레트 레인의 형상과 벨트 제어 (pxr · Isaac Sim 없이 import).

스테이지에 만드는 쪽은 overpack_cell_usd.py, 재생 중에 ARM #2 · 오버팩 팔레트를 움직이는 쪽은 repack_runtime.OverpackCell.

  load_cell()               config/repack.yaml 의 cell + 시설 설정 (pallet_lanes, overpack_hot_cell, gates)
  CellSpec.lane_belts()     들어오는 벨트 · 이송대 · 출구 벨트 (충돌 상자와 방향)
  CellSpec.lane_guides()    안내 레일과 출구 끝 막음판
  PalletLaneController      팔레트 위치로 벨트를 세우고 돌림: 이송대는 들어옴(in) -> 적재 지점에 세움(hold) -> 나감(out),
                            들어오는 벨트는 이송대가 비지 않았으면 끝에서 팔레트를 기다리게 하고, 출구 벨트는 도크에서 섬

레인 좌표: a = 적재 지점에서 들어오는 방향(in_dir)으로 잰 거리 (들어오는 벨트 위는 음수), b = 나가는 방향(out_dir)으로 잰 거리.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from .bypass_tunnel import CONFIG
from .diverter import Box, FACILITY_CONFIG
from .overpack_kind import selected as _overpack_kind

# 320L 오버팩 에셋 치수 (overpack_kind.py: 기본은 밴드형 0.010 / 0.3388 / 0.948. 플랜지 볼트 체결형 (--seal) 이면
# overpack_kind.select() 가 이 세 값을 바꿉니다)
OVERPACK_FLOOR_M = _overpack_kind().floor            # 안쪽 바닥 (몸통 밑면 기준)
OVERPACK_INNER_RADIUS_M = _overpack_kind().inner_radius
OVERPACK_BODY_HEIGHT_M = _overpack_kind().body_height
# 위에서 놓기 (cell.drop_release): 200L 드럼 높이와 집은 갈고리 립의 가장 낮은 곳 (드럼 밑면 기준, radial_gripper.json
# clearances.lip_lowest_zd_before_seat_m). 갈고리가 오버팩 테두리 위에 남으려면 놓는 높이가 (몸통 높이 - 바닥 - 립) 보다 커야 합니다.
DRUM_HEIGHT_M = 0.884
HOOK_LIP_LOWEST_M = 0.8334
DROP_MODES = ("auto", "always", "never")

LANE_IN, TRANSFER, LANE_EXIT = "LaneIn", "Transfer", "LaneExit"
LANE_BELTS = (LANE_IN, TRANSFER, LANE_EXIT)
IN, HOLD, OUT = "in", "hold", "out"


def _heading(d) -> float:
    return math.degrees(math.atan2(float(d[1]), float(d[0])))


@dataclass(frozen=True)
class CellSpec:
    enabled: bool
    robot_path: str
    gripper_path: str
    cell_path: str
    unit_class_path: str
    pallet_source: str
    pallet_hide: Tuple[str, ...]
    deactivate: Tuple[str, ...]
    spawn_xy: Tuple[float, float]           # 빈 오버팩 팔레트가 들어오는 레인 시작
    load_xy: Tuple[float, float]            # ARM #2 가 드럼을 넣는 자리 (이송대 중심)
    exit_xy: Tuple[float, float]            # 출구 도크
    lane_speed: float
    lane_width: float
    lane_z: float                           # 레인 윗면 (팔레트 밑면)
    pallet_size: Tuple[float, float, float]
    pallet_mass: float
    lane_belt_thickness: float
    guide_gap: float
    guide_height: float
    guide_thickness: float
    friction_static: float
    friction_dynamic: float
    stop_time: float
    start_time: float
    hold_gap: float
    dock_restart_delay: float
    door_path: str
    door_xy: Tuple[float, float]
    door_width: float
    door_speed: float
    door_open_before: float
    door_close_after: float
    settle: float
    transfer: float
    min_lift: float
    max_attempts: int
    place_tolerance: float
    place_height_tolerance: float
    seal_stand_in: float
    dock_dwell: float
    drop_release: str = "auto"              # auto: 스칠 것 같으면 위에서 놓음, always, never
    drop_height: float = 0.15               # 위에서 놓을 때 드럼 밑면 높이 (오버팩 안쪽 바닥 위)

    @property
    def hook_rim_clearance(self) -> float:
        """위에서 놓을 때 갈고리 립 가장 낮은 곳과 오버팩 테두리 사이 (+ 면 테두리 위)."""
        return self.floor_z + self.drop_height + HOOK_LIP_LOWEST_M - self.rim_z

    # ------------------------------------------------------------------ 치수
    @property
    def overpack_base_z(self) -> float:
        """오버팩 밑면 = 팔레트 윗면."""
        return self.lane_z + self.pallet_size[2]

    @property
    def floor_z(self) -> float:
        """오버팩 안쪽 바닥 (넣은 드럼의 밑면이 닿는 높이)."""
        return self.overpack_base_z + OVERPACK_FLOOR_M

    @property
    def rim_z(self) -> float:
        return self.overpack_base_z + OVERPACK_BODY_HEIGHT_M

    @property
    def in_dir(self) -> Tuple[float, float]:
        d = np.subtract(self.load_xy, self.spawn_xy)
        d = d / np.linalg.norm(d)
        return (float(d[0]), float(d[1]))

    @property
    def out_dir(self) -> Tuple[float, float]:
        d = np.subtract(self.exit_xy, self.load_xy)
        d = d / np.linalg.norm(d)
        return (float(d[0]), float(d[1]))

    @property
    def lane_half(self) -> float:
        return self.lane_width / 2.0

    @property
    def pallet_half(self) -> float:
        return max(self.pallet_size[0], self.pallet_size[1]) / 2.0

    @property
    def guide_offset(self) -> float:
        """레인 축에서 안내 레일 안쪽 면까지."""
        return self.pallet_half + self.guide_gap

    @property
    def lead(self) -> float:
        """벨트가 stop_time 동안 고르게 줄어 설 때 팔레트가 더 가는 거리."""
        return self.lane_speed * self.stop_time / 2.0

    @property
    def in_start_a(self) -> float:
        return -float(np.linalg.norm(np.subtract(self.load_xy, self.spawn_xy))) - self.pallet_half - 0.20

    @property
    def exit_b(self) -> float:
        return float(np.linalg.norm(np.subtract(self.exit_xy, self.load_xy)))

    @property
    def exit_end_b(self) -> float:
        return self.exit_b + self.pallet_half + 0.15

    @property
    def door_b(self) -> float:
        return self.ab(self.door_xy)[1]

    def ab(self, xy) -> Tuple[float, float]:
        d = np.asarray(xy, float)[:2] - np.array(self.load_xy)
        return float(d @ np.array(self.in_dir)), float(d @ np.array(self.out_dir))

    def world_xy(self, a: float, b: float) -> Tuple[float, float]:
        p = np.array(self.load_xy) + a * np.array(self.in_dir) + b * np.array(self.out_dir)
        return (float(p[0]), float(p[1]))

    # ------------------------------------------------------------------ 형상
    def _box(self, name, a0, a1, b0, b1, z0, z1) -> Box:
        cx, cy = self.world_xy((a0 + a1) / 2.0, (b0 + b1) / 2.0)
        # 상자의 x 축 = out_dir, y 축 = in_dir 방향 (in_dir 이 out_dir 의 왼쪽이 아니면 y 를 뒤집어도 크기는 같음)
        return Box(name, (cx, cy, (z0 + z1) / 2.0), (abs(b1 - b0), abs(a1 - a0), z1 - z0), _heading(self.out_dir))

    def lane_belts(self) -> Dict[str, Tuple[Box, Tuple[float, float]]]:
        """{이름: (충돌 상자, 정격 속도 방향 xy)}. 이송대는 방향이 바뀝니다 (여기 적은 것은 들어올 때)."""
        z0, z1, h = self.lane_z - self.lane_belt_thickness, self.lane_z, self.lane_half
        return {LANE_IN: (self._box(LANE_IN, self.in_start_a, -h, -h, h, z0, z1), self.in_dir),
                TRANSFER: (self._box(TRANSFER, -h, h, -h, h, z0, z1), self.in_dir),
                LANE_EXIT: (self._box(LANE_EXIT, -h, h, h, self.exit_end_b, z0, z1), self.out_dir)}

    def lane_guides(self) -> List[Box]:
        g, t, h = self.guide_offset, self.guide_thickness, self.lane_half
        z0, z1 = self.lane_z + 0.005, self.lane_z + self.guide_height
        return [self._box("InLeft", self.in_start_a, -h, -g - t, -g, z0, z1),
                self._box("InRight", self.in_start_a, -h, g, g + t, z0, z1),
                self._box("TransferFar", g, g + t, -h, h, z0, z1),                 # 들어오는 방향 끝 (팔레트가 넘어가지 않게)
                self._box("TransferBack", -h, h, -g - t, -g, z0, z1),              # 나가는 방향 반대쪽
                self._box("ExitLeft", g, g + t, h, self.exit_end_b, z0, z1),
                self._box("ExitRight", -g - t, -g, h, self.exit_end_b, z0, z1),
                self._box("ExitEnd", -h, h, self.exit_end_b, self.exit_end_b + t, z0, self.lane_z + 0.15)]


def load_cell(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None,
              enabled: Optional[bool] = None) -> CellSpec:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["cell"]
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    lanes = fac["pallet_lanes"]
    lane = lanes[cfg["lane_key"]]
    load = tuple(float(v) for v in lane["load_xy"])
    planner_load = tuple(float(v) for v in fac["enclosures"]["overpack_hot_cell"]["overpack_load_xy"])
    if max(abs(a - b) for a, b in zip(load, planner_load)) > 1e-9:
        raise ValueError(f"오버팩 레인의 load_xy {load} 가 ARM #2 계획기의 overpack_load_xy {planner_load} 와 다릅니다")
    for path in (cfg["robot_path"], cfg["gripper_path"], cfg["cell_path"], cfg["unit_class_path"], cfg["pallet_source"],
                 *cfg.get("deactivate", [])):
        if not str(path).startswith("/") or "//" in str(path):
            raise ValueError(f"cell: prim 경로가 아닙니다: {path!r}")
    door = fac["gates"][cfg["exit_door"]]
    friction = cfg["friction"]
    spec = CellSpec(
        enabled=bool(cfg.get("enabled", True)) if enabled is None else bool(enabled),
        robot_path=str(cfg["robot_path"]), gripper_path=str(cfg["gripper_path"]), cell_path=str(cfg["cell_path"]),
        unit_class_path=str(cfg["unit_class_path"]), pallet_source=str(cfg["pallet_source"]),
        pallet_hide=tuple(str(v) for v in cfg.get("pallet_hide", [])), deactivate=tuple(str(v) for v in cfg.get("deactivate", [])),
        spawn_xy=tuple(float(v) for v in lane["spawn_xy"]), load_xy=load, exit_xy=tuple(float(v) for v in lane["exit_dock_xy"]),
        lane_speed=float(lanes["speed_mps"]), lane_width=float(lanes["lane_width_m"]), lane_z=float(lanes["pallet_surface_z_m"]),
        pallet_size=tuple(float(v) for v in cfg["pallet_size_m"]), pallet_mass=float(cfg["pallet_mass_kg"]),
        lane_belt_thickness=float(cfg["lane_belt_thickness_m"]), guide_gap=float(cfg["guide_gap_m"]),
        guide_height=float(cfg["guide_height_m"]), guide_thickness=float(cfg["guide_thickness_m"]),
        friction_static=float(friction["static"]), friction_dynamic=float(friction["dynamic"]),
        stop_time=float(cfg["stop_time_s"]), start_time=float(cfg["start_time_s"]), hold_gap=float(cfg["hold_gap_m"]),
        dock_restart_delay=float(cfg["dock_restart_delay_s"]),
        door_path=str(door["prim_path"]), door_xy=tuple(float(v) for v in door["center_xy"]), door_width=float(door["width_m"]),
        door_speed=float(door.get("slide_speed_mps", 1.0)), door_open_before=float(cfg["door_open_before_m"]),
        door_close_after=float(cfg["door_close_after_m"]),
        settle=float(cfg["settle_s"]), transfer=float(cfg["transfer_s"]), min_lift=float(cfg["min_lift_m"]),
        max_attempts=int(cfg["max_attempts"]), place_tolerance=float(cfg["place_tolerance_m"]),
        place_height_tolerance=float(cfg["place_height_tolerance_m"]), seal_stand_in=float(cfg["seal_stand_in_s"]),
        dock_dwell=float(cfg["dock_dwell_s"]),
        drop_release=str(cfg.get("drop_release", "auto")).strip().lower(),
        drop_height=float(cfg.get("drop_release_height_m", 0.15)),
    )
    if abs(float(np.dot(spec.in_dir, spec.out_dir))) > 1e-6:
        raise ValueError("오버팩 레인은 적재 지점에서 직각으로 꺾여야 합니다 (spawn_xy -> load_xy -> exit_dock_xy)")
    if spec.guide_offset + spec.guide_thickness > spec.lane_half + 1e-9:
        raise ValueError("cell: 팔레트 + guide_gap_m + guide_thickness_m 이 레인 폭보다 넓습니다")
    if spec.max_attempts < 1 or spec.min_lift <= 0.0 or spec.settle < 0.0 or spec.lane_speed <= 0.0:
        raise ValueError("cell: max_attempts >= 1, min_lift_m > 0, settle_s >= 0, 레인 속도 > 0")
    if min(spec.stop_time, spec.start_time) <= 0.0 or spec.pallet_mass <= 0.0 or min(spec.pallet_size) <= 0.0:
        raise ValueError("cell: stop_time_s, start_time_s, pallet_mass_kg, pallet_size_m 은 양수")
    if not 0.0 < spec.place_tolerance < OVERPACK_INNER_RADIUS_M:
        raise ValueError("cell.place_tolerance_m 은 0 보다 크고 오버팩 안쪽 반지름보다 작아야 합니다")
    if spec.drop_release not in DROP_MODES:
        raise ValueError(f"cell.drop_release 는 {DROP_MODES} 중 하나")
    inside = OVERPACK_BODY_HEIGHT_M - OVERPACK_FLOOR_M
    if not 0.0 < spec.drop_height <= inside - 0.5 * DRUM_HEIGHT_M:
        raise ValueError(f"cell.drop_release_height_m 은 0 보다 크고 {inside - 0.5 * DRUM_HEIGHT_M:.3f} m 이하 "
                         "(드럼 높이 절반 이상은 오버팩 안에서 놓음)")
    _, door_off = spec.ab(spec.door_xy)
    if not (spec.lane_half < spec.door_b < spec.exit_b) or abs(spec.ab(spec.door_xy)[0]) > 1e-6:
        raise ValueError("출구 에어록 문은 적재 지점과 출구 도크 사이의 출구 벨트 위에 있어야 합니다")
    return spec


class PalletLaneController:
    """매 물리 스텝 update() 에 오버팩 팔레트들의 xy 를 넣으면 레인 벨트 속도 비율(0 ~ 1)과 이송대 방향, 문 열림을 정합니다.

      이송대   in: 들어오는 방향으로 돎. 팔레트 중심이 적재 지점에서 lead 앞에 오면 stop_time 동안 줄여 세우고 hold.
               hold: 선 채로 ship() 을 기다림 (그동안 ARM #2 가 드럼을 넣음). ship(): out 으로 바꿔 나가는 방향으로 돎.
               out: 나간 팔레트가 이송대를 다 벗어나면 in 으로 (속도는 0 에서 다시 올림).
      들어오는 벨트   끝에서 기다리는 팔레트(앞면이 이송대 hold_gap 앞)가 있고 이송대가 받을 수 없으면(in 이 아니거나 이송대에
               팔레트가 있음) 세웁니다.
      출구 벨트  팔레트가 도크에 오면 세우고, 도크가 빈 뒤 dock_restart_delay 가 지나면 다시 돌립니다. 도크가 차 있으면 ship()
               을 받지 않습니다 (can_ship).
      문       출구 벨트 위 팔레트의 앞면이 문 door_open_before 앞에 오면 열고, 뒷면이 door_close_after 를 지나면 닫습니다.
      체결 정지  seal_b 를 주면 (덮개 · 볼트 체결, lid_seal_runtime) 출구 벨트가 팔레트를 적재 지점에서 seal_b 간
               곳에 세우고 seal_release() 를 기다립니다. 그 팔레트로는 문을 열지 않다가 seal_release() 뒤에 보냅니다:
               정지 지점이 문 앞(door_open_before 안)이면 문이 다 열린 뒤, 멀면 바로 벨트를 돌립니다 (문은 다가갈 때 열림).
               정지 지점까지의 벨트가 비어야 다음 ship() 을 받습니다.
    """

    def __init__(self, spec: CellSpec):
        self.spec = spec
        self.factor: Dict[str, float] = {LANE_IN: 1.0, TRANSFER: 1.0, LANE_EXIT: 1.0}
        self.mode = IN
        self.holding_since: Optional[float] = None      # 이송대가 팔레트를 적재 지점에 세운 시각
        self.dock_stop = False
        self.dock_since: Optional[float] = None         # 출구 벨트가 도크에 팔레트를 세운 시각
        self.door = 0.0
        self.ships = 0
        self.arrivals = 0
        self._dock_release_at: Optional[float] = None
        self._ship = False
        self.seal_b: Optional[float] = None             # 출구 벨트의 체결 정지 지점 (적재 지점에서 나가는 방향으로, m)
        self.seal_clear = 0.15                          # 정지 지점을 이만큼 지나면 벗어난 것
        self.seal_stop = False                          # 체결 정지 지점의 팔레트 때문에 출구 벨트를 세움
        self.seal_since: Optional[float] = None         # 그 팔레트가 선 시각
        self.seal_stops = 0
        self._seal_released = False
        self._seal_busy = False                         # 이송대를 나서 정지 지점을 벗어나지 않은 팔레트가 있음

    def seal_release(self) -> None:
        """체결 정지 지점에 선 팔레트를 보냅니다 (문이 열린 뒤 벨트가 돎)."""
        self._seal_released = True

    def start_holding(self, t: float) -> None:
        """이미 적재 지점에 놓인 팔레트로 시작할 때: 이송대를 선 채로 둡니다."""
        self.mode, self.holding_since = HOLD, float(t)
        self.factor[TRANSFER] = 0.0
        self.arrivals += 1

    @property
    def can_ship(self) -> bool:
        return self.mode == HOLD and not self.dock_stop and not self._seal_busy

    def ship(self) -> bool:
        if not self.can_ship:
            return False
        self._ship = True
        return True

    def transfer_direction(self) -> Tuple[float, float]:
        return self.spec.out_dir if self.mode == OUT else self.spec.in_dir

    def _ramp(self, name: str, run: bool, dt: float) -> None:
        f = self.factor[name]
        self.factor[name] = min(1.0, f + dt / self.spec.start_time) if run else max(0.0, f - dt / self.spec.stop_time)

    def update(self, t: float, dt: float, pallets: Sequence[Tuple[float, float]]) -> Dict[str, float]:
        sp = self.spec
        dt = max(0.0, float(dt))
        h, p = sp.lane_half, sp.pallet_half
        ab = [sp.ab(xy) for xy in pallets]
        on_transfer = [abs(a) <= h + 1e-9 and abs(b) <= h + 1e-9 for a, b in ab]
        # ---- 이송대
        if self.mode == IN:
            arrived = any(on and a >= -sp.lead for (a, _), on in zip(ab, on_transfer))
            self._ramp(TRANSFER, not arrived, dt)
            if arrived and self.factor[TRANSFER] <= 0.0:
                self.mode, self.holding_since = HOLD, float(t)
                self.arrivals += 1
        elif self.mode == HOLD:
            self.factor[TRANSFER] = 0.0
            if self._ship:
                self.mode, self._ship, self.holding_since = OUT, False, None
                self.ships += 1
        else:
            self._ramp(TRANSFER, True, dt)
            # 나간 팔레트의 뒷면이 이송대를 다 벗어나고, 이송대 위에 다른 팔레트가 없으면 다시 받습니다
            leaving = [b for (a, b) in ab if abs(a) <= h and b > -h]
            if all(b - p > h + 0.05 for b in leaving):
                self.mode = IN
                self.factor[TRANSFER] = 0.0
        # ---- 들어오는 벨트
        waiting = any(a < -h and a + p >= -h - sp.hold_gap - sp.lead and abs(b) <= h for a, b in ab)
        accept = self.mode == IN and not any(on_transfer)
        self._ramp(LANE_IN, not waiting or accept, dt)
        # ---- 출구 벨트 (도크)
        on_exit = [(a, b) for a, b in ab if abs(a) <= h and b > h - p]
        docked = any(b >= sp.exit_b - sp.lead for _, b in on_exit)
        near_dock = any(abs(b - sp.exit_b) <= p for _, b in on_exit)
        if docked and not self.dock_stop:
            self.dock_stop, self._dock_release_at = True, None
        if self.dock_stop:
            if near_dock:
                self._dock_release_at = None
            elif self._dock_release_at is None:
                self._dock_release_at = float(t) + sp.dock_restart_delay
            elif t >= self._dock_release_at - 1e-9:
                self.dock_stop, self._dock_release_at = False, None
        # ---- 출구 벨트 (체결 정지 지점)
        held = []                                        # 정지 지점에 잡아 둔 팔레트 (문을 열지 않음)
        if self.seal_b is not None:
            before = [b for _, b in on_exit if b <= self.seal_b + self.seal_clear]
            zone = [b for b in before if b >= self.seal_b - sp.lead]
            self._seal_busy = bool(before)
            if not zone:
                self.seal_stop, self._seal_released = False, False
                held = before                            # 정지 지점으로 가는 중
            elif not self._seal_released:
                if not self.seal_stop:
                    self.seal_stops += 1
                self.seal_stop = True
                held = before
            else:
                # 보냄: 정지 지점이 문 앞 (door_open_before 안) 이면 문이 다 열릴 때까지 세워 두고, 멀면 바로 돌립니다
                # (가는 동안 다른 팔레트처럼 문이 열림). 멀 때도 기다리면 문은 팔레트가 오기를, 벨트는 문을 기다려 멈춥니다.
                near_door = self.seal_b + p >= sp.door_b - sp.door_open_before
                self.seal_stop = near_door and self.door < 1.0 - 1e-6
        was = self.factor[LANE_EXIT]
        self._ramp(LANE_EXIT, not self.dock_stop and not self.seal_stop, dt)
        if self.factor[LANE_EXIT] <= 0.0 < was:
            self.dock_since = float(t)
        elif self.factor[LANE_EXIT] > 0.0:
            self.dock_since = None
        if self.seal_stop and not self._seal_released and self.factor[LANE_EXIT] <= 0.0:
            self.seal_since = float(t) if self.seal_since is None else self.seal_since
        else:
            self.seal_since = None
        # ---- 문
        want = any(b + p >= sp.door_b - sp.door_open_before and b - p <= sp.door_b + sp.door_close_after
                   for _, b in on_exit if b not in held)
        rate = sp.door_speed / (sp.door_width / 2.0) * dt
        self.door = min(1.0, self.door + rate) if want else max(0.0, self.door - rate)
        return dict(self.factor)

    def summary(self) -> Dict:
        return dict(mode=self.mode, arrivals=self.arrivals, ships=self.ships, dock_stop=self.dock_stop,
                    seal_stops=self.seal_stops,
                    speeds={k: round(v, 3) for k, v in self.factor.items()}, door=round(self.door, 3))


class RemoteLane:
    """ROS 2 제어 (repack): conveyor 노드가 보낸 레인 명령을 구동기 한계 안에서 따르는 쪽 (PalletLaneController 대신).

    PalletLaneController 와 같은 이름의 값(mode, factor, door, dock_since, can_ship, transfer_direction)을 내므로
    OverpackCell 이 그대로 읽습니다. ship() 은 하지 않습니다: 언제 내보낼지는 conveyor 노드가 정해 mode 를 out 으로 바꿉니다.
    명령이 끊기면 (stale) 벨트를 stop_time 으로 줄여 세우고 문 · 이송대 방향은 그대로 둡니다.
    체결 정지 지점: conveyor 노드가 seal_hold 로 출구 벨트를 정지 지점에 세워 둡니다. lid_seal_runtime 이 읽는
    seal_stop · seal_since 를 그것으로 냅니다. seal_release() 는 하지 않습니다: Isaac Sim 이 seal 토픽으로 released 를 알리면
    conveyor 노드가 풉니다.
    """

    def __init__(self, spec: CellSpec):
        self.spec = spec
        self.mode = HOLD                                # 처음 오버팩은 적재 지점에 놓고 시작 (start_holding 과 같음)
        self.factor: Dict[str, float] = {LANE_IN: 1.0, TRANSFER: 0.0, LANE_EXIT: 1.0}
        self.door = 0.0
        self.dock_since: Optional[float] = None
        self.holding_since: Optional[float] = 0.0
        self.dock_stop = False
        self._want: Dict[str, float] = dict(self.factor)
        self._door_want = 0.0
        self.ships = 0
        self.seal_b: Optional[float] = None             # 체결 정지 지점 (OverpackCell.set_remote 가 넣음)
        self.seal_clear = 0.15
        self.seal_stop = False                          # conveyor 노드가 정지 지점에 팔레트를 잡아 둠 (seal_hold)
        self.seal_since: Optional[float] = None         # 잡아 두고 출구 벨트가 선 시각
        self.seal_stops = 0

    def seal_release(self) -> None:
        """conveyor 노드가 풉니다 (Isaac Sim 은 seal 토픽으로 released 만 알림)."""

    def start_holding(self, t: float) -> None:
        self.mode, self.holding_since = HOLD, float(t)
        self.factor[TRANSFER] = self._want[TRANSFER] = 0.0

    @property
    def can_ship(self) -> bool:
        return False

    def ship(self) -> bool:
        return False

    def transfer_direction(self) -> Tuple[float, float]:
        return self.spec.out_dir if self.mode == OUT else self.spec.in_dir

    def apply(self, t: float, dt: float, cmd: Optional[Dict], stale: bool) -> None:
        sp = self.spec
        dt = max(0.0, float(dt))
        if cmd is not None:
            self._want.update(cmd.get("belts") or {})
            if cmd.get("door") is not None:
                self._door_want = float(cmd["door"])
            if cmd.get("seal_hold") is not None:
                hold = bool(cmd["seal_hold"])
                if hold and not self.seal_stop:
                    self.seal_stops += 1
                self.seal_stop = hold
            mode = cmd.get("mode")
            if mode in (IN, HOLD, OUT) and mode != self.mode:
                if mode == OUT:
                    self.ships += 1
                self.mode = mode
                self.holding_since = float(t) if mode == HOLD else None
        was_exit = self.factor[LANE_EXIT]
        for name in LANE_BELTS:
            want = 0.0 if stale else self._want.get(name, self.factor[name])
            now = self.factor[name]
            self.factor[name] = max(now - dt / sp.stop_time, min(now + dt / sp.start_time, want))
        self.dock_stop = self._want.get(LANE_EXIT, 1.0) <= 0.0
        if self.factor[LANE_EXIT] <= 0.0 < was_exit:
            self.dock_since = float(t)
        elif self.factor[LANE_EXIT] > 0.0:
            self.dock_since = None
        if self.seal_stop and self.factor[LANE_EXIT] <= 0.0:
            self.seal_since = float(t) if self.seal_since is None else self.seal_since
        else:
            self.seal_since = None
        rate = sp.door_speed / (sp.door_width / 2.0) * dt
        self.door = min(self._door_want, self.door + rate) if self._door_want > self.door else max(self._door_want, self.door - rate)

    def summary(self) -> Dict:
        return dict(remote=True, mode=self.mode, ships=self.ships, dock_stop=self.dock_stop, seal_stops=self.seal_stops,
                    speeds={k: round(v, 3) for k, v in self.factor.items()}, door=round(self.door, 3))
