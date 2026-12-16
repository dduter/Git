"""우회 터널의 나머지 구간: 첫 분기 벨트 끝 -> 굽이 모듈 -> 핫셀 셔터 -> 핫셀 받침.

pxr · Isaac Sim 없이 import 할 수 있습니다 (numpy, PyYAML 만 사용). 스테이지에 만드는 쪽은 bypass_tunnel_usd.py,
재생 중에 드럼을 받아 벨트를 돌리는 쪽은 repack_runtime.py.

  load_tunnel(bypass)   설정(config/repack.yaml) + 시설 설정을 읽어 월드 좌표로 푼 터널 형상
  TunnelController      받침 정지 빔(또는 드럼 위치)으로 벨트를 세우고 돌림: 받침에 오면 받침 벨트를 세우고, 받침이 차 있으면 다음 드럼을
                        받침 벨트 앞에서 붙잡음 (동쪽 벨트 · 굽이 · 분기 벨트를 함께 세움). 셔터는 드럼이 가까이 오면 엶

터널 좌표: u = 굽이 출구에서 굽이 뒤 방향(out_dir)으로 잰 거리, v = 그 왼쪽으로 잰 거리 (굽이 뒤 구간에서만 씀).
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from .diverter import BYPASS, Beam, BeamGate, Box, DiverterSpec, FACILITY_CONFIG

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "repack.yaml"

BRANCH_BELT, CORNER_BELT, EAST_BELT, STAND_BELT = "Branch", "Corner", "East", "Stand"
STAND_BEAM = "stand"                                    # 받침 정지 빔 (<터널>/Beams/stand)
TUNNEL_BELTS = (CORNER_BELT, EAST_BELT, STAND_BELT)     # 터널 prim 아래의 벨트 (Branch 는 첫 분기점의 것)
RING1_BOTTOM_M = 0.269                                  # 드럼 아래 보강 링 밑면 (make_drum_assets.RING_Z[0] - RING_HALF)


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        raise ValueError("길이가 0 인 방향입니다")
    return v / n


def _heading(d) -> float:
    return math.degrees(math.atan2(float(d[1]), float(d[0])))


STAND_PUSH_M = 0.01                      # 받침 정지 빔을 늦춰 드럼을 멈춤판에 붙이는 거리


@dataclass(frozen=True)
class TunnelSpec:
    prim_path: str                          # <반입 라인>/BypassTunnel
    branch_prim_path: str                   # 첫 분기점 prim (그 아래 Belts/Branch 를 함께 세움)
    corner_xy: Tuple[float, float]          # 굽이 모듈 중심
    in_dir: Tuple[float, float]             # 굽이로 들어오는 방향 (분기 벨트 방향)
    out_dir: Tuple[float, float]            # 굽이에서 나가는 방향
    turn_sign: float                        # +1 = 왼쪽으로 돎 (위에서 보아 반시계), -1 = 오른쪽
    stand_xy: Tuple[float, float]           # 핫셀 받침 (드럼 중심이 멈출 자리)
    shutter_xy: Tuple[float, float]
    shutter_path: str                       # 시설 USD 의 셔터 prim (그 아래 ShutterLeaf 를 올림)
    shutter_height: float
    shutter_speed: float
    shutter_open_before: float
    shutter_close_after: float
    belt_z: float
    belt_width: float
    belt_speed: float
    belt_thickness: float
    rail_inset: float
    rail_thickness: float
    rail_height: float
    friction_belt_static: float
    friction_belt_dynamic: float
    friction_guide: float
    drum_rim_radius: float
    corner_post: float
    stand_belt_before: float
    end_overrun: float
    end_bar_height: float
    stop_time: float
    start_time: float
    restart_delay: float
    hold_gap: float
    occupied_radius: float
    takeaway_after: float
    # 받침 정지 빔 (ARM #1 의 끝 빔과 같은 방식). 높이 0 이면 빔 없이 드럼 위치로 세웁니다
    stand_beam_height: float = 0.0          # 벨트 위 높이
    beam_debounce: float = 0.0
    drum_body_radius: float = 0.2835
    # 제염 루프의 터널 합류 모듈 자리 (decon_loop.with_merges): 벨트 충돌체에서 비울 구간 ((벨트 이름, u0, u1), ...),
    # 레일에서 비울 구간 (("left" | "right", u0, u1), ...)
    belt_gaps: Tuple[Tuple[str, float, float], ...] = ()
    rail_gaps: Tuple[Tuple[str, float, float], ...] = ()

    # ------------------------------------------------------------------ 치수
    @property
    def half_width(self) -> float:
        return self.belt_width / 2.0

    @property
    def rail_center(self) -> float:
        return self.half_width - self.rail_inset

    @property
    def rail_inner(self) -> float:
        return self.rail_center - self.rail_thickness / 2.0

    @property
    def pivot_xy(self) -> Tuple[float, float]:
        """굽이 회전 중심: 굽이 모듈의 안쪽 모서리 (굽이 뒤 방향 쪽, 들어오는 쪽 모서리)."""
        c, i, o, w = np.array(self.corner_xy), np.array(self.in_dir), np.array(self.out_dir), self.half_width
        p = c + w * o - w * i
        return (float(p[0]), float(p[1]))

    @property
    def corner_entry_xy(self) -> Tuple[float, float]:
        p = np.array(self.corner_xy) - self.half_width * np.array(self.in_dir)
        return (float(p[0]), float(p[1]))

    @property
    def corner_exit_xy(self) -> Tuple[float, float]:
        p = np.array(self.corner_xy) + self.half_width * np.array(self.out_dir)
        return (float(p[0]), float(p[1]))

    @property
    def angular_speed_deg(self) -> float:
        """굽이의 회전 표면 각속도 (도/초, +z 축 기준). 드럼 중심(반지름 = 벨트 폭의 절반)이 벨트 속도로 돕니다."""
        return self.turn_sign * math.degrees(self.belt_speed / self.half_width)

    @property
    def out_heading_deg(self) -> float:
        return _heading(self.out_dir)

    def uv(self, xy) -> Tuple[float, float]:
        """굽이 뒤 구간 좌표 (u: 굽이 출구부터 out_dir 방향, v: 그 왼쪽)."""
        d = np.asarray(xy, float)[:2] - np.array(self.corner_exit_xy)
        o = np.array(self.out_dir)
        left = np.array((-o[1], o[0]))
        return float(d @ o), float(d @ left)

    def world_xy(self, u: float, v: float = 0.0) -> Tuple[float, float]:
        o = np.array(self.out_dir)
        p = np.array(self.corner_exit_xy) + u * o + v * np.array((-o[1], o[0]))
        return (float(p[0]), float(p[1]))

    @property
    def stand_u(self) -> float:
        return self.uv(self.stand_xy)[0]

    @property
    def seam_u(self) -> float:
        """동쪽 벨트와 받침 벨트의 이음매."""
        return self.stand_u - self.stand_belt_before

    @property
    def end_u(self) -> float:
        return self.stand_u + self.end_overrun

    @property
    def shutter_u(self) -> float:
        return self.uv(self.shutter_xy)[0]

    @property
    def stop_lead(self) -> float:
        """벨트가 stop_time 동안 고르게 줄어 설 때 드럼이 더 가는 거리."""
        return self.belt_speed * self.stop_time / 2.0

    @property
    def stand_beam_u(self) -> float:
        """받침 정지 빔의 u: 드럼 앞면(몸통)이 빔을 끊고 debounce + 벨트가 서는 동안 더 가서 중심이 받침 중심에 멈추는 자리
        (diverter._end_stop 의 끝 빔과 같은 식)."""
        # + STAND_PUSH_M: 드럼이 받침 멈춤판(pickup_guide)에 닿을 때까지 조금 더 가서 늘 같은 자리에 섭니다
        return self.stand_u + STAND_PUSH_M + self.drum_body_radius - self.belt_speed * (self.beam_debounce + self.stop_time / 2.0)

    def stand_beam(self) -> Optional[Beam]:
        """받침 벨트를 가로지르는 빔 (투광기 = 왼쪽 레일 바깥, 수광기 = 오른쪽 레일 바깥). 높이가 0 이면 None."""
        if self.stand_beam_height <= 0.0:
            return None
        z = self.belt_z + self.stand_beam_height
        a, b = self.world_xy(self.stand_beam_u, self.half_width + 0.05), self.world_xy(self.stand_beam_u, -self.half_width - 0.05)
        return Beam(STAND_BEAM, "tunnel", (a[0], a[1], z), (b[0], b[1], z))

    @property
    def hold_u(self) -> float:
        """받침이 차 있을 때 뒤 드럼을 세우기 시작하는 드럼 중심의 u."""
        return self.seam_u - self.drum_rim_radius - self.hold_gap - self.stop_lead

    # ------------------------------------------------------------------ 형상
    def corner_body(self) -> Tuple[Tuple[float, float, float], float, Tuple[float, float, float], Tuple[float, float, float]]:
        """굽이 강체: (원점 = 회전 중심, yaw, 충돌 상자의 원점 기준 위치, 충돌 상자 크기). 상자 윗면이 벨트 높이."""
        px, py = self.pivot_xy
        yaw = math.radians(self.out_heading_deg)
        d = np.array(self.corner_xy) - np.array((px, py))
        local = (float(d[0] * math.cos(yaw) + d[1] * math.sin(yaw)), float(-d[0] * math.sin(yaw) + d[1] * math.cos(yaw)), 0.0)
        z = self.belt_z - self.belt_thickness / 2.0
        return (px, py, z), self.out_heading_deg, local, (self.belt_width, self.belt_width, self.belt_thickness)

    def _strip(self, name: str, u0: float, u1: float, v0: float, v1: float, z0: float, z1: float) -> Box:
        cx, cy = self.world_xy((u0 + u1) / 2.0, (v0 + v1) / 2.0)
        return Box(name, (cx, cy, (z0 + z1) / 2.0), (abs(u1 - u0), abs(v1 - v0), z1 - z0), self.out_heading_deg)

    def belts(self) -> Dict[str, Tuple[Box, Tuple[float, float]]]:
        """굽이 뒤의 곧은 벨트 {이름: (충돌 상자, 표면 속도 xy)}. 굽이는 corner_body."""
        z0, z1, w = self.belt_z - self.belt_thickness, self.belt_z, self.half_width
        velocity = (self.belt_speed * self.out_dir[0], self.belt_speed * self.out_dir[1])
        return {EAST_BELT: (self._strip(EAST_BELT, 0.0, self.seam_u, -w, w, z0, z1), velocity),
                STAND_BELT: (self._strip(STAND_BELT, self.seam_u, self.end_u, -w, w, z0, z1), velocity)}

    def pickup_guides(self) -> List[Box]:
        """ARM #2 받침의 깔때기 · 평행 레일 · 멈춤판 (pickup_guide.py)."""
        from .pickup_guide import guide_boxes

        return guide_boxes("Stand", self.world_xy, self.out_heading_deg, self.stand_u,
                           rim_radius=self.drum_rim_radius, outer_t=self.rail_center - self.rail_thickness / 2.0,
                           half_width=self.half_width, belt_z=self.belt_z)

    def rails(self) -> List[Box]:
        """레일 충돌체: 굽이 바깥 두 면, 굽이 안쪽 기둥, 굽이 뒤 양쪽, 끝 막음판."""
        c, h, w = self.rail_center, self.rail_thickness / 2.0, self.half_width
        z0, z1 = self.belt_z + 0.01, self.belt_z + 0.01 + self.rail_height
        zc = (z0 + z1) / 2.0
        corner, i, o = np.array(self.corner_xy), np.array(self.in_dir), np.array(self.out_dir)
        far = corner + c * i                    # 들어오는 방향 쪽 바깥 면 (굽이 뒤 방향으로 뻗음)
        back = corner - c * o                   # 나가는 방향 반대쪽 바깥 면 (들어오는 방향으로 뻗음)
        post = self.corner_post
        px, py = self.pivot_xy
        out = [Box("CornerOuterFar", (float(far[0]), float(far[1]), zc), (self.belt_width, self.rail_thickness, z1 - z0), _heading(o)),
               Box("CornerOuterBack", (float(back[0]), float(back[1]), zc), (self.belt_width, self.rail_thickness, z1 - z0), _heading(i)),
               Box("CornerPost", (px, py, zc), (post, post, z1 - z0), _heading(o)),
               *self._side_rails("EastLeft", "left", c - h, c + h, z0, z1),
               *self._side_rails("EastRight", "right", -c - h, -c + h, z0, z1),
               self._strip("EndBar", self.end_u, self.end_u + self.rail_thickness, -w, w, z0, self.belt_z + self.end_bar_height)]
        return out

    def _side_rails(self, name: str, side: str, v0: float, v1: float, z0: float, z1: float) -> List[Box]:
        """굽이 뒤 한쪽 레일 (rail_gaps 의 그쪽 구간을 비운 조각들)."""
        out, start = [], 0.0
        for a, b in sorted((a, b) for s, a, b in self.rail_gaps if s == side):
            if a > start + 1e-6:
                out.append(self._strip(name if not out else f"{name}_{len(out)}", start, a, v0, v1, z0, z1))
            start = max(start, b)
        if self.end_u > start + 1e-6:
            out.append(self._strip(name if not out else f"{name}_{len(out)}", start, self.end_u, v0, v1, z0, z1))
        return out

    def belt_pieces(self, name: str) -> List[Tuple[float, float]]:
        """굽이 뒤 벨트 하나의 충돌 상자를 belt_gaps 로 나눈 조각들: 벨트 상자 중심에서 u 방향으로 잰 [(앞, 뒤), ...]."""
        box, _ = self.belts()[name]
        half = box.size[0] / 2.0
        center_u, _ = self.uv(box.center[:2])
        pieces, start = [], -half
        for a, b in sorted((u0 - center_u, u1 - center_u) for belt, u0, u1 in self.belt_gaps if belt == name):
            if a > start + 1e-6:
                pieces.append((start, min(a, half)))
            start = max(start, b)
        if half > start + 1e-6:
            pieces.append((start, half))
        return pieces

    # ------------------------------------------------------------------ 드럼 위치
    def in_corner(self, xy, slack: float = 0.05) -> bool:
        d = np.asarray(xy, float)[:2] - np.array(self.corner_xy)
        o, i = np.array(self.out_dir), np.array(self.in_dir)
        return abs(float(d @ o)) <= self.half_width + slack and abs(float(d @ i)) <= self.half_width + slack

    def on_straight(self, xy, slack: float = 0.25) -> bool:
        u, v = self.uv(xy)
        return -slack <= u <= self.end_u + slack and abs(v) <= self.rail_inner - self.drum_rim_radius + slack

    def contains(self, xy, slack: float = 0.25) -> bool:
        """드럼 중심이 굽이나 굽이 뒤 벨트 위에 있는지 (벨트 밖으로 밀려난 드럼을 찾을 때)."""
        return self.in_corner(xy, slack) or self.on_straight(xy, slack)


def tunnel_prim_path(bypass: DiverterSpec, config_path: Optional[Path] = None) -> str:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["tunnel"]
    return f"{bypass.line_prim_path}/{cfg['prim_name']}"


def load_tunnel(bypass: DiverterSpec, config_path: Optional[Path] = None,
                facility_config_path: Optional[Path] = None) -> TunnelSpec:
    """첫 분기점(우회 터널로 빠지는 분기)의 spec 과 설정으로 터널 형상을 만듭니다."""
    if bypass.route != BYPASS:
        raise ValueError(f"우회 터널은 첫 분기({BYPASS!r}) 뒤에 붙습니다: {bypass.route!r}")
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["tunnel"]
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    waypoints = [np.array(p, float) for p in fac["conveyors"][cfg["tunnel_key"]]["waypoints_xy"]]
    if len(waypoints) < 3:
        raise ValueError(f"{cfg['tunnel_key']}.waypoints_xy 에는 [분기점, 굽이, 굽이 뒤 점, ...] 이 있어야 합니다")
    corner = waypoints[1]
    in_dir, out_dir = _unit(corner - waypoints[0]), _unit(waypoints[2] - corner)
    if abs(float(in_dir @ out_dir)) > 1e-6:
        raise ValueError("굽이는 직각만 됩니다 (waypoints_xy 의 둘째 점에서 꺾이는 각)")
    if float(in_dir @ np.array(bypass.branch_dir)) < 0.999:
        raise ValueError("굽이로 들어오는 방향이 첫 분기 벨트 방향과 다릅니다")
    turn = float(in_dir[0] * out_dir[1] - in_dir[1] * out_dir[0])
    cell = fac["enclosures"][cfg["cell_key"]]
    stand = np.array(cell["bypass_handoff_xy"], float)
    gate = fac["gates"][cfg["shutter_key"]]
    shutter = np.array(gate["center_xy"], float)
    shutter_cfg = cfg.get("shutter") or {}
    spec = TunnelSpec(
        prim_path=f"{bypass.line_prim_path}/{cfg['prim_name']}",
        branch_prim_path=bypass.prim_path,
        corner_xy=(float(corner[0]), float(corner[1])),
        in_dir=(float(in_dir[0]), float(in_dir[1])),
        out_dir=(float(out_dir[0]), float(out_dir[1])),
        turn_sign=1.0 if turn > 0.0 else -1.0,
        stand_xy=(float(stand[0]), float(stand[1])),
        shutter_xy=(float(shutter[0]), float(shutter[1])),
        shutter_path=str(gate["prim_path"]),
        shutter_height=float(gate["height_m"]),
        shutter_speed=float(gate.get("slide_speed_mps", 0.8)),
        shutter_open_before=float(shutter_cfg.get("open_before_m", 1.6)),
        shutter_close_after=float(shutter_cfg.get("close_after_m", 0.6)),
        belt_z=bypass.belt_z, belt_width=bypass.belt_width, belt_speed=bypass.belt_speed,
        belt_thickness=bypass.belt_thickness, rail_inset=bypass.rail_inset, rail_thickness=bypass.rail_thickness,
        rail_height=bypass.rail_height, friction_belt_static=bypass.friction_belt_static,
        friction_belt_dynamic=bypass.friction_belt_dynamic, friction_guide=bypass.friction_guide,
        drum_rim_radius=bypass.drum_rim_radius,
        corner_post=float(cfg["corner_post_m"]),
        stand_belt_before=float(cfg["stand_belt_before_m"]),
        end_overrun=float(cfg["end_overrun_m"]),
        end_bar_height=float(cfg["end_bar_height_m"]),
        stop_time=float(cfg["stop_time_s"]),
        start_time=float(cfg["start_time_s"]),
        restart_delay=float(cfg["restart_delay_s"]),
        hold_gap=float(cfg["hold_gap_m"]),
        occupied_radius=float(cfg["occupied_radius_m"]),
        takeaway_after=float(cfg["takeaway_after_s"]),
        stand_beam_height=float(cfg.get("stand_beam_height_m", 0.0)),
        beam_debounce=float(bypass.beam_debounce),
        drum_body_radius=float(bypass.drum_body_radius),
    )
    # 첫 분기 벨트의 끝이 굽이 모듈 입구와 맞아야 합니다 (diverter.yaml 의 branch_end_before_waypoint_m = 벨트 폭)
    end = np.array(bypass.junction_xy) + (bypass.half_width + bypass.branch_length) * np.array(bypass.branch_dir)
    if float(np.linalg.norm(end - np.array(spec.corner_entry_xy))) > 1e-6:
        raise ValueError(f"첫 분기 벨트 끝 {tuple(end.round(3))} 이 굽이 모듈 입구 {spec.corner_entry_xy} 와 다릅니다 "
                         "(diverter.yaml 의 branch_end_before_waypoint_m 을 벨트 폭으로 두세요)")
    _, v_stand = spec.uv(spec.stand_xy)
    _, v_shutter = spec.uv(spec.shutter_xy)
    if abs(v_stand) > 1e-6 or abs(v_shutter) > 1e-6:
        raise ValueError("받침과 셔터는 굽이 뒤 벨트의 축 위에 있어야 합니다")
    if not (0.0 < spec.shutter_u < spec.seam_u - spec.drum_rim_radius):
        raise ValueError("셔터는 굽이와 받침 벨트 사이에 있어야 합니다")
    if spec.hold_u <= spec.drum_rim_radius or spec.stand_belt_before < 2.0 * spec.drum_rim_radius:
        raise ValueError("받침 벨트가 드럼 하나를 받기에 짧거나, 굽이 뒤 벨트가 붙잡을 자리 없이 짧습니다")
    if min(spec.stop_time, spec.start_time) <= 0.0 or spec.restart_delay < 0.0 or spec.takeaway_after < 0.0:
        raise ValueError("tunnel: stop_time_s, start_time_s > 0, restart_delay_s, takeaway_after_s >= 0")
    if spec.end_overrun < spec.drum_rim_radius + spec.stop_lead + 0.01:
        raise ValueError("tunnel.end_overrun_m 이 짧아 받침에 서는 드럼이 막음판에 닿습니다")
    if spec.stand_beam_height > 0.0:
        if not (spec.seam_u < spec.stand_beam_u < spec.end_u):
            raise ValueError("받침 정지 빔이 받침 벨트 밖에 놓입니다 (stop_time_s, stand_belt_before_m 확인)")
        if spec.stand_beam_height <= spec.rail_height + 0.02 or spec.stand_beam_height >= RING1_BOTTOM_M:
            raise ValueError("tunnel.stand_beam_height_m 은 레일보다 높고 드럼 아래 보강 링(0.27 m)보다 낮아야 합니다")
    return spec


class TunnelController:
    """매 물리 스텝 update() 에 터널 위 드럼들의 (xy, z) 를 넣으면 벨트 속도 비율(0 ~ 1)과 셔터 열림(0 ~ 1)을 정합니다.

      받침 벨트    받침 정지 빔(stand_blocked)이 가려지면 stop_time 동안 줄여 세우고 (드럼 중심이 받침 중심에 멈춤),
                   빔이 풀린 뒤 restart_delay 가 지나면 다시 돌립니다 (ARM #1 의 끝 구간과 같은 방식).
                   빔 값을 주지 않으면 드럼 위치로: 중심이 받침 중심에서 stop_lead 앞에 오면 세우고, 받침 반경
                   (occupied_radius) 안에 드럼이 없어진 뒤 restart_delay 가 지나면 다시 돌립니다.
      붙잡기       받침 벨트가 서 있는 동안 다른 드럼이 hold_u 에 오면 동쪽 벨트 · 굽이 · 분기 벨트를 함께 세웁니다.
                   받침 벨트가 다시 돌면 풉니다. 단, 첫 분기 입구를 지나는 중인 드럼이 있으면(mouth_busy) 분기 벨트는
                   그 드럼이 입구를 벗어날 때까지 돕니다 (분기 입구에 드럼이 걸쳐 본선을 막지 않게).
      셔터         드럼의 앞면이 셔터 open_before 앞에 오면 열고, 모든 드럼의 뒷면이 close_after 를 지나면 닫습니다.
    """

    def __init__(self, spec: TunnelSpec):
        self.spec = spec
        self.factor: Dict[str, float] = {BRANCH_BELT: 1.0, CORNER_BELT: 1.0, EAST_BELT: 1.0, STAND_BELT: 1.0}
        self.stand_stop = False
        self.hold = False
        self.shutter = 0.0                       # 셔터 열림 (0 = 닫힘, 1 = 다 열림)
        self.shutter_wanted = False
        self.holding_since: Optional[float] = None   # 받침 벨트가 완전히 선 시각
        self.stops = 0                           # 받침에 드럼을 세운 횟수
        self.holds = 0                           # 뒤 드럼을 붙잡은 횟수
        self.held_s = 0.0                        # 붙잡고 있던 시간의 합
        self.branch_kept = 0                     # 붙잡는 동안 분기 입구의 드럼 때문에 분기 벨트를 돌린 횟수
        self._release_at: Optional[float] = None
        self._branch_kept = False
        self.beam = BeamGate(STAND_BEAM, spec.beam_debounce)     # 받침 정지 빔 (update 에 stand_blocked 를 줄 때)

    def _ramp(self, name: str, run: bool, dt: float) -> None:
        f = self.factor[name]
        self.factor[name] = min(1.0, f + dt / self.spec.start_time) if run else max(0.0, f - dt / self.spec.stop_time)

    def update(self, t: float, dt: float, drums: Sequence[Tuple[Tuple[float, float], float]],
               mouth_busy: bool = False, stand_blocked: Optional[bool] = None) -> Dict[str, float]:
        """stand_blocked 를 주면 (받침 정지 빔 값) ARM #1 끝 구간처럼 빔으로 받침 벨트를 세웁니다: 빔이 가려지면 세우고,
        풀리면 restart_delay 뒤 다시 돌립니다. None 이면 드럼 위치(받침 중심 stop_lead 앞 / occupied_radius)로 세웁니다."""
        sp = self.spec
        dt = max(0.0, float(dt))
        sx, sy = sp.stand_xy
        occupied, arrived, waiting_behind = False, False, False
        for xy, z in drums:
            u, v = sp.uv(xy)
            near = math.hypot(xy[0] - sx, xy[1] - sy) <= sp.occupied_radius
            occupied = occupied or near
            on_lane = abs(v) <= sp.half_width
            if on_lane and z < sp.belt_z + 0.08 and sp.seam_u <= u <= sp.end_u and u >= sp.stand_u - sp.stop_lead:
                arrived = True
            if on_lane and not near and sp.hold_u <= u < sp.stand_u - sp.occupied_radius:
                waiting_behind = True
        self.shutter_wanted = self._shutter_needed(drums)
        # 받침 벨트
        if stand_blocked is not None:
            event = self.beam.update(t, stand_blocked)
            if event == "blocked" and not self.stand_stop:
                self.stand_stop = True
                self.stops += 1
                self._release_at = None
            if self.stand_stop:
                if self.beam.occupied:
                    self._release_at = None
                elif self._release_at is None:
                    self._release_at = float(t) + sp.restart_delay
                elif t >= self._release_at - 1e-9:
                    self.stand_stop, self._release_at = False, None
        else:
            if arrived and not self.stand_stop:
                self.stand_stop = True
                self.stops += 1
                self._release_at = None
            if self.stand_stop:
                if occupied:
                    self._release_at = None
                elif self._release_at is None:
                    self._release_at = float(t) + sp.restart_delay
                elif t >= self._release_at - 1e-9:
                    self.stand_stop, self._release_at = False, None
        # 붙잡기
        hold = self.stand_stop and (waiting_behind or self.hold)
        if hold and not self.hold:
            self.holds += 1
        self.hold = hold
        if hold:
            self.held_s += dt
        keep_branch = hold and mouth_busy
        if keep_branch and not self._branch_kept:
            self.branch_kept += 1
        self._branch_kept = keep_branch
        was_stopped = self.factor[STAND_BELT] <= 0.0
        self._ramp(STAND_BELT, not self.stand_stop, dt)
        for name in (EAST_BELT, CORNER_BELT):
            self._ramp(name, not hold, dt)
        self._ramp(BRANCH_BELT, not hold or mouth_busy, dt)
        if self.factor[STAND_BELT] <= 0.0 and not was_stopped:
            self.holding_since = float(t)
        elif self.factor[STAND_BELT] > 0.0:
            self.holding_since = None
        rate = sp.shutter_speed / sp.shutter_height * dt
        self.shutter = min(1.0, self.shutter + rate) if self.shutter_wanted else max(0.0, self.shutter - rate)
        return dict(self.factor)

    def _shutter_needed(self, drums) -> bool:
        """셔터를 지나는 중인 드럼이 있는지: 앞면이 open_before 안에 들어왔고 뒷면이 close_after 를 아직 안 지남."""
        sp = self.spec
        for xy, _ in drums:
            u, v = sp.uv(xy)
            if abs(v) > sp.half_width or u < -sp.drum_rim_radius:
                continue
            if u + sp.drum_rim_radius >= sp.shutter_u - sp.shutter_open_before and u - sp.drum_rim_radius <= sp.shutter_u + sp.shutter_close_after:
                return True
        return False

    def summary(self) -> Dict:
        return dict(stand_stops=self.stops, stand_beam_passes=self.beam.passed, holds=self.holds, held_s=round(self.held_s, 2),
                    branch_kept=self.branch_kept,
                    speeds={k: round(v, 3) for k, v in self.factor.items()}, shutter=round(self.shutter, 3))
