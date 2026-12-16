"""덮개 · 볼트 체결: 설정, 치수, 볼트 러너의 토크 감지 정지 (pxr · Isaac Sim 없이 import).

스테이지에 만드는 쪽은 lid_seal_usd.py, 재생 중에 ARM #2 (덮개) · ARM #3 (볼트)를 움직이는 쪽은 lid_seal_runtime.LidSealer.

  load_seal()        config/seal.yaml + 시설 설정 (덮개 받침) + flange_closure.json (오버팩 · 덮개 · 볼트 치수)
  SealSpec           높이 계산: 받침에 놓인 덮개, 본체에 앉은 덮개, 볼트 머리, 소켓이 서는 높이
  bolt_world_xy()    본체 중심 · 회전각으로 볼트 8 개의 자리
  TorqueStop         볼트 러너를 언제 느리게 돌리고 언제 끌지 (doosan_p3020/sim/flange_bolt_check.py 의 --stop torque 와 같음)
  plan_swing()       ARM #3 이 크게 도는 길: 핫셀 벽 안쪽 면에서 wall_margin 을 지키는 관절 경유점 (numpy 만 씀)
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import yaml

from .diverter import FACILITY_CONFIG

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "seal.yaml"
FLANGE_DIR = SCENE_DIR / "assets" / "overpack_320l_flange"
CLOSURE = FLANGE_DIR / "flange_closure.json"
BODY_USD = FLANGE_DIR / "Overpack320L_FlangeBody.usda"
LID_USD = FLANGE_DIR / "Overpack320L_FlangeLid.usda"
BOLT_USD = FLANGE_DIR / "M16_Bolt.usda"
BOLT_BODY = "factory_bolt_loose"                    # 볼트 에셋 안의 강체 prim
P3020_DIR = SCENE_DIR.parent / "doosan_p3020"
THREADS = ("coarse", "factory")
COARSE_PITCH_M = 0.004                              # flange_closure/coarse_thread.py 의 PITCH_MM
# tools/build_flange_bolt_overpack.py 의 덮개 단면 (flange_closure.json 에 없는 값)
LID_PAN_BELOW_SEAT_M = 0.022                        # 덮개 판 밑면 (자리 면 아래)
LID_SKIRT_THICKNESS_M = 0.006                       # 센터링 스커트 두께 (SPIGOT_T)


@dataclass(frozen=True)
class SealSpec:
    enabled: bool
    robot_path: str
    seal_path: str
    robot_base: Tuple[float, float, float]
    pedestal_radius: float
    pedestal_from_z: float
    stop_b: float
    stop_clear: float
    stop_settle: float
    park_azimuth_deg: float
    park_radius: float
    park_tcp_z: float
    swing: float
    lid_stand_path: str
    lid_stand_hide: Tuple[str, ...]
    lid_stand_xy: Tuple[float, float]
    lid_stand_top_z: float
    lid_rest_radius: float
    lid_settle: float
    lid_transfer: float
    lid_seat_tolerance: float
    lid_max_attempts: int
    lid_regrasp_tilt_deg: float
    simplify_sealed: bool
    weld_lid_on: bool
    lid_stage_yaw_deg: float
    lid_stack_count: int
    lid_correct: bool                       # ARM #2 가 덮은 자리가 허용치 밖이면 다시 집거나 대역이 바로잡음 (False: 그대로 진행)
    look: bool                              # ARM #3 손목 카메라로 볼트 자리를 찍어 구함 (False: PhysX 자세)
    look_height: float                      # 찍을 때 렌즈 높이 (덮개 자리 면 위)
    look_settle: float
    look_resolution: Tuple[int, int]
    look_min_found: int
    thread: str
    order: Tuple[int, ...]
    rpm: float
    torque: float
    slow_rpm: float
    engage_torque: float
    engage: float
    preload: float
    approach_above_head: float
    clear_above_collar: float
    bolt_timeout: float
    stop_level: float
    stop_final: float
    stop_free: float
    depth_slow: float
    depth_stop: float
    stop_turns: float
    seated_within: float
    seated_below: float
    give_up: float
    dims: Dict                                       # flange_closure.json
    # ARM #3 이 도는 길의 벽 여유: 핫셀 벽 안쪽 면 (x0, y0, x1, y1), 링크 축에서 벽까지 지킬 거리, 접은 자세의 공구 반지름
    wall_inner: Tuple[float, float, float, float] = (-1.0e9, -1.0e9, 1.0e9, 1.0e9)
    wall_margin: float = 0.30
    tuck_radius: float = 0.35

    # ------------------------------------------------------------------ 치수 (m)
    @property
    def bolt_count(self) -> int:
        return int(self.dims["bolt_count"])

    @property
    def pitch(self) -> float:
        return COARSE_PITCH_M if self.thread == "coarse" else float(self.dims["thread"]["pitch"])

    @property
    def seat_turns(self) -> float:
        """풀린 높이에서 체결 높이까지 볼트가 도는 바퀴 (coarse 4.25, factory 8.5)."""
        return float(self.dims["bolt"]["travel"]) / self.pitch

    @property
    def lid_mass(self) -> float:
        """ARM #2 가 드는 무게: 덮개 + 꽂힌 볼트."""
        return float(self.dims["lid"]["mass_kg"]) + self.bolt_count * float(self.dims["bolt"]["simulation_mass_kg"])

    @property
    def collar_top(self) -> float:
        """덮개 자리 면에서 칼라 윗면까지."""
        return float(self.dims["lid"]["grapple"]["top_local_z"])

    @property
    def stand_lid_z(self) -> float:
        """받침에 놓인 덮개의 자리 면 높이: 판 밑면(자리 아래 22 mm)이 받침 윗면에 앉습니다."""
        return self.lid_stand_top_z + LID_PAN_BELOW_SEAT_M

    @property
    def kept_head_local_z(self) -> float:
        """덮개에 붙들린 볼트의 머리 윗면 높이 (덮개 자리 면 기준). 캡티브 볼트: 끝이 자리 면 위 1 mm 에 오도록 들어 올린 채
        덮개에 고정되어 있어 (lid_seal_usd 의 Keepers), 덮개를 덮을 때 본체에 닿지 않습니다. 풀린 높이(loose)보다
        암나사 입구 깊이(pilot_length) + 1 mm 높습니다. 나사 관절을 켜면 풀린 높이로 내려갑니다."""
        bolt = self.dims["bolt"]
        return (float(self.dims["lid"]["carried_bolt"]["origin_local_z"]) + float(bolt["travel"])
                + float(bolt["pilot_length"]) + 0.001)

    def kept_head_z(self, body_z: float) -> float:
        """덮개를 덮은 뒤 (나사 관절을 켜기 전) 볼트 머리 윗면 높이."""
        return self.seat_z(body_z) + self.kept_head_local_z

    def stack_lid_z(self, slot: int) -> float:
        """받침에 쌓인 덮개의 자리 면 높이: slot 0 이 맨 아래, 한 장마다 stack_pitch (판 밑면이 아래 덮개의 칼라 윗면에 앉음)."""
        return self.stand_lid_z + int(slot) * float(self.dims["lid"]["stack_pitch"])

    @property
    def bolt_step_deg(self) -> float:
        """볼트 · 암나사 구멍 사이 각 (8 개면 45 도): 덮개는 이 각만큼 돌려도 같은 자리입니다."""
        return 360.0 / self.bolt_count

    @property
    def first_bolt_deg(self) -> float:
        """본체 · 덮개 좌표에서 0 번 구멍의 방위."""
        x, y = self.dims["bolt_xy"][0]
        return math.degrees(math.atan2(float(y), float(x)))

    def bolt_phase_deg(self, yaw_rad: float) -> float:
        """z 축으로 yaw 돌아 있는 본체(덮개)의 구멍(볼트) 방위를 한 칸(bolt_step_deg) 안으로 접은 값."""
        return (math.degrees(float(yaw_rad)) + self.first_bolt_deg) % self.bolt_step_deg

    @property
    def stand_bolt_z(self) -> float:
        """받침에 놓인 덮개에 붙들린 볼트의 원점(머리 윗면) 높이."""
        return self.stand_lid_z + self.kept_head_local_z

    def seat_z(self, body_z: float) -> float:
        return float(body_z) + float(self.dims["seat_z"])

    def loose_head_z(self, body_z: float) -> float:
        """덮개를 덮은 뒤 볼트 머리 윗면: 볼트 끝이 암나사 입구에 얹힌 높이."""
        return float(body_z) + float(self.dims["bolt"]["loose_head_top_z"])

    def seated_head_z(self, body_z: float) -> float:
        return float(body_z) + float(self.dims["bolt"]["seated_head_top_z"])

    def approach_z(self, body_z: float) -> float:
        """소켓 입구가 볼트 위에서 멈추는 높이."""
        return self.loose_head_z(body_z) + self.approach_above_head

    def transit_z(self, body_z: float) -> float:
        """볼트 사이를 건너가는 높이: 덮개 칼라를 넘습니다."""
        return max(self.approach_z(body_z), self.seat_z(body_z) + self.collar_top + self.clear_above_collar)

    def stop_xy(self, load_xy, out_dir) -> Tuple[float, float]:
        """체결 정지 지점: 적재 지점에서 출구 방향으로 stop_b."""
        return (float(load_xy[0]) + self.stop_b * float(out_dir[0]), float(load_xy[1]) + self.stop_b * float(out_dir[1]))

    def work_z(self, body_z: float, pocket_depth: float) -> float:
        """다 조였을 때 소켓 입구 높이: 소켓 안쪽 바닥이 머리에 닿고 스프링이 preload 만큼 눌린 채."""
        return self.seated_head_z(body_z) - float(pocket_depth) - self.preload

    def drum_blocks_lid(self, body_z: float, floor: float, drum_height: float, drum_z: float, offset: float,
                        tilt_deg: float) -> Optional[str]:
        """오버팩 안의 드럼이 덮개에 걸리면 그 이유, 덮을 수 있으면 None.

        위에서 놓은 드럼(cell.drop_release)이나 벽에 기댄 드럼은 윗 테두리가 올라옵니다. 스커트 끝보다 낮으면 어디에 서 있든
        덮이고, 그보다 높으면 스커트 안쪽에 들어와 있고 덮개 판 밑면보다 낮아야 합니다.
        body_z 본체 밑면, floor 안쪽 바닥 두께, drum_z 드럼 밑면 중심 높이, offset 본체 중심에서 드럼 중심까지 (m).
        """
        limits = self.drum_block_limits()
        below = self.seat_z(body_z) - self.drum_top(drum_z, drum_height, tilt_deg)
        if below >= limits["skirt_tip_below_seat_m"]:
            return None
        if below < limits["pan_below_seat_m"]:
            return (f"드럼 윗 테두리가 덮개 판에 닿음 (바닥에서 {(float(drum_z) - float(body_z) - float(floor)) * 1000.0:+.0f} mm, "
                    f"기울기 {abs(float(tilt_deg)):.1f} 도)")
        if float(offset) + limits["band_radius_m"] > limits["skirt_clear_radius_m"]:
            return f"드럼 윗 테두리가 덮개 스커트에 걸림 (중심에서 {float(offset) * 1000.0:.0f} mm, 기울기 {abs(float(tilt_deg)):.1f} 도)"
        return None

    def drum_top(self, drum_z: float, drum_height: float, tilt_deg: float) -> float:
        """드럼 윗 테두리의 가장 높은 곳 (칼라 = 200L 드럼 윗부분의 반지름으로 기운 만큼 올라옴)."""
        tilt = math.radians(abs(float(tilt_deg)))
        band = float(self.dims["lid"]["grapple"]["band_apex_radius"])
        return float(drum_z) + float(drum_height) * math.cos(tilt) + band * math.sin(tilt)

    def drum_block_limits(self) -> Dict[str, float]:
        """drum_blocks_lid 의 수치 (ROS 2 제어면 arm2 노드가 같은 규칙으로 판단: layout 의 repack.lid.drum_block).
        skirt_tip_below_seat_m 자리 면 아래로 이만큼보다 낮으면 어디에 서 있든 덮임, pan_below_seat_m 이보다 높으면 덮개 판에 닿음,
        그 사이면 드럼 중심 거리 + band_radius_m 이 skirt_clear_radius_m 안이어야 스커트 안에 듦."""
        lid = self.dims["lid"]
        return dict(skirt_tip_below_seat_m=float(lid["skirt"]["tip_below_seat"]) + 0.002,
                    pan_below_seat_m=LID_PAN_BELOW_SEAT_M + 0.004,
                    skirt_clear_radius_m=float(lid["skirt"]["tip_radius"]) - LID_SKIRT_THICKNESS_M - 0.003,
                    band_radius_m=float(lid["grapple"]["band_apex_radius"]))

    def park_xyz(self) -> Tuple[float, float, float]:
        a = math.radians(self.park_azimuth_deg)
        return (self.robot_base[0] + self.park_radius * math.cos(a), self.robot_base[1] + self.park_radius * math.sin(a),
                self.park_tcp_z)


def bolt_world_xy(spec: SealSpec, center_xy: Sequence[float], yaw_rad: float) -> List[Tuple[float, float]]:
    """본체(또는 덮개) 중심과 z 축 회전각으로 볼트 자리 (세계 좌표)."""
    c, s = math.cos(float(yaw_rad)), math.sin(float(yaw_rad))
    return [(float(center_xy[0]) + c * x - s * y, float(center_xy[1]) + s * x + c * y) for x, y in spec.dims["bolt_xy"]]


def yaw_of(rotation) -> float:
    """(qx, qy, qz, qw) 의 z 축 회전각 (rad)."""
    qx, qy, qz, qw = (float(v) for v in rotation)
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def load_seal(config_path: Optional[Path] = None, facility_config_path: Optional[Path] = None,
              closure_path: Optional[Path] = None) -> SealSpec:
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))["seal"]
    fac = yaml.safe_load(Path(facility_config_path or FACILITY_CONFIG).read_text(encoding="utf-8"))
    dims = json.loads(Path(closure_path or CLOSURE).read_text(encoding="utf-8"))
    cell = fac["enclosures"]["overpack_hot_cell"]
    for path in (cfg["robot_path"], cfg["seal_path"], cfg["lid_stand_path"]):
        if not str(path).startswith("/") or "//" in str(path):
            raise ValueError(f"seal: prim 경로가 아닙니다: {path!r}")
    if "grapple" not in dims["lid"] or "carried_bolt" not in dims["lid"]:
        raise ValueError(f"{CLOSURE} 에 덮개의 칼라 · 실린 볼트 치수가 없습니다: scene/tools/build_flange_bolt_overpack.py 로 다시 만드세요")
    order = tuple(int(k) for k in cfg["order"])
    if sorted(order) != sorted(set(order)) or not all(0 <= k < int(dims["bolt_count"]) for k in order):
        raise ValueError(f"seal.order 는 0 ~ {int(dims['bolt_count']) - 1} 의 볼트 번호를 한 번씩 적습니다: {order}")
    park, look = cfg["park"], cfg.get("bolt_camera") or {}
    rect = [float(v) for v in cell["rect_xy"]]                       # 벽 중심선. 벽은 이 선에 두께 반씩 걸쳐 섬 (facility_builder)
    half = float(cell.get("wall_thickness_m", fac.get("facility", {}).get("hotcell_wall_thickness_m", 0.60))) / 2.0
    spec = SealSpec(
        enabled=bool(cfg.get("enabled", True)), robot_path=str(cfg["robot_path"]), seal_path=str(cfg["seal_path"]),
        robot_base=tuple(float(v) for v in cfg["robot_base_xyz"]), pedestal_radius=float(cfg["pedestal_radius_m"]),
        pedestal_from_z=float(cfg.get("pedestal_from_z_m", 0.0)), stop_b=float(cfg["stop_b_m"]),
        stop_clear=float(cfg.get("stop_clear_m", 0.15)), stop_settle=float(cfg.get("stop_settle_s", 0.6)),
        park_azimuth_deg=float(park["azimuth_deg"]), park_radius=float(park["radius_m"]), park_tcp_z=float(park["tcp_z_m"]),
        swing=float(cfg["swing_s"]), lid_stand_path=str(cfg["lid_stand_path"]),
        lid_stand_hide=tuple(str(v) for v in cfg.get("lid_stand_hide", [])),
        lid_stand_xy=tuple(float(v) for v in cell["lid_magazine_xy"]), lid_stand_top_z=float(cell["lid_stand_top_z_m"]),
        lid_rest_radius=float(cfg["lid_rest_radius_m"]), lid_settle=float(cfg["lid_settle_s"]),
        lid_transfer=float(cfg["lid_transfer_s"]), lid_seat_tolerance=float(cfg["lid_seat_tolerance_m"]),
        lid_max_attempts=int(cfg.get("lid_max_attempts", 3)), lid_regrasp_tilt_deg=float(cfg.get("lid_regrasp_tilt_deg", 3.0)),
        simplify_sealed=bool(cfg.get("simplify_sealed", True)), weld_lid_on=bool(cfg.get("weld_lid_on", True)),
        lid_stage_yaw_deg=float(cfg.get("lid_stage_yaw_deg", 0.0)), lid_stack_count=max(1, int(cfg.get("lid_stack_count", 1))),
        lid_correct=bool(cfg.get("lid_correct", False)), look=bool(look.get("enabled", False)),
        look_height=float(look.get("height_m", 0.80)), look_settle=float(look.get("settle_s", 0.6)),
        look_resolution=tuple(int(v) for v in look.get("resolution", (1280, 800))), look_min_found=int(look.get("min_found", 4)),
        thread=str(cfg["thread"]), order=order, rpm=float(cfg["rpm"]), torque=float(cfg["torque_nm"]),
        slow_rpm=float(cfg["slow_rpm"]), engage_torque=float(cfg["engage_torque_nm"]), engage=float(cfg["engage_s"]),
        preload=float(cfg["preload_m"]), approach_above_head=float(cfg["approach_above_head_m"]),
        clear_above_collar=float(cfg["clear_above_collar_m"]), bolt_timeout=float(cfg["bolt_timeout_s"]),
        stop_level=float(cfg["stop_level"]), stop_final=float(cfg["stop_final"]), stop_free=float(cfg["stop_free"]),
        depth_slow=float(cfg["depth_slow_m"]), depth_stop=float(cfg["depth_stop_m"]), stop_turns=float(cfg["stop_turns"]),
        seated_within=float(cfg["seated_within_m"]), seated_below=float(cfg["seated_below_m"]), give_up=float(cfg["give_up_s"]),
        dims=dims,
        wall_inner=(rect[0] + half, rect[1] + half, rect[2] - half, rect[3] - half),
        wall_margin=float(cfg.get("wall_margin_m", 0.30)), tuck_radius=float(park.get("tuck_radius_m", 0.35)))
    if spec.thread not in THREADS:
        raise ValueError(f"seal.thread 는 {' | '.join(THREADS)} 입니다: {spec.thread!r}")
    if len(spec.robot_base) != 3 or min(spec.rpm, spec.torque, spec.slow_rpm, spec.swing, spec.bolt_timeout, spec.give_up) <= 0.0:
        raise ValueError("seal: robot_base_xyz 는 값 세 개, 속도 · 토크 · 시간은 0 보다 커야 합니다")
    if spec.stop_b <= 0.0 or spec.stop_clear <= 0.0 or spec.lid_max_attempts < 1:
        raise ValueError("seal: stop_b_m · stop_clear_m 은 0 보다 크고 lid_max_attempts 는 1 이상이어야 합니다")
    if spec.look and (spec.look_height < 0.65 or len(spec.look_resolution) != 2 or not 3 <= spec.look_min_found <= spec.bolt_count):
        raise ValueError("seal.bolt_camera: height_m 는 0.65 이상 (볼트 원이 다 보이는 높이), min_found 는 3 ~ 볼트 수")
    if not 0.0 < spec.stop_free < spec.stop_level < spec.stop_final < 1.0:
        raise ValueError("seal: 0 < stop_free < stop_level < stop_final < 1 이어야 합니다")
    if spec.stop_turns <= 1.0 or spec.seated_within < 0.0 or spec.seated_below < 0.0:
        raise ValueError("seal: stop_turns 는 1 보다 크고 (체결까지 필요한 바퀴의 배수) seated_within_m · seated_below_m 은 0 이상이어야 합니다")
    if spec.wall_margin < 0.0 or spec.tuck_radius <= 0.0:
        raise ValueError("seal: wall_margin_m 은 0 이상, park.tuck_radius_m 은 0 보다 커야 합니다")
    x0, y0, x1, y1 = spec.wall_inner
    if not (x0 < spec.robot_base[0] < x1 and y0 < spec.robot_base[1] < y1):
        raise ValueError(f"seal: ARM #3 받침 {spec.robot_base[:2]} 이 핫셀 벽 안쪽 {spec.wall_inner} 밖에 있습니다")
    # 덮개가 받침 기둥에 판 밑면으로 앉으려면 기둥이 스커트 안쪽보다 가늘어야 합니다
    if spec.lid_rest_radius >= float(dims["lid"]["skirt"]["tip_radius"]) - 0.01:
        raise ValueError("seal.lid_rest_radius_m 이 덮개 스커트 안쪽 반지름보다 작아야 합니다")
    return spec


# ---------------------------------------------------------------------- ARM #3 이 도는 길 (벽 여유)
def _joint_matrix(axis, angle: float):
    import numpy as np

    x, y, z = (float(v) for v in axis)
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    m = np.eye(4)
    m[:3, :3] = [[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                 [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                 [t * x * z - s * y, t * y * z + s * x, t * z * z + c]]
    return m


def arm_points(kin, base, q: Dict[str, float], per_link: int = 5):
    """링크 축 위의 점들 (세계 좌표, N x 3): 받침에서 관절 원점을 차례로 잇는 선분을 per_link 개씩 나눔.
    kin 은 doosan_p3020 의 Kinematics (chain: 이름, 종류, 부모, 원점 4x4, 축, 한계)."""
    import numpy as np

    base = np.asarray(base, dtype=float)
    m, joints = np.eye(4), [base.copy()]
    for name, kind, _, origin, axis, _ in kin.chain:
        m = m @ origin
        if kind in ("revolute", "continuous"):
            m = m @ _joint_matrix(axis, float(q.get(name, 0.0)))
        elif kind == "prismatic":
            shift = np.eye(4)
            shift[:3, 3] = np.asarray(axis, dtype=float) * float(q.get(name, 0.0))
            m = m @ shift
        joints.append(m[:3, 3] + base)
    out = [a + (b - a) * (i / per_link) for a, b in zip(joints[:-1], joints[1:]) for i in range(per_link)]
    return np.array(out + [joints[-1]])


def wall_clearance(points, inner: Sequence[float]) -> float:
    """점들이 벽 안쪽 면 (x0, y0, x1, y1)에서 떨어진 가장 작은 거리 (m). 벽을 넘은 점이 있으면 음수."""
    x0, y0, x1, y1 = (float(v) for v in inner)
    return float(min((points[:, 0] - x0).min(), (x1 - points[:, 0]).min(), (points[:, 1] - y0).min(), (y1 - points[:, 1]).min()))


def path_clearance(kin, base, q0: Dict[str, float], q1: Dict[str, float], inner: Sequence[float], samples: int = 24) -> float:
    """관절 보간 q0 -> q1 동안 링크 축의 가장 작은 벽 여유 (m)."""
    worst = float("inf")
    for i in range(samples + 1):
        s = i / samples
        q = {k: q0[k] + (q1[k] - q0[k]) * s for k in q0}
        worst = min(worst, wall_clearance(arm_points(kin, base, q), inner))
    return worst


def plan_swing(kin, base, q0: Dict[str, float], q1: Dict[str, float], inner: Sequence[float], margin: float,
               tuck_radius: float, tuck_z: float) -> Tuple[List[Dict[str, float]], float, str]:
    """q0 에서 q1 까지 크게 도는 길: 경유 관절각 목록 (마지막이 q1), 그 길의 가장 작은 벽 여유, 고른 방법.

    관절 보간은 J1 이 많이 돌 때 팔을 뻗은 채 옆 벽을 쓸고 지나갈 수 있습니다. 다음 순서로 벽 여유가 margin 이상인
    첫 길을 씁니다.
      direct     관절 보간 그대로
      tuck       공구를 받침 가까이 (tuck_radius, 높이 tuck_z) 접고 -> J1 만 돌리고 -> 목표로 펼침
      *_wrap     위 둘에서 J1 을 반대 방향(한 바퀴 차이)으로 돌림 (관절 한계 안일 때)
    모두 margin 에 못 미치면 여유가 가장 큰 길을 돌려줍니다 (부르는 쪽이 경고)."""
    import numpy as np

    base = np.asarray(base, dtype=float)
    lo, hi = kin.limits.get("joint_1", (-2.0 * math.pi, 2.0 * math.pi))

    def tucked(q: Dict[str, float], j1: float) -> Dict[str, float]:
        tcp = kin.fk(q)[:3, 3]
        azimuth = math.atan2(float(tcp[1]), float(tcp[0]))
        if math.hypot(float(tcp[0]), float(tcp[1])) < 1.0e-6:
            azimuth = j1
        target = np.array((tuck_radius * math.cos(azimuth), tuck_radius * math.sin(azimuth), float(tuck_z) - base[2]))
        out = kin.ik_down(target, joint_6=float(q.get("joint_6", 0.0)), seed=q)
        out["joint_1"] = j1 + ((out["joint_1"] - j1 + math.pi) % (2.0 * math.pi) - math.pi)   # 지금 J1 에서 가까운 쪽
        return out

    def legs_clearance(points: List[Dict[str, float]]) -> float:
        return min(path_clearance(kin, base, a, b, inner) for a, b in zip(points[:-1], points[1:]))

    goals = [("", q1)]
    for turn in (2.0 * math.pi, -2.0 * math.pi):
        j1 = q1["joint_1"] + turn
        if lo <= j1 <= hi:
            goals.append(("_wrap", dict(q1, joint_1=j1)))
    best: Optional[Tuple[List[Dict[str, float]], float, str]] = None
    for how in ("direct", "tuck"):
        for suffix, goal in goals:
            try:
                if how == "direct":
                    route = [q0, goal]
                else:
                    a = tucked(q0, q0["joint_1"])
                    b = tucked(goal, goal["joint_1"])
                    b["joint_1"] = goal["joint_1"] + ((b["joint_1"] - goal["joint_1"] + math.pi) % (2.0 * math.pi) - math.pi)
                    route = [q0, a, b, goal]
            except ValueError:
                continue
            gap = legs_clearance(route)
            if best is None or gap > best[1]:
                best = (route[1:], gap, how + suffix)
            if gap >= margin:
                return route[1:], gap, how + suffix
    if best is None:
        return [q1], path_clearance(kin, base, q0, q1, inner), "direct"
    return best


class TorqueStop:
    """볼트 하나를 조이는 동안 볼트 러너의 속도를 정합니다. 로봇이 아는 값만 씁니다.

    모터는 속도 - 토크 곡선(정지 토크에서 무부하 속도까지 직선)을 따르므로 스핀들 속도가 곧 토크입니다:
    토크 = 정지 토크 x (1 - 속도 / 무부하 속도). 공구는 정해진 높이에 서 있고 소켓은 머리에 얹혀 있으므로 슬라이드
    위치가 머리 높이입니다. 빠르게 돌리다가 토크가 stop_level 을 넘거나 머리가 자리 위 depth_slow 에 오면 느리게 돌리고,
    느린 속도에서 토크가 stop_final 을 넘어 이어지면 끕니다 (자리에서 먼 곳이면 한 번은 끼인 것으로 보고 다시 빠르게).
    늦어도 자리 아래 depth_stop 에서 끄고, 스핀들이 체결까지 필요한 바퀴 x stop_turns 를 돌면 끕니다 (소켓이 머리에 덜
    씌워지면 슬라이드가 머리를 따라가지 못해 깊이를 못 보고, 토크도 오르지 않아 다 들어간 볼트를 계속 돌림).

        stop = TorqueStop(spec, hz, seat_slide, set_motor)      # set_motor(rpm, torque)
        stop.start(step)                                        # 빠른 속도로 돌리기 시작
        if stop.update(step, spindle_speed, slide): ...         # True 면 모터를 끕니다 (호출한 쪽이)
    """

    def __init__(self, spec: SealSpec, hz: float, seat_slide: float, set_motor: Callable[[float, float], None]):
        self.spec, self.hz, self.seat_slide, self.set_motor = spec, float(hz), float(seat_slide), set_motor
        self.speed = spec.rpm * math.pi / 30.0
        self.slow_speed = spec.slow_rpm * math.pi / 30.0
        self.mode, self.since, self.up, self.high, self.low, self.jams = "fast", 0, False, 0, 0, 0
        self.torque = 0.0                           # 마지막으로 읽은 토크 (N m)
        self.depth = 0.0                            # 머리가 자리 위 (m)
        self.turned = 0.0                           # start 뒤 스핀들이 돈 바퀴 (엔코더)
        self.max_turns = spec.stop_turns * spec.seat_turns
        self.by = None                              # 끈 이유: "torque" | "depth" | "turns"

    def start(self, step: int) -> None:
        self.mode, self.since, self.up, self.high, self.low, self.jams, self.by = "fast", int(step), False, 0, 0, 0, None
        self.turned = 0.0
        self.set_motor(self.spec.rpm, self.spec.torque)

    def update(self, step: int, spindle_speed: float, slide: float) -> bool:
        spec, w = self.spec, abs(float(spindle_speed))
        self.depth = self.seat_slide - float(slide)
        self.turned += w / self.hz / (2.0 * math.pi)
        if self.turned >= self.max_turns:
            self.by = "turns"
            return True
        near = self.depth < spec.depth_slow
        if self.mode == "fast":
            self.torque = spec.torque * max(0.0, 1.0 - w / self.speed)
            self.up = self.up or w > 0.7 * self.speed or (step - self.since) / self.hz > 0.3      # 돌기 시작한 뒤부터 봄
            if (self.up and self.torque > spec.stop_level * spec.torque) or near:
                self.set_motor(spec.slow_rpm, spec.torque)
                self.mode, self.since, self.high, self.low = "slow", int(step), 0, 0
            return False
        self.torque = spec.torque * max(0.0, 1.0 - w / self.slow_speed)
        self.high = self.high + 1 if self.torque > spec.stop_final * spec.torque else 0
        self.low = self.low + 1 if self.torque < spec.stop_free * spec.torque else 0
        if self.depth < -spec.depth_stop:
            self.by = "depth"
            return True
        if self.high >= 2 and (near or self.jams):
            self.by = "torque"
            return True
        jam = self.high >= 2
        self.jams += int(jam)
        if (jam or self.low >= int(0.1 * self.hz)) and not near:    # 나사가 물리기 시작한 것이거나 끼인 것: 다시 빠르게
            self.set_motor(spec.rpm, spec.torque)
            self.mode, self.since, self.up = "fast", int(step), False
        return False


def bolt_seated(spec: SealSpec, head_error: Optional[float]) -> bool:
    """조인 뒤 볼트 머리 높이 차 (m, 머리 - 다 조인 높이, + 가 위) 로 체결을 판정합니다.

    위로는 seated_within 까지 (덜 들어감), 아래로는 seated_below 까지 (끝까지 들어감) 조인 것으로 봅니다. 나사 관절은
    체결 높이 4 mm 아래 (screw_joint.OVERTRAVEL_M) 에서 멈추므로, 깊이로 멈추지 못하고 더 돈 볼트는 그 높이에 있는
    다 들어간 볼트입니다 (± 로 보던 때는 이것을 못 잠갔다고 보고 다시 조였음).
    """
    return head_error is not None and -spec.seated_below <= float(head_error) <= spec.seated_within


WRIST_INDEX = 5                                     # J6


def chain_plan(fac, plan, q_now_deg, wrist_limits_deg=(-360.0, 360.0), drop_return: bool = False):
    """ARM #2 계획(facility_arm_controller.ArmTrajectoryPlan)을 지금 자세에서 이어 가게 고칩니다.

    계획기는 늘 대기 자세에서 시작해 대기 자세로 끝나는 계획을 줍니다. 드럼을 넣자마자 덮개를 덮으려면 그 사이에 대기 자세로
    돌아갔다 오지 않아야 하므로 (J1 이 160 도 갔다가 250 도 되돌아옴):
      - 첫 구간은 지금 자세(q_now_deg)에서 집는 자리 위로 바로 갑니다.
      - 손목(J6)은 한 바퀴(360 도) 단위로 같은 자세이므로, 지금 각도에서 가까운 쪽 바퀴를 계획 전체에 씁니다.
      - drop_return 이면 마지막 구간(대기 자세로 돌아감)을 뺍니다: 놓은 자리 위에서 끝나고, 다음 계획이 거기서 이어 갑니다.
    """
    import numpy as np

    segments = list(plan.segments)
    if len(segments) < 3:
        return plan
    q_now = np.asarray(q_now_deg, dtype=float)
    first, last, body = segments[0], segments[-1], segments[1:-1]
    low = min(float(s.joints_deg[:, WRIST_INDEX].min()) for s in body)
    high = max(float(s.joints_deg[:, WRIST_INDEX].max()) for s in body)
    turns = [k for k in (-1, 0, 1) if low + 360.0 * k >= wrist_limits_deg[0] and high + 360.0 * k <= wrist_limits_deg[1]] or [0]
    turn = min(turns, key=lambda k: abs(float(first.joints_deg[-1][WRIST_INDEX]) + 360.0 * k - float(q_now[WRIST_INDEX])))
    shift = np.zeros(6, dtype=float)
    shift[WRIST_INDEX] = 360.0 * turn
    if turn:
        seen = set()
        for seg in body:                            # 구간끼리 같은 배열을 나눠 쓰더라도 한 번만 옮깁니다
            if id(seg.joints_deg) not in seen:
                seen.add(id(seg.joints_deg))
                seg.joints_deg = seg.joints_deg + shift[None, :]
    segments[0] = fac._smoothstep_segment(first.name, q_now, first.joints_deg[-1] + shift, first.duration_sec, first.hook_target_m)
    if drop_return:
        segments = segments[:-1]
    else:
        segments[-1] = fac._smoothstep_segment(last.name, last.joints_deg[0] + shift, last.joints_deg[-1].copy(),
                                               last.duration_sec, last.hook_target_m)
    plan.segments = segments
    return plan


def lid_turn(hole_phase_deg: float, bolt_phase_deg: float, swing_deg: float, step_deg: float) -> Tuple[float, float]:
    """덮개를 옮기며 돌릴 각 (손목이 도는 각, 덮개가 세계 좌표에서 도는 각), 도.

    볼트와 암나사 구멍은 step_deg (8 개면 45 도)마다 되풀이되므로 덮개의 볼트가 **가장 가까운** 구멍에 오면 됩니다.
    ARM #2 가 받침에서 오버팩으로 swing_deg 만큼 돌면 (J1) 덮개도 함께 돕니다. 손목(J6)은 그 나머지만 돌립니다:
      손목 = (구멍 방위 - 볼트 방위 - swing) 을 +-step/2 안으로 접은 값     (가장 작게 도는 쪽, 8 개면 22.5 도 이하)
      덮개 = swing + 손목
    """
    wrist = (float(hole_phase_deg) - float(bolt_phase_deg) - float(swing_deg) + step_deg / 2.0) % step_deg - step_deg / 2.0
    return wrist, float(swing_deg) + wrist


def match_turn(hole_angles_deg: Sequence[float], bolt_angles_deg: Sequence[float], swing_deg: float,
               step_deg: float) -> Dict:
    """카메라가 찾은 암나사 구멍 방위들(오버팩 입구 원의 중심 기준)과 볼트 방위들(덮개 원의 중심 기준)을, 두 중심을 겹쳐 놓고
    맞춥니다: 볼트마다 가장 가까운 구멍을 짝지어, 모두가 제 구멍에 오는 가장 작은 손목 회전각을 구합니다.

      1. 구멍 · 볼트 방위를 한 칸(step_deg)으로 접어 평균한 값의 차로 대강의 각을 잡습니다 (lid_turn).
      2. 그 각만큼 돌린 볼트마다 가장 가까운 구멍을 찾아 남은 차이를 평균해 더합니다 (찾은 것 하나하나의 자리를 씀).
    돌려주는 것: wrist (손목이 도는 각), world (덮개가 도는 각 = swing + wrist), pairs (구멍과 짝지은 볼트 수),
    residual_deg (맞춘 뒤 남은 차이의 가장 큰 값: 구멍 · 볼트 간격이 고르지 않으면 커짐)."""
    holes, bolts = [float(a) for a in hole_angles_deg], [float(a) for a in bolt_angles_deg]
    if not holes or not bolts:
        raise ValueError("구멍 · 볼트 방위가 하나도 없습니다")
    count = 360.0 / step_deg

    def phase(angles):
        x = sum(math.cos(math.radians(a * count)) for a in angles)
        y = sum(math.sin(math.radians(a * count)) for a in angles)
        return math.degrees(math.atan2(y, x)) / count

    wrist, _ = lid_turn(phase(holes), phase(bolts), swing_deg, step_deg)

    def gaps(turn):
        """볼트마다 가장 가까운 구멍까지의 각. 그 볼트의 구멍을 카메라가 못 찾았으면 (반 칸 넘게 멂) 뺍니다."""
        out = []
        for b in bolts:
            at = b + float(swing_deg) + turn
            gap = min(((h - at + 180.0) % 360.0 - 180.0 for h in holes), key=abs)
            if abs(gap) < step_deg / 4.0:
                out.append(gap)
        return out

    near = gaps(wrist)
    if near:
        wrist += sum(near) / len(near)
        wrist = (wrist + step_deg / 2.0) % step_deg - step_deg / 2.0
    left = gaps(wrist)
    return dict(wrist=wrist, world=float(swing_deg) + wrist, pairs=len(left),
                residual_deg=max((abs(g) for g in left), default=0.0))
