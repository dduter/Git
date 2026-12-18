"""재포장 라인 실행부: 첫 분기 벨트 끝에서 드럼을 넘겨받아 굽이 · 핫셀 받침까지 보냅니다.

Isaac Sim 파이썬에서만 import 합니다. line_runtime.IntakeLineRuntime 이 스테이지에 우회 터널 prim 이 있으면 만듭니다.

    cell = RepackCell(stage, bypass_spec, notify=..., pose=...)
    cell.receive(drum, time)            # 첫 분기 벨트 끝에 닿은 드럼 (line_runtime 의 드럼 dict)
    cell.physics_step(time, dt, mouth_busy)    # 물리 스텝마다: 드럼 위치 -> 벨트 · 셔터
    cell.update(time)                   # 화면 프레임마다: 받침에 선 드럼 처리, 넘어지거나 벨트를 벗어난 드럼 정리
    cell.close()                        # 멈출 때: 벨트 속도 · 셔터를 처음대로

드럼은 처음부터 끝까지 동적 강체입니다 (벨트 표면 속도, 레일 · 그리퍼 갈고리 접촉으로만 움직임). 받침 벨트는 ARM #1 의
끝 구간처럼 받침 정지 빔이 끊기면 섭니다. ARM #2 는 받침의 드럼과 적재 지점의 오버팩을 위치 측정 커튼(drum_locator.py)으로
재서 그 자리로 집고 넣습니다. ARM #2 가 없으면 받침에 선 드럼은 takeaway_after_s 뒤에 대역이 치웁니다.

ROS 2 제어 (INTAKE_CONTROL 에 repack, ros_control.py): set_remote(link) 를 부르면 판단을 하지 않습니다.
    extra = cell.sense(time, mouth_busy)     # 물리 스텝마다 명령보다 먼저: 터널 드럼 (u, v, z, 받침까지), 받침 정지 빔,
                                             #   오버팩 팔레트 (a, b) -> beams 에 실어 conveyor 노드로
    cell.apply_remote(time, dt, tunnel, lane, stale, estop)   # 받은 벨트 · 셔터 · 이송대 · 문 명령을 구동기 한계 안에서 씀
    cell.update(time, jobs=...)              # 프레임마다: 받침 도착 · 오버팩 팔레트 일을 알리고 arm2 노드의 작업을 함
터널 벨트 · 셔터 · 받침 정지와 레인 벨트 · 이송대 · 출구 문은 conveyor 노드가, ARM #2 의 위치 측정 · 넣기 · 다시 시도 ·
위에서 놓기 · 대역은 arm2 노드가 정합니다.
덮개 · 볼트 체결 이 있으면 더해서:
  - 위치 측정 (locate_drum · locate_overpack) 은 재포장 상단 카메라로 먼저 잽니다 (찍는 동안 몇 프레임 걸림, 못 쓰면 측정 커튼).
    카메라가 본 기울기 · 상한 테두리 · 발자국 틈은 measured 의 camera 에 실어 보내고, arm2 노드가 pack 에 그대로 돌려줍니다.
  - ARM #2 의 덮개 (lid_seal_runtime): 덮을 때가 되면 units 의 lid_ready (넣은 드럼의 자세 포함) 를 알리고 arm2 노드의 lid
    (ARM #2 가 덮음), lid_stand_in (대역), straighten (넣은 드럼이 덮개에 걸려 대역이 바로 세움), lid_give_up (그만둠) 을 기다립니다. 덮은 결과는 arm2/events 의 lid_checked, 다 덮으면 units 의 lid_on (conveyor 노드가 내보냄).
  - 출구 벨트의 체결 정지 지점은 conveyor 노드가 seal_hold 로 세우고, Isaac Sim 의 seal 토픽 released 로 풉니다.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Sequence

from pxr import Usd

from . import bypass_tunnel as bt
from .bypass_tunnel_usd import set_shutter, set_tunnel_belt, shutter_leaf
from .diverter import DiverterSpec
from .diverter_usd import set_belt_speed
from .physx_output import set_changed
from . import rigid_park as park

TILT_LIMIT_DEG = 25.0
# 재포장 상단 카메라가 잰 드럼에서 arm2 노드에 보내고 pack 으로 돌려받는 값 (repack_camera_usd.RepackCamera.drum)
CAMERA_FIELDS = ("tool_yaw_deg", "hooks_on_damage", "place_shift", "margin_mm", "tight", "pick_lower", "leaning", "shifted",
                 "shift_mm")


def _plain(value):
    """JSON 에 실을 값 (numpy 값 · 튜플을 파이썬 값으로)."""
    if hasattr(value, "tolist"):
        value = value.tolist()
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    if value is None or isinstance(value, (bool, int, str)):
        return value
    try:
        return round(float(value), 5)
    except (TypeError, ValueError):
        return str(value)


class RepackCell:
    def __init__(self, stage, bypass: DiverterSpec, *, notify: Callable[[str], None], pose: Callable,
                 spec: Optional[bt.TunnelSpec] = None):
        self.stage, self.bypass, self.notify, self.pose = stage, bypass, notify, pose
        self.spec = spec or bt.load_tunnel(bypass)
        missing = [f"{self.spec.prim_path}/Belts/{name}" for name in bt.TUNNEL_BELTS
                   if not stage.GetPrimAtPath(f"{self.spec.prim_path}/Belts/{name}")]
        if missing:
            raise RuntimeError(f"스테이지에 {missing} 이 없습니다: USD 를 다시 만드세요 (intake_line.sh --rebuild)")
        self.controller = bt.TunnelController(self.spec)
        self.drums: List[Dict] = []                 # 터널 · 받침 위의 드럼
        self.records: List[Dict] = []               # 터널을 떠난 드럼 (받침에서 치움, 넘어짐, 벨트 벗어남)
        self.errors: List[str] = []
        self.max_tilt_deg = 0.0
        self.max_stand_error = 0.0
        self._written: Dict[str, float] = {}
        self._shutter_attr = shutter_leaf(stage, self.spec)
        self._shutter_closed = self._shutter_attr.Get() if self._shutter_attr is not None else None
        self._shutter_written: Optional[float] = None
        if self._shutter_attr is None:
            self.errors.append(f"셔터 {self.spec.shutter_path}/ShutterLeaf 가 없어 열고 닫지 않습니다")
        self._closed = False
        self._steps = 0
        # 받침 정지 빔 (tunnel.stand_beam_height_m > 0): ARM #1 의 끝 빔처럼 빔이 끊기면 받침 벨트를 세웁니다
        self._stand_beam: Optional[str] = None
        self._beams = None
        if self.spec.stand_beam() is not None:
            from .bypass_tunnel_usd import stand_beam_path

            if stage.GetPrimAtPath(stand_beam_path(self.spec)):
                from isaacsim.sensors.physx import _range_sensor

                self._beams = _range_sensor.acquire_lightbeam_sensor_interface()
                self._stand_beam = stand_beam_path(self.spec)
            else:
                self.errors.append("받침 정지 빔이 USD 에 없어 드럼 위치로 받침 벨트를 세웁니다 (intake_line.sh --rebuild)")
                notify("[intake] 경고: USD 에 받침 정지 빔이 없습니다 (intake_line.sh --rebuild). 드럼 위치로 받침 벨트를 세웁니다")
        self._write_belts({name: 1.0 for name in self.controller.factor})
        # ARM #2 오버팩 셀 (config/repack.yaml 의 cell): 켜져 있고 USD 에 ARM #2 가 있으면 받침의 드럼을 오버팩에 넣습니다
        from . import overpack_cell as oc

        self.cell: Optional["OverpackCell"] = None
        cell = oc.load_cell()
        if cell.enabled and stage.GetPrimAtPath(cell.robot_path):
            self.cell = OverpackCell(stage, cell, self.spec, notify=notify, pose=pose)
        elif cell.enabled:
            notify("[intake] 경고: USD 에 ARM #2 가 없습니다 (intake_line.sh --rebuild). 받침의 드럼은 대역이 치웁니다")
        self.link = None                            # set_remote(): ROS 2 제어 (repack)
        self._applied: Dict[str, float] = {name: 1.0 for name in self.controller.factor}
        self._tunnel_cmd: Dict = dict(belts={}, shutter=None)
        self._shutter_now = 0.0
        self._remote_hold: Optional[float] = None

    def set_remote(self, link) -> None:
        """ROS 2 제어 (repack): 터널 · 레인은 conveyor 노드, ARM #2 는 arm2 노드의 명령을 따릅니다."""
        if self.cell is None:
            raise RuntimeError("ARM #2 오버팩 셀이 없어 재포장 라인을 ROS 2 로 돌릴 수 없습니다")
        self.link = link
        self.cell.set_remote(link)

    def _drum_event(self, event: str, index: int, time: float, **fields) -> None:
        if self.link is not None:
            self.link.publish_drum(event, index, time, **fields)

    def _holding(self) -> Optional[float]:
        return self._remote_hold if self.link is not None else self.controller.holding_since

    @property
    def busy(self) -> bool:
        return bool(self.drums) or (self.cell is not None and self.cell.busy)

    # ------------------------------------------------------------------ 받기
    def receive(self, drum: Dict, time: float) -> None:
        info = drum["info"]
        self.drums.append(dict(index=info.index, path=drum["path"], info=info, verdict=drum.get("verdict"),
                               reasons=list(drum.get("reasons") or []), received_at=round(time, 3), xy=drum["xy"],
                               z=drum["z"], tilt_deg=drum.get("tilt_deg", 0.0), stand_at=None, stand_error_m=None, stand_offset_m=None,
                               corner_in=None, corner_out=None, max_tilt_deg=0.0))

    # ------------------------------------------------------------------ 물리 스텝
    def _write_belts(self, factors: Dict[str, float]) -> None:
        for name, factor in factors.items():
            last = self._written.get(name)
            if last is not None and abs(factor - last) <= 1e-6:
                continue
            if name == bt.BRANCH_BELT:
                set_belt_speed(self.stage, self.bypass, name, factor)
            else:
                set_tunnel_belt(self.stage, self.spec, name, factor)
            self._written[name] = factor

    def _track(self, time: float) -> None:
        """터널 · 받침 위 드럼의 자세를 읽습니다 (물리 스텝마다)."""
        sp = self.spec
        for drum in self.drums:
            pose = self.pose(drum["path"])
            if pose is None:
                continue
            (x, y, z), (qx, qy, _, _) = pose
            drum["xy"], drum["z"] = (x, y), z
            drum["tilt_deg"] = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))
            if drum["stand_at"] is None:                # 받침에 서기 전 (벨트 위)
                drum["max_tilt_deg"] = max(drum["max_tilt_deg"], drum["tilt_deg"])
                self.max_tilt_deg = max(self.max_tilt_deg, drum["tilt_deg"])
            if sp.in_corner((x, y), slack=0.0):
                drum["corner_in"] = drum["corner_in"] or round(time, 3)
            elif drum["corner_in"] is not None and drum["corner_out"] is None and sp.uv((x, y))[0] > 0.0:
                drum["corner_out"] = round(time, 3)

    def _stand_blocked(self) -> Optional[bool]:
        if self._stand_beam is None:
            return None
        hits = self._beams.get_beam_hit_data(self._stand_beam)
        return bool(len(hits) and hits.any())

    def _write_shutter(self, opening: float) -> None:
        if self._shutter_attr is not None and (self._shutter_written is None or abs(opening - self._shutter_written) > 1e-4):
            set_shutter(self.stage, self.spec, self._shutter_attr, self._shutter_closed, opening)
            self._shutter_written = opening

    # ------------------------------------------------------------------ ROS 2 제어 (repack)
    def sense(self, time: float, mouth_busy: bool) -> Dict:
        """물리 스텝마다 명령보다 먼저: conveyor 노드에 보낼 터널 · 레인 센서 값 (beams 의 tunnel, lane)."""
        if self._closed:
            return {}
        self._steps += 1
        self._track(time)
        sp = self.spec
        drums = []
        for drum in self.drums:
            if drum["xy"] is None:
                continue
            u, v = sp.uv(drum["xy"])
            d = math.hypot(drum["xy"][0] - sp.stand_xy[0], drum["xy"][1] - sp.stand_xy[1])
            drums.append([round(u, 4), round(v, 4), round(float(drum["z"]), 4), round(d, 4)])
        return dict(tunnel=dict(drums=drums, stand_beam=self._stand_blocked(), mouth_busy=bool(mouth_busy)),
                    lane=dict(pallets=self.cell.sense()))

    def apply_remote(self, time: float, dt: float, tunnel: Optional[Dict], lane: Optional[Dict], stale: bool,
                     estop: bool) -> None:
        """받은 터널 · 레인 명령을 씁니다. 벨트는 가감속 시간보다, 셔터는 셔터 속도보다 빨리 바꾸지 않습니다."""
        if self._closed:
            return
        sp = self.spec
        dt = max(0.0, float(dt))
        if tunnel is not None:
            self._tunnel_cmd["belts"].update(tunnel.get("belts") or {})
            if tunnel.get("shutter") is not None:
                self._tunnel_cmd["shutter"] = float(tunnel["shutter"])
        for name, now in list(self._applied.items()):
            want = 0.0 if stale else float(self._tunnel_cmd["belts"].get(name, now))
            self._applied[name] = max(now - dt / sp.stop_time, min(now + dt / sp.start_time, want))
        self._write_belts(self._applied)
        if self._applied[bt.STAND_BELT] <= 0.0:
            if self._remote_hold is None:
                self._remote_hold = float(time)
        else:
            self._remote_hold = None
        want = self._tunnel_cmd["shutter"]
        if want is not None:                            # 명령이 끊겨도 셔터는 받은 쪽으로 (드럼 위로 닫지 않게)
            rate = sp.shutter_speed / sp.shutter_height * dt
            now = self._shutter_now
            self._shutter_now = min(want, now + rate) if want > now else max(want, now - rate)
            self._write_shutter(self._shutter_now)
        self.cell.apply_remote(time, dt, lane, stale, estop)

    # ------------------------------------------------------------------ 물리 스텝 (Isaac Sim 안의 제어기)
    def physics_step(self, time: float, dt: float, mouth_busy: bool) -> None:
        if self._closed:
            return
        self._steps += 1
        self._track(time)
        blocked = self._stand_blocked()
        factors = self.controller.update(time, dt, [(d["xy"], d["z"]) for d in self.drums if d["xy"] is not None], mouth_busy,
                                         stand_blocked=blocked)
        self._write_belts(factors)
        self._write_shutter(self.controller.shutter)
        if self.cell is not None:
            self.cell.physics_step(time, dt)

    # ------------------------------------------------------------------ 프레임
    def update(self, time: float, jobs: Sequence[Dict] = ()) -> None:
        """jobs: ROS 2 제어 (repack) 에서 받은 arm2 작업."""
        if self._closed:
            return
        sp = self.spec
        holding = self._holding()
        for drum in list(self.drums):
            if drum["xy"] is None:
                continue
            u, v = sp.uv(drum["xy"])
            if drum["stand_at"] is None and holding is not None and abs(v) <= sp.half_width and abs(u - sp.stand_u) < sp.occupied_radius:
                drum["stand_at"] = round(holding, 3)
                drum["stand_error_m"] = round(math.hypot(u - sp.stand_u, v), 4)
                drum["stand_offset_m"] = (round(u - sp.stand_u, 4), round(v, 4))      # (진행 방향, 왼쪽)
                self.max_stand_error = max(self.max_stand_error, drum["stand_error_m"])
                corner = ""
                if drum["corner_in"] is not None and drum["corner_out"] is not None:
                    corner = f", 굽이 {drum['corner_out'] - drum['corner_in']:.1f} s"
                self.notify(f"[intake] t={time:6.1f}s 터널: 드럼 #{drum['index']} 핫셀 받침에 정지 "
                            f"(진행 방향 {(u - sp.stand_u) * 1000.0:+.0f} mm, 옆 {v * 1000.0:+.0f} mm, "
                            f"터널 {time - drum['received_at']:.1f} s{corner}, "
                            f"최대 기울기 {drum['max_tilt_deg']:.1f} 도)")
                self._drum_event("at_stand", drum["index"], time, error_m=drum["stand_error_m"],
                                 offset_m=list(drum["stand_offset_m"]), mass_kg=float(drum["info"].mass_kg))
            lost = None
            if drum["stand_at"] is None:
                if drum["tilt_deg"] > TILT_LIMIT_DEG:
                    lost = f"넘어짐 ({drum['tilt_deg']:.0f} 도)"
                elif drum["z"] < sp.belt_z - 0.20 or not (sp.contains(drum["xy"]) or self._on_branch_end(drum["xy"])):
                    lost = "벨트를 벗어남"
            if lost is not None:
                self._leave(drum, time, lost=lost)
                continue
            if (self.cell is None and self.link is None and drum["stand_at"] is not None and sp.takeaway_after > 0.0
                    and time - drum["stand_at"] >= sp.takeaway_after):
                self._leave(drum, time, taken_by="stand_in")
        if self.cell is not None:
            waiting = next((d for d in self.drums if d["stand_at"] is not None), None)
            events = self.cell.update(time, self._steps, waiting, drums={d["index"]: d for d in self.drums}, jobs=jobs)
            by_index = {d["index"]: d for d in self.drums}
            for index in events["placed"]:                  # 오버팩에 넣은 드럼은 셀이 가져감 (prim 은 그대로)
                if index in by_index:
                    self._leave(by_index.pop(index), time, taken_by="arm2", remove=False)
            for index in events["stand_in_packed"]:         # ARM #2 대신 대역이 오버팩에 넣은 드럼 (prim 은 그대로)
                if index in by_index:
                    self._leave(by_index.pop(index), time, taken_by="stand_in_pack", remove=False)
            for index in events["give_up"]:
                if index in by_index:
                    self._leave(by_index.pop(index), time, taken_by="stand_in")
            for index, why in events["lost"]:
                if index in by_index:
                    self._leave(by_index.pop(index), time, lost=why)
                else:                                       # 오버팩에 든 채로 잃은 드럼 (셀이 prim 을 지움)
                    self.records.append(dict(index=index, left_at=round(time, 3), taken_by=None, lost=why, stand_at=None,
                                             corner_in=None, corner_out=None))

    def _on_branch_end(self, xy) -> bool:
        """첫 분기 벨트의 끝부분 (넘겨받은 직후 굽이에 다 올라서기 전)."""
        s, t = self.bypass.junction_st(xy)
        end = self.bypass.half_width + self.bypass.branch_length
        return abs(s) <= self.bypass.half_width and end - 1.0 <= t <= end + 0.3

    def _leave(self, drum: Dict, time: float, *, taken_by: Optional[str] = None, lost: Optional[str] = None,
               remove: bool = True) -> None:
        self.drums.remove(drum)
        record = dict(index=drum["index"], serial=drum["info"].serial, received_at=drum["received_at"],
                      corner_in=drum["corner_in"], corner_out=drum["corner_out"], stand_at=drum["stand_at"],
                      stand_error_m=drum["stand_error_m"], stand_offset_m=drum["stand_offset_m"],
                      max_tilt_deg=round(drum["max_tilt_deg"], 2),
                      left_at=round(time, 3), taken_by=taken_by, lost=lost, reasons=drum["reasons"])
        self.records.append(record)
        if taken_by in ("arm2", "stand_in_pack"):
            self._drum_event("packed", drum["index"], time, by=taken_by)
        else:
            self._drum_event("tunnel_left", drum["index"], time, taken_by=taken_by, lost=lost)
        if remove:                                      # 지우지 않고 바닥 아래로 (rigid_park: 재생 중에 prim 을 지우지 않음)
            park.stow(self.stage, drum["path"])
        if lost is not None:
            self.notify(f"[intake] t={time:6.1f}s 터널: 드럼 #{drum['index']} 이상: {lost} -> 치움")
        elif taken_by in ("arm2", "stand_in_pack"):
            pass                                            # 셀이 알림
        else:
            self.notify(f"[intake] t={time:6.1f}s 터널: 드럼 #{drum['index']} 받침에서 대역이 치움 "
                        f"(대기 {time - drum['stand_at']:.1f} s)")

    # ------------------------------------------------------------------ 끝
    def close(self) -> None:
        """벨트 속도와 셔터를 처음대로 돌립니다 (루트 레이어에 쓴 값이 다음 재생에 남지 않게)."""
        if self._closed:
            return
        self._closed = True
        try:
            if self.cell is not None:
                self.cell.close()
            self._written.clear()
            self._write_belts({name: 1.0 for name in self.controller.factor})
            if self._shutter_attr is not None and self._shutter_closed is not None:
                self._shutter_attr.Set(self._shutter_closed)
        except Exception as exc:
            self.errors.append(f"닫기: {exc!r}")

    def summary(self) -> Dict:
        stood = [r for r in self.records if r["stand_at"] is not None]
        corner = [r["corner_out"] - r["corner_in"] for r in self.records if r["corner_in"] is not None and r["corner_out"] is not None]
        return dict(
            enabled=True, received=len(self.records) + len(self.drums), in_tunnel=[d["index"] for d in self.drums],
            reached_stand=len(stood), taken_by_stand_in=sum(r["taken_by"] == "stand_in" for r in self.records),
            taken_by_arm2=sum(r["taken_by"] == "arm2" for r in self.records),
            packed_by_stand_in=sum(r["taken_by"] == "stand_in_pack" for r in self.records),
            cell=dict(enabled=False) if self.cell is None else self.cell.summary(),
            lost=[dict(index=r["index"], lost=r["lost"]) for r in self.records if r["lost"]],
            max_stand_error_m=round(self.max_stand_error, 4), max_tilt_deg=round(self.max_tilt_deg, 2),
            corner_s=dict(min=round(min(corner), 2), max=round(max(corner), 2)) if corner else None,
            controller=dict(remote=True, speeds={k: round(v, 3) for k, v in self._applied.items()},
                            shutter=round(self._shutter_now, 3)) if self.link is not None else self.controller.summary(),
            records=self.records, errors=self.errors)


# 위에서 놓을 때 키가 줄어든 드럼에 맞춰 더 내려가는 한도: 플랜지 오버팩에서 놓는 높이(cell.drop_height 0.15 m)의 갈고리 립은
# 테두리 위 41 mm (tests/test_lid_seal.py). 그 안에서 10 mm 를 남깁니다.
LOWER_AT_DROP_M = 0.030
# 윗면이 기운 (좌굴된) 드럼: 테두리를 수평으로 들면 몸통이 기울어 매달립니다. 갈고리를 오버팩 입구 위에 둔 채 놓으면 키가 줄어든
# 만큼 더 높은 곳(0.18 m)에서 기운 채 떨어져 모서리로 닿고 벽에 기댑니다 (실행에서 드럼 #6: 중심에서 50 mm, 2.4 도).
# 그래서 갈고리를 입구 안으로 내려 낮은 모서리가 바닥 바로 위에 올 때 놓습니다 (4 도 기운 드럼의 낮은 모서리가 밑면 중심보다 21 mm 낮음).
# 갈고리가 입구 안에 들어가므로 넣는 자리는 막대와 안벽의 틈 안에서만 옮깁니다 (플랜지 오버팩 12 mm 가운데 4 mm 남김).
LEAN_DROP_M = 0.040
LEAN_SHIFT_M = 0.008
LEAN_DROP_REASON = "윗면이 기운 드럼 (갈고리에서 놓여야 바로 섬)"

# ARM #2 대기 자세 (도): fanuc_m900ib700e/facility_arm_controller.py 의 plan_arm2_overpack · plan_arm2_lid_place 가 쓰는 값
ARM2_STANDBY_Q_DEG = (-160.0, -15.0, 15.0, 0.0, -30.0, 0.0)


class OverpackCell:
    """ARM #2 와 오버팩 팔레트 레인 (config/repack.yaml 의 cell). RepackCell 이 만들고 부릅니다.

    physics_step(time, dt)            물리 스텝마다: ARM #2 관절, 팔레트 위치 -> 레인 벨트 · 이송대 방향 · 출구 문
    update(time, steps, waiting)      프레임마다: 오버팩 팔레트 상태와 ARM #2 작업. waiting 은 받침에 선 드럼 (RepackCell 의 dict)
                                      돌려주는 값: {"placed": [번호], "stand_in_packed": [번호], "give_up": [번호],
                                      "lost": [(번호, 이유)]}. ARM #2 가 못 넣은 드럼은 지우지 않고 대역이 오버팩에 넣습니다
                                      (stand_in_packed).

    오버팩 팔레트(Units/Unit_NNN) 상태: infeed (들어오는 중) -> at_load (적재 지점에 섬: 팔레트 · 오버팩 kinematic,
      커튼으로 오버팩 중심을 잼) -> filled (드럼을 넣음: 드럼은 동적 그대로) -> outbound (팔레트 · 오버팩을 동적으로 되돌려
      출구로) -> docked (출구 도크) -> 치움

    위치 측정 (config/repack.yaml 의 locator): ARM #2 계획에는 커튼으로 잰 드럼 · 오버팩 중심만 씁니다. PhysX 자세는
    추정 오차(locator 기록의 error_mm)와 넣은 뒤 확인에만 씁니다. locator 가 꺼져 있으면 PhysX 자세로 집고 넣습니다.
    """

    def __init__(self, stage, cell, tunnel: bt.TunnelSpec, *, notify: Callable[[str], None], pose: Callable):
        from pxr import UsdPhysics

        from . import overpack_cell as oc
        from .overpack_cell_usd import DOOR_LEAVES, lane_path, units_path
        from .palletizer_usd import planner

        self.stage, self.cell, self.tunnel, self.notify, self.pose = stage, cell, tunnel, notify, pose
        # 이 USD 의 오버팩 종류 (--seal 이면 플랜지 볼트 체결형): 오버팩 치수 상수를 그 값으로 맞춥니다
        from . import overpack_kind

        kind = stage.GetPrimAtPath(cell.unit_class_path).GetAttribute(overpack_kind.ATTR) if stage.GetPrimAtPath(cell.unit_class_path) else None
        overpack_kind.select(kind.Get() if kind else None)
        self.planner = planner()                    # isaacsim/ 를 import 경로에 넣습니다
        from fanuc_m900ib700e import facility_arm_controller as fac

        self.oc, self.fac = oc, fac
        robot = stage.GetPrimAtPath(cell.robot_path)
        roots = [p.GetPath().pathString for p in Usd.PrimRange(robot) if p.HasAPI(UsdPhysics.ArticulationRootAPI)] if robot else []
        missing = [path for path in (f"{lane_path(cell)}/Belts/{name}" for name in oc.LANE_BELTS) if not stage.GetPrimAtPath(path)]
        if not roots or missing or not stage.GetPrimAtPath(cell.unit_class_path):
            raise RuntimeError(f"스테이지에 ARM #2 · 오버팩 레인이 없습니다 ({cell.robot_path}, {missing}): USD 를 다시 만드세요 "
                               "(intake_line.sh --rebuild)")
        self.root = roots[0]
        self.units_root = units_path(cell)
        # 위치 측정 커튼
        from .drum_locator import load_locators
        from .drum_locator_usd import locator_root

        stand_spec, overpack_spec = load_locators(tunnel, cell)
        self.locates: List[Dict] = []               # 측정 한 번마다
        self._locating: Dict[int, Dict] = {}        # 받침의 드럼 번호 -> {tries, next_at}
        self.stand_reader = self._reader(stage, locator_root(tunnel.prim_path), stand_spec, 1, notify)
        self.overpack_reader = self._reader(stage, locator_root(cell.cell_path), overpack_spec, 2, notify)
        for reader in (self.stand_reader, self.overpack_reader):     # 광선 센서는 잴 때만 켭니다 (ROS 2 제어면 set_remote 가 늘 켬)
            if reader is not None:
                reader.gate(True)
        self.executor = fac.ArmTaskExecutor("arm_2")
        self.lane = oc.PalletLaneController(cell)
        self.units: List[Dict] = []
        self.unit_count = 0
        self.job: Optional[Dict] = None
        self.attempts: Dict[int, int] = {}
        self.records: List[Dict] = []               # ARM #2 작업 한 바퀴마다
        self.shipped: List[Dict] = []               # 출구 도크에서 가져간 오버팩
        self.errors: List[str] = []
        self.failed: Optional[str] = None
        self.grasp_failures = 0
        self.dropped = 0
        self.stand_in_packed: List[Dict] = []       # ARM #2 대신 대역이 오버팩에 넣은 드럼
        self._handle = None
        self._init_tries = 0
        self._written: Dict[str, tuple] = {}
        self._door = []                             # (translate 속성, 닫힌 자리, 여는 방향, 거리)
        door = stage.GetPrimAtPath(cell.door_path)
        for leaf in DOOR_LEAVES:
            attr = door.GetChild(leaf).GetAttribute("xformOp:translate") if door and door.GetChild(leaf) else None
            if attr and attr.Get() is not None:
                closed = attr.Get()
                d = (closed[0] - cell.door_xy[0], closed[1] - cell.door_xy[1])
                n = math.hypot(*d) or 1.0
                self._door.append((attr, closed, (d[0] / n, d[1] / n), cell.door_width / 2.0))
        self._door_written: Optional[float] = None
        self._closed = False
        # 덮개 · 볼트 체결: USD 에 덮개 원형이 있으면 켭니다. 없으면 seal_stand_in 만큼 세워 두기만 합니다
        self.sealer = None
        if stage.GetPrimAtPath(f"{cell.unit_class_path}/Seal"):
            from .lid_seal import load_seal
            from .lid_seal_runtime import LidSealer

            self.sealer = LidSealer(stage, cell, load_seal(), self, notify=notify, pose=pose)
        # 재포장 공간 상단 RGB-D 카메라: USD 에 있으면 드럼 · 오버팩을 카메라로 추정하고, 안 되면 커튼으로
        self.eye = None
        self._eye_failed = set()                    # 카메라로 추정하지 못한 드럼 번호
        self._now = 0.0
        from . import repack_camera

        camera_cfg = repack_camera.load_config()
        if camera_cfg.enabled and stage.GetPrimAtPath(camera_cfg.root_path):
            try:
                from .repack_camera_usd import RepackCamera

                eye = RepackCamera(stage, camera_cfg, tunnel, cell, oc, notify=notify)
                self.eye = eye if eye.available else None
            except Exception as exc:
                self.errors.append(f"재포장 상단 카메라를 쓰지 못함: {exc!r}")
                notify(f"[intake] 경고: 재포장 상단 카메라를 쓰지 못합니다 ({exc!r}). 측정 커튼으로 집고 넣습니다")
        self._spawn_unit(cell.load_xy, 0.0)         # 처음 오버팩은 적재 지점에 놓고 시작합니다 (이송대는 선 채로)
        self.lane.start_holding(0.0)
        self.link = None                            # set_remote(): ROS 2 제어 (repack)
        self.forklift = None                        # 출구 도크의 봉인된 오버팩을 격리 저장으로 옮기는 지게차 (forklift_cell.ForkliftCell)
        self.estop = False
        self._next_state = 0.0
        self._locates: List[Dict] = []              # ROS 2 제어: 재는 중인 locate_drum · locate_overpack (카메라 · 커튼을 켜는 동안)
        from . import plan_worker

        self.plans = plan_worker.shared(notify)     # ARM #2 궤적 계획은 계산 전용 프로세스에서 (plan_worker.py)
        self._planning: Optional[Dict] = None       # 계산 중인 드럼 넣기 계획: 오면 _poll_plan 이 이어서 시작함

    def set_remote(self, link) -> None:
        """레인은 conveyor 노드의 명령(RemoteLane), ARM #2 는 arm2 노드의 작업만 따릅니다 (덮개가 있으면 덮개도)."""
        self.link = link
        self.lane = self.oc.RemoteLane(self.cell)
        if self.sealer is not None:                 # 출구 벨트의 체결 정지 지점 (conveyor 노드가 seal_hold 로 세움)
            self.lane.seal_b, self.lane.seal_clear = self.sealer.spec.stop_b, self.sealer.spec.stop_clear
        if self.sealer is None and self.eye is None:
            # 덮개 · 상단 카메라가 없는 라인: arm2 노드가 시킬 때 바로 재도록 광선을 늘 켜 둡니다. 있으면 잴 때만 켭니다 (화면 프레임 속도: 광선 90 개가 프레임마다
            # 5 ms 남짓). 켜는 동안은 locate 가 몇 프레임 늦게 답합니다
            for reader in (self.stand_reader, self.overpack_reader):
                if reader is not None:
                    reader.gate(False)

    def _event(self, data: Dict) -> None:
        if self.link is not None:
            self.link.publish("arm2/events", data)

    def _unit_event(self, event: str, unit: Dict, time: float, **fields) -> None:
        if self.link is not None:
            self.link.publish("units", dict(event=event, unit=unit["index"], t=round(time, 3), drum=unit.get("drum_index"),
                                            **fields))

    def _unit(self, index) -> Optional[Dict]:
        return None if index is None else next((u for u in self.units if u["index"] == int(index)), None)

    def sense(self) -> List[List[float]]:
        """ROS 2 제어: 오버팩 팔레트들의 레인 좌표 (a, b)."""
        out = []
        for unit in self.units:
            pose = self.pose(unit["pallet"])
            if pose is not None:
                unit["xy"], unit["z"] = (pose[0][0], pose[0][1]), pose[0][2]
            if unit["xy"] is not None:
                a, b = self.cell.ab(unit["xy"])
                out.append([round(a, 4), round(b, 4)])
        return out

    def apply_remote(self, time: float, dt: float, lane: Optional[Dict], stale: bool, estop: bool) -> None:
        if self._closed:
            return
        self.estop = bool(estop)
        self._drive(dt)
        if self.sealer is not None:                 # ARM #3 · 나사 관절 (볼트 체결은 bolts 를 넘겼으면 arm3 노드가 시킴)
            self.sealer.physics_step(time, dt)
        self.lane.apply(time, dt, lane, stale)
        self._write_lane()

    def _reader(self, stage, root: str, spec, seed: int, notify):
        if spec is None:
            return None
        from .drum_locator_usd import CurtainReader

        reader = CurtainReader(stage, root, spec, seed=seed)
        if not reader.available:
            self.errors.append(f"위치 측정 커튼 {root} 이 USD 에 없어 PhysX 자세를 씁니다 (intake_line.sh --rebuild)")
            notify(f"[intake] 경고: USD 에 위치 측정 커튼 {root} 이 없습니다 (intake_line.sh --rebuild). PhysX 자세로 집고 넣습니다")
            return None
        return reader

    # ------------------------------------------------------------------ 위치 측정
    def _measure(self, kind: str, index: int, time: float, reader, truth) -> Dict:
        """커튼으로 한 번 재고 기록합니다. truth = PhysX 자세 xy (오차 기록용)."""
        result = reader.measure()
        entry = dict(kind=kind, index=index, t=round(time, 3), **result.record(),
                     truth_xy=None if truth is None else [round(truth[0], 4), round(truth[1], 4)], error_mm=None)
        if result.xy is not None and truth is not None:
            entry["error_mm"] = round(math.hypot(result.xy[0] - truth[0], result.xy[1] - truth[1]) * 1000.0, 2)
        self.locates.append(entry)
        entry["_result"] = result
        return entry

    @staticmethod
    def _hits_text(entry: Dict) -> str:
        return "/".join(str(n) for n in entry["hits"].values())

    def _locate_drum(self, time: float, drum: Dict, events: Dict) -> Optional[Dict]:
        """받침에 선 드럼의 중심. 재는 중이거나(다시 잴 때까지) 포기했으면 None."""
        pose = self.pose(drum["path"])
        if pose is None:
            return None
        truth = (float(pose[0][0]), float(pose[0][1]))
        if self.eye is not None and drum["index"] not in self._eye_failed:
            if self.stand_reader is not None:
                self.stand_reader.ready(time)             # 카메라가 찍는 동안 커튼을 켜 둡니다 (아래 몸통 중심)
            self._now = time
            found = self.eye.drum(time, drum["index"], truth, self._curtain_mid if self.stand_reader is not None else None)
            if found is None:
                return None                               # 찍는 중
            if found:
                return found
            self._eye_failed.add(drum["index"])
        if self.stand_reader is None:
            return dict(xy=truth, source="physx", error_mm=None)
        if not self.stand_reader.ready(time):
            return None                                   # 커튼을 켜는 중
        spec = self.stand_reader.spec
        state = self._locating.setdefault(drum["index"], dict(tries=0, next_at=time))
        if time < state["next_at"]:
            return None
        state["tries"] += 1
        entry = self._measure("stand", drum["index"], time, self.stand_reader, truth)
        result = entry.pop("_result")
        if result.ok:
            self._locating.pop(drum["index"], None)
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{drum['index']} 받침 위치 측정 "
                        f"(맞은 광선 {self._hits_text(entry)}, 잔차 {entry['rms_mm']:.2f} mm) -> 추정 오차 {entry['error_mm']:.1f} mm")
            return dict(xy=result.xy, source="locator", error_mm=entry["error_mm"])
        if state["tries"] >= spec.max_attempts:
            # 찌그러진 드럼 등: 검증은 못 지났어도 맞춘 값으로 집습니다 (명목 자리에서 너무 멀면 PhysX 자세)
            self._locating.pop(drum["index"], None)
            xy, source = self._fallback_xy(result, spec, truth)
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{drum['index']} 받침 위치를 {spec.max_attempts} 번 검증하지 못함 "
                        f"({result.reason}) -> {'맞춘 값' if source == 'locator_unverified' else 'PhysX 자세'}로 집음")
            return dict(xy=xy, source=source, error_mm=round(math.hypot(xy[0] - truth[0], xy[1] - truth[1]) * 1000.0, 2))
        state["next_at"] = time + spec.retry_s
        self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{drum['index']} 받침 위치 측정 실패 ({result.reason}) "
                    f"-> {spec.retry_s:.1f} s 뒤 다시")
        return None

    def _curtain_mid(self):
        """상단 카메라가 드럼 윗부분이 기운 양을 볼 때 쓰는 값: 측정 커튼이 잰 아래 몸통의 중심 (커튼이 아직 안 켜졌으면 None)."""
        return self.stand_reader.measure() if self.stand_reader.ready(self._now) else None

    @staticmethod
    def _fallback_xy(result, spec, truth):
        """검증을 못 지난 측정의 맞춘 값 (명목 자리에서 max_offset 안일 때만). 없으면 PhysX 자세."""
        if result.xy is not None and math.hypot(result.xy[0] - spec.nominal_xy[0], result.xy[1] - spec.nominal_xy[1]) <= spec.max_offset:
            return tuple(float(v) for v in result.xy), "locator_unverified"
        return tuple(float(v) for v in truth), "physx_fallback"

    def _locate_overpack(self, time: float, unit: Dict) -> None:
        """적재 지점에 선 오버팩의 중심을 재서 unit["op_est"] 에 둡니다."""
        truth = unit["op_xy"]
        if self.eye is not None and not unit.get("eye_failed"):
            found = self.eye.overpack(time, unit["index"], truth)
            if found is None:
                return                                    # 찍는 중
            if found:
                unit["op_est"], unit["op_source"], unit["op_est_error_mm"] = tuple(found["xy"]), "camera", found["error_mm"]
                return
            unit["eye_failed"] = True
        if self.overpack_reader is None:
            unit["op_est"], unit["op_source"] = tuple(truth), "physx"
            return
        if time < unit["locate_next"] or not self.overpack_reader.ready(time):
            return                                        # 다시 잴 때를 기다리거나 커튼을 켜는 중
        spec = self.overpack_reader.spec
        unit["locate_tries"] += 1
        entry = self._measure("overpack", unit["index"], time, self.overpack_reader, truth)
        result = entry.pop("_result")
        if result.ok:
            unit["op_est"], unit["op_source"], unit["op_est_error_mm"] = result.xy, "locator", entry["error_mm"]
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} 위치 측정 "
                        f"(맞은 광선 {self._hits_text(entry)}, 잔차 {entry['rms_mm']:.2f} mm) -> 추정 오차 {entry['error_mm']:.1f} mm")
        elif unit["locate_tries"] >= spec.max_attempts:
            xy, source = self._fallback_xy(result, spec, truth)
            unit["op_est"], unit["op_source"] = xy, source
            unit["op_est_error_mm"] = round(math.hypot(xy[0] - truth[0], xy[1] - truth[1]) * 1000.0, 2)
            self.errors.append(f"오버팩 #{unit['index']} 위치를 검증하지 못해 {source} 를 씀 ({result.reason})")
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 경고: 오버팩 #{unit['index']} 위치를 {spec.max_attempts} 번 검증하지 못함 "
                        f"({result.reason}) -> {'맞춘 값' if source == 'locator_unverified' else 'PhysX 자세'}로 넣음")
        else:
            unit["locate_next"] = time + spec.retry_s
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} 위치 측정 실패 ({result.reason}) "
                        f"-> {spec.retry_s:.1f} s 뒤 다시")

    # ------------------------------------------------------------------ 오버팩 팔레트
    def _spawn_unit(self, xy, time: float) -> Dict:
        from pxr import Gf, Sdf, UsdGeom, UsdPhysics

        self.unit_count += 1
        path = f"{self.units_root}/Unit_{self.unit_count:03d}"
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            if not self.stage.GetPrimAtPath(self.units_root):
                UsdGeom.Scope.Define(self.stage, self.units_root)
            prim = self.stage.DefinePrim(path, "Xform")
            prim.GetReferences().AddInternalReference(Sdf.Path(self.cell.unit_class_path))
            xform = UsdGeom.Xformable(prim)
            xform.ClearXformOpOrder()
            xform.AddTranslateOp().Set(Gf.Vec3d(float(xy[0]), float(xy[1]), 0.002))
            # 재생 중 동적 스폰(INTAKE_PHYSX_FABRIC=on) 시에도 concrete Pallet prim 의 강체 스키마 알림이
            # usdrt.population / omni.physx.fabric 에 즉시 전달되도록 명시합니다.
            pallet_prim = self.stage.GetPrimAtPath(f"{path}/Pallet")
            if pallet_prim:
                UsdPhysics.RigidBodyAPI.Apply(pallet_prim).CreateRigidBodyEnabledAttr(True)
        unit = dict(index=self.unit_count, path=path, pallet=f"{path}/Pallet", body=f"{path}/Overpack/Body", state="infeed",
                    spawned_at=round(time, 3), xy=None, z=None, op_xy=None, op_est=None, op_source=None, op_est_error_mm=None,
                    locate_tries=0, locate_next=0.0, drum=None, drum_index=None, at_load=None,
                    filled_at=None, shipped_at=None, docked_at=None)
        self.units.append(unit)
        return unit

    def _forklift_takes(self, unit: Dict, time: float) -> bool:
        """도크에 선 오버팩을 지게차 (Forklift C) 가 격리 저장으로 옮기면 True (그 사이 이 셀은 그 팔레트를 건드리지 않음).
        지게차가 들면 레인에서 빼고 shipped 를 알립니다. 지게차가 없거나 못 쓰게 되면 False: 예전처럼 대역이 치움."""
        fk = self.forklift
        job = unit.get("forklift")
        if job is None:
            if fk is None or not fk.takes_overpacks():
                return False
            pose = self.pose(unit["pallet"])
            xy = (pose[0][0], pose[0][1]) if pose is not None else tuple(self.cell.exit_xy)
            job = unit["forklift"] = dict(index=unit["index"], drum_index=unit["drum_index"], path=unit["path"],
                                          pallet=unit["pallet"], drum=unit["drum"], dock_xy=[float(xy[0]), float(xy[1])])
            fk.request_overpack(job)
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} (드럼 #{unit['drum_index']}) "
                        f"-> 지게차를 기다림 (격리 저장)")
            return True
        if job.get("failed") and job.get("picked_at") is None:
            unit.pop("forklift", None)
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 지게차를 쓰지 못해 ({job['failed']}) 오버팩 #{unit['index']} 은 대역이 치웁니다")
            return False
        if job.get("picked_at") is not None:
            self.shipped.append(dict(unit=unit["index"], drum=unit["drum_index"], at_load=unit["at_load"],
                                     filled_at=unit["filled_at"], shipped_at=unit["shipped_at"], docked_at=unit["docked_at"],
                                     left_at=round(time, 3), by="forklift"))
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} (드럼 #{unit['drum_index']}) 지게차가 들고 감")
            self._unit_event("shipped", unit, time)
            self.units.remove(unit)                 # 묶음 prim 은 지게차가 옮김 (닫을 때 Units 째 지움)
        return True

    def _kinematic(self, path: str, on: bool) -> None:
        from pxr import UsdPhysics

        prim = self.stage.GetPrimAtPath(path)
        if prim:
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(bool(on))

    def _remove(self, path: str) -> None:
        """닫을 때만: 재생 중에는 지우지 않고 rigid_park.stow 로 바닥 아래에 둡니다."""
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            if self.stage.GetPrimAtPath(path):
                self.stage.RemovePrim(path)

    # ------------------------------------------------------------------ ARM #2 articulation
    def _initialize(self) -> None:
        import numpy as np
        from isaacsim.core.prims import SingleArticulation

        import gripper_rig as grig

        art = SingleArticulation(prim_path=self.root, name="intake_arm2")
        art.initialize()
        names = list(art.dof_names)
        index = {name: i for i, name in enumerate(names)}
        controller = art.get_articulation_controller()
        kp, kd = [np.array(x, float).reshape(-1) for x in controller.get_gains()]
        for joint in self.fac.ARM_JOINT_NAMES:
            kp[index[joint]], kd[index[joint]] = 1.0e8, 1.0e7
        controller.set_gains(kp, kd)
        self._handle = dict(art=art, controller=controller, names=names, model=grig.fanuc_asset.select([])[0],
                            hooks=[index[h] for h in self.fac.HOOK_JOINT_NAMES if h in index], previous=None)
        if self.eye is not None:
            # 상단 카메라를 쓰면 ARM #2 를 대기 자세에서 시작합니다: 0 자세의 팔이 적재 지점 위를 가려 첫 오버팩 입구를 못 봅니다.
            # 계획(plan_arm2_overpack)도 이 자세에서 시작하므로 첫 작업에서 팔이 튀지 않습니다.
            standby = np.array(ARM2_STANDBY_Q_DEG, dtype=float)
            self.executor.current_q_deg = standby.copy()
            full = np.array(self._handle["model"].full_positions(
                names, {n: math.radians(float(v)) for n, v in zip(self.fac.ARM_JOINT_NAMES, standby)}), dtype=float)
            for i in self._handle["hooks"]:
                full[i] = float(self.executor.current_hook_m)
            art.set_joint_positions(full)
            art.set_joint_velocities(np.zeros_like(full))
        self.notify(f"[intake] 오버팩 셀 준비: ARM #2 (관절 {len(names)} 개, 갈고리 {len(self._handle['hooks'])} 개)")

    def _drive(self, dt: float) -> None:
        handle = self._handle
        if handle is None:
            return
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction

        q_deg, hook, moving = self.executor.step(dt, estop_active=self.estop)
        full = np.array(handle["model"].full_positions(
            handle["names"], {n: math.radians(float(v)) for n, v in zip(self.fac.ARM_JOINT_NAMES, q_deg)}), dtype=float)
        for i in handle["hooks"]:
            full[i] = float(hook)
        velocity = np.zeros_like(full)
        if moving and handle["previous"] is not None and dt > 1e-5:
            velocity = (full - handle["previous"]) / float(dt)
            for i in handle["hooks"]:
                velocity[i] = 0.0
        handle["previous"] = full.copy()
        handle["controller"].apply_action(ArticulationAction(joint_positions=full, joint_velocities=velocity))

    # ------------------------------------------------------------------ 물리 스텝
    def physics_step(self, time: float, dt: float) -> None:
        if self._closed:
            return
        self._drive(dt)
        if self.sealer is not None:
            self.sealer.physics_step(time, dt)
        for unit in self.units:
            pose = self.pose(unit["pallet"])
            if pose is not None:
                unit["xy"], unit["z"] = (pose[0][0], pose[0][1]), pose[0][2]
        self.lane.update(time, dt, [u["xy"] for u in self.units if u["xy"] is not None])
        self._write_lane()

    def _write_lane(self) -> None:
        from .overpack_cell_usd import set_lane_belt

        oc = self.oc
        for name, direction in ((oc.LANE_IN, self.cell.in_dir), (oc.TRANSFER, self.lane.transfer_direction()),
                                (oc.LANE_EXIT, self.cell.out_dir)):
            value = (round(self.lane.factor[name], 6), direction)
            if self._written.get(name) != value:
                set_lane_belt(self.stage, self.cell, name, direction, self.lane.factor[name])
                self._written[name] = value
        if self._door and (self._door_written is None or abs(self.lane.door - self._door_written) > 1e-4):
            from pxr import Gf

            for attr, closed, direction, travel in self._door:
                f = self.lane.door * travel
                attr.Set(Gf.Vec3d(closed[0] + direction[0] * f, closed[1] + direction[1] * f, closed[2]))
            self._door_written = self.lane.door

    # ------------------------------------------------------------------ 프레임
    @property
    def busy(self) -> bool:
        return (self.job is not None or self._planning is not None or self.executor.is_busy
                or any(u["drum"] is not None for u in self.units))

    def ready_unit(self) -> Optional[Dict]:
        return next((u for u in self.units if u["state"] == "at_load" and u["drum"] is None and u["op_est"] is not None), None)

    def update(self, time: float, steps: int, waiting: Optional[Dict], drums: Optional[Dict[int, Dict]] = None,
               jobs: Sequence[Dict] = ()) -> Dict:
        """drums, jobs: ROS 2 제어 (repack) 에서 받침 · 터널의 드럼 {번호: dict} 과 arm2 노드의 작업."""
        events: Dict = dict(placed=[], stand_in_packed=[], give_up=[], lost=[])
        if self._closed:
            return events
        cell, lane = self.cell, self.lane
        # ---- 오버팩 팔레트
        for unit in list(self.units):
            if unit["xy"] is None:
                continue
            a, b = cell.ab(unit["xy"])
            if unit["z"] < cell.lane_z - 0.20:
                self.errors.append(f"오버팩 팔레트 #{unit['index']} 가 레인에서 떨어짐 ({unit['xy']})")
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 팔레트 #{unit['index']} 가 레인에서 떨어짐 -> 치움")
                self._drop_unit(unit, events, "오버팩 팔레트가 레인에서 떨어짐")
                continue
            if unit["state"] == "infeed" and lane.mode == self.oc.HOLD and abs(a) < 0.3 and abs(b) < 0.3:
                # 동적 강제 전환: 적재 지점에 선 팔레트와 오버팩을 kinematic 으로 고정 (드럼을 넣는 동안 밀리지 않게)
                self._kinematic(unit["pallet"], True)
                self._kinematic(unit["body"], True)
                body = self.pose(unit["body"])
                unit["op_xy"] = (body[0][0], body[0][1]) if body is not None else tuple(unit["xy"])
                unit["state"], unit["at_load"] = "at_load", round(time, 3)
                unit["locate_next"] = time + cell.settle            # 멈춘 뒤 잠깐 두고 커튼으로 잼
                off = math.hypot(unit["op_xy"][0] - cell.load_xy[0], unit["op_xy"][1] - cell.load_xy[1])
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 빈 오버팩 #{unit['index']} 적재 지점에 정지 "
                            f"(적재 지점에서 {off * 1000.0:.0f} mm) -> 팔레트 · 오버팩 kinematic")
                self._unit_event("at_load", unit, time, offset_m=round(off, 4))
            elif unit["state"] == "filled" and (
                    lane.mode == self.oc.OUT if self.link is not None else lane.can_ship and (
                        self.sealer.done(unit) if self.sealer is not None else time - unit["filled_at"] >= cell.seal_stand_in)):
                # 동적으로 되돌려 벨트가 실어 가게 합니다 (오버팩 -> 팔레트 순. 드럼은 처음부터 동적)
                # ROS 2 제어면 conveyor 노드가 이송대를 out 으로 바꾼 때
                self._kinematic(unit["body"], False)
                self._kinematic(unit["pallet"], False)
                lane.ship()
                unit["state"], unit["shipped_at"] = "outbound", round(time, 3)
                self._unit_event("outbound", unit, time)
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} (드럼 #{unit['drum_index']}) "
                            f"출구로 -> 팔레트 · 오버팩 동적")
            elif unit["state"] == "outbound" and lane.dock_since is not None and abs(b - cell.exit_b) < 0.3:
                unit["state"], unit["docked_at"] = "docked", round(lane.dock_since, 3)
                self._unit_event("docked", unit, time)
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} 출구 도크 도착 "
                            f"(도크에서 {(b - cell.exit_b) * 1000.0:+.0f} mm)")
            elif unit["state"] == "docked" and time - unit["docked_at"] >= cell.dock_dwell and self._forklift_takes(unit, time):
                continue                                # 지게차가 가져가는 중 (도크에 있는 동안 레인은 다음 오버팩을 내보내지 않음)
            elif unit["state"] == "docked" and time - unit["docked_at"] >= cell.dock_dwell:
                drum = self.pose(unit["drum"]) if unit["drum"] else None
                inside = None
                if drum is not None and unit["xy"] is not None:
                    body = self.pose(unit["body"])
                    if body is not None:
                        inside = round(math.hypot(drum[0][0] - body[0][0], drum[0][1] - body[0][1]), 4)
                self.shipped.append(dict(unit=unit["index"], drum=unit["drum_index"], at_load=unit["at_load"],
                                         filled_at=unit["filled_at"], shipped_at=unit["shipped_at"], docked_at=unit["docked_at"],
                                         left_at=round(time, 3), drum_offset_at_dock_m=inside))
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 오버팩 #{unit['index']} (드럼 #{unit['drum_index']}) "
                            f"지게차가 가져감 (대역)")
                self._unit_event("shipped", unit, time)
                if unit["drum"]:                            # 지우지 않고 바닥 아래로 (kinematic · 충돌 끔, 닫을 때 지움)
                    park.stow(self.stage, unit["drum"])
                park.stow(self.stage, unit["path"])
                self.units.remove(unit)
        # 적재 지점에 선 빈 오버팩의 중심을 잽니다 (물리 스텝이 몇 번 지나 광선 값이 나온 뒤). ROS 2 제어면 arm2 노드가 시킴
        if steps >= 5 and self.link is None:
            for unit in self.units:
                if unit["state"] == "at_load" and unit["op_est"] is None:
                    self._locate_overpack(time, unit)
        # 다음 빈 오버팩: 들어오는 중인 것이 없고 적재 지점이 차 있으면 레인 시작에 하나 올립니다 (벨트 끝에서 기다림)
        if not any(u["state"] == "infeed" for u in self.units) and any(u["state"] in ("at_load", "filled") for u in self.units):
            unit = self._spawn_unit(cell.spawn_xy, time)
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 빈 오버팩 #{unit['index']} 레인에 올림")
            self._unit_event("spawned", unit, time)
        if self.link is not None:                         # ROS 2 제어: arm2 노드의 작업만
            if self.eye is not None:
                self.eye.tick()
            for reader in (self.stand_reader, self.overpack_reader):
                if reader is not None:
                    reader.tick(time)
            if self.sealer is not None:                   # 덮개 (arm2 노드의 lid 를 기다림) · 볼트 체결 (ARM #3)
                self.sealer.update(time, steps)
                self._lid_news(time)
            self._remote_jobs(time, steps, drums or {}, jobs, events)
            return events
        if self.eye is not None:
            self.eye.tick()
        for reader in (self.stand_reader, self.overpack_reader):
            if reader is not None:
                reader.tick(time)
        if self.sealer is not None:                       # 덮개 (ARM #2 의 손이 비면 씀) · 볼트 체결 (ARM #3)
            self.sealer.update(time, steps)
        # ---- ARM #2
        if self.failed is not None:                       # ARM #2 를 못 쓰면 대역이 오버팩에 넣음 (빈 오버팩이 서면)
            unit = self.ready_unit()
            if waiting is not None and waiting["stand_at"] is not None and unit is not None:
                self._stand_in_pack(time, waiting["index"], waiting["path"], unit, events, "ARM #2 를 쓰지 못함")
            return events
        if self._handle is None:
            if steps < 5:
                return events
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.failed = f"ARM #2 articulation 을 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: ARM #2 를 쓰지 못합니다 ({exc!r}). 받침의 드럼은 대역이 오버팩에 넣습니다")
                return events
        if self._planning is not None:                    # 궤적을 계산하는 중 (계산 프로세스)
            self._poll_plan(time, events)
        elif self.job is not None:
            self._watch(time, events)
        elif self.sealer is not None and (self.sealer.arm_reserved or self.executor.is_busy):
            pass                                          # ARM #2 가 덮개를 옮기는 중 (또는 그 궤적을 계산하는 중)
        elif waiting is not None and waiting["stand_at"] is not None and time - waiting["stand_at"] >= cell.settle:
            unit = self.ready_unit()
            if unit is not None:
                found = self._locate_drum(time, waiting, events)
                if found is not None:
                    self._begin(time, waiting, unit, events, found)
        return events

    def _stand_in_pack(self, time: float, index: int, path: str, unit: Dict, events: Dict, why: str) -> None:
        """ARM #2 가 넣지 못한 드럼을 지우지 않고 대역이 오버팩 안(바닥 위, 똑바로)에 옮겨 넣습니다. 드럼은 동적 그대로."""
        from pxr import Gf, UsdPhysics

        prim = self.stage.GetPrimAtPath(path)
        if not prim:
            events["lost"].append((index, f"{why} (드럼 prim 이 없음)"))
            return
        pose = self.pose(path)
        yaw = 0.0
        if pose is not None:
            qx, qy, qz, qw = pose[1]
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        ox, oy = unit["op_xy"]
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            set_changed(prim.GetAttribute("xformOp:translate"), Gf.Vec3d(float(ox), float(oy), self.cell.floor_z + 0.005))
            prim.GetAttribute("xformOp:orient").Set(Gf.Quatd(math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0)))
            body = UsdPhysics.RigidBodyAPI(prim)
            set_changed(body.CreateVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))        # physx_output.set_changed 참고
            set_changed(body.CreateAngularVelocityAttr(), Gf.Vec3f(0.0, 0.0, 0.0))
        unit.update(drum=path, drum_index=index, state="filled", filled_at=round(time, 3), packed_by="stand_in")
        events["stand_in_packed"].append(index)
        self._unit_event("filled", unit, time, by="stand_in")
        self.stand_in_packed.append(dict(index=index, unit=unit["index"], t=round(time, 3), why=why))
        self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{index}: {why} -> 대역이 오버팩 #{unit['index']} 에 넣음")

    def _drop_unit(self, unit: Dict, events: Dict, why: str) -> None:
        self._unit_event("dropped", unit, 0.0, why=why)
        if unit["drum"]:
            events["lost"].append((unit["drum_index"], why))
            park.stow(self.stage, unit["drum"])
        park.stow(self.stage, unit["path"])
        self.units.remove(unit)

    def _begin(self, time: float, drum: Dict, unit: Dict, events: Dict, found: Dict, drop: object = "auto",
               job_id=None) -> None:
        """drop: 위에서 놓는 이유 (None = 바닥까지). "auto" 면 _drop_reason 으로 정합니다 (ROS 2 제어면 arm2 노드가 줌)."""
        info = drum["info"]
        pose = self.pose(drum["path"])
        if pose is None:
            self._event(dict(job=job_id, op="pack", index=info.index, t=round(time, 3), outcome="rejected",
                             detail="드럼 자세를 읽지 못함"))
            return
        if drop == "auto":
            drop = self._drop_reason(found, unit)
        # 상단 카메라가 본 드럼이 명목보다 낮으면 (좌굴: 40 ~ 65 mm) 그만큼 낮춰 잡습니다. 놓을 때는 갈고리가 오버팩 입구 위에
        # 남는 범위(LOWER_AT_DROP_M)까지만 낮춥니다 (바닥까지 내려 놓을 때는 그대로 다 낮춤: 공구가 입구 가운데에 있음)
        lower = float(found.get("pick_lower") or 0.0)
        drop_height = self.cell.drop_height if drop else 0.0
        release_floor = self.oc.OVERPACK_FLOOR_M + (drop_height - min(lower, LOWER_AT_DROP_M) if drop else -lower)
        shift = found.get("place_shift") or (0.0, 0.0)
        if self._lean_only(found, unit):                  # 기운 드럼: 입구 안으로 내려 바닥 바로 위에서 놓음 (LEAN_DROP_M)
            drop, drop_height = drop or LEAN_DROP_REASON, LEAN_DROP_M
            release_floor = self.oc.OVERPACK_FLOOR_M + drop_height - lower
            size = math.hypot(*shift)
            if size > LEAN_SHIFT_M:
                shift = (shift[0] * LEAN_SHIFT_M / size, shift[1] * LEAN_SHIFT_M / size)
        try:
            self.planner.bypass_handoff_xy = tuple(float(v) for v in found["xy"])       # 잰 드럼 중심에서 집고
            # 잰 오버팩 중심에 넣습니다. 상단 카메라가 본 드럼이 기울었으면 발자국(드럼 전체를 위에서 본 것)이 가운데 오게 옮기고,
            # 테두리가 상했으면 갈고리가 성한 곳에 걸리게 공구를 돌립니다 (config/repack_camera.yaml)
            self.planner.overpack_load_xy = (float(unit["op_est"][0]) + shift[0], float(unit["op_est"][1]) + shift[1])
            kwargs = dict(drum_mass_kg=float(info.mass_kg), overpack_roller_z_m=self.cell.lane_z,
                          overpack_pallet_height_m=self.cell.pallet_size[2], overpack_floor_thickness_m=release_floor,
                          pickup_surface_z_m=self.tunnel.belt_z - lower, transfer_sec=self.cell.transfer,
                          tool_yaw_deg=found.get("tool_yaw_deg"))
        except Exception as exc:
            self._pack_plan_failed(time, info, drum, unit, events, job_id, exc)
            return
        # 계획기 사본에 위의 두 자리를 실어 계산 프로세스에 맡깁니다 (plan_worker). 오면 _poll_plan 이 이어서 시작합니다
        ticket = self.plans.submit(self.planner.plan_arm2_overpack, ("BYPASS",), kwargs, label=f"ARM #2 드럼 #{info.index}")
        self._planning = dict(ticket=ticket, drum=drum, info=info, unit=unit, found=found, pose=pose, drop=drop,
                              drop_height=drop_height, lower=lower, shift=shift, job_id=job_id)
        self._poll_plan(time, events)                     # 메인 스레드에서 계산했으면 (계산 프로세스를 못 쓸 때) 바로 시작

    def _pack_plan_failed(self, time: float, info, drum: Dict, unit: Dict, events: Dict, job_id, exc: BaseException) -> None:
        self.errors.append(f"드럼 #{info.index} ARM #2 궤적 계획 실패: {exc!r}")
        if self.link is not None:                         # ROS 2 제어: 다음 일은 arm2 노드가 정함
            self._event(dict(job=job_id, op="pack", index=info.index, t=round(time, 3), outcome="plan_failed",
                             detail=str(exc)))
            return
        self._stand_in_pack(time, info.index, drum["path"], unit, events, f"궤적을 만들지 못함 ({exc})")

    def _poll_plan(self, time: float, events: Dict) -> None:
        """계산 프로세스의 드럼 넣기 계획이 왔으면 ARM #2 를 출발시킵니다."""
        pending = self._planning
        if pending is None or not pending["ticket"].done():
            return
        self._planning = None
        drum, info, unit, found, job_id = pending["drum"], pending["info"], pending["unit"], pending["found"], pending["job_id"]
        pose, drop, drop_height, lower, shift = (pending["pose"], pending["drop"], pending["drop_height"], pending["lower"],
                                                 pending["shift"])
        try:
            plan = pending["ticket"].result()
        except Exception as exc:
            self._pack_plan_failed(time, info, drum, unit, events, job_id, exc)
            return
        if unit not in self.units or unit["state"] != "at_load" or unit["drum"] is not None:
            # 계산하는 사이에 적재 지점의 오버팩이 바뀜 (대역이 넣었거나 치움): 이 계획은 버리고 다음에 다시 정합니다
            self._event(dict(job=job_id, op="pack", index=info.index, t=round(time, 3), outcome="rejected",
                             detail="궤적을 계산하는 사이에 적재 지점의 오버팩이 바뀜"))
            return
        if self.sealer is not None:                       # 덮개를 덮는 라인: 지금 자세에서 이어 가고, 넣은 뒤 대기 자세로
            plan = self.sealer.chain(plan, drop_return=self.link is None)    # 돌아가지 않고 바로 덮개를 가지러 감
        self.attempts[info.index] = self.attempts.get(info.index, 0) + 1
        self.executor.start_plan(plan)
        self.job = dict(index=info.index, path=drum["path"], unit=unit, mass_kg=float(info.mass_kg), started_at=time,
                        z0=float(pose[0][2]), lift=None, lift_tilt=None, grasped=None, max_tilt=0.0,
                        duration=plan.total_duration_sec, pick_source=found["source"], pick_error_mm=found["error_mm"],
                        drop=drop, drop_height=drop_height, job=job_id, tool_yaw_deg=found.get("tool_yaw_deg"),
                        place_shift_mm=round(math.hypot(*shift) * 1000.0, 1), margin_mm=found.get("margin_mm"),
                        pick_lower_mm=round(lower * 1000.0, 1))
        self._event(dict(job=job_id, op="pack", index=info.index, t=round(time, 3), outcome="started", unit=unit["index"],
                         drop=drop, duration_s=round(plan.total_duration_sec, 2)))
        self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: ARM #2 가 드럼 #{info.index} ({info.mass_kg:.0f} kg) 집기 시작 -> "
                    f"오버팩 #{unit['index']} (시도 {self.attempts[info.index]}, 한 번에 {plan.total_duration_sec:.0f} s)")
        if drop:
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{info.index} 은 위에서 놓음 ({drop}) -> 바닥 위 "
                        f"{drop_height:.2f} m 에서 갈고리를 풂 (갈고리는 테두리 위 "
                        f"{(self.cell.hook_rim_clearance + drop_height - self.cell.drop_height) * 1000.0:+.0f} mm)")

    def _lean_only(self, found: Dict, unit: Dict) -> bool:
        """윗면이 기운 것 말고는 위에서 놓을 이유가 없는 드럼 (낮게 놓음). 틈이 모자라거나 좌굴(키 줄어듦) · 위치를 못 믿으면 아님."""
        unverified = ("locator_unverified", "physx_fallback")
        return bool(found.get("leaning") and self.cell.drop_release == "auto" and not found.get("tight")
                    and not found.get("hooks_on_damage") and float(found.get("pick_lower") or 0.0) <= 0.02
                    and found.get("source") not in unverified
                    and unit.get("op_source") not in unverified)

    def _drop_reason(self, found: Dict, unit: Dict) -> Optional[str]:
        """내려가다 오버팩 테두리에 스칠 것 같으면 그 이유 (위에서 놓음). 아니면 None (바닥까지 내려 놓음)."""
        mode = self.cell.drop_release
        if mode == "never":
            return None
        if mode == "always":
            return "drop_release: always"
        unverified = ("locator_unverified", "physx_fallback")
        if found["source"] in unverified:
            return "드럼 단면이 원통 검증을 못 지남"
        if unit["op_source"] in unverified:
            return "오버팩 위치를 검증하지 못함"
        if found.get("tight"):                            # 상단 카메라: 드럼 발자국과 오버팩 안벽의 틈이 모자람
            return f"드럼 발자국과 오버팩 안벽의 틈 {found['margin_mm']:.0f} mm"
        if found.get("hooks_on_damage"):                  # 갈고리가 상한 테두리를 피하지 못해 기울어 매달릴 수 있음
            return "갈고리가 상한 테두리를 피하지 못함"
        if found.get("leaning"):                          # 윗면이 기운 드럼: 바닥에 닿으면 갈고리 안에서 다시 서야 함
            return LEAN_DROP_REASON
        if found.get("shifted"):                          # 공구가 입구 가운데가 아니면 갈고리가 입구 안으로 못 내려감
            return f"넣는 자리를 {found.get('shift_mm', 0.0):.0f} mm 옮김"
        return None

    @staticmethod
    def _tilt(pose) -> float:
        qx, qy = pose[1][0], pose[1][1]
        return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))

    def _watch(self, time: float, events: Dict) -> None:
        from .palletizer import CARRY_PHASES

        job = self.job
        pose = self.pose(job["path"])
        phase = self.executor.current_phase
        if pose is not None and phase in CARRY_PHASES:
            job["max_tilt"] = max(job["max_tilt"], self._tilt(pose))
        if job["grasped"] is None and phase in ("ASCEND_PICK_CLEAR", "SWING_TRANSFER", "SWING_TRANSFER_ARC_1") and pose is not None:
            job["lift"], job["lift_tilt"] = float(pose[0][2]) - job["z0"], self._tilt(pose)
            job["grasped"] = job["lift"] >= self.cell.min_lift
            if job["grasped"]:
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{job['index']} 시험 들기 통과 "
                            f"(들림 {job['lift'] * 1000.0:.0f} mm, 기울기 {job['lift_tilt']:.1f} 도)")
            else:
                self.grasp_failures += 1
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{job['index']} 을 잡지 못함 "
                            f"(들림 {job['lift'] * 1000.0:.0f} mm) -> 빈 손으로 한 바퀴 돌고 다시 시도")
        if self.executor.active_plan is not None:
            return
        self.job = None
        unit = job["unit"]
        record = dict(index=job["index"], unit=unit["index"], mass_kg=job["mass_kg"], started_at=round(job["started_at"], 3),
                      finished_at=round(time, 3), attempt=self.attempts[job["index"]],
                      lift_m=None if job["lift"] is None else round(job["lift"], 4), grasped=bool(job["grasped"]),
                      max_carry_tilt_deg=round(job["max_tilt"], 2), placed=False, place_error_m=None,
                      place_height_error_m=None, place_tilt_deg=None, place_precise=False,
                      aborted=self.executor.aborted_reason or None,
                      pick_source=job["pick_source"], pick_est_error_mm=job["pick_error_mm"],
                      overpack_source=unit["op_source"], overpack_est_error_mm=unit["op_est_error_mm"],
                      drop_release=job["drop"], release_height_m=job.get("drop_height", self.cell.drop_height) if job["drop"] else 0.0,
                      tool_yaw_deg=job.get("tool_yaw_deg"), place_shift_mm=job.get("place_shift_mm"),
                      footprint_margin_mm=job.get("margin_mm"), pick_lower_mm=job.get("pick_lower_mm"))
        if self.link is not None:                         # ROS 2 제어: 결과만 알리고 다음 일은 arm2 노드가 정함
            self._remote_done(time, job, record, pose, unit, events)
            return
        if not job["grasped"]:
            self.records.append(record)
            if self.attempts[job["index"]] >= self.cell.max_attempts:
                self._stand_in_pack(time, job["index"], job["path"], unit, events, f"{self.cell.max_attempts} 번 못 잡음")
            return
        if pose is not None:
            (x, y, z), _ = pose
            ox, oy = unit["op_xy"]
            record["place_error_m"] = round(math.hypot(x - ox, y - oy), 4)
            record["place_height_error_m"] = round(z - self.cell.floor_z, 4)
            record["place_tilt_deg"] = round(self._tilt(pose), 2)
            # 오버팩 안에 들어갔으면 넣은 것 (중심이 오버팩 안쪽 반지름 안, 드럼 밑면이 오버팩 테두리 아래).
            # 벽에 기대거나 기울어도 그대로 둡니다. 허용치 안이면 정확히 넣은 것(place_precise)으로 따로 기록합니다.
            record["placed"] = bool(record["place_error_m"] <= self.oc.OVERPACK_INNER_RADIUS_M and z < self.cell.rim_z)
            record["place_precise"] = bool(record["placed"] and record["place_error_m"] <= self.cell.place_tolerance
                                           and record["place_tilt_deg"] < 3.0
                                           and abs(record["place_height_error_m"]) <= self.cell.place_height_tolerance)
        self.records.append(record)
        if record["placed"]:
            # 드럼은 동적 그대로 오버팩 바닥에 둡니다 (ARM #1 이 팔레트에 놓는 것과 같음)
            unit.update(drum=job["path"], drum_index=job["index"], state="filled", filled_at=round(time, 3))
            events["placed"].append(job["index"])
            note = "" if record["place_precise"] else " -> 허용치 밖이지만 오버팩 안이라 그대로 둠"
            if job["drop"]:
                note = f" (위에서 {job.get('drop_height', self.cell.drop_height):.2f} m 놓음){note}"
            self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{job['index']} 오버팩 #{unit['index']} 에 넣음 "
                        f"(중심 오차 {record['place_error_m'] * 1000.0:.0f} mm, 바닥 {record['place_height_error_m'] * 1000.0:+.0f} mm, "
                        f"기울기 {record['place_tilt_deg']:.1f} 도){note}")
        else:
            self.dropped += 1
            where = "자세를 읽지 못함" if pose is None else (
                f"오버팩 중심에서 {record['place_error_m']:.2f} m, 높이 오차 {record['place_height_error_m']:+.2f} m, "
                f"기울기 {record['place_tilt_deg']:.0f} 도")
            self._stand_in_pack(time, job["index"], job["path"], unit, events, f"ARM #2 가 오버팩에 넣지 못함 ({where})")

    # ------------------------------------------------------------------ ROS 2 제어 (repack): arm2 노드의 작업
    def _remote_done(self, time: float, job: Dict, record: Dict, pose, unit: Dict, events: Dict) -> None:
        record["job"] = job.get("job")
        outcome = "not_grasped"
        if job["grasped"]:
            outcome = "not_placed"
            if pose is not None:
                (x, y, z), _ = pose
                ox, oy = unit["op_xy"]
                record["place_error_m"] = round(math.hypot(x - ox, y - oy), 4)
                record["place_height_error_m"] = round(z - self.cell.floor_z, 4)
                record["place_tilt_deg"] = round(self._tilt(pose), 2)
                record["placed"] = bool(record["place_error_m"] <= self.oc.OVERPACK_INNER_RADIUS_M and z < self.cell.rim_z)
                record["place_precise"] = bool(record["placed"] and record["place_error_m"] <= self.cell.place_tolerance
                                               and record["place_tilt_deg"] < 3.0
                                               and abs(record["place_height_error_m"]) <= self.cell.place_height_tolerance)
            if record["placed"]:
                outcome = "placed"
                unit.update(drum=job["path"], drum_index=job["index"], state="filled", filled_at=round(time, 3))
                events["placed"].append(job["index"])
                self._unit_event("filled", unit, time, by="arm2")
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{job['index']} 오버팩 #{unit['index']} 에 넣음 "
                            f"(중심 오차 {record['place_error_m'] * 1000.0:.0f} mm, 기울기 {record['place_tilt_deg']:.1f} 도)")
            else:
                self.dropped += 1
                self.notify(f"[intake] t={time:6.1f}s 오버팩 셀: 드럼 #{job['index']} 을 오버팩에 넣지 못함 -> arm2 노드에 알림")
        self.records.append(record)
        self._event(dict(job=job.get("job"), op="pack", index=job["index"], unit=unit["index"], t=round(time, 3),
                         outcome=outcome, record=record))

    def _lid_news(self, time: float) -> None:
        """덮개를 다 덮은 (또는 그만둔) 오버팩을 units 의 lid_on 으로 한 번 알립니다: conveyor 노드가 출구로 내보냄."""
        for unit in self.units:
            if unit["state"] != "filled" or unit.get("lid_sent") or not self.sealer.done(unit):
                continue
            unit["lid_sent"] = True
            seal = unit["seal"]
            record = next((r for r in reversed(self.sealer.records) if r["unit"] == unit["index"]), None)
            self._unit_event("lid_on", unit, time, lid_by=seal.get("lid_by"), lid_attempts=int(seal.get("lid_attempts", 0)),
                             problem=None if record is None else record.get("problem"))

    @staticmethod
    def _camera_reply(found: Dict, truth) -> Dict:
        """상단 카메라로 잰 결과 -> measured (위치 측정 커튼과 같은 꼴 + camera)."""
        return dict(outcome="measured", ok=True, xy=[round(float(v), 5) for v in found["xy"]], source="camera", reason="",
                    error_mm=_plain(found.get("error_mm")), physx_xy=[round(float(truth[0]), 4), round(float(truth[1]), 4)],
                    camera={key: _plain(found[key]) for key in CAMERA_FIELDS if key in found})

    def _remote_locate(self, time: float, entry: Dict, drums: Dict[int, Dict]) -> Optional[Dict]:
        """locate_drum · locate_overpack 한 번: 상단 카메라가 있으면 먼저 (찍는 동안 None), 못 쓰면 측정 커튼 (켜는 동안 None)."""
        job = entry["job"]
        if entry["kind"] == "stand":
            drum = drums.get(int(job["index"]))
            pose = None if drum is None else self.pose(drum["path"])
            if drum is None or drum["stand_at"] is None or pose is None:
                return dict(outcome="rejected", detail="받침에 선 드럼이 아님")
            index, truth, reader = drum["index"], (float(pose[0][0]), float(pose[0][1])), self.stand_reader
            if self.eye is not None and index not in self._eye_failed:
                if reader is not None:
                    reader.ready(time)                    # 카메라가 찍는 동안 커튼을 켜 둡니다 (아래 몸통 중심)
                self._now = time
                found = self.eye.drum(time, index, truth, self._curtain_mid if reader is not None else None)
                if found is None:
                    return None
                if found:
                    return self._camera_reply(found, truth)
                self._eye_failed.add(index)
        else:
            unit = self._unit(job.get("unit"))
            if unit is None or unit["state"] != "at_load" or unit["op_xy"] is None:
                return dict(outcome="rejected", detail="적재 지점에 선 오버팩이 아님")
            index, truth, reader = unit["index"], unit["op_xy"], self.overpack_reader
            if self.eye is not None and not unit.get("eye_failed"):
                found = self.eye.overpack(time, index, truth)     # 플랜지 오버팩이면 암나사 구멍 방위도 잼 (덮개를 맞출 때 씀)
                if found is None:
                    return None
                if found:
                    return self._camera_reply(found, truth)
                unit["eye_failed"] = True
        if reader is not None and not reader.ready(time):
            return None                                   # 커튼을 켜는 중
        return dict(outcome="measured", **self._locate_once(entry["kind"], index, time, truth))

    def _locate_once(self, kind: str, index: int, time: float, truth) -> Dict:
        """커튼으로 한 번 잽니다. truth = PhysX 자세 xy (오차 기록 · 대신 쓸 값)."""
        reader = self.stand_reader if kind == "stand" else self.overpack_reader
        physx = [round(float(truth[0]), 4), round(float(truth[1]), 4)]
        if reader is None:
            return dict(ok=True, xy=physx, source="physx", reason="", physx_xy=physx, error_mm=None)
        entry = self._measure(kind, index, time, reader, truth)
        result = entry.pop("_result")
        return dict(ok=bool(result.ok), xy=None if result.xy is None else [round(float(v), 5) for v in result.xy],
                    source="locator", reason=result.reason or "", rms_mm=entry.get("rms_mm"), hits=entry.get("hits"),
                    error_mm=entry.get("error_mm"), physx_xy=physx)

    def _remote_jobs(self, time: float, steps: int, drums: Dict[int, Dict], jobs: Sequence[Dict], events: Dict) -> None:
        if self._handle is None and self.failed is None and steps >= 5:
            try:
                self._initialize()
            except Exception as exc:
                self._init_tries += 1
                if self._init_tries >= 30:
                    self.failed = f"ARM #2 articulation 을 잡지 못함: {exc!r}"
                    self.errors.append(self.failed)
                    self.notify(f"[intake] 경고: ARM #2 를 쓰지 못합니다 ({exc!r}). arm2 노드에 알립니다")
        for job in jobs:
            op = job.get("op")
            reply = dict(job=job.get("job"), op=op, index=job.get("index"), unit=job.get("unit"), t=round(time, 3))
            try:
                if op in ("locate_drum", "locate_overpack"):     # 아래에서 잽니다 (카메라 · 커튼을 켜는 동안 다음 프레임으로)
                    self._locates.append(dict(job=dict(job), reply=reply, kind="stand" if op == "locate_drum" else "overpack"))
                elif op in ("lid", "lid_stand_in", "straighten", "lid_give_up"):
                    if self.sealer is None:
                        why = "덮개가 없는 라인 (INTAKE_SEAL=off)"
                    elif op in ("lid", "lid_stand_in"):
                        why = self.sealer.lid_job(time, job)
                    else:                                     # 넣은 드럼 바로 세우기 · 덮개 단계 그만두기
                        why = self.sealer.remote_job(time, job)
                    if why is not None:
                        self._event(dict(reply, outcome="rejected", detail=why))
                elif op == "pack":
                    why = self._begin_remote(time, job, drums, events)
                    if why is not None:
                        self._event(dict(reply, outcome="rejected", detail=why))
                elif op == "stand_in_pack":
                    drum = drums.get(int(job["index"]))
                    unit = self._unit(job.get("unit")) or next(
                        (u for u in self.units if u["state"] == "at_load" and u["drum"] is None), None)
                    if drum is None:
                        self._event(dict(reply, outcome="rejected", detail="터널 · 받침에 없는 드럼"))
                    elif unit is None or unit["drum"] is not None or unit["state"] != "at_load":
                        self._event(dict(reply, outcome="rejected", detail="적재 지점에 빈 오버팩이 없음"))
                    elif (self.job is not None and self.job["index"] == drum["index"]) or (
                            self._planning is not None and self._planning["info"].index == drum["index"]):
                        self._event(dict(reply, outcome="rejected", detail="ARM #2 가 그 드럼을 옮기는 중"))
                    else:
                        self._stand_in_pack(time, drum["index"], drum["path"], unit, events, str(job.get("why") or "arm2 노드"))
                        self._event(dict(reply, unit=unit["index"], outcome="stand_in_packed"))
                else:
                    self._event(dict(reply, outcome="rejected", detail=f"모르는 작업 {op!r}"))
            except Exception as exc:
                self.errors.append(f"arm2 작업 {job}: {exc!r}")
                self._event(dict(reply, outcome="rejected", detail=repr(exc)))
        for entry in list(self._locates):
            try:
                result = self._remote_locate(time, entry, drums)
            except Exception as exc:
                self.errors.append(f"arm2 작업 {entry['job']}: {exc!r}")
                result = dict(outcome="rejected", detail=repr(exc))
            if result is not None:
                self._locates.remove(entry)
                self._event(dict(entry["reply"], t=round(time, 3), **result))
        if self._planning is not None:                    # 궤적을 계산하는 중 (계산 프로세스)
            self._poll_plan(time, events)
        if self.job is not None:
            self._watch(time, events)
        if time >= self._next_state:
            self._next_state = time + 0.2
            self.link.publish("arm2/state", dict(
                t=round(time, 3), ready=self._handle is not None, failed=self.failed,
                busy=self.job is not None or self._planning is not None or self.executor.is_busy,
                phase=self.executor.current_phase,
                job=None if self.job is None else self.job.get("job"), index=None if self.job is None else self.job["index"],
                estop=self.estop, paused=self.executor.paused_reason or None,
                units=[dict(unit=u["index"], state=u["state"], drum=u["drum_index"]) for u in self.units]))

    def _begin_remote(self, time: float, job: Dict, drums: Dict[int, Dict], events: Dict) -> Optional[str]:
        """pack 작업: {index, unit, drum_xy, overpack_xy, drop (이유 또는 null), pick_source, op_source, camera (상단 카메라가 잰
        드럼이면 measured 의 camera 그대로: 공구 회전 · 낮춰 잡기 · 넣는 자리 옮기기)}. 못 하면 그 이유."""
        if self.failed is not None:
            return f"ARM #2 를 쓰지 못함: {self.failed}"
        if self._handle is None:
            return "ARM #2 준비 중"
        if (self.job is not None or self._planning is not None or self.executor.is_busy
                or (self.sealer is not None and self.sealer.arm_reserved)):
            return "다른 작업 중"
        drum = drums.get(int(job["index"]))
        if drum is None or drum["stand_at"] is None:
            return "받침에 선 드럼이 아님"
        unit = self._unit(job.get("unit"))
        if unit is None or unit["state"] != "at_load" or unit["drum"] is not None:
            return "적재 지점에 빈 오버팩이 없음"
        unit["op_est"] = tuple(float(v) for v in job["overpack_xy"])
        unit["op_source"] = str(job.get("op_source") or "ros")
        unit["op_est_error_mm"] = job.get("op_error_mm")
        found = dict(xy=tuple(float(v) for v in job["drum_xy"]), source=str(job.get("pick_source") or "ros"),
                     error_mm=job.get("pick_error_mm"))
        camera = job.get("camera") or {}
        for key in CAMERA_FIELDS:
            if camera.get(key) is not None:
                found[key] = tuple(float(v) for v in camera[key]) if key == "place_shift" else camera[key]
        self._begin(time, drum, unit, events, found, drop=job.get("drop") or None, job_id=job.get("job"))
        return None

    # ------------------------------------------------------------------ 끝
    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        from .overpack_cell_usd import set_lane_belt

        if self.sealer is not None:
            self.sealer.close()
        if self.eye is not None:
            self.eye.close()
        try:
            self._remove(self.units_root)
            for name, direction in ((self.oc.LANE_IN, self.cell.in_dir), (self.oc.TRANSFER, self.cell.in_dir),
                                    (self.oc.LANE_EXIT, self.cell.out_dir)):
                set_lane_belt(self.stage, self.cell, name, direction, 1.0)
            for attr, closed, _, _ in self._door:
                attr.Set(closed)
        except Exception as exc:
            self.errors.append(f"닫기: {exc!r}")

    def summary(self) -> Dict:
        done = [r for r in self.records if r["grasped"]]
        placed = [r for r in done if r["placed"]]
        return dict(
            enabled=True, ready=self._handle is not None, failed=self.failed, phase=self.executor.current_phase,
            cycles=len(self.records), grasp_failures=self.grasp_failures, picked=len(done), placed=len(placed),
            placed_precise=sum(r["place_precise"] for r in placed), drop_released=sum(bool(r["drop_release"]) for r in placed),
            dropped=self.dropped,
            stand_in_packed=self.stand_in_packed, shipped=len(self.shipped), units=[dict(index=u["index"], state=u["state"], drum=u["drum_index"])
                                                                   for u in self.units],
            max_place_error_m=max((r["place_error_m"] for r in placed), default=0.0),
            max_place_tilt_deg=max((r["place_tilt_deg"] for r in placed), default=0.0),
            max_carry_tilt_deg=max((r["max_carry_tilt_deg"] for r in done), default=0.0),
            lane=self.lane.summary(), locator=self._locator_summary(), records=self.records, shipped_units=self.shipped,
            seal=dict(enabled=False) if self.sealer is None else self.sealer.summary(),
            camera=dict(enabled=False) if self.eye is None else dict(enabled=True, **self.eye.summary()), errors=self.errors)

    def _locator_summary(self) -> Dict:
        out: Dict = dict(stand=self.stand_reader is not None, overpack=self.overpack_reader is not None)
        for kind in ("stand", "overpack"):
            rows = [r for r in self.locates if r["kind"] == kind]
            ok = [r for r in rows if r["ok"]]
            errors = [r["error_mm"] for r in ok if r["error_mm"] is not None]
            out[kind + "_stats"] = dict(measured=len(rows), ok=len(ok), failed=len(rows) - len(ok),
                                        max_error_mm=max(errors, default=None),
                                        mean_error_mm=round(sum(errors) / len(errors), 2) if errors else None,
                                        max_rms_mm=max((r["rms_mm"] for r in ok), default=None))
        out["records"] = self.locates
        return out
