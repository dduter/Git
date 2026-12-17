"""제염 루프 실행부: 제염 분기 벨트 끝에서 드럼을 넘겨받아 세척대에서 씻고 선량을 다시 잰 뒤
본선(합격)이나 우회 터널(불합격)로 보냅니다. Isaac Sim 파이썬에서만 import 합니다.

    cell = DeconCell(stage, spec, mix, notify=..., pose=...)
    cell.receive(drum, time)          # 제염 분기 벨트 끝에 닿은 드럼 (line_runtime 의 드럼 dict, prim 은 그대로)
    cell.physics_step(time, dt, ...)  # 물리 스텝마다: 드럼 위치 -> 벨트 · 모듈 · 셔터
    back, tunnel, lost = cell.update(time)   # 화면 프레임마다: 씻기 · 다시 재기, 합류한 드럼 / 터널로 간 드럼 / 잃은 드럼
    cell.close()                      # 멈출 때: 벨트 속도 · 셔터를 처음대로

오염은 코드에서 지웁니다: 씻기가 끝나면 드럼 몸체 재질에 입힌 얼룩 그림을 되돌립니다 (contamination.remove_contamination).
다시 잰 선량은 decon_loop.remeasure (실제 선량 x residual_ratio + 게이트와 같은 계측 잡음), 한도 이상이면 불합격입니다.
ROS 2 제어에서도 설비 내부 세척·재측정·합류를 담당합니다. 본선 지령 단절·비상 정지 때는 함께 정지합니다.
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from . import decon_loop as dl
from .decon_loop_usd import set_lane, set_module, set_shutter, shutter_leaves
from .diverter_usd import set_belt_speed

TILT_LIMIT_DEG = 25.0


class DeconCell:
    def __init__(self, stage, spec: dl.DeconSpec, branch, *, seed: int, dose_limit_msvh: float, noise_sigma_ratio: float,
                 notify: Callable[[str], None], pose: Callable, contamination=None):
        self.stage, self.spec, self.branch = stage, spec, branch     # branch: 제염 분기점의 DiverterSpec (Belts/Branch)
        missing = [p for p in [f"{spec.prim_path}/Modules/{m.name}" for m in spec.modules]
                   + [f"{spec.prim_path}/Lanes/{lane.name}" for lane in spec.lanes if lane.length > 1e-6]
                   if not stage.GetPrimAtPath(p)]
        if missing:
            raise RuntimeError(f"스테이지에 {missing} 이 없습니다: USD 를 다시 만드세요 (intake_line.sh --rebuild)")
        self._paused_s = 0.0
        self.seed, self.limit, self.noise = int(seed), float(dose_limit_msvh), float(noise_sigma_ratio)
        self.notify, self.pose, self.contamination = notify, pose, contamination
        self.controller = dl.DeconController(spec)
        self.drums: Dict[int, Dict] = {}            # 루프 위의 드럼 (line_runtime 의 드럼 dict)
        self.records: List[Dict] = []               # 루프를 떠난 드럼
        self.errors: List[str] = []
        self.max_tilt_deg = 0.0
        self._lanes: Dict[str, Optional[float]] = {lane.name: None for lane in spec.lanes}
        self._modules: Dict[str, Optional[Tuple[float, float]]] = {m.name: None for m in spec.modules}
        self._branch: Optional[float] = None
        self._shutters = shutter_leaves(stage, spec)
        self._shutter_written: Dict[str, Optional[float]] = {name: None for name in self._shutters}

    @property
    def busy(self) -> bool:
        return bool(self.drums) or self.controller.busy

    def receive(self, drum: Dict, time: float) -> None:
        index = drum["index"]
        drum["decon"] = dict(entered_at=round(time, 3), dose_gate_msvh=drum["info"].dose_measured_msvh)
        self.drums[index] = drum
        self.controller.receive(index, time - self._paused_s)
        self.notify(f"[intake] t={time:6.1f}s 드럼 #{index} 제염 부스로 (입구 셔터 -> 세척대)")

    # ------------------------------------------------------------------ 물리 스텝
    def physics_step(self, time: float, dt: float, *, approaching: Sequence = (), main: Sequence = (), tunnel: Sequence = (),
                     host: Optional[Dict[str, float]] = None, mouth_busy: bool = False, hold: bool = False) -> None:
        positions = {}
        for index, drum in self.drums.items():
            pose = self.pose(drum["path"])
            if pose is None:
                continue
            (x, y, z), (qx, qy, _, _) = pose
            drum["xy"], drum["z"] = (x, y), z
            drum["tilt_deg"] = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))
            self.max_tilt_deg = max(self.max_tilt_deg, drum["tilt_deg"])
            positions[index] = (x, y)
        c = self.controller
        if hold:
            self._paused_s += dt
        else:
            c.update(time - self._paused_s, dt, positions, approaching=approaching, main=main, tunnel=tunnel, host=host, mouth_busy=mouth_busy)
        for name, factor in c.lane_factor.items():
            factor = 0.0 if hold else factor
            last = self._lanes.get(name)
            if name in self._lanes and (last is None or abs(factor - last) > 1e-6):
                set_lane(self.stage, self.spec, name, factor)
                self._lanes[name] = factor
        for name, velocity in c.velocities().items():
            velocity = (0.0, 0.0) if hold else velocity
            last = self._modules.get(name)
            if last is None or abs(velocity[0] - last[0]) > 1e-6 or abs(velocity[1] - last[1]) > 1e-6:
                set_module(self.stage, self.spec, name, velocity)
                self._modules[name] = velocity
        branch_factor = 0.0 if hold else c.branch_factor
        if self._branch is None or abs(branch_factor - self._branch) > 1e-6:
            set_belt_speed(self.stage, self.branch, "Branch", branch_factor)
            self._branch = branch_factor
        for shutter in self.spec.shutters:
            if shutter.name not in self._shutters:
                continue
            opening = c.shutter[shutter.name]
            if self._shutter_written[shutter.name] is None or abs(opening - self._shutter_written[shutter.name]) > 1e-4:
                attr, closed = self._shutters[shutter.name]
                set_shutter(attr, closed, shutter.height, opening)
                self._shutter_written[shutter.name] = opening

    # ------------------------------------------------------------------ 프레임
    def update(self, time: float) -> Tuple[List[Dict], List[Dict], List[Tuple[Dict, str]]]:
        """(본선에 합류한 드럼들, 우회 터널에 합류한 드럼들, (잃은 드럼, 이유) 들). 넘긴 드럼은 이 루프에서 뺍니다."""
        back, tunnel, lost = [], [], []
        for event, index in self.controller.take_events():
            drum = self.drums.get(index)
            if drum is None:
                continue
            if event == "washed":
                self._wash(drum, time)
            elif event == "measure":
                self._measure(drum, time)
            elif event in ("rejoin", "to_tunnel"):
                self.drums.pop(index, None)
                drum["decon"]["left_at"] = round(time, 3)
                self.records.append(dict(index=index, **drum["decon"]))
                if event == "rejoin":
                    back.append(drum)
                    self.notify(f"[intake] t={time:6.1f}s 드럼 #{index} 제염 합격 -> 본선 합류 (픽업 지점 -> ARM #1)")
                else:
                    tunnel.append(drum)
                    self.notify(f"[intake] t={time:6.1f}s 드럼 #{index} 제염 불합격 -> 우회 터널 합류 (핫셀 받침 -> ARM #2 재포장)")
        for index, drum in list(self.drums.items()):
            why = None
            if drum.get("xy") is None:
                continue
            if drum.get("tilt_deg", 0.0) > TILT_LIMIT_DEG:
                why = f"넘어짐 ({drum['tilt_deg']:.0f} 도)"
            elif drum["z"] < self.spec.belt_z - 0.20 or not self.spec.contains(drum["xy"]):
                why = "제염 루프 벨트를 벗어남"
            if why is not None:
                self.drums.pop(index, None)
                self.controller.drop(index)
                drum["decon"]["lost"] = why
                self.records.append(dict(index=index, **drum["decon"]))
                lost.append((drum, why))
        return back, tunnel, lost

    def _wash(self, drum: Dict, time: float) -> None:
        info = drum["info"]
        removed = False
        if info.contaminated and self.contamination is not None:
            try:
                removed = bool(self.contamination(self.stage, drum["path"]))
            except Exception as exc:                            # 그림을 못 되돌려도 루프는 돕니다
                self.errors.append(f"#{drum['index']} 오염 지우기: {exc!r}")
        drum["decon"].update(washed_at=round(time, 3), stain_removed=removed)
        self.notify(f"[intake] t={time:6.1f}s 드럼 #{drum['index']} 세척 끝 ({self.spec.wash_s:g} s), 겉면 오염 제거"
                    f"{'' if removed or not info.contaminated else ' (얼룩 그림은 못 지움)'} -> 선량 다시 재기")

    def _measure(self, drum: Dict, time: float) -> None:
        info = drum["info"]
        result = dl.remeasure(drum["index"], info.dose_msvh, seed=self.seed, noise_sigma_ratio=self.noise,
                              limit_msvh=self.limit, residual_ratio=self.spec.residual_ratio, force_fail=self.spec.force_fail)
        drum["decon"].update(measured_at=round(time, 3), **result)
        self.controller.set_outcome(drum["index"], result["outcome"])
        verdict = "합격 (본선 복귀)" if result["outcome"] == dl.PASS else "불합격 (재포장 분기)"
        forced = ", 시험용 강제 불합격" if result["forced"] else ""
        self.notify(f"[intake] t={time:6.1f}s 드럼 #{drum['index']} 제염 후 선량 {result['dose_measured_msvh']:.2f} mSv/h "
                    f"(게이트 {info.dose_measured_msvh:.2f}, 한도 {self.limit:g}{forced}) -> {verdict}")

    # ------------------------------------------------------------------ 끝
    def close(self) -> None:
        """벨트 · 모듈을 처음 속도(방향)로, 셔터를 닫힌 자리로 되돌립니다."""
        try:
            for lane in self.spec.lanes:
                if lane.length > 1e-6:
                    set_lane(self.stage, self.spec, lane.name, 1.0)
            for module in self.spec.modules:
                d = module.idle_dir
                set_module(self.stage, self.spec, module.name, (d[0] * self.spec.belt_speed, d[1] * self.spec.belt_speed))
            set_belt_speed(self.stage, self.branch, "Branch", 1.0)
            for name, (attr, closed) in self._shutters.items():
                attr.Set(closed)
        except Exception as exc:
            self.errors.append(f"닫기: {exc!r}")
        self.drums.clear()

    def summary(self) -> Dict:
        done = [r for r in self.records if not r.get("lost")]
        return dict(enabled=True, received=len(self.records) + len(self.drums),
                    passed=[r["index"] for r in done if r.get("outcome") == dl.PASS],
                    failed=[r["index"] for r in done if r.get("outcome") == dl.FAIL],
                    lost=[(r["index"], r["lost"]) for r in self.records if r.get("lost")],
                    max_tilt_deg=round(self.max_tilt_deg, 2), errors=list(self.errors),
                    controller=self.controller.summary(), drums=list(self.records))
