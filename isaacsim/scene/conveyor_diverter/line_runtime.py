"""반입 라인 실행부: 재생 중에 드럼을 하나씩 올리고, 게이트에서 판정하고, 광전 센서로 암을 움직입니다.

Isaac Sim 파이썬에서만 import 합니다. 타임라인이 재생 중일 때 만들고, 멈추면 close() 합니다.

    runtime = IntakeLineRuntime(stage)       # 재생을 시작할 때
    runtime.update()                         # 화면 프레임마다
    runtime.close()                          # 멈출 때: 올린 드럼을 치우고 암을 닫습니다

inspection 인자로 검사 연동을 고릅니다 (intake_inspection/live_inspection.py).
  "off"      모델 없이 돕니다. 외형 판정은 드럼을 뽑을 때 정한 값을 그대로 씁니다.
  "live"     D455 영상을 검사 서버(이상 탐지 모델 + 라벨 판독기)에 보내 그 결과로 판정합니다. 서버가 없으면 오류.
  "auto"     서버가 떠 있으면 live, 없으면 off.
  "collect"  기준을 만들 영상을 모읍니다 (판정은 off 와 같음).

하는 일
  물리 스텝마다   광전 센서 읽기 -> LineController -> 두 분기점의 암 각도. 드럼이 스캐너 게이트 중심을 지나면 선량을
                  계측하고 판정해 그 드럼의 경로를 제어기에 줄 세웁니다:
                    파손 -> 첫 분기(우회 터널) / 파손은 아니고 겉면 오염 -> 둘째 분기(제염) / 둘 다 아니고 선량 초과 -> 첫 분기
                  끝 구간 정지(diverter.yaml 의 end_stop): 끝 빔이 가려지면 끝 구간 벨트를 세웁니다 (dv.OutfeedController).
  프레임마다      드럼이 촬영 위치를 지나면 D455 영상을 찍어 검사 서버에 보냅니다. 투입 간격이 되면 다음 드럼을 뽑아(intake_inspection/drum_mix.py) 벨트 시작점에 올립니다.
                  분기 벨트 끝에 닿은 드럼은 다음 공정으로 넘긴 것으로 치고 치웁니다. 본선 끝(픽업 지점)에 멈춘 드럼은
                  ARM #1 (palletizer.py)이 집어 등급별 팔레트에 쌓습니다. 로봇을 끄면(arm=False) end_stop.takeaway_after_s
                  뒤에 대역이 치웁니다 (0 이면 누가 가져갈 때까지 둡니다).
                  투입 간격은 본선 벨트가 돈 시간으로 셉니다: 본선 벨트가 선 동안에는 투입도 미뤄집니다.
  검사 모니터     투입 · 촬영 · 검사 서버의 답 · 게이트 판정 · 나감과 D455 실시간 영상을 검사 모니터(monitoring/)로 보냅니다.
                  모니터가 떠 있지 않으면 버리고, INTAKE_MONITOR=off 면 보내지 않습니다. 라인 동작에는 영향이 없습니다.

ROS 2 제어 (INTAKE_CONTROL=ros, intake_line.sh --control ros, ros_control.py)
  본선의 판단을 ROS 2 conveyor 노드(src/ 의 반입 제어 패키지)가 합니다. 이 실행부는 물리 스텝마다 빔 값을 보내고 받은 명령
  (본선 · 끝 구간 벨트 비율, 분기 암 각도)을 씁니다 (벨트는 가감속 시간, 암은 스윙 속도 이상으로 바꾸지 않음). 게이트에서는 경로를
  정하지 않고 선량 계측값과 외형 판정 입력을 보내며, 투입은 feed 서비스를 받을 때만 합니다. 명령이 끊기면 벨트를 세웁니다.
  ARM #1 · 우회 터널 · ARM #2 는 아직 이 실행부가 돌립니다.

드럼은 스테이지의 루트 레이어에 만듭니다. 세션 레이어에 만들면 PhysX 가 쓰는 자세가 가려져 드럼이 제자리에 그려집니다.
close() 가 모두 지우므로 멈춘 뒤의 스테이지에는 남지 않습니다.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
import sys
from time import perf_counter
from typing import Callable, Dict, List, Optional, Tuple

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
DRUM_DIR = SCENE_DIR / "assets" / "drum_overpack_band"
DRUM_USD = DRUM_DIR / "assets_drums_packs.usd"

from . import diverter as dv  # noqa: E402
from . import ros_control as rc  # noqa: E402
from .diverter_usd import BeamReader, set_arm_angle, set_belt_speed  # noqa: E402
from .physx_output import set_changed  # noqa: E402
from . import rigid_park as park  # noqa: E402

ACTIVE: List["IntakeLineRuntime"] = []      # 지금 돌고 있는 실행부 (확인 스크립트가 결과를 읽을 때 씁니다)
TILT_LIMIT_DEG = 25.0                       # 이보다 기울면 넘어진 것으로 봅니다
_ROUTE_KO = {dv.STRAIGHT: "본선 직진", dv.BYPASS: "우회 터널로 분기", dv.DECON: "제염 쪽으로 분기"}
_END_KO = {dv.STRAIGHT: "픽업 지점", dv.BYPASS: "우회 터널 굽이", dv.DECON: "제염 부스 입구"}
_LABEL_KO = {"intermediate": "중준위", "low": "저준위", "recheck": "재검출", "unknown": "종류 모름"}


def _drum_dent():
    if str(DRUM_DIR) not in sys.path:
        sys.path.append(str(DRUM_DIR))
    import drum_dent

    return drum_dent


class IntakeLineRuntime:
    def __init__(self, stage, *, seed: Optional[int] = None, interval_sec: Optional[float] = None,
                 count: Optional[int] = None, notify: Optional[Callable[[str], None]] = None,
                 inspection: str = "off", damage_probability: Optional[float] = None,
                 contamination_probability: Optional[float] = None, out_dir: Optional[Path] = None,
                 arm: Optional[bool] = None):
        import omni.physx
        from intake_inspection import drum_mix

        if inspection not in ("off", "auto", "live", "collect"):
            raise ValueError(f"inspection 은 off, auto, live, collect 중 하나입니다: {inspection!r}")
        self.stage = stage
        self.specs = dv.load_specs()                            # 분기점들 (상류부터)
        self.spec = self.specs[0]                               # 본선 · 투입 위치 · 스캐너 위치는 첫 분기점 기준
        self.notify = notify or (lambda text: print(text, flush=True))
        self.inspection = None
        self.inspection_mode = "off"
        self._ins = None
        self.monitor = None                                     # 검사 모니터로 보내는 쪽 (_open_monitor)
        if inspection == "collect":                             # 기준용 영상 모으기: 설정의 calibration 값이 기본
            from intake_inspection import inspection as ins

            calibration = ins.load_plan().calibration
            seed = calibration["seed"] if seed is None else seed
            count = calibration["drums"] if count is None else count
            damage_probability = calibration["damage_probability"] if damage_probability is None else damage_probability
            if contamination_probability is None:
                contamination_probability = calibration.get("contamination_probability")
        self.mix = drum_mix.load_mix(seed=seed, interval_sec=interval_sec, count=count, damage_probability=damage_probability,
                                     contamination_probability=contamination_probability)
        if self.mix.contamination_probability > 0.0 and dv.DECON not in [spec.route for spec in self.specs]:
            raise RuntimeError("오염 드럼을 보낼 둘째 분기(decon_diverter)가 diverter.yaml 에 없습니다")
        try:                                                    # ROS 2 제어로 고른 부분 (INTAKE_CONTROL)
            self._requested_parts: tuple = rc.control_parts()
        except ValueError as exc:
            self._requested_parts = ()
            self.errors.append(f"ROS 2 제어 설정: {exc}")
            self.notify(f"[intake] 경고: {exc} -> Isaac Sim 안의 제어기로 돕니다")
        if inspection != "off":
            self._start_inspection(inspection, out_dir)
        self.line = stage.GetPrimAtPath(self.spec.prim_path)
        if not self.line:
            raise RuntimeError(f"스테이지에 반입 라인 {self.spec.prim_path} 이 없습니다: build_intake_line.py 로 만든 USD 를 여세요")
        self.drums_root = f"{self.spec.prim_path}/Drums"
        missing = [spec.prim_path for spec in self.specs if not stage.GetPrimAtPath(f"{spec.prim_path}/Arm")]
        self.end_stop = self.spec.end_stop                      # 끝 구간 정지 (없으면 None)
        if self.end_stop is not None:
            missing += [path for path in (f"{self.spec.prim_path}/Belts/{dv.OUTFEED_BELT}", f"{self.spec.prim_path}/Beams/{dv.END_BEAM}")
                        if not stage.GetPrimAtPath(path)]
        if missing:
            raise RuntimeError(f"스테이지에 {missing} 이 없습니다: USD 를 다시 만드세요 (intake_line.sh --rebuild 또는 build_intake_line.py)")
        self.outfeed = dv.OutfeedController(self.spec) if self.end_stop is not None else None
        self.feed_time = 0.0                    # 본선 벨트가 돈 시간 (정격 속도로 환산). 투입 간격은 이 시간으로 셉니다
        self._belt = {dv.MAIN_BELT: 1.0, dv.OUTFEED_BELT: 1.0}
        self._belt_full_since = {dv.MAIN_BELT: 0.0, dv.OUTFEED_BELT: 0.0}
        self._belt_written: Dict[str, Optional[float]] = {dv.MAIN_BELT: None, dv.OUTFEED_BELT: None}
        self.max_pickup_error = 0.0
        self.controller = dv.LineController(self.specs)
        self.readers = {spec.name: BeamReader(spec) for spec in self.specs}
        self.time = 0.0
        self.steps = 0
        self.active: List[Dict] = []
        self.finished: List[Dict] = []
        self.spawned = 0
        self.measured = 0
        self.next_spawn = self.mix.first_delay_sec
        self.feed = None                        # 투입 버퍼 (feed_buffer.FeedQueue). 첫 프레임에 만듭니다. False = 쓰지 않음
        self.held_spawns = 0                    # 투입 자리가 비지 않아 미룬 횟수
        self.max_tilt_deg = 0.0
        self.max_height_error = 0.0
        self.max_speed_error = 0.0
        self.errors: List[str] = []
        self._reported: set = set()                         # 로그에 이미 찍은 오류 (같은 것은 한 번만)
        self._holding = False
        self._arm_angle: Dict[str, Optional[float]] = {spec.name: None for spec in self.specs}
        self._damage = None
        self._contaminate = None
        self._closed = False
        try:
            from intake_inspection.drum_damage_usd import apply_damage

            self._damage = apply_damage
        except Exception as exc:                                # 파손 형상을 못 만들어도 라인은 돕니다
            self.errors.append(f"파손 형상 생략: {exc}")
        if self.mix.contamination_probability > 0.0:
            try:
                from intake_inspection import contamination

                made = contamination.ensure_pool(self.mix.contamination_pool)      # 재생 중에 만들면 그 프레임이 멈칫합니다
                if made:
                    self.notify(f"[intake] 얼룩 그림 {made} 장을 만들었습니다: {contamination.OUT_DIR}")
                self._contaminate = contamination.apply_contamination
            except Exception as exc:                            # 얼룩을 못 입혀도 라인은 돕니다
                self.errors.append(f"오염 얼룩 생략: {exc!r}")
        spacing = self.mix.interval_sec * self.spec.belt_speed
        need = max(dv.min_spacing_m(spec) for spec in self.specs)
        if spacing < need:
            self.notify(f"[intake] 경고: 드럼 간격 {spacing:.2f} m 가 분기에 필요한 {need:.2f} m 보다 좁습니다")
        self._physx = omni.physx.get_physx_interface()
        self._pool: Dict[int, str] = {}                         # 미리 만들어 바닥 아래에 세워 둔 드럼 (번호 -> prim)
        self._pool_static = False                               # 미리 만든 드럼의 강체를 꺼 두었는지 (INTAKE_POOL_STATIC)
        self._arming: List[Tuple[str, int]] = []                # 투입 위치로 옮긴 미리 만든 드럼: 물리 스텝이 지나면 동적으로
        self._clear_drums()
        self._prebuild()
        # 팔레타이저 (ARM #1): 켜져 있고 USD 에 로봇이 있으면 픽업 지점의 드럼을 로봇이 집습니다 (대역은 쉼)
        self.palletizer = None
        if self.end_stop is not None and arm is not False:
            from . import palletizer as pz

            pz_spec = pz.load_spec()
            if (pz_spec.enabled or arm) and stage.GetPrimAtPath(pz_spec.robot_path):
                try:
                    self.palletizer = pz.Palletizer(stage, self.spec, notify=self.notify, pose=self._pose, spec=pz_spec)
                    if getattr(self.palletizer, "cell", None) is not None:   # 저장 칸 장부 (순찰 점검 목록) 의 드럼 일련번호
                        self.palletizer.cell.serial_of = self._drum_serial
                except Exception as exc:
                    self.errors.append(f"팔레타이저 생략: {exc!r}")
                    self.notify(f"[intake] 경고: 팔레타이저를 쓰지 못합니다 ({exc!r}). 픽업 지점의 드럼은 대역이 치웁니다")
            elif arm:
                self.notify("[intake] 경고: USD 에 로봇이 없습니다 (intake_line.sh --rebuild). 픽업 지점의 드럼은 대역이 치웁니다")
        # 재포장 라인: USD 에 우회 터널의 굽이 · 받침이 있으면 첫 분기 벨트 끝에 닿은 드럼을 지우지 않고
        # 굽이 · 핫셀 받침으로 보냅니다 (repack_runtime.py). 없으면 지금처럼 분기 벨트 끝에서 다음 공정으로 넘긴 것으로 칩니다.
        self.repack = None
        self._bypass = next((spec for spec in self.specs if spec.route == dv.BYPASS), None)
        if self._bypass is not None:
            from . import bypass_tunnel as bt

            if stage.GetPrimAtPath(bt.tunnel_prim_path(self._bypass)):
                from .repack_runtime import RepackCell

                self.repack = RepackCell(stage, self._bypass, notify=self.notify, pose=self._pose)
                self.notify("[intake] 재포장 라인: 우회 터널 드럼을 굽이 · 핫셀 받침까지 보냅니다")
                # 출구 도크의 봉인된 오버팩: 팔레트 교체 지게차 (Forklift C) 가 격리 저장 Q1 으로 (없으면 예전처럼 대역)
                overpack_cell = getattr(self.repack, "cell", None)
                forklift = getattr(self.palletizer, "cell", None) if self.palletizer is not None else None
                if overpack_cell is not None and forklift is not None:
                    overpack_cell.forklift = forklift
        # ROS 2 제어 (INTAKE_CONTROL): 본선의 판단을 ROS 2 노드가 하고, 이 실행부는 빔 값을 보내고 받은 명령을 씁니다
        self.control_parts: tuple = ()
        self.link = None
        self._seq = 0                                           # 보낸 빔 값의 순번
        self._cmd_seq: Optional[int] = None                     # 적용한 명령이 계산에 쓴 빔 순번
        self._cmd_at: Optional[float] = None                    # 새 명령을 적용한 시각
        self._remote_belts = {dv.MAIN_BELT: 1.0, dv.OUTFEED_BELT: 1.0}
        self._remote_arms = {spec.name: 0.0 for spec in self.specs}
        self._remote_hold_since: Optional[float] = None         # 끝 구간 벨트가 선 시각 (ROS 2 제어)
        self._stale = False
        self.stale_stops = 0                                    # 명령이 끊겨 벨트를 세운 횟수
        self._latency = rc.LatencyMeter()
        self._next_actuators = 0.0
        self._link_notes: List[str] = []                        # 물리 스텝에서 생긴 알림 (프레임에서 띄움)
        self._estop = False                                     # 비상 정지 (line_cmd 의 estop): 로봇 팔을 그 자리에 멈춤
        self._remote_arm1 = False
        self._remote_repack = False
        self._remote_bolts = False                              # ROS 2 제어 (bolts): ARM #3 볼트 체결
        self.pickup_camera = None                               # Cam2 픽업 확인 (cams)
        self._open_link()
        # 제염 루프: USD 에 루프가 있고 Isaac Sim 안에서 제어할 때 제염 분기 벨트 끝의 드럼을 지우지 않고 세척대로
        # 보내 씻고 선량을 다시 재서 본선(합격) · 우회 터널(불합격)로 돌려보냅니다 (decon_runtime.py). ROS 2 제어에서도 제염 설비 내부는 이 제어기로 구동합니다.
        self.decon = None
        self._open_decon()
        self._set_arms({spec.name: 0.0 for spec in self.specs})
        self._open_monitor()
        self.ros = None                                         # ROS 2 발행 (intake_line.sh 는 기본으로 켬, --no-ros 로 끔)
        self._open_ros()
        self.patrol = None                                      # 순찰 Nova Carter (USD 에 있으면, INTAKE_PATROL)
        self._open_patrol()
        self._instrument()
        self._settle_gc()
        self._subscription = self._physx.subscribe_physics_step_events(self._on_physics_step)
        ACTIVE.append(self)

    # ------------------------------------------------------------------ 성능
    def _instrument(self) -> None:
        """하위 부분의 update · physics_step 을 구간 시간을 재는 것으로 감쌉니다 (perf_probe.SECTIONS, 호출마다 1 µs 남짓).
        PerfProbe 가 10 초 줄 · 튄 프레임 줄에 구간별 파이썬 시간을 붙입니다 ("step:" = 물리 스텝마다, ">" = 앞 구간 안)."""
        try:
            from .perf_probe import SECTIONS as S
        except Exception as exc:
            self.errors.append(f"구간 시간 재기 생략: {exc!r}")
            return
        pz, rp = self.palletizer, self.repack
        cell = getattr(rp, "cell", None)
        targets = [
            (self, "_on_physics_step", "step:all"), (self, "_remote_step", "step:ros"), (self, "_decon_step", "step:decon"),
            (self.controller, "update", "step:line"), (self.outfeed, "update", "step:line"),
            (pz, "physics_step", "step:arm1"), (rp, "physics_step", "step:repack"),
            (cell, "physics_step", "step:repack>lane"), (getattr(cell, "sealer", None), "physics_step", "step:repack>seal"),
            (self.inspection, "tick", "inspection"), (self.inspection, "observe", "inspection"),
            (self, "_send_live", "monitor_live"), (self, "_report_measurements", "report"),
            (pz, "update", "arm1"), (pz, "update_remote", "arm1"), (getattr(pz, "cell", None), "update", "arm1>forklift"),
            (rp, "update", "repack"), (cell, "update", "repack>overpack"), (getattr(cell, "sealer", None), "update", "repack>seal"),
            (self, "_decon_frame", "decon"), (self.stage_taps, "update", "monitor_taps"), (self, "_collect_exits", "exits"),
            (self, "_remote_frame", "ros"), (self.pickup_camera, "update", "ros>cam2"), (self, "_feed_frame", "feed"),
            (self, "_make_drum", "make_drum"),
        ]
        for obj, method, name in targets:
            S.instrument(obj, method, name)
        for reader in self.readers.values():
            S.instrument(reader, "read", "step:beams")
        if self.link is not None:                               # publish_monitor 는 모니터 보내는 스레드라 빼고
            for method in ("publish_beams", "publish_drum", "publish_actuators", "publish", "take"):
                S.instrument(self.link, method, "ros_io")

    @staticmethod
    def _settle_gc() -> None:
        """재생을 시작할 때 한 번: 쌓인 쓰레기를 치우고 지금 살아 있는 객체(Kit · 확장 · 라인 설정)를 gc 대상에서 뺍니다
        (gc.freeze). 재생 중의 전체 수집(gen 2)이 이 객체들을 다시 훑지 않아 가끔 수십 ~ 수백 ms 멈추던 것이 짧아집니다."""
        import gc

        gc.collect()
        gc.freeze()

    def _open_decon(self) -> None:
        from . import decon_loop as dl

        decon_spec = next((spec for spec in self.specs if spec.route == dv.DECON), None)
        if decon_spec is None or not self.stage.GetPrimAtPath(dl.decon_prim_path(self.spec.line_prim_path)):
            return
        if self.repack is None:
            self.errors.append("제염 루프 생략: 불합격 드럼을 보낼 재포장 라인(우회 터널)이 없습니다")
            return
        try:
            from .decon_runtime import DeconCell

            remove = None
            try:
                from intake_inspection.contamination import remove_contamination as remove
            except Exception as exc:                            # 얼룩 그림을 못 되돌려도 루프는 돕니다
                self.errors.append(f"제염 루프: 오염 지우기 생략: {exc!r}")
            spec = dl.load_decon(self.specs, self.repack.spec)
            self.decon = DeconCell(self.stage, spec, decon_spec, seed=self.mix.seed, dose_limit_msvh=self.mix.dose_limit_msvh,
                                   noise_sigma_ratio=self.mix.dose_noise_sigma_ratio, notify=self.notify, pose=self._pose,
                                   contamination=remove)
        except Exception as exc:
            self.errors.append(f"제염 루프 생략: {exc!r}")
            self.notify(f"[intake] 경고: 제염 루프를 쓰지 못합니다 ({exc!r}). 제염 분기 벨트 끝에서 넘긴 것으로 칩니다")
            return
        self.notify(f"[intake] 제염 루프: 제염 드럼을 세척대에서 {spec.wash_s:g} s 씻고 선량을 다시 재서 "
                    f"{self.mix.dose_limit_msvh:g} mSv/h 이상이면 우회 터널(재포장), 미만이면 본선(ARM #1)으로 보냅니다")

    def _start_inspection(self, mode: str, out_dir: Optional[Path]) -> None:
        from intake_inspection import inspection as ins
        from intake_inspection.live_inspection import LiveInspection

        if mode != "collect" and "cams" in self._requested_parts:
            # ROS 2 제어 (cams): 찍은 영상은 ROS 2 토픽으로 보내고 판정은 카메라 노드가 모델로 합니다 (검사 서버 없음)
            self.inspection = LiveInspection(self.mix, mode="relay", out_dir=out_dir, notify=self.notify)
            self._ins = ins
            self.inspection_mode = "relay"
            self.notify("[intake] 검사 영상은 ROS 2 토픽으로 보내고 판정은 ROS 2 카메라 노드(cam1 · entrance)가 모델로 합니다 "
                        "(INTAKE_CONTROL cams, 검사 서버 없음)")
            return
        try:
            self.inspection = LiveInspection(self.mix, mode="collect" if mode == "collect" else "live", out_dir=out_dir,
                                             notify=self.notify)
        except ConnectionError as exc:
            if mode == "live":
                raise
            self.notify(f"[intake] 검사 서버가 없어 모델 없이 돕니다 (외형 판정은 드럼에 정해 둔 값 사용): {exc}")
            return
        self._ins = ins
        self.inspection_mode = self.inspection.mode
        if self.inspection_mode == "live":
            info = self.inspection.server_info
            self.notify(f"[intake] 검사 서버 연결: 외형 모델 {', '.join(info.get('models', [])) or '없음'}, "
                        f"라벨 판독기 {'있음' if info.get('label_reader') else '없음'}")
        else:
            self.notify(f"[intake] 기준용 영상을 모읍니다: 드럼 {self.mix.count} 개 -> {self.inspection.out_dir}")

    # ------------------------------------------------------------------ ROS 2 제어
    def _open_link(self) -> None:
        """INTAKE_CONTROL 에 line 이 있으면 본선을 ROS 2 노드에 맡깁니다. 켜지 못하면 경고하고 Isaac Sim 안의 제어기로 돕니다."""
        from . import ros_bridge

        try:
            requested = self._requested_parts
            if "line" not in requested:
                return
            if not ros_bridge.enabled():
                raise RuntimeError("ROS 2 가 꺼져 있습니다 (INTAKE_ROS=on, intake_line.sh --ros 와 함께 씁니다)")
            ros_bridge._require_bridge()
            config = rc.load_config()
            parts, sections, skipped = self._link_parts(requested, config)
            belts = [dv.MAIN_BELT] + ([dv.OUTFEED_BELT] if self.end_stop is not None else [])
            self.link = rc.SimControlLink(config, belts=belts, diverters={spec.name: spec.arm_open_deg for spec in self.specs},
                                          routes=self.controller.routes, parts=parts, on_error=self._link_error)
            self.control_parts = parts
            if "cams" in parts:
                self.inspection.set_relay(self._relay_capture, manifest=lambda rows: self.link.publish("manifest", rows))
                if "pickup" in sections.get("_pickup", {}):
                    from .pickup_camera import PickupCamera

                    xy, top_z = sections["_pickup"]["pickup"]
                    self.pickup_camera = PickupCamera(self.stage, config.pickup_camera, xy, top_z)
            if "arm1" in parts:
                self.palletizer.set_remote(self.link.publish)
                self._remote_arm1 = True
            if "repack" in parts:
                self.repack.set_remote(self.link)
                self._remote_repack = True
            if "bolts" in parts:
                self.repack.cell.sealer.set_remote(self.link)
                self._remote_bolts = True
            if "forklift" in parts:                              # 주행 계산을 forklift_node.py 에 (cmd 가 끊기면 지게차를 세움)
                self.palletizer.cell.set_remote(self.link, config.forklift_cmd_timeout)
            if "arm1" in parts or "repack" in parts:            # 궤적 계획을 ROS 2 경로 계획 노드에 (없으면 계산 프로세스)
                from . import plan_worker

                plan_worker.shared(self.notify).attach_ros(self.link, config.plan_timeout)
            sections.pop("_pickup", None)
            self.link.publish_layout(rc.layout(
                self.specs, belt_names=belts, end_beam=dv.END_BEAM,
                feed=dict(interval_s=self.mix.interval_sec, count=self.mix.count, first_delay_s=self.mix.first_delay_sec),
                routing=self._routing_rules(), parts=parts, sections=sections))
            for note in skipped:
                self.notify(f"[intake] 경고: ROS 2 제어 {note}")
        except Exception as exc:
            from . import plan_worker

            if plan_worker._SHARED is not None:
                plan_worker._SHARED.detach_ros()
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:
                    pass
            self.link, self.control_parts = None, ()
            self._remote_arm1 = self._remote_repack = False
            if self._remote_bolts:
                self.repack.cell.sealer.set_remote(None)
                self._remote_bolts = False
            if self.palletizer is not None:
                self.palletizer.remote = None
                if self.palletizer.cell is not None and self.palletizer.cell.rig is None:
                    self.palletizer.cell.set_remote(None)
            if self.pickup_camera is not None:
                self.pickup_camera.close()
                self.pickup_camera = None
            self.errors.append(f"ROS 2 제어 생략: {exc!r}")
            self.notify(f"[intake] 경고: ROS 2 제어를 켜지 못해 Isaac Sim 안의 제어기로 돕니다: {exc}")
            return
        self.notify(f"[intake] ROS 2 제어 ({', '.join(self.control_parts)}): 판단은 ROS 2 노드가 합니다. 빔 값 {config.topic('beams')}, "
                    f"명령 {config.topic('line_cmd')}, 투입 {config.topic('feed')} (명령이 {config.command_timeout:g} s 끊기면 벨트를 세움)")

    def _relay_capture(self, record: Dict) -> None:
        """검사 연동이 장면을 찍었을 때 (저장 스레드): 찍은 일을 captures 로. 영상은 ros_bridge 가 header.stamp = image_stamp 로 보냄."""
        from .ros_bridge import stamp_parts

        if self.link is not None:
            self.link.publish("captures", dict(record, image_stamp=list(stamp_parts(record["stamp"]))))

    def _relay_cameras(self) -> List[str]:
        """ROS 2 카메라 노드가 판정하는 카메라 (ROS 2 로 영상을 꼭 보낼 카메라)."""
        if self.inspection is None or self.inspection_mode != "relay":
            return []
        return sorted({s.camera for s in self.inspection.plan.shots})

    def _link_parts(self, requested, config):
        """고른 부분 중 이 라인에서 쓸 수 있는 것과 layout 에 실을 배치. (부분들, 배치, 건너뛴 이유들)."""
        parts, sections, skipped = ["line"], {}, []
        if "cams" in requested:
            if self.inspection is None or self.inspection_mode != "relay":
                skipped.append("cams: 검사 연동이 꺼져 있어 카메라 노드로 넘길 영상이 없습니다 (--no-models 등)")
            else:
                from . import ros_bridge

                pickup = config.pickup_camera if self.end_stop is not None else None
                top_z = self.spec.belt_z + 0.884                    # 드럼 윗면 (overpack_cell.DRUM_HEIGHT_M)
                used = self._relay_cameras()
                images = ros_bridge.image_topics(ros_bridge.load_plan(required=used), used)
                sections.update(rc.cameras_section(self.inspection.plan, inspection=self._ins.model_spec(self.inspection.plan),
                                                   images=images, manifest_topic=config.topic("manifest"),
                                                   pickup=pickup, pickup_expected_z=top_z,
                                                   pickup_depth_topic=config.topic("cam2/depth")))
                if pickup is not None:
                    sections["_pickup"] = dict(pickup=(self.spec.world_xy(self.end_stop.stop_center, 0.0), top_z))
                parts.append("cams")
        if "arm1" in requested:
            if self.palletizer is None:
                skipped.append("arm1: 이 라인에 ARM #1 팔레타이저가 없습니다")
            else:
                from . import palletizer as pz

                order = {g: list(self.palletizer.book.order[g]) for g in pz.GRADES}          # J1 회전이 큰 자리부터
                sections.update(rc.arm1_section(self.palletizer.spec, order, grade_of_label=pz.GRADE_OF_LABEL, slots=pz.SLOTS))
                parts.append("arm1")
        if "repack" in requested:
            cell = None if self.repack is None else self.repack.cell
            if cell is None:
                skipped.append("repack: 재포장 라인(우회 터널 · ARM #2)이 없습니다")
            else:
                locator = {}
                for kind, reader in (("stand", cell.stand_reader), ("overpack", cell.overpack_reader)):
                    if reader is not None:
                        sp = reader.spec
                        locator[kind] = dict(max_attempts=int(sp.max_attempts), retry_s=float(sp.retry_s),
                                             nominal_xy=[float(v) for v in sp.nominal_xy], max_offset_m=float(sp.max_offset))
                # 덮개 · 볼트 체결: 체결 정지 지점 · 덮개 값과 상단 카메라로 먼저 재는지
                sections.update(rc.repack_section(self.repack.spec, cell.cell, locator=locator,
                                                  seal=None if cell.sealer is None else cell.sealer.spec,
                                                  camera=cell.eye is not None))
                parts.append("repack")
        if "bolts" in requested:
            cell = None if self.repack is None else self.repack.cell
            if cell is None or cell.sealer is None:
                skipped.append("bolts: 덮개 · 볼트 체결(ARM #3)이 없는 라인입니다")
            else:
                sections.update(rc.arm3_section(cell.sealer.spec))
                parts.append("bolts")
        if "forklift" in requested:
            if self.palletizer is None or self.palletizer.cell is None:
                skipped.append("forklift: 팔레트 교체 지게차 (Forklift C) 가 없는 라인입니다")
            elif self.palletizer.cell.rig is not None:
                skipped.append("forklift: 지게차가 이미 Isaac Sim 안에서 돌고 있습니다")
            else:
                parts.append("forklift")
        return tuple(parts), sections, skipped

    def _link_error(self, text: str) -> None:
        """ROS 2 제어 받기 스레드의 오류 (창 알림은 쓰지 않음)."""
        if len(self.errors) < 20:
            self.errors.append(text)
        print(f"[intake] ROS 2 제어: {text}", flush=True)

    def _report(self, text: str) -> None:
        """실행 중 난 오류: 요약(errors)에 남기고 처음 보는 것은 바로 로그에 찍습니다 (창 알림은 쓰지 않음).

        매 프레임 도는 곳의 오류는 except 로 삼켜 라인을 계속 돌리므로, 찍지 않으면 끝날 때 요약에서야 보입니다
        (2026-12-15: ROS 2 제어의 lid_ready 가 TypeError 로 빠졌는데 실행 중에는 아무것도 보이지 않았음).
        """
        if len(self.errors) < 20:
            self.errors.append(text)
        if text not in self._reported and len(self._reported) < 20:
            self._reported.add(text)
            print(f"[intake] 오류 (라인은 계속 돕니다, 같은 오류는 다시 찍지 않음): {text}", flush=True)

    def _routing_rules(self) -> Dict:
        """게이트 경로 규칙 (ROS 2 노드가 판정에 씀): 선량 한도, 외형 판정이 없을 때, 우회로 보낼 라벨 상태."""
        plan = self.inspection.plan if self.inspection is not None else None
        if plan is None:
            try:
                from intake_inspection import inspection as ins

                plan = ins.load_plan()
            except Exception as exc:
                self.errors.append(f"경로 규칙: 검사 설정을 읽지 못해 기본값을 씀: {exc!r}")
        return dict(dose_limit_msvh=self.mix.dose_limit_msvh,
                    on_no_result=plan.on_no_result if plan is not None else "divert",
                    label_divert_on=list(plan.label_divert_on) if plan is not None else [])

    def _remote_step(self, dt: float, beams: Dict[str, Dict[str, bool]]) -> None:
        """ROS 2 제어 (line), 물리 스텝마다: 빔 값을 보내고 받은 마지막 명령을 벨트 · 암에 씁니다. 명령이 끊기면 벨트를 세웁니다."""
        self._seq += 1
        extra = None
        if self._remote_repack:                                 # 터널 드럼 · 받침 빔 · 오버팩 팔레트 위치도 함께
            mouth = any(d["route"] == dv.BYPASS and d["xy"] is not None and self._bypass.past_junction(d["xy"]) != dv.DIVERT
                        for d in self.active)
            extra = self.repack.sense(self.time, mouth)
        self.link.publish_beams(self._seq, self.time, beams, extra)
        self._latency.sent(self._seq, self.time)
        cmd = self.link.latest_line_cmd()
        fresh = None
        if cmd is not None and cmd.seq != self._cmd_seq:
            self._cmd_seq, self._cmd_at = cmd.seq, self.time
            self._latency.applied(cmd.seq, self.time)
            self._remote_belts.update(cmd.belts)
            self._remote_arms.update(cmd.diverters)
            if cmd.estop != self._estop:
                self._link_notes.append(f"[intake] t={self.time:6.1f}s 비상 정지 {'걸림: 로봇 팔을 그 자리에 멈춥니다' if cmd.estop else '풀림'}")
            self._estop = cmd.estop
            fresh = cmd
        stale = self.time - (self._cmd_at if self._cmd_at is not None else 0.0) > self.link.config.command_timeout
        if stale != self._stale:
            self._stale = stale
            if stale:
                self.stale_stops += 1
                self._link_notes.append(f"[intake] t={self.time:6.1f}s 경고: ROS 2 제어 명령이 끊겨 본선 · 끝 구간 벨트를 세웁니다 "
                                        "(conveyor 노드를 띄웠는지 확인하세요)")
            else:
                self._link_notes.append(f"[intake] t={self.time:6.1f}s ROS 2 제어 명령을 다시 받습니다")
        # 벨트: 가감속 시간보다 빨리 바꾸지 않습니다 (구동기의 램프). 끊기면 0 으로.
        stop_time, start_time = (self.end_stop.stop_time, self.end_stop.start_time) if self.end_stop is not None else (0.3, 0.3)
        down, up = dt / stop_time, dt / start_time
        belts = {}
        for name in (dv.OUTFEED_BELT, dv.MAIN_BELT):
            want = 0.0 if stale else self._remote_belts[name]
            belts[name] = max(self._belt[name] - down, min(self._belt[name] + up, want))
        self._set_belts(belts[dv.OUTFEED_BELT], belts[dv.MAIN_BELT])
        # 분기 암: 스윙 속도보다 빨리 돌리지 않습니다
        angles = {}
        for spec in self.specs:
            now = self._arm_angle[spec.name] or 0.0
            step = spec.arm_open_deg / spec.arm_swing_time * dt
            angles[spec.name] = now + max(-step, min(step, self._remote_arms[spec.name] - now))
        self._set_arms(angles)
        if self.end_stop is not None:
            if self._belt[dv.OUTFEED_BELT] <= 0.0:
                if self._remote_hold_since is None:
                    self._remote_hold_since = self.time
            else:
                self._remote_hold_since = None
        # 로봇 팔: 비상 정지이거나 명령이 끊기면 그 자리에 멈춤 (계획한 궤적은 이어서)
        if self.palletizer is not None and self._remote_arm1:
            self.palletizer.estop = self._estop or stale
        if self._remote_repack:
            self.repack.apply_remote(self.time, dt, None if fresh is None else fresh.tunnel,
                                     None if fresh is None else fresh.lane, stale, self._estop or stale)
        if self._remote_bolts or (self._remote_repack and self.repack.cell.sealer is not None):
            self.repack.cell.sealer.estop = self._estop or stale         # ARM #3 · 볼트 러너도 그 자리에

    def _remote_gate(self, drum: Dict) -> None:
        """ROS 2 제어 (line), 드럼이 스캐너 게이트 중심을 지날 때: 경로는 정하지 않고 계측값과 외형 판정 입력을 보냅니다."""
        info = drum["info"]
        verdict = None
        if self.inspection is not None and self.inspection_mode == "live":
            verdict = self.inspection.verdict(info.index)
        if "cams" in self.control_parts:                        # 외형 판정은 카메라 노드가 conveyor 노드로 보냄
            inputs = dict(source="cameras", damaged=None, contaminated=None, label_status=None, hits=[],
                          preset=dict(damaged=bool(info.damaged), contaminated=bool(info.contaminated)))
        elif verdict is None:                                   # 모델 없음: 드럼을 뽑을 때 정한 파손 · 오염 여부
            inputs = dict(source="preset", damaged=bool(info.damaged), contaminated=bool(info.contaminated),
                          label_status=None, hits=[])
        else:
            inputs = dict(source="model", damaged=verdict["damaged"], contaminated=verdict.get("contaminated"),
                          label_status=(verdict["label"] or {}).get("status"), hits=[str(h) for h in verdict["hits"]])
        drum["verdict"] = verdict
        drum["measured_at"] = round(self.time, 3)
        self.measured += 1
        self.link.publish_drum("gate", info.index, self.time, dose_measured_msvh=float(info.dose_measured_msvh), **inputs)

    def _remote_frame(self) -> None:
        """ROS 2 제어 (line), 프레임마다: 경로 판정을 드럼에 적고, 투입 요청에 답하고, 구동기 상태를 보냅니다."""
        for note in self._link_notes[:]:
            self._link_notes.remove(note)
            self.notify(note)
        for index, route, reasons in self.link.take_routes():
            drum = next((d for d in self.active if d["index"] == index), None)
            if drum is None:
                self._report(f"ROS 2 제어: 라인에 없는 드럼 #{index} 의 경로 {route}")
                continue
            drum["route"], drum["reasons"] = route, list(reasons)
            drum["pending_report"] = True
        for request in self.link.take_feed_requests():
            if self.mix.count and self.spawned >= self.mix.count:
                request.answer(False, f"투입할 드럼이 더 없습니다 ({self.mix.count} 개 모두 투입)")
            elif not self._spawn_area_clear():
                if not self._holding:
                    self._holding = True
                    self.held_spawns += 1
                request.answer(False, "투입 자리에 드럼이 남아 있습니다")
            else:
                self._spawn(self.mix.drum(self.spawned + 1))
                request.answer(True, f"드럼 #{self.spawned}")
        if self.pickup_camera is not None:                      # Cam2 픽업 확인: 요청을 받을 때만 찍음
            for request in self.link.take("cam2/request"):
                self.pickup_camera.request(request)
            try:
                shot = self.pickup_camera.update()
            except Exception as exc:
                shot = None
                self._report(f"Cam2: {exc!r}")
            if shot is not None:                                # 깊이 영상은 cam2/depth 토픽으로, 찍은 일에는 그 stamp 만
                record, depth = shot
                if depth is not None:
                    try:
                        record["image_stamp"] = list(self.link.publish_image("cam2/depth", self.time, depth, "32FC1", "intake_cam2"))
                    except Exception as exc:
                        record["captured"] = False
                        self._report(f"Cam2 영상 보내기: {exc!r}")
                self.link.publish("captures", record)
        if self.time >= self._next_actuators:
            self._next_actuators = self.time + 1.0 / self.link.config.actuator_hz
            self.link.publish_actuators(dict(
                t=round(self.time, 3), belts={name: round(v, 4) for name, v in self._belt.items()},
                diverters={name: round(a or 0.0, 2) for name, a in self._arm_angle.items()},
                command_seq=self._cmd_seq, command_age_s=None if self._cmd_at is None else round(self.time - self._cmd_at, 4),
                stale=self._stale, estop=self._estop, latency=self._latency.summary()))

    def _holding_since(self) -> Optional[float]:
        """끝 구간 벨트가 완전히 선 시각 (돌고 있으면 None)."""
        if self.link is not None:
            return self._remote_hold_since
        return None if self.outfeed is None else self.outfeed.holding_since

    def _control_summary(self) -> Dict:
        if self.link is None:
            return dict(parts=[])
        return dict(parts=list(self.control_parts), link=self.link.summary(), latency_s=self._latency.summary(),
                    stale_stops=self.stale_stops, command_seq=self._cmd_seq, beams_sent=self._seq,
                    pickup_camera=None if self.pickup_camera is None else self.pickup_camera.summary())

    # ------------------------------------------------------------------ 검사 모니터
    def _open_monitor(self) -> None:
        """검사 모니터(monitoring/)로 보내는 쪽을 열고 실행 정보를 보냅니다. 꺼 두었거나 열지 못하면 보내지 않고 돕니다.

        ROS 2 제어(self.link)면 모니터에 직접 붙지 않고 같은 이벤트를 ROS 2 토픽(<namespace>/monitor)으로 냅니다.
        ROS 2 쪽 모니터 브리지 노드 (src/ 의 *_intake_monitor_bridge 패키지) 가 받아 모니터로 넘기고, 모니터는 따로 띄웁니다.
        """
        self.stage_taps = None                                  # 적재 · 재포장 탭 (monitor_taps.py)
        try:
            from monitoring import sim_publisher

            # 알림은 print (보내는 스레드에서 부르므로 창 알림을 쓰는 self.notify 는 넘기지 않습니다)
            if self.link is not None:
                topic = self.link.config.topic("monitor")
                self.monitor = sim_publisher.open_topic_publisher(self.link.publish_monitor, self.link.monitor_listeners,
                                                                  topic=topic)
                if self.monitor is not None:
                    self.notify(f"[intake] 검사 모니터: ROS 2 토픽 {topic} 으로 냅니다 (검사 모니터 브리지가 모니터로 넘김)")
            else:
                self.monitor = sim_publisher.open_publisher()
        except Exception as exc:                                # 모니터 때문에 라인이 서지 않게
            self.errors.append(f"검사 모니터 생략: {exc!r}")
            return
        if self.monitor is None:
            return
        plan = self.inspection.plan if self.inspection is not None else None
        info = self.inspection.server_info if self.inspection is not None else {}

        def items(seq):
            return [dict(name=i.name, camera=i.camera, upstream=round(float(i.upstream), 3)) for i in seq]

        self._monitor("run_started", source="isaac_sim", seed=self.mix.seed, interval_sec=self.mix.interval_sec,
                      count=self.mix.count, inspection=self.inspection_mode, dose_limit_msvh=self.mix.dose_limit_msvh,
                      views=items(plan.views) if plan else [], label_shots=items(plan.label_shots) if plan else [],
                      models=list(info.get("models") or (plan.models if plan is not None and self.inspection_mode == "relay" else [])))
        if self.inspection is not None:
            self.inspection.attach_monitor(self.monitor)
        if self.palletizer is not None or self.repack is not None:
            # ARM #1 · Forklift C · ARM #2 · ARM #3 의 결과를 드럼별 판단 근거와 사진으로 (읽기만 하고 제어에는 끼지 않음)
            try:
                from .monitor_taps import StageTaps

                self.stage_taps = StageTaps(self.monitor, palletizer=self.palletizer, repack=self.repack, stage=self.stage,
                                            notify=self.notify)
            except Exception as exc:
                self.errors.append(f"적재 · 재포장 모니터 생략: {exc!r}")

    def _monitor(self, method: str, *args, **fields) -> None:
        """모니터로 보낼 이벤트를 큐에 넣습니다 (막히지 않음)."""
        if self.monitor is None:
            return
        try:
            getattr(self.monitor, method)(*args, **fields)
        except Exception as exc:
            self._report(f"검사 모니터 {method}: {exc!r}")

    # ------------------------------------------------------------------ ROS 2 발행
    def _open_ros(self) -> None:
        """INTAKE_ROS=on 이면 로봇 관절 상태 · 검사가 찍은 사진 · /clock 을 ROS 2 로 보냅니다 (ros_bridge.py).
        켜지 못하면 경고만 하고 라인은 그대로 돕니다."""
        from . import ros_bridge

        try:
            if not ros_bridge.enabled():
                return
            required = self._relay_cameras() if "cams" in self.control_parts else []     # 카메라 노드가 판정할 영상
            self.ros = ros_bridge.RosBridge(self.stage, ros_bridge.load_plan(required=required), inspection=self.inspection,
                                            notify=self.notify)
        except Exception as exc:                                # ROS 때문에 라인이 서지 않게
            self.ros = None
            self.errors.append(f"ROS 2 발행 생략: {exc!r}")
            self.notify(f"[intake] 경고: ROS 2 발행을 켜지 못했습니다: {exc}")

    def _open_patrol(self) -> None:
        """USD 에 순찰 Nova Carter (build_intake_line.py --patrol) 가 있으면 함께 돌립니다 (nova_carter/intake_patrol.py).
        INTAKE_PATROL = on (내장 순찰, 기본) | ros (Nav2 순찰 노드) | off. 켜지 못하면 경고만 하고 라인은 그대로 돕니다."""
        try:
            isaacsim_dir = str(Path(__file__).resolve().parents[2])
            if isaacsim_dir not in sys.path:
                sys.path.append(isaacsim_dir)
            from nova_carter import intake_patrol as ip

            mode = ip.patrol_mode()
            if mode == "off" or not ip.present(self.stage):
                return
            from . import ros_bridge

            self.patrol = ip.IntakePatrol(self.stage, mode=mode, ros=ros_bridge.enabled(), notify=self.notify)
        except Exception as exc:
            self.patrol = None
            self.errors.append(f"순찰 Nova Carter 생략: {exc!r}")
            self.notify(f"[intake] 경고: 순찰 Nova Carter 를 켜지 못했습니다: {exc}")

    def _patrol_frame(self) -> None:
        """순찰 Carter 와 지게차가 서로를 봄: Carter 는 지게차가 가까우면 서고 지게차가 임무 중이면 에어락으로 비켜 서며,
        지게차는 Carter 가 길을 막으면 섬."""
        cell = getattr(self.palletizer, "cell", None) if self.palletizer is not None else None
        fork_xy = cell.forklift_xy() if cell is not None else None
        busy = bool(cell is not None and cell.forklift_busy())
        self.patrol.update(self.time, forklift_xy=fork_xy, forklift_busy=busy, estop=self._estop)
        if cell is not None:
            cell.set_other_robots({"nova_carter": self.patrol.xy})

    def _send_live(self) -> None:
        """모니터가 연결돼 있으면 D455 영상을 monitoring.yaml 의 live.hz 마다 보냅니다 (검사 연동의 렌더 제품을 같이 씀)."""
        if self.monitor is None or self.inspection is None:
            return
        try:
            cameras = self.inspection.cameras
            for camera in cameras.names:
                if self.monitor.want_live(camera, self.time):
                    rgb = cameras.grab_rgb(camera)
                    if rgb is not None:
                        self.monitor.live(camera, rgb, self.time)
        except Exception as exc:
            self._report(f"검사 모니터 실시간 영상: {exc!r}")

    # ------------------------------------------------------------------ 물리 스텝
    def _set_arms(self, angles: Dict[str, float]) -> None:
        for spec in self.specs:
            angle, last = angles[spec.name], self._arm_angle[spec.name]
            if last is None or abs(angle - last) > 1e-6:
                set_arm_angle(self.stage, spec, angle)
                self._arm_angle[spec.name] = angle

    def _set_belts(self, outfeed: float, main: float) -> None:
        for name, factor in ((dv.OUTFEED_BELT, outfeed), (dv.MAIN_BELT, main)):
            if name == dv.OUTFEED_BELT and self.end_stop is None:      # 끝 구간 벨트가 없는 라인 (ROS 2 제어에서만 부름)
                continue
            if factor < 1.0 or self._belt[name] < 1.0:
                self._belt_full_since[name] = self.time         # 정격으로 돌아온 시각
            self._belt[name] = factor
            if self._belt_written[name] is None or abs(factor - self._belt_written[name]) > 1e-6:
                set_belt_speed(self.stage, self.spec, name, factor)
                self._belt_written[name] = factor

    def _pose(self, path: str):
        pose = self._physx.get_rigidbody_transformation(path)
        if not pose.get("ret_val"):
            return None
        return pose["position"], pose["rotation"]               # (x, y, z), (qx, qy, qz, qw)

    def _on_physics_step(self, dt: float) -> None:
        if self._closed:
            return
        try:
            self.time += float(dt)
            self.steps += 1
            beams = {name: reader.read() for name, reader in self.readers.items()}
            if self.link is not None:                           # ROS 2 제어: 빔 값을 보내고 받은 명령을 씀
                self._remote_step(float(dt), beams)
            else:
                self._set_arms(self.controller.update(self.time, float(dt), beams))
                if self.outfeed is not None:
                    end = self.end_stop
                    self._set_belts(*self.outfeed.update(self.time, float(dt), beams[self.spec.name][dv.END_BEAM],
                                                         beams[end.entry_junction][end.entry_beam]))
            self.feed_time += float(dt) * self._belt[dv.MAIN_BELT]
            if self.palletizer is not None:
                self.palletizer.physics_step(float(dt))
            last = self.specs[-1]
            # 속도 확인은 그 벨트가 정격으로 돈 지 0.5 초가 지난 뒤에만 (세우거나 다시 돌리는 중에는 건너뜀)
            main_full = self.time - self._belt_full_since[dv.MAIN_BELT] > 0.5
            outfeed_full = self.time - self._belt_full_since[dv.OUTFEED_BELT] > 0.5
            for drum in self.active:
                pose = self._pose(drum["path"])
                if pose is None:
                    continue
                (x, y, z), (qx, qy, _, _) = pose
                s, t = self.spec.junction_st((x, y))
                if drum["xy"] is not None and dt > 0.0:
                    speed = math.hypot(x - drum["xy"][0], y - drum["xy"][1]) / dt
                    # 벨트 위를 곧게 가는 구간(게이트 앞, 마지막 분기점을 지난 뒤, 분기 벨트)의 속도가 벨트 속도와 같은지
                    if drum["settled"] and ((s < self.spec.scanner_s and main_full and self.time - drum["spawned_at"] > 1.0)
                                            or t > 4.0
                                            or (last.junction_st((x, y))[0] > 1.5 and abs(t) < 0.1 and outfeed_full)):
                        self.max_speed_error = max(self.max_speed_error, abs(speed - self.spec.belt_speed))
                drum["xy"], drum["z"] = (x, y), z
                drum["tilt_deg"] = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))))
                drum["settled"] = drum["settled"] or self.time - drum["spawned_at"] > 0.5
                # 로봇이 집는 중인 드럼(픽업 지점에 멈춘 뒤)은 벨트에서 들리는 것이 정상이라 높이 · 기울기 확인에서 뺍니다
                on_belt = self.palletizer is None or drum["stopped_at"] is None
                if on_belt:
                    self.max_tilt_deg = max(self.max_tilt_deg, drum["tilt_deg"])
                if drum["settled"] and on_belt:
                    self.max_height_error = max(self.max_height_error, abs(z - self.spec.belt_z))
                if drum["measured_at"] is None and s >= self.spec.scanner_s:
                    self._measure(drum)
            if self.repack is not None and not self._remote_repack:
                # 첫 분기 입구를 지나야 하는 드럼(우회 경로로 정해졌고 아직 입구를 벗어나지 않음)이 있으면 분기 벨트를 세우지 않습니다
                mouth = any(d["route"] == dv.BYPASS and d["xy"] is not None and self._bypass.past_junction(d["xy"]) != dv.DIVERT
                            for d in self.active)
                self.repack.physics_step(self.time, float(dt), mouth)
            if self.decon is not None:
                self._decon_step(float(dt))
        except Exception as exc:                                # 콜백에서 난 오류로 시뮬레이션이 멈추지 않게
            self._report(f"물리 스텝: {exc!r}")

    def _decon_step(self, dt: float) -> None:
        """제염 루프 (물리 스텝마다): 본선 · 터널 드럼 위치로 합류 자리를 보고, 끝 구간 · 터널 동쪽 벨트 속도를 합류 모듈이 따릅니다."""
        from .bypass_tunnel import EAST_BELT

        decon_spec = self.decon.branch
        on_line = [d["xy"] for d in self.active if d["xy"] is not None]
        approaching = [d["xy"] for d in self.active if d["xy"] is not None and d["route"] == dv.DECON and not d.get("decon")]
        mouth = any(d["route"] == dv.DECON and not d.get("decon") and d["xy"] is not None and decon_spec.past_junction(d["xy"]) != dv.DIVERT
                    for d in self.active)
        tunnel = [d["xy"] for d in self.repack.drums if d.get("xy") is not None]
        host = dict(main=self._belt[dv.OUTFEED_BELT] if self.end_stop is not None else self._belt[dv.MAIN_BELT],
                    tunnel=self.repack._applied[EAST_BELT] if self._remote_repack else self.repack.controller.factor[EAST_BELT])
        self.decon.physics_step(self.time, dt, approaching=approaching, main=on_line, tunnel=tunnel, host=host, mouth_busy=mouth,
                                hold=self._estop or (self.link is not None and self._stale))

    def _measure(self, drum: Dict) -> None:
        """스캐너 게이트: 선량 계측값과 외형 · 오염 판정으로 경로를 정해 제어기에 줄 세웁니다."""
        if self.link is not None:                               # ROS 2 제어: 경로는 conveyor 노드가 정함
            self._remote_gate(drum)
            return
        info = drum["info"]
        verdict = None
        if self.inspection is not None and self.inspection_mode == "live":
            verdict = self.inspection.verdict(info.index)
        if verdict is None:                                     # 모델 없음: 드럼을 뽑을 때 정한 파손 · 오염 여부를 씁니다
            route, reasons = self.mix.decide(info)
        else:
            label = verdict["label"] or {}
            route, reasons = self._ins.decide(self.inspection.plan, info.dose_measured_msvh, self.mix.dose_limit_msvh,
                                              verdict["damaged"], label.get("status"), verdict["hits"],
                                              contaminated=verdict.get("contaminated"))
        if route not in self.controller.routes:                 # 그 분기가 없는 라인 (decon_diverter 를 지운 설정)
            reasons = reasons + [f"{route} 분기 없음"]
            route = dv.BYPASS
        drum["verdict"] = verdict
        drum["route"] = route
        drum["reasons"] = reasons
        drum["measured_at"] = round(self.time, 3)
        self.measured += 1
        drum["pass_index"] = self.controller.request(route)
        drum["pending_report"] = True                           # USD 쓰기와 알림은 프레임 쪽에서

    # ------------------------------------------------------------------ 프레임
    def update(self) -> None:
        if self._closed:
            return
        if self._arming:
            self._arm_drums()
        if self.inspection is not None:
            self.inspection.tick(self.time)                     # 검사 카메라를 렌더할지 (intake_line.sh: 찍을 때만)
            if self.spawned == 0:
                self.inspection.observe_empty()
            for drum in self.active:
                if drum["xy"] is not None and drum["measured_at"] is None:
                    s, _ = self.spec.junction_st(drum["xy"])
                    self.inspection.observe(drum["index"], self.spec.scanner_s - s, drum["xy"], self.time)
        self._send_live()
        self._report_measurements()
        if self.palletizer is not None:
            try:
                waiting = next((d for d in self.active if d["stopped_at"] is not None), None)
                if self._remote_arm1:                           # ROS 2 제어 (arm1): arm1 노드의 작업만
                    gone = self.palletizer.update_remote(self.time, self.steps, {d["index"]: d for d in self.active},
                                                         self.link.take("arm1/job"))
                else:
                    gone = self.palletizer.update(self.time, self.steps, waiting)
                for index in gone:
                    drum = next((d for d in self.active if d["index"] == index), None)
                    if drum is not None:                        # 로봇이 못 집은 드럼: 대역이 치웁니다
                        self._finish(drum, dv.STRAIGHT, None, taken_by="stand_in")
            except Exception as exc:
                self._report(f"팔레타이저: {exc!r}")
        if self.repack is not None:
            try:
                self.repack.update(self.time, jobs=self.link.take("arm2/job") if self._remote_repack else ())
            except Exception as exc:
                self._report(f"재포장: {exc!r}")
        if self.decon is not None:
            try:
                self._decon_frame()
            except Exception as exc:
                self._report(f"제염 루프: {exc!r}")
        if getattr(self, "stage_taps", None) is not None:       # 검사 모니터의 적재 · 재포장 탭 (오류는 taps 안에서 삼킴)
            self.stage_taps.update(self.time, self.active)
        if self.patrol is not None:
            try:
                self._patrol_frame()
            except Exception as exc:
                self._report(f"순찰: {exc!r}")
        self._collect_exits()
        if self.link is not None:                               # ROS 2 제어: 투입은 feed 서비스를 받을 때만
            self._remote_frame()
            return
        if self.feed is None:
            self._attach_feed()
        if self.feed:                                           # 투입 버퍼: 미리 만들어 줄 세운 드럼을 넘겨받음
            self._feed_frame()
            return
        if self.feed_time >= self.next_spawn and (self.mix.count == 0 or self.spawned < self.mix.count):
            if self._spawn_area_clear():
                self._spawn(self.mix.drum(self.spawned + 1))
                self.next_spawn += self.mix.interval_sec
            elif not self._holding:
                self._holding = True
                self.held_spawns += 1
                self.notify("[intake] 투입 자리에 드럼이 남아 있어 다음 드럼을 미룹니다")

    def _decon_frame(self) -> None:
        """제염 루프에서 나온 드럼: 합격은 본선 드럼으로 되돌리고 (픽업 지점 -> ARM #1), 불합격은 우회 터널로 넘깁니다."""
        back, tunnel, lost = self.decon.update(self.time)
        for drum in back:                                       # 본선 합류 모듈 가운데에 섬: 끝 구간 벨트가 실어 감
            drum.update(stopped_at=None, settled=True)
            self.active.append(drum)
            if self.link is not None:
                self.link.publish_drum("decon_rejoined", drum["index"], self.time, decon=dict(drum["decon"]))
        for drum in tunnel:                                     # 터널 합류 모듈 가운데에 섬: 굽이 뒤 벨트가 핫셀 받침으로
            self.repack.receive(drum, self.time)
            self._finish(drum, dv.DECON, None, taken_by="tunnel")
        for drum, why in lost:
            self._finish(drum, None, why)

    def _spawn_area_clear(self) -> bool:
        sx, sy = self.spec.spawn_xy
        clear = 2.0 * self.spec.drum_rim_radius + 0.30
        ok = all(d["xy"] is None and self.time - d["spawned_at"] > 2.0 or
                 d["xy"] is not None and math.hypot(d["xy"][0] - sx, d["xy"][1] - sy) > clear for d in self.active)
        if ok:
            self._holding = False
        return ok

    def _asset_path(self) -> str:
        real = self.stage.GetRootLayer().realPath
        return os.path.relpath(DRUM_USD, Path(real).parent) if real else str(DRUM_USD)

    # ------------------------------------------------------------------ 투입 버퍼 (feed_buffer.py)
    def _attach_feed(self) -> None:
        from . import feed_buffer as fb

        self.feed = False
        try:
            config = fb.load_config()
            if not config.enabled:
                return
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                fb.build_extension(self.stage, self.feed_path, self.spec, config.batch * config.pitch + 0.6)
            self._feed_config, self._fb = config, fb
            self.feed = fb.FeedQueue(config.pitch, self.spec.belt_speed)
            self.notify(f"[intake] 투입 버퍼: 본선 벨트를 뒤로 {config.batch * config.pitch + 0.6:.1f} m 늘리고 드럼을 "
                        f"{config.batch} 개씩 미리 만들어 줄 세움 (간격 {config.pitch:.2f} m)")
        except Exception as exc:
            self.feed = False
            self.errors.append(f"투입 버퍼를 쓰지 못함 (투입할 때마다 만듦): {exc!r}")

    @property
    def feed_path(self) -> str:
        return f"{self.spec.prim_path}/FeedBuffer"

    def _feed_frame(self) -> None:
        queue, fb = self.feed, self._fb
        made = self.spawned + len(queue.items)
        if not queue.items and (self.mix.count == 0 or made < self.mix.count):
            # 줄이 비었음: 다음 묶음을 한꺼번에 만듭니다 (프레임이 튀는 것은 이때 한 번)
            n = self._feed_config.batch if self.mix.count == 0 else min(self._feed_config.batch, self.mix.count - made)
            items = []
            for k in range(n):
                info = self.mix.drum(made + k + 1)
                xy = fb.slot_xy(self.spec.spawn_xy, self.spec.main_dir, (k + 1) * queue.pitch)
                items.append(dict(info=info, path=self._take_drum(info, xy)))
            queue.fill(items)
            self.notify(f"[intake] t={self.time:6.1f}s 투입 버퍼: 드럼 #{made + 1} ~ #{made + n} ({n} 개)를 줄 세움")
        moved, front = queue.advance(self.feed_time, self.next_spawn, self._spawn_area_clear)
        if front is not None:
            self._spawn(front["info"], prepared=front["path"])
            self.next_spawn += self.mix.interval_sec
        if moved:
            fb.move(self.stage, queue, self.spec)

    def _spawn(self, info, prepared: Optional[str] = None) -> None:
        """드럼 하나를 본선에 올립니다. prepared: 투입 버퍼가 미리 만들어 투입 위치까지 옮긴 드럼 (kinematic -> 동적).
        투입 버퍼 없이 (ROS 2 제어 등) 미리 만든 드럼을 쓰면 투입 위치로 옮기고 물리 스텝이 한 번 지난 뒤 동적으로 바꿉니다
        (_arm_drums: 바닥 아래에서 옮기는 것과 동적으로 바꾸는 것을 한 프레임에 하면 PhysX 가 옮기기 전에 놓을 수 있음)."""
        index = info.index
        path = f"{self.drums_root}/Drum_{index:04d}"
        pooled = self._unpool(index) if prepared is None else None
        sx, sy = self._spawn_xy(info)
        if pooled is not None:
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                prim = self.stage.GetPrimAtPath(pooled)
                set_changed(prim.GetAttribute("xformOp:translate"), Gf.Vec3d(sx, sy, self.spec.belt_z + 0.002))
            self._arming.append((pooled, self.steps))
        elif prepared is None:
            self._make_drum(info)
        else:
            speed = self.spec.belt_speed * self._belt[dv.MAIN_BELT]
            with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
                prim = self.stage.GetPrimAtPath(prepared)
                set_changed(prim.GetAttribute("xformOp:translate"), Gf.Vec3d(sx, sy, self.spec.belt_z + 0.002))
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(False)
                set_changed(UsdPhysics.RigidBodyAPI(prim).CreateVelocityAttr(),        # physx_output.set_changed 참고
                            Gf.Vec3f(speed * self.spec.main_dir[0], speed * self.spec.main_dir[1], 0.0))
        self._spawned(info, path)

    def _jitter(self, info):
        """(옆 위치 m, 방향 도): 기준용 영상을 모을 때만 드럼마다 조금씩 흔듭니다 (inspection.yaml 의 calibration.jitter)."""
        pose_jitter = getattr(self.inspection, "pose_jitter", None)
        return pose_jitter(info.index) if pose_jitter is not None else (0.0, 0.0)

    def _spawn_xy(self, info):
        """드럼을 본선에 올리는 자리: 투입 위치 + 벨트 옆 방향 흔들기 (모을 때만)."""
        lateral = self._jitter(info)[0]
        (sx, sy), (dx, dy) = self.spec.spawn_xy, self.spec.main_dir
        return sx - lateral * dy, sy + lateral * dx

    def _arm_drums(self) -> None:
        """투입 위치로 옮긴 미리 만든 드럼: 그 뒤 물리 스텝이 지났으면 (kinematic 이 그 자리에 섬) 동적으로 바꾸고 벨트 속도를 줍니다."""
        speed = self.spec.belt_speed * self._belt[dv.MAIN_BELT]
        later = []
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            for path, step in self._arming:
                if self.steps <= step:
                    later.append((path, step))
                    continue
                prim = self.stage.GetPrimAtPath(path)
                if not prim:
                    continue
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(False)
                set_changed(UsdPhysics.RigidBodyAPI(prim).CreateVelocityAttr(),
                            Gf.Vec3f(speed * self.spec.main_dir[0], speed * self.spec.main_dir[1], 0.0))
        self._arming = later

    def _pool_xy(self, k: int):
        """미리 만든 드럼 k (0 부터) 를 세워 둘 자리: 투입 위치 뒤쪽 바닥 아래에 10 개씩 줄 (간격 0.8 m, 서로 닿지 않음)."""
        row, col = divmod(k, 10)
        back, side = 1.0 + 0.8 * col, 0.8 * (row - 3)
        (sx, sy), (dx, dy) = self.spec.spawn_xy, self.spec.main_dir
        return (sx - back * dx - side * dy, sy - back * dy + side * dx)

    def _prebuild(self) -> None:
        """재생을 시작할 때 드럼 prebuild 개 (feed_buffer.yaml, 70) 를 한꺼번에 만들어 바닥 아래 (rigid_park.PARK_Z) 에 kinematic 으로
        세워 둡니다. 투입할 때는 옮기기만 하므로 재생 중에 prim 을 만들지 않습니다 (만들 때마다 수십 ~ 수백 ms 튀고, 만든 뒤
        PhysX 가 장면을 다시 읽음). 다 쓰면 그 뒤 드럼은 전처럼 쓸 때 만듭니다. 꺼낼 때까지 숨겨 렌더 장면에서 뺍니다 (_unpool).
        INTAKE_POOL_STATIC=on 이면 꺼낼 때까지 강체도 꺼 둡니다 (rigid_park.pool_static: kinematic 이어도 omni.physx.fabric 이 물리
        스텝마다 자세를 Fabric 에 씀). 만든 프레임에 함께 끄므로 PhysX 는 처음부터 정적 물체로 읽습니다."""
        from . import feed_buffer as fb

        try:
            n = fb.load_config().prebuild
        except Exception as exc:
            self.errors.append(f"드럼 미리 만들기 생략: {exc!r}")
            return
        if self.mix.count:
            n = min(n, self.mix.count)
        if n <= 0:
            return
        start = perf_counter()
        static = park.pool_static()
        self._pool_static = static
        for k in range(n):
            info = self.mix.drum(k + 1)
            path = self._make_drum(info, xy=self._pool_xy(k), kinematic=True, z=park.PARK_Z)
            park.set_visible(self.stage, path, False)
            if static:
                park.set_body_enabled(self.stage, path, False)
            self._pool[info.index] = path
        self.notify(f"[intake] 드럼 {n} 개 (#1 ~ #{n}) 를 미리 만들어 바닥 아래에 숨겨 세워 둠 ({perf_counter() - start:.1f} s): "
                    f"투입할 때는 옮기고 보이게만 합니다"
                    + (" (꺼낼 때까지 강체도 끔: INTAKE_POOL_STATIC=on)" if static else ""))

    def _unpool(self, index: int) -> Optional[str]:
        """미리 만든 드럼을 꺼내 보이게 합니다 (없으면 None). 강체를 꺼 두었으면 다시 켭니다 (kinematic 그대로: 부르는 쪽이 옮긴 자리에서
        PhysX 가 새로 만들고, 투입할 때 동적으로 바꿈)."""
        path = self._pool.pop(index, None)
        if path is not None:
            park.set_visible(self.stage, path, True)
            if getattr(self, "_pool_static", False):
                park.set_body_enabled(self.stage, path, True)
        return path

    def _drum_serial(self, path: str) -> Optional[str]:
        """드럼 prim 경로 (…/Drum_0012) 의 일련번호 (drum_mix: n 번째 드럼은 seed 와 n 만으로 정해짐)."""
        name = str(path).rsplit("/", 1)[-1]
        if not name.startswith("Drum_") or not name[5:].isdigit():
            return None
        return self.mix.drum(int(name[5:])).serial

    def _take_drum(self, info, xy) -> str:
        """투입 버퍼에 줄 세울 드럼: 미리 만든 것이면 그 자리로 옮기고 (kinematic 그대로), 없으면 만듭니다."""
        path = self._unpool(info.index)
        if path is None:
            return self._make_drum(info, xy=xy, kinematic=True)
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            set_changed(self.stage.GetPrimAtPath(path).GetAttribute("xformOp:translate"),
                        Gf.Vec3d(float(xy[0]), float(xy[1]), self.spec.belt_z + 0.002))
        return path

    def _make_drum(self, info, xy=None, kinematic: bool = False, z: Optional[float] = None) -> str:
        """드럼 prim 을 만듭니다 (에셋 참조, 무게, 라벨, 파손 형상, 오염 얼룩). kinematic: 투입 버퍼에 줄 세우거나 미리 만들어
        바닥 아래 (z) 에 세워 둘 것 (서 있음)."""
        index = info.index
        path = f"{self.drums_root}/Drum_{index:04d}"
        sx, sy = xy if xy is not None else self._spawn_xy(info)
        half = math.radians(self.mix.drum_yaw_deg + self._jitter(info)[1]) / 2.0
        speed = 0.0 if kinematic else self.spec.belt_speed * self._belt[dv.MAIN_BELT]
        velocity = (speed * self.spec.main_dir[0], speed * self.spec.main_dir[1])
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            if not self.stage.GetPrimAtPath(self.drums_root):
                UsdGeom.Scope.Define(self.stage, self.drums_root)
            prim = self.stage.DefinePrim(path, "Xform")
            prim.GetReferences().AddReference(self._asset_path())
            prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(sx, sy, self.spec.belt_z + 0.002 if z is None else float(z)))
            prim.GetAttribute("xformOp:orient").Set(Gf.Quatd(math.cos(half), 0.0, 0.0, math.sin(half)))
            UsdPhysics.MassAPI(prim).GetMassAttr().Set(float(info.mass_kg))
            UsdPhysics.RigidBodyAPI(prim).CreateVelocityAttr(Gf.Vec3f(velocity[0], velocity[1], 0.0))
            if kinematic:
                UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
            # 선 벨트 위에서 잠든 드럼은 벨트가 다시 돌아도 깨어나지 않으므로 잠들지 않게 둡니다.
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateSleepThresholdAttr(0.0)
            try:
                _drum_dent().apply_label(self.stage, path, info.label, info.serial)
            except Exception as exc:                            # 바코드 라벨을 못 만들면 라벨 종류만 맞춥니다
                try:
                    prim.GetVariantSets().GetVariantSet("label").SetVariantSelection(info.label)
                except Exception:
                    pass
                if not any("라벨" in e for e in self.errors):
                    self.errors.append(f"일련번호 라벨 생략: {exc}")
            if info.damage and self._damage is not None:
                try:
                    self._damage(self.stage, path, info.damage, seed=info.damage_seed, face_deg=info.damage_face_deg)
                except Exception as exc:
                    self.errors.append(f"드럼 {index} 파손 형상 실패: {exc!r}")
            if info.contaminated and self._contaminate is not None:
                try:
                    self._contaminate(self.stage, path, info.contamination_seed)
                except Exception as exc:
                    self.errors.append(f"드럼 {index} 오염 얼룩 실패: {exc!r}")
            for name, kind, value in (("drum:index", Sdf.ValueTypeNames.Int, index),
                                      ("drum:grade", Sdf.ValueTypeNames.String, info.grade),
                                      ("drum:dose_msvh", Sdf.ValueTypeNames.Float, info.dose_msvh),
                                      ("drum:dose_outlier", Sdf.ValueTypeNames.Bool, info.dose_outlier),
                                      ("drum:contaminated", Sdf.ValueTypeNames.Bool, info.contaminated)):
                prim.CreateAttribute(name, kind, custom=True).Set(value)
        return path

    def _spawned(self, info, path: str) -> None:
        """본선에 올린 드럼을 기록하고 알립니다."""
        index = info.index
        self.spawned += 1
        self.active.append(dict(index=index, path=path, info=info, spawned_at=round(self.time, 3), xy=None, z=None,
                                tilt_deg=0.0, settled=False, route=None, reasons=[], measured_at=None, pass_index=None,
                                pending_report=False, verdict=None, stopped_at=None))
        if self.inspection is not None:
            self.inspection.track(info)
        self._monitor("spawn", index, label=info.label, serial=info.serial, grade=info.grade, damage=info.damage,
                      contaminated=info.contaminated, dose_measured_msvh=info.dose_measured_msvh)
        self.line.CreateAttribute("intake:spawned", Sdf.ValueTypeNames.Int, custom=True).Set(self.spawned)
        if self.link is not None:
            self.link.publish_drum("fed", index, self.time, serial=info.serial, mass_kg=float(info.mass_kg), grade=info.grade)
        self.notify(f"[intake] t={self.time:6.1f}s 투입  {info.describe()}")

    def _report_measurements(self) -> None:
        for drum in self.active:
            if not drum["pending_report"]:
                continue
            drum["pending_report"] = False
            info = drum["info"]
            prim = self.stage.GetPrimAtPath(drum["path"])
            if prim:
                prim.CreateAttribute("drum:dose_measured_msvh", Sdf.ValueTypeNames.Float, custom=True).Set(info.dose_measured_msvh)
                prim.CreateAttribute("drum:route", Sdf.ValueTypeNames.String, custom=True).Set(drum["route"])
                prim.CreateAttribute("drum:route_reasons", Sdf.ValueTypeNames.String, custom=True).Set("; ".join(drum["reasons"]))
            where = _ROUTE_KO[drum["route"]] + (" (" + ", ".join(drum["reasons"]) + ")" if drum["reasons"] else "")
            seen = ""
            verdict = drum["verdict"]
            if verdict is not None:
                shape = {True: "이상", False: "정상", None: "판정 없음"}[verdict["damaged"]]
                label = verdict["label"]
                read = "못 읽음" if label is None else f"{_LABEL_KO.get(label['kind'], label['kind'])} {label['serial'] or '-'} {label['status']}"
                stain = {True: "있음", False: "없음", None: "판정 없음"}[verdict.get("contaminated")]
                seen = f", 외형 {shape}, 오염 {stain}, 라벨 {read}"
                if prim:
                    prim.CreateAttribute("drum:model_damaged", Sdf.ValueTypeNames.String, custom=True).Set(shape)
                    prim.CreateAttribute("drum:model_contaminated", Sdf.ValueTypeNames.String, custom=True).Set(stain)
                    prim.CreateAttribute("drum:label_read", Sdf.ValueTypeNames.String, custom=True).Set(read)
            self.line.CreateAttribute("intake:last_gate_result", Sdf.ValueTypeNames.String, custom=True).Set(
                f"#{info.index} {info.dose_measured_msvh:.2f} mSv/h{seen} -> {where}")
            self.notify(f"[intake] t={self.time:6.1f}s 게이트 #{info.index} 선량 {info.dose_measured_msvh:.2f} mSv/h{seen} -> {where}")
            if "cams" in self.control_parts:
                continue                                        # 외형 판정은 ROS 2 카메라 노드: 모니터에는 브리지가 보냄
            if verdict is not None:                             # 모델 판정
                judged = dict(damaged=verdict["damaged"], contaminated=verdict.get("contaminated"), hits=verdict["hits"],
                              stain_hits=verdict.get("stain_hits"), label_status=(verdict["label"] or {}).get("status"),
                              source="model")
            else:                                               # 모델 없음: 드럼을 뽑을 때 정한 값
                judged = dict(damaged=bool(info.damaged), contaminated=bool(info.contaminated), source="preset")
            self._monitor("verdict", info.index, route=drum["route"], reasons=list(drum["reasons"]),
                          dose_measured_msvh=info.dose_measured_msvh, dose_limit_msvh=self.mix.dose_limit_msvh, **judged)

    def _collect_exits(self) -> None:
        end = self.end_stop
        for drum in list(self.active):
            if drum["xy"] is None:
                continue
            exit_route = dv.line_exit(self.specs, drum["xy"])
            off_belt = drum["z"] < self.spec.belt_z - 0.20 or not dv.line_contains(self.specs, drum["xy"])
            if end is not None:
                # 끝 구간 정지: 본선 끝에서는 드럼이 멈춰 기다리다가, 집어 가면 끝난 것으로 칩니다.
                exit_route = None if exit_route == dv.STRAIGHT else exit_route
                s, t = self.spec.junction_st(drum["xy"])
                if drum["stopped_at"] is None:
                    if (self._holding_since() is not None and abs(t) <= self.spec.half_width
                            and abs(s - end.stop_center) < 2.0 * self.spec.drum_body_radius):
                        drum["stopped_at"] = round(self._holding_since(), 3)
                        drum["pickup_error_m"] = round(math.hypot(s - end.stop_center, t), 4)
                        self.max_pickup_error = max(self.max_pickup_error, drum["pickup_error_m"])
                        self.line.CreateAttribute("intake:waiting_at_pickup", Sdf.ValueTypeNames.Int, custom=True).Set(drum["index"])
                        if self.link is not None:
                            self.link.publish_drum("at_pickup", drum["index"], self.time, error_m=drum["pickup_error_m"])
                        self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{drum['index']} 픽업 지점에 정지 "
                                    f"(오차 {drum['pickup_error_m'] * 1000.0:.0f} mm) -> 끝 구간 벨트 멈춤")
                else:
                    waited = self.time - drum["stopped_at"]
                    lifted = drum["z"] > self.spec.belt_z + 0.08 or off_belt or drum["tilt_deg"] > TILT_LIMIT_DEG
                    if self.palletizer is None and end.takeaway_after > 0.0 and waited >= end.takeaway_after:
                        self._finish(drum, dv.STRAIGHT, None, taken_by="stand_in")
                        continue
                    if lifted:                                  # 로봇 등 다른 것이 가져감: 드럼 prim 은 그대로 둡니다
                        self._finish(drum, dv.STRAIGHT, None, taken_by="external")
                        continue
            lost = None
            if drum["tilt_deg"] > TILT_LIMIT_DEG:
                lost = f"넘어짐 ({drum['tilt_deg']:.0f} 도)"
            elif off_belt:
                lost = "벨트를 벗어남"
            if exit_route is None and lost is None:
                continue
            if exit_route == dv.BYPASS and lost is None and self.repack is not None:
                self.repack.receive(drum, self.time)            # 굽이 · 핫셀 받침으로 (드럼 prim 은 그대로)
                self._finish(drum, exit_route, None, taken_by="tunnel")
                continue
            if exit_route == dv.DECON and lost is None and self.decon is not None and drum.get("line_exit") is None:
                drum["line_exit"] = dv.DECON                    # 제염 루프로 (드럼 prim 은 그대로, 끝나면 본선 · 터널로 돌아옴)
                self.active.remove(drum)
                self.decon.receive(drum, self.time)
                if self.link is not None:
                    self.link.publish_drum("decon_entered", drum["index"], self.time)
                continue
            self._finish(drum, exit_route, lost)

    def _finish(self, drum: Dict, exit_route: Optional[str], lost: Optional[str], taken_by: Optional[str] = None) -> None:
        info = drum["info"]
        sensor = next((d for d in self.controller.done if d.index == drum["pass_index"]), None)
        record = dict(
            index=info.index, serial=info.serial, label=info.label, grade=info.grade, mass_kg=info.mass_kg,
            damage=info.damage, contaminated=info.contaminated, dose_msvh=info.dose_msvh, dose_outlier=info.dose_outlier,
            dose_measured_msvh=info.dose_measured_msvh, route=drum["route"], reasons=drum["reasons"],
            exit=exit_route, lost=lost, sensor_exit=None if sensor is None else sensor.exited_via,
            arm_ready=None if sensor is None else sensor.arm_ready,
            spawned_at=drum["spawned_at"], measured_at=drum["measured_at"], finished_at=round(self.time, 3),
        )
        # 제염 루프를 지난 드럼은 분기 벨트 끝(line_exit)으로 확인합니다 (그 뒤 본선 · 터널로 돌아와 끝남)
        entered = drum.get("line_exit") or exit_route
        record["line_exit"] = entered
        if drum.get("decon") is not None:
            record["decon"] = dict(drum["decon"])
        if self.link is not None:                               # ROS 2 제어: 센서 확인은 conveyor 노드가 함
            record["ok"] = bool(lost is None and entered == drum["route"])
        else:
            record["ok"] = bool(lost is None and entered == drum["route"] and record["sensor_exit"] == drum["route"])
        if drum["stopped_at"] is not None:                      # 픽업 지점에 멈췄던 드럼
            record.update(stopped_at=drum["stopped_at"], waited_s=round(self.time - drum["stopped_at"], 3),
                          pickup_error_m=drum["pickup_error_m"], taken_by=taken_by)
            if self.line.HasAttribute("intake:waiting_at_pickup"):
                self.line.RemoveProperty("intake:waiting_at_pickup")
        verdict = drum["verdict"]
        if verdict is not None:
            label = verdict["label"] or {}
            record.update(model_damaged=verdict["damaged"], model_contaminated=verdict.get("contaminated"),
                          model_hits=verdict["hits"], model_score_ratio=verdict["score_ratio"],
                          model_missing=verdict["missing"], model_waited_ms=verdict["waited_ms"],
                          label_status=label.get("status"), label_kind=label.get("kind"), label_serial=label.get("serial"),
                          label_ok=bool(label.get("status") == "PASS" and label.get("kind") == info.label
                                        and label.get("serial") == info.serial))
        if self.inspection is not None:
            self.inspection.finish(info.index, dict(truth_damage=info.damage, truth_contaminated=info.contaminated, truth_label=info.label, truth_serial=info.serial,
                                                    route=drum["route"], exit=exit_route))
        self.finished.append(record)
        if self.link is not None:
            self.link.publish_drum("exit", info.index, self.time, exit=entered, final_exit=exit_route, lost=lost, taken_by=taken_by,
                                   route=drum["route"], ok=record["ok"])
        decon = drum.get("decon") or {}
        extra = dict(decon=decon.get("outcome"), decon_dose_msvh=decon.get("dose_measured_msvh")) if decon else {}
        self._monitor("exit", info.index, exit_route=exit_route, lost=lost, ok=record["ok"], taken_by=taken_by, **extra)
        if drum in self.active:                                 # 제염 루프에서 나온 드럼은 이미 빠져 있음
            self.active.remove(drum)
        if taken_by not in ("external", "tunnel"):         # 지우지 않고 바닥 아래로 (rigid_park: 재생 중에 prim 을 지우지 않음)
            park.stow(self.stage, drum["path"])
        done = [r for r in self.finished]
        self.line.CreateAttribute("intake:diverted", Sdf.ValueTypeNames.Int, custom=True).Set(sum(r["exit"] == dv.DIVERT for r in done))
        self.line.CreateAttribute("intake:straight", Sdf.ValueTypeNames.Int, custom=True).Set(sum(r["exit"] == dv.STRAIGHT for r in done))
        self.line.CreateAttribute("intake:decon", Sdf.ValueTypeNames.Int, custom=True).Set(sum(r["line_exit"] == dv.DECON for r in done))
        if lost or not record["ok"]:
            self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{info.index} 이상: {lost or '요청과 다른 쪽으로 나감'} "
                        f"(요청 {drum['route']}, 실제 {exit_route}, 센서 {record['sensor_exit']})")
        elif taken_by == "tunnel" and entered == dv.DECON:
            self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{info.index} 제염 불합격 드럼 터널 합류 -> 핫셀 받침으로")
        elif taken_by == "tunnel":
            self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{info.index} 우회 터널 굽이 도착 -> 굽이 · 핫셀 받침으로")
        elif taken_by is not None:
            who = "로봇 대역이" if taken_by == "stand_in" else ("ARM #1 이" if self.palletizer is not None else "외부에서")
            self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{info.index} 픽업 지점에서 {who} 집어 감 "
                        f"(대기 {record['waited_s']:.1f} s) -> 끝 구간 벨트 다시 가동")
        else:
            end = _END_KO[exit_route]
            self.notify(f"[intake] t={self.time:6.1f}s 드럼 #{info.index} {end} 도착 -> 다음 공정으로 넘김")

    # ------------------------------------------------------------------ 끝
    def _clear_drums(self) -> None:
        with Usd.EditContext(self.stage, self.stage.GetRootLayer()):
            if self.stage.GetPrimAtPath(self.drums_root):
                self.stage.RemovePrim(self.drums_root)
            if self.feed and self.stage.GetPrimAtPath(self.feed_path):      # 늘린 벨트 그림도 치움
                self.stage.RemovePrim(self.feed_path)
        if self.feed:
            self.feed.items.clear()
        self._pool.clear()
        self._arming.clear()

    def close(self) -> None:
        """올린 드럼을 모두 치우고 암을 닫습니다 (멈춤 버튼)."""
        if self._closed:
            return
        self._closed = True
        self._subscription = None
        try:
            if self.inspection is not None:
                try:
                    self.inspection.close()
                except Exception as exc:
                    self.errors.append(f"검사 연동 닫기: {exc!r}")
            if getattr(self, "pickup_camera", None) is not None:
                try:
                    self.pickup_camera.close()
                except Exception as exc:
                    self.errors.append(f"Cam2 닫기: {exc!r}")
            if getattr(self, "ros", None) is not None:         # 검사 연동을 닫은 뒤에 (저장 중이던 사진까지 보내도록)
                try:
                    self.ros.close()
                except Exception as exc:
                    self.errors.append(f"ROS 2 발행 닫기: {exc!r}")
            if getattr(self, "stage_taps", None) is not None:   # 팔레트 위 카메라 · 상단 카메라 훅
                try:
                    self.stage_taps.close()
                except Exception as exc:
                    self.errors.append(f"적재 · 재포장 모니터 닫기: {exc!r}")
            if self.monitor is not None:                        # 검사 연동을 닫은 뒤에 (남은 영상 · 답까지 보내도록)
                try:
                    self.monitor.close(timeout=1.0)
                except Exception as exc:
                    self.errors.append(f"검사 모니터 닫기: {exc!r}")
            from . import plan_worker                           # 경로 계획 계산 프로세스 (ROS 2 연결보다 먼저: 맡긴 계획을 버림)

            self._plan_summary = plan_worker.close_shared()
            if getattr(self, "link", None) is not None:        # ROS 2 제어 (기다리는 투입 요청에는 실패로 답함).
                try:                                            # 모니터 토픽을 쓰므로 모니터를 닫은 뒤에
                    self.link.close()
                except Exception as exc:
                    self.errors.append(f"ROS 2 제어 닫기: {exc!r}")
            self._clear_drums()
            import gc

            gc.unfreeze()                                       # 재생 시작 때 뺀 객체를 다시 gc 대상으로 (다음 재생 전에 치울 수 있게)
            if getattr(self, "patrol", None) is not None:      # 순찰: ROS 2 연결 · 에어록 문
                self.patrol.close()
            if getattr(self, "palletizer", None) is not None:  # 팔레트 교체 셀: 팔레트 · 문을 처음 자리로
                try:
                    self.palletizer.close()
                except Exception as exc:
                    self.errors.append(f"팔레타이저 닫기: {exc!r}")
            if getattr(self, "repack", None) is not None:      # 터널 벨트 속도 · 셔터를 처음대로
                self.repack.close()
            if getattr(self, "decon", None) is not None:       # 제염 루프 벨트 · 모듈 · 셔터를 처음대로
                self.decon.close()
            self._arm_angle = {spec.name: None for spec in self.specs}
            self._set_arms({spec.name: 0.0 for spec in self.specs})
            if self.outfeed is not None or getattr(self, "link", None) is not None:     # 벨트를 정격 속도로 되돌려 놓습니다
                self._belt_written = {name: None for name in self._belt_written}
                self._set_belts(1.0, 1.0)
            for name in ("intake:spawned", "intake:diverted", "intake:straight", "intake:decon", "intake:last_gate_result",
                         "intake:waiting_at_pickup"):
                if self.line and self.line.HasAttribute(name):
                    self.line.RemoveProperty(name)
        finally:
            self.active.clear()
            if self in ACTIVE:
                ACTIVE.remove(self)

    @staticmethod
    def _capture_views_summary() -> Dict:
        """찍을 때만 쓰는 카메라 (facility/capture_views.py): 방식과, shared 면 렌더 제품마다 찍기 · 기다림 · 내보냄 횟수."""
        try:
            from facility import capture_views

            return dict(mode=capture_views.mode(), views=capture_views.summary())
        except Exception as exc:
            return dict(error=repr(exc))

    def summary(self) -> Dict:
        control = self.controller.summary()
        done = self.finished
        return dict(
            sim_time_s=round(self.time, 3), physics_steps=self.steps, seed=self.mix.seed, interval_sec=self.mix.interval_sec,
            spawned=self.spawned, measured=self.measured, finished=len(done), on_belt=[d["index"] for d in self.active],
            diverted=sum(r["exit"] == dv.DIVERT for r in done), straight=sum(r["exit"] == dv.STRAIGHT for r in done),
            decon=sum(r["line_exit"] == dv.DECON for r in done),
            lost=[r["index"] for r in done if r["lost"]], wrong=[r["index"] for r in done if not r["ok"]],
            beam_passes=control["passed"], spacing_violations=control["spacing_violations"], held_spawns=self.held_spawns,
            max_tilt_deg=round(self.max_tilt_deg, 2), max_height_error_m=round(self.max_height_error, 4),
            max_speed_error_mps=round(self.max_speed_error, 4), arm_angle_deg=control["arm_angle_deg"],
            errors=list(self.errors), inspection=self._inspection_summary(), drums=done,
            feed_time_s=round(self.feed_time, 3), end_stop=self._end_stop_summary(),
            monitor=self._monitor_summary(),
            palletizer=dict(enabled=False) if self.palletizer is None else self.palletizer.summary(),
            repack=dict(enabled=False) if self.repack is None else self.repack.summary(),
            decon_loop=dict(enabled=False) if getattr(self, "decon", None) is None else self.decon.summary(),
            ros=dict(enabled=False) if getattr(self, "ros", None) is None else self.ros.summary(),
            patrol=dict(enabled=False) if getattr(self, "patrol", None) is None else self.patrol.summary(),
            capture_views=self._capture_views_summary(),
            control=self._control_summary(), plans=self._plans_summary(),
        )

    def _plans_summary(self) -> Optional[Dict]:
        """ARM #1 · ARM #2 궤적 계획 (경로 계획 노드 · 계산 프로세스 · 메인 스레드에서 한 수와 시간)."""
        from . import plan_worker

        if getattr(self, "_plan_summary", None) is not None:
            return self._plan_summary
        return None if plan_worker._SHARED is None else plan_worker._SHARED.summary()

    def _monitor_summary(self) -> Dict:
        if self.monitor is None:
            return dict(enabled=False)
        taps = getattr(self, "stage_taps", None)
        return dict(enabled=True, via="ros2" if self.link is not None else "tcp", target=self.monitor.host,
                    connected=self.monitor.connected, sent=self.monitor.sent, dropped=self.monitor.dropped,
                    errors=list(self.monitor.errors), stage_taps=None if taps is None else taps.summary())

    def _end_stop_summary(self) -> Dict:
        if self.outfeed is None:
            return dict(enabled=False)
        waited = [r["waited_s"] for r in self.finished if r.get("stopped_at") is not None]
        return dict(enabled=True, takeaway_after_s=self.end_stop.takeaway_after, **self.outfeed.summary(),
                    stopped_drums=len(waited), max_pickup_error_m=round(self.max_pickup_error, 4),
                    max_wait_s=round(max(waited), 2) if waited else 0.0,
                    waiting=[d["index"] for d in self.active if d["stopped_at"] is not None])

    def _inspection_summary(self) -> Dict:
        out: Dict = dict(mode=self.inspection_mode)
        if self.inspection is None:
            return out
        out.update(captured=self.inspection.captured, missed_frames=self.inspection.missed_frames,
                   camera_switches=self.inspection.cameras.switches,
                   capture_timing=getattr(self.inspection.cameras, "timing", "frame"),
                   render_time_missing=getattr(self.inspection, "render_time_missing", 0),
                   render_lag_s=(dict(min=round(min(self.inspection.render_lags), 4), max=round(max(self.inspection.render_lags), 4),
                                      count=len(self.inspection.render_lags))
                                 if getattr(self.inspection, "render_lags", None) else None),
                   errors=list(self.inspection.errors), out_dir=str(self.inspection.out_dir))
        judged = [r for r in self.finished if "model_damaged" in r]
        if judged:
            truth = [r["damage"] is not None for r in judged]
            model = [r["model_damaged"] for r in judged]
            out.update(
                judged=len(judged),
                damaged_caught=sum(t and m is True for t, m in zip(truth, model)),
                damaged_missed=[r["index"] for r, t, m in zip(judged, truth, model) if t and m is False],
                normal_passed=sum((not t) and m is False for t, m in zip(truth, model)),
                normal_flagged=[r["index"] for r, t, m in zip(judged, truth, model) if (not t) and m is True],
                no_result=[r["index"] for r, m in zip(judged, model) if m is None],
                contaminated_caught=sum(r["contaminated"] and r["model_contaminated"] is True for r in judged
                                        if r["damage"] is None),
                contaminated_missed=[r["index"] for r in judged if r["damage"] is None and r["contaminated"]
                                     and r["model_contaminated"] is not True],
                clean_flagged_contaminated=[r["index"] for r in judged if not r["contaminated"] and r["model_contaminated"] is True],
                label_ok=sum(r["label_ok"] for r in judged),
                label_not_ok=[r["index"] for r in judged if not r["label_ok"]],
                max_wait_ms=max(r["model_waited_ms"] for r in judged),
            )
        return out
