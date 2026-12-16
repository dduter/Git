"""반입 라인의 재생 스크립트 (omni.kit.scripting BehaviorScript).

build_intake_line.py 가 만든 USD 의 반입 라인 prim 에 이 파일이 붙어 있습니다. Isaac Sim 에서 그 USD 를 열고
재생(Play)을 누르면 드럼이 하나씩 벨트에 올라오고, 멈춤(Stop)을 누르면 올린 드럼이 치워집니다.

실제 동작은 line_runtime.py 에 있습니다. 드럼 구성(확률 · 시드 · 투입 간격)은
intake_inspection/config/drum_mix.yaml 을 고치면 다음 재생부터 적용됩니다.

Isaac Sim 을 띄울 때의 환경 변수로 바꿀 수 있는 것 (intake_line.sh 가 넘깁니다. 없으면 기본값):
  INTAKE_LINE_INSPECTION   auto(기본) | off | live | collect   모델 연동 (line_runtime.py 의 inspection)
  INTAKE_LINE_SEED, INTAKE_LINE_COUNT, INTAKE_LINE_INTERVAL_SEC, INTAKE_LINE_DAMAGE_PROBABILITY,
  INTAKE_LINE_CONTAMINATION_PROBABILITY   드럼 구성
  INTAKE_LINE_OUT          검사 영상을 저장할 폴더
  INTAKE_UI_LOG            on 이면 라인의 알림([intake] ...)을 Isaac Sim 창 아래에도 띄웁니다 (기본 off: 터미널 · 기록 파일에만)
"""
import os
from pathlib import Path
import sys
import traceback

from omni.kit.scripting import BehaviorScript

SCENE_DIR = Path(__file__).resolve().parents[1]
# 맨 뒤에 넣습니다: scene/ 아래 폴더 이름(config, tests, ...)이 Isaac Sim 의 다른 모듈을 가리지 않게.
if str(SCENE_DIR) not in sys.path:
    sys.path.append(str(SCENE_DIR))


# 라인의 알림을 Isaac Sim 창 아래 알림(토스트)으로도 띄울지. 기본은 띄우지 않습니다: 터미널과 기록 파일(isaac_sim.log)에만 남습니다.
UI_LOG = os.environ.get("INTAKE_UI_LOG", "").strip().lower() in ("1", "on", "true", "yes")


def _notify(text: str) -> None:
    print(text, flush=True)
    if not UI_LOG:
        return
    try:                                                        # 창이 있으면 화면 아래에 잠깐 띄웁니다
        import omni.kit.notification_manager as nm

        nm.post_notification(text.replace("[intake] ", ""), duration=4, status=nm.NotificationStatus.INFO)
    except Exception:
        pass


class IntakeLineBehavior(BehaviorScript):
    def on_init(self):
        self._runtime = None

    def _start(self):
        from conveyor_diverter.line_runtime import IntakeLineRuntime

        def number(name, kind):
            value = os.environ.get(name, "").strip()
            return kind(value) if value else None

        out_dir = os.environ.get("INTAKE_LINE_OUT", "").strip()
        arm = os.environ.get("INTAKE_LINE_ARM", "").strip().lower()      # 1 = 팔레타이저 켬, 0 = 끔, 없으면 설정대로
        self._runtime = IntakeLineRuntime(
            self.stage, notify=_notify, inspection=os.environ.get("INTAKE_LINE_INSPECTION", "").strip() or "auto",
            seed=number("INTAKE_LINE_SEED", int), count=number("INTAKE_LINE_COUNT", int),
            interval_sec=number("INTAKE_LINE_INTERVAL_SEC", float),
            damage_probability=number("INTAKE_LINE_DAMAGE_PROBABILITY", float),
            contamination_probability=number("INTAKE_LINE_CONTAMINATION_PROBABILITY", float),
            out_dir=Path(out_dir) if out_dir else None,
            arm={"1": True, "on": True, "0": False, "off": False}.get(arm))
        mix = self._runtime.mix
        share = mix.expected_share()
        _notify(f"[intake] 반입 라인 시작: seed {mix.seed}, {mix.interval_sec:g} 초마다 드럼 1 개 "
                f"(파손 {share['damaged']:.0%}, 겉면 오염 {share['contaminated']:.0%}, 선량 이상치 {share['dose_outlier']:.0%}), "
                f"분기점 {' -> '.join(spec.name for spec in self._runtime.specs)}")

    def on_play(self):
        if self._runtime is not None:                           # 일시정지에서 다시 재생
            return
        try:
            self._start()
        except Exception:
            print("[intake] 반입 라인을 시작하지 못했습니다:\n" + traceback.format_exc(), flush=True)
            self._runtime = None

    def on_update(self, current_time: float, delta_time: float):
        if self._runtime is None:
            return
        try:
            self._runtime.update()
        except Exception:
            print("[intake] 실행 중 오류로 반입 라인을 멈춥니다:\n" + traceback.format_exc(), flush=True)
            self._close()

    def _close(self):
        if self._runtime is not None:
            try:
                self._runtime.close()
            finally:
                self._runtime = None

    def on_stop(self):
        self._close()

    def on_destroy(self):
        self._close()
