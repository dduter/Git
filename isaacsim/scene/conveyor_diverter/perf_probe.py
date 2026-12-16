"""화면 프레임 속도와 그 안에서 시간이 가는 곳을 잽니다 (Isaac Sim 안에서만 import. lid_seal_runtime 의 LidSealer 가 씀).

프레임 하나 = [앱 update: 물리 스텝들 + 스텝마다 도는 파이썬 + 프레임마다 도는 파이썬 · ROS · 그 밖] + [렌더 · 화면 표시 · 60 Hz 대기]
  frame_ms     프레임 사이 시간 (1000 / 프레임 속도)
  update_ms    앱 update 구간 (가장 먼저 도는 구독자 ~ 가장 늦게 도는 구독자)
  physics_ms   그 가운데 물리 (첫 스텝을 시작해서 마지막 스텝의 콜백이 끝날 때까지. 스텝마다 도는 파이썬 포함)
  steps        프레임마다 물리 스텝 수
  render_ms    frame_ms - update_ms (렌더 · 화면 표시 · 속도 제한 대기)
일(phase)별로 모읍니다. 재는 데 드는 시간은 프레임마다 수 마이크로초입니다.

INTAKE_PERF_PROFILE=<파일> 을 주면 시작 20 초 뒤부터 40 초 동안 메인 스레드의 파이썬을 cProfile 로 재서 그 파일에 적습니다
(어느 파이썬 함수가 프레임 시간을 쓰는지 볼 때만 씁니다. 재는 동안은 느려집니다).
INTAKE_PERF_TRACE=<시작 초>:<길이 초>[:<주기 초>] 를 주면 그 구간에만 (주기를 주면 주기마다) Kit 프로파일러(carb.profiler)를 켭니다. Kit 을
--/app/profilerBackend=cpu --/plugins/carb.profiler-cpu.plugin/saveProfile=1 --/plugins/carb.profiler-cpu.plugin/filePath=<파일>
로 띄웠을 때 끝나면서 그 파일에 chrome trace 가 남습니다.
INTAKE_PERF_PHASE=<일> (line, pack, lid, bolts)을 주면 위 두 구간의 시간을 그 일이 처음 시작된 때부터 셉니다.
INTAKE_PERF_PROFILE_WINDOW=<시작 초>:<길이 초> 로 cProfile 구간을 바꿉니다 (기본 20:40).

구간별 파이썬 시간 (SECTIONS): line_runtime 이 재생할 때 instrument() 로 하위 부분(ARM #1, 지게차, 재포장, 덮개 · 볼트, 제염,
검사, 모니터 ...)의 update · physics_step 을 감싸 프레임마다 쓴 시간을 적습니다. 가비지 컬렉션이 멈춘 시간도 gc0/gc1/gc2 로 적습니다.
10 초 줄 끝에 프레임당 평균이 큰 구간을, 프레임이 INTAKE_PERF_HITCH_MS (기본 100 ms) 를 넘으면 그 프레임의 구간을 한 줄로 알립니다.
구간 이름의 "step:" 은 물리 스텝마다 도는 것, ">" 는 앞 구간 안에서 도는 것 (앞 구간 시간에 들어 있음) 입니다.
"""
from __future__ import annotations

from contextlib import contextmanager
import functools
import gc
import os
import time
from typing import Callable, Dict, Optional

HITCH_MS = float(os.environ.get("INTAKE_PERF_HITCH_MS") or 100.0)
HITCH_LINES_PER_WINDOW = 5                          # 10 초에 알리는 튄 프레임 줄 수 상한 (나머지는 개수만)


class Sections:
    """프레임 안에서 구간별로 쓴 시간 (초). 적는 쪽은 add · timed · instrument, 가져가는 쪽은 PerfProbe (take)."""

    def __init__(self):
        self.frame: Dict[str, float] = {}

    def add(self, name: str, seconds: float) -> None:
        self.frame[name] = self.frame.get(name, 0.0) + seconds

    def take(self) -> Dict[str, float]:
        out, self.frame = self.frame, {}
        return out

    @contextmanager
    def timed(self, name: str):
        start = time.perf_counter()
        try:
            yield
        finally:
            self.add(name, time.perf_counter() - start)

    def instrument(self, obj, method: str, name: str) -> bool:
        """obj.method 를 시간을 재는 것으로 감쌉니다 (그 인스턴스만). 없거나 이미 감쌌으면 False."""
        if obj is None:
            return False
        fn = getattr(obj, method, None)
        if fn is None or getattr(fn, "_intake_timed", False):
            return False
        add = self.add

        @functools.wraps(fn)
        def timed(*args, **kwargs):
            start = time.perf_counter()
            try:
                return fn(*args, **kwargs)
            finally:
                add(name, time.perf_counter() - start)

        timed._intake_timed = True
        setattr(obj, method, timed)
        return True


SECTIONS = Sections()


def _top(sections: Dict[str, float], frames: int, limit: int, floor_ms: float) -> str:
    rows = sorted(((v / max(1, frames) * 1000.0, k) for k, v in sections.items()), reverse=True)
    return ", ".join(f"{k} {ms:.1f}" for ms, k in rows[:limit] if ms >= floor_ms)


class PerfProbe:
    def __init__(self, notify: Optional[Callable[[str], None]] = None, every_s: float = 10.0):
        import omni.kit.app
        import omni.physx

        self.notify, self.every = notify, float(every_s)
        self.phase = "line"
        self.by: Dict[str, list] = {}               # phase -> [frames, frame_s, update_s, physics_s, steps]
        self.lowest: Optional[float] = None
        self._early = self._late = self._first_step = self._last_step = None
        self._steps = 0
        self._mark, self._mark_frames, self._mark_update, self._mark_physics = time.perf_counter(), 0, 0.0, 0.0
        self._mark_steps = 0
        self._mark_sections: Dict[str, float] = {}
        self._mark_hitches, self._mark_worst, self._hitch_lines = 0, 0.0, 0
        self.sections_total: Dict[str, float] = {}
        self.hitches, self.worst_ms = 0, 0.0
        self._gc_start: Optional[float] = None
        gc.callbacks.append(self._on_gc)
        SECTIONS.take()
        self._profile_path = os.environ.get("INTAKE_PERF_PROFILE") or None
        self._profile, self._born = None, time.perf_counter()
        self._gate = os.environ.get("INTAKE_PERF_PHASE") or None      # 이 일이 시작될 때까지 프로파일 구간을 세지 않음
        window = os.environ.get("INTAKE_PERF_PROFILE_WINDOW") or "20:40"
        self._window = tuple(float(v) for v in window.split(":"))
        self._trace = None                          # [시작, 끝, 상태]
        trace = os.environ.get("INTAKE_PERF_TRACE")
        if trace:
            start, length, *period = (float(v) for v in trace.split(":"))
            self._trace = [start, start + length, "wait", period[0] if period else None]
            self._capture(0)
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._subs = [stream.create_subscription_to_pop(self._on_early, order=-1000000, name="intake_perf_early"),
                      stream.create_subscription_to_pop(self._on_late, order=1000000, name="intake_perf_late"),
                      omni.physx.get_physx_interface().subscribe_physics_step_events(self._on_step)]

    def _on_gc(self, phase: str, info: Dict) -> None:
        """가비지 컬렉션이 메인 스레드를 멈춘 시간 (세대별)."""
        if phase == "start":
            self._gc_start = time.perf_counter()
        elif self._gc_start is not None:
            SECTIONS.add(f"gc{info.get('generation', '?')}", time.perf_counter() - self._gc_start)
            self._gc_start = None

    def _frame_done(self, frame_s: float, physics_s: float, steps: int) -> None:
        """한 프레임이 끝남: 구간 시간을 모으고, 튄 프레임이면 그 프레임의 구간을 알립니다."""
        sections = SECTIONS.take()
        for key, value in sections.items():
            self._mark_sections[key] = self._mark_sections.get(key, 0.0) + value
            self.sections_total[key] = self.sections_total.get(key, 0.0) + value
        ms = frame_s * 1000.0
        if ms < HITCH_MS:
            return
        self.hitches += 1
        self.worst_ms = max(self.worst_ms, ms)
        self._mark_hitches += 1
        self._mark_worst = max(self._mark_worst, ms)
        if self.notify is not None and self._hitch_lines < HITCH_LINES_PER_WINDOW:
            self._hitch_lines += 1
            self.notify(f"[intake] 성능: 프레임 튐 {ms:.0f} ms ({self.phase}, 물리 {physics_s * 1000.0:.0f} ms / {steps} 스텝, "
                        f"파이썬 ms: {_top(sections, 1, 6, 1.0) or '-'})")

    def _on_step(self, dt: float) -> None:
        now = time.perf_counter()
        if self._first_step is None:
            self._first_step = now
        self._last_step = now
        self._steps += 1

    def _capture(self, mask: int) -> None:
        try:
            import carb.profiler

            carb.profiler.acquire_profiler_interface().set_capture_mask(mask)
            if self.notify is not None:
                self.notify(f"[intake] 성능: Kit 프로파일러 {'켬' if mask else '끔'} ({self.phase}, 앱 시간 "
                            f"{time.perf_counter() - self._born:.1f} s)")
        except Exception as exc:
            if self.notify is not None:
                self.notify(f"[intake] 성능: Kit 프로파일러를 바꾸지 못함 ({exc!r})")

    def _python_profile(self, now: float) -> None:
        if self._profile is None and now - self._born >= self._window[0]:
            import cProfile

            self._profile = cProfile.Profile()
            self._profile.enable()
            self._profile_from = now
        elif self._profile is not None and now - self._profile_from >= self._window[1]:
            import io
            import pstats

            self._profile.disable()
            out = io.StringIO()
            stats = pstats.Stats(self._profile, stream=out)
            stats.sort_stats("cumulative").print_stats(70)
            stats.sort_stats("tottime").print_stats(50)
            frames = sum(e[0] for e in self.by.values())
            with open(self._profile_path, "w", encoding="utf-8") as f:
                f.write(f"wall {now - self._profile_from:.1f} s, frames so far {frames}\n{out.getvalue()}")
            self._profile_path, self._profile = None, None

    def _on_early(self, event) -> None:
        now = time.perf_counter()
        if self._gate is not None:
            if self.phase == self._gate:
                self._gate, self._born = None, now
        elif self._profile_path is not None:
            self._python_profile(now)
        if self._trace is not None and self._gate is None:
            age = now - self._born
            if self._trace[2] == "wait" and age >= self._trace[0]:
                self._trace[2] = "on"
                self._capture(0xFFFFFFFFFFFFFFFF)
            elif self._trace[2] == "on" and age >= self._trace[1]:
                period = self._trace[3]
                self._trace = None if period is None else [self._trace[0] + period, self._trace[1] + period, "wait", period]
                self._capture(0)
        if self._early is not None and self._late is not None:
            self._frame_done(now - self._early, (self._last_step - self._early) if self._last_step is not None else 0.0,
                             self._steps)
        else:
            SECTIONS.take()
        if self._early is not None and self._late is not None and now - self._early < 1.0:
            entry = self.by.setdefault(self.phase, [0, 0.0, 0.0, 0.0, 0])
            entry[0] += 1
            entry[1] += now - self._early
            entry[2] += self._late - self._early
            if self._last_step is not None:
                entry[3] += self._last_step - self._early        # 물리는 update 구간의 앞쪽에서 돕니다
            entry[4] += self._steps
            self._mark_frames += 1
            self._mark_steps += self._steps
            self._mark_update += self._late - self._early
            if self._last_step is not None:
                self._mark_physics += self._last_step - self._early
        self._early, self._late, self._first_step, self._last_step, self._steps = now, None, None, None, 0
        if now - self._mark >= self.every:
            if self._mark_frames:
                fps = self._mark_frames / (now - self._mark)
                self.lowest = fps if self.lowest is None else min(self.lowest, fps)
                if self.notify is not None:
                    n = self._mark_frames
                    self.notify(f"[intake] 성능: {fps:.0f} 프레임/초 (지난 {self.every:.0f} 초, {self.phase}, 물리 스텝 "
                                f"{self._mark_steps / n:.1f} 번/프레임. 프레임 "
                                f"{1000.0 / fps:.1f} ms = 물리 {self._mark_physics / n * 1000.0:.1f} + 그 밖의 update "
                                f"{(self._mark_update - self._mark_physics) / n * 1000.0:.1f} + 렌더 · 대기 "
                                f"{1000.0 / fps - self._mark_update / n * 1000.0:.1f})"
                                + (f" | 파이썬 ms/프레임: {_top(self._mark_sections, n, 8, 0.2)}" if self._mark_sections else "")
                                + (f" | 튐 {self._mark_hitches} 번 (최대 {self._mark_worst:.0f} ms)" if self._mark_hitches else ""))
            self._mark, self._mark_frames, self._mark_update, self._mark_physics, self._mark_steps = now, 0, 0.0, 0.0, 0
            self._mark_sections, self._mark_hitches, self._mark_worst, self._hitch_lines = {}, 0, 0.0, 0

    def _on_late(self, event) -> None:
        self._late = time.perf_counter()

    def close(self) -> None:
        self._subs = []
        if self._on_gc in gc.callbacks:
            gc.callbacks.remove(self._on_gc)

    def summary(self) -> Dict:
        out = {}
        for phase, (n, frame, update, physics, steps) in self.by.items():
            if n and frame > 0.0:
                out[phase] = dict(frames=n, fps=round(n / frame, 1), frame_ms=round(frame / n * 1000.0, 2),
                                  update_ms=round(update / n * 1000.0, 2), physics_ms=round(physics / n * 1000.0, 2),
                                  render_ms=round((frame - update) / n * 1000.0, 2), steps=round(steps / n, 2))
        out["lowest_10s"] = None if self.lowest is None else round(self.lowest, 1)
        frames = sum(e[0] for e in self.by.values())
        if frames:
            out["python_ms_per_frame"] = {k: round(v / frames * 1000.0, 2)
                                          for k, v in sorted(self.sections_total.items(), key=lambda kv: -kv[1])}
        out["hitches"] = dict(over_ms=HITCH_MS, count=self.hitches, worst_ms=round(self.worst_ms, 1))
        return out
