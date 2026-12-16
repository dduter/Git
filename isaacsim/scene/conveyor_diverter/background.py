"""함수 하나를 스레드에서 돌립니다 (Isaac Sim 메인 스레드를 멈추지 않게). numpy · OpenCV 만 쓰는 계산에 씁니다.

볼트 머리 검출 (ARM #3 손목 카메라 · 받침 위 덮개를 보는 상단 카메라: 깊이 영상 -> 점 -> 허프 원) 은 한 장에 60 ~ 90 ms 걸립니다.
numpy · OpenCV 는 큰 배열을 계산하는 동안 GIL 을 놓으므로, 스레드에서 돌리면 그동안 프레임이 멈추지 않습니다.
Isaac Sim 의 USD · PhysX · 렌더 결과는 넘기는 함수 안에서 부르지 않습니다 (영상 · 자세는 메인 스레드에서 읽어 넘김).

  job = Background(fn, a, b, name="intake-bolt-view")
  if job.done():
      value = job.result()          # fn 에서 난 예외는 여기서 다시 남. job.seconds = 걸린 시간
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Optional


class Background:
    def __init__(self, fn: Callable, *args, name: str = "intake-background"):
        self._value = self._error = None
        self.seconds: Optional[float] = None
        self._started = time.perf_counter()
        self._event = threading.Event()
        threading.Thread(target=self._run, args=(fn, args), name=name, daemon=True).start()

    def _run(self, fn, args) -> None:
        try:
            self._value = fn(*args)
        except BaseException as exc:
            self._error = exc
        finally:
            self.seconds = time.perf_counter() - self._started
            self._event.set()

    def done(self) -> bool:
        return self._event.is_set()

    def result(self):
        if self._error is not None:
            raise self._error
        return self._value
