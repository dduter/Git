"""경로 계획을 계산 전용 프로세스에서 (Isaac Sim 메인 스레드를 멈추지 않게).

ARM #1 · ARM #2 의 궤적 계획 (fanuc_m900ib700e/facility_arm_controller.DualFanucSafetyPlanner 의 plan_*) 은 직선 구간마다
IK 를 수십 번 풀어 한 번에 140 ~ 350 ms 걸립니다. 메인 스레드에서 부르면 그 프레임이 그만큼 멈춥니다. 계획기는 numpy 만 쓰므로
다른 파이썬 프로세스에서 돌릴 수 있습니다.

  service = shared(notify)                      # 라인마다 하나 (재생을 멈추면 close_shared)
  ticket = service.submit(planner.plan_arm1_palletize, args, kwargs, label="ARM #1 드럼 #3")
  ...                                           # 다음 프레임들
  if ticket.done():
      plan = ticket.result()                    # 계산 프로세스에서 난 예외는 여기서 다시 남

submit 은 계획기 객체(약 20 KB)와 부를 메서드를 pickle 로 보냅니다 (0.1 ms 남짓). 계산 프로세스는 받은 사본으로 계산해 결과
(ArmTrajectoryPlan)를 돌려줍니다. 계획 메서드는 계획기 상태를 바꾸지 않으므로 사본으로 계산해도 같습니다. 부르기 전에 계획기에
적은 값 (clean_pickup_xy 등) 은 사본에 그대로 실려 갑니다.

계산 프로세스는 Isaac Sim 의 파이썬으로 띄우고 Isaac Sim 의 sys.path 를 PYTHONPATH 로 넘겨 같은 numpy 를 씁니다. 표준 입출력
파이프로만 이야기하고, Isaac Sim 이 끝나 파이프가 닫히면 스스로 끝납니다. 띄우지 못하거나 도중에 끝나면 예전처럼 메인 스레드에서
계산합니다 (알림 한 번). INTAKE_PLAN_WORKER=off 면 처음부터 메인 스레드에서 계산합니다.

ROS 2 제어 (intake_line.sh --control ros) 에서는 attach_ros(link) 로 경로 계획 노드 (plan_node.py, 다른 PC 도 됨) 에 먼저
맡깁니다: <namespace>/plan/request 로 보내고 plan/result 로 받습니다 (plan_codec.py 의 JSON). plan/request 를 받는 노드가 없거나
plan_timeout_s 안에 답이 없으면 위의 계산 프로세스가 계산합니다.

이 파일을 스크립트로 실행하면 계산 프로세스가 됩니다 (main). Isaac Sim 없이 돕니다 (tests/test_plan_worker.py).
"""
from __future__ import annotations

import os
from pathlib import Path
import pickle
import subprocess
import sys
import time
import traceback
from typing import Any, Callable, Dict, Optional, Sequence
import uuid

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
ENV = "INTAKE_PLAN_WORKER"
PYTHON_ENV = "INTAKE_PLAN_PYTHON"          # 계산 프로세스의 파이썬을 바꿀 때 (기본: Isaac Sim 의 파이썬)
PROTOCOL = pickle.HIGHEST_PROTOCOL


def enabled() -> bool:
    return os.environ.get(ENV, "on").strip().lower() not in ("0", "off", "false", "no")


class PlanError(RuntimeError):
    """계산 프로세스에서 난 예외 (원래 예외를 pickle 로 되살리지 못했을 때)."""


class Ticket:
    """계획 한 건. done() 이 True 가 되면 result() 로 받습니다."""

    def __init__(self, service: "PlanService", number: int, call: Callable, args: Sequence, kwargs: Dict, label: str):
        self.service, self.number, self.label = service, number, label
        self._call, self._args, self._kwargs = call, tuple(args), dict(kwargs)
        self.submitted = time.perf_counter()
        self.where = "worker"                   # worker | local (메인 스레드에서 계산함) | ros (경로 계획 노드)
        self._fac = None                        # ros: 결과를 되살릴 계획기 모듈 (facility_arm_controller)
        self.compute_s: Optional[float] = None  # 계산에 든 시간
        self.wait_s: Optional[float] = None     # 보낸 때부터 받은 때까지
        self._done, self._value, self._error = False, None, None
        self.cancelled = False

    def done(self) -> bool:
        if not self._done:
            self.service.poll()
        return self._done

    def result(self) -> Any:
        if not self.done():
            raise RuntimeError(f"계획이 아직 오지 않았습니다 ({self.label})")
        if self._error is not None:
            raise self._error
        return self._value

    def cancel(self) -> None:
        """결과가 와도 버립니다."""
        self.cancelled = True
        self.service._pending.pop(self.number, None)
        self.service._ros_pending.pop(self.number, None)

    def _finish(self, value=None, error: Optional[BaseException] = None, compute_s: Optional[float] = None) -> None:
        self._value, self._error, self.compute_s = value, error, compute_s
        self.wait_s = time.perf_counter() - self.submitted
        self._done = True
        self._call = self._args = self._kwargs = None


class PlanService:
    """계산 프로세스 하나와 그 요청들. 메인 스레드에서만 씁니다."""

    def __init__(self, notify: Optional[Callable[[str], None]] = None, start: bool = True):
        self.notify = notify
        self._proc: Optional[subprocess.Popen] = None
        self._tx = self._rx = None
        self._pending: Dict[int, Ticket] = {}
        self._next = 1
        self.pid: Optional[int] = None
        self.ready = False
        self.dead: Optional[str] = None         # 메인 스레드에서 계산하는 이유
        self._link = None                       # ROS 2 제어 연결 (attach_ros)
        self._ros_pending: Dict[int, Ticket] = {}
        self._ros_timeout = 10.0
        self._ros_token = uuid.uuid4().hex[:10]
        self._ros_state: Optional[str] = None   # up (노드에 맡김) | none (노드 없음)
        self._ros_sha1 = ""
        self._ros_warned = set()
        self.stats = dict(jobs=0, ros=0, worker=0, local=0, errors=0, ros_timeouts=0, ik_lula=0, ik_dls=0, compute_ms=0.0,
                          max_compute_ms=0.0, max_wait_ms=0.0)
        if not enabled():
            self.dead = f"{ENV}=off"
        elif start:
            self._start()

    # ------------------------------------------------------------------ 시작 · 끝
    @staticmethod
    def python() -> Optional[str]:
        """계산 프로세스의 파이썬: INTAKE_PLAN_PYTHON, 아니면 지금 파이썬 (Isaac Sim 안이면 그 kit 파이썬)."""
        chosen = os.environ.get(PYTHON_ENV)
        if chosen:
            return chosen
        ver = f"python{sys.version_info[0]}.{sys.version_info[1]}"
        exe = Path(sys.executable)
        candidates = [
            Path(sys.prefix) / "bin" / ver,
            Path(sys.prefix) / "bin" / "python3",
            exe.parent / "python" / "bin" / ver,
            exe.parent / "python" / "bin" / "python3",
            exe,
        ]
        for path in candidates:
            if path.is_file() and path.name.startswith("python") and os.access(path, os.X_OK):
                return str(path)
        return None

    @staticmethod
    def _worker_pythonpath(python: str) -> str:
        """자식 프로세스가 numpy · yaml · 프로젝트 모듈을 반드시 찾도록 PYTHONPATH 를 구성합니다."""
        seen = set()
        paths = []

        def add(entry: Optional[str]) -> None:
            if not entry:
                return
            full = os.path.abspath(str(entry))
            if full not in seen and os.path.isdir(full):
                seen.add(full)
                paths.append(full)

        for entry in sys.path:
            add(entry)
        for mod_name in ("numpy", "yaml"):
            mod = sys.modules.get(mod_name)
            if mod is None:
                try:
                    mod = __import__(mod_name)
                except Exception:
                    mod = None
            mod_file = getattr(mod, "__file__", None)
            if mod_file:
                add(str(Path(mod_file).resolve().parent.parent))
        # Isaac Sim Kit (kit/python/bin/python3.11) 에서 확장 pip_prebundle 이 sys.path 에 없을 때 보완
        py_path = Path(python).resolve()
        if len(py_path.parents) >= 4 and py_path.parents[2].name == "kit":
            isaac_root = py_path.parents[3]
            for pre in (
                *sorted((isaac_root / "extscache").glob("omni.kit.pip_archive*/pip_prebundle")),
                isaac_root / "exts" / "omni.pip.compute" / "pip_prebundle",
                isaac_root / "exts" / "omni.isaac.core_archive" / "pip_prebundle",
            ):
                add(str(pre))
        return os.pathsep.join(paths)

    def _start(self) -> None:
        from multiprocessing.connection import Connection

        python = self.python()
        if python is None:
            self.dead = "파이썬 실행 파일을 찾지 못함"
            self._say(f"[intake] 경로 계획: 계산 프로세스를 띄우지 못함 ({self.dead}) -> 메인 스레드에서 계산")
            return
        env = dict(os.environ)
        # 지금 프로세스가 보는 모듈 (Isaac Sim 이면 확장 폴더의 numpy · yaml 포함) 을 그대로 보게 합니다
        env["PYTHONPATH"] = self._worker_pythonpath(python)
        env.update(PYTHONNOUSERSITE="1", PYTHONDONTWRITEBYTECODE="1", PYTHONUNBUFFERED="1")
        try:
            self._proc = subprocess.Popen([python, str(Path(__file__).resolve())], stdin=subprocess.PIPE,
                                          stdout=subprocess.PIPE, env=env, close_fds=True)
            self._tx = Connection(os.dup(self._proc.stdin.fileno()), readable=False)
            self._rx = Connection(os.dup(self._proc.stdout.fileno()), writable=False)
            self._proc.stdin.close()
            self._proc.stdout.close()
            self.pid = self._proc.pid
        except Exception as exc:
            self._fail(f"띄우지 못함 ({exc!r})")

    def close(self) -> None:
        """파이프를 닫아 계산 프로세스를 끝냅니다. 남은 요청은 버립니다."""
        for ticket in list(self._pending.values()) + list(self._ros_pending.values()):
            ticket.cancelled = True
        self._pending.clear()
        self._ros_pending.clear()
        self._link = None
        self._close_pipes()
        proc, self._proc = self._proc, None
        if proc is not None:
            try:
                proc.wait(timeout=1.0)
            except Exception:
                proc.kill()
                try:
                    proc.wait(timeout=1.0)
                except Exception:
                    pass
        if self.dead is None:
            self.dead = "닫음"

    def _close_pipes(self) -> None:
        for conn in (self._tx, self._rx):
            if conn is not None:
                try:
                    conn.close()
                except Exception:
                    pass
        self._tx = self._rx = None

    def _fail(self, why: str) -> None:
        """계산 프로세스를 더 쓰지 못함: 기다리던 요청은 지금 메인 스레드에서 계산하고, 앞으로도 그렇게 합니다."""
        if self.dead is not None:
            return
        self.dead = why
        self._close_pipes()
        if self._proc is not None and self._proc.poll() is None:
            self._proc.kill()
        self._say(f"[intake] 경고: 경로 계획 계산 프로세스: {why} -> 메인 스레드에서 계산합니다")
        pending, self._pending = list(self._pending.values()), {}
        for ticket in pending:
            if ticket._call is not None:
                self._run_local(ticket)

    def _say(self, text: str) -> None:
        if self.notify is not None:
            self.notify(text)

    # ------------------------------------------------------------------ 요청
    def submit(self, call: Callable, args: Sequence = (), kwargs: Optional[Dict] = None, label: str = "") -> Ticket:
        """call(*args, **kwargs) 를 계산 프로세스에 맡깁니다. call 은 pickle 할 수 있어야 합니다 (계획기의 메서드 등)."""
        ticket = Ticket(self, self._next, call, args, kwargs or {}, label)
        self._next += 1
        self.stats["jobs"] += 1
        if self._link is not None and self._ros_submit(ticket):
            return ticket
        self._dispatch(ticket)
        return ticket

    def _dispatch(self, ticket: Ticket) -> None:
        """계산 프로세스에 보냅니다 (못 보내면 메인 스레드에서)."""
        ticket.where = "worker"
        self.poll()
        if self.dead is not None or self._tx is None:
            self._run_local(ticket)
            return
        try:
            payload = pickle.dumps((ticket._call, ticket._args, ticket._kwargs), protocol=PROTOCOL)
        except Exception as exc:                # 보낼 수 없는 것: 이번만 메인 스레드에서
            self._say(f"[intake] 경로 계획: {ticket.label} 을 계산 프로세스에 보낼 수 없음 ({exc!r}) -> 메인 스레드에서 계산")
            self._run_local(ticket)
            return
        try:
            self._tx.send_bytes(pickle.dumps((ticket.number, payload), protocol=PROTOCOL))
        except Exception as exc:
            self._fail(f"보내지 못함 ({exc!r})")
            self._run_local(ticket)
            return
        self._pending[ticket.number] = ticket

    def _run_local(self, ticket: Ticket) -> None:
        ticket.where = "local"
        start = time.perf_counter()
        try:
            value, error = ticket._call(*ticket._args, **ticket._kwargs), None
        except Exception as exc:
            value, error = None, exc
        self._record(ticket, value, error, time.perf_counter() - start)

    def _record(self, ticket: Ticket, value, error, compute_s: Optional[float]) -> None:
        ticket._finish(value, error, compute_s)
        stats = self.stats
        stats[ticket.where] += 1
        if error is not None:
            stats["errors"] += 1
        if compute_s is not None:
            ms = compute_s * 1000.0
            stats["compute_ms"] += ms
            stats["max_compute_ms"] = max(stats["max_compute_ms"], ms)
        stats["max_wait_ms"] = max(stats["max_wait_ms"], ticket.wait_s * 1000.0)

    # ------------------------------------------------------------------ ROS 2 경로 계획 노드
    def attach_ros(self, link, timeout_s: float = 10.0) -> None:
        """ROS 2 제어 연결 (ros_control.SimControlLink, plan/request 를 보낼 수 있어야 함): 계획을 경로 계획 노드에 먼저 맡깁니다."""
        from . import plan_codec

        self._link, self._ros_timeout = link, float(timeout_s)
        self._ros_sha1 = plan_codec.config_sha1()
        self._ros_state = None

    def detach_ros(self) -> None:
        """ROS 2 연결을 닫을 때: 노드에 맡겨 둔 계획은 계산 프로세스에서 다시 계산합니다."""
        self._link = None
        pending, self._ros_pending = list(self._ros_pending.values()), {}
        for ticket in pending:
            if ticket._call is not None:
                self._dispatch(ticket)

    def _ros_submit(self, ticket: Ticket) -> bool:
        from . import plan_codec

        link = self._link
        try:
            listeners = int(link.listeners("plan/request"))
        except Exception:
            listeners = 0
        if listeners <= 0:
            if self._ros_state != "none":
                self._ros_state = "none"
                self._say("[intake] 경로 계획: plan/request 를 받는 ROS 2 경로 계획 노드가 없어 Isaac Sim 쪽 계산 프로세스에서 계산합니다 "
                          "(노드는 isaacsim/scene/conveyor_diverter/plan_node.sh)")
            return False
        call = ticket._call
        try:
            request = plan_codec.encode_call(call, ticket._args, ticket._kwargs, request_id=f"{self._ros_token}:{ticket.number}",
                                             label=ticket.label, sha1=self._ros_sha1)
            fac = sys.modules[type(call.__self__).__module__]
        except Exception:                       # 계획기의 계획 메서드가 아닌 것은 계산 프로세스로
            return False
        try:
            link.publish("plan/request", request)
        except Exception as exc:
            self._say(f"[intake] 경고: 경로 계획 요청을 보내지 못함 ({exc!r}) -> 계산 프로세스에서 계산")
            return False
        if self._ros_state != "up":
            self._ros_state = "up"
            self._say(f"[intake] 경로 계획: ROS 2 경로 계획 노드 {listeners} 개에 맡깁니다 (plan/request -> plan/result)")
        ticket.where, ticket._fac = "ros", fac
        self._ros_pending[ticket.number] = ticket
        return True

    def _poll_ros(self) -> None:
        from . import plan_codec

        try:
            results = self._link.take("plan/result")
        except Exception:
            results = []
        for data in results:
            token, number = plan_codec.split_id(data.get("id", ""))
            ticket = self._ros_pending.pop(number, None) if token == self._ros_token else None
            if ticket is None:                  # 다른 Isaac Sim 의 요청 · 늦게 온 답 · 취소한 요청
                continue
            if data.get("config_mismatch") and "config" not in self._ros_warned:
                self._ros_warned.add("config")
                self._say("[intake] 경고: 경로 계획 노드의 시설 설정 (facility_zones.yaml) 이 이 PC 와 다릅니다. 저장소를 같은 판으로 맞추세요")
            if data.get("ok"):
                try:
                    value, error = plan_codec.decode_plan(data["plan"], ticket._fac), None
                except Exception as exc:
                    value, error = None, PlanError(f"경로 계획 노드의 결과를 읽지 못함 ({exc!r})")
            else:
                value, error = None, plan_codec.decode_error(data)
            ik = data.get("ik") or {}
            self.stats["ik_lula"] += int(ik.get("lula", 0)) + int(ik.get("refined", 0))
            self.stats["ik_dls"] += int(ik.get("fallback", 0))
            self._record(ticket, value, error, float(data.get("compute_ms") or 0.0) / 1000.0)
        if self._ros_pending:
            now = time.perf_counter()
            for number, ticket in list(self._ros_pending.items()):
                if now - ticket.submitted > self._ros_timeout:
                    del self._ros_pending[number]
                    self.stats["ros_timeouts"] += 1
                    self._say(f"[intake] 경고: 경로 계획 노드가 {ticket.label} 에 {self._ros_timeout:g} s 안에 답하지 않아 "
                              "계산 프로세스에서 다시 계산합니다")
                    self._dispatch(ticket)

    def poll(self) -> None:
        """온 결과를 받습니다 (기다리지 않음). Ticket.done() 이 부릅니다."""
        if self._link is not None or self._ros_pending:
            if self._link is None:
                self.detach_ros()
            else:
                self._poll_ros()
        rx = self._rx
        if rx is None:
            return
        try:
            while rx.poll(0):
                kind, number, body, seconds = pickle.loads(rx.recv_bytes())
                if kind == "ready":
                    self.ready = True
                    self._say(f"[intake] 경로 계획: 계산 프로세스 pid {number} 준비 (ARM #1 · ARM #2 궤적을 메인 스레드 밖에서 계산)")
                    continue
                if kind == "broken":
                    self._fail(f"계획기를 불러오지 못함 ({body})")
                    return
                ticket = self._pending.pop(number, None)
                if ticket is None:              # 취소된 요청
                    continue
                if kind == "ok":
                    value, error = pickle.loads(body), None
                else:
                    blob, text = body
                    value, error = None, None
                    if blob is not None:
                        try:
                            error = pickle.loads(blob)
                        except Exception:
                            error = None
                    if not isinstance(error, BaseException):
                        error = PlanError(text.strip().splitlines()[-1] if text else "계산 프로세스 오류")
                self._record(ticket, value, error, seconds)
        except (EOFError, OSError) as exc:
            self._fail(f"끝남 ({exc!r})")

    def summary(self) -> Dict:
        stats = dict(self.stats)
        done = stats["worker"] + stats["local"]
        stats["mean_compute_ms"] = round(stats["compute_ms"] / done, 1) if done else None
        for key in ("compute_ms", "max_compute_ms", "max_wait_ms"):
            stats[key] = round(stats[key], 1)
        return dict(stats, pid=self.pid, fallback=self.dead if self.dead not in (None, "닫음") else None,
                    ros_node=self._ros_state)


# ---------------------------------------------------------------------- 라인 하나에 하나
_SHARED: Optional[PlanService] = None


def shared(notify: Optional[Callable[[str], None]] = None) -> PlanService:
    """라인의 계산 프로세스 (없으면 띄움). ARM #1 · ARM #2 가 함께 씁니다."""
    global _SHARED
    if _SHARED is None or _SHARED.dead == "닫음":
        _SHARED = PlanService(notify)
    elif notify is not None and _SHARED.notify is None:
        _SHARED.notify = notify
    return _SHARED


def close_shared() -> Optional[Dict]:
    """재생을 멈출 때: 계산 프로세스를 끝내고 그 기록을 돌려줍니다."""
    global _SHARED
    service, _SHARED = _SHARED, None
    if service is None:
        return None
    service.close()
    return service.summary()


# ---------------------------------------------------------------------- 계산 프로세스
def _dump_error(exc: BaseException) -> Optional[bytes]:
    try:
        blob = pickle.dumps(exc, protocol=PROTOCOL)
        pickle.loads(blob)
        return blob
    except Exception:
        return None


def main() -> int:
    """표준 입력으로 (번호, pickle(call, args, kwargs)) 를 받아 계산하고 표준 출력으로 결과를 돌려줍니다."""
    out = os.dup(1)
    os.dup2(2, 1)                                   # 계획기가 print 해도 결과 파이프가 섞이지 않게 (stderr 로)
    sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != FEATURE_DIR]
    for folder in (ISAACSIM_DIR, SCENE_DIR):
        if str(folder) not in sys.path:
            sys.path.append(str(folder))
    from multiprocessing.connection import Connection

    rx, tx = Connection(0, writable=False), Connection(out, readable=False)
    try:
        import numpy  # noqa: F401
        from fanuc_m900ib700e import facility_arm_controller  # noqa: F401   미리 불러 첫 계획이 늦지 않게
    except Exception as exc:
        tx.send_bytes(pickle.dumps(("broken", 0, f"{exc!r} (python={sys.executable})", 0.0), protocol=PROTOCOL))
        return 1
    tx.send_bytes(pickle.dumps(("ready", os.getpid(), None, 0.0), protocol=PROTOCOL))
    while True:
        try:
            number, payload = pickle.loads(rx.recv_bytes())
        except (EOFError, OSError):
            return 0
        start = time.perf_counter()
        try:
            call, args, kwargs = pickle.loads(payload)
            message = ("ok", number, pickle.dumps(call(*args, **kwargs), protocol=PROTOCOL), time.perf_counter() - start)
        except Exception as exc:
            message = ("error", number, (_dump_error(exc), traceback.format_exc(limit=6)), time.perf_counter() - start)
        try:
            tx.send_bytes(pickle.dumps(message, protocol=PROTOCOL))
        except (EOFError, OSError):
            return 0


if __name__ == "__main__":
    sys.exit(main())
