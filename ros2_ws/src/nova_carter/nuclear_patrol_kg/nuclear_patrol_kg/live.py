"""순찰 중 점검 로그를 따라 읽어 판정하고, 순찰이 끝나면 재확인할 촬영 면을 고릅니다 (ROS 비의존).

재확인 요청 조건: 운영자가 시작한 순찰이 SUCCEEDED 로 끝났고, 매니저가 IDLE 이며, 판정 큐에 드럼이 남아 있을 때
한 번만. 정지 · 비상정지 · 실패 · 다른 순찰 시작이 끼어들면 보내지 않고, 재확인 순찰 뒤에는 다시 요청하지 않습니다.

경보 해제 조건: 드럼을 못 읽은 것만이 원인인 경보(문제 항목 없음)가, 같은 촬영 면을 다시 점검해 OK 가 됐을 때만.
선량 · 라벨 불일치 · 미등록 · 판독 충돌 경보는 뒤에 OK 가 나와도 자동 해제하지 않습니다 (사람이 확인).
"""
import json
from pathlib import Path
import time

from .engine import record, start_run

CATALOG = {"views": {}, "snapshot_only": True}


class LiveJudge:
    def __init__(self, path, db, tag, idle_timeout=30.0, clock=time.monotonic, catalog=None):
        self.path, self.db, self.tag = Path(path), db, tag
        self.idle_timeout, self.clock = idle_timeout, clock
        self.catalog = catalog if catalog is not None else CATALOG
        # 노드가 뜨기 전의 기록은 이전 순찰 것이므로 읽지 않습니다.
        self.offset = self.path.stat().st_size if self.path.exists() else 0
        self.mission = None      # 지금 지켜보는 순찰 ID
        self.run = None          # 판정 회차 (재확인 순찰은 원래 순찰의 회차를 이어 씀)
        self.done = set()
        self.ready_since = None  # 완료 후 매니저 IDLE 을 기다리기 시작한 시각
        self.requested = None    # 요청한 촬영 면 (재확인 순찰이 시작되기 전)
        self.rechecking = False
        self.alarms = {}         # {촬영 면: {state, auto_clearable, missing, problems, ...}}

    def poll(self):
        """새로 완성된 점검 기록을 판정해 결과 목록을 돌려줍니다."""
        if self.run is None or not self.path.exists():
            return []
        out = []
        with self.path.open("rb") as f:
            f.seek(self.offset)
            for raw in f:
                if not raw.endswith(b"\n"):
                    break
                event_id = f"byte/{self.offset}"
                self.offset += len(raw)
                if raw.strip():
                    try:
                        event = json.loads(raw)
                        if (
                            event.get("type", "inspection") == "inspection"
                            and event.get("manifest_snapshot") is None
                            and not self.catalog.get("snapshot_only")
                            and self.catalog.get("views")
                        ):
                            event = {
                                **event,
                                "manifest_snapshot": {
                                    "version": 1,
                                    "source": "yaml_fallback",
                                    "revision": None,
                                    "views": self.catalog["views"],
                                },
                            }
                        out += record(self.db, self.run, event_id, event, self.catalog, (), 3600)
                        self._track_alarm(event)
                    except (ValueError, KeyError, TypeError, AttributeError) as exc:
                        out.append({"status": "ERROR", "reason": f"{event_id}: {exc}"})
        return out

    def _track_alarm(self, event):
        view, status = event["viewpoint"], event.get("status")
        old = self.alarms.get(view)
        photos = list(event.get("photos") or [])
        if status == "ALARM":
            problems, missing = list(event.get("problems") or []), list(event.get("missing") or [])
            clearable = bool(missing and photos and not problems)
            if old and old["state"] == "OPEN" and not old["auto_clearable"]:
                clearable = False  # 사람이 봐야 하는 경보는 뒤의 판독 실패로 약해지지 않습니다.
                problems = old["problems"]
            self.alarms[view] = {"state": "OPEN", "auto_clearable": clearable, "missing": missing,
                                 "problems": problems, "opened_by": self.mission,
                                 "photo": photos[-1] if photos else ""}
        elif status == "OK" and photos and old and old["state"] == "OPEN" and old["auto_clearable"]:
            self.alarms[view] = {**old, "state": "RESOLVED", "resolved_by": self.mission,
                                 "resolved_photo": photos[-1]}

    def pending(self):
        """재확인 큐: {촬영 면: [드럼 ID, ...]}."""
        views = {}
        for serial, payload in self.db.execute(
                "SELECT q.serial, e.payload FROM recheck_queue q JOIN events e USING(seq) "
                "WHERE q.run=? ORDER BY q.serial", (self.run,)):
            views.setdefault(json.loads(payload)["viewpoint"], []).append(serial)
        return views

    def on_navigator(self, mission, state):
        """순찰 노드 상태. 새 순찰이면 회차를 열고, 성공 완료면 재확인 판단을 예약합니다."""
        if not mission or mission in self.done:
            return []
        out = []
        if state == "RUNNING" and mission != self.mission:
            self.mission, self.ready_since = mission, None
            self.rechecking = self.requested is not None
            if not self.rechecking:
                self.run = f"{self.tag}/{mission}"
                start_run(self.db, self.run, self.catalog, (), 3600)
            self.requested = None
        elif mission == self.mission and state in ("SUCCEEDED", "FAILED", "CANCELED"):
            out = self.poll()
            self.done.add(mission)
            if state == "SUCCEEDED" and not self.rechecking and self.pending():
                self.ready_since = self.clock()
        return out

    def on_manager(self, status):
        """매니저 상태. 지금 재확인을 요청해도 되면 촬영 면 목록을, 아니면 None 을 돌려줍니다."""
        if self.ready_since is None:
            return None
        mode = status.get("mode")
        blocked = (status.get("estop_latched") or status.get("facility_estop_active")
                   or status.get("pending_mission") or mode in ("STOP", "ESTOP", "RETURN_HOME")
                   or status.get("active_mission_id") != self.mission
                   or self.clock() - self.ready_since > self.idle_timeout)
        if blocked:
            self.ready_since = None
            return None
        if mode != "IDLE" or status.get("run"):
            return None
        self.ready_since = None
        self.requested = sorted(self.pending())
        return self.requested or None
