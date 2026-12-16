"""순찰로봇 3노드 계층(`/patrol/*`) 및 Isaac Sim 경계(`/patrol/sim/*`) 토픽·서비스·QoS 정의.

`project` 브랜치 `nuclear_intake` 의 `/intake/<노드>/<토픽>` 규칙과 1:1 대칭입니다:
- `/patrol/manager/patrol_mode`, `/patrol/inspector/manifest`, `/patrol/sim/layout` 은
  `TRANSIENT_LOCAL` (latched) QoS 를 써서 노드 기동 순서와 무관하게 최신 설정·운전 모드를 즉시 전달합니다.
"""

from __future__ import annotations

# ---------------------------------------------------------------------------
# 1. 운영자 · 대시보드 · 상위 통합 매니저 <-> /patrol/manager
# ---------------------------------------------------------------------------
SRV_MANAGER_START = "/patrol/manager/start"
SRV_MANAGER_STOP = "/patrol/manager/stop"
SRV_MANAGER_ESTOP = "/patrol/manager/estop"
SRV_MANAGER_RESET = "/patrol/manager/reset"

TOPIC_MANAGER_MODE = "/patrol/manager/patrol_mode"          # latched (TRANSIENT_LOCAL), /intake/manager/line_mode 대응
TOPIC_MANAGER_COMMAND = "/patrol/manager/command"
TOPIC_MANAGER_SLOT_MANIFEST = "/patrol/manager/slot_manifest"
TOPIC_MANAGER_STATUS = "/patrol/manager/status"
TOPIC_MANAGER_INSPECTION_LOG = "/patrol/manager/inspection_log"
TOPIC_MANAGER_ALERTS = "/patrol/manager/alerts"

# ---------------------------------------------------------------------------
# 2. /patrol/navigator & /patrol/inspector 상향 보고 및 하향 설정
# ---------------------------------------------------------------------------
TOPIC_NAV_CMD = TOPIC_MANAGER_MODE
TOPIC_NAV_STATUS = "/patrol/navigator/status"
TOPIC_NAV_EVENTS = "/patrol/navigator/events"

TOPIC_INSPECT_MANIFEST = "/patrol/inspector/manifest"       # latched (TRANSIENT_LOCAL)
TOPIC_INSPECT_STATUS = "/patrol/inspector/status"
TOPIC_INSPECT_VERDICT = "/patrol/inspector/verdict"

# ---------------------------------------------------------------------------
# 3. /patrol/navigator <-> /patrol/inspector (작업 위임 RPC over JSON topics)
# ---------------------------------------------------------------------------
TOPIC_INSPECT_REQUEST = "/patrol/inspector/request"
TOPIC_INSPECT_RESPONSE = "/patrol/inspector/response"

# ---------------------------------------------------------------------------
# 4. ROS 2 <-> Isaac Sim 경계 (/patrol/sim/* — PatrolSimControlLink)
# ---------------------------------------------------------------------------
DEFAULT_SIM_NAMESPACE = "/patrol/sim"


def sim_topic(relative_name: str, sim_namespace: str = DEFAULT_SIM_NAMESPACE) -> str:
    return f"{sim_namespace.rstrip('/')}/{relative_name.lstrip('/')}"


TOPIC_SIM_DRIVE_CMD = sim_topic("drive_cmd")
TOPIC_SIM_ESTOP = sim_topic("estop")
TOPIC_SIM_FACILITY_ESTOP = sim_topic("facility_estop")   # latched; 중앙 nuclear_manager 시설 비상정지
TOPIC_SIM_CAM_REQUEST = sim_topic("cam/request")
TOPIC_SIM_CAM_CAPTURES = sim_topic("cam/captures")
TOPIC_SIM_DOSE = sim_topic("dose")
TOPIC_SIM_GATES_CMD = sim_topic("gates/cmd")
TOPIC_SIM_GATES_STATE = sim_topic("gates/state")
TOPIC_SIM_GATES_EVENTS = sim_topic("gates/events")
TOPIC_SIM_LAYOUT = sim_topic("layout")                      # latched (TRANSIENT_LOCAL)
TOPIC_SIM_STATE = sim_topic("state")
