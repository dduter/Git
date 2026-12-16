"""웹 브리지가 받을 토픽 (rclpy 없이): 중앙 nuclear_manager 가 넘긴 것 (기본) 또는 원래 토픽."""
from __future__ import annotations

from typing import Dict, Iterable


def source_topics(prefix: str, sim: str, cameras: Iterable[str], gate_topic: str, pickup_topic: str) -> Dict:
    """받을 토픽. prefix (nuclear_manager 의 intake_monitor_prefix) 가 있으면 manager 가 넘긴 것, 비면 원래 토픽."""
    if prefix:
        return dict(sim=f"{prefix}/sim", layout=f"{prefix}/layout", gate=f"{prefix}/gate_verdict",
                    pickup=f"{prefix}/cam2/verdict", replies={c: f"{prefix}/{c}/inspection_reply" for c in cameras})
    return dict(sim=f"{sim}/monitor", layout=f"{sim}/layout", gate=gate_topic, pickup=pickup_topic,
                replies={c: f"/intake/{c}/inspection_reply" for c in cameras})
