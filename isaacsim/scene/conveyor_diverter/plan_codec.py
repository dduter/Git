"""경로 계획 요청 · 결과를 JSON 으로 (Isaac Sim <-> ROS 2 계획 노드). numpy 만 씁니다.

ROS 2 제어에서 Isaac Sim 은 계획을 <namespace>/plan/request 로 맡기고 계획 노드 (plan_node.py) 가 <namespace>/plan/result 로
돌려줍니다 (std_msgs/String). 다른 PC · 다른 파이썬 (Isaac Sim 3.11, ROS 2 시스템 3.12) 사이라 pickle 대신 JSON 을 씁니다.

요청 {"id", "method", "args", "kwargs", "planner": {자리 값}, "label", "config_sha1"}
  method   DualFanucSafetyPlanner 의 plan_arm1_palletize | plan_arm1_pallet_refill | plan_arm2_overpack | plan_arm2_lid_place
  planner  부르기 전에 계획기에 적는 값 (PLANNER_FIELDS: 집는 자리 · 넣는 자리 등. 라인이 계획마다 고쳐 적음)
  config_sha1  시설 설정 (facility/config/facility_zones.yaml) 의 SHA-1. 노드 쪽 파일과 다르면 결과에 config_mismatch 를 답니다
결과 {"id", "ok", "plan": ArmTrajectoryPlan, "compute_ms", "ik", "config_mismatch"} 또는 {"id", "ok": false, "error", "error_type"}
"""
from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Sequence, Tuple

import numpy as np

FEATURE_DIR = Path(__file__).resolve().parent
FACILITY_CONFIG = FEATURE_DIR.parent / "facility" / "config" / "facility_zones.yaml"
METHODS = ("plan_arm1_palletize", "plan_arm1_pallet_refill", "plan_arm2_overpack", "plan_arm2_lid_place")
PLANNER_FIELDS = ("clean_pickup_xy", "bypass_handoff_xy", "overpack_load_xy", "lid_station_xy")
ERRORS = {"ValueError": ValueError, "RuntimeError": RuntimeError, "KeyError": KeyError, "TypeError": TypeError}


def config_sha1(path: Path = FACILITY_CONFIG) -> str:
    try:
        return hashlib.sha1(Path(path).read_bytes()).hexdigest()
    except OSError:
        return ""


def plain(value: Any) -> Any:
    """JSON 으로 보낼 수 있게 (numpy 값 · 튜플 -> float · list)."""
    if isinstance(value, dict):
        return {str(k): plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain(v) for v in value]
    if isinstance(value, np.ndarray):
        return plain(value.tolist())
    if isinstance(value, np.generic):
        return value.item()
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    raise TypeError(f"JSON 으로 보낼 수 없는 값: {type(value).__name__}")


def encode_call(call: Callable, args: Sequence = (), kwargs: Optional[Dict] = None, *, request_id: str, label: str = "",
                sha1: Optional[str] = None) -> Dict:
    """계획기 메서드 호출 -> 요청. 계획기의 메서드가 아니면 TypeError."""
    planner, method = getattr(call, "__self__", None), getattr(call, "__name__", "")
    if planner is None or method not in METHODS:
        raise TypeError(f"계획 노드에 맡길 수 있는 것은 계획기의 {METHODS} 입니다: {call!r}")
    state = {name: plain(getattr(planner, name)) for name in PLANNER_FIELDS if hasattr(planner, name)}
    return dict(id=str(request_id), method=method, args=plain(list(args)), kwargs=plain(dict(kwargs or {})), planner=state,
                label=str(label), config_sha1=config_sha1() if sha1 is None else sha1)


def run_request(request: Dict, make_planner: Callable[[], Any]) -> Any:
    """요청을 계산합니다 (계획 노드 쪽): 새 계획기에 자리 값을 적고 메서드를 부릅니다."""
    method = request.get("method")
    if method not in METHODS:
        raise ValueError(f"모르는 계획 {method!r}")
    planner = make_planner()
    for name, value in (request.get("planner") or {}).items():
        if name in PLANNER_FIELDS:
            setattr(planner, name, tuple(value) if isinstance(value, list) else value)
    args = [tuple(v) if isinstance(v, list) else v for v in request.get("args") or []]
    kwargs = {k: tuple(v) if isinstance(v, list) else v for k, v in (request.get("kwargs") or {}).items()}
    return getattr(planner, method)(*args, **kwargs)


def encode_plan(plan) -> Dict:
    """ArmTrajectoryPlan -> dict (관절각은 1e-6 도, 시간은 1e-6 초로 반올림)."""
    return dict(
        arm_id=plan.arm_id, task_type=plan.task_type, source_name=plan.source_name, target_name=plan.target_name,
        pick_xy=plain(plan.pick_xy), place_xy=plain(plan.place_xy), drum_mass_kg=float(plan.drum_mass_kg),
        release_mode=plan.release_mode, lid_seal_on_complete=bool(plan.lid_seal_on_complete),
        segments=[dict(name=s.name, duration_sec=float(s.duration_sec), hook_target_m=float(s.hook_target_m),
                       times_sec=np.round(np.asarray(s.times_sec, dtype=float), 6).tolist(),
                       joints_deg=np.round(np.asarray(s.joints_deg, dtype=float), 6).tolist(),
                       is_test_lift_check=bool(s.is_test_lift_check)) for s in plan.segments])


def decode_plan(data: Dict, fac):
    """dict -> fac.ArmTrajectoryPlan (fac = facility_arm_controller 모듈)."""
    segments = [fac.ArmPhaseSegment(name=str(s["name"]), duration_sec=float(s["duration_sec"]),
                                    hook_target_m=float(s["hook_target_m"]),
                                    times_sec=np.asarray(s["times_sec"], dtype=float),
                                    joints_deg=np.asarray(s["joints_deg"], dtype=float).reshape(-1, 6),
                                    is_test_lift_check=bool(s.get("is_test_lift_check", False))) for s in data["segments"]]
    return fac.ArmTrajectoryPlan(
        arm_id=str(data["arm_id"]), task_type=str(data["task_type"]), source_name=str(data["source_name"]),
        target_name=str(data["target_name"]), pick_xy=tuple(float(v) for v in data["pick_xy"]),
        place_xy=tuple(float(v) for v in data["place_xy"]), drum_mass_kg=float(data["drum_mass_kg"]),
        release_mode=str(data["release_mode"]), lid_seal_on_complete=bool(data.get("lid_seal_on_complete", False)),
        segments=segments)


def encode_result(request_id: str, plan=None, error: Optional[BaseException] = None, compute_s: float = 0.0,
                  ik: Optional[Dict] = None, config_mismatch: bool = False) -> Dict:
    out = dict(id=str(request_id), ok=error is None, compute_ms=round(float(compute_s) * 1000.0, 1))
    if error is None:
        out["plan"] = encode_plan(plan)
    else:
        out.update(error=str(error), error_type=type(error).__name__)
    if ik:
        out["ik"] = plain(ik)
    if config_mismatch:
        out["config_mismatch"] = True
    return out


def decode_error(data: Dict) -> BaseException:
    kind = ERRORS.get(str(data.get("error_type")), RuntimeError)
    return kind(str(data.get("error") or "계획 노드 오류"))


def split_id(request_id: str) -> Tuple[str, int]:
    token, _, number = str(request_id).rpartition(":")
    return token, int(number) if number.isdigit() else -1
