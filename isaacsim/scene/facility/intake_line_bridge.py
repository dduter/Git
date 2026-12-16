"""Opt-in adapter bridging teammate `conveyor_diverter` & `intake_inspection` into `sim_runner.py`.

Pure-Python top-level imports only (zero `pxr` / `omni` / `isaacsim` imports at import time).
All Isaac Sim / USD / PhysX modules are imported lazily inside `attach_stage()` and `start()`
with injectable callables/factories so every stage-order, fallback, pickup-selection,
bypass-bridging, pallet-accounting, radiation, circuit-breaker, and teardown path is
100% unit-testable on CPU without Isaac Sim.

Single ARM #1 ownership:
  `FacilityDualArmRig` remains the sole owner of `/World/Robots/ARM1_Fanuc700E` and `exec_arm1`.
  `IntakeLineRuntime` always runs with `arm=False` (and `end_stop.takeaway_after=0.0` when
  `external_arm1=True`). The bridge finalizes the external handoff after the measured test lift.
"""

from __future__ import annotations

import dataclasses
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Any, Callable, Dict, Iterable, List, Optional, Sequence, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from conveyor_diverter import diverter as dv  # noqa: E402
from conveyor_diverter.palletizer import grade_of  # noqa: E402
from facility.conveyor_router import DrumSpecInput  # noqa: E402


@dataclass(frozen=True)
class IntakeLineConfig:
    """Configuration for the opt-in `--intake-line` bridge in `sim_runner.py`."""

    enabled: bool = False
    inspection: str = "auto"
    seed: Optional[int] = None
    interval_sec: Optional[float] = None
    count: Optional[int] = None
    settle_sec: float = 0.6
    pickup_tolerance_m: float = 0.15
    max_tilt_deg: float = 10.0
    max_consecutive_errors: int = 5
    max_pick_attempts: int = 2
    bridge_bypass_to_hotcell: bool = True
    one_shot: bool = False


@dataclass(frozen=True)
class IntakePickupCandidate:
    """A stopped straight-through intake-line drum ready for ARM #1 palletizing."""

    drum_index: int
    drum_id: str
    prim_path: str
    grade: str
    xy: Tuple[float, float]
    z: float
    mass_kg: float
    dose_msvh: float
    serial: str


class IntakeLineBridge:
    """Lifecycle & runtime adapter between `sim_runner.py` and teammate `IntakeLineRuntime`."""

    def __init__(
        self,
        config: IntakeLineConfig,
        *,
        notify: Optional[Callable[[str], None]] = None,
    ) -> None:
        if config.inspection not in ("off", "auto", "live", "collect"):
            raise ValueError(f"Unsupported intake inspection mode: {config.inspection!r}")
        self.config = config
        self.notify = notify or (lambda text: print(text, flush=True))
        self.effective_inspection: str = config.inspection
        self.runtime: Any = None
        self.attached: bool = False
        self.faulted: bool = False
        self.consecutive_errors: int = 0
        self.errors: List[str] = []
        self._closed: bool = False
        self._finished_cursor: int = 0
        self._claimed_indices: set[int] = set()
        self._pick_attempts: Dict[int, int] = {}
        self._contact_drum: Optional[Dict[str, Any]] = None
        self._contact_lifted = False
        self.bridged_bypass_count: int = 0
        self.decon_exit_count: int = 0
        self.clean_placed_count: int = 0
        self.dropped_pickup_count: int = 0
        self.one_shot_outcome: Optional[Dict[str, Any]] = None
        self._stage: Any = None

    @property
    def one_shot_finished(self) -> bool:
        return bool(self.config.one_shot and self.one_shot_outcome is not None)

    @property
    def belt_z(self) -> float:
        spec = getattr(self.runtime, "spec", None)
        if spec is not None and hasattr(spec, "belt_z"):
            return float(spec.belt_z)
        return 0.65

    def attach_stage(
        self,
        stage: Any,
        *,
        load_camera_specs_fn: Optional[Callable[[], Any]] = None,
        attach_gate_structure_fn: Optional[Callable[[Any], Any]] = None,
        attach_gate_camera_fn: Optional[Callable[[Any, Any], Any]] = None,
        load_diverter_specs_fn: Optional[Callable[[], Any]] = None,
        attach_line_fn: Optional[Callable[[Any, Any], Any]] = None,
        set_physics_rate_fn: Optional[Callable[[Any, int], Any]] = None,
        physics_hz: int = 120,
    ) -> Dict[str, Any]:
        """Attach shifted IntakeGate, D455 cameras, physical IntakeLine, and 120 Hz physics rate.

        Never invokes `attach_palletizer` or `OmniScriptingAPI` so `FacilityDualArmRig` stays
        the sole ARM #1 owner and only one `IntakeLineRuntime` is ever created.
        """
        if load_camera_specs_fn is None:
            from intake_inspection import gate_camera as gc

            load_camera_specs_fn = gc.load_specs
        if attach_gate_structure_fn is None or attach_gate_camera_fn is None:
            from intake_inspection import gate_camera_usd as gc_usd

            if attach_gate_structure_fn is None:
                attach_gate_structure_fn = gc_usd.attach_gate_structure
            if attach_gate_camera_fn is None:
                attach_gate_camera_fn = gc_usd.attach_gate_camera
        if load_diverter_specs_fn is None:
            load_diverter_specs_fn = dv.load_specs
        if attach_line_fn is None or set_physics_rate_fn is None:
            from conveyor_diverter import diverter_usd as dv_usd

            if attach_line_fn is None:
                attach_line_fn = dv_usd.attach_line
            if set_physics_rate_fn is None:
                set_physics_rate_fn = dv_usd.set_physics_rate

        # (a) Shifted scanner gate structure (copies materials from & deactivates facility Scanner_*)
        attach_gate_structure_fn(stage)

        # (b) Gate & entrance D455 cameras (graceful fallback on missing asset for auto/off)
        cameras_attached: List[str] = []
        try:
            cam_specs = load_camera_specs_fn()
            cams: Iterable[Any] = cam_specs.values() if isinstance(cam_specs, dict) else cam_specs
            for cam in cams:
                attach_gate_camera_fn(stage, cam)
                cameras_attached.append(str(getattr(cam, "name", cam)))
        except (FileNotFoundError, RuntimeError) as exc:
            if self.config.inspection in ("live", "collect"):
                raise
            msg = (
                f"[sim_runner][intake_line] WARNING: gate camera attach failed ({exc}); "
                "downgrading inspection to 'off' and continuing"
            )
            self.errors.append(msg)
            self.notify(msg)
            self.effective_inspection = "off"

        # (c) Physical intake belt, rails, lightbeams, dual diverter arms & decon branch
        diverter_specs = load_diverter_specs_fn()
        attach_line_fn(stage, diverter_specs)

        # (d) 120 Hz PhysX rate required for swing-arm drum contact
        set_physics_rate_fn(stage, int(physics_hz))

        self.attached = True
        self._stage = stage
        return {
            "attached": True,
            "cameras": cameras_attached,
            "effective_inspection": self.effective_inspection,
            "physics_hz": int(physics_hz),
        }

    def hide_static_pallet_mockups(self, stage: Any) -> int:
        """Deactivate static Load A/B visual mockup drums when dynamic forklift pallets are off."""
        hidden = 0
        for root_path in ("/World/Facility/Pallets/ActiveLoadA", "/World/Facility/Pallets/ActiveLoadB"):
            root = stage.GetPrimAtPath(root_path)
            if not root or (hasattr(root, "IsValid") and not root.IsValid()):
                continue
            for child in root.GetChildren():
                name = str(child.GetName())
                if name.startswith("Drum"):
                    child.SetActive(False)
                    hidden += 1
        return hidden

    def start(
        self,
        stage: Any,
        *,
        external_arm1: bool,
        runtime_factory: Optional[Callable[..., Any]] = None,
    ) -> Any:
        """Create and start `IntakeLineRuntime(..., arm=False)` after `world.reset()` + warmup."""
        if runtime_factory is None:
            from conveyor_diverter.line_runtime import IntakeLineRuntime

            runtime_factory = IntakeLineRuntime

        def _create(inspection_mode: str) -> Any:
            return runtime_factory(
                stage,
                arm=False,
                inspection=inspection_mode,
                seed=self.config.seed,
                interval_sec=self.config.interval_sec,
                count=self.config.count,
                notify=self.notify,
            )

        try:
            runtime = _create(self.effective_inspection)
        except ConnectionError as exc:
            if self.effective_inspection == "live":
                raise
            if self.effective_inspection == "auto":
                msg = (
                    f"[sim_runner][intake_line] Inspection server unavailable ({exc}); "
                    "falling back to inspection='off'"
                )
                self.notify(msg)
                self.effective_inspection = "off"
                runtime = _create("off")
            else:
                raise

        if external_arm1 and getattr(runtime, "end_stop", None) is not None:
            runtime.end_stop = dataclasses.replace(runtime.end_stop, takeaway_after=0.0)

        self.runtime = runtime
        self._stage = stage
        self._closed = False
        self.faulted = False
        self.consecutive_errors = 0
        return runtime

    def step_runtime(self) -> bool:
        """Advance `runtime.update()` with circuit-breaker fault isolation."""
        if self.runtime is None or self._closed or self.faulted:
            return False
        try:
            # The runtime's generic exit detector also treats an off-belt or tilted
            # drum as taken. Keep the claimed drum in its physics callback, but defer
            # frame-side exit classification to ARM #1's measured lift check.
            drum = self._contact_drum
            active = self.runtime.active if drum is not None and not self._contact_lifted else None
            if active is None:
                self.runtime.update()
            else:
                position = active.index(drum)
                active.pop(position)
                try:
                    self.runtime.update()
                finally:
                    active.insert(position, drum)
            self.consecutive_errors = 0
            return True
        except Exception as exc:
            self.consecutive_errors += 1
            msg = (
                f"[sim_runner][intake_line] runtime.update error "
                f"({self.consecutive_errors}/{self.config.max_consecutive_errors}): {exc!r}"
            )
            self.errors.append(msg)
            self.notify(msg)
            if self.consecutive_errors >= self.config.max_consecutive_errors:
                self.faulted = True
                if self._contact_drum is not None or self.clean_placed_count:
                    # Closing removes the drum subtree, including drums seated on pallets.
                    self.notify("[sim_runner][intake_line] Circuit breaker tripped; stopped intake frame updates")
                else:
                    self.notify("[sim_runner][intake_line] Circuit breaker tripped; closing intake runtime")
                    self.close()
            return False

    def poll_ready_pickup(
        self,
        open_slots: Dict[str, Sequence[int]],
        pallet_seating: Dict[str, bool],
        nominal_pickup_xy: Tuple[float, float],
    ) -> Optional[IntakePickupCandidate]:
        """Return the next settled straight-through drum eligible for ARM #1 pickup, or None."""
        if self.runtime is None or self._closed or self.faulted or self.one_shot_finished:
            return None

        now = float(getattr(self.runtime, "time", 0.0))
        nom_x, nom_y = float(nominal_pickup_xy[0]), float(nominal_pickup_xy[1])

        for drum in list(getattr(self.runtime, "active", [])):
            stopped_at = drum.get("stopped_at")
            if stopped_at is None:
                continue
            idx = int(drum["index"])
            if idx in self._claimed_indices:
                continue
            if (now - float(stopped_at)) < float(self.config.settle_sec):
                continue
            xy = drum.get("xy")
            z = drum.get("z")
            if xy is None or z is None:
                continue
            dist = math.hypot(float(xy[0]) - nom_x, float(xy[1]) - nom_y)
            if dist > float(self.config.pickup_tolerance_m):
                continue
            tilt_deg = float(drum.get("tilt_deg", 0.0))
            if tilt_deg >= float(self.config.max_tilt_deg):
                continue

            info = drum["info"]
            raw_grade = str(grade_of(info, drum.get("verdict"))).upper()
            grade = "B" if raw_grade == "B" else "A"
            if not open_slots.get(grade):
                continue
            if not bool(pallet_seating.get(grade, True)):
                continue

            self._claimed_indices.add(idx)
            dose = getattr(info, "dose_measured_msvh", None)
            if dose is None:
                dose = getattr(info, "dose_msvh", 0.5)
            return IntakePickupCandidate(
                drum_index=idx,
                drum_id=f"INTAKE_DRUM_{idx:04d}",
                prim_path=str(drum["path"]),
                grade=grade,
                xy=(float(xy[0]), float(xy[1])),
                z=float(z),
                mass_kg=float(getattr(info, "mass_kg", 240.0)),
                dose_msvh=float(dose),
                serial=str(getattr(info, "serial", "")),
            )
        return None

    def mark_pick_failed(self, drum_index: int, reason: str = "") -> bool:
        """Record a failed ARM #1 pick/plan attempt; drop via stand-in after `max_pick_attempts`.

        Returns True if the drum was dropped via stand-in fallback, False if it may be retried.
        """
        idx = int(drum_index)
        if self._contact_drum is not None and self._contact_drum["index"] == idx and not self._contact_lifted:
            self._contact_drum = None
        attempts = self._pick_attempts.get(idx, 0) + 1
        self._pick_attempts[idx] = attempts
        msg = (
            f"[sim_runner][intake_line] ARM #1 pick attempt {attempts}/{self.config.max_pick_attempts} "
            f"failed for drum #{idx}: {reason}"
        )
        self.errors.append(msg)
        self.notify(msg)

        if not self.config.one_shot and attempts < int(self.config.max_pick_attempts):
            self._claimed_indices.discard(idx)
            return False

        failure_reason = str(reason or "PICK_FAILED")
        self._release_stalled_drum(idx, reason=failure_reason if self.config.one_shot else None)
        self.dropped_pickup_count += 1
        if self.config.one_shot and self.one_shot_outcome is None:
            self.one_shot_outcome = {
                "status": "failed",
                "drum_index": idx,
                "drum_id": f"INTAKE_DRUM_{idx:04d}",
                "reason": failure_reason,
            }
        return True

    def begin_contact_pick(self, drum_index: int) -> None:
        if self._contact_drum is not None or drum_index not in self._claimed_indices:
            raise ValueError(f"Invalid ARM #1 contact claim for drum #{drum_index}")
        self._contact_drum = next(d for d in self.runtime.active if d["index"] == drum_index)
        self._contact_lifted = False

    def confirm_contact_lift(self) -> None:
        if self._contact_lifted:
            return
        drum = self._contact_drum
        if drum is None:
            raise RuntimeError("ARM #1 test lift has no claimed intake drum")
        self.runtime._finish(drum, dv.STRAIGHT, None, taken_by="external")
        self._contact_lifted = True
        self.notify(f"[sim_runner][intake_line] Contact lift verified for drum #{drum['index']}")

    @property
    def contact_lifted(self) -> bool:
        return self._contact_lifted

    def _clear_contact_pick(self) -> None:
        idx = self._contact_drum["index"]
        self._claimed_indices.discard(idx)
        self._pick_attempts.pop(idx, None)
        self._contact_drum = None
        self._contact_lifted = False

    def abort_contact_pick(self, reason: str) -> None:
        """Use stand-in cleanup after failure, including a drum already handed off."""
        drum = self._contact_drum
        if drum is None:
            return
        remove_prim = True
        if drum in self.runtime.active:
            try:
                self.runtime._finish(drum, None, reason, taken_by="stand_in")
                remove_prim = False
            except Exception as exc:
                self.errors.append(f"Contact abort cleanup error for #{drum['index']}: {exc!r}")
                if drum in self.runtime.active:
                    self.runtime.active.remove(drum)
        if remove_prim:
            self._stage.RemovePrim(drum["path"])
        for record in self.runtime.finished:
            if record["index"] == drum["index"]:
                record.update(lost=reason, ok=False)
        self.dropped_pickup_count += 1
        self.errors.append(reason)
        if self.config.one_shot and self.one_shot_outcome is None:
            idx = int(drum["index"])
            self.one_shot_outcome = {
                "status": "failed",
                "drum_index": idx,
                "drum_id": f"INTAKE_DRUM_{idx:04d}",
                "reason": str(reason or "CONTACT_ABORTED"),
            }
        self._clear_contact_pick()

    def complete_contact_pick(self, drum_id: str, grade: str, conv_router: Any, *, forklift_exchange: bool) -> bool:
        if not self._contact_lifted:
            raise RuntimeError("ARM #1 placement requires a verified intake handoff")
        drum_index = int(self._contact_drum["index"]) if self._contact_drum is not None else -1
        full = self.record_clean_placement(drum_id, grade, conv_router, forklift_exchange=forklift_exchange)
        if self.config.one_shot and self.one_shot_outcome is None:
            self.one_shot_outcome = {
                "status": "placed",
                "drum_index": drum_index,
                "drum_id": str(drum_id),
                "grade": "B" if str(grade).upper() == "B" else "A",
                "reason": None,
            }
        self._clear_contact_pick()
        return full

    def _release_stalled_drum(self, drum_index: int, *, reason: Optional[str] = None) -> None:
        if self.runtime is None:
            return
        target = next((d for d in list(getattr(self.runtime, "active", [])) if int(d.get("index", -1)) == drum_index), None)
        if target is None:
            return
        finish_fn = getattr(self.runtime, "_finish", None)
        if callable(finish_fn):
            try:
                if reason is not None:
                    finish_fn(target, None, reason, taken_by="stand_in")
                else:
                    finish_fn(target, dv.STRAIGHT, None, taken_by="stand_in")
                if reason is not None:
                    for record in getattr(self.runtime, "finished", []):
                        if record.get("index") == drum_index:
                            record.update(lost=reason, ok=False)
                return
            except Exception as exc:
                self.errors.append(f"stand_in release error for #{drum_index}: {exc!r}")
        try:
            self.runtime.active.remove(target)
        except ValueError:
            pass
        if self._stage is not None and target.get("path"):
            try:
                self._stage.RemovePrim(target["path"])
            except Exception:
                pass

    def record_clean_placement(self, drum_id: str, grade: str, conv_router: Any, *, forklift_exchange: bool = True) -> bool:
        """Record an ARM #1 intake-line placement on Load A/B and return True if pallet is now 4/4 full."""
        g = "B" if str(grade).upper() == "B" else "A"
        pal = conv_router.pallet_load_b if g == "B" else conv_router.pallet_load_a
        pal.add_drum(drum_id)
        self.clean_placed_count += 1
        if pal.is_full:
            if forklift_exchange and getattr(conv_router, "external_arm_handoff", False):
                pal.state = "FULL_WAITING_FORKLIFT"
                conv_router.forklift_dispatch_events.append({"grade": g, "pallet_id": pal.pallet_id})
            else:
                pal.state = "FULL"
            return True
        return False

    def drain_bypass_exits(self, conv_router: Any) -> List[Any]:
        """Bridge newly finished `dv.BYPASS` exits into `conv_router` at the bypass L-corner."""
        if self.runtime is None:
            return []
        finished = getattr(self.runtime, "finished", [])
        bridged: List[Any] = []
        while self._finished_cursor < len(finished):
            rec = finished[self._finished_cursor]
            self._finished_cursor += 1
            if rec.get("lost") is not None:
                continue
            exit_route = rec.get("exit")
            if exit_route == dv.DECON:
                self.decon_exit_count += 1
                self.notify(
                    f"[sim_runner][intake_line] Decon exit logged for drum #{rec.get('index')} "
                    "(facility decon_enabled=False)"
                )
                continue
            if exit_route == dv.BYPASS and self.config.bridge_bypass_to_hotcell:
                idx = int(rec.get("index", self.bridged_bypass_count + 1))
                dose = rec.get("dose_measured_msvh")
                if dose is None:
                    dose = rec.get("dose_msvh", 3.0)
                spec = DrumSpecInput(
                    drum_id=f"INTAKE_BYPASS_{idx:04d}",
                    legal_grade="B" if str(rec.get("grade", "A")).upper() == "B" else "A",
                    dose_msvh=float(dose),
                    surface_bq_cm2=0.5,
                    damaged=bool(rec.get("damage") or rec.get("model_damaged")),
                    mass_kg=float(rec.get("mass_kg", 240.0)),
                    serial=str(rec.get("serial", "")),
                )
                ad = conv_router.inject_bypass_corner_drum(spec)
                self.bridged_bypass_count += 1
                bridged.append(ad)
        return bridged

    def active_radiation_sources(self) -> List[Tuple[float, float, float, float]]:
        """Export `(x, y, z, dose_msvh)` tuples for live intake-line drums."""
        if self.runtime is None or self._closed:
            return []
        sources: List[Tuple[float, float, float, float]] = []
        for drum in getattr(self.runtime, "active", []):
            xy = drum.get("xy")
            z = drum.get("z")
            if xy is None or z is None:
                continue
            info = drum.get("info")
            dose = getattr(info, "dose_measured_msvh", None) if info is not None else None
            if dose is None:
                dose = getattr(info, "dose_msvh", 0.5) if info is not None else 0.5
            sources.append((float(xy[0]), float(xy[1]), float(z), float(dose)))
        return sources

    def summary_brief(self) -> Dict[str, Any]:
        """Return compact telemetry suitable for `/facility/conveyor/state` and exit summary."""
        rt = self.runtime
        return {
            "enabled": bool(self.config.enabled),
            "attached": bool(self.attached),
            "faulted": bool(self.faulted),
            "inspection_mode": str(getattr(rt, "inspection_mode", self.effective_inspection)),
            "spawned": int(getattr(rt, "spawned", 0)) if rt is not None else 0,
            "active": len(getattr(rt, "active", [])) if rt is not None else 0,
            "finished": len(getattr(rt, "finished", [])) if rt is not None else 0,
            "clean_placed": int(self.clean_placed_count),
            "bridged_bypass": int(self.bridged_bypass_count),
            "decon_exits": int(self.decon_exit_count),
            "dropped_pickup": int(self.dropped_pickup_count),
            "errors": len(self.errors),
            "one_shot": bool(self.config.one_shot),
            "one_shot_outcome": self.one_shot_outcome,
        }

    def close(self) -> None:
        """Idempotently close the underlying `IntakeLineRuntime`."""
        if self._closed:
            return
        self._closed = True
        if self.runtime is not None:
            try:
                self.runtime.close()
            except Exception as exc:
                msg = f"[sim_runner][intake_line] close error: {exc!r}"
                self.errors.append(msg)
                self.notify(msg)
