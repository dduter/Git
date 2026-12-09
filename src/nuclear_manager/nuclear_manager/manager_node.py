"""ROS 2 Manager Node exposing /manager/evaluate_drum, /manager/query_slot, and /manager/facility_state."""

from __future__ import annotations

from pathlib import Path
import yaml

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from nuclear_interfaces.msg import FacilityState, PatrolAlert, SortDecision
from nuclear_interfaces.srv import EvaluateDrum, QuerySlot
from nuclear_manager.audit_logger import AuditLogger
from nuclear_manager.rule_validator import InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard


def _find_workspace_root() -> Path:
    """Locate the repository root containing config/drum_specs.yaml regardless of colcon install layout."""
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "drum_specs.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[4]


class NuclearManagerNode(Node):
    def __init__(self):
        super().__init__("nuclear_manager_node")

        default_root = _find_workspace_root()
        self.declare_parameter("config_dir", str(default_root / "config"))
        self.declare_parameter("audit_dir", str(default_root / "logs"))

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        audit_dir = Path(self.get_parameter("audit_dir").get_parameter_value().string_value)

        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))

        self.guard = SafetyGuard(drum_specs)
        self.validator = RuleValidator(drum_specs, facility_zones, self.guard)
        self.audit = AuditLogger(audit_dir)

        self.eval_srv = self.create_service(EvaluateDrum, "/manager/evaluate_drum", self._on_evaluate_drum)
        self.slot_srv = self.create_service(QuerySlot, "/manager/query_slot", self._on_query_slot)
        self.state_pub = self.create_publisher(FacilityState, "/manager/facility_state", 10)
        self.alert_sub = self.create_subscription(PatrolAlert, "/vision/patrol_alert", self._on_patrol_alert, 10)

        self.timer = self.create_timer(1.0, self._publish_state)
        self.get_logger().info(f"NuclearManagerNode ready (config={cfg_dir})")

    def _on_evaluate_drum(self, req: EvaluateDrum.Request, res: EvaluateDrum.Response):
        ins = req.inspection
        inp = InspectionInput(
            drum_id=ins.drum_id,
            defect_class=ins.defect_class,
            label_grade=ins.label_grade,
            measured_weight_kg=ins.measured_weight_kg,
            measured_dose_msvh=ins.measured_dose_msvh,
            apriltag_id=ins.apriltag_id if ins.apriltag_id >= 0 else None,
        )
        out = self.validator.evaluate(inp, reserve=True)
        saved = self.audit.record(inp, out)

        dec = SortDecision()
        dec.header.stamp = self.get_clock().now().to_msg()
        dec.drum_id = out.drum_id
        dec.result = out.result
        dec.fail_reasons = out.fail_reasons
        dec.target_lane = out.target_lane
        dec.target_zone = out.target_zone
        dec.pallet_slot_index = out.pallet_slot_index
        dec.target_slot_index = out.target_slot_index
        dec.dispatch_forklift_now = out.dispatch_forklift_now
        dec.batch_drum_ids = out.batch_drum_ids
        dec.safety_guard_approved = out.safety_guard_approved
        dec.decision_note = f"{out.decision_note} | ALARA_saved={saved:.4f}mSv"
        res.decision = dec

        log_msg = (
            f"[Evaluate] {out.drum_id} -> {out.result} ({out.target_lane}/{out.target_zone} "
            f"pallet_slot={out.pallet_slot_index} dispatch={out.dispatch_forklift_now})"
        )
        if out.result == "RECLASSIFIED_PASS":
            self.get_logger().warn(f"{log_msg} | {out.fail_reasons}")
        else:
            self.get_logger().info(log_msg)
        return res

    def _on_query_slot(self, req: QuerySlot.Request, res: QuerySlot.Response):
        zone, idx = self.validator.find_available_slot(req.requested_lane, req.requested_grade)
        if zone is None:
            res.available = False
            res.assigned_zone = "NONE"
            res.slot_index = -1
            res.trigger_interlock = self.validator.intake_interlock_active
            res.message = f"No slot available for {req.requested_lane}/{req.requested_grade}"
            return res

        xy = self.validator.facility_zones["storage_zones"][zone]["slots_xy"][idx]
        res.available = True
        res.assigned_zone = zone
        res.slot_index = idx
        res.slot_xy.x = float(xy[0])
        res.slot_xy.y = float(xy[1])
        res.slot_xy.z = 0.0
        res.trigger_interlock = False
        res.message = "OK"
        return res

    def _on_patrol_alert(self, msg: PatrolAlert):
        # Floor leak 1st MVP: log & surface warning alarm without physical pad deployment
        self.get_logger().warn(
            f"[PATROL ALARM] type={msg.alert_type} zone={msg.zone_id} "
            f"pos=({msg.position_map.x:.2f},{msg.position_map.y:.2f}) "
            f"dose={msg.zone_dose_msvh:.2f}mSv/h severity={msg.severity} | {msg.summary}"
        )

    def _publish_state(self):
        msg = FacilityState()
        msg.header.stamp = self.get_clock().now().to_msg()
        for zone_id, slots in self.validator.zone_slots.items():
            msg.zone_ids.append(zone_id)
            msg.slots_occupied.append(sum(1 for s in slots if s is not None))
            msg.slots_capacity.append(len(slots))
            msg.zone_cumulative_msv.append(0.0)
        msg.human_dose_saved_msv = float(self.audit.total_human_dose_saved_msv)
        msg.intake_interlock_active = self.validator.intake_interlock_active
        msg.active_gate_holder = ""
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = NuclearManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
