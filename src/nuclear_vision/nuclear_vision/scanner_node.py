"""Run the facility's two-class Cam1 detector in the ROS 2 process."""

import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .label_reader import Templates as LabelTemplates, load_db as load_label_db, read_labels

DRUM_GRADES = {"drum_intermediate": "A", "drum_low": "B"}
LABEL_GRADES = {"intermediate": "A", "low": "B"}


class ScannerNode(Node):
    def __init__(self):
        super().__init__("facility_scanner")
        try:
            from ultralytics import YOLO

            weights = Path(self.declare_parameter("weights", "").value).expanduser()
            if not weights.is_file():
                raise ValueError("Set the weights parameter to the Cam1 best.pt file")
            self._model = YOLO(str(weights))
            tex_dir = Path(__file__).resolve().parent / "textures"
            self._label_templates = LabelTemplates(str(tex_dir)) if tex_dir.is_dir() else None
            db_csv = str(self.declare_parameter("label_db_csv", "").value).strip()
            self._label_db = load_label_db(db_csv) if db_csv and Path(db_csv).is_file() else {}
            self._verdict_pub = self.create_publisher(String, "/facility/scanner/verdict", 10)
            self.create_subscription(Image, "/facility/scanner/image", self._on_image, 1)
        except Exception:
            self.destroy_node()
            raise

    def _on_image(self, msg: Image) -> None:
        drum_id = msg.header.frame_id
        if (
            not drum_id or msg.encoding != "bgr8" or not msg.width or not msg.height
            or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step
        ):
            self.get_logger().warning("Discarded malformed scanner image")
            return

        try:
            pixels = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
            bgr = np.ascontiguousarray(pixels[:, :msg.width * 3].reshape(msg.height, msg.width, 3))
            result = self._model.predict(bgr, conf=0.25, device="cpu", verbose=False)[0]
            detections = (
                (float(score), result.names[int(label)])
                for score, label in zip(result.boxes.conf.tolist(), result.boxes.cls.tolist())
                if result.names[int(label)] in DRUM_GRADES
            )
            confidence, label = max(detections, default=(0.0, ""))
        except Exception as exc:
            self.get_logger().error(f"Inference failed for {drum_id}: {exc}")
            return

        label_res = None
        if self._label_templates is not None:
            try:
                lbls = read_labels(bgr, self._label_templates, self._label_db)
                if lbls:
                    label_res = max(lbls, key=lambda r: (float(r.get("kind_score", 0.0)), float(r.get("label_px", 0.0))))
            except Exception as exc:
                self.get_logger().warning(f"OpenCV label reader failed for {drum_id}: {exc}")

        lbl_status = label_res["status"] if label_res else None
        lbl_kind = label_res.get("kind") if label_res else None
        lbl_serial = label_res.get("serial") if label_res else None
        lbl_bad = lbl_status in ("MISMATCH", "UNREGISTERED", "CODE_CONFLICT", "RECHECK")
        grade = DRUM_GRADES.get(label) or LABEL_GRADES.get(str(lbl_kind))

        self._verdict_pub.publish(String(data=json.dumps({
            "drum_id": drum_id,
            "legal_grade": grade,
            "yolo_class": label,
            "yolo_confidence": confidence,
            "label_status": lbl_status,
            "label_serial": lbl_serial,
            "label_kind": lbl_kind,
            "damaged": bool(lbl_bad),
            "defect_class": "drum_label_damaged" if lbl_bad else "drum_normal",
            "source": "VISION_ROS2_BEST_PT" if label else "VISION_ROS2_SENSOR_FALLBACK",
        })))


def main():
    rclpy.init()
    try:
        node = ScannerNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
