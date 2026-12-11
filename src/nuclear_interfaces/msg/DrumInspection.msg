std_msgs/Header header
string drum_id
string defect_class        # "drum_normal", "drum_dented_corroded", "drum_leaking", "drum_label_damaged"
float32 defect_confidence
string label_grade         # "A", "B", "C", or "UNKNOWN" (OpenCV HSV / AprilTag)
int32 apriltag_id          # -1 if unreadable
float32 measured_weight_kg
float32 measured_dose_msvh
string dose_grade          # "A", "B", "C", or "OUT_OF_RANGE"
geometry_msgs/Pose pose_world
float32 yaw_rad
