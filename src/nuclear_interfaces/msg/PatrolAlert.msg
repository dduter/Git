std_msgs/Header header
string alert_id
string alert_type          # "FLOOR_LEAK", "FALLEN_DRUM", "DOSE_SPIKE", "LANE_BLOCKED"
string zone_id             # "A", "B", "C", "Q1", "Q2", "CLEAN_LANE", "QUARANTINE_LANE"
geometry_msgs/Point position_map
string snapshot_path
float32 zone_dose_msvh
string severity            # "LOW", "MEDIUM", "HIGH"
bool alarm_active
string summary
