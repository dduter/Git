std_msgs/Header header
string sensor_id           # "intake_gate" or "patrol_carter"
string target_id           # drum_id or zone_id
float32 dose_rate_msvh     # Instantaneous surface or ambient dose rate (mSv/h)
float32 cumulative_msv     # Accumulated dose (mSv)
string estimated_grade     # "A", "B", "C", or "OUT_OF_RANGE"
bool is_shielded_overpack  # True when encapsulated inside 320L overpack
