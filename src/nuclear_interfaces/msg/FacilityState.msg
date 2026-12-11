std_msgs/Header header
string[] zone_ids                # ["A", "B", "C", "Q1", "Q2"]
int32[] slots_occupied           # Occupied slot count per zone
int32[] slots_capacity           # Capacity per zone (default 4)
float32[] zone_cumulative_msv    # Accumulated dose proxy per zone
float32 human_dose_saved_msv     # Estimated ALARA dose avoided vs manual operation
string[] blocked_lanes           # e.g., ["CLEAN_LANE"]
bool intake_interlock_active     # True when all zones full or SAFETY_STOP active
string active_gate_holder        # Robot ID currently holding gate Zone Lock, or ""
