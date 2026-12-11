std_msgs/Header header
string drum_id
string result               # "PASS", "RECLASSIFIED_PASS", "FAIL", or "SAFETY_STOP"
string[] fail_reasons       # e.g., ["DEFECT:*", "WEIGHT_OOR", "DOSE_EXCEEDS_2MSVH_LIMIT", "LABEL_MISMATCH_RECLASSIFIED:B->A", "OVERLOAD"]
string target_lane          # "CLEAN", "QUARANTINE", or "HOLD"
string target_zone          # "A", "B", "C", "Q1", "Q2", or "NONE"
int32 pallet_slot_index     # 0..3 on 2x2 grade pallet (0 for single overpack pallet)
int32 target_slot_index     # Bay slot index (0..3) once dispatched, or -1 while buffering on pallet
bool dispatch_forklift_now  # True when 4-drum Clean pallet is full OR immediately for Quarantine FAIL
string[] batch_drum_ids     # All drum IDs on the pallet being dispatched (len 4 for Clean, len 1 for Quarantine)
bool safety_guard_approved
string decision_note
