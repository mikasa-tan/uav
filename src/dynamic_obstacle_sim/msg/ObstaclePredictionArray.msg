# stamp = query time; frame_id = fixed prediction frame.
std_msgs/Header header
# Metadata for logging/reset only, not trajectory features.
uint32 episode
uint32 seed
uint32 sample_index
# Invalid/warming/stale output must NOT be treated as obstacle-free.
bool valid
string status
duration[] time_offsets
PredictedObstacle[] obstacles
string scene_session
uint64 scene_sequence
uint8 separation_version
# IDs whose entire reachable center region was observed empty, not timed out.
uint32[] resolved_risk_ids
# 2 = piecewise-linear centers and time-varying AABB sizes, CV extension model.
# 3 = CV centers with analytic horizontal size growth capped at size_cap.
uint8 prediction_version

# V6: explicit policy retirement, separate from observed-free resolution.
uint32[] retired_risk_ids
time[] retired_risk_stamps
string[] retired_risk_reasons
uint64[] retired_risk_sequences
