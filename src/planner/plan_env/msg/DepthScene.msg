# V5 transaction: -3 reliable far return (free ray only); positive track ID, 0 structural-plane candidate,
# -1 unresolved measured endpoint, -2 invalid/no return (never a clearing ray).
# valid describes depth/pose/segmentation, independently of prediction validity.
uint8 separation_version
std_msgs/Header header
string session
uint64 sequence
bool valid
sensor_msgs/Image depth
geometry_msgs/PoseStamped camera_pose
sensor_msgs/Image labels
uint32[] dynamic_ids
# Confirmed ID tombstones are retained across loss; active risk is separate.
uint32[] confirmed_dynamic_ids
uint32[] stationary_ids
uint32[] resolved_risk_ids

# Exclusive reliable measurement limit; detection still ends at 5 m.
float64 sensor_depth_max

# V6: explicit policy retirement, separate from observed-free resolution.
uint32[] retired_risk_ids
time[] retired_risk_stamps
string[] retired_risk_reasons
uint64[] retired_risk_sequences
# All currently tracked identities, including tentative/static tracks.
uint32[] live_track_ids
