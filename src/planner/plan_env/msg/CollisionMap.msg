# Immutable collision crop. Index = (x*shape[1]+y)*shape[2]+z.
# collision: 0=free center, 1=blocked center. No raw free/unknown evidence is transmitted.
# reason/map_id distinguish raw_depth_evidence from bounded Gazebo static priors.
# Origin is the lower corner of cell [0,0,0]. Centers outside this crop are blocked.
# stamp = oldest depth/pose acquisition stamp of the latest completed fusion.
std_msgs/Header header
time generated_at
string map_id
uint64 revision
bool valid
string reason
float64 resolution
float64[3] origin
uint32[3] shape
# Joint visual scene used by completed fusion, not the newest queued image.
string scene_session
uint64 scene_sequence
uint32[] removed_object_ids
# Cumulative removed owner contributions, not unique voxel counts.
uint64 cleaned_object_voxels
# Legacy field: always zero with separation version 3 (no trail restoration).
uint64 restored_object_voxels
uint8 separation_version
uint32[] active_risk_ids
uint64 cleanup_revision
# Background and pending contributions are already composed by the single C++ writer.
float64 fusion_ms

# V6: explicit policy retirement, separate from observed-free resolution.
uint32[] retired_risk_ids
time[] retired_risk_stamps
string[] retired_risk_reasons
uint64[] retired_risk_sequences

# Monotonic wall durations; ray_fusion includes object/surface updates.
float64 projection_ms
float64 ray_fusion_ms
float64 inflation_ms
float64 snapshot_build_ms
float64 visualization_ms
# Nested within ray_fusion_ms, do not add twice.
float64 endpoint_fusion_ms
# Compact collision contract v1: cube padding ceil(extent/resolution), unknown allowed, crop exterior blocked.
uint8 collision_schema
float64 body_extent
uint32 padding_cells
string collision_policy
# 0=free center, 1=blocked center. uint8[] decodes as bytes in rospy.
uint8[] collision
