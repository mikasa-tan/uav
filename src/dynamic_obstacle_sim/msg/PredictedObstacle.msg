uint32 id
string model_name
time observation_stamp
uint32 history_count
duration history_span
# Filtered state at state_stamp; observation_stamp retains the last measured time.
geometry_msgs/Point position_at_observation
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 size
# Legacy field, ignored by collision checks. size is the full world AABB extent.
float64 radius
# State may be propagated during a bounded loss; observation_stamp remains real.
time state_stamp
# One center per array.time_offsets, at array.header.stamp + offset.
geometry_msgs/Point[] positions
string tracking_state
bool bounded_risk
float64 risk_speed_bound
geometry_msgs/Vector3 measured_size
# V2: full AABB dimensions at each time_offset; size is the current box only.
geometry_msgs/Vector3[] sizes
# Explicit CV model extension for execution-start latency compensation.
geometry_msgs/Vector3 size_rate

# V3: full size ceiling; horizontal equal-meter growth saturates here.
geometry_msgs/Vector3 size_cap
