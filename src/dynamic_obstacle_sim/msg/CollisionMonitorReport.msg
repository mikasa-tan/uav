# Planned trajectory vs nominal CV spheres only; never a flight safety certificate.
std_msgs/Header header
string status
string reason
int64 traj_id
time checked_start
time checked_end
bool full_window
bool has_distance
# Bounds on the minimum nominal signed sphere clearance over the checked interval.
float64 clearance_lower_bound
float64 clearance_sampled_min
uint32 closest_obstacle_id
time closest_sample_time
float64 center_distance_at_closest_sample
bool has_candidate_interval
time candidate_start
time candidate_end
bool has_conflict_witness
# Earliest sampled witness, not the exact continuous first-contact time.
time witness_time
uint32 witness_obstacle_id
uint32 sample_count
float64 processing_ms
float64 robot_radius
float64 extra_margin
