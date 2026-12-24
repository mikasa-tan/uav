std_msgs/Header header
bool valid
string status
sensor_msgs/Image depth
geometry_msgs/PoseStamped camera_pose
# Exact original sampled pixels: >0 cluster, 0 plane, -1 unresolved, -2 invalid.
sensor_msgs/Image labels
DepthDetection[] detections
float64 processing_ms

# Exclusive reliable measurement limit; detection still ends at 5 m.
float64 sensor_depth_max
