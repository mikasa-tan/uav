# Both poses sampled at the end of the same Gazebo physics update.
# camera_pose is the depth sensor pose (+X forward), before optical conversion.
std_msgs/Header header
string session_id
string body_link
string camera_link
geometry_msgs/Pose body_pose
geometry_msgs/Twist body_twist
geometry_msgs/Pose camera_pose
