# Keyframe message — carries RGB, depth, and camera pose for a selected keyframe
std_msgs/Header header
sensor_msgs/Image rgb
sensor_msgs/Image depth
geometry_msgs/PoseStamped pose
uint32 keyframe_id
