# Aggregated sensor data — published by ImuBridgeNode
# Extends tvmc sensor_data_msg.msg with header and depth_rate
std_msgs/Header header
float32 depth
float32 yaw
float32 pitch
float32 roll
float32 depth_rate
