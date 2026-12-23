# Live per-DoF state & captured setpoints published by MotionControllerNode
# Indices match DoF.msg: 0=SURGE, 1=SWAY, 2=HEAVE, 3=ROLL, 4=PITCH, 5=YAW
std_msgs/Header header
uint8[6]   modes
bool[6]    override_active
float32[6] targets
float32[6] measurements
float32[6] dof_thrust

