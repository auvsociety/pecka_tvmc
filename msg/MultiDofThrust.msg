# Atomic multi-DoF open-loop thrust command
# Indices match DoF.msg: 0=SURGE, 1=SWAY, 2=HEAVE, 3=ROLL, 4=PITCH, 5=YAW
uint8 SURGE_MASK = 1
uint8 SWAY_MASK  = 2
uint8 HEAVE_MASK = 4
uint8 ROLL_MASK  = 8
uint8 PITCH_MASK = 16
uint8 YAW_MASK   = 32
uint8 ALL_MASK   = 63

std_msgs/Header header
float32[6] thrust
uint8 active_mask 63
bool clear_unmasked true

