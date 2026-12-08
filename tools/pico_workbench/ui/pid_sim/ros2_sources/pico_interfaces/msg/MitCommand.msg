# Motor number (0 through 31) and whether to include its command in this frame.
uint8 motor_id
bool valid

float64 k_p     # N*m/rad
float64 k_d     # N*m*s/rad
float64 q_r     # rad
float64 dq_r    # rad/s
float64 tau_ff  # N*m
