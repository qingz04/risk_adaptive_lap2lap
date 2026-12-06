# Per-sample risk evidence. Observation only - this never implies a memory action.
# Published at control rate by racing_measurement.

std_msgs/Header header

float32 s
uint16  segment

float32 r_tracking      # lateral error channel
float32 r_boundary      # track boundary proximity channel
float32 r_stability     # sideslip / yaw-rate channel
float32 r_actuator      # steering authority saturation channel
float32 r_feasibility   # persistent speed error under high throttle
float32 r_max           # max of the channels above, NOT the mean

float32 beta            # [rad] raw sideslip observation, not a reference
float32 yaw_rate        # [rad/s] signed; the clearest spin signal there is
float32 speed_error     # [m/s] v_cmd - v
float32 throttle_frac   # 0..1, for saturation detection
float32 brake_frac      # 0..1
float32 steering_angle_deg # absolute steering angle [deg], for ALIM baseline
