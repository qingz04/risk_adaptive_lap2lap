# Where the ego car is on the track, in the frame every other l2l package uses.
# Published at control rate by racing_reference.

std_msgs/Header header

float32 s               # arc length [m] from start/finish, 0 <= s < track_length
uint16  segment         # segment index containing s
float32 lateral_m       # signed offset from reference path, + left
float32 heading_error   # [rad] vehicle yaw minus path heading
float32 edge_margin_m   # distance to nearest track boundary; NaN if unknown
float32 speed           # [m/s] body-frame speed, carried for convenience

uint16  lap             # 0 = standing-start warm-up lap
bool    lap_valid       # false during startup / reset transient
float32 track_length    # [m] closed-loop length

# Carried here so a single topic gives the full time series for the key figure:
# during a transient event v_cmd_now must dip while v_mem_now stays flat.
float32 v_mem_now       # [m/s] long-term memory at this segment
float32 v_cmd_now       # [m/s] min(v_mem_now, v_env)
