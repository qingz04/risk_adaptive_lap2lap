# The full spatial speed profile, one entry per segment.
# Published per lap (latched) by racing_reference, and as an update by speed_optimizer.
#
# Logging v_mem and v_cmd together is what makes the key paper figure possible:
# during a transient event v_cmd must dip while v_mem stays flat.

std_msgs/Header header

uint16    lap
float32   segment_length_m
float32   track_length

float32[] v_mem         # [m/s] long-term learned capability, per segment
float32[] v_cmd         # [m/s] min(v_mem, v_env), per segment
float32[] curvature     # [1/m] absolute path curvature at each segment center
