# One message per completed lap. Consumed by experiment_manager and offline analysis.

std_msgs/Header header

uint16  lap
bool    valid               # false for lap 0 (standing start)
float32 lap_time_s

float32 p95_abs_lateral_m
float32 max_abs_lateral_m
float32 min_edge_margin_m
uint16  offtrack_events

uint16  unsafe_segments
uint16  transient_segments
uint16  saturated_segments

float32 speed_rmse          # [m/s] against v_cmd
float32 frac_saturated      # fraction of lap at full throttle while undertracking
float32 max_abs_beta        # [rad]
