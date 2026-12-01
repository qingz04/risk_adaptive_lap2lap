# Temporary speed ceiling from context or safety. Published at control rate by
# the environment constraint source (currently live PAIRSim Full Course Yellow).
#
# Every transient source emits this same message, so state_machine and
# speed_optimizer never learn which one is active. That is the point:
# one attribution rule, unrelated causes.

std_msgs/Header header

uint8 NONE=0
uint8 GHOST=1           # slower car ahead
uint8 FLAG=2            # race control yellow / FCY speed limit
uint8 SAFETY=3          # explicit safety override

float32 v_env           # [m/s] temporary ceiling; large value when unconstrained
bool    binding         # true when v_env < v_mem at the current segment
uint8   source

float32 gap_m           # longitudinal gap to the constraining object; NaN if n/a
float32 ttc_s           # recorded as a safety metric, not used for control
