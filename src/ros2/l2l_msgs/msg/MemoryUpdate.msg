# What speed_optimizer wrote at a lap boundary, and what decided each write.
# Logging before/after/state per segment makes memory evolution reconstructable
# offline without replaying bags.

std_msgs/Header header

uint16    lap
string    update_rule       # base numerical update law
string    memory_policy     # selective / naive / decay / fixed
string    trigger           # lap_boundary | loss_of_control

float32[] v_mem_before
float32[] v_mem_after
uint8[]   state_per_segment # Attribution state that produced each write
float32[] a_lim_before_mps2 # populated by the ALIM fuzzy baseline
float32[] a_lim_after_mps2  # populated by the ALIM fuzzy baseline
float32[] a_lim_delta_mps2  # populated by the ALIM fuzzy baseline
