# Run lifecycle, published by experiment_manager.

std_msgs/Header header

string  run_id
string  scenario            # clean / transient / persistent / mixed
string  update_rule         # fixed / naive / decay / selective / history

uint16  lap
uint16  total_laps

bool    learning_enabled    # false freezes v_mem entirely
bool    disturbance_active  # ground truth, for the attribution confusion matrix
bool    reset_memory        # one-shot: clear v_mem to the flat initial profile
