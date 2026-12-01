# Why a segment executed the way it did, and therefore what the memory may do about it.
# Published at control rate by state_machine.
#
# Priority when several apply: WARMUP > TRANSIENT > UNSAFE > SATURATED > VALID

std_msgs/Header header

uint8 WARMUP=0          # standing start / reset transient / stale sensors -> ignore
uint8 TRANSIENT=1       # an external constraint was binding -> freeze v_mem
uint8 SATURATED=2       # longitudinally unreachable -> stop exploring up
uint8 UNSAFE=3          # dynamically too aggressive -> drive v_mem down
uint8 VALID=4           # clean execution -> slow upward exploration

uint8   state
uint16  segment
float32 s
string  reason          # human-readable; needed for the attribution confusion matrix

# True while the car is spun, sliding or incapacitated -- not merely at risk.
# The state above stays UNSAFE because a crash IS evidence that the commanded
# speed was too high; this flag is what lets speed_optimizer tell the two apart
# and settle the lap early, since a crashed lap never reaches the finish line.
bool    loss_of_control
