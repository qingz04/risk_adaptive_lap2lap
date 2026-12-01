# experiment_manager

Launch and scenario support for real, visible PAIRSim runs. This package does not
start or emulate the simulator; the operator starts the single GUI instance and
visually confirms its configuration before driving.

## Learning stack

```bash
ros2 launch experiment_manager learning.launch.py \
  track:=lvms update_rule:=selective run_dir:=/absolute/path/to/runs/<run-id>/v_mem
```

The launch starts the reference, follower, measurement, attribution, and optimizer
nodes. It also starts `flag_constraint_node`, which subscribes to PAIRSim's live
`/race_control` and maps `track_flag == 9` (Full Course Yellow in PAIRSim 8.3.4) to
the configured temporary speed cap. Defaults are `full_course_yellow_flag:=9` and
`full_course_yellow_speed_mps:=10.0`.

The node does not publish race-control messages, change the GUI, or write learning
memory. It publishes `/l2l/env_constraint`; the reference applies the cap to
`v_cmd`, while the attribution node marks samples TRANSIENT when the constraint's
`binding` field is true and handles recovery after the flag clears. The GUI flag
must be changed visibly at a preregistered lap, and that intervention must be
written to the run's `interventions.jsonl` with wall time and lap.

The separate `ghost_vehicle/ghost_node` is an unused stub. Do not use or describe
it as a physical traffic disturbance until its behavior is independently validated.

## Required run records

Every run uses a new directory and keeps raw recordings even when it fails. Record
at least these topics in rosbag2 before moving the car:

- `/race_control`, `/vehicle_data`, `/vehicle_inputs`
- `/novatel_bottom/fix`, `/novatel_bottom/imu/data`, `/COM/ins_twist`
- `/l2l/track_position`, `/l2l/v_cmd`, `/l2l/speed_profile`,
  `/l2l/speed_profile_update`, `/l2l/risk`, `/l2l/attribution`,
  `/l2l/env_constraint`, `/l2l/lap_summary`, `/l2l/memory_update`

Preserve resolved parameters, exact launch command, source revision and dirty diff,
simulator/configuration details, visible GUI screenshots, interventions, health
events, logs, per-lap memory snapshots, and derived tables beside the bag. Do not
replace missing safety or track-edge fields with inferred values; report them as
unavailable. See the experiment protocol and `runs/README.md` for run policy.

## Experiment scenarios

| Scenario | Manipulation | Primary measurement |
|---|---|---|
| clean | No disturbance | Valid lap time, safety, and memory convergence |
| transient | Visible FCY on/off at the preregistered lap | Temporary command reduction, memory contamination, recovery distance |
| persistent | One documented capability change | Adaptation after the change, safety, final performance |
| mixed | Persistent change plus one visible FCY | Adaptation to the persistent change while rejecting the transient one |

Keep thermal tire behavior off for the core matrix unless the protocol explicitly
studies it. Tire warm-up can improve lap time independently of learning. Back up
any simulator parameter file before a persistent perturbation; record before/after
values and restore it after the run.
