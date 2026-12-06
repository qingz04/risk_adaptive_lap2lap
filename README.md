# Risk-Adaptive Lap-to-Lap Velocity Learning

ROS 2 workspace for the lap-to-lap velocity learning experiments: a
risk-adaptive learner that updates a spatial velocity memory directly, and an
acceleration-limit (ALIM) baseline. One code tree; every experiment arm is a
config file.

## Selected Results

All experiments were conducted using PAIRSim with the
AV-24 vehicle on the Monza circuit.

![Simulation environment](docs/figures/pairsim_monza_green_flag.png)

### Learning Performance

RA demonstrates faster initial velocity adaptation than
the adapted ALIM baseline. However, its sustained performance
advantage remains inconclusive, particularly when tracking
accuracy and run completion are considered.

![Lap time evolution](docs/figures/lap_time_evolution.png)

### Risk Channel Selection

Different risk channel configurations produce different
local velocity updates. The segment 78 case illustrates
the importance of actuator feedback in restricting
local speed increases.

![Risk channel ablation](docs/figures/segment78_channel_ablation.png)

### Current Limitations

- Limited independent experimental trials.
- No clear sustained performance advantage over tuned ALIM.
- Complex interactions between learning rules, attribution
  gates and velocity projection.
- Further algorithm simplification and validation are needed.

See [Experimental Results](docs/RESULTS.md) for detailed
results and [Algorithm Specification](docs/ALGORITHM.md)
for implementation details.

## Quick start

```bash
colcon build && source install/setup.bash
scripts/run_experiment.py configs/exp2_ra_tsa.yaml --run-dir runs/my-run
```

`--print` shows the launch command without running it. `learning:=false` runs
the execution layer only, which is how to check path following first.

Start the safety monitor alongside the run; it enforces the protocol and is
what ends the run, not the launch file:

```bash
tools/monza_safety_monitor.py --window 1 --runner-pid <launch pid>     --threshold 3.0 --warning 2.0 --stop-after-valid-laps 10     --startup-grace 90 --ignore-profile-cap --out <run-dir>/safety_monitor.jsonl
```

Those are the settings every one of the 23 archived runs used, read back from
their `safety_monitor.jsonl`.

## What you need that is not here

| what | why |
|---|---|
| PAIRSim + AV24-IAC, Monza | publishes `/vehicle_data`, `/powertrain_data`, `/race_control`, `/novatel_bottom/*`; consumes `VehicleInputs`. Licensed separately. |
| `autonoma_msgs` | the simulator's message package, needed to build every node here |
| an operator | Full Course Yellow comes from the PAIRSim GUI; `flag_constraint_node` only reads `/race_control` and never fakes a flag |

Everything else is in the tree: the Monza centerline, the initial profile
(generated from `initial_profile_curvature_accel_mps2` and
`initial_profile_speed_cap_mps`, not a file), and the incident speed ceiling in
`data/`, which is byte-identical across all 23 runs and whose
`centerline_sha256` matches the centerline shipped here.

## Experiment arms

| config | channels the learner sees | SATURATED gate | severe level uses lap peak | archived runs |
|---|---|---|---|---|
| `exp1_original_ra` | T,S,A,F | on | yes | E069-live002, E070, E071, E072 |
| `exp1_ra_sf` | T,S,A | **on** | **no** | E065, E067 |
| `exp2_ra_t` | T | off | yes | E081 |
| `exp2_ra_ts` | T,S | off | yes | E082 |
| `exp2_ra_tsa` | T,S,A | off | yes | E083, E084-R2 |
| `exp1_alim_g1.0_transfer` | — | — | — | E064, E066, E068 |
| `exp1_alim_g1.0_aligned` | — | — | — | E073-002 |
| `exp1_alim_g1.5` | — | — | — | E074, E077 |
| `exp1_alim_g2.0` | — | — | — | E075 |
| `exp1_alim_g3.0` | — | — | — | E076 |

T/S/A/F = tracking, stability, actuator, feasibility.

Three parameters separate the five RA arms: `risk_channels_for_learning`,
`saturated_gate_enabled`, `risk_adaptive_severe_uses_peak`. RA-SF and RA-TSA
see the same channels and differ only in the last two, so those switches are
independent on purpose. The two `g1.0` configs differ in
`alim_learning_start_lap` (2 vs 1); the published λ=1.0 ten-lap times come from
the `transfer` one, so that arm is one lap behind the rest of the gain sweep.

Setting `saturated_gate_enabled: true` on a reduced channel list reproduces the
E078–E080 pilots, where the feasibility channel could still re-enter learning
through the SATURATED label.

## Layout

```
configs/      one YAML per arm; _extends pulls in common.yaml and a base
data/         the incident speed ceiling the archived runs were launched with
scripts/      run_experiment.py turns a config into a launch command
tools/        monza_safety_monitor.py: the run protocol, outside ROS launch
src/
  speed_optimizer/      the learners and the memory
    optimizer_node.py     ROS glue: evidence in, one write per lap boundary
    risk_adaptive.py      RA: channel aggregation, lateral proxy, update law
    alim.py               ALIM: fuzzy acceleration limit + its own planner
    gates.py              learning gates: write policy, taper, anti-leak clamps
    projection.py         velocity projection: smoothing, gradient limit, ceilings
    stability_guard.py    runtime governor (execution layer)
  state_machine/        attribution: why a segment executed the way it did
  racing_measurement/   risk channels from measured state
  racing_reference/     track geometry, reference profile
  lvms_control/         Pure Pursuit + longitudinal control
  experiment_manager/   launch file, scenario helpers
  l2l_msgs/             message definitions
```

`speed_optimizer` holds only the two learners used in the paper. Earlier
candidates (history-aware, tracking-adaptive, censored-risk barrier) and the
`fixed`/`naive`/`decay` memory policies are gone; `learning_gates_enabled:
false` covers the one ablation they were still useful for.

## Results

[`docs/RESULTS.md`](docs/RESULTS.md) shows the six figures, the runs behind each
one, and the limits of what they support — including that RA-T and RA-TS reached
one valid lap each. The per-run archive (23 runs: launch commands, resolved
parameters, monitor logs, per-lap memory) is held outside this repository; each
config's `_runs` key names the runs it reproduces.

## Reading the output

With `--run-dir`, each lap boundary writes `<run-dir>/v_mem/lap_NNN.csv`: one
row per segment with the evidence, the attribution state, and — for RA — the
update at each stage, `update_raw_mps` → `update_gated_mps` →
`update_projected_mps` → `update_final_mps`. Those four columns are what
separates the learner's decision from what smoothing and the projection did to
it; they are not the same number.

## Before trusting a number

`docs/ALGORITHM.md` specifies the parts the paper does not, and lists the
behaviours that are preserved here deliberately rather than fixed — including
why `e_bar`, not `r*`, is the closed-loop set point, and why the tracking and
stability channels cannot trigger the UNSAFE gate under the published scaling.

## Tests

```bash
colcon test --packages-select speed_optimizer state_machine
```

`src/speed_optimizer/test/test_modules.py` runs without ROS and pins the RA
learner to values read out of the archived E081/E082 snapshots, so a behaviour
change fails a test instead of quietly changing a result.
