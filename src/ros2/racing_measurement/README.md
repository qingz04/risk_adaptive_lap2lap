# racing_measurement

Measures how well each segment was executed. Observation only — this package never writes
`v_mem`.

It produces the risk evidence that `state_machine` turns into a label and that
`speed_optimizer` eventually acts on. Keeping it separate means all baselines
(Fixed, Naive, Decay, Selective) are scored by identical risk math, so no reviewer can
argue the baseline was handicapped.

## Risk channels

Sideslip by itself is not a failure. Controlled slip near the limit is normal racing. Risk
is excessive or diverging sideslip, losing the track boundary, control saturation, or a
persistent inability to execute the requested speed.

| Channel | Signal | Reads |
|---|---|---|
| `r_tracking` | `(abs(lateral_m) / lateral_max)^p` | Outcome risk; simple but lagging |
| `r_boundary` | `f(edge_margin_m)` | Rises near the track edge; keep this one in the paper |
| `r_stability` | sideslip `β`, optional yaw-rate residual | `β` is an observation, never a reference |
| `r_actuator` | steering magnitude and rate | Is steering authority near saturation |
| `r_feasibility` | persistent `v_cmd − v` under high throttle | Separates "too fast" from "cannot reach" |

```
r_max = max( r_tracking, r_boundary, r_stability, r_actuator, r_feasibility )
```

Use `max`, not an average. Averaging dilutes one severe violation across several safe
channels, which is exactly the case that must not be ignored.

## Subscribes

| Topic | Type | Why |
|---|---|---|
| `/l2l/track_position` | `l2l_msgs/TrackPosition` | `s`, segment, lateral error, edge margin |
| `/l2l/v_cmd` | `std_msgs/Float32` | Speed error against the commanded reference |
| `/COM/ins_twist` | `geometry_msgs/TwistWithCovarianceStamped` | Body `vx`, `vy` for `β` |
| `/novatel_bottom/imu/data` | `sensor_msgs/Imu` | Yaw rate |
| `/vehicle_data` | `autonoma_msgs/VehicleData` | `steering_wheel_angle`, `accel_pedal_output`, brake pressure |
| `/powertrain_data` | `autonoma_msgs/PowertrainData` | `throttle_position`, `engine_rpm` |

## Publishes

| Topic | Type | Rate | Consumers |
|---|---|---|---|
| `/l2l/risk` | `l2l_msgs/RiskReport` | 100 Hz | `state_machine` |
| `/l2l/lap_summary` | `l2l_msgs/LapSummary` | per lap | `experiment_manager`, logging |

## Message sketches

```
RiskReport
  std_msgs/Header header
  float32 s
  uint16  segment
  float32 r_tracking
  float32 r_boundary
  float32 r_stability
  float32 r_actuator
  float32 r_feasibility
  float32 r_max
  float32 beta            # [rad] raw sideslip observation
  float32 speed_error     # v_cmd - v [m/s]
  float32 throttle_frac   # 0..1, for saturation detection

LapSummary
  std_msgs/Header header
  uint16  lap
  bool    valid           # false for lap 0
  float32 lap_time_s
  float32 p95_abs_lateral_m
  float32 min_edge_margin_m
  uint16  offtrack_events
  uint16  unsafe_segments
  float32 speed_rmse
  float32 frac_saturated  # time at full throttle while undertracking
```

## Parameters

| Name | Default | Note |
|---|---|---|
| `lateral_max_m` | 2.0 | Normalizer for `r_tracking` |
| `beta_deadzone_deg` | 3.0 | Small `β` is normal; only excess counts |
| `beta_max_deg` | 12.0 | Saturates `r_stability` at 1.0 |
| `risk_exponent_p` | 2.0 | Shape of `r_tracking` |

## Notes

**`β` is already correct in `lvms_control`.** `/COM/ins_twist` is body frame (forward,
left, up) per `sensors.md`, so `β = atan2(vy, vx)` needs no yaw rotation. Confirm the frame
once on Skidpad before trusting it: in body frame `vy` stays near zero on a constant-radius
circle, in ENU both components oscillate sinusoidally.

**Aggregate per segment, not per timestep.** A segment is TRANSIENT or UNSAFE if any
sample inside it was. Downstream consumers reason about segments.

**Lap 0 is excluded from statistics** but still measured and logged — the warm-up data is
useful when debugging why a run looks wrong.

**Metrics that belong in offline analysis, not here:** Memory Contamination Index,
recovery laps `N_recover`, and persistent adaptation error all need a clean-reference run
to compare against. Compute them from recorded bags, not live.
