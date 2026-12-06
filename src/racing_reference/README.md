# racing_reference

Owns the track: path geometry, arc length `s`, segmentation, and the speed reference the
controller follows.

Every other research package is indexed by `s` or by segment number, so this package is
the foundation. It is the only place that converts a position into "where on the track am
I", and the only place that combines long-term memory with a temporary ceiling:

```
v_cmd(s) = min( v_mem(s), v_env(s) )
```

On lap 0 and before any memory exists, `v_mem(s)` is flat at `initial_speed_mps` for every
segment, so the car runs the constant-speed baseline. The learner replaces that profile
from lap 1 onward.

## Subscribes

| Topic | Type | Why |
|---|---|---|
| `/novatel_bottom/fix` | `sensor_msgs/NavSatFix` | Geodetic position, projected to local ENU |
| `/novatel_bottom/imu/data` | `sensor_msgs/Imu` | Body yaw for heading error |
| `/COM/ins_twist` | `geometry_msgs/TwistWithCovarianceStamped` | Body-frame speed |
| `/race_control` | `autonoma_msgs/RaceControl` | `lap_count`, `lap_distance` if usable |
| `/l2l/speed_profile_update` | `l2l_msgs/SpeedProfile` | New `v_mem(s)` from `speed_optimizer` |
| `/l2l/env_constraint` | `l2l_msgs/EnvConstraint` | `v_env` from `flag_constraint_node` |

## Publishes

| Topic | Type | Rate | Consumers |
|---|---|---|---|
| `/l2l/track_position` | `l2l_msgs/TrackPosition` | 100 Hz | measurement, state_machine, optimizer |
| `/l2l/v_cmd` | `std_msgs/Float32` | 100 Hz | `lvms_control` |
| `/l2l/speed_profile` | `l2l_msgs/SpeedProfile` | per lap, latched | measurement, logging |

`/l2l/v_cmd` is a plain scalar on purpose: the controller should never index a profile or
know what a segment is.

`/l2l/speed_profile` carries both `v_mem` and `v_cmd` arrays. Logging both is what makes
the key paper figure possible — during a transient event `v_cmd` must dip while `v_mem`
stays flat.

## Message sketches

```
TrackPosition
  std_msgs/Header header
  float32  s               # arc length [m] from start/finish
  uint16   segment         # segment index
  float32  lateral_m       # signed offset from reference path, + left
  float32  heading_error   # [rad]
  float32  edge_margin_m   # distance to nearest track boundary
  uint16   lap             # 0 = standing-start warm-up lap
  bool     lap_valid       # false during startup / reset transient

SpeedProfile
  std_msgs/Header header
  uint16    lap
  float32   segment_length_m
  float32[] v_mem          # long-term learned capability per segment
  float32[] v_cmd          # min(v_mem, v_env) per segment
```

## Parameters

| Name | Default | Note |
|---|---|---|
| `path_file` | installed `lvms_track.csv` | Resampled to uniform arc length |
| `segment_length_m` | 8.0 | Plan suggests 5–10 m for the first version |
| `initial_speed_mps` | 10.0 | Flat profile before any learning |
| `v_min_mps` / `v_max_mps` | 5.0 / 75.0 | Hard bounds on `v_mem` |

## Notes

**Resample the path to uniform spacing offline.** The current `lvms_track.csv` is 594
points over a 2453 m closed loop, spaced 4.01–4.85 m (1.2x variation). That is close
enough to use directly, but `MCI = ∫|Δv_mem| ds` and the smoothing term `‖D²v‖²` both
assume uniform `Δs`. Normalizing once in a script removes a subtle bias from the paper's
headline metric.

**Reuse the nearest-point search from `lvms_control`.** `follower.py` already has a
windowed search that avoids jumping to a topologically different part of the track. Move
it here rather than writing a second one — a global `min()` will eventually snap across
the start/finish line or to the opposite side of an oval.

**Handle wraparound explicitly.** Gaps, segment differences and lookaheads all need
modulo arithmetic over the closed loop. Getting this wrong shows up as one corrupted
segment per lap, which is easy to miss and hard to debug later.
