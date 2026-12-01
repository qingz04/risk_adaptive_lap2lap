# lvms_control

PAIRSim path follower for LVMS. Pure Pursuit steering plus a PID speed controller.

This is the **execution layer** and nothing more. It is not the research contribution and
must not become one. Its only job is to repeatedly execute a spatial speed profile with
fixed gains. Freeze those gains before the first benchmark and do not retune them per
scenario — retuning between conditions would invalidate every comparison in the paper.

Reference: *Robust model-based predictive iterative learning control for systems with
non-repetitive disturbances*.

## Subscribes

| Topic | Type | Used for |
|---|---|---|
| `/novatel_bottom/fix` | `sensor_msgs/NavSatFix` | Geodetic position, projected to local ENU |
| `/novatel_bottom/imu/data` | `sensor_msgs/Imu` | Body yaw from the orientation quaternion, yaw rate |
| `/COM/ins_twist` | `geometry_msgs/TwistWithCovarianceStamped` | Body-frame `vx`, `vy`; speed and sideslip |
| `/powertrain_data` | `autonoma_msgs/PowertrainData` | `engine_rpm`, `current_gear` for shift logic |
| `/vehicle_data` | `autonoma_msgs/VehicleData` | `sys_state` gate |
| `/l2l/v_cmd` | `std_msgs/Float32` | Target speed — **planned, not yet wired** |

`/COM/ins_twist` is body frame (forward, left, up) per `sensors.md`, so
`β = atan2(vy, vx)` is valid without a yaw rotation. Verify once on Skidpad before relying
on it: in body frame `vy` stays near zero on a constant-radius circle; in ENU both
components oscillate.

## Publishes

| Topic | Type | Rate | Consumer |
|---|---|---|---|
| `/vehicle_inputs` | `autonoma_msgs/VehicleInputs` | 50 Hz | PAIRSim |

Use only this high-level interface while the follower is active. Do not send simultaneous
steering, throttle or brake commands over CAN.

## Parameters

| Name | Default | Note |
|---|---|---|
| `target_speed_mps` | 15.0 | Constant for now; replaced by `/l2l/v_cmd` |
| `lookahead_base_m` / `lookahead_gain_s` | 5.0 / 0.45 | `Ld = clip(L0 + kv·v, Lmin, Lmax)` |
| `lookahead_min_m` / `lookahead_max_m` | 8.0 / 35.0 | |
| `wheelbase_m` | 3.0 | |
| `steering_ratio` | 15.015 | Wheel angle to steering motor angle |
| `max_steering_cmd_deg` | 200.0 | |
| `max_steering_rate_deg_s` | 360.0 | Slew limit; PAIRSim's actuator setting may differ |
| `speed_kp` / `ki` / `kd` | 10.0 / 0.4 / 0.10 | |
| `brake_gain` / `max_brake_cmd` | 1500.0 / 9000.0 | |
| `upshift_rpm` / `downshift_rpm` | 6800 / 4000 | |
| `launch_gear` / `launch_exit_speed_mps` | 4 / 15.0 | |
| `max_path_distance_m` | 30.0 | Stops the car if it is this far off the path |
| `path_file` | installed `lvms_track.csv` | Absolute path to override |

## Running

```bash
cd /home/qingz/Desktop/lap2lap/workspace
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 run lvms_control lvms_follower
```

The track CSV installs with the package, so no machine-specific argument is needed.
To override a parameter:

```bash
ros2 run lvms_control lvms_follower --ros-args \
    -p target_speed_mps:=8.0 -p lookahead_base_m:=10.0
```

Stop with Ctrl+C — the node sends zero throttle and a brake command before exiting.

## Simulator setup

- Select the ego car's **ROS control mode** and load LVMS.
- Set the track flag to **GREEN**.
- The node only drives when Raptor reports `sys_state == 9` (`DRIVING`). Enable
  **Hot Start Raptor** in the scenario, or complete PAIRSim's orange-flag crank sequence.
- **Use the Pitlane spawn.** The normal LVMS spawn is about 90 m from the path and behind a
  retaining wall, so the 30 m guard stops the car immediately. Pitlane is about 10 m from
  sample 298 and is the usable start for a path-only follower. Reaching the track from the
  normal spawn would need a separate route around the wall.

## Track data

`data/lvms_track.csv` holds 594 points sampled from the simulator's `LVMSInfo.asset`,
forming a 2453 m closed loop with 4.01–4.85 m spacing. The follower keeps the path in map
coordinates and starts at the nearest sample; it does not translate the loop to the car.

The points around original sample 522 are about 4 m apart along a straight segment. The
departure observed there is real vehicle behaviour, not a jump in the point file.

## Status and known issues

**A full-lap run has not been verified yet.**

**The PID integral is reset to zero on any overspeed** (`follower.py:321`). With a constant
target this is harmless. Once `v_cmd(s)` varies spatially the car will cross zero error
constantly, the integral will be reset perpetually, and `ki` effectively stops working. The
symptom is persistent undershoot on corner exit — which `state_machine` would then label
`SATURATED`, producing a false attribution caused purely by a controller bug. Replace with
conditional integration (hold the integral when the output is saturated and the error has
the same sign) at the same time `/l2l/v_cmd` is wired in.

**Roughly 15 `get_parameter()` calls per control cycle** at 50 Hz. Cache them as members at
startup.

**Timing uses `time.monotonic()` rather than ROS time.** This breaks under bag replay or
any non-realtime execution. Switch to `self.get_clock().now()` before headless batch runs.

## Planned changes

Minimum work to serve the research, per the plan's execution-layer scope:

- [ ] Replace the constant target speed with `/l2l/v_cmd`.
- [ ] Add a light longitudinal feedforward so braking for an upcoming slow segment starts
      before the speed error grows.
- [ ] Fix the integral reset described above.
- [ ] Move the path loading and windowed nearest-point search into `racing_reference`.
- [ ] Freeze all gains and record them in the run config.

Not planned: NMPC. Only migrate if PP/PID demonstrably becomes the bottleneck. An optional
sanity check with Stanley on a small subset would show the memory effect is not a Pure
Pursuit artifact, but that is secondary and not a gate for the first paper.
